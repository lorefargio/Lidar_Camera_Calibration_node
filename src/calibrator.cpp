#include "calibrator.hpp"
#include <pcl/io/pcd_io.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/common/pca.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/search/kdtree.h>
#include <filesystem>
#include <Eigen/Dense>
#include <numeric>
#include <random>

namespace fs = std::filesystem;

namespace {

/**
 * @struct OffsetRegularization
 * @brief Penalizes large deviations in per-frame board pose parameters.
 */
struct OffsetRegularization {
    OffsetRegularization(double weight) : weight_(weight) {}
    template <typename T>
    bool operator()(const T* const params, T* residuals) const {
        residuals[0] = T(weight_) * params[0]; // dx
        residuals[1] = T(weight_) * params[1]; // dy
        residuals[2] = T(weight_) * params[2]; // dz
        residuals[3] = T(weight_ * 2.0) * params[3]; // da
        return true;
    }
    double weight_;
};

/**
 * @struct HorizonConstraint
 * @brief Ensures the LiDAR Z-axis aligns with the Camera Y-axis (downwards).
 */
struct HorizonConstraint {
    HorizonConstraint(double weight) : weight_(weight) {}
    template <typename T>
    bool operator()(const T* const camera_rotation, T* residuals) const {
        // camera_rotation is Angle-Axis LiDAR -> Camera
        T R[9];
        ceres::AngleAxisToRotationMatrix(camera_rotation, R);
        
        // Ceres AngleAxisToRotationMatrix: column-major storage
        // R[0..2] = col 0 = immagine di LiDAR X+ nel frame camera
        // R[3..5] = col 1 = immagine di LiDAR Y+ nel frame camera  
        // R[6..8] = col 2 = immagine di LiDAR Z+ nel frame camera
        //
        // LiDAR Z+ (su) deve mappare a Camera Y- (su in OpenCV):
        residuals[0] = T(weight_) * (R[6] - T( 0.0));  // cam_x component of lidar_Z = 0
        residuals[1] = T(weight_) * (R[7] - T(-1.0));  // cam_y component of lidar_Z = -1
        residuals[2] = T(weight_) * (R[8] - T( 0.0));  // cam_z component of lidar_Z = 0
        
        return true;
    }
    double weight_;
};

} // namespace

Calibrator::Calibrator(const CalibrationConfig& config) : config_(config) {
    R_ = cv::Mat::eye(3, 3, CV_64F);
    t_ = cv::Mat::zeros(3, 1, CV_64F);
    for(int i=0; i<3; ++i) { rotation_aa_[i] = 0.0; translation_[i] = 0.0; }
}

bool Calibrator::extractImageCorners(const cv::Mat& image, std::vector<cv::Point2f>& corners, const std::string& debug_prefix) {
    cv::Size board_size(config_.board_width, config_.board_height);
    cv::Mat gray;
    if (image.channels() == 3) cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    else gray = image.clone();

    bool found = cv::findChessboardCornersSB(gray, board_size, corners, cv::CALIB_CB_ACCURACY);
    if (!found) {
        found = cv::findChessboardCorners(gray, board_size, corners, cv::CALIB_CB_ADAPTIVE_THRESH);
        if (found) {
            cv::cornerSubPix(gray, corners, cv::Size(11, 11), cv::Size(-1, -1),
                cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.1));
        }
    }

    if (!debug_prefix.empty()) {
        fs::create_directories("debug");
        cv::Mat debug_img = image.clone();
        cv::drawChessboardCorners(debug_img, board_size, corners, found);
        cv::imwrite("debug/" + debug_prefix + "_camera.png", debug_img);
    }
    return found;
}

LidarBoard Calibrator::extractLidarBoard(const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, const std::string& debug_prefix) {
    LidarBoard board;
    if (!cloud || cloud->empty()) return board;

    auto processed = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    for (const auto &pt : cloud->points) {
        if (std::isfinite(pt.x) &&
            pt.y > config_.roi_y_min && pt.y < config_.roi_y_max &&
            pt.x > config_.roi_x_min && pt.x < config_.roi_x_max &&
            pt.z > config_.roi_z_min && pt.z < config_.roi_z_max &&
            pt.intensity > config_.intensity_segmentation_threshold) {
            processed->push_back(pt);
        }
    }

    RCLCPP_DEBUG(rclcpp::get_logger("lidar_camera_calibration"), 
                 "[%s] Raw cloud: %zu points. Processed: %zu points after ROI & Intensity > %.1f", 
                 debug_prefix.c_str(), cloud->size(), processed->size(), config_.intensity_segmentation_threshold);

    if (processed->size() < 20) return board;

    pcl::search::KdTree<pcl::PointXYZI>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZI>);
    tree->setInputCloud(processed);
    std::vector<pcl::PointIndices> clusters;
    pcl::EuclideanClusterExtraction<pcl::PointXYZI> ec;
    ec.setClusterTolerance(config_.cluster_tolerance);
    ec.setMinClusterSize(config_.min_cluster_size);
    ec.setMaxClusterSize(config_.max_cluster_size);
    ec.setSearchMethod(tree);
    ec.setInputCloud(processed);
    ec.extract(clusters);

    RCLCPP_DEBUG(rclcpp::get_logger("lidar_camera_calibration"), 
                 "[%s] Found %zu clusters using EuclideanClusterExtraction (min: %d, max: %d, tol: %.2f)", 
                 debug_prefix.c_str(), clusters.size(), config_.min_cluster_size, config_.max_cluster_size, config_.cluster_tolerance);

    float target_w = std::max(config_.board_dimension_width, config_.board_dimension_height);
    float target_h = std::min(config_.board_dimension_width, config_.board_dimension_height);

    int cluster_idx = 0;
    for (const auto& indices : clusters) {
        auto cluster = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
        for (const auto& idx : indices.indices) cluster->push_back(processed->points[idx]);

        // --- Step 1: fit plane ---
        pcl::SACSegmentation<pcl::PointXYZI> seg;
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
        pcl::ModelCoefficients::Ptr coeffs(new pcl::ModelCoefficients);
        seg.setOptimizeCoefficients(true);
        seg.setModelType(pcl::SACMODEL_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setDistanceThreshold(config_.ransac_plane_distance_threshold);
        seg.setInputCloud(cluster);
        seg.segment(*inliers, *coeffs);

        if (static_cast<int>(inliers->indices.size()) < config_.ransac_plane_min_inliers) {
            RCLCPP_DEBUG(rclcpp::get_logger("lidar_camera_calibration"), 
                         "[%s] Cluster %d: %zu pts -> RANSAC Plane: too few inliers (%zu)", 
                         debug_prefix.c_str(), cluster_idx++, cluster->size(), inliers->indices.size());
            continue;
        }

        auto plane_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
        pcl::ExtractIndices<pcl::PointXYZI> extract;
        extract.setInputCloud(cluster);
        extract.setIndices(inliers);
        extract.filter(*plane_cloud);

        // --- Step 2: normal, oriented toward sensor (Y+) ---
        Eigen::Vector3f normal(coeffs->values[0], coeffs->values[1], coeffs->values[2]);
        if (normal.dot(Eigen::Vector3f::UnitY()) < 0.0f) normal = -normal;

        // --- Step 3: PCA to get initial ex/ey in the board plane ---
        pcl::PCA<pcl::PointXYZI> pca;
        pca.setInputCloud(plane_cloud);
        Eigen::Matrix3f ev = pca.getEigenVectors();
        Eigen::Vector3f ex = ev.col(0);
        ex = (ex - ex.dot(normal) * normal).normalized();  // project onto board plane
        Eigen::Vector3f ey = normal.cross(ex).normalized();
        Eigen::Vector3f mean_pt = pca.getMean().head<3>();

        // --- Step 4: compute bbox and intensity stats using current (pre-canonical) ex/ey ---
        float x_min=1e6, x_max=-1e6, y_min=1e6, y_max=-1e6;
        int high_count = 0;

        for (const auto& pt : plane_cloud->points) {
            Eigen::Vector3f p = pt.getVector3fMap() - mean_pt;
            float x = p.dot(ex), y = p.dot(ey);
            x_min = std::min(x_min, x); x_max = std::max(x_max, x);
            y_min = std::min(y_min, y); y_max = std::max(y_max, y);
            if (pt.intensity > config_.intensity_threshold) high_count++;
        }

        float w = x_max - x_min;
        float h = y_max - y_min;

        // --- Step 5: swap so ex=long axis, ey=short axis ---
        if (w < h) { std::swap(w, h); std::swap(ex, ey); }

        RCLCPP_DEBUG(rclcpp::get_logger("lidar_camera_calibration"), 
                     "[%s] Cluster %d: size=%zu, plane_inliers=%zu, w=%.3f (tgt=%.3f), h=%.3f (tgt=%.3f)", 
                     debug_prefix.c_str(), cluster_idx++, cluster->size(), inliers->indices.size(), w, target_w, h, target_h);

        // --- Step 6: dimension check ---
        if (std::abs(w - target_w) > target_w * 0.10) {
            RCLCPP_DEBUG(rclcpp::get_logger("lidar_camera_calibration"), 
                         "[%s] Cluster rejected on width diff: |%.3f - %.3f| = %.3f (> %.3f)", 
                         debug_prefix.c_str(), w, target_w, std::abs(w - target_w), target_w * 0.10);
            continue;
        }
        if (std::abs(h - target_h) > target_h * 0.10) {
            RCLCPP_DEBUG(rclcpp::get_logger("lidar_camera_calibration"), 
                         "[%s] Cluster rejected on height diff: |%.3f - %.3f| = %.3f (> %.3f)", 
                         debug_prefix.c_str(), h, target_h, std::abs(h - target_h), target_h * 0.10);
            continue;
        }

        // --- Step 7: canonicalise orientation (must happen before center calc) ---
        // ex → LiDAR X+ (horizontal right)
        if (ex.dot(Eigen::Vector3f::UnitX()) < 0.0f) ex = -ex;
        // ey → LiDAR Z+ (up), recomputed orthogonal to normal and ex
        ey = normal.cross(ex).normalized();
        if (ey.dot(Eigen::Vector3f::UnitZ()) < 0.0f) ey = -ey;
        // re-orthogonalise ex to remove floating-point drift
        ex = ey.cross(normal).normalized();

        // --- Step 8: compute center with FINAL canonical ex/ey ---
        Eigen::Vector3f center;
        bool refined = false;

        if (config_.use_intensity_refinement && high_count > 20) {
            float pattern_w = (config_.board_width  - 1) * config_.square_size;
            float pattern_h = (config_.board_height - 1) * config_.square_size;

            // Recompute high-intensity bbox with canonical ex/ey
            float hx_min=1e6, hx_max=-1e6, hy_min=1e6, hy_max=-1e6;
            for (const auto& pt : plane_cloud->points) {
                if (pt.intensity > config_.intensity_threshold) {
                    Eigen::Vector3f p = pt.getVector3fMap() - mean_pt;
                    float x = p.dot(ex), y = p.dot(ey);
                    hx_min=std::min(hx_min,x); hx_max=std::max(hx_max,x);
                    hy_min=std::min(hy_min,y); hy_max=std::max(hy_max,y);
                }
            }
            float h_w = hx_max - hx_min;
            float h_h = hy_max - hy_min;

            if (h_w > pattern_w * 0.7f && h_h > pattern_h * 0.7f &&
                h_w < target_w          && h_h < target_h) {
                // Intensity-weighted centroid with canonical ex/ey
                float sw=0.0f, swx=0.0f, swy=0.0f;
                for (const auto& pt : plane_cloud->points) {
                    if (pt.intensity > config_.intensity_threshold) {
                        Eigen::Vector3f p = pt.getVector3fMap() - mean_pt;
                        float iw = pt.intensity * pt.intensity;
                        swx += iw * p.dot(ex);
                        swy += iw * p.dot(ey);
                        sw  += iw;
                    }
                }
                center = mean_pt + (swx / sw) * ex + (swy / sw) * ey;
                refined = true;
            }
        }

        if (!refined) {
            // Recompute bbox with canonical ex/ey for a consistent fallback
            float xmn=1e6,xmx=-1e6,ymn=1e6,ymx=-1e6;
            for (const auto& pt : plane_cloud->points) {
                Eigen::Vector3f p = pt.getVector3fMap() - mean_pt;
                xmn=std::min(xmn,p.dot(ex)); xmx=std::max(xmx,p.dot(ex));
                ymn=std::min(ymn,p.dot(ey)); ymx=std::max(ymx,p.dot(ey));
            }
            center = mean_pt + ((xmn+xmx)/2.0f)*ex + ((ymn+ymx)/2.0f)*ey;
        }

        // --- Step 9: fill board and generate corners ---
        board.found  = true;
        board.ex     = ex;
        board.ey     = ey;
        board.normal = normal;
        board.center = center;

        for (int i = 0; i < config_.board_height; ++i) {
            for (int j = 0; j < config_.board_width; ++j) {
                float rx = (j - (config_.board_width  - 1) / 2.0f) * config_.square_size;
                float ry = (i - (config_.board_height - 1) / 2.0f) * config_.square_size;
                Eigen::Vector3f p = center + rx * ex + ry * ey;
                board.internal_corners.push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
            }
        }

        if (!debug_prefix.empty()) {
            try {
                fs::create_directories("debug");
                pcl::io::savePCDFileBinary("debug/" + debug_prefix + "_lidar_board.pcd", *plane_cloud);
            } catch (const std::exception& e) {
                RCLCPP_WARN(rclcpp::get_logger("lidar_camera_calibration"),
                            "Failed to save debug PCD: %s", e.what());
            }
        }

        return board;
    }

    return board;
}

bool Calibrator::solveExtrinsics(const std::vector<std::vector<cv::Point2f>>& all_img,
                               const std::vector<LidarBoard>& all_lidar) {
    frame_params_.assign(all_img.size(), {0.0, 0.0, 0.0, 0.0});
    if (all_img.empty()) return false;

    struct SnapshotResult {
        size_t f_idx;
        int orient;
        cv::Mat r, t;
        double err;
    };
    std::vector<SnapshotResult> results;

    // 1. Independent PnP for every snapshot and orientation
    for (size_t f = 0; f < all_img.size(); ++f) {
        for (int orient = 0; orient < 4; ++orient) {
            std::vector<cv::Point3f> obj;
            for (int i = 0; i < config_.board_height; ++i) {
                for (int j = 0; j < config_.board_width; ++j) {
                    int jj = (orient & 1) ? (config_.board_width - 1 - j) : j;
                    int ii = (orient & 2) ? (config_.board_height - 1 - i) : i;
                    obj.push_back(cv::Point3f(all_lidar[f].internal_corners[ii * config_.board_width + jj].x,
                                             all_lidar[f].internal_corners[ii * config_.board_width + jj].y,
                                             all_lidar[f].internal_corners[ii * config_.board_width + jj].z));
                }
            }
            cv::Mat r, t;
            if (cv::solvePnP(obj, all_img[f], config_.K, config_.D, r, t)) {
                std::vector<cv::Point2f> proj; cv::projectPoints(obj, r, t, config_.K, config_.D, proj);
                double err = 0; for (size_t k = 0; k < proj.size(); ++k) err += cv::norm(proj[k] - all_img[f][k]);
                if ((err/proj.size()) < config_.pnp_max_reprojection_error) results.push_back({f, orient, r, t, err/proj.size()});
            }
        }
    }

    if (results.empty()) return false;

    // 2. Snapshot RANSAC: Find the most consistent global (R, t)
    std::mt19937 rng(42);
    int best_inliers = -1;
    cv::Mat best_R, best_T;
    std::vector<int> best_frame_orients(all_img.size(), -1);

    for (int iter = 0; iter < config_.ransac_pose_iterations; ++iter) {
        std::uniform_int_distribution<int> dist(0, results.size() - 1);
        auto const& sample = results[dist(rng)];
        
        int inliers = 0;
        std::vector<int> current_orients(all_img.size(), -1);
        for (size_t f = 0; f < all_img.size(); ++f) {
            double min_f_err = 1e10; int best_f_o = -1;
            for (const auto& res : results) {
                if (res.f_idx != f) continue;
                // Check if this result matches the sample's pose
                double d_rot = cv::norm(res.r - sample.r);
                double d_trans = cv::norm(res.t - sample.t);
                if (d_rot < config_.ransac_pose_rotation_threshold && d_trans < config_.ransac_pose_translation_threshold) {
                    if (res.err < min_f_err) { min_f_err = res.err; best_f_o = res.orient; }
                }
            }
            if (best_f_o != -1) { inliers++; current_orients[f] = best_f_o; }
        }

        if (inliers > best_inliers) {
            best_inliers = inliers;
            best_R = sample.r.clone(); best_T = sample.t.clone();
            best_frame_orients = current_orients;
        }
    }

    RCLCPP_INFO(rclcpp::get_logger("lidar_camera_calibration"), "Snapshot RANSAC: Found %d consistent frames.", best_inliers);
    if (best_inliers < config_.ransac_pose_min_inliers) return false;

    // 3. Final Ceres Solve with inliers
    std::vector<size_t> inlier_indices;
    std::vector<cv::Point2f> all_img_pts;
    std::vector<cv::Point3f> all_obj_pts;

    for (size_t f = 0; f < all_img.size(); ++f) {
        if (best_frame_orients[f] == -1) continue;
        inlier_indices.push_back(f);
        for (int r = 0; r < config_.board_height; ++r) {
            for (int c = 0; c < config_.board_width; ++c) {
                int jj = (best_frame_orients[f] & 1) ? (config_.board_width - 1 - c) : c;
                int ii = (best_frame_orients[f] & 2) ? (config_.board_height - 1 - r) : r;
                all_img_pts.push_back(all_img[f][r * config_.board_width + c]);
                all_obj_pts.push_back(cv::Point3f(all_lidar[f].internal_corners[ii * config_.board_width + jj].x,
                                                all_lidar[f].internal_corners[ii * config_.board_width + jj].y,
                                                all_lidar[f].internal_corners[ii * config_.board_width + jj].z));
            }
        }
    }

    cv::Mat rv = best_R.clone(), tv = best_T.clone();
    cv::solvePnP(all_obj_pts, all_img_pts, config_.K, config_.D, rv, tv,true,cv::SOLVEPNP_ITERATIVE);

    for(int i=0; i<3; ++i) { rotation_aa_[i] = rv.at<double>(i); translation_[i] = tv.at<double>(i); }

    ceres::Problem problem;
    for (size_t f : inlier_indices) {
        for (int r = 0; r < config_.board_height; ++r) {
            for (int c = 0; c < config_.board_width; ++c) {
                int jj = (best_frame_orients[f] & 1) ? (config_.board_width - 1 - c) : c;
                int ii = (best_frame_orients[f] & 2) ? (config_.board_height - 1 - r) : r;
                float rx = (jj - (config_.board_width - 1) / 2.0f) * config_.square_size;
                float ry = (ii - (config_.board_height - 1) / 2.0f) * config_.square_size;
                problem.AddResidualBlock(
                    new ceres::AutoDiffCostFunction<ReprojectionCost, 2, 3, 3, 4>(
                        new ReprojectionCost(all_img[f][r * config_.board_width + c].x, 
                                            all_img[f][r * config_.board_width + c].y, 
                                            rx, ry, all_lidar[f].center, config_.K, config_.D, 
                                            all_lidar[f].ex, all_lidar[f].ey, all_lidar[f].normal)),
                    new ceres::HuberLoss(1.0), rotation_aa_, translation_, frame_params_[f].data());
            }
        }
        problem.AddResidualBlock(new ceres::AutoDiffCostFunction<OffsetRegularization, 4, 4>(new OffsetRegularization(100.0)),nullptr, frame_params_[f].data());

        for(int k=0; k<2; ++k) {
            problem.SetParameterLowerBound(frame_params_[f].data(), k, -0.30);
            problem.SetParameterUpperBound(frame_params_[f].data(), k, 0.30);
        }

        problem.SetParameterLowerBound(frame_params_[f].data(), 2, -0.15); 
        problem.SetParameterUpperBound(frame_params_[f].data(), 2, 0.15);
        problem.SetParameterLowerBound(frame_params_[f].data(), 3, -0.26);  // ~-15 gradi
        problem.SetParameterUpperBound(frame_params_[f].data(), 3,  0.26);  //  ~15 gradi
    }

    // Add Horizon Constraint to global rotation
    if (config_.horizon_weight > 0) {
        problem.AddResidualBlock(
            new ceres::AutoDiffCostFunction<HorizonConstraint, 3, 3>(
                new HorizonConstraint(config_.horizon_weight)),
            nullptr, rotation_aa_);
    }

    ceres::Solver::Options opt; opt.linear_solver_type = ceres::DENSE_SCHUR; opt.max_num_iterations = 200;
    opt.num_threads = 8; ceres::Solver::Summary sum; ceres::Solve(opt, &problem, &sum);

    cv::Rodrigues(cv::Mat(3,1,CV_64F,rotation_aa_), R_);
    t_ = cv::Mat(3,1,CV_64F,translation_).clone();

    best_frame_orients_ = best_frame_orients;  

    return true;
}


void Calibrator::projectPointsDebug(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud,
    cv::Mat& image,
    double frame_rmse,
    const LidarBoard& board)
{
    if (R_.empty() || t_.empty() || !cloud || cloud->empty()) return;

    // --- 1. Project all finite points ---
    std::vector<cv::Point3f> lidar;
    lidar.reserve(cloud->size());
    for (const auto& pt : cloud->points)
        if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z))
            lidar.push_back(cv::Point3f(pt.x, pt.y, pt.z));
    if (lidar.empty()) return;

    cv::Mat rvec;
    cv::Rodrigues(R_, rvec);
    std::vector<cv::Point2f> img_pts;
    cv::projectPoints(lidar, rvec, t_, config_.K, config_.D, img_pts);

    // Precompute depth (Z in camera frame) variables
    const double r20 = R_.at<double>(2,0), r21 = R_.at<double>(2,1),
                 r22 = R_.at<double>(2,2), t2  = t_.at<double>(2);

    // --- 2. Initialize depth buffer and color buffer ---
    cv::Mat depth_buf(image.rows, image.cols, CV_32F,
                      cv::Scalar(std::numeric_limits<float>::max()));
    cv::Mat color_buf(image.rows, image.cols, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::Mat has_point(image.rows, image.cols, CV_8U, cv::Scalar(0));

    // --- 2.1 Pre-fill Z-buffer with solid Chessboard Target quad (resolves parallax occlusion shadow) ---
    if (board.found) {
        double w = config_.board_dimension_width;
        double h = config_.board_dimension_height;
        
        Eigen::Vector3d normal_cam(
            R_.at<double>(0,0)*board.normal.x() + R_.at<double>(0,1)*board.normal.y() + R_.at<double>(0,2)*board.normal.z(),
            R_.at<double>(1,0)*board.normal.x() + R_.at<double>(1,1)*board.normal.y() + R_.at<double>(1,2)*board.normal.z(),
            R_.at<double>(2,0)*board.normal.x() + R_.at<double>(2,1)*board.normal.y() + R_.at<double>(2,2)*board.normal.z()
        );
        Eigen::Vector3d center_cam(
            R_.at<double>(0,0)*board.center.x() + R_.at<double>(0,1)*board.center.y() + R_.at<double>(0,2)*board.center.z() + t_.at<double>(0),
            R_.at<double>(1,0)*board.center.x() + R_.at<double>(1,1)*board.center.y() + R_.at<double>(1,2)*board.center.z() + t_.at<double>(1),
            R_.at<double>(2,0)*board.center.x() + R_.at<double>(2,1)*board.center.y() + R_.at<double>(2,2)*board.center.z() + t_.at<double>(2)
        );
        
        double D_plane = normal_cam.dot(center_cam);
        
        std::vector<cv::Point3f> corners_cam_3d;
        std::vector<std::array<double, 2>> offsets = {
            {-w/2.0,  h/2.0}, // TL
            { w/2.0,  h/2.0}, // TR
            { w/2.0, -h/2.0}, // BR
            {-w/2.0, -h/2.0}  // BL
        };
        for (const auto& offset : offsets) {
            Eigen::Vector3f p_l = board.center + static_cast<float>(offset[0]) * board.ex + static_cast<float>(offset[1]) * board.ey;
            Eigen::Vector3d p_c(
                R_.at<double>(0,0)*p_l.x() + R_.at<double>(0,1)*p_l.y() + R_.at<double>(0,2)*p_l.z() + t_.at<double>(0),
                R_.at<double>(1,0)*p_l.x() + R_.at<double>(1,1)*p_l.y() + R_.at<double>(1,2)*p_l.z() + t_.at<double>(1),
                R_.at<double>(2,0)*p_l.x() + R_.at<double>(2,1)*p_l.y() + R_.at<double>(2,2)*p_l.z() + t_.at<double>(2)
            );
            corners_cam_3d.push_back(cv::Point3f(p_c.x(), p_c.y(), p_c.z()));
        }
        
        std::vector<cv::Point2f> corners_2d;
        cv::Mat rvec_zero = cv::Mat::zeros(3, 1, CV_64F);
        cv::Mat tvec_zero = cv::Mat::zeros(3, 1, CV_64F);
        cv::projectPoints(corners_cam_3d, rvec_zero, tvec_zero, config_.K, config_.D, corners_2d);
        
        float min_u = image.cols, max_u = 0;
        float min_v = image.rows, max_v = 0;
        for (const auto& pt : corners_2d) {
            min_u = std::min(min_u, pt.x);
            max_u = std::max(max_u, pt.x);
            min_v = std::min(min_v, pt.y);
            max_v = std::max(max_v, pt.y);
        }
        
        int u0 = std::max(0, static_cast<int>(std::floor(min_u)));
        int u1 = std::min(image.cols - 1, static_cast<int>(std::ceil(max_u)));
        int v0 = std::max(0, static_cast<int>(std::floor(min_v)));
        int v1 = std::min(image.rows - 1, static_cast<int>(std::ceil(max_v)));
        
        double fx = config_.K.at<double>(0,0);
        double fy = config_.K.at<double>(1,1);
        double cx = config_.K.at<double>(0,2);
        double cy = config_.K.at<double>(1,2);
        
        for (int pv = v0; pv <= v1; ++pv) {
            for (int pu = u0; pu <= u1; ++pu) {
                double dist = cv::pointPolygonTest(corners_2d, cv::Point2f(pu, pv), false);
                if (dist >= 0) {
                    double dx = (pu - cx) / fx;
                    double dy = (pv - cy) / fy;
                    double denom = normal_cam[0]*dx + normal_cam[1]*dy + normal_cam[2];
                    if (std::abs(denom) > 1e-4) {
                        double z_plane = D_plane / denom;
                        if (z_plane > 0.1) {
                            // Pre-fill Z-buffer with depth + 0.05m tolerance to allow actual lidar board hits to pass
                            depth_buf.at<float>(pv, pu) = static_cast<float>(z_plane + 0.05);
                        }
                    }
                }
            }
        }
    }

    float d_min = std::numeric_limits<float>::max(), d_max = 0.0f;

    // First sub-pass: find global depth range for colormap normalization
    for (size_t i = 0; i < lidar.size(); ++i) {
        float depth = (float)(r20*lidar[i].x + r21*lidar[i].y + r22*lidar[i].z + t2);
        if (depth <= 0.2f || depth > 30.0f) continue; // ignore extreme range or behind points
        int u = (int)img_pts[i].x, v = (int)img_pts[i].y;
        if (u < 0 || u >= image.cols || v < 0 || v >= image.rows) continue;
        d_min = std::min(d_min, depth);
        d_max = std::max(d_max, depth);
    }
    if (d_max <= d_min) d_max = d_min + 1.0f;

    // --- 3. Rasterize LiDAR points with constant size ---
    const int radius = 1;

    for (size_t i = 0; i < lidar.size(); ++i) {
        float depth = (float)(r20*lidar[i].x + r21*lidar[i].y + r22*lidar[i].z + t2);
        if (depth <= 0.2f || depth > 30.0f) continue;
        int u = (int)img_pts[i].x, v = (int)img_pts[i].y;
        if (u < 0 || u >= image.cols || v < 0 || v >= image.rows) continue;

        // Compute color
        float t = (depth - d_min) / (d_max - d_min);
        t = std::max(0.0f, std::min(1.0f, t));
        uchar cr = (uchar)(255 * std::max(0.0f, std::min(1.0f, 1.5f - std::abs(4.0f*t - 3.0f))));
        uchar cg = (uchar)(255 * std::max(0.0f, std::min(1.0f, 1.5f - std::abs(4.0f*t - 2.0f))));
        uchar cb = (uchar)(255 * std::max(0.0f, std::min(1.0f, 1.5f - std::abs(4.0f*t - 1.0f))));

        // Z-buffered stamping loop
        for (int dv = -radius; dv <= radius; ++dv) {
            for (int du = -radius; du <= radius; ++du) {
                if (du*du + dv*dv > radius*radius) continue;
                int pu = u + du, pv = v + dv;
                if (pu < 0 || pu >= image.cols || pv < 0 || pv >= image.rows) continue;
                if (depth < depth_buf.at<float>(pv, pu)) {
                    depth_buf.at<float>(pv, pu) = depth;
                    color_buf.at<cv::Vec3b>(pv, pu) = cv::Vec3b(cb, cg, cr);
                    has_point.at<uchar>(pv, pu) = 1;
                }
            }
        }
    }

    // --- 4. Alpha Blending (Semi-transparent points so chess corner lines remain visible underneath) ---
    const double alpha = 0.65; // 65% points, 35% original image
    for (int v = 0; v < image.rows; ++v) {
        for (int u = 0; u < image.cols; ++u) {
            if (has_point.at<uchar>(v, u)) {
                cv::Vec3b img_col = image.at<cv::Vec3b>(v, u);
                cv::Vec3b pt_col = color_buf.at<cv::Vec3b>(v, u);
                image.at<cv::Vec3b>(v, u) = cv::Vec3b(
                    static_cast<uchar>(alpha * pt_col[0] + (1.0 - alpha) * img_col[0]),
                    static_cast<uchar>(alpha * pt_col[1] + (1.0 - alpha) * img_col[1]),
                    static_cast<uchar>(alpha * pt_col[2] + (1.0 - alpha) * img_col[2])
                );
            }
        }
    }

    // --- 5. Annotate RMSE ---
    if (frame_rmse >= 0.0) {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "RMSE: %.2f px", frame_rmse);
        cv::putText(image, buf, cv::Point(12, 32),
                    cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0,0,0),    4, cv::LINE_AA);
        cv::putText(image, buf, cv::Point(12, 32),
                    cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0,255,255), 2, cv::LINE_AA);
    }
}

CalibrationMetrics Calibrator::computeMetrics(
    const std::vector<std::vector<cv::Point2f>>& image_points,
    const std::vector<LidarBoard>& all_lidar)
{
    CalibrationMetrics metrics = {0.0, 0.0, 0, {}};
    if (R_.empty() || t_.empty()) return metrics;

    cv::Mat rvec;
    cv::Rodrigues(R_, rvec);
    double total_err = 0.0;
    int    total_pts = 0;

    for (size_t f = 0; f < image_points.size(); ++f) {
        // Skip frames not used by the solver or with wrong corner count
        if (f >= best_frame_orients_.size())          continue;
        if (best_frame_orients_[f] == -1)             continue;
        if (image_points[f].size() !=
            (size_t)(config_.board_width * config_.board_height)) continue;

        const int orient = best_frame_orients_[f];
        const float dx = frame_params_[f][0], dy = frame_params_[f][1];
        const float dz = frame_params_[f][2], da = frame_params_[f][3];
        const float ca = std::cos(da), sa = std::sin(da);

        std::vector<cv::Point3f> obj;
        obj.reserve(config_.board_width * config_.board_height);

        for (int r = 0; r < config_.board_height; ++r) {
            for (int c = 0; c < config_.board_width; ++c) {
                int jj = (orient & 1) ? (config_.board_width  - 1 - c) : c;
                int ii = (orient & 2) ? (config_.board_height - 1 - r) : r;
                float rx = (jj - (config_.board_width  - 1) / 2.0f) * config_.square_size;
                float ry = (ii - (config_.board_height - 1) / 2.0f) * config_.square_size;
                float lx = rx * ca - ry * sa + dx;
                float ly = rx * sa + ry * ca + dy;
                Eigen::Vector3f p = all_lidar[f].center
                                  + lx * all_lidar[f].ex
                                  + ly * all_lidar[f].ey
                                  + dz * all_lidar[f].normal;
                obj.push_back(cv::Point3f(p.x(), p.y(), p.z()));
            }
        }

        std::vector<cv::Point2f> proj;
        cv::projectPoints(obj, rvec, t_, config_.K, config_.D, proj);

        double frame_err = 0.0;
        for (size_t k = 0; k < obj.size(); ++k) {
            double ex = proj[k].x - image_points[f][k].x;
            double ey = proj[k].y - image_points[f][k].y;
            frame_err += ex * ex + ey * ey;
        }
        double frame_rmse = std::sqrt(frame_err / obj.size());

        total_err += frame_err;
        total_pts += (int)obj.size();
        metrics.max_error_pixels = std::max(metrics.max_error_pixels, frame_rmse);
        metrics.per_frame_rmse.push_back(frame_rmse);
        metrics.successful_frames++;
    }

    if (total_pts > 0)
        metrics.rmse_pixels = std::sqrt(total_err / total_pts);

    return metrics;
}


void Calibrator::saveResults(const std::string& path, const CalibrationMetrics& metrics) {
    std::ofstream ofs(path);
    if (!ofs.is_open()) return;

    ofs << "extrinsic_calibration:\n";
    ofs << "  rotation_matrix: [" 
        << R_.at<double>(0,0) << ", " << R_.at<double>(0,1) << ", " << R_.at<double>(0,2) << ", "
        << R_.at<double>(1,0) << ", " << R_.at<double>(1,1) << ", " << R_.at<double>(1,2) << ", "
        << R_.at<double>(2,0) << ", " << R_.at<double>(2,1) << ", " << R_.at<double>(2,2) << "]\n";

    ofs << "  translation_vector: [" 
        << t_.at<double>(0) << ", " << t_.at<double>(1) << ", " << t_.at<double>(2) << "]\n";

    cv::Mat rvec; cv::Rodrigues(R_, rvec);
    ofs << "  rodrigues_vector: [" 
        << rvec.at<double>(0) << ", " << rvec.at<double>(1) << ", " << rvec.at<double>(2) << "]\n";

    ofs << "metrics:\n";
    ofs << "  rmse_px: " << metrics.rmse_pixels << "\n";
    ofs << "  max_err_px: " << metrics.max_error_pixels << "\n";
    ofs << "  frames_used: " << metrics.successful_frames << "\n";

    ofs.close();
}

