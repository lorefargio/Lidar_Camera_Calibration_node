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

struct HorizonConstraint {
    HorizonConstraint(double weight) : weight_(weight) {}
    template <typename T>
    bool operator()(const T* const camera_rotation, T* residuals) const {
        // camera_rotation is Angle-Axis LiDAR -> Camera
        T R[9];
        ceres::AngleAxisToRotationMatrix(camera_rotation, R);
        
        // Mechanically Level Mounting Constraint:
        // LiDAR Z+ (Up) MUST map to Camera Y- (Up).
        // This enforces both Zero Roll (tilt) and Zero Pitch (look up/down).
        
        // In column-major 3x3 R, Row 1 (Camera Y axis) is R[1], R[4], R[7].
        // Target is [0, 0, -1] because Camera Y (Down) = -LiDAR Z (Up).
        
        residuals[0] = T(weight_) * (R[6] - T(0.0));  // R[1,0]: LiDAR X component of Cam Y
        residuals[1] = T(weight_) * (R[7] - T(-1.0));  // R[1,1]: LiDAR Y component of Cam Y
        residuals[2] = T(weight_) * (R[8] - T(0.0)); // R[1,2]: LiDAR Z component of Cam Y
        
        return true;
    }
    double weight_;
};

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

    pcl::PointCloud<pcl::PointXYZI>::Ptr processed(new pcl::PointCloud<pcl::PointXYZI>);
    for (const auto &pt : cloud->points) {
        if (std::isfinite(pt.x) && pt.y > config_.roi_y_min && pt.y < config_.roi_y_max && 
            pt.x > config_.roi_x_min && pt.x < config_.roi_x_max &&
            pt.z > config_.roi_z_min && pt.z < config_.roi_z_max && 
            pt.intensity > config_.intensity_segmentation_threshold) {
            processed->push_back(pt);
        }
    }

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

    float target_w = std::max(config_.board_dimension_width, config_.board_dimension_height);
    float target_h = std::min(config_.board_dimension_width, config_.board_dimension_height);

    for (const auto& indices : clusters) {
        pcl::PointCloud<pcl::PointXYZI>::Ptr cluster(new pcl::PointCloud<pcl::PointXYZI>);
        for (const auto& idx : indices.indices) cluster->push_back(processed->points[idx]);

        pcl::SACSegmentation<pcl::PointXYZI> seg;
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
        pcl::ModelCoefficients::Ptr coeffs(new pcl::ModelCoefficients);
        seg.setOptimizeCoefficients(true);
        seg.setModelType(pcl::SACMODEL_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setDistanceThreshold(0.03);
        seg.setInputCloud(cluster);
        seg.segment(*inliers, *coeffs);
        
        if (inliers->indices.size() < 20) continue;

        pcl::PointCloud<pcl::PointXYZI>::Ptr plane_cloud(new pcl::PointCloud<pcl::PointXYZI>);
        pcl::ExtractIndices<pcl::PointXYZI> extract;
        extract.setInputCloud(cluster);
        extract.setIndices(inliers);
        extract.filter(*plane_cloud);

        Eigen::Vector3f normal(coeffs->values[0], coeffs->values[1], coeffs->values[2]);
        if (normal.dot(Eigen::Vector3f::UnitY()) < 0.0) normal = -normal;

        pcl::PCA<pcl::PointXYZI> pca;
        pca.setInputCloud(plane_cloud);
        Eigen::Matrix3f ev = pca.getEigenVectors();
        Eigen::Vector3f ex = ev.col(0);
        ex = (ex - ex.dot(normal) * normal).normalized();
        Eigen::Vector3f ey = normal.cross(ex).normalized();
        Eigen::Vector3f mean = pca.getMean().head<3>();

        float x_min = 1e6, x_max = -1e6, y_min = 1e6, y_max = -1e6;
        float h_x_min = 1e6, h_x_max = -1e6, h_y_min = 1e6, h_y_max = -1e6;
        int high_count = 0;

        for (const auto& pt : plane_cloud->points) {
            Eigen::Vector3f p = pt.getVector3fMap() - mean;
            float x = p.dot(ex), y = p.dot(ey);
            x_min = std::min(x_min, x); x_max = std::max(x_max, x);
            y_min = std::min(y_min, y); y_max = std::max(y_max, y);

            if (pt.intensity > config_.intensity_threshold) {
                h_x_min = std::min(h_x_min, x); h_x_max = std::max(h_x_max, x);
                h_y_min = std::min(h_y_min, y); h_y_max = std::max(h_y_max, y);
                high_count++;
            }
        }

        float w = x_max - x_min, h = y_max - y_min;
        Eigen::Vector3f center;

        // More robust center selection: the high-intensity pattern is more reliable than the physical board edges
        bool refined = false;
        if (config_.use_intensity_refinement && high_count > 20) {
            float h_w = h_x_max - h_x_min;
            float h_h = h_y_max - h_y_min;
            float pattern_w = (config_.board_width - 1) * config_.square_size;
            float pattern_h = (config_.board_height - 1) * config_.square_size;
            
            // The high intensity points should roughly match the internal pattern size
            if (h_w > pattern_w * 0.7 && h_h > pattern_h * 0.7 && h_w < target_w && h_h < target_h) {
                center = mean + ((h_x_min + h_x_max)/2.0f) * ex + ((h_y_min + h_y_max)/2.0f) * ey;
                refined = true;
            }
        }
        
        if (!refined) {
            center = mean + ((x_min + x_max)/2.0f) * ex + ((y_min + y_max)/2.0f) * ey;
        }

        if (w < h) { std::swap(w, h); std::swap(ex, ey); }

        // Tighten tolerance: 0.40 was too loose, 0.20 is safer for a known calibration board
        if (std::abs(w - target_w) < target_w * 0.10 && std::abs(h - target_h) < target_h * 0.10) {
            board.found = true;
            // Ensure orientation is consistent relative to the gravity vector (Z) or LiDAR X
            if (ex.dot(Eigen::Vector3f::UnitX()) < 0.0f) ex = -ex;
            ey = normal.cross(ex).normalized();
            if (ey.dot(Eigen::Vector3f::UnitZ()) < 0.0f) ey = -ey;
            ex = ey.cross(normal).normalized();
            
            board.ex = ex; board.ey = ey; board.normal = normal; board.center = center;
            
            for (int i = 0; i < config_.board_height; ++i) {
                for (int j = 0; j < config_.board_width; ++j) {
                    float rx = (j - (config_.board_width - 1) / 2.0f) * config_.square_size;
                    float ry = (i - (config_.board_height - 1) / 2.0f) * config_.square_size;
                    Eigen::Vector3f p = board.center + rx * ex + ry * ey;
                    board.internal_corners.push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
                }
            }
            if (!debug_prefix.empty()) pcl::io::savePCDFileBinary("debug/" + debug_prefix + "_lidar_board.pcd", *plane_cloud);
            return board;
        }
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
                if ((err/proj.size()) < 15.0) results.push_back({f, orient, r, t, err/proj.size()});
            }
        }
    }

    if (results.empty()) return false;

    // 2. Snapshot RANSAC: Find the most consistent global (R, t)
    std::mt19937 rng(42);
    int best_inliers = -1;
    cv::Mat best_R, best_T;
    std::vector<int> best_frame_orients(all_img.size(), -1);

    for (int iter = 0; iter < 500; ++iter) {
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
                if (d_rot < 0.3 && d_trans < 0.3) {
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

    std::cout << "[INFO] Snapshot RANSAC: Found " << best_inliers << " consistent frames." << std::endl;
    if (best_inliers < 3) return false;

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

    cv::Mat rv, tv; cv::solvePnP(all_obj_pts, all_img_pts, config_.K, config_.D, rv, tv);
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
        problem.AddResidualBlock(new ceres::AutoDiffCostFunction<OffsetRegularization, 4, 4>(new OffsetRegularization(100.0)),
                                 nullptr, frame_params_[f].data());
        for(int k=0; k<2; ++k) {
            problem.SetParameterLowerBound(frame_params_[f].data(), k, -0.30);
            problem.SetParameterUpperBound(frame_params_[f].data(), k, 0.30);
        }
        problem.SetParameterLowerBound(frame_params_[f].data(), 2, -0.15); 
        problem.SetParameterUpperBound(frame_params_[f].data(), 2, 0.15);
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
    return true;
}


void Calibrator::projectPoints(const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, cv::Mat& image) {
    if (R_.empty() || t_.empty()) return;
    
    std::vector<cv::Point3f> lidar; 
    for (const auto& pt : cloud->points) {
        if (pt.x > config_.roi_x_min && pt.x < config_.roi_x_max &&
            pt.y > config_.roi_y_min && pt.y < config_.roi_y_max &&
            pt.z > config_.roi_z_min && pt.z < config_.roi_z_max) {
            lidar.push_back(cv::Point3f(pt.x, pt.y, pt.z));
        }
    }

    if (lidar.empty()) return;

    std::vector<cv::Point2f> img_pts; 
    cv::Mat rvec; cv::Rodrigues(R_, rvec);
    cv::projectPoints(lidar, rvec, t_, config_.K, config_.D, img_pts);
    
    for (size_t i = 0; i < lidar.size(); ++i) {
        cv::Mat P_c = R_ * (cv::Mat_<double>(3, 1) << lidar[i].x, lidar[i].y, lidar[i].z) + t_;
        if (P_c.at<double>(2) <= 0) continue;
        
        int u = (int)img_pts[i].x, v = (int)img_pts[i].y;
        if (u >= 0 && u < image.cols && v >= 0 && v < image.rows) {
            float d = cv::norm(P_c);
            // Color mapping: Near (Green) -> Far (Blue)
            int g = std::max(0, (int)(255 - d * 40));
            int b = std::min(255, (int)(d * 40));
            cv::circle(image, cv::Point(u, v), 2, cv::Scalar(0, g, b), -1);
        }
    }
}

void Calibrator::projectPointsDebug(const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, cv::Mat& image, double frame_rmse) {
    if (R_.empty() || t_.empty() || !cloud || cloud->empty()) return;

    // Collect ALL finite points — no ROI filter, we want the full cloud on the image
    std::vector<cv::Point3f> lidar;
    std::vector<float> intensities;
    for (const auto& pt : cloud->points) {
        if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)) {
            lidar.push_back(cv::Point3f(pt.x, pt.y, pt.z));
            intensities.push_back(pt.intensity);
        }
    }
    if (lidar.empty()) return;

    cv::Mat rvec;
    cv::Rodrigues(R_, rvec);
    std::vector<cv::Point2f> img_pts;
    cv::projectPoints(lidar, rvec, t_, config_.K, config_.D, img_pts);

    // Compute depth range for normalisation (only points that project into the image)
    float d_min = 1e6f, d_max = 0.0f;
    for (size_t i = 0; i < lidar.size(); ++i) {
        cv::Mat P_c = R_ * (cv::Mat_<double>(3,1) << lidar[i].x, lidar[i].y, lidar[i].z) + t_;
        float depth = (float)P_c.at<double>(2);
        int u = (int)img_pts[i].x, v = (int)img_pts[i].y;
        if (depth > 0 && u >= 0 && u < image.cols && v >= 0 && v < image.rows) {
            d_min = std::min(d_min, depth);
            d_max = std::max(d_max, depth);
        }
    }
    if (d_max <= d_min) d_max = d_min + 1.0f;

    // Draw projected points with jet colormap (near=red, far=blue)
    for (size_t i = 0; i < lidar.size(); ++i) {
        cv::Mat P_c = R_ * (cv::Mat_<double>(3,1) << lidar[i].x, lidar[i].y, lidar[i].z) + t_;
        if (P_c.at<double>(2) <= 0) continue;
        int u = (int)img_pts[i].x, v = (int)img_pts[i].y;
        if (u < 0 || u >= image.cols || v < 0 || v >= image.rows) continue;

        // Normalise depth 0..1
        float t = ((float)P_c.at<double>(2) - d_min) / (d_max - d_min);
        t = std::max(0.0f, std::min(1.0f, t));

        // Jet: 0=blue, 0.5=green, 1=red
        int r = (int)(255 * std::max(0.0f, std::min(1.0f,  1.5f - std::abs(4.0f*t - 3.0f))));
        int g = (int)(255 * std::max(0.0f, std::min(1.0f,  1.5f - std::abs(4.0f*t - 2.0f))));
        int b = (int)(255 * std::max(0.0f, std::min(1.0f,  1.5f - std::abs(4.0f*t - 1.0f))));

        cv::circle(image, cv::Point(u, v), 1.0, cv::Scalar(b, g, r), -1);
    }

    // Annotate with per-frame RMSE in the top-left corner
    if (frame_rmse >= 0.0) {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "RMSE: %.2f px", frame_rmse);
        cv::putText(image, buf, cv::Point(12, 32),
                    cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0,0,0), 4, cv::LINE_AA);   // shadow
        cv::putText(image, buf, cv::Point(12, 32),
                    cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0,255,255), 2, cv::LINE_AA); // text
    }
}


CalibrationMetrics Calibrator::computeMetrics(const std::vector<std::vector<cv::Point2f>>& image_points,
                                            const std::vector<LidarBoard>& all_lidar) {
    CalibrationMetrics metrics = {0.0, 0.0, 0, {}};
    double total_err = 0; int total_pts = 0; cv::Mat rvec; cv::Rodrigues(R_, rvec);
    for (size_t f = 0; f < image_points.size(); ++f) {
        if (image_points[f].size() != (size_t)(config_.board_width * config_.board_height)) continue;
        
        // Find best orientation for metrics locally (RANSAC might have picked one, but let's be safe)
        double best_f_rmse = 1e10;
        std::vector<cv::Point3f> best_f_obj;

        for(int orient=0; orient<4; ++orient) {
            std::vector<cv::Point3f> obj;
            float dx = frame_params_[f][0], dy = frame_params_[f][1], dz = frame_params_[f][2], da = frame_params_[f][3];
            float ca = std::cos(da), sa = std::sin(da);
            for (int r = 0; r < config_.board_height; ++r) {
                for (int c = 0; c < config_.board_width; ++c) {
                    int jj = (orient & 1) ? (config_.board_width - 1 - c) : c;
                    int ii = (orient & 2) ? (config_.board_height - 1 - r) : r;
                    float rx = (jj - (config_.board_width - 1) / 2.0f) * config_.square_size;
                    float ry = (ii - (config_.board_height - 1) / 2.0f) * config_.square_size;
                    float lx = rx * ca - ry * sa + dx, ly = rx * sa + ry * ca + dy;
                    Eigen::Vector3f p = all_lidar[f].center + lx * all_lidar[f].ex + ly * all_lidar[f].ey + dz * all_lidar[f].normal;
                    obj.push_back(cv::Point3f(p.x(), p.y(), p.z()));
                }
            }
            std::vector<cv::Point2f> proj; cv::projectPoints(obj, rvec, t_, config_.K, config_.D, proj);
            double e = 0; for(size_t k=0; k<obj.size(); ++k) e += std::pow(proj[k].x-image_points[f][k].x, 2) + std::pow(proj[k].y-image_points[f][k].y, 2);
            e = std::sqrt(e/obj.size());
            if(e < best_f_rmse) { best_f_rmse = e; best_f_obj = obj; }
        }

        if (best_f_rmse < 20.0) {
            total_err += (best_f_rmse * best_f_rmse * best_f_obj.size());
            metrics.max_error_pixels = std::max(metrics.max_error_pixels, best_f_rmse);
            total_pts += best_f_obj.size();
            metrics.per_frame_rmse.push_back(best_f_rmse);
            metrics.successful_frames++;
        }
    }
    if (total_pts > 0) metrics.rmse_pixels = std::sqrt(total_err / total_pts);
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

