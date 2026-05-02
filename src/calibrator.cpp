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

namespace fs = std::filesystem;

struct OffsetRegularization {
    OffsetRegularization(double weight) : weight_(weight) {}
    template <typename T>
    bool operator()(const T* const params, T* residuals) const {
        residuals[0] = T(weight_) * params[0]; // dx
        residuals[1] = T(weight_) * params[1]; // dy
        residuals[2] = T(weight_) * params[2]; // dz
        residuals[3] = T(weight_) * params[3] * T(5.0); // da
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
            pt.intensity > config_.intensity_threshold) {
            processed->push_back(pt);
        }
    }

    if (processed->size() < 10) return board;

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
        seg.setDistanceThreshold(0.02);
        seg.setInputCloud(cluster);
        seg.segment(*inliers, *coeffs);
        
        if (inliers->indices.size() < 20) continue;

        pcl::PointCloud<pcl::PointXYZI>::Ptr plane_cloud(new pcl::PointCloud<pcl::PointXYZI>);
        pcl::ExtractIndices<pcl::PointXYZI> extract;
        extract.setInputCloud(cluster);
        extract.setIndices(inliers);
        extract.filter(*plane_cloud);

        Eigen::Vector3f normal(coeffs->values[0], coeffs->values[1], coeffs->values[2]);
        if (normal.dot(Eigen::Vector3f::UnitY()) < 0) normal = -normal;

        pcl::PCA<pcl::PointXYZI> pca;
        pca.setInputCloud(plane_cloud);
        Eigen::Matrix3f ev = pca.getEigenVectors();
        Eigen::Vector3f ex = ev.col(0);
        ex = (ex - ex.dot(normal) * normal).normalized();
        Eigen::Vector3f ey = normal.cross(ex).normalized();
        Eigen::Vector3f mean = pca.getMean().head<3>();

        float x_min = 1e6, x_max = -1e6, y_min = 1e6, y_max = -1e6;
        for (const auto& pt : plane_cloud->points) {
            Eigen::Vector3f p = pt.getVector3fMap() - mean;
            float x = p.dot(ex), y = p.dot(ey);
            x_min = std::min(x_min, x); x_max = std::max(x_max, x);
            y_min = std::min(y_min, y); y_max = std::max(y_max, y);
        }

        float w = x_max - x_min, h = y_max - y_min;
        Eigen::Vector3f center = mean + ((x_min + x_max)/2.0f) * ex + ((y_min + y_max)/2.0f) * ey;

        if (w < h) { std::swap(w, h); std::swap(ex, ey); }

        // TIGHTER TOLERANCE (20%) to avoid wrong clusters
        if (std::abs(w - target_w) < target_w * 0.20 && std::abs(h - target_h) < target_h * 0.20) {
            board.found = true;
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

void Calibrator::solveExtrinsics(const std::vector<std::vector<cv::Point2f>>& all_img,
                               const std::vector<LidarBoard>& all_lidar) {
    if (all_img.empty()) return;

    std::vector<cv::Mat> rvecs, tvecs;
    std::vector<int> frame_orients;
    std::vector<size_t> candidate_indices;
    std::map<int, int> orient_counts;

    // 1. Initial Individual PnP and consensus
    for (size_t f = 0; f < all_img.size(); ++f) {
        double min_err = 1e10; int best_orient = -1; cv::Mat br, bt;
        for (int orient = 0; orient < 4; ++orient) {
            std::vector<cv::Point3f> test_obj;
            for (int i = 0; i < config_.board_height; ++i) {
                for (int j = 0; j < config_.board_width; ++j) {
                    int jj = (orient & 1) ? (config_.board_width - 1 - j) : j;
                    int ii = (orient & 2) ? (config_.board_height - 1 - i) : i;
                    const auto& p = all_lidar[f].internal_corners[ii * config_.board_width + jj];
                    test_obj.push_back(cv::Point3f(p.x, p.y, p.z));
                }
            }
            cv::Mat r, t;
            if (cv::solvePnP(test_obj, all_img[f], config_.K, config_.D, r, t)) {
                std::vector<cv::Point2f> proj; cv::projectPoints(test_obj, r, t, config_.K, config_.D, proj);
                double err = 0; for (size_t k = 0; k < proj.size(); ++k) err += cv::norm(proj[k] - all_img[f][k]);
                if ((err/proj.size()) < min_err) { min_err = err/proj.size(); best_orient = orient; br = r; bt = t; }
            }
        }
        if (best_orient != -1 && min_err < 10.0) {
            orient_counts[best_orient]++;
            rvecs.push_back(br); tvecs.push_back(bt);
            frame_orients.push_back(best_orient);
            candidate_indices.push_back(f);
        }
    }

    if (candidate_indices.empty()) return;
    consensus_orient_ = 0; int max_c = -1;
    for(auto const& [orient, count] : orient_counts) { if(count > max_c) { max_c = count; consensus_orient_ = orient; } }
    std::cout << "[INFO] Consensus Orientation: " << consensus_orient_ << " (" << max_c << " frames)" << std::endl;

    // 2. Statistical Outlier Rejection (Median filter on translations)
    std::vector<double> txs, tys, tzs;
    for(const auto& t : tvecs) { txs.push_back(t.at<double>(0)); tys.push_back(t.at<double>(1)); tzs.push_back(t.at<double>(2)); }
    auto get_median = [](std::vector<double>& v) {
        std::sort(v.begin(), v.end());
        return v[v.size()/2];
    };
    double med_x = get_median(txs), med_y = get_median(tys), med_z = get_median(tzs);

    std::vector<size_t> final_indices;
    std::vector<cv::Point2f> img_pts_all;
    std::vector<cv::Point3f> obj_pts_all;

    for(size_t i=0; i < candidate_indices.size(); ++i) {
        size_t f = candidate_indices[i];
        if (cv::norm(tvecs[i] - (cv::Mat_<double>(3,1) << med_x, med_y, med_z)) < 0.5) { // 50cm consistency check
            final_indices.push_back(f);
            for (int r = 0; r < config_.board_height; ++r) {
                for (int c = 0; c < config_.board_width; ++c) {
                    int jj = (consensus_orient_ & 1) ? (config_.board_width - 1 - c) : c;
                    int ii = (consensus_orient_ & 2) ? (config_.board_height - 1 - r) : r;
                    img_pts_all.push_back(all_img[f][r * config_.board_width + c]);
                    obj_pts_all.push_back(cv::Point3f(all_lidar[f].internal_corners[ii * config_.board_width + jj].x,
                                                     all_lidar[f].internal_corners[ii * config_.board_width + jj].y,
                                                     all_lidar[f].internal_corners[ii * config_.board_width + jj].z));
                }
            }
        }
    }

    if (final_indices.empty()) return;
    cv::Mat rv, tv; cv::solvePnP(obj_pts_all, img_pts_all, config_.K, config_.D, rv, tv);
    for(int i=0; i<3; ++i) { rotation_aa_[i] = rv.at<double>(i); translation_[i] = tv.at<double>(i); }

    // 3. Ceres Global Solve with STRONG Regularization
    frame_params_.assign(all_img.size(), {0.0, 0.0, 0.0, 0.0});
    ceres::Problem problem;
    for (size_t f_idx : final_indices) {
        for (int r = 0; r < config_.board_height; ++r) {
            for (int c = 0; c < config_.board_width; ++c) {
                int jj = (consensus_orient_ & 1) ? (config_.board_width - 1 - c) : c;
                int ii = (consensus_orient_ & 2) ? (config_.board_height - 1 - r) : r;
                float rx = (jj - (config_.board_width - 1) / 2.0f) * config_.square_size;
                float ry = (ii - (config_.board_height - 1) / 2.0f) * config_.square_size;
                problem.AddResidualBlock(
                    new ceres::AutoDiffCostFunction<ReprojectionCost, 2, 3, 3, 4>(
                        new ReprojectionCost(all_img[f_idx][r * config_.board_width + c].x, 
                                            all_img[f_idx][r * config_.board_width + c].y, 
                                            rx, ry, all_lidar[f_idx].center, config_.K, config_.D, 
                                            all_lidar[f_idx].ex, all_lidar[f_idx].ey, all_lidar[f_idx].normal)),
                    new ceres::HuberLoss(1.0), rotation_aa_, translation_, frame_params_[f_idx].data());
            }
        }
        problem.AddResidualBlock(
            new ceres::AutoDiffCostFunction<OffsetRegularization, 4, 4>(new OffsetRegularization(500.0)),
            nullptr, frame_params_[f_idx].data());
        
        for(int k=0; k<2; ++k) {
            problem.SetParameterLowerBound(frame_params_[f_idx].data(), k, -0.25);
            problem.SetParameterUpperBound(frame_params_[f_idx].data(), k, 0.25);
        }
        problem.SetParameterLowerBound(frame_params_[f_idx].data(), 2, -0.1); 
        problem.SetParameterUpperBound(frame_params_[f_idx].data(), 2, 0.1);
        problem.SetParameterLowerBound(frame_params_[f_idx].data(), 3, -0.2); 
        problem.SetParameterUpperBound(frame_params_[f_idx].data(), 3, 0.2);
    }

    ceres::Solver::Options opt; opt.linear_solver_type = ceres::DENSE_SCHUR; opt.max_num_iterations = 200;
    opt.num_threads = 8; ceres::Solver::Summary sum; ceres::Solve(opt, &problem, &sum);

    cv::Mat final_rv = (cv::Mat_<double>(3,1) << rotation_aa_[0], rotation_aa_[1], rotation_aa_[2]);
    cv::Rodrigues(final_rv, R_);
    t_ = (cv::Mat_<double>(3,1) << translation_[0], translation_[1], translation_[2]);
}

void Calibrator::projectPoints(const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, cv::Mat& image) {
    if (R_.empty() || t_.empty()) return;
    std::vector<cv::Point3f> lidar; for (const auto& pt : cloud->points) lidar.push_back(cv::Point3f(pt.x, pt.y, pt.z));
    std::vector<cv::Point2f> img; cv::Mat rvec; cv::Rodrigues(R_, rvec);
    cv::projectPoints(lidar, rvec, t_, config_.K, config_.D, img);
    for (size_t i = 0; i < lidar.size(); ++i) {
        cv::Mat P_c = R_ * (cv::Mat_<double>(3, 1) << lidar[i].x, lidar[i].y, lidar[i].z) + t_;
        if (P_c.at<double>(2) <= 0) continue;
        int u = (int)img[i].x, v = (int)img[i].y;
        if (u >= 0 && u < image.cols && v >= 0 && v < image.rows) {
            float d = cv::norm(P_c);
            cv::circle(image, cv::Point(u, v), 2, cv::Scalar(0, 255-std::min(255.0, d*20), std::min(255.0, d*50)), -1);
        }
    }
}

CalibrationMetrics Calibrator::computeMetrics(const std::vector<std::vector<cv::Point2f>>& image_points,
                                            const std::vector<LidarBoard>& all_lidar) {
    CalibrationMetrics metrics = {0.0, 0.0, 0, {}};
    double total_err = 0; int total_pts = 0; cv::Mat rvec; cv::Rodrigues(R_, rvec);
    for (size_t f = 0; f < image_points.size(); ++f) {
        if (image_points[f].size() != (size_t)(config_.board_width * config_.board_height)) continue;
        std::vector<cv::Point3f> obj;
        float dx = frame_params_[f][0], dy = frame_params_[f][1], dz = frame_params_[f][2], da = frame_params_[f][3];
        float ca = std::cos(da), sa = std::sin(da);
        for (int r = 0; r < config_.board_height; ++r) {
            for (int c = 0; c < config_.board_width; ++c) {
                int jj = (consensus_orient_ & 1) ? (config_.board_width - 1 - c) : c;
                int ii = (consensus_orient_ & 2) ? (config_.board_height - 1 - r) : r;
                float rx = (jj - (config_.board_width - 1) / 2.0f) * config_.square_size;
                float ry = (ii - (config_.board_height - 1) / 2.0f) * config_.square_size;
                float lx = rx * ca - ry * sa + dx, ly = rx * sa + ry * ca + dy;
                Eigen::Vector3f p = all_lidar[f].center + lx * all_lidar[f].ex + ly * all_lidar[f].ey + dz * all_lidar[f].normal;
                obj.push_back(cv::Point3f(p.x(), p.y(), p.z()));
            }
        }
        std::vector<cv::Point2f> proj; cv::projectPoints(obj, rvec, t_, config_.K, config_.D, proj);
        double frame_err = 0;
        for (size_t i = 0; i < obj.size(); ++i) {
            double e = std::pow(proj[i].x - image_points[f][i].x, 2) + std::pow(proj[i].y - image_points[f][i].y, 2);
            frame_err += e; metrics.max_error_pixels = std::max(metrics.max_error_pixels, std::sqrt(e));
            total_pts++;
        }
        total_err += frame_err; metrics.per_frame_rmse.push_back(std::sqrt(frame_err / obj.size()));
        metrics.successful_frames++;
    }
    if (total_pts > 0) metrics.rmse_pixels = std::sqrt(total_err / total_pts);
    return metrics;
}

void Calibrator::saveResults(const std::string& path) {
    cv::FileStorage fs(path, cv::FileStorage::WRITE);
    fs << "R" << R_ << "t" << t_;
    cv::Mat rvec; cv::Rodrigues(R_, rvec); fs << "euler" << rvec;
    fs.release();
}
