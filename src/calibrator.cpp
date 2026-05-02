#include "calibrator.hpp"
#include <pcl/io/pcd_io.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/common/pca.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/search/kdtree.h>
#include <filesystem>
#include <Eigen/Dense>

namespace fs = std::filesystem;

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

    if (!debug_prefix.empty()) {
        pcl::io::savePCDFileBinary("debug/" + debug_prefix + "_lidar_raw.pcd", *cloud);
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr processed(new pcl::PointCloud<pcl::PointXYZI>);
    // ... ROI filtering ...
    for (const auto &pt : cloud->points) {
        if (std::isfinite(pt.x) && pt.y > config_.roi_y_min && pt.y < config_.roi_y_max && 
            pt.x > config_.roi_x_min && pt.x < config_.roi_x_max &&
            pt.z > config_.roi_z_min && pt.z < config_.roi_z_max && 
            pt.intensity > config_.intensity_threshold) {
            processed->push_back(pt);
        }
    }

    if (processed->size() < 10) return board;
    if (!debug_prefix.empty()) {
        pcl::io::savePCDFileBinary("debug/" + debug_prefix + "_lidar_roi.pcd", *processed);
    }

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

        Eigen::Vector3f normal(coeffs->values[0], coeffs->values[1], coeffs->values[2]);
        if (normal.dot(Eigen::Vector3f::UnitY()) < 0) normal = -normal;

        pcl::PCA<pcl::PointXYZI> pca;
        pca.setInputCloud(cluster);
        Eigen::Matrix3f ev = pca.getEigenVectors();
        Eigen::Vector3f ex = ev.col(0);
        ex = (ex - ex.dot(normal) * normal).normalized();
        Eigen::Vector3f ey = normal.cross(ex).normalized();
        Eigen::Vector3f mean = pca.getMean().head<3>();

        float x_min = 1e6, x_max = -1e6, y_min = 1e6, y_max = -1e6;
        for (const auto& pt : cluster->points) {
            Eigen::Vector3f p = pt.getVector3fMap() - mean;
            float x = p.dot(ex), y = p.dot(ey);
            x_min = std::min(x_min, x); x_max = std::max(x_max, x);
            y_min = std::min(y_min, y); y_max = std::max(y_max, y);
        }

        float w = x_max - x_min, h = y_max - y_min;

        // Calculate center before any axis swapping
        board.center = mean + ((x_min + x_max)/2.0f) * ex + ((y_min + y_max)/2.0f) * ey;

        if (w < h) { std::swap(w, h); std::swap(ex, ey); }

        if (std::abs(w - target_w) < target_w * 0.20 && std::abs(h - target_h) < target_h * 0.20) {
            board.found = true;
            board.ex = ex; board.ey = ey;

            
            for (int i = 0; i < config_.board_height; ++i) {
                for (int j = 0; j < config_.board_width; ++j) {
                    float x = (j - (config_.board_width - 1) / 2.0f) * config_.square_size;
                    float y = (i - (config_.board_height - 1) / 2.0f) * config_.square_size;
                    Eigen::Vector3f p = board.center + x * ex + y * ey;
                    board.internal_corners.push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
                }
            }
            if (!debug_prefix.empty()) {
                pcl::io::savePCDFileBinary("debug/" + debug_prefix + "_lidar_board.pcd", *cluster);
            }
            return board;
        }
    }
    return board;
}

void Calibrator::solveExtrinsics(const std::vector<std::vector<cv::Point2f>>& all_img,
                               const std::vector<LidarBoard>& all_lidar) {
    if (all_img.empty() || all_img.size() != all_lidar.size()) return;

    std::vector<cv::Point2f> img_pts_all;
    std::vector<cv::Point3f> obj_pts_all;
    std::vector<size_t> valid_frame_indices;

    cv::Mat r_seed, t_seed;
    bool seed_found = false;

    int consensus_orient = -1;

    for (size_t f = 0; f < all_img.size(); ++f) {
        double min_err = 1e10;
        int best_orient = -1;
        std::vector<cv::Point3f> best_obj;
        cv::Mat br, bt;

        // Try orientations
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
                std::vector<cv::Point2f> proj;
                cv::projectPoints(test_obj, r, t, config_.K, config_.D, proj);
                double err = 0;
                for (size_t k = 0; k < proj.size(); ++k) err += cv::norm(proj[k] - all_img[f][k]);
                err /= proj.size();

                if (err < min_err) {
                    min_err = err; best_orient = orient; best_obj = test_obj; br = r; bt = t;
                }
            }
        }

        if (best_orient != -1 && min_err < 20.0) {
            // First valid frame defines the consensus orientation
            if (consensus_orient == -1) {
                consensus_orient = best_orient;
                r_seed = br; t_seed = bt; seed_found = true;
            }

            // Enforce the consensus orientation for all frames
            std::vector<cv::Point3f> consistent_obj;
            for (int i = 0; i < config_.board_height; ++i) {
                for (int j = 0; j < config_.board_width; ++j) {
                    int jj = (consensus_orient & 1) ? (config_.board_width - 1 - j) : j;
                    int ii = (consensus_orient & 2) ? (config_.board_height - 1 - i) : i;
                    const auto& p = all_lidar[f].internal_corners[ii * config_.board_width + jj];
                    consistent_obj.push_back(cv::Point3f(p.x, p.y, p.z));
                }
            }
            
            // Final check on consistent object points
            cv::Mat r_final, t_final;
            if (cv::solvePnP(consistent_obj, all_img[f], config_.K, config_.D, r_final, t_final)) {
                img_pts_all.insert(img_pts_all.end(), all_img[f].begin(), all_img[f].end());
                obj_pts_all.insert(obj_pts_all.end(), consistent_obj.begin(), consistent_obj.end());
                valid_frame_indices.push_back(f);
                std::cout << "[INFO] Frame " << f << " used consensus orientation " << consensus_orient << std::endl;
            }
        }
    }

    if (valid_frame_indices.empty()) return;

    cv::Mat rvec, tvec;
    cv::solvePnP(obj_pts_all, img_pts_all, config_.K, config_.D, rvec, tvec);
    for(int i=0; i<3; ++i) { rotation_aa_[i] = rvec.at<double>(i); translation_[i] = tvec.at<double>(i); }

    frame_params_.assign(all_img.size(), {0.0, 0.0, 0.0});
    ceres::Problem problem;
    for (size_t f_idx : valid_frame_indices) {
        for (int i = 0; i < config_.board_height; ++i) {
            for (int j = 0; j < config_.board_width; ++j) {
                // Apply consensus flips to LiDAR grid coordinates
                int jj = (consensus_orient & 1) ? (config_.board_width - 1 - j) : j;
                int ii = (consensus_orient & 2) ? (config_.board_height - 1 - i) : i;

                float rx = (jj - (config_.board_width - 1) / 2.0f) * config_.square_size;
                float ry = (ii - (config_.board_height - 1) / 2.0f) * config_.square_size;

                problem.AddResidualBlock(
                    new ceres::AutoDiffCostFunction<ReprojectionCost, 2, 3, 3, 3>(
                        new ReprojectionCost(all_img[f_idx][i * config_.board_width + j].x, 
                                            all_img[f_idx][i * config_.board_width + j].y, 
                                            rx, ry, all_lidar[f_idx].center, config_.K, config_.D, 
                                            all_lidar[f_idx].ex, all_lidar[f_idx].ey)),
                    new ceres::HuberLoss(1.0), rotation_aa_, translation_, frame_params_[f_idx].data());
            }
        }
        problem.SetParameterLowerBound(frame_params_[f_idx].data(), 0, -0.25);
        problem.SetParameterUpperBound(frame_params_[f_idx].data(), 0, 0.25);
        problem.SetParameterLowerBound(frame_params_[f_idx].data(), 1, -0.25);
        problem.SetParameterUpperBound(frame_params_[f_idx].data(), 1, 0.25);
        problem.SetParameterLowerBound(frame_params_[f_idx].data(), 2, -0.2);
        problem.SetParameterUpperBound(frame_params_[f_idx].data(), 2, 0.2);
    }

    ceres::Solver::Options opt;
    opt.linear_solver_type = ceres::DENSE_SCHUR;
    opt.max_num_iterations = 100;
    opt.num_threads = 8;
    ceres::Solver::Summary sum;
    ceres::Solve(opt, &problem, &sum);

    cv::Mat final_rvec = (cv::Mat_<double>(3,1) << rotation_aa_[0], rotation_aa_[1], rotation_aa_[2]);
    cv::Rodrigues(final_rvec, R_);
    t_ = (cv::Mat_<double>(3,1) << translation_[0], translation_[1], translation_[2]);
}

void Calibrator::projectPoints(const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, cv::Mat& image) {
    if (R_.empty() || t_.empty()) return;
    std::vector<cv::Point3f> lidar;
    for (const auto& pt : cloud->points) lidar.push_back(cv::Point3f(pt.x, pt.y, pt.z));
    std::vector<cv::Point2f> img;
    cv::Mat rvec; cv::Rodrigues(R_, rvec);
    cv::projectPoints(lidar, rvec, t_, config_.K, config_.D, img);
    for (size_t i = 0; i < lidar.size(); ++i) {
        cv::Mat P_c = R_ * (cv::Mat_<double>(3, 1) << lidar[i].x, lidar[i].y, lidar[i].z) + t_;
        if (P_c.at<double>(2) <= 0) continue;
        int u = (int)img[i].x, v = (int)img[i].y;
        if (u >= 0 && u < image.cols && v >= 0 && v < image.rows) {
            float d = cv::norm(P_c);
            cv::circle(image, cv::Point(u, v), 2, cv::Scalar(0, 255-std::min(255.0f, static_cast<float>(d * 20)), std::min(255.0f,  static_cast<float>(d * 50))), -1);
        }
    }
}

CalibrationMetrics Calibrator::computeMetrics(const std::vector<std::vector<cv::Point2f>>& image_points,
                                            const std::vector<LidarBoard>& all_lidar) {
    CalibrationMetrics metrics = {0.0, 0.0, 0, {}};
    double total_err = 0; int total_pts = 0;
    cv::Mat rvec; cv::Rodrigues(R_, rvec);

    // Identify consensus orientation from valid frames (already logged)
    // For simplicity, we assume frame 0 or any valid frame has the consensus.
    // In solveExtrinsics we used consensus_orient, let's make it a member if needed.
    // But we can just try all 4 here and pick best for reporting, or trust the frame_params_.
    
    for (size_t f = 0; f < image_points.size(); ++f) {
        if (image_points[f].size() != (size_t)(config_.board_width * config_.board_height)) continue;
        
        // Find best local fit again just to report correctly matched points
        double min_f_rmse = 1e10;
        std::vector<cv::Point3f> best_obj;

        for(int orient=0; orient<4; ++orient) {
            std::vector<cv::Point3f> obj;
            float da = frame_params_[f][2];
            float dx = frame_params_[f][0];
            float dy = frame_params_[f][1];
            float ca = std::cos(da), sa = std::sin(da);

            for (int i = 0; i < config_.board_height; ++i) {
                for (int j = 0; j < config_.board_width; ++j) {
                    int jj = (orient & 1) ? (config_.board_width - 1 - j) : j;
                    int ii = (orient & 2) ? (config_.board_height - 1 - i) : i;
                    float rx = (jj - (config_.board_width - 1) / 2.0f) * config_.square_size;
                    float ry = (ii - (config_.board_height - 1) / 2.0f) * config_.square_size;
                    float lx = rx * ca - ry * sa + dx, ly = rx * sa + ry * ca + dy;
                    Eigen::Vector3f p = all_lidar[f].center + lx * all_lidar[f].ex + ly * all_lidar[f].ey;
                    obj.push_back(cv::Point3f(p.x(), p.y(), p.z()));
                }
            }
            std::vector<cv::Point2f> proj;
            cv::projectPoints(obj, rvec, t_, config_.K, config_.D, proj);
            double e = 0;
            for(size_t k=0; k<obj.size(); ++k) e += std::pow(proj[k].x - image_points[f][k].x, 2) + std::pow(proj[k].y - image_points[f][k].y, 2);
            e = std::sqrt(e / obj.size());
            if(e < min_f_rmse) { min_f_rmse = e; best_obj = obj; }
        }

        double frame_err_sum = 0;
        std::vector<cv::Point2f> final_proj;
        cv::projectPoints(best_obj, rvec, t_, config_.K, config_.D, final_proj);
        for (size_t i = 0; i < best_obj.size(); ++i) {
            double e = std::pow(final_proj[i].x - image_points[f][i].x, 2) + std::pow(final_proj[i].y - image_points[f][i].y, 2);
            frame_err_sum += e;
            metrics.max_error_pixels = std::max(metrics.max_error_pixels, std::sqrt(e));
            total_pts++;
        }
        total_err += frame_err_sum;
        metrics.per_frame_rmse.push_back(std::sqrt(frame_err_sum / best_obj.size()));
        metrics.successful_frames++;
    }
    if (total_pts > 0) metrics.rmse_pixels = std::sqrt(total_err / total_pts);
    return metrics;
}

void Calibrator::saveResults(const std::string& path) {
    cv::FileStorage fs(path, cv::FileStorage::WRITE);
    fs << "R" << R_ << "t" << t_;
    cv::Mat rvec; cv::Rodrigues(R_, rvec);
    fs << "euler" << rvec;
    fs.release();
}
