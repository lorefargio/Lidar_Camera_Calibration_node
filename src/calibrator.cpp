#include "calibrator.hpp"
#include <pcl/io/pcd_io.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/impl/voxel_grid.hpp>
#include <pcl/filters/filter.h>
#include <pcl/common/transforms.h>
#include <pcl/search/kdtree.h>
#include <pcl/search/impl/kdtree.hpp>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/impl/extract_clusters.hpp>
#include <memory>
#include <filesystem>

namespace fs = std::filesystem;

Calibrator::Calibrator(const CalibrationConfig& config) : config_(config) {
    R_ = cv::Mat::eye(3, 3, CV_64F);
    t_ = cv::Mat::zeros(3, 1, CV_64F);
    for(int i=0; i<3; ++i) { rotation_aa_[i] = 0.0; translation_[i] = 0.0; }
    if (!fs::exists("debug")) fs::create_directory("debug");
}

bool Calibrator::extractImageCorners(const cv::Mat& image, std::vector<cv::Point2f>& corners, const std::string& debug_prefix) {
    cv::Size board_size(config_.board_width, config_.board_height);
    cv::Mat gray;
    if (image.channels() == 3) cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    else gray = image.clone();

    cv::Mat sharp;
    cv::GaussianBlur(gray, sharp, cv::Size(0, 0), 3);
    cv::addWeighted(gray, 1.6, sharp, -0.6, 0, sharp);

    bool found = cv::findChessboardCornersSB(sharp, board_size, corners, 
        cv::CALIB_CB_ACCURACY | cv::CALIB_CB_EXHAUSTIVE);

    if (!found) {
        cv::Mat upscaled;
        cv::resize(sharp, upscaled, cv::Size(), 2.0, 2.0, cv::INTER_CUBIC);
        std::vector<cv::Point2f> up_corners;
        found = cv::findChessboardCornersSB(upscaled, board_size, up_corners, cv::CALIB_CB_ACCURACY);
        if (found) {
            corners.clear();
            for (auto& p : up_corners) corners.push_back(cv::Point2f(p.x / 2.0f, p.y / 2.0f));
        }
    }

    if (!found) {
        found = cv::findChessboardCorners(gray, board_size, corners, 
            cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE); 
        if (found) {
            cv::cornerSubPix(gray, corners, cv::Size(11, 11), cv::Size(-1, -1),
                cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.1));
        }
    }

    if (!debug_prefix.empty()) {
        cv::Mat debug_img = image.clone();
        if (found) {
            cv::drawChessboardCorners(debug_img, board_size, corners, found);
            cv::imwrite("debug/" + debug_prefix + "_camera_success.png", debug_img);
        } else {
            cv::putText(debug_img, "DETECTION FAILED", cv::Point(50, 50), cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(0, 0, 255), 2);
            cv::imwrite("debug/" + debug_prefix + "_camera_failed.png", debug_img);
        }
    }

    if (!found) {
        std::cout << "[DEBUG] Camera: FAILED." << std::endl;
    } else {
        std::cout << "[DEBUG] Camera: SUCCESS! Found " << corners.size() << " corners." << std::endl;
    }
    return found;
}

bool Calibrator::extractLidarCorners(const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, std::vector<pcl::PointXYZ>& corners, const std::string& debug_prefix) {
    if (!cloud || cloud->empty()) return false;

    if (!debug_prefix.empty()) {
        pcl::io::savePCDFileBinary("debug/" + debug_prefix + "_lidar_0_original.pcd", *cloud);
    }

    // 1. Rigorous Pre-processing (Perception-style)
    pcl::PointCloud<pcl::PointXYZI>::Ptr processed_cloud(
        new pcl::PointCloud<pcl::PointXYZI>);
    for (const auto &pt : cloud->points) {
      if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)) {

        // --- ROI FILTER ---
        // Y = Fronte, X = Destra, Z = Alto
        // Teniamo solo i punti che si trovano:
        // - Da 0.5 a 5.0 metri di distanza davanti al LiDAR (Y)
        // - In un corridoio largo 3 metri (-1.5m a +1.5m a destra/sinistra) (X)
        // - Ad un'altezza tra -1.0m (escludiamo il pavimento se possibile) e
        // +2.0m (Z)
        if (pt.y > 0 && pt.y < 5.0 && pt.x > -3 && pt.x < 3 &&
            pt.z > -2.0 && pt.z < 2.0) {

          processed_cloud->push_back(pt);
        }
      }
    }
    processed_cloud->width = processed_cloud->size();
    processed_cloud->height = 1;
    processed_cloud->is_dense = true;

    if (processed_cloud->points.size() < 10)
      return false;

    if (!debug_prefix.empty()) {
        pcl::io::savePCDFileBinary("debug/" + debug_prefix + "_lidar_1_preprocessed.pcd", *processed_cloud);
    }

    // 2. VoxelGrid Downsampling
    if (processed_cloud->size() > 5000) {
        pcl::PointCloud<pcl::PointXYZI>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZI>);
        pcl::VoxelGrid<pcl::PointXYZI> vg;
        vg.setInputCloud(processed_cloud);
        vg.setLeafSize(0.02f, 0.02f, 0.02f); 
        vg.filter(*filtered_cloud);
        processed_cloud = filtered_cloud;
        if (!debug_prefix.empty()) {
            pcl::io::savePCDFileBinary("debug/" + debug_prefix + "_lidar_2_voxel.pcd", *processed_cloud);
        }
    }

    if (processed_cloud->empty()) return false;
    std::cout << "[DEBUG] LiDAR: " << processed_cloud->size() << " points ready for clustering." << std::endl;

    // 3. KdTree and Clustering
    pcl::search::KdTree<pcl::PointXYZI>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZI>);
    tree->setInputCloud(processed_cloud);

    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZI> ec;
    ec.setClusterTolerance(config_.cluster_tolerance);
    ec.setMinClusterSize(config_.min_cluster_size);
    ec.setMaxClusterSize(config_.max_cluster_size);
    ec.setSearchMethod(tree);
    ec.setInputCloud(processed_cloud);
    ec.extract(cluster_indices);

    if (cluster_indices.empty()) {
        std::cout << "[DEBUG] LiDAR: No clusters found." << std::endl;
        return false;
    }

    bool found_board = false;
    int cluster_count = 0;
    pcl::PointCloud<pcl::PointXYZI>::Ptr all_clusters_cloud(new pcl::PointCloud<pcl::PointXYZI>);

    for (const auto& indices : cluster_indices) {
        pcl::PointCloud<pcl::PointXYZI>::Ptr cluster(new pcl::PointCloud<pcl::PointXYZI>);
        for (const auto& idx : indices.indices) {
            pcl::PointXYZI pt = processed_cloud->points[idx];
            cluster->push_back(pt);
            
            // Per il debug unificato: assegniamo un'intensità fissa a ogni cluster (es. 10, 20, 30...)
            pt.intensity = (cluster_count + 1) * 10.0f;
            all_clusters_cloud->push_back(pt);
        }
        cluster_count++;

        pcl::SACSegmentation<pcl::PointXYZI> seg;
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
        pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
        seg.setOptimizeCoefficients(true);
        seg.setModelType(pcl::SACMODEL_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setDistanceThreshold(0.04); 
        seg.setInputCloud(cluster);
        seg.segment(*inliers, *coefficients);

        if (inliers->indices.size() < (size_t)config_.min_cluster_size * 0.4) continue;

        pcl::PCA<pcl::PointXYZI> pca;
        pca.setInputCloud(cluster);
        Eigen::Matrix3f eigen_vectors = pca.getEigenVectors();
        Eigen::Vector3f mean = pca.getMean().head<3>();

        float min_x = 1e6, max_x = -1e6, min_y = 1e6, max_y = -1e6;
        for (const auto& pt : cluster->points) {
            Eigen::Vector3f p(pt.x - mean[0], pt.y - mean[1], pt.z - mean[2]);
            float x = p.dot(eigen_vectors.col(0));
            float y = p.dot(eigen_vectors.col(1));
            min_x = std::min(min_x, x); max_x = std::max(max_x, x);
            min_y = std::min(min_y, y); max_y = std::max(max_y, y);
        }

        float width = max_x - min_x;
        float height = max_y - min_y;

        // Assicuriamoci che 'width' sia sempre la dimensione maggiore per il confronto
        if (width < height) std::swap(width, height);
        float target_w = std::max(config_.board_dimension_width, config_.board_dimension_height);
        float target_h = std::min(config_.board_dimension_width, config_.board_dimension_height);

        std::cout << "[DEBUG] LiDAR: Cluster " << (cluster_count-1) << " Dims: " << width << "x" << height 
                  << "m (Target: " << target_w << "x" << target_h << ")" << std::endl;

        float tol_w = target_w * 0.20; // Alziamo leggermente al 20% per sicurezza
        float tol_h = target_h * 0.20;

        if (std::abs(width - target_w) < tol_w && std::abs(height - target_h) < tol_h) {
            found_board = true;
            if (!debug_prefix.empty()) {
                pcl::io::savePCDFileBinary("debug/" + debug_prefix + "_lidar_4_board_cluster.pcd", *cluster);
            }
            // ... (resto della logica dei corner)
            auto get_corner = [&](float x, float y) {
                Eigen::Vector3f p = mean + x * eigen_vectors.col(0) + y * eigen_vectors.col(1);
                return pcl::PointXYZ(p.x(), p.y(), p.z());
            };
            corners.clear();
            corners.push_back(get_corner(min_x, min_y));
            corners.push_back(get_corner(max_x, min_y));
            corners.push_back(get_corner(max_x, max_y));
            corners.push_back(get_corner(min_x, max_y));
            break;
        }
    }

    if (!debug_prefix.empty() && !all_clusters_cloud->empty()) {
        pcl::io::savePCDFileBinary("debug/" + debug_prefix + "_lidar_3_all_clusters.pcd", *all_clusters_cloud);
    }

    if (!found_board) {
        std::cout << "[DEBUG] LiDAR: No cluster matched board dimensions." << std::endl;
        return false;
    }
    return true;
}

void Calibrator::solveExtrinsics(const std::vector<std::vector<cv::Point2f>>& all_img,
                               const std::vector<std::vector<pcl::PointXYZ>>& all_lidar) {
    std::vector<cv::Point2f> img_pts;
    std::vector<cv::Point3f> obj_pts;
    for(size_t i=0; i<all_img.size(); ++i) {
        for(size_t j=0; j<all_img[i].size(); ++j) {
            img_pts.push_back(all_img[i][j]);
            obj_pts.push_back(cv::Point3f(all_lidar[i][j].x, all_lidar[i][j].y, all_lidar[i][j].z));
        }
    }
    cv::Mat rvec, tvec;
    cv::solvePnP(obj_pts, img_pts, config_.K, config_.D, rvec, tvec);
    for(int i=0; i<3; ++i) {
        rotation_aa_[i] = rvec.at<double>(i);
        translation_[i] = tvec.at<double>(i);
    }
    ceres::Problem problem;
    for(size_t i=0; i<img_pts.size(); ++i) {
        problem.AddResidualBlock(
            new ceres::AutoDiffCostFunction<ReprojectionCost, 2, 3, 3>(
                new ReprojectionCost(img_pts[i].x, img_pts[i].y, obj_pts[i].x, obj_pts[i].y, obj_pts[i].z, config_.K)),
            new ceres::HuberLoss(1.0), rotation_aa_, translation_);
    }
    ceres::Solver::Options options;
    options.linear_solver_type = ceres::DENSE_SCHUR;
    options.max_num_iterations = 100;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    cv::Mat final_rvec = (cv::Mat_<double>(3,1) << rotation_aa_[0], rotation_aa_[1], rotation_aa_[2]);
    cv::Rodrigues(final_rvec, R_);
    t_ = (cv::Mat_<double>(3,1) << translation_[0], translation_[1], translation_[2]);
}

void Calibrator::projectPoints(const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, cv::Mat& image) {
    if (R_.empty() || t_.empty()) return;
    for (const auto& pt : cloud->points) {
        cv::Mat P_l = (cv::Mat_<double>(3, 1) << pt.x, pt.y, pt.z);
        cv::Mat P_c = R_ * P_l + t_;
        if (P_c.at<double>(2) <= 0) continue;
        double x = P_c.at<double>(0), y = P_c.at<double>(1), z = P_c.at<double>(2);
        int u = static_cast<int>(config_.K.at<double>(0, 0) * x / z + config_.K.at<double>(0, 2));
        int v = static_cast<int>(config_.K.at<double>(1, 1) * y / z + config_.K.at<double>(1, 2));
        if (u >= 0 && u < image.cols && v >= 0 && v < image.rows) {
            float dist = std::sqrt(x*x + y*y + z*z);
            cv::circle(image, cv::Point(u, v), 2, cv::Scalar(0, 255 - dist * 10, dist * 20), -1);
        }
    }
}

CalibrationMetrics Calibrator::computeMetrics(const std::vector<std::vector<cv::Point2f>>& image_points,
                                            const std::vector<std::vector<pcl::PointXYZ>>& lidar_points) {
    CalibrationMetrics metrics = {0.0, 0.0, 0};
    double total_sq_error = 0.0;
    int total_points = 0;
    for (size_t f = 0; f < image_points.size(); ++f) {
        if (image_points[f].size() != lidar_points[f].size()) continue;
        for (size_t i = 0; i < image_points[f].size(); ++i) {
            const auto& pt_l = lidar_points[f][i];
            const auto& pt_img = image_points[f][i];
            cv::Mat P_l = (cv::Mat_<double>(3, 1) << pt_l.x, pt_l.y, pt_l.z);
            cv::Mat P_c = R_ * P_l + t_;
            double z = P_c.at<double>(2);
            if (z <= 0) continue;
            double u = config_.K.at<double>(0, 0) * P_c.at<double>(0) / z + config_.K.at<double>(0, 2);
            double v = config_.K.at<double>(1, 1) * P_c.at<double>(1) / z + config_.K.at<double>(1, 2);
            double err_sq = std::pow(u - pt_img.x, 2) + std::pow(v - pt_img.y, 2);
            total_sq_error += err_sq;
            metrics.max_error_pixels = std::max(metrics.max_error_pixels, std::sqrt(err_sq));
            total_points++;
        }
        metrics.successful_frames++;
    }
    if (total_points > 0) metrics.rmse_pixels = std::sqrt(total_sq_error / total_points);
    return metrics;
}

void Calibrator::saveResults(const std::string& path) {
    cv::FileStorage fs(path, cv::FileStorage::WRITE);
    fs << "R" << R_ << "t" << t_;
    cv::Mat rvec; cv::Rodrigues(R_, rvec);
    fs << "euler" << rvec;
    fs.release();
}
