#include "calibrator.hpp"
#include <pcl/io/pcd_io.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/impl/voxel_grid.hpp>
#include <pcl/filters/statistical_outlier_removal.h>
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

    // 1. ROI + Intensity Filter
    pcl::PointCloud<pcl::PointXYZI>::Ptr processed_cloud(new pcl::PointCloud<pcl::PointXYZI>);
    for (const auto &pt : cloud->points) {
      if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)) {
        if (pt.y > config_.roi_y_min && pt.y < config_.roi_y_max && 
            pt.x > config_.roi_x_min && pt.x < config_.roi_x_max &&
            pt.z > config_.roi_z_min && pt.z < config_.roi_z_max && 
            pt.intensity > config_.intensity_threshold) {
          processed_cloud->push_back(pt);
        }
      }
    }

    if (processed_cloud->size() < 10) return false;

    // 2. Statistical Outlier Removal (Precision Step)
    pcl::StatisticalOutlierRemoval<pcl::PointXYZI> sor;
    sor.setInputCloud(processed_cloud);
    sor.setMeanK(50);
    sor.setStddevMulThresh(1.0);
    pcl::PointCloud<pcl::PointXYZI>::Ptr sor_cloud(new pcl::PointCloud<pcl::PointXYZI>);
    sor.filter(*sor_cloud);
    processed_cloud = sor_cloud;

    // 3. Ground Removal
    pcl::SACSegmentation<pcl::PointXYZI> ground_seg;
    pcl::PointIndices::Ptr ground_inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr ground_coeffs(new pcl::ModelCoefficients);
    ground_seg.setOptimizeCoefficients(true);
    ground_seg.setModelType(pcl::SACMODEL_PLANE);
    ground_seg.setMethodType(pcl::SAC_RANSAC);
    ground_seg.setDistanceThreshold(0.06); 
    ground_seg.setInputCloud(processed_cloud);
    ground_seg.segment(*ground_inliers, *ground_coeffs);

    if (ground_inliers->indices.size() > (processed_cloud->size() * 0.3)) {
        if (std::abs(ground_coeffs->values[2]) > 0.8) {
            pcl::ExtractIndices<pcl::PointXYZI> extract;
            extract.setInputCloud(processed_cloud);
            extract.setIndices(ground_inliers);
            extract.setNegative(true);
            pcl::PointCloud<pcl::PointXYZI>::Ptr no_ground_cloud(new pcl::PointCloud<pcl::PointXYZI>);
            extract.filter(*no_ground_cloud);
            processed_cloud = no_ground_cloud;
        }
    }

    if (!debug_prefix.empty()) {
        pcl::io::savePCDFileBinary("debug/" + debug_prefix + "_lidar_1_preprocessed.pcd", *processed_cloud);
    }

    // 4. VoxelGrid (Solo se necessario e molto fine)
    if (processed_cloud->size() > 50000) {
        pcl::PointCloud<pcl::PointXYZI>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZI>);
        pcl::VoxelGrid<pcl::PointXYZI> vg;
        vg.setInputCloud(processed_cloud);
        vg.setLeafSize(0.01f, 0.01f, 0.01f); 
        vg.filter(*filtered_cloud);
        processed_cloud = filtered_cloud;
    }

    if (processed_cloud->empty()) return false;
    std::cout << "[DEBUG] LiDAR: " << processed_cloud->size() << " points ready for clustering." << std::endl;

    // 5. Clustering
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

    bool found_board = false;
    int cluster_count = 0;
    pcl::PointCloud<pcl::PointXYZI>::Ptr all_clusters_cloud(new pcl::PointCloud<pcl::PointXYZI>);

    for (const auto& indices : cluster_indices) {
        pcl::PointCloud<pcl::PointXYZI>::Ptr cluster(new pcl::PointCloud<pcl::PointXYZI>);
        for (const auto& idx : indices.indices) {
            pcl::PointXYZI pt = processed_cloud->points[idx];
            cluster->push_back(pt);
            pt.intensity = (cluster_count + 1) * 10.0f;
            all_clusters_cloud->push_back(pt);
        }
        cluster_count++;

        // Calcolo dimensioni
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
        if (width < height) std::swap(width, height);
        float target_w = std::max(config_.board_dimension_width, config_.board_dimension_height);
        float target_h = std::min(config_.board_dimension_width, config_.board_dimension_height);

        std::cout << "[DEBUG] LiDAR: Cluster " << (cluster_count-1) << " Dims: " << width << "x" << height << "m" << std::endl;

        if (std::abs(width - target_w) < target_w * 0.15 && std::abs(height - target_h) < target_h * 0.15) {
            found_board = true;
            
            // 6. Refinement Finale del Piano (Precisione Millimetrica)
            pcl::SACSegmentation<pcl::PointXYZI> final_seg;
            pcl::PointIndices::Ptr board_inliers(new pcl::PointIndices);
            pcl::ModelCoefficients::Ptr board_coeffs(new pcl::ModelCoefficients);
            final_seg.setOptimizeCoefficients(true);
            final_seg.setModelType(pcl::SACMODEL_PLANE);
            final_seg.setMethodType(pcl::SAC_RANSAC);
            final_seg.setDistanceThreshold(0.02); 
            final_seg.setInputCloud(cluster);
            final_seg.segment(*board_inliers, *board_coeffs);
            
            Eigen::Vector3f normal(board_coeffs->values[0], board_coeffs->values[1], board_coeffs->values[2]);
            if (normal.dot(Eigen::Vector3f::UnitY()) < 0) normal = -normal; // Ensure normal points roughly towards camera

            // 7. Project points to plane and find stable basis
            pcl::PCA<pcl::PointXYZI> pca_plane;
            pca_plane.setInputCloud(cluster);
            Eigen::Matrix3f ev = pca_plane.getEigenVectors();
            
            // Refine axes: e_x is the primary PCA component projected onto the plane
            Eigen::Vector3f ex = ev.col(0);
            ex = (ex - ex.dot(normal) * normal).normalized();
            Eigen::Vector3f ey = normal.cross(ex).normalized();
            Eigen::Vector3f mean = pca_plane.getMean().head<3>();

            float fx_min = 1e6, fx_max = -1e6, fy_min = 1e6, fy_max = -1e6;
            for (const auto& pt : cluster->points) {
                Eigen::Vector3f p(pt.x - mean[0], pt.y - mean[1], pt.z - mean[2]);
                float x = p.dot(ex);
                float y = p.dot(ey);
                fx_min = std::min(fx_min, x); fx_max = std::max(fx_max, x);
                fy_min = std::min(fy_min, y); fy_max = std::max(fy_max, y);
            }

            float width = fx_max - fx_min;
            float height = fy_max - fy_min;
            if (width < height) { std::swap(width, height); std::swap(ex, ey); }

            // Geometric center of the projected rectangle
            Eigen::Vector3f geometric_center = mean + ((fx_min + fx_max)/2.0f) * ex + ((fy_min + fy_max)/2.0f) * ey;

            auto get_internal_corner = [&](float x, float y) {
                Eigen::Vector3f p = geometric_center + x * ex + y * ey;
                return pcl::PointXYZ(p.x(), p.y(), p.z());
            };

            corners.clear();
            for (int i = 0; i < config_.board_height; ++i) {
                for (int j = 0; j < config_.board_width; ++j) {
                    float x = (j - (config_.board_width - 1) / 2.0f) * config_.square_size;
                    float y = (i - (config_.board_height - 1) / 2.0f) * config_.square_size;
                    corners.push_back(get_internal_corner(x, y));
                }
            }
            frame_bases_.push_back({ex, ey});
            frame_centers_.push_back(geometric_center);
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
    if (all_img.empty() || all_img[0].empty() || frame_bases_.size() < all_img.size()) return;

    std::vector<cv::Point2f> img_pts_all;
    std::vector<cv::Point3f> obj_pts_all;
    std::vector<int> frame_indices;
    std::vector<std::vector<cv::Point3f>> best_objs_per_frame;

    // Initial pass: Pick a seed pose from the first valid frame
    cv::Mat r_seed, t_seed;
    bool seed_found = false;

    for (size_t f = 0; f < all_img.size(); ++f) {
        double min_frame_error = 1e10;
        int best_f_orient = -1;
        std::vector<cv::Point3f> best_f_obj;
        cv::Mat best_r, best_t;

        // Try all orientations to find the one closest to our growing consensus
        for (int orient = 0; orient < 4; ++orient) {
            std::vector<cv::Point3f> test_obj;
            for (int i = 0; i < config_.board_height; ++i) {
                for (int j = 0; j < config_.board_width; ++j) {
                    int jj = (orient & 1) ? (config_.board_width - 1 - j) : j;
                    int ii = (orient & 2) ? (config_.board_height - 1 - i) : i;
                    const auto& p = all_lidar[f][ii * config_.board_width + jj];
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

                // Consistency check: if we have a seed, the translation should be similar
                bool consistent = true;
                if (seed_found) {
                    double dist = cv::norm(t - t_seed);
                    if (dist > 1.0) consistent = false; // Discard orientations that put the board 1m away from seed
                }

                if (consistent && err < min_frame_error) {
                    min_frame_error = err;
                    best_f_orient = orient;
                    best_f_obj = test_obj;
                    best_r = r.clone(); best_t = t.clone();
                }
            }
        }

        if (best_f_orient != -1 && min_frame_error < 20.0) {
            if (!seed_found) { r_seed = best_r; t_seed = best_t; seed_found = true; }
            best_objs_per_frame.push_back(best_f_obj);
            img_pts_all.insert(img_pts_all.end(), all_img[f].begin(), all_img[f].end());
            obj_pts_all.insert(obj_pts_all.end(), best_f_obj.begin(), best_f_obj.end());
            std::cout << "[INFO] Frame " << f << " matched (Orient: " << best_f_orient << ", Err: " << min_frame_error << " px)" << std::endl;
        } else {
            std::cout << "[WARN] Frame " << f << " discarded (No consistent low-error orientation found)" << std::endl;
        }
    }

    if (best_objs_per_frame.empty()) return;

    // Initial Guess
    cv::Mat rvec, tvec;
    cv::solvePnP(obj_pts_all, img_pts_all, config_.K, config_.D, rvec, tvec);
    for(int i=0; i<3; ++i) { rotation_aa_[i] = rvec.at<double>(i); translation_[i] = tvec.at<double>(i); }

    frame_params_.assign(all_img.size(), {0.0, 0.0, 0.0});
    ceres::Problem problem;
    
    for (size_t f = 0; f < best_objs_per_frame.size(); ++f) {
        for (int i = 0; i < config_.board_height; ++i) {
            for (int j = 0; j < config_.board_width; ++j) {
                float rx = (j - (config_.board_width - 1) / 2.0f) * config_.square_size;
                float ry = (i - (config_.board_height - 1) / 2.0f) * config_.square_size;
                
                problem.AddResidualBlock(
                    new ceres::AutoDiffCostFunction<ReprojectionCost, 2, 3, 3, 3>(
                        new ReprojectionCost(all_img[f][i * config_.board_width + j].x, 
                                            all_img[f][i * config_.board_width + j].y, 
                                            rx, ry, frame_centers_[f], config_.K, config_.D, 
                                            frame_bases_[f].first, frame_bases_[f].second)),
                    new ceres::HuberLoss(1.0), rotation_aa_, translation_, frame_params_[f].data());
            }
        }
        // Constraints: dx, dy within 25cm, da within 10 degrees
        problem.SetParameterLowerBound(frame_params_[f].data(), 0, -0.25);
        problem.SetParameterUpperBound(frame_params_[f].data(), 0, 0.25);
        problem.SetParameterLowerBound(frame_params_[f].data(), 1, -0.25);
        problem.SetParameterUpperBound(frame_params_[f].data(), 1, 0.25);
        problem.SetParameterLowerBound(frame_params_[f].data(), 2, -0.174); // ~10 deg
        problem.SetParameterUpperBound(frame_params_[f].data(), 2, 0.174);
    }

    ceres::Solver::Options options;
    options.linear_solver_type = ceres::DENSE_SCHUR;
    options.max_num_iterations = 100;
    options.num_threads = 8;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);

    cv::Mat final_rvec = (cv::Mat_<double>(3,1) << rotation_aa_[0], rotation_aa_[1], rotation_aa_[2]);
    cv::Rodrigues(final_rvec, R_);
    t_ = (cv::Mat_<double>(3,1) << translation_[0], translation_[1], translation_[2]);
}

void Calibrator::projectPoints(const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, cv::Mat& image) {
    if (R_.empty() || t_.empty()) return;
    std::vector<cv::Point3f> lidar_pts;
    for (const auto& pt : cloud->points) lidar_pts.push_back(cv::Point3f(pt.x, pt.y, pt.z));
    
    std::vector<cv::Point2f> img_pts;
    cv::Mat rvec; cv::Rodrigues(R_, rvec);
    cv::projectPoints(lidar_pts, rvec, t_, config_.K, config_.D, img_pts);

    for (size_t i = 0; i < lidar_pts.size(); ++i) {
        cv::Mat P_l = (cv::Mat_<double>(3, 1) << lidar_pts[i].x, lidar_pts[i].y, lidar_pts[i].z);
        cv::Mat P_c = R_ * P_l + t_;
        if (P_c.at<double>(2) <= 0) continue;
        
        int u = static_cast<int>(img_pts[i].x);
        int v = static_cast<int>(img_pts[i].y);
        
        if (u >= 0 && u < image.cols && v >= 0 && v < image.rows) {
            float dist = cv::norm(P_c);
            cv::circle(image, cv::Point(u, v), 2, cv::Scalar(0, 255 - std::min(255.0, dist * 20.0), std::min(255.0, dist * 50.0)), -1);
        }
    }
}

CalibrationMetrics Calibrator::computeMetrics(const std::vector<std::vector<cv::Point2f>>& image_points,
                                            const std::vector<std::vector<pcl::PointXYZ>>& lidar_points) {
    CalibrationMetrics metrics = {0.0, 0.0, 0, {}};
    double total_sq_error = 0.0;
    int total_points = 0;
    
    cv::Mat rvec; cv::Rodrigues(R_, rvec);

    for (size_t f = 0; f < image_points.size(); ++f) {
        if (image_points[f].size() != (size_t)(config_.board_width * config_.board_height)) continue;
        
        std::vector<cv::Point3f> obj_pts;
        float da = frame_params_[f][2];
        float dx = frame_params_[f][0];
        float dy = frame_params_[f][1];
        float cos_a = std::cos(da);
        float sin_a = std::sin(da);

        for (int i = 0; i < config_.board_height; ++i) {
            for (int j = 0; j < config_.board_width; ++j) {
                float rx = (j - (config_.board_width - 1) / 2.0f) * config_.square_size;
                float ry = (i - (config_.board_height - 1) / 2.0f) * config_.square_size;
                
                float lx = rx * cos_a - ry * sin_a + dx;
                float ly = rx * sin_a + ry * cos_a + dy;

                Eigen::Vector3f p = frame_centers_[f] + lx * frame_bases_[f].first + ly * frame_bases_[f].second;
                obj_pts.push_back(cv::Point3f(p.x(), p.y(), p.z()));
            }
        }
        
        std::vector<cv::Point2f> projected;
        cv::projectPoints(obj_pts, rvec, t_, config_.K, config_.D, projected);
        
        double frame_sq_error = 0.0;
        for (size_t i = 0; i < obj_pts.size(); ++i) {
            double err_sq = std::pow(projected[i].x - image_points[f][i].x, 2) + 
                          std::pow(projected[i].y - image_points[f][i].y, 2);
            frame_sq_error += err_sq;
            metrics.max_error_pixels = std::max(metrics.max_error_pixels, std::sqrt(err_sq));
            total_points++;
        }
        total_sq_error += frame_sq_error;
        metrics.per_frame_rmse.push_back(std::sqrt(frame_sq_error / obj_pts.size()));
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
