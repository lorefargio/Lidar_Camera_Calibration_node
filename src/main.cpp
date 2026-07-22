#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <cv_bridge/cv_bridge.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>
#include <map>
#include <filesystem>
#include "calibrator.hpp"

namespace fs = std::filesystem;

/**
 * @class CalibrationNode
 * @brief ROS2 Node for LiDAR-Camera calibration.
 * 
 * Supports both live subscription to sensor data and offline batch processing.
 */
class CalibrationNode : public rclcpp::Node {
public:
    CalibrationNode() : Node("lidar_camera_calibration") {
        CalibrationConfig config;
        
        // Declare and Load Parameters
        this->declare_parameter("board_width", 10);
        this->declare_parameter("board_height", 7);
        this->declare_parameter("square_size", 0.025);
        this->declare_parameter("board_dimension_width", 0.6);  // Physical board width in meters
        this->declare_parameter("board_dimension_height", 0.4); // Physical board height in meters
        this->declare_parameter("intensity_threshold", 10.0);
        this->declare_parameter("intensity_segmentation_threshold", 2.0);
        this->declare_parameter("use_intensity_refinement", true);
        this->declare_parameter("horizon_weight", 100.0);
        this->declare_parameter("cluster_tolerance", 0.15);
        this->declare_parameter("min_cluster_size", 50);
        this->declare_parameter("max_cluster_size", 10000);
        this->declare_parameter("roi_x_min", -2.5);
        this->declare_parameter("roi_x_max", 2.5);
        this->declare_parameter("roi_y_min", 0.5);
        this->declare_parameter("roi_y_max", 5.0);
        this->declare_parameter("roi_z_min", -1.5);
        this->declare_parameter("roi_z_max", 2.0);
        this->declare_parameter("snapshot_dir", ""); 
        this->declare_parameter("save_debug_data", true);
        this->declare_parameter("ransac_plane_distance_threshold", 0.02);
        this->declare_parameter("ransac_plane_min_inliers", 20);
        this->declare_parameter("ransac_pose_rotation_threshold", 0.3);
        this->declare_parameter("ransac_pose_translation_threshold", 0.3);
        this->declare_parameter("ransac_pose_min_inliers", 3);
        this->declare_parameter("ransac_pose_iterations", 500);
        this->declare_parameter("pnp_max_reprojection_error", 8.0);

        config.board_width = this->get_parameter("board_width").as_int();
        config.board_height = this->get_parameter("board_height").as_int();
        config.square_size = this->get_parameter("square_size").as_double();
        config.board_dimension_width = this->get_parameter("board_dimension_width").as_double();
        config.board_dimension_height = this->get_parameter("board_dimension_height").as_double();
        config.intensity_threshold = this->get_parameter("intensity_threshold").as_double();
        config.intensity_segmentation_threshold = this->get_parameter("intensity_segmentation_threshold").as_double();
        config.use_intensity_refinement = this->get_parameter("use_intensity_refinement").as_bool();
        config.horizon_weight = this->get_parameter("horizon_weight").as_double();
        config.cluster_tolerance = this->get_parameter("cluster_tolerance").as_double();
        config.min_cluster_size = this->get_parameter("min_cluster_size").as_int();
        config.max_cluster_size = this->get_parameter("max_cluster_size").as_int();
        
        config.ransac_plane_distance_threshold = this->get_parameter("ransac_plane_distance_threshold").as_double();
        config.ransac_plane_min_inliers = this->get_parameter("ransac_plane_min_inliers").as_int();
        config.ransac_pose_rotation_threshold = this->get_parameter("ransac_pose_rotation_threshold").as_double();
        config.ransac_pose_translation_threshold = this->get_parameter("ransac_pose_translation_threshold").as_double();
        config.ransac_pose_min_inliers = this->get_parameter("ransac_pose_min_inliers").as_int();
        config.ransac_pose_iterations = this->get_parameter("ransac_pose_iterations").as_int();
        config.pnp_max_reprojection_error = this->get_parameter("pnp_max_reprojection_error").as_double();
        
        config.roi_x_min = this->get_parameter("roi_x_min").as_double();
        config.roi_x_max = this->get_parameter("roi_x_max").as_double();
        config.roi_y_min = this->get_parameter("roi_y_min").as_double();
        config.roi_y_max = this->get_parameter("roi_y_max").as_double();
        config.roi_z_min = this->get_parameter("roi_z_min").as_double();
        config.roi_z_max = this->get_parameter("roi_z_max").as_double();

        save_debug_data_ = this->get_parameter("save_debug_data").as_bool();
        
        // Load Camera Matrix and Distortion from params
        this->declare_parameter("camera_matrix", std::vector<double>{997.5396, 0.0, 482.9448, 0.0, 997.5396, 261.7842, 0.0, 0.0, 1.0});
        this->declare_parameter("distortion_coefficients", std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
        
        auto k_vec = this->get_parameter("camera_matrix").as_double_array();
        auto d_vec = this->get_parameter("distortion_coefficients").as_double_array();
        
        config.K = cv::Mat(3, 3, CV_64F).clone();
        for(int i=0; i<9; i++) ((double*)config.K.data)[i] = k_vec[i];
        
        config.D = cv::Mat(d_vec.size(), 1, CV_64F).clone();
        for(int i=0; i<d_vec.size(); i++) ((double*)config.D.data)[i] = d_vec[i];

        calibrator_ = std::make_unique<Calibrator>(config);

        std::string snapshot_path = this->get_parameter("snapshot_dir").as_string();
        if (!snapshot_path.empty()) {
            runOfflineCalibration(snapshot_path);
        } else {
            RCLCPP_INFO(this->get_logger(), "Live Mode: Listening to /lidar_points and /zed/...");
            setupSubscriptions();
        }
    }

private:
    void setupSubscriptions() {
        img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/zed/zed_node/rgb/color/rect/image", 10, 
            [this](const sensor_msgs::msg::Image::SharedPtr msg) { last_image_ = cv_bridge::toCvCopy(msg, "bgr8")->image; });
            
        pc_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/lidar_points", 10, 
            [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) { pcl::fromROSMsg(*msg, *last_cloud_); });

        info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "/zed/zed_node/rgb/color/rect/camera_info", 10,
            [this](const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
                cv::Mat K = cv::Mat(3, 3, CV_64F, (void*)msg->k.data()).clone();
                calibrator_->updateIntrinsics(K);
            });
    }

    void runOfflineCalibration(const std::string& dir) {
        RCLCPP_INFO(this->get_logger(), "Starting Batch Calibration from: %s", dir.c_str());

        std::vector<std::vector<cv::Point2f>> all_img_pts;
        std::vector<LidarBoard> all_lidar_boards;
        std::vector<std::string> valid_bases;

        for (const auto& entry : fs::directory_iterator(dir)) {
            if (entry.path().extension() == ".png") {
                std::string base_name = entry.path().stem().string();
                if (base_name.find("_projected") != std::string::npos) continue; // Skip already projected images

                std::string pcd_path = entry.path().parent_path().string() + "/" + base_name + ".pcd";

                if (fs::exists(pcd_path)) {
                    cv::Mat img = cv::imread(entry.path().string());
                    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
                    if (pcl::io::loadPCDFile(pcd_path, *cloud) == -1) continue;

                    std::vector<cv::Point2f> img_corners;
                    std::string prefix = save_debug_data_ ? base_name : "";

                    bool img_ok = calibrator_->extractImageCorners(img, img_corners, prefix);
                    LidarBoard board = calibrator_->extractLidarBoard(cloud, prefix);

                    if (img_ok && board.found) {
                        all_img_pts.push_back(img_corners);
                        all_lidar_boards.push_back(board);
                        valid_bases.push_back(base_name);
                        RCLCPP_INFO(this->get_logger(), "[OK] Processed pair: %s", base_name.c_str());
                    } else {
                        RCLCPP_WARN(this->get_logger(), "[SKIP] %s (Img: %s, PC: %s)", 
                                   base_name.c_str(), img_ok ? "OK" : "FAIL", board.found ? "OK" : "FAIL");
                    }
                }
            }
        }

        if (all_img_pts.size() >= 5) {
            if (calibrator_->solveExtrinsics(all_img_pts, all_lidar_boards)) {
                auto metrics = calibrator_->computeMetrics(all_img_pts, all_lidar_boards);
                try {
                    calibrator_->saveResults("calibration_results.yaml", metrics);
                } catch (const std::exception& e) {
                    RCLCPP_ERROR(this->get_logger(), "Failed to save calibration results: %s", e.what());
                }
                RCLCPP_INFO(this->get_logger(), "Calibration Successful! RMSE: %.3f px", metrics.rmse_pixels);

                RCLCPP_INFO(this->get_logger(), "Generating visual verification images...");
                try {
                    fs::create_directories("debug/projections");
                } catch (const std::exception& e) {
                    RCLCPP_WARN(this->get_logger(), "Failed to create debug directory: %s", e.what());
                }

                // Build a lookup: base_name -> per-frame RMSE (only for frames used in calibration)
                std::map<std::string, double> rmse_by_name;
                for (size_t i = 0; i < valid_bases.size(); ++i) {
                    double r = (i < metrics.per_frame_rmse.size()) ? metrics.per_frame_rmse[i] : -1.0;
                    rmse_by_name[valid_bases[i]] = r;
                }

                // Project ALL png/pcd pairs in the directory, not just the ones used in calibration
                std::vector<fs::path> all_entries;
                for (const auto& entry : fs::directory_iterator(dir))
                    if (entry.path().extension() == ".png")
                        all_entries.push_back(entry.path());
                std::sort(all_entries.begin(), all_entries.end()); // deterministic order

                int saved_projections = 0;
                for (const auto& png_path : all_entries) {
                    std::string base_name = png_path.stem().string();
                    if (base_name.find("_projected") != std::string::npos) continue;

                    std::string pcd_path = png_path.parent_path().string() + "/" + base_name + ".pcd";
                    if (!fs::exists(pcd_path)) {
                        RCLCPP_WARN(this->get_logger(), "No PCD for %s, skipping projection", base_name.c_str());
                        continue;
                    }

                    cv::Mat img = cv::imread(png_path.string());
                    if (img.empty()) {
                        RCLCPP_WARN(this->get_logger(), "Cannot read image %s, skipping", base_name.c_str());
                        continue;
                    }

                    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
                    if (pcl::io::loadPCDFile(pcd_path, *cloud) == -1) {
                        RCLCPP_WARN(this->get_logger(), "Cannot read PCD %s, skipping", base_name.c_str());
                        continue;
                    }

                    // If this frame was used in calibration, annotate with its RMSE.
                    // If it was skipped (board not found, or not selected), show -1 = no annotation.
                    auto it = rmse_by_name.find(base_name);
                    double frame_rmse = (it != rmse_by_name.end()) ? it->second : -1.0;

                    LidarBoard matched_board;
                    int valid_idx = -1;
                    for (size_t i = 0; i < valid_bases.size(); ++i) {
                        if (valid_bases[i] == base_name) {
                            valid_idx = static_cast<int>(i);
                            break;
                        }
                    }
                    if (valid_idx != -1 && valid_idx < static_cast<int>(all_lidar_boards.size())) {
                        matched_board = all_lidar_boards[valid_idx];
                    }

                    calibrator_->projectPointsDebug(cloud, img, frame_rmse, matched_board);
                    std::string out_path = "debug/projections/" + base_name + "_projected.png";
                    try {
                        cv::imwrite(out_path, img);
                        saved_projections++;
                    } catch (const std::exception& e) {
                        RCLCPP_WARN(this->get_logger(), "Failed to write projection image: %s", e.what());
                    }
                    RCLCPP_DEBUG(this->get_logger(), "Saved projection: %s%s",
                        out_path.c_str(),
                        frame_rmse >= 0 ? (" (calibration frame, RMSE: " + std::to_string(frame_rmse).substr(0,5) + " px)").c_str()
                                        : " (non-calibration frame)");
                }
                if (saved_projections > 0) {
                    RCLCPP_INFO(this->get_logger(), "Successfully saved %d projection verification images to debug/projections/", saved_projections);
                }
            } else {
                RCLCPP_ERROR(this->get_logger(), "Extrinsic solver failed to find a consistent solution (Found < 3 inliers in RANSAC).");
            }
        } else {
            RCLCPP_ERROR(this->get_logger(), "Insufficient valid frames (Found %zu, need 5+)", all_img_pts.size());
        }
    }

    cv::Mat last_image_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr last_cloud_{std::make_shared<pcl::PointCloud<pcl::PointXYZI>>()};
    bool save_debug_data_;
    std::unique_ptr<Calibrator> calibrator_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pc_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CalibrationNode>());
    rclcpp::shutdown();
    return 0;
}
