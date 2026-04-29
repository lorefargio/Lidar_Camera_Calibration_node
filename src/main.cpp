#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <cv_bridge/cv_bridge.h>
#include <pcl_conversions/pcl_conversions.h>
#include "calibrator.hpp"

class CalibrationNode : public rclcpp::Node {
public:
    CalibrationNode() : Node("lidar_camera_calibration_node") {
        CalibrationConfig config;
        this->declare_parameter("board_width", 9);
        this->declare_parameter("board_height", 6);
        this->declare_parameter("intensity_threshold", 50.0);
        
        config.board_width = this->get_parameter("board_width").as_int();
        config.board_height = this->get_parameter("board_height").as_int();
        config.intensity_threshold = this->get_parameter("intensity_threshold").as_double();
        config.cluster_tolerance = 0.05;
        config.min_cluster_size = 100;
        config.max_cluster_size = 10000;
        config.K = cv::Mat::eye(3, 3, CV_64F);
        config.D = cv::Mat::zeros(1, 5, CV_64F);

        calibrator_ = std::make_unique<Calibrator>(config);

        img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/zed/zed_node/rgb/color/rect/image", 10, 
            std::bind(&CalibrationNode::imageCallback, this, std::placeholders::_1));
            
        pc_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/lidar_points", 10, 
            std::bind(&CalibrationNode::cloudCallback, this, std::placeholders::_1));

        info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "/zed/zed_node/rgb/color/rect/camera_info", 10,
            [this](const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
                cv::Mat K = cv::Mat(3, 3, CV_64F, (void*)msg->k.data()).clone();
                calibrator_->updateIntrinsics(K);
            });

        RCLCPP_INFO(this->get_logger(), "Calibration Node Ready. Press 's' to capture frame, 'c' to calibrate.");
    }

private:
    void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
        last_image_ = cv_bridge::toCvCopy(msg, "bgr8")->image;
        cv::imshow("Live Feed", last_image_);
        char key = cv::waitKey(1);
        if (key == 's') captureFrame();
        if (key == 'c') runCalibration();
    }

    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        pcl::fromROSMsg(*msg, *last_cloud_);
    }

    void captureFrame() {
        std::vector<cv::Point2f> img_corners;
        std::vector<pcl::PointXYZ> pc_corners;

        if (calibrator_->extractImageCorners(last_image_, img_corners) &&
            calibrator_->extractLidarCorners(last_cloud_, pc_corners)) {
            all_img_pts_.push_back(img_corners);
            all_pc_pts_.push_back(pc_corners);
            RCLCPP_INFO(this->get_logger(), "Captured frame %zu", all_img_pts_.size());
        } else {
            RCLCPP_ERROR(this->get_logger(), "Failed to detect board in both sensors!");
        }
    }

    void runCalibration() {
        if (all_img_pts_.size() < 5) {
            RCLCPP_WARN(this->get_logger(), "Need at least 5 frames!");
            return;
        }
        calibrator_->solveExtrinsics(all_img_pts_, all_pc_pts_);
        calibrator_->saveResults("calibration_results.yaml");
        RCLCPP_INFO(this->get_logger(), "Calibration Complete! Results saved.");
    }

    cv::Mat last_image_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr last_cloud_{new pcl::PointCloud<pcl::PointXYZI>};
    std::vector<std::vector<cv::Point2f>> all_img_pts_;
    std::vector<std::vector<pcl::PointXYZ>> all_pc_pts_;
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
