#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <cv_bridge/cv_bridge.h>
#include <pcl_conversions/pcl_conversions.h>
#include "calibrator.hpp"

class CalibrationNode : public rclcpp::Node {
public:
    CalibrationNode() : Node("lidar_camera_calibration_node") {
        // Parameters
        this->declare_parameter("board_width", 9);
        this->declare_parameter("board_height", 6);
        
        cv::Size board_size(this->get_parameter("board_width").as_int(), 
                            this->get_parameter("board_height").as_int());

        // Hardcoded intrinsics for ZED2i (example - should be loaded from yaml)
        cv::Mat K = (cv::Mat_<double>(3,3) << 525.0, 0, 640.0, 0, 525.0, 360.0, 0, 0, 1);
        
        calibrator_ = std::make_unique<Calibrator>(K, board_size);

        // Subscriptions
        img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/zed/zed_node/left/image_rect_color", 10, 
            std::bind(&CalibrationNode::imageCallback, this, std::placeholders::_1));
            
        pc_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/hesai/pandar", 10, 
            std::bind(&CalibrationNode::cloudCallback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Calibration Node Initialized.");
    }

private:
    void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
        last_image_ = cv_bridge::toCvCopy(msg, "bgr8")->image;
    }

    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *cloud);

        if (!last_image_.empty()) {
            cv::Mat vis_img = last_image_.clone();
            calibrator_->projectPoints(cloud, vis_img);
            cv::imshow("Calibration Projection", vis_img);
            cv::waitKey(1);
        }
    }

    cv::Mat last_image_;
    std::unique_ptr<Calibrator> calibrator_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pc_sub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CalibrationNode>());
    rclcpp::shutdown();
    return 0;
}
