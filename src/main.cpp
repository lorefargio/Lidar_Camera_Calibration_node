#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <cv_bridge/cv_bridge.h>
#include <pcl_conversions/pcl_conversions.h>
#include "calibrator.hpp"

class CalibrationNode : public rclcpp::Node {
public:
    CalibrationNode() : Node("lidar_camera_calibration_node") {
        CalibrationConfig config;

        // Checkerboard Parameters
        this->declare_parameter("board_width", 9);
        this->declare_parameter("board_height", 6);
        this->declare_parameter("square_size", 0.05);
        config.board_width = this->get_parameter("board_width").as_int();
        config.board_height = this->get_parameter("board_height").as_int();
        config.square_size = this->get_parameter("square_size").as_double();

        // LiDAR Preprocessing Parameters
        this->declare_parameter("cluster_tolerance", 0.05);
        this->declare_parameter("min_cluster_size", 100);
        this->declare_parameter("max_cluster_size", 10000);
        config.cluster_tolerance = this->get_parameter("cluster_tolerance").as_double();
        config.min_cluster_size = this->get_parameter("min_cluster_size").as_int();
        config.max_cluster_size = this->get_parameter("max_cluster_size").as_int();

        // Intrinsic Parameters (Loading as flat vectors from YAML)
        this->declare_parameter("camera_matrix", std::vector<double>{525.0, 0.0, 640.0, 0.0, 525.0, 360.0, 0.0, 0.0, 1.0});
        this->declare_parameter("distortion_coefficients", std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0});
        
        auto k_vec = this->get_parameter("camera_matrix").as_double_array();
        auto d_vec = this->get_parameter("distortion_coefficients").as_double_array();
        
        config.K = cv::Mat(3, 3, CV_64F, k_vec.data()).clone();
        config.D = cv::Mat(1, d_vec.size(), CV_64F, d_vec.data()).clone();

        calibrator_ = std::make_unique<Calibrator>(config);

        img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/zed/zed_node/rgb/color/rect/image", 10, 
            std::bind(&CalibrationNode::imageCallback, this, std::placeholders::_1));
            
        pc_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/lidar_points", 10, 
            std::bind(&CalibrationNode::cloudCallback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Calibration Node Initialized with YAML parameters.");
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
