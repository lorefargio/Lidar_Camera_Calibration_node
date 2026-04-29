#ifndef CALIBRATOR_HPP
#define CALIBRATOR_HPP

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <opencv2/opencv.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/common/common.h>
#include <pcl/common/pca.h>
#include <ceres/ceres.h>

struct CalibrationConfig {
    // Checkerboard
    int board_width;
    int board_height;
    double square_size; // in meters

    // LiDAR Preprocessing
    double cluster_tolerance;
    int min_cluster_size;
    int max_cluster_size;

    // Intrinsics
    cv::Mat K;
    cv::Mat D;
};

class Calibrator {
public:
    Calibrator(const CalibrationConfig& config);
    
    bool extractImageCorners(const cv::Mat& image, std::vector<cv::Point2f>& corners);
    bool extractLidarCorners(const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, std::vector<pcl::PointXYZ>& corners);
    
    void solveExtrinsics(const std::vector<std::vector<cv::Point2f>>& all_image_points,
                        const std::vector<std::vector<pcl::PointXYZ>>& all_lidar_points);
                        
    void projectPoints(const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, cv::Mat& image);

private:
    CalibrationConfig config_;
    cv::Mat R_, t_;
};

#endif
