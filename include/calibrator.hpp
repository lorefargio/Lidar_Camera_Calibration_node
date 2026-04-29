#ifndef CALIBRATOR_HPP
#define CALIBRATOR_HPP

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <opencv2/opencv.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <ceres/ceres.h>

struct ReprojectionError {
    ReprojectionError(double u, double v, double x, double y, double z, const cv::Mat& K)
        : u_(u), v_(v), x_(x), y_(y), z_(z), K_(K) {}

    template <typename T>
    bool operator()(const T* const camera_rotation, const T* const camera_translation, T* residuals) const {
        // Implementation of the reprojection error for Ceres optimization
        // Rotation: Angle-axis or Quaternion
        // Translation: 3D vector
        return true; 
    }

    double u_, v_, x_, y_, z_;
    cv::Mat K_;
};

class Calibrator {
public:
    Calibrator(const cv::Mat& camera_intrinsics, const cv::Size& board_size);
    
    // Process image to find checkerboard corners
    bool extractImageCorners(const cv::Mat& image, std::vector<cv::Point2f>& corners);
    
    // Process point cloud to find checkerboard plane and corners
    bool extractLidarCorners(const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, std::vector<pcl::PointXYZ>& corners);
    
    // Solve for extrinsic parameters (R, t)
    void solveExtrinsics(const std::vector<std::vector<cv::Point2f>>& all_image_points,
                        const std::vector<std::vector<pcl::PointXYZ>>& all_lidar_points);

private:
    cv::Mat K_;
    cv::Size board_size_;
    cv::Mat R_, t_;
};

#endif
