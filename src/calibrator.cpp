#include "calibrator.hpp"
#include <pcl/filters/passthrough.h>
#include <pcl/common/common.h>

Calibrator::Calibrator(const cv::Mat& camera_intrinsics, const cv::Size& board_size) 
    : K_(camera_intrinsics), board_size_(board_size) {}

bool Calibrator::extractImageCorners(const cv::Mat& image, std::vector<cv::Point2f>& corners) {
    bool found = cv::findChessboardCornersSB(image, board_size_, corners, cv::CALIB_CB_ACCURACY);
    return found;
}

bool Calibrator::extractLidarCorners(const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, std::vector<pcl::PointXYZ>& corners) {
    // 1. RANSAC Plane Fitting
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(0.02);
    seg.setInputCloud(cloud);
    seg.segment(*inliers, *coefficients);

    if (inliers->indices.empty()) return false;

    // 2. Clustering to isolate the board
    // (Omitted for brevity, but crucial for robustness)

    // 3. Extract boundary/corners
    // This is the most complex part of LiDAR-based calibration.
    // We project points to the 2D plane and find the bounding rectangle.
    return true;
}

void Calibrator::projectPoints(const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, cv::Mat& image) {
    if (R_.empty() || t_.empty()) return;

    for (const auto& pt : cloud->points) {
        // Transform point to camera frame
        cv::Mat pt_l = (cv::Mat_<double>(3, 1) << pt.x, pt.y, pt.z);
        cv::Mat pt_c = R_ * pt_l + t_;

        if (pt_c.at<double>(2) <= 0) continue; // Skip points behind camera

        // Project to image plane
        double x = pt_c.at<double>(0);
        double y = pt_c.at<double>(1);
        double z = pt_c.at<double>(2);

        int u = static_cast<int>(K_.at<double>(0, 0) * x / z + K_.at<double>(0, 2));
        int v = static_cast<int>(K_.at<double>(1, 1) * y / z + K_.at<double>(1, 2));

        if (u >= 0 && u < image.cols && v >= 0 && v < image.rows) {
            // Colorize by distance (Z-axis in camera frame)
            float dist = std::sqrt(x*x + y*y + z*z);
            cv::circle(image, cv::Point(u, v), 2, cv::Scalar(0, 255 - dist * 10, dist * 20), -1);
        }
    }
}
