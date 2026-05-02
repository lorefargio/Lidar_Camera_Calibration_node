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
#include <ceres/rotation.h>

struct CalibrationConfig {
    int board_width;
    int board_height;
    double square_size;
    double board_dimension_width;
    double board_dimension_height;
    double cluster_tolerance;
    int min_cluster_size;
    int max_cluster_size;
    float intensity_threshold; 
    
    // LiDAR ROI
    double roi_x_min, roi_x_max;
    double roi_y_min, roi_y_max;
    double roi_z_min, roi_z_max;

    cv::Mat K;
    cv::Mat D;
};

struct CalibrationMetrics {
    double rmse_pixels;
    double max_error_pixels;
    int successful_frames;
    std::vector<double> per_frame_rmse;
};

struct ReprojectionCost {
    ReprojectionCost(double u, double v, double x, double y, double z, 
                     const cv::Mat& K, const cv::Mat& D,
                     const Eigen::Vector3f& ex, const Eigen::Vector3f& ey)
        : u_(u), v_(v), x_(x), y_(y), z_(z), 
          fx_(K.at<double>(0,0)), fy_(K.at<double>(1,1)), 
          cx_(K.at<double>(0,2)), cy_(K.at<double>(1,2)),
          ex_(ex), ey_(ey) {
        
        for(int i=0; i<8; ++i) d_[i] = (i < D.total()) ? D.at<double>(i) : 0.0;
    }

    template <typename T>
    bool operator()(const T* const camera_rotation, const T* const camera_translation, 
                    const T* const frame_offset, T* residuals) const {
        // Point in LiDAR frame: P = P_base + dx*ex + dy*ey
        T p_l[3];
        p_l[0] = T(x_) + frame_offset[0] * T(ex_.x()) + frame_offset[1] * T(ey_.x());
        p_l[1] = T(y_) + frame_offset[0] * T(ex_.y()) + frame_offset[1] * T(ey_.y());
        p_l[2] = T(z_) + frame_offset[0] * T(ex_.z()) + frame_offset[1] * T(ey_.z());

        T p_c[3];
        ceres::AngleAxisRotatePoint(camera_rotation, p_l, p_c);
        p_c[0] += camera_translation[0];
        p_c[1] += camera_translation[1];
        p_c[2] += camera_translation[2];

        T xp = p_c[0] / p_c[2];
        T yp = p_c[1] / p_c[2];

        T r2 = xp*xp + yp*yp;
        T r4 = r2*r2;
        T r6 = r2*r4;
        T radial = (T(1.0) + T(d_[0])*r2 + T(d_[1])*r4 + T(d_[4])*r6) / 
                   (T(1.0) + T(d_[5])*r2 + T(d_[6])*r4 + T(d_[7])*r6);
        T dx = xp * radial + T(2.0)*T(d_[2])*xp*yp + T(d_[3])*(r2 + T(2.0)*xp*xp);
        T dy = yp * radial + T(d_[2])*(r2 + T(2.0)*yp*yp) + T(2.0)*T(d_[3])*xp*yp;

        residuals[0] = T(fx_) * dx + T(cx_) - T(u_);
        residuals[1] = T(fy_) * dy + T(cy_) - T(v_);
        return true;
    }

    double u_, v_, x_, y_, z_;
    double fx_, fy_, cx_, cy_;
    double d_[8];
    Eigen::Vector3f ex_, ey_; // Plane basis vectors
};

class Calibrator {
public:
    Calibrator(const CalibrationConfig& config);
    
    bool extractImageCorners(const cv::Mat& image, std::vector<cv::Point2f>& corners, const std::string& debug_prefix = "");
    bool extractLidarCorners(const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, std::vector<pcl::PointXYZ>& corners, const std::string& debug_prefix = "");
    
    void solveExtrinsics(const std::vector<std::vector<cv::Point2f>>& all_image_points,
                        const std::vector<std::vector<pcl::PointXYZ>>& all_lidar_points);
                        
    void projectPoints(const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, cv::Mat& image);
    void updateIntrinsics(const cv::Mat& K) { config_.K = K; }
    CalibrationMetrics computeMetrics(const std::vector<std::vector<cv::Point2f>>& image_points,
                                    const std::vector<std::vector<pcl::PointXYZ>>& lidar_points);
    void saveResults(const std::string& file_path);

private:
    CalibrationConfig config_;
    cv::Mat R_, t_;
    double rotation_aa_[3]; 
    double translation_[3];
    std::vector<std::array<double, 2>> frame_offsets_;
    std::vector<std::pair<Eigen::Vector3f, Eigen::Vector3f>> frame_bases_;
};

#endif
