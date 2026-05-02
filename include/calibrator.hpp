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

// Ceres Cost Function with Distortion
struct ReprojectionCost {
    ReprojectionCost(double u, double v, double x, double y, double z, const cv::Mat& K, const cv::Mat& D)
        : u_(u), v_(v), x_(x), y_(y), z_(z), 
          fx_(K.at<double>(0,0)), fy_(K.at<double>(1,1)), 
          cx_(K.at<double>(0,2)), cy_(K.at<double>(1,2)) {
        
        for(int i=0; i<8; ++i) d_[i] = (i < D.total()) ? D.at<double>(i) : 0.0;
        dist_model_size_ = D.total();
    }

    template <typename T>
    bool operator()(const T* const camera_rotation, const T* const camera_translation, T* residuals) const {
        T p[3];
        T point[3] = {T(x_), T(y_), T(z_)};
        ceres::AngleAxisRotatePoint(camera_rotation, point, p);
        p[0] += camera_translation[0];
        p[1] += camera_translation[1];
        p[2] += camera_translation[2];

        // Project to normalized plane
        T xp = p[0] / p[2];
        T yp = p[1] / p[2];

        // Apply distortion (Brown-Conrady model)
        T r2 = xp*xp + yp*yp;
        T r4 = r2*r2;
        T r6 = r2*r4;
        
        T k1 = T(d_[0]), k2 = T(d_[1]), p1 = T(d_[2]), p2 = T(d_[3]), k3 = T(d_[4]);
        T k4 = T(d_[5]), k5 = T(d_[6]), k6 = T(d_[7]);

        T radial = (T(1.0) + k1*r2 + k2*r4 + k3*r6) / (T(1.0) + k4*r2 + k5*r4 + k6*r6);
        T dx = xp * radial + T(2.0)*p1*xp*yp + p2*(r2 + T(2.0)*xp*xp);
        T dy = yp * radial + p1*(r2 + T(2.0)*yp*yp) + T(2.0)*p2*xp*yp;

        T predicted_u = T(fx_) * dx + T(cx_);
        T predicted_v = T(fy_) * dy + T(cy_);

        residuals[0] = predicted_u - T(u_);
        residuals[1] = predicted_v - T(v_);
        return true;
    }

    double u_, v_, x_, y_, z_;
    double fx_, fy_, cx_, cy_;
    double d_[8];
    int dist_model_size_;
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
    double rotation_aa_[3]; // Angle-axis for Ceres
    double translation_[3];
};

#endif
