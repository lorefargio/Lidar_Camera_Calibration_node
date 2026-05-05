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

struct LidarBoard {
    std::vector<pcl::PointXYZ> internal_corners;
    Eigen::Vector3f center;
    Eigen::Vector3f ex;
    Eigen::Vector3f ey;
    Eigen::Vector3f normal;
    bool found = false;
};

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
    float intensity_segmentation_threshold;
    bool use_intensity_refinement;
    double horizon_weight;
    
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
    ReprojectionCost(double u, double v, float rel_x, float rel_y, 
                     const Eigen::Vector3f& center,
                     const cv::Mat& K, const cv::Mat& D,
                     const Eigen::Vector3f& ex, const Eigen::Vector3f& ey,
                     const Eigen::Vector3f& normal)
        : u_(u), v_(v), rel_x_(rel_x), rel_y_(rel_y), center_(center),
          fx_(K.at<double>(0,0)), fy_(K.at<double>(1,1)), 
          cx_(K.at<double>(0,2)), cy_(K.at<double>(1,2)),
          ex_(ex), ey_(ey), normal_(normal) {
        for(int i=0; i<8; ++i) d_[i] = (i < D.total()) ? D.at<double>(i) : 0.0;
    }

    template <typename T>
    bool operator()(const T* const camera_rotation, const T* const camera_translation, 
                    const T* const frame_params, T* residuals) const {
        // frame_params: [dx, dy, dz, da] 
        // dz is along the normal
        T dx = frame_params[0];
        T dy = frame_params[1];
        T dz = frame_params[2];
        T da = frame_params[3];

        T cos_a = ceres::cos(da);
        T sin_a = ceres::sin(da);
        
        T lx = T(rel_x_) * cos_a - T(rel_y_) * sin_a + dx;
        T ly = T(rel_x_) * sin_a + T(rel_y_) * cos_a + dy;

        T p_l[3];
        p_l[0] = T(center_.x()) + lx * T(ex_.x()) + ly * T(ey_.x()) + dz * T(normal_.x());
        p_l[1] = T(center_.y()) + lx * T(ex_.y()) + ly * T(ey_.y()) + dz * T(normal_.y());
        p_l[2] = T(center_.z()) + lx * T(ex_.z()) + ly * T(ey_.z()) + dz * T(normal_.z());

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
        T dpx = xp * radial + T(2.0)*T(d_[2])*xp*yp + T(d_[3])*(r2 + T(2.0)*xp*xp);
        T dpy = yp * radial + T(d_[2])*(r2 + T(2.0)*yp*yp) + T(2.0)*T(d_[3])*xp*yp;

        residuals[0] = T(fx_) * dpx + T(cx_) - T(u_);
        residuals[1] = T(fy_) * dpy + T(cy_) - T(v_);
        return true;
    }

    double u_, v_;
    float rel_x_, rel_y_;
    Eigen::Vector3f center_;
    double fx_, fy_, cx_, cy_;
    double d_[8];
    Eigen::Vector3f ex_, ey_, normal_;
};

class Calibrator {
public:
    Calibrator(const CalibrationConfig& config);
    
    bool extractImageCorners(const cv::Mat& image, std::vector<cv::Point2f>& corners, const std::string& debug_prefix = "");
    LidarBoard extractLidarBoard(const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, const std::string& debug_prefix = "");
    
    bool solveExtrinsics(const std::vector<std::vector<cv::Point2f>>& all_image_points,
                        const std::vector<LidarBoard>& all_lidar_boards);
                        
    void projectPoints(const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, cv::Mat& image);
    void projectPointsDebug(const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, cv::Mat& image, double frame_rmse = -1.0);
    void updateIntrinsics(const cv::Mat& K) { config_.K = K; }
    CalibrationMetrics computeMetrics(const std::vector<std::vector<cv::Point2f>>& image_points,
                                    const std::vector<LidarBoard>& all_lidar_boards);
    void saveResults(const std::string& file_path, const CalibrationMetrics& metrics);

private:
    CalibrationConfig config_;
    cv::Mat R_, t_;
    double rotation_aa_[3]; 
    double translation_[3];
    int consensus_orient_ = -1;
    std::vector<std::array<double, 4>> frame_params_; // dx, dy, dz, da
    std::vector<LidarBoard> all_lidar_boards_;
    std::vector<int> best_frame_orients_;
};

#endif
