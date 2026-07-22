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

/**
 * @struct LidarBoard
 * @brief Represents the detected calibration board in the LiDAR point cloud.
 */
struct LidarBoard {
    std::vector<pcl::PointXYZ> internal_corners; ///< 3D coordinates of the board's internal corners.
    Eigen::Vector3f center;                     ///< Centroid of the board.
    Eigen::Vector3f ex;                         ///< X-axis of the board's local coordinate system.
    Eigen::Vector3f ey;                         ///< Y-axis of the board's local coordinate system.
    Eigen::Vector3f normal;                     ///< Normal vector to the board plane.
    bool found = false;                         ///< Flag indicating if the board was successfully detected.
};

/**
 * @struct CalibrationConfig
 * @brief Configuration parameters for the calibration process.
 */
struct CalibrationConfig {
    int board_width;                  ///< Number of internal corners in the board's width.
    int board_height;                 ///< Number of internal corners in the board's height.
    double square_size;               ///< Size of a single square on the chessboard in meters.
    double board_dimension_width;      ///< Physical width of the board in meters.
    double board_dimension_height;     ///< Physical height of the board in meters.
    double cluster_tolerance;         ///< Euclidean clustering distance threshold.
    int min_cluster_size;             ///< Minimum number of points for a cluster.
    int max_cluster_size;             ///< Maximum number of points for a cluster.
    float intensity_threshold;        ///< Intensity threshold for chessboard pattern detection.
    float intensity_segmentation_threshold; ///< Threshold for initial point cloud filtering.
    bool use_intensity_refinement;    ///< Enable intensity-based centroid refinement.
    double horizon_weight;            ///< Weight for the horizon constraint in optimization.
    
    double roi_x_min, roi_x_max;      ///< Region of Interest in X-axis (meters).
    double roi_y_min, roi_y_max;      ///< Region of Interest in Y-axis (meters).
    double roi_z_min, roi_z_max;      ///< Region of Interest in Z-axis (meters).

    double ransac_plane_distance_threshold; ///< Distance threshold for PCL plane RANSAC.
    int ransac_plane_min_inliers;          ///< Minimum number of inliers for a valid plane.
    double ransac_pose_rotation_threshold;  ///< Rotation similarity threshold for pose RANSAC.
    double ransac_pose_translation_threshold; ///< Translation similarity threshold for pose RANSAC.
    int ransac_pose_min_inliers;           ///< Minimum inliers for pose RANSAC to succeed.
    int ransac_pose_iterations;            ///< Iterations for pose RANSAC.
    double pnp_max_reprojection_error;     ///< Maximum mean reprojection error for candidate pose.

    cv::Mat K;                        ///< Camera intrinsic matrix.
    cv::Mat D;                        ///< Camera distortion coefficients.
};

/**
 * @struct CalibrationMetrics
 * @brief Results and quality metrics of the calibration.
 */
struct CalibrationMetrics {
    double rmse_pixels;               ///< Root Mean Square Error in pixels.
    double max_error_pixels;          ///< Maximum reprojection error in pixels.
    int successful_frames;            ///< Number of frames successfully used for calibration.
    std::vector<double> per_frame_rmse; ///< RMSE for each individual frame.
};

/**
 * @struct ReprojectionCost
 * @brief Cost function for Ceres Solver to minimize reprojection error.
 */
struct ReprojectionCost {
    /**
     * @brief Constructor for ReprojectionCost.
     * @param u Measured pixel x-coordinate.
     * @param v Measured pixel y-coordinate.
     * @param rel_x Relative x-coordinate on the board.
     * @param rel_y Relative y-coordinate on the board.
     * @param center Centroid of the board in LiDAR frame.
     * @param K Camera matrix.
     * @param D Distortion coefficients.
     * @param ex Local X-axis of the board.
     * @param ey Local Y-axis of the board.
     * @param normal Normal of the board.
     */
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

    /**
     * @brief Operator () for Ceres Solver.
     */
    template <typename T>
    bool operator()(const T* const camera_rotation, const T* const camera_translation, 
                    const T* const frame_params, T* residuals) const {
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

/**
 * @class Calibrator
 * @brief Handles the calibration process between LiDAR and Camera.
 */
class Calibrator {
public:
    /**
     * @brief Constructor for Calibrator.
     * @param config Calibration configuration.
     */
    Calibrator(const CalibrationConfig& config);
    
    /**
     * @brief Extracts chessboard corners from an image.
     * @param image Input image.
     * @param corners Output detected corners.
     * @param debug_prefix Prefix for debug images.
     * @return True if corners were found.
     */
    bool extractImageCorners(const cv::Mat& image, std::vector<cv::Point2f>& corners, const std::string& debug_prefix = "");

    /**
     * @brief Detects the calibration board in a LiDAR point cloud.
     * @param cloud Input point cloud.
     * @param debug_prefix Prefix for debug files.
     * @return LidarBoard object containing board details.
     */
    LidarBoard extractLidarBoard(const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, const std::string& debug_prefix = "");
    
    /**
     * @brief Solves for extrinsic parameters (R, t) using batch optimization.
     * @param all_image_points Detected corners for all frames.
     * @param all_lidar_boards Detected LiDAR boards for all frames.
     * @return True if optimization succeeded.
     */
    bool solveExtrinsics(const std::vector<std::vector<cv::Point2f>>& all_image_points,
                        const std::vector<LidarBoard>& all_lidar_boards);
                        
    /**
     * @brief Projects LiDAR points onto an image using current extrinsics.
     * @param cloud Input point cloud.
     * @param image Image to draw projections on.
     */
    void projectPoints(const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, cv::Mat& image);

    /**
     * @brief Advanced projection with depth buffering and RMSE annotation.
     * @param cloud Input point cloud.
     * @param image Image to draw projections on.
     * @param frame_rmse RMSE of the current frame to display.
     * @param board The detected LiDAR chessboard target for occlusion masking.
     */
    void projectPointsDebug(const pcl::PointCloud<pcl::PointXYZI>::Ptr cloud, cv::Mat& image, double frame_rmse = -1.0, const LidarBoard& board = LidarBoard());

    /**
     * @brief Updates camera intrinsics.
     * @param K New camera matrix.
     */
    void updateIntrinsics(const cv::Mat& K) { config_.K = K; }

    /**
     * @brief Computes calibration quality metrics.
     * @param image_points Detected image corners.
     * @param all_lidar_boards Detected LiDAR boards.
     * @return CalibrationMetrics structure.
     */
    CalibrationMetrics computeMetrics(const std::vector<std::vector<cv::Point2f>>& image_points,
                                    const std::vector<LidarBoard>& all_lidar_boards);

    /**
     * @brief Saves calibration results to a YAML file.
     * @param file_path Destination path.
     * @param metrics Calculated metrics.
     */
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
