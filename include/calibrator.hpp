#ifndef CALIBRATOR_HPP
#define CALIBRATOR_HPP

#include <rclcpp/rclcpp.hpp>
#include <opencv2/opencv.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/common/common.h>
#include <pcl/common/pca.h>
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <array>
#include <string>
#include <vector>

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
 * @brief Configuration parameters. The defaults are the same as in config/params.yaml.
 */
struct CalibrationConfig {
    int board_width = 10;                    ///< Number of internal corners along the board width.
    int board_height = 7;                    ///< Number of internal corners along the board height.
    double square_size = 0.025;              ///< Side of a square (m).
    double board_dimension_width = 0.386;    ///< Physical board width (m).
    double board_dimension_height = 0.274;   ///< Physical board height (m).
    double cluster_tolerance = 0.08;         ///< Euclidean clustering distance (m).
    int min_cluster_size = 50;
    int max_cluster_size = 2000;
    double intensity_threshold = 9.0;        ///< Intensity of the white squares.
    double intensity_segmentation_threshold = 8.0; ///< Points below this intensity are discarded.
    bool use_intensity_refinement = false;    ///< Intensity-weighted board centre.
    double horizon_weight = 100.0;           ///< Prior on a level mounting: 1 deg of tilt costs weight * 0.0175.

    double roi_x_min = -2.5, roi_x_max = 2.5;
    double roi_y_min = 0.5, roi_y_max = 5.0;
    double roi_z_min = -1.0, roi_z_max = 1.5;

    double ransac_plane_distance_threshold = 0.02;
    int ransac_plane_min_inliers = 20;
    double ransac_pose_rotation_threshold = 0.3;    ///< (rad)
    double ransac_pose_translation_threshold = 0.3; ///< (m)
    int ransac_pose_min_inliers = 3;
    double pnp_max_reprojection_error = 8.0;        ///< (px)

    cv::Mat K;                               ///< Camera intrinsic matrix.
    cv::Mat D;                               ///< Distortion coefficients.
    cv::Size image_size{960, 540};           ///< Resolution K refers to.
};

/**
 * @struct CalibrationFrame
 * @brief Detections of one image / point cloud pair.
 */
struct CalibrationFrame {
    std::string name;
    std::vector<cv::Point2f> corners;
    std::vector<LidarBoard> candidates;      ///< Every cluster with the size of the board.
};

/**
 * @struct CalibrationMetrics
 * @brief Quality of a calibration. All errors are in pixels.
 *
 * The solver also estimates a small offset of the board in every frame, because the LiDAR locates the
 * pattern only to about 1 cm. Those offsets absorb most of the error, so rmse_with_offsets says how well
 * the model fits, not how accurate the extrinsics are. Use rmse and rmse_leave_one_out for that.
 */
struct CalibrationMetrics {
    double rmse_with_offsets = 0.0;          ///< Fit residual, with the per-frame offsets applied.
    double rmse = 0.0;                       ///< Error of the extrinsics alone.
    double rmse_leave_one_out = 0.0;         ///< Error on frames that were not used to calibrate.
    double max_error = 0.0;                  ///< Worst corner, extrinsics alone.
    int frames_used = 0;
    std::vector<double> per_frame_rmse;      ///< Extrinsics alone, one per input frame; -1 when not used.
    /// Jackknife standard deviation of: pitch, yaw, roll (deg), tx, ty, tz (m) in the camera frame.
    std::array<double, 6> std_dev{};
    std::vector<std::string> warnings;       ///< Reasons not to trust the result.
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
        for (int i = 0; i < 8; ++i) d_[i] = (i < static_cast<int>(D.total())) ? D.at<double>(i) : 0.0;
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
    explicit Calibrator(const CalibrationConfig& config);
    
    /**
     * @brief Extracts chessboard corners from an image.
     * @param image Input image.
     * @param corners Output detected corners.
     * @param debug_prefix Prefix for debug images.
     * @return True if corners were found.
     */
    bool extractImageCorners(const cv::Mat& image, std::vector<cv::Point2f>& corners, const std::string& debug_prefix = "");

    /**
     * @brief Finds every cluster with the size of the calibration board.
     *
     * Background objects can have the same size, so the choice is left to solveExtrinsics, which keeps
     * the candidate that agrees with the other frames.
     */
    std::vector<LidarBoard> extractLidarBoards(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, const std::string& debug_prefix = "");

    /// Board with the corner grid built from its centre and axes (ex right, ey up).
    LidarBoard makeBoard(const Eigen::Vector3f& center, const Eigen::Vector3f& ex, const Eigen::Vector3f& ey, const Eigen::Vector3f& normal) const;

    /**
     * @brief Estimates the extrinsics (P_camera = R * P_lidar + t) from all the frames.
     * @return False if there is no consensus or the optimisation does not converge.
     */
    bool solveExtrinsics(const std::vector<CalibrationFrame>& frames);

    /// Quality of the last solution. Solves the problem once more per frame (leave-one-out).
    CalibrationMetrics computeMetrics() const;

    /// Projects the cloud on the image with depth buffering; frame_rmse < 0 is not printed.
    void projectPointsDebug(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, cv::Mat& image, double frame_rmse = -1.0, const LidarBoard& board = LidarBoard()) const;

    /// Board used in a frame, or a board with found = false.
    LidarBoard selectedBoard(size_t frame) const;

    /**
     * @brief Saves the extrinsics as a ROS parameter file that the other nodes can load directly.
     * @param source Where the data come from, written in the file.
     * @return False if the file cannot be written.
     */
    bool saveResults(const std::string& path, const CalibrationMetrics& metrics, const std::string& source) const;

    const cv::Mat& rotation() const { return R_; }
    const cv::Mat& translation() const { return t_; }

private:
    using Pose = std::array<double, 6>;      ///< Angle-axis and translation.
    using Offsets = std::array<double, 4>;   ///< dx, dy, dz, da of the board in its own plane.

    struct Selection {
        int candidate = -1;
        int orientation = 0;                 ///< bit 0: columns reversed, bit 1: rows reversed.
    };

    /// Non-linear refinement on the selected frames, optionally leaving one out.
    bool refine(Pose& pose, std::vector<Offsets>& offsets, int excluded_frame = -1) const;
    std::vector<cv::Point3f> objectPoints(const LidarBoard& board, int orientation, const Offsets& offsets = {}) const;
    std::vector<double> squaredErrors(size_t frame, const Pose& pose, const Offsets& offsets = {}) const;

    CalibrationConfig config_;
    cv::Mat R_, t_;
    Pose pose_{};
    std::vector<CalibrationFrame> frames_;
    std::vector<Selection> selection_;
    std::vector<Offsets> offsets_;
};

#endif
