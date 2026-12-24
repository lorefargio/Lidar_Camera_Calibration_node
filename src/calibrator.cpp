#include "calibrator.hpp"
#include <pcl/io/pcd_io.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/common/pca.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/search/kdtree.h>
#include <filesystem>
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace fs = std::filesystem;

namespace {

/**
 * @struct OffsetRegularization
 * @brief Penalizes large deviations in per-frame board pose parameters.
 */
struct OffsetRegularization {
    OffsetRegularization(double weight) : weight_(weight) {}
    template <typename T>
    bool operator()(const T* const params, T* residuals) const {
        residuals[0] = T(weight_) * params[0]; // dx
        residuals[1] = T(weight_) * params[1]; // dy
        residuals[2] = T(weight_) * params[2]; // dz
        residuals[3] = T(weight_ * 2.0) * params[3]; // da
        return true;
    }
    double weight_;
};

/**
 * @struct HorizonConstraint
 * @brief Soft prior: the LiDAR z axis (up) points along the camera -y axis.
 */
struct HorizonConstraint {
    HorizonConstraint(double weight) : weight_(weight) {}
    template <typename T>
    bool operator()(const T* const camera_rotation, T* residuals) const {
        T R[9];  // column-major: R[6..8] is the LiDAR z axis in the camera frame
        ceres::AngleAxisToRotationMatrix(camera_rotation, R);
        residuals[0] = T(weight_) * R[6];
        residuals[1] = T(weight_) * (R[7] + T(1.0));
        residuals[2] = T(weight_) * R[8];
        return true;
    }
    double weight_;
};

const rclcpp::Logger kLogger = rclcpp::get_logger("lidar_camera_calibration");

/// Rotation with respect to the nominal mounting (deg, about the camera axes): pitch, yaw, roll.
std::array<double, 3> mountingAngles(const double* angle_axis) {
    double R[9];
    ceres::AngleAxisToRotationMatrix(angle_axis, R);
    const Eigen::Matrix3d rotation = Eigen::Map<Eigen::Matrix3d>(R);
    Eigen::Matrix3d nominal;
    nominal << 1, 0, 0, 0, 0, -1, 0, 1, 0;
    const Eigen::AngleAxisd delta(Eigen::Matrix3d(rotation * nominal.transpose()));
    const Eigen::Vector3d v = delta.axis() * delta.angle() * 180.0 / M_PI;
    return {v.x(), v.y(), v.z()};
}

double rootMean(const std::vector<double>& squared) {
    double sum = 0.0;
    for (double e : squared) sum += e;
    return squared.empty() ? 0.0 : std::sqrt(sum / static_cast<double>(squared.size()));
}

} // namespace

Calibrator::Calibrator(const CalibrationConfig& config) : config_(config) {
    R_ = cv::Mat::eye(3, 3, CV_64F);
    t_ = cv::Mat::zeros(3, 1, CV_64F);
}

bool Calibrator::extractImageCorners(const cv::Mat& image, std::vector<cv::Point2f>& corners, const std::string& debug_prefix) {
    cv::Size board_size(config_.board_width, config_.board_height);
    cv::Mat gray;
    if (image.channels() == 3) cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    else gray = image.clone();

    bool found = cv::findChessboardCornersSB(gray, board_size, corners, cv::CALIB_CB_ACCURACY);
    if (!found) {
        found = cv::findChessboardCorners(gray, board_size, corners, cv::CALIB_CB_ADAPTIVE_THRESH);
        if (found) {
            // The window must not reach the neighbouring corners: far boards have squares of a few pixels
            float spacing = std::numeric_limits<float>::max();
            for (size_t i = 1; i < corners.size(); ++i) {
                if (i % config_.board_width != 0) spacing = std::min<float>(spacing, cv::norm(corners[i] - corners[i - 1]));
            }
            const int half = std::clamp(static_cast<int>(spacing * 0.4f), 2, 11);
            cv::cornerSubPix(gray, corners, cv::Size(half, half), cv::Size(-1, -1),
                cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.1));
        }
    }

    if (!debug_prefix.empty()) {
        fs::create_directories("debug");
        cv::Mat debug_img = image.clone();
        cv::drawChessboardCorners(debug_img, board_size, corners, found);
        cv::imwrite("debug/" + debug_prefix + "_camera.png", debug_img);
    }
    return found;
}

LidarBoard Calibrator::makeBoard(const Eigen::Vector3f& center, const Eigen::Vector3f& ex, const Eigen::Vector3f& ey, const Eigen::Vector3f& normal) const {
    LidarBoard board;
    board.found = true;
    board.center = center;
    board.ex = ex;
    board.ey = ey;
    board.normal = normal;
    for (int i = 0; i < config_.board_height; ++i) {
        for (int j = 0; j < config_.board_width; ++j) {
            const float rx = (j - (config_.board_width - 1) / 2.0f) * config_.square_size;
            const float ry = (i - (config_.board_height - 1) / 2.0f) * config_.square_size;
            const Eigen::Vector3f p = center + rx * ex + ry * ey;
            board.internal_corners.push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
        }
    }
    return board;
}

std::vector<LidarBoard> Calibrator::extractLidarBoards(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, const std::string& debug_prefix) {
    std::vector<LidarBoard> boards;
    if (!cloud || cloud->empty()) return boards;

    auto processed = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    for (const auto &pt : cloud->points) {
        if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z) &&
            pt.y > config_.roi_y_min && pt.y < config_.roi_y_max &&
            pt.x > config_.roi_x_min && pt.x < config_.roi_x_max &&
            pt.z > config_.roi_z_min && pt.z < config_.roi_z_max &&
            pt.intensity > config_.intensity_segmentation_threshold) {
            processed->push_back(pt);
        }
    }

    RCLCPP_DEBUG(kLogger, 
                 "[%s] Raw cloud: %zu points. Processed: %zu points after ROI & Intensity > %.1f", 
                 debug_prefix.c_str(), cloud->size(), processed->size(), config_.intensity_segmentation_threshold);

    if (processed->size() < 20) return boards;

    pcl::search::KdTree<pcl::PointXYZI>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZI>);
    tree->setInputCloud(processed);
    std::vector<pcl::PointIndices> clusters;
    pcl::EuclideanClusterExtraction<pcl::PointXYZI> ec;
    ec.setClusterTolerance(config_.cluster_tolerance);
    ec.setMinClusterSize(config_.min_cluster_size);
    ec.setMaxClusterSize(config_.max_cluster_size);
    ec.setSearchMethod(tree);
    ec.setInputCloud(processed);
    ec.extract(clusters);

    RCLCPP_DEBUG(kLogger, 
                 "[%s] Found %zu clusters using EuclideanClusterExtraction (min: %d, max: %d, tol: %.2f)", 
                 debug_prefix.c_str(), clusters.size(), config_.min_cluster_size, config_.max_cluster_size, config_.cluster_tolerance);

    float target_w = std::max(config_.board_dimension_width, config_.board_dimension_height);
    float target_h = std::min(config_.board_dimension_width, config_.board_dimension_height);

    int cluster_idx = 0;
    for (const auto& indices : clusters) {
        auto cluster = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
        for (const auto& idx : indices.indices) cluster->push_back(processed->points[idx]);

        // --- Step 1: fit plane ---
        pcl::SACSegmentation<pcl::PointXYZI> seg;
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
        pcl::ModelCoefficients::Ptr coeffs(new pcl::ModelCoefficients);
        seg.setOptimizeCoefficients(true);
        seg.setModelType(pcl::SACMODEL_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setDistanceThreshold(config_.ransac_plane_distance_threshold);
        seg.setInputCloud(cluster);
        seg.segment(*inliers, *coeffs);

        if (static_cast<int>(inliers->indices.size()) < config_.ransac_plane_min_inliers) {
            RCLCPP_DEBUG(kLogger, 
                         "[%s] Cluster %d: %zu pts -> RANSAC Plane: too few inliers (%zu)", 
                         debug_prefix.c_str(), cluster_idx++, cluster->size(), inliers->indices.size());
            continue;
        }

        auto plane_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
        pcl::ExtractIndices<pcl::PointXYZI> extract;
        extract.setInputCloud(cluster);
        extract.setIndices(inliers);
        extract.filter(*plane_cloud);

        // --- Step 2: normal, oriented toward sensor (Y+) ---
        Eigen::Vector3f normal(coeffs->values[0], coeffs->values[1], coeffs->values[2]);
        if (normal.dot(Eigen::Vector3f::UnitY()) < 0.0f) normal = -normal;

        // --- Step 3: PCA to get initial ex/ey in the board plane ---
        pcl::PCA<pcl::PointXYZI> pca;
        pca.setInputCloud(plane_cloud);
        Eigen::Matrix3f ev = pca.getEigenVectors();
        Eigen::Vector3f ex = ev.col(0);
        ex = (ex - ex.dot(normal) * normal).normalized();  // project onto board plane
        Eigen::Vector3f ey = normal.cross(ex).normalized();
        Eigen::Vector3f mean_pt = pca.getMean().head<3>();

        // --- Step 4: compute bbox and intensity stats using current (pre-canonical) ex/ey ---
        float x_min=1e6, x_max=-1e6, y_min=1e6, y_max=-1e6;
        int high_count = 0;

        for (const auto& pt : plane_cloud->points) {
            Eigen::Vector3f p = pt.getVector3fMap() - mean_pt;
            float x = p.dot(ex), y = p.dot(ey);
            x_min = std::min(x_min, x); x_max = std::max(x_max, x);
            y_min = std::min(y_min, y); y_max = std::max(y_max, y);
            if (pt.intensity > config_.intensity_threshold) high_count++;
        }

        float w = x_max - x_min;
        float h = y_max - y_min;

        // --- Step 5: swap so ex=long axis, ey=short axis ---
        if (w < h) { std::swap(w, h); std::swap(ex, ey); }

        RCLCPP_DEBUG(kLogger, 
                     "[%s] Cluster %d: size=%zu, plane_inliers=%zu, w=%.3f (tgt=%.3f), h=%.3f (tgt=%.3f)", 
                     debug_prefix.c_str(), cluster_idx++, cluster->size(), inliers->indices.size(), w, target_w, h, target_h);

        // --- Step 6: dimension check ---
        if (std::abs(w - target_w) > target_w * 0.10) {
            RCLCPP_DEBUG(kLogger, 
                         "[%s] Cluster rejected on width diff: |%.3f - %.3f| = %.3f (> %.3f)", 
                         debug_prefix.c_str(), w, target_w, std::abs(w - target_w), target_w * 0.10);
            continue;
        }
        if (std::abs(h - target_h) > target_h * 0.10) {
            RCLCPP_DEBUG(kLogger, 
                         "[%s] Cluster rejected on height diff: |%.3f - %.3f| = %.3f (> %.3f)", 
                         debug_prefix.c_str(), h, target_h, std::abs(h - target_h), target_h * 0.10);
            continue;
        }

        // --- Step 7: canonicalise orientation (must happen before center calc) ---
        // ex → LiDAR X+ (horizontal right)
        if (ex.dot(Eigen::Vector3f::UnitX()) < 0.0f) ex = -ex;
        // ey → LiDAR Z+ (up), recomputed orthogonal to normal and ex
        ey = normal.cross(ex).normalized();
        if (ey.dot(Eigen::Vector3f::UnitZ()) < 0.0f) ey = -ey;
        // re-orthogonalise ex to remove floating-point drift
        ex = ey.cross(normal).normalized();

        // --- Step 8: compute center with FINAL canonical ex/ey ---
        Eigen::Vector3f center;
        bool refined = false;

        if (config_.use_intensity_refinement && high_count > 20) {
            float pattern_w = (config_.board_width  - 1) * config_.square_size;
            float pattern_h = (config_.board_height - 1) * config_.square_size;

            // Recompute high-intensity bbox with canonical ex/ey
            float hx_min=1e6, hx_max=-1e6, hy_min=1e6, hy_max=-1e6;
            for (const auto& pt : plane_cloud->points) {
                if (pt.intensity > config_.intensity_threshold) {
                    Eigen::Vector3f p = pt.getVector3fMap() - mean_pt;
                    float x = p.dot(ex), y = p.dot(ey);
                    hx_min=std::min(hx_min,x); hx_max=std::max(hx_max,x);
                    hy_min=std::min(hy_min,y); hy_max=std::max(hy_max,y);
                }
            }
            float h_w = hx_max - hx_min;
            float h_h = hy_max - hy_min;

            if (h_w > pattern_w * 0.7f && h_h > pattern_h * 0.7f &&
                h_w < target_w          && h_h < target_h) {
                // Intensity-weighted centroid with canonical ex/ey
                float sw=0.0f, swx=0.0f, swy=0.0f;
                for (const auto& pt : plane_cloud->points) {
                    if (pt.intensity > config_.intensity_threshold) {
                        Eigen::Vector3f p = pt.getVector3fMap() - mean_pt;
                        float iw = pt.intensity * pt.intensity;
                        swx += iw * p.dot(ex);
                        swy += iw * p.dot(ey);
                        sw  += iw;
                    }
                }
                center = mean_pt + (swx / sw) * ex + (swy / sw) * ey;
                refined = true;
            }
        }

        if (!refined) {
            // Recompute bbox with canonical ex/ey for a consistent fallback
            float xmn=1e6,xmx=-1e6,ymn=1e6,ymx=-1e6;
            for (const auto& pt : plane_cloud->points) {
                Eigen::Vector3f p = pt.getVector3fMap() - mean_pt;
                xmn=std::min(xmn,p.dot(ex)); xmx=std::max(xmx,p.dot(ex));
                ymn=std::min(ymn,p.dot(ey)); ymx=std::max(ymx,p.dot(ey));
            }
            center = mean_pt + ((xmn+xmx)/2.0f)*ex + ((ymn+ymx)/2.0f)*ey;
        }

        boards.push_back(makeBoard(center, ex, ey, normal));

        if (!debug_prefix.empty()) {
            try {
                fs::create_directories("debug");
                pcl::io::savePCDFileBinary("debug/" + debug_prefix + "_lidar_board_" + std::to_string(boards.size() - 1) + ".pcd", *plane_cloud);
            } catch (const std::exception& e) {
                RCLCPP_WARN(kLogger,
                            "Failed to save debug PCD: %s", e.what());
            }
        }

    }

    return boards;
}

std::vector<cv::Point3f> Calibrator::objectPoints(const LidarBoard& board, int orientation, const Offsets& offsets) const {
    std::vector<cv::Point3f> points;
    points.reserve(config_.board_width * config_.board_height);
    const double ca = std::cos(offsets[3]), sa = std::sin(offsets[3]);
    for (int r = 0; r < config_.board_height; ++r) {
        for (int c = 0; c < config_.board_width; ++c) {
            const int jj = (orientation & 1) ? (config_.board_width - 1 - c) : c;
            const int ii = (orientation & 2) ? (config_.board_height - 1 - r) : r;
            const double rx = (jj - (config_.board_width - 1) / 2.0) * config_.square_size;
            const double ry = (ii - (config_.board_height - 1) / 2.0) * config_.square_size;
            const float lx = static_cast<float>(rx * ca - ry * sa + offsets[0]);
            const float ly = static_cast<float>(rx * sa + ry * ca + offsets[1]);
            const Eigen::Vector3f p = board.center + lx * board.ex + ly * board.ey + static_cast<float>(offsets[2]) * board.normal;
            points.emplace_back(p.x(), p.y(), p.z());
        }
    }
    return points;
}

bool Calibrator::solveExtrinsics(const std::vector<CalibrationFrame>& frames) {
    frames_ = frames;
    selection_.assign(frames.size(), {});
    offsets_.assign(frames.size(), Offsets{});

    struct Hypothesis {
        size_t frame;
        Selection selection;
        cv::Mat r, t;
        double error;
    };
    std::vector<Hypothesis> hypotheses;

    // 1. Independent PnP for every frame, candidate board and orientation
    const size_t corner_count = static_cast<size_t>(config_.board_width * config_.board_height);
    for (size_t f = 0; f < frames.size(); ++f) {
        if (frames[f].corners.size() != corner_count) continue;
        for (size_t k = 0; k < frames[f].candidates.size(); ++k) {
            for (int orientation = 0; orientation < 4; ++orientation) {
                const auto object = objectPoints(frames[f].candidates[k], orientation);
                cv::Mat r, t;
                if (!cv::solvePnP(object, frames[f].corners, config_.K, config_.D, r, t)) continue;
                std::vector<cv::Point2f> projected;
                cv::projectPoints(object, r, t, config_.K, config_.D, projected);
                double error = 0.0;
                for (size_t i = 0; i < projected.size(); ++i) error += cv::norm(projected[i] - frames[f].corners[i]);
                error /= static_cast<double>(projected.size());
                if (error < config_.pnp_max_reprojection_error) hypotheses.push_back({f, {static_cast<int>(k), orientation}, r, t, error});
            }
        }
    }
    if (hypotheses.empty()) return false;

    // 2. Consensus: the hypothesis that most frames agree with. There are few, so all of them are tried.
    int best_inliers = 0;
    double best_error = 0.0;
    size_t best = 0;
    for (size_t s = 0; s < hypotheses.size(); ++s) {
        std::vector<Selection> selection(frames.size());
        std::vector<double> errors(frames.size(), std::numeric_limits<double>::max());
        for (const auto& h : hypotheses) {
            if (cv::norm(h.r - hypotheses[s].r) < config_.ransac_pose_rotation_threshold &&
                cv::norm(h.t - hypotheses[s].t) < config_.ransac_pose_translation_threshold && h.error < errors[h.frame]) {
                errors[h.frame] = h.error;
                selection[h.frame] = h.selection;
            }
        }
        int inliers = 0;
        double error = 0.0;
        for (size_t f = 0; f < frames.size(); ++f) {
            if (selection[f].candidate >= 0) { ++inliers; error += errors[f]; }
        }
        if (inliers > best_inliers || (inliers == best_inliers && error < best_error)) {
            best_inliers = inliers;
            best_error = error;
            best = s;
            selection_ = selection;
        }
    }
    RCLCPP_INFO(kLogger, "Consensus: %d of %zu frames agree.", best_inliers, frames.size());
    if (best_inliers < config_.ransac_pose_min_inliers) return false;

    // 3. Joint refinement
    for (int i = 0; i < 3; ++i) {
        pose_[i] = hypotheses[best].r.at<double>(i);
        pose_[i + 3] = hypotheses[best].t.at<double>(i);
    }
    if (!refine(pose_, offsets_)) return false;

    cv::Rodrigues(cv::Mat(3, 1, CV_64F, pose_.data()), R_);
    t_ = cv::Mat(3, 1, CV_64F, pose_.data() + 3).clone();
    return true;
}

bool Calibrator::refine(Pose& pose, std::vector<Offsets>& offsets, int excluded_frame) const {
    ceres::Problem problem;
    for (size_t f = 0; f < frames_.size(); ++f) {
        if (selection_[f].candidate < 0 || static_cast<int>(f) == excluded_frame) continue;
        const LidarBoard& board = frames_[f].candidates[selection_[f].candidate];
        const int orientation = selection_[f].orientation;
        for (int r = 0; r < config_.board_height; ++r) {
            for (int c = 0; c < config_.board_width; ++c) {
                const int jj = (orientation & 1) ? (config_.board_width - 1 - c) : c;
                const int ii = (orientation & 2) ? (config_.board_height - 1 - r) : r;
                const float rx = (jj - (config_.board_width - 1) / 2.0f) * config_.square_size;
                const float ry = (ii - (config_.board_height - 1) / 2.0f) * config_.square_size;
                const cv::Point2f& uv = frames_[f].corners[r * config_.board_width + c];
                problem.AddResidualBlock(
                    new ceres::AutoDiffCostFunction<ReprojectionCost, 2, 3, 3, 4>(new ReprojectionCost(
                        uv.x, uv.y, rx, ry, board.center, config_.K, config_.D, board.ex, board.ey, board.normal)),
                    new ceres::HuberLoss(1.0), pose.data(), pose.data() + 3, offsets[f].data());
            }
        }
        problem.AddResidualBlock(new ceres::AutoDiffCostFunction<OffsetRegularization, 4, 4>(new OffsetRegularization(100.0)),
                                 nullptr, offsets[f].data());
        const std::array<double, 4> bounds{0.30, 0.30, 0.15, 0.26};  // m, m, m, rad
        for (int k = 0; k < 4; ++k) {
            problem.SetParameterLowerBound(offsets[f].data(), k, -bounds[k]);
            problem.SetParameterUpperBound(offsets[f].data(), k, bounds[k]);
        }
    }
    if (problem.NumResidualBlocks() == 0) return false;

    if (config_.horizon_weight > 0) {
        problem.AddResidualBlock(
            new ceres::AutoDiffCostFunction<HorizonConstraint, 3, 3>(new HorizonConstraint(config_.horizon_weight)),
            nullptr, pose.data());
    }

    ceres::Solver::Options options;
    options.linear_solver_type = ceres::DENSE_SCHUR;
    options.max_num_iterations = 200;
    options.num_threads = 4;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    if (!summary.IsSolutionUsable() || summary.termination_type != ceres::CONVERGENCE) {
        RCLCPP_ERROR(kLogger, "Optimisation failed: %s", summary.BriefReport().c_str());
        return false;
    }
    return true;
}

std::vector<double> Calibrator::squaredErrors(size_t frame, const Pose& pose, const Offsets& offsets) const {
    const auto object = objectPoints(frames_[frame].candidates[selection_[frame].candidate], selection_[frame].orientation, offsets);
    const cv::Mat r = (cv::Mat_<double>(3, 1) << pose[0], pose[1], pose[2]);
    const cv::Mat t = (cv::Mat_<double>(3, 1) << pose[3], pose[4], pose[5]);
    std::vector<cv::Point2f> projected;
    cv::projectPoints(object, r, t, config_.K, config_.D, projected);
    std::vector<double> errors;
    errors.reserve(projected.size());
    for (size_t i = 0; i < projected.size(); ++i) {
        const cv::Point2f d = projected[i] - frames_[frame].corners[i];
        errors.push_back(d.dot(d));
    }
    return errors;
}

CalibrationMetrics Calibrator::computeMetrics() const {
    CalibrationMetrics metrics;
    metrics.per_frame_rmse.assign(frames_.size(), -1.0);
    std::vector<double> with_offsets, plain, left_out;
    std::vector<std::array<double, 6>> estimates;
    float near = std::numeric_limits<float>::max(), far = 0.0f, low = near, high = -near;

    for (size_t f = 0; f < frames_.size(); ++f) {
        if (selection_[f].candidate < 0) continue;
        ++metrics.frames_used;

        const auto fit = squaredErrors(f, pose_, offsets_[f]);
        const auto raw = squaredErrors(f, pose_);
        with_offsets.insert(with_offsets.end(), fit.begin(), fit.end());
        plain.insert(plain.end(), raw.begin(), raw.end());
        metrics.per_frame_rmse[f] = rootMean(raw);
        metrics.max_error = std::max(metrics.max_error, std::sqrt(*std::max_element(raw.begin(), raw.end())));

        Pose pose = pose_;
        auto offsets = offsets_;
        if (refine(pose, offsets, static_cast<int>(f))) {
            const auto unseen = squaredErrors(f, pose);
            left_out.insert(left_out.end(), unseen.begin(), unseen.end());
            const auto angles = mountingAngles(pose.data());
            estimates.push_back({angles[0], angles[1], angles[2], pose[3], pose[4], pose[5]});
        }

        const auto& center = frames_[f].candidates[selection_[f].candidate].center;
        near = std::min(near, center.y());
        far = std::max(far, center.y());
        low = std::min(low, center.z() / center.y());
        high = std::max(high, center.z() / center.y());
    }
    metrics.rmse_with_offsets = rootMean(with_offsets);
    metrics.rmse = rootMean(plain);
    metrics.rmse_leave_one_out = rootMean(left_out);

    const double n = static_cast<double>(estimates.size());
    for (size_t k = 0; k < metrics.std_dev.size() && n > 1; ++k) {
        double mean = 0.0, sum = 0.0;
        for (const auto& e : estimates) mean += e[k] / n;
        for (const auto& e : estimates) sum += (e[k] - mean) * (e[k] - mean);
        metrics.std_dev[k] = std::sqrt(sum * (n - 1.0) / n);
    }

    auto warn = [&](const char* format, auto... values) {
        char text[256];
        std::snprintf(text, sizeof(text), format, values...);
        metrics.warnings.emplace_back(text);
    };
    if (metrics.frames_used < 10) warn("only %d frames used, at least 10 are needed", metrics.frames_used);
    if (far < 2.0f * near) warn("board distances between %.1f and %.1f m: cover at least a factor of 2 (e.g. 2 to 8 m)", near, far);
    if (high - low < 0.2f) warn("the board is always at a similar height (%.0f deg of spread): pitch and ty cannot be separated",
                                (std::atan(high) - std::atan(low)) * 180.0 / M_PI);
    if (metrics.std_dev[0] > 0.3) warn("pitch is uncertain by %.2f deg", metrics.std_dev[0]);
    if (metrics.std_dev[4] > 0.02) warn("ty is uncertain by %.1f cm", metrics.std_dev[4] * 100.0);
    if (metrics.rmse > 3.0 * std::max(metrics.rmse_with_offsets, 1.0))
        warn("the per-frame offsets hide most of the error (%.1f px with, %.1f px without)", metrics.rmse_with_offsets, metrics.rmse);
    return metrics;
}

LidarBoard Calibrator::selectedBoard(size_t frame) const {
    if (frame >= selection_.size() || selection_[frame].candidate < 0) return {};
    return frames_[frame].candidates[selection_[frame].candidate];
}

void Calibrator::projectPointsDebug(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
    cv::Mat& image,
    double frame_rmse,
    const LidarBoard& board) const
{
    if (R_.empty() || t_.empty() || !cloud || cloud->empty()) return;

    // --- 1. Project all finite points ---
    std::vector<cv::Point3f> lidar;
    lidar.reserve(cloud->size());
    for (const auto& pt : cloud->points)
        if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z))
            lidar.push_back(cv::Point3f(pt.x, pt.y, pt.z));
    if (lidar.empty()) return;

    cv::Mat rvec;
    cv::Rodrigues(R_, rvec);
    std::vector<cv::Point2f> img_pts;
    cv::projectPoints(lidar, rvec, t_, config_.K, config_.D, img_pts);

    // Precompute depth (Z in camera frame) variables
    const double r20 = R_.at<double>(2,0), r21 = R_.at<double>(2,1),
                 r22 = R_.at<double>(2,2), t2  = t_.at<double>(2);

    // --- 2. Initialize depth buffer and color buffer ---
    cv::Mat depth_buf(image.rows, image.cols, CV_32F,
                      cv::Scalar(std::numeric_limits<float>::max()));
    cv::Mat color_buf(image.rows, image.cols, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::Mat has_point(image.rows, image.cols, CV_8U, cv::Scalar(0));

    // --- 2.1 Pre-fill Z-buffer with solid Chessboard Target quad (resolves parallax occlusion shadow) ---
    if (board.found) {
        double w = config_.board_dimension_width;
        double h = config_.board_dimension_height;
        
        Eigen::Vector3d normal_cam(
            R_.at<double>(0,0)*board.normal.x() + R_.at<double>(0,1)*board.normal.y() + R_.at<double>(0,2)*board.normal.z(),
            R_.at<double>(1,0)*board.normal.x() + R_.at<double>(1,1)*board.normal.y() + R_.at<double>(1,2)*board.normal.z(),
            R_.at<double>(2,0)*board.normal.x() + R_.at<double>(2,1)*board.normal.y() + R_.at<double>(2,2)*board.normal.z()
        );
        Eigen::Vector3d center_cam(
            R_.at<double>(0,0)*board.center.x() + R_.at<double>(0,1)*board.center.y() + R_.at<double>(0,2)*board.center.z() + t_.at<double>(0),
            R_.at<double>(1,0)*board.center.x() + R_.at<double>(1,1)*board.center.y() + R_.at<double>(1,2)*board.center.z() + t_.at<double>(1),
            R_.at<double>(2,0)*board.center.x() + R_.at<double>(2,1)*board.center.y() + R_.at<double>(2,2)*board.center.z() + t_.at<double>(2)
        );
        
        double D_plane = normal_cam.dot(center_cam);
        
        std::vector<cv::Point3f> corners_cam_3d;
        std::vector<std::array<double, 2>> offsets = {
            {-w/2.0,  h/2.0}, // TL
            { w/2.0,  h/2.0}, // TR
            { w/2.0, -h/2.0}, // BR
            {-w/2.0, -h/2.0}  // BL
        };
        for (const auto& offset : offsets) {
            Eigen::Vector3f p_l = board.center + static_cast<float>(offset[0]) * board.ex + static_cast<float>(offset[1]) * board.ey;
            Eigen::Vector3d p_c(
                R_.at<double>(0,0)*p_l.x() + R_.at<double>(0,1)*p_l.y() + R_.at<double>(0,2)*p_l.z() + t_.at<double>(0),
                R_.at<double>(1,0)*p_l.x() + R_.at<double>(1,1)*p_l.y() + R_.at<double>(1,2)*p_l.z() + t_.at<double>(1),
                R_.at<double>(2,0)*p_l.x() + R_.at<double>(2,1)*p_l.y() + R_.at<double>(2,2)*p_l.z() + t_.at<double>(2)
            );
            corners_cam_3d.push_back(cv::Point3f(p_c.x(), p_c.y(), p_c.z()));
        }
        
        std::vector<cv::Point2f> corners_2d;
        cv::Mat rvec_zero = cv::Mat::zeros(3, 1, CV_64F);
        cv::Mat tvec_zero = cv::Mat::zeros(3, 1, CV_64F);
        cv::projectPoints(corners_cam_3d, rvec_zero, tvec_zero, config_.K, config_.D, corners_2d);
        
        float min_u = image.cols, max_u = 0;
        float min_v = image.rows, max_v = 0;
        for (const auto& pt : corners_2d) {
            min_u = std::min(min_u, pt.x);
            max_u = std::max(max_u, pt.x);
            min_v = std::min(min_v, pt.y);
            max_v = std::max(max_v, pt.y);
        }
        
        int u0 = std::max(0, static_cast<int>(std::floor(min_u)));
        int u1 = std::min(image.cols - 1, static_cast<int>(std::ceil(max_u)));
        int v0 = std::max(0, static_cast<int>(std::floor(min_v)));
        int v1 = std::min(image.rows - 1, static_cast<int>(std::ceil(max_v)));
        
        double fx = config_.K.at<double>(0,0);
        double fy = config_.K.at<double>(1,1);
        double cx = config_.K.at<double>(0,2);
        double cy = config_.K.at<double>(1,2);
        
        for (int pv = v0; pv <= v1; ++pv) {
            for (int pu = u0; pu <= u1; ++pu) {
                double dist = cv::pointPolygonTest(corners_2d, cv::Point2f(pu, pv), false);
                if (dist >= 0) {
                    double dx = (pu - cx) / fx;
                    double dy = (pv - cy) / fy;
                    double denom = normal_cam[0]*dx + normal_cam[1]*dy + normal_cam[2];
                    if (std::abs(denom) > 1e-4) {
                        double z_plane = D_plane / denom;
                        if (z_plane > 0.1) {
                            // Pre-fill Z-buffer with depth + 0.05m tolerance to allow actual lidar board hits to pass
                            depth_buf.at<float>(pv, pu) = static_cast<float>(z_plane + 0.05);
                        }
                    }
                }
            }
        }
    }

    float d_min = std::numeric_limits<float>::max(), d_max = 0.0f;

    // First sub-pass: find global depth range for colormap normalization
    for (size_t i = 0; i < lidar.size(); ++i) {
        float depth = (float)(r20*lidar[i].x + r21*lidar[i].y + r22*lidar[i].z + t2);
        if (depth <= 0.2f || depth > 30.0f) continue; // ignore extreme range or behind points
        int u = (int)img_pts[i].x, v = (int)img_pts[i].y;
        if (u < 0 || u >= image.cols || v < 0 || v >= image.rows) continue;
        d_min = std::min(d_min, depth);
        d_max = std::max(d_max, depth);
    }
    if (d_max <= d_min) d_max = d_min + 1.0f;

    // --- 3. Rasterize LiDAR points with constant size ---
    const int radius = 1;

    for (size_t i = 0; i < lidar.size(); ++i) {
        float depth = (float)(r20*lidar[i].x + r21*lidar[i].y + r22*lidar[i].z + t2);
        if (depth <= 0.2f || depth > 30.0f) continue;
        int u = (int)img_pts[i].x, v = (int)img_pts[i].y;
        if (u < 0 || u >= image.cols || v < 0 || v >= image.rows) continue;

        // Compute color
        float t = (depth - d_min) / (d_max - d_min);
        t = std::max(0.0f, std::min(1.0f, t));
        uchar cr = (uchar)(255 * std::max(0.0f, std::min(1.0f, 1.5f - std::abs(4.0f*t - 3.0f))));
        uchar cg = (uchar)(255 * std::max(0.0f, std::min(1.0f, 1.5f - std::abs(4.0f*t - 2.0f))));
        uchar cb = (uchar)(255 * std::max(0.0f, std::min(1.0f, 1.5f - std::abs(4.0f*t - 1.0f))));

        // Z-buffered stamping loop
        for (int dv = -radius; dv <= radius; ++dv) {
            for (int du = -radius; du <= radius; ++du) {
                if (du*du + dv*dv > radius*radius) continue;
                int pu = u + du, pv = v + dv;
                if (pu < 0 || pu >= image.cols || pv < 0 || pv >= image.rows) continue;
                if (depth < depth_buf.at<float>(pv, pu)) {
                    depth_buf.at<float>(pv, pu) = depth;
                    color_buf.at<cv::Vec3b>(pv, pu) = cv::Vec3b(cb, cg, cr);
                    has_point.at<uchar>(pv, pu) = 1;
                }
            }
        }
    }

    // --- 4. Alpha Blending (Semi-transparent points so chess corner lines remain visible underneath) ---
    const double alpha = 0.65; // 65% points, 35% original image
    for (int v = 0; v < image.rows; ++v) {
        for (int u = 0; u < image.cols; ++u) {
            if (has_point.at<uchar>(v, u)) {
                cv::Vec3b img_col = image.at<cv::Vec3b>(v, u);
                cv::Vec3b pt_col = color_buf.at<cv::Vec3b>(v, u);
                image.at<cv::Vec3b>(v, u) = cv::Vec3b(
                    static_cast<uchar>(alpha * pt_col[0] + (1.0 - alpha) * img_col[0]),
                    static_cast<uchar>(alpha * pt_col[1] + (1.0 - alpha) * img_col[1]),
                    static_cast<uchar>(alpha * pt_col[2] + (1.0 - alpha) * img_col[2])
                );
            }
        }
    }

    // --- 5. Annotate RMSE ---
    if (frame_rmse >= 0.0) {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "RMSE: %.2f px", frame_rmse);
        cv::putText(image, buf, cv::Point(12, 32),
                    cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0,0,0),    4, cv::LINE_AA);
        cv::putText(image, buf, cv::Point(12, 32),
                    cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0,255,255), 2, cv::LINE_AA);
    }
}

bool Calibrator::saveResults(const std::string& path, const CalibrationMetrics& metrics, const std::string& source) const {
    std::ofstream out(path);
    if (!out) return false;

    const std::time_t now = std::time(nullptr);
    std::tm local{};
    localtime_r(&now, &local);
    const auto list = [](const cv::Mat& m) {
        std::ostringstream text;
        text << std::setprecision(9) << "[";
        for (int i = 0; i < static_cast<int>(m.total()); ++i) {
            // std::showpoint: every element must be a double for the ROS parameter parser
            text << (i ? ", " : "") << std::showpoint << m.at<double>(i / m.cols, i % m.cols);
        }
        return text.str() + "]";
    };
    const auto angles = mountingAngles(pose_.data());

    out << "# LiDAR to camera extrinsics: P_camera = R * P_lidar + t\n"
        << "# Camera: optical frame (x right, y down, z forward). LiDAR: x right, y forward, z up.\n"
        << "/**:\n  ros__parameters:\n"
        << "    extrinsic_rotation: " << list(R_) << "  # row-major\n"
        << "    extrinsic_translation: " << list(t_) << "  # m\n"
        << "    calibration_info:\n"
        << "      date: \"" << std::put_time(&local, "%Y-%m-%d %H:%M") << "\"\n"
        << "      source: \"" << source << "\"\n"
        << "      image_size: [" << config_.image_size.width << ", " << config_.image_size.height << "]\n"
        << "      camera_matrix: " << list(config_.K) << "\n"
        << std::fixed << std::setprecision(4)
        << "      pitch_yaw_roll_deg: [" << angles[0] << ", " << angles[1] << ", " << angles[2] << "]\n"
        << "      std_pitch_yaw_roll_deg: [" << metrics.std_dev[0] << ", " << metrics.std_dev[1] << ", " << metrics.std_dev[2] << "]\n"
        << "      std_translation_m: [" << metrics.std_dev[3] << ", " << metrics.std_dev[4] << ", " << metrics.std_dev[5] << "]\n"
        << "      rmse_px: " << metrics.rmse << "\n"
        << "      rmse_leave_one_out_px: " << metrics.rmse_leave_one_out << "\n"
        << "      rmse_with_offsets_px: " << metrics.rmse_with_offsets << "\n"
        << "      max_error_px: " << metrics.max_error << "\n"
        << "      frames_used: " << metrics.frames_used << "\n";
    for (const auto& warning : metrics.warnings) out << "# WARNING: " << warning << "\n";
    out.close();
    return !out.fail();
}
