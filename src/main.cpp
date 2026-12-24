#include <rclcpp/rclcpp.hpp>
#include <pcl/io/pcd_io.h>

#include <algorithm>
#include <filesystem>
#include <vector>

#include "calibrator.hpp"

namespace fs = std::filesystem;

namespace {

CalibrationConfig loadConfig(rclcpp::Node& node) {
    CalibrationConfig c;
    // The defaults come from CalibrationConfig, so they cannot diverge from the header
    auto load = [&node](const char* name, auto& value) { value = node.declare_parameter(name, value); };
    load("board_width", c.board_width);
    load("board_height", c.board_height);
    load("square_size", c.square_size);
    load("board_dimension_width", c.board_dimension_width);
    load("board_dimension_height", c.board_dimension_height);
    load("intensity_threshold", c.intensity_threshold);
    load("intensity_segmentation_threshold", c.intensity_segmentation_threshold);
    load("use_intensity_refinement", c.use_intensity_refinement);
    load("horizon_weight", c.horizon_weight);
    load("cluster_tolerance", c.cluster_tolerance);
    load("min_cluster_size", c.min_cluster_size);
    load("max_cluster_size", c.max_cluster_size);
    load("roi_x_min", c.roi_x_min);
    load("roi_x_max", c.roi_x_max);
    load("roi_y_min", c.roi_y_min);
    load("roi_y_max", c.roi_y_max);
    load("roi_z_min", c.roi_z_min);
    load("roi_z_max", c.roi_z_max);
    load("ransac_plane_distance_threshold", c.ransac_plane_distance_threshold);
    load("ransac_plane_min_inliers", c.ransac_plane_min_inliers);
    load("ransac_pose_rotation_threshold", c.ransac_pose_rotation_threshold);
    load("ransac_pose_translation_threshold", c.ransac_pose_translation_threshold);
    load("ransac_pose_min_inliers", c.ransac_pose_min_inliers);
    load("pnp_max_reprojection_error", c.pnp_max_reprojection_error);
    load("image_width", c.image_size.width);
    load("image_height", c.image_size.height);

    // No defaults: intrinsics of another camera or resolution would give a plausible but wrong result
    const auto k = node.declare_parameter("camera_matrix", std::vector<double>{});
    auto d = node.declare_parameter("distortion_coefficients", std::vector<double>(8, 0.0));
    if (k.size() != 9) throw std::invalid_argument("camera_matrix must have 9 values (see config/params.yaml)");
    if (d.empty()) d.assign(8, 0.0);
    c.K = cv::Mat(k, true).reshape(1, 3);
    c.D = cv::Mat(d, true);
    return c;
}

pcl::PointCloud<pcl::PointXYZI>::Ptr loadCloud(const fs::path& image) {
    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    const fs::path path = fs::path(image).replace_extension(".pcd");
    if (!fs::exists(path) || pcl::io::loadPCDFile(path.string(), *cloud) == -1) return nullptr;
    return cloud;
}

bool calibrate(rclcpp::Node& node) {
    const auto logger = node.get_logger();
    const CalibrationConfig config = loadConfig(node);
    const std::string dir = node.declare_parameter("snapshot_dir", "");
    const std::string output = node.declare_parameter("output_file", "extrinsics.yaml");
    const bool save_debug = node.declare_parameter("save_debug_data", true);

    if (!fs::is_directory(dir)) {
        RCLCPP_ERROR(logger, "snapshot_dir '%s' is not a directory. Record it with scripts/snapshot_tool.py.", dir.c_str());
        return false;
    }

    std::vector<fs::path> images;
    for (const auto& entry : fs::directory_iterator(dir)) {
        if (entry.path().extension() == ".png") images.push_back(entry.path());
    }
    std::sort(images.begin(), images.end());

    Calibrator calibrator(config);
    std::vector<CalibrationFrame> frames;
    std::vector<fs::path> frame_paths;
    for (const auto& path : images) {
        const std::string name = path.stem().string();
        const cv::Mat image = cv::imread(path.string());
        const auto cloud = loadCloud(path);
        if (image.empty() || !cloud) {
            RCLCPP_WARN(logger, "[SKIP] %s: cannot read the image or its .pcd", name.c_str());
            continue;
        }
        if (image.size() != config.image_size) {
            RCLCPP_ERROR(logger, "%s is %dx%d but camera_matrix refers to %dx%d", name.c_str(), image.cols, image.rows,
                         config.image_size.width, config.image_size.height);
            return false;
        }
        CalibrationFrame frame;
        frame.name = name;
        const std::string prefix = save_debug ? name : "";
        const bool corners = calibrator.extractImageCorners(image, frame.corners, prefix);
        frame.candidates = calibrator.extractLidarBoards(cloud, prefix);
        if (!corners) frame.corners.clear();
        RCLCPP_INFO(logger, "%s: image %s, %zu board candidate(s) in the cloud", name.c_str(), corners ? "ok" : "FAILED", frame.candidates.size());
        frames.push_back(std::move(frame));
        frame_paths.push_back(path);
    }

    if (!calibrator.solveExtrinsics(frames)) {
        RCLCPP_ERROR(logger, "Calibration failed: the frames do not agree on a pose.");
        return false;
    }
    const auto metrics = calibrator.computeMetrics();
    for (size_t f = 0; f < frames.size(); ++f) {
        if (metrics.per_frame_rmse[f] >= 0) RCLCPP_INFO(logger, "%s: %.2f px", frames[f].name.c_str(), metrics.per_frame_rmse[f]);
        else RCLCPP_WARN(logger, "%s: not used", frames[f].name.c_str());
    }
    RCLCPP_INFO(logger, "RMSE %.2f px | leave-one-out %.2f px | fit residual with per-frame offsets %.2f px | %d frames",
                metrics.rmse, metrics.rmse_leave_one_out, metrics.rmse_with_offsets, metrics.frames_used);
    RCLCPP_INFO(logger, "Uncertainty: pitch %.2f, yaw %.2f, roll %.2f deg | tx %.1f, ty %.1f, tz %.1f cm",
                metrics.std_dev[0], metrics.std_dev[1], metrics.std_dev[2],
                metrics.std_dev[3] * 100, metrics.std_dev[4] * 100, metrics.std_dev[5] * 100);
    for (const auto& warning : metrics.warnings) RCLCPP_WARN(logger, "%s", warning.c_str());

    if (!calibrator.saveResults(output, metrics, fs::path(dir).lexically_normal().string())) {
        RCLCPP_ERROR(logger, "Cannot write %s", output.c_str());
        return false;
    }
    RCLCPP_INFO(logger, "Saved %s", fs::absolute(output).c_str());

    if (save_debug) {
        fs::create_directories("debug/projections");
        for (size_t f = 0; f < frames.size(); ++f) {
            cv::Mat image = cv::imread(frame_paths[f].string());
            calibrator.projectPointsDebug(loadCloud(frame_paths[f]), image, metrics.per_frame_rmse[f], calibrator.selectedBoard(f));
            cv::imwrite("debug/projections/" + frames[f].name + "_projected.png", image);
        }
        RCLCPP_INFO(logger, "Projections saved in debug/projections");
    }
    return true;
}

} // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    bool ok = false;
    {
        rclcpp::Node node("lidar_camera_calibration");
        try {
            ok = calibrate(node);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(node.get_logger(), "%s", e.what());
        }
    }
    rclcpp::shutdown();
    return ok ? 0 : 1;
}
