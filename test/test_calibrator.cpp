#include <gtest/gtest.h>

#include <fstream>
#include <random>

#include "calibrator.hpp"

namespace {

CalibrationConfig config() {
    CalibrationConfig c;
    c.K = (cv::Mat_<double>(3, 3) << 996.85, 0, 482.94, 0, 996.85, 261.78, 0, 0, 1);
    c.D = cv::Mat::zeros(8, 1, CV_64F);
    return c;
}

/// Camera tilted by the given angles with respect to the nominal mounting.
Eigen::Matrix3d mounting(double pitch_deg, double yaw_deg, double roll_deg) {
    const Eigen::Vector3d v = Eigen::Vector3d(pitch_deg, yaw_deg, roll_deg) * M_PI / 180.0;
    Eigen::Matrix3d nominal;
    nominal << 1, 0, 0, 0, 0, -1, 0, 1, 0;
    return Eigen::AngleAxisd(v.norm(), v.normalized()).toRotationMatrix() * nominal;
}

/// Boards from 2 to 7 m at several heights, seen with 0.2 px and 3 mm of noise.
std::vector<CalibrationFrame> simulate(const Calibrator& calibrator, const CalibrationConfig& c,
                                       const Eigen::Matrix3d& R, const Eigen::Vector3d& t) {
    std::mt19937 rng(1);
    std::normal_distribution<float> px(0.0f, 0.2f), mm(0.0f, 0.003f);
    std::vector<CalibrationFrame> frames;
    for (int i = 0; i < 16; ++i) {
        const float distance = 2.0f + 5.0f * (i % 4) / 3.0f;
        const Eigen::Vector3f center(distance * 0.3f * ((i / 4) % 3 - 1), distance, distance * (-0.2f + 0.4f * ((i * 7) % 16) / 15.0f));
        const Eigen::Matrix3f tilt = (Eigen::AngleAxisf(0.5f * std::sin(1.7f * i), Eigen::Vector3f::UnitZ()) *
                                      Eigen::AngleAxisf(0.5f * std::cos(2.3f * i), Eigen::Vector3f::UnitX())).toRotationMatrix();
        const Eigen::Vector3f ex = tilt.col(0), normal = tilt.col(1), ey = tilt.col(2);
        CalibrationFrame frame;
        frame.name = std::to_string(i);
        for (const auto& corner : calibrator.makeBoard(center, ex, ey, normal).internal_corners) {
            const Eigen::Vector3d p = R * Eigen::Vector3d(corner.x, corner.y, corner.z) + t;
            frame.corners.emplace_back(c.K.at<double>(0, 0) * p.x() / p.z() + c.K.at<double>(0, 2) + px(rng),
                                       c.K.at<double>(1, 1) * p.y() / p.z() + c.K.at<double>(1, 2) + px(rng));
        }
        // An object as large as the board, before the real one. The old code took the first match.
        if (i % 5 == 0) frame.candidates.push_back(calibrator.makeBoard(center + Eigen::Vector3f(1.0f, 0.8f, 0.4f), ex, ey, normal));
        frame.candidates.push_back(calibrator.makeBoard(center + Eigen::Vector3f(mm(rng), mm(rng), mm(rng)), ex, ey, normal));
        frames.push_back(frame);
    }
    return frames;
}

} // namespace

TEST(Calibrator, RecoversATiltedMounting) {
    // Regression: horizon_weight = 1e6 forced pitch and roll to zero and moved the error into ty.
    const auto c = config();
    Calibrator calibrator(c);
    const Eigen::Matrix3d R = mounting(1.5, -0.5, 0.8);
    const Eigen::Vector3d t(0.05, -0.10, -0.03);
    const auto frames = simulate(calibrator, c, R, t);
    ASSERT_TRUE(calibrator.solveExtrinsics(frames));

    Eigen::Matrix3d estimated;
    for (int i = 0; i < 9; ++i) estimated(i / 3, i % 3) = calibrator.rotation().at<double>(i / 3, i % 3);
    EXPECT_LT(Eigen::AngleAxisd(Eigen::Matrix3d(estimated * R.transpose())).angle() * 180.0 / M_PI, 0.1);
    for (int i = 0; i < 3; ++i) EXPECT_NEAR(calibrator.translation().at<double>(i), t[i], 0.01);

    const auto metrics = calibrator.computeMetrics();
    EXPECT_EQ(metrics.frames_used, 16);
    EXPECT_EQ(metrics.per_frame_rmse.size(), 16u);
    EXPECT_TRUE(metrics.warnings.empty()) << metrics.warnings.front();
    // The offsets can only lower the residual, and unseen frames are never easier
    EXPECT_LE(metrics.rmse_with_offsets, metrics.rmse);
    EXPECT_GE(metrics.rmse_leave_one_out, metrics.rmse);
}

TEST(Calibrator, WarnsAboutPoorCoverage) {
    const auto c = config();
    Calibrator calibrator(c);
    auto frames = simulate(calibrator, c, mounting(1.0, 0.0, 0.0), {0.05, -0.1, -0.03});
    std::vector<CalibrationFrame> same_distance;
    for (size_t i = 0; i < frames.size(); i += 4) same_distance.push_back(frames[i]);
    ASSERT_TRUE(calibrator.solveExtrinsics(same_distance));
    EXPECT_FALSE(calibrator.computeMetrics().warnings.empty());
}

TEST(Calibrator, FailsWithoutConsensus) {
    const auto c = config();
    Calibrator calibrator(c);
    auto frames = simulate(calibrator, c, mounting(0.5, 0.0, 0.0), {0.05, -0.1, -0.03});
    frames.resize(2);
    EXPECT_FALSE(calibrator.solveExtrinsics(frames));
    EXPECT_FALSE(calibrator.solveExtrinsics({}));
    EXPECT_FALSE(calibrator.saveResults("/nonexistent/file.yaml", {}, ""));
}
