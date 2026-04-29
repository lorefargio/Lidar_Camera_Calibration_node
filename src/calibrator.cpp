#include "calibrator.hpp"
#include <pcl/filters/extract_indices.h>
#include <pcl/common/transforms.h>

Calibrator::Calibrator(const CalibrationConfig& config) : config_(config) {
    // Initial guess or load from YAML if available
    R_ = cv::Mat::eye(3, 3, CV_64F);
    t_ = cv::Mat::zeros(3, 1, CV_64F);
}

bool Calibrator::extractImageCorners(const cv::Mat& image, std::vector<cv::Point2f>& corners) {
    cv::Size board_size(config_.board_width, config_.board_height);
    return cv::findChessboardCornersSB(image, board_size, corners, cv::CALIB_CB_ACCURACY);
}

bool Calibrator::extractLidarCorners(const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, std::vector<pcl::PointXYZ>& corners) {
    // 1. RANSAC Plane Fitting
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(0.03);
    seg.setInputCloud(cloud);
    seg.segment(*inliers, *coefficients);

    if (inliers->indices.empty()) return false;

    // Extract the plane points
    pcl::PointCloud<pcl::PointXYZ>::Ptr plane_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::ExtractIndices<pcl::PointXYZ> extract;
    extract.setInputCloud(cloud);
    extract.setIndices(inliers);
    extract.setNegative(false);
    extract.filter(*plane_cloud);

    // 2. Euclidean Clustering to isolate the board from the wall/background
    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
    ec.setClusterTolerance(config_.cluster_tolerance);
    ec.setMinClusterSize(config_.min_cluster_size);
    ec.setMaxClusterSize(config_.max_cluster_size);
    ec.setSearchMethod(boost::make_shared<pcl::search::KdTree<pcl::PointXYZ>>());
    ec.setInputCloud(plane_cloud);
    ec.extract(cluster_indices);

    if (cluster_indices.empty()) return false;

    // Use the largest cluster (assuming it's the board)
    pcl::PointCloud<pcl::PointXYZ>::Ptr board_cluster(new pcl::PointCloud<pcl::PointXYZ>);
    for (int index : cluster_indices[0].indices)
        board_cluster->push_back((*plane_cloud)[index]);

    // 3. Extract 4 Corners using PCA
    pcl::PCA<pcl::PointXYZ> pca;
    pca.setInputCloud(board_cluster);
    Eigen::Matrix3f eigen_vectors = pca.getEigenVectors();
    Eigen::Vector3f mean = pca.getMean().head<3>();

    // Project points to PCA local frame to find min/max extents
    float min_x = std::numeric_limits<float>::max(), max_x = -min_x;
    float min_y = std::numeric_limits<float>::max(), max_y = -min_y;

    for (const auto& pt : board_cluster->points) {
        Eigen::Vector3f p(pt.x - mean[0], pt.y - mean[1], pt.z - mean[2]);
        float x = p.dot(eigen_vectors.col(0));
        float y = p.dot(eigen_vectors.col(1));
        min_x = std::min(min_x, x); max_x = std::max(max_x, x);
        min_y = std::min(min_y, y); max_y = std::max(max_y, y);
    }

    // Reconstruction of the 4 corners in 3D
    auto get_corner = [&](float x, float y) {
        Eigen::Vector3f p = mean + x * eigen_vectors.col(0) + y * eigen_vectors.col(1);
        return pcl::PointXYZ(p.x(), p.y(), p.z());
    };

    corners.push_back(get_corner(min_x, min_y));
    corners.push_back(get_corner(max_x, min_y));
    corners.push_back(get_corner(max_x, max_y));
    corners.push_back(get_corner(min_x, max_y));

    return true;
}

void Calibrator::projectPoints(const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, cv::Mat& image) {
    if (R_.empty() || t_.empty()) return;

    for (const auto& pt : cloud->points) {
        cv::Mat pt_l = (cv::Mat_<double>(3, 1) << pt.x, pt.y, pt.z);
        cv::Mat pt_c = R_ * pt_l + t_;

        if (pt_c.at<double>(2) <= 0) continue;

        double x = pt_c.at<double>(0);
        double y = pt_c.at<double>(1);
        double z = pt_c.at<double>(2);

        int u = static_cast<int>(config_.K.at<double>(0, 0) * x / z + config_.K.at<double>(0, 2));
        int v = static_cast<int>(config_.K.at<double>(1, 1) * y / z + config_.K.at<double>(1, 2));

        if (u >= 0 && u < image.cols && v >= 0 && v < image.rows) {
            float dist = std::sqrt(x*x + y*y + z*z);
            cv::circle(image, cv::Point(u, v), 2, cv::Scalar(0, 255 - dist * 10, dist * 20), -1);
        }
    }
}
