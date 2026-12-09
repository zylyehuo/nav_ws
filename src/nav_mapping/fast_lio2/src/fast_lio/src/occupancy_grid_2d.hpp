#pragma once

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <cstdint>
#include <string>
#include <vector>

namespace fastlio {

struct Grid2DConfig {
    double min_height = -0.2, max_height = 0.2;
    double min_range = 0.3, max_range = 10.0;
    double voxel_size = 0.1, resolution = 0.1;
    double angle_resolution_deg = 0.5;
    std::size_t max_cells = 16000000;
    bool body_box_enabled = false;
    Eigen::Vector3d body_box_min = Eigen::Vector3d::Constant(-0.5);
    Eigen::Vector3d body_box_max = Eigen::Vector3d::Constant(0.5);
};

// Fixed gravity-aligned frame, with a height band relative to each scan's LiDAR.
// Observed returns create rays. The min_range disk is explicitly free; outside
// that disk, missing/filtered returns never clear space.
class OccupancyGrid2D {
public:
    using Input = pcl::PointCloud<pcl::PointXYZINormal>;
    using Cloud = pcl::PointCloud<pcl::PointXYZI>;
    explicit OccupancyGrid2D(const Grid2DConfig &config);
    bool insert(const Input &cloud, const Eigen::Matrix3d &world_R_lidar,
                const Eigen::Vector3d &world_t_lidar, const Eigen::Vector3d &gravity,
                Cloud &slice_world, Cloud &slice_2d,
                const Eigen::Matrix3d &body_R_lidar = Eigen::Matrix3d::Identity(),
                const Eigen::Vector3d &body_t_lidar = Eigen::Vector3d::Zero());
    bool initialized() const { return initialized_; }
    const Eigen::Matrix3d &rotation() const { return world_R_grid_; }
    const Eigen::Vector3d &translation() const { return world_t_grid_; }
    double resolution() const { return config_.resolution; }
    int min_x() const { return min_x_; }
    int min_y() const { return min_y_; }
    int width() const { return width_; }
    int height() const { return height_; }
    std::vector<int8_t> occupancy() const;
    // Sibling files: <pcd stem>_2d.{pgm,yaml,state}. The state is needed to resume.
    static std::string prefix(const std::string &pcd);
    void save(const std::string &pcd, const std::string &pcd_fingerprint) const;
    bool load(const std::string &pcd, const std::string &pcd_fingerprint);

private:
    bool grow(int x0, int y0, int x1, int y1);
    std::size_t index(int x, int y) const;
    Grid2DConfig config_;
    bool initialized_ = false;
    Eigen::Matrix3d world_R_grid_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d world_t_grid_ = Eigen::Vector3d::Zero();
    int min_x_ = 0, min_y_ = 0, width_ = 0, height_ = 0;
    // NaN means unobserved; finite values are accumulated log odds.
    std::vector<float> cells_;
};
}  // namespace fastlio
