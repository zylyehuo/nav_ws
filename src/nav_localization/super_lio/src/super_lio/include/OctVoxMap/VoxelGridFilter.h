
#ifndef VOXEL_GRID_CLOSEST_H
#define VOXEL_GRID_CLOSEST_H


#include <pcl/point_cloud.h>
#include <Eigen/Core>
#include <limits>

#include "tsl/robin_hood.h"


namespace LI2Sup {


template<typename PointType>
class VoxelGridClosest {
private:
  using Point = PointType;
  using PointCloud = pcl::PointCloud<Point>;
  using CloudPtr = typename PointCloud::Ptr;

  CloudPtr cloud_;
  float voxel_size_ = 0.5f;
  float inv_voxel_size_ = 2.0f;
  robin_hood::unordered_flat_map<std::size_t, std::size_t> voxel_map_;

  std::vector<Point, Eigen::aligned_allocator<Point>> points_;
  std::vector<float> dist2_;
  std::vector<Eigen::Vector3d> sums_;
  std::vector<size_t> counts_, bins_;
  const Eigen::Vector3i offset_ = Eigen::Vector3i(1000, 1000, 1000);

public:
  VoxelGridClosest() {
    dist2_.reserve(10000);
    points_.reserve(10000);
    voxel_map_.reserve(10000);
  }

  void setLeafSize(float lx) {
    voxel_size_ = lx;
    inv_voxel_size_ = 1.0f / lx;
  }

  void setInputCloud(const CloudPtr& cloud) {
    cloud_ = cloud;
  }

  void filter(CloudPtr& output) {
    voxel_map_.clear();
    dist2_.clear();
    points_.clear();
    sums_.clear(); counts_.clear(); bins_.clear();
    bins_.reserve(cloud_->size());

    for (const auto& pt : cloud_->points) {
      Eigen::Vector3f pf = pt.getVector3fMap();
      Eigen::Vector3i idx = (pf * inv_voxel_size_).array().round().cast<int>();


      idx += offset_; // Avoid negative indices
      const std::size_t key = ((std::size_t(idx[2])) << 30) | 
                              ((std::size_t(idx[1])) << 15) | 
                              ( std::size_t(idx[0]));

      auto it = voxel_map_.find(key);
      if (it == voxel_map_.end()) {
        voxel_map_.emplace(key, points_.size());
        points_.push_back(pt);
        sums_.push_back(pf.template cast<double>());
        counts_.push_back(1);
        bins_.push_back(points_.size()-1);
      } else {
        sums_[it->second] += pf.template cast<double>();
        ++counts_[it->second];
        bins_.push_back(it->second);
      }
    }

    // Preserve an observed point nearest the measured centroid, instead of
    // attracting noisy surfaces toward the fixed voxel lattice.
    for(size_t i=0;i<sums_.size();++i) sums_[i]/=counts_[i];
    dist2_.assign(points_.size(), std::numeric_limits<float>::infinity());
    for(size_t i=0;i<cloud_->size();++i) {
      const size_t bin=bins_[i];
      const auto &pt=cloud_->points[i];
      const float d2=(pt.getVector3fMap().template cast<double>()-sums_[bin]).squaredNorm();
      if(d2<dist2_[bin]) { dist2_[bin]=d2; points_[bin]=pt; }
    }
    output->points.swap(points_);
    output->width = output->points.size();
    output->height = 1;
    output->is_dense = true;
    output->header = cloud_->header;
  }
};

}
#endif // VOXEL_GRID_CLOSEST_H