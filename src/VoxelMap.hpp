#pragma once

#include <vector>
#include <tuple>
#include <unordered_map>
#include <Eigen/Core>
#include <sophus/se3.hpp>
#include "PointToVoxel.hpp"


namespace cloud {

using Voxel = Eigen::Vector3i;
using Point = Eigen::Vector3d;
using Voxel2d = Eigen::Vector2i;


class VoxelMap {
  public:
    explicit VoxelMap(double voxel_resolution, double max_range, int max_points_per_voxel, int lfu_capacity = 20000)
    : voxel_resolution_(voxel_resolution),
      max_range_(max_range),
      max_points_per_voxel_(max_points_per_voxel)
    {
    map_.reserve(999983);
    }

    inline void clear() { map_.clear(); }
    inline bool empty() const { return map_.empty(); }
    inline size_t size() const { return map_.size(); }


    std::vector<Voxel2d> addPoints(const std::vector<Eigen::Vector3d> &points) {
    std::vector2d<Voxel2d> 2d_diffs;
  double resolution_spacing =
      std::sqrt((voxel_resolution_ * voxel_resolution_) / max_points_per_voxel_);
  for (const auto &point : points) {
    const Voxel voxel = PointToVoxel(point, voxel_resolution_);
    auto query = map_.find(voxel);
    if (query == map_.end()) {
      std::vector<Eigen::Vector3d> vec;
      vec.reserve(max_points_per_voxel_);
      vec.push_back(point);
      map_.insert({voxel, std::move(vec)});
    } else {
      auto &voxel_data = query->second;
      if (voxel_data.size() == max_points_per_voxel_ ||
          std::any_of(voxel_data.begin(), voxel_data.end(), [&](const auto &existing_point) {
            return (existing_point - point).norm() < resolution_spacing;
          })) {
        continue;
      } else {
        voxel_data.emplace_back(point);

      }
    }
  }
}

std::vector<Eigen::Vector3d> VoxelMap::transform_cloud(const std::vector<Eigen::Vector3d> &points,
                                                       const Sophus::SE3d &transform) {
  std::vector<Eigen::Vector3d> transformed_points;
  transformed_points.reserve(points.size());
  for (const Eigen::Vector3d &point : points) {

    std::vector<Voxel2d> removeFarVoxels(const std::vector<Point> &cloud);
    std::vector<Point> transform_cloud(const std::vector<Point> &points, const Sophus::SE3d &transform);


    std::vector<Point> cloud() const;

    //std::tuple<Eigen::Vector3d, double> firstNearestNeighborQuery(const Eigen::Vector3d &point) const;

    // testing methods
    std::vector<Eigen::Vector3d> getVoxelPoints(const Eigen::Vector3i voxel);
    std::vector<Eigen::Vector3i> getVoxels();

  private:
    double voxel_resolution_;
    double bev_resoloution_;
    double max_range_;
    int max_points_per_voxel_;
    // local map
    std::unordered_map<Voxel, std::vector<Point>> map_;
    std::unordered_map<Voxel2d, unsigned int> bev_lut_map_;
  };

}
