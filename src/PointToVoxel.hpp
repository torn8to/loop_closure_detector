#pragma once

#include <Eigen/Core>
#include <cmath>

using Point = Eigen::Vector3d;
using Voxel = Eigen::Vector3i;
using Voxel2d = Eigen::Vector2i;

inline Voxel PointToVoxel(Point point, double voxel_resolution) {
  return Voxel(static_cast<int>(std::floor(point.x() / voxel_resolution)),
               static_cast<int>(std::floor(point.y() / voxel_resolution)),
               static_cast<int>(std::floor(point.z() / voxel_resolution)));
}

inline Voxel2d PointToVoxel2d(Point point, double voxel_resolution) {
  return Voxel(static_cast<int>(std::floor(point.x() / voxel_resolution)),
               static_cast<int>(std::floor(point.y() / voxel_resolution)));
}

template <> struct std::hash<Voxel> {
  std::size_t operator()(const Voxel &point) const {
    return static_cast<size_t>(point.x() * 83492791 ^ point.y() * 6291469 ^ point.z() * 12582917);
  }
};

template <> struct std::hash<Voxel2d> {
  std::size_t operator()(const Voxel2d &point) const {
    return static_cast<size_t>(point.x() * 83492791 ^ point.y() * 6291469);
  }
};
