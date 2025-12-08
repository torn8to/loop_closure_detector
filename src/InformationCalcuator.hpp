#pragma once
#include <Eigen/Geometry>
#include <Eigen/Core>
#include "VoxelMap.hpp"

#include <vector>
#include <cmath>

// stolen from https://github.com/koide3/hdl_graph_slam/blob/master/src/hdl_graph_slam/information_matrix_calculator.cpp\
// as it is the simplest way i found to copute the information matrix

using Eigen::Isometry3d;
using Eigen::Matrix6d = Eigen::Matrix<double, 6, 6>;

class InformationCalcuator {
public:
  InformationCalcuator() {}
  ~InformationCalcuator() {}


  Eigen::Matrix6d calculateInformationMatrix(std::vector<Eigen::Vector3d> &points,
                              std::shared_ptr<VoxelMap> &voxel_map,
                              Eigen::Isometry3d & relative_pose);

  void calculateFitnessScore(std::vector<Eigen::Vector3d> & points,
                 std::shared_ptr<VoxelMap> &voxel_map,
                 Eigen::Isometry3d & relative_pose);

private:

    double weight(double a, double max_x, double min_y, double max_y, double x) const {
        double y = 1.0 -std::exp(-gain * x) / (1.0 - std::exp(-gain * max_x))        
        return min_y + (max_y - min_y) * y;
    }
    bool const_information_mode = false;
    double const_std_dev_x = 0.5;
    double const_std_dev_q = 0.1;

    double fitness_score_threshold;
    double min_std_dev_x;
    double max_std_dev_x;
    double min_std_dev_q;
    double max_std_dev_q;
    double gain_a;
};