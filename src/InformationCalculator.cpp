#include "InformationCalculator.hpp"
#include "VoxelMap.hpp"


InformationCalculator::InformationCalculator() {
    fitness_score_threshold = 1;
    min_std_dev_x = 0.1;
    max_std_dev_x = 5.0;
    min_std_dev_q = 0.5;
    max_std_dev_q = 0.2;
    gain_a = 20.0;
}

InformationCalculator::~InformationCalculator() {
    
}

Eigen::Matrix6d InformationCalculator::calculateInformationMatrix(const std::vector<Eigen::Vector3d> &points,
                              const std::shared_ptr<VoxelMap> &voxel_map,
                              const Eigen::Isometry3d & relative_pose) {
    Eigen::Matrix6d information_matrix = Eigen::Matrix6d::Identity();
    double fitness_score = calculateFitnessScore(points, voxel_map, relative_pose);

    double min_var_x = std::pow(min_std_dev_x, 2);
    double max_var_x = std::pow(max_std_dev_x, 2);
    double min_var_q = std::pow(min_std_dev_q, 2);
    double max_var_q = std::pow(max_std_dev_q, 2);
    double wx = weight(gain_a, fitness_score_threshold, min_var_x, max_var_x, fitness_score_threshold);
    double wq = weight(gain_a, fitness_score_threshold, min_var_q, max_var_q, fitness_score_threshold);

    information_matrix.topLeftCorner<3,3>() /=wx;
    information_matrix.bottomRightCorner<3,3>() /=wq;
    
    return information_matrix;
}

double InformationCalculator::calculateFitnessScore(const std::vector<Eigen::Vector3d> & points,
                  const std::shared_ptr<VoxelMap> &voxel_map,
                  const Eigen::Isometry3d & relative_pose) {
    int nr = 0;
    double accumulator = 0;
    std::for_each(points.begin(), points.end(), [&](const auto &point){
        Point neighbor = voxel_map->firestNearestNeighborQuery(point);
        double d = (point-neighbor).norm();
        accumulator += d;
        ++nr;
    });

    return accumulator/static_cast<double>(nr);
}