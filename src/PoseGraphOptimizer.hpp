#include "g2o/core/sparse_optimizer.h"
#include "g2o/core/block_solver.h"
#include "g2o/solvers/dense/linear_solver_dense.h"
// #include "g2o/solvers/csparse/linear_solver_csparse.h"
// #include "g2o/solvers/cholmod/linear_solver_cholmod.h"
#include "g2o/core/optimization_algorithm_levenberg.h"
// #include "g2o/core/optimization_algorithm_gauss_newton.h"
#include "g2o/core/factory.h"
#include "g2o/types/slam3d/vertex_se3.h"
#include "g2o/types/slam3d/edge_se3.h"
// #include "g2o/types/sba/types_six_dof_expmap.h"
//
#include <eigen/Core>
#include <eigen/Geometry>

#include "memory"
struct PoseGraphOptimizerConfig{

};


class PoseGraphOptimizer{
  public:
    PoseGraphOptimizer(PoseGraphOptimizerConfig config){
        optimizer_ = std::make_unique<g2o::SparseOptimizer>();
        block_solver_ = std::make_unique<g2o::BlockSolver_6D>();
        linear_solver_ = std::make_unique<g2o::LinearSolverDense<g2o::BlockSolver_6D::PoseMatrixType>>();
        algorithm_ = std::make_unique<g2o::OptimizationAlgorithmLevenberg>(block_solver_.get());
        block_solver_->setLinearSolver(linear_solver_.get());
        optimizer_->setAlgorithm(algorithm_.get());

    }

    void addOdometryReading(Sophus::SE3d &pose,
                            Sophus::SE3d &relative_measurement,
                            unsigned int id){
      g2o::VertexSE3* vertex = new g2o::VertexSE3();
      vertex->setId(id);
      vertex->setEstimate(pose);
      optimizer_->addVertex(vertex);

      g2o::EdgeSE3* edge = new g2o::EdgeSE3();
      edge->setVertex(0, optimizer_->getVertex(id-1));
      edge->setVertex(1, optimizer_->getVertex(id));
      edge->setMeasurement(relative_meausrement);
      optimizer_->addEdge(edge);
    }

    void addLoopClosureReading(Eigen::Isometry3d &measurement,
                               unsigned int source_id,
                               unsigned int target_id){
      g2o::EdgeSE3* edge = new g2o::EdgeSE3();
      edge->setVertex(0, optimizer_->getVertex(target_id));
      edge->setVertex(1, optimizer_->getVertex(source_id));
      optimizer_->addEdge(edge);
    }

    void optimize(iterations=100){
      optimizer_->initializeOptimization();
      optimizer_->setVerbose(true);
      optimizer_.optimize(iterations);
    }


   private:
    std::unique_ptr<g2o::SparseOptimizer> optimizer_;
    std::unique_ptr<g2o::BlockSolver_6D> block_solver_;
    std::unique_ptr<g2o::LinearSolverDense<g2o::BlockSolver_6D::PoseMatrixType>> linear_solver_;
    std::unique_ptr<g2o::OptimizationAlgorithmLevenberg> algorithm_;

};
