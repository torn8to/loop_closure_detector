#include "LoopClosureDetector.hpp"
#include "PoseGraphOptimizer.hpp"
using namespace Eigen;

struct PipelineConfig{
  LoopClosureDetectorConfig lcd_config;
  PoseGraphOptimizerConfig pgo_config;
};

class Pipeline{
public:
  Pipeline(PipelineConfig config){
    config_ = config;
    lcd_ = LoopClosureDetector(config.lcd_config);
    pgo_ = PoseGraphOptimizer(config.pgo_config);

  }

  void addOdometryReading(Sophus::SE3d &pose,
                          unsigned int id){

    Eigen::Matrix3d rotation = pose.rotationMatrix();
    Eigen::Vector3d translation = pose.translation();
    
    Eigen::Isometry3d isometry;

    isometry.linear() = rotation;
    isometry.translation() = translation;
    
    Eigen::Isometry3d relative_pose = isometry;

    isometry.linear() = rotation;
    isometry.translation() = translation;

    }

private:
  std::vector<Eigen::Isometry3d> relative_poses_;
  LoopClosureDetector lcd_;
  PoseGraphOptimizer pgo_;
  PipelineConfig config_;
};
