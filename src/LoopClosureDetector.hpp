#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/xfeatures2d.hpp>
#include <memory>
#include <utility>
#include <array>

#include <eigen/Core>

#include "srrg_hbst/srrg_hbst/binary_tree.hpp"
#include "srrg_hbst/srrg_hbst/binary_node.hpp"
#include "srrg_hbst/srrg_hbst/binary_matchable.hpp"
#include "srrg_hbst/srrg_hbst/binary_match.hpp"


#include "ransac.hpp"


struct LoopClosureDetectorConfig{
  unsigned int num_ransac_iterations = 100;
  double inlier_threshold = 3.0;
  unsigned int hamming_distance_threshold = 15;
  unsigned int point_match_threshold = 25;
  srrg_hbst::SplittingStrategy tree_split = srrg_hbst::SplittingStrategy::SplitUneven;
};

struct MatchingResult{
  unsigned int _id;
  Eigen::Matrix2d rotation;
  double theta;
  Eigen::Vector2d translation;
};

class LoopClosureDetector{
  using keypoint = std::array<float, 2>;
  using Keypoints = std::vector<keypoint>;
  using Descriptors = std::vector<bool>;

  using BinaryTree = srrg_hbst::BinaryTree256<keypoints>;
  using Matchable256 = srrg_hbst::BinaryMatchable<keypoints, 256>;
  using Match256 = srrg_hbst::BinaryMatch<Matchable256, double>;

  public:
    LoopClosureDetector(LoopClosureDetector lcd_config){
      inlier_threshold_ = lcd_config.inlier_threshold;
      num_iterations_ = lcd_config.num_ransac_iterations;
      hamming_distance_threshold_ = lcd_config.hamming_distance_threshold;
      point_match_threshold_ = lcd_config.point_match_threshold;
      tree_split_ = tree_split;

      orb_detector = cv::ORB::create(num_features);
    }
    
    std::vector<MatchingResult> match(cv::Mat img){

    }

    void add(Keypoints keyPts, Descriptors descriptors, unsigned int id){

    }

    std::vector<Match256> pruneMatches(std::vector<Match256> matches){

  
    }
    
  private:
    cv::Ptr<cv::Orb> orb_detector;
    std::unique_ptr<BinaryTree> tree_;
    unsigned int hamming_distance_threshold_ ;
    unsigned int point_match_threshold_;
    unsigned int num_ransac_iterations_;
    double inlier_threshold_;
    unsigned int num_features_;
    srrg_hbst::SplittingStrategy tree_split_;

};
