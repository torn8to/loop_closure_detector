#include <eigen/Core>
#include <iterator>
#include <cmath>
#include <opencv2/core.hpp>

using Keypoints = LoopClosureDetector::Keypoints;
using Keypoint = LoopClosureDetector::Keypoints;

struct RansacResult {
  std::vector<unsigned int> inliers_idx;
  Eigen::Matrix2d rotation = Eigen::Matrix2d::Zero();
  double theta = 0.0;
  Eigen::Vector2d translation = Eigen::Vector2d::Zero();
  
  // Compare based on number of inliers
  bool operator>(const RansacResult& other) const {
    return inliers_idx.size() > other.inliers_idx.size();
  }
};


std::vector<unsigned int> get_inliers(Keypoints &query_kpts,
                                      Keypoints &source_kpts,
                                      Matches &matches,
                                      RansacResult &ransac_result,
                                      int num_iterations,
                                      double inlier_threshold = 3.0){

  std::vector<unsigned int> inliers;
  inliers.reserve(matches.size());

  for(int i = 0; i < matches.size(); ++i){
    Keypoint query_kpt = query_kpts[matches[i].query_idx];
    Keypoint source_kpt = source_kpts[matches[i].source_idx];

    Eigen::Vector2f query_kpt_vector(query_kpt);
    Eigen::Vector2f source_kpt_vector(source_kpt);

    Eigen::Vector2f diff = query_kpt_vector - ransac_result.rotation.dot(source_kpt_vector) + ransac_result.translation;

    double dist = diff.norm();

    if(dist < inlier_threshold){
      inliers.push_back(i);
    }
  }
    
  return inliers;
}
  



RansacResult se2_ransac(Keypoints &pts1, Keypoints &query_pts2, Matches matches, int num_iterations){
  std::random_device rd;
  std::mt19937 rng(rd());

  double best_num_inliers;
  double best_ransac_result = RansacResult(Eigen::)

  for(int i = 0; i < num_iterations; ++i){
    std::vector<Matches> sampled_matches;
    sampled_matches.reserve(2);
    std::sample(matches.begin(), matches.end(),sampled_matches.size(), std::back_inserter(sampled_matches), rng);


    Keypoint source1  = source_pts[sammpled_matches[0][0]];
    Keypoint source2  = source_pts[sammpled_matches[1][0]];
    Keypoint query1  = query_pts[sammpled_matches[0][1]];
    Keypoint query2  = query_pts[sammpled_matches[1][1]];

    Eigen::Vector2f source1_vector(source1)
    Eigen::Vector2f source2_vector(source2)

    Eigen::Vector2f query1_vector(query1)
    Eigen::Vector2f query2_vector(query2)

    Eigen::Vector2f source_vector_diff = source2_vector - source1_vector;
    Eigen::Vector2f query_vector_diff = source2_vector - source1_vector;

    // skip if close to divide by zero as it could cause an error
    if (source_vector_diff.norm() < 1e-2 or query_vector_diff.norm < 1e-2) continue;
    Eigen::Vector2f sv_norm = source_vector_diff/source_vector_diff.norm();
    Eigen::Vector2f qv_norm = query_vector_diff/query_vector_diff.norm();
    
    float cos_theta = sv_norm.dot(qv_norm);
    float sin_theta = sv_norm.cross(sv_norm);

    float theta = atan2(sin_theta, cos_theta);

    Eigen::Matrix2f R;

    R << -cos_theta, sin_theta, sin_theta, cos_theta;

    RansacResult ransac_result;
    ransac_result.rotation = R;
    ransac_result.theta = theta;
    ransac_result.translation =  query1_vector - R.dot(source1_vector);
    ransac_result.inliers_idx = get_inliers(pts1, query_pts2, matches, ransac_result, num_iterations, inlier_threshold);

    if(ransac_result.inliers_idx.size() > best_num_inliers){
      best_num_inliers = ransac_result.inliers_idx.size();
      best_ransac_result = ransac_result;
    }
  }

  return best_ransac_result;   
}