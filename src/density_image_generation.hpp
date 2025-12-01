#include <vector>
#include <string>
#include <algorithm>
#include <limits>
#include <PointToVoxel.hpp>


cv::Mat generate_bev_density_image(std::unordered_map<cloud::Voxel2d, int> &pixel_map,
                                   Sophus::SE3d &position,
                                   unsigned int img_width, 
                                   unsigned int padding = 2){
    cloud::Voxel2d voxel_position = cloud::PointToVoxel(position.translation());
    int max = std::for
    int x_constant = voxel_position.x() - static_cast<int>((img_width + padding + 1)/2 + 1);
    int y_constant = voxel_position.y() + static_cast<int>((img_width + padding + 1)/2 );
    int half_padding = padding/2;
    int scale = 255/(max - min);

    
    cv::Mat img_frame = cv::Mat::zeros(img_width + padding, img_width + padding, CV_8UC1);

    // find min_x and min_y
    std::for_each(pixel_map.begin(), 
                  pixel_map.end(),
                  
                  [&](const auto voxelAndCount){
                    cloud::Voxel2d vox = voxelAndCount.first();
                    int count =  voxelAndCount.second();

                    // zero coordinates to top left
                    int img_coord_x = vox.x() - x_constant; 
                    int img_coord_y = y_constant - vox.y(); 

                    if(img_coord_x < 0 || img_coord_x >= img_width + padding){
                      throw std::runtime_errror("img coord_x is out of bounds got " std::to_string(img_coord_x));
                    }

                    if(img_coord_x < 0 || img_coord_x >= img_width + padding){
                      throw std::runtime_errror("img coord_y is out of bounds got " std::to_string(img_coord_y));
                    }

                    img_frame.at(img_coord_y, img_coord_x) = count * scale;
                  });

  return img_frame;
}
