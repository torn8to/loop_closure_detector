project(loop_closure_detector)
cmake_minimum_required(VERSION 3.05)

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Sophus REQUIRED)
find_package(g2o REQUIRED)
find_package(Iridescence REQUIRED)

add_library(loop_closure_detector SHARED
            src/Backend.cpp
            src/PoseGraphVisualizer.cpp)


target_link_libraries(loop_closure_detector PRIVATE 
      Eigen3::Eigen
      Sophus::Sophus
      g2o::core
      g2o::stuff
      g2o::types_sba
      g2o::types_slam3d
      g2o::solver_dense
      g2o::solver_eigen
      ${OpenCV_LIBS}
      Iridescence::Iridescence)

target_include_directories(loop_closure_detector PUBLIC
      ${CMAKE_CURRENT_SOURCE_DIR}/srrg_hbst
      ${CMAKE_CURRENT_SOURCE_DIR}/src
      ${OpenCV_INCLUDE_DIRS})