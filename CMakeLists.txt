project(loop_closure_detector)
cmake_minimum_required(3.15)

find_package(OpenCV REQUIRED)
find_package(eigen3 REQUIRED)
find_package(sophus REQUIRED)

set(hbst_headers
  srrg_hbst/srrg_hbst/types/binary_match.hpp
  srrg_hbst/srrg_hbst/types/binary_matchable.hpp
  srrg_hbst/srrg_hbst/types/binary_node.hpp
  srrg_hbst/srrg_hbst/types/binary_tree.hpp
)


add_library(loop_closure_detector SHARED
            src/LoopClosureDetector.cpp)


target_link_libraries(loop_closure_detector PRIVATE ${OpenCV_LIBS})

target_include_directories(loop_closure_detector ${OpenCV_INCLUDE_DIRS} ${hbst_headers})