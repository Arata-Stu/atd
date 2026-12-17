# 固定版 cuVSLAM のルートから add_subdirectory で追加する評価用ターゲット。
enable_language(CUDA)
add_library(planar_normal STATIC planar_normal.cu)
target_link_libraries(planar_normal PUBLIC CUDA::cudart_static)
target_sources(pnp PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/planar_adapter.cpp")
target_include_directories(pnp PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(pnp PUBLIC planar_normal)

find_package(ament_cmake REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp REQUIRED)

option(ATD_BUILD_OFFLINE_TOOLS "Build Notebook rosbag tools and CUDA test" ON)
if(ATD_BUILD_OFFLINE_TOOLS)
  find_package(rosbag2_cpp REQUIRED)
  find_package(rosbag2_storage REQUIRED)
  add_executable(planar_vo_bag planar_vo_bag.cpp bag_input.cpp)
  set_target_properties(planar_vo_bag PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
  target_include_directories(planar_vo_bag PRIVATE "${CMAKE_SOURCE_DIR}/libs")
  target_compile_options(planar_vo_bag PRIVATE -Wall -Wextra)
  target_link_libraries(planar_vo_bag PRIVATE cuvslam Eigen3::Eigen
    rosbag2_cpp::rosbag2_cpp rosbag2_storage::rosbag2_storage tf2::tf2
    ${tf2_msgs_TARGETS} ${sensor_msgs_TARGETS} rclcpp::rclcpp)

  add_executable(planar_pnp_test ../test/planar_pnp_test.cpp)
  target_link_libraries(planar_pnp_test PRIVATE planar_normal Eigen3::Eigen)
  add_test(NAME planar_pnp_test COMMAND planar_pnp_test)
endif()
add_executable(planar_alignment_test ../test/planar_alignment_test.cpp)
add_test(NAME planar_alignment_test COMMAND planar_alignment_test)
add_executable(gyro_prior_test ../test/gyro_prior_test.cpp)
target_link_libraries(gyro_prior_test PRIVATE Eigen3::Eigen)
add_test(NAME gyro_prior_test COMMAND gyro_prior_test)
add_executable(fixed_map_test ../test/fixed_map_test.cpp)
target_include_directories(fixed_map_test PRIVATE "${CMAKE_SOURCE_DIR}/libs")
target_link_libraries(fixed_map_test PRIVATE cuvslam Eigen3::Eigen)
add_test(NAME fixed_map_test COMMAND fixed_map_test)

add_executable(ground_constraint_test ../test/ground_constraint_test.cpp)
target_include_directories(ground_constraint_test PRIVATE "${CMAKE_SOURCE_DIR}/libs")
target_link_libraries(ground_constraint_test PRIVATE cuvslam Eigen3::Eigen)
add_test(NAME ground_constraint_test COMMAND ground_constraint_test)

# Keep the patched core private to this component. The NVIDIA package remains available for visual/VIO.
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(isaac_ros_visual_slam_interfaces REQUIRED)
set(gyro_prefix "${CMAKE_BINARY_DIR}/gyro_z")
set_target_properties(planar_normal PROPERTIES POSITION_INDEPENDENT_CODE ON)
add_library(atd_gyro_z SHARED gyro_node.cpp)
target_include_directories(atd_gyro_z PRIVATE "${CMAKE_SOURCE_DIR}/libs")
target_compile_options(atd_gyro_z PRIVATE -Wall -Wextra)
target_link_libraries(atd_gyro_z PRIVATE cuvslam Eigen3::Eigen tf2::tf2
  ${tf2_msgs_TARGETS} ${sensor_msgs_TARGETS} ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS}
  ${diagnostic_msgs_TARGETS} ${isaac_ros_visual_slam_interfaces_TARGETS}
  rclcpp::rclcpp rclcpp_components::component)
target_link_options(atd_gyro_z PRIVATE "-Wl,--exclude-libs,ALL" "-Wl,-z,defs")
set_target_properties(atd_gyro_z PROPERTIES LIBRARY_OUTPUT_DIRECTORY "${gyro_prefix}/lib")
file(GENERATE OUTPUT "${gyro_prefix}/share/ament_index/resource_index/rclcpp_components/atd_gyro_z"
  CONTENT "atd_vo::GyroNode;lib/$<TARGET_FILE_NAME:atd_gyro_z>\n")
add_executable(gyro_stream_test ../test/gyro_stream_test.cpp)
target_link_libraries(gyro_stream_test PRIVATE Eigen3::Eigen)
add_test(NAME gyro_stream_test COMMAND gyro_stream_test)
