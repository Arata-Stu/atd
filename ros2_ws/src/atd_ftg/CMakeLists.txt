cmake_minimum_required(VERSION 3.16)
project(atd_ftg)
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(atd_ftg_component SHARED src/planner.cpp src/floor.cpp src/preview.cpp src/depth_ftg_node.cpp)
target_compile_features(atd_ftg_component PUBLIC cxx_std_20)
rclcpp_components_register_node(atd_ftg_component
  PLUGIN "atd_ftg::DepthFTGNode"
  EXECUTABLE depth_ftg)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_ftg test/test_ftg.cpp src/planner.cpp src/floor.cpp src/preview.cpp)
  target_include_directories(test_ftg PRIVATE include)
  target_compile_features(test_ftg PRIVATE cxx_std_20)
  add_test(NAME ftg_core COMMAND test_ftg)
endif()
install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
