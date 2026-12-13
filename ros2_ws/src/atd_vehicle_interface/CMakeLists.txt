cmake_minimum_required(VERSION 3.16)
project(atd_vehicle_interface)
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
find_package(ament_cmake_python REQUIRED)
find_package(yaml-cpp REQUIRED)
ament_auto_add_library(atd_vehicle_interface_component SHARED src/pico_node.cpp)
target_compile_features(atd_vehicle_interface_component PUBLIC cxx_std_20)
target_compile_options(atd_vehicle_interface_component PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(atd_vehicle_interface_component yaml-cpp)
rclcpp_components_register_node(atd_vehicle_interface_component
  PLUGIN "atd_vehicle_interface::PicoNode" EXECUTABLE atd_vehicle_interface_node)
ament_python_install_package(${PROJECT_NAME})
ament_auto_add_library(joy_drive_component SHARED src/joy_drive_node.cpp)
target_compile_features(joy_drive_component PUBLIC cxx_std_20)
target_compile_options(joy_drive_component PRIVATE -Wall -Wextra -Wpedantic)
rclcpp_components_register_node(joy_drive_component
  PLUGIN "atd_vehicle_interface::JoyDriveNode" EXECUTABLE joy_drive)
find_package(nlohmann_json REQUIRED)
ament_auto_add_library(auto_drive_component SHARED src/auto_drive_node.cpp)
target_compile_features(auto_drive_component PUBLIC cxx_std_20)
target_compile_options(auto_drive_component PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(auto_drive_component yaml-cpp nlohmann_json::nlohmann_json)
rclcpp_components_register_node(auto_drive_component
  PLUGIN "atd_vehicle_interface::AutoDriveNode" EXECUTABLE auto_drive)
ament_auto_add_library(ftg_drive_component SHARED src/ftg_drive_node.cpp)
target_compile_features(ftg_drive_component PUBLIC cxx_std_20)
target_compile_options(ftg_drive_component PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(ftg_drive_component yaml-cpp nlohmann_json::nlohmann_json)
rclcpp_components_register_nodes(ftg_drive_component "atd_vehicle_interface::FtgDriveNode")
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
# 小さい編集元だけを同梱する。Pico SDK と ARM 成果物は ROS の build/install に含めない。
install(DIRECTORY
  firmware/pico_rev6/src firmware/pico_rev6/include
  firmware/pico_rev6/scripts firmware/pico_rev6/tests
  DESTINATION share/${PROJECT_NAME}/firmware/pico_rev6
  USE_SOURCE_PERMISSIONS
  FILES_MATCHING PATTERN "*.c" PATTERN "*.h" PATTERN "*.sh" PATTERN "*.py"
  PATTERN "__pycache__" EXCLUDE PATTERN ".cache" EXCLUDE
  PATTERN ".git" EXCLUDE PATTERN "vendor" EXCLUDE PATTERN "build" EXCLUDE)
install(FILES firmware/pico_rev6/CMakeLists.txt firmware/pico_rev6/README.md
  firmware/pico_rev6/BENCH_CHECK.md firmware/pico_rev6/LED_SIGNALS.md
  DESTINATION share/${PROJECT_NAME}/firmware/pico_rev6)
if(BUILD_TESTING)
  add_executable(test_ftg_speed test/test_ftg_speed.cpp)
  target_compile_features(test_ftg_speed PRIVATE cxx_std_20)
  # Keep the test assertions active in the default Release build.
  target_compile_options(test_ftg_speed PRIVATE -UNDEBUG)
  add_test(NAME ftg_speed COMMAND test_ftg_speed)
  add_executable(test_ftg_handover test/test_ftg_handover.cpp test/joy_drive_rev6.c
    firmware/pico_rev6/src/rev6_core.c firmware/pico_rev6/src/rev6_transport.c
    firmware/pico_rev6/src/jpbb_protocol.c)
  target_compile_features(test_ftg_handover PRIVATE cxx_std_20 c_std_11)
  target_compile_options(test_ftg_handover PRIVATE -UNDEBUG)
  target_include_directories(test_ftg_handover PRIVATE include firmware/pico_rev6/include)
  add_test(NAME ftg_handover COMMAND test_ftg_handover)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(joy_drive_tests test APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  find_package(sensor_msgs REQUIRED)
  add_executable(test_joy_drive_ros test/test_joy_drive_ros.cpp)
  target_compile_features(test_joy_drive_ros PRIVATE cxx_std_20)
  target_link_libraries(test_joy_drive_ros joy_drive_component
    sensor_msgs::sensor_msgs__rosidl_typesupport_cpp)
  add_test(NAME joy_drive_ros COMMAND test_joy_drive_ros)
  add_executable(test_auto_drive_ros test/test_auto_drive_ros.cpp)
  target_compile_features(test_auto_drive_ros PRIVATE cxx_std_20)
  target_link_libraries(test_auto_drive_ros auto_drive_component yaml-cpp nlohmann_json::nlohmann_json)
  add_test(NAME auto_drive_ros COMMAND test_auto_drive_ros)
  add_executable(test_auto_calibration test/test_auto_calibration.cpp)
  target_compile_features(test_auto_calibration PRIVATE cxx_std_20)
  target_compile_options(test_auto_calibration PRIVATE -UNDEBUG)
  target_include_directories(test_auto_calibration PRIVATE include ${atd_control_INCLUDE_DIRS})
  target_link_libraries(test_auto_calibration PRIVATE yaml-cpp nlohmann_json::nlohmann_json)
  add_test(NAME auto_calibration COMMAND test_auto_calibration)
  add_executable(test_joy_modes test/test_joy_modes.cpp)
  target_compile_features(test_joy_modes PRIVATE cxx_std_20)
  target_compile_options(test_joy_modes PRIVATE -UNDEBUG)
  target_include_directories(test_joy_modes PRIVATE include ${atd_control_INCLUDE_DIRS})
  target_link_libraries(test_joy_modes PRIVATE nlohmann_json::nlohmann_json)
  add_test(NAME joy_modes COMMAND test_joy_modes)
  add_executable(test_receiverless test/test_receiverless.cpp)
  target_compile_features(test_receiverless PRIVATE cxx_std_20)
  target_include_directories(test_receiverless PRIVATE include)
  add_test(NAME receiverless COMMAND test_receiverless)
  add_executable(test_pico_protocol test/test_protocol.cpp)
  target_compile_features(test_pico_protocol PRIVATE cxx_std_20)
  target_include_directories(test_pico_protocol PRIVATE include)
  add_test(NAME pico_protocol COMMAND test_pico_protocol)
  add_executable(test_pico_serial test/test_serial.cpp)
  target_compile_features(test_pico_serial PRIVATE cxx_std_20)
  target_include_directories(test_pico_serial PRIVATE include)
  add_test(NAME pico_serial COMMAND test_pico_serial)
  add_executable(test_pico_settings test/test_pico_settings.cpp
    firmware/pico_rev6/src/rev6_config.c firmware/pico_rev6/src/rev6_core.c
    firmware/pico_rev6/src/rev6_transport.c firmware/pico_rev6/src/jpbb_protocol.c)
  target_compile_features(test_pico_settings PRIVATE cxx_std_20 c_std_11)
  target_compile_options(test_pico_settings PRIVATE -UNDEBUG)
  target_include_directories(test_pico_settings PRIVATE include firmware/pico_rev6/include)
  add_test(NAME pico_settings COMMAND test_pico_settings)
  add_test(NAME pico_firmware_host COMMAND "${CMAKE_COMMAND}" -E env
    "CC=${CMAKE_C_COMPILER}"
    "JPBB_PICO_TEST_BUILD_DIR=${CMAKE_CURRENT_BINARY_DIR}/firmware-host-tests"
    "PYTHONDONTWRITEBYTECODE=1"
    bash "${CMAKE_CURRENT_SOURCE_DIR}/firmware/pico_rev6/scripts/test.sh")
endif()
ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
