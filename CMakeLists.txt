cmake_minimum_required(VERSION 3.16)

project(VISION)
list(APPEND CMAKE_PREFIX_PATH "/opt/ros/humble")
# 设置构建类型为 Release
set(CMAKE_BUILD_TYPE Release CACHE STRING "Choose the type of build." FORCE)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# The Tongji backend is image recognition only: it supplies YOLO11/OpenVINO
# detections and keypoints, while the current project keeps PnP/EKF/planning
# and the electrical-control protocol.  Set this OFF only to build the legacy
# detector on a host without OpenVINO.
option(AUTO_AIM_TONGJI_VISION "Build the Tongji YOLO11 vision backend" ON)

if(AUTO_AIM_TONGJI_VISION)
    add_compile_definitions(AUTO_AIM_TONGJI_VISION_ENABLED=1)
endif()

# 在设置全局标志之前，先设置Release模式的优化级别
set(CMAKE_CXX_FLAGS_RELEASE "-O2 -Wall")
set(CMAKE_C_FLAGS_RELEASE "-O2")

# 全局编译标志（会被特定构建类型的标志覆盖）
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall")

# 查找必要的包
find_package(OpenCV REQUIRED)
find_package(Threads REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Ceres REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(fmt REQUIRED)
if(AUTO_AIM_TONGJI_VISION)
    find_package(OpenVINO REQUIRED COMPONENTS Runtime)
    find_package(spdlog REQUIRED)
endif()
find_package(PkgConfig REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBUSB REQUIRED libusb-1.0)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rcl REQUIRED)
find_package(rmw REQUIRED)
find_package(rosidl_runtime_c REQUIRED)
find_package(rosidl_typesupport_interface REQUIRED)

# 设置包含目录
include_directories(
    ${CMAKE_SOURCE_DIR}/Backbone/include
    ${CMAKE_SOURCE_DIR}/io/include
    ${CMAKE_SOURCE_DIR}/Armor/include
    ${CMAKE_SOURCE_DIR}/Armor/include/peer
    ${CMAKE_SOURCE_DIR}/Buff/include
    ${CMAKE_SOURCE_DIR}/Test/include
    ${CMAKE_SOURCE_DIR}/tools
    ${CMAKE_SOURCE_DIR}/Omniperception
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
    ${CERES_INCLUDE_DIRS}
    ${YAML_CPP_INCLUDE_DIRS}
    "/opt/MVS/include"
    ${LIBUSB_INCLUDE_DIRS}
    ${rclcpp_INCLUDE_DIRS}
    ${rcl_INCLUDE_DIRS}
    ${rmw_INCLUDE_DIRS}
    ${rosidl_runtime_c_INCLUDE_DIRS}
    ${rosidl_typesupport_interface_INCLUDE_DIRS}
    ${std_msgs_INCLUDE_DIRS}
)

if(AUTO_AIM_TONGJI_VISION)
    include_directories(${CMAKE_SOURCE_DIR}/third_party/tongji)
endif()

# 设置库文件目录
link_directories("/opt/MVS/lib")

# 查找共同源文件（不含main）
file(GLOB_RECURSE commonSources CONFIGURE_DEPENDS
    "${CMAKE_SOURCE_DIR}/Backbone/src/*.cpp"
    "${CMAKE_SOURCE_DIR}/io/src/*.cpp"
    "${CMAKE_SOURCE_DIR}/Armor/src/*.cpp"
    "${CMAKE_SOURCE_DIR}/Buff/src/*.cpp"
    "${CMAKE_SOURCE_DIR}/tools/*.cpp"
    "${CMAKE_SOURCE_DIR}/Omniperception/*.cpp"
)
list(FILTER commonSources EXCLUDE REGEX ".*/build/.*")
# 从common中排除所有含main的文件，避免重复定义
list(FILTER commonSources EXCLUDE REGEX ".*main\\.cpp$")

# The imported area-resize implementation documents this flag because fused
# multiply-add would change its bit-exact OpenCV compatibility path.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    set_source_files_properties(
        "${CMAKE_SOURCE_DIR}/Armor/src/peer_area_resize.cpp"
        PROPERTIES COMPILE_OPTIONS "-ffp-contract=off")
endif()

if(NOT AUTO_AIM_TONGJI_VISION)
    # ArmorDetector keeps the public overload for source compatibility, but
    # the OpenVINO implementation itself must not enter a legacy-only build.
    list(FILTER commonSources EXCLUDE REGEX ".*/TongjiVisionDetector\\.cpp$")
endif()

if(AUTO_AIM_TONGJI_VISION)
    list(APPEND commonSources
        "${CMAKE_SOURCE_DIR}/third_party/tongji/tasks/auto_aim/armor.cpp"
        "${CMAKE_SOURCE_DIR}/third_party/tongji/tasks/auto_aim/yolos/yolo11.cpp"
        "${CMAKE_SOURCE_DIR}/third_party/tongji/tools/img_tools.cpp"
        "${CMAKE_SOURCE_DIR}/third_party/tongji/tools/logger.cpp"
    )
endif()

# 实时运行程序 (live)
add_executable(action
    "${CMAKE_SOURCE_DIR}/Backbone/src/main.cpp"
    ${commonSources}
)

# 离线复盘程序 (review)
add_executable(review
    "${CMAKE_SOURCE_DIR}/Test/src/test.cpp"
    ${commonSources}
)

# Live HikRobot bench test for PnP yaw ambiguity and continuity selection.
add_executable(pnp_jump_test
    "${CMAKE_SOURCE_DIR}/Test/src/pnp_jump_test.cpp"
    ${commonSources}
)

# Standalone camera/USB benchmark.  It intentionally links only the camera
# driver and logger, so clicking its VS Code run configuration does not start
# ROS2, vision inference, serial control, or the side cameras.
add_executable(camera_usb_speed_test
    "${CMAKE_SOURCE_DIR}/Test/src/camera_usb_speed_test.cpp"
    "${CMAKE_SOURCE_DIR}/io/src/hikrobot.cpp"
    "${CMAKE_SOURCE_DIR}/tools/logger.cpp"
)

find_package(spdlog REQUIRED)

find_library(MVS libMvCameraControl.so PATHS /opt/MVS/lib /opt/MVS/lib/64)

target_link_libraries(action
    ${OpenCV_LIBS}
    fmt::fmt
    Threads::Threads
    ${EIGEN3_LIBRARIES}
    ${CERES_LIBRARIES}
    ${MVS}
    ${YAML_CPP_LIBRARIES}
    ${LIBUSB_LIBRARIES}
    ${rclcpp_LIBRARIES}
    ${rcl_LIBRARIES}
    ${rmw_LIBRARIES}
    ${rosidl_runtime_c_LIBRARIES}
    ${rosidl_typesupport_interface_LIBRARIES}
)

target_link_libraries(review
    ${OpenCV_LIBS}
    fmt::fmt
    Threads::Threads
    ${EIGEN3_LIBRARIES}
    ${CERES_LIBRARIES}
    ${MVS}
    ${YAML_CPP_LIBRARIES}
    ${LIBUSB_LIBRARIES}
    ${rclcpp_LIBRARIES}
    ${rcl_LIBRARIES}
    ${rmw_LIBRARIES}
    ${rosidl_runtime_c_LIBRARIES}
    ${rosidl_typesupport_interface_LIBRARIES}
)

target_link_libraries(pnp_jump_test
    ${OpenCV_LIBS}
    fmt::fmt
    Threads::Threads
    ${EIGEN3_LIBRARIES}
    ${CERES_LIBRARIES}
    ${MVS}
    ${YAML_CPP_LIBRARIES}
    ${LIBUSB_LIBRARIES}
    ${rclcpp_LIBRARIES}
    ${rcl_LIBRARIES}
    ${rmw_LIBRARIES}
    ${rosidl_runtime_c_LIBRARIES}
    ${rosidl_typesupport_interface_LIBRARIES}
)

target_link_libraries(camera_usb_speed_test
    ${OpenCV_LIBS}
    fmt::fmt
    spdlog::spdlog
    Threads::Threads
    ${MVS}
    ${LIBUSB_LIBRARIES}
)

if(AUTO_AIM_TONGJI_VISION)
    target_link_libraries(action openvino::runtime)
    target_link_libraries(review openvino::runtime)
    target_link_libraries(pnp_jump_test openvino::runtime)
    target_link_libraries(action spdlog::spdlog)
    target_link_libraries(review spdlog::spdlog)
    target_link_libraries(pnp_jump_test spdlog::spdlog)
endif()

# 设置Release模式的编译选项，使用-O2优化
set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O2 -Wall")

# 输出包含目录的路径
message(STATUS "OpenCV include directories: ${OpenCV_INCLUDE_DIRS}")
message(STATUS "Eigen include directories: ${EIGEN3_INCLUDE_DIR}")
message(STATUS "Ceres include directories: ${CERES_INCLUDE_DIRS}")
message(STATUS "yaml-cpp include directories: ${YAML_CPP_INCLUDE_DIRS}")
message(STATUS "libusb libraries: ${LIBUSB_LIBRARIES}")
message(STATUS "libusb include dirs: ${LIBUSB_INCLUDE_DIRS}")
message(STATUS "rclcpp include dirs: ${rclcpp_INCLUDE_DIRS}")
message(STATUS "rcl include dirs: ${rcl_INCLUDE_DIRS}")
message(STATUS "rmw include dirs: ${rmw_INCLUDE_DIRS}")
message(STATUS "rosidl_runtime_c include dirs: ${rosidl_runtime_c_INCLUDE_DIRS}")
message(STATUS "rosidl_typesupport_interface include dirs: ${rosidl_typesupport_interface_INCLUDE_DIRS}")
message(STATUS "std_msgs include dirs: ${std_msgs_INCLUDE_DIRS}")
message(STATUS "rclcpp libraries: ${rclcpp_LIBRARIES}")
message(STATUS "rcl libraries: ${rcl_LIBRARIES}")
message(STATUS "rmw libraries: ${rmw_LIBRARIES}")
