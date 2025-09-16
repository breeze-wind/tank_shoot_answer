cmake_minimum_required(VERSION 3.8)
project(test_nav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED)
# 1. 查找消息生成依赖
find_package(rosidl_default_generators REQUIRED)
add_executable(test_nav_node src/test_nav_node.cpp)
ament_target_dependencies(test_nav_node
        rclcpp
        geometry_msgs
        std_msgs
        cv_bridge
        nav_msgs
        sensor_msgs
        OpenCV
)
install(TARGETS
        test_nav_node  # 要安装的可执行文件名（与 add_executable 的第一个参数一致）
        DESTINATION lib/${PROJECT_NAME}  # 安装路径：install/mapping/lib/mapping/（ROS 2 固定规范）
)
if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    # the following line skips the linter which checks for copyrights
    # comment the line when a copyright and license is added to all source files
    set(ament_cmake_copyright_FOUND TRUE)
    # the following line skips cpplint (only works in a git repo)
    # comment the line when this package is in a git repo and when
    # a copyright and license is added to all source files
    set(ament_cmake_cpplint_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()
endif()

ament_package()