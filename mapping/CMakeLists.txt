cmake_minimum_required(VERSION 3.8)
project(mapping)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(common_types REQUIRED)
find_package(common_utils REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED)
# 1. 查找消息生成依赖
find_package(rosidl_default_generators REQUIRED)

# 2. 声明要生成的消息文件
rosidl_generate_interfaces(${PROJECT_NAME}
        "msg/Robots.msg"  # 你的自定义消息文件
        DEPENDENCIES builtin_interfaces std_msgs  # 依赖的基础消息
)

# 3. 链接消息库（确保节点能使用自定义消息）
ament_export_dependencies(rosidl_default_runtime)

add_executable(mapping_node src/mapping_node.cpp)
ament_target_dependencies(mapping_node
        common_types
        common_utils
        rclcpp
        geometry_msgs
        std_msgs
        cv_bridge
        nav_msgs
        sensor_msgs
        OpenCV
)
install(TARGETS
        mapping_node  # 要安装的可执行文件名（与 add_executable 的第一个参数一致）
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