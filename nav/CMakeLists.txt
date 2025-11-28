cmake_minimum_required(VERSION 3.10)
project(robot_behavior_tree)

# 寻找 BehaviorTree.CPP
find_package(behaviortree_cpp_v3 REQUIRED)

# 包含头文件
include_directories(
        ${behaviortree_cpp_v3_INCLUDE_DIRS}
)

# 创建可执行文件
add_executable(robot_bt_main
        src/main.cpp
        src/test_nav_node.cpp

)

# 链接库
target_link_libraries(robot_bt_main
        ${behaviortree_cpp_v3_LIBRARIES}
)

# C++标准
set_target_properties(robot_bt_main PROPERTIES
        CXX_STANDARD 14
        CXX_STANDARD_REQUIRED ON
)