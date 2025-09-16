#include <rclcpp/rclcpp.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <opencv2/opencv.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

using namespace std::chrono_literals;

class ClickNav2Navigator : public rclcpp::Node {
public:
  ClickNav2Navigator() : Node("click_nav2_navigator"), tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_) {
    // 订阅地图话题
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(10).reliable().transient_local(),
      std::bind(&ClickNav2Navigator::map_callback, this, std::placeholders::_1));

    // 创建NavigateToPose动作客户端
    nav_client_ptr_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
      this, "navigate_to_pose");

    // 初始化可视化窗口
    cv::namedWindow("Nav2 Click Navigation");
    cv::setMouseCallback("Nav2 Click Navigation", on_mouse_click, this);

    // 检查动作服务器可用性
    timer_ = create_wall_timer(1s, [this]() {
      if (!nav_client_ptr_->wait_for_action_server()) {
        RCLCPP_INFO(get_logger(), "Waiting for NavigateToPose action server...");
      } else if (!action_server_available_) {
        action_server_available_ = true;
        RCLCPP_INFO(get_logger(), "Action server available!");
      }
    });

    RCLCPP_INFO(get_logger(), "Nav2 Click Navigator Ready. Click on map to navigate.");
  }

private:
  // 静态鼠标点击处理函数
  static void on_mouse_click(int event, int x, int y, int flags, void* userdata) {
    ClickNav2Navigator* self = static_cast<ClickNav2Navigator*>(userdata);
    if (event == cv::EVENT_LBUTTONDOWN) {
      self->handle_click(x, y);
    }
  }

  void handle_click(int pixel_x, int pixel_y) {
    if (!current_map_) {
      RCLCPP_WARN(get_logger(), "Map not received yet. Cannot set destination.");
      return;
    }

    // 检查是否点击在有效区域
    const int grid_x = pixel_x / map_to_viz_ratio_;
    const int grid_y = pixel_y / map_to_viz_ratio_;

    if (grid_x < 0 || grid_x >= current_map_->info.width ||
        grid_y < 0 || grid_y >= current_map_->info.height) {
      RCLCPP_WARN(get_logger(), "Clicked outside map boundaries");
      return;
    }

    // 检查目标点是否可行走
    const size_t idx = grid_y * current_map_->info.width + grid_x;
    if (current_map_->data[idx] == 100 || current_map_->data[idx] == -1) {
      RCLCPP_WARN(get_logger(), "Clicked on an invalid area (%d). Please select a free space.", current_map_->data[idx]);
      return;
    }

    // 转换为世界坐标
    double wp_x = current_map_->info.origin.position.x +
                  (grid_x + 0.5) * current_map_->info.resolution;
    double wp_y = current_map_->info.origin.position.y +
                  (grid_y + 0.5) * current_map_->info.resolution;

    // 创建目标点
    auto goal_pose = create_goal_pose(wp_x, wp_y);

    // 发送目标到Nav2导航栈
    send_goal(goal_pose);

    // 可视化目标点
    visualize_map();

    // 绘制目标位置（红色标记）
    const int px = grid_x * map_to_viz_ratio_ + map_to_viz_ratio_/2;
    const int py = grid_y * map_to_viz_ratio_ + map_to_viz_ratio_/2;
    cv::circle(map_image_, cv::Point(px, py), 10, cv::Scalar(0, 0, 255), -1);
    cv::imshow("Nav2 Click Navigation", map_image_);
    cv::waitKey(1);
  }

  void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
    current_map_ = msg;

    // 计算可视化缩放比例
    map_to_viz_ratio_ = std::max(1.0, 800.0 / current_map_->info.width);

    // 可视化地图
    visualize_map();
  }

  void visualize_map() {
    if (!current_map_) return;

    const int viz_width = current_map_->info.width * map_to_viz_ratio_;
    const int viz_height = current_map_->info.height * map_to_viz_ratio_;
    map_image_ = cv::Mat::zeros(viz_height, viz_width, CV_8UC3);

    // 渲染地图
    for (int y = 0; y < current_map_->info.height; y++) {
      for (int x = 0; x < current_map_->info.width; x++) {
        const int idx = y * current_map_->info.width + x;
        const int value = current_map_->data[idx];
        cv::Scalar color;

        if (value == 100) {         // 障碍物
          color = cv::Scalar(64, 64, 64);
        } else if (value == 0) {    // 自由空间
          color = cv::Scalar(200, 200, 200);
        } else {                    // 未知区域
          color = cv::Scalar(127, 127, 127);
        }

        cv::rectangle(map_image_,
                     cv::Point(x*map_to_viz_ratio_, y*map_to_viz_ratio_),
                     cv::Point((x+1)*map_to_viz_ratio_-1, (y+1)*map_to_viz_ratio_-1),
                     color, -1);
      }
    }

    cv::imshow("Nav2 Click Navigation", map_image_);
    cv::waitKey(1);
  }

  geometry_msgs::msg::PoseStamped create_goal_pose(double x, double y) {
    geometry_msgs::msg::PoseStamped goal_pose;

    // 设置目标位置
    goal_pose.header.frame_id = "map";
    goal_pose.header.stamp = this->now();
    goal_pose.pose.position.x = x;
    goal_pose.pose.position.y = y;

    // 四元数设置方向 (默认为0朝向)
    goal_pose.pose.orientation.w = 1.0;

    return goal_pose;
  }

  void send_goal(const geometry_msgs::msg::PoseStamped & goal_pose) {
    nav2_msgs::action::NavigateToPose::Goal goal_msg;
    goal_msg.pose = goal_pose;

    RCLCPP_INFO(this->get_logger(), "Sending navigation goal to (%.2f, %.2f)...",
                goal_pose.pose.position.x,
                goal_pose.pose.position.y);

    // 发送目标到服务器
    auto send_goal_options = rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();
    send_goal_options.goal_response_callback =
      std::bind(&ClickNav2Navigator::goal_response_callback, this, std::placeholders::_1);
    send_goal_options.feedback_callback =
      std::bind(&ClickNav2Navigator::feedback_callback, this, std::placeholders::_1, std::placeholders::_2);
    send_goal_options.result_callback =
      std::bind(&ClickNav2Navigator::result_callback, this, std::placeholders::_1);

    nav_client_ptr_->async_send_goal(goal_msg, send_goal_options);
  }

  // 目标响应回调
  void goal_response_callback(std::shared_future<rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr> future) {
    auto goal_handle = future.get();
    if (!goal_handle) {
      RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
    } else {
      RCLCPP_INFO(this->get_logger(), "Goal accepted by Nav2 server");
    }
  }

  // 反馈回调
  void feedback_callback(
    rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr,
    const std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback> feedback)
  {
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                        "Distance to goal: %.2f, Time elapsed: %.1fs",
                        feedback->distance_to_goal,
                        feedback->navigation_time.sec);

    // 可视化：绘制位置（蓝色标记）
    // 注意：实际应用中应从定位系统获得实时位置
    cv::Mat display_image = map_image_.clone();
    int robot_px = static_cast<int>((feedback->current_pose.pose.position.x - current_map_->info.origin.position.x) /
                                   current_map_->info.resolution * map_to_viz_ratio_);
    int robot_py = static_cast<int>((feedback->current_pose.pose.position.y - current_map_->info.origin.position.y) /
                                   current_map_->info.resolution * map_to_viz_ratio_);

    cv::circle(display_image, cv::Point(robot_px, robot_py), 8, cv::Scalar(255, 0, 0), -1);
    cv::imshow("Nav2 Click Navigation", display_image);
    cv::waitKey(1);
  }

  // 结果回调
  void result_callback(
    const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::WrappedResult & result)
  {
    switch (result.code) {
      case rclcpp_action::ResultCode::SUCCEEDED:
        RCLCPP_INFO(this->get_logger(), "Goal reached!");
        break;
      case rclcpp_action::ResultCode::ABORTED:
        RCLCPP_ERROR(this->get_logger(), "Goal was aborted");
        break;
      case rclcpp_action::ResultCode::CANCELED:
        RCLCPP_WARN(this->get_logger(), "Goal was canceled");
        break;
      default:
        RCLCPP_ERROR(this->get_logger(), "Unknown result code");
        break;
    }

    // 可视化：到达目标绘制绿色标记
    int goal_px = static_cast<int>((result.result->pose.pose.position.x - current_map_->info.origin.position.x) /
                                 current_map_->info.resolution * map_to_viz_ratio_);
    int goal_py = static_cast<int>((result.result->pose.pose.position.y - current_map_->info.origin.position.y) /
                                 current_map_->info.resolution * map_to_viz_ratio_);

    cv::circle(map_image_, cv::Point(goal_px, goal_py), 8, cv::Scalar(0, 255, 0), -1);
    cv::imshow("Nav2 Click Navigation", map_image_);
    cv::waitKey(1);
  }

  // ROS 2成员变量
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // Action客户端
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr nav_client_ptr_;

  // TF2
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  // 状态
  nav_msgs::msg::OccupancyGrid::SharedPtr current_map_;
  double map_to_viz_ratio_ = 1.0;
  bool action_server_available_ = false;

  // 可视化
  cv::Mat map_image_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<ClickNav2Navigator>();

  // 在单独的线程中处理OpenCV窗口事件
  std::thread image_thread([node]() {
    while (rclcpp::ok()) {
      cv::waitKey(50); // 处理GUI事件
    }
  });

  rclcpp::spin(node);

  // 清理
  cv::destroyAllWindows();
  rclcpp::shutdown();
  image_thread.join();

  return 0;
}