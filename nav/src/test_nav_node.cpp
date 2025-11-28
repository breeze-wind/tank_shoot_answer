// 继承 BT::AsyncActionNode（异步动作节点，避免阻塞 BT）
class ComputePathToPose : public BT::AsyncActionNode {
public:
  ComputePathToPose(const std::string& name, const BT::NodeConfig& config)
      : BT::AsyncActionNode(name, config) {
    // 初始化全局规划器客户端（如通过 ROS 2 Action 调用）
    planner_client_ = node_->create_client<nav2_msgs::action::ComputePathToPose>("compute_path_to_pose");
  }

  // 执行规划逻辑（BT 调用此函数）
  BT::NodeStatus tick() override {
    // 1. 从黑板获取目标点（{goal}）
    BT::Optional<geometry_msgs::msg::PoseStamped> goal = getInput<geometry_msgs::msg::PoseStamped>("goal");
    if (!goal) { return BT::NodeStatus::FAILURE; }

    // 2. 发送规划请求（调用 Nav2 规划器 Action）
    auto goal_msg = nav2_msgs::action::ComputePathToPose::Goal();
    goal_msg.goal = goal.value();
    auto future = planner_client_->async_send_goal(goal_msg);

    // 3. 等待规划结果
    if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      RCLCPP_ERROR(node_->get_logger(), "规划超时");
      return BT::NodeStatus::FAILURE;
    }

    // 4. 规划成功：将路径存入黑板（{path}）
    auto result = future.get();
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
      setOutput("path", result.result->path);
      return BT::NodeStatus::SUCCESS;
    }

    return BT::NodeStatus::FAILURE;
  }

  // 静态函数：声明输入输出端口（与 XML 中 {goal}、{path} 绑定）
  static BT::PortsList providedPorts() {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "目标点位姿"),
      BT::OutputPort<nav_msgs::msg::Path>("path", "规划的路径")
    };
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<nav2_msgs::action::ComputePathToPose>::SharedPtr planner_client_;
};