//
// Created by sfx233 on 2025/8/22.
//
#include "rclcpp/rclcpp.hpp"
#include "cv_bridge/cv_bridge.h"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "opencv2/opencv.hpp"
#include <vector>

// 自定义导航地图结构体
struct NavigationMap {
    cv::Rect supply_area;
    std::vector<cv::Point> portals;
    cv::Mat occupancy_grid;
    cv::Point self_position;
    std::vector<cv::Point> enemy_positions;
};

class MapParser : public rclcpp::Node {
public:
    MapParser() : Node("mapping_node") {
        // 1. 初始化订阅者和发布者
        image_sub_ = create_subscription<sensor_msgs::msg::Image>(
            "/image_raw", rclcpp::QoS(10),
            [this](const sensor_msgs::msg::Image::ConstSharedPtr msg) {
                process_image(msg);
            });
        map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("occupancy_grid", 10);

        // 2. 初始化制图检测参数（可根据实际场景调整）
        obstacle_ratio_threshold_ = 0.001;    // 障碍物占比阈值：≥0.1%视为合格地图
        max_no_change_count_ = 20;           // 连续无变化次数上限：20次后停止制图
        grid_change_threshold_ = 0.0003;       // 地图变化量阈值：<0.03%视为无变化
        qualified_map_count_ = 0;            // 已生成合格地图的次数
        consecutive_no_change_count_ = 0;    // 连续无变化的合格地图次数
        is_mapping_stopped_ = false;         // 制图是否已停止的标记
    }

private:
    // -------------------------- 新增：辅助函数1：统计障碍物占比 --------------------------
    // 输入：栅格地图数据；输出：障碍物（100）占总栅格的比例
    double calculate_obstacle_ratio(const std::vector<int8_t>& grid_data) {
        if (grid_data.empty()) return 0.0;
        int obstacle_count = 0;
        // 遍历栅格数据，统计障碍物数量
        for (int8_t val : grid_data) {
            if (val == 100) obstacle_count++;
        }
        // 计算占比（障碍物数 / 总栅格数）
        return static_cast<double>(obstacle_count) / grid_data.size();
    }

    // -------------------------- 新增：辅助函数2：计算两次地图的变化量 --------------------------
    // 输入：前一次合格地图数据、当前地图数据；输出：变化栅格占总栅格的比例
    double calculate_grid_change(const std::vector<int8_t>& prev_data, const std::vector<int8_t>& curr_data) {
        if (prev_data.size() != curr_data.size() || prev_data.empty()) return 1.0; // 尺寸不匹配视为大幅变化
        int change_count = 0;
        // 遍历对比每个栅格，统计变化的栅格数（仅关注0/100的变化，忽略未知区域-1）
        for (size_t i = 0; i < prev_data.size(); ++i) {
            if ((prev_data[i] == 0 || prev_data[i] == 100) &&
                (curr_data[i] == 0 || curr_data[i] == 100) &&
                prev_data[i] != curr_data[i]) {
                change_count++;
            }
        }
        // 计算变化量占比
        return static_cast<double>(change_count) / prev_data.size();
    }

    // -------------------------- 新增：辅助函数3：判断当前地图是否合格 --------------------------
    bool is_grid_qualified(const nav_msgs::msg::OccupancyGrid& grid_msg) {
        double obstacle_ratio = calculate_obstacle_ratio(grid_msg.data);
        RCLCPP_DEBUG(this->get_logger(), "当前地图障碍物占比：%.2f%%（阈值：%.2f%%）",
                    obstacle_ratio * 100, obstacle_ratio_threshold_ * 100);

        // 合格条件：障碍物占比≥阈值
        if (obstacle_ratio >= obstacle_ratio_threshold_) {
            RCLCPP_INFO(this->get_logger(), "地图合格（障碍物占比：%.2f%%）", obstacle_ratio * 100);
            return true;
        } else {
            RCLCPP_WARN(this->get_logger(), "地图不合格（障碍物占比：%.2f%% < 阈值：%.2f%%），不发布",
                       obstacle_ratio * 100, obstacle_ratio_threshold_ * 100);
            return false;
        }
    }

    // -------------------------- 原有：图像显示与保存 --------------------------
    void print_cv_picture(cv_bridge::CvImagePtr cv_ptr) {
        cv::namedWindow("Converted Image", cv::WINDOW_NORMAL);
        cv::resizeWindow("Converted Image", 640, 480);

        const std::string save_path = "/home/sfx233/saved_image.jpg";
        const bool save_success = cv::imwrite(save_path, cv_ptr->image);
        if (save_success) {
            RCLCPP_INFO(this->get_logger(), "图像保存成功！路径：%s", save_path.c_str());
        } else {
            RCLCPP_ERROR(this->get_logger(), "图像保存失败！请检查路径权限或是否存在");
        }

        cv::imshow("Converted Image", cv_ptr->image);
        cv::waitKey(1);
    }

    // -------------------------- 原有：静态元素检测（含障碍物检测） --------------------------
    void detect_static_elements(cv::Mat& frame, NavigationMap& map) {
        // HSV颜色空间转换（提升颜色检测稳定性）
        cv::Mat hsv_frame;
        cv::cvtColor(frame, hsv_frame, cv::COLOR_BGR2HSV);

        // 检测补给区（灰色：低饱和度+中等亮度）
        cv::Mat supply_mask;
        const cv::Scalar supply_hsv_low(0, 0, 50);
        const cv::Scalar supply_hsv_high(180, 50, 150);
        cv::inRange(hsv_frame, supply_hsv_low, supply_hsv_high, supply_mask);

        // 轮廓分析提取补给区（取最大轮廓）
        std::vector<std::vector<cv::Point>> supply_contours;
        cv::findContours(supply_mask, supply_contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        if (!supply_contours.empty()) {
            auto max_contour_it = std::max_element(supply_contours.begin(), supply_contours.end(),
                [](const std::vector<cv::Point>& a, const std::vector<cv::Point>& b) {
                    return cv::contourArea(a) < cv::contourArea(b);
                });
            map.supply_area = cv::boundingRect(*max_contour_it);
            RCLCPP_INFO(this->get_logger(), "检测到补给区：位置(%d,%d)，尺寸(%dx%d)",
                        map.supply_area.x, map.supply_area.y, map.supply_area.width, map.supply_area.height);
        }

        // 构建占据栅格（黑色=障碍，其他=自由）
        build_occupancy_grid(hsv_frame, map.occupancy_grid);
    }

    // -------------------------- 原有：构建占据栅格矩阵 --------------------------
    void build_occupancy_grid(cv::Mat& hsv_frame, cv::Mat& grid) {
        grid.create(hsv_frame.size(), CV_8UC1);
        // 遍历像素：亮度<50视为障碍物（可根据实际图像调整阈值）
        for (int row = 0; row < hsv_frame.rows; ++row) {
            for (int col = 0; col < hsv_frame.cols; ++col) {
                const uchar value = hsv_frame.at<cv::Vec3b>(row, col)[2]; // HSV的V通道（亮度）
                grid.at<uchar>(row, col) = (value < 70&&value>50) ? 100 : 0; // 阈值从30→50，适配更多深色障碍物
            }
        }
        // 缩小栅格分辨率（1/4），减少数据量
        cv::resize(grid, grid, cv::Size(), 0.25, 0.25, cv::INTER_NEAREST);
    }

    // -------------------------- 优化：栅格地图发布（整合制图检测） --------------------------
    void publish_occupancy_grid(const NavigationMap& map) {
        // 1. 构建OccupancyGrid消息
        auto curr_grid_msg = nav_msgs::msg::OccupancyGrid();
        curr_grid_msg.header.stamp = this->get_clock()->now();
        curr_grid_msg.header.frame_id = "map";
        curr_grid_msg.info.resolution = 0.1;
        curr_grid_msg.info.width = map.occupancy_grid.cols;
        curr_grid_msg.info.height = map.occupancy_grid.rows;
        curr_grid_msg.info.origin.position.x = 0.0;
        curr_grid_msg.info.origin.position.y = 0.0;
        curr_grid_msg.info.origin.orientation.w = 1.0;

        // 2. 填充栅格数据（转换为int8_t）
        curr_grid_msg.data.resize(map.occupancy_grid.total());
        for (int i = 0; i < map.occupancy_grid.total(); ++i) {
            curr_grid_msg.data[i] = static_cast<int8_t>(map.occupancy_grid.data[i]);
        }

        // 3. 制图已停止：直接发布最后一次合格地图，不更新
        if (is_mapping_stopped_) {
            if (!last_qualified_grid_msg_.data.empty()) {
                // 更新时间戳（确保导航节点认为是最新地图）
                last_qualified_grid_msg_.header.stamp = this->get_clock()->now();
                map_pub_->publish(last_qualified_grid_msg_);
                RCLCPP_INFO(this->get_logger(), "制图已停止，沿用最后一次合格地图（第%d次生成）", qualified_map_count_);
            }
            return;
        }

        // 4. 制图未停止：先判断当前地图是否合格
        if (!is_grid_qualified(curr_grid_msg)) {
            return; // 不合格地图，不发布、不参与后续统计
        }

        // 5. 合格地图：统计次数并判断是否无变化
        qualified_map_count_++;
        RCLCPP_INFO(this->get_logger(), "生成第%d次合格地图", qualified_map_count_);

        // 5.1 首次生成合格地图：直接保存并发布
        if (last_qualified_grid_msg_.data.empty()) {
            last_qualified_grid_msg_ = curr_grid_msg; // 保存为“最后一次合格地图”
            map_pub_->publish(curr_grid_msg);
            RCLCPP_INFO(this->get_logger(), "首次生成合格地图，已发布");
            return;
        }

        // 5.2 非首次生成：计算与前一次合格地图的变化量
        double change_ratio = calculate_grid_change(last_qualified_grid_msg_.data, curr_grid_msg.data);
        RCLCPP_DEBUG(this->get_logger(), "当前地图与前一次变化量：%.2f%%（阈值：%.2f%%）",
                    change_ratio * 100, grid_change_threshold_ * 100);

        if (change_ratio < grid_change_threshold_) {
            // 5.2.1 变化量小于阈值：视为无变化，累计次数
            consecutive_no_change_count_++;
            RCLCPP_INFO(this->get_logger(), "地图无明显变化，连续无变化次数：%d/%d",
                        consecutive_no_change_count_, max_no_change_count_);

            // 若连续无变化达到20次：停止制图
            if (consecutive_no_change_count_ >= max_no_change_count_) {
                is_mapping_stopped_ = true;
                RCLCPP_WARN(this->get_logger(), "连续%d次合格地图无明显变化，停止制图！", max_no_change_count_);
            }

            // 发布当前地图（或沿用旧地图，根据需求选择，此处选择发布新地图）
            map_pub_->publish(curr_grid_msg);
        } else {
            // 5.2.2 变化量大于阈值：视为有变化，重置无变化计数器
            consecutive_no_change_count_ = 0;
            last_qualified_grid_msg_ = curr_grid_msg; // 更新“最后一次合格地图”
            map_pub_->publish(curr_grid_msg);
            RCLCPP_INFO(this->get_logger(), "地图有明显变化，重置无变化计数器");
        }
    }

    // -------------------------- 核心：图像处理流程（整合所有逻辑） --------------------------
    void process_image(const sensor_msgs::msg::Image::ConstSharedPtr img_msg) {
        // Step 1: ROS图像→OpenCV格式
        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(img_msg, "bgr8");
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "图像转换失败: %s", e.what());
            return;
        }

        // Step 2: 显示并保存图像（仅首次处理保存）
        static bool is_image_saved = false;
        if (!is_image_saved) {
            print_cv_picture(cv_ptr);
            is_image_saved = true;
        }

        // Step 3: 检测静态元素（障碍、补给区等）
        NavigationMap current_map;
        detect_static_elements(cv_ptr->image, current_map);

        // Step 4: 发布栅格地图（含制图检测逻辑）
        publish_occupancy_grid(current_map);
    }

    // -------------------------- 成员变量 --------------------------
    // 1. 订阅者与发布者
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;

    // 2. 制图检测参数（新增）
    double obstacle_ratio_threshold_;       // 障碍物占比阈值（合格地图条件）
    int max_no_change_count_;               // 连续无变化次数上限（停止制图条件）
    double grid_change_threshold_;          // 地图变化量阈值（无变化判断条件）
    int qualified_map_count_;               // 已生成合格地图的总次数
    int consecutive_no_change_count_;       // 连续无变化的合格地图次数
    bool is_mapping_stopped_;               // 制图是否已停止的标记
    nav_msgs::msg::OccupancyGrid last_qualified_grid_msg_; // 最后一次合格地图（停止后沿用）
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Mapping node started（含制图检测机制）");
    auto mapping_node = std::make_shared<MapParser>();
    rclcpp::spin(mapping_node);
    rclcpp::shutdown();
    return 0;
}