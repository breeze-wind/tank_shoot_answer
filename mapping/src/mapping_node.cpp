#include "rclcpp/rclcpp.hpp"
#include "cv_bridge/cv_bridge.h"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "opencv2/opencv.hpp"
#include "mapping/msg/robots.hpp"  // 自定义消息头文件（自动生成）
#include "std_msgs/msg/header.hpp"
#include <vector>
 #include"common_types/robot_types.hpp"
 #include"common_types/poi_types.hpp"
#include "common_utils/math_utils.hpp"

//Robots.msg中type:1=己方机器人，2=地方自动机器人，3=敌方守卫
// enum POIType {
//     SUPPLY_ZONE = 0,
//     TELEPORT_OUTSIDE_TO_CODE_OUTSIDE,
//     TELEPORT_OUTSIDE_TO_CODE_CODE,
//     TELEPORT_CODE_TO_OUTSIDE_CODE,
//     TELEPORT_CODE_TO_OUTSIDE_OUTSIDE,
//     CODE_ZONE,
//     UNKNOWN_POI
// };
// struct PointOfInterest {
//     POIType type;
//     cv::Rect roi;
//     cv::Point2f center;
// };
// struct robot {
//     cv::Point2f position;
//     int blood=100;
//     int bullet=0;
//     bool isalive=false;
// };
//
// // 自定义导航地图结构体
// struct NavigationMap {
//     std::vector<PointOfInterest> poi_list;
//     cv::Mat occupancy_grid;
//     robot self_robot;
//     robot enemy_robot_1;
//     robot enemy_robot_2;
//     robot enemy_guard;
// };
// double distance_from_point_to_point_mhd(const cv::Point2f point, const cv::Point2f center) {
//     return fabs(point.x-center.x)+fabs(point.y-center.y);
// }
static bool is_image_saved = true;//存没存过照片（调为true后就不存了）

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
        robots_pub_ = create_publisher<mapping::msg::Robots>(
            "/robots", rclcpp::QoS(10));


        // 2. 初始化制图检测参数（可根据实际场景调整）
        obstacle_ratio_threshold_ = 0.3;    // 障碍物占比阈值：≥0.1%视为合格地图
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
    }//统计障碍物占比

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
    }//计算两次地图的变化量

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
    }//判断当前地图是否合格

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

    // ==================== 密码区检测 ====================
    void detect_code_zones(cv::Mat& hsv_frame, NavigationMap& map) {
        // 1. 预处理：提取灰色区域（与障碍物同色）
        cv::Mat gray_mask;
        cv::inRange(hsv_frame,
                   cv::Scalar(0, 0, 50),    // 低饱和度+中等亮度
                   cv::Scalar(180, 50, 150),
                   gray_mask);
        // 新增：腐蚀 + 膨胀（先腐蚀再膨胀，可去除小噪声并保持形状）
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(50,50)); // 结构元素大小可调整
        cv::erode(gray_mask, gray_mask, kernel);   // 腐蚀：消除小的白色噪声
        cv::dilate(gray_mask, gray_mask, kernel);  // 膨胀：恢复目标区域的大小

        // 2. 形态学操作增强矩形特征（膨胀在这里）
        cv::morphologyEx(gray_mask, gray_mask, cv::MORPH_CLOSE, kernel);

        // 3. 轮廓检测+几何验证
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(gray_mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        for (auto& contour : contours) {
            // 3.1 面积过滤 (200-2000像素范围)
            double area = cv::contourArea(contour);
            if (area < 200 || area > 200000){RCLCPP_INFO(get_logger(), "密码区面积过滤失败，面积：%.2f", area); continue;}

            // 3.2 矩形度验证 (0.85以上认为是矩形)
            cv::Rect bbox = cv::boundingRect(contour);
            double rect_ratio = area / (bbox.width * bbox.height);
            if (rect_ratio < 0.85){RCLCPP_INFO(get_logger(), "密码区矩形度过滤失败，矩形度：%.2f", rect_ratio); continue;}

            // // 3.3 中空验证（内部灰度突变检测）
            // cv::Mat roi = hsv_frame(bbox);
            // cv::Mat inner_region = roi(cv::Rect(roi.cols/4, roi.rows/4, roi.cols/2, roi.rows/2));
            // cv::Scalar inner_mean = cv::mean(inner_region);
            //
            // // 内部区域亮度应明显不同（V通道差异>40）
            // cv::Scalar outer_mean = cv::mean(roi);
            // if (abs(inner_mean[2] - outer_mean[2]) < 40){RCLCPP_INFO(get_logger(), "密码区中空验证失败，内部亮度：%.2f，外部亮度：%.2f", inner_mean[2], outer_mean[2]); continue;}

            // 4. 位置验证（位于图像中心区域）
            cv::Point center = cv::Point(bbox.x + bbox.width/2, bbox.y + bbox.height/2);
            bool is_central = (center.x > hsv_frame.cols*0.16 && center.x < hsv_frame.cols*0.94) &&
                            (center.y > hsv_frame.rows*0.16 && center.y < hsv_frame.rows*0.94);

            if (is_central) {
                map.poi_list.push_back({
                    POIType::CODE_ZONE,
                    bbox,
                    center
                });
                RCLCPP_INFO(get_logger(), "密码区确认 @ (%d,%d) 尺寸: %dx%d ",
                          center.x, center.y, bbox.width, bbox.height);
            }

        }
    }

    // -------------------------- 原有：静态元素检测（含障碍物检测） --------------------------
    void detect_static_elements(cv::Mat& frame, NavigationMap& map) {
        // HSV颜色空间转换（提升颜色检测稳定性）
        cv::Mat hsv_frame;
        cv::cvtColor(frame, hsv_frame, cv::COLOR_BGR2HSV);

        // // 检测补给区（灰色：低饱和度+中等亮度）
        // cv::Mat supply_mask;
        // const cv::Scalar supply_hsv_low(0, 0, 50);
        // const cv::Scalar supply_hsv_high(180, 50, 150);
        // cv::inRange(hsv_frame, supply_hsv_low, supply_hsv_high, supply_mask);
        //
        // // 轮廓分析提取补给区（取最大轮廓）
        // std::vector<std::vector<cv::Point>> supply_contours;
        // cv::findContours(supply_mask, supply_contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        // if (!supply_contours.empty()) {
        //     auto max_contour_it = std::max_element(supply_contours.begin(), supply_contours.end(),
        //         [](const std::vector<cv::Point>& a, const std::vector<cv::Point>& b) {
        //             return cv::contourArea(a) < cv::contourArea(b);
        //         });
        //     map.supply_area = cv::boundingRect(*max_contour_it);
        //     RCLCPP_INFO(this->get_logger(), "检测到补给区：位置(%d,%d)，尺寸(%dx%d)",
        //                 map.supply_area.x, map.supply_area.y, map.supply_area.width, map.supply_area.height);
        //}

        // 检测密码区
        detect_code_zones(hsv_frame, map);

        // 构建占据栅格（黑色=障碍，其他=自由）
        build_occupancy_grid(hsv_frame, map.occupancy_grid);
    }

    void detect_robots(cv::Mat& frame, NavigationMap& map) {
        // 1. 定义目标颜色范围（BGR: 243,170,88 ±30容差）
        cv::Scalar blue_lower_bgr(233, 160, 78);   // 下限（BGR）
        cv::Scalar blue_upper_bgr(255, 180, 98);  // 上限（BGR）
        cv::Scalar pink_lower_bgr(96,96,240);
        cv::Scalar pink_upper_bgr(116, 116,255);

        // 2. 创建颜色掩码
        cv::Mat blue_mask;
        cv::inRange(frame, blue_lower_bgr, blue_upper_bgr, blue_mask);

        // 3. 形态学操作去噪（闭操作+开操作）
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
        cv::morphologyEx(blue_mask, blue_mask, cv::MORPH_CLOSE, kernel);  // 连接断开区域
        cv::morphologyEx(blue_mask, blue_mask, cv::MORPH_OPEN, kernel);   // 去除小噪声

        // 4. 查找轮廓
        double max_area = 0.0;                  // 记录最大面积
        std::vector<cv::Point> max_contour;     // 记录最大轮廓的点集
        cv::Point center(0, 0);// 最大轮廓的中心坐标
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(blue_mask,contours, cv::RETR_TREE, cv::CHAIN_APPROX_NONE);
        // 3. 遍历所有轮廓，找最大的那个
        for (const auto& contour : contours) {
            // 计算当前轮廓的面积
            double current_area = cv::contourArea(contour);

            // 过滤小面积噪声（面积小于10的轮廓忽略，可根据需求调整阈值）
            if (current_area < 10) {
                continue;
            }

            // 如果当前面积大于记录的最大面积，更新最大轮廓信息
            if (current_area > max_area) {
                max_area = current_area;       // 更新最大面积
                max_contour = contour;         // 保存当前最大轮廓
            }
        }

        // 4. 验证是否找到有效最大轮廓（避免无轮廓时崩溃）
        if (!max_contour.empty()) {
            // 计算最大轮廓的中心坐标（用最小外接矩形的中心，或矩的中心）
            // 方式一：用矩计算中心（更精确，适合不规则轮廓）
            cv::Moments moments = cv::moments(max_contour);
            if (moments.m00 != 0) {  // 避免除以0（面积为0的无效轮廓）
                center.x = static_cast<int>(moments.m10 / moments.m00);
                center.y = static_cast<int>(moments.m01 / moments.m00);
            }

            // 方式二：用最小外接矩形的中心（适合规则形状，如矩形、圆形）
            // cv::RotatedRect rect = cv::minAreaRect(max_contour);
            // center = rect.center;

            // 5. 保存坐标到地图（你的原有逻辑）
            map.self_robot.position = center;
            map.self_robot.isalive = true;
            // 6. 打印日志（你的原有逻辑）
            RCLCPP_INFO(rclcpp::get_logger("detect_node"), "己方机器人坐标：(%.2f, %.2f)，面积：%.2f",
                        static_cast<double>(center.x), static_cast<double>(center.y), max_area);

        } else {
            // 未找到有效轮廓（可根据需求添加日志提示）
            RCLCPP_WARN(rclcpp::get_logger("detect_node"), "未检测到己方机器人");
            map.self_robot.isalive = false;
        }
        //-------------------检测敌方机器人------------------
        cv::Mat pink_mask;
        cv::inRange(frame, pink_lower_bgr, pink_upper_bgr, pink_mask);
        // 1. 查找所有轮廓（只检测最外层，提高效率）
        std::vector<std::vector<cv::Point>> contours_enemy;
        cv::findContours(pink_mask, contours_enemy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        std::vector<cv::Point> c[3];
        // 2. 过滤小面积轮廓（去除噪声）并存储面积和轮廓的对应关系
        std::vector<std::pair<double, std::vector<cv::Point>>> area_contour; // 存储(面积, 轮廓)
        for (const auto& contour : contours_enemy) {
            double area = cv::contourArea(contour);
            if (area > 10) { // 过滤面积小于10的噪声（阈值可调整）
                area_contour.emplace_back(area, contour);
            }
        }
        // 3. 按面积降序排序（从大到小）
        std::sort(area_contour.begin(), area_contour.end(),
                  [](const auto& a, const auto& b) {
                      return a.first > b.first; // 降序排列
                  });

        // 4. 分别存储前3个最大轮廓（不足3个则为空）
        c[0].clear(); // 清空原有数据
        c[1].clear();
        c[2].clear();

        if (area_contour.size() >= 1) {
            c[0] = area_contour[0].second; // 最大轮廓
        }
        if (area_contour.size() >= 2) {
            c[1] = area_contour[1].second; // 第二大轮廓
        }
        if (area_contour.size() >= 3) {
            c[2] = area_contour[2].second; // 第三大轮廓
        }

        for (int i = 0; i < 3; ++i) {
            if (!c[i].empty()) { // 确保存在有效敌方轮廓
                cv::Moments enemy_moments = cv::moments(c[i]);

                if (enemy_moments.m00 != 0) {
                    // 避免除以0
                    cv::Point enemy_center(
                        static_cast<int>(enemy_moments.m10 / enemy_moments.m00),
                        static_cast<int>(enemy_moments.m01 / enemy_moments.m00)
                    );

                    if (enemy_center.x >= 1850) {
                        map.enemy_guard.position = enemy_center;
                        map.enemy_guard.isalive = true;

                        // 确保不重复检测同一机器人
                        RCLCPP_INFO(rclcpp::get_logger("detect_node"), "敌方守卫坐标c%d：(%.2f, %.2f)，面积：%.2f",
                                    i+1, static_cast<double>(enemy_center.x),
                                    static_cast<double>(enemy_center.y), area_contour[i].first);

                    } else {
                        // 如果机器人1已被检测或未设置，则设置机器人2
                        if (!map.enemy_robot_1.isalive) {
                            map.enemy_robot_1.position = enemy_center;
                            map.enemy_robot_1.isalive = true;
                        } else if (!map.enemy_robot_2.isalive) {
                            map.enemy_robot_2.position = enemy_center;
                            map.enemy_robot_2.isalive = true;
                        }

                        // 打印敌方坐标日志
                        RCLCPP_INFO(rclcpp::get_logger("detect_node"), "敌方机器人坐标c%d：(%.2f, %.2f)，面积：%.2f",
                                    i+1, static_cast<double>(enemy_center.x),
                                    static_cast<double>(enemy_center.y), area_contour[i].first);
                    }
                }
            }
        }
        // 5. 发布敌方机器人信息
        auto robots_msg = std::make_shared<mapping::msg::Robots>();
        robots_msg->my_robot.x=map.self_robot.position.x;
        robots_msg->my_robot.y=map.self_robot.position.y;
        robots_msg->my_robot.isalive = true;
        robots_msg->my_robot.blood=map.self_robot.blood;
        robots_msg->my_robot.bullets=map.self_robot.bullet;
        robots_msg->my_robot.type=1;
        robots_msg->my_robot.robot_id="my_robot";
        robots_msg->enemy_sentry1.robot_id="enemy_robot_1";
        robots_msg->enemy_sentry1.x=map.enemy_robot_1.position.x;
        robots_msg->enemy_sentry1.y=map.enemy_robot_1.position.y;
        robots_msg->enemy_sentry1.isalive=map.enemy_robot_1.isalive;
        robots_msg->enemy_sentry1.type=2;
        robots_msg->enemy_sentry2.robot_id="enemy_robot_2";
        robots_msg->enemy_sentry2.x=map.enemy_robot_2.position.x;
        robots_msg->enemy_sentry2.y=map.enemy_robot_2.position.y;
        robots_msg->enemy_sentry2.isalive=map.enemy_robot_2.isalive;
        robots_msg->enemy_sentry2.type=2;
        //robots_msg->enemy_guard = map.enemy_guard;
        robots_msg->enemy_guard.robot_id="enemy_guard";
        robots_msg->enemy_guard.x=map.enemy_guard.position.x;
        robots_msg->enemy_guard.y=map.enemy_guard.position.y;
        robots_msg->enemy_guard.isalive=map.enemy_guard.isalive;
        robots_msg->enemy_guard.type=3;
        robots_pub_->publish(*robots_msg);
    }

    // -------------------------- 原有：构建占据栅格矩阵 --------------------------
    void build_occupancy_grid(cv::Mat& hsv_frame, cv::Mat& grid) {
        grid.create(hsv_frame.size(), CV_8UC1);
        // 遍历像素：亮度<50视为障碍物（可根据实际图像调整阈值）
        for (int row = 0; row < hsv_frame.rows; ++row) {
            for (int col = 0; col < hsv_frame.cols; ++col) {
                const uchar value = hsv_frame.at<cv::Vec3b>(row, col)[2]; // HSV的V通道（亮度）
                grid.at<uchar>(row, col) = (value < 61 && value > 55) ? 100 : 0; // 阈值从30→50，适配更多深色障碍物
            }
        }
        // 缩小栅格分辨率（1/4），减少数据量
        cv::resize(grid, grid, cv::Size(), 0.25, 0.25, cv::INTER_NEAREST);
    }
    // -------------------------- 优化：栅格地图发布（整合制图检测） --------------------------
    void publish_occupancy_grid(const NavigationMap& map) {
        // 1. 构建OccupancyGrid消息
        auto current_grid_msg = nav_msgs::msg::OccupancyGrid();
        current_grid_msg.header.stamp = this->get_clock()->now();
        current_grid_msg.header.frame_id = "map";
        current_grid_msg.info.resolution = 0.1;//分辨率
        current_grid_msg.info.width = map.occupancy_grid.cols;
        current_grid_msg.info.height = map.occupancy_grid.rows;
        current_grid_msg.info.origin.position.x = 0.0;
        current_grid_msg.info.origin.position.y = 0.0;
        current_grid_msg.info.origin.orientation.w = 1.0;

        // 2. 填充栅格数据（转换为int8_t）
        current_grid_msg.data.resize(map.occupancy_grid.total());
        for (int i = 0; i < map.occupancy_grid.total(); ++i) {
            current_grid_msg.data[i] = static_cast<int8_t>(map.occupancy_grid.data[i]);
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
        if (!is_grid_qualified(current_grid_msg)) {
            return; // 不合格地图，不发布、不参与后续统计
        }

        // 5. 合格地图：统计次数并判断是否无变化
        qualified_map_count_++;
        RCLCPP_INFO(this->get_logger(), "生成第%d次合格地图", qualified_map_count_);

        // 5.1 首次生成合格地图：直接保存并发布
        if (last_qualified_grid_msg_.data.empty()) {
            last_qualified_grid_msg_ = current_grid_msg; // 保存为"最后一次合格地图"
            map_pub_->publish(current_grid_msg);
            RCLCPP_INFO(this->get_logger(), "首次生成合格地图，已发布");
            return;
        }

        // 5.2 非首次生成：计算与前一次合格地图的变化量
        double change_ratio = calculate_grid_change(last_qualified_grid_msg_.data, current_grid_msg.data);
        RCLCPP_DEBUG(this->get_logger(), "当前地图与前一次变化量：%.2f%%（阈值：%.2f%%）",
                    change_ratio * 100, grid_change_threshold_ * 100);

        if (change_ratio < grid_change_threshold_) {
            // 5.2.1 变化量小于阈值：视为无变化，累计次数
            consecutive_no_change_count_++;
            RCLCPP_INFO(this->get_logger(), "地图无明显变化，连续无变化次数：%d/%d",
                        consecutive_no_change_count_, max_no_change_count_);

            // 若连续无变化达到20次：停止制图
            if (consecutive_no_change_count_ >= max_no_change_count_) {
                is_mapping_stopped_ = true;//***停止制图
                RCLCPP_WARN(this->get_logger(), "连续%d次合格地图无明显变化，停止制图！", max_no_change_count_);
            }

            // 发布当前地图（或沿用旧地图，根据需求选择，此处选择发布新地图）
            map_pub_->publish(current_grid_msg);
        } else {
            // 5.2.2 变化量大于阈值：视为有变化，重置无变化计数器
            consecutive_no_change_count_ = 0;
            last_qualified_grid_msg_ = current_grid_msg; // 更新"最后一次合格地图"
            map_pub_->publish(current_grid_msg);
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
        if (!is_image_saved) {
            print_cv_picture(cv_ptr);
            is_image_saved = true;
        }

        // Step 3: 检测静态元素（障碍、补给区等）
        NavigationMap current_map;
        detect_static_elements(cv_ptr->image, current_map);
        detect_robots(cv_ptr->image, current_map);
        detect_code_zones(cv_ptr->image, current_map);
        // Step 4: 发布栅格地图（含制图检测逻辑）
        publish_occupancy_grid(current_map);
    }

    // -------------------------- 成员变量 --------------------------
    // 1. 订阅者与发布者
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
    rclcpp::Publisher<mapping::msg::Robots>::SharedPtr robots_pub_;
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