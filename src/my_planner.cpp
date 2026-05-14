/**
 * @file my_planner.cpp
 * @brief MyPlanner 局部规划器插件的基础实现。
 */
#include "my_planner.h"
#include <clocale>
#include <exception>
#include <algorithm>
#include <cmath>
#include <limits>
#include <pluginlib/class_list_macros.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

/**
 * @brief 将 MyPlanner 导出为 nav_core::BaseLocalPlanner 插件。
 */
PLUGINLIB_EXPORT_CLASS(my_planner::MyPlanner, nav_core::BaseLocalPlanner)

namespace my_planner
{
    /**
     * @brief 构造函数。
     *
     * 在此设置一组适合室内导航实验的默认参数。实际运行时参数可在
     * initialize() 中由 ROS 参数服务器覆盖。
     */
    MyPlanner::MyPlanner()
        : tf_(nullptr),
          costmap_ros_(nullptr),
          target_index_(0),
          pose_adjusting_(false),
          goal_reached_(false),
          lookahead_distance_(0.2),
          goal_position_tolerance_(0.05),
          goal_yaw_tolerance_(0.1),
          linear_gain_(1.5),
          lateral_gain_(1.5),
          angular_gain_(5.0),
          final_angular_gain_(2.5),
          max_linear_speed_(0.5),
          max_lateral_speed_(0.5),
          max_angular_speed_(1.5),
          obstacle_check_distance_(0.8),
          obstacle_check_resolution_(0.05),
          obstacle_cost_threshold_(253),
          fail_on_obstacle_(true),
          omni_mode_(false),
          odom_model_type_("diff")
    {
        setlocale(LC_ALL, "");
    }

    /**
     * @brief 析构函数。
     */
    MyPlanner::~MyPlanner()
    {
    }

    /**
     * @brief 初始化局部规划器。
     * @param name 插件实例名称。
     * @param tf TF2 坐标变换缓存。
     * @param costmap_ros 局部代价地图接口。
     *
     * 参数读取规则：
     * - 常规控制参数从 `~/<name>/` 私有命名空间读取
     * - `odom_model_type` 优先读取 `~/<name>/odom_model_type`
     * - 若未设置，则回退到 `/amcl/odom_model_type`
     * - 若仍为 `diff`，继续尝试 `/odom_model_type`
     *
     * 当最终模型类型为 `omni` 时，局部规划器进入全向控制分支。
     */
    void MyPlanner::initialize(std::string name, tf2_ros::Buffer* tf, costmap_2d::Costmap2DROS* costmap_ros)
    {
        ros::NodeHandle private_nh("~/" + name);
        tf_ = tf;
        costmap_ros_ = costmap_ros;
        private_nh.param("lookahead_distance", lookahead_distance_, lookahead_distance_);
        private_nh.param("goal_position_tolerance", goal_position_tolerance_, goal_position_tolerance_);
        private_nh.param("goal_yaw_tolerance", goal_yaw_tolerance_, goal_yaw_tolerance_);
        private_nh.param("linear_gain", linear_gain_, linear_gain_);
        private_nh.param("lateral_gain", lateral_gain_, lateral_gain_);
        private_nh.param("angular_gain", angular_gain_, angular_gain_);
        private_nh.param("final_angular_gain", final_angular_gain_, final_angular_gain_);
        private_nh.param("max_linear_speed", max_linear_speed_, max_linear_speed_);
        private_nh.param("max_lateral_speed", max_lateral_speed_, max_lateral_speed_);
        private_nh.param("max_angular_speed", max_angular_speed_, max_angular_speed_);
        private_nh.param("obstacle_check_distance", obstacle_check_distance_, obstacle_check_distance_);
        private_nh.param("obstacle_check_resolution", obstacle_check_resolution_, obstacle_check_resolution_);
        private_nh.param("obstacle_cost_threshold", obstacle_cost_threshold_, obstacle_cost_threshold_);
        private_nh.param("fail_on_obstacle", fail_on_obstacle_, fail_on_obstacle_);

        if (!private_nh.getParam("odom_model_type", odom_model_type_))
        {
            ros::param::param<std::string>("/amcl/odom_model_type", odom_model_type_, odom_model_type_);
        }
        if (odom_model_type_ == "diff")
        {
            ros::param::param<std::string>("/odom_model_type", odom_model_type_, odom_model_type_);
        }
        omni_mode_ = (odom_model_type_ == "omni");

        global_plan_pub_ = private_nh.advertise<nav_msgs::Path>("global_plan", 1, true);
        robot_plan_pub_ = private_nh.advertise<nav_msgs::Path>("robot_relative_plan", 1, true);
        ROS_INFO("MyPlanner 模式: odom_model_type=%s, omni_mode=%s",
                 odom_model_type_.c_str(),
                 omni_mode_ ? "true" : "false");
        ROS_WARN("该我上场表演了！");
    }

    /**
     * @brief 接收全局规划路径。
     * @param plan 全局规划器生成的路径点序列。
     * @return 成功接收路径时返回 true。
     *
     * 每次收到新路径都会重置：
     * - 当前跟踪路径点索引
     * - 终点姿态调整状态
     * - 到达目标标记
     */
    bool MyPlanner::setPlan(const std::vector<geometry_msgs::PoseStamped>& plan)
    {
        target_index_ = 0;
        pose_adjusting_ = false;
        goal_reached_ = false;
        global_plan_ = plan;

        nav_msgs::Path path_msg;
        path_msg.header.stamp = ros::Time::now();
        if (!global_plan_.empty())
        {
            path_msg.header.frame_id = global_plan_.front().header.frame_id;
        }
        path_msg.poses = global_plan_;
        global_plan_pub_.publish(path_msg);
        return true;
    }

    /**
     * @brief 将全局路径转换到指定坐标系。
     * @param target_frame 目标坐标系名称。
     * @param transformed_plan 输出的转换后路径。
     * @return 转换成功时返回 true。
     *
     * 转换时会将每个 PoseStamped 的时间戳置零，直接使用 TF 最新可用变换，
     * 以降低由路径时间戳过旧导致的变换失败概率。
     */
    bool MyPlanner::transformGlobalPlanToFrame(const std::string& target_frame,
                                               std::vector<geometry_msgs::PoseStamped>& transformed_plan)
    {
        transformed_plan.clear();

        if (tf_ == nullptr || costmap_ros_ == nullptr)
        {
            ROS_ERROR_THROTTLE(1.0, "MyPlanner 尚未正确初始化 TF 或 costmap。");
            return false;
        }

        if (global_plan_.empty())
        {
            return true;
        }

        transformed_plan.reserve(global_plan_.size());

        try
        {
            for (const auto& pose : global_plan_)
            {
                geometry_msgs::PoseStamped pose_in_current_time = pose;
                pose_in_current_time.header.stamp = ros::Time(0);
                transformed_plan.push_back(tf_->transform(pose_in_current_time, target_frame, ros::Duration(0.1)));
            }
        }
        catch (const tf2::TransformException& ex)
        {
            ROS_WARN_THROTTLE(1.0, "路径坐标变换到 %s 失败: %s", target_frame.c_str(), ex.what());
            transformed_plan.clear();
            return false;
        }
        catch (const std::exception& ex)
        {
            ROS_WARN_THROTTLE(1.0, "路径坐标变换异常: %s", ex.what());
            transformed_plan.clear();
            return false;
        }

        return true;
    }

    /**
     * @brief 将全局路径转换到机器人底盘坐标系。
     * @param transformed_plan 输出的机器人相对路径。
     * @return 转换成功时返回 true。
     */
    bool MyPlanner::transformGlobalPlanToRobotFrame(std::vector<geometry_msgs::PoseStamped>& transformed_plan)
    {
        return transformGlobalPlanToFrame(costmap_ros_->getBaseFrameID(), transformed_plan);
    }

    /**
     * @brief 计算路径上距离机器人最近的路径点索引。
     * @param plan 待搜索路径。
     * @param robot_pose 当前机器人位姿。
     * @param closest_index 输出的最近点索引。
     * @return 路径非空时返回 true，否则返回 false。
     */
    bool MyPlanner::getClosestPlanIndex(const std::vector<geometry_msgs::PoseStamped>& plan,
                                        const geometry_msgs::PoseStamped& robot_pose,
                                        std::size_t& closest_index) const
    {
        if (plan.empty())
        {
            return false;
        }

        double min_distance = std::numeric_limits<double>::max();
        closest_index = 0;

        for (std::size_t i = 0; i < plan.size(); ++i)
        {
            const double dx = plan[i].pose.position.x - robot_pose.pose.position.x;
            const double dy = plan[i].pose.position.y - robot_pose.pose.position.y;
            const double distance = std::hypot(dx, dy);
            if (distance < min_distance)
            {
                min_distance = distance;
                closest_index = i;
            }
        }

        return true;
    }

    /**
     * @brief 沿单条路径线段采样局部 costmap，检查是否命中高代价障碍。
     * @param start 线段起点。
     * @param end 线段终点。
     * @param collision_distance 输入输出参数，累计从整体检查起点到碰撞位置的距离。
     * @param collision_cost 输出命中栅格的代价值。
     * @return 命中障碍时返回 true，否则返回 false。
     *
     * 若路径点落在 costmap 外部，则直接跳过该采样点，不将其视为碰撞。
     */
    bool MyPlanner::isObstacleOnSegment(const geometry_msgs::Point& start,
                                        const geometry_msgs::Point& end,
                                        double& collision_distance,
                                        unsigned char& collision_cost) const
    {
        if (costmap_ros_ == nullptr)
        {
            return false;
        }

        costmap_2d::Costmap2D* costmap = costmap_ros_->getCostmap();
        if (costmap == nullptr)
        {
            return false;
        }

        const double dx = end.x - start.x;
        const double dy = end.y - start.y;
        const double segment_length = std::hypot(dx, dy);
        const double resolution = std::max(0.01, obstacle_check_resolution_);
        const std::size_t steps = std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(segment_length / resolution)));

        for (std::size_t step = 0; step <= steps; ++step)
        {
            const double ratio = static_cast<double>(step) / static_cast<double>(steps);
            const double wx = start.x + ratio * dx;
            const double wy = start.y + ratio * dy;

            unsigned int mx = 0;
            unsigned int my = 0;
            if (!costmap->worldToMap(wx, wy, mx, my))
            {
                continue;
            }

            const unsigned char cost = costmap->getCost(mx, my);
            if (static_cast<int>(cost) >= obstacle_cost_threshold_)
            {
                collision_distance += std::hypot(wx - start.x, wy - start.y);
                collision_cost = cost;
                return true;
            }
        }

        collision_distance += segment_length;
        return false;
    }

    /**
     * @brief 在局部路径前方一定距离内检查是否存在障碍。
     * @param costmap_plan 已转换到 costmap 全局坐标系下的路径。
     * @param collision_distance 输出碰撞发生时距机器人当前位置的累计距离。
     * @param collision_index 输出碰撞对应的路径点索引。
     * @param collision_cost 输出碰撞栅格代价。
     * @return 存在障碍时返回 true，否则返回 false。
     *
     * 该函数会先定位机器人当前最接近的路径点，再从该位置沿路径向前检查，
     * 最远只检查 `obstacle_check_distance_` 指定的累计距离。
     */
    bool MyPlanner::isPathBlockedByObstacle(const std::vector<geometry_msgs::PoseStamped>& costmap_plan,
                                            double& collision_distance,
                                            std::size_t& collision_index,
                                            unsigned char& collision_cost) const
    {
        collision_distance = 0.0;
        collision_index = 0;
        collision_cost = 0;

        if (costmap_ros_ == nullptr || costmap_plan.empty())
        {
            return false;
        }

        geometry_msgs::PoseStamped robot_pose;
        if (!costmap_ros_->getRobotPose(robot_pose))
        {
            ROS_WARN_THROTTLE(1.0, "无法获取机器人在 costmap 坐标系下的位姿，跳过动态壁障检测。");
            return false;
        }

        std::size_t start_index = 0;
        if (!getClosestPlanIndex(costmap_plan, robot_pose, start_index))
        {
            return false;
        }

        geometry_msgs::Point previous_point = robot_pose.pose.position;
        double checked_distance = 0.0;

        for (std::size_t i = start_index; i < costmap_plan.size(); ++i)
        {
            const geometry_msgs::Point& current_point = costmap_plan[i].pose.position;
            const double segment_length = std::hypot(current_point.x - previous_point.x,
                                                     current_point.y - previous_point.y);

            if (checked_distance >= obstacle_check_distance_)
            {
                break;
            }

            geometry_msgs::Point segment_end = current_point;
            if (checked_distance + segment_length > obstacle_check_distance_ && segment_length > 1e-6)
            {
                const double remain = obstacle_check_distance_ - checked_distance;
                const double ratio = remain / segment_length;
                segment_end.x = previous_point.x + ratio * (current_point.x - previous_point.x);
                segment_end.y = previous_point.y + ratio * (current_point.y - previous_point.y);
                segment_end.z = previous_point.z + ratio * (current_point.z - previous_point.z);
            }

            double distance_before_segment = collision_distance;
            if (isObstacleOnSegment(previous_point, segment_end, collision_distance, collision_cost))
            {
                collision_index = i;
                return true;
            }

            checked_distance += collision_distance - distance_before_segment;
            previous_point = current_point;
        }

        return false;
    }

    /**
     * @brief 计算机器人速度指令。
     * @param cmd_vel 输出的线速度与角速度指令。
     * @return 成功生成速度指令时返回 true。
     *
     * 主要流程如下：
     * 1. 将全局路径转换到机器人坐标系，用于生成控制量
     * 2. 将全局路径转换到 costmap 坐标系，用于障碍检测
     * 3. 如启用动态壁障检查，则沿路径前向采样，必要时返回 false 触发重规划
     * 4. 若已接近终点，则进入姿态调整阶段，仅输出角速度
     * 5. 否则按前视距离选取临时目标点并输出跟踪速度
     *
     * 注意：
     * - 差速模式下 `linear.x` 被限制为非负值，当前实现不会主动倒车
     * - 全向模式下当前实现将 `angular.z` 固定为 1.0，更适合实验环境而非最终产品
     */
    bool MyPlanner::computeVelocityCommands(geometry_msgs::Twist& cmd_vel)
    {
        cmd_vel.linear.x = 0.0;
        cmd_vel.linear.y = 0.0;
        cmd_vel.angular.z = 0.0;
        goal_reached_ = false;

        std::vector<geometry_msgs::PoseStamped> robot_relative_plan;
        if (!transformGlobalPlanToRobotFrame(robot_relative_plan))
        {
            return false;
        }

        std::vector<geometry_msgs::PoseStamped> costmap_plan;
        if (!transformGlobalPlanToFrame(costmap_ros_->getGlobalFrameID(), costmap_plan))
        {
            return false;
        }

        if (robot_relative_plan.empty())
        {
            return false;
        }

        if (fail_on_obstacle_)
        {
            double collision_distance = 0.0;
            std::size_t collision_index = 0;
            unsigned char collision_cost = 0;
            if (isPathBlockedByObstacle(costmap_plan, collision_distance, collision_index, collision_cost))
            {
                ROS_WARN_THROTTLE(0.5,
                                  "检测到前方动态壁障，局部规划失败并请求重规划: path_index=%zu distance=%.2f cost=%u threshold=%d",
                                  collision_index,
                                  collision_distance,
                                  static_cast<unsigned int>(collision_cost),
                                  obstacle_cost_threshold_);
                return false;
            }
        }

        nav_msgs::Path path_msg;
        path_msg.header.stamp = ros::Time::now();
        path_msg.header.frame_id = costmap_ros_ != nullptr ? costmap_ros_->getBaseFrameID() : "";
        path_msg.poses = robot_relative_plan;
        robot_plan_pub_.publish(path_msg);

        const geometry_msgs::PoseStamped& goal_pose = robot_relative_plan.back();
        const double goal_x = goal_pose.pose.position.x;
        const double goal_y = goal_pose.pose.position.y;
        const double goal_distance = std::sqrt(goal_x * goal_x + goal_y * goal_y);

        tf2::Quaternion goal_quat;
        tf2::fromMsg(goal_pose.pose.orientation, goal_quat);
        double roll = 0.0;
        double pitch = 0.0;
        double goal_yaw_error = 0.0;
        tf2::Matrix3x3(goal_quat).getRPY(roll, pitch, goal_yaw_error);

        if (!pose_adjusting_)
        {
            if (goal_distance < goal_position_tolerance_)
            {
                pose_adjusting_ = true;
                ROS_INFO_THROTTLE(1.0, "进入终点姿态调整阶段，位置误差=%.3f", goal_distance);
            }
        }

        if (pose_adjusting_)
        {
            if (std::fabs(goal_yaw_error) < goal_yaw_tolerance_)
            {
                pose_adjusting_ = false;
                goal_reached_ = true;
                return true;
            }

            // 终点姿态调整阶段只输出角速度，使机器人原地对准目标朝向。
            cmd_vel.angular.z = std::max(-max_angular_speed_,
                                         std::min(max_angular_speed_, final_angular_gain_ * goal_yaw_error));
            return true;
        }

        target_index_ = std::min(target_index_, robot_relative_plan.size() - 1);

        geometry_msgs::PoseStamped target_pose = robot_relative_plan.back();
        for (std::size_t i = target_index_; i < robot_relative_plan.size(); ++i)
        {
            const double dx = robot_relative_plan[i].pose.position.x;
            const double dy = robot_relative_plan[i].pose.position.y;
            const double distance = std::sqrt(dx * dx + dy * dy);

            if (distance > lookahead_distance_)
            {
                target_pose = robot_relative_plan[i];
                target_index_ = i;
                ROS_INFO_THROTTLE(1.0, "选择第 %zu 个路径点作为临时目标，距离=%.2f", target_index_, distance);
                break;
            }
        }

        const double target_x = target_pose.pose.position.x;
        const double target_y = target_pose.pose.position.y;
        if (omni_mode_)
        {
            // 全向底盘允许同时输出 x/y 方向线速度，当前实现未基于姿态误差调节角速度。
            cmd_vel.linear.x = std::max(-max_linear_speed_,
                                        std::min(max_linear_speed_, linear_gain_ * target_x));
            cmd_vel.linear.y = std::max(-max_lateral_speed_,
                                        std::min(max_lateral_speed_, lateral_gain_ * target_y));
            cmd_vel.angular.z = 1.0;
            return true;
        }

        // 差速底盘仅输出前向速度和角速度，不主动倒车。
        cmd_vel.linear.x = std::min(max_linear_speed_, std::max(0.0, linear_gain_ * target_x));
        cmd_vel.angular.z = std::max(-max_angular_speed_,
                                     std::min(max_angular_speed_, angular_gain_ * target_y));
        return true;
    }

    /**
     * @brief 判断机器人是否到达目标点。
     * @return 到达目标点时返回 true，否则返回 false。
     */
    bool MyPlanner::isGoalReached()
    {
        return goal_reached_;
    }
} // namespace my_planner
