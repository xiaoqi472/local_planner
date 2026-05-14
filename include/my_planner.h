/**
 * @file my_planner.h
 * @brief MyPlanner 局部规划器插件的接口声明。
 */
#ifndef MY_PLANNER_H_
#define MY_PLANNER_H_

#include <ros/ros.h>
#include <nav_core/base_local_planner.h>
#include <tf2_ros/buffer.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Point.h>
#include <string>
#include <vector>

namespace my_planner
{
/**
 * @brief 一个面向 ROS1 move_base 的局部规划器插件。
 *
 * 该类实现了 `nav_core::BaseLocalPlanner` 接口，主要职责包括：
 * - 接收全局规划器输出的路径
 * - 将路径转换到机器人坐标系和 costmap 坐标系
 * - 基于前视点生成速度指令
 * - 在终点附近进行姿态调整
 * - 沿局部路径采样 costmap，检测前方高代价障碍并请求重规划
 *
 * 当前实现同时支持差速和全向两种底盘模式，具体模式由
 * `odom_model_type` 参数推断。
 */
class MyPlanner : public nav_core::BaseLocalPlanner
{
public:
    /**
     * @brief 构造函数。
     *
     * 构造时会设置默认参数，但不会完成 ROS 相关资源初始化。
     * 真正的插件初始化由 initialize() 完成。
     */
    MyPlanner();

    /**
     * @brief 析构函数。
     */
    ~MyPlanner();

    /**
     * @brief 初始化局部规划器插件。
     * @param name 插件实例名称，对应私有参数命名空间 `~/<name>/`。
     * @param tf TF2 坐标变换缓存，用于路径和位姿的坐标系转换。
     * @param costmap_ros 局部代价地图接口，用于获取坐标系、机器人位姿和障碍代价。
     *
     * 该函数会读取控制参数、判断底盘模式，并创建调试用路径发布器。
     */
    void initialize(std::string name, tf2_ros::Buffer* tf, costmap_2d::Costmap2DROS* costmap_ros);

    /**
     * @brief 接收全局路径并重置局部规划内部状态。
     * @param plan 全局规划器输出的路径。
     * @return 始终返回 true。
     *
     * 该函数会清空上一次跟踪过程中的目标点索引、终点调整状态和到达标记，
     * 并发布一份调试用的全局路径消息。
     */
    bool setPlan(const std::vector<geometry_msgs::PoseStamped>& plan);

    /**
     * @brief 根据当前路径和局部环境计算机器人速度指令。
     * @param cmd_vel 输出速度指令。
     * @return 成功生成可执行速度时返回 true，失败时返回 false。
     *
     * 返回 false 的典型原因包括：
     * - TF 变换失败
     * - 路径为空
     * - 前方路径在局部 costmap 中被高代价障碍阻塞
     *
     * 在 move_base 语义下，返回 false 通常会触发恢复行为或重规划。
     */
    bool computeVelocityCommands(geometry_msgs::Twist& cmd_vel);

    /**
     * @brief 判断本次导航目标是否已完成。
     * @return 到达终点且完成姿态调整时返回 true。
     */
    bool isGoalReached();

private:
    ros::Publisher global_plan_pub_; ///< 调试话题：发布收到的全局路径。
    ros::Publisher robot_plan_pub_; ///< 调试话题：发布转换到机器人坐标系下的路径。
    tf2_ros::Buffer* tf_; ///< 外部传入的 TF2 缓存，不由本类负责释放。
    costmap_2d::Costmap2DROS* costmap_ros_; ///< 外部传入的局部 costmap 接口，不由本类负责释放。
    std::vector<geometry_msgs::PoseStamped> global_plan_; ///< 最近一次 setPlan() 接收到的全局路径。
    std::size_t target_index_; ///< 当前正在跟踪或下一次优先搜索的路径点索引。
    bool pose_adjusting_; ///< 是否处于终点姿态调整阶段。
    bool goal_reached_; ///< 是否已完成本次导航目标。
    double lookahead_distance_; ///< 前视距离阈值，用于选择临时跟踪目标点。
    double goal_position_tolerance_; ///< 进入终点姿态调整前允许的位置误差。
    double goal_yaw_tolerance_; ///< 终点姿态判定允许的偏航误差。
    double linear_gain_; ///< 前向速度比例系数。
    double lateral_gain_; ///< 全向模式下横向速度比例系数。
    double angular_gain_; ///< 普通路径跟踪阶段的角速度比例系数。
    double final_angular_gain_; ///< 终点姿态调整阶段的角速度比例系数。
    double max_linear_speed_; ///< 最大前向线速度。
    double max_lateral_speed_; ///< 全向模式下最大横向线速度。
    double max_angular_speed_; ///< 最大角速度。
    double obstacle_check_distance_; ///< 沿路径向前检查障碍的最大累计距离。
    double obstacle_check_resolution_; ///< 沿线段采样 costmap 的分辨率。
    int obstacle_cost_threshold_; ///< 判定为障碍的最小 costmap 代价值。
    bool fail_on_obstacle_; ///< 检测到障碍时是否直接返回失败以请求重规划。
    bool omni_mode_; ///< 当前是否按全向底盘模式输出速度。
    std::string odom_model_type_; ///< 当前底盘模型类型，通常为 `diff` 或 `omni`。

    /**
     * @brief 将全局路径转换到指定坐标系。
     * @param target_frame 目标坐标系名称。
     * @param transformed_plan 输出的转换后路径。
     * @return 转换成功时返回 true。
     *
     * 若 TF 或 costmap 尚未初始化、或转换过程中出现异常，则返回 false。
     */
    bool transformGlobalPlanToFrame(const std::string& target_frame,
                                    std::vector<geometry_msgs::PoseStamped>& transformed_plan);

    /**
     * @brief 将全局路径转换到机器人底盘坐标系。
     * @param transformed_plan 输出的机器人相对路径。
     * @return 转换成功时返回 true。
     */
    bool transformGlobalPlanToRobotFrame(std::vector<geometry_msgs::PoseStamped>& transformed_plan);

    /**
     * @brief 计算给定路径中最接近机器人当前位置的路径点索引。
     * @param plan 待搜索路径。
     * @param robot_pose 机器人位姿。
     * @param closest_index 输出的最近路径点索引。
     * @return 路径非空时返回 true，否则返回 false。
     */
    bool getClosestPlanIndex(const std::vector<geometry_msgs::PoseStamped>& plan,
                             const geometry_msgs::PoseStamped& robot_pose,
                             std::size_t& closest_index) const;

    /**
     * @brief 在一段线段上按固定步长采样 costmap，判断是否碰到障碍。
     * @param start 线段起点。
     * @param end 线段终点。
     * @param collision_distance 输入输出参数，累计从整条检查路径起点到碰撞点的距离。
     * @param collision_cost 输出碰撞栅格的 cost 值。
     * @return 检测到障碍时返回 true，否则返回 false。
     */
    bool isObstacleOnSegment(const geometry_msgs::Point& start,
                             const geometry_msgs::Point& end,
                             double& collision_distance,
                             unsigned char& collision_cost) const;

    /**
     * @brief 沿局部路径向前检查指定距离内是否存在高代价障碍。
     * @param costmap_plan 已转换到 costmap 全局坐标系下的路径。
     * @param collision_distance 输出检测到障碍时距机器人当前位置的累计距离。
     * @param collision_index 输出检测到障碍时对应的路径点索引。
     * @param collision_cost 输出检测到障碍时对应栅格的 cost 值。
     * @return 检测到障碍时返回 true，否则返回 false。
     */
    bool isPathBlockedByObstacle(const std::vector<geometry_msgs::PoseStamped>& costmap_plan,
                                 double& collision_distance,
                                 std::size_t& collision_index,
                                 unsigned char& collision_cost) const;
};
} // namespace my_planner

#endif // MY_PLANNER_H_
