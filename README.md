# my_planner

`my_planner` 是一个基于 `nav_core::BaseLocalPlanner` 的 ROS1 局部规划器插件，用于给 `move_base` 生成底盘速度指令。

当前实现的特点：

- 通过 `pluginlib` 以 `my_planner/MyPlanner` 的名字注册到 `move_base`
- 接收全局路径后，将路径转换到机器人坐标系和 costmap 坐标系
- 按前视距离 `lookahead_distance` 在路径上选取跟踪目标点
- 差速底盘输出 `linear.x + angular.z`
- 全向底盘输出 `linear.x + linear.y + angular.z`
- 接近目标点后进入姿态调整阶段，只做原地转向
- 可在局部 costmap 中沿路径前向采样，检测高代价栅格并主动返回失败，触发 `move_base` 重规划

## 代码结构

- [include/my_planner.h](/home/wenbo/catkin_ws/src/my_planner/include/my_planner.h)
- [src/my_planner.cpp](/home/wenbo/catkin_ws/src/my_planner/src/my_planner.cpp)
- [my_planner_plugin.xml](/home/wenbo/catkin_ws/src/my_planner/my_planner_plugin.xml)
- [package.xml](/home/wenbo/catkin_ws/src/my_planner/package.xml)

## 依赖

这个包当前依赖以下 ROS 包：

- `roscpp`
- `pluginlib`
- `nav_core`
- `costmap_2d`
- `nav_msgs`
- `geometry_msgs`
- `tf2_ros`
- `tf2_geometry_msgs`

编译前确认这些依赖已经在目标环境中安装。

## 编译

将包放到 catkin 工作空间的 `src` 目录后编译：

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

如果只想单独编译这个包：

```bash
cd ~/catkin_ws
catkin_make --pkg my_planner
source devel/setup.bash
```

编译成功后会生成插件库 `libmy_planner.so`。

## 在 move_base 中使用

### 1. 注册为局部规划器

在 `move_base` 启动文件中指定：

```xml
<param name="base_local_planner" value="my_planner/MyPlanner" />
```

当前工作空间里已有一个实际例子：

- [wpb_demo_nav.launch](/home/wenbo/catkin_ws/src/wpr_simulation/launch/wpb_demo_nav.launch)

其中：

```xml
<node pkg="move_base" type="move_base" name="move_base">
  <param name="base_global_planner" value="global_planner/GlobalPlanner" />
  <param name="base_local_planner" value="my_planner/MyPlanner" />
</node>
```

### 2. 准备常规导航组件

`my_planner` 只负责局部规划和速度输出，仍然需要以下组件配合：

- `move_base`
- 一个全局规划器，例如 `global_planner/GlobalPlanner`
- `global_costmap` 与 `local_costmap`
- 机器人底盘 `cmd_vel` 执行链路
- 正常的 TF 树，至少包含全局坐标、里程计、底盘坐标之间的变换
- 定位模块，例如 `amcl`

### 3. 配置参数

该插件在 `~/<planner_name>/` 私有命名空间下读取参数。若 `move_base` 中的局部规划器实例名为默认值，则通常对应：

```yaml
move_base:
  MyPlanner:
    lookahead_distance: 0.2
```

更常见的写法是直接放在 `move_base` 私有命名空间下，键名与插件实例一致。实际参数名称以 `initialize()` 中读取的内容为准。

可配置参数如下。

### 跟踪与终点控制参数

- `lookahead_distance`
  说明：路径前视距离，超过该距离的第一个路径点会被选为临时目标点
  默认值：`0.2`

- `goal_position_tolerance`
  说明：距离终点小于该值后，进入姿态调整阶段
  默认值：`0.05`

- `goal_yaw_tolerance`
  说明：终点朝向误差小于该值后，判定到达目标
  默认值：`0.1`

- `linear_gain`
  说明：前向速度比例系数
  默认值：`1.5`

- `lateral_gain`
  说明：全向模式下的横向速度比例系数
  默认值：`1.5`

- `angular_gain`
  说明：路径跟踪阶段的角速度比例系数
  默认值：`5.0`

- `final_angular_gain`
  说明：终点姿态调整阶段的角速度比例系数
  默认值：`2.5`

### 速度限制参数

- `max_linear_speed`
  说明：最大前向线速度
  默认值：`0.5`

- `max_lateral_speed`
  说明：全向模式下的最大横向速度
  默认值：`0.5`

- `max_angular_speed`
  说明：最大角速度
  默认值：`1.5`

### 动态壁障检测参数

- `obstacle_check_distance`
  说明：沿当前路径向前检查障碍物的最大距离
  默认值：`0.8`

- `obstacle_check_resolution`
  说明：沿线段采样检查 costmap 的步长
  默认值：`0.05`

- `obstacle_cost_threshold`
  说明：大于等于该代价值时视为障碍
  默认值：`253`

- `fail_on_obstacle`
  说明：若为 `true`，检测到障碍后直接返回规划失败，让 `move_base` 触发重规划
  默认值：`true`

### 底盘模型参数

- `odom_model_type`
  说明：底盘模型类型，支持通过参数判断差速或全向模式
  默认值：`diff`

插件读取顺序如下：

1. 优先读取 `~/<planner_name>/odom_model_type`
2. 若没有，再读取 `/amcl/odom_model_type`
3. 若仍然是 `diff`，再尝试读取 `/odom_model_type`

当最终值为 `omni` 时，插件进入全向模式；否则按差速模式处理。

## 参数示例

```yaml
MyPlanner:
  lookahead_distance: 0.35
  goal_position_tolerance: 0.08
  goal_yaw_tolerance: 0.10
  linear_gain: 1.2
  lateral_gain: 1.0
  angular_gain: 4.0
  final_angular_gain: 2.0
  max_linear_speed: 0.4
  max_lateral_speed: 0.3
  max_angular_speed: 1.2
  obstacle_check_distance: 1.0
  obstacle_check_resolution: 0.05
  obstacle_cost_threshold: 253
  fail_on_obstacle: true
  odom_model_type: diff
```

如果你在 launch 中给 `move_base` 加载 YAML，可按你的命名空间结构调整放置位置。

## 运行逻辑说明

### 差速模式

当 `odom_model_type != omni` 时：

- 使用目标点在机器人坐标系下的 `x` 值生成 `linear.x`
- 使用目标点在机器人坐标系下的 `y` 值生成 `angular.z`
- `linear.x` 被限制为非负值，因此当前实现默认只前进，不主动倒车

这意味着它更适合：

- 室内服务机器人
- 差速底盘
- 路径较平滑、局部避障由 costmap 与重规划机制承担的场景

### 全向模式

当 `odom_model_type == omni` 时：

- 使用目标点的 `x` 误差生成 `linear.x`
- 使用目标点的 `y` 误差生成 `linear.y`
- 当前实现里 `angular.z` 被直接固定为 `1.0`

这里需要注意：

- 这说明当前全向模式更偏向实验性实现
- 如果你的平台需要稳定朝向控制，建议按项目需求修改 `computeVelocityCommands()` 中的全向分支

### 终点处理

当机器人距离路径终点小于 `goal_position_tolerance` 时：

- 插件停止普通路径跟踪
- 进入姿态调整阶段
- 只输出 `angular.z`
- 当终点朝向误差小于 `goal_yaw_tolerance` 后，`isGoalReached()` 返回成功

### 动态壁障触发重规划

当 `fail_on_obstacle=true` 时，插件会：

- 将全局路径转换到 local costmap 所在坐标系
- 从机器人当前位置沿路径向前检查 `obstacle_check_distance`
- 以 `obstacle_check_resolution` 为步长在 costmap 上采样
- 一旦采样点代价大于等于 `obstacle_cost_threshold`，立即返回 `false`

对 `move_base` 来说，局部规划器返回 `false` 通常意味着本次局部规划失败，系统会尝试恢复或触发重规划。

## 调试方法

插件会发布两个路径话题，方便在 RViz 中观察：

- `~/<planner_name>/global_plan`
  说明：收到的全局路径

- `~/<planner_name>/robot_relative_plan`
  说明：转换到机器人底盘坐标系后的路径

建议同时观察：

- `/move_base/NavfnROS/plan` 或你的全局路径话题
- `local_costmap`
- 机器人 TF
- `/cmd_vel`

若机器人不动或规划失败，优先检查：

1. `base_local_planner` 是否确实设为 `my_planner/MyPlanner`
2. 插件库是否编译成功并被 `move_base` 找到
3. TF 是否连通
4. 全局路径坐标系能否正确变换到 `base_link` 和 local costmap 坐标系
5. `obstacle_cost_threshold` 是否过低导致频繁误判
6. `odom_model_type` 是否与底盘实际运动模型一致

## 移植到其他工程

把这个局部规划器移植到其他 ROS1 导航工程，建议按下面步骤做。

### 方案一：直接复制包

这是最直接也最稳的方式。

1. 将整个 [my_planner](/home/wenbo/catkin_ws/src/my_planner) 目录复制到目标工作空间的 `src/`
2. 确保目标环境安装了依赖包
3. 在目标工作空间执行 `catkin_make`
4. 在目标工程的 `move_base` 启动文件中设置：

```xml
<param name="base_local_planner" value="my_planner/MyPlanner" />
```

5. 给插件补充一份参数 YAML，并在 launch 中加载

### 方案二：作为独立仓库引入

你现在已经把 `my_planner` 初始化成独立 Git 仓库，可以在别的工程里用以下方式引入：

- 直接 `git clone` 到目标工作空间 `src/`
- 作为子模块引入
- 由 `vcstool` 或公司内部代码管理工具统一拉取

### 移植时必须确认的点

- 目标工程使用的是 ROS1 `move_base + nav_core` 体系，而不是 ROS2 Nav2
- 目标机器人能提供稳定的 TF
- `local_costmap` 的全局坐标系和底盘坐标系设置正确
- 底盘控制接口接收的速度话题与 `move_base` 输出一致
- 差速或全向模式参数与机器人真实运动学一致

### 常见移植修改点

通常你需要按机器人平台调整这些参数：

- `lookahead_distance`
- `linear_gain`
- `lateral_gain`
- `angular_gain`
- `final_angular_gain`
- `max_linear_speed`
- `max_lateral_speed`
- `max_angular_speed`
- `goal_position_tolerance`
- `goal_yaw_tolerance`
- `obstacle_check_distance`
- `obstacle_cost_threshold`

如果目标机器人不是当前这类平台，优先看这两个位置：

- [src/my_planner.cpp](/home/wenbo/catkin_ws/src/my_planner/src/my_planner.cpp:323)
  `computeVelocityCommands()`：速度控制主逻辑在这里

- [src/my_planner.cpp](/home/wenbo/catkin_ws/src/my_planner/src/my_planner.cpp:253)
  `isPathBlockedByObstacle()`：动态壁障检查逻辑在这里

### 不建议忽略的实现细节

- 当前差速模式不会倒车，只输出非负 `linear.x`
- 当前全向模式把 `angular.z` 固定成 `1.0`，这在部分机器人上可能不合理
- 当前障碍检测完全基于 costmap 栅格代价，不区分障碍来源
- 当前 `CMakeLists.txt` 只安装了 `my_planner_plugin.xml`，如果你后续要做系统级安装，建议再补上库、头文件和 `package.xml` 的安装规则

## 后续建议

如果准备长期维护这个包，建议继续补以下内容：

- 完善 `package.xml` 里的 `description`、`maintainer`、`license`
- 补安装规则，便于发布和跨工作空间复用
- 增加参数示例文件，例如 `config/my_planner.yaml`
- 为全向模式补更合理的朝向控制
- 增加 launch 示例与 RViz 调试说明

## 仓库初始化说明

本目录已经初始化为独立 Git 仓库，可在包目录下执行：

```bash
cd ~/catkin_ws/src/my_planner
git status
```

如果你要继续提交，可以自行执行：

```bash
git add .
git commit -m "Initialize my_planner package"
```
