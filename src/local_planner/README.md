# Local Planner Tuning Guide

## 1. Overview

本包由两个节点组成：

- `localPlanner`：从预生成的 motion primitives 中选择一条当前可通行、且方向代价较低的局部路径。
- `pathFollower`：对选中的局部路径进行跟踪，并输出 `/cmd_vel`。

默认启动文件是 [launch/local_planner.launch](launch/local_planner.launch)。

这套算法的调参最好分两步做：

1. 先把 `pathFollower` 调稳，确保“给一条路就能跟住”。
2. 再调 `localPlanner`，确保“能在障碍物前选出合适的路”。

建议初调时先降低速度：

- `maxSpeed = 0.4 ~ 0.6`
- 暂时将 `pathScaleBySpeed = false`
- 暂时将 `pathRangeBySpeed = false`

这样能把“速度变化”对规划和跟踪的耦合影响降到最低。

## 2. Parameter Tables

### 2.1 Shared Launch Arguments

这些参数通过 launch `arg` 同时传给 `localPlanner` 和 `pathFollower`，定义在 [launch/local_planner.launch](launch/local_planner.launch)。

| 参数 | 默认值 | 作用 | 调参建议 |
| --- | --- | --- | --- |
| `sensorOffsetX` | `0` | 传感器相对车体中心的 X 偏移，影响 odom 与路径/障碍的对齐。 | 实车上必须与 TF/安装位置一致；前后偏差会直接影响避障安全距离。 |
| `sensorOffsetY` | `0` | 传感器相对车体中心的 Y 偏移。 | 左右偏差会导致机器人“看起来总往一侧贴障”。 |
| `twoWayDrive` | `true` | 是否允许前后双向行驶。 | 差速底盘且允许倒车时可开；若只允许前进，设为 `false`。 |
| `maxSpeed` | `1.0` | 最大线速度上限，同时影响规划尺度和跟踪器速度归一化。 | 初调先降到 `0.4 ~ 0.6`；稳定后再逐步提高。 |
| `autonomyMode` | `true` | 是否默认进入自主模式。 | 与调参关系不大，按测试方式选择。 |
| `autonomySpeed` | `1.0` | 自主模式默认速度。 | 若上层发布 `/speed`，这个值只在切换初期起作用。 |
| `joyToSpeedDelay` | `2.0` | 从手柄切换到速度话题控制前的等待时间。 | 切换时若速度接管太慢可减小。 |

### 2.2 `localPlanner` Parameters

#### 2.2.1 Geometry and Perception

| 参数 | 默认值 | 作用 | 调参建议 |
| --- | --- | --- | --- |
| `pathFolder` | `$(find local_planner)/paths` | 路径库目录。 | 一般不改；如果重生成路径库，文件放在该目录下。 |
| `vehicleLength` | `0.6` | 车体长度，主要用于旋转碰撞检查。 | 若启用 `checkRotObstacle`，请按真实尺寸设置。 |
| `vehicleWidth` | `0.6` | 车体宽度，主要用于旋转碰撞检查。 | 同上。注意它不等价于离线路径库里的安全包络。 |
| `laserVoxelSize` | `0.05` | 激光点云降采样分辨率。 | 越小越保守、计算量越大；越大越快但可能漏小障碍。推荐 `0.05 ~ 0.10`。 |
| `terrainVoxelSize` | `0.2` | 地形图降采样和边界离散化分辨率。 | 开启 terrain analysis 时调；地形起伏复杂时可适当减小。 |
| `useTerrainAnalysis` | `false` | 是否使用 `/terrain_map` 而不是 `/registered_scan`。 | 平地、注册点云较准时先关；坡地、台阶、负障碍场景建议开。 |
| `checkObstacle` | `true` | 是否检查障碍。 | 调试时可临时关；正式运行必须开。 |
| `checkRotObstacle` | `false` | 是否检查原地/低速旋转时的车体碰撞包络。 | 狭窄空间中建议开；否则转向时可能蹭侧边障碍。 |
| `adjacentRange` | `3.5` | 规划器考虑的局部范围半径。 | 越大看得越远但更保守；低速小车常用 `2.0 ~ 4.0`。 |
| `minRelZ` | `-0.5` | 点云相对传感器的最低裁剪高度。 | 地面被误认为障碍时减小绝对值或上调；实车一定要按传感器高度重设。 |
| `maxRelZ` | `0.25` | 点云相对传感器的最高裁剪高度。 | 天花板、悬挂物误检严重时下调；真正需要检测高障碍时上调。 |

#### 2.2.2 Obstacle and Terrain Thresholds

| 参数 | 默认值 | 作用 | 调参建议 |
| --- | --- | --- | --- |
| `obstacleHeightThre` | `0.15` | 高于该高度/代价值的点被视为障碍。 | 平地小障碍漏检时减小；地面噪声太多时增大。 |
| `groundHeightThre` | `0.1` | 低于障碍阈值但高于该值的点，作为地形代价候选。 | 只在 terrain cost 模式下明显起作用。 |
| `costHeightThre` | `0.1` | 地形代价归一化阈值。 | 越小，非平坦区域惩罚越重。 |
| `costScore` | `0.02` | 地形代价的最小保底分数。 | 越小越不愿意走代价区；太小可能导致无路可选。 |
| `useCost` | `false` | 是否把低矮起伏当作“软代价”而不是纯二值障碍。 | 平地调参先关；坡地、碎石、低矮起伏地形可开。 |
| `pointPerPathThre` | `2` | 每条候选路径允许被障碍“命中”的点数阈值。 | 这个值越大，规划越激进；太小会保守，太大可能贴障。 |

#### 2.2.3 Path Selection

| 参数 | 默认值 | 作用 | 调参建议 |
| --- | --- | --- | --- |
| `dirWeight` | `0.02` | 方向偏差惩罚权重。 | 越大越执着朝目标方向走，越小越愿意绕行。 |
| `dirThre` | `90.0` | 允许搜索的方向扇区范围，单位度。 | 越大越能绕，越小越容易“顶着目标硬冲”。 |
| `dirToVehicle` | `false` | 是否按车体朝向而不是目标方向限制搜索扇区。 | 一般保持 `false`；特殊人机操控模式可尝试。 |
| `pathScale` | `1.0` | 候选路径整体缩放因子。 | 越小越灵活、适合窄空间；越大越平滑、适合高速。 |
| `minPathScale` | `0.75` | 搜索失败时最小可缩到的路径尺度。 | 窄通道、密障碍可减小到 `0.5 ~ 0.75`。 |
| `pathScaleStep` | `0.25` | 搜索失败时路径尺度递减步长。 | 步长小一些更细致，但会增加搜索尝试次数。 |
| `pathScaleBySpeed` | `true` | 是否随速度自动缩放路径。 | 初调建议先关；高速稳定后再开。 |
| `minPathRange` | `1.0` | 规划至少保留的前视距离。 | 狭窄环境可减小；太小会短视，太大则易保守。 |
| `pathRangeStep` | `0.5` | 搜索失败时前视距离递减步长。 | 太大时行为变化跳跃，太小时收敛慢。 |
| `pathRangeBySpeed` | `true` | 是否随速度自动调整前视距离。 | 初调建议先关；定速稳定后再开。 |
| `pathCropByGoal` | `true` | 是否按局部目标距离截断候选路径。 | 一般保持开启，避免路径远超目标点。 |
| `joyToCheckObstacleDelay` | `5.0` | 从手柄切换到 `/check_obstacle` 接管前的等待时间。 | 自动化测试中可适当减小。 |
| `goalClearRange` | `0.5` | 目标附近额外清障范围。 | 靠近目标容易停不进去时适当增大。 |
| `goalX` | `0` | 初始目标 X。 | 通常由 `/way_point` 话题覆盖。 |
| `goalY` | `0` | 初始目标 Y。 | 通常由 `/way_point` 话题覆盖。 |

### 2.3 `pathFollower` Parameters

#### 2.3.1 Path Tracking

| 参数 | 默认值 | 作用 | 调参建议 |
| --- | --- | --- | --- |
| `pubSkipNum` | `1` | 降低命令发布频率。 | 一般不需要改；链路拥堵时才考虑调大。 |
| `lookAheadDis` | `0.5` | 跟踪前视距离。 | 大则更稳但切弯，小时更灵活但易抖。 |
| `yawRateGain` | `7.5` | 正常行驶时的航向误差增益。 | 抖动大就减小，跟不上弯道就增大。 |
| `stopYawRateGain` | `7.5` | 低速/近停状态的航向误差增益。 | 起步转向反应慢时可增大；近停抖动大时减小。 |
| `maxYawRate` | `45.0` | 最大角速度，单位度每秒。 | 转不动就增大；高速不稳就减小。 |
| `switchTimeThre` | `1.0` | 前后行驶方向切换的最小时间间隔。 | 双向行驶时频繁前后切换就增大。 |
| `dirDiffThre` | `0.1` | 只有航向误差足够小时才允许明显加速。 | 车总是先转很久才走，可适度增大。 |
| `stopDisThre` | `0.2` | 认为到达局部目标或停止点的距离阈值。 | 停不准就减小；频繁抖动进不了点就增大。 |
| `slowDwnDisThre` | `1.0` | 距离路径终点多远开始减速。 | 冲终点太猛就增大，接近终点太拖沓就减小。 |
| `noRotAtStop` | `false` | 手柄速度为零时是否禁止原地转向。 | 人工调试时按操作习惯设置。 |
| `noRotAtGoal` | `true` | 接近局部目标时是否停止旋转。 | 如果终点附近总在抖头，保持 `true`；若必须对正姿态可关。 |

#### 2.3.2 Speed and Safety

| 参数 | 默认值 | 作用 | 调参建议 |
| --- | --- | --- | --- |
| `maxAccel` | `1.0` | 线速度爬升/下降速率。 | 起步冲、刹车猛就减小；响应慢就增大。 |
| `useInclRateToSlow` | `false` | 是否根据横滚/俯仰角速度触发减速。 | 越野或坡地场景可以开。 |
| `inclRateThre` | `120.0` | 触发减速的姿态角速度阈值。 | 地形激烈变化仍不减速就减小。 |
| `slowRate1` | `0.25` | 第一阶段减速比例。 | 值越小，减速越强。 |
| `slowRate2` | `0.5` | 第二阶段减速比例。 | 通常大于 `slowRate1`，作为恢复阶段。 |
| `slowTime1` | `2.0` | 第一阶段减速持续时间。 | 颠簸持续时间长就增大。 |
| `slowTime2` | `2.0` | 第二阶段减速持续时间。 | 恢复过快导致再次冲击时增大。 |
| `useInclToStop` | `false` | 是否根据横滚/俯仰角直接停车。 | 安全优先场景可开。 |
| `inclThre` | `45.0` | 触发停车的姿态角阈值。 | 实车上建议按安全边界明显降低。 |
| `stopTime` | `5.0` | 倾斜触发后的停车保持时间。 | 停车恢复太快可增大。 |

## 3. Important Notes

### 3.1 `pointPerPathThre` 的含义容易理解反

代码里只有当一条路径被障碍命中的点数小于 `pointPerPathThre` 时，才认为这条路可走。

也就是说：

- `pointPerPathThre` 变大：规划更激进，更容易贴障
- `pointPerPathThre` 变小：规划更保守

如果机器人总是擦着障碍边过去，优先尝试减小这个值。

### 3.2 车体尺寸不是只改 `vehicleLength` / `vehicleWidth`

运行时参数 `vehicleLength`、`vehicleWidth` 主要影响旋转碰撞检查。真正用于路径碰撞对应关系的“安全包络”，是在 [paths/path_generator.m](paths/path_generator.m) 中通过 `searchRadius` 离线生成的。

因此，如果你做了以下改动：

- 机器人明显更宽/更长
- 需要改变最小转弯尺度
- 想整体改变候选路径的形状和密度

就不能只改 launch 参数，而应该重新生成 `paths/` 目录下的路径库文件。

### 3.3 与速度相关的参数会互相耦合

`maxSpeed` 不只是速度上限，它还会影响：

- 速度话题 `/speed` 的归一化
- `pathScaleBySpeed`
- `pathRangeBySpeed`
- 跟踪器的加减速动态

因此不建议一边提速、一边调避障参数。正确顺序是：

1. 先用低速把路径跟踪调稳
2. 再把规划器调到能稳定绕障
3. 最后再逐步提高 `maxSpeed`

## 4. Recommended Tuning Workflow

### 4.1 Step 1: Fix Geometry and Point Cloud Cropping

先确保几何关系对：

- `sensorOffsetX`
- `sensorOffsetY`
- `minRelZ`
- `maxRelZ`

典型现象：

- 地面被大量当成障碍：优先检查 `minRelZ` / `maxRelZ`
- 机器人总感觉离障碍“偏一边”：检查 `sensorOffsetY`
- 前向距离判断不准：检查 `sensorOffsetX`

### 4.2 Step 2: Tune `pathFollower` in an Open Area

建议先在无障碍区域调以下参数：

- `lookAheadDis`
- `yawRateGain`
- `maxYawRate`
- `maxAccel`
- `dirDiffThre`
- `slowDwnDisThre`

经验规律：

- 路径跟踪左右摆动：增大 `lookAheadDis`，减小 `yawRateGain`
- 转弯跟不上、明显切弯：减小 `lookAheadDis`，增大 `yawRateGain`
- 加速太猛、急停明显：减小 `maxAccel`
- 总是先转很久再走：增大 `dirDiffThre`

### 4.3 Step 3: Tune `localPlanner` in Obstacle Scenes

建议再调以下参数：

- `adjacentRange`
- `dirThre`
- `dirWeight`
- `pathScale`
- `minPathScale`
- `minPathRange`
- `pointPerPathThre`
- `checkRotObstacle`

经验规律：

- 面对障碍总想直冲：增大 `dirThre`，减小 `dirWeight`
- 太保守，经常说“无路可走”：先检查 Z 裁剪和障碍阈值是否过严；确认不是误检后，再考虑适当增大 `dirThre`、减小 `dirWeight`，或谨慎增大 `pointPerPathThre`
- 窄通道通过性差：减小 `minPathScale`
- 狭窄环境转向擦碰：打开 `checkRotObstacle`

### 4.4 Step 4: Re-enable Speed Coupling

当低速行为稳定后，再重新打开：

- `pathScaleBySpeed`
- `pathRangeBySpeed`

然后逐步提高：

- `maxSpeed`
- `autonomySpeed`

每次只改一个速度参数并回放同一测试路线，便于比较效果。

## 5. Symptom-Based Tuning Cheatsheet

| 现象 | 优先检查 | 常见调整方向 |
| --- | --- | --- |
| 地面被识别成障碍 | `minRelZ`, `maxRelZ`, `obstacleHeightThre` | 重新裁剪 Z，高度阈值适当调大 |
| 靠近障碍时总无路可走 | `minRelZ`, `maxRelZ`, `dirThre`, `minPathScale`, `pointPerPathThre` | 先排除误检，再放宽方向扇区、减小路径尺度，必要时谨慎增大 `pointPerPathThre` |
| 机器人贴障太近 | `pointPerPathThre`, `checkRotObstacle` | 减小 `pointPerPathThre`，必要时开启旋转碰撞检查 |
| 绕障意愿太弱 | `dirWeight`, `dirThre` | 减小 `dirWeight`，增大 `dirThre` |
| 路径跟踪左右抖动 | `lookAheadDis`, `yawRateGain`, `maxYawRate` | 增大前视距离，减小增益或角速度上限 |
| 转弯转不过去 | `lookAheadDis`, `yawRateGain`, `maxYawRate` | 减小前视距离，增大增益或角速度上限 |
| 起步太冲 / 刹车太硬 | `maxAccel` | 减小 |
| 快到终点还冲得太猛 | `slowDwnDisThre`, `stopDisThre` | 增大提前减速距离，必要时调整停止阈值 |
| 双向模式下频繁前后切换 | `switchTimeThre`, `twoWayDrive` | 增大切换延时，或直接禁用倒车 |

## 6. Offline Path Library Parameters

以下参数不在 launch 中，而是在 [paths/path_generator.m](paths/path_generator.m) 中离线生成路径库时使用：

| 参数 | 默认值 | 作用 | 何时需要改 |
| --- | --- | --- | --- |
| `dis` | `1.0` | 候选路径的基础前向长度单元。 | 想整体改变局部路径长度尺度。 |
| `angle` | `27` | 初始候选路径的最大偏转角。 | 想增加或减少可绕行角度范围。 |
| `deltaAngle` | `angle / 3` | 路径角度采样步长。 | 想增加路径密度。 |
| `scale` | `0.65` | 后续路径段的收缩比例。 | 想改变候选路径弯曲分布。 |
| `voxelSize` | `0.02` | 离线碰撞体素大小。 | 想改变碰撞映射分辨率。 |
| `searchRadius` | `0.45` | 路径碰撞安全包络半径。 | 机器人尺寸变化时最关键。 |
| `offsetX` / `offsetY` | `3.2` / `4.5` | 离线碰撞查表网格范围。 | 想改变查表覆盖区域。 |

如果你调整了这些离线参数，需要重新生成：

- `startPaths.ply`
- `paths.ply`
- `pathList.ply`
- `correspondences.txt`

## 7. Practical Starting Points

### 7.1 Indoor, Flat Ground, Differential Drive

适合先尝试的范围：

- `maxSpeed = 0.5`
- `lookAheadDis = 0.5 ~ 0.7`
- `yawRateGain = 5.0 ~ 7.5`
- `maxYawRate = 35 ~ 50`
- `adjacentRange = 2.5 ~ 3.5`
- `dirThre = 100 ~ 140`
- `dirWeight = 0.01 ~ 0.03`
- `minPathScale = 0.5 ~ 0.75`
- `pointPerPathThre = 1 ~ 2`

### 7.2 Narrow Corridor

优先尝试：

- 减小 `minPathScale`
- 减小 `lookAheadDis`
- 打开 `checkRotObstacle`
- 确认不是误检后，谨慎增大 `pointPerPathThre`
- 适当增大 `dirThre`

### 7.3 Rough Terrain / Slope

优先尝试：

- 打开 `useTerrainAnalysis`
- 重新调 `obstacleHeightThre`
- 视情况打开 `useCost`
- 打开 `useInclRateToSlow` 或 `useInclToStop`
- 降低 `maxSpeed`

## 8. Final Advice

最常见的错误不是“参数没调好”，而是以下几类基础问题没有先排干净：

- 传感器外参不准
- 点云注册不准
- Z 裁剪范围不对
- 机器人尺寸改了，但路径库没重生成

建议每次只改 `1 ~ 2` 个参数，并固定测试路线反复对比。这样才能分清到底是哪一个参数在起作用。

## 9. Deploying on a Real Robot with FAST-LIO

仓库里增加了一个真机启动文件：

- `launch/real_robot_fastlio.launch`

它会：

- 直接将 `localPlanner` 和 `pathFollower` 的输入话题重映射到 FAST-LIO 的输出话题，不需要额外 interface
- 启动 `localPlanner` 与 `pathFollower`
- 按参数决定是否启动 joystick、terrain analysis、waypoint example 和 RVIZ
- 额外发布两条默认静态 TF，用于把 FAST-LIO 常见 frame 名接到本工程的 `map / sensor / vehicle` 命名习惯上

典型启动方式：

```bash
roslaunch local_planner real_robot_fastlio.launch \
  stateEstimationTopic:=/Odometry \
  registeredScanTopic:=/cloud_registered \
  cmdVelTopic:=/cmd_vel \
  useJoystick:=false \
  maxSpeed:=0.5 \
  minRelZ:=-0.6 \
  maxRelZ:=0.3
```

接入时请先确认：

- `stateEstimationTopic` 是 `nav_msgs/Odometry`
- `registeredScanTopic` 是已经注册到全局系中的 `sensor_msgs/PointCloud2`，不是机体系点云
- `cmdVelTopic` 只改变输出话题名，不改变消息类型；`pathFollower` 发布的是 `geometry_msgs/TwistStamped`
- 如果你给规划器的是车体中心位姿而不是雷达位姿，通常应将 `sensorOffsetX`、`sensorOffsetY` 设为 `0`
- 如果 FAST-LIO 的坐标系或点云定义和本工程不一致，再考虑额外加一个适配层；标准 FAST-LIO 场景下一般不需要

非常重要的限制：

- `localPlanner` 不会读取 TF 来自动变换 `/state_estimation`、`/registered_scan`、`/way_point`、`/navigation_boundary` 或 `/added_obstacles`
- 上述消息必须在数值上已经处于同一全局坐标系；仅仅 `frame_id` 名字能通过 TF 连起来，并不能替代数据本身的坐标对齐
- 因此，如果 FAST-LIO 发布的是 `camera_init` 系，而 waypoint / boundary / added_obstacles 仍然按另一个全局系给数值，规划结果会直接出错

关于 `real_robot_fastlio.launch` 中的静态 TF：

- `map -> camera_init` 和 `body -> sensor` 主要用于 RVIZ 显示或兼容依赖 TF 的外围节点
- 它们不会被 `localPlanner` 用来修正输入数据
- 只有在这些 frame 在数值上本来就应该重合时，才能保持默认的单位变换
- 如果你的 FAST-LIO `body` 与雷达 `sensor` 不重合，或 `camera_init` 与本工程 `map` 不应视为同一全局系，请修改或删除这两条静态 TF
- 如果本项目或 FAST-LIO 使用的坐标系名称发生了变化，也必须同步修改发布静态 TF 的 launch 文件中的 frame 名；不能只改上游节点的 `frame_id` 而忘记更新这里。具体需要检查的 launch 文件主要有：
  - `launch/real_robot_fastlio.launch`
    这里要改 FAST-LIO 相关话题名，以及 `map -> camera_init`、`body -> sensor` 两条静态 TF 的 frame 名
  - `launch/local_planner.launch`
    这里要改本工程内部默认使用的 frame 名相关配置，例如 `sensor -> vehicle` 的静态 TF；如果你的本体命名不是 `sensor / vehicle`，这里也要同步调整
  - 如果你还在用其他上游 launch 启动 FAST-LIO 本体、雷达驱动或 RVIZ goal 桥接节点，也要同步检查这些 launch 中发布的 `frame_id`、静态 TF 和 remap 是否与上述两处一致

关于 waypoint / RVIZ 选点：

- `waypoint_example` 默认以 `map` 为 `frame_id`
- 本仓库的 `rviz_goal_to_waypoint.py` 可以保留 RVIZ goal 原始 `frame_id`
- 但 `localPlanner` 当前只读取点的数值，不按 `header.frame_id` 做 TF 变换
- 所以 waypoint 的数值必须与 `stateEstimationTopic` 的全局坐标定义一致；不要只改 frame 名而不改数值

如果你的底盘控制器订阅的是 `geometry_msgs/Twist` 而不是 `geometry_msgs/TwistStamped`，仅靠 remap 还不够，还需要一个很薄的转换节点。

首次真机调试建议：

- 先把 `maxSpeed` 控制在 `0.4 ~ 0.6`
- 优先调准 `sensorOffsetX`、`sensorOffsetY`、`minRelZ`、`maxRelZ`
- 在空旷区域先调跟踪，再去障碍环境调规划
