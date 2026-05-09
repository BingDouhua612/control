# e_flight_mission 使用、调试与航点更改教程

> **适用版本：** ROS Noetic  
> **适用工作空间：** `~/e_flight_ws`  
> **最后更新：** 2026-05-08

---

## 目录

- [1. 系统总览](#1-系统总览)
- [2. 环境搭建与编译](#2-环境搭建与编译)
- [3. 使用教程](#3-使用教程)
  - [3.1 硬件接线说明](#31-硬件接线说明)
  - [3.2 启动流程](#32-启动流程)
  - [3.3 地面站操作](#33-地面站操作)
  - [3.4 完整任务流程演示](#34-完整任务流程演示)
- [4. 调试教程](#4-调试教程)
  - [4.1 调试工具链](#41-调试工具链)
  - [4.2 状态机卡住排查](#42-状态机卡住排查)
  - [4.3 串口通信排查](#43-串口通信排查)
  - [4.4 MAVROS 连接排查](#44-mavros-连接排查)
  - [4.5 使用 rosbag 记录与回放](#45-使用-rosbag-记录与回放)
  - [4.6 无硬件调试模式](#46-无硬件调试模式)
  - [4.7 常见错误速查表](#47-常见错误速查表)
- [5. 如何更改航点](#5-如何更改航点)
  - [5.1 航点参数一览](#51-航点参数一览)
  - [5.2 坐标系说明](#52-坐标系说明)
  - [5.3 修改步骤](#53-修改步骤)
  - [5.4 修改示例](#54-修改示例)
  - [5.5 改为从 ROS 参数服务器动态读取](#55-改为从-ros-参数服务器动态读取进阶)
- [6. 各节点详细说明](#6-各节点详细说明)
- [附录：关键代码位置速查](#附录关键代码位置速查)

---

## 1. 系统总览

### 1.1 工作空间结构

```
~/e_flight_ws/
├── src/
│   ├── e_flight_mission/          ★ 核心：任务控制包
│   │   ├── src/
│   │   │   ├── mission_controller_node.cpp   ← 状态机主控
│   │   │   ├── stm32_bridge_node.cpp         ← STM32 串口桥接
│   │   │   └── gcs_bridge_node.cpp           ← 地面站串口桥接
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   ├── README.md
│   │   ├── HARDWARE_FREE_TESTING.md
│   │   └── TUTORIAL.md                       ← 本文档
│   ├── FAST_LIO/                  ← LiDAR 惯性里程计
│   ├── livox_ros_driver2/         ← Livox 激光雷达驱动
│   ├── Livox-SDK2/                ← Livox SDK 库
│   └── lidar_to_mavros/           ← 雷达位姿 → MAVROS 桥接
├── build/
├── devel/
└── .catkin_workspace
```

### 1.2 任务流程

```
地面站 ──[数传]──→ gcs_bridge_node ──→ /e_flight/gcs_start
                                              │
                                              ▼
                                  mission_controller_node (状态机)
                                              │
                          ┌───────────────────┼───────────────────┐
                          ▼                   ▼                   ▼
                     /mavros/            /e_flight/           /mavros/
                   setpoint_          drop_trigger          cmd/arming
                   position                                  set_mode
                          │                   │
                          ▼                   ▼
                       MAVROS           stm32_bridge_node
                          │                   │
                          ▼                   ▼
                      PX4飞控 ────[串口]──→ STM32投掷板
```

### 1.3 六状态状态机

```
WAIT_GCS ──gcs_start──→ TAKEOFF ──到达0.8m+悬停3s──→ CRUISE_TO_DROP
                                                           │
                                                    距离≤0.1m
                                                           ▼
AUTO_LAND ←──到达降落点── CRUISE_TO_LAND ←──ack+悬停3s── HOVER_AND_DROP
```

---

## 2. 环境搭建与编译

### 2.1 安装 ROS 依赖

```bash
sudo apt install ros-noetic-roscpp ros-noetic-mavros ros-noetic-mavros-extras \
                 ros-noetic-mavros-msgs ros-noetic-geometry-msgs ros-noetic-std-msgs \
                 ros-noetic-tf2-ros
```

### 2.2 编译工作空间

```bash
cd ~/e_flight_ws
catkin_make
```

如仅编译 e_flight_mission：

```bash
catkin_make --only-pkg-with-deps e_flight_mission
```

### 2.3 设置环境变量

```bash
source ~/e_flight_ws/devel/setup.bash

# 建议添加到 ~/.bashrc
echo "source ~/e_flight_ws/devel/setup.bash" >> ~/.bashrc
```

### 2.4 验证编译产物

```bash
ls -la ~/e_flight_ws/devel/lib/e_flight_mission/
# 应看到：
#   gcs_bridge_node
#   mission_controller_node
#   stm32_bridge_node
```

---

## 3. 使用教程

### 3.1 硬件接线说明

| 设备 | 接口 | 连接到 | 波特率 | 用途 |
|------|------|--------|--------|------|
| PX4 飞控 | `/dev/ttyACM0` | 机载计算机 USB | 921600 | MAVROS 通信 |
| STM32 投掷板 | `/dev/ttyUSB0` | 机载计算机 USB-TTL | 115200 | 投掷指令/确认 |
| 地面站数传 | `/dev/ttyUSB1` | 机载计算机 USB-TTL | 115200 | 接收启动指令 |
| Livox 激光雷达 | 网口 | 机载计算机网口 | — | 激光雷达点云 |

### 3.2 启动流程

#### 方式一：逐节点启动（推荐调试用）

按顺序打开 4 个终端：

```bash
# ====== 终端 1：启动 MAVROS ======
source ~/e_flight_ws/devel/setup.bash
roslaunch mavros px4.launch fcu_url:=/dev/ttyACM0:921600

# ====== 终端 2：启动 STM32 桥接 ======
source ~/e_flight_ws/devel/setup.bash
rosrun e_flight_mission stm32_bridge_node _port:=/dev/ttyUSB0 _baudrate:=115200

# ====== 终端 3：启动地面站桥接 ======
source ~/e_flight_ws/devel/setup.bash
rosrun e_flight_mission gcs_bridge_node _port:=/dev/ttyUSB1 _baudrate:=115200

# ====== 终端 4：启动任务控制器 ======
source ~/e_flight_ws/devel/setup.bash
rosrun e_flight_mission mission_controller_node
```

#### 方式二：使用 launch 文件（推荐实际飞行用）

创建 `~/e_flight_ws/src/e_flight_mission/launch/mission.launch`：

```xml
<?xml version="1.0"?>
<launch>
    <!-- MAVROS -->
    <include file="$(find mavros)/launch/px4.launch">
        <arg name="fcu_url" value="/dev/ttyACM0:921600"/>
    </include>

    <!-- STM32 桥接 -->
    <node name="stm32_bridge" pkg="e_flight_mission"
          type="stm32_bridge_node" output="screen">
        <param name="port" value="/dev/ttyUSB0"/>
        <param name="baudrate" value="115200"/>
    </node>

    <!-- 地面站桥接 -->
    <node name="gcs_bridge" pkg="e_flight_mission"
          type="gcs_bridge_node" output="screen">
        <param name="port" value="/dev/ttyUSB1"/>
        <param name="baudrate" value="115200"/>
    </node>

    <!-- 任务控制器 -->
    <node name="mission_controller" pkg="e_flight_mission"
          type="mission_controller_node" output="screen"/>
</launch>
```

然后一键启动：

```bash
source ~/e_flight_ws/devel/setup.bash
roslaunch e_flight_mission mission.launch
```

### 3.3 地面站操作

地面站通过无线数传发送 **3字节固定帧** 来触发任务启动：

```
帧格式：0xAA 0xFF 0x55
```

**操作要求：**
- 连续发送 3-5 次，间隔 100ms，确保数传链路可靠送达
- 地面站软件（如 Mission Planner、QGC 或自定义上位机）通过串口/数传发送这 3 个字节

### 3.4 完整任务流程演示

以下是一次正常飞行的完整日志时序：

```
时间轴    状态                关键事件
────────────────────────────────────────────────────────────────
T+0s     WAIT_GCS           等待地面站启动信号
T+5s     WAIT_GCS → TAKEOFF 收到 gcs_start=true
T+5s     TAKEOFF            请求 OFFBOARD 模式 + 解锁
                             发布 setpoint (0, 0, 0.8)
T+8s     TAKEOFF            无人机到达 0.8m 高度
T+11s    TAKEOFF → CRUISE    悬停 3s 完成，切换状态
T+11s    CRUISE_TO_DROP      发布 setpoint (1.6, 0, 0.8)
T+18s    CRUISE → HOVER      到达投掷点（平面距离 ≤0.1m）
T+18s    HOVER_AND_DROP      发布 drop_trigger=true
                             等待 STM32 完成投掷
T+20s    HOVER_AND_DROP      收到 stm32_ack=true
T+21s    HOVER → CRUISE      悬停 3s + ACK 条件满足
T+21s    CRUISE_TO_LAND      发布 setpoint (1.6, -1.6, 0.8)
T+28s    CRUISE → AUTO_LAND  到达降落点
T+28s    AUTO_LAND           调用 set_mode("AUTO.LAND")
T+35s    任务完成            飞控自主降落至地面
```

---

## 4. 调试教程

### 4.1 调试工具链

#### 4.1.1 核心调试命令

```bash
# 查看所有节点
rosnode list

# 查看所有话题
rostopic list

# 查看话题发布频率
rostopic hz /mavros/local_position/pose
rostopic hz /mavros/setpoint_position/local

# 查看话题内容
rostopic echo /mavros/state
rostopic echo /mavros/local_position/pose
rostopic echo /e_flight/gcs_start
rostopic echo /e_flight/stm32_ack
rostopic echo /e_flight/drop_trigger

# 查看话题详细信息（类型、发布者、订阅者）
rostopic info /mavros/state

# 手动发布消息（调试用）
rostopic pub /e_flight/gcs_start std_msgs/Bool "data: true" -1
rostopic pub /e_flight/stm32_ack std_msgs/Bool "data: true" -1

# 查看节点日志输出
rosconsole list  # 查看日志级别
```

#### 4.1.2 使用 rqt 可视化调试

```bash
# 启动 rqt 图形化调试工具
rqt

# 常用插件：
#   - Topic Monitor：实时话题监控
#   - Node Graph：节点关系图（直观看到谁订阅了谁）
#   - Plot：绘制话题数据曲线（如高度变化）
#   - Console：集中查看 ROS 日志
```

#### 4.1.3 查看完整日志

```bash
# 实时查看某个节点的日志
rosconsole get /mission_controller_node

# 保存所有日志到文件
rosrun e_flight_mission mission_controller_node > /tmp/mission.log 2>&1
```

### 4.2 状态机卡住排查

**症状：** 无人机在某个阶段停滞不前，不切换到下一状态。

**排查流程图：**

```
状态机卡住
    │
    ├─→ 1. 确认当前状态
    │   $ rostopic echo /mavros/setpoint_position/local  # 看 setpoint 是多少
    │   看终端日志中最后打印的是什么状态（如 [TAKEOFF]、[HOVER_AND_DROP]）
    │
    ├─→ 2. 检查该状态的触发条件
    │   ┌──────────────────────────────────────────────────────────────┐
    │   │ WAIT_GCS     → 需要 gcs_start=true                            │
    │   │ TAKEOFF       → 需要 armed=true + mode=OFFBOARD + z≈0.8±0.1  │
    │   │                 + 保持 3s                                     │
    │   │ CRUISE_TO_DROP→ 需要 平面距离≤0.1m                            │
    │   │ HOVER_AND_DROP→ 需要 stm32_ack=true + 保持 3s                 │
    │   │ CRUISE_TO_LAND→ 需要 平面距离≤0.1m                            │
    │   │ AUTO_LAND     → 无等待条件，仅尝试调用 set_mode 然后等待落地   │
    │   └──────────────────────────────────────────────────────────────┘
    │
    ├─→ 3. 逐一验证条件
    │   # 检查飞控状态
    │   rostopic echo /mavros/state
    │   # 确认：connected=true, armed=true, mode="OFFBOARD"
    │
    │   # 检查当前位置
    │   rostopic echo /mavros/local_position/pose
    │   # 与 setpoint 对比，计算误差
    │
    │   # 检查外部信号
    │   rostopic echo /e_flight/gcs_start
    │   rostopic echo /e_flight/stm32_ack
    │
    └─→ 4. 根据缺失条件对症下药
```

**各状态常见卡住原因：**

| 状态 | 常见卡住原因 | 解决方案 |
|------|------------|---------|
| WAIT_GCS | 地面站未发送启动帧 / 数传链路不通 | 检查数传连接，确认地面站发送了 0xAA 0xFF 0x55 |
| TAKEOFF | 飞控未解锁 / OFFBOARD 切换失败 / 未到达目标高度 | 检查飞控是否有 GPS 锁、电池电压、传感器校准 |
| CRUISE_TO_DROP | 设定航点太远 / 有风 GPS 漂移 | 增大 `waypoint_tolerance` 或调整航点坐标 |
| HOVER_AND_DROP | STM32 投掷失败 / 串口通信故障 | 检查 STM32 板是否正常工作，串口连接是否牢固 |
| CRUISE_TO_LAND | 同 CRUISE_TO_DROP | 同上 |
| AUTO_LAND | PX4 不支持 AUTO.LAND 模式 / 无 GPS | 确认飞控固件支持该模式，可改为 AUTO.RTL 等 |

### 4.3 串口通信排查

#### 4.3.1 确认串口设备存在

```bash
# 列出所有串口设备
ls -l /dev/ttyUSB* /dev/ttyACM*

# 实时监控串口插入拔出
sudo dmesg -w | grep tty
```

#### 4.3.2 确认串口权限

```bash
# 查看当前用户是否在 dialout 组
groups $USER

# 添加用户到 dialout 组（需要重新登录生效）
sudo usermod -a -G dialout $USER

# 临时修改权限（调试用，重启后失效）
sudo chmod 666 /dev/ttyUSB0 /dev/ttyUSB1
```

#### 4.3.3 测试 STM32 串口通信

```bash
# 使用 minicom 或 screen 直接与串口通信
sudo apt install minicom -y
minicom -D /dev/ttyUSB0 -b 115200

# 或用 screen
screen /dev/ttyUSB0 115200

# 或用 stty + cat 监听串口原始数据
stty -F /dev/ttyUSB0 115200 cs8 -cstopb -parenb raw
cat /dev/ttyUSB0 | xxd   # 以十六进制显示收到的数据
```

#### 4.3.4 手动测试串口收发

```bash
# 向 STM32 发送投掷指令
echo -n -e '\xAA\x01\x55' > /dev/ttyUSB0

# 模拟 STM32 返回 ACK（用 socat 虚拟串口时）
echo -n -e '\xAA\x02\x55' > /tmp/vport1
```

### 4.4 MAVROS 连接排查

```bash
# 检查 MAVROS 是否正常运行
rosnode info /mavros

# 检查飞控心跳
rostopic echo /mavros/state
# 关键字段：connected 必须为 true

# 检查 MAVROS 参数
rosparam list | grep mavros

# 重新启动 MAVROS
rosnode kill /mavros
roslaunch mavros px4.launch fcu_url:=/dev/ttyACM0:921600
```

**MAVROS 常见问题：**

| 问题 | 现象 | 解决 |
|------|------|------|
| 飞控未连接 | `connected: false` | 检查 USB 线、飞控供电、`/dev/ttyACM0` 是否存在 |
| 波特率不对 | 收不到数据或乱码 | PX4 默认 921600，ArduPilot 默认 115200 |
| 端口被占用 | `device or resource busy` | `sudo lsof /dev/ttyACM0` 找到占用进程并 kill |
| MAVROS 版本不匹配 | 编译报错 | `sudo apt install ros-noetic-mavros ros-noetic-mavros-extras` |

### 4.5 使用 rosbag 记录与回放

#### 记录数据

```bash
# 记录所有相关话题（调试必备）
rosbag record -O mission_debug.bag \
  /mavros/state \
  /mavros/local_position/pose \
  /mavros/setpoint_position/local \
  /e_flight/gcs_start \
  /e_flight/stm32_ack \
  /e_flight/drop_trigger

# 记录所有话题（数据量大，用于全面分析）
rosbag record -a -O full_flight.bag
```

#### 回放分析

```bash
# 以原始速度回放
rosbag play mission_debug.bag --clock

# 加速回放（2倍速）
rosbag play mission_debug.bag --clock --rate 2.0

# 查看 bag 文件信息
rosbag info mission_debug.bag
```

### 4.6 无硬件调试模式

完整教程请参阅 `HARDWARE_FREE_TESTING.md`。这里给出最精简的快速测试：

```bash
# 终端 1：roscore
roscore

# 终端 2：启动状态机
source ~/e_flight_ws/devel/setup.bash
rosrun e_flight_mission mission_controller_node

# 终端 3：模拟 MAVROS 状态
source ~/e_flight_ws/devel/setup.bash
rostopic pub /mavros/state mavros_msgs/State \
  "header: {seq: 0, stamp: {secs: 0, nsecs: 0}, frame_id: ''}
   connected: true
   armed: false
   guided: false
   mode: 'MANUAL'
   system_status: 3" -r 10

# 终端 4：模拟位置
source ~/e_flight_ws/devel/setup.bash
rostopic pub /mavros/local_position/pose geometry_msgs/PoseStamped \
  "header: {seq: 0, stamp: {secs: 0, nsecs: 0}, frame_id: 'map'}
   pose:
     position: {x: 0.0, y: 0.0, z: 0.0}
     orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}" -r 20

# 终端 5：发送启动信号
rostopic pub /e_flight/gcs_start std_msgs/Bool "data: true" -1
```

### 4.7 常见错误速查表

| 错误信息 | 原因 | 解决方案 |
|---------|------|---------|
| `Unable to open serial port` | 串口设备不存在或权限不足 | `sudo chmod 666 /dev/ttyUSB*` 或添加 dialout 组 |
| `Waiting for flight controller data...` | MAVROS 未运行 | 检查 MAVROS 是否启动，`rostopic echo /mavros/state` |
| `SetMode failed` | MAVROS 服务不可用 | 检查 MAVROS 是否正常运行 |
| `Arm failed` | 飞控拒绝解锁 | 检查飞控状态（GPS、传感器、电池） |
| `Serial read failed` | 串口读取错误 | 检查波特率设置、串口线连接 |
| `Serial port not connected` | 串口未打开 | 确认设备路径正确，重新插拔 USB |
| `resource temporarily unavailable` | 上一次进程未正常退出 | `pkill -9 -f e_flight_mission` 清理僵尸进程 |

---

## 5. 如何更改航点

> ⚠️ **重要提醒：** 本节涉及修改源代码文件 `mission_controller_node.cpp`。修改后必须重新编译才能生效。

### 5.1 航点参数一览

当前航点参数全部以 `constexpr` 硬编码在 `src/mission_controller_node.cpp` 中：

| 参数 | 当前值 | 所在函数 | 说明 |
|------|--------|---------|------|
| 起飞高度 | `0.8` m | `handleTakeoff()` 第202-204行 | TAKEOFF 阶段爬升目标高度 |
| 投掷点 X | `1.6` m | `handleCruiseToDrop()` 第241行 + `handleHoverAndDrop()` 第266行 | 投掷点前向距离 |
| 投掷点 Y | `0.0` m | `handleCruiseToDrop()` 第242行 + `handleHoverAndDrop()` 第267行 | 投掷点侧向距离 |
| 投掷点 Z | `0.8` m | `handleCruiseToDrop()` 第243行 + `handleHoverAndDrop()` 第268行 | 投掷高度 |
| 降落点 X | `1.6` m | `handleCruiseToLand()` 第299行 | 降落点前向距离 |
| 降落点 Y | `-1.6` m | `handleCruiseToLand()` 第300行 | 降落点侧向距离 |
| 降落点 Z | `0.8` m | `handleCruiseToLand()` 第301行 | 降落高度（保持高度巡航至降落点） |
| 高度误差容限 | `0.1` m | `handleTakeoff()` 第214行 `dz <= 0.1` | TAKEOFF 到达判定阈值 |
| 航点误差容限 | `0.1` m | `handleCruiseToDrop()` 第255行 / `handleCruiseToLand()` 第311行 | 平面距离到达判定阈值 |
| 悬停时间 | `3.0` s | `handleTakeoff()` 第224行 / `handleHoverAndDrop()` 第288行 | 各阶段悬停等待时间 |

### 5.2 坐标系说明

```
ENU 局部坐标系（相对于起飞点）：
                                           N (X+, 前)
                                           ↑
                                           │
                                           │    (1.6, 1.6)
                                           │    · 降落点备选
                                           │
                  起飞点 (0,0)              │
                  · ──────────────────────→ E (Y+, 左)
                  │                        │
                  │   · (1.6, 0)           │
                  │   投掷点               · (1.6, -1.6)
                  │                        降落点
                  │
                  ↓
                 D (Z-, 下)  ← 注意：ROS 中 Z+ 表示高度上升
```

**关键约定：**
- **X+ (前)：** 机头方向，北
- **Y+ (左)：** 机身左侧，东
- **Z+ (上)：** 高度，垂直向上
- **原点 (0,0,0)：** 起飞时刻的 GPS 位置投影

### 5.3 修改步骤

#### Step 1：定位修改位置

打开文件：
```bash
code ~/e_flight_ws/src/e_flight_mission/src/mission_controller_node.cpp
# 或
vim ~/e_flight_ws/src/e_flight_mission/src/mission_controller_node.cpp
```

#### Step 2：修改 TAKEOFF 起飞高度（改一处）

在 `handleTakeoff()` 函数中（约第202行），修改 `target_z`：

```cpp
void handleTakeoff()
{
    // ...

    // 3) 持续发布目标高度 (0, 0, 0.8)
    constexpr double target_x = 0.0;
    constexpr double target_y = 0.0;
    constexpr double target_z = 1.5;   // ← 改为 1.5m（原 0.8）
    publishSetpoint(target_x, target_y, target_z);

    // 高度到达判定
    double dz = std::fabs(current_pose_.position.z - target_z);
    // ...
    if (/* ... */ && dz <= 0.1)   // ← 误差阈值也可改
```

同函数中 `dz <= 0.1` 是高度到达判定阈值。如需调整精度，将 `0.1` 改为所需值（如 `0.2` 表示 ±0.2m 即认为到达）。

#### Step 3：修改投掷点坐标（改两处）

**第一处**：`handleCruiseToDrop()` 函数中（约第241行）

```cpp
void handleCruiseToDrop()
{
    // 投掷点坐标
    constexpr double target_x = 5.0;   // ← 改为 5.0m（原 1.6）
    constexpr double target_y = 2.0;   // ← 改为 2.0m（原 0.0）
    constexpr double target_z = 1.5;   // ← 改为 1.5m（原 0.8）

    publishSetpoint(target_x, target_y, target_z);

    // 到达判定
    double dist = std::sqrt(dx * dx + dy * dy);
    if (dist <= 0.2)  // ← 误差阈值改为 0.2m（原 0.1）
    {
        transitionTo(FlightState::HOVER_AND_DROP);
    }
}
```

**第二处**：`handleHoverAndDrop()` 函数中（约第266行）—— 必须与第一处保持一致！

```cpp
void handleHoverAndDrop()
{
    // 持续发布投掷点坐标保持悬停
    constexpr double target_x = 5.0;   // ← 必须与 handleCruiseToDrop 一致
    constexpr double target_y = 2.0;   // ← 必须一致
    constexpr double target_z = 1.5;   // ← 必须一致
    publishSetpoint(target_x, target_y, target_z);
    // ...
```

> ⚠️ **关键规则：** `handleCruiseToDrop()` 和 `handleHoverAndDrop()` 中的投掷点坐标**必须完全相同**，否则无人机到达巡航目标后会突然跳到另一个位置悬停。

同函数中 `elapsed >= 3.0` 是投掷阶段悬停时间，可根据投掷机构动作时间调整。

#### Step 4：修改降落点坐标（改一处）

在 `handleCruiseToLand()` 函数中（约第299行）：

```cpp
void handleCruiseToLand()
{
    // 降落点坐标
    constexpr double target_x = 5.0;    // ← 改为 5.0m（原 1.6）
    constexpr double target_y = -3.0;   // ← 改为 -3.0m（原 -1.6）
    constexpr double target_z = 1.5;    // ← 改为 1.5m（原 0.8）

    publishSetpoint(target_x, target_y, target_z);

    double dist = std::sqrt(dx * dx + dy * dy);
    if (dist <= 0.2)  // ← 误差阈值改为 0.2m（原 0.1）
    {
        transitionTo(FlightState::AUTO_LAND);
    }
}
```

#### Step 5：修改悬停时间（可选）

各阶段悬停时间分布在两处：

```cpp
// TAKEOFF 到达高度后的悬停时间
if (elapsed >= 5.0)   // ← 改为 5 秒（原 3.0）
{
    transitionTo(FlightState::CRUISE_TO_DROP);
}

// HOVER_AND_DROP 投掷后悬停时间
if (elapsed >= 5.0 && stm32_ack_)   // ← 改为 5 秒（原 3.0）
{
    transitionTo(FlightState::CRUISE_TO_LAND);
}
```

#### Step 6：重新编译

```bash
cd ~/e_flight_ws
catkin_make --only-pkg-with-deps e_flight_mission
source devel/setup.bash
```

#### Step 7：验证修改

启动节点后，检查 setpoint 输出是否正确：

```bash
# 启动状态机后，在另一终端监控 setpoint
rostopic echo /mavros/setpoint_position/local
# 确认 position 各字段与修改后的航点坐标一致
```

### 5.4 修改示例

#### 示例 1：标准场地（原配置）

```
起飞点 (0,0)  →  投掷点在正前方 1.6m   →  降落在右后方 (1.6, -1.6)
适用场景：小型测试场地，10m×10m 安全区域
```

#### 示例 2：大型场地

```
起飞点 (0,0,0) → 起飞高度 2.0m → 投掷点 (10.0, 0.0, 2.0) → 降落点 (10.0, -5.0, 2.0)
```

修改汇总：

| 参数 | 原值 | 新值 |
|------|------|------|
| 起飞高度 | 0.8 | 2.0 |
| 投掷点 X | 1.6 | 10.0 |
| 投掷点 Z | 0.8 | 2.0 |
| 降落点 Y | -1.6 | -5.0 |
| 降落点 Z | 0.8 | 2.0 |

#### 示例 3：简易往返（无投掷）

如果不需要投掷功能，仅测试飞行：

- 投掷点 = 降落点（在 `handleHoverAndDrop()` 中直接跳到 `CRUISE_TO_LAND`）
- 或设置 `stm32_ack` 始终为 true（模拟 STM32 一直返回 ACK）

### 5.5 改为从 ROS 参数服务器动态读取（进阶）

当前航点参数硬编码在源码中，每次修改需重新编译。如需运行时动态配置，可将 `constexpr` 改为 `ros::param::get()` 读取。

**以投掷点 X 坐标为例：**

**原代码（第241行）：**
```cpp
constexpr double target_x = 1.6;
```

**改为：**
```cpp
double target_x;
ros::param::param<double>("~drop_x", target_x, 1.6);
```

**启动时即可动态指定：**
```bash
rosrun e_flight_mission mission_controller_node _drop_x:=5.0 _drop_y:=2.0 _land_y:=-3.0
```

**或在 launch 文件中配置：**
```xml
<node name="mission_controller" pkg="e_flight_mission"
      type="mission_controller_node" output="screen">
    <param name="takeoff_height" value="2.0"/>
    <param name="drop_x" value="10.0"/>
    <param name="drop_y" value="0.0"/>
    <param name="land_x" value="10.0"/>
    <param name="land_y" value="-5.0"/>
    <param name="hover_time" value="5.0"/>
    <param name="waypoint_tolerance" value="0.2"/>
</node>
```

> 📝 **注意：** 此进阶修改需要改动较多代码（所有 `constexpr` 变量和对应的 `ros::param::get` 调用），不在本教程详细展开。如需此项功能而自己不熟 C++，可参考当前参数的命名规范自行修改。

---

## 6. 各节点详细说明

### 6.1 mission_controller_node

| 属性 | 值 |
|------|-----|
| 文件名 | `src/mission_controller_node.cpp` |
| 节点名 | `mission_controller_node` |
| 类名 | `MissionController` |
| 控制频率 | 20 Hz |
| 订阅话题 | `/mavros/state`, `/mavros/local_position/pose`, `/e_flight/gcs_start`, `/e_flight/stm32_ack` |
| 发布话题 | `/mavros/setpoint_position/local`, `/e_flight/drop_trigger` |
| 服务调用 | `/mavros/cmd/arming`, `/mavros/set_mode` |

**状态机逻辑概览：**

```
WAIT_GCS:
  - 发布当前位置 setpoint（保持悬停）
  - 条件：gcs_start_ == true → 切换到 TAKEOFF

TAKEOFF:
  - 调用 set_mode("OFFBOARD")
  - 调用 arming(true)
  - 发布 setpoint (0, 0, takeoff_height)
  - 条件：armed + OFFBOARD + z≈takeoff_height ±0.1 + 悬停3s → 切换到 CRUISE_TO_DROP

CRUISE_TO_DROP:
  - 发布 setpoint (drop_x, drop_y, drop_z)
  - 条件：平面距离 ≤0.1m → 切换到 HOVER_AND_DROP

HOVER_AND_DROP:
  - 发布 setpoint (drop_x, drop_y, drop_z) 保持悬停
  - 进入状态时发布一次 drop_trigger=true
  - 条件：悬停 ≥3s + stm32_ack_==true → 切换到 CRUISE_TO_LAND

CRUISE_TO_LAND:
  - 发布 setpoint (land_x, land_y, land_z)
  - 条件：平面距离 ≤0.1m → 切换到 AUTO_LAND

AUTO_LAND:
  - 调用 set_mode("AUTO.LAND")
  - 检测 z<0.05 打印任务完成
```

### 6.2 stm32_bridge_node

| 属性 | 值 |
|------|-----|
| 文件名 | `src/stm32_bridge_node.cpp` |
| 节点名 | `stm32_bridge_node` |
| 类名 | `Stm32Bridge` |
| 默认串口 | `/dev/ttyUSB0` @ 115200 8N1 |
| 订阅话题 | `/e_flight/drop_trigger` |
| 发布话题 | `/e_flight/stm32_ack` |
| 线程模型 | ROS 主线程处理订阅回调，独立线程读取串口数据 |

**协议：**

| 方向 | 帧 | 说明 |
|------|-----|------|
| ROS → STM32 | `0xAA 0x01 0x55` | 投掷触发指令 |
| STM32 → ROS | `0xAA 0x02 0x55` | 投掷完成确认 |

### 6.3 gcs_bridge_node

| 属性 | 值 |
|------|-----|
| 文件名 | `src/gcs_bridge_node.cpp` |
| 节点名 | `gcs_bridge_node` |
| 类名 | `GcsBridge` |
| 默认串口 | `/dev/ttyUSB1` @ 115200 8N1 |
| 发布话题 | `/e_flight/gcs_start` |
| 发布策略 | 首次收到启动帧后，以 1Hz 发布 3 次，之后不再重复 |

**协议：**

| 方向 | 帧 | 说明 |
|------|-----|------|
| GCS → ROS | `0xAA 0xFF 0x55` | 地面站一键启动指令 |

---

## 附录：关键代码位置速查

| 修改内容 | 文件 | 行号（约） | 修改方式 |
|---------|------|-----------|---------|
| 起飞高度 | `mission_controller_node.cpp` | 204 (`target_z = 0.8`) | 改数字 |
| 投掷点 X | `mission_controller_node.cpp` | 241, 266 | 改两处数字 |
| 投掷点 Y | `mission_controller_node.cpp` | 242, 267 | 改两处数字 |
| 投掷点 Z | `mission_controller_node.cpp` | 243, 268 | 改两处数字 |
| 降落点 X | `mission_controller_node.cpp` | 299 | 改数字 |
| 降落点 Y | `mission_controller_node.cpp` | 300 | 改数字 |
| 降落点 Z | `mission_controller_node.cpp` | 301 | 改数字 |
| 高度误差阈值 | `mission_controller_node.cpp` | 214 (TAKEOFF) | 改 `0.1` |
| 航点误差阈值 | `mission_controller_node.cpp` | 255 (CRUISE_TO_DROP), 311 (CRUISE_TO_LAND) | 改 `0.1` |
| 悬停时间 | `mission_controller_node.cpp` | 224 (TAKEOFF), 288 (HOVER_AND_DROP) | 改 `3.0` |
| STM32 串口 | `stm32_bridge_node.cpp` | 395-396 (main 中 port/baudrate 参数) | 改默认值 |
| GCS 串口 | `gcs_bridge_node.cpp` | 343-344 (main 中 port/baudrate 参数) | 改默认值 |
| STM32 投掷帧 | `stm32_bridge_node.cpp` | 250 (`{0xAA, 0x01, 0x55}`) | 改帧字节 |
| STM32 ACK 帧 | `stm32_bridge_node.cpp` | 314, 330-331 (状态机匹配 `0x02`) | 改匹配字节 |
| GCS 启动帧 | `gcs_bridge_node.cpp` | 237, 251-252 (状态机匹配 `0xFF`) | 改匹配字节 |
| 控制频率 | `mission_controller_node.cpp` | 89 (`1.0 / 20.0`) | 改 Hz 数 |
| 串口波特率支持 | `stm32_bridge_node.cpp` / `gcs_bridge_node.cpp` | `baudToSpeedT()` 函数 | 添加新 case |

---

> **文档版本：** v1.0  
> **适用 ROS 版本：** Noetic  
> **维护者：** e_flight_mission 开发团队