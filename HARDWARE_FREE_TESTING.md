# e_flight_ws 无硬件测试教程

> 本文档指导你在**不连接任何物理硬件**（飞控、STM32、地面站数传、激光雷达）的情况下，完成 `e_flight_mission` 工作空间中各节点的功能验证与全流程仿真测试。

---

## 目录

- [1. 环境准备](#1-环境准备)
- [2. 编译确认](#2-编译确认)
- [3. 节点单独测试](#3-节点单独测试)
  - [3.1 测试 mission_controller_node 状态机](#31-测试-mission_controller_node-状态机)
  - [3.2 测试 stm32_bridge_node 串口收发](#32-测试-stm32_bridge_node-串口收发)
  - [3.3 测试 gcs_bridge_node 启动帧匹配](#33-测试-gcs_bridge_node-启动帧匹配)
- [4. 全流程仿真测试](#4-全流程仿真测试)
  - [4.1 方案 A：手动模拟（推荐调试用）](#41-方案-a手动模拟推荐调试用)
  - [4.2 方案 B：自动化测试脚本](#42-方案-b自动化测试脚本)
- [5. 使用 rosbag 回放测试](#5-使用-rosbag-回放测试)
- [6. 测试 lidar_to_mavros 节点](#6-测试-lidar_to_mavros-节点)
- [7. 常见问题与排查](#7-常见问题与排查)
- [附录：测试检查清单](#附录测试检查清单)

---

## 1. 环境准备

### 1.1 前提条件

- ROS Noetic 已安装并配置好环境
- 工作空间已完成编译（至少一次 `catkin_make`）

### 1.2 启动 roscore

所有测试开始前，确保 `roscore` 在运行：

```bash
roscore &
# 或另开终端执行
```

> 💡 也可使用 `screen` 或 `tmux` 管理多终端。

### 1.3 确认编译

```bash
cd ~/e_flight_ws
source devel/setup.bash
catkin_make --only-pkg-with-deps e_flight_mission 2>&1 | tail -5
```

未报错即编译通过。

---

## 2. 编译确认

```bash
# 全工作空间编译
cd ~/e_flight_ws
catkin_make

# 确认可执行文件存在
ls -la devel/lib/e_flight_mission/
# 应看到:
#   mission_controller_node
#   stm32_bridge_node
#   gcs_bridge_node
```

---

## 3. 节点单独测试

### 3.1 测试 mission_controller_node 状态机

#### 3.1.1 启动状态机节点

```bash
# 终端 A
source ~/e_flight_ws/devel/setup.bash
rosrun e_flight_mission mission_controller_node
```

你会看到节点打印：
```
[ WARN] [....] [MissionController] 等待飞控数据...
```

这是正常的——因为 MAVROS 未运行，节点收不到 `/mavros/state` 和 `/mavros/local_position/pose`。

#### 3.1.2 模拟飞控数据

另开终端：

```bash
# 终端 B
source ~/e_flight_ws/devel/setup.bash

# 模拟 MAVROS 状态（已连接、已上锁、未切模式）
rostopic pub /mavros/state mavros_msgs/State \
  "header:
    seq: 0
    stamp: {secs: 0, nsecs: 0}
    frame_id: ''
  connected: true
  armed: false
  guided: false
  mode: 'MANUAL'
  system_status: 3" -r 10
```

再开一个终端模拟位置数据：

```bash
# 终端 C
source ~/e_flight_ws/devel/setup.bash

# 模拟起飞点位置（x=0, y=0, z=0）
rostopic pub /mavros/local_position/pose geometry_msgs/PoseStamped \
  "header:
    seq: 0
    stamp: {secs: 0, nsecs: 0}
    frame_id: 'map'
  pose:
    position: {x: 0.0, y: 0.0, z: 0.0}
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}" -r 20
```

此时终端 A 应该会停止打印"等待飞控数据"，并输出：
```
[ INFO] [WAIT_GCS] 等待地面站启动信号... gcs_start=0
```

#### 3.1.3 触发启动信号

```bash
# 终端 D
source ~/e_flight_ws/devel/setup.bash

# 模拟 gcs_bridge_node 发送启动信号
rostopic pub /e_flight/gcs_start std_msgs/Bool "data: true" -r 2
```

观察状态机打印：
```
[ INFO] [WAIT_GCS] 收到地面站启动信号！切换到 TAKEOFF
[ INFO] [TAKEOFF] 当前高度 z=0.00, 目标高度 z=0.80, 误差 dz=0.800
[ WARN] [SetMode] 切换模式 OFFBOARD 失败
[ WARN] [Arm] 解锁失败
```

> ⚠️ MAVROS 未实际运行，服务调用会失败——这完全正常。状态机逻辑正常流转，只是缺少后端服务。

#### 3.1.4 全状态机手动推进

你可以通过手动修改模拟的位置数据来让状态机前进。

**TAKEOFF → CRUISE_TO_DROP：**

在终端 C 中将 z 改为 ≥0.8：

```bash
# 模拟已到达 0.8m 高度
rostopic pub /mavros/local_position/pose geometry_msgs/PoseStamped \
  "header:
    seq: 0
    stamp: {secs: 0, nsecs: 0}
    frame_id: 'map'
  pose:
    position: {x: 0.0, y: 0.0, z: 0.8}
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}" -r 20
```

同时需要模拟 MAVROS 模式已切换为 OFFBOARD 且已解锁（终端 B 中运行）：

```bash
 rostopic pub /mavros/state mavros_msgs/State \
   "header:
     seq: 0
     stamp: {secs: 0, nsecs: 0}
     frame_id: ''
   connected: true
   armed: true
   guided: true
   mode: 'OFFBOARD'
   system_status: 3" -r 10
```

3 秒后状态机进入 CRUISE_TO_DROP。

**CRUISE_TO_DROP → HOVER_AND_DROP：**

将位置 x 调整为 1.6：

```bash
rostopic pub /mavros/local_position/pose geometry_msgs/PoseStamped \
  "header:
    seq: 0
    stamp: {secs: 0, nsecs: 0}
    frame_id: 'map'
  pose:
    position: {x: 1.6, y: 0.0, z: 0.8}
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}" -r 20
```

观察状态机打印：
```
[ INFO] [CRUISE_TO_DROP] 到达投掷点！切换到 HOVER_AND_DROP
[ INFO] [HOVER_AND_DROP] 已发布投掷触发信号 (drop_trigger=true)
```

**HOVER_AND_DROP → CRUISE_TO_LAND：**

此时需要模拟 STM32 返回 ACK：

```bash
rostopic pub /e_flight/stm32_ack std_msgs/Bool "data: true" -r 2
```

等待 3 秒后状态机切换。

**CRUISE_TO_LAND → AUTO.LAND：**

将位置 y 调整为 -1.6：

```bash
rostopic pub /mavros/local_position/pose geometry_msgs/PoseStamped \
  "header:
    seq: 0
    stamp: {secs: 0, nsecs: 0}
    frame_id: 'map'
  pose:
    position: {x: 1.6, y: -1.6, z: 0.8}
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}" -r 20
```

状态机进入 AUTO.LAND 并尝试调用 set_mode，打印：
```
[ INFO] [CRUISE_TO_LAND] 到达降落点！切换到 AUTO_LAND
[ WARN] [SetMode] 切换模式 AUTO.LAND 失败
```

---

### 3.2 测试 stm32_bridge_node 串口收发

> 此节点依赖 `/dev/ttyUSB0` 物理串口。无硬件时，可用 **虚拟串口对** 模拟。

#### 3.2.1 创建虚拟串口对（无需硬件）

使用 `socat` 创建一对虚拟串口：

```bash
# 安装 socat（如未安装）
sudo apt install socat -y

# 创建虚拟串口对 vport0 <-> vport1
socat -d -d PTY,link=/tmp/vport0,raw,echo=0 PTY,link=/tmp/vport1,raw,echo=0 &
```

> 这会创建两个虚拟串口：`/tmp/vport0` 和 `/tmp/vport1`，彼此相连。
> 注意我们链接到 `/tmp/` 下以避免权限问题。

#### 3.2.2 启动 stm32_bridge_node

```bash
# 终端 A
source ~/e_flight_ws/devel/setup.bash
rosrun e_flight_mission stm32_bridge_node _port:=/tmp/vport0 _baudrate:=115200
```

预期输出：
```
[ INFO] [Stm32Bridge] 串口打开成功: /tmp/vport0 @ 115200 baud, 8N1
[ INFO] [Stm32Bridge] 节点初始化完成，接收线程已启动
```

#### 3.2.3 测试投掷触发

```bash
# 终端 B
source ~/e_flight_ws/devel/setup.bash

# 发送投掷触发
rostopic pub /e_flight/drop_trigger std_msgs/Bool "data: true" -1
```

此时 stm32_bridge_node 打印：
```
[ INFO] [Stm32Bridge] 已向 STM32 发送投掷指令帧: 0xAA 0x01 0x55
```

#### 3.2.4 模拟 STM32 返回 ACK

```bash
# 从 vport1 向 vport0（stm32_bridge 监听的端口）发送 ACK 帧
echo -n -e '\xAA\x02\x55' > /tmp/vport1
```

观察节点打印：
```
[ INFO] [Stm32Bridge] 收到 STM32 完成确认帧: 0xAA 0x02 0x55，已发布 stm32_ack
```

验证 ACK 已被发布：

```bash
# 终端 C
rostopic echo /e_flight/stm32_ack
```

应显示：
```
data: True
---
```

#### 3.2.5 清理虚拟串口

```bash
kill %1   # 停止 socat
rm -f /tmp/vport0 /tmp/vport1
```

---

### 3.3 测试 gcs_bridge_node 启动帧匹配

与 stm32_bridge 流程类似。

#### 3.3.1 创建虚拟串口对

```bash
socat -d -d PTY,link=/tmp/gcs_vport0,raw,echo=0 PTY,link=/tmp/gcs_vport1,raw,echo=0 &
```

#### 3.3.2 启动 gcs_bridge_node

```bash
# 终端 A
source ~/e_flight_ws/devel/setup.bash
rosrun e_flight_mission gcs_bridge_node _port:=/tmp/gcs_vport0 _baudrate:=115200
```

#### 3.3.3 模拟地面站发送启动帧

```bash
# 终端 B
# 发送 3 次启动帧（模拟地面站重复发送）
for i in 1 2 3; do
    echo -n -e '\xAA\xFF\x55' > /tmp/gcs_vport1
    sleep 0.1
done
```

观察节点打印：
```
[ INFO] [GcsBridge] 收到地面站启动帧: 0xAA 0xFF 0x55
[ INFO] [GcsBridge] 首次启动，开始发布 gcs_start=true (3 次, 1Hz)
[ INFO] [GcsBridge] 发布 gcs_start=true (第 1/3 次)
[ INFO] [GcsBridge] 发布 gcs_start=true (第 2/3 次)
[ INFO] [GcsBridge] 发布 gcs_start=true (第 3/3 次)
```

验证信号：

```bash
# 终端 C
rostopic echo /e_flight/gcs_start
```

#### 3.3.4 清理

```bash
kill %1
rm -f /tmp/gcs_vport0 /tmp/gcs_vport1
```

---

## 4. 全流程仿真测试

### 4.1 方案 A：手动模拟（推荐调试用）

在 **3 个终端** 中分别启动以下节点，按步骤操作：

| 终端 | 命令 | 说明 |
|------|------|------|
| 1 | `rosrun e_flight_mission mission_controller_node` | 状态机 |
| 2 | `rostopic pub /mavros/state ... -r 10` | 模拟 MAVROS 状态 |
| 3 | `rostopic pub /mavros/local_position/pose ... -r 20` | 模拟位置 |

然后逐步执行以下 `rostopic pub` 命令：

```bash
# Step 1: 模拟地面站启动
rostopic pub /e_flight/gcs_start std_msgs/Bool "data: true" -r 2

# Step 2: 模拟 STM32 ACK（投掷阶段需要）
rostopic pub /e_flight/stm32_ack std_msgs/Bool "data: true" -r 2
```

> 详细的位置坐标调整操作见 [3.1.4 节](#314-全状态机手动推进)。

### 4.2 方案 B：自动化测试脚本

以下脚本使用 Python 和 ROS API 自动推进状态机全流程。

创建文件 `test/test_no_hardware.py`：

```bash
mkdir -p ~/e_flight_ws/src/e_flight_mission/test
```

<details>
<summary>点击展开 test_no_hardware.py</summary>

```python
#!/usr/bin/env python3
"""
e_flight_mission 无硬件自动化测试脚本
=====================================
模拟 MAVROS 状态、位置数据，自动推进状态机完成一个完整任务周期。
测试项：
  - WAIT_GCS → TAKEOFF
  - TAKEOFF → CRUISE_TO_DROP
  - CRUISE_TO_DROP → HOVER_AND_DROP
  - HOVER_AND_DROP → CRUISE_TO_LAND
  - CRUISE_TO_LAND → AUTO.LAND

使用方法：
  1. 启动 roscore（另开终端）
  2. 启动 mission_controller_node（另开终端）
  3. 运行本脚本：python3 test_no_hardware.py
"""

import rospy
from mavros_msgs.msg import State
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
import time

class HardwareFreeTester:
    def __init__(self):
        rospy.init_node("no_hardware_tester", anonymous=True)

        # 发布器：模拟飞控数据
        self.state_pub = rospy.Publisher("/mavros/state", State, queue_size=10, latch=True)
        self.pose_pub = rospy.Publisher("/mavros/local_position/pose", PoseStamped, queue_size=10)

        # 发布器：模拟桥接节点信号
        self.gcs_pub = rospy.Publisher("/e_flight/gcs_start", Bool, queue_size=10, latch=True)
        self.ack_pub = rospy.Publisher("/e_flight/stm32_ack", Bool, queue_size=10, latch=True)

        # 订阅器：监控 setpoint 与 drop_trigger
        self.setpoint = None
        self.drop_trigger = False
        rospy.Subscriber("/mavros/setpoint_position/local", PoseStamped, self.setpoint_cb)
        rospy.Subscriber("/e_flight/drop_trigger", Bool, self.drop_cb)

        # 初始状态：未连接、未解锁、MANUAL 模式
        self.state_msg = State()
        self.state_msg.connected = True
        self.state_msg.armed = False
        self.state_msg.guided = False
        self.state_msg.mode = "MANUAL"
        self.state_msg.system_status = 3

        # 初始位置：起飞点
        self.pose_msg = PoseStamped()
        self.pose_msg.header.frame_id = "map"
        self.pose_msg.pose.position.x = 0.0
        self.pose_msg.pose.position.y = 0.0
        self.pose_msg.pose.position.z = 0.0
        self.pose_msg.pose.orientation.w = 1.0

        # 等待发布器注册
        rospy.sleep(0.5)

    def setpoint_cb(self, msg):
        self.setpoint = msg

    def drop_cb(self, msg):
        self.drop_trigger = msg.data
        if msg.data:
            rospy.loginfo("[TEST] 检测到 drop_trigger=true → 模拟 STM32 返回 ACK")
            self.ack_pub.publish(Bool(True))

    def run(self):
        rate = rospy.Rate(20)  # 与状态机同频
        start_time = rospy.Time.now()
        phase = 0
        # phase 0: 正在等待
        # phase 1: 已发送 gcs_start
        # phase 2: 已推进位置到 0.8m
        # phase 3: 已推进位置到 (1.6, 0, 0.8)
        # phase 4: 已发送 stm32_ack
        # phase 5: 已推进位置到 (1.6, -1.6, 0.8)

        rospy.loginfo("=" * 60)
        rospy.loginfo("无硬件测试开始！")
        rospy.loginfo("=" * 60)

        while not rospy.is_shutdown():
            now = rospy.Time.now()
            elapsed = (now - start_time).to_sec()

            # ---- 阶段 0: 初始等待（10 秒） ----
            if phase == 0 and elapsed > 10.0:
                rospy.loginfo("[TEST] Phase 0 → 1: 发送 gcs_start=true")
                self.gcs_pub.publish(Bool(True))
                phase = 1

            # ---- 阶段 1: 模拟解锁和 OFFBOARD ----
            if phase == 1 and elapsed > 15.0:
                rospy.loginfo("[TEST] Phase 1 → 2: 模拟解锁 + OFFBOARD + 高度推进到 0.8m")
                self.state_msg.armed = True
                self.state_msg.mode = "OFFBOARD"
                self.state_msg.guided = True
                self.pose_msg.pose.position.z = 0.8
                phase = 2

            # ---- 阶段 2: 等待 TAKEOFF 完成 + 3s 悬停 ----
            if phase == 2 and elapsed > 25.0:
                rospy.loginfo("[TEST] Phase 2 → 3: 推进位置到投掷点 (1.6, 0, 0.8)")
                self.pose_msg.pose.position.x = 1.6
                self.pose_msg.pose.position.y = 0.0
                self.pose_msg.pose.position.z = 0.8
                phase = 3

            # ---- 阶段 3: 等待投掷 + 3s 悬停 ----
            if phase == 3 and elapsed > 35.0:
                rospy.loginfo("[TEST] Phase 3 → 4: 模拟 STM32 ACK")
                self.ack_pub.publish(Bool(True))
                phase = 4

            # ---- 阶段 4: 等待切换到 CRUISE_TO_LAND ----
            if phase == 4 and elapsed > 40.0:
                rospy.loginfo("[TEST] Phase 4 → 5: 推进位置到降落点 (1.6, -1.6, 0.8)")
                self.pose_msg.pose.position.x = 1.6
                self.pose_msg.pose.position.y = -1.6
                self.pose_msg.pose.position.z = 0.8
                phase = 5

            # ---- 阶段 5: 最终 ----
            if phase == 5 and elapsed > 50.0:
                rospy.loginfo("=" * 60)
                rospy.loginfo("无硬件测试完成！")
                rospy.loginfo("  已模拟: 完整任务流程")
                rospy.loginfo("  setpoint 目标: %s", self.setpoint)
                rospy.loginfo("  drop_trigger 是否触发: %s", self.drop_trigger)
                rospy.loginfo("=" * 60)
                break

            # 持续发布数据
            self.state_pub.publish(self.state_msg)
            self.pose_msg.header.stamp = now
            self.pose_pub.publish(self.pose_msg)

            # 如果是投掷阶段且 drop_trigger 已被检测到，自动发一次 ACK
            if phase >= 3 and self.drop_trigger:
                rospy.loginfo("[TEST] 检测到 drop_trigger，确保 stm32_ack=true")
                self.ack_pub.publish(Bool(True))
                self.drop_trigger = False  # 避免重复触发

            rate.sleep()


if __name__ == "__main__":
    try:
        tester = HardwareFreeTester()
        tester.run()
    except rospy.ROSInterruptException:
        pass
```

</details>

#### 使用自动化脚本

```bash
# 终端 1：启动 roscore
roscore

# 终端 2：启动状态机
source ~/e_flight_ws/devel/setup.bash
rosrun e_flight_mission mission_controller_node

# 终端 3：运行自动化测试
source ~/e_flight_ws/devel/setup.bash
python3 ~/e_flight_ws/src/e_flight_mission/test/test_no_hardware.py
```

观察终端 2 中状态机的输出，应能看到完整的状态流转：
```
WAIT_GCS → TAKEOFF → CRUISE_TO_DROP → HOVER_AND_DROP → CRUISE_TO_LAND → AUTO.LAND
```

---

## 5. 使用 rosbag 回放测试

### 5.1 录制模拟数据

先按第 4 节方法运行一次，同时录制所有相关话题：

```bash
# 先启动 roscore 和 mission_controller_node

# 在测试脚本运行的终端中，同时录制
rosbag record -O test_mission.bag \
  /mavros/state \
  /mavros/local_position/pose \
  /mavros/setpoint_position/local \
  /e_flight/gcs_start \
  /e_flight/stm32_ack \
  /e_flight/drop_trigger
```

### 5.2 回放测试

不启动任何节点，仅通过回放 bag 验证状态机行为：

```bash
# 启动 roscore

# 启动 mission_controller_node（实际会接收到 bag 中的数据）
rosrun e_flight_mission mission_controller_node &

# 回放 bag（注意时间戳模式）
rosbag play test_mission.bag --clock --rate 1.0
```

> ⚠️ 因为 MAVROS 未运行，服务调用会失败，但状态机的**逻辑流转**可以通过回放数据得到验证。

---

## 6. 测试 lidar_to_mavros 节点

### 6.1 测试依赖

```bash
# 启动 roscore
roscore &

# 启动 static_transform_publisher（模拟 TF）
rosrun tf2_ros static_transform_publisher \
  0 0 0 0 0 0 body camera_init &
```

### 6.2 启动节点

```bash
source ~/e_flight_ws/devel/setup.bash
rosrun lidar_to_mavros lidar_to_mavros _target_frame_id:=camera_init _source_frame_id:=body
```

### 6.3 验证输出

```bash
# 另开终端
rostopic echo /mavros/vision_pose/pose
```

如果收到位置数据，说明 TF 到 MAVROS 的桥接工作正常。

停止测试：

```bash
# 停止所有后台进程
kill %1 %2 %3 2>/dev/null
```

---

## 7. 常见问题与排查

### 问题 1：节点启动后立即退出

**现象：**
```
[FATAL] ... Exception: ... unable to create thread: Resource temporarily unavailable
```

**原因：** 之前运行过但未正常退出，遗留了僵尸进程。

**解决：**
```bash
# 查找并杀死所有 e_flight_mission 进程
ps aux | grep e_flight_mission | grep -v grep | awk '{print $2}' | xargs kill -9 2>/dev/null

# 或直接通过 rosnode 清理
rosnode kill -a 2>/dev/null
rosnode cleanup 2>/dev/null
```

### 问题 2：虚拟串口权限拒绝

**现象：**
```
[ERROR] [Stm32Bridge] 无法打开串口 /tmp/vport0: Permission denied
```

**解决：** 使用 `/tmp/` 路径替代 `/dev/`，并确保当前用户有读写权限：

```bash
chmod 666 /tmp/vport0 /tmp/vport1
```

### 问题 3：状态机不推进

**检查清单：**
1. `rostopic echo /mavros/state` — 确认 `connected: true`、`armed: true`、`mode: OFFBOARD`
2. `rostopic echo /mavros/local_position/pose` — 确认位置与实际 setpoint 匹配
3. `rostopic echo /e_flight/gcs_start` — 确认启动信号到达
4. `rostopic echo /e_flight/stm32_ack` — 确认 ACK 信号到达
5. 检查状态机输出日志，确认当前状态和等待条件

### 问题 4：socat 未安装

```bash
sudo apt install socat -y
```

---

## 附录：测试检查清单

### 节点启动测试

- [ ] `mission_controller_node` 启动无崩溃
- [ ] `stm32_bridge_node` 启动无崩溃（无串口时输出警告但不退出）
- [ ] `gcs_bridge_node` 启动无崩溃（无串口时输出警告但不退出）

### 状态机逻辑测试（无飞控）

- [ ] WAIT_GCS: 等待 gcs_start 信号
- [ ] WAIT_GCS → TAKEOFF: 收到 gcs_start 后切换
- [ ] TAKEOFF: 发布 setpoint +(0,0,0.8)，尝试 OFFBOARD + ARM
- [ ] TAKEOFF → CRUISE_TO_DROP: 到达 0.8m ±0.1 + 悬停 3s 后切换
- [ ] CRUISE_TO_DROP: 发布 setpoint (1.6,0,0.8)
- [ ] CRUISE_TO_DROP → HOVER_AND_DROP: 距投掷点 ≤0.1m 后切换
- [ ] HOVER_AND_DROP: 发布 drop_trigger=true
- [ ] HOVER_AND_DROP → CRUISE_TO_LAND: stm32_ack=true + 3s 后切换
- [ ] CRUISE_TO_LAND: 发布 setpoint (1.6,-1.6,0.8)
- [ ] CRUISE_TO_LAND → AUTO.LAND: 距降落点 ≤0.1m 后切换
- [ ] AUTO.LAND: 调用 set_mode("AUTO.LAND")

### STM32 桥接测试（需虚拟串口）

- [ ] 订阅 /e_flight/drop_trigger → 发送 0xAA 0x01 0x55
- [ ] 收到 0xAA 0x02 0x55 → 发布 /e_flight/stm32_ack=true
- [ ] 帧边界任意对齐时仍能正确匹配

### GCS 桥接测试（需虚拟串口）

- [ ] 收到 0xAA 0xFF 0x55 → 匹配成功
- [ ] 首次匹配后发布 3 次 gcs_start=true (1Hz)
- [ ] 重复帧不再多次发布

### lidar_to_mavros 测试

- [ ] 有 TF 时可正常发布 /mavros/vision_pose/pose

---

> **文档版本：** v1.0  
> **适用 ROS 版本：** Noetic  
> **最后更新：** 2026-05-07