# AET 无人机+连续体臂联合仿真系统 — 技术文档

## 目录

1. [项目来源](#1-项目来源)
2. [系统架构](#2-系统架构)
3. [连续体臂 PCC 运动学模型](#3-连续体臂-pcc-运动学模型)
4. [无人机运动学模型](#4-无人机运动学模型)
5. [坐标变换树 (TF Tree)](#5-坐标变换树-tf-tree)
6. [可视化系统 (RViz Markers)](#6-可视化系统-rviz-markers)
7. [ROS 接口定义](#7-ros-接口定义)
8. [编译与运行](#8-编译与运行)
9. [交互控制](#9-交互控制)
10. [参数调节指南](#10-参数调节指南)
11. [文件结构](#11-文件结构)

---

## 1. 项目来源

- **论文**: Peng R, Wang Y, Lu M, Lu P. "A dexterous and compliant aerial continuum manipulator for cluttered and constrained environments." *Nature Communications*, 16(1):889, 2025.
- **DOI**: [10.1038/s41467-024-55157-2](https://doi.org/10.1038/s41467-024-55157-2)
- **仓库**: [https://github.com/arclab-hku/AET](https://github.com/arclab-hku/AET) (HKU ARC Lab, 仅含基础运动学模型)
- **当前目录**: `/home/zzk/ZZK/AET/`

本仿真系统在原仓库基础上新增: 无人机与机械臂联合仿真、完整 TF 坐标树、PCC 正运动学库、RViz 可视化、键盘遥控功能。

---

## 2. 系统架构

```
启动器: roslaunch kinematics_model joint_simulation.launch
│
├─[1] robot_state_publisher     ← 加载 URDF，发布静态 TF
│      (base_link → propeller_1..4, camera_link, arm_mount)
│
├─[2] aet_joint_simulator      ← 主仿真节点 (50 Hz)
│    ├── 无人机: 6-DOF 运动学模型
│    ├── 机械臂: PCC 正运动学 (3段 × 7盘片)
│    ├── TF 广播: world → base_link → arm_base → 盘片 → EE
│    ├── MarkerArray: UAV 网格、3色骨架线、盘片圆柱、末端球
│    └── 数据输出: /arm/ee_pose, /arm/shape, /uav/pose
│
└─[3] rviz                       ← 可视化界面 (可选)
```

### 运行模式

| 模式 | 行为 |
|------|------|
| 自动演示 (默认) | UAV 8字形 + 上下浮动；臂三段各自弯曲摆动 |
| 键盘遥控 | 收到 `/uav/cmd_vel` 或 `/arm/pcc_cmd` 后切入，控制权交给用户 |

---

## 3. 连续体臂 PCC 运动学模型

### 3.1 数学模型

采用**分段常曲率 (Piecewise Constant Curvature)** 模型。假设每段连续体臂弯曲为**固定曲率圆弧**。

**输入参数** (每段):
- `α` (alpha): 弯曲角 (degrees)，范围 [0°, 60°]。α=0 表示笔直。
- `β` (beta): 弯曲方向角 (degrees)，定义绕基座 Z 轴的弯曲方向。
- `L`: 弧长 (m)，当前默认 0.30 m。

**正向运动学** — 从段基座到段尖端的齐次变换矩阵 T：

当 α ≈ 0 (笔直):
```
T = [ I  | [0, 0, L]^T ]
    [ 0  |      1      ]
```

当 α > 0:
```
曲率半径: r = L / α_rad
尖端位置: p = [r·cosβ·(1-cosα), r·sinβ·(1-cosα), r·sinα]^T
旋转矩阵: R = Rz(β) · Ry(α) · Rz(-β)
```

**盘片位置** — 第 i 个盘片位于归一化弧长 s = (i+1)/N 处:

```
α_s = α · s
p_s = [r·cosβ·(1-cosα_s), r·sinβ·(1-cosα_s), r·sinα_s]^T
R_s = Rz(β) · Ry(α_s) · Rz(-β)
```

### 3.2 三段串联

```
T_arm = T_sec1 · T_sec2 · T_sec3

sec1 基座 = arm_base 帧原点
sec2 基座 = sec1 尖端 = T_sec1 原点
sec3 基座 = sec2 尖端 = T_sec1 · T_sec2 原点
```

段 2 和 段 3 的盘片位置经前一段的变换矩阵转换至 `arm_base` 坐标系。

### 3.3 实现文件

| 文件 | 内容 |
|------|------|
| `include/pcc_kinematics.h` | 数据结构 (`PccSection`, `DiskPose`, `ArmState`) + 函数声明 |
| `src/pcc_kinematics.cpp` | `pcc_forward_kinematics()`, `compute_section_disks()`, `compute_arm_state()` |

### 3.4 关键参数

```
每段盘片数: 7
单段弧长:   0.30 m
总臂长:     0.90 m (3段)
盘片半径:   段1=0.060m, 段2=0.055m, 段3=0.050m
```

---

## 4. 无人机运动学模型

### 4.1 状态定义

```cpp
struct UavState {
    float x, y, z;        // 世界坐标系位置 (m)
    float roll, pitch, yaw; // RPY 欧拉角 (rad)
};
```

### 4.2 动力学 (简化)

无人机采用**机体坐标系一阶速度控制**:

```
vx_b, vy_b, vz_b = cmd_vel (截断到最大速度)
dx/dt = vx_b·cos(yaw) - vy_b·sin(yaw)
dy/dt = vx_b·sin(yaw) + vy_b·cos(yaw)
dz/dt = vz_b
dyaw/dt = cmd_vel.angular.z
```

| 限幅 | 值 |
|------|-----|
| 水平最大速度 | 1.5 m/s |
| 垂直最大速度 | 0.8 m/s |
| 最大偏航角速度 | 0.4 rad/s |

### 4.3 演示轨迹

```
x(t)   = 1.5·sin(0.4·t)
y(t)   = 1.0·sin(0.8·t)     ← 8字形 (Lissajous)
z(t)   = 2.5 + 0.8·sin(0.25·t)
yaw(t) = 0.5·sin(0.3·t)
```

---

## 5. 坐标变换树 (TF Tree)

### 5.1 完整变换链

```
world
  └─ base_link                          ← 无人机 6-DOF 位姿 (sim 动态广播)
       ├─ propeller_1..4 (固定)          ← URDF fixed joints (robot_state_publisher)
       ├─ camera_link (固定)             ← URDF fixed joint
       ├─ arm_mount (固定)               ← URDF fixed joint, xyz="0 0 -0.08"
       └─ arm_base                       ← sim 动态广播, RP(0,π,0), XYZ(X,Y,Z)
            ├─ arm_s1_d0..d6              ← 段1 绿色 (PCC 运动学)
            ├─ arm_s2_d0..d6              ← 段2 蓝色 (经 T1 变换)
            ├─ arm_s3_d0..d6              ← 段3 红色 (经 T1·T2 变换)
            └─ arm_ee                     ← 末端执行器
```

### 5.2 关键旋转

| 变换 | 旋转 | 目的 |
|------|------|------|
| URDF `base_link` visual | `RPY(π/2, 0, 0)` | 无人机网格 Roll=90° |
| `base_link → arm_base` | `RPY(0, π, 0)` = `RotY(180°)` | 臂的 `+Z` → `base_link` 的 `-Z` (向下) |

`RotY(180°)` 矩阵:
```
    [-1  0  0]
R = [ 0  1  0]
    [ 0  0 -1]
```

即: `(x, y, z)_armbase → (-x, y, -z)_base_link`。臂的 `+Z` 方向映射为 `base_link` 的 `-Z` = 世界 `-Z` = 向下。

### 5.3 臂安装位置

臂基座在 `base_link` 坐标系中的位置由三个常量控制:

```cpp
ARM_OFFSET_X =  0.00   // +前 -后
ARM_OFFSET_Y = -0.08   // +左 -右 (roll=90°时视觉底部在-Y)
ARM_OFFSET_Z =  0.00   // +上 -下
```

Markers 的世界坐标计算:
```
arm_origin = uav_pos + R_yaw(yaw) · [X, Y, Z]^T
disk_world = arm_origin + R_yaw(yaw) · R_armbase · disk_local
```

---

## 6. 可视化系统 (RViz Markers)

### 6.1 Marker 清单

| Namespace | Type | 颜色 | 数量 | 说明 |
|-----------|------|------|------|------|
| `uav` | MESH_RESOURCE | 深灰 | 1 | 无人机 STL 网格 |
| `arm_backbone` id=0 | LINE_STRIP | 绿色 | 1 | 段1 骨架线 |
| `arm_backbone` id=1 | LINE_STRIP | 蓝色 | 1 | 段2 骨架线 |
| `arm_backbone` id=2 | LINE_STRIP | 红色 | 1 | 段3 骨架线 |
| `arm_disks` id=0..6 | CYLINDER | 绿色 | 7 | 段1 盘片 |
| `arm_disks` id=100..106 | CYLINDER | 蓝色 | 7 | 段2 盘片 |
| `arm_disks` id=200..206 | CYLINDER | 红色 | 7 | 段3 盘片 |
| `arm_ee` id=0 | SPHERE | 黄色 | 1 | 末端执行器 |

全部通过 **单一** `visualization_msgs::MarkerArray` 发布到 topic `/visualization_marker_array`。

### 6.2 骨架线连接保证

段 1 骨架线结束于 `s1_last`；段 2 骨架线**从 `s1_last` 的同一点开始**；段 3 同理从 `s2_last` 开始。颜色变化处无间隙。

### 6.3 RViz 显示配置

配置文件: `rviz/joint_simulation.rviz`

| 显示项 | 内容 |
|--------|------|
| Grid | XY 网格，20 格 |
| TF | 关键帧: base_link, arm_base, arm_ee, arm_s*_d3, arm_s*_d6 |
| RobotModel | URDF 模型 (static joints) |
| MarkerArray | `/visualization_marker_array` |
| Path | `/arm/shape` (黄色路径) |
| 固定帧 | `world` |

---

## 7. ROS 接口定义

### 7.1 输入 Topics (控制接口)

| Topic | 类型 | 说明 |
|-------|------|------|
| `/uav/cmd_vel` | `geometry_msgs/Twist` | 无人机速度指令 (机体坐标系) |
| `/arm/pcc_cmd` | `geometry_msgs/PoseStamped` | 三段臂 PCC 参数 |

`/arm/pcc_cmd` 字段编码:

| 字段 | 含义 |
|------|------|
| `pose.position.x` | α₁ |
| `pose.position.y` | β₁ |
| `pose.position.z` | α₂ |
| `pose.orientation.x` | β₂ |
| `pose.orientation.y` | α₃ |
| `pose.orientation.z` | β₃ |

### 7.2 输出 Topics (状态反馈)

| Topic | 类型 | 频率 | 说明 |
|-------|------|------|------|
| `/uav/pose` | `PoseStamped` | 50 Hz | 无人机世界位姿 |
| `/arm/ee_pose` | `PoseStamped` | 50 Hz | 末端执行器世界位姿 |
| `/arm/shape` | `nav_msgs/Path` | 50 Hz | 臂形路径 (23 点) |
| `/tf` | `tf/tfMessage` | 50 Hz | 动态坐标变换 |
| `/visualization_marker_array` | `MarkerArray` | 50 Hz | RViz 可视化标记 |

### 7.3 URDF 静态 Transform (由 `robot_state_publisher` 发布)

| Parent → Child | 类型 | 说明 |
|----------------|------|------|
| `base_link → propeller_1` | fixed | `(0.12, 0.12, 0.04)` |
| `base_link → propeller_2` | fixed | `(-0.12, -0.12, 0.04)` |
| `base_link → propeller_3` | fixed | `(0.12, -0.12, 0.04)` |
| `base_link → propeller_4` | fixed | `(-0.12, 0.12, 0.04)` |
| `base_link → arm_mount` | fixed | `(0, 0, -0.08)` |
| `base_link → camera_link` | fixed | `(0.15, 0, -0.02), RP(0, 0.5236, 0)` |

---

## 8. 编译与运行

### 8.1 编译

```bash
cd /home/zzk/ZZK/AET/aet_ws
source /opt/ros/noetic/setup.bash
catkin_make
```

编译产物:
```
devel/lib/
├── libpcc_kinematics.so              # PCC 运动学库
└── kinematics_model/
    ├── aet_joint_simulator           # 主仿真节点
    ├── teleop_keyboard               # 键盘遥控
    └── model_visualization           # 原始视觉节点 (参考)
```

### 8.2 一键启动

```bash
cd /home/zzk/ZZK/AET

# 查看帮助
bash run_aet_sim.sh

# 自动演示 + RViz
bash run_aet_sim.sh sim

# 键盘遥控 + RViz
bash run_aet_sim.sh teleop

# 无 GUI 仿真
bash run_aet_sim.sh sim
```

### 8.3 手动启动

```bash
source /opt/ros/noetic/setup.bash
source /home/zzk/ZZK/AET/aet_ws/devel/setup.bash

# 仿真 + RViz
roslaunch kinematics_model joint_simulation.launch

# 键盘遥控 (另一终端)
rosrun kinematics_model teleop_keyboard
```

### 8.4 仅启动 RViz 可视化

```bash
roslaunch kinematics_model visualize.launch
```

---

## 9. 交互控制

### 9.1 键盘遥控

运行 `rosrun kinematics_model teleop_keyboard` 后:

**无人机控制** (机体坐标系速度):

| 键 | 功能 | 数值 |
|----|------|------|
| `w` / `s` | 前进/后退 | ±1.0 m/s |
| `a` / `d` | 左移/右移 | ±1.0 m/s |
| `r` / `f` | 上升/下降 | ±0.5 m/s |
| `q` / `e` | 偏航左/右 | ±0.5 rad/s |
| `空格` | 急停 | 速度归零 |

**机械臂控制** (PCC 参数):

| 键 | 功能 | 步长 | 范围 |
|----|------|------|------|
| `u` / `j` | α₁ ± | 5° | [0°, 60°] |
| `i` / `k` | β₁ ± | 10° | 无界 |
| `o` / `l` | α₂ ± | 5° | [0°, 60°] |
| `p` / `;` | β₂ ± | 10° | 无界 |
| `[` / `]` | α₃ ± | 5° | [0°, 60°] |
| `\` / `'` | β₃ ± | 10° | 无界 |

### 9.2 程序化控制

```python
#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist, PoseStamped

# UAV 控制
uav = rospy.Publisher('/uav/cmd_vel', Twist, queue_size=1)
cmd = Twist()
cmd.linear.x = 0.5   # 前飞 0.5 m/s
cmd.linear.z = 0.3   # 上升 0.3 m/s
uav.publish(cmd)

# 机械臂控制
arm = rospy.Publisher('/arm/pcc_cmd', PoseStamped, queue_size=1)
pcc = PoseStamped()
pcc.pose.position.x = 30.0   # α₁ = 30°
pcc.pose.position.y = 45.0   # β₁ = 45°
pcc.pose.position.z = 20.0   # α₂ = 20°
pcc.pose.orientation.x = 90.0 # β₂ = 90°
pcc.pose.orientation.y = 10.0 # α₃ = 10°
pcc.pose.orientation.z = 180.0 # β₃ = 180°
arm.publish(pcc)
```

---

## 10. 参数调节指南

### 10.1 调节位置

所有可调参数集中于 `src/aet_joint_simulator.cpp` 第 35–40 行:

```cpp
static const int   DISKS_PER_SECTION = 7;       // 每段盘片数
static const float SECTION_LEN       = 0.30f;   // 单段弧长 (m)
static const float ARM_OFFSET_X      =  0.00f;  // 臂安装 X 偏移 (m)
static const float ARM_OFFSET_Y      = -0.08f;  // 臂安装 Y 偏移 (m)
static const float ARM_OFFSET_Z      =  0.00f;  // 臂安装 Z 偏移 (m)
static const float DT                = 0.01f;   // 仿真步长 (s)
```

### 10.2 修改后操作

```bash
# 1. 编辑文件
vim /home/zzk/ZZK/AET/aet_ws/src/kinematics_model/src/aet_joint_simulator.cpp

# 2. 编译
cd /home/zzk/ZZK/AET/aet_ws
source /opt/ros/noetic/setup.bash
catkin_make

# 3. (可选) 同步到备份目录
cp aet_ws/src/kinematics_model/src/aet_joint_simulator.cpp \
   code_availability/kinematics_model/src/
```

### 10.3 调节示例

| 目标效果 | ARM_OFFSET_X | ARM_OFFSET_Y | ARM_OFFSET_Z |
|---------|-------------|-------------|-------------|
| 臂更靠前 | +0.05 | — | — |
| 臂更靠后 | -0.05 | — | — |
| 臂更靠左 | — | +0.05 | — |
| 臂更靠右 (视觉底部) | — | -0.05 | — |
| 臂更低 | — | — | -0.05 |
| 臂更长/更短 | 改 `SECTION_LEN` | — | — |
| 盘片更密/更疏 | 改 `DISKS_PER_SECTION` | — | — |

---

## 11. 文件结构

```
AET/
├── README.md                                    # 原始 README
├── run_aet_sim.sh                               # 一键启动脚本
├── AET_Simulation_Manual.md                     # 本文档
│
├── aet_ws/                                      # catkin 工作空间
│   └── src/kinematics_model/                     # ROS 包
│       ├── CMakeLists.txt                        # 编译配置
│       ├── package.xml                           # 包清单 (Noetic, GPLv2)
│       │
│       ├── include/
│       │   ├── model.h                           # 原始数据结构 (保留)
│       │   └── pcc_kinematics.h                  # [新增] PCC 运动学库头文件
│       │
│       ├── src/
│       │   ├── pcc_kinematics.cpp                # [新增] PCC 正运动学实现
│       │   ├── aet_joint_simulator.cpp           # [新增] 联合仿真主节点
│       │   ├── teleop_keyboard.cpp               # [新增] 键盘遥控节点
│       │   └── model_visualization.cpp           # 原始视觉节点 (参考)
│       │
│       ├── launch/
│       │   ├── joint_simulation.launch           # [新增] 联合仿真启动文件
│       │   └── visualize.launch                  # [修改] 基础可视化
│       │
│       ├── urdf/
│       │   ├── robot_model.urdf                  # [修改] 完整 URDF 模型
│       │   ├── uav.STL                           # 无人机 3D 网格
│       │   └── continuum.rviz                    # 原始 RViz 配置
│       │
│       └── rviz/
│           ├── joint_simulation.rviz             # [新增] 联合仿真 RViz 配置
│           └── model_visualization.rviz          # 原始 RViz 配置
│
├── code_availability/                            # 原始仓库 (备份/参考)
│   └── kinematics_model/                         # (内容同上)
│
└── data_availability/                            # 论文实验数据 (.xlsx)
```

---

## 附录 A: 依赖关系

| 依赖 | 版本 | 用途 |
|------|------|------|
| ROS | Noetic (Ubuntu 20.04) | 框架 |
| Eigen3 | ≥ 3.3 | 矩阵运算 (PCC 运动学) |
| catkin | ≥ 0.8 | 构建系统 |
| roscpp | — | C++ ROS 客户端 |
| tf | — | 坐标变换 |
| visualization_msgs | — | RViz 可视化标记 |
| nav_msgs | — | 路径消息 |

## 附录 B: 演示动画参数

| 参数 | 公式 | 说明 |
|------|------|------|
| 臂段 1 弯曲角 | `α₁ = 45 + 25·sin(0.6·t)` ° | 基准 45°, 振幅 25° |
| 臂段 1 方向 | `β₁ = 40·t` ° | 持续旋转 |
| 臂段 2 弯曲角 | `α₂ = 40 + 20·sin(0.75·t + 1)` ° | 基准 40°, 相位偏移 1 |
| 臂段 2 方向 | `β₂ = 35·t + 90` ° | 持续旋转, 90° 偏移 |
| 臂段 3 弯曲角 | `α₃ = 30 + 15·sin(0.55·t + 2)` ° | 基准 30°, 相位偏移 2 |
| 臂段 3 方向 | `β₃ = 30·t + 180` ° | 持续旋转, 180° 偏移 |
| UAV X | `x = 1.5·sin(0.4·t)` m | 8字形 |
| UAV Y | `y = 1.0·sin(0.8·t)` m | 8字形 |
| UAV Z | `z = 2.5 + 0.8·sin(0.25·t)` m | 上下浮动 |
| UAV yaw | `yaw = 0.5·sin(0.3·t)` rad | 左右偏航 |

## 附录 C: 坐标系约定

| 帧 | 原点 | X | Y | Z |
|----|------|---|---|---|
| `world` | 世界原点 | — | — | +上 |
| `base_link` | 无人机重心 | +前 | +左 | +上 |
| `arm_base` | 臂基座 (无人机下方 Y 偏移) | -X_base (180°) | +Y_base | -Z_base (向下) |
| `arm_s1_dN` | 段 1 第 N 个盘片 | 沿臂切线 | 沿臂法线 | 沿臂延伸方向 |
| `arm_ee` | 末端执行器 | 同段 3 尖端 | 同段 3 尖端 | 同段 3 尖端 |
