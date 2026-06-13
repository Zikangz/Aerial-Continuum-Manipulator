# AET 仿真说明

本文档记录当前 AET 联合仿真的技术结构、可视化尺寸、键盘控制方式，以及终端数据含义。

## 1. 当前代码入口

- 启动脚本：`/home/zzk/ZZK/AET/run_aet_sim.sh`
- 联合仿真 launch：`aet_ws/src/kinematics_model/launch/joint_simulation.launch`
- 无人机 URDF：`aet_ws/src/kinematics_model/urdf/robot_model.urdf`
- 联合仿真节点：`aet_ws/src/kinematics_model/src/aet_joint_simulator.cpp`
- 键盘控制节点：`aet_ws/src/kinematics_model/src/teleop_keyboard.cpp`
- PCC 运动学：`aet_ws/src/kinematics_model/src/pcc_kinematics.cpp`

## 2. TF 和可视化结构

当前 TF 主链路：

```text
world -> base_link -> arm_mount -> arm_base -> arm_s*_d* / arm_ee
```

含义：

- `world`：RViz 固定世界坐标系。
- `base_link`：无人机本体坐标系，由 `aet_joint_simulator.cpp` 发布 `world -> base_link`。
- `arm_mount`：机械臂安装点，由 URDF 中 `arm_mount_joint` 固定到 `base_link`。
- `arm_base`：PCC 机械臂基坐标系，由仿真节点发布 `arm_mount -> arm_base`，绕 Y 轴旋转 180 度，使机械臂朝无人机下方延伸。
- `arm_s*_d*`：各段连续体机械臂圆盘 TF。
- `arm_ee`：机械臂末端。

当前机械臂安装点：

```xml
<joint name="arm_mount_joint" type="fixed">
  <parent link="base_link"/><child link="arm_mount"/>
  <origin rpy="0 0 0" xyz="0 0 -0.08"/>
</joint>
```

即机械臂安装在无人机 `base_link` 正下方 8 cm。

## 3. 无人机 URDF 可视化

当前只使用 URDF 中的真实无人机 STL 模型。仿真节点中额外发布的 UAV Marker 已被注释，URDF 中简化螺旋桨和相机 visual 也已注释，避免出现重复无人机。

当前 `uav.STL` 可视化参数：

```xml
<origin rpy="1.5707963 0 0" xyz="-1.2025 0.7207 0.0"/>
<mesh filename="package://kinematics_model/urdf/uav.STL"
      scale="0.0033333333 0.0033333333 0.0033333333"/>
```

说明：

- `scale=0.0033333333` 表示当前 UAV STL 显示尺寸为原始 `0.01` 显示尺寸的 1/3。
- `xyz="-1.2025 0.7207 0.0"` 是按 1/3 缩放后同步调整的 mesh 原点补偿，使 UAV 中心与 `base_link` 的 X/Y 对齐。
- 如果只想移动真实无人机 STL 的显示位置，改 `robot_model.urdf` 中 `base_link` 的 `<visual><origin .../>`，不需要 `catkin_make`，重启 launch 即可。

## 4. 机械臂尺寸

当前 AET 仿真仍是三段连续体机械臂，每段使用 PCC 模型。

主要尺寸：

- 每段弧长：`0.21 m`
- 段数：`3`
- 总中心线长度：`0.63 m`
- 每段圆盘数量：`7`
- 总圆盘数量：`21`
- 机械臂安装点：`base_link` 下方 `0.08 m`

可视化圆盘尺寸：

- 第 1 段圆盘直径：`0.06 m`
- 第 2 段圆盘直径：`0.055 m`
- 第 3 段圆盘直径：`0.05 m`
- 圆盘厚度：`0.006 m`
- 末端球直径：`0.04 m`

`section_length` 在 launch 中覆盖默认值：

```xml
<param name="section_length" value="0.21"/>
```

如果要放大机械臂长度，优先修改：

```text
aet_ws/src/kinematics_model/launch/joint_simulation.launch
```

例如：

```xml
<param name="section_length" value="0.50"/>
```

三段总长会变为 `1.50 m`。

## 5. 键盘控制启动方式

推荐一条命令启动仿真、RViz 和键盘控制：

```bash
cd /home/zzk/ZZK/AET
bash run_aet_sim.sh teleop
```

也可以手动分两个终端启动。

终端 1，启动仿真和 RViz：

```bash
cd /home/zzk/ZZK/AET
source /opt/ros/noetic/setup.bash
source aet_ws/devel/setup.bash
roslaunch kinematics_model joint_simulation.launch
```

终端 2，启动键盘控制：

```bash
cd /home/zzk/ZZK/AET
source /opt/ros/noetic/setup.bash
source aet_ws/devel/setup.bash
rosrun kinematics_model teleop_keyboard
```

注意：按键需要在运行 `teleop_keyboard` 的终端中输入，RViz 窗口获得焦点时按键不会传给控制节点。

## 6. 键盘按键

无人机控制：

| 按键 | 作用 |
| --- | --- |
| `w` / `s` | 前进 / 后退 |
| `a` / `d` | 左移 / 右移 |
| `r` / `f` | 上升 / 下降 |
| `q` / `e` | 左转 / 右转 |
| `space` | 停止无人机速度指令 |

机械臂控制：

| 按键 | 作用 |
| --- | --- |
| `u` / `j` | 第 1 段弯曲角 `alpha` 增 / 减 |
| `i` / `k` | 第 1 段弯曲方向 `beta` 增 / 减 |
| `o` / `l` | 第 2 段弯曲角 `alpha` 增 / 减 |
| `p` / `;` | 第 2 段弯曲方向 `beta` 增 / 减 |
| `[` / `]` | 第 3 段弯曲角 `alpha` 增 / 减 |
| `\` / `'` | 第 3 段弯曲方向 `beta` 增 / 减 |

每按一次：

- `alpha` 改变 `5 deg`
- `beta` 改变 `10 deg`
- `alpha` 限制在 `0~60 deg`
- `beta` 不限制，会持续累加或递减

## 7. 终端数据含义

键盘控制终端会输出类似：

```text
UAV: vx=1.0 vy=0.0 vz=0.0 yaw=0.0  |  Arm: a1=5 b1=0  a2=0 b2=0  a3=0 b3=0
```

含义：

| 字段 | 含义 | 单位 |
| --- | --- | --- |
| `vx` | 无人机机体系 X 方向速度指令，`w/s` 控制 | m/s |
| `vy` | 无人机机体系 Y 方向速度指令，`a/d` 控制 | m/s |
| `vz` | 无人机 Z 方向速度指令，`r/f` 控制 | m/s |
| `yaw` | 无人机偏航角速度指令，`q/e` 控制 | rad/s |
| `a1` | 第 1 段 PCC 弯曲角 `alpha` | deg |
| `b1` | 第 1 段 PCC 弯曲方向 `beta` | deg |
| `a2` | 第 2 段 PCC 弯曲角 `alpha` | deg |
| `b2` | 第 2 段 PCC 弯曲方向 `beta` | deg |
| `a3` | 第 3 段 PCC 弯曲角 `alpha` | deg |
| `b3` | 第 3 段 PCC 弯曲方向 `beta` | deg |

注意：

- 这行数据是键盘控制节点打印的“当前指令值”，不是传感器反馈。
- `vx/vy/vz/yaw` 发布到 `/uav/cmd_vel`，消息类型是 `geometry_msgs/Twist`。
- `a1/b1/a2/b2/a3/b3` 发布到 `/arm/pcc_cmd`，消息类型是 `geometry_msgs/PoseStamped`。
- `/arm/pcc_cmd` 中的 `PoseStamped` 字段被复用来传 PCC 参数，不代表真实笛卡尔位姿。
- 键盘节点启动后会持续发布 `/uav/cmd_vel`，仿真节点收到后会退出自动 demo 模式并进入手动模式。
- `yaw` 键盘端输出为 `0.5 rad/s`，仿真端实际会限制到最大 `0.4 rad/s`。

`/arm/pcc_cmd` 字段映射：

```text
pose.position.x    -> sec1_alpha
pose.position.y    -> sec1_beta
pose.position.z    -> sec2_alpha
pose.orientation.x -> sec2_beta
pose.orientation.y -> sec3_alpha
pose.orientation.z -> sec3_beta
```

## 8. 手动发布机械臂指令

不使用键盘时，也可以直接发布 PCC 参数。例如只让第 1 段弯曲 30 度：

```bash
rostopic pub -1 /arm/pcc_cmd geometry_msgs/PoseStamped "{
  header: {frame_id: 'arm_base'},
  pose: {
    position: {x: 30.0, y: 0.0, z: 0.0},
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
  }
}"
```

## 9. 重新编译和重启

仅修改 URDF 或 launch 参数时，一般不需要重新编译，只需要重启 launch。

修改 C++ 文件后需要重新编译：

```bash
cd /home/zzk/ZZK/AET/aet_ws
source /opt/ros/noetic/setup.bash
catkin_make
```

然后重新启动：

```bash
cd /home/zzk/ZZK/AET
bash run_aet_sim.sh teleop
```
