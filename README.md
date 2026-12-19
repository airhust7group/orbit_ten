# 无人机绕方柱十圈：控制方法与轨迹生成

**核心思路**是把绕柱运动拆成两个方向。切向速度让无人机沿圆周前进，径向反馈把偏离圆周的无人机拉回目标半径。程序同时给出向心加速度前馈，让 PX4 提前调整机身倾斜方向。机头可以保持固定，机身依然能持续向柱心内倾。

本项目用于 ROS Noetic、Gazebo Classic 和 PX4 SITL 仿真。Iris 从距柱心 1.2 m 的位置起飞，升至 0.8 m，连续绕柱十圈后就地降落。控制器读取 Gazebo 模型真值，仅适用于仿真。

## 编译与运行

请先安装 ROS Noetic、Gazebo Classic、gazebo_ros、gazebo_plugins 和 MAVROS，并编译好 PX4 SITL 及 Iris 的 Gazebo 插件。默认 PX4 源码目录为 `~/PX4-Autopilot`，可通过环境变量 `PX4_DIR` 指定其他路径。

仓库根目录就是 catkin 工作空间。克隆需要支持 SHA-256 仓库的 Git。若课程虚拟机中的旧版 Git 无法克隆，可在 GitHub 选择 **Code → Download ZIP**，解压后进入包含 `src` 的目录，从下方 `source` 命令开始执行。

```bash
git clone git@github.com:airhust7group/orbit_ten.git
cd orbit_ten
source /opt/ros/noetic/setup.bash
catkin_make -j3
bash src/pillar_orbit_cpp/run.sh check
bash src/pillar_orbit_cpp/run.sh
```

最后一条命令会启动仿真和自动控制。无界面运行时，将最后一条换成 `bash src/pillar_orbit_cpp/run.sh gui:=false`。修改 [绕飞参数](src/pillar_orbit_cpp/config/orbit.yaml) 后重新启动仿真即可生效。

## 1. 程序和飞控各负责什么

| 控制环节 | 数据流向 | 作用 |
|---|---|---|
| 状态反馈 | Gazebo → C++ 节点 | 读取位置、速度和姿态，累计圈数并记录轨迹 |
| 指令生成 | C++ 节点 → MAVROS → PX4 | 发送目标速度、加速度前馈和偏航指令 |
| 飞行响应 | PX4 → Gazebo | 飞控调节姿态和推力，仿真器更新无人机状态 |

C++ 节点从 `/gazebo/model_states` 读取无人机和方柱的位置、无人机的三轴速度和姿态。高度以起飞前静止时的机体原点为零点。姿态用于测量和记录内倾角。

控制循环以 **50 Hz** 运行，约每 0.02 秒更新一次。计算使用相邻有效样本的实际时间差。遇到重复帧时，程序续发上一条指令，避免重复计圈或积分。

在 OFFBOARD 模式下，节点向 `/mavros/setpoint_raw/local` 发布 `mavros_msgs::PositionTarget` 消息。程序在 ROS 侧按 ENU 世界坐标系计算，MAVROS 负责坐标转换。

| 消息字段 | 定版发送的内容 | 作用 |
|---|---|---|
| `position.x/y/z` | 通过 `type_mask` 屏蔽 | 位置作为反馈参与计算，不向 PX4 发送目标航点 |
| `velocity.x/y` | 动态水平速度，m/s | 合成沿圆周前进和纠正半径的运动 |
| `velocity.z` | 动态垂直速度，m/s | 控制爬升和定高 |
| `acceleration_or_force.x/y` | 动态水平加速度前馈，m/s² | 提供内倾转弯与切向加减速需求 |
| `acceleration_or_force.z` | 0 | 垂直方向使用速度反馈，未另加垂向加速度前馈 |
| `yaw`、`yaw_rate` | 0 rad、0 rad/s | 保持起飞时沿世界系 +X 的机头方向 |

**程序没有直接指定横滚角、俯仰角、电机转速或总推力。** PX4 将速度控制器的输出与加速度前馈结合，生成姿态和推力需求。机身内倾角由飞控根据运动需求动态调整。

源码见 [状态读取](src/pillar_orbit_cpp/src/orbit_node.cpp#L57)、[指令发布](src/pillar_orbit_cpp/src/orbit_node.cpp#L105) 和 [控制循环](src/pillar_orbit_cpp/src/orbit_node.cpp#L171)。飞控接口可参考 [PX4 v1.13 OFFBOARD 文档](https://docs.px4.io/v1.13/en/flight_modes/offboard)。

## 2. 哪些参数决定绕飞效果

场地起飞点为 (0, 0)，柱心为 (1.2, 0)，方柱截面为 0.60 m × 0.60 m，仿真柱高为 1.50 m。**1.2 m 是起飞点到柱心的距离，0.90 m 是进入绕飞后希望保持的半径。** 因此第一圈包含从起飞位置向目标圆周靠近的过程。

下面的参数取自 [config/orbit.yaml](src/pillar_orbit_cpp/config/orbit.yaml)。它们供 C++ 控制器计算每一帧的指令，与直接发送给飞控的物理量分开设置。

| 参数 | 定版值 | 含义 |
|---|---:|---|
| `laps` | 10 | 目标绕行圈数 |
| `direction` | 1 | 从上方看逆时针，−1 为顺时针 |
| `height` | 0.80 m | 相对起飞高度 |
| `radius` | 0.90 m | 目标水平半径 |
| `speed` | 2.86 m/s | 匀速段目标切向速度 |
| `acceleration` | 3.0 m/s² | 切向速度指令的变化率上限 |
| `radial_gain` | 3.1 s⁻¹ | 半径误差转换为径向纠偏速度的比例系数 |
| `feedforward` | 1.18 | 向心加速度前馈倍率 |
| `yaw_mode` | `fixed` | 固定机头。另支持朝柱心、沿切线和自转 |
| `spin_rate` | 2.0 rad/s | 仅自转模式生效，定版未启用 |

## 3. 怎样实时生成圆形轨迹

程序没有预先保存一串圆周航点。每个控制周期根据无人机当前所处的位置，计算此刻应该往哪里飞、以多快的速度飞，以及需要多大的转弯加速度。这种方法称为**基于速度矢量场的圆形路径跟踪**。

### 3.1 用柱心建立局部方向

设无人机水平位置为 P = (x, y)，柱心为 C = (c<sub>x</sub>, c<sub>y</sub>)。先计算相对位置、实际半径和方位角。

```math
\begin{aligned}
\Delta x &= x-c_x, \quad \Delta y = y-c_y \\
r &= \sqrt{\Delta x^2+\Delta y^2} \\
\theta &= \operatorname{atan2}(\Delta y,\Delta x)
\end{aligned}
```

径向单位向量 **e**<sub>r</sub> 从柱心指向飞机。将它旋转 90° 得到切向单位向量 **e**<sub>t</sub>。绕行方向用 *d* 表示，逆时针取 +1，顺时针取 −1。

```math
\begin{aligned}
\mathbf{e}_r &= \frac{1}{r}(\Delta x,\Delta y) \\
\mathbf{e}_t &= d(-e_{r,y},e_{r,x})
\end{aligned}
```

**以起飞点上方为例**，飞机位于柱心左侧。逆时针飞行时，切向是 −Y，朝向柱心是 +X。飞机一边沿 −Y 前进，一边向 +X 转弯。飞过四分之一圈后，这两个方向也随位置一起转动。

### 3.2 径向 PD 反馈与切向速度合成

将实测水平速度 **v** 分别投影到径向和切向，得到两个方向的速度分量。

```math
\begin{aligned}
v_r &= \mathbf{v}\cdot\mathbf{e}_r \\
v_t &= \mathbf{v}\cdot\mathbf{e}_t
\end{aligned}
```

目标半径用 *R* 表示，当前规划的切向速度用 *u* 表示。限幅函数 sat<sub>L</sub> 将数值限制在 [−L, L] 内。

```math
v_{\mathrm{corr}}=\operatorname{sat}_{0.65}\bigl(3.1(R-r)-0.35v_r\bigr)
```

```math
\boxed{\mathbf{v}_{xy}^{*}=u\mathbf{e}_t+v_{\mathrm{corr}}\mathbf{e}_r}
```

- **比例项**根据离目标圆还有多远决定纠偏力度。半径过大时向内收，过小时向外推。
- **阻尼项**根据当前径向速度抑制来回摆动。径向纠偏速度最大为 0.65 m/s。

例如，飞机距柱心 1.00 m、径向速度为零时，纠偏速度为 3.1 × (0.90 − 1.00) = −0.31 m/s，即在沿切线飞行的同时向柱心靠近。

对应 [course.cpp 的速度合成](src/pillar_orbit_cpp/src/course.cpp#L118)。

```cpp
const double correction = limit(cfg_.radial_gain*(cfg_.radius-r) - 0.35*vr, 0.65);
cmd.vx = speed_*tx + correction*ex;
cmd.vy = speed_*ty + correction*ey;
```

### 3.3 起步加速与末圈减速

切向速度从零逐步增加。每次允许的速度变化量为 a<sub>max</sub> × Δt，按 50 Hz 计算约为 0.06 m/s。正常绕飞时跨过每一圈起点都不停车。

终点附近，程序用当前半径乘以剩余转角估算剩余弧长 *s*，再按下式限制速度。

```math
u_{\mathrm{brake}}=\sqrt{2\times0.77\times a_{\max}s}
```

其中 0.77 为速度环响应留出减速余量。程序在越过终点前保留最低 0.16 m/s 的目标速度，避免停在线前。详见 [速度规划](src/pillar_orbit_cpp/src/course.cpp#L108)。

## 4. 为什么机头不转，机身却能一直内倾

圆周运动需要向心加速度 a<sub>c</sub> = v²/r。在理想匀速定高条件下，推力的竖直分量抵消重力，水平分量提供向心加速度。由此可以估算机身倾角。

```math
\phi=\arctan\left(\frac{v^2}{rg}\right)
```

代入目标速度 2.86 m/s、目标半径 0.90 m 和重力加速度 9.81 m/s²，得到理想向心加速度约 **9.09 m/s²**，倾角约 **42.8°**。这是朝柱心方向的倾角，不能简单理解为固定的横滚角。

控制器还考虑了速度变化和姿态响应滞后。令切向加速度 a<sub>t</sub> = Δu/Δt，依次计算预测切向速度、向心加速度和切向补偿，最后合成水平加速度前馈。

```math
\begin{aligned}
\hat{v}_t &= \max(0,v_t+0.23a_t) \\
a_{\mathrm{in}} &= 1.18\frac{\hat{v}_t^2}{r}
\end{aligned}
```

```math
a_{\mathrm{tan}}=a_t+2.3(u-v_t)-0.075\frac{v_t}{r}a_{\mathrm{in}}
```

```math
\mathbf{a}_{xy}^{*}=a_{\mathrm{tan}}\mathbf{e}_t-a_{\mathrm{in}}\mathbf{e}_r
```

0.23 s 的预测量让飞机在减速时提前减小内倾。切向项修正实际速度偏差，并补偿向心方向持续旋转时的响应滞后。合成后的水平加速度前馈按比例限幅至 **10.8 m/s²**，PX4 仍保留自身控制约束。这里的 10.8 m/s² 是水平合加速度指令上限，和切向速度变化率上限 3.0 m/s² 含义不同。

对应 [加速度前馈与补偿](src/pillar_orbit_cpp/src/course.cpp#L127)。

## 5. 高度、计圈和降落怎样控制

### 高度闭环

令 e<sub>z</sub> = 0.8 − z。绕飞阶段采用 PID 形式的高度外环，输出垂直速度目标。积分项只在绕飞时累积，实测垂直速度用于抑制振荡。

```math
I_k=\operatorname{sat}_{0.12}(I_{k-1}+0.85e_z\Delta t)
```

```math
v_{z,\mathrm{base}}^{*}=\operatorname{sat}_{1.65}(4.8e_z-0.40v_z+I_k)
```

进入第一圈时，额外叠加随时间衰减的垂直速度补偿。末圈减速时，再按剩余目标速度补偿机身回正引起的短时掉高。爬升阶段使用单独的控制律，详见 [高度与爬升控制](src/pillar_orbit_cpp/src/course.cpp#L78)。

### 飞行状态机

| 阶段 | 控制动作 | 切换条件 |
|---|---|---|
| `CLIMB` | 保持在起飞点附近，竖直爬升 | 相对高度达到 0.8 m 且垂直速度绝对值低于 0.65 m/s |
| `ORBIT` | 合成速度和加速度，连续绕飞并累计方位角 | 累计转角达到 (20π + 0.13) rad |
| `BRAKE` | 记录过线位置，纠偏并刹停 | 水平速度低于 0.16 m/s，持续至少 0.12 s |
| `LAND` | 请求 PX4 切换到 `AUTO.LAND`，就地降落 | 首次触地停止计时，等待飞控自动上锁 |

### 计圈与计时

计圈使用飞机相对柱心的方位角，机头自转不会增加圈数。相邻方位角之差归一化到 [−π, π]，从 179° 变化到 −179° 时，转角计为 +2°。反向运动会扣减进度。

```math
N=\frac{1}{2\pi}\sum_k d\cdot\operatorname{wrap}(\theta_k-\theta_{k-1})
```

十圈之后额外绕行 0.13 rad，约 7.4°，为刹车和下降时的回摆留余量。节点进入刹车阶段后冻结 `turns` 字段。若要复核触地时的净圈数，可用实际坐标持续累计方位角至触地，以计入刹车和下降时的回摆。

计时使用 Gazebo 仿真秒。程序在离地高度超过 4 cm 后，回溯到接触消失的首帧作为起点，首次重新触地时停止计时。触柱或提前触地会判为无成绩。详见 [接触计时](src/pillar_orbit_cpp/src/course.cpp#L40) 和 [降落处理](src/pillar_orbit_cpp/src/orbit_node.cpp#L205)。
