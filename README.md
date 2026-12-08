# Odom Variance Bridge

把外部里程计同一消息里的位置增量和速度积分做比较，输出短时一致性系数。可选地把系数转换为位置观测方差，再将 `nav_msgs/Odometry` 转发给现有飞控桥接。独立桥接节点面向 ROS 1 Noetic / Python 3.8+。ROS 2 发布端可直接复用本仓库的 C++ 残差内核。

[上位机读取残差与发布质量](#上位机里程计发布节点怎样读取结果) · [飞控固件接口与保护参数](#飞控固件需要支持的功能) · [ROS 1 Noetic 读取残差与发布质量](https://github.com/channgan/odom-variance-bridge/blob/main/README.md#ros-1-读取残差并发布质量)

## 飞控固件需要支持的功能

上位机判定里程计是否失效，并在原有里程计消息中逐帧填写 `quality`。飞控负责处理观测和选择保护动作。同一接口适用于各机型。

| 收到的 `quality` | 飞控应怎样处理 |
|---|---|
| `-1` 已确认失效 | EKF2 从首帧起拒绝该观测，即使 `EKF2_EV_QMIN=0` 也要拒绝。Commander 锁存已上报的故障。 |
| `0` 质量未知 | 仍按 EKF2 的质量门槛及融合检查处理，保留已上报的故障。断流按定位超时处理，也不能作为恢复依据。 |
| 正值，已确认恢复 | 清除显式故障。观测仍须通过 EKF2 的质量门槛和融合检查。定位条件满足后可由飞手重新选择定点。 |

固件须把带符号的 `quality` 原值传到估计器和故障处理逻辑。ROS 2 接入使用 `/fmu/in/vehicle_visual_odometry`，MAVLink 接入使用 `ODOMETRY.quality`。配套固件保持默认 `EKF2_EV_QMIN=0` 即可。上位机故障前照常发，触发后每帧发 `-1`。飞控能处理后续正质量以清除故障，本版发布端的同一实例不会自动发送这样的恢复帧。[MAVLink ODOMETRY 消息定义](https://mavlink.io/en/messages/common.html#ODOMETRY)

配套 PX4 固件用 `COM_EXT_ODOM_ACT` 配置多旋翼的响应。

| 参数值 | 动作 |
|---|---|
| `0`（默认） | 关闭这项专用保护动作，EKF2 仍拒绝失效观测，原有定位丢失保护继续生效。 |
| `1` | 仅报告专用告警，原有定位丢失保护继续生效。 |
| `2` | 手动输入有效时切定高（`ALTCTL`），飞手接管水平运动。手动输入不可用时进入受控下降（`DESCEND`）。 |
| `3` | 直接进入受控下降（`DESCEND`），退出水平定点控制。 |

`2` 和 `3` 的切模条件是多旋翼已经解锁、当前模式依赖失效的外部水平定位，且没有已在融合的健康独立水平定位源。有独立定位接管时可以继续定点。上位机只上报质量，切模由飞控仲裁。

飞控还须持续提供带时间戳的解锁、落地和实际 Kill 状态。上位机收到新鲜状态，确认已解锁、在空中且 Kill 未接通，才累计故障窗口。配套 DDS 接口分别为 `/fmu/out/vehicle_status_v1` 的 `arming_state`、`/fmu/out/vehicle_land_detected` 的 `landed` 和 `/fmu/out/actuator_armed` 的 `kill`。最后一项取 Commander 已生效的状态。

## 上位机里程计发布节点怎样读取结果

本库在 C++ 发布节点内逐帧计算。每条独立的里程计流保存一个 `lio_output::FlightResidualMonitor` 实例，生命周期与发布节点一致。在已有节点中准备好本帧要发给飞控的观测后，调用监控器，读取 `quality()`，再发布同一帧。即使本帧没有完成新窗口，也要填写质量字段。接入只需 C++17、Eigen3，以及本库的 `include/` 头文件目录。

新项目可以在工程根目录检出包含该接口的分支。已有工作空间则使用其锁定的子模块版本。

```bash
git clone --branch ros2-fixed-ratio-cpp https://github.com/channgan/odom-variance-bridge.git third_party/odom-variance-bridge
```

在已创建里程计发布目标的 CMake 配置中加入下列依赖，将 `my_odometry_publisher` 替换成实际目标名。示例还使用 ROS 2 消息包 `nav_msgs`、`px4_msgs` 和 `rclcpp`。

```cmake
find_package(Eigen3 REQUIRED)
target_compile_features(my_odometry_publisher PRIVATE cxx_std_17)
target_include_directories(my_odometry_publisher PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/third_party/odom-variance-bridge/include")
target_link_libraries(my_odometry_publisher Eigen3::Eigen)
```

### 从里程计读入什么

| 输入 | 取值方法 |
|---|---|
| 测量时间 | 取 `nav_msgs::msg::Odometry.header.stamp` 的采样时间，换算成纳秒。直接接 PX4 消息时，`timestamp_sample` 是微秒，传给监控器前乘 1000。 |
| 位置、姿态、速度 | `pose.pose.position` 用米，表达在 `header.frame_id`。`twist.twist.linear` 用 m/s，按 ROS 约定表达在 `child_frame_id`。将 `pose.pose.orientation` 按 **w、x、y、z** 顺序传给 `update_body()`，由库把机体系速度旋到位置坐标系。若上游已有同一固定坐标系的速度，直接调用 `update_world()`。 |
| 原点与重置 | 位置和速度须属于同一时刻、同一物理点。若发布给飞控的是飞控 IMU 原点的观测，先用安装外参完成位置和速度的杆臂补偿，再送检测。重定位、原点重建等事件应更新 `reset_counter`，使用与本帧飞控消息一致的值。 |
| 是否有测量校正 | 从定位估计器读出本帧是否真正完成测量校正，例如激光配准成功。纯 IMU 预测传 `false`。`nav_msgs/Odometry` 本身没有校正标志和重置计数，这两项由发布端从估计器传入。 |

示例用 ROS 2 标准里程计读取机体系速度。调用者先填好 `out` 的时间、位姿、速度、坐标系和重置计数。`gate_valid` 表示飞控状态有效、足够新且 Kill 未接通，`airborne_armed` 表示已解锁且在空中。坐标系、数据源或飞行门控发生切换时，发布节点在处理下一帧前调用 `monitor.interrupt()`，打断旧窗口并保留已确认故障。[ROS 2 Odometry 字段定义](https://github.com/ros2/common_interfaces/blob/humble/nav_msgs/msg/Odometry.msg)

```cpp
#include <odom_variance_bridge/position_consistency.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <rclcpp/time.hpp>

void fill_odometry_quality(lio_output::FlightResidualMonitor& monitor,
                           const nav_msgs::msg::Odometry& odom,
                           bool gate_valid, bool airborne_armed, bool lidar_corrected,
                           px4_msgs::msg::VehicleOdometry& out)
{
    if (gate_valid) {
        const auto& p = odom.pose.pose.position;
        const auto& q = odom.pose.pose.orientation;
        const auto& v = odom.twist.twist.linear;
        monitor.update_body(rclcpp::Time(odom.header.stamp).nanoseconds(),
                            out.reset_counter, {p.x, p.y, p.z}, {q.w, q.x, q.y, q.z},
                            {v.x, v.y, v.z}, airborne_armed, lidar_corrected);
    } else {
        monitor.interrupt();
    }
    out.quality = monitor.quality();
}
```

在已有发布回调中调用 `fill_odometry_quality(...)`，然后发布 `out` 到 `/fmu/in/vehicle_visual_odometry`。使用 MAVLink 的发布端同样把 `monitor.quality()` 写到当前 `ODOMETRY.quality`。若只订阅普通 `nav_msgs/Odometry`，该消息不含 `quality` 字段。

### 如何读数和核验

- **每一帧的质量**读取 `monitor.quality()`。故障前沿用原有质量：启动为 `0`（未知），至少两个首尾相接的健康窗口实际覆盖 0.200 s 且窗内均有测量校正时为 `1`。空中连续至少两个有效窗口、每窗三维残差严格大于 0.080 m 且实际合计至少 0.200 s 时返回 `-1`。故障在本监控实例内锁存，之后即使残差正常、落地、定位重置或数据中断，调用者对每个发布帧都读取并发送 `-1`。预测帧仍可作为触发证据，窗内的预测帧不能用于初次确认健康。重新启动发布节点会创建新实例。
- **每个新窗口的残差**在更新后遍历 `monitor.completed_windows()`。每项的 `start_ns`、`end_ns` 是实际采样端点，`residual_m` 是位置增量减去速度梯形积分的三维向量，`residual_m.norm()` 是用于判定的米值。每帧可能完成零、一或两个窗口。名义窗口为 100 ms，若最近端点落在上一帧，质量在本帧能确认时更新。需要记录状态跃迁时读取 `monitor.transition_window()`。

在已接入的 ROS 2 系统中，可分别打开终端查看发布出去的质量和实际窗口向量。多机系统加本机的话题前缀。第一条读 PX4 里程计消息，第二条使用配套发布节点提供的诊断话题。

```bash
ros2 topic echo /fmu/in/vehicle_visual_odometry --field quality --qos-reliability best_effort
ros2 topic echo /lio/residual_window_m --qos-reliability best_effort
```

同场飞控 ULog 中可按时间核对 `vehicle_visual_odometry.quality`、`failsafe_flags.external_odometry_failed` 和 `vehicle_status.nav_state`，分别确认飞控收到了什么、何时识别故障、最终切到了什么模式。

## v0.4.1 当前配置：固定 1 cm 残差基准

当前默认及 `consistency_variance.launch` 使用 `variance_model=fixed_ratio`，**不在线学习、不读取历史基准、不写入候选文件**。三轴残差基准始终为 **1 cm = 10 mm**；最近完整 1 秒的一致性残差 RMS 除以它得到系数。正常系数 1 对应 **10 cm 标准差**，标准差下限仍为 **1 cm**、映射上限为 **20 cm**。这些“cm”分别描述残差和输出标准差，不能混为同一个量。

| 单轴残差 RMS | 系数 k | 输出标准差 |
|---:|---:|---:|
| 0 mm | 0 | 1 cm |
| 1 mm | 0.1 | 1.9 cm |
| 2 mm | 0.2 | 2.8 cm |
| 5 mm | 0.5 | 5.5 cm |
| 10 mm | 1 | 10 cm |
| 20 mm | 2 | 15 cm |
| ≥30 mm | ≥3 | 20 cm |

本版默认 `quality_covariance_guard=false`：预警仅更新诊断，不再额外把三轴标准差保底抬到 10/20 cm。健康、已解锁且在空中、有完整有效 RMS 时按固定映射写入位置方差。预热、无效数据或飞行状态不健康/过期时保留原协方差；时戳倒退、断流仍断开积分，重新积累窗口。输出标准差是经验调权刻度，不等于测得的定位误差。

诊断新增/明确 `baseline_learning_enabled=false`、`baseline_source=fixed`、`quality_covariance_guard=false`。旧基准文件保留在磁盘但不使用，无需删除。显式选择 `learned_ratio` 仍可使用旧实验算法；同时设 `quality_covariance_guard=true` 才启用 v0.4.0 的报警协方差保底。

怪象定点首飞在 v0.4.0 学到的水平/垂直基准为 1.303/2.931 mm，把同样残差的系数相对固定 10 mm 分母放大约 7.67/3.41 倍；部分 20 cm 平台另由报警保底产生。这是尺度与策略变化，不能据此判断飞机实际漂移了 20 cm。

启动接口及参数文件不变，更新后用 `consistency_variance.launch` 即采用上述固定版本。以下 v0.4.0 及更早版本保留作历史说明，与当前默认冲突时以本节为准。

## 历史 v0.4.0：5 块学习 + 持续预警

正常标准差仍为 **10 cm**，下限 **1 cm**，上限 **20 cm**。`consistency_variance.launch` 使用 `learned_ratio`；无有效历史时三轴残差基准均为 1 cm。最近完整 1 秒的残差 RMS 除以基准得到 k，按下表映射标准差，再平方得到 m²。

| 系数 k | 标准差 | 方差 m² |
|---:|---:|---:|
| 0 | 1 cm | 0.0001 |
| 0.5 | 5.5 cm | 0.003025 |
| 1 | 10 cm | 0.01 |
| 2 | 15 cm | 0.0225 |
| ≥3 | 20 cm | 0.04 |

0≤k≤1 时 sigma=0.01+0.09k；1<k<3 时 sigma=0.10+0.05(k-1)，单位 m。该映射是经验降权规则，不能解释成已标定的真实定位误差方差。

### 本版三个改动

1. **异常时保持当前分母。** 故障、里程计复位、时间倒退/重复、无效采样、采样间隔超过 100 ms 或空中心跳丢失，会取消本架次标定资格并撤回本架次未确认候选。本架次内存中的基准保持不变，诊断为 `baseline_source=held`，避免退回 1 cm 导致标准差反而降低。新架次重新选取可用历史/默认值；保持值不作为新的健康基准写回。
2. **五块先验收再学习。** 起飞后跳过 2 秒，在 45 秒内收集 5 个不重叠的 1 秒稳定块。水平/垂直分别检查：MAD/中位数≤0.35，后两块中位数/前两块中位数≤1.5，五块中位数≤2 cm。分母有原来的残差下限保护。拒绝后丢弃最旧块，继续滚动尝试；诊断输出原因与累计次数。通过后仍用块 RMS 中位数，水平基准最小 0.10 cm、垂直最小 0.02 cm；已有正式值还需通过 0.5–2 倍范围检查，再按 80% 旧值 + 20% 测量值更新候选。
3. **预警与标定分开。** 任一轴 k≥2 或绝对残差≥2 cm 持续 0.3 秒进入 warning；k≥3 或绝对残差≥3 cm 持续 0.2 秒进入 error。硬故障、无效数据、已知空中状态丢失立即 degraded。健康、完整 RMS、各轴 k<1.5 且残差<1.5 cm 连续 2 秒才恢复。超过 0.2 秒的接收间隔不计作连续时间；RMS 缺失不会自动清警。以上时间是在 1 秒 RMS 已可用后的持续时间，另有 RMS 平滑延迟。

这些门槛是首版可配置工程值，尚未通过实飞确定误报率。MAD 使用原始绝对离差中位数，不乘 1.4826；绝对残差是归一到每 100 ms 的位移一致性残差。

### 输出与接入

warning 时三轴目标标准差至少 **10 cm**；error/degraded 时至少 **20 cm**。警报期间强制只增大输入协方差，输入已有更大的不确定度时保留；因此实际输出可以高于 20 cm。初次启动尚无完整 RMS、未知是否在空中时保留原协方差；已知在空中后的故障/重新预热期间使用保护下限。健康地面不写方差。无里程计消息时只更新诊断，不伪造位置消息。无效协方差矩阵无法安全修改时原样转发并报告 ERROR。

`~diagnostics` 输出 `quality_level/reason`、`baseline_held`、`candidate_rejection`、`candidate_rejections`、原始建议标准差及保护后的目标标准差。`suggested_*` 为映射值，`guarded_*` 为加入下限后的目标；实际消息还可能保留更大的原协方差。ERROR 只是 ROS 诊断，20 cm 只是降权，不会自动让 PX4 拒绝该观测或切换模式。

基准状态绑定升级，旧版未经过五块质量检查的 JSON 不自动沿用，本次升级需要重新学习。通过检查的候选仍可落盘热启动，健康落地上锁后转正。异常保持值只在本进程内存中保留；进程重启后需上游继续提供同一架次和故障历史。

主要新增 ROS 参数：`candidate_max_relative_mad=0.35`、`candidate_max_rise_ratio=1.5`、`candidate_max_rms_cm=2.0`、`warning_ratio=2.0`、`critical_ratio=3.0`、`warning_abs_cm=2.0`、`critical_abs_cm=3.0`、`warn_hold_s=0.3`、`critical_hold_s=0.2`、`recover_ratio=1.5`、`recover_abs_cm=1.5`、`recover_hold_s=2.0`、`max_update_gap_s=0.2`、`warning_std_m=0.10`、`critical_std_m=0.20`。

```bash
roslaunch odom_variance_bridge consistency_variance.launch \
  profile:=fastlio-airframe01 \
  odom_in:=/fastlio/propagated_odom \
  odom_out:=/odometry/with_variance
```

需要按下文接口接入 `flight_state` 心跳和 `reset_in` 复位通知，输出仍交给现有 MAVROS/飞控桥接。`apply_covariance:=false` 可只看计算与诊断。飞控参数文件为 [1 cm 参数文件](config/px4_ev_position_1cm.params)，仅准备文件，未写入实体飞控。

通用 ROS 节点仍按 Odometry 时间戳切约 100 ms 窗口，尚未识别真实雷达帧边界。以下动捕表和旧回放是历史对照，当前启动预设不使用这些表；与当前行为冲突时以本节及代码为准。

## 历史 v0.2 的 2–20 cm 绝对 MSE 配置

v0.2 的预设曾启用 `mocap_mse_v1`（当前默认已改为下述 v0.3），用原始位置/速度一致性 RMS 查绝对位置 MSE 表。表输入单位 mm，输出 `(X,Y,Z)` 方差单位 m²，范围 **0.0004–0.04 m²**。水平两轴共用水平每轴均方值，垂直独立。标准差为方差开平方，范围 **2–20 cm**。

在下面的上位机编译步骤完成后启动，按实际系统填写话题名和 profile。输出话题需由原有 MAVROS/飞控桥接订阅并转发协方差。

```bash
roslaunch odom_variance_bridge consistency_variance.launch \
  profile:=fastlio-airframe01 \
  odom_in:=/fastlio/propagated_odom \
  odom_out:=/odometry/with_variance
```

启动预设启用协方差写入和位置协方差缩放，保留姿态方差。需要已有的 `flight_state` 状态心跳和 `reset_in` 复位通知，接口见下文。空中状态新鲜且健康、完整 1 秒残差可用时更新方差。预热、断流、时间异常和状态过期时转发原消息，并在诊断中报告原因。`apply_covariance:=false` 可查看建议值。诊断同时输出原始 RMS、模型版本、方差和标准差。此段描述历史行为；当前裸 `rosrun` 默认使用 `fixed_ratio` 模式。

飞控配置在 [px4_ev_position_2cm.params](config/px4_ev_position_2cm.params)。QGC 导入后核对 `EKF2_EV_NOISE_MD=0` 和 `EKF2_EVP_NOISE=0.02`。前者使用外部消息协方差，后者将位置标准差下限设为 0.02 m。该文件只包含这两项，20 cm 上限由上位机计算实现。[PX4 参数说明](https://docs.px4.io/v1.17/en/advanced_config/parameter_reference#EKF2_EV_NOISE_MD)

这张表采用 63 个完整空中窗口、671 个雷达帧端点的对齐位置 MSE。正常点由其中 7 个中低速运动窗口确定，包含较高速及悬停的其余 56 个窗口参与两侧拟合。水平正常点 **5.821 mm → 2.290 cm**，垂直正常点 **5.488 mm → 2 cm**。水平、垂直分别按残差分组，在保持正常点的条件下做单调拟合，组间线性插值方差。`0 mm → 2 cm` 为工程端点，低残差区以方差线性连接至第一个实测节点。

末两个实测节点的方差斜率继续外推到 0.04 m²。达到 20 cm 上限的残差为水平 **433.206 mm**、垂直 **306.546 mm**。这是单次动捕飞行的浅斜率外推，实测残差范围约 2.18–8.11 mm，高端需要更多数据验证。动捕时间已按帧序近似重建为 100 Hz。时间分段验证中水平曲线与固定正常方差相近，垂直略有改善。

| 输入残差 RMS mm | 水平标准差 cm | 垂直标准差 cm |
|---:|---:|---:|
| 0 | 2.00 | 2.00 |
| 10 | 2.94 | 3.09 |
| 20 | 4.23 | 4.76 |
| 50 | 6.76 | 7.89 |
| 100 | 9.59 | 11.32 |

```python
from odom_variance_bridge.consistency_table import position_variances_m2

# 输入是同一完整 1 秒内的水平/垂直 RMS，单位 mm。
# 每帧位移残差先按实际时长折算为 100 ms。
rx, ry, rz = position_variances_m2(horizontal_rms_mm=10., vertical_rms_mm=10.)
```

上游拥有真实雷达边界时，可以用这一接口处理逐雷达帧积分得到的 RMS。当前通用 ROS 1 节点按里程计时间戳切约 100 ms 窗口，无法仅从 Odometry 消息识别真实雷达更新事件。使用原始 RMS 的模式独立于在线基准学习，速度也不参与调整基准。

```text
带真实线速度的里程计  →  odom_in  →  本节点  →  odom_out  →  现有飞控桥接
定点、落地、故障状态  →  flight_state
里程计复位通知        →  reset_in
                                      └────→  ~diagnostics
```

## 在上位机编译

```bash
source /opt/ros/noetic/setup.bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/channgan/odom-variance-bridge.git odom_variance_bridge
cd ~/catkin_ws
rosdep install --from-paths src/odom_variance_bridge --ignore-src -r -y
catkin_make
source devel/setup.bash
```

此仓库已公开，可直接使用上面的 HTTPS 地址克隆。

首次接入先检查系数和消息是否正常转发：

```bash
rosrun odom_variance_bridge odom_variance_bridge \
  _profile:=fastlio-airframe01-extrinsics-v1 \
  odom_in:=/fastlio/propagated_odom \
  odom_out:=/odometry/variance_preview \
  flight_state:=/odometry/flight_state \
  reset_in:=/odometry/reset
```

上述话题名是接线示例。替换为上位机里的实际话题。默认只转发里程计并输出诊断。确认坐标、时戳、速度和状态后，再让现有 MAVROS 或其他桥接订阅 `odom_out`。飞控桥接的坐标转换仍由原有链路做。

## 接口

| 方向 | 话题 | 类型 | 约定 |
|---|---|---|---|
| 输入 | `odom_in` | `nav_msgs/Odometry` | pose 在 `header.frame_id`，线速度在 `child_frame_id`。四元数把 child 系转到 pose 系。两帧名均须填写，时间戳用原始测量时间。 |
| 输出 | `odom_out` | `nav_msgs/Odometry` | 保留原来的时间戳、姿态、位置与速度。显式启用映射后，更新 pose covariance 的位置部分。 |
| 输入 | `flight_state` | `std_msgs/String` | 由上位机现有状态模块发送下面的 JSON。建议 5–10 Hz，默认 1.5 s 过期。 |
| 输入 | `reset_in` | `std_msgs/Empty` | 里程计复位、重定位、局部参考系原点重置时发布。 |
| 输出 | `~diagnostics` | `diagnostic_msgs/DiagnosticArray` | 检查 X/Y/Z 系数、当前基准、5 块标定进度和转发状态。 |

ROS 的 Odometry 约定见[消息定义](https://github.com/ros/common_msgs/blob/noetic-devel/nav_msgs/msg/Odometry.msg)。接 FAST-LIO 时，用实际带线速度的传播话题。原版 FAST-LIO 的 odometry 发布函数只填了位置、姿态和 pose covariance，未填 twist。[原版 FAST-LIO 发布代码](https://github.com/hku-mars/FAST_LIO/blob/main/src/laserMapping.cpp#L545-L574) 零速度也可能是真实悬停，因此本节点无法自动判断全零 twist 是否漏填。

状态心跳的 JSON **内容示例**：

```json
{"flight_id":"boot42-arm03","armed":true,"landed":false,"stable":true,"healthy":true}
```

- `flight_id` 是这一架次的唯一标识。桥接进程重启后继续发送同一个值，下一次解锁用新值。
- `stable` 由上游判定。建议同时要求处于定点、低运动、摇杆低输入和里程计状态有效。悬停、健康和落地字段须从真实状态取得。
- `healthy=false` 表示本架次发生故障或数据失效。状态发送端应记住本架次的故障，直到下一架次才复位。
- 正常落地上锁后需继续发心跳，用同一个 `flight_id` 发 `armed=false, landed=true, healthy=true`，让节点完成保存。只有 Odometry 时仍可看一致性系数，标定和方差写入需要有效飞行状态。
- 若速度本来就在世界系，发布端应按标准转换到 child 系。复位或切换里程计来源时，同时通知节点；Odometry 没有 reset counter 字段。

## 系数和热启动

1. 用梯形积分把速度累加到目标约 100 ms，取位置增量减去积分位移。按实际窗口时长折算成每 100 ms 的等效位移残差，单位 cm。
2. 用最近完整 1 秒残差的时间加权 RMS 除以基准。没有历史基准时，**X/Y/Z 均用 1 cm 残差**。
3. 首次空中运行跳过 2 秒，在启动期 45 秒内收集 **5 个不重叠的 1 秒稳定块**。取各块 RMS 的中位数作候选。X/Y 共用水平合成基准，Z 单独标定。候选的水平下限为 0.10 cm，垂直下限为 0.02 cm。第五块完成并通过质量检查后立即原子写入候选。
4. 首次使用默认基准的架次可立即切换到新候选。有旧基准的架次在正常运行期间保持启动值。同架次重启优先恢复候选；跨架次优先用正式基准，只有还没有正式基准时才允许用匹配配置的未确认候选。
5. 正常落地上锁后确认候选。已有正式基准时，更新用 80% 旧值和 20% 候选测量值，候选与旧基准相差超过 0.5–2 倍时不自动吸收。故障、时间倒退、显式复位和空中心跳过期都会阻止本架次候选转正。断流会取消本架次学习并保持当前基准，重新积累 RMS；输出按本版质量保护处理。

建议每套飞机、里程计算法和外参组合使用不同的 `~profile`，每个 `~state_path` 只运行一个写入者。候选和正式值存在同一个 JSON 中。默认状态文件在 `~/.local/state/odom_variance_bridge/`。更换传感器、外参或速度来源时更换 profile。新进程只能读到此前已落盘的信息，因此状态提供端应保持架次 ID 和故障历史，尤其在进程意外退出后。

## 历史动捕水平与垂直固定表

[当前水平 v5 表](odom_variance_bridge/calibration/mocap_horizontal_v5.csv)将动捕水平残差 **0.12 cm = 1.2 mm** 对应到假设的 **1 cm 标准差**。v3 曾把这一锚点放在零残差处，导致 1.2 mm 残差输出约 5.23 cm 标准差；v4 修正该对应关系。v5 保留这些节点，沿最后一段的方差倍率斜率外推到 **20 cm 标准差**再封顶。

三个经验节点用小飞机的一次动捕飞行制作。前段固定时间和坐标对齐，之后的 68 个约 1 秒块按水平残差 RMS 分三组，分别有 23、23、22 块。把动捕作为位置真值，对每帧计算 `((x_lio-x_gt)²+(y_lio-y_gt)²)/2`，然后在组内直接取平均。这个均方误差包含 LIO 的位置偏移和随机波动。用每组均方误差除以中间组的均方误差，得到观测方差倍率。该表是经验调权表，已知的同航次分段验证显示残差对逐秒总误差的预测能力较弱。

| 水平残差 RMS / mm | 位置均方误差 / m² | v5 使用倍率 | 对应水平标准差 / cm |
|---:|---:|---:|---:|
| ≤ 1.200 | — | 0.010 | 1.00 |
| 3.669 | 0.000390119 | 0.817 | 9.04 |
| 4.767 | 0.000477492 | 1.000 | 10.00 |
| 5.947 | 0.000633953 | 1.328 | 11.52 |
| ≥ 15.567（外推上限） | — | 4.000 | 20.00 |

输出位置方差等于正常方差 0.01 m² 乘以查表倍率。把动捕作为参考时，其对应的最低输出标准差人为设为 1 cm，方差为 0.0001 m²。该数值表达工程上采用的最小观测不确定度，动捕本身的实际误差方差仍未知。水平残差小于等于 1.2 mm 时保持这个下限，从 1.2 到 3.669 mm 之间对方差倍率作线性插值。1.2 mm 这一行是用户指定的参考锚点，不是新测得的 LIO 校准组。PX4 v1.17 的 `EKF2_EVP_NOISE` 默认是 10 cm，参数允许的最小值是 1 cm。位置标准差降到 1 cm 时，飞控会更加信任外部位置数据。若飞控仍以默认 10 cm 作为消息噪声下限，消息中更低的方差仍会按该下限处理。[PX4 参数参考](https://docs.px4.io/v1.17/en/advanced_config/parameter_reference#EKF2_EVP_NOISE)

[当前垂直 v2 表](odom_variance_bridge/calibration/mocap_vertical_v2.csv)使用同一批 68 个块，独立按垂直残差排序分组。参考锚点是 **0.02 cm = 0.2 mm → 1 cm 标准差**，低于此残差同样保持 1 cm 下限。v2 保留 v1 的经验节点，沿最后一段的方差倍率斜率外推到 20 cm 标准差再封顶。

| 垂直残差 RMS / mm | 原始位置均方误差 / m² | 单调拟合后 / m² | 方差倍率 | 对应垂直标准差 / cm |
|---:|---:|---:|---:|---:|
| ≤ 0.200 | — | — | 0.010 | 1.00 |
| 2.981 | 0.000316644 | 0.000311774 | 1.000 | 10.00 |
| 4.154 | 0.000306964 | 0.000311774 | 1.000 | 10.00 |
| 6.195 | 0.000460625 | 0.000460625 | 1.477 | 12.15 |
| ≥ 16.978（外推上限） | — | — | 4.000 | 20.00 |

垂直每组直接计算 `mean((z_lio-z_gt)^2)`，没有减去均值或动捕噪声。前三组分别含 244、247、233 帧，前两组原始 MSE 轻微倒序，因此按帧数加权合并为同一平台，避免残差增大时方差反而降低。拟合后的中间组归一化为倍率 1，即 10 cm 标准差。此处理是经验曲线的单调约束，不表示验证出了严格的概率模型。水平、垂直固定参考锚点与前述在线学习的稳定块基准分开，学习后的基准不移动查表刻度。

输入为实际雷达校正帧间残差的最近 1 秒 RMS。每帧用相邻两次校正后的位置增量减去传播速度的梯形积分，最后速度点取校正前值，按实际窗口时长折算为每 100 ms 的位移残差。水平 RMS 是 X 和 Y 的 RMS 平方平均后开方，以毫米输入。该表直接使用毫米值，所以在线稳定块更新基准时，查表的输入刻度也固定。

```python
from odom_variance_bridge.mocap_table import position_variances_m2

# 输入都是最近 1 秒的等效 100 ms 残差 RMS，单位 mm。
# 输出 (X, Y, Z) 位置方差，单位 m²；X/Y 共用水平每轴均方值。
variances = position_variances_m2(horizontal_rms_mm=1.2, vertical_rms_mm=0.2)
assert variances == (0.0001, 0.0001, 0.0001)  # 三轴标准差都是 1 cm

variances = position_variances_m2(horizontal_rms_mm=5.36, vertical_rms_mm=5.0)
variances = position_variances_m2(horizontal_rms_mm=50, vertical_rms_mm=50)
assert variances == (0.04, 0.04, 0.04)  # 三轴标准差都是 20 cm，已封顶
```

倍率在相邻节点之间线性插值；超过最后一个经验节点后，保持最后两个经验节点之间的倍率斜率继续增加。公式为 `M(r) = min(4, M_last + slope * (r - r_last))`，其中水平末段斜率约为 `0.2777891284204172 / mm`，垂直约为 `0.2339329742739435 / mm`。20 cm 标准差对应 `M=4`、方差 `0.04 m²`，精确封顶残差分别为 **15.566616705046513 mm** 和 **16.978094112757653 mm**。CSV 中新增终点标为 `extrapolated_cap`；外推只延长倍率曲线，没有新增实测校准数据。标准差仍由 `10*sqrt(M)` 得到，没有直接对标准差作线性外推。

经验节点是各残差分组的中位数，而非该批样本的最大残差。用于制表的 68 个块覆盖水平 **2.243–7.896 mm**、垂直 **2.034–8.115 mm**。20 cm 上限是当前工程配置，不能作为实测定位误差或经过独立验证的置信区间。

单轴接口为 `horizontal_variance_multiplier()` 和 `vertical_variance_multiplier()`，返回相对于正常方差 0.01 m² 的倍率。合并接口可通过 `horizontal_version`（默认 `v5`）和 `vertical_version`（默认 `v2`）独立选表。水平 `v1`–`v4`、垂直 `v1` 保留原有插值和封顶行为，可用于重现旧回放。

当前 ROS 1 节点的时间窗由里程计时间戳生成，固定表通过上述 Python 接口单独调用，由上游提供雷达帧对齐的 RMS；节点仍使用下面的旧映射，尚未自动接入固定表。后续重新标定时另存版本。

## 显式配置方差后再写入

动捕基准用于归一化一致性残差。启用方差写入前，应先用正常 FAST-LIO 日志验证残差系数的量级。节点当前的映射以系数 1 为标准差锚点，冷启动换用动捕基准后，正常 FAST-LIO 的系数也可能显著大于 1。

上述固定表已采用 **1–20 cm** 标准差范围。当前 ROS 节点仍使用独立的旧 `NoiseMapping`，尚未自动采用固定表；该映射不预设上下限，实际启用时仍需显式设定三个参数：

| 参数 | 单位 | 作用 |
|---|---|---|
| `~min_std_m` | m | 系数 0 对应的最小位置标准差 |
| `~max_std_m` | m | 达到上限系数时的位置标准差 |
| `~full_scale_ratio` | 无量纲 | 触及上限的残差系数，须大于 1 |
| `~normal_std_m` | m | 系数 1 的位置标准差，默认 0.10 |
| `~apply_covariance` | bool | 默认为 false。正常时在有效系数及新鲜、健康的空中状态下应用；已知空中故障时应用保护下限 |
| `~inflate_only` | bool | 默认为 true，只把原位置方差往上调；设为 false 才允许降低 |

两段线性插值得到标准差，再平方得到方差。对已有协方差矩阵，默认只增加位置对角元素。显式允许降低时，对关联元素做一致的缩放。速度和姿态方差的对角值保持原样。PX4 是否采纳消息方差还取决于 `EKF2_EV_NOISE_MD`，以及 `EKF2_EVP_NOISE` 的下限。[PX4 参数参考](https://docs.px4.io/v1.17/en/advanced_config/parameter_reference#EKF2_EV_NOISE_MD)

RMS 是同一个里程计的位置与速度之间的一致性指标。位置与速度共同漂移时系数仍可能偏低。接实机前先确认输出位置和速度属于同一时刻，并用正常和异常日志验证预期范围。

## Python 接口与测试

`odom_variance_bridge.core` 独立于 ROS，只依赖 Python 标准库。可直接调用 `Estimator.process(Sample, FlightState)`，用 `Estimate.ratio` 取三轴系数；用 `Estimator.update_flight` 接收独立于里程计的状态变化、用 `Estimator.reset()` 断开时间序列。具体数据结构见 [core.py](odom_variance_bridge/core.py)。包根目录运行：

```bash
python3 -m unittest discover -s tests -v
```
## ROS2 发布与离线日志共用 fixed_ratio 内核

每条连续里程计流各创建一个 `PositionConsistency`。输入是测量时间戳（ns）、定位重置计数、同一原点的位置（m）与速度（m/s）。`update_world` 接受世界系速度；`update_body` 接受机体系速度和机体到世界的四元数（wxyz）。C++ 和 Python 接口都返回同一个结果类型的三个字段。

| 字段 | 含义 |
| --- | --- |
| `residual_cm` | 最近完成窗口的位置增量减速度梯形积分，有符号，归一到 100 ms，单位 cm |
| `residual_rms_cm` | 最近 1 s 的逐轴残差 RMS，按时间加权，单位 cm |
| `position_variance_m2` | 使用 fixed_ratio 从上述 RMS 映射得到的逐轴位置方差，单位 m² |

三个向量均按输入世界坐标系的 XYZ 排列。新窗口完成前沿用上一结果。第一次约 100 ms 后有残差，覆盖 1 s 后有 RMS 和方差。预热时缺失字段为 C++ 的 std::nullopt 或 Python 的 None。时间跳变、断流和定位重置会重新预热。

C++ 包含 `<odom_variance_bridge/position_consistency.hpp>`，使用 `lio_output::PositionConsistency`。Python 示例对一条日志流持续调用同一实例：

```python
from odom_consistency import PositionConsistency

model = PositionConsistency()
for sample in samples:
    result = model.update_body(sample.timestamp_ns, sample.reset_counter,
                               sample.position_m, sample.q_wxyz, sample.velocity_body_m_s)
    if result.residual_rms_cm is not None:
        analyze(result.residual_rms_cm)
```

算法的唯一 C++ 实现在 `include/odom_variance_bridge/position_consistency.hpp`，`bindings/` 将该实现暴露给 Python。日志端可以只取残差。ROS2 工作空间构建 LIO 时同时构建插件；独立日志工程可安装 Eigen3、Python 开发头文件、NumPy、pybind11 后执行：

```bash
cmake -S bindings -B build/bindings
cmake --build build/bindings
export PYTHONPATH="$PWD/build/bindings${PYTHONPATH:+:$PYTHONPATH}"
```

实时和日志复算均可调用 `result.exceeds_residual_limit()` 检查最近完成窗口。任一轴的绝对残差严格大于默认的 50 cm 时返回真，恰好 50 cm 或尚无完整窗口时返回假。可传入其他正的有限门限（cm）。结果在两次窗口更新之间保持；按窗口记录事件时，用 C++ 的 `model.residual_stamp_ns()` 或 Python 的 `model.residual_stamp_ns` 与当前样本纳秒时间比较。该逐轴检查供既有诊断使用。接入里程计质量保护时，飞控动作见[飞控固件需要支持的功能](#飞控固件需要支持的功能)。

两个部署使用同一 Git 提交，修改后重建各自的二进制。仓库中原有的 ROS1 Python 节点仍使用它的 ROS1 实现。
