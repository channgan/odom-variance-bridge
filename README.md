# 里程计一致性检测与位置方差估计 · ROS 2

本库供上位机的里程计发布节点调用。输入同一时刻、同一物理点的位置和速度，把窗口内的位置增量减去速度积分，得到三维残差。发布端一次更新可以读取两个结果。

| 结果 | 用途 | 发布端怎样使用 |
|---|---|---|
| `result.position_variance_m2` | 用固定 **1 cm** 基准估算 X、Y、Z 三轴位置观测方差 | 取监控器本帧 `update_world()` 或 `update_body()` 的返回值；有方差时可写入对应的位置方差字段。预热期间保留发布端原值。 |
| `monitor.quality()` | 检测连续的位置与速度不一致 | 每帧写入里程计质量字段。满足空中故障条件后持续发 `-1`，由飞控按参数处理。 |

位置和速度若一起慢漂，两者仍可能相互一致。残差只反映内部一致性。

## 默认的 1 cm 残差外推

每轴独立计算。用最近完整 1 秒的等效 100 ms 残差 RMS 除以固定的 1 cm 得到系数。系数为 0、1、3 时，对应的位置标准差为 1、10、20 cm；区间内线性插值，超过 3 时保持 20 cm。输出为标准差的平方，单位 m²。例如，某轴残差 RMS 为 1 cm 时，该轴输出 0.01 m²。首次积累满有效的 1 秒窗口才有方差可读。

故障判定单独比较每个窗口**实际三维残差长度**，门槛为 **8 cm**。两项输出使用不同的时间尺度，发布端可分别读取。

## 分支入口

| 用途 | Gitea 分支 | GitHub 分支 |
|---|---|---|
| ROS 1 接入 | `ros1` | [main](https://github.com/channgan/odom-variance-bridge/tree/main) |
| ROS 2 接入 | `ros2` | [ros2-fixed-ratio-cpp](https://github.com/channgan/odom-variance-bridge/tree/ros2-fixed-ratio-cpp) |
| 动捕标定查表、在线基准学习、历史方差桥与算法对比 | `variance-dev` | [variance-dev](https://github.com/channgan/odom-variance-bridge/tree/variance-dev) |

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
        const auto result = monitor.update_body(rclcpp::Time(odom.header.stamp).nanoseconds(),
                            out.reset_counter, {p.x, p.y, p.z}, {q.w, q.x, q.y, q.z},
                            {v.x, v.y, v.z}, airborne_armed, lidar_corrected);
        if (result.position_variance_m2) {
            for (int axis = 0; axis < 3; ++axis)
                out.position_variance[axis] = (*result.position_variance_m2)[axis];
        }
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
