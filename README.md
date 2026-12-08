# 里程计一致性检测与位置方差估计 · ROS 1

本库供上位机的里程计发布节点调用。输入同一时刻、同一物理点的位置和速度，把窗口内的位置增量减去速度积分，得到三维残差。发布端一次更新可以读取两个结果。

| 结果 | 用途 | 发布端怎样使用 |
|---|---|---|
| `result.position_variance_m2` | 用固定 **1 cm** 基准估算 X、Y、Z 三轴位置观测方差 | 取监控器本帧 `update_world()` 或 `update_body()` 的返回值；有方差时可写入对应的位置方差字段。预热期间保留发布端原值。 |
| `monitor.quality()` | 检测连续的位置与速度不一致 | 每帧写入里程计质量字段。满足空中故障条件后持续发 `-1`，由飞控按参数处理。 |

位置和速度若一起慢漂，两者仍可能相互一致。残差只反映内部一致性。

## 默认的 1 cm 残差外推

每轴独立计算。用最近完整 1 秒的等效 100 ms 残差 RMS 除以固定的 1 cm 得到系数。系数为 0、1、3 时，对应的位置标准差为 1、10、20 cm；区间内线性插值，超过 3 时保持 20 cm。输出为标准差的平方，单位 m²。例如，某轴残差 RMS 为 1 cm 时，该轴输出 0.01 m²。首次积累满有效的 1 秒窗口才有方差可读。

故障判定单独比较每个窗口**实际三维残差长度**，门槛为 **8 cm**。两项输出使用不同的时间尺度，发布端可分别读取。

## ROS 1 读取残差并发布质量

在已加载 ROS 1 Noetic 的终端中，从已有 catkin 工作空间的根目录执行

```bash
git clone --branch ros1 https://github.com/channgan/odom-variance-bridge.git src/odom_variance_bridge
catkin_make
source devel/setup.bash
```

本包通过 catkin 导出 C++17 头文件。在发布节点的包中声明对 `odom_variance_bridge` 的依赖，并在 CMake 的 `find_package(catkin REQUIRED COMPONENTS ...)` 中加入该包，给发布目标启用 `cxx_std_17` 和 `${catkin_INCLUDE_DIRS}`。

普通 `nav_msgs/Odometry` 和协方差转发话题均没有 `quality` 字段。使用 MAVLink 的发布端可在构造原有 `ODOMETRY` 消息时调用以下代码，然后用 MAVLink 2 编码并发送这条消息。每条流保留一个监控器，传入已经填好位姿、速度及重置计数的 `out`。

```cpp
#include <mavlink/v2.0/common/mavlink.h>
#include <odom_variance_bridge/ros1_odometry_quality.hpp>

void fill_quality(lio_output::FlightResidualMonitor& monitor,
                  const nav_msgs::Odometry& odom, bool gate_valid,
                  bool airborne_armed, bool measurement_corrected, mavlink_odometry_t& out)
{
    out.quality = odom_variance_bridge::read_odometry_quality(
        monitor, odom, out.reset_counter, gate_valid, airborne_armed, measurement_corrected);
}
```

- 使用采样时间 `header.stamp`、世界系位置 `pose.pose.position`、机体到世界的姿态和机体系速度 `twist.twist.linear`。位置与速度须属于同一物理点。已转换成同一世界坐标系的速度可直接传给 `monitor.update_world()`。
- `gate_valid` 表示飞控状态新鲜有效且 Kill 未接通，`airborne_armed` 表示已解锁并在空中。实际测量校正传 `measurement_corrected=true`，纯预测传 `false`。校正标志及重置计数来自估计器。坐标系、数据源或门控切换时，在下一帧前调用 `monitor.interrupt()`。
- 配套飞控使用默认 `EKF2_EV_QMIN=0`。故障前保持原有逐帧质量输出：未知为 `0`，经完整测量校正的连续健康窗口确认后为 `1`。在空中连续至少两个窗口的三维残差均严格大于 8 cm、实际覆盖至少 200 ms 时确认故障。本监控实例随后每帧都发 `-1`，包括残差恢复正常、落地、定位重置或数据中断后的有效帧。监控器按实例锁存故障，重新启动发布节点会创建新实例。
- 遍历 `monitor.completed_windows()` 可读取每个实际窗口的 `start_ns`、`end_ns` 和 `residual_m`。

## 配套 PX4 固件

通过 MAVLink 2 发送带符号的 `ODOMETRY.quality`。配套固件在 `EKF2_EV_QMIN=0` 时也会拒绝 `-1` 观测。将 `COM_EXT_ODOM_ACT` 设为所需的多旋翼故障响应。

| 值 | 响应 |
|---|---|
| 0 | 关闭专用动作，保留定位丢失保护 |
| 1 | 报告专用告警 |
| 2 | 有有效手动输入时切定高，否则受控下降 |
| 3 | 受控下降 |

切模还要求已解锁、当前模式依赖失效的外部水平定位，且没有正在融合的健康独立水平定位源。
