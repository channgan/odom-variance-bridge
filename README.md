# Odom Variance Bridge · ROS 1

把外部里程计同一消息里的位置增量和速度积分做比较，输出短时一致性系数。可选地把系数转换为位置观测方差，再将 `nav_msgs/Odometry` 转发给现有飞控桥接。面向 ROS 1 Noetic / Python 3.8+。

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

私有仓库需要上位机上的 GitHub 账号或 SSH 密钥有读取权限。已配置 SSH 时，可把克隆 URL 换成 `git@github.com:channgan/odom-variance-bridge.git`。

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
| 输出 | `~diagnostics` | `diagnostic_msgs/DiagnosticArray` | 检查 X/Y/Z 系数、当前基准、3 块标定进度和转发状态。 |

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
2. 用最近完整 1 秒残差的时间加权 RMS 除以基准。没有历史基准时采用动捕参考值，**水平 X/Y 各用 0.12 cm，垂直 Z 用 0.02 cm**。
3. 首次空中运行跳过 2 秒，在启动期 45 秒内收集 **3 个不重叠的 1 秒稳定块**。取各块 RMS 的中位数作候选。X/Y 共用水平合成基准，Z 单独标定。候选的水平下限为 0.10 cm，垂直下限为 0.02 cm。第三块完成立即原子写入候选。
4. 首次使用默认基准的架次可立即切换到新候选。有旧基准的架次在正常运行期间保持启动值。同架次重启优先恢复候选；跨架次优先用正式基准，只有还没有正式基准时才允许用匹配配置的未确认候选。
5. 正常落地上锁后确认候选。已有正式基准时，更新用 80% 旧值和 20% 候选测量值，候选与旧基准相差超过 0.5–2 倍时不自动吸收。故障、时间倒退、显式复位和空中心跳过期都会阻止本架次候选转正。断流后重新积累 RMS。

建议每套飞机、里程计算法和外参组合使用不同的 `~profile`，每个 `~state_path` 只运行一个写入者。候选和正式值存在同一个 JSON 中。默认状态文件在 `~/.local/state/odom_variance_bridge/`。更换传感器、外参或速度来源时更换 profile。新进程只能读到此前已落盘的信息，因此状态提供端应保持架次 ID 和故障历史，尤其在进程意外退出后。

## 动捕水平固定表

[当前 v3 表](odom_variance_bridge/calibration/mocap_horizontal_v3.csv)用小飞机的一次动捕飞行制作。前段固定时间和坐标对齐，之后的 68 个约 1 秒块按水平残差 RMS 分三组，分别有 23、23、22 块。把动捕作为位置真值，对每帧计算 `((x_lio-x_gt)²+(y_lio-y_gt)²)/2`，然后在组内直接取平均。这个均方误差包含 LIO 的位置偏移和随机波动。用每组均方误差除以中间组的均方误差，得到传给 EKF 的观测方差倍率。v3 是经验调权表，已知的同航次分段验证显示残差对逐秒总误差的预测能力较弱。

| 水平残差 RMS / mm | 位置均方误差 / m² | v3 使用倍率 | 对应水平标准差 / cm |
|---:|---:|---:|---:|
| 0.000 | — | 0.010 | 1.00 |
| 3.669 | 0.000390119 | 0.817 | 9.04 |
| 4.767 | 0.000477492 | 1.000 | 10.00 |
| 5.947 | 0.000633953 | 1.328 | 11.52 |

输出位置方差等于正常方差 0.01 m² 乘以查表倍率。把动捕作为参考时，其对应的最低输出标准差人为设为 1 cm，方差为 0.0001 m²。该数值表达工程上采用的最小观测不确定度，动捕本身的实际误差方差仍未知。零残差这一行是人为设置的锚点，0 到 3.669 mm 这一段供回放试算。PX4 v1.17 的 `EKF2_EVP_NOISE` 默认是 10 cm，参数允许的最小值是 1 cm。位置标准差降到 1 cm 时，飞控会更加信任外部位置数据。若飞控仍以默认 10 cm 作为消息噪声下限，消息中更低的方差仍会按该下限处理。[PX4 参数参考](https://docs.px4.io/v1.17/en/advanced_config/parameter_reference#EKF2_EVP_NOISE)

输入为实际雷达校正帧间残差的最近 1 秒 RMS。每帧用相邻两次校正后的位置增量减去传播速度的梯形积分，最后速度点取校正前值，按实际窗口时长折算为每 100 ms 的位移残差。水平 RMS 是 X 和 Y 的 RMS 平方平均后开方，以毫米输入。该表直接使用毫米值，所以在线稳定块更新基准时，查表的输入刻度也固定。

```python
from odom_variance_bridge.mocap_table import horizontal_variance_multiplier

horizontal_variance_m2 = 0.01 * horizontal_variance_multiplier(5.36)
position_variances_m2 = (horizontal_variance_m2, horizontal_variance_m2, 0.01)
```

倍率按表线性插值。高于最高节点约 5.947 mm 时，用 1.327672 供回放。需要重现旧的中心化方差回放时，可传入 `version="v1"` 或 `version="v2"`。垂直使用正常方差 0.01 m²。当前 ROS 1 节点的时间窗由里程计时间戳生成，固定表通过上述 Python 接口单独调用，由上游提供雷达帧对齐的 RMS。后续重新标定时另存版本。

## 显式配置方差后再写入

动捕基准用于归一化一致性残差。启用方差写入前，应先用正常 FAST-LIO 日志验证残差系数的量级。节点当前的映射以系数 1 为标准差锚点，冷启动换用动捕基准后，正常 FAST-LIO 的系数也可能显著大于 1。

当前 **5–15 cm 范围还未定**。节点不预设上下限。实际启用时，由用户在回放后设定三个参数：

| 参数 | 单位 | 作用 |
|---|---|---|
| `~min_std_m` | m | 系数 0 对应的最小位置标准差 |
| `~max_std_m` | m | 达到上限系数时的位置标准差 |
| `~full_scale_ratio` | 无量纲 | 触及上限的残差系数，须大于 1 |
| `~normal_std_m` | m | 系数 1 的位置标准差，默认 0.10 |
| `~apply_covariance` | bool | 默认为 false。仅在有有效系数及新鲜、健康的空中状态时应用配置 |
| `~inflate_only` | bool | 默认为 true，只把原位置方差往上调；设为 false 才允许降低 |

两段线性插值得到标准差，再平方得到方差。对已有协方差矩阵，默认只增加位置对角元素。显式允许降低时，对关联元素做一致的缩放。速度和姿态方差的对角值保持原样。PX4 是否采纳消息方差还取决于 `EKF2_EV_NOISE_MD`，以及 `EKF2_EVP_NOISE` 的下限。[PX4 参数参考](https://docs.px4.io/v1.17/en/advanced_config/parameter_reference#EKF2_EV_NOISE_MD)

RMS 是同一个里程计的位置与速度之间的一致性指标。位置与速度共同漂移时系数仍可能偏低。接实机前先确认输出位置和速度属于同一时刻，并用正常和异常日志验证预期范围。

## Python 接口与测试

`odom_variance_bridge.core` 独立于 ROS，只依赖 Python 标准库。可直接调用 `Estimator.process(Sample, FlightState)`，用 `Estimate.ratio` 取三轴系数；用 `Estimator.update_flight` 接收独立于里程计的状态变化、用 `Estimator.reset()` 断开时间序列。具体数据结构见 [core.py](odom_variance_bridge/core.py)。包根目录运行：

```bash
python3 -m unittest discover -s tests -v
```
