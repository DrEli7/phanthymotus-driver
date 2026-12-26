# Q5 底盘速度伺服 · loco_servo

在画布搜索“Q5 底盘速度伺服”或 `loco_servo`，用 Navi 的单路速度输出控制差速底盘。定时前进、后退或转向仍用 `base_drive`。两张卡共用一个原厂发布器，不能同时控制底盘。

## 先空跑

1. 把目标识别和深度等观测按 Navi 的输入要求接好。将 Navi 的底盘速度输出（端口 0，`control/velocity`）直接接到本卡唯一输入，默认话题为 `/actucore/navi/cmd`。不要接头部输出或并联另一条速度线。Q5 原有 `odom` 卡的 `data/json` 输出不符合 Navi 的可选 `state/odom` 格式，勿混接。
2. 打开本卡齿轮，保持“空跑”开启。需要只查转向时可在停止状态勾选“仅转向”。保存后运行画布。新镜像和未包含本卡的旧配置均默认注册、空跑，显式 `plugins.loco_servo.enabled: false` 会关闭本卡。启动容器不会自行订阅速度或运行伺服。
3. 容器在 Fast DDS 域 42 建立订阅。查看 `info`，确认 `state=running`、`dry_run=true`，并在 `topic_in` 核对唯一接线。Navi 发出有效非零帧后，`simulated` 增长，`published` 保持 0。查看 `last` 的序号、前后速度和转速，确认转向时前后轴归零、直行时转向轴归零、全零时两轴归零。`last.sink_verdict` 是协议校验结果，最终写入结果看 `last.verdict`、`published`、`reason`、`fault` 和反馈。
4. 暂停会关闭订阅，恢复会创建新订阅并拒绝恢复前的帧。停止成功后恢复空跑。停稳未知时保持底盘占用，查看 `reason`、`last_feedback` 和 `awaiting_stop_feedback`，在安全条件恢复后用停止操作重新核验。若 `fault` 非空，停止试验并请现场人员处置，本卡不提供解除故障的动作。

## 实发前须核实的条件

随包配置 `allow_live: false`。仓库的 URDF 引用了外部 STL 网格，无法据此确定整车包络。缺现场标定时不声明车身尺寸或速度死区，Navi 可能提示使用默认宽度，结果只能用于空跑。空跑采用一秒升至上限的软件限步。真实底盘的安全限步、静止噪声和外廓需独立测量。

在获得授权、完成工程核实后，将以下参数写入部署配置 `CONFIG_PATH` 指定文件（默认包内 `config.yaml`）的 `plugins.loco_servo.calibration`。配置在驱动启动时读取。必须预先随镜像或已核准的配置挂载交付，勿在现场进容器补依赖或手工发布状态。

| 键 | 核实依据 |
| --- | --- |
| `half_width_m`、`half_length_m` | 相对 `base_link` 的最大横向、纵向占用半径，单位米。覆盖允许姿态、双臂和负载，取左右、前后较大值。转动包络按两者的斜边计算。URDF 悬挂和雷达原点只能排除明显偏小的输入。 |
| `controller_node`、`teleop_idle` | 现场确认的底盘控制器 ROS 节点全名，以及 `/teleop_state` 明确表示未被人工接管的完整字符串。 |
| `step_vx_mps`、`step_wz_radps` | 每个 10 Hz 控制周期允许改变的前后速度（m/s）和转速（rad/s），须为正并低于各轴速度上限。 |
| `still_vx_mps`、`still_vy_mps`、`still_wz_radps` | 三轴静止绝对值上限，不得为负或达到对应限步。行驶中横向仍按静止限值检查。 |
| `pose_rad` | 每个关节填写经核实的 `[下限, 上限]` 弧度范围，不能超出 URDF。包括 `ankle_joint`、`knee_joint`、`hip_joint`、`waist_yaw_joint` 以及左右肩俯仰、肩侧摆、上臂旋转、肘俯仰、肘旋转、腕俯仰、腕旋转，完整键名见 [servo_guard.py](servo_guard.py) 的 `POSE`。 |

只有部署已明确允许实发（`enabled: true` 且 `allow_live: true`）、原有 `base_drive`、`odom`、`teleop_state` 均可用，现场确认安全且获动作授权后，才可在本卡停止时通过齿轮关闭空跑并重新启动。禁止在测试中关闭 FSM 检查。启动、每次发送非零速度之前和运动期间都会核对以下反馈。

- 复用原厂通道 CycloneDDS 域 211 的 `/wr1_base_drive_controller/cmd_vel`，发送空坐标系名、时间戳为零的 `TwistStamped`。确认单一发布器和经核实的控制器订阅。控制权与 `base_drive` 互斥，手动取消会请求伺服暂停。
- 核对 `/motion_manager/get_state` 的 active、`/xbot_state` 的 READY 或 ACTIVE，以及新鲜的 `/joint_states`、`/battery_state` 和 `/teleop_state`。要求电池在位、明确处于放电供电状态、电量高于本驱动低电提醒线 30%。按 Q5 已有的百分数读数处理，不猜测小数比例。未知充电状态会拒绝。
- 底盘速度读取 `/wr1_base_drive_controller/odom` 的 `twist.twist.linear.x`、`linear.y`、`angular.z`，依次为前后、横向和偏航。须为 `base_link` 下的有效读数，并核对位姿、采样时间、接收时间和发布源数量。动作前要求静止。零速写出后须有更新的停稳样本才能再运动或移交。各轴值、单位、阈值及采样年龄见 `last_feedback`，缺项显示未知。定位目标与障碍物仍由 Navi 上游核实。
- 里程计、关节和遥操作检查窗口为 500 ms，状态机和电池为 5 s，生命周期服务按查询发起时间限 2 s。各来源必须时钟一致。缺失、无效、过期、冲突或超限均拒绝。不会自动激活、复位、调整姿态或解除急停。

## 协议与停止

只接收 `mcp__actucore__navi` 的 `motus.control/1` 六维 `twist`，仅允许前后 `vx` 与偏航 `wz`。显式坐标系须为 `base_link`，拒绝夹爪字段或观测时间晚于生成时间的帧。限速取既有部署上限和 0.50 m/s、45°/s 两者中的较小值，接口角速度始终用 rad/s。先检查原始值，再由 `common.control.ControlSink` 校验时间、序号并限步。指定轴归零绕过限步。10 Hz 时 Core 通常协商 200 ms 有效期，看门狗为 300 ms，观测上限 500 ms，以最早到期者为准。运行进程和发布进程分别检查时限。上一帧到期时，即使新帧已经到达，或正在查反馈或排队，也须先停车。发布进程只重复零速，不循环重发旧非零速度。

写入回执只能证明本地 ROS 发布调用返回。失联或反馈异常时请求零速并暂停，写入失败时锁止两张卡。20 ms 是接收轮询等待时间，不能据此推算实际停车耗时或制动距离。当前仅有离线验证，未完成 Q5 实机、原厂控制器反馈和停稳测试。
