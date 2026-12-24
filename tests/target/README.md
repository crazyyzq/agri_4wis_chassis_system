# CPU0 遥控、CAN2 和 CAN3 离线回放

这些脚本在主机上运行 RISC-V 固件，不打开串口、CAN 分析仪或 J-Link。使用带调试信息和本地符号的 `whole_vehicle_motion` 构建，Python 依赖为 `unicorn`、`pyelftools`。不要用 `python -O`，它会跳过断言。

```powershell
$elf = 'tmp/cmake_cpu0/output/demo.elf'  # 换成待验的整车 Debug ELF
python -B tests/target/remote_motion_replay.py $elf
python -B tests/target/remote_rearm_replay.py $elf
python -B tests/target/canopen_emcy_replay.py $elf --stroke-20
python -B tests/target/lift_startup_replay.py $elf
python -B tests/target/lift_soft_stop_replay.py $elf
```

第一条命令也可在 ELF 后追加场景名，例如 `brief intermittent timeout partial_stop held_D restart`。通过 DWARF 定位结构体，执行固件的遥控、仲裁、安全、设备及 CANopen 队列代码；启动、硬件收发、节点反馈和任务时序由测试提供。第二条单独检查静止确认与重新授权。

第四条专测抬升起步和中断。它执行 ELF 内的状态机和 SDO 排队代码，模拟 NMT 发送结果、SDO 应答、FIFO 完成与 TPDO；覆盖回中再推、晚使能、错误模式、静止点漂移、触发后缺帧、队列忙、无进展与空缓存判别。启动前另测 `6041=1670` 仍有电流、零电流但 `1002` 的 bit14/15 不全、读回超时以及回中取消。这些测试不会验证实际抱闸、驱动器固件对命令的接受或机械平顺性。

第五条专测回中柔停：低速不同起点、余程不足、反向、零速反馈去重、抢占、故障、缺帧、队列忙和超时。第三条另测双向满速、滞后 0/3/5 个点的理想位置反馈。核对减速点单向递减、无旧终点重放、每组四轴加一次 SYNC、两个独立零速周期后发失能。实测时另记 CH2 回中、首个减速点、速度归零、同步失能和机械静止时间；不要把“发出失能”当成“已经停稳”。

实车应分别保留伸出及回收的成功/异常启动记录，同步采集 COM9 与 CAN3：`309–30C`、`409–40C`、`080`、`189–18C`、`289–28C`、`089–08C`、SDO 及 NMT。核对失能至各轴电流消失的时间、四轴本轮 `1002:00` 应答、首次速度反向、使能反馈、触发边和首个运动点。异常拒绝期间不得下发切换使能或触发运动命令。

第三条检查 20 mm/s、加速 5 mm/s²、到端减速 5 mm/s² 的变地隙双向全程、短行程、接近三角形/梯形分界的换速，以及四轴 0x6081、0x6083、0x6084 配置队列。用延迟的理想反馈核对 20 ms 成组节拍、最大步长、终点失能，另测回中、换向、通信中断和故障。加 `--capture <can.csv>` 可回放指定的 2026-12-17 CAN3 现场记录。历史 6 mm/s、10 mm/s 和 25 mm/s（加速 10 mm/s²）固件分别用 `--stroke-6`、`--stroke-10` 和 `--stroke-25`。这些测试没有模拟机械负载。

## 行走与换向

- `illegal_throttle`、`illegal_steering`：原始 2047/0 不得被限幅为有效动作；单帧不急停，持续坏帧不能为旧指令续期。
- `held_power`：CH4 保持高位跨过急停或只经过过渡区不能上电，真实回中后新手势可用。
- `single_pole`、`single_pole_missing`：仅有一侧接触器短暂闭合，检查失能状态下恢复八轴反馈和缺轴联锁。
- `lift_no_key`、`lift_estop`、`lift_hv`、`lift_hv_before_preload`、`lift_hv_preload`：分别模拟未授权、运行中急停、运行中掉高压、固定 4000 ms 在预装前掉高压和首组静止点发出后掉高压。检查四轴失能、不重复旧指令、真实回中后可再次启动。
- `lift_neutral`、`lift_neutral_estop`：从模拟 SBUS 经过仲裁、安全、命令快照直到 CAN3 队列。核对正常回中点流递减；CH13 仍经过现有 80 ms 去抖，急停锁存当拍必须覆盖柔停并发出四轴失能组。
- `track_rearm`、`suspension_rearm`：检查急停前后的轮距预转向、辅助、泵阀目标和重新授权，不模拟实际液压动作。

- `powered_preop`、`powered_silent`、`powered_missing`：模拟接触器已闭合而急停尚未解除，驱动器只有收到逐节点 NMT、完整失能组及 SYNC 后才返回反馈。检查有预操作心跳、错过启动帧以及 Node4 缺失三种场景；恢复通信不能单独授权运动。

- `moving_to_park`、`direct_reverse`、`stationary_reverse`：带油门进 P、运动中直接换向、停车后跨档及短暂经过中位。检查原方向零目标和四轮减速，拒绝后保持 D/R 不能自动恢复；有效 P、零速且收油后能再次入档。

- `speed_envelope`：检查正、反阿克曼 D 档直行和左右满舵目标、回收油门时的四轮比例，以及 P、R、自转、蟹行和自动控制范围。
- `full_throttle_release`：D 档零油门起步、满油门、收油至零。核对 Node1–4 的 `0x60FF` 符号、峰值 5,000,000、斜坡和首次减速时刻。回放时间只反映指令，不代表制动距离。
- 实车使用前，在隔离台架核对 `0x201–204` 指令与 `0x181–184` 实际转速、报警和制动行为。先确认低速收油、急停、失联及防意外重启；未验证此前松油门仍保持原速度的故障已消除前，不进入满速行驶测试。

## 摇杆不动，转向停在目标之前

- `steer_one_lost`、`steer_loss_reverse`：末端观察时丢一帧，恢复后重新确认静止，目标仍有效时有且仅有一次补发，反打时不得重放。

- `steer_missed`：松开 CH1 回中，Node6 模拟停在 −40,000 count，状态字报告完成。检查只多出一组完整的四轴绝对位置报文；`steer_persistent` 模拟补发后仍未到位，不能无限重试。
- `nonzero_5` 到 `nonzero_8`：分别让一轮漏掉非零目标，核对四轮各自的绝对目标、补发次数和节点掩码。
- `steer_moving`、`steer_early_arrival`、`steer_old_sample`、`steer_reverse`、`steer_emcy` 等验证反例。程序不能把一个缓存位置算成多份证据，也不能在到过目标、反打或故障后再补旧角度。
- 台架对照 `0x305–308` 的 `2F → SYNC → 3F → SYNC`、`0x185–188` 位置/速度和 `0x285–288` 故障/状态/电流。若 `0x288` 从未收到，单独核对 Node8 的 `6041` 读回；该读回不含电流。保存时间戳和串口 `steer_retry`。补发记录不代表实轮恢复。

## 判断实际故障需要的证据

1. 对齐接收机原始帧、最后好帧时间、CH1/CH3、`traction_q`、`estop`、`cmd_stale`、CAN2 原始收发时间。区分接收机一直发旧值、控制任务失去更新、总线未送达与驱动器未执行。
2. 确认普通丢帧恢复后新油门能及时接管；持续失联或急停后，检查行走 `0x201–204` 零速失能、转向 `0x305–308` 无触发失能和随后的 `0x080`。电流辅助或找零期间还要检查原模式对应的清零帧。中断的组不能只补一个 SYNC。
3. 检查停止后的八轴状态、实际速度、`stop/wait` 及实物制动。确认保持 D 或缺轴时不会自行恢复，重新授权后先以零牵引同步，再响应新指令。详见[遥控说明](../../doc/ECU/遥控操作逻辑说明书.md)。

离线通过不代表驱动收到报文、抱闸锁止或实车制动距离合格。总线中断或 CPU 停止执行时，软件不能保证停车报文送达。恢复使用前应在隔离台架独立验证驱动侧通信看门狗、断电及制动行为，不能在行驶中复现失控。
