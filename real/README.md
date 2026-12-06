# Real Crazyflie setup 与 baseline 数据采集

这里保存真机 logger、setup 和 calibration 计划。`sim/` 负责 simulation；本目录使用 host Python 和 Crazyradio，不需要启动 Isaac Sim。

**验证状态：** 已检查本机 cflib 0.1.34、当前 repo firmware、已有 TOC cache，并做 offline fault-injection tests。置信度高的是 API、variable/type、units 和 Python cleanup 行为。**修正版尚未连接真机验证，radio delivery、实际 landing 和飞行稳定性未知。** 测试不会初始化 CRTP driver 或访问 radio。

## 1. Hardware 与 firmware 记录

| Item | 当前约定 / 记录方式 |
|---|---|
| Control board | Crazyflie 2.1，来源：用户确认 |
| Propellers | 47-17，来源：用户确认；sim 使用 `cf2_defconfig` 的 2.1+ propeller 参数 |
| Decks | Flow deck v2，底部 PMW3901 + VL53L1X；Multi-ranger deck 顶部。称重时全部安装 |
| Radio URI | 默认 `radio://0/80/2M/E7E7E7E701`，来源：原有 `hover_test.py` 和用户提供的 setup；用实际 scan 结果核对，可通过 `--uri` 修改 |
| Firmware | 每次自动保存参数表中的 `firmware.revision0/revision1/modified` 原值；另外在 session JSON 填 release/commit、build config。repo HEAD 不等于机载 firmware commit |
| Python packages | [requirements.txt](requirements.txt) 固定了本次检查的 cflib/cfclient version；运行时再记录实际 cflib version |

机载 firmware 的 propeller selection、PID gains 和 EKF settings 需要与记录一致。logger 会选择 PID / EKF，但不会把所有 gains 恢复为 stock defaults，也不能由 TOC 自动推断所有 compile-time options。

## 2. Host setup

在 native Ubuntu host 上运行。现有 `cf_sim_dev` 没有配置 Crazyradio USB passthrough；这不是说 Docker 本身不能使用 USB。

```bash
cd ~/24774-crazyflie-sim
sudo apt-get install python3-venv libxcb-cursor0 libxcb-xinerama0
python3 -m venv real/.venv
source real/.venv/bin/activate
python -m pip install -r real/requirements.txt
```

USB permissions 按 [Bitcraze 官方说明](https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/master/installation/usb_permissions/)设置。下面只需在 host 配置一次；已有同样规则时不用重复创建：

```bash
sudo groupadd -f plugdev
sudo usermod -aG plugdev "$USER"
cat <<'EOF' | sudo tee /etc/udev/rules.d/99-bitcraze.rules
# Crazyradio
SUBSYSTEM=="usb", ATTRS{idVendor}=="1915", ATTRS{idProduct}=="7777", MODE="0664", GROUP="plugdev"
# Crazyradio bootloader
SUBSYSTEM=="usb", ATTRS{idVendor}=="1915", ATTRS{idProduct}=="0101", MODE="0664", GROUP="plugdev"
# Crazyflie USB
SUBSYSTEM=="usb", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", MODE="0664", GROUP="plugdev"
EOF
sudo udevadm control --reload-rules
sudo udevadm trigger
```

重新 login，然后重新插入 Crazyradio。在 activated venv 中运行 `cfclient`，按实际 radio address scan/connect。开始 logger 前关闭 cfclient，避免两个程序争用 radio。

来源：[cflib installation](https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/master/installation/install/)、[cfclient installation](https://www.bitcraze.io/documentation/repository/crazyflie-clients-python/master/installation/install/)。

## 3. 每次实验先填写什么

在 repo root 执行一次，然后编辑 `real/session.json`。复制示例时不要覆盖已经填好的 session：

```bash
cp -n real/session.example.json real/session.json
```

未知值保持 JSON `null`，不要填 sim 的 placeholder 充当 measurement。更换 battery、propeller、deck 或 firmware 后更新 session。

| 信息 | 如何记录 | 用途 |
|---|---|---|
| `drone_id`、`battery_id` | 给本机和每块 battery 一个固定 label | 区分 hardware 和 battery 差异 |
| `hardware` | board、propeller、decks 的实际配置 | 保证比较的是同一套 hardware |
| `mass_g`、`mass_readings_g`、`scale_resolution_g` | 装完整配置称重；建议重复 3 次，记录全部读数和秤的实际 resolution | `MASS_KG = mass_g / 1000` |
| `height_uncertainty_m` | 卷尺测量的不确定度 | 区分 ToF bias 与人工测量误差 |
| `--known-height-m` | 每个 static-height run 单独填写，量到 ToF sensor 的测距参考位置 | ToF bias/noise，不能填 commanded hover height |
| `surface`、`lighting` | 地面材质/纹理、灯光状态；有 lux measurement 才填数字 | Flow noise 与有效性依赖场景 |
| `motor_propeller_condition` | M1-M4 的检查结果、更换过哪一件、是否存在异常 vibration | 避免把损坏 motor/prop 的数据当作正常 calibration |
| `firmware_label`、`firmware_build_config` | cfclient/version 信息；已知的 git commit、47-17 selection 和配置文件 | 重现机载 algorithm/config；不能用 host repo commit 代填 |
| `external_reference` | 如有 mocap / calibrated camera，记录设备、坐标系、同步方式、文件名；没有就 null | 真正的 position/attitude error 需要独立 reference |
| `ambient_temperature_c`、`notes` | 测量了才填；记录异常、boot/稳定等待、任何手动干预 | 解释 drift 和 bias 变化 |

每次 run 自动保存：CLI arguments、UTC 时间、logger hash、host repo commit、Python/cflib version、CRTP protocol version、机载 firmware revision 字段、运行前/运行中的完整 parameter snapshot、log types/bytes、phase events、packet counts/max gaps、failure/interruption 状态。`meta.json` 会复制当次 session 内容，因此以后修改 session 不会改变旧实验。

### Flow-only NIS gate 实机对照

在 repo root 运行。装 Flow deck v2，取下 Lighthouse deck。每次从同一处地面 tape cross 起飞，朝向相同，保持地面和照明一致。四次 hover 按 OFF、ON、OFF、ON 交替。普通地面和白纸 shuttle 分开比较，每种地面各一对。所有飞行目标高度 0.6 m，无 fault injection。该 firmware 默认使用 stock PID。用每次 run 的 `parameters_active.hlqr.enable=0` 核对两组的 horizontal controller。

```bash
python3 real/log_flight.py --name gate_static_off --height 0 --duration 5 --period 20 --flow-gate 0

python3 real/log_flight.py --name gate_hover_off_1 --height 0.6 --duration 20 --period 20 --flow-gate 0 --note surface=normal_floor
python3 real/log_flight.py --name gate_hover_on_1  --height 0.6 --duration 20 --period 20 --flow-gate 2 --note surface=normal_floor
python3 real/log_flight.py --name gate_hover_off_2 --height 0.6 --duration 20 --period 20 --flow-gate 0 --note surface=normal_floor
python3 real/log_flight.py --name gate_hover_on_2  --height 0.6 --duration 20 --period 20 --flow-gate 2 --note surface=normal_floor

python3 real/log_flight.py --name gate_shuttle_off --height 0.6 --shuttle 1,3 --speed 0.3 --duration 0 --period 20 --flow-gate 0 --note surface=normal_floor
python3 real/log_flight.py --name gate_shuttle_on  --height 0.6 --shuttle 1,3 --speed 0.3 --duration 0 --period 20 --flow-gate 2 --note surface=normal_floor

# 可选，在起飞朝向前方 0.25 到 0.75 m 铺一段 matte white paper。
python3 real/log_flight.py --name gate_paper_off --height 0.6 --shuttle 1,3 --speed 0.3 --duration 0 --period 20 --flow-gate 0 --note surface=matte_paper
python3 real/log_flight.py --name gate_paper_on  --height 0.6 --shuttle 1,3 --speed 0.3 --duration 0 --period 20 --flow-gate 2 --note surface=matte_paper
```

- `--flow-gate 0` 选择 stock Flow update，`2` 选择 v2。两种都启用 `--nis`。logger 先检查 device TOC，再从设备读取 `deck.bcLighthouse4=0`、`deck.bcFlow2=1`、`motion.disable=0`。这组实验和 `--lighthouse` 互斥。
- gate 写入 RAM，独立读回 mode 后才执行飞行的 EKF reset。static check 只检查配置和 logging。每次 arm attempt 的 landing 和 stop/disarm cleanup 会先于 gate restore。查看 `meta.json → flow_gate → parameters` 的 before、requested、active_readback、after_readback。失联等情况会标记恢复失败。threshold、maxReject、recoverK 仅读取。单独使用 `--nis` 仍只观察 gate。
- flow-only hover 和 shuttle 都先测起飞位置和 yaw。geofence 检查起飞坐标系内的 onboard EKF estimate。走廊沿前进方向覆盖起点至目标，两端和左右各留 0.5 m，高度为起飞位置相对 −0.3 m 至目标高度 +0.3 m。越界后用最新可用 estimated XY 原地下降，位置过期时保持最后的 commanded XY。**Flow-only estimate 会漂移，真机可能已越过物理边界而 estimate 仍在范围内。** 现有 flight limits 为高度 0.1–1.0 m、shuttle 单程最长 1.5 m、最高 0.3 m/s、hover 最长 120 s。logger 记录 `pm.vbat`，没有起飞电压门槛。
- 上述九条命令使用 `--period 20`，每次请求 **270 个 log packets/s**。IMU、position/velocity、attitude、Flow/motors 和 NIS 各 50 Hz，status 为 20 Hz。飞行另有约 50 个上行 setpoints/s。此前 490 packets/s 时曾遇 0.3–0.5 s 的 host/radio stall。50 Hz 的 Flow 和 NIS snapshots 可能跳过中间的 EKF update。在同一 reset epoch 的有效、未饱和区间内，每轴的 rejection 数仍然准确，因为 firmware 的 cumulative counters `rejX/Y` 会累计两次 snapshot 之间的每一次 rejection。

每次飞完手填。用卷尺量起飞标记到实际落点的水平距离。现场观察是否完成、有无 abort 或人工介入、oscillation 是否持续增大。

| Run | 完成且无 abort/人工介入 (Y/N) | 落点偏移 (cm) | 起飞前电压 (V) | Oscillation 是否增大 / 其他观察 |
|---|---|---:|---:|---|
| hover OFF 1 | | | | |
| hover ON 1 | | | | |
| hover OFF 2 | | | | |
| hover ON 2 | | | | |
| normal shuttle OFF | | | | |
| normal shuttle ON | | | | |
| paper shuttle OFF | | | | |
| paper shuttle ON | | | | |

**离线分析。** 传入本轮 flight folders，在输出目录生成每个 flight 的 NIS 图，表格打印到 terminal。普通地面和纸面用 commands 中的 `surface=` 标签分组。以下命令在 repo root 执行，glob 对应上面的 run 名。

```bash
python3 real/analyze_gate.py real/data/*_gate_hover_* real/data/*_gate_shuttle_* --out gate-plots
python3 real/analyze_gate.py real/data/*_gate_paper_* --paper 0.25,0.75 --out gate-paper-plots
```

- near ground 合并 takeoff 和 landing，两者也分别列出。air 包含 settle、hover、shuttle_out/back 和两端 hold。离线 replay 的 near-ground rejection 为 502/4,450，cruise 为 2/17,681。这里用于选择观察阶段。每组报告状态等于 `0xB0` 的 Flow snapshot 数、`0x30` 占所有 Flow snapshots 的比例，以及 X 或 Y 的 NIS 严格大于 9 的 snapshot 数，一行最多计一次。log 可能多次采到旧 NIS，也可能跳过 update。
- 每轴 `rej` 的增量是实际 rejection 数。在 v2，每次 forced accept 都会增加一次 `entry`。同一 reset epoch 内，re-arm 数等于 entry 增量加上区间初始 RECOVERY 指示值，再减去末尾 RECOVERY 指示值。事件归入较晚 snapshot 的阶段，RECOVERY 时长按较早状态持续到下一个 snapshot 估算，超过 0.5 s 的空档不计时。时间精度受 log period 限制。mode 0 仍计算 NIS，reject counter 不增长。改 mode 只在下一次 Flow update 重置两轴 streak 和状态，累计数由 EKF reset 清零，log 镜像在下次 Flow update 刷新。[Flow configuration](../src/modules/src/kalman_core/mm_flow.c) · [Gate decisions and reset](../src/modules/src/kalman_core/kalman_core.c)
- 同一 log block 内的 gate state 和 counters 可能在不同瞬间读到。任一轴的 state 和 counters 不一致时，两轴都跳过该区间的事件和 RECOVERY 时长。每次 flight 分别列出 `inconsistent intervals` 和 `skipped reset/saturated intervals`，其余区间继续分析。
- Hover 用各轴 sample SD 和 max−min。shuttle 偏移是起飞朝向坐标系内最大的横向绝对值。`takeoff+settle peak Z minus target (m)` 取 takeoff 和 settle 两阶段最高的 estimated Z，减去绝对 target Z，可以为负。起飞的 max |roll| 和 max |pitch| 只取 takeoff 阶段。landing 位移从第一条 landing pose 算起。touchdown 用 downward ToF 的回地读数估计，先确认有离地读数，再找第一次连续 100 ms 回到起飞地面 median +10 mm 以内的有效读数。缺少地面参考或回地证据时，显示 `n/a`。最小电压取自整次 attitude log。
- `--paper X0,X1` 使用起飞朝向上的 estimated position，两端均包含。Flow 和 NIS 以 device time 匹配 pose，缺少相邻 pose 或相隔超过 0.5 s 时列为位置未知。漂移会影响纸面归类。每组按时间顺序列每次 flight、同 mode 的 repeat spread（max−min）和 mean ON 减 mean OFF。每个 mode 只有两次时，spread 是唯一的 flight-to-flight variation 估计，差值的绝对值小于或等于这一量级时不能归因于 gate。单次 run 的 spread 为 `n/a`。


## 4. 按优先级采集

这是实验安排建议，置信度中高；时长和重复次数是本项目计划，不是 sensor 厂商给出的 calibration 标准。

| 优先级 | 实验 | 时长 / 条件 | 要留下的数据 |
|---|---|---|---|
| P0-1 | 整机 mass | motors off；装 battery、Flow v2、Multi-ranger；建议 0.1 g resolution，重复 3 次 | mass 原始读数、平均值、battery ID、配置 |
| P0-2a | 静止 IMU | 平稳放置，boot/calibration 期间不动；记录 60 s，建议重复 3 次 | filtered gyro/acc、温度/放置条件、全部原始 CSV |
| P0-2b | 已知高度的 ToF / Flow | 0.3、0.5、1.0 m 各 30 s，建议各 3 次；有纹理、光照稳定的地面 | tape height、height uncertainty、ToF、Flow raw counts、status/quality、地面与光照 |
| P0-3a | 首次低高度 smoke flight | 修复已知 motor/prop 问题后，先 0.5 m hover 5 s | 确认 logger 出数据、Z ramp、hover、landing 和 stop；不是正式 calibration 数据 |
| P0-3b | 正式 hover baseline | 0.5 m、1.0 m 各 30-60 s；建议各 3 次，记录 battery 状态 | estimated position/velocity/attitude、IMU、Flow/ToF、4 PWM、voltage、setpoints、phase |
| P1 | sensor bias / dynamics / motor characterization | 根据 P0 结果设计独立实验 | 见第 7 节；P0 数据不足时保持 unknown |
| P1，Ranger | 已知 wall distance | motors off；front/back/left/right/up 分别对已知距离的板；例如 0.2、0.5、1.0、2.0 m，各 30 s | optical face 到板的实际距离、direction、材质、角度、全部 range readings（包括 invalid） |

架高时量到 Flow deck 的 ToF sensor，不是 drone 顶部。支架不能挡住 ToF/Flow 的视线，地面需要足够大的有效区域。`--height` 是飞行 command，**架高静止实验不要传这个选项**。

以下从 repo root、activated venv 执行。每条 command 单独运行，检查结果后再做下一次：

```bash
python real/log_flight.py --name static_table_r1 --duration 60 --metadata real/session.json
python real/log_flight.py --name static_h030_r1 --duration 30 --known-height-m 0.30 --metadata real/session.json
python real/log_flight.py --name static_h050_r1 --duration 30 --known-height-m 0.50 --metadata real/session.json
python real/log_flight.py --name static_h100_r1 --duration 30 --known-height-m 1.00 --metadata real/session.json
```

把示例 `--known-height-m` 改成该次实际测到的距离。以下 command **会起飞**，必须从地面开始，不能从上述支架起飞：

```bash
python real/log_flight.py --name hover_smoke_050 --height 0.5 --duration 5 --metadata real/session.json
python real/log_flight.py --name hover_050_r1 --height 0.5 --duration 45 --metadata real/session.json
python real/log_flight.py --name hover_100_r1 --height 1.0 --duration 45 --metadata real/session.json
```

每次使用 `_r1`、`_r2`、`_r3` 区分 repeat。URI 不同就追加 `--uri`；额外观察写在 `--note` 中。默认输出相对于 script 的 `real/data/`，不依赖 shell 当前目录，也可以用 `--out` 指定目录。

Multi-ranger 采集增加 `--ranger`，例如下面这条 **只 log，不起飞**：

```bash
python real/log_flight.py --name ranger_front_050_r1 --duration 30 --ranger \
  --metadata real/session.json --note "front sensor optical face to wall: measured 0.500 m; matte white wall; normal incidence"
```

先实际测距，再把 note 改成该次真实条件。不要用 `--known-height-m` 表示水平 wall distance。
`--ranger` 会验证 `deck.bcMultiranger=1`，新增 `ranger.csv`，记录 `range.front/back/left/right/up`。
这些 uint16 readings 单位是 mm，`32767` 表示 invalid，不是 32.767 m 的障碍物；启动时的 `0` 也不应直接当成有效 obstacle。
Logger 保留 raw readings，不会把 invalid 替换为零或删掉。分别计算 valid fraction、valid readings 的 bias/std。
该功能已通过 offline logger tests，尚未在真机上验证。

## 5. logger 的行为与限制

### Logging

启动时按实际 TOC 检查全部变量、native types 和 block size。所有 block 都收到第一包，并且 data 没有 stale/error 后，才进入采集或 flight。记录过程检查 asynchronous error、disconnect、nonfinite values 和 block 是否停止出数据。缺少变量时直接报告失败，不自动省略字段。

| CSV | 变量 | 当前 firmware payload | 默认 logging rate |
|---|---|---|---|
| `imu.csv` | `gyro.x/y/z`、`acc.x/y/z` | 24 bytes | 100 Hz |
| `pos_vel.csv` | `stateEstimate.x/y/z`、`vx/vy/vz` | 24 bytes | 100 Hz |
| `attitude.csv` | `stateEstimate.roll/pitch/yaw`、`pm.vbat` | 16 bytes | 100 Hz |
| `flow_motor.csv` | `motion.deltaX/deltaY`、`range.zrange`、`motor.m1..m4`、`motion.motion/squal/shutter/std/outlierCount` | 23 bytes | 100 Hz |
| `status.csv` | `kalman.varPX/varPY/varPZ`、`supervisor.info` | 14 bytes | 20 Hz |
| `ranger.csv`，仅 `--ranger` | `range.front/back/left/right/up` | 10 bytes | 10 Hz；period 为 `max(100, --period)` ms |
| `nis.csv`，仅 `--nis` | `kalman_pred.nisX/nisY`、`flowGate.stateX/stateY`、`rejX/rejY`、`entryX/entryY` | 26 bytes | 100 Hz，跟随 `--period` |
| `lighthouse.csv`，仅 `--lighthouse` | `lighthouse.x/y/z/delta`（4 × float32），`bsReceive/bsActive/bsGeoVal/bsCalVal/bsCalCon`（5 × uint16） | 26 bytes | 最高 10 Hz，period 为 `max(100, --period)` ms |
| `setpoints.csv`，仅 flight | host time、phase、commanded XYZ、yaw | host 文件，不占 log block | nominal 50 Hz |

前五个 CSV 都有 `timestamp_ms`、`timestamp_unwrapped_ms`、`host_elapsed_s`、`phase`。`--period` 控制前四个 block，status period 为 `max(50, --period)` ms。默认请求约 420 个 log packets/s。用 motors-off recording 的 packet counts 和 timestamp gaps 检查实际到包率。Flow replay 使用默认 `--period 10`，以 100 Hz 请求 raw Flow。

可选的 `ranger.csv` 使用相同 timestamp/phase 列，默认额外请求 10 packets/s。Multi-ranger driver 的 nominal task period 是 100 ms，实际 data-ready 等待可能使它更慢；log packet 时间仍不是 sensor acquisition 时间。

`--nis` 会从 firmware 读取当前的 gate 设置。每行是一个 log packet 的 snapshot。NIS 是每个 axis 最近一次 flow update 的值，第一次 update 前可以是 `nan`。相邻行可能读到同一次 update，也可能跳过中间的 update。`stateX/Y` 为 0 (ARMED) 或 1 (RECOVERY)，`rejX/Y` 和 `entryX/Y` 分别累计每个 axis 的实际 rejection 次数和进入 RECOVERY 的次数。计算区间增量时按 counter reset 分段。这个独立 block 达到 cflib 的 26-byte payload 上限，默认额外请求 100 packets/s。

`meta.json` 的 `flowGate` 保存设备报告的 PARAM 值，包括 `enable`、`threshold`、`maxReject` 和 `recoverK`。`firmware_revision` 是设备报告的 12 位 Git revision，原始字段及 firmware 提供的 `modified` 标记见 `firmware_reported`。缺少所需 LOG 或 PARAM 时，`--nis` 会在 flight setup 前退出并列出缺项。

`meta.json` 中 counts 和 gaps 用于发现 logging 问题，**不是精确的 sensor dropout counter**。CSV 约每秒 flush，正常退出时 close；进程强杀、掉电或 storage failure 仍可能丢数据，不能承诺绝不丢失。

### 原有的 static / hover 模式

`--height 0`，默认值，只读 logging，不 arm、不 reset、不改 PID/EKF 参数，也不发送 motor/position command；若观察到 motor PWM 非零，static run 标记 failed。

`--height > 0` 会检查 Flow v2，并选择 `stabilizer.estimator=2`、`stabilizer.controller=1`，等待 parameter acknowledgement。要求 `kalman.initialX/Y/Z/Yaw=0`，reset 一次 EKF，然后等待 2 s。这只是 settling wait，不是 EKF 收敛证明。检查 near-ground ToF、estimated Z、upright attitude、Flow status、motors off，再请求 arming，并等待 `supervisor.info` 报告 armed/can-fly。

主线程用公开的 `send_position_setpoint(x,y,z,yaw)` API 发 command：固定 X=Y=0、yaw=0；Z 以 0.2 m/s 从 0 ramp 到目标，settle 3 s，保持 `--duration` 秒，最后 ramp 到 0，再发送 stop/disarm。没有后台 setpoint thread。height 限制为 0.1-1.0 m，duration 最多 120 s，flight logging period 最多 50 ms。这些是本轮实验限制，不是经过真机认证的安全范围。

control mode 与 sim 的 XYZ position + absolute yaw 一致；**trajectory 不完全相同**：当前 sim demo 是 altitude step 后 hover/move，这里是 ramp takeoff 后固定点 hover。对比时使用稳态 hover 区间；比较 takeoff transient 前，应先给 sim 输入同样的 ramp。

第一次 Ctrl+C、一般 exception 或 logging failure 会尝试执行有限时长的 descent，然后 stop/disarm，且 run 标记 interrupted/failed。landing 再次中断或 link loss 会转入 stop/disarm best effort。**radio 断开时不能保证 command 送达，stop/disarm 也可能让空中的 drone 直接落下。Ctrl+C 不是独立可靠的 emergency stop。** 不使用 Ctrl+Z 暂停一个正在发送 flight command 的进程。

来源：[cflib commander API](https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/master/api/cflib/crazyflie/commander/)、本机 cflib 0.1.34 source、[firmware position decoder](../src/modules/src/crtp_commander_generic.c)、[supervisor bitfield](../src/modules/src/supervisor.c)。已记录的 run-time PID/EKF selection 会保留到后续修改或 power cycle，logger 不自动恢复先前 controller。

### Lighthouse reference 和 shuttle

`--lighthouse` 用于 Lighthouse deck（顶部）+ Flow deck v2（底部）和两台 base station。给 offline Flow-only EKF 作位置参考的列是 **`pos_vel.csv` 的 `stateEstimate.x/y/z`**。这是融合 Lighthouse、IMU 和 downward ToF 的 onboard EKF estimate，与 offline EKF 共享部分输入。gate off/on 在 offline replay 时选择。

**Firmware compatibility。** Logger 在写入任何 PARAM 前检查设备的 PARAM 和 LOG TOC，静态采集（`--height 0`）也一样。缺少的必需字段会一起列在 stderr 和 `meta.json` 的 `error` 中。

Stock revision `6532d3876741` 没有 `lighthouse.fwdToEstimator`。默认 build 会把有效的 crossing-beam position 或 sweep angles 直接送入 estimator。仅在专门启用 `CONFIG_DECK_LIGHTHOUSE_AS_GROUNDTRUTH` 的 custom build 中才会跳过入队。后续 revision `c5982a8e` 增加了 runtime switch。[旧版 position 入队](https://github.com/bitcraze/crazyflie-firmware/blob/6532d3876741c3e14fb3fd2626d506d06bb1d147/src/modules/src/lighthouse/lighthouse_position_est.c#L270-L279) · [旧版 sweep 入队](https://github.com/bitcraze/crazyflie-firmware/blob/6532d3876741c3e14fb3fd2626d506d06bb1d147/src/modules/src/lighthouse/lighthouse_position_est.c#L348-L359) · [build option 默认值](https://github.com/bitcraze/crazyflie-firmware/blob/6532d3876741c3e14fb3fd2626d506d06bb1d147/src/deck/drivers/src/Kconfig#L261-L269) · [新增 switch 的 commit](https://github.com/bitcraze/crazyflie-firmware/commit/c5982a8e62e066054162b49879fe2a5244e4af91)

| 检查或字段 | 实际含义 |
|---|---|
| Deck 与 fusion | 要求 `deck.bcLighthouse4=1` 和 `deck.bcFlow2=1`。设备有 forwarding switch 时要求其值为 1，在 `meta.json → lighthouse` 记录 `forwarding_mode=runtime_switch_enabled` 和 `fwdToEstimator=1`。设备没有 switch 时按旧版 stock 行为采集，记录 `forwarding_mode=always_forwarded_no_switch` 和 `fwdToEstimator=null`。两种情况都记录 `lighthouse.method`。 |
| Raw Flow | 读取原 `motion.disable`，写 1，并单独从设备读回。Flow deck 继续更新 `motion.deltaX/deltaY/motion`，停止向 EKF enqueue Flow。退出时尝试恢复原值并再次读回。三项值和恢复失败原因写入 `meta.json → lighthouse → motion.disable`。 |
| 两台 station | `bsReceive` 表示收到 sweep，`bsActive` 表示收到且具备可用 geometry/calibration，`bsGeoVal`、`bsCalVal` 分别标记有效配置。四个 mask 要求至少有两个共同 bit。bit 0 对应 channel 1。`bsCalCon` 记录曾通过无线收到 calibration。接收和 active mask 每约 200 ms 更新。 |
| `lighthouse.x/y/z/delta` | 只有 `method=0`（crossing beams）更新 position，`delta` 是 rays 间距的平均值（m）。在 `method=1`（sweep angles）下这四列可能为 0 或保留旧值。两种 method 都使用上面的 `stateEstimate.*` 作为 reference。 |

以上字段来自 repo 的 [Lighthouse deck](../src/deck/drivers/src/lighthouse.c)、[Flow driver](../src/deck/drivers/src/flowdeck_v1v2.c)、[station 状态和 method 选择](../src/modules/src/lighthouse/lighthouse_core.c) 和 [Lighthouse position/logs](../src/modules/src/lighthouse/lighthouse_position_est.c)。

- **起飞点。** Flight 先 reset EKF，settle 2 s。随后 position、attitude 和 Lighthouse 三个 block 必须共同覆盖至少 1 s。只有首尾 Lighthouse packet 之间的 pose samples 用于算起飞点。对 10 Hz Lighthouse，连续两个 device timestamps 的间隔最多 150 ms，做判断时最新 packet 的 host age 也最多 150 ms。Position 和 attitude 的两项上限都是 100 ms。窗口内每一个 Lighthouse packet 都必须保有相同的至少两台可用 station。XY 任意两点距离最多 5 cm，Z 总跨度最多 5 cm，yaw 总跨度最多 5°。均值写入 `meta.json → flight_origin`（world m、yaw deg，处理 ±180°），实测跨度写入 `origin_stability`。保留原有 near-ground ToF、Flow、upright 和 motors-off 检查。Lighthouse 的起飞地板可以在任意 world Z，所有高度相对于测得的起飞 Z。
- **Shuttle。** `--shuttle DIST,TRIPS` 在空中 settle 3 s 后沿起飞 yaw 匀速前进 DIST m，停 0.5 s，再返回起点，停 0.5 s。这算一趟。最后 hover `--duration` 秒（shuttle 时可为 0）再降落。`0 < DIST ≤ 1.5` m，`0 < --speed ≤ 0.3` m/s（默认 0.2），`--height` 为 0.1–1.0 m。`setpoints.csv` 每行都是实际发送的 **world X/Y/Z 和 absolute yaw**。单独用 `--shuttle` 也会测起飞位姿，沿用原有的 floor-origin preflight。
- **Geofence。** `--lighthouse` 用每个新 position packet 检查以起飞 yaw 为轴的 box。前向范围为 −0.5 至 DIST+0.5 m（hover 时 DIST=0），侧向 ±0.5 m，竖直 −0.3 至 height+0.3 m。越界、Ctrl+C 或 logging error 在空中触发 descent 时，固定最近 0.5 s 内收到的 `pos_vel` 的 estimated XY。位置已 stale 时沿用最后的 commanded XY。降落全程保持选定的 XY，最后执行 stop/disarm。
- **飞行中的 Lighthouse tracking。** 两台 station 通过 preflight 后，logger 持续监测，直到正常降落结束。Station mask 约每 200 ms 刷新，Lighthouse block 每 100 ms 到一包。从 host 收到第一帧 station 数量不足的数据开始计时，连续 **0.40 s** 不足就中止并原地降落。如果 host 连续 **0.50 s** 没有收到 device timestamp 有推进的新 Lighthouse packet，也会中止。这个 stale 上限与 `LOG_STALE_S` 相同，按 host 到包时间计算，包含 radio 传输或 host 调度造成的停顿。每一帧的四个 mask 都保存在 `lighthouse.csv`，中止原因在 `meta.json → error`。[stock mask 刷新周期](https://github.com/bitcraze/crazyflie-firmware/blob/6532d3876741c3e14fb3fd2626d506d06bb1d147/src/modules/src/lighthouse/lighthouse_core.c#L126)
- **丢一台 station。** `method=1`（sweep angles）能用单台 station 的 sweep，因此单台区间记录并继续飞。分析双站 reference 时可以从 CSV 中排除这些区间。`method=0`（crossing beams）需要一对 station，因此剩一台也启动 0.40 s 的计时。两种 method 都取 `bsReceive & bsActive & bsGeoVal & bsCalVal` 的有效 bit 数。[stock 两种 method 的实现](https://github.com/bitcraze/crazyflie-firmware/blob/6532d3876741c3e14fb3fd2626d506d06bb1d147/src/modules/src/lighthouse/lighthouse_core.c#L341-L379)
- **Tracking 中止后的 Flow。** 立即发送 descent setpoints，`motion.disable` 在 descent 期间保持 1，stop/disarm 后按原值恢复。空中写 PARAM 要占用同一 radio 和发送 setpoint 的线程，等待 ACK 和 read-back 会推迟降落。Flow 可以在纹理和高度合适时提供水平速度信息。失去 Lighthouse 后，固定 commanded XY 的实际落点仍可能漂移。[stock Flow 入队条件](https://github.com/bitcraze/crazyflie-firmware/blob/6532d3876741c3e14fb3fd2626d506d06bb1d147/src/deck/drivers/src/flowdeck_v1v2.c#L146-L159)
- **Radio load。** 仅加 `--lighthouse` 时，默认 10 ms 请求 **430 个 log packets/s**（四个 100 Hz block、20 Hz status、10 Hz Lighthouse）。flight 另有约 50 个 setpoint packets/s 上行。**对 replay 数据，`--period 20` 只作为最后手段。** 此时请求 230 个 log packets/s，Flow 和 IMU 都降至 50 Hz。即使 radio 完美到包，每秒最多记录 50 个 Flow snapshots，nominal 100 Hz 的 Flow updates 约有一半无法用于 replay。先检查 `meta.json → logging` 的 counts/gaps。

两条命令都使用默认 10 ms period。第一条采集 motors-off 数据。第二条会实际起飞到相对高度 0.6 m，沿起飞 yaw 前进 1 m 再返回，共 5 趟。将 session metadata 的 deck 配置填写为本次实物。

```bash
python3 real/log_flight.py --name lh_static --lighthouse --duration 5
python3 real/log_flight.py --name lh_shuttle --lighthouse --height 0.6 --shuttle 1,5 --speed 0.2 --duration 0 --metadata real/session.json
```

### Horizontal LQR demo（Lighthouse + Flow）

下面按实际飞行顺序列出 6 个独立 run。起飞点取两台 Lighthouse station 稳定时的实测 XYZ 和 yaw。所有高度相对起飞地板。先在启用 `hlqr` 的 firmware 上做 PID hover，再做 LQR hover。四次 step 使用相同的 0.5 m 位移和 10° 单轴限幅，按 PID、LQR、PID、LQR 交替运行。

```bash
cd ~/24774-crazyflie-sim-lqr-demo
python3 real/log_flight.py --name demo_hover_pid --lighthouse --height 0.6 --horizontal pid --duration 10
python3 real/log_flight.py --name demo_hover_lqr --lighthouse --height 0.6 --horizontal lqr --duration 10
python3 real/log_flight.py --name demo_step_pid_01 --lighthouse --height 0.6 --step 0.5 --pid-limit-deg 10 --horizontal pid
python3 real/log_flight.py --name demo_step_lqr_01 --lighthouse --height 0.6 --step 0.5 --pid-limit-deg 10 --horizontal lqr
python3 real/log_flight.py --name demo_step_pid_02 --lighthouse --height 0.6 --step 0.5 --pid-limit-deg 10 --horizontal pid
python3 real/log_flight.py --name demo_step_lqr_02 --lighthouse --height 0.6 --step 0.5 --pid-limit-deg 10 --horizontal lqr
```

- `--horizontal` 检查 device TOC，读回当前 tilt limits，然后写入并单独读回 `hlqr.enable`（PID 0、LQR 1）。`--pid-limit-deg N` 分别读回两个原值，再把 `posCtlPid.rLimit` 和 `posCtlPid.pLimit` 临时设为 N 度，范围为 `0 < N ≤ 30`。LQR 的 compiled limit 为每轴 ±10°。这些操作只写 RAM。正常退出、异常或 Ctrl+C 后，logger 尝试把 `hlqr.enable` 置 0，并分别恢复本次改过的 PID limit。查看 `meta.json → horizontal → parameters` 的 `before`、`requested`、`active_readback`、`after_readback`。如果失联，无法确认的恢复会留下 `restore_error`。
- `--step DIST[,HOLD]` 在空中 settle 3 s 后一次发出新位置，持续发送同一 setpoint，在远端保持 HOLD 秒，再跳回起点、保持 HOLD 秒、降落。默认每端 5 s。step 自带两段 hold，`--duration` 不追加 hover。`0 < |DIST| ≤ 1.5` m，负值沿起飞朝向反向（例如 `--step=-0.5,5`），`0 < HOLD ≤ 120` s。step 和 shuttle 互斥。Geofence 覆盖起点到目标的有向区间，两端和两侧各留 0.5 m，Z 使用原有阈值。Lighthouse 的双站 preflight、空中 tracking watch 和 abort landing 继续生效。
- `hlqr.csv` 以 `max(20, --period)` ms 记录 `enabled, mode, saturated, rollRef, pitchRef, updates`（15 bytes，最高 50 Hz）。`hlqr_timing.csv` 以 `max(100, --period)` ms 记录 `dtUs, execUs, maxExecUs`（12 bytes）。`--horizontal` 或 `--step` 会在 `attitude.csv` 同时记录实际发送给 attitude controller 的 `controller.roll/pitch`（deg）和原有 `stateEstimate.roll/pitch`。用这对共同的 command 比较 PID 和 LQR，PID 模式下 `hlqr.rollRef/pitchRef` 会保留旧值。默认 `--lighthouse --horizontal ...` 共请求 **490 log packets/s**，飞行时另有约 50 个 setpoint packets/s 上行。
- `meta.json → firmware_toc_sha256` 是对完整下载的 LOG 和 PARAM TOC 算出的 SHA-256。输入为按 kind 和完整名称排序的 JSON 数组，每项含 kind、完整名、device ID、native C type、PARAM access（LOG 为 null）。它标识 telemetry 接口。相邻的 `firmware_toc_crc32` 单独保存 firmware 在 TOC handshake 返回的 LOG 和 PARAM CRC32。firmware revision 单独见 `firmware_reported`。

**Step 分析。** 以下命令读取已结束的 step flight，每个方向各打印一行，并画出实发 setpoint 和 Lighthouse-aided position 在起飞朝向上的投影。默认一个 flight 输出到该目录的 `step_response.png`，多个 flight 可用 `--plot` 指定同一张比较图。在 analysis Python 环境安装本目录的 `requirements.txt`。

```bash
python3 real/analyze_step.py real/data/*_demo_step_pid_01 real/data/*_demo_step_lqr_01 --plot step_pair_01.png
```

使用 setpoint 和 telemetry 共有的 host monotonic 时间，包含 radio 传输延迟。每个 hold 从实际发出的第一条 command 算起，下一段 command 另计。报告相对目标的 heading-axis overshoot、10% 到 90% 的 rise time，以及最大横向偏离。Settling 要求水平位置误差 ≤3 cm 且水平速度 ≤5 cm/s，连续保持到本段结束，至少 1 s。未达到时显示 `n/a`。倾角给出各轴绝对峰值，任一轴达到其 active limit 的时间按实际采样间隔累计。表中只有匹配的 +0.5 m outbound、10° case 显示 Isaac B1 truth 和适用的 MATLAB reference。真机 position 是 Lighthouse-aided EKF estimate。

## 6. 分析前必须区分的量

1. **Firmware estimate 与 ground truth。** `stateEstimate.*` 是 EKF output。没有 external reference 时，可以报告 estimated drift/jitter，不能把它命名为真实 position error 或 EKF estimation error。`stateEstimate.pitch` 使用 legacy inverted sign。
2. **Filtered IMU 与 filter 前的 noise。** `gyro.*` 是 deg/s，`acc.*` 是 Gs；都经过 firmware filter，gyro 还经过 boot bias correction。水平静止的 acc 期望约 `(0,0,1)` Gs。单个姿态的 mean 不能完整分离 accelerometer bias、scale 和 tilt。Hover variation 包括真实 motion/vibration，不能全部当 measurement noise。
3. **Flow raw frame 与 EKF frame。** `dpixelx=-motion.deltaY`、`dpixely=-motion.deltaX`。stock 要求 `motion.motion==0xB0` 且 count 的绝对值小于 100。保留所有 raw log，在分析时分别报告 valid fraction 与 rejected readings；不要只保存筛选后的好数据。静止有效 readings 的 mean/std 可表征这套条件下的 residual/noise，不保证是理想 white Gaussian noise。
4. **Logging time 与 sensor time。** `timestamp_ms` 是 firmware 生成 log packet 的时间，24-bit，约 4.66 h wrap；不是 acquisition timestamp。unwrap 在每个 block 内完成，若 run 刚好跨 wrap 起点，应核对各 block 的 epoch。不同 block 用有 tolerance 的 time alignment，不做 timestamp 必须完全相等的 join。host phase 在接收时标记，边界附近需要留 margin。
5. **ToF 重复值。** Flow v2 ToF nominal 40 Hz，100 Hz logging 会重复读到旧值；Flow nominal 100 Hz 也不与 log task 同步。不能用“数值相同”判断 duplicate，因为独立的新 reading 也可能相同。当前 stock log 没有 acquisition counter/dt，精确逐 sample 重建需要后续 instrumentation。
6. **PWM 与 force command。** 真机 `motor.m1..m4` 是 battery compensation 后的 uint16 PWM；sim 的 `motor_commands` 是 compensation 前的 force command。真机 `motor.m1req..m4req` 同样已包含 battery compensation，也不是替代的 pre-compensation log。不能直接比较两边是否都等于 40000。

来源：[IMU filtering](../src/hal/src/sensors_bmi088_bmp3xx.c)、[state/log variables](../src/modules/src/stabilizer.c)、[Flow axis/validity](../src/deck/drivers/src/flowdeck_v1v2.c)、[ToF driver](../src/deck/drivers/src/zranger2.c)、[log timestamp](../src/modules/src/log.c)、[motor voltage conversion](../src/drivers/src/motors.c)。上述 code 行为置信度高；噪声拟合方法是实验建议。

## 7. 哪些 sim variables 后面需要 replace

**这一轮先收集数据，不自动修改 sim 或 stock firmware。** 每个替换值应附 run ID、计算方法、单位、不确定度和验证结果。

| 优先级 | 要标定的量 | 需要什么真机信息 | 当前 file / variable / value | 后续如何处理 |
|---|---|---|---|---|
| P0，已换 | 整机 mass | 完整配置 mass；当前读数 33 g，scale resolution 1 g | `sim/run_sim.py`: `MASS_KG=0.033` kg，含 battery + Flow deck + Ranger deck | 配置变化后重新称重；scale resolution 不等于 measurement accuracy |
| P0，已换（2026-11 static bench） | Gyro injected noise | motors-off filtered gyro、实际 logging rate；多个静止 run | `sim/sensors.py`: `GYRO_MEASURED_STD_DEG_S=(0.114, 0.169, 0.126)`，按 80 Hz LPF gain 0.416 换算成 injected std | sim 在 1 kHz filter **之前**加 noise。用同一 80 Hz LPF 和 logging sampling 后的 std/频谱匹配，不能直接填真机 filtered std |
| P0，已换（2026-11 static bench） | Acc injected noise | 已知静止姿态的 filtered acc、gravity reference、重复 run | `sim/sensors.py`: `ACCEL_MEASURED_STD_G=(0.00133, 0.00101, 0.00138)`，per-axis，按 30 Hz LPF gain 0.258 换算 | 去掉正确 gravity projection 后分析；按同一 30 Hz LPF 和采样匹配。只有一个 scalar 参数；若轴间差异大，需要先扩展成 per-axis model |
| P0，拟合后换 | Flow injected noise | 多高度、有效 status 的 raw counts、surface/lighting、mean/std/valid fraction | `sim/sensors.py`: `FLOW_NOISE_STD_COUNTS=2.0` | 在 firmware-aligned frame、interface counts 单位拟合。若 height/surface dependence、bias 或 quantization 显著，扩展 model，而不是强行只换 scalar |
| P0，已换（只测了 0.5-0.7 m） | ToF injected noise | 多个 tape heights、`range.zrange`、重复 run、height uncertainty | `sim/sensors.py`: `TOF_NOISE_STD_M=0.00206`（测得 1.65-2.06 mm，取上限） | mm 转 m；分别报告 mean bias 与 std。需要时改成 range-dependent noise model |
| P1，noise 已换；bias/heights 未测 | Multi-ranger noise / bias / optical origins | 已知 wall distance、sensor optical face position、方向、材质与入射角，含 invalid readings | `sim/ranger.py`: `RANGER_NOISE_STD_M=0.002`（测得 1.4-2.0 mm，取上限）, `RANGER_BIAS_M=0`, `RANGER_ORIGINS_BODY_M` 用 datasheet 位置，高度未测 | 单独拟合，不能直接复用 downward ToF calibration；若方向差异大，扩展 per-direction model。4 m 是 nominal maximum range，32767 是 firmware invalid sentinel |
| P1，当前不能直接换 | Gyro/acc/Flow/ToF bias | IMU 多姿态/温度实验、ToF tape reference、静止 Flow | **目前没有 bias constants** | 新增 sensor-model bias 参数后再注入。不要把 gyro boot 校正前 bias 当成已校正 output 的 residual bias |
| P1，独立识别 | Inertia | 含 battery/decks 的 geometry/mass distribution 或受控 dynamics experiment | `sim/run_sim.py`: `INERTIA_KGM2=(1.6572e-5,1.6656e-5,2.9262e-5)` | 需要关于 COM 的 inertia，单位 kg·m²；静止/hover log 不足以识别 Ixx/Iyy/Izz |
| P1，独立识别 | Additional sensor delay | 同步 external reference / sensor acquisition timing | `sim/sensors.py`: `GYRO_DELAY_MS=ACCEL_DELAY_MS=FLOW_DELAY_MS=TOF_DELAY_MS=0` | 现有 log timestamp 与 host arrival 不能分离 sensor delay、radio latency、filter lag。先识别，再填整数 ms；不要重复加入 filter 已产生的 lag |
| P1，新增 model | Motor response time | thrust/RPM step response 的同步记录，包含 motor/prop/battery 配置 | `sim/actuators.py`: 当前 instantaneous，**没有 motor time-constant variable** | 新增 motor dynamics state 和参数后验证，hover average 不足以估计 time constant |
| P1，核对 geometry | Arm length / motor positions / COM / deck offset | 实物几何、battery/deck placement、COM 测量或估计 | `ARM_LENGTH_M=0.046`；`MOTOR_POSITIONS_BODY_M` 由其推导；`FLOW_DECK_POSITION_BODY_M=zeros(3)` | 区分物理 geometry 和 stock EKF 假设。COM 目前由 `run_sim.py` 固定为零，需要新参数才能支持实测 offset；不要只改 Flow truth offset 却忘记记录 estimator mismatch |
| P1，核对后建 physical model | PWM-voltage-thrust curve / yaw reaction torque | 同步 PWM、voltage、测得 force/torque；多个 operating points | `sim/actuators.py`: `THRUST_MIN_N=0.012817578393224994`, `THRUST_MAX_N=0.12`, `THRUST_TO_TORQUE_M=0.0069928948992470565` | 这些来自 47-17 firmware，不是随意的 placeholder。`THRUST_MAX_N` 同时定义 command scale，不能直接拿实测最大 thrust 覆盖；模型还会检查 compiled value。若实物不同，需区分 stock command conversion 与新 physical actuator model |

`MASS_KG` 更新后，Python altitude PID 的 `MAX_THRUST_N=2*MASS_KG*9.81` 自动重算；这是测试限幅，不是实测最大 thrust，不应用它代替 motor characterization。

以下 **保留 stock baseline**，不因为 measurement noise 变了就一起修改：

| 类别 | Variables / settings |
|---|---|
| EKF measurement uncertainty | `FLOW_EKF_STD_COUNTS`、`TOF_STD_A_M`、`TOF_STD_B_M`、`TOF_DISTANCE_A_M`、`TOF_DISTANCE_B_M` |
| EKF model / validity checks | `FLOW_RESOLUTION`、`FLOW_NPIX`、`FLOW_THETAPIX`、`FLOW_MIN_HEIGHT_M`、`TOF_HALF_CONE_RAD`、`FLOW_OUTLIER_LIMIT`、`TOF_RANGE_LIMIT_M` |
| Firmware scheduling/filter settings | `IMU_HZ`、`FLOW_PERIOD_MS`、`TOF_PERIOD_MS`、`GYRO_LPF_HZ`、`ACCEL_LPF_HZ`。只有确认机载 firmware 配置不同，才重新审核；nominal rate 不等于 arrival jitter |
| Controller/estimator | stock PID gains、stock EKF process noise/covariance、measurement handling；没有新增 NIS gate |

一个重要区别：**simulated sensor noise 描述现实有多吵；EKF covariance 描述 stock firmware 认为 sensor 有多可靠。** 两者可以不同，baseline 不应为了让它们相同而偷偷调 EKF。

对真机 PWM 的初步分析可使用该机载版本的 `VMOTOR2THRUST0..3`，以 `V_motor ≈ V_battery * PWM / 65535` 代入 cubic curve，再检查稳态 sum of thrust 是否接近 mass × g。当前 repo 的系数位于 [platform_defaults_cf2.h](../src/platform/interface/platform_defaults_cf2.h)。这只是用 stock curve 做 consistency check，不是独立验证或识别该 curve；倾斜、voltage filtering、损坏 motor 和空气动力影响都要与结论一起报告。

## 8. Week 1 baseline deliverable

交付以下内容，先保留原始 data，再产生 analysis：

1. Hardware/firmware manifest：mass 原始读数、battery/prop/deck 配置、机载 revision、parameters、Python versions。
2. P0 static runs：原始 CSV + `meta.json`，按 height/run ID 列出 sample counts、时间间隔/gaps、有效 Flow 比例、gyro/acc mean/std、ToF bias/std、Flow mean/std。ToF bias = mean(distance_m) - measured_sensor_height_m；初次统计注明 repeated-read 限制。
3. P0 hover runs：保存 `setpoints.csv`；只用 `phase=hover` 的内部稳定区间计算 stats，排除 takeoff/settle/landing 和 phase 边界。记录 estimated XYZ/velocity/attitude、PWM、voltage、IMU 与 Flow/ToF 的 time series。
4. Comparison report：同 units、同 sampling/filter/control mode 对比 sim；注明真实 trajectory 是 ramp、没有 external reference 时没有 ground-truth error。报告每个 repeat，不能只选最好的一次。
5. Calibration table：每个参数的旧值、新值/unknown、单位、run ID、拟合方法、不确定度，以及是否已应用。当前只承诺 mass 可直接替换；inertia、motor time constant、delay 未识别就保留 unknown。

logger 本身负责采集，不会把某个 std 自动写回 sim，也不会把所有 hover variation 自动解释为 sensor noise。后续 analysis 应保留 static residual、真实 motion 和 estimator error 的区别。

## 9. Tests、Git 与 troubleshooting

以下只运行 offline tests，不访问 radio：

```bash
python -m unittest discover -s real/tests -v
python real/log_flight.py --help
```

Tests 覆盖 native TOC packet size、第一包缺失、async error、stale data、disconnect、timestamp wrap、close 后迟到的 callback、partial startup cleanup，以及 takeoff/hover/landing/arming 中断后的 stop/disarm 尝试。mock 验证控制流程，不验证物理飞行。

`real/.gitignore` 忽略 `cache/`、`.venv/`、Python cache 和工作用 `session.json`。每个 run 的 session snapshot 留在 `meta.json`。少量代表性 baseline raw data 可以随项目 commit，但需要显式选择 run，不把全部临时试验都自动加入 Git。

本目录原有 `hover_test.py` 是旧 experiment，会执行 forward/back motion，不是这次 logger，也没有经过本次 cleanup 修改。首次 baseline 使用 `log_flight.py`。

| 问题 | 处理 |
|---|---|
| `Resource busy` / radio unavailable | 关闭 cfclient 和其他 radio client；核对 udev/group/实际 URI |
| Missing TOC variable | 核对机载 firmware 和 log TOC；保存 error，不直接删掉 required variable 后飞 |
| 第一包 timeout / stale logging | 先 static 检查 link 和 bandwidth，查看 meta counts/gaps。Replay 采集优先保留 10 ms，20 ms 会漏掉约一半 Flow updates。 |
| Flow status invalid | 检查光照、纹理、距离和视线；不要把 invalid reading 归入纯 sensor noise |
| Flight selection/initial-state 检查失败 | 核对 PID/EKF 与 `kalman.initial*`；不同实验坐标原点需要显式设计 |
| `meta.json` 的 status 是 failed/interrupted | 保留该 run 用于诊断，不按正常 completed baseline 使用；查看 error/cleanup errors |
| Motor PWM 不平衡或 attitude 抖动 | 可能涉及 prop/motor、安装、COM、估计或控制问题，不能仅凭四条曲线唯一定位某个 motor |

正式 flight 前先解决已知 motor/prop 异常，完成 motors-off logging，再做短低高度 smoke flight。修正版的真机验证结果应补在对应 run 的 metadata/report 中。
