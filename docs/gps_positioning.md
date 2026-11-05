# GPS 有星却进不了定点：排查手册

PX4 会出现一种很容易误判的状态：**GPS 指示灯正常闪烁、`gps_info` 显示 `FIX_3D`、
卫星数也够，但 EKF 就是不用它** → 没有全局位置 → 进不了 Position 模式，
MAVSDK 的 `takeoff` 只回一句 `COMMAND_DENIED`。本文是 2026-11-05 实飞排查时留下的。

## 判据：看 health，不看指示灯

```bash
ros2 topic echo /drone/state --once | grep position
```

| 字段 | 为 true 意味着 |
|---|---|
| `global_position_ok` | EKF 有**可用的全局（GPS）位置**；这个为 false 时一定进不了定点 |
| `local_position_ok` | 有局部位置（对纯 GPS 飞行来说通常跟 global 一起变化） |
| `armable` | 预处理检查全过；无位置时会变 false |

指示灯只表示**接收机解出了定位**，不代表 EKF 采纳了它。

## 原因一：`EKF2_GPS_CHECK` 太严（本次主因）

`EKF2_GPS_CHECK` 是"允许 EKF 开始使用 GPS"的门槛位掩码，**必须所有置位的检查
连续通过 10 秒**才会开始融合（`gps_checks.cpp: gps_is_good()`）。检查不过时
PX4 完全不提示，看起来就是"有星没定位"。

本机实测（PX4 1.17.0）：

| 项 | 值 |
|---|---|
| 修前 `EKF2_GPS_CHECK` | **2047** = 全部 11 个检查都开 |
| PX4 长期默认 | **245** = 位 0,2,4,5,6,7 |
| 修后 | 245 |

2047 额外打开了位 1（PDOP ≤ `EKF2_REQ_PDOP`=2.5）、位 3（EPV ≤
`EKF2_REQ_EPV`=5 m）以及位 8 以上，这些在默认配置里是**关着的**，因为它们对
天线质量、天空视野、电磁环境过于敏感。稍微有点干扰就会卡住不放行。

```bash
# 改回默认（可随时恢复原值）
tools/vins_px4_params.py 之外，用 MAVSDK 直接写：
python3 - <<'EOF'
import asyncio
from mavsdk import System
async def main():
    d = System(port=50052)
    await d.connect(system_address="serial:///dev/ttyACM0:921600")
    async for s in d.core.connection_state():
        if s.is_connected: break
    await d.param.set_param_int("EKF2_GPS_CHECK", 245)
asyncio.run(main())
EOF
```

## 原因二：机载电脑开机后 GPS 变差

2026-11-04 的四次飞行给出了很干净的对照：

| # | 机载电脑 | 结果 |
|---|---|---|
| 1 | 关 | 定点正常 |
| 2 | 开 | 得不到定位，遥控器飞只能定高，飘 |
| 3 | 开 + 网页重启飞控 | 依旧无定位，`takeoff` 报 `COMMAND_DENIED` |
| 4 | 关 | 定点恢复正常 |

同一台飞机、同一套参数、同一地点，唯一变量是机载电脑是否上电。这类"开了电脑
GPS 就废"的情况基本都是**电气/射频**问题，不是飞控参数：

- USB3 线、HDMI 线、Jetson 的 DC-DC 都是宽带噪声源，很容易把 GPS L1
  (1575.42 MHz) 前端压住；
- GPS 模块从飞控取电，机载电脑的电流突变会把噪声灌进同一条地/电源；
- 天线被机载电脑、电池、碳板挡住（但"关机就好"通常说明还是干扰，不是遮挡）。

### 用 `tools/gps_watch.py` 量出来，不要猜

```bash
# 机载电脑开着，但实机节点停掉（这样才是"只有板子在干扰"）
tools/gps_watch.py --uri serial:///dev/ttyACM0:921600 --csv /tmp/gps_board_on.csv

# 机载电脑开着、节点也在跑（这是正常飞行配置）
tools/gps_watch.py --duration 120

# 机载电脑关机的情况无法用本工具测，用 GPS 指示灯/遥控器界面观察
```

输出每行带 `!` 表示该项超出 `EKF2_REQ_*` 默认限值：

```
  time      fix     sats(b0)  hdop(b1)  eph(b2)  epv(b3)  sacc(b4)  global local armable  mode
  09:56:59  FIX_3D   10.00    0.70    0.90    1.78    0.50  True  True  True  HOLD
```

判读：

- **两种情况下 sats/hdop/eph 差不多** → 机载电脑的射频不是主因，问题在参数或天线。
- **开机后 hdop 明显变大、sat 数下降** → 就是干扰，按下面处理。
- `global=False` 且 `sats≥6`、`eph≤3` → 说明卡在别的检查上，看 PX4 的
  `STATUSTEXT`（见下）。

### 硬件侧处理顺序（从便宜到贵）

1. 把 GPS 天线挪到机载电脑正上方、远离 USB3/HDMI 线和 Jetson 本体，尽量高。
2. GPS 线材缩短、远离电源线；必要时加磁环（扣在 USB3 线和 GPS 线上）。
3. GPS 单独从一个干净的 5V 取电（不要和 Jetson 共用一路 BEC）。
4. Jetson 的开关电源靠近电池端加 LC 滤波；USB3 线换带屏蔽的短线。
5. 实在不行：飞 GPS 任务时给机载电脑加断电开关，只在需要时上电。

## 相机一推流，GPS 就归零（2026-11-05 实测）

四次对照实验，同一位置、同一套参数，只改相机状态：

| 相机状态 | 星数 | global | 飞控 USB |
|---|---|---|---|
| 拔掉 | 13–17 | True | 正常 |
| 插着枚举成 5000M，**一帧不传** | 16–17 | True | 正常 |
| 深度 848×480 @30 / 640×480 @30 | **0** | False | 正常（只开相机时） |
| 深度 640×480 @15 | **0** | False | 正常 |
| 相机 + YOPO 算力 | **0** | False | **掉线重枚举** |

结论：

- 干扰源是 **USB3 SuperSpeed 的差分链路在传数据**，不是相机本体、不是供电、
  也不是 YOPO 的算力（只开相机就够了）；
- **降帧率没用**（30 fps 和 15 fps 都是 0 星）——数据量变了，SS 链路照样在跑；
- **换 USB 口没用**：Nano Super 的 4 个 Type-A 全在同一颗板载 HUB 后面
  （`0bda:0489` USB3 半边 / `0bda:5489` USB2 半边，同挂一颗 `tegra-xusb`）；
- 相机一停，**12 秒内星数就回来**，说明是接收机被压制而不是重新搜星；
- 相机 + 算力同时跑时飞控的 `/dev/ttyACM0` 会**掉线重枚举**（`write failure: I/O error`），
  这是另一个独立的供电问题，空中发生会很危险。

### 建议的绕法

1. **让相机走 USB2**：串一个纯 USB2 HUB（FE1.1s / GL850 之类），或一根真正只有 4 线的
   USB2 延长线。SS 差分对完全不工作 → 干扰源消失。验证：`lsusb -t` 里相机应显示 **480M**。
   480×270@30 只要 7.8 MB/s，USB2 的 ~35 MB/s 完全够用。
2. 相机线换短屏蔽款，两端加磁环；走线不要和 GPS 线捆一起。
3. GPS 天线抬高，尽量在相机正上方、中间留距离。
4. 相机和飞控分开供电（带供电的 HUB 或独立 BEC）。

> 干扰消失后 GPS 星数会回来，但 `hdrift/vdrift` 检查一旦失败会被 latch，
> `global_position_ok` 一直 False、解锁一直被拒——**重启飞控**才能清掉。

## PX4 自己会说什么

`drone_px4_node` 把**所有 PX4 STATUSTEXT 原样写进日志**（前缀 `PX4:`）：

```bash
./drone_manager/scripts/drone-manager logs hardware | grep 'PX4:'
journalctl --user -u drone-hardware -b | grep 'PX4:'
```

"GPS quality degraded"、"Preflight Fail: …"、"EKF2 …" 这些都会出现在这里，
比指示灯可靠得多。飞完记得先看这段再动参数。

## 选 USB 线：一行命令判断

目标不是"更好的屏蔽线"，而是**让相机跑在 480M（USB2）**——这样 SuperSpeed 差分对
根本不工作。4 芯的"充电/数据"线就满足，标着 USB 3.0 的反而会跑 5000M、继续干扰。

```bash
tools/check_camera_usb.sh
```

它读 `lsusb -t` 里相机自己那一行的速率，并列出**当前链路下可用的深度档位**
（USB2 和 USB3 支持的档位不同）。

判读：

| 输出 | 结论 |
|---|---|
| `==> 480M：USB2，SuperSpeed 未启用` | 这根线可以用，去室外开 YOPO 看星数 |
| `==> 5000M：USB3 SuperSpeed 正在传输` | 换一根，继续试 |

注意只看相机那几行（`Driver=uvcvideo`），父级 HUB 那行显示的 10000M 是 HUB 自己的速率，
和相机无关——脚本已经这样处理。

USB2 的档位表和 USB3 不一样：实测 USB2 没有 `424x240`，但有 `480x270@30`
（16:9，fx=fy=245.55 → HFOV 88.68°，和 848×480 一样）。所以 YOPO 的默认深度档位
就是 **480×270@30**：它是唯一在 USB2/USB3 都支持的低带宽 16:9 档位。
