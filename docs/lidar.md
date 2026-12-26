# 天蝎座 G6 低频排查

2026 年 12 月 26 日在车端本地订阅 `/scan`，同时读取驱动日志、ROS 参数和进程 I/O 计数。未打开串口、修改运行参数或重启节点。

**首要嫌疑是串口带宽与实际选档不匹配。** 当前驱动按 18K 点/秒处理数据，230400 baud 无法承载相应的无强度原始数据。仍需在交接后做单驱动对照试验，确认本车固件实际支持的波特率、采样档和丢帧原因。

## 现场依据

| 观测量 | 结果 |
| --- | --- |
| ROS 参数 | 230400 baud，`sample_rate=9`，`frequency=10`，无强度 |
| 驱动启动日志 | G6，硬件版本 3，固件 3.2，SDK 1.0.3，连接于 230400，报告 10 Hz、18K |
| 36 秒原生订阅 | 64 帧，首末帧间均频 1.82 Hz，最大接收间隔 2.999 秒，消息序号连续 |
| 消息时间 | 帧时间戳最大间隔 2.984 秒，`time_increment` 约 55.55 微秒，`scan_time` 最大约 0.400 秒 |
| 进程读取量 | 平均约 23,049 B/s，最长停更期间仍每 0.2 秒读取约 4.4 至 5.1 KB |
| 错误 | 首次检查时本轮驱动日志累计 338 条 `Failed to get Lidar Data` |

原生订阅已经低频，序号连续意味着本次采样未看到 ROS 发布后漏收。消息时间戳同样出现长间隔。即便 RViz 和网页始终接收成功，也无法补出缺少的扫描。

8N1 每字节占 10 位，230400 baud 理论上限 23,040 B/s。无强度模式[每点占 2 字节](https://github.com/nxrobo/scorpio/blob/0703d212d97256c266e453cdce4f42141b539ee2/src/scorpio_driver/lidar/YDLidar-SDK/src/ydlidar_driver.cpp#L1603-L1613)，18K 仅点数据即需 36,000 B/s，另有协议开销。`/proc/PID/io` 的 `rchar` 统计整个进程，包含其他读取，接近理论上限只能作为旁证。SDK 计算的点间隔和固定角度栅格数也不能独立证明硬件的真实采样率。

## 官方源码核对

车端仓库位于 NXROBO 的 `noetic_devel` 分支，提交 `0703d21`。下载该提交的 ROS 驱动、SDK 的两个驱动源文件及选档头文件，与车端四份源码的 SHA-256 分别相同。已安装选档头文件也一致。

- [天蝎座 G6/G7 专用启动文件](https://github.com/nxrobo/scorpio/blob/0703d212d97256c266e453cdce4f42141b539ee2/src/scorpio_driver/lidar/ydlidar_g6/launch/G6_G7.launch)配置 512000 baud、18K、10 Hz。[YDLIDAR 参数表](https://github.com/YDLIDAR/ydlidar_ros_driver/blob/master/details.md)列出标准 G6 为 512000 baud 和 8 / 16 / 18K。
- [天蝎座随附 SDK 选档代码](https://github.com/nxrobo/scorpio/blob/0703d212d97256c266e453cdce4f42141b539ee2/src/scorpio_driver/lidar/YDLidar-SDK/core/common/ydlidar_help.h#L629-L742)把 G6 归为 Octave。该版 SDK 接受的请求值与参数表不同。填写 9 或 8 都会保留设备回读档位。[初始化代码](https://github.com/nxrobo/scorpio/blob/0703d212d97256c266e453cdce4f42141b539ee2/src/scorpio_driver/lidar/YDLidar-SDK/src/CYdLidar.cpp#L1283-L1310)仅在档位不一致时发切档请求。这与 ROS 设 9 而日志报告 18K 相符。
- 该 SDK 以请求值 10 表示最低协议档位 0。此数值是当前 SDK 的转换约定，固件是否接受、实际点数以及是否跨重启保留仍需确认。降低 `frequency` 只改变目标转速，无法保证降低每秒串口流量。

## 单圈角密度与组帧交叉验证

再用一次 17 秒只读观察，按相同时间戳配对 28 组 `/point_cloud` 和 `/scan`。与栅格化后的扫描不同，[点云的 stamps 通道](https://github.com/nxrobo/scorpio/blob/0703d212d97256c266e453cdce4f42141b539ee2/src/scorpio_driver/lidar/ydlidar_g6/src/ydlidar_ros_driver.cpp#L198-L241)保留了有效点在 SDK 数组里的原索引乘以点间隔，因此可以把索引还原出来。从 XY 恢复方位并按[驱动的距离角度补偿](https://github.com/nxrobo/scorpio/blob/0703d212d97256c266e453cdce4f42141b539ee2/src/scorpio_driver/lidar/YDLidar-SDK/src/ydlidar_driver.cpp#L1226-L1274)和反向设置还原角步，得到三个独立线索。

- 在相距 20 个索引且中间没有缺测的 8,928 个窗口里，每点角步的中位数为 0.1992°。完整均匀一圈约有 1,800 个角位置。如果转速为 10 Hz，这与 18K 的角密度吻合。均匀的 10K 在相同转速下应约为 0.36°。该结果说明**局部角密度**，实际串口每秒交付的点数仍可能远少于 18,000。
- 两个接收间隔约 0.10 秒、角度累计约 360° 和 349° 的样本，SDK 仅收集到 1,063 和 1,119 个点槽。全部样本中，即使相邻有效点的索引正好相差 1，也有 150 次角度跳变超过 0.8°，这些跳变的中位数达 16.58°。许多长间隔帧在保留的前 1,818 个点槽中已跨约 600°。这支持缺样和跨圈合帧同时出现。
- [SDK 在固定分辨率调整前计算时间](https://github.com/nxrobo/scorpio/blob/0703d212d97256c266e453cdce4f42141b539ee2/src/scorpio_driver/lidar/YDLidar-SDK/src/CYdLidar.cpp#L508-L570)。由 `round(scan_time / time_increment) + 1` 可还原组帧点槽数。此次有 11/28 帧、首次有 19/64 帧命中 7,199，恰好与[缓存达到 7,200 后减一、有效同步标记到来才交帧](https://github.com/nxrobo/scorpio/blob/0703d212d97256c266e453cdce4f42141b539ee2/src/scorpio_driver/lidar/YDLidar-SDK/src/ydlidar_driver.cpp#L655-L682)吻合。固定角分辨率随后会把点数组截短或补齐到 1,818，掩盖跨圈和缺样。仅切换分辨率无法恢复缺失的同步标记。

复查时驱动取帧错误已累计到 359 次，最短间隔 2.00006 秒，与[等待完整帧](https://github.com/nxrobo/scorpio/blob/0703d212d97256c266e453cdce4f42141b539ee2/src/scorpio_driver/lidar/YDLidar-SDK/src/ydlidar_driver.cpp#L1341-L1366)的 2 秒默认超时吻合。驱动日志未见读包超时计数、自动重连或 SDK 错误，内核日志中 CP210x 启动后未见 USB 断开或复位。[包头与校验异常会丢失同步信息](https://github.com/nxrobo/scorpio/blob/0703d212d97256c266e453cdce4f42141b539ee2/src/scorpio_driver/lidar/YDLidar-SDK/src/ydlidar_driver.cpp#L1142-L1199)，但此版本不会逐次打印校验失败，日志无法证明校验全部通过。若在可承载完整数据的档位上仍有跨圈，下一步需要分别统计驱动的坏包和圈同步数量，再区分雷达输出端、转接器与驱动解析的问题。

## 复测

在车端本组仓库运行。选定实际已启动的 ROS master，本组独立环境使用端口 11321。

```bash
source /opt/ros/noetic/setup.bash
ROS_MASTER_URI=http://127.0.0.1:11311 ROS_HOSTNAME=127.0.0.1 python3 -B scripts/diagnose_lidar.py --seconds 30
```

脚本只订阅 `/scan` 并查询参数和进程，适用于本机运行的单个无强度 G6 节点。每次记录波特率、SDK 启动日志和测量输出。`stale_intervals` 是从本帧首束时间到下一帧到达前，帧龄超过 0.75 秒的区间数，计入采样末尾的停更。它比仅查看平均频率更贴近现有自动驾驶门限。

1. 交接后保持车辆静止，确认原驱动已退出、串口独占。共享节点运行时仅做上述只读采样。
2. 根据设备标签、版本和供应商资料确认是否支持标准 512000 / 18K。该车已能在 230400 握手，直接修改主机波特率可能造成握手失败。若确认必须保持 230400，只在允许更改雷达档位后测试 SDK 最低档，并从启动日志核对切档结果。
3. 每个有效组合检查完整一轮 300 秒，目标接近 10 Hz、无持续过期、无新取帧错误，并在 RViz 复核墙体角度、距离及单圈点云。若持续异常，继续检查 USB 转串口适配器、供电、线材和协议校验计数。复测前不放宽自动驾驶门限。

## 本组独立工作区的试验档位

以下步骤只用于已交接的车端，仓库位于 `~/xsysuise_racing/repo`，已按本组说明构建独立工作区。共享驱动仍在运行时不能同时打开设备。两个启动文件均限定 `ROS_MASTER_URI=http://127.0.0.1:11321`。G6 进程启动前还会检查可见进程是否持有相同字符设备。进程权限和并发启动可能使该检查遗漏占用，实际交接仍需人工核实。

| `profile` | 波特率 | SDK 请求 | 目的 |
| --- | ---: | ---: | --- |
| `baseline`（默认） | 230400 | 9 | 保留原请求值，当前 SDK 会保持设备回读档。 |
| `official` | 512000 | 18 | 官方标准档，仅在确认硬件支持后试验。 |
| `sdk_low` | 230400 | 10 | 仅用于已核对的老 SDK，验证协议最低档。先确认设备支持切档且允许修改设备采样率。 |

在终端一只启动 G6，**不要用完整底盘启动文件做档位对照**。以下以确认可使用标准档为例，若试验其他档位，仅更换 `profile`。每次只测一档。

```bash
cd ~/xsysuise_racing/repo
source scripts/team_env.bash && roslaunch scorpio_web_teleop g6_lidar.launch profile:=official
```

终端二在同一台车上执行只读检查。

```bash
cd ~/xsysuise_racing/repo
source scripts/team_env.bash && python3 -B scripts/diagnose_lidar.py --seconds 30
```

握手失败、日志持续报错、低档仍显示 18K 或数据异常时，在终端一用 Ctrl+C 结束本次试验，等待节点退出后再检查设备。切回 `baseline` 只恢复启动参数，不能保证恢复雷达内部保存的档位。应记录切档前回读结果并按设备说明恢复。通过 300 秒检查后，在本组已交接的完整启动流程中可用 `driver_g6.launch` 的 `lidar_profile` 显式传递同名档位。共享启动文件不受影响。

已在车端 ROS Noetic 环境离线解析三个档位，确认共享端口不生成节点，本组端口生成一个 G6 节点，且占用检查能识别当前串口持有者。未执行切档或重启，尚无修复后的实测频率。
