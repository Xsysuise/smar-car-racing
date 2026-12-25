# smar-car-racing

天蝎座小车的 ROS Noetic 竞赛工程。包含 SSH 控制台、键盘遥控、G6 雷达、建图与定位导航启动文件、实验记录和离线地图检查。期末 V1 已实现离线整圈状态机和 A/B 库导航演练。实车自动运行尚未开放。

[查看任务流程、离线命令与 G6 已知问题](competition/README.md)。G6 配置为 10 Hz，车端采样约 2.89 Hz，最长间隔 1.887 秒。本次未调整雷达。

## 实车日志

从操作台打开 [实车日志](http://127.0.0.1:8091/telemetry)，选择本组或共享 ROS 只读采集。车端每秒记录运动、定位、传感器、导航及主机状态，本机通过 SSH 自动同步、断线补传。支持按轮次查看和导出 CSV、JSONL。使用独立的 SCORPIO_LOG_IP 可单独配置日志连接。[采集来源、保留周期与排查说明](telemetry/README.md)

## 期末控制台

在项目根目录执行以下命令。离线演练无需配置车端地址。

```bash
bash scripts/scorpio_console.sh --no-open
```

访问 [期末任务页](http://127.0.0.1:8091/)，选择目标车库和情景，点击“开始演练”。可调节 1 至 20 倍速、暂停或继续、推进至下一目标后暂停、快速跑完或终止。选择右侧阶段可查看对应限速、时限和停留条件。事件区可导出 JSON。服务进程保留最近三轮，各标签页共享一轮，刷新不会发起新任务。进程退出前请自行导出要保留的记录。

页面显示模拟车辆和计时，点击“终止”只终止演练。未提供地图时仅显示路径示意，不进行占用核验。原工具页保留于 [设备与遥控](http://127.0.0.1:8091/tools)，其中的遥控在配置车辆后可以操作实车，与演练隔离。原有 8090 服务不受影响。

## 本机

需要 Python 3、Pillow、PyYAML、OpenSSH、Git。使用已登记主机指纹的车端 SSH 账号和本机专用密钥。不要把凭据写进源码。

```bash
python3 -m unittest discover -s tests
export SCORPIO_IP='<车端 IPv4 地址>'
bash scripts/scorpio_console.sh --no-open
```

打开 http://127.0.0.1:8091/tools 。不配置地址时仅查看本地信息。控制台只通过 SSH 访问本组回环服务。保留键盘遥控、地图预览、实验查看和离线检查。旧版的一键部署、网络切换、按进程名停止节点等入口未迁入，避免修改共享环境。键盘 STOP 只针对遥控，不能取消导航目标。

比赛地图不公开。把自备的期末地图放到 `competition/map/map.yaml`、`competition/map/map.pgm`，保持 YAML 中的相对图像引用，再运行 `python3 competition/check_map.py`。此检查针对指定地图，只评估静态四邻域连通性，不生成运动指令。

## 独立部署

从干净的本机 main 分支执行 `bash scripts/sync_car.sh`。脚本将本组提交推送到车端专用裸仓库，仅允许快进更新。车端有未提交修改、出现分叉或未处于 main 时先核对差异。脚本不启动 ROS，不需要在车上保存 GitHub 令牌。可在车端另建分支提交试验，再从本机通过 SSH 获取和评审。

进入车端后执行以下构建与检查命令。

```bash
cd ~/xsysuise_racing/repo
bash scripts/build_car.sh
source scripts/team_env.bash
rospack find scorpio_web_teleop
rospack find scorpio_navigation
```

| 车端位置 | 用途 |
| --- | --- |
| ~/xsysuise_racing/git/team.git | 本组 Git 接收端 |
| ~/xsysuise_racing/repo | 本组源码，origin 指向车端本组裸仓库，github 指向公开仓库 |
| ~/xsysuise_racing/catkin_ws | 原厂源码、编译缓存和链接到本组仓库的 ROS 包 |
| ~/xsysuise_racing/run | ROS 缓存、日志、地图、实验、调试记录 |

构建要求车上已有平台仓库及 ROS Noetic 依赖。首次只从平台固定提交 `0703d212d97256c266e453cdce4f42141b539ee2` 提取指定包，另核验底盘校准文件。平台与硬件配置保留在设备上。导航的地图路径为 `~/xsysuise_racing/run/maps/competition/map.yaml`，须另行提供，缺失时不选择共享地图。

银色车体模型通过 ydlidar_g2 引用雷达的 URDF，实际驱动为 G6。构建结束会离线解析四份 launch 文件。原厂 TEB 基线的 `include_costmap_obstacles` 为 false。完成避障参数核验与测试前，不把这个构建当作可直接参赛的配置。

本组 ROS master 使用 127.0.0.1:11321，遥控使用 127.0.0.1:8180。仅在专用终端加载环境，不改全局 shell 配置。路径和端口隔离不能独占物理设备，同一 Linux 账号也无法提供账号间的私密性。实车操作前确认设备已交接，避免重复打开串口、激光雷达或相机。构建后默认保持未启动，定位、避障和车身参数需场地验证。

## 维护

- `console/` 保存控制台前后端，`car_packages/scorpio_web_teleop/` 保存车端 ROS 包。
- `scripts/` 保存部署、编译、环境加载与实验报告工具。
- 本地实测数据、凭据、课程材料、第三方工作区与编译产物不纳入仓库。原厂程序按其自身许可分发。本组遥控包保留原有 MIT 声明。
