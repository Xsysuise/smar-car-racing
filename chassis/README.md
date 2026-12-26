# V4 底盘与定位离线实验

在仓库根目录执行。以下命令仅使用本地文件，不启动操作台、ROS 或硬件。网络隔离的 ROS 验证另见下文。

```bash
bash scripts/offline_performance.sh cuda
# 无可用独显时可用 CPU 运行同一批量模型
bash scripts/offline_performance.sh cpu
```

依赖 PyTorch、OpenCV、NumPy、Pillow、PyYAML 和本地期末图。优先用 `RACE_PYTHON` 指定的解释器，否则选本机已有的 `~/miniforge3/envs/ml/bin/python` 或 `python3`。每次新建 `run/performance/trial.*/`，打开最后一行的 `index.html`。这些实验只比较算法，没有任何实车写入接口。参数变化不会修改任务限速和实车标定。

## 结果如何解释

- `python3 -B -m chassis.lab` 计算原预演车体中心路线的用时，并将每段起终点和锚点变换到后轴，重建参考弧线。对比原转角取整和半计数补偿的分段误差、最小转弯半径和期末栅格重叠。每段单独从理想位姿起步。
- `python3 -B -m chassis.trial` 在同一张图上连续调用比赛状态机。每 100 ms 以整数档位、PWM、加减速约束更新一次车姿，切段不重置。比较只用参考曲率、增加横向及航向反馈、倒车途中后向净空丢失三个场景。反馈来自无噪声仿真位姿。固定参考跟踪器不做动态重规划，若到点超差请求重试则返回失败。制动仅模拟减速度，尚未模拟坡道溜车。
- `python3 -B -m chassis.sweep --device cuda` 每库枚举 6,561 个参数组合。9 档 PWM 补偿、9 档转角零偏、9 档转角增益、9 档轮速比例。用后轴曲线分段计算转向误差，假设根据里程在目标弧长停车，轮速比例只影响用时。时间预算按静止至静止的梯形速度积分，加每段启动延迟和停留。轨迹与时间是两个独立估计，未计入动态绕障、打滑和定位重试。报告对照标量计算和批量计算的标称误差。
- [感知回放](../perception/README.md)只提供观测及质量诊断。[后轴 EKF](../fusion/README.md)另有断网容器回放。两者都未成为自动驾驶放行依据。

## 参数来源

JZD 历史驱动把 float32 速度按 0.0212137559910961 m/s 向零截断。名义轮径 0.105 m，模型轴距 0.315 m。转角取 `atan(轴距 × 角速度 / 线速度)`，中位 1100 减偏置，每度 6 个 PWM 计数，范围 800 至 1460。模型初值为偏置 10、左右增益 1、加速度 0.35 m/s²、减速度 0.30 m/s²、启动延迟 0.1 s。实际零速可能为自由轮，制动距离必须重新测量。

`python3 -B -m chassis.lab --calibration 文件.json` 接受 [Chassis](model.py) 的字段。可选 `measured` 为带符号的档位与 m/s 配对数组，提供后所有用到的正反档位都需实测。缺档拒绝计算。补偿不会为克服死区主动升档。基于 [JZD 接收旁路](encoder/README.md) 的录包接口可在本组工程中用 `bash scripts/build_car.sh --encoder` 单独编译，默认不启动、不替代现有驱动。

## 独立验证

- `bash scripts/verify_race_stack.sh` 与 `bash scripts/verify_race_stack.sh --gated` 分别验证默认预览和规划器专用入口。需要本机已验证的 Noetic 依赖缓存。两者都在无设备的断网容器内加载真实插件，验证两库 26 个全局分段。容器内没有速度转发器，检查专用话题只有 move_base 发布且无订阅者。
- `bash scripts/verify_via.sh` 检查 19 个固定姿态下的 TEB 计划、方向和插件途经点回显。[测试范围](../competition/via.md)
- [控制仲裁](../telemetry/README.md)分别用替身检查授权、异常首帧、手动交接与停车。以上结果不能证明实车连续完成 TEB 跟踪。当前 `CALIBRATED=False`，共享 ROS 禁止自动驾驶。
