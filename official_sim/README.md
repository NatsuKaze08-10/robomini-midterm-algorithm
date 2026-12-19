# 官方仿真适配包 `robomini_aim`（robomini_sim）

本目录针对官方仿真包 [tianze-dev/robomini_sim](https://github.com/tianze-dev/robomini_sim)（Gazebo Harmonic + ROS 2 Jazzy，MIT）提供完整适配、真实 Gazebo 运行脚本与离线回归工具。

- `ros2_ws/src/robomini_aim/` 可直接放入官方 `ros2_ws/src/` 构建，含 `aim_node`、`camera_viewer` 与 `launch/aim.launch.py`。
- `scripts/offline_mock_sim.py` 是不依赖 ROS 2 / Gazebo 的协议一致离线验证台，保留为回归工具。
- `scripts/install_into_official.sh`、`preflight_check.sh`、`run_real_gazebo.sh` 负责安装、自检以及真实 Gazebo 一键运行与取证。
- 真实 Gazebo 最终录制证据位于工程根目录 `outputs/real_gazebo_20261218/`，结果摘要位于 `outputs/real_gazebo_result.md/json`，录像位于 `demo/真实Gazebo四阶段_900分.mp4`。

> **验证口径声明（2026-12-18 更新）** 已在 WSL2 Ubuntu 24.04.5 LTS + ROS 2 Jazzy + Gazebo Harmonic 8.15.0 中完成真实 Gazebo 四阶段实跑，最终录制成绩 **900/900**。离线验证台结果均带有 `is_real_gazebo=false` 标记，不得当作真实 Gazebo 成绩。

## 1. 真实 Gazebo 最终结果

| 阶段 | 模式 | 有效命中 | 单靶分值 | 阶段后累计 |
|---|---|---:|---:|---:|
| 1 | fixed 固定靶 | 5/5 | 30 | 150 / 900 |
| 2 | random_fixed 随机固定靶 | 5/5 | 40 | 350 / 900 |
| 3 | small 小能量机关 | 5/5 | 50 | 600 / 900 |
| 4 | big 大能量机关 | 5/5 | 60 | **900 / 900** |

- 最终录制发出 21 次开火指令，收到 20 次有效命中，无效命中 0 次。第 17 发未收到命中回执，VERIFY 超时后自动重锁并继续。
- 录像 383 帧，1280×720，10 fps 回放，约 38.3 s。追踪文件 758 帧，最大仿真时间 15.334 s，累计丢弃过期帧 5 帧（3 次告警）。
- 开火瞄准误差 0.112° 至 0.686°，门限 0.80°。PnP 重投影均值 0.039 px，最大 0.31 px。
- 独立诊断运行前 20 发 20 中并完成 900/900，继续运行后 28 发 28 中。外部诊断脚本事后统计 20 发 XZ 落点残差，均值 27.6 mm，中位数 28.0 mm，标准差 5.5 mm，最大 36.3 mm，命中半径 117.5 mm。
- 真实大机关阶段的在线选模在噪声下多选 `linear` 或 `quadratic`，未稳定选中 `sine`。阶段仍取得 5/5。

## 2. 运行环境与构建

本轮真实 Gazebo 验证运行在 Windows 11 + WSL2 Ubuntu 24.04.5 LTS，ROS 2 Jazzy，Gazebo Harmonic 8.15.0，CPU llvmpipe 渲染，RTF 约 0.17。WSL 虚拟磁盘位于 D 盘 `D:\WSL\Ubuntu-24.04\ext4.vhdx`。

```bash
# 1) 获取官方仿真
git clone https://github.com/tianze-dev/robomini_sim.git

# 2) 复制 robomini_aim 并增量构建
bash official_sim/scripts/install_into_official.sh <robomini_sim 仓库根目录>

# 需要同时重编 Gazebo 插件与官方包时追加 --full-build
bash official_sim/scripts/install_into_official.sh <robomini_sim 仓库根目录> --full-build

# 3) 环境自检
bash official_sim/scripts/preflight_check.sh --sim-root <robomini_sim 仓库根目录>
# 仿真启动后可追加 --topics 检查相机与云台话题

# 4) 一键启动真实 Gazebo 并保存证据
source /opt/ros/jazzy/setup.bash
source <robomini_sim>/ros2_ws/install/setup.bash
bash official_sim/scripts/run_real_gazebo.sh \
  --sim-root <robomini_sim> --side blue --render-backend cpu \
  --evidence --trace --video-fps 10 --seconds 900
```

有显示环境时可追加 `--gui --window`。CPU 渲染环境先设置 `export LIBGL_ALWAYS_SOFTWARE=1` 并取消 `ROBOMINI_GLX`。

也可以直接用 launch 启动。

```bash
ros2 launch robomini_aim aim.launch.py side:=blue gui:=false viewer_headless:=true
ros2 launch robomini_aim aim.launch.py side:=red
ros2 launch robomini_aim aim.launch.py launch_sim:=false run_viewer:=false
```

## 3. 包结构与接口

```text
ros2_ws/src/robomini_aim/
├── package.xml / setup.py / setup.cfg / resource/robomini_aim
├── launch/aim.launch.py
└── robomini_aim/
    ├── config.py            # 官方几何、相机、检测与控制常量
    ├── geometry.py          # 世界系与相机系、弹道、提前量迭代
    ├── detector.py          # HSV 灯条检测、4/2 灯分类与自适应回退
    ├── pose.py              # IPPE 全候选 + LM 精化 + 几何先验选解
    ├── motion.py            # 72° 相位解缠、Theil-Sen 静止判别与三模型拟合
    ├── time_sync.py         # 仿真时钟/墙钟对齐与云台样本缓冲
    ├── frame_utils.py       # ROS Image 解码，无 rclpy 依赖
    ├── controller.py        # SEARCH→LOCK→AIM→VERIFY 状态机与预测控制
    ├── visual.py / overlay.py  # 调试标注与中文 HUD
    ├── node.py              # aim_node，含 200 Hz IMU 姿态解算与 trace
    └── viewer_node.py       # camera_viewer，实时显示、录像、截图与状态 JSON
```

| 方向 | 话题 | 类型 | 说明 |
|---|---|---|---|
| 订阅 | `/camera/image_raw` | `sensor_msgs/Image` | 1280×720@60 Hz，支持 rgb8/bgr8/rgba8/mono8/bayer |
| 订阅 | `/camera/camera_info` | `sensor_msgs/CameraInfo` | 在线更新内参 K 与图像尺寸 |
| 订阅 | `/gimbal_to_vision` | `robomini_interfaces/GimbalToVision` | 实测 yaw/pitch、IMU 四元数 q、角速度、弹速、余弹、时间戳 |
| 订阅 | `/rune/hit` | `robomini_interfaces/RuneHit` | 命中回执，用于结束 VERIFY 并清空跟踪 |
| 发布 | `/vision_to_gimbal` | `robomini_interfaces/VisionToGimbal` | mode 0 不控制，mode 1 跟踪，mode 2 跟踪并请求单帧开火 |

算法节点只使用相机图像、相机内参、云台反馈和 `/rune/hit` 回执。代码中不订阅 `/rune/state`，也不读取 `RuneState`、`target_states`、`hub_angle` 等裁判内部量。

`camera_viewer` 与 `aim_node` 共用检测与解算代码，只负责显示、录像、截图和状态输出，不发布控制指令。录像每个处理帧写入，`video_fps` 指定回放帧率。退出时先释放 VideoWriter，再关闭执行器。

## 4. ROS 参数

| 参数 | 默认 | 含义 |
|---|---:|---|
| `side` | `blue` | 阵方，可选 `blue` / `red` |
| `aim_tol_rad` | 0.014 | 开火瞄准误差门限，约 0.80° |
| `settle_frames` | 2 | 连续满足误差门限的开火确认帧数 |
| `lock_gate_world_m` | 0.12 | LOCK 阶段世界坐标一致性门限 |
| `switch_gate_world_m` | 0.18 | AIM 阶段换靶判定门限 |
| `lost_timeout_s` | 0.30 | AIM 中短时丢检的保持时间 |
| `verify_timeout_s` | 0.42 | 等待命中回执的超时时间 |
| `cooldown_s` | 0.32 | 最小开火间隔 |
| `fire_latency_s` | 0.012 | 开火链路附加时延补偿 |
| `omega_zero_deadband` | 0.055 | 角速度死区，小于该值按固定靶处理 |
| `motion_min_samples` | 4 | 运动模型最少样本数 |
| `motion_min_span_s` | 0.12 | 运动模型最小时间跨度 |
| `motion_max_rmse_rad` | 0.045 | 运动模型最大允许残差 |
| `d_s_min` / `d_v_min` | 110 / 90 | 灯条 HSV 饱和度与明度下限 |
| `d_min_confidence` | 0.42 | 检测置信度门限 |
| `d_min_fill` / `d_min_solidity` | 0.52 / 0.78 | 灯条面积形状过滤 |
| `d_aspect_min` / `d_aspect_max` | 1.25 / 4.6 | 灯条长宽比范围 |
| `adaptive_fallback` | true | 主阈值无待激活靶时启用鲁棒回退 |
| `stale_frame_s` | 0.12 | 丢弃过期图像帧的仿真时间阈值 |
| `max_shots` | 0 | 大于 0 时限制总开火数 |
| `debug_dir` / `debug_stride` | 空 / 3 | 调试图与 `fire_*.json` 输出 |
| `trace_path` | 空 | 逐帧追踪 JSONL 路径 |

`camera_viewer` 另有 `headless`、`process_stride`、`output_video`、`video_fps`、`snapshot_dir`、`snapshot_interval_s`、`save_json`、`max_frames`、`window_scale`。

## 5. 控制器与关键算法

### 5.1 检测与位姿

- 按阵方构造 3 通道 HSV 掩膜，检测高饱和发光灯条，按面积、长宽比、填充率、凸度过滤。
- 同靶灯条按中心距聚簇，4 条亮灯判为待激活，2 条对称切向灯判为已激活，其余丢弃。
- 主阈值缺少待激活靶时启用回退阈值，覆盖压暗、褪色、模糊、噪声与压缩场景。
- 4 个灯条中心构成官方正方形，使用 IPPE 全候选、LM 精化与机构几何先验选解，并扣除灯条平面前移 0.007 m。

### 5.2 云台反馈与时间同步

- 节点从 `/gimbal_to_vision.q` 解算 200 Hz IMU 姿态，与 20 Hz 关节角交叉校验。偏差在安全范围内时使用更新鲜的 IMU 角。
- `VisionTimeSync` 区分仿真时钟与墙钟。`GimbalBuffer` 按图像时刻取云台样本并短时外推。
- 预测目标时刻包含帧年龄和处理时延，并外推到实际发弹时刻，附加 `fire_latency_s` 补偿。

### 5.3 状态机与预测

- SEARCH 保持指向机关轴心。LOCK 要求云台接近轴心、世界坐标连续一致并满足重投影门限。AIM 输出目标角与一二阶前馈。满足误差、稳定帧数、冷却和模型条件后，发单帧 mode=2 并进入 VERIFY。
- VERIFY 等待 `/rune/hit`。超时后清空跟踪并重新捕获。短时漏检时保持上一次瞄准角，不切回轴心。
- 世界坐标跳变超过 `switch_gate_world_m` 时视为换靶并重置相位历史。
- `MechanismMotionTracker` 对 θ 做 72° 解缠，拟合 `linear / quadratic / sine` 并留出验证。`sine` 使用官方速度公式。Theil-Sen 中位斜率用于固定靶静止判别，θ 中位数或低通平滑用于抑制 PnP 抖动。
- 预测使用迭代拦截法，迭代更新枪口位置、飞行时间与目标外推点。

## 6. 离线验证台与回归

`scripts/offline_mock_sim.py` 按官方源码复现相机内外参、云台伺服、弹道、命中判定与四阶段规则，并渲染近似场景。全分辨率蓝方 seed 7 复跑为 900/900、20 发 20 中、0 脱靶，仿真时长 9.40 s。多种子蓝方 1~5 与红方 7 共 6 组全部 900/900、20/20、0 脱靶。离线自测 37/37 项通过。

离线验证台的覆盖范围为投影、伺服、弹道、规则、渲染外观近似、检测退化、时间同步与运动模型。它不覆盖 Gazebo 真实渲染、ROS 2 通信延迟和 C++ 插件执行。真实成绩以第 1 节为准。

## 7. 复核与调参建议

1. 先看 `outputs/real_gazebo_20261218/run.log` 确认四阶段完成与 900 分。
2. 查看 `snapshots/` 的 JPG 与 JSON，确认待激活 4 灯、已激活 2 灯与位姿数据。
3. 查看 `debug/fire_*.json` 的 `motion_model`、`aim_err`、`delay_to_fire`、`processing_ms` 和 `reproj_px`。
4. 查看 `aim_trace.jsonl` 的 SEARCH/LOCK/AIM/VERIFY 分布、过期帧与开火事件。
5. 若换机器后检测不稳，先检查 `snapshots/` 原图，再依次调整 `d_s_min / d_v_min / d_min_confidence` 与形状门限。
6. 若发弹偏早或偏晚，按 `delay_to_fire` 校准 `fire_latency_s`。若开火门限过严，可小幅调整 `aim_tol_rad` 并保存新证据。

## 8. 已知限制

- WSL CPU 渲染 RTF 约 0.17，墙钟时间与仿真时间不同。原生 Ubuntu + GPU 会明显更快。
- 最终录制有 1 发超时重试，节点自动重锁后继续，未产生无效命中。
- 大机关在线模型选择器在真实噪声下未稳定选中 `sine`，当前依靠局部模型与时延补偿达到 900/900。
- Git 远端仓库已建立并推送：<https://github.com/NatsuKaze08-10/robomini-midterm-algorithm>（`main` 分支，9 个提交）。
