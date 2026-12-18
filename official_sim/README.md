# 官方仿真适配包 `robomini_aim`（robomini_sim）

本目录是针对官方仿真包 **[tianze-dev/robomini_sim](https://github.com/tianze-dev/robomini_sim)**
（Gazebo Harmonic + ROS 2 Jazzy，MIT）完成的适配与验证材料：

- `ros2_ws/src/robomini_aim/`：可直接放入官方 `ros2_ws/src/` 构建的 ROS 2（ament_python）功能包，含 `aim_node` 与 `camera_viewer` 两个节点及 `launch/aim.launch.py`；
- `scripts/offline_mock_sim.py`：不需要 ROS 2 / Gazebo 的**协议一致离线验证台**（纯 Python + OpenCV），按官方源码的几何、相机、云台伺服、弹道命中与规则状态机复现闭环；
- `scripts/install_into_official.sh`、`scripts/preflight_check.sh`、`scripts/run_real_gazebo.sh`：Ubuntu 构建安装、环境自检与真实 Gazebo 一键运行/取证脚本；
- `outputs/`：离线闭环运行结果 JSON 与 4 阶段运行截图；`demo/official_mock_demo.mp4`：离线闭环全程录像。

> **验证口径声明：** 开发机为 Windows，没有 ROS 2 Jazzy / Gazebo Harmonic（WSL 不可用），因此**真实 Gazebo 内尚未实跑**。
> 本目录所有截图、录像与 900/900 结果均来自离线协议验证台 MockRuneSim，**不是 Gazebo 实测**。
> 算法包的所有接口、几何与常量均逐文件对照官方仓库源码（`geometry.py`、`launcher_node.py`、
> `RobominiSim.cc`、`rune_state_machine.py`、`energy_rune/model.sdf` 等）实现，并通过 37 项离线断言与闭环验证；
> 真实渲染下的 HSV 阈值、时延参数需在 Ubuntu 机器上做一次首跑整定（已全部暴露为 ROS 参数）。

## 1. 运行环境与构建（Linux / Ubuntu 24.04）

```bash
# 1) 获取官方仿真
git clone https://github.com/tianze-dev/robomini_sim.git

# 2) 一键复制 robomini_aim 并增量构建（默认 colcon build --symlink-install --packages-select robomini_aim）
bash official_sim/scripts/install_into_official.sh <robomini_sim 仓库根目录>
# 需要同时重编 Gazebo 插件与官方包时：追加 --full-build（调用官方 scripts/build.sh）

# 环境自检（静态检查；官方仿真启动后追加 --topics 可测相机 60 Hz 与云台数据）
bash official_sim/scripts/preflight_check.sh --sim-root <robomini_sim 仓库根目录>

# 3) 启动：一键拉起官方仿真 + 瞄准节点 + 无头相机查看/录像
source /opt/ros/jazzy/setup.bash
source <robomini_sim>/ros2_ws/install/setup.bash
ros2 launch robomini_aim aim.launch.py side:=blue gui:=true viewer_headless:=false
# 红方：side:=red；不开 Gazebo 界面：gui:=false；查看节点不开窗口：viewer_headless:=true（默认）

# 4) 或分步启动
ros2 launch robomini_sim sim.launch.py                 # 默认 side:=blue control_mode:=auto ammo_mode:=unlimited
ros2 run robomini_aim aim_node --ros-args -p side:=blue
ros2 run robomini_aim camera_viewer --ros-args -p side:=blue -p headless:=false

# 5) 真实 Gazebo 一键运行并留存证据（自动建 snapshots/、debug/、viewer.mp4、run.log）
bash official_sim/scripts/run_real_gazebo.sh --sim-root <robomini_sim 仓库根目录> \
    --side blue --gui --window --evidence --seconds 120
```

常用调试：

```bash
ros2 topic hz /camera/image_raw              # 确认真实相机约 60 Hz
ros2 topic echo /gimbal_to_vision --once     # 云台实测角/角速度/弹速
ros2 topic echo /rune/hit --once             # 命中回执
ros2 topic echo /rune/state --once           # 仅用于调试观察裁判状态，本算法不订阅
ros2 service call /rune/set_mode robomini_interfaces/srv/SetRuneMode "{mode: small}"
ros2 service call /sim/reset std_srvs/srv/Trigger
```

## 2. 包结构与接口

```
ros2_ws/src/robomini_aim/
├── package.xml / setup.py / setup.cfg / resource/robomini_aim
├── launch/aim.launch.py     # 一键启动（可含官方 sim.launch.py）+ aim_node + camera_viewer
└── robomini_aim/
    ├── config.py            # 官方几何/相机/检测/控制常量（按官方源码核对）
    ├── geometry.py          # 世界系↔相机系、Rz(base_yaw+yaw)·Rx(pitch)、弹道下坠、提前量迭代预测
    ├── detector.py          # HSV 灯条检测 + 4 条/2 条归组 + 待激活/已激活分类 + 鲁棒回退
    ├── pose.py              # solvePnP(IPPE) 全候选 + LM 精化 + 几何先验选解 → 靶心世界坐标
    ├── motion.py            # 72° 相位解缠 + linear/quadratic/sine 模型辨识（大机关速度正弦模型）
    ├── time_sync.py         # VisionTimeSync（仿真时钟/墙钟对齐）+ GimbalBuffer（按图像时刻取样本+外推）
    ├── frame_utils.py       # ROS Image 解码（rgb8/bgr8/rgba8/bgra8/mono8/bayer8），无 rclpy 依赖
    ├── controller.py        # SEARCH→LOCK→AIM→FIRE→VERIFY 状态机、模型预测、链路时延补偿、开火门限
    ├── visual.py / overlay.py  # 调试标注 / 中文叠加（Pillow 可选，无 Pillow 自动退英文）
    ├── node.py              # aim_node：多线程 executor、参数、日志、可选调试帧与开火 JSON
    └── viewer_node.py       # camera_viewer：实时相机显示/录像/截图/状态 JSON
```

| 方向 | 话题 | 类型 | 说明 |
|---|---|---|---|
| 订阅 | `/camera/image_raw` | `sensor_msgs/Image` | 发射架相机 1280×720@60 Hz（同步支持 rgb8/bgr8/rgba8/mono8/bayer） |
| 订阅 | `/camera/camera_info` | `sensor_msgs/CameraInfo` | 在线更新内参 K |
| 订阅 | `/gimbal_to_vision` | `robomini_interfaces/GimbalToVision` | 实测 yaw/pitch/角速度、弹速、余弹 |
| 订阅 | `/rune/hit` | `robomini_interfaces/RuneHit` | 命中回执（valid、target、score、was_pending）：结束 VERIFY 并清空跟踪。**不订阅 `/rune/state`** |
| 发布 | `/vision_to_gimbal` | `robomini_interfaces/VisionToGimbal` | mode 0 不控制 / 1 指云台 / 2 指云台并请求开火（单帧脉冲）；yaw/pitch 目标角 + 一/二阶前馈 |

`camera_viewer` 节点同样订阅 `/camera/image_raw`、`/camera/camera_info`、`/gimbal_to_vision`，仅用于显示/录像/截图/状态输出，不发布控制指令。开火节流完全交给官方发射架（3 发/s、24 球池）；`aim_node` 在 `destroy_node` 时发布 mode=0 释放云台。

### 2.1 ROS 参数

| 参数 | 默认 | 含义 |
|---|---|---|
| `side` | `blue` | 阵方（`blue` / `red`），决定灯色 HSV 与几何镜像 |
| `aim_tol_rad` | `0.0065` | 允许开火的瞄准误差（约 0.37°），需连续 `settle_frames=2` 帧满足 |
| `fire_latency_s` | `0.012` | 开火链路时延补偿（s）；连同图像年龄一起外推到发弹时刻，首跑按 `delay_to_fire` 校准 |
| `omega_zero_deadband` | `0.055` | 角速度死区（rad/s）；小于此值按固定靶处理（不加提前量） |
| `d_s_min` / `d_v_min` | `110` / `90` | 灯条 HSV 饱和度/亮度下限（可在 Gazebo 渲染下微调） |
| `d_min_confidence` | `0.42` | 检测置信度门限 |
| `d_min_area_px` / `d_min_fill` / `d_min_solidity` | `10` / `0.52` / `0.78` | 灯条几何过滤阈值 |
| `d_aspect_min` / `d_aspect_max` | `1.25` / `4.6` | 灯条长宽比允许范围 |
| `adaptive_fallback` | `true` | 主阈值无待激活靶时启用放宽阈值回退（合并去重） |
| `slow_frame_warn_ms` | `15` | 单帧处理超过该值时节流告警（60 Hz 实时性风险） |
| `max_shots` | `0` | >0 时限制总发弹数（冒烟测试用） |
| `debug_dir` / `debug_stride` | 空 / `3` | 非空时保存调试帧（每 stride 帧与开火帧）及 `fire_*.json` |

`camera_viewer` 参数：`side`、`headless`（launch 默认 true）、`process_stride`（默认 2，隔帧处理）、`record_path`、`video_fps`、`snapshot_dir`、`snapshot_interval_s`、`save_json`、`max_frames`、`window_scale`。

## 3. 与官方源码的逐项对齐

| 项 | 官方实现/数值 | 本包对应 |
|---|---|---|
| 世界系 | 右手 Z 向上，蓝方朝 +Y | `geometry.py`（同式，蓝/红 `base_yaw=0/π`） |
| 轴心 | 蓝 `(0,-0.116,0.928)`、红 `(0,+0.116,0.928)` | `GeometryConfig.for_team` |
| 靶心 | `axis + R(cosθ,0,sinθ)`，`θ_i=θ0_i−hub_angle`，R=0.35 | `target_center/target_angles` |
| θ0（度） | 蓝 `(-121.504,-49.504,22.496,94.496,166.496)`；红 `(-157.504,-85.504,-13.504,58.496,130.496)` | 同上 |
| 靶板/灯条 | 0.195 方形板厚 0.022；灯条中心环半径 0.0475，尺寸 0.041×0.020×0.010，位于板前 0.007 m；径向 2 条 + 切向 2 条 | `detector.py` 形状/布局判定、`pose.py` 0.007 m 平面偏移修正 |
| 灯效 | 待激活 4 条全亮；已激活仅 2 条切向亮；未选中全灭 | `detector.py`（4 条=standby，2 条对称平行=activated，其它丢弃） |
| 相机 | 位于 pitch_link 前 0.036、上 0.075，光轴 +Y；1280×720，hfov=1.047198 → fx=fy=1108.513，cx=640，cy=360 | `config.py`、`geometry.camera_pose_world` |
| 云台 | yaw 限 ±90°，pitch −10°~45°；轴高 0.495 m；Kp=12、yaw 180°/s、pitch 120°/s、a_max=300 rad/s²、容差 0.2°；收到命令按“目标角+速度/加速度前馈”伺服 | `controller.py` 输出目标角与一/二阶前馈；限位与伺服参数用于离线验证台 |
| 弹道 | 12 m/s 直线 + g=9.81 下坠；muzzle 在 pitch 轴前 0.095 m，出膛再前移 0.025 m | `geometry.solve_ballistic/flight_time_to_plane/predict_intercept` |
| 命中判定 | 过 `y=axis.y` 平面时与靶心径向距离 ≤ 0.195/2+0.020=0.1175 m | 离线验证台 `MockRuneSim` 同判定；控制器只按图像+云台反馈闭环 |
| 规则 | 阶段 fixed → random_fixed → small → big；每阶段有效命中 5 个不同靶；待激活 3 s 未命中从剩余 off 靶换；已激活不重选；每轮 big 在 a∈[0.780,1.045]、ω∈[1.884,2.000] 随机 | `controller.py` 只通过 `/rune/hit` 的 `notify_hit` 结束 VERIFY，超时 0.42 s 自恢复；换靶/换阶段均靠重新检测，不读规则内幕量 |

## 4. 离线闭环验证（协议一致复现，非 Gazebo）

`scripts/offline_mock_sim.py` 用纯 Python/OpenCV 复现官方相机外参、云台伺服、弹道与命中判定、规则状态机，
并用 3D 投影渲染近似官方场景（暗背景、旋转轮盘与 5 块靶板、待激活 4 灯 / 已激活 2 灯、颜色蓝 `(0,0.25,1)`、
红 `(1,0.08,0.05)`、光晕与噪声），把同一个 `OfficialAimController` 接入该闭环：

```bash
cd <本目录>/..
python official_sim/scripts/offline_mock_sim.py --seed 7 --team blue --max-seconds 40 \
    --record official_sim/demo/official_mock_demo.mp4 \
    --snapshot-dir official_sim/outputs \
    --out-json official_sim/outputs/mock_result_blue_seed7.json --verbose
# 快速半分辨率冒烟：追加 --scale 0.5（约 20 s wall）
```

### 4.1 结果（全分辨率 1280×720，auto 模式，`ammo_mode=unlimited`）

| 阶段 | 模式 | 有效命中/发弹 | 得分 | 用时 |
|---|---|---|---|---|
| 1 | fixed | 5/5 | 150 | 2.43 s |
| 2 | random_fixed | 5/5 | 200 | 2.23 s |
| 3 | small | 5/5 | 250 | 2.45 s |
| 4 | big | 5/5 | 300 | 2.27 s |
| 合计 | — | **20/20，0 脱靶，无效命中 0** | **900/900（官方 auto 满分）** | 仿真 9.40 s |

- 落点残差：均值 16.4 mm / 最大 27.9 mm（命中半径 117.5 mm）；结果文件 `outputs/mock_result_blue_seed7.json`，截图 `outputs/mock_stage1..4.jpg`，录像 `demo/official_mock_demo.mp4`；
- 多种子/双方回归（`scripts/run_multiseed.py`，半分辨率 `--scale 0.5`，蓝方 seed 1–5 与红方 seed 7）：6 组全部 `all_done=true`、900/900、20 发 20 中 0 脱靶，仿真 9.48–9.95 s，落点最大残差 25.9–36.1 mm（`outputs/multiseed_report.json`）；
- 带中文 HUD 的演示脚本 `scripts/task4_run_sim.py`（红方 seed 7）：考核 40/40、auto 900/900、20/20、0 脱靶、仿真 10.73 s、录像 644 帧、残差均值 19.8 mm / 最大 53.2 mm；
- 任务 3 位姿复核（30 组随机位姿）：30/30 有效，三维位置误差均值 7.04 mm / 最大 31.67 mm，期望枪管 yaw 误差均值 0.0129° / pitch 均值 0.0183°，重投影均值 0.098 px；
- 检测复核：红/蓝双方均 1 待激活 + 2 已激活、零误检；压暗/褪色/模糊/噪声/JPEG 压缩退化场景下回退阈值恢复检出，全暗/中灰/渐变零误检；
- 测试：`tests/run_tests.py` 共 37/37 项断言通过（`outputs/test_report.json`）。

### 4.2 离线验证台覆盖范围与局限

- **覆盖**：相机投影与帧率（60 Hz）、云台伺服动力学与限位、弹道与命中半径、四阶段规则与计分、3 s 换靶、
  3D 渲染外观近似、与 ROS 节点相同的控制器入口，以及检测退化、时间同步、运动模型、非线性提前量等 37 项断言。
- **未覆盖**：Gazebo 真实渲染的光照/材质/后处理/运动模糊、真实传感器噪声、ROS 2 通信延迟与丢帧、
  `robomini_sim` C++ 插件的实际执行（未在本机编译运行）。
- 所有结果 JSON 中均写入 `"is_real_gazebo": false` 与“非 Gazebo”说明，避免与官方仿真实测混淆。

## 5. 真实 Gazebo 首跑清单（Ubuntu 24.04）

1. **构建与自检**：`bash official_sim/scripts/install_into_official.sh <repo>`，运行 `bash official_sim/scripts/preflight_check.sh --sim-root <repo>` 确认 ROS 2、Gazebo、包与依赖齐全；先跑官方 `sim.launch.py` 确认仿真正常，`ros2 topic hz /camera/image_raw` 确认约 60 Hz（或运行 `preflight_check.sh --sim-root <repo> --topics`）。
2. **取证**：`bash official_sim/scripts/run_real_gazebo.sh --sim-root <repo> --side blue --gui --window --evidence --seconds 120`，自动生成 `snapshots/`、`debug/`、`viewer.mp4`、`run.log`。
3. **核检测**：看 viewer 截图，确认 4 灯/2 灯识别正确、无背景误检；漏检先调 `d_s_min / d_v_min / d_min_confidence`，再调 `d_min_fill / d_min_solidity / d_aspect_min / d_aspect_max`；保持 `adaptive_fallback:=true`。
4. **核时延与模型**：查看开火 JSON 的 `motion_model`（big 应为 `sine`）、`delay_to_fire`、`processing_ms`、`aim_err`；用实测延迟校准 `fire_latency_s`（默认 0.012 s）；必要时把 `aim_tol_rad` 微调到 0.008–0.010。
5. **性能**：若 CPU 紧张或慢帧告警频繁，保持 `viewer_stride:=2`（aim 仍逐帧）；逐帧排查时再 `process_stride:=1`。
6. **替换证据**：实跑成功后，用真实 Gazebo 的阶段截图、录像与结果覆盖 `outputs/`、`demo/`，并同步更新技术文档/README 中的“离线协议验证台”说明。

## 6. 限制说明

1. 本机（Windows，无 ROS 2 Jazzy/Gazebo Harmonic）**未在真实 Gazebo 中实跑**；ROS 2 包已通过语法编译检查、接口逐项对照与协议一致离线闭环验证，但真实图像上的阈值/时延整定需在 Linux 上完成。
2. 控制器只使用 `/camera/image_raw`、`/camera/camera_info`、`/gimbal_to_vision` 与 `/rune/hit` 回执，**完全不订阅 `/rune/state`**（控制器以 VERIFY 超时自恢复 + 逐帧重新检测待激活靶处理换靶）。
3. 固定靶/随机固定靶模式下 ω≈0，控制器按无提前量处理；small 由线性模型估计 ω；big 由正弦模型拟合并留出验证，仅在残差与留出误差满足门限时切换，避免噪声下模型抖动。
4. `fire_latency_s` 默认 0.012 s 为离线环境估值，真实链路（Gazebo 渲染 + ROS 2 传输 + 发射架延迟）可能不同，首跑必须按 `delay_to_fire` 实测校准。

