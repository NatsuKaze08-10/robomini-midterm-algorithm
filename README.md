# 机甲杯算法考核 · 能量机关灯效识别与自动打靶

> 校内机甲杯算法考核（视觉算法方向，70 分）完整实现：灯效识别与标注、相机实时显示、
> 待激活靶位姿 / 枪管转角解算、四阶段仿真自动击打。
> 全部任务统一采用官方仿真包 **[tianze-dev/robomini_sim](https://github.com/tianze-dev/robomini_sim)**
> 的几何 / 相机 / 靶灯 / 云台 / 弹道 / 规则参数：核心算法位于官方 ROS 2 适配包
> `official_sim/ros2_ws/src/robomini_aim`，并配套协议一致的离线闭环验证台
> `official_sim/scripts/offline_mock_sim.py`（详见 `official_sim/README.md`）。

> **验证口径声明（重要）：** 当前开发机为 Windows，无法运行 ROS 2 Jazzy + Gazebo Harmonic。
> 因此本仓库中任务 4 的截图、视频、40/40 与 900/900 均来自**离线协议验证台 MockRuneSim**
> （纯 Python/OpenCV，按官方源码复现几何、云台伺服、弹道与规则，**非 Gazebo**）；
> ROS 2 功能包已通过语法检查与协议一致离线闭环验证，但**真实 Gazebo 尚未实跑**。
> 提交前需在 Ubuntu 24.04 机器上完成真实 Gazebo 实跑、录屏截图并替换对应证据（见第 5 节）。

## 1. 四项任务与对应产出

| 考核项 | 分值 | 实现 | 产出文件 |
|---|---|---|---|
| 1. 识别「待激活 / 已激活」并在图像中标注 | 10 | `robomini_aim/detector.py`、`official_sim/scripts/ui.py`、`scripts/task1_detect_image.py` | `outputs/task1_标注结果.png`、`task1_对比图.png`、`task1_detection.json`（另附蓝方版本） |
| 2. 调用相机并实时显示画面 | 10 | ROS 2 节点 `robomini_aim/viewer_node.py`（`camera_viewer`）+ `overlay.py`；离线演示 `scripts/task2_camera_live.py` | `demo/相机实时显示演示.mp4`、`outputs/task2_相机实时画面截图.png` |
| 3. 待激活靶位姿 + 枪管 yaw / pitch 转角 | 10 | `robomini_aim/pose.py`、`geometry.py`、`scripts/task3_pose.py` | `outputs/task3_位姿标注图.png`、`task3_pose.json`、`task3_accuracy.json` |
| 4. 部署到仿真环境逐阶段击打（4 阶段 × 10 分） | 40 | `robomini_aim/controller.py`、`motion.py`、`time_sync.py`、`node.py`、`launch/aim.launch.py`、`official_sim/scripts/offline_mock_sim.py`、`scripts/task4_run_sim.py` | `demo/算法演示视频.mp4`、`outputs/sim_result.json`、`outputs/sim_stage{1..4}_帧.png` |

实测结果（均为工程内代码实际运行产物，可复现）：
- **任务 1**：红/蓝双方各检出 3/3 个目标（1 待激活 4 灯 + 2 已激活 2 灯），置信度 0.93–0.98，未选中靶零误检（来源：官方几何离线渲染场景，非 Gazebo）。
- **任务 2**：离线协议验证台相机输入 9 s / 270 帧全部检出并实时叠加（1280×720@30 fps）；真实 ROS 2 路径为 `camera_viewer` 节点，launch 默认隔帧处理（`viewer_stride=2`）以降低 CPU 争用。
- **任务 3**：30/30 组随机位姿有效解算，三维位置误差均值 **7.04 mm** / 最大 31.67 mm（以深度方向为主）；期望枪管 yaw 误差均值 **0.0129°**（最大 0.0302°）、pitch 均值 **0.0183°**（最大 0.0437°）；重投影均值 0.098 px / 最大 0.198 px。
- **任务 4**（`scripts/task4_run_sim.py`，离线协议验证台，红方 seed 7，auto 模式）：四阶段全部完成，考核折算 **40/40**，官方 auto 分 **900/900**，20 发 20 中 0 脱靶，仿真 10.73 s，录制 644 帧；命中落点距靶心残差均值 19.8 mm / 最大 53.2 mm（命中半径 117.5 mm）。
- 官方 `offline_mock_sim.py` 全分辨率复跑（蓝方 seed 7）：900/900，20 发 20 中 0 脱靶，仿真 9.40 s，残差均值 16.4 mm / 最大 27.9 mm。
- 多种子回归（`scripts/run_multiseed.py`，蓝方 seed 1–5 + 红方 seed 7，半分辨率加速）：6 组全部 `all_done=true`、900/900、20/20、0 脱靶，残差最大 25.9–36.1 mm。
- **离线自测** `tests/run_tests.py`：**37/37 项断言通过**（相机几何、灯效识别与退化、PnP 位姿、弹道与非线性提前量、时间同步、运动模型辨识、规则/命中、合规检查、闭环）。

技术文档见 `docs/技术文档_能量机关视觉识别与瞄准算法.docx`（HTML 源 `docs/技术文档.html`，由 `scripts/build_tech_doc.py` 从结果 JSON 生成）。

## 2. 相对初版的核心改进

| 方向 | 改进内容 |
|---|---|
| 时间同步与链路时延 | 新增 `time_sync.py`（`VisionTimeSync` + `GimbalBuffer`）：仿真时钟模式直接用 `/clock`，墙钟模式按图像时间戳估计偏移，图像时间戳为 0 时退回内部连续时钟；图像取对应时刻云台样本并短时外推；预测外推到发弹时刻（帧年龄 + `fire_latency_s`，默认 0.012 s）。 |
| 大能量机关预测 | 新增 `motion.py`（`MechanismMotionTracker`）：72° 等角相位解缠（换靶不丢历史），线性 / 二次 / 正弦三模型留出验证；正弦模型按官方 `speed(t)=a·sin(ω(t−t0))+(2.090−a)` 拟合，25 点网格粗搜 + 9 点细化、自洽迭代、30 ms 节流，单次 4–10 ms。 |
| 检测鲁棒性与速度 | 3 通道 `inRange` 掩膜使整帧检测 10.6 → 5.6 ms；主阈值无待激活靶时自动放宽 S/V、面积、填充率、长宽比并轻微扩展色相，合并去重（`adaptive_fallback` 可关）。 |
| PnP 选解 | IPPE 全部候选分别 LM 精化，结合重投影误差与机构几何先验（靶心 y、半径 0.35 m、法向近似世界 Y）选解，抑制平面双解歧义。 |
| 真实 ROS 2 显示 | 新增 `viewer_node.py` + `overlay.py`（entry point `camera_viewer`）：实时标注待激活/已激活、靶面三轴、世界坐标、θ/r、重投影、枪管目标角与转角差、ω/模型/T_hit；支持窗口、无头 mp4 录制、截图与 JSON。 |
| 并发与可观测性 | `MultiThreadedExecutor` 3 线程 + 互斥/可重入回调组 + 锁保护；开火 JSON 增加 `motion_model`、`delay_to_fire`、`processing_ms`；单帧 >15 ms 节流告警。 |
| 部署与集成 | 新增 `launch/aim.launch.py`（可一键拉起仿真 + 瞄准 + 查看/录像）与 `install_into_official.sh`、`run_real_gazebo.sh` 两个 Ubuntu 脚本。 |
| 测试与文档 | 测试断言 24 → 37 项；离线验证结果与真实 Gazebo 口径严格区分；本地 Git 仓库已初始化。 |

## 3. 快速开始

```bash
pip install -r requirements.txt
cd 算法

# 任务1：静态图识别与标注（不传 --image 时渲染官方几何测试图；红/蓝两套）
python scripts/task1_detect_image.py
python scripts/task1_detect_image.py --team blue
python scripts/task1_detect_image.py --image 你的图片.png        # 标注任意真实图片/录像抽帧

# 任务2：相机实时显示（auto：优先真实摄像头 #0，打不开自动回退离线验证台相机）
python scripts/task2_camera_live.py                              # 弹窗实时显示，Q/ESC 退出，S 截图
python scripts/task2_camera_live.py --source sim --duration 9 --record demo/相机实时显示演示.mp4 --headless

# 任务3：位姿与转角解算 + 30 组随机位姿精度统计
python scripts/task3_pose.py

# 任务4：四阶段闭环击打 + 录制演示视频（约 70 s，1280×720@60fps；离线协议验证台）
python scripts/task4_run_sim.py
python scripts/task4_run_sim.py --no-record --max-seconds 20     # 快速冒烟

# 多种子/双方回归（6 组，0.5×，约 100 s）
python scripts/run_multiseed.py

# 离线自测（37 项断言）
python tests/run_tests.py

# 官方 robomini_sim 协议离线闭环验证（无需 ROS 2 / Gazebo；全分辨率约 45 s）
python official_sim/scripts/offline_mock_sim.py --seed 7 --team blue --max-seconds 40 \
    --record official_sim/demo/official_mock_demo.mp4 --snapshot-dir official_sim/outputs \
    --out-json official_sim/outputs/mock_result_blue_seed7.json --verbose
python official_sim/scripts/offline_mock_sim.py --seed 7 --team blue --scale 0.5   # 快速冒烟

# 重新生成技术文档（结果 JSON 变更后执行；生成 DOCX 需 python-docx、beautifulsoup4）
python scripts/make_doc_assets.py && python scripts/build_tech_doc.py && python scripts/build_docx.py
```

> 注：首次运行 `--source auto` 若本机没有可用摄像头会自动回退到离线协议验证台相机并在界面与日志中注明。

## 4. 工程结构

```
算法/
├── official_sim/
│   ├── ros2_ws/src/robomini_aim/       # 官方 robomini_sim 的 ROS 2 适配包（唯一算法实现）
│   │   ├── package.xml / setup.py / setup.cfg / resource/robomini_aim
│   │   ├── launch/aim.launch.py        # 一键启动仿真 + aim_node + camera_viewer
│   │   └── robomini_aim/
│   │       ├── config.py               # 官方相机/几何/检测/控制常量（唯一权威配置）
│   │       ├── geometry.py             # 世界系↔相机系、弹道、提前量迭代预测
│   │       ├── detector.py             # 官方灯效检测（4 灯待激活 / 2 灯已激活 + 鲁棒回退）
│   │       ├── pose.py                 # IPPE + 多候选 LM PnP + 几何先验选解
│   │       ├── motion.py               # 72° 相位解缠 + 线性/二次/正弦运动模型辨识
│   │       ├── time_sync.py            # 仿真时钟/墙钟对齐、云台缓冲与外推
│   │       ├── frame_utils.py          # 图像消息解码（无 rclpy 依赖，可离线测试）
│   │       ├── controller.py           # SEARCH→LOCK→AIM→VERIFY + 模型预测 + 时延补偿
│   │       ├── visual.py / overlay.py  # 调试标注 / 中文叠加（Pillow 可选）
│   │       ├── node.py                 # 瞄准 ROS 2 节点（多线程、参数、日志、调试帧）
│   │       └── viewer_node.py          # 实时相机查看/录像 ROS 2 节点 camera_viewer
│   ├── scripts/
│   │   ├── offline_mock_sim.py         # 官方协议一致离线闭环验证台（MockRuneSim，非 Gazebo）
│   │   ├── scene_utils.py              # 官方几何静态场景辅助（任务 1~3 共用）
│   │   ├── ui.py                       # 中文标注面板 / 检测框 / 坐标系绘制
│   │   ├── install_into_official.sh    # Ubuntu：复制包到官方工作区并 colcon 构建
│   │   ├── preflight_check.sh          # Ubuntu：真实 Gazebo 运行前环境自检
│   │   └── run_real_gazebo.sh          # Ubuntu：一键启动真实 Gazebo 并留存证据
│   ├── outputs/                        # 离线闭环结果 JSON 与四阶段截图
│   └── demo/official_mock_demo.mp4     # 离线闭环全程录像
├── scripts/
│   ├── task1_detect_image.py           # 任务1
│   ├── task2_camera_live.py            # 任务2
│   ├── task3_pose.py                   # 任务3
│   ├── task4_run_sim.py                # 任务4（四阶段闭环 + 演示视频 + 阶段截图）
│   ├── run_multiseed.py                # 多种子/双方回归
│   ├── make_doc_assets.py              # 生成技术文档配图
│   └── build_tech_doc.py               # 从结果 JSON 生成技术文档 HTML
├── tests/run_tests.py                  # 37 项离线断言
├── config/default.json                 # 官方适配包默认参数快照（仅供查阅，不参与运行）
├── outputs/                            # 标注图、JSON 结果、阶段截图、自测报告
├── demo/                               # 算法演示视频、相机实时显示演示
├── docs/                               # 技术文档 DOCX / HTML 及配图
└── README.md
```

## 5. 在官方 `robomini_sim` 中运行（Linux / Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic）

```bash
git clone https://github.com/tianze-dev/robomini_sim.git
bash <本目录>/official_sim/scripts/install_into_official.sh robomini_sim   # 复制包并增量 colcon build
bash <本目录>/official_sim/scripts/preflight_check.sh --sim-root robomini_sim   # 环境自检（仿真启动后可加 --topics）
source /opt/ros/jazzy/setup.bash && source robomini_sim/ros2_ws/install/setup.bash

# 一键：官方仿真 + 瞄准节点 + 无头相机查看/录像（gui:=true 开 Gazebo，viewer_headless:=false 开窗口）
ros2 launch robomini_aim aim.launch.py side:=blue gui:=true viewer_headless:=false

# 或分步
ros2 launch robomini_sim sim.launch.py             # 默认 side:=blue control_mode:=auto ammo_mode:=unlimited
ros2 run robomini_aim aim_node --ros-args -p side:=blue
ros2 run robomini_aim camera_viewer --ros-args -p side:=blue -p headless:=false

# 真实 Gazebo 一键运行 + 证据留存（snapshots/、debug/、viewer.mp4、run.log）
bash <本目录>/official_sim/scripts/run_real_gazebo.sh --sim-root robomini_sim --side blue --gui --window --evidence --seconds 120
```

`aim_node` 主要参数：`side`、`aim_tol_rad`（0.0065）、`omega_zero_deadband`（0.055）、
`fire_latency_s`（0.012）、`d_s_min`/`d_v_min`/`d_min_confidence`、`d_min_fill`/`d_min_solidity`/`d_aspect_min`/`d_aspect_max`、`adaptive_fallback`、
`max_shots`、`debug_dir`/`debug_stride`。详细接口、协议对照、真实 Gazebo 首跑调参清单见 `official_sim/README.md` 与 `docs/技术文档` 第 6.4 节。

## 6. 版本管理

代码使用 Git 管理（本目录 `.git`，分支 `main`，本地已有完整提交历史）。远端仓库由电控同学统一建立后推送：

```bash
git remote add origin <你的仓库地址>
git push -u origin main
```

提交材料时把仓库地址附在文档 / 提交说明中。行尾统一为 LF，Ubuntu 脚本已设置可执行位（`git ls-files -s official_sim/scripts/*.sh` 可见 100755）。

