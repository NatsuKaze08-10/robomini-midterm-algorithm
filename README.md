# 机甲杯算法考核 · 能量机关灯效识别与自动打靶

> 机甲杯算法考核（视觉算法方向，70 分）完整实现，覆盖灯效识别与标注、相机实时显示、待激活靶位姿与枪管转角解算、四阶段自动击打。
> 全部任务统一采用官方仿真包 [tianze-dev/robomini_sim](https://github.com/tianze-dev/robomini_sim) 的几何、相机、靶灯、云台、弹道与规则参数。核心算法位于官方 ROS 2 适配包 `official_sim/ros2_ws/src/robomini_aim`，并配套协议一致的离线闭环验证台 `official_sim/scripts/offline_mock_sim.py`。

> **验证口径声明（2026-12-18 更新）** 已在 WSL2 Ubuntu 24.04.5 LTS + ROS 2 Jazzy + Gazebo Harmonic 8.15.0 中完成真实 Gazebo 四阶段实跑，最终录制成绩 **900/900**。离线协议验证台 MockRuneSim 保留为回归测试工具，相关结果均明确标注为非 Gazebo。

## 1. 四项任务与对应产出

| 考核项 | 分值 | 实现 | 产出文件 |
|---|---:|---|---|
| 1. 识别「待激活 / 已激活」并在图像中标注 | 10 | `robomini_aim/detector.py`、`official_sim/scripts/ui.py`、`scripts/task1_detect_image.py` | `outputs/task1_标注结果.png`、`task1_对比图.png`、`task1_detection.json`，另附蓝方版本 |
| 2. 调用相机并实时显示画面 | 10 | ROS 2 节点 `robomini_aim/viewer_node.py`（`camera_viewer`）+ `overlay.py`。离线演示 `scripts/task2_camera_live.py` | `outputs/task2_真实Gazebo_实时画面.jpg`、`outputs/real_gazebo_20261218/snapshots/`、`demo/真实Gazebo四阶段_900分.mp4`、`demo/相机实时显示演示.mp4` |
| 3. 待激活靶位姿 + 枪管 yaw / pitch 转角 | 10 | `robomini_aim/pose.py`、`geometry.py`、`scripts/task3_pose.py` | `outputs/task3_位姿标注图.png`、`task3_pose.json`、`task3_accuracy.json` |
| 4. 部署到仿真环境逐阶段击打（4 阶段 × 10 分） | 40 | `robomini_aim/controller.py`、`motion.py`、`time_sync.py`、`node.py`、`launch/aim.launch.py`、`official_sim/scripts/run_real_gazebo.sh` | `demo/真实Gazebo四阶段_900分.mp4`、`outputs/real_gazebo_result.md/json`、`outputs/real_gazebo_20261218/` |

### 1.1 真实 Gazebo 最终录制结果

- 环境为 Windows 11 + WSL2 Ubuntu 24.04.5 LTS，ROS 2 Jazzy，Gazebo Harmonic 8.15.0，CPU llvmpipe 渲染，WSL 无 GPU 直通，RTF 约 0.17。
- 四阶段顺序为 `fixed` → `random_fixed` → `small` → `big`，阶段累计得分依次为 **150 → 350 → 600 → 900**。
- 官方 auto 总分 **900/900**。最终录制共发出 21 次开火指令，收到 20 次有效命中，无效命中 0 次。第 17 发未收到命中回执，VERIFY 超时后自动重锁并继续，最终以 20 次有效命中完成四阶段。
- 录像为 `demo/真实Gazebo四阶段_900分.mp4`，383 帧，1280×720，10 fps 回放，时长约 38.3 s。追踪文件 758 帧，最大仿真时间 15.334 s，累计丢弃 5 帧过期图像（3 次告警）。
- 开火时瞄准误差为 0.112° 至 0.686°，开火门限为 0.80°。PnP 重投影均值 0.039 px，最大 0.31 px。
- 另做了一轮不录屏的独立诊断运行，算法节点本身未订阅裁判真值。前 20 发 20 中并完成 900/900，继续运行后累计 28 发 28 中。该轮用外部诊断脚本事后读取真值，统计 20 发命中落点距靶心的 XZ 平面残差，均值 27.6 mm，中位数 28.0 mm，标准差 5.5 mm，最大 36.3 mm。命中半径为 117.5 mm，余量充足。

### 1.2 离线回归与自测

- 静态识别结果来自官方几何离线渲染场景，不冒充真实 Gazebo 截图。红蓝双方各检出 3/3 个目标，其中 1 个待激活、2 个已激活，未选中靶零误检，置信度 0.93 至 0.98。
- 任务 3 共 30/30 组随机位姿有效解算。三维位置误差均值 7.04 mm，最大 31.67 mm。期望枪管 yaw 误差均值 0.0129°，最大 0.0302°。pitch 误差均值 0.0183°，最大 0.0437°。重投影均值 0.098 px，最大 0.198 px。
- 离线协议验证台 MockRuneSim 全分辨率复跑为 900/900、20 发 20 中、0 脱靶。多种子回归 6 组全部 900/900、20/20、0 脱靶。离线自测 37/37 项断言通过。
- 真实大机关阶段的在线模型选择器在 PnP 噪声下多选 `linear` 或 `quadratic`，未稳定选中 `sine`。该阶段仍取得 5/5、900/900，后续可继续用诊断数据调整正弦选模门限。

## 2. 相对初版的核心改进

| 方向 | 改进内容 |
|---|---|
| 云台反馈与时间同步 | 从 `/gimbal_to_vision.q` 解算 200 Hz IMU 姿态，与 20 Hz 关节角交叉校验后使用更鲜新的 yaw/pitch。`time_sync.py` 区分仿真时钟与墙钟，`GimbalBuffer` 按图像时刻取样本并短时外推。预测外推到实际发弹时刻，覆盖帧年龄与 `fire_latency_s`。 |
| 大能量机关预测 | `motion.py` 使用 72° 等角相位解缠，在线拟合 `linear / quadratic / sine` 三类模型并做留出验证。正弦模型按官方 `speed(t)=a·sin(ω(t−t0))+(2.090−a)` 建模，30 ms 节流。 |
| 静止与运动判别 | 引入 Theil-Sen 中位斜率静止判别，避免单帧 PnP 抖动被误判为转动。运动就绪前用 θ 中位数或一阶低通平滑，模型就绪后使用模型相位抑制噪声。 |
| 锁定与保持 | LOCK 阶段要求云台接近轴心且世界坐标连续一致。AIM 阶段用 0.18 m 世界坐标换靶门限重新确认目标。短时漏检时保持上一次瞄准角，避免回轴心造成失稳循环。 |
| 检测鲁棒性与速度 | 3 通道 `inRange` 掩膜降低整帧检测耗时。主阈值无待激活靶时启用自适应回退，覆盖压暗、褪色、模糊、噪声和 JPEG 压缩。全暗、中灰、渐变场景保持零误检。 |
| PnP 选解 | IPPE 全候选分别 LM 精化，结合重投影误差与机构几何先验选解，并扣除灯条平面相对靶板的 0.007 m 偏移。 |
| 实时显示与录像 | `viewer_node.py` 与 `overlay.py` 支持窗口、无头录像、周期截图、状态 JSON 和中文 HUD。录像每个处理帧都写入，`video_fps` 表示回放帧率。退出时先释放 VideoWriter，再关闭执行器，避免 MP4 缺少 moov atom。 |
| 节点可靠性 | 丢弃过期图像帧，带时间戳追踪。退出时先刷新 trace 并下发 mode=0，再关闭执行器。launch 对数值参数做强类型转换，修复整数参数与 DOUBLE 声明不匹配导致的启动失败。 |
| 部署与集成 | 提供 `aim.launch.py`、`install_into_official.sh`、`preflight_check.sh` 与 `run_real_gazebo.sh`。真实 Gazebo 的截图、开火 JSON、trace 与运行日志均已整理进 `outputs/real_gazebo_20261218/`。 |

## 3. 快速开始

### 3.1 Windows 离线验证

```powershell
pip install -r requirements.txt
python scripts/task1_detect_image.py
python scripts/task1_detect_image.py --team blue
python scripts/task2_camera_live.py --source sim --duration 9 --record demo/相机实时显示演示.mp4 --headless
python scripts/task3_pose.py
python scripts/task4_run_sim.py
python scripts/run_multiseed.py
python tests/run_tests.py
python scripts/build_tech_doc.py
python scripts/build_docx.py
```

### 3.2 WSL 或 Ubuntu 真实 Gazebo

```bash
git clone https://github.com/tianze-dev/robomini_sim.git
bash official_sim/scripts/install_into_official.sh robomini_sim
bash official_sim/scripts/preflight_check.sh --sim-root robomini_sim
source /opt/ros/jazzy/setup.bash
source robomini_sim/ros2_ws/install/setup.bash

# 一键运行并保存证据。无 GPU 时使用 CPU 渲染。
bash official_sim/scripts/run_real_gazebo.sh \
  --sim-root robomini_sim --side blue --render-backend cpu \
  --evidence --trace --video-fps 10 --seconds 900

# 需要窗口时追加 --gui --window
```

在 WSL CPU 渲染环境下，先设置 `export LIBGL_ALWAYS_SOFTWARE=1` 并取消 `ROBOMINI_GLX`，可避免 EGL 初始化失败。完整操作见 `docs/Windows到Ubuntu实跑步骤.md` 与 `docs/真实Gazebo首跑清单.md`。

## 4. 工程结构

```text
robomini_alg_v3_真实Gazebo验证版/
├── official_sim/
│   ├── ros2_ws/src/robomini_aim/       # 官方 robomini_sim 的 ROS 2 适配包
│   │   ├── launch/aim.launch.py
│   │   └── robomini_aim/
│   │       ├── config.py               # 官方相机/几何/检测/控制常量
│   │       ├── geometry.py             # 世界系与相机系变换、弹道、提前量
│   │       ├── detector.py             # 4 灯待激活 / 2 灯已激活检测
│   │       ├── pose.py                 # IPPE + LM + 几何先验选解
│   │       ├── motion.py               # 72° 解缠与 linear/quadratic/sine 辨识
│   │       ├── time_sync.py            # 仿真时钟/墙钟对齐与云台缓冲
│   │       ├── controller.py           # SEARCH→LOCK→AIM→VERIFY 控制器
│   │       ├── node.py                 # aim_node 与 200 Hz IMU 姿态解算
│   │       ├── viewer_node.py          # camera_viewer 实时显示/录像/截图
│   │       └── overlay.py / visual.py  # 中文 HUD 与调试标注
│   ├── scripts/
│   │   ├── offline_mock_sim.py         # 协议一致离线验证台（非 Gazebo）
│   │   ├── install_into_official.sh    # 安装到官方工作区
│   │   ├── preflight_check.sh          # 环境自检
│   │   └── run_real_gazebo.sh          # 真实 Gazebo 运行与取证
│   ├── outputs/                        # 离线验证台结果
│   └── demo/                           # 离线验证台录像
├── scripts/                            # 任务 1~4、回归与文档生成脚本
├── tests/run_tests.py                  # 37 项离线断言
├── config/default.json                 # config.py 的参数快照
├── outputs/
│   ├── real_gazebo_20261218/           # 真实 Gazebo 最终录制证据
│   ├── real_gazebo_result.md/json      # 真实 Gazebo 结果摘要
│   └── task1_*.json / task3_*.json     # 任务 1~3 结果
├── demo/真实Gazebo四阶段_900分.mp4     # 真实 Gazebo 四阶段录像
├── docs/                               # 技术文档、评审说明、实跑清单、配图
└── README.md
```

## 5. 关键参数

权威配置为 `official_sim/ros2_ws/src/robomini_aim/robomini_aim/config.py`，`config/default.json` 是自动生成快照。

| 参数 | 当前值 | 说明 |
|---|---:|---|
| `aim_tol_rad` | 0.014 | 约 0.80°。真实 Gazebo 20 Hz 云台反馈下，旧值 0.0065 rad 过严 |
| `settle_frames` | 2 | 连续满足开火误差的帧数 |
| `lock_gate_world_m` | 0.12 | 锁定阶段世界坐标一致性门限 |
| `switch_gate_world_m` | 0.18 | AIM 阶段换靶判定门限 |
| `lost_timeout_s` | 0.30 | 短时丢检保持时间 |
| `verify_timeout_s` | 0.42 | VERIFY 超时自恢复时间 |
| `cooldown_s` | 0.32 | 两次开火的最小间隔 |
| `fire_latency_s` | 0.012 | 图像到发弹的附加链路时延补偿 |
| `motion_min_samples` | 4 | 运动模型最少样本数 |
| `motion_max_rmse_rad` | 0.045 | 运动模型最大允许残差 |

## 6. 版本管理与交接

工程根目录已有完整 Git 仓库，默认分支为 `main`，已推送到公开 GitHub 仓库：

<https://github.com/NatsuKaze08-10/robomini-midterm-algorithm>

- 当前 `main` 分支与 `origin/main` 同步，历史共 9 个提交
- 代码、文档、离线测试与真实 Gazebo 证据均已纳入版本管理
- 行尾统一为 LF，Ubuntu 脚本保留可执行位

```bash
git clone https://github.com/NatsuKaze08-10/robomini-midterm-algorithm.git
```

## 7. 已知限制

- WSL CPU 渲染 RTF 约 0.17，回放速度与原生 Ubuntu + GPU 不同。比赛演示或现场复现建议在原生 Ubuntu 24.04 上运行。
- 最终录制中有 1 发超时重试，发生在 big 阶段。节点按设计自动重锁并继续，未产生无效命中。
- 大机关在线选模仍未稳定选择 `sine`。当前通过线性/二次局部模型、时延补偿和 0.80° 开火门限完成 900/900，后续可继续优化。
- 检测阈值与运动模型门限基于官方渲染和本轮真实 Gazebo 数据整定。若更换显卡、曝光或渲染后端，可先看 `snapshots/` 与 `fire_*.json` 再微调参数。
