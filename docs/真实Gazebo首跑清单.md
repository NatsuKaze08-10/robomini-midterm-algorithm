# 真实 Gazebo 实跑证据与复核清单

> 目标为 记录官方 `tianze-dev/robomini_sim` 的真实 Gazebo 四阶段实跑结果，提供证据复核、二次复现与调参方法。
> 本轮状态为 **已完成**。最终录制 900/900，四阶段全部完成。复核与重跑流程仍保留在本清单中。

## 0. 本轮实跑环境

- 主机为 Windows 11 + WSL2 Ubuntu 24.04.5 LTS
- 内核为 6.18.58.1-microsoft-standard-WSL2
- ROS 2 为 Jazzy
- Gazebo 为 Harmonic 8.15.0
- 渲染为 CPU llvmpipe，无 NVIDIA GPU 直通，RTF 约 0.17
- WSL 虚拟磁盘为 `D:\WSL\Ubuntu-24.04\ext4.vhdx`
- 官方仿真为 <https://github.com/tianze-dev/robomini_sim>
- 工程为 `robomini_alg_v3_真实Gazebo验证版`

CPU 渲染启动前设置如下。

```bash
export LIBGL_ALWAYS_SOFTWARE=1
unset ROBOMINI_GLX
```

## 1. 本轮最终结果

| 阶段 | 模式 | 有效命中 | 单靶分值 | 阶段后累计 |
|---|---|---:|---:|---:|
| 1 | fixed 固定靶 | 5/5 | 30 | 150 / 900 |
| 2 | random_fixed 随机固定靶 | 5/5 | 40 | 350 / 900 |
| 3 | small 小能量机关 | 5/5 | 50 | 600 / 900 |
| 4 | big 大能量机关 | 5/5 | 60 | **900 / 900** |

- 开火指令 21 次，有效命中 20 次，无效命中 0 次。
- 第 17 发未收到命中回执，VERIFY 0.42 s 超时后自动重锁，后续继续命中并完成 900 分。
- 仿真首中 0.746 s，第 20 个有效命中 14.893 s。墙钟首中到第 20 个有效命中约 95.4 s。
- 录像 383 帧，1280×720，10 fps 回放，约 38.3 s。
- 追踪 758 帧，最大仿真时间 15.334 s，累计丢弃过期帧 5 帧（3 次告警）。
- 开火瞄准误差 0.112° 至 0.686°，门限 0.80°。PnP 重投影均值 0.039 px，最大 0.31 px。
- 独立诊断运行前 20 发 20 中，继续后 28 发 28 中。外部诊断脚本事后统计 20 发 XZ 落点残差，均值 27.6 mm，中位数 28.0 mm，标准差 5.5 mm，最大 36.3 mm。

## 2. 交付证据在哪

工程根目录下的文件如下。

| 路径 | 内容 |
|---|---|
| `outputs/real_gazebo_result.md` | 真实 Gazebo 结果摘要，适合直接阅读 |
| `outputs/real_gazebo_result.json` | 机器可读结果，含阶段、开火、时延、trace 与残差 |
| `outputs/real_gazebo_20261218/run.log` | 完整运行日志，含四阶段完成与 900 分记录 |
| `outputs/real_gazebo_20261218/snapshots/` | 47 组 JPG 与 JSON，含中文 HUD、检测框与位姿状态 |
| `outputs/real_gazebo_20261218/debug/` | 45 张调试图与 21 份 `fire_*.json` |
| `outputs/real_gazebo_20261218/aim_trace.jsonl` | 758 帧逐帧轨迹 |
| `outputs/real_gazebo_20261218/latest_viewer.json` | 最后一帧查看节点状态 |
| `demo/真实Gazebo四阶段_900分.mp4` | 四阶段全程录像 |
| `outputs/task2_真实Gazebo_实时画面.jpg` | 从最终录制截取的实时 HUD 画面 |
| `outputs/task4_真实Gazebo_大机关_实时画面.jpg` | 大机关阶段实时 HUD 画面 |

## 3. 复核步骤

1. 打开 `outputs/real_gazebo_result.md`，确认 900/900、四阶段 5/5、20 次有效命中与 0 次无效命中。
2. 在 `outputs/real_gazebo_20261218/run.log` 中检索 `有效命中`、`阶段/轮完成` 和 `累计 900`，确认四阶段顺序与累计分数。
3. 用播放器打开 `demo/真实Gazebo四阶段_900分.mp4`，确认画面来自 Gazebo 真实渲染，中文 HUD 正常，能看到待激活与已激活灯效。
4. 查看 `snapshots/` 中的 JPG 与 JSON，确认 4 灯待激活、2 灯已激活、世界坐标、期望枪管角、ω、模型与重投影。
5. 查看 `debug/fire_*.json` 的 `debug.aim_err`、`debug.delay_to_fire`、`debug.motion_model`、`debug.reproj_px` 与 `processing_ms`。
6. 统计 `aim_trace.jsonl` 的状态分布、fire 事件与过期帧，核对结果摘要中的数字。

### 3.1 快速统计脚本

```powershell
python -c "import json,glob; p=r'outputs/real_gazebo_20261218/debug/fire_*.json'; fs=sorted(glob.glob(p)); print('fire_commands',len(fs)); print('models', {m:sum(1 for f in fs if json.load(open(f,encoding='utf-8'))['debug']['motion_model']==m) for m in ['linear','quadratic','sine','none']})"
```

## 4. 二次复现步骤（WSL 或 Ubuntu 24.04）

### 4.1 安装与构建

```bash
# 已在本机 WSL 安装过时可跳过 clone
git clone https://github.com/tianze-dev/robomini_sim.git
bash official_sim/scripts/install_into_official.sh <robomini_sim 仓库根目录>
bash official_sim/scripts/preflight_check.sh --sim-root <robomini_sim 仓库根目录>
```

首次构建官方仓库需要按其 README 执行 `bash scripts/build.sh`。只改算法包时，`install_into_official.sh` 会增量构建 `robomini_aim`。

### 4.2 启动前检查

```bash
source /opt/ros/jazzy/setup.bash
source <robomini_sim>/ros2_ws/install/setup.bash
bash official_sim/scripts/preflight_check.sh --sim-root <robomini_sim> --topics
```

确认相机约 60 Hz，`/gimbal_to_vision` 有持续反馈，`robomini_aim` 两个节点可执行。

### 4.3 正式运行并保存证据

```bash
cd <工程根目录>
export LIBGL_ALWAYS_SOFTWARE=1
unset ROBOMINI_GLX

bash official_sim/scripts/run_real_gazebo.sh \
  --sim-root <robomini_sim> --side blue --render-backend cpu \
  --evidence --trace --video-fps 10 --seconds 900
```

WSL CPU 渲染 RTF 约 0.17，900 s 超时值用于保证四阶段有足够时间完成。在有 GPU 的原生 Ubuntu 上可去掉 `--render-backend cpu`，并可按需追加 `--gui --window`。

证据会写入工程下新生成的 `real_run_<时间戳>/`。不要把新运行目录覆盖到旧的 `outputs/real_gazebo_20261218/`，除非确实要替换证据并同步更新结果摘要。

## 5. 成功判据

- [x] 四阶段 fixed、random_fixed、small、big 全部完成，累计 900/900。
- [x] 每阶段 5 个不同靶有效命中，最终有效命中 20 次，无效命中 0 次。
- [x] 有真实 Gazebo 录像、阶段截图、开火 JSON、trace 与完整日志。
- [x] 中文 HUD 显示待激活、已激活、世界坐标、目标角、ω、模型与重投影。
- [x] 算法节点不订阅 `/rune/state`，不读取裁判真值。
- [x] 离线自测 37/37 通过，MockRuneSim 结果与真实 Gazebo 口径分开。
- [x] Git 远端仓库已创建并推送：<https://github.com/NatsuKaze08-10/robomini-midterm-algorithm>。

## 6. 调参顺序

### 6.1 有画面但检出不到目标

1. 先看 `snapshots/` 原图，确认灯条颜色、亮度与是否有过曝或反射。
2. 降低 `d_s_min`、`d_v_min` 或 `d_min_confidence`，观察是否引入误检。
3. 调整 `d_min_fill`、`d_min_solidity`、`d_aspect_min`、`d_aspect_max`，运动模糊或透视强时可适当放宽。
4. 保持 `adaptive_fallback:=true`。每次只改一项并保存证据。

### 6.2 能识别但发弹偏早或偏晚

1. 查看 `debug/fire_*.json` 的 `delay_to_fire`、`aim_err` 与 `motion_model`。
2. 按实测 `delay_to_fire` 校准 `fire_latency_s`，默认 0.012 s。
3. 查看 `motion_model`。真实 big 阶段当前多选 `linear` 或 `quadratic`，这是已知现象。
4. 若开火条件迟迟不满足，可在 0.010 至 0.018 rad 范围小步调整 `aim_tol_rad`，每次改动后重新录制。

### 6.3 CPU 占用高或掉帧

- 保持 `viewer_stride:=2`，自瞄节点仍逐帧处理。
- 临时排查时可 `--no-viewer`。
- WSL CPU 渲染看 3 至 4 Hz 属于预期，不代表原生 Ubuntu + GPU 的实时性能。

### 6.4 红方复现

```bash
bash official_sim/scripts/run_real_gazebo.sh \
  --sim-root <robomini_sim> --side red --render-backend cpu \
  --evidence --trace --video-fps 10 --seconds 900
```

## 7. 已知限制

- 最终录制有 1 发超时重试，节点按设计自动重锁并继续。
- 大机关在线选模未稳定选中 `sine`，当前靠局部模型、时延补偿和 0.80° 开火门限完成 900/900。
- WSL 无 GPU 直通，回放和处理帧率低于原生机器。
