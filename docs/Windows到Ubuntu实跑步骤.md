# 从 Windows 到 WSL 或 Ubuntu 实跑并拿满任务 4 的 40 分

> 适用情况为 同一台电脑已有 Windows、WSL2 Ubuntu 24.04，部分机器还装有双系统 Ubuntu。Windows 上已有算法作品。WSL 工作副本中的真实 Gazebo 四阶段实跑已经完成，最终录制成绩为 900/900。
> 本文同时保留双系统 Ubuntu 的迁移、构建、运行和取证步骤，便于在另一套系统上复现或现场演示。

## 0. 中期考核任务 4 的 40 分判据

中期考核标准要求把算法部署到提供的仿真环境，并完成各阶段能量机关的击打。每完成一个阶段计 10 分，共 40 分。

- 阶段 1 `fixed` 完成 5 个不同靶的有效命中，得 10 分。
- 阶段 2 `random_fixed` 完成 5 个不同靶的有效命中，得 10 分。
- 阶段 3 `small` 完成 5 个不同靶的有效命中，得 10 分。
- 阶段 4 `big` 完成 5 个不同靶的有效命中，得 10 分。

四阶段全部完成时，官方 auto 模式累计为 **900/900**，即 150 + 200 + 250 + 300。提交证据包括真实 Gazebo 录像、阶段截图、开火日志和完整运行日志。

## 1. 当前已经完成的内容

- 真实 Gazebo 最终录制已完成，四阶段 **900/900**。
- 最终证据位于工程内 `outputs/real_gazebo_20261218/` 与 `demo/真实Gazebo四阶段_900分.mp4`。
- 结果摘要位于 `outputs/real_gazebo_result.md` 与 `outputs/real_gazebo_result.json`。
- WSL 虚拟磁盘位于 `D:\WSL\Ubuntu-24.04\ext4.vhdx`，没有新增 C 盘虚拟机或大文件。
- WSL 中的官方仓库位于 `/root/robomini_sim`，算法工作副本位于 `/root/robomini_alg_v3`。
- 双系统 Ubuntu 分区没有被修改，你原有的 Ubuntu 环境可以继续使用。

如果本次只需要交算法部分，真实 Gazebo 视频与证据已经齐备，不需要为了成绩重复下载环境。只有在另一台机器或双系统 Ubuntu 上现场演示时，才需要按下面的迁移步骤重跑。

## 2. 直接使用 WSL 复现或查看

在 Windows PowerShell 打开 WSL。

```powershell
wsl.exe -d Ubuntu-24.04
```

WSL 会自动把 D 盘挂载到 `/mnt/d`。工程与证据路径如下。

```text
/mnt/d/APP/Codex/2026-12-18/ai-1-2/work/robomini/extracted/robomini_alg_v2_官方仿真对齐版
/mnt/d/APP/Codex/2026-12-18/ai-1-2/work/robomini/robomini_sim
/mnt/d/APP/Codex/2026-12-18/ai-1-2/work/robomini/wsl
```

运行测试命令如下。

```bash
wsl.exe -d Ubuntu-24.04 -u root -- bash /mnt/d/APP/Codex/2026-12-18/ai-1-2/work/robomini/wsl/run_tests_only.sh
```

重新构建并运行真实 Gazebo 的命令如下。

```bash
export LIBGL_ALWAYS_SOFTWARE=1
unset ROBOMINI_GLX
source /opt/ros/jazzy/setup.bash
source /root/robomini_sim/ros2_ws/install/setup.bash
cd /mnt/d/APP/Codex/2026-12-18/ai-1-2/work/robomini/extracted/robomini_alg_v2_官方仿真对齐版
bash official_sim/scripts/run_real_gazebo.sh \
  --sim-root /root/robomini_sim --side blue --render-backend cpu \
  --evidence --trace --video-fps 10 --seconds 900
```

WSL 的 `/root/robomini_sim` 中有一份临时 `sim.launch.py` 兼容补丁，用于 WSL 的 OpenGL 初始化问题。该补丁不属于算法包交付内容，只影响 WSL 运行环境。

## 3. 把文件带到双系统 Ubuntu

最终交付目录位于 Windows 的 D 盘，路径如下。

```text
D:\APP\Codex\2026-12-18\ai-1-2\outputs\
```

需要带到 Ubuntu 的文件如下。

- `robomini_alg_v3_真实Gazebo验证版_20261218.zip`，完整算法工程、真实 Gazebo 证据、文档与本地 Git。
- `robomini_sim_官方源码_20261218.zip`，官方仓库源码快照，可替代 `git clone`，避免 Ubuntu 里网络慢。

不需要手工复制到 C 盘。双系统 Ubuntu 启动后可以直接挂载 D 盘读取。

### 3.1 在 Ubuntu 挂载 D 盘

打开 Ubuntu 的“文件”应用，左侧通常能看到 Data 分区，点击即可挂载，路径一般为以下位置。

```text
/media/<用户名>/Data
```

也可以用终端确认。

```bash
lsblk -o NAME,SIZE,FSTYPE,LABEL,MOUNTPOINT
```

找到 NTFS 且 LABEL 为 Data 的分区后，例如 `/dev/nvme0n1p4`，可以手动挂载。

```bash
sudo mkdir -p /mnt/data
sudo mount -t ntfs3 /dev/nvme0n1p4 /mnt/data
ls /mnt/data
```

如果提示只读，通常是 Windows 快速启动导致。可以先回 Windows 关闭快速启动，或在 Windows 中按住 Shift 点击关机，再进入 Ubuntu。

### 3.2 复制并解压

把 `<用户名>` 换成 Ubuntu 用户名。例如以下命令。

```bash
cp "/media/<用户名>/Data/APP/Codex/2026-12-18/ai-1-2/outputs/robomini_alg_v3_真实Gazebo验证版_20261218.zip" ~/
cd ~
unzip robomini_alg_v3_真实Gazebo验证版_20261218.zip
ls
```

解压得到工程目录，后续命令进入该目录执行。下文用 `<ALG>` 表示工程目录。

## 4. 准备官方 robomini_sim

Ubuntu 里已有仓库时可以继续使用原仓库，只需确认版本支持 ROS 2 Jazzy 与 Gazebo Harmonic。

没有仓库时可在两种方式中选一种。

```bash
# 方式 A，有网络
cd ~
git clone https://github.com/tianze-dev/robomini_sim.git

# 方式 B，离线使用 D 盘快照
unzip "/media/<用户名>/Data/APP/Codex/2026-12-18/ai-1-2/outputs/robomini_sim_官方源码_20261218.zip" -d ~
```

确认目录存在。

```bash
ls ~/robomini_sim
```

应看到 `assets`、`demo`、`gz_plugins`、`ros2_ws`、`scripts`、`worlds` 等目录。

## 5. 检查 Ubuntu 环境

```bash
cd <ALG>
bash official_sim/scripts/preflight_check.sh --sim-root ~/robomini_sim
```

脚本检查 Ubuntu 版本、ROS 2 Jazzy、Gazebo Harmonic、官方仓库、编译产物、三个 ROS 包、Python 依赖、图形会话与 GPU。缺少系统包时按官方 README 安装。官方仓库自动构建脚本如下。

```bash
cd ~/robomini_sim
bash scripts/build.sh
```

## 6. 安装算法包

```bash
cd <ALG>
bash official_sim/scripts/install_into_official.sh ~/robomini_sim
```

脚本会复制 `official_sim/ros2_ws/src/robomini_aim` 到官方工作区并增量构建。完成后再次自检。

```bash
bash official_sim/scripts/preflight_check.sh --sim-root ~/robomini_sim
```

## 7. 先确认官方仿真正常

在终端 1 中执行。

```bash
source /opt/ros/jazzy/setup.bash
source ~/robomini_sim/ros2_ws/install/setup.bash
ros2 launch robomini_sim sim.launch.py side:=blue
```

在终端 2 中执行。

```bash
source /opt/ros/jazzy/setup.bash
source ~/robomini_sim/ros2_ws/install/setup.bash
bash <ALG>/official_sim/scripts/preflight_check.sh --sim-root ~/robomini_sim --topics
ros2 topic echo /rune/state --once
```

确认相机约 60 Hz、云台有反馈、官方仿真正常后，回到终端 1 按 Ctrl+C 停止。

如果 EGL 或 OpenGL 报错，可尝试 CPU 渲染。

```bash
export LIBGL_ALWAYS_SOFTWARE=1
ros2 launch robomini_sim sim.launch.py side:=blue render_backend:=cpu
```

## 8. 正式运行四阶段并取证

在工程目录执行以下命令。

```bash
cd <ALG>
bash official_sim/scripts/run_real_gazebo.sh \
  --sim-root ~/robomini_sim --side blue --render-backend cpu \
  --evidence --trace --video-fps 10 --seconds 900
```

有可用显示与 GPU 时可去掉 `--render-backend cpu`，需要 Gazebo 或 OpenCV 窗口时追加 `--gui --window`。

参数说明如下。

- `--render-backend cpu` 在无 GPU 或 EGL 报错时使用 CPU 渲染。
- `--evidence` 创建新的 `real_run_<时间戳>/`，保存截图、录像、debug 与日志。
- `--trace` 写出 `aim_trace.jsonl`。
- `--video-fps 10` 指定录像回放帧率。每个处理帧都会被写入录像，CPU 慢渲染时不会只写出 1 帧。
- `--seconds 900` 是自动停止上限。WSL CPU 渲染 RTF 约 0.17，留足时间完成四阶段。
- `--no-viewer` 仅用于排查控制链路，不录制查看画面。

新证据目录在 `<ALG>/real_run_<时间戳>/`。已有最终证据位于 `outputs/real_gazebo_20261218/`，不要无意覆盖。

## 9. 判断任务 4 是否拿到 40 分

运行结束后检查以下内容。

```bash
cd <ALG>
ls -d real_run_*/
grep -iE "stage|mode|score|hit|完成|累计" real_run_*/run.log | tail -n 80
ls real_run_*/snapshots | head
ls real_run_*/debug | head
```

判据如下。

- `run.log` 中出现四个阶段完成记录，最终累计 900 分。
- 每阶段 5 个不同靶有效命中，累计 20 次有效命中，无效命中 0 次。
- `snapshots/`、`debug/`、`viewer.mp4`、`aim_trace.jsonl` 与 `run.log` 均有内容。
- 视频中能看到真实 Gazebo 渲染、待激活与已激活灯效、中文 HUD。

## 10. 把 Ubuntu 上的新证据带回 Windows

D 盘可写时，复制证据。

```bash
cp -r real_run_* "/media/<用户名>/Data/APP/Codex/2026-12-18/ai-1-2/outputs/"
```

D 盘只读时，可以把 `real_run_*` 复制到 U 盘，或至少保留 `run.log`、`snapshots/`、`debug/` 与 `viewer.mp4`，之后再带回 Windows。

带回后可以重新核对以下内容。

1. 解析 `run.log` 与 `debug/fire_*.json`，确认四阶段与异常。
2. 把新截图和视频归档到 `outputs/` 与 `demo/`。
3. 若替换最终证据，同步更新 `outputs/real_gazebo_result.md/json` 与技术文档。
4. 重新生成技术文档与压缩包。

## 11. 常见问题

### 11.1 Ubuntu 看不到或写不了 D 盘

在文件管理器左侧点击 Data 挂载。若只读，回 Windows 关闭快速启动，或彻底关机后再进 Ubuntu。也可用 U 盘或 exFAT 分区传输文件。

### 11.2 Gazebo 黑屏或 EGL 报错

使用 `--render-backend cpu` 与 `export LIBGL_ALWAYS_SOFTWARE=1`。不弹窗时不要传 `--gui --window`，无头模式仍会渲染相机图像。

### 11.3 识别不到灯或命中不稳

先查看 snapshots/ 原图与 debug/ 开火 JSON。

- 漏检时先调 `d_s_min`、`d_v_min`、`d_min_confidence`，再调形状与长宽比门限。
- 发弹偏早或偏晚时按 `delay_to_fire` 校准 `fire_latency_s`。
- 开火门限当前为 `aim_tol_rad=0.014`，约 0.80°。需要调整时每次只改一项。

### 11.4 运行到一半不推进

先看 `run.log` 与 `/rune/state`。清理残留 Gazebo 进程后重跑，确认没有多个仿真实例互相串扰。

## 12. 最短操作清单

```bash
# 双系统 Ubuntu 中复制并解压
cp "/media/<用户名>/Data/APP/Codex/2026-12-18/ai-1-2/outputs/robomini_alg_v3_真实Gazebo验证版_20261218.zip" ~/
cd ~ && unzip robomini_alg_v3_真实Gazebo验证版_20261218.zip
cp "/media/<用户名>/Data/APP/Codex/2026-12-18/ai-1-2/outputs/robomini_sim_官方源码_20261218.zip" ~/
unzip robomini_sim_官方源码_20261218.zip -d ~

# 环境检查与构建
cd <ALG>
bash official_sim/scripts/preflight_check.sh --sim-root ~/robomini_sim
cd ~/robomini_sim && bash scripts/build.sh
cd <ALG>
bash official_sim/scripts/install_into_official.sh ~/robomini_sim
bash official_sim/scripts/preflight_check.sh --sim-root ~/robomini_sim

# 运行并取证
bash official_sim/scripts/run_real_gazebo.sh \
  --sim-root ~/robomini_sim --side blue --render-backend cpu \
  --evidence --trace --video-fps 10 --seconds 900
```

## 13. 当前最终提交状态

- 真实 Gazebo 四阶段 900/900 已完成并归档。
- 离线自测 37/37 通过。
- 技术文档、README、评审说明与实跑清单已同步到最终结果。
- Git 远端仓库尚未建立。电控同学建好后执行 `git remote add origin <仓库地址>` 与 `git push -u origin main`，再把仓库地址补进提交文档。
