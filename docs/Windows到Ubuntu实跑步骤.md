# 从 Windows 到 Ubuntu 实跑并拿满任务 4 的 40 分

> 适用情况：同一台电脑双系统，Windows 上已有改进版作品，Ubuntu 24.04 在另一个分区。
> 目标：在官方 Gazebo Harmonic 中完成 fixed → random_fixed → small → big 四个阶段，留下视频、截图、日志，拿到 40 分对应的证据。

## 0. 拿 40 分的判据

中期考核标准对任务 4 的要求是“将算法部署至提供的仿真环境，实现对各个阶段能量机关的击打；每完成一个阶段计 10 分（共 40 分）”。

- 阶段 1 `fixed` 完成 5 个不同靶的有效命中 = 10 分
- 阶段 2 `random_fixed` 完成 5 个不同靶 = 10 分
- 阶段 3 `small` 完成 5 个不同靶 = 10 分
- 阶段 4 `big` 完成 5 个不同靶 = 10 分

四阶段全部完成时，官方 `auto` 模式累计应为 **900/900**（150 + 200 + 250 + 300）。提交时需要提供能证明四阶段完成的**视频、阶段截图、日志**，并把这些证据写进技术文档。

## 1. 在 Windows 上准备要带过去的文件

本次输出目录里已经有：

- `robomini_alg_v3_改进版_20261218.zip`：完整算法工程（代码、文档、演示视频、离线结果、本地 Git）
- `robomini_sim_官方源码_20261218.zip`：官方仓库源码快照（约 4.8 MB，可替代 `git clone`，避免 Ubuntu 里网络慢）

两个文件都在：

```text
D:\APP\Codex\2026-12-18\ai-1-2\outputs\
```

不需要再拷贝到别处。Ubuntu 可以直接挂载 D 盘读取。

> 小提示：如果 Ubuntu 里挂载 D 盘后只能读不能写，通常是 Windows 快速启动导致的。可以先回 Windows 关闭快速启动（管理员 PowerShell 执行 `powercfg /h off`），或按住 Shift 点“关机”再进 Ubuntu。

## 2. 重启进入 Ubuntu

任选一种方式：

- 方式 A：Windows 开始菜单 → 电源 → **按住 Shift 点击“重启”** → 疑难解答 → 高级选项 → 启动设置/使用其他设备 → 选择 Ubuntu。
- 方式 B：重启电脑，开机时按 **F12**（联想常见启动菜单）或 **F2** 进 BIOS，选择 Ubuntu 启动项。
- 如果直接进入了 Windows，说明启动顺序仍是 Windows，再用方式 A。

进入 Ubuntu 桌面后登录，打开“文件”应用（Files）。左侧通常能看到 **Data**（471 GB NTFS 分区），点一下即可挂载，路径一般是：

```text
/media/<你的用户名>/Data
```

也可以在终端确认：

```bash
lsblk -o NAME,SIZE,FSTYPE,LABEL,MOUNTPOINT
```

找到 471.5G、NTFS、LABEL 为 Data 的分区，例如 `/dev/nvme0n1p4`。如果文件管理器没有自动挂载，可以手动挂载：

```bash
sudo mkdir -p /mnt/data
sudo mount -t ntfs3 /dev/nvme0n1pX /mnt/data    # 把 nvme0n1pX 换成上面查到的设备名
ls /mnt/data
```

## 3. 把文件复制到 Ubuntu 家目录并解压

```bash
# 1) 复制算法 zip（把 <用户名> 换成你的 Ubuntu 用户名）
cp "/media/<用户名>/Data/APP/Codex/2026-12-18/ai-1-2/outputs/robomini_alg_v3_改进版_20261218.zip" ~/

# 2) 解压，得到 ~/robomini_alg_v3_改进版
cd ~
unzip robomini_alg_v3_改进版_20261218.zip

# 3) 确认目录结构
ls ~/robomini_alg_v3_改进版
```

说明：zip 里顶层目录名是 `robomini_alg_v3_改进版`（不是 `robomini_alg_v2_...`），解压后进入该目录即可。后续命令都假设工程路径为：

```bash
cd ~/robomini_alg_v3_改进版
```

## 4. 准备官方 `robomini_sim` 仓库

如果 Ubuntu 里还没有官方仓库：

**方式 A（推荐，有网络时）**

```bash
cd ~
git clone https://github.com/tianze-dev/robomini_sim.git
```

**方式 B（离线，从 D 盘解压快照）**

```bash
cd ~
unzip "/media/<用户名>/Data/APP/Codex/2026-12-18/ai-1-2/outputs/robomini_sim_官方源码_20261218.zip" -d ~
# 解压后同样得到 ~/robomini_sim
```

确认目录存在：

```bash
ls ~/robomini_sim
# 应看到 assets、demo、gz_plugins、ros2_ws、scripts、worlds 等
```

## 5. 检查环境，缺什么补什么

先跑预检脚本：

```bash
cd ~/robomini_alg_v3_改进版
bash official_sim/scripts/preflight_check.sh --sim-root ~/robomini_sim
```

脚本会逐项检查：

- 系统是否为 Ubuntu 24.04
- `/opt/ros/jazzy/setup.bash` 是否存在
- `gz` 命令与 Gazebo Harmonic 是否可用
- 官方仓库与编译产物是否存在
- `robomini_sim`、`robomini_interfaces`、`robomini_aim` 三个 ROS 包是否安装
- `aim_node`、`camera_viewer` 是否可执行、launch 文件是否存在
- Python 的 numpy、OpenCV、Pillow
- 是否有图形会话、是否检测到 NVIDIA GPU

### 如果缺少 ROS 2 Jazzy

参考官方文档 https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html ，常用命令如下（需要联网）：

```bash
sudo apt update
sudo apt install -y software-properties-common curl lsb-release gnupg
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-dev-tools
```

### 如果缺少 Gazebo Harmonic 或 ros_gz

官方仓库需要 Gazebo Harmonic（gz-sim 8）以及 ROS 2 的 `ros_gz_bridge`。常用安装方式（需要联网）：

```bash
# Gazebo Harmonic（OSRF 官方软件源）
sudo curl https://packages.osrfoundation.org/gazebo.gpg \
  --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt update
sudo apt install -y gz-harmonic

# ROS 2 的 ros_gz（bridge / sim 接口）
sudo apt install -y ros-jazzy-ros-gz

# 常用构建与 Python 依赖
sudo apt install -y python3-colcon-common-extensions cmake g++ \
  python3-numpy python3-opencv python3-pil
```

如果构建插件时 CMake 提示找不到 `gz-sim8` 等开发包，再补装对应开发包，例如：

```bash
sudo apt install -y libgz-sim8-dev libgz-transport13-dev libgz-msgs10-dev libgz-math7-dev libgz-common5-dev
```

## 6. 构建官方仓库

```bash
cd ~/robomini_sim
bash scripts/build.sh
```

这一步会：

1. 用 cmake 编译并安装 `gz_plugins`（能量机关、灯效、命中判定、云台/发射插件的 `.so`）；
2. 用 `colcon build --symlink-install` 构建 `robomini_interfaces` 与 `robomini_sim`。

看到构建成功、`~/robomini_sim/ros2_ws/install/setup.bash` 生成即可。

## 7. 把算法包装进官方工作区

```bash
cd ~/robomini_alg_v3_改进版
bash official_sim/scripts/install_into_official.sh ~/robomini_sim
```

该脚本会：

- 复制 `official_sim/ros2_ws/src/robomini_aim` 到 `~/robomini_sim/ros2_ws/src/robomini_aim`；
- 执行 `colcon build --symlink-install --packages-select robomini_aim`。

完成后可再检查一次：

```bash
bash official_sim/scripts/preflight_check.sh --sim-root ~/robomini_sim
```

此时所有项应为 `[ OK ]`（没有图形会话时为 `[WARN]`，不影响无头运行）。

## 8. 先启动官方仿真确认能出图

打开终端 1：

```bash
source /opt/ros/jazzy/setup.bash
source ~/robomini_sim/ros2_ws/install/setup.bash
ros2 launch robomini_sim sim.launch.py side:=blue
```

打开终端 2：

```bash
source /opt/ros/jazzy/setup.bash
source ~/robomini_sim/ros2_ws/install/setup.bash

# 检查相机约 60 Hz，云台有反馈
bash ~/robomini_alg_v3_改进版/official_sim/scripts/preflight_check.sh \
  --sim-root ~/robomini_sim --topics

ros2 topic echo /rune/state --once     # 应看到 mode=fixed、stage=0、score=0
```

确认正常后，回到终端 1 按 `Ctrl+C` 停止，准备正式带证据运行。

> 如果官方仿真启动报错或画面黑屏，可尝试指定 CPU 渲染：
> `ros2 launch robomini_sim sim.launch.py side:=blue render_backend:=cpu`
> 或者不加 `gui:=true` 直接用无头模式。

## 9. 正式运行四阶段并留存证据（核心步骤）

进入工程目录，执行一键脚本：

```bash
cd ~/robomini_alg_v3_改进版
bash official_sim/scripts/run_real_gazebo.sh \
  --sim-root ~/robomini_sim --side blue --gui --window --evidence --seconds 180
```

参数说明：

- `--gui`：打开 Gazebo 界面（想看仿真画面时加；无头服务器可去掉）
- `--window`：打开 OpenCV 实时查看窗口（不需要窗口时可去掉）
- `--evidence`：自动创建 `real_run_<时间戳>/`，保存截图、录像、debug、日志
- `--seconds 180`：跑到约 180 秒后自动停止整个 launch（四阶段通常几十秒内完成，留足启动时间）
- 可选 `--render-backend cpu`：NVIDIA/EGL 渲染报错时切 CPU 渲染
- 可选 `--no-viewer`：只看自瞄控制、不录查看画面，CPU 最省

如果只先冒烟 30 秒、不录文件：

```bash
bash official_sim/scripts/run_real_gazebo.sh \
  --sim-root ~/robomini_sim --side blue --seconds 30 --no-record
```

## 10. 运行中或运行后确认是否拿到 40 分

另开一个终端，可实时观察裁判状态：

```bash
source /opt/ros/jazzy/setup.bash
source ~/robomini_sim/ros2_ws/install/setup.bash

# 每按一次回车看一次当前阶段与总分
ros2 topic echo /rune/state --once

# 观察命中回执（按 Ctrl+C 退出）
ros2 topic echo /rune/hit
```

`/rune/state` 中：

- `mode` 依次经过 `fixed` → `random_fixed` → `small` → `big`
- 每个阶段需要 5 个不同靶的有效命中
- 四阶段全部完成时 `score` 应接近或等于 **900**（auto 模式）

运行结束后检查证据目录：

```bash
cd ~/robomini_alg_v3_改进版

# 找到本次证据目录
ls -d real_run_*/

# 查看关键日志（阶段、得分、命中、报错）
grep -iE "stage|score|hit|error|fail|warn" real_run_*/run.log | tail -n 60

# 查看截图与调试文件数量
ls real_run_*/snapshots | head
ls real_run_*/debug | head

# 统计开火事件与运动模型
python3 - <<'PY'
import glob, json
fires = sorted(glob.glob('real_run_*/debug/fire_*.json'))
print('fire json files:', len(fires))
models = {}
for f in fires:
    try:
        d = json.load(open(f, encoding='utf-8'))
    except Exception:
        continue
    m = d.get('motion_model', 'unknown')
    models[m] = models.get(m, 0) + 1
print('motion_model counts:', models)
PY
```

如果能确认四阶段全部完成、`run.log` 有 4 个阶段完成记录、`/rune/state` 最终分数为 900，并且 `snapshots/`、`viewer.mp4`、`debug/` 都有内容，任务 4 的 40 分证据就齐了。

## 11. 常见问题与处理

### Q1. Ubuntu 里看不到或写不了 D 盘（Data）

- 文件管理器左侧点 `Data` 挂载；若提示只读，回 Windows 关闭快速启动（`powercfg /h off`），或彻底关机（Shift+关机）后再进 Ubuntu。
- 也可用 U 盘（exFAT/FAT32）拷贝两个 zip 和最终证据。
- 终端挂载用 `sudo mount -t ntfs3 /dev/nvme0n1pX /mnt/data`，设备名用 `lsblk -f` 确认。

### Q2. Gazebo 启动黑屏、EGL 或 OpenGL 报错

在运行脚本时加 `--render-backend cpu`：

```bash
bash official_sim/scripts/run_real_gazebo.sh \
  --sim-root ~/robomini_sim --side blue --gui --render-backend cpu --window --evidence --seconds 180
```

也可以不带 `--gui` 用无头仿真，仍然会渲染相机图像供算法使用。

### Q3. 没有 `DISPLAY` 或远程 SSH 环境

- 只要不要求弹窗，脚本中的 `viewer_headless` 默认为 true，无头也能录像与截图；
- 不要传 `--window`，也不要传 `--gui`。

### Q4. 识别不到灯或命中不稳

按清单中的顺序调参，先看 `real_run_*/snapshots/` 原图与 `debug/` 开火 JSON：

- 漏检：先调 `d_s_min`、`d_v_min`、`d_min_confidence`，再调 `d_min_fill`、`d_aspect_min`、`d_aspect_max`，保持 `adaptive_fallback:=true`
- 发弹偏早/偏晚：看 `debug/fire_*.json` 的 `delay_to_fire`，微调 `fire_latency_s`
- 若只差一点瞄准精度，可把 `aim_tol_rad` 从 0.0065 调到 0.008–0.010

这些参数都可以直接改 `run_real_gazebo.sh` 后面的 launch 参数，或者用 `ros2 launch robomini_aim aim.launch.py ... aim_tol_rad:=0.009 d_s_min:=95` 传入。

### Q5. 运行到一半没命中或阶段不推进

- 看 `run.log` 与 `/rune/state`，确认是否卡在 `fixed` 阶段；
- 可以手动切阶段测试：`ros2 service call /rune/set_mode robomini_interfaces/srv/SetRuneMode "{mode: small}"`，或 `ros2 service call /rune/next_stage std_srvs/srv/Trigger`；
- 检查是否存在多个 Gazebo 进程互相串扰，先 `pkill -f "gz sim"` 清理后再重跑。

## 12. 把结果拿回 Windows 并更新提交材料

### 如果 D 盘可写

在 Ubuntu 终端把证据目录拷回 Windows 输出目录：

```bash
cd ~/robomini_alg_v3_改进版
cp -r real_run_* "/media/<用户名>/Data/APP/Codex/2026-12-18/ai-1-2/outputs/"
```

### 如果 D 盘只读

- 把 `real_run_*` 拷到 U 盘，带回 Windows；
- 或者打包成一个压缩包上传到网盘/Gitee，再在 Windows 下载；
- 或者至少把 `run.log`、`debug/`、`snapshots/` 和 `viewer.mp4` 保留在 Ubuntu，等能写入时再拷贝。

回到 Windows 后，把 `real_run_<时间戳>/` 的路径告诉我，我可以帮你：

1. 解析 `run.log` 与 `debug/fire_*.json`，确认是否四阶段全完成、有没有异常；
2. 把真实 Gazebo 的截图和视频放到 `outputs/`、`demo/`，自动更新技术文档与结果 JSON；
3. 重新打包最终提交 zip，并核对提交清单。

## 13. 最短操作清单（可直接照抄）

```bash
# Ubuntu 终端 1：复制并解压
cp "/media/<用户名>/Data/APP/Codex/2026-12-18/ai-1-2/outputs/robomini_alg_v3_改进版_20261218.zip" ~/
cd ~ && unzip robomini_alg_v3_改进版_20261218.zip
cp "/media/<用户名>/Data/APP/Codex/2026-12-18/ai-1-2/outputs/robomini_sim_官方源码_20261218.zip" ~/
unzip robomini_sim_官方源码_20261218.zip -d ~

# 环境自检
cd ~/robomini_alg_v3_改进版
bash official_sim/scripts/preflight_check.sh --sim-root ~/robomini_sim

# 构建官方仓库并安装算法包
cd ~/robomini_sim && bash scripts/build.sh
cd ~/robomini_alg_v3_改进版
bash official_sim/scripts/install_into_official.sh ~/robomini_sim
bash official_sim/scripts/preflight_check.sh --sim-root ~/robomini_sim

# 正式运行并留证（约 3 分钟）
bash official_sim/scripts/run_real_gazebo.sh \
  --sim-root ~/robomini_sim --side blue --gui --window --evidence --seconds 180
```

运行结束后的证据目录：`~/robomini_alg_v3_改进版/real_run_<时间戳>/`。

