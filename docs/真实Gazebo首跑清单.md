# 真实 Gazebo 首跑清单（Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic）

> 目标：在官方 `tianze-dev/robomini_sim` 中实跑并录制四阶段击打证据，替换目前来自离线协议验证台（MockRuneSim，非 Gazebo）的截图、视频和结果。
> 预计用时：环境已就绪约 20–40 分钟（含录屏与调参）。

## 0. 前置条件

- Ubuntu 24.04，已按官方 README 安装 ROS 2 Jazzy 与 Gazebo Harmonic，且 `scripts/build.sh` 能成功构建官方仓库；
- 已有官方仓库：`~/robomini_sim`（下文以此路径为例）；
- 本改进版工程已解压，目录记为 `<ALG>`（含 `official_sim/`、`scripts/` 等）。

## 1. 安装算法包

```bash
# 如尚未构建过官方仓库，先按官方 README 完成一次 scripts/build.sh 全量构建
bash <ALG>/official_sim/scripts/install_into_official.sh ~/robomini_sim --full-build
# 已构建过官方仓库时，仅增量构建 robomini_aim：
bash <ALG>/official_sim/scripts/install_into_official.sh ~/robomini_sim

# 环境自检（静态检查：系统、ROS 2 Jazzy、Gazebo、官方包、依赖）
bash <ALG>/official_sim/scripts/preflight_check.sh --sim-root ~/robomini_sim
```

预期输出：`[完成] 构建成功`，且 `~/robomini_sim/ros2_ws/install` 中出现 `robomini_aim`。

## 2. 先确认官方仿真本身正常

```bash
source /opt/ros/jazzy/setup.bash
source ~/robomini_sim/ros2_ws/install/setup.bash
ros2 launch robomini_sim sim.launch.py side:=blue        # 另开终端
ros2 topic hz /camera/image_raw                          # 应约 60 Hz
ros2 topic echo /gimbal_to_vision --once                 # 应持续有云台反馈
# 更完整的话题检查（在第三个终端）：
bash <ALG>/official_sim/scripts/preflight_check.sh --sim-root ~/robomini_sim --topics
```

确认官方示例能正常出图、有云台数据后，Ctrl+C 停止，再进行下一步。

## 3. 一键实跑 + 留证

```bash
cd <ALG>
bash official_sim/scripts/run_real_gazebo.sh \
  --sim-root ~/robomini_sim --side blue --gui --window --evidence --seconds 120
```

- 脚本会自动启动官方仿真、`aim_node` 与 `camera_viewer`；
- 证据保存在 `./real_run_<时间戳>/`：
  - `snapshots/`：周期截图（带中文标注与位姿 HUD）
  - `viewer.mp4`：实时画面录像
  - `debug/`：`aim_node` 调试图与 `fire_*.json`（含 `motion_model`、`delay_to_fire`、`processing_ms` 等）
  - `latest_viewer.json`：最新检测/位姿状态
  - `run.log`：完整终端日志
- `--seconds 120` 会在约 120 s 后自动停止整个 launch（预计足够跑完 fixed → random_fixed → small → big 四阶段；若不够可加大到 180）。

如果只想先小规模冒烟（不保存证据、不开窗口）：

```bash
bash official_sim/scripts/run_real_gazebo.sh --sim-root ~/robomini_sim --side blue --seconds 30 --no-record
```

## 4. 成功判据

- [ ] `run.log` 中四阶段依次完成，`/rune/hit` 有有效命中回执；
- [ ] `latest_viewer.json` 或 `snapshots/` 中能稳定看到 1 个待激活（4 灯）+ 2 个已激活（2 灯）；
- [ ] `debug/fire_*.json` 中 `motion_model`：fixed 为 `static/linear`，small 为 `linear`，big 为 `sine`；
- [ ] 发弹后有效命中，无连续脱靶；四阶段全部完成后官方 auto 分接近满分；
- [ ] `snapshots/` 或 `viewer.mp4` 能看到中文标注、靶心世界坐标、期望枪管角与转角差。

## 5. 常见问题与调参顺序

### 5.1 有画面但检出不到目标 / 误检

1. 先看 `snapshots/` 里的原图：确认灯条颜色、亮度与背景是否存在过曝/反射；
2. 按顺序调 ROS 参数（可在 launch 后追加，或 `ros2 run` 传 `-p`）：
   - `d_s_min`（默认 110）、`d_v_min`（默认 90）：画面偏暗/发灰时适当降低；
   - `d_min_confidence`（默认 0.42）：先降后升，观察是否引入误检；
   - `d_min_fill`（0.52）、`d_aspect_min`（1.25）、`d_aspect_max`（4.6）：运动模糊或透视强时可放宽；
   - 保持 `adaptive_fallback:=true`。
3. 仍不稳：看 `debug/` 中检测框，判断是漏掉灯条还是聚簇失败，必要时在 `config.py` 调灯条几何门限后重新构建。

### 5.2 能识别但打不中 / 发弹偏早偏晚

1. 查看 `debug/fire_*.json` 的 `delay_to_fire`（帧年龄+处理+开火估计）与 `aim_err`；
2. 把 `fire_latency_s` 调到与实际发弹延迟接近（默认 0.012 s）；
3. 检查 `motion_model`：big 阶段若仍选 `linear`，说明样本不足或噪声偏大，可适当放宽 `aim_tol_rad` 或检查帧率是否稳定 60 Hz；
4. 必要时把 `aim_tol_rad` 从 0.0065 微调到 0.008–0.010（约 0.46°–0.57°，命中半径 117.5 mm 对应约 3°，余量充足）；
5. 避免一次改多个参数，每次只改一项并保存证据目录。

### 5.3 CPU 占用高 / 掉帧

- 保持 `viewer_stride:=2`（默认）；`aim_node` 始终逐帧处理；
- 机器较弱时可加 `--no-viewer` 只跑自瞄；需要录画面时再开 viewer；
- `run.log` 中若出现“单帧处理超过 15 ms”告警，多为 viewer 与 aim 同时做 PnP，先隔帧或关闭 viewer 窗口。

### 5.4 红方测试

```bash
bash official_sim/scripts/run_real_gazebo.sh --sim-root ~/robomini_sim --side red --gui --window --evidence --seconds 120
```

## 6. 实跑完成后要做的事

1. 从 `real_run_<时间戳>/` 中选取：
   - 四阶段代表截图（4 张）→ 替换 `outputs/sim_stage1..4_帧.png` 或新增真实 Gazebo 截图；
   - `viewer.mp4` → 替换 `demo/算法演示视频.mp4`（或保存为 `demo/真实Gazebo演示.mp4` 并在文档中注明）；
   - `debug/` 与 `run.log` → 作为附录证据保留；
2. 记录真实 Gazebo 最终成绩（阶段命中/得分），更新 `outputs/sim_result.json` 或新增 `outputs/real_gazebo_result.md`；
3. 更新技术文档与 README：把“离线协议验证台（非 Gazebo）”表述改为“真实 Gazebo 实测”，并写明实跑日期、环境版本（Ubuntu/ROS 2/Gazebo）与最终得分；
4. 重新生成文档（需要 python-docx、beautifulsoup4）：

```bash
python scripts/make_doc_assets.py
python scripts/build_tech_doc.py
python scripts/build_docx.py
```

5. 提交 Git 并推送：

```bash
git add -A
git commit -m "docs/evidence: 真实 Gazebo 实跑证据与结果更新"
git remote add origin <仓库地址>
git push -u origin main
```

## 7. 交付前最终检查

- [ ] 任务 1 红蓝两套标注图与 JSON 正常
- [ ] 任务 2 有真实 Gazebo 相机画面截图与录像（或保留离线演示并明确标注）
- [ ] 任务 3 位姿与转角结果、精度统计正常
- [ ] 任务 4 真实 Gazebo 四阶段录制与阶段截图齐全
- [ ] 技术文档 DOCX/HTML 数字与证据一致、无“mock 冒充官方仿真”表述
- [ ] Git 仓库已推送，文档中填有仓库地址
- [ ] 压缩包不包含临时目录与缓存

---

> 本清单与 `算法作品评审与改进说明.md` 配套使用。遇到问题时，优先保留 `run.log`、`debug/`、`snapshots/` 三类证据，再按 `5` 节顺序调参。

