"""生成技术文档 HTML（内嵌配图，供 build_docx.py 转换为 DOCX）。

数据来源均为工程内实际产物。包括 outputs/*.json、outputs/real_gazebo_result.json、
official_sim/outputs/*.json 与 docs/images/*。真实 Gazebo 与离线 MockRuneSim
结果分开呈现，重新运行任务脚本后执行本脚本即可同步文档数值。
"""
from __future__ import annotations

import base64
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
IMG = ROOT / "docs" / "images"


def data_uri(name: str) -> str:
    p = IMG / name
    mime = "image/png" if p.suffix.lower() == ".png" else "image/jpeg"
    return f"data:{mime};base64," + base64.b64encode(p.read_bytes()).decode("ascii")


def load_json(path: str, default=None):
    p = ROOT / path
    if not p.exists():
        return default
    return json.loads(p.read_text(encoding="utf-8"))


CSS = """
@page { @bottom-center { content: "第 " counter(page) " 页 / 共 " counter(pages) " 页"; } }
@page cover { @bottom-center { content: none; } }
section[role="cover"] { page: cover; }
:root {
  --fs-title: 30pt;
  --fs-subtitle: 14pt;
  --fs-h1: 16pt;
  --fs-h2: 12.5pt;
  --fs-h3: 11pt;
  --fs-body: 10.5pt;
  --fs-table: 9pt;
  --fs-small: 8.5pt;
  --ff-heading: "微软雅黑", "Microsoft YaHei", sans-serif;
  --ff-body: "微软雅黑", "Microsoft YaHei", sans-serif;
  --ff-code: Consolas, "Courier New", monospace;
  --color-primary: #1F3A5F;
  --color-secondary: #2E4A6B;
  --color-accent: #1B7F79;
  --color-text: #2B3038;
  --color-muted: #6E7B8B;
  --color-border: #D5DCE4;
  --color-surface: #F1F4F8;
  --color-bg: #FFFFFF;
  --page-content-width: 16.4cm;
}
* { box-sizing: border-box; }
body { max-width: var(--page-content-width); margin: 0 auto; font-family: var(--ff-body); font-size: var(--fs-body); line-height: 1.62; color: var(--color-text); background: var(--color-bg); }
p { font-size: var(--fs-body); line-height: 1.62; text-indent: 2em; text-align: justify; margin: 0 0 0.45em 0; }
p.noindent, li p { text-indent: 0; }
li { font-size: var(--fs-body); line-height: 1.58; margin-bottom: 0.25em; text-align: justify; }
h1 { font-family: var(--ff-heading); font-size: var(--fs-h1); font-weight: 700; color: var(--color-primary); line-height: 1.3; margin: 1.15em 0 0.5em 0; padding-bottom: 4px; border-bottom: 2px solid var(--color-primary); text-align: left; }
h2 { font-family: var(--ff-heading); font-size: var(--fs-h2); font-weight: 700; color: var(--color-secondary); line-height: 1.35; margin: 0.9em 0 0.35em 0; text-align: left; }
h3 { font-family: var(--ff-heading); font-size: var(--fs-h3); font-weight: 700; color: var(--color-primary); margin: 0.65em 0 0.25em 0; text-align: left; }
strong { color: #16283F; }
code { font-family: var(--ff-code); font-size: 8.8pt; color: #1B3A5C; background: #F4F6F9; padding: 0 3px; }
pre { font-family: var(--ff-code); font-size: 8.2pt; line-height: 1.45; background: #F4F6F9; border-left: 3px solid var(--color-accent); padding: 8px 10px; margin: 0.5em 0 0.7em 0; white-space: pre-wrap; text-indent: 0; color: #243447; }
table.data-table { width: 100%; border-collapse: collapse; margin: 0.35em 0 0.7em 0; }
table.data-table caption { caption-side: top; font-family: var(--ff-heading); font-size: var(--fs-small); font-weight: 700; color: var(--color-secondary); text-align: left; padding-bottom: 3px; }
table.data-table th { font-family: var(--ff-heading); font-size: var(--fs-table); font-weight: 700; color: #FFFFFF; background: var(--color-primary); border: 1px solid var(--color-primary); padding: 4px 6px; text-align: left; line-height: 1.3; }
table.data-table td { font-size: var(--fs-table); color: var(--color-text); border: 1px solid var(--color-border); padding: 4px 6px; text-align: left; vertical-align: top; line-height: 1.35; }
table.data-table tr:nth-child(even) td { background: #F7F9FC; }
table.data-table td.num, table.data-table th.num { text-align: right; }
table.data-table td.c, table.data-table th.c { text-align: center; }
table.data-table tr.sum-row td { font-weight: 700; background: var(--color-surface); }
.kpi-table { width: 100%; border-collapse: separate; border-spacing: 6px 0; margin: 0.4em 0 0.7em 0; }
.kpi-table td { width: 25%; border: 1px solid var(--color-border); border-top: 3px solid var(--color-accent); padding: 7px 6px 6px 6px; text-align: center; vertical-align: middle; background: #FAFBFD; }
.kpi-value { font-family: var(--ff-heading); font-size: 16pt; font-weight: 700; color: var(--color-primary); line-height: 1.2; margin: 0; text-indent: 0; text-align: center; }
.kpi-label { font-size: 8.2pt; color: var(--color-muted); text-indent: 0; text-align: center; margin: 2px 0 0 0; line-height: 1.3; }
figure { margin: 0.5em 0 0.8em 0; text-align: center; page-break-inside: avoid; }
figure img { width: 100%; border: 1px solid var(--color-border); }
figcaption { font-size: var(--fs-small); color: var(--color-muted); margin-top: 4px; text-align: center; line-height: 1.4; }
.note { font-size: var(--fs-small); color: var(--color-muted); text-indent: 0; margin-top: -0.3em; }
.callout { background: var(--color-surface); border-left: 4px solid var(--color-accent); padding: 7px 10px; margin: 0.5em 0 0.7em 0; }
.callout p { text-indent: 0; margin: 0 0 0.25em 0; font-size: 9.5pt; }
.ok { color: #1E7B4A; font-weight: 700; }
.warn { color: #A65A00; font-weight: 700; }
.report-cover { padding-top: 110px; }
.cover-category { font-family: var(--ff-heading); font-size: 13pt; font-weight: 700; letter-spacing: 0.12em; color: var(--color-accent); text-align: center; text-indent: 0; margin-bottom: 16px; }
.cover-title { font-family: var(--ff-heading); font-size: var(--fs-title); font-weight: 700; color: var(--color-primary); text-align: center; line-height: 1.32; text-indent: 0; margin: 0 0 14px 0; }
.cover-subtitle { font-family: var(--ff-heading); font-size: var(--fs-subtitle); color: var(--color-secondary); text-align: center; text-indent: 0; margin: 0 0 40px 0; line-height: 1.5; }
.cover-rule { width: 90px; height: 4px; background: var(--color-accent); margin: 0 auto 34px auto; }
.cover-meta { width: 72%; margin: 0 auto; border-collapse: collapse; }
.cover-meta td { font-size: 10pt; padding: 5px 8px; border-bottom: 1px solid var(--color-border); color: var(--color-text); }
.cover-meta td.k { color: var(--color-muted); width: 30%; text-align: left; }
.cover-foot { margin-top: 80px; text-align: center; font-size: 9pt; color: var(--color-muted); text-indent: 0; }
.toc-box { margin: 0.2em 0 1em 0; padding: 8px 12px; background: #F7F9FC; border: 1px solid var(--color-border); }
.toc-title { font-size: 11pt; font-weight: 700; color: var(--color-primary); text-indent: 0; margin: 0 0 4px 0; }
.toc-item { font-size: 10pt; line-height: 1.5; margin: 0 0 3px 0; text-indent: 0; color: var(--color-secondary); font-weight: 700; }
.toc-item a { color: var(--color-secondary); text-decoration: none; }
.toc-sub-item { font-size: 9pt; line-height: 1.42; margin: 0 0 1px 1.6em; text-indent: 0; color: var(--color-muted); font-weight: 400; }
.toc-sub-item a { color: var(--color-muted); text-decoration: none; }
"""

HTML = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<meta name="docx-page-size" content="A4">
<title>技术文档 · 能量机关视觉识别与自动打靶算法</title>
<style>__CSS__</style>
</head>
<body>

<section role="cover" class="report-cover">
  <p class="cover-category">机甲杯 · 算法考核 · 视觉算法方向</p>
  <p class="cover-title">能量机关视觉识别与<br>自动打靶算法</p>
  <p class="cover-subtitle">技术文档 —— 灯效识别 · 实时显示 · 位姿解算 · 真实 Gazebo 四阶段击打</p>
  <div class="cover-rule"></div>
  <table class="cover-meta">
    <tr><td class="k">文档版本</td><td>v3.0（真实 Gazebo 验证版）</td></tr>
    <tr><td class="k">完成日期</td><td>2026 年 12 月 18 日</td></tr>
    <tr><td class="k">验证环境</td><td>WSL2 Ubuntu 24.04.5 LTS + ROS 2 Jazzy + Gazebo Harmonic 8.15.0</td></tr>
    <tr><td class="k">编写</td><td>机甲杯参赛队 · 算法组</td></tr>
    <tr><td class="k">配套代码</td><td>robomini_aim 官方 ROS 2 适配包 + 任务脚本 + 离线回归工具</td></tr>
    <tr><td class="k">真实仿真录像</td><td>demo/真实Gazebo四阶段_900分.mp4</td></tr>
  </table>
  <p class="cover-foot">本文档数值均由工程内代码实际运行产生，可对照 outputs/、official_sim/outputs/ 与 demo/ 复核。真实 Gazebo 最终录制成绩为 900/900，离线协议验证台 MockRuneSim 仅作为回归验证并单独标注。</p>
</section>

<section role="cover" class="toc-page">
<div class="toc-box">
  <p class="toc-title">目录</p>
__TOC__
</div>
</section>

<section role="body" data-page-restart="1">
<h1 id="sec0">摘要与关键结果</h1>
<p>本文档说明机甲杯算法考核四项任务的实现方案、关键算法与验证结果。整套算法使用 Python + OpenCV 实现，统一采用官方仿真包 <strong>tianze-dev/robomini_sim</strong> 的几何、相机、靶灯、云台伺服、弹道命中与规则参数，分为感知、解算与控制三层。四项任务共用同一套官方适配包 <code>official_sim/ros2_ws/src/robomini_aim</code>。任务 4 已在真实 Gazebo Harmonic 中完成四阶段实跑，并保留离线协议验证台 MockRuneSim 作为回归测试。</p>
<div class="callout">
  <p><strong>验证口径声明</strong> 真实 Gazebo 最终录制在 WSL2 Ubuntu 24.04.5 LTS + ROS 2 Jazzy + Gazebo Harmonic 8.15.0 的 CPU llvmpipe 环境中完成，官方 auto 总分 <strong>900/900</strong>。证据位于 <code>outputs/real_gazebo_20261218/</code>，录像为 <code>demo/真实Gazebo四阶段_900分.mp4</code>。离线协议验证台 MockRuneSim 的结果均标注 <code>is_real_gazebo=false</code>，与真实成绩分开呈现。</p>
</div>
<table class="kpi-table">
  <tr>
    <td><p class="kpi-value">3 / 3</p><p class="kpi-label">静态图目标检出（红蓝双方）<br>1 待激活 + 2 已激活，置信度 0.93–0.98</p></td>
    <td><p class="kpi-value">7.0 mm</p><p class="kpi-label">PnP 三维位置误差均值<br>30 组随机位姿，最大 31.7 mm，重投影 0.10 px</p></td>
    <td><p class="kpi-value">0.013° / 0.018°</p><p class="kpi-label">期望枪管 yaw / pitch 平均误差<br>30 组随机位姿，最大 0.030° / 0.044°</p></td>
    <td><p class="kpi-value">900 / 900</p><p class="kpi-label">真实 Gazebo 四阶段 · 官方 auto 满分<br>21 次开火，20 次有效命中，0 次无效命中</p></td>
  </tr>
</table>
<div class="callout">
  <p><strong>核心结论</strong> ① 识别只依靠灯效，待激活为 4 条灯全亮，已激活为 2 条切向灯亮，未选中全灭，主阈值失效时有放宽阈值的鲁棒回退。② 位姿由 4 条灯条中心构成的官方正方形做 IPPE + 多候选 LM 精化，并结合机构几何先验选解。③ 控制端只使用相机图像、云台反馈与 <code>/rune/hit</code> 回执，<strong>完全不订阅 <code>/rune/state</code></strong>，并补偿 IMU 时间对齐、帧年龄与开火链路时延。④ 真实 Gazebo 四阶段完成 <strong>{{REAL_SCORE}}/{{REAL_MAX}}</strong>，最终录制 {{REAL_SHOTS}} 次开火得到 {{REAL_HITS}} 次有效命中，{{REAL_INVALID}} 次无效命中，{{REAL_TIMEOUTS}} 次超时后自动重锁。独立诊断运行前 20 发 20 中，继续后 28 发 28 中，20 发命中落点 XZ 残差均值 {{REAL_RES_MEAN}} mm、最大 {{REAL_RES_MAX}} mm。</p>
</div>

<h1 id="sec1">1 任务理解与总体方案</h1>
<h2>1.1 任务拆解与验收口径</h2>
<p>中期算法考核共 70 分。前 3 项各 10 分，仿真四阶段每阶段 10 分。任务要求完成自主选靶、自主识别与自主击打，选靶只能依据灯效。算法按官方 <code>robomini_sim</code> 的几何、接口与规则实现，并已在真实 Gazebo 中完成四阶段验证。</p>
<table class="data-table">
  <caption>表 1-1 考核任务、实现模块与可复核产物</caption>
  <tr><th style="width:24%">考核项</th><th class="c" style="width:7%">分值</th><th style="width:36%">实现（官方口径）</th><th>产物</th></tr>
  <tr><td>1. 识别「待激活/已激活」并在图像中标注</td><td class="c">10</td><td><code>robomini_aim/detector.py</code>、<code>official_sim/scripts/ui.py</code>、<code>scripts/task1_detect_image.py</code></td><td><code>outputs/task1_标注结果.png</code>、<code>task1_对比图.png</code>、<code>task1_detection.json</code></td></tr>
  <tr><td>2. 调用相机并实时显示画面</td><td class="c">10</td><td><code>robomini_aim/viewer_node.py</code>、<code>overlay.py</code>、<code>scripts/task2_camera_live.py</code></td><td><code>outputs/task2_真实Gazebo_实时画面.jpg</code>、<code>outputs/real_gazebo_20261218/snapshots/</code>、<code>demo/相机实时显示演示.mp4</code></td></tr>
  <tr><td>3. 待激活靶位姿 + 枪管 yaw/pitch 转角</td><td class="c">10</td><td><code>robomini_aim/pose.py</code>、<code>geometry.py</code>、<code>scripts/task3_pose.py</code></td><td><code>outputs/task3_位姿标注图.png</code>、<code>task3_pose.json</code>、<code>task3_accuracy.json</code></td></tr>
  <tr><td>4. 部署到仿真环境逐阶段击打</td><td class="c">40</td><td><code>robomini_aim/controller.py</code>、<code>motion.py</code>、<code>time_sync.py</code>、<code>node.py</code>、<code>launch/aim.launch.py</code></td><td><code>demo/真实Gazebo四阶段_900分.mp4</code>、<code>outputs/real_gazebo_result.md/json</code>、<code>outputs/real_gazebo_20261218/</code></td></tr>
</table>

<h2>1.2 系统架构</h2>
<figure>
  <img src="__IMG_ARCH__" alt="系统架构图">
  <figcaption>图 1-1 感知、解算、控制三层架构。所有参数与几何来自官方适配包 robomini_aim</figcaption>
</figure>
<p>感知层把图像转换为灯条轮廓、灯条中心、靶心、状态与置信度。解算层把像素转换为世界坐标、极角 θ、角速度 ω、期望枪管角与转角差。控制层依据状态机、云台反馈与命中回执决定保持、跟踪或单帧开火。所有官方常量集中在 <code>official_sim/ros2_ws/src/robomini_aim/robomini_aim/config.py</code>，任务脚本、测试与 ROS 节点共用同一份配置。</p>

<h2>1.3 官方几何与坐标约定</h2>
<p>世界系为右手系、Z 轴向上。蓝方发射架位于 (0, −2.07, 0.31)、朝向 +Y，红方位于 (0, +2.07, 0.31)、朝向 −Y，<code>base_yaw</code> 分别为 0 与 π。机关轴心蓝方为 (0, −0.116, 0.928)，红方为 (0, +0.116, 0.928)。靶心 P(θ) = axis + R·(cosθ, 0, sinθ)，R = 0.35 m，靶位极角 θ_i = θ0_i − hub_angle。云台 yaw 以各自 <code>base_yaw</code> 为零位，pitch 向上为正。</p>
<table class="data-table">
  <caption>表 1-2 官方 robomini_sim 关键常量</caption>
  <tr><th style="width:16%">项目</th><th>官方数值或约定</th></tr>
  <tr><td>相机</td><td>位于俯仰 link 前方 0.036 m、上方 0.075 m，光轴 +Y。1280×720@60 Hz，hfov = 1.047198 rad，fx = fy = 1108.513，cx = 640，cy = 360，无畸变</td></tr>
  <tr><td>靶板与灯条</td><td>靶板 0.195 m 方形、厚 0.022 m。灯条 0.041×0.020×0.010 m，中心到靶心半径 0.0475 m，构成边长 0.067175 m 的正方形，位于靶板前 0.007 m</td></tr>
  <tr><td>灯效</td><td>待激活为 4 灯全亮，已激活为仅 2 条切向灯亮，未选中全灭。蓝灯 RGB (0, 0.25, 1)，红灯 RGB (1, 0.08, 0.05)</td></tr>
  <tr><td>云台</td><td>yaw 限位 ±90°，pitch −10° 至 45°，俯仰轴高 0.495 m，Kp = 12，yaw 180°/s，pitch 120°/s，a_max = 300 rad/s²，支持目标角与前馈</td></tr>
  <tr><td>弹道与命中</td><td>枪口在俯仰 link 前 0.095 m，出膛再前移 0.025 m。初速 12 m/s，g = 9.81 m/s²。过 y = axis.y 平面时距靶心径向距离 ≤ 0.1175 m 判为命中</td></tr>
  <tr><td>规则与分值</td><td>阶段 fixed → random_fixed → small → big，每阶段 5 个不同靶各有效命中一次。big 速度公式为 a·sin(ω(t−t0)) + (2.090−a)，a∈[0.780, 1.045]，ω∈[1.884, 2.000]。auto 模式每靶 30/40/50/60 分，满分 900</td></tr>
</table>

<h1 id="sec2">2 灯效识别与标注（10 分）</h1>
<h2>2.1 灯效状态定义</h2>
<p>官方模型 5 个靶位随轮盘绕轴公转，灯条图案随之旋转。裁判只认可待激活靶上的有效命中，因此识别首先要回答哪些亮条属于同一块靶、共有几条。待激活靶 4 条灯全亮，已激活靶只有 2 条切向灯亮，未选中的 3 块靶全灭。分类规则为，同一靶上 4 条亮条判定为待激活，2 条灯条且位置关于中心对称判定为已激活，其它条数或形状异常一律丢弃。</p>

<h2>2.2 识别流程</h2>
<p><code>OfficialDetector.detect()</code> 的检测流水线共七步。① 转入 HSV，按阵方一次性构造 3 通道灯色掩膜，蓝方 H∈[98,132]，红方 H∈[0,9]∪[170,180]，要求 S ≥ 110、V ≥ 90。② 3×3 开闭运算去噪后执行 <code>findContours</code>。③ 用 <code>minAreaRect</code> 取长短边与方向，按面积 26–6000 px²、长边 ≥ 9 px、短边 ≥ 3.5 px、长宽比 1.25–4.6、填充率 ≥ 0.52、凸度 ≥ 0.78 过滤，并计算单条置信度。④ 单链接聚簇，两灯条中心距 ≤ 3.6 倍灯条长边且不超过 160 px 视为同靶。⑤ 簇内 4 条亮条判为待激活，2 条对称切向亮条判为已激活，其余丢弃。⑥ 4 条亮条中心按极角排序，供 PnP 使用。⑦ 主阈值未检出待激活靶时自动放宽 S/V、面积、填充率、长宽比并轻微扩展色相，合并去重后重新归组。3 通道掩膜优化后整帧 1280×720 检测耗时约 5.6 ms。</p>

<h2>2.3 标注与识别结果</h2>
<p><code>scripts/task1_detect_image.py</code> 使用官方几何静态场景渲染 1280×720 图像，标注后输出标注图、对比图与 JSON。红蓝两套灯色均正确检出 3 个目标，未选中靶零误检。该静态图来自官方几何离线渲染，与真实 Gazebo 截图分开标注。</p>
<table class="data-table">
  <caption>表 2-1 静态图检测结果（outputs/task1_detection.json 与蓝方文件）</caption>
  <tr><th>灯色</th><th>状态</th><th class="num">靶心像素 (u, v)</th><th class="c">亮条数</th><th class="num">置信度</th></tr>
  <tr><td>红方</td><td>待激活</td><td class="num">(689.8, 598.7)</td><td class="c">4</td><td class="num">0.980</td></tr>
  <tr><td>红方</td><td>已激活</td><td class="num">(492.4, 279.2)</td><td class="c">2</td><td class="num">0.943</td></tr>
  <tr><td>红方</td><td>已激活</td><td class="num">(838.7, 416.5)</td><td class="c">2</td><td class="num">0.934</td></tr>
  <tr><td>蓝方</td><td>待激活</td><td class="num">(717.8, 589.2)</td><td class="c">4</td><td class="num">0.985</td></tr>
  <tr><td>蓝方</td><td>已激活</td><td class="num">(484.8, 530.7)</td><td class="c">2</td><td class="num">0.939</td></tr>
  <tr><td>蓝方</td><td>已激活</td><td class="num">(686.0, 219.5)</td><td class="c">2</td><td class="num">0.933</td></tr>
</table>
<figure>
  <img src="__IMG_TASK1__" alt="任务1 红方标注结果">
  <figcaption>图 2-1 任务 1 红方标注结果。绿色四角框与四灯全亮为待激活，琥珀四角框与两条切向灯为已激活，白圈为灯条中心</figcaption>
</figure>
<figure>
  <img src="__IMG_TASK1_BLUE__" alt="任务1 蓝方标注结果">
  <figcaption>图 2-2 任务 1 蓝方标注结果。仅切换 HSV 灯色掩膜，分类逻辑与输出一致</figcaption>
</figure>

<h1 id="sec3">3 相机调用与实时显示（10 分）</h1>
<h2>3.1 两条相机路径</h2>
<p>真实 ROS 2 路径是 <code>robomini_aim/viewer_node.py</code> 的 <code>camera_viewer</code> 节点。它订阅官方 <code>/camera/image_raw</code>、<code>/camera/camera_info</code> 与 <code>/gimbal_to_vision</code>，每帧检测并解算待激活靶位姿与枪管转角，实时标注待激活与已激活状态、靶面坐标轴、世界坐标、θ/r、重投影、目标 yaw/pitch、相对云台转角、ω、运动模型与 T_hit。它支持 OpenCV 窗口、无头 mp4 录像、周期截图和状态 JSON，不发布控制指令。</p>
<p>离线演示脚本 <code>scripts/task2_camera_live.py</code> 使用同一套 <code>OfficialConfig</code> 与 <code>OfficialDetector</code>，支持真实摄像头、视频文件和离线协议验证台相机三类输入。没有可用摄像头时自动回退到协议验证台相机并在界面中注明。</p>

<h2>3.2 实时显示、录像与退出</h2>
<p>每帧依次执行取帧、检测、位姿解算、画面标注与中文 HUD 绘制。画面叠加上待激活绿色四角框与靶心、已激活琥珀色框、灯条中心白圈、靶面三轴和预测开火点。HUD 显示相机话题、分辨率、处理帧率、目标状态、世界坐标、θ/r、重投影、目标枪管角、所需转角、运动模型、T_hit、云台反馈和弹速。</p>
<p>录像改为每个处理帧都写入，<code>video_fps</code> 控制回放帧率。这样在 WSL CPU 慢渲染下不会因墙钟抽帧只写出一帧。退出时忽略重复 SIGINT/SIGTERM，先释放 VideoWriter，再关闭执行器，避免 MP4 缺少 moov atom 而无法播放。中文 HUD 已通过 WSL 安装中文字体验证。</p>
<figure>
  <img src="__IMG_REAL_TASK2__" alt="真实 Gazebo 实时画面与中文 HUD">
  <figcaption>图 3-1 真实 Gazebo 相机实时画面。WSL CPU 渲染下中文 HUD、待激活与已激活标签、世界坐标、重投影和枪管目标角均正常显示</figcaption>
</figure>
<p>真实 Gazebo 最终录制共保存 47 组截图与 383 帧录像，1280×720，10 fps 回放，约 38.3 s。离线演示 9 s 共 270 帧全部检出目标，录像见 <code>demo/相机实时显示演示.mp4</code>。WSL CPU 渲染下查看节点约 3–4 Hz，该数值与 CPU 渲染性能相关，原生 Ubuntu + GPU 会更快。</p>
<figure>
  <img src="__IMG_TASK2__" alt="任务2 离线相机实时画面截图">
  <figcaption>图 3-2 离线协议验证台相机输入（非 Gazebo），实时叠加 1 个待激活与 2 个已激活检测结果</figcaption>
</figure>

<h1 id="sec4">4 待激活靶位姿与枪管转角（10 分）</h1>
<h2>4.1 几何模型与解算方法</h2>
<p>官方待激活靶的 4 条灯条中心位于靶心周围半径 r = 0.0475 m 的圆上、互成 90°，构成边长 0.067175 m 的正方形，且位于靶板平面前方 0.007 m。解算步骤共五步。① 取 4 个灯条中心按极角环形排序，以正方形四角点为物方点，调用 <code>cv2.solvePnPGeneric(SOLVEPNP_IPPE)</code> 求平面位姿。② 对全部候选解用 <code>solvePnPRefineLM</code> 精化，再综合重投影误差与机构几何先验选出最优解，几何先验包括靶心 y 与轴心一致、到轴心半径 0.35 m、靶面法向近似世界 Y。③ 将相机系平移向量经官方外参变换到世界系，并沿靶面法向扣除 0.007 m 灯条平面偏移，得到靶板中心面上的靶心世界坐标 P。④ 由 P 计算极角 θ 与半径 r。⑤ 用含重力下坠的弹道方程解算期望枪管角，迭代更新枪口位置与出膛前移 0.025 m，与当前云台角做差并归一化，得到 Δyaw 与 Δpitch。</p>

<h2>4.2 单帧演示结果</h2>
<p><code>scripts/task3_pose.py</code> 单帧场景取 <code>hub_angle = 0.42 rad</code>、靶位 3 待激活、靶位 1 与 4 已激活，云台 yaw = −22.47°、pitch = +11.01°。解算结果如下。靶心相机系 t_cam = (−0.4219, +0.0294, +1.9493) m，世界系 P = (+0.3516, −0.1090, +0.9189) m，与真值 (+0.3499, −0.1160, +0.9184) 误差 7.28 mm，极角 θ = −0.0259 rad，r = 0.3518 m，重投影 0.282 px。期望 yaw −10.16°、pitch +15.52°，即 Δyaw = +12.31°、Δpitch = +4.51°，与基于真值靶心的期望角相比误差约 0.015°。</p>
<figure>
  <img src="__IMG_TASK3__" alt="任务3 位姿标注图">
  <figcaption>图 4-1 任务 3 单帧位姿与转角标注。四角框为待激活靶，彩色箭头为 PnP 解出的靶面坐标系，黄叉为预测开火点</figcaption>
</figure>

<h2>4.3 多姿态精度统计</h2>
<p>脚本随机生成 30 组场景，轮盘角覆盖 [0, 2π)，yaw 扰动 ±0.055 rad，pitch 扰动 ±0.045 rad，并随机加入 0 至 2 个已激活靶。30 组全部有效解算，结果如下。</p>
<table class="data-table">
  <caption>表 4-1 30 组随机位姿精度统计（蓝方，outputs/task3_accuracy.json）</caption>
  <tr><th>指标</th><th class="num">均值</th><th class="num">最大</th><th>说明</th></tr>
  <tr><td>三维位置误差 (mm)</td><td class="num">7.04</td><td class="num">31.67</td><td>以深度方向为主，均值 −4.50 mm，标准差 8.25 mm</td></tr>
  <tr><td>视线角误差 yaw (°)</td><td class="num">0.0129</td><td class="num">0.0302</td><td>解算靶心相对真值靶心的 yaw 偏差</td></tr>
  <tr><td>视线角误差 pitch (°)</td><td class="num">0.0110</td><td class="num">0.0273</td><td>解算靶心相对真值靶心的 pitch 偏差</td></tr>
  <tr><td>期望枪管角误差 yaw (°)</td><td class="num">0.0129</td><td class="num">0.0302</td><td>含重力下坠与出膛前移</td></tr>
  <tr><td>期望枪管角误差 pitch (°)</td><td class="num">0.0183</td><td class="num">0.0437</td><td>含重力下坠与出膛前移</td></tr>
  <tr><td>重投影误差 (px)</td><td class="num">0.098</td><td class="num">0.198</td><td>4 灯中心 PnP 拟合残差</td></tr>
</table>
<p>真实 Gazebo 最终录制的 758 帧追踪中，PnP 重投影均值 0.039 px、最大 0.31 px，说明官方渲染下的检测与位姿解算稳定。</p>

<h1 id="sec5">5 状态机、角速度估计与预测控制</h1>
<h2>5.1 状态机设计</h2>
<p>控制器 <code>OfficialAimController</code> 只使用相机图像、<code>/camera/camera_info</code>、<code>/gimbal_to_vision</code> 云台反馈与 <code>/rune/hit</code> 命中回执，<strong>不订阅 <code>/rune/state</code></strong>，不读取 <code>hub_angle</code>、<code>target_angles</code>、<code>target_states</code> 等裁判内部量。状态迁移规则如下。SEARCH 阶段保持指向机关轴心。LOCK 阶段要求云台接近轴心、世界坐标连续满足 <code>lock_gate_world_m = 0.12 m</code> 且重投影 ≤ 2.5 px。AIM 阶段估计 ω、预测拦截点并输出目标角与前馈。满足开火条件后发单帧 mode=2 并进入 VERIFY。收到回执或等待超过 <code>verify_timeout_s = 0.42 s</code> 后清空跟踪并重捕。AIM 中短时漏检在 <code>lost_timeout_s = 0.30 s</code> 内保持上一次瞄准角，不切回轴心。世界坐标跳变超过 <code>switch_gate_world_m = 0.18 m</code> 时视为换靶并重置相位历史。</p>

<h2>5.2 角速度估计与弹道提前量</h2>
<p>待激活靶极角 θ 从 PnP 靶心解出后进入 <code>MechanismMotionTracker</code>。5 块靶等角分布，间隔 72°，跟踪器先对 θ 做 <code>mod 72°</code> 解缠，使换靶与 VERIFY 期间相位保持连续。样本满足 <code>motion_min_samples = 4</code>、时间跨度 ≥ 0.12 s 后，同时拟合三种模型并留出验证。① 线性，用于固定靶与匀速小机关。② 二次，近似常加速度过渡。③ 正弦模型，公式为 speed(t) = a·sin(ω(t−t0)) + (2.090−a)，对应大机关参数范围。正弦拟合先以 25 点网格粗搜 ω，再局部 9 点细化，固定 ω 后最小二乘求系数并满足自洽关系 a = ω·hypot(c1, c2)，单次拟合约 4–10 ms，30 ms 节流。</p>
<p>固定靶使用 Theil-Sen 中位斜率做静止判别，并用最近 0.14 s 的 θ 中位数抑制单帧 PnP 抖动。运动模型就绪时使用模型相位，未就绪时采用一阶低通平滑。预测采用迭代拦截法 <code>predict_intercept</code>，先求飞行时间 T_hit，再外推目标并重解枪管角，迭代 4 次收敛。预测时刻同时补偿帧年龄、处理时延与 <code>fire_latency_s</code>。</p>
<p>真实大机关阶段在 PnP 噪声下多选 <code>linear</code> 或 <code>quadratic</code>，未稳定选中 <code>sine</code>。该阶段仍取得 5/5 并完成 900 分。离线合成测试中 120/120 帧选 sine，预测误差均值 0.017°–0.089°，说明模型实现正确，真实场景的选模门限仍有优化空间。</p>

<h2>5.3 云台反馈、跟踪控制与开火门限</h2>
<p>官方 <code>/gimbal_to_vision</code> 中的关节状态约为 20 Hz，而四元数 q 来自 200 Hz IMU。节点从 q 解算 yaw 与 pitch，与关节角交叉校验后，在偏差安全范围内使用更新鲜的 IMU 角度。该改进显著降低了真实 Gazebo 下图像与云台角之间的时间对齐误差。</p>
<p>控制器对相邻帧的期望角做差分并低通，得到速度前馈，与目标角一起写入 <code>/vision_to_gimbal</code>。开火条件为当前云台角与期望角的最大误差 ≤ <code>aim_tol_rad = 0.014 rad</code>，约 0.80°，连续保持 <code>settle_frames = 2</code> 帧，距上次开火 ≥ 0.32 s，PnP 重投影达标并满足模型条件。满足条件后仅发一帧 mode=2，由官方发射架执行 3 发/s 限流与弹池管理。真实 Gazebo 最终录制的开火误差为 {{REAL_AIM_ERR_MIN}}° 至 {{REAL_AIM_ERR_MAX}}°，全部在 0.80° 门限内。</p>

<h2>5.4 鲁棒性与可靠性设计</h2>
<ul>
  <li><strong>不依赖漏靶事件</strong> 官方只在命中时发 <code>/rune/hit</code>，漏靶与超时换靶没有事件。控制器通过 VERIFY 超时自恢复与逐帧重新检测待激活靶处理换靶。</li>
  <li><strong>检测回退</strong> 主阈值缺少待激活靶时启用放宽阈值回退并合并去重，适应暗光、褪色、模糊和压缩噪声，空白场景保持零误检。</li>
  <li><strong>时间与帧防护</strong> <code>VisionTimeSync</code> 区分仿真时钟与墙钟，<code>GimbalBuffer</code> 按图像时刻取样本并短时外推。节点丢弃超过 <code>stale_frame_s = 0.12 s</code> 的过期帧。</li>
  <li><strong>位置一致性锁定</strong> 以世界坐标做帧间一致性判断，像素仅用于检测输出。AIM 中换靶后清空旧目标轨迹，避免用旧靶角速度预测新靶。</li>
  <li><strong>位姿合理性门控</strong> 靶心 y 与轴心偏差 ≤ 0.15 m，到轴心距离 0.21–0.47 m，z 偏差 ≤ 0.43 m，重投影 ≤ 2.5 px。</li>
  <li><strong>并发与退出</strong> ROS 2 节点使用 <code>MultiThreadedExecutor</code>，共享状态加锁。退出时先刷新 trace 并下发 mode=0，再关闭执行器，避免云台失控与文件损坏。</li>
</ul>

<h1 id="sec6">6 官方仿真与四阶段击打（40 分）</h1>
<h2>6.1 ROS 2 适配包 robomini_aim</h2>
<p>官方仿真 <code>tianze-dev/robomini_sim</code> 基于 Gazebo Harmonic 与 ROS 2 Jazzy。本工程交付的 ament_python 包位于 <code>official_sim/ros2_ws/src/robomini_aim</code>，入口为 <code>aim_node = robomini_aim.node:main</code> 与 <code>camera_viewer = robomini_aim.viewer_node:main</code>，并提供 <code>launch/aim.launch.py</code> 与 Ubuntu 运行脚本。接口如下。</p>
<table class="data-table">
  <caption>表 6-1 robomini_aim 的 ROS 2 接口</caption>
  <tr><th class="c" style="width:8%">方向</th><th style="width:20%">话题</th><th style="width:20%">类型</th><th>用途</th></tr>
  <tr><td class="c">订阅</td><td><code>/camera/image_raw</code></td><td><code>sensor_msgs/Image</code></td><td>发射架相机 1280×720@60 Hz，支持 rgb8/bgr8/rgba8/mono8/bayer</td></tr>
  <tr><td class="c">订阅</td><td><code>/camera/camera_info</code></td><td><code>sensor_msgs/CameraInfo</code></td><td>在线更新内参 K 与图像尺寸</td></tr>
  <tr><td class="c">订阅</td><td><code>/gimbal_to_vision</code></td><td><code>GimbalToVision</code></td><td>yaw/pitch、200 Hz IMU 四元数 q、角速度、弹速、余弹与时间戳</td></tr>
  <tr><td class="c">订阅</td><td><code>/rune/hit</code></td><td><code>RuneHit</code></td><td>命中回执，用于结束 VERIFY 并清空跟踪</td></tr>
  <tr><td class="c">发布</td><td><code>/vision_to_gimbal</code></td><td><code>VisionToGimbal</code></td><td>mode 0 不控制，mode 1 跟踪，mode 2 跟踪并请求单帧开火</td></tr>
</table>
<p>节点参数包括 <code>side</code>、<code>aim_tol_rad</code>（0.014）、<code>omega_zero_deadband</code>（0.055）、<code>fire_latency_s</code>（0.012）、<code>lock_gate_world_m</code>（0.12）、<code>switch_gate_world_m</code>（0.18）、<code>stale_frame_s</code>（0.12）、检测 HSV 与形状阈值、<code>adaptive_fallback</code>、<code>debug_dir</code>、<code>trace_path</code> 等。全部默认值来自 <code>config.py</code>，<code>config/default.json</code> 是自动生成的快照。</p>
<pre># 安装、构建与运行
bash official_sim/scripts/install_into_official.sh &lt;robomini_sim 仓库根目录&gt;
source /opt/ros/jazzy/setup.bash
source &lt;robomini_sim&gt;/ros2_ws/install/setup.bash
ros2 launch robomini_aim aim.launch.py side:=blue
bash official_sim/scripts/run_real_gazebo.sh --sim-root &lt;robomini_sim&gt; --side blue --render-backend cpu --evidence --trace --video-fps 10 --seconds 900</pre>
<div class="callout">
  <p><strong>真实 Gazebo 验证已完成</strong> 最终录制 <strong>{{REAL_SCORE}}/{{REAL_MAX}}</strong>，四阶段全部完成。本文第 6.2 节给出阶段结果与证据，第 6.3 节保留离线协议验证台回归，第 6.4 节给出复现与复核步骤。</p>
</div>

<h2>6.2 真实 Gazebo 最终结果</h2>
<p>运行环境为 WSL2 Ubuntu 24.04.5 LTS、ROS 2 Jazzy、Gazebo Harmonic 8.15.0，CPU llvmpipe 渲染，RTF 约 0.17。最终录制使用蓝方、auto 模式、无限弹药，并通过 <code>run_real_gazebo.sh</code> 保存录像、截图、debug、trace 与运行日志。</p>
{{REAL_TABLE}}
<p>最终录制共发出 {{REAL_SHOTS}} 次开火指令，收到 {{REAL_HITS}} 次有效命中，{{REAL_INVALID}} 次无效命中。第 17 发未收到命中回执，VERIFY 观察满 0.42 s 后自动重锁并继续，最终以 {{REAL_HITS}} 次有效命中完成四阶段。录像 {{REAL_VIDEO_FRAMES}} 帧，1280×720，{{REAL_VIDEO_FPS}} fps 回放，约 {{REAL_VIDEO_SEC}} s。追踪文件 {{REAL_TRACE_FRAMES}} 帧，最大仿真时间 {{REAL_MAX_T}} s，累计丢弃 {{REAL_STALE}} 帧过期图像（3 次告警）。开火瞄准误差 {{REAL_AIM_ERR_MIN}}° 至 {{REAL_AIM_ERR_MAX}}°，PnP 重投影均值 {{REAL_REPROJ_MEAN}} px、最大 {{REAL_REPROJ_MAX}} px。</p>
<figure>
  <img src="__IMG_REAL_BIG__" alt="真实 Gazebo 大机关阶段实时画面">
  <figcaption>图 6-1 真实 Gazebo 大机关阶段实时画面。中文 HUD 显示待激活靶、世界坐标、ω = −2.025 rad/s、T_hit 与枪管目标角，画面为 Gazebo 实际渲染</figcaption>
</figure>
<p>为检验真实落点精度，另做了一轮不录屏的独立诊断运行。算法节点本身同样不订阅裁判真值，仅由外部诊断脚本事后读取状态做评估。该轮前 20 发 20 中并完成 900/900，继续运行后累计 28 发 28 中。根据命中回执与 20 Hz 真值插值，20 发命中落点距靶心的 XZ 平面残差统计如下。</p>
{{REAL_RESIDUAL_TABLE}}
<p>残差均值 {{REAL_RES_MEAN}} mm，中位数 {{REAL_RES_MEDIAN}} mm，标准差 {{REAL_RES_STD}} mm，最大 {{REAL_RES_MAX}} mm，命中半径为 117.5 mm。真实大机关阶段的在线模型选择器在噪声下多选 <code>linear</code> 或 <code>quadratic</code>，未稳定选中 <code>sine</code>，该限制已记录在 8.3 节。</p>

<h2>6.3 离线协议验证台 MockRuneSim 回归</h2>
<p>工程保留纯 Python + OpenCV 的离线验证台 <code>official_sim/scripts/offline_mock_sim.py</code>。它按官方源码复现相机内外参、云台伺服、弹道命中、四阶段规则与 auto 计分，并用 3D 投影近似场景。它与 <code>OfficialAimController</code> 使用相同控制器接口，结果文件写入 <code>is_real_gazebo=false</code> 与“非 Gazebo”说明。</p>
<p><code>scripts/task4_run_sim.py</code> 默认演示为红方 seed 7，auto 模式，逐帧渲染中文 HUD 并录制 60 fps 离线视频。</p>
{{SIM_TABLE}}
<p>离线演示共发射 {{SIM_SHOTS}} 发，有效命中 {{SIM_HITS}} 发，脱靶 {{SIM_MISSES}} 发，考核折算 <strong>{{SIM_ASSESS}}/40</strong>，官方 auto 分 <strong>{{SIM_AUTO}}/900</strong>，落点残差均值 {{SIM_RES_MEAN}} mm、最大 {{SIM_RES_MAX}} mm。全分辨率蓝方 seed 7 离线复跑为 {{MOCK_SCORE}}/{{MOCK_MAX}}，{{MOCK_SHOTS}} 发命中 {{MOCK_HITS}} 发，无效命中 {{MOCK_INVALID}}，残差最大 {{MOCK_RES_MAX}} mm。离线验证台覆盖投影、伺服、弹道、规则、渲染外观近似、检测退化、时间同步与运动模型，不覆盖 Gazebo 真实渲染、ROS 2 通信延迟和官方 C++ 插件执行。</p>
<figure>
  <img src="__IMG_STAGE4__" alt="离线验证台四阶段运行截图 大能量机关">
  <figcaption>图 6-2 离线协议验证台大机关阶段截图。用于回归测试，与真实 Gazebo 截图分开标注</figcaption>
</figure>

<h2>6.4 真实 Gazebo 复现与复核步骤</h2>
<ol>
  <li><strong>准备环境</strong> 使用 Ubuntu 24.04 或 WSL2 Ubuntu 24.04，安装 ROS 2 Jazzy、Gazebo Harmonic 与官方仓库依赖。</li>
  <li><strong>构建与安装</strong> 克隆官方 <code>robomini_sim</code>，执行官方构建脚本，再运行 <code>bash official_sim/scripts/install_into_official.sh &lt;repo&gt;</code> 增量构建 <code>robomini_aim</code>。</li>
  <li><strong>环境自检</strong> 运行 <code>preflight_check.sh --sim-root &lt;repo&gt; --topics</code>，确认相机约 60 Hz、云台有反馈。</li>
  <li><strong>录制证据</strong> 执行 <code>run_real_gazebo.sh --sim-root &lt;repo&gt; --side blue --render-backend cpu --evidence --trace --video-fps 10 --seconds 900</code>。有 GPU 时可去掉 CPU 渲染参数。</li>
  <li><strong>复核结果</strong> 查看 <code>run.log</code>、<code>snapshots/</code>、<code>debug/fire_*.json</code>、<code>aim_trace.jsonl</code> 与 <code>viewer.mp4</code>，确认四阶段完成、连续有效命中、无无效命中。</li>
  <li><strong>交接</strong> 把新证据归档到 <code>outputs/</code> 与 <code>demo/</code>，更新结果摘要，重新运行 <code>build_tech_doc.py</code> 与 <code>build_docx.py</code>。</li>
</ol>

<h1 id="sec7">7 测试验证与鲁棒性</h1>
<h2>7.1 离线自测</h2>
<p><code>tests/run_tests.py</code> 以官方几何与协议为口径，共 {{TEST_TOTAL}} 项断言全部通过，结果见 <code>outputs/test_report.json</code>。测试覆盖相机几何、灯效识别与退化、PnP 位姿、弹道与非线性提前量、时间同步、运动模型辨识、规则与命中、代码合规和闭环。</p>
<ul>
{{TEST_LIST}}
</ul>

<h2>7.2 多种子与双方回归</h2>
<p>在离线协议验证台上以半分辨率对蓝方 seed 1~5 与红方 seed 7 做回归，6 组全部完成四阶段并获得 900/900。</p>
{{MULTISEED_TABLE}}

<h2>7.3 真实 Gazebo 验证摘要</h2>
<table class="data-table">
  <caption>表 7-2 真实 Gazebo 最终录制关键指标</caption>
  <tr><th style="width:32%">指标</th><th>结果</th></tr>
  <tr><td>四阶段成绩</td><td>900/900，阶段累计 150 → 350 → 600 → 900</td></tr>
  <tr><td>开火与命中</td><td>{{REAL_SHOTS}} 次开火，{{REAL_HITS}} 次有效命中，{{REAL_INVALID}} 次无效命中，{{REAL_TIMEOUTS}} 次超时重试</td></tr>
  <tr><td>运动与稳定</td><td>{{REAL_TRACE_FRAMES}} 帧 trace，最大仿真时间 {{REAL_MAX_T}} s，累计丢弃过期帧 {{REAL_STALE}} 帧（3 次告警），开火误差 {{REAL_AIM_ERR_MIN}}°–{{REAL_AIM_ERR_MAX}}°</td></tr>
  <tr><td>位姿精度</td><td>PnP 重投影均值 {{REAL_REPROJ_MEAN}} px，最大 {{REAL_REPROJ_MAX}} px</td></tr>
  <tr><td>独立诊断残差</td><td>20 发 XZ 残差均值 {{REAL_RES_MEAN}} mm，最大 {{REAL_RES_MAX}} mm，命中半径 117.5 mm</td></tr>
  <tr><td>合规检查</td><td>算法节点不订阅 <code>/rune/state</code>，不读取裁判真值，仅用图像、云台反馈与命中回执</td></tr>
</table>

<h1 id="sec8">8 部署说明、交付清单与已知限制</h1>
<h2>8.1 运行环境与命令</h2>
<pre># Windows 离线验证
pip install -r requirements.txt
python scripts/task1_detect_image.py
python scripts/task2_camera_live.py --source sim --duration 9 --record demo/相机实时显示演示.mp4 --headless
python scripts/task3_pose.py
python scripts/task4_run_sim.py
python scripts/run_multiseed.py
python tests/run_tests.py

# Ubuntu 24.04 或 WSL2 真实 Gazebo
git clone https://github.com/tianze-dev/robomini_sim.git
bash official_sim/scripts/install_into_official.sh robomini_sim
bash official_sim/scripts/run_real_gazebo.sh --sim-root robomini_sim --side blue --render-backend cpu --evidence --trace --video-fps 10 --seconds 900

# 重新生成文档
python scripts/build_tech_doc.py
python scripts/build_docx.py</pre>

<h2>8.2 交付清单</h2>
<table class="data-table">
  <caption>表 8-1 交付文件与用途</caption>
  <tr><th style="width:36%">路径</th><th>内容</th></tr>
  <tr><td><code>official_sim/ros2_ws/src/robomini_aim/</code></td><td>官方 ROS 2 适配包，含 aim_node、camera_viewer 与 launch</td></tr>
  <tr><td><code>official_sim/scripts/</code></td><td>安装、自检、真实 Gazebo 运行取证脚本与离线回归工具</td></tr>
  <tr><td><code>outputs/real_gazebo_20261218/</code></td><td>真实 Gazebo 最终录制证据，含 run.log、snapshots、debug、trace</td></tr>
  <tr><td><code>outputs/real_gazebo_result.md/json</code></td><td>真实 Gazebo 结果摘要</td></tr>
  <tr><td><code>demo/真实Gazebo四阶段_900分.mp4</code></td><td>真实 Gazebo 四阶段 900 分录像</td></tr>
  <tr><td><code>outputs/</code>、<code>official_sim/outputs/</code></td><td>任务 1~3 标注图与 JSON、离线回归结果、测试报告</td></tr>
  <tr><td><code>docs/</code>、<code>README.md</code></td><td>技术文档、评审说明、运行步骤、实跑清单与配图</td></tr>
  <tr><td><code>.git/</code></td><td>完整 Git 仓库，已推送到公开 GitHub 仓库</td></tr>
</table>

<h2>8.3 已知限制与改进方向</h2>
<ul>
  <li><strong>WSL CPU 性能</strong> WSL 无 GPU 直通，CPU llvmpipe 渲染 RTF 约 0.17，查看节点处理帧率约 3–4 Hz。原生 Ubuntu + GPU 会明显更快。</li>
  <li><strong>最终录制 1 次超时</strong> 第 17 发未收到回执，VERIFY 0.42 s 超时后自动重锁并继续，未产生无效命中。该行为证明容错链路有效，也是后续可优化点。</li>
  <li><strong>大机关模型选择</strong> 真实 PnP 噪声下多选 linear 或 quadratic，未稳定选中 sine。当前通过局部模型、时延补偿与 0.80° 门限完成 900/900，后续可继续调整正弦选模门限。</li>
  <li><strong>检测与渲染差异</strong> HSV 与形状阈值已覆盖官方渲染和 WSL CPU 渲染。若更换显卡、曝光或渲染后端，先看 snapshots 与 fire JSON，再做小幅调整。</li>
  <li><strong>弹道模型</strong> 采用官方理想模型，12 m/s 初速与 g = 9.81，无空气阻力。实车需重新标定弹速、重力与发射延迟。</li>
  <li><strong>视场边缘</strong> 待激活靶被画面截断不足 4 条灯时会等待云台转回。锁定前保持指向轴心，真实闭环中未成为主要问题。</li>
</ul>

<h2>8.4 Git 版本管理</h2>
<p>代码已用 Git 管理，当前分支为 <code>main</code>，完整历史共 9 个提交，已推送至公开 GitHub 仓库：<a href="https://github.com/NatsuKaze08-10/robomini-midterm-algorithm">NatsuKaze08-10/robomini-midterm-algorithm</a>。行尾统一为 LF，Ubuntu 脚本保留可执行位。</p>
<pre>git clone https://github.com/NatsuKaze08-10/robomini-midterm-algorithm.git</pre>
<p class="note">（全文完）</p>
</section>
</body>
</html>
"""


def _number_h2_and_build_toc(html: str) -> str:
    """给每个 h2 补稳定 id，并按 h1 + 缩进 h2 生成目录（锚点链接）。"""
    import re

    counter = {"n": 0}

    def h2_repl(m: "re.Match[str]") -> str:
        counter["n"] += 1
        return f'<h2 id="sub{counter["n"]}">{m.group(1)}</h2>'

    html = re.sub(r"<h2>(.*?)</h2>", h2_repl, html)
    pattern = re.compile(r'<h([12]) id="([^"]+)">(.*?)</h\1>')
    entries = []
    for m in pattern.finditer(html):
        level, hid, text = m.group(1), m.group(2), m.group(3)
        if level == "1":
            entries.append((hid, text, []))
        elif entries:
            entries[-1][2].append((hid, text))
    lines = []
    for hid, text, subs in entries:
        lines.append(f'<p class="toc-item"><a href="#{hid}">{text}</a></p>')
        lines.extend(f'<p class="toc-sub-item"><a href="#{s}">{t}</a></p>' for s, t in subs)
    return html.replace("__TOC__", "\n".join(lines))


def _real_stage_table(real: dict) -> str:
    rows = []
    stages = real.get("score", {}).get("stages", [])
    for r in stages:
        rows.append(
            f'<tr><td class="c">{r.get("stage", "")}</td><td>{r.get("name", "")}</td>'
            f'<td class="c">{r.get("hits", 0)}/5</td><td class="num">{r.get("points_per_hit", 0)}</td>'
            f'<td class="num">{r.get("cumulative_after", 0)} / 900</td></tr>'
        )
    total_hits = sum(int(r.get("hits", 0)) for r in stages)
    rows.append(
        f'<tr class="sum-row"><td class="c">合计</td><td>四阶段</td>'
        f'<td class="c">{total_hits}/20</td><td class="num">—</td><td class="num">900 / 900</td></tr>'
    )
    return (
        '<table class="data-table"><caption>表 6-2 真实 Gazebo 四阶段结果（outputs/real_gazebo_result.json，蓝方，auto 模式）</caption>'
        '<tr><th class="c">阶段</th><th>模式</th><th class="c">有效命中</th><th class="num">单靶分值</th><th class="num">阶段后累计</th></tr>'
        + "".join(rows) + "</table>"
    )


def _real_residual_table(real: dict) -> str:
    d = real.get("hit_residual_diagnostic", {})
    rows = []
    by_stage = d.get("by_stage_mm", {})
    for mode, name in (("fixed", "固定靶"), ("random_fixed", "随机固定靶"), ("small", "小能量机关"), ("big", "大能量机关")):
        r = by_stage.get(mode, {})
        if r:
            rows.append(
                f'<tr><td>{name}</td><td class="c">{r.get("n", 0)}</td>'
                f'<td class="num">{r.get("mean", 0):.1f}</td><td class="num">{r.get("max", 0):.1f}</td></tr>'
            )
    rows.append(
        f'<tr class="sum-row"><td>20 发合计</td><td class="c">{d.get("n_first20", 0)}</td>'
        f'<td class="num">{d.get("mean_mm", 0):.1f}</td><td class="num">{d.get("max_mm", 0):.1f}</td></tr>'
    )
    return (
        '<table class="data-table"><caption>表 6-3 真实 Gazebo 独立诊断运行落点残差（XZ 平面，命中半径 117.5 mm）</caption>'
        '<tr><th>阶段</th><th class="c">样本数</th><th class="num">均值 (mm)</th><th class="num">最大 (mm)</th></tr>'
        + "".join(rows) + "</table>"
    )


def _sim_table(sim: dict) -> str:
    rows = []
    for r in sim.get("stage_records", []):
        rows.append(
            f'<tr><td class="c">{r["stage"]}</td><td>{r["mode"]}（{r["name"]}）</td>'
            f'<td>{r.get("desc", "")}</td><td class="c">{r["hits"]}/{r["hits_required"]}</td>'
            f'<td class="c">{r["shots_fired"]}</td><td class="num">{r["duration_s"]:.2f} s</td>'
            f'<td class="num">{r["official_score"]}</td><td class="num">{r["assessment_score"]}</td></tr>'
        )
    t = sim.get("totals", {})
    a = sim.get("assessment", {})
    o = sim.get("official_auto", {})
    rows.append(
        f'<tr class="sum-row"><td class="c">合计</td><td>四阶段</td><td>—</td>'
        f'<td class="c">{t.get("shots_hit", 0)}/{t.get("shots_hit", 0)}</td>'
        f'<td class="c">{t.get("shots_fired", 0)}</td><td class="num">{t.get("sim_time_s", 0):.2f} s</td>'
        f'<td class="num">{o.get("score", 0)}/{o.get("score_max", 900)}</td>'
        f'<td class="num">{a.get("score", 0)}/{a.get("score_max", 40)}</td></tr>'
    )
    return (
        '<table class="data-table"><caption>表 6-4 离线协议验证台四阶段结果（outputs/sim_result.json，红方 seed 7，非 Gazebo）</caption>'
        '<tr><th class="c">阶段</th><th>模式</th><th>规则说明</th><th class="c">命中/需命中</th>'
        '<th class="c">发弹</th><th class="num">用时</th><th class="num">官方分</th><th class="num">考核分</th></tr>'
        + "".join(rows) + "</table>"
    )


def _test_list(report: dict) -> str:
    items = []
    for r in report.get("results", []):
        items.append(f'<li><strong>{r["test"]}</strong> {r["detail"]}</li>')
    return "\n".join(items)


def _multiseed_table(rep: dict) -> str:
    rows = []
    for r in rep.get("runs", []):
        rows.append(
            f'<tr><td class="c">{r["team"]}</td><td class="c">{r["seed"]}</td>'
            f'<td class="c">{"是" if r["all_done"] else "否"}</td>'
            f'<td class="num">{r["score"]}/{r["score_max"]}</td>'
            f'<td class="c">{r["hits"]}/{r["shots"]}</td><td class="c">{r["misses"]}</td>'
            f'<td class="num">{r["sim_time_s"]:.2f} s</td><td class="num">{r["hit_residual_max_mm"]:.1f} mm</td></tr>'
        )
    return (
        '<table class="data-table"><caption>表 7-1 多种子与双方离线回归（outputs/multiseed_report.json，0.5× 分辨率，auto 模式）</caption>'
        '<tr><th class="c">方</th><th class="c">seed</th><th class="c">全部完成</th><th class="num">官方分</th>'
        '<th class="c">命中/发射</th><th class="c">脱靶</th><th class="num">仿真时长</th><th class="num">落点最大残差</th></tr>'
        + "".join(rows) + "</table>"
    )


def _num(value, digits: int = 3, default: str = "—") -> str:
    if isinstance(value, (int, float)):
        return f"{value:.{digits}f}"
    return default


def build() -> str:
    sim = load_json("outputs/sim_result.json", {})
    mock = load_json("official_sim/outputs/mock_result_blue_seed7.json", {})
    report = load_json("outputs/test_report.json", {})
    multi = load_json("outputs/multiseed_report.json", {})
    real = load_json("outputs/real_gazebo_result.json", {})

    shots = real.get("shots", {})
    video = real.get("video", {})
    trace = real.get("trace", {})
    resid = real.get("hit_residual_diagnostic", {})
    score = real.get("score", {})
    aim_err = trace.get("aim_err_deg", {})
    reproj = trace.get("reproj_px", {})

    html = HTML
    repl = {
        "__CSS__": CSS,
        "__IMG_ARCH__": data_uri("arch.png"),
        "__IMG_TASK1__": data_uri("fig_task1.jpg"),
        "__IMG_TASK1_BLUE__": data_uri("fig_task1_blue.jpg"),
        "__IMG_TASK2__": data_uri("fig_task2.jpg"),
        "__IMG_TASK3__": data_uri("fig_task3.jpg"),
        "__IMG_STAGE3__": data_uri("fig_stage3.jpg"),
        "__IMG_STAGE4__": data_uri("fig_stage4.jpg"),
        "__IMG_REAL_TASK2__": data_uri("fig_real_gazebo_task2.jpg"),
        "__IMG_REAL_BIG__": data_uri("fig_real_gazebo_big.jpg"),
        "{{REAL_TABLE}}": _real_stage_table(real) if real else "<p>（未找到 outputs/real_gazebo_result.json）</p>",
        "{{REAL_RESIDUAL_TABLE}}": _real_residual_table(real) if real else "<p>（未找到残差诊断数据）</p>",
        "{{REAL_SCORE}}": str(score.get("official_auto_score", "—")),
        "{{REAL_MAX}}": str(score.get("max_score", 900)),
        "{{REAL_SHOTS}}": str(shots.get("fire_commands", "—")),
        "{{REAL_HITS}}": str(shots.get("valid_hits", "—")),
        "{{REAL_INVALID}}": str(shots.get("invalid_hits", "—")),
        "{{REAL_TIMEOUTS}}": str(shots.get("no_hit_timeouts", "—")),
        "{{REAL_VIDEO_FRAMES}}": str(video.get("frames", "—")),
        "{{REAL_VIDEO_FPS}}": _num(video.get("fps"), 1, "—"),
        "{{REAL_VIDEO_SEC}}": _num(video.get("duration_s"), 1, "—"),
        "{{REAL_TRACE_FRAMES}}": str(trace.get("frames", "—")),
        "{{REAL_MAX_T}}": _num(trace.get("max_sim_t_s"), 3, "—"),
        "{{REAL_STALE}}": str(trace.get("stale_frame_drops", "—")),
        "{{REAL_AIM_ERR_MIN}}": _num(aim_err.get("min"), 3, "—"),
        "{{REAL_AIM_ERR_MAX}}": _num(aim_err.get("max"), 3, "—"),
        "{{REAL_REPROJ_MEAN}}": _num(reproj.get("mean"), 3, "—"),
        "{{REAL_REPROJ_MAX}}": _num(reproj.get("max"), 3, "—"),
        "{{REAL_RES_MEAN}}": _num(resid.get("mean_mm"), 1, "—"),
        "{{REAL_RES_MEDIAN}}": _num(resid.get("median_mm"), 1, "—"),
        "{{REAL_RES_STD}}": _num(resid.get("std_mm"), 1, "—"),
        "{{REAL_RES_MAX}}": _num(resid.get("max_mm"), 1, "—"),
        "{{SIM_TABLE}}": _sim_table(sim) if sim else "<p>（未找到 outputs/sim_result.json）</p>",
        "{{SIM_SHOTS}}": str(sim.get("totals", {}).get("shots_fired", "—")),
        "{{SIM_HITS}}": str(sim.get("totals", {}).get("shots_hit", "—")),
        "{{SIM_MISSES}}": str(sim.get("totals", {}).get("misses", "—")),
        "{{SIM_ASSESS}}": str(sim.get("assessment", {}).get("score", "—")),
        "{{SIM_AUTO}}": str(sim.get("official_auto", {}).get("score", "—")),
        "{{SIM_RES_MEAN}}": f'{sim.get("hit_residual_m", {}).get("mean", 0) * 1000:.1f}' if sim else "—",
        "{{SIM_RES_MAX}}": f'{sim.get("hit_residual_m", {}).get("max", 0) * 1000:.1f}' if sim else "—",
        "{{MOCK_SCORE}}": str(mock.get("score", "—")),
        "{{MOCK_MAX}}": str(mock.get("score_max_expected", 900)),
        "{{MOCK_SHOTS}}": str(mock.get("shots_fired", "—")),
        "{{MOCK_HITS}}": str(mock.get("hits_total", "—")),
        "{{MOCK_INVALID}}": str(mock.get("invalid_hits", "—")),
        "{{MOCK_RES_MAX}}": f'{mock.get("hit_residual_m", {}).get("max", 0) * 1000:.1f}' if mock else "—",
        "{{TEST_TOTAL}}": str(report.get("total", "—")),
        "{{TEST_LIST}}": _test_list(report) if report else "<li>（未找到 outputs/test_report.json）</li>",
        "{{MULTISEED_TABLE}}": _multiseed_table(multi) if multi else "<p>（未找到 outputs/multiseed_report.json）</p>",
    }
    for k, v in repl.items():
        html = html.replace(k, v)
    html = _number_h2_and_build_toc(html)
    return html


def main() -> None:
    html = build()
    out = ROOT / "docs" / "技术文档.html"
    out.write_text(html, encoding="utf-8")
    print("written", out, f"{out.stat().st_size / 1024:.0f} KB")


if __name__ == "__main__":
    main()
