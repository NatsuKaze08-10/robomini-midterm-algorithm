"""生成技术文档 HTML（内嵌配图，供 html-to-doc 转换为 DOCX）。

数据来源均为工程内实际产物：outputs/*.json、official_sim/outputs/*.json、docs/images/*；
重新运行任务脚本后执行本脚本即可同步文档数值。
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
<title>技术文档：能量机关视觉识别与自动打靶算法</title>
<style>__CSS__</style>
</head>
<body>

<section role="cover" class="report-cover">
  <p class="cover-category">机甲杯 · 算法考核 · 视觉算法方向</p>
  <p class="cover-title">能量机关视觉识别与<br>自动打靶算法</p>
  <p class="cover-subtitle">技术文档 —— 灯效识别 · 相机显示 · 位姿解算 · 协议验证与仿真四阶段击打</p>
  <div class="cover-rule"></div>
  <table class="cover-meta">
    <tr><td class="k">文档版本</td><td>v2.1（改进版，官方 robomini_sim 对齐）</td></tr>
    <tr><td class="k">完成日期</td><td>2026 年 12 月 18 日</td></tr>
    <tr><td class="k">验证环境</td><td>离线协议验证台 MockRuneSim（非 Gazebo）；真实 Gazebo 待 Ubuntu 实跑</td></tr>
    <tr><td class="k">编写</td><td>机甲杯参赛队 · 算法组</td></tr>
    <tr><td class="k">配套代码</td><td>本目录完整工程（robomini_aim 适配包 + 任务脚本 + 离线验证台）</td></tr>
    <tr><td class="k">演示视频</td><td>demo/算法演示视频.mp4、demo/相机实时显示演示.mp4</td></tr>
  </table>
  <p class="cover-foot">本文档全部数值均由工程内代码实际运行产生，可对照 outputs/、official_sim/outputs/ 下的图片、JSON 与 demo/ 视频复核。涉及四阶段闭环的图片、视频与结果均来自离线协议验证台（非 Gazebo），真实 Gazebo 尚未实跑，文中已逐处标明。</p>
</section>

<section role="cover" class="toc-page">
<div class="toc-box">
  <p class="toc-title">目录</p>
__TOC__
</div>
</section>

<section role="body" data-page-restart="1">
<h1 id="sec0">摘要与关键结果</h1>
<p>本文档说明机甲杯算法考核四项任务的实现方案、关键算法与实测结果。整套算法使用 Python + OpenCV 实现，统一采用官方仿真包 <strong>tianze-dev/robomini_sim</strong> 的几何、相机、靶灯、云台伺服、弹道命中与规则参数，分为感知（灯效识别与标注）、解算（PnP 位姿与枪管转角）、控制（状态机、运动模型辨识与预测击打）三层。四项任务共用同一套官方适配包 <code>official_sim/ros2_ws/src/robomini_aim</code>：任务 1~3 直接调用其检测器、PnP 与弹道解算；任务 4 以 <code>OfficialAimController</code> 作为控制核心，接入与官方协议一致的离线验证台 <code>MockRuneSim</code> 完成四阶段闭环。改进版新增时间同步（<code>time_sync.py</code>）、大机关正弦运动在线辨识（<code>motion.py</code>）、实时相机查看节点（<code>viewer_node.py</code> + <code>overlay.py</code>）、ROS 2 launch 与 Ubuntu 构建/运行脚本。</p>
<div class="callout">
  <p><strong>验证口径声明：</strong>当前开发环境为 Windows，无法运行 ROS 2 Jazzy + Gazebo Harmonic。文中任务 4 的截图、视频、40/40 与 900/900 均来自协议一致的离线验证台 <code>MockRuneSim</code>（纯 Python/OpenCV，按官方源码复现几何、云台伺服、弹道与规则），<strong>不等同于官方 Gazebo 实测</strong>。ROS 2 功能包已通过语法检查与协议一致离线闭环验证，真实 Gazebo 首跑、截图/录像与阈值整定需在 Ubuntu 24.04 机器上完成（流程见 6.4 节）。</p>
</div>
<table class="kpi-table">
  <tr>
    <td><p class="kpi-value">3 / 3</p><p class="kpi-label">静态图目标检出（红/蓝双方）<br>1 待激活（4 灯）+ 2 已激活（2 灯），置信度 0.93–0.98</p></td>
    <td><p class="kpi-value">7.0 mm</p><p class="kpi-label">PnP 三维位置误差均值<br>（30 组随机位姿，最大 31.7 mm，重投影 0.10 px）</p></td>
    <td><p class="kpi-value">0.013° / 0.018°</p><p class="kpi-label">期望枪管 yaw / pitch 平均误差<br>（30 组随机位姿，最大 0.030° / 0.044°）</p></td>
    <td><p class="kpi-value">40 / 40</p><p class="kpi-label">四阶段考核满分 · 官方 auto 分 900/900<br>20 发 20 中 0 脱靶（离线协议验证台，非 Gazebo）</p></td>
  </tr>
</table>
<div class="callout">
  <p><strong>核心结论：</strong>① 识别只依靠灯效（待激活 = 4 条灯全亮，已激活 = 仅 2 条切向灯亮，未选中全灭），不依赖靶位编号或裁判真值，主阈值失效时有放宽阈值的鲁棒回退；② 位姿由 4 条灯条中心构成的官方正方形做 IPPE + 多候选 LM 精化，结合机构几何先验选解，并扣除灯条平面相对靶板的 0.007 m 偏移；③ 控制端只吃相机图像、云台反馈与 <code>/rune/hit</code> 命中回执，<strong>完全不订阅 <code>/rune/state</code></strong>，大机关用正弦速度模型在线辨识，补偿相机与开火链路时延；④ 四阶段闭环在离线协议验证台上 20 发全中，弹着点距靶心最大 53.2 mm（命中半径 117.5 mm），另在 6 组多种子回归中全部 900/900。</p>
</div>

<h1 id="sec1">1 任务理解与总体方案</h1>
<h2>1.1 任务拆解与验收口径</h2>
<p>考核共 70 分：前 3 项各 10 分，仿真四阶段每阶段 10 分。中期考核要求算法完成四道题：自主选靶、自主识别、自主击打；选靶只能依据灯效；尚无实车硬件，因此按官方仿真 <code>robomini_sim</code> 的几何、接口与规则实现，并以协议一致的离线验证台先行完成闭环验证。</p>
<table class="data-table">
  <caption>表 1-1 考核任务、实现模块与可复核产物</caption>
  <tr><th style="width:24%">考核项</th><th class="c" style="width:7%">分值</th><th style="width:36%">实现（官方口径）</th><th>产物</th></tr>
  <tr><td>1. 识别「待激活/已激活」并在图像中标注</td><td class="c">10</td><td><code>robomini_aim/detector.py</code>（HSV 灯条分割 + 聚簇 + 4/2 灯分类）、<code>official_sim/scripts/ui.py</code>、<code>scripts/task1_detect_image.py</code></td><td><code>outputs/task1_标注结果.png</code>、<code>task1_对比图.png</code>、<code>task1_detection.json</code>（另含蓝方版本）</td></tr>
  <tr><td>2. 调用相机并实时显示画面</td><td class="c">10</td><td><code>robomini_aim/viewer_node.py</code>（ROS 2 节点 <code>camera_viewer</code>，订阅官方 <code>/camera/image_raw</code>）、<code>overlay.py</code>、<code>scripts/task2_camera_live.py</code>（真实摄像头/视频/离线验证台相机自动回退）</td><td><code>demo/相机实时显示演示.mp4</code>、<code>outputs/task2_相机实时画面截图.png</code></td></tr>
  <tr><td>3. 待激活靶位姿 + 枪管 yaw/pitch 转角</td><td class="c">10</td><td><code>robomini_aim/pose.py</code>、<code>geometry.py</code>、<code>scripts/task3_pose.py</code></td><td><code>outputs/task3_位姿标注图.png</code>、<code>task3_pose.json</code>、<code>task3_accuracy.json</code></td></tr>
  <tr><td>4. 部署到仿真环境逐阶段击打</td><td class="c">40</td><td><code>robomini_aim/controller.py</code>、<code>motion.py</code>、<code>time_sync.py</code>、<code>node.py</code>、<code>launch/aim.launch.py</code>、<code>official_sim/scripts/offline_mock_sim.py</code>、<code>scripts/task4_run_sim.py</code></td><td><code>demo/算法演示视频.mp4</code>、<code>outputs/sim_result.json</code>、<code>sim_stage{1..4}_帧.png</code></td></tr>
</table>

<h2>1.2 系统架构</h2>
<figure>
  <img src="__IMG_ARCH__" alt="系统架构图">
  <figcaption>图 1-1 感知 → 解算 → 控制三层架构：所有参数与几何来自官方适配包 robomini_aim</figcaption>
</figure>
<p>三层职责清晰：感知层把图像变成结构化检测结果（灯条轮廓、四条灯中心、靶心、状态与置信度）；解算层把像素变成世界坐标（PnP 位姿、极角 θ、角速度 ω、含重力与提前量的期望枪管角及转角差）；控制层依据当前状态与实测云台角决定保持、跟踪或单帧开火。所有官方常量集中在 <code>official_sim/ros2_ws/src/robomini_aim/robomini_aim/config.py</code>，任务脚本、测试与 ROS 节点共用同一份，不存在第二套参数。</p>

<h2>1.3 官方几何与坐标约定</h2>
<p>世界系为右手系、Z 轴向上；蓝方发射架位于 <code>(0, −2.07, 0.31)</code>、朝向 +Y，红方位于 <code>(0, +2.07, 0.31)</code>、朝向 −Y（<code>base_yaw = 0 / π</code>）。机关轴心蓝方 <code>(0, −0.116, 0.928)</code>、红方 <code>(0, +0.116, 0.928)</code>，靶心 <code>P(θ) = axis + R·(cosθ, 0, sinθ)</code>，<code>R = 0.35 m</code>，靶位极角 <code>θ_i = θ0_i − hub_angle</code>。云台接口角 yaw 以各自 <code>base_yaw</code> 为零位，pitch 向上为正。</p>
<table class="data-table">
  <caption>表 1-2 官方 robomini_sim 关键常量（robomini_aim 原样采用）</caption>
  <tr><th style="width:16%">项目</th><th>官方数值 / 约定</th></tr>
  <tr><td>相机</td><td>位于俯仰 link 前方 0.036 m、上方 0.075 m，光轴 +Y；1280×720@60 Hz，hfov = 1.047198 rad（60°）→ fx = fy = 1108.513，cx = 640，cy = 360，无畸变</td></tr>
  <tr><td>靶板与灯条</td><td>靶板 0.195 m 方形、厚 0.022 m；4 条灯条截面 0.041×0.020×0.010 m，中心到靶心半径 0.0475 m（构成边长 0.067175 m 的正方形），位于靶板前 0.007 m；径向 2 条 + 切向 2 条</td></tr>
  <tr><td>灯效</td><td>待激活：4 灯全亮；已激活：仅 2 条切向灯亮；未选中：全灭；蓝灯 RGB (0, 0.25, 1)，红灯 (1, 0.08, 0.05)，18% 发光强度</td></tr>
  <tr><td>云台</td><td>yaw 限位 ±90°，pitch −10°~45°，俯仰轴高 0.495 m；伺服 Kp = 12，yaw 180°/s、pitch 120°/s，a_max = 300 rad/s²，位置容差 0.2°；支持目标角 + 速度/加速度前馈</td></tr>
  <tr><td>弹道与命中</td><td>枪口在俯仰 link 前 0.095 m，出膛再前移 0.025 m；初速 12 m/s，g = 9.81 m/s²；弹丸过 <code>y = axis.y</code> 平面时距靶心径向距离 ≤ 0.0975 + 0.020 = 0.1175 m 判为命中</td></tr>
  <tr><td>规则与分值</td><td>阶段顺序 fixed → random_fixed → small → big；每阶段 5 个不同靶各有效命中一次；random_fixed/small/big 中待激活靶 3 s 未命中则从剩余未选中靶重选；small 匀速 ω = π/3 rad/s；big 每轮随机 a∈[0.780,1.045]、ω∈[1.884,2.000]，spd(t) = a·sin(ω(t−t0)) + 2.090 − a；auto 模式每靶 30/40/50/60 分，满分 900</td></tr>
</table>

<h1 id="sec2">2 灯效识别与标注（10 分）</h1>
<h2>2.1 灯效状态定义</h2>
<p>官方模型 5 个靶位随轮盘绕轴公转，灯条图案随之旋转。裁判只认可"待激活"靶上的有效命中，因此识别首先要回答"哪些亮条属于同一块靶、共有几条"。官方灯效规定：待激活靶 4 条灯条全部点亮，已激活靶只有 2 条切向灯条点亮，未选中的 3 块靶全灭。于是分类规则非常直接：同一靶上 4 条亮条 → 待激活（唯一有效靶）；2 条亮条且位置关于中心对称 → 已激活；其它条数（1、3、≥5）或形状异常一律丢弃，不参与后续解算。</p>

<h2>2.2 识别流程</h2>
<p><code>OfficialDetector.detect()</code> 的流水线：① 转入 HSV，按阵方一次性构造 3 通道灯色掩膜（蓝方 H∈[98,132]，红方 H∈[0,9]∪[170,180] 两段按位或），要求饱和度 S ≥ 110、明度 V ≥ 90，压掉暗背景与灰色靶板；② 3×3 开闭运算去噪后 <code>findContours</code>；③ 每个轮廓用 <code>minAreaRect</code> 取长短边与实际边长方向，按面积 26~6000 px²、长边 ≥ 9 px、短边 ≥ 3.5 px、长宽比 1.25~4.6、矩形填充率 ≥ 0.52、凸度 solidity ≥ 0.78 过滤，并按面积/填充/凸度/长宽比给出单条置信度；④ 单链接聚簇：两灯条中心距 ≤ 3.6 倍灯条长边（上限 160 px）视为同靶，容忍透视缩短与轮盘旋转；⑤ 簇内亮条数 4 → standby，2 → activated（校验两条关于中心对称），其余丢弃；⑥ 由 4 条灯条中心按极角环形排序得到 <code>corners</code>，供 PnP 使用；置信度低于 0.42 的候选剔除，单帧最多保留 6 个候选；⑦ 鲁棒回退：主阈值未检出待激活靶时，自动放宽 S/V、面积、填充率、长宽比并轻微扩展色相范围，合并去重后重新归组（可用 <code>adaptive_fallback</code> 关闭）。3 通道掩膜优化后整帧 1280×720 检测耗时约 5.6 ms（此前 10.6 ms）。</p>

<h2>2.3 标注与识别结果</h2>
<p><code>scripts/task1_detect_image.py</code> 用官方静态场景（<code>hub_angle = 0.32 rad</code>，靶位 2 待激活、靶位 1 和 4 已激活，云台指向轴心）渲染 1280×720 图像，调用 <code>OfficialDetector</code> 标注后输出标注图、对比图与 JSON。红、蓝两套灯色均正确检出 3 个目标、未选中靶零误检：</p>
<table class="data-table">
  <caption>表 2-1 静态图检测结果（outputs/task1_detection.json 与 _蓝方.json）</caption>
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
  <figcaption>图 2-1 任务 1 红方标注结果：绿色四角框 + 四灯全亮 = 待激活；琥珀四角框 + 两条切向灯 = 已激活；白圈为灯条中心</figcaption>
</figure>
<figure>
  <img src="__IMG_TASK1_BLUE__" alt="任务1 蓝方标注结果">
  <figcaption>图 2-2 任务 1 蓝方标注结果：仅切换 HSV 灯色掩膜，分类逻辑与输出完全一致</figcaption>
</figure>

<h1 id="sec3">3 相机调用与实时显示（10 分）</h1>
<h2>3.1 取流与自动回退</h2>
<p>任务 2 提供两条路径。<strong>真实 ROS 2 路径</strong>是 <code>robomini_aim/viewer_node.py</code>（entry point <code>camera_viewer</code>）：订阅官方 <code>/camera/image_raw</code>、<code>/camera/camera_info</code>、<code>/gimbal_to_vision</code>，每帧检测并解算待激活靶位姿与枪管转角，实时标注“待激活/已激活”、靶面坐标轴、世界坐标、θ/r、重投影、目标 yaw/pitch、相对云台转角、ω/运动模型/T_hit；支持 OpenCV 窗口（Q/ESC 退出、S 截图）、无头录像 mp4、周期截图与状态 JSON。<strong>离线演示脚本</strong> <code>scripts/task2_camera_live.py</code> 采用与官方相机一致的 <code>OfficialConfig</code>（1280×720，fx = fy = 1108.513）与 <code>OfficialDetector</code>，支持三类视频源：① 真实摄像头（Windows 下优先 <code>CAP_DSHOW</code> 后端，失败再用默认后端重试；打开后实际读出一帧确认可用）；② 任意视频文件；③ 离线协议验证台相机（<code>MockRuneSim</code> 渲染，非 Gazebo，1 个待激活靶 + 2 个已激活靶，轮盘以 π/3 rad/s 匀速转动）。默认 <code>--source auto</code>：0 号摄像头不可用时打印提示并自动回退，保证任意机器都能演示完整链路；界面按键 Q/ESC 退出、S 保存截图。</p>

<h2>3.2 实时显示与叠加</h2>
<p>每帧完成"取帧 → <code>OfficialDetector.detect()</code> → 画面标注 → 中文 HUD"。画面叠加：待激活靶画绿色四角框 + 靶心标记 + 置信度标签（绿色标签"待激活 0.99"），已激活靶画琥珀四角框与标签，白圈标出每条亮条的几何中心；左上角面板显示视频源、分辨率、帧号/时间/帧率与当前检出计数，左下角给出实时检测列表（状态、靶心像素、亮条数、置信度），底部为颜色图例。为降低与瞄准节点的 CPU 争用，launch 中 <code>camera_viewer</code> 默认按 <code>viewer_stride=2</code> 隔帧处理（60 Hz 输入 → 30 Hz 叠加显示），可设为 1 逐帧处理。离线演示按 30 fps 渲染/录制，9 s 共 270 帧全部检出目标，录像见 <code>demo/相机实时显示演示.mp4</code>。</p>
<figure>
  <img src="__IMG_TASK2__" alt="任务2 相机实时画面截图">
  <figcaption>图 3-1 任务 2 实时显示截图：离线协议验证台相机输入（非 Gazebo），实时叠加 1 个待激活（0.99）与 2 个已激活（0.94 / 0.92）检测结果</figcaption>
</figure>

<h1 id="sec4">4 待激活靶位姿与枪管转角（10 分）</h1>
<h2>4.1 几何模型与解算方法</h2>
<p>官方待激活靶的 4 条灯条中心位于靶心周围半径 <code>r = 0.0475 m</code> 的圆上、互成 90°，构成边长 <code>a = 0.0475·√2 = 0.067175 m</code> 的正方形，且位于靶板平面前方 0.007 m。解算步骤：① 取检测输出的 4 个灯条中心（按极角环形排序），以正方形 4 个角点为物方点，调用 <code>cv2.solvePnPGeneric(SOLVEPNP_IPPE)</code> 求平面位姿（正方形具有 D4 对称性，任意循环对应解出的平移一致，无需判别灯条角色）；对全部候选解分别用 <code>solvePnPRefineLM</code> 精化，再综合重投影误差与机构几何先验（靶心 y 与轴心一致、到轴心半径 0.35 m、靶面法向近似世界 Y）选出最优解，抑制平面 PnP 双解歧义；② 将相机系平移向量经官方外参（相机在俯仰轴前 0.036 m、上 0.075 m，姿态 <code>Rz(base_yaw+yaw)·Rx(pitch)</code>）变换到世界系，并沿靶面法向扣除 0.007 m 灯条平面偏移，得到靶板中心面上的靶心世界坐标 <code>P</code>；③ 由 <code>P</code> 计算极角 <code>θ</code> 与半径 <code>r</code>；④ 用含重力下坠的弹道方程解算命中 <code>P</code> 所需的期望枪管角（<code>solve_aim_to_point</code>：迭代 3 次计入枪口随云台转动的位移与出膛前移 0.025 m），与当前云台角 yaw/pitch 做差并归一化，得到枪管转角 Δyaw、Δpitch。</p>

<h2>4.2 单帧演示结果</h2>
<p><code>scripts/task3_pose.py</code> 单帧场景取 <code>hub_angle = 0.42 rad</code>、靶位 3 待激活、靶位 1/4 已激活，云台 yaw = −22.47°、pitch = +11.01°。解算结果：靶心相机系 <code>t_cam = (−0.4219, +0.0294, +1.9493) m</code>，世界系 <code>P = (+0.3516, −0.1090, +0.9189) m</code>（真值 <code>(+0.3499, −0.1160, +0.9184)</code>，误差 7.28 mm），极角 θ = −0.0259 rad，r = 0.3518 m，重投影 0.282 px。当前枪管 yaw −22.47° / pitch +11.01°，期望 yaw −10.16° / pitch +15.52°，即 <strong>Δyaw = +12.31°、Δpitch = +4.51°</strong>；与基于真值靶心的期望角（−10.15° / +15.53°）相比误差约 0.015°。标注图中画出了靶面坐标系三轴与预测瞄准点（图 4-1）。</p>
<figure>
  <img src="__IMG_TASK3__" alt="任务3 位姿标注图">
  <figcaption>图 4-1 任务 3 单帧位姿与转角标注：四角框为待激活靶，彩色箭头为 PnP 解出的靶面坐标系，黄 × 为按提前量预测的开火瞬间靶心，左上 HUD 给出 θ、r、当前/期望枪管角与转角差</figcaption>
</figure>

<h2>4.3 多姿态精度统计</h2>
<p>为检验不同轮盘角、云台姿态与其它已激活靶干扰下的稳定性，脚本随机生成 30 组场景（轮盘角 [0, 2π)、yaw 扰动 ±0.055 rad、pitch 扰动 ±0.045 rad、随机 0~2 个已激活靶），全部 30 组有效解算，结果如下：</p>
<table class="data-table">
  <caption>表 4-1 30 组随机位姿精度统计（蓝方，outputs/task3_accuracy.json）</caption>
  <tr><th>指标</th><th class="num">均值</th><th class="num">最大</th><th>说明</th></tr>
  <tr><td>三维位置误差 (mm)</td><td class="num">7.04</td><td class="num">31.67</td><td>以深度方向（相机光轴 Y）为主：均值 −4.50 mm，标准差 8.25 mm</td></tr>
  <tr><td>视线角误差 yaw (°)</td><td class="num">0.0129</td><td class="num">0.0302</td><td>解算靶心相对真值靶心的 yaw 偏差</td></tr>
  <tr><td>视线角误差 pitch (°)</td><td class="num">0.0110</td><td class="num">0.0273</td><td>解算靶心相对真值靶心的 pitch 偏差</td></tr>
  <tr><td>期望枪管角误差 yaw (°)</td><td class="num">0.0129</td><td class="num">0.0302</td><td>含重力下坠与出膛前移</td></tr>
  <tr><td>期望枪管角误差 pitch (°)</td><td class="num">0.0183</td><td class="num">0.0437</td><td>同上</td></tr>
  <tr><td>重投影误差 (px)</td><td class="num">0.098</td><td class="num">0.198</td><td>4 灯中心 PnP 拟合残差</td></tr>
</table>
<p>按约 2.1 m 距离折算，0.02° 的枪管角误差对应弹着点偏差不足 1 mm，远小于 0.195 m 的靶板尺寸，满足"现实稳定命中"的要求。</p>

<h1 id="sec5">5 状态机、角速度估计与预测控制</h1>
<h2>5.1 状态机设计</h2>
<p>控制器 <code>OfficialAimController</code> 只使用相机图像、<code>/camera/camera_info</code>、<code>/gimbal_to_vision</code> 云台反馈和 <code>/rune/hit</code> 命中回执，<strong>不订阅 <code>/rune/state</code></strong>，不读取 <code>hub_angle / target_angles / target_states</code> 等任何裁判内部量。状态迁移：<strong>SEARCH</strong>（未锁定待激活靶时云台保持指向机关轴心，保证 5 靶都在 60°×35° 视场内）→ <strong>LOCK</strong>（连续 <code>lock_frames = 2</code> 帧在同一世界位置看到待激活靶且 PnP 重投影 ≤ 2.5 px）→ <strong>AIM</strong>（估计 ω、预测拦截点、输出目标角与角速度前馈）→ 开火条件满足时同一帧把模式置为 2（控云台并请求开火）并转入 <strong>VERIFY</strong>（保持开火瞬间指向，等待 <code>/rune/hit</code> 回执）；收到回执或等待超过 <code>verify_timeout_s = 0.42 s</code> 后清空跟踪、回到 SEARCH 重新捕获。新靶位置变化（世界距离 > 0.07 m）或连续 0.30 s 丢失会自动清空历史重新锁定，因此不需要裁判告知"哪块靶被激活/切换"。</p>

<h2>5.2 角速度估计与弹道提前量</h2>
<p>待激活靶极角 θ 从 PnP 靶心解出后进入 <code>MechanismMotionTracker</code>（<code>motion.py</code>）。5 块靶在轮盘上等角分布（72° 间隔），因此先对 θ 做 <code>mod 72°</code> 解缠，使换靶与 VERIFY 期间相位保持连续，不会因靶编号切换重置角速度历史。跟踪器在样本达到条件后同时拟合三种运动模型并做留出验证：① 线性（固定靶/匀速小机关）；② 二次（近似常加速度过渡）；③ 规则正弦模型 <code>speed(t) = a·sin(ω(t−t0)) + (2.090 − a)</code>，对应大能量机关的参数范围 a∈[0.780,1.045]、ω∈[1.884,2.000]。正弦拟合先以 25 点网格粗搜 ω、再局部 9 点细化，固定 ω 后用线性最小二乘求系数并迭代满足自洽关系 <code>a = ω·hypot(c1, c2)</code>，单次拟合约 4–10 ms，并以 30 ms 节流避免每帧重算；通过残差与留出误差（sine_tol、holdout 门限）在模型间稳定切换，避免噪声下抖动。|ω| 小于死区 0.055 rad/s 时按固定靶处理。预测采用迭代法 <code>predict_intercept</code>：先解算枪管角并求飞行时间 T_hit，再把靶心外推到预测时刻，重解枪管角并更新枪口位置与飞行时间，迭代 4 次收敛。全链路同时补偿相机帧年龄（图像时间戳到当前时刻）与开火链路时延 <code>fire_latency_s</code>（默认 0.012 s），即外推到实际发弹时刻而不是当前帧时刻。官方弹道 12 m/s、距离约 2 m，T_hit ≈ 165 ms；小能量机关 ω = π/3 rad/s 时提前角约 9.9°，若忽略提前量将偏离靶心约 0.35 m 而必然脱靶；大机关在 T_hit 内速度明显变化，正弦模型显著降低预测误差（离线合成测试中误差均值 0.017–0.089°）。</p>

<h2>5.3 云台跟踪控制与开火门限</h2>
<p>官方云台伺服本身是 Kp = 12 的位置比例 + 速度/加速度前馈，视觉节点只需给出目标角与前馈项：控制器对相邻帧的期望角 (yaw_d, pitch_d) 做差分并低通（α = 0.5，限幅 yaw 2.6 rad/s、pitch 2.0 rad/s）得到速度前馈，与目标角一起写入 <code>/vision_to_gimbal</code>（mode 1 跟踪，mode 2 跟踪并开火单帧脉冲）。开火门限：当前云台角与期望角的误差 max(|Δyaw|, |Δpitch|) ≤ <code>aim_tol_rad = 0.0065 rad</code>（约 0.37°，对应弹着点偏差约 13 mm）并连续保持 <code>settle_frames = 2</code> 帧，同时距上次开火 ≥ 0.32 s、PnP 重投影达标；满足后仅发一帧 mode = 2，由官方发射架做 3 发/s 限流。节点在每次开火日志中记录 <code>motion_model</code>、<code>delay_to_fire</code>、<code>processing_ms</code> 等字段，便于真实 Gazebo 首跑时定位延迟与模型选择问题。</p>

<h2>5.4 鲁棒性设计</h2>
<ul>
  <li><strong>不依赖漏靶事件：</strong>官方只在有效/无效命中时发 <code>/rune/hit</code>，漏靶、超时换靶没有事件。控制器通过 VERIFY 超时自恢复 + 每帧重新检测待激活靶（4 灯全亮）自然处理换靶；跟踪器对 72° 相位解缠，换靶不丢角速度历史。</li>
  <li><strong>检测回退：</strong>主阈值缺少待激活靶时启用放宽阈值回退并合并去重，适应暗光、褪色、模糊与压缩噪声；全暗/全灰画面经几何门控保持零误检。</li>
  <li><strong>时间域防护：</strong><code>VisionTimeSync</code> 在仿真时钟模式下直接用 <code>/clock</code>，墙钟模式下用图像时间戳估计偏移对齐云台反馈，图像时间戳为 0 时退回内部连续时钟，避免墙钟与仿真时间混用；单帧处理超过 15 ms 时节流告警，提示 60 Hz 实时性风险。</li>
  <li><strong>位置一致性锁定：</strong>以世界坐标而非像素做帧间一致性判断，云台转动不会破坏锁定；换靶或遮挡后清空 ω 历史，避免用旧靶角速度预测新靶。</li>
  <li><strong>位姿合理性门控：</strong>靶心 y 与轴心偏差 ≤ 0.15 m、到轴心距离 0.21~0.47 m、z 偏差 ≤ 0.43 m、重投影 ≤ 2.5 px，过滤异常 PnP 解。</li>
  <li><strong>并发安全：</strong>ROS 2 节点使用 3 线程 <code>MultiThreadedExecutor</code>，图像/相机内参为互斥回调组，云台与命中回执为可重入回调组，共享状态均由锁保护；云台缓冲按图像时刻取最近样本并做短时角速度外推，时间域失配时退回最新样本。</li>
  <li><strong>安全释放：</strong>节点 <code>destroy_node</code> 时发布 mode = 0，释放云台控制。</li>
</ul>

<h1 id="sec6">6 官方仿真环境与四阶段击打（40 分）</h1>
<h2>6.1 ROS 2 适配包 robomini_aim</h2>
<p>官方仿真 <code>tianze-dev/robomini_sim</code> 基于 Gazebo Harmonic + ROS 2 Jazzy。本工程按其源码逐文件核对后交付可直接构建的 ament_python 功能包 <code>official_sim/ros2_ws/src/robomini_aim</code>（entry points：<code>aim_node = robomini_aim.node:main</code>、<code>camera_viewer = robomini_aim.viewer_node:main</code>），模块包括 <code>config / geometry / detector / pose / motion / time_sync / frame_utils / controller / visual / overlay / node / viewer_node</code>，并提供 <code>launch/aim.launch.py</code>（可一键拉起仿真 + 瞄准 + 相机查看/录像）与 Ubuntu 构建/运行脚本。接口如下：</p>
<table class="data-table">
  <caption>表 6-1 robomini_aim 的 ROS 2 接口（不使用 /rune/state）</caption>
  <tr><th class="c" style="width:8%">方向</th><th style="width:20%">话题</th><th style="width:20%">类型</th><th>用途</th></tr>
  <tr><td class="c">订阅</td><td><code>/camera/image_raw</code></td><td><code>sensor_msgs/Image</code></td><td>发射架相机图像 1280×720@60 Hz（同步支持 rgb8/bgr8/rgba8/mono8/bayer）</td></tr>
  <tr><td class="c">订阅</td><td><code>/camera/camera_info</code></td><td><code>sensor_msgs/CameraInfo</code></td><td>在线更新内参 K 与图像尺寸</td></tr>
  <tr><td class="c">订阅</td><td><code>/gimbal_to_vision</code></td><td><code>GimbalToVision</code></td><td>实测 yaw/pitch、角速度、弹速、余弹、时间戳</td></tr>
  <tr><td class="c">订阅</td><td><code>/rune/hit</code></td><td><code>RuneHit</code></td><td>命中回执（valid、target、score、was_pending）：结束 VERIFY 并清空跟踪</td></tr>
  <tr><td class="c">发布</td><td><code>/vision_to_gimbal</code></td><td><code>VisionToGimbal</code></td><td>mode 0 不控制 / 1 指云台 / 2 指云台并请求开火（单帧）；目标角 + 一/二阶前馈</td></tr>
</table>
<p>节点参数（<code>-p 名称:=值</code>）：<code>side</code>（blue/red）、<code>aim_tol_rad</code>（0.0065）、<code>omega_zero_deadband</code>（0.055）、<code>d_s_min</code>/<code>d_v_min</code>（110/90，HSV 阈值，可在 Gazebo 真实渲染下微调）、<code>d_min_confidence</code>（0.42）、<code>max_shots</code>（0 不限）、<code>debug_dir</code>/<code>debug_stride</code>（可选保存调试图与开火 JSON）。</p>
<p>新增参数：<code>fire_latency_s</code>（0.012，开火链路时延补偿）、<code>d_min_area_px</code>、<code>d_min_fill</code>、<code>d_min_solidity</code>、<code>d_aspect_min</code>、<code>d_aspect_max</code>、<code>adaptive_fallback</code>（true，放宽阈值回退）、<code>slow_frame_warn_ms</code>（15，单帧慢帧告警）。<code>camera_viewer</code> 另支持 <code>headless</code>、<code>process_stride</code>（默认 2）、<code>record_path</code>、<code>snapshot_dir</code>、<code>save_json</code>、<code>max_frames</code> 等参数；<code>camera_viewer</code> 同样订阅 <code>/camera/image_raw</code>、<code>/camera/camera_info</code>、<code>/gimbal_to_vision</code>，仅用于显示/录像，不发布控制指令。</p>
<pre># 在官方 robomini_sim 仓库中构建并运行（Linux / Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic）
bash official_sim/scripts/install_into_official.sh &lt;robomini_sim 仓库根目录&gt;   # 复制包并增量 colcon build
source /opt/ros/jazzy/setup.bash &amp;&amp; source &lt;robomini_sim&gt;/ros2_ws/install/setup.bash

# 一键：启动官方仿真 + 瞄准节点 + 无头相机查看/录像（默认 gui:=false viewer_headless:=true）
ros2 launch robomini_aim aim.launch.py side:=blue gui:=true viewer_headless:=false

# 或分步启动
ros2 launch robomini_sim sim.launch.py                 # 默认 side:=blue control_mode:=auto ammo_mode:=unlimited
ros2 run robomini_aim aim_node --ros-args -p side:=blue
ros2 run robomini_aim camera_viewer --ros-args -p side:=blue -p headless:=false

# 带证据留存的真实 Gazebo 运行（自动建 snapshots/debug/viewer.mp4/run.log）
bash official_sim/scripts/run_real_gazebo.sh --sim-root &lt;robomini_sim 仓库根目录&gt; --side blue --gui --window --evidence --seconds 120
# 红方：launch / 节点 / 脚本均传 side:=red</pre>
<div class="callout">
  <p><strong>重要：</strong>上述 ROS 2 节点、launch 与 Ubuntu 脚本已通过语法检查、接口对照与离线闭环逻辑验证，但<strong>尚未在真实 Gazebo 中实跑</strong>（开发机无 Ubuntu/ROS 2/Gazebo）。因此本节的 40/40、900/900 与录像截图均来自 6.2 节的离线协议验证台，真实 Gazebo 成绩需按 6.4 节完成后重新留证并替换。</p>
</div>

<h2>6.2 协议一致离线验证台 MockRuneSim</h2>
<p>开发机为 Windows，没有 ROS 2 Jazzy / Gazebo Harmonic（WSL 不可用），因此除交付 ROS 2 包外，还实现了纯 Python + OpenCV 的离线验证台 <code>official_sim/scripts/offline_mock_sim.py</code>：它按官方源码复现相机内外参、云台伺服（Kp = 12、死区 0.2°、yaw 180°/s、pitch 120°/s、a_max = 300 rad/s²、限位与速度低通反馈）、弹道与命中判定（12 m/s + g、出膛点计算、过靶面径向 ≤ 0.1175 m）、四阶段规则与 auto 计分（30/40/50/60），并用 3D 投影渲染近似官方场景（暗背景、旋转轮盘与 5 块靶板、4 灯/2 灯/灭灯、蓝红发光色、光晕与噪声）。同一个 <code>OfficialAimController</code> 接入该闭环，接口与 ROS 节点完全一致；所有结果 JSON 中均显式标注 <code>is_real_gazebo=false</code> 与“非 Gazebo”说明。</p>
<div class="callout">
  <p><strong>覆盖与边界：</strong>验证台覆盖相机投影与 60 Hz 帧率、云台伺服动力学、弹道命中、阶段规则与计分、3 s 换靶、渲染外观近似，并已在 37 项离线断言（含检测退化、时间同步、运动模型与非线性提前量）中验证；<strong>不覆盖</strong> Gazebo 真实光照/材质/运动模糊、ROS 2 通信延迟与丢帧、C++ 插件在 Gazebo 中的实际执行。真实环境首跑时可用 <code>debug_dir</code>/<code>snapshot_dir</code> 保存调试图与截图，并按渲染效果微调 HSV、置信度与 <code>fire_latency_s</code>。</p>
</div>

<h2>6.3 四阶段配置与运行结果</h2>
<p><code>scripts/task4_run_sim.py</code> 以 <code>MockRuneSim</code> + <code>OfficialAimController</code> 跑完整四阶段（auto 模式），逐帧渲染中文 HUD 并录制 60 fps 演示视频，每阶段保存一张带完整标注与状态的截图。默认演示（红方，seed 7）结果：</p>
{{SIM_TABLE}}
<p>四阶段共发射 {{SIM_SHOTS}} 发、有效命中 {{SIM_HITS}} 发、脱靶 {{SIM_MISSES}} 发，考核折算 <strong>{{SIM_ASSESS}}/40</strong>，官方 auto 分 <strong>{{SIM_AUTO}}/900</strong>；命中落点距靶心残差均值 {{SIM_RES_MEAN}} mm、最大 {{SIM_RES_MAX}} mm（命中半径 117.5 mm，余量充足）。另在全分辨率、蓝方 seed 7 的协议验证台 <code>offline_mock_sim.py</code> 上复跑：官方 auto 分 {{MOCK_SCORE}}/{{MOCK_MAX}}，发射 {{MOCK_SHOTS}} 发命中 {{MOCK_HITS}} 发、脱靶 {{MOCK_MISSES}} 发、无效命中 {{MOCK_INVALID}}，仿真时长 {{MOCK_TIME}} s，落点残差最大 {{MOCK_RES_MAX}} mm（结果见 <code>official_sim/outputs/mock_result_blue_seed7.json</code>）。</p>
<figure>
  <img src="__IMG_STAGE4__" alt="四阶段运行截图 大能量机关">
  <figcaption>图 6-1 阶段 4 大能量机关运行截图：左侧 HUD 显示阶段/状态/命中统计/靶心世界坐标/ω/T_hit/超前角/期望角与转角差/前馈，右侧为四阶段进度，画面内为检测框与预测开火点黄 ×</figcaption>
</figure>
<figure>
  <img src="__IMG_STAGE3__" alt="四阶段运行截图 小能量机关">
  <figcaption>图 6-2 阶段 3 小能量机关运行截图：HUD 显示 ω、T_hit 与超前角，黄 × 为预测开火点（离线协议验证台，非 Gazebo）</figcaption>
</figure>
<p>演示视频 <code>demo/算法演示视频.mp4</code> 完整记录了四阶段从搜索、锁定、跟踪、开火到命中的全过程（{{SIM_FRAMES}} 帧，1280×720@60 fps）。该视频由离线协议验证台录制，真实 Gazebo 的视频需在 Ubuntu 上实跑后另行录制并替换。</p>

<h2>6.4 真实 Gazebo 首跑清单（Ubuntu 24.04）</h2>
<ol>
  <li><strong>构建与启动：</strong>克隆官方 <code>robomini_sim</code>，执行 <code>bash official_sim/scripts/install_into_official.sh &lt;repo&gt;</code>；先跑 <code>ros2 launch robomini_sim sim.launch.py side:=blue</code> 确认官方示例正常，用 <code>ros2 topic hz /camera/image_raw</code> 确认相机约 60 Hz。</li>
  <li><strong>录证据：</strong>执行 <code>bash official_sim/scripts/run_real_gazebo.sh --sim-root &lt;repo&gt; --side blue --gui --window --evidence --seconds 120</code>，自动生成 <code>snapshots/</code>、<code>debug/</code>、<code>viewer.mp4</code> 与 <code>run.log</code>。</li>
  <li><strong>核检测：</strong>看 <code>viewer</code> 截图/日志，确认待激活 4 灯与已激活 2 灯的识别正确、无红灯/背景误检；若漏检先调 <code>d_s_min / d_v_min / d_min_confidence</code>，再调 <code>d_min_fill / d_min_solidity / d_aspect_min / d_aspect_max</code>，保持 <code>adaptive_fallback:=true</code>。</li>
  <li><strong>核时延与模型：</strong>查看开火 JSON 的 <code>motion_model</code>（big 阶段应为 <code>sine</code>）、<code>delay_to_fire</code>、<code>processing_ms</code> 与 <code>aim_err</code>；若发弹偏早/偏晚，用录得的延迟校准 <code>fire_latency_s</code>（默认 0.012 s），必要时将 <code>aim_tol_rad</code> 从 0.0065 微调到 0.008–0.010。</li>
  <li><strong>性能：</strong>若 60 Hz 下丢帧或单帧告警频繁，可先设 <code>viewer_stride:=2</code>（aim 节点仍逐帧）；需要逐帧排查时再设 <code>process_stride:=1</code>。</li>
  <li><strong>替换证据：</strong>实跑成功后，把真实 Gazebo 的阶段截图、视频与结果 JSON 覆盖到 <code>outputs/</code>、<code>demo/</code>，同步更新本文档与 <code>README.md</code> 中的“离线协议验证台”表述。</li>
</ol>

<h1 id="sec7">7 测试验证与鲁棒性</h1>
<h2>7.1 离线自测</h2>
<p><code>tests/run_tests.py</code> 以官方几何与协议为口径，共 {{TEST_TOTAL}} 项断言全部通过（结果见 <code>outputs/test_report.json</code>），覆盖相机几何、灯效识别（含压暗/褪色/模糊/噪声/JPEG 压缩与全暗误检）、PnP 位姿（含几何先验选解）、弹道与非线性提前量、时间同步、运动模型辨识、规则/命中、合规检查与闭环。主要断言如下：</p>
<ul>
{{TEST_LIST}}
</ul>

<h2>7.2 多种子与双方回归</h2>
<p>在协议验证台上以半分辨率（<code>--scale 0.5</code>，加速用）对蓝方 seed 1~5 与红方 seed 7 做回归，全部完成四阶段并取得 auto 满分：</p>
{{MULTISEED_TABLE}}
<p>此外可运行 <code>python official_sim/scripts/offline_mock_sim.py --seed 7 --team blue --max-seconds 40 --record ... --out-json ...</code> 复现全分辨率结果；<code>python scripts/task4_run_sim.py --seed 7 --team red</code> 复现带中文 HUD 的演示视频与阶段截图。</p>

<h1 id="sec8">8 部署说明、交付清单与已知限制</h1>
<h2>8.1 运行环境与命令</h2>
<pre>pip install -r requirements.txt        # numpy / opencv-python / pillow
cd 算法
python scripts/task1_detect_image.py           # 任务1 红方标注（默认）
python scripts/task1_detect_image.py --team blue
python scripts/task2_camera_live.py            # 任务2 实时显示（无摄像头自动回退离线验证台相机）
python scripts/task2_camera_live.py --source sim --duration 9 --record demo/相机实时显示演示.mp4 --headless
python scripts/task3_pose.py                   # 任务3 单帧位姿 + 30 组精度统计
python scripts/task4_run_sim.py                # 任务4 四阶段闭环（离线验证台）+ 录像 + 阶段截图（约 70 s）
python scripts/run_multiseed.py                # 多种子/双方回归（6 组，0.5×，约 100 s）
python tests/run_tests.py                      # 离线自测（{{TEST_TOTAL}} 项）</pre>
<p>真实 Gazebo 与 ROS 2 部署（Linux / Ubuntu 24.04）：见 6.1、6.4 节命令与 <code>official_sim/README.md</code>。<code>official_sim/scripts/install_into_official.sh</code> 负责把包复制进官方工作区并增量构建，<code>official_sim/scripts/run_real_gazebo.sh</code> 负责一键启动并留存截图、视频与日志。</p>

<h2>8.2 交付清单</h2>
<table class="data-table">
  <caption>表 8-1 交付文件与用途</caption>
  <tr><th style="width:36%">路径</th><th>内容</th></tr>
  <tr><td><code>official_sim/ros2_ws/src/robomini_aim/</code></td><td>官方仿真 ROS 2 适配包（config / geometry / detector / pose / motion / time_sync / frame_utils / controller / visual / overlay / node / viewer_node / launch）</td></tr>
  <tr><td><code>official_sim/scripts/offline_mock_sim.py、scene_utils.py、ui.py</code></td><td>协议一致离线验证台、官方几何静态场景、中文标注 UI 工具</td></tr>
  <tr><td><code>official_sim/scripts/install_into_official.sh、run_real_gazebo.sh</code></td><td>Ubuntu 构建安装脚本与真实 Gazebo 一键运行/取证脚本</td></tr>
  <tr><td><code>scripts/task1_detect_image.py … task4_run_sim.py、run_multiseed.py</code></td><td>任务 1~4 可执行脚本与多种子回归；<code>build_tech_doc.py</code>、<code>make_doc_assets.py</code> 为本文档生成脚本</td></tr>
  <tr><td><code>tests/run_tests.py</code></td><td>官方几何/协议口径离线自测（{{TEST_TOTAL}} 项断言）</td></tr>
  <tr><td><code>outputs/</code></td><td>任务 1~3 标注图与 JSON、<code>sim_result.json</code>、四阶段截图、<code>test_report.json</code>、<code>multiseed_report.json</code></td></tr>
  <tr><td><code>demo/</code></td><td><code>算法演示视频.mp4</code>（四阶段闭环）、<code>相机实时显示演示.mp4</code></td></tr>
  <tr><td><code>official_sim/outputs/、official_sim/demo/</code></td><td>官方协议验证台结果 JSON、阶段截图与全程录像</td></tr>
  <tr><td><code>docs/</code>、<code>config/default.json</code>、<code>README.md</code></td><td>技术文档 DOCX/HTML 及配图、官方配置快照、工程说明</td></tr>
  <tr><td><code>.git/</code></td><td>本地 Git 仓库（含完整提交历史），待电控同学建立远端仓库后推送</td></tr>
</table>

<h2>8.3 已知限制与改进方向</h2>
<ul>
  <li><strong>未在真实 Gazebo 中实跑：</strong>开发机无法安装 ROS 2 Jazzy + Gazebo Harmonic，<code>robomini_aim</code> 已通过与官方接口/常量逐项对齐并在协议一致验证台上闭环验证；Gazebo 真实渲染下的 HSV 阈值、曝光与运动模糊影响需在 Linux 上首跑时微调（参数已全部暴露）。</li>
  <li><strong>检测依赖高饱和发光：</strong>真实场景灯光干扰或过曝会改变灯条色相与长宽比，可在 Gazebo 中按实际图像整定 <code>d_s_min / d_v_min / d_min_fill / d_aspect_min / d_aspect_max</code>，必要时在预测位置附近做 ROI 局部检测以抗运动模糊。离线验证台已覆盖压暗、褪色、模糊、噪声与 JPEG 压缩退化。</li>
  <li><strong>弹道模型：</strong>采用官方理想模型（12 m/s 初速 + g = 9.81、无空气阻力）；实车需按实测弹速与重力补偿标定，并把发射延迟计入 T_hit。</li>
  <li><strong>视场边缘部分出画：</strong>待激活靶被画面截断不足 4 条灯时会被判无效并等待云台转回；因锁定前云台保持指向轴心，5 靶始终位于 60°×35° 视场中心附近，实际闭环中未触发。</li>
  <li><strong>大能量机关预测：</strong>已实现线性/二次/正弦三种模型的在线拟合与留出验证，正弦模型按官方速度公式 <code>a·sin(ω(t−t0)) + (2.090−a)</code> 建模；离线合成测试中预测误差均值 0.017–0.089°。真实 Gazebo 中仍需确认 60 Hz 输入与链路时延，<code>fire_latency_s</code>（默认 0.012 s）需按实际录得的 <code>delay_to_fire</code> 校准。</li>
  <li><strong>真实 Gazebo 未实跑：</strong>这是当前最大的待办与评分风险；离线协议验证台不能替代官方仿真成绩，提交前必须在 Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic 上完成四阶段实跑并留证。</li>
</ul>
<h2>8.4 Git 版本管理</h2>
<p>代码已用 Git 管理（本目录 <code>.git</code>，分支 <code>main</code>，本地已有完整提交历史）。行尾统一为 LF，Ubuntu 脚本已设置可执行位。远端仓库由电控同学统一建立后执行：</p>
<pre>git remote add origin &lt;仓库地址&gt;
git push -u origin main</pre>
<p>推送后在提交文档中附上仓库地址；如需在另一台 Ubuntu 机器上直接运行，克隆仓库后按 6.1 节构建即可。</p>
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
        '<table class="data-table"><caption>表 6-2 四阶段闭环运行结果（outputs/sim_result.json，红方 seed 7，auto 模式）</caption>'
        '<tr><th class="c">阶段</th><th>模式</th><th>规则说明</th><th class="c">命中/需命中</th>'
        '<th class="c">发弹</th><th class="num">用时</th><th class="num">官方分</th><th class="num">考核分</th></tr>'
        + "".join(rows) + "</table>"
    )


def _test_list(report: dict) -> str:
    items = []
    for r in report.get("results", []):
        items.append(f'<li><strong>{r["test"]}</strong>：{r["detail"]}</li>')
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
        '<table class="data-table"><caption>表 7-1 多种子/双方闭环回归（outputs/multiseed_report.json，0.5× 分辨率，auto 模式）</caption>'
        '<tr><th class="c">方</th><th class="c">seed</th><th class="c">全部完成</th><th class="num">官方分</th>'
        '<th class="c">命中/发射</th><th class="c">脱靶</th><th class="num">仿真时长</th><th class="num">落点最大残差</th></tr>'
        + "".join(rows) + "</table>"
    )


def build() -> str:
    sim = load_json("outputs/sim_result.json", {})
    mock = load_json("official_sim/outputs/mock_result_blue_seed7.json", {})
    report = load_json("outputs/test_report.json", {})
    multi = load_json("outputs/multiseed_report.json", {})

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
        "{{SIM_TABLE}}": _sim_table(sim) if sim else "<p>（未找到 outputs/sim_result.json）</p>",
        "{{SIM_SHOTS}}": str(sim.get("totals", {}).get("shots_fired", "—")),
        "{{SIM_HITS}}": str(sim.get("totals", {}).get("shots_hit", "—")),
        "{{SIM_MISSES}}": str(sim.get("totals", {}).get("misses", "—")),
        "{{SIM_ASSESS}}": str(sim.get("assessment", {}).get("score", "—")),
        "{{SIM_AUTO}}": str(sim.get("official_auto", {}).get("score", "—")),
        "{{SIM_RES_MEAN}}": f'{sim.get("hit_residual_m", {}).get("mean", 0) * 1000:.1f}' if sim else "—",
        "{{SIM_RES_MAX}}": f'{sim.get("hit_residual_m", {}).get("max", 0) * 1000:.1f}' if sim else "—",
        "{{SIM_FRAMES}}": str(sim.get("totals", {}).get("video_frames", "—")),
        "{{MOCK_SCORE}}": str(mock.get("score", "—")),
        "{{MOCK_MAX}}": str(mock.get("score_max_expected", 900)),
        "{{MOCK_SHOTS}}": str(mock.get("shots_fired", "—")),
        "{{MOCK_HITS}}": str(mock.get("hits_total", "—")),
        "{{MOCK_MISSES}}": str(mock.get("misses_total", "—")),
        "{{MOCK_INVALID}}": str(mock.get("invalid_hits", "—")),
        "{{MOCK_TIME}}": f'{mock.get("sim_time_s", 0):.2f}' if mock else "—",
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
