"""生成技术文档用配图：系统架构图 + 压缩后的截图 JPG（嵌入 HTML→DOCX 用）。"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from PIL import Image, ImageDraw, ImageFont

IMG_DIR = ROOT / "docs" / "images"
IMG_DIR.mkdir(parents=True, exist_ok=True)


def font(size: int, bold: bool = False):
    for p in (["C:/Windows/Fonts/msyhbd.ttc"] if bold else []) + ["C:/Windows/Fonts/msyh.ttc"]:
        try:
            return ImageFont.truetype(p, size)
        except Exception:
            pass
    return ImageFont.load_default()


def rrect(d, box, r, fill, outline=None, width=1):
    d.rounded_rectangle(box, radius=r, fill=fill, outline=outline, width=width)


def draw_arch() -> None:
    W, H = 1520, 560
    bg = (247, 249, 252)
    img = Image.new("RGB", (W, H), bg)
    d = ImageDraw.Draw(img)
    primary, secondary, text, muted = (31, 58, 95), (46, 74, 107), (38, 48, 62), (110, 124, 142)

    rows = [
        ("① 感知层：灯效识别与标注", (20, 132, 78), [
            ("相机 / 仿真相机取帧", "真实/视频/离线验证台 60Hz"),
            ("HSV 灯条分割", "蓝单段 / 红双段 + S,V 门限"),
            ("几何筛选与单链接聚簇", "minAreaRect + 3.6×条长归组"),
            ("灯效分类", "4 条全亮=待激活 / 2 条切向=已激活"),
            ("输出结构化检测", "靶心 / 四角点 / 置信度"),
        ]),
        ("② 解算层：位姿与枪管转角", (36, 92, 168), [
            ("四灯条中心 PnP", "IPPE + LM（正方形 0.067175 m）"),
            ("靶心世界坐标", "Rz(base_yaw+yaw)·Rx(pitch)，扣 0.007 m"),
            ("极角 θ 与运动模型", "72° 相位解缠 + 线性/二次/正弦选择"),
            ("时延补偿与飞行时间", "曝光→开火时延 + 非线性外推"),
            ("期望 yaw / pitch 与转角", "含重力下坠 + 出膛前移 0.025 m"),
        ]),
        ("③ 控制层：状态机与击打", (176, 106, 10), [
            ("状态机", "SEARCH→LOCK→AIM→VERIFY"),
            ("云台控制 + 时间对齐", "目标角+前馈；云台/图像时间对齐"),
            ("开火", "误差≤0.0065 rad 连续 2 帧"),
            ("命中回执", "/rune/hit 或 0.42 s 超时恢复"),
            ("下一靶 / 下一阶段", "重新检测，不订阅 /rune/state"),
        ]),
    ]

    bw, bh, gap = 258, 96, 34
    x0, margin = 44, 44
    ys = [58, 224, 390]
    for r_idx, (tag, tag_col, boxes) in enumerate(rows):
        y = ys[r_idx]
        # 行标签
        tf = font(19, True)
        tw = d.textbbox((0, 0), tag, font=tf)[2]
        rrect(d, [margin - 8, y - 38, margin - 8 + tw + 28, y - 8], 12, tag_col)
        d.text((margin + 6, y - 35), tag, font=tf, fill=(255, 255, 255))
        for i, (title, sub) in enumerate(boxes):
            x = x0 + i * (bw + gap)
            rrect(d, [x, y, x + bw, y + bh], 14, (255, 255, 255), secondary, 2)
            rrect(d, [x, y, x + 6, y + bh], 3, tag_col)
            d.text((x + 20, y + 16), title, font=font(20, True), fill=primary)
            if sub.startswith("SEARCH"):
                d.text((x + 20, y + 46), "SEARCH→LOCK→AIM", font=font(15), fill=muted)
                d.text((x + 20, y + 68), "→FIRE→VERIFY", font=font(15), fill=muted)
            else:
                sub_font = font(13) if len(sub) > 26 else font(15)
                d.text((x + 20, y + 52), sub, font=sub_font, fill=muted)
            if i < len(boxes) - 1:
                ax0, ax1 = x + bw + 4, x + bw + gap - 4
                ay = y + bh // 2
                d.line([ax0, ay, ax1 - 8, ay], fill=(122, 135, 150), width=3)
                d.polygon([(ax1, ay), (ax1 - 11, ay - 7), (ax1 - 11, ay + 7)], fill=(122, 135, 150))
        # 行间折线箭头
        if r_idx < len(rows) - 1:
            last_x = x0 + 4 * (bw + gap) + bw // 2
            first_x = x0 + bw // 2
            y_mid = y + bh + (ys[r_idx + 1] - (y + bh)) // 2
            y_next = ys[r_idx + 1]
            pts = [(last_x, y + bh + 2), (last_x, y_mid), (first_x, y_mid), (first_x, y_next - 8)]
            d.line(pts, fill=(122, 135, 150), width=3, joint="curve")
            d.polygon([(first_x, y_next - 1), (first_x - 7, y_next - 12), (first_x + 7, y_next - 12)],
                      fill=(122, 135, 150))
    img.save(IMG_DIR / "arch.png")
    print("saved", IMG_DIR / "arch.png")


def export_jpgs() -> None:
    mapping = {
        "outputs/sim_stage4_帧.png": "fig_stage4.jpg",
        "outputs/sim_stage3_帧.png": "fig_stage3.jpg",
        "outputs/sim_stage1_帧.png": "fig_stage1.jpg",
        "outputs/task1_标注结果.png": "fig_task1.jpg",
        "outputs/task1_标注结果_蓝方.png": "fig_task1_blue.jpg",
        "outputs/task2_相机实时画面截图.png": "fig_task2.jpg",
        "outputs/task3_位姿标注图.png": "fig_task3.jpg",
    }
    for src, dst in mapping.items():
        p = ROOT / src
        if not p.exists():
            print("missing", p)
            continue
        im = Image.open(p).convert("RGB")
        if im.width > 1280:
            im = im.resize((1280, int(im.height * 1280 / im.width)), Image.LANCZOS)
        im.save(IMG_DIR / dst, quality=86, optimize=True)
        print("saved", dst, im.size)


if __name__ == "__main__":
    draw_arch()
    export_jpgs()
