#!/usr/bin/env python3
"""
把 ESPDet-Pico_DetectorDriver 板子串口输出解析出来，把检测框画到对应测试图上并显示。

用法（推荐用带 Pillow/pyserial 的 Python）：
    # 直接监听串口，板子跑完 t1~t4 后自动弹窗显示
    python draw_board_output.py --port COM9

    # 解析已保存的 idf.py monitor 日志（- 表示从标准输入读）
    python draw_board_output.py --log board.log

    # 交互式粘贴日志（粘贴完按 Ctrl+Z 回车 / Ctrl+D 结束）
    python draw_board_output.py --paste

    # 只保存不显示
    python draw_board_output.py --log board.log --no-show --out result.png

解析的日志格式（ESPDet-Pico_DetectorDriver 的 main.cpp 输出）：
    I (...) detectortest: t1.jpg => 12 detections
    I (...) detectortest:   [0] category=0 score=0.9737 box=(113,114,158,128)
"""

import argparse
import re
import sys
import time
from collections import OrderedDict
from pathlib import Path

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError:
    sys.exit("需要 Pillow：请用 ESPDet-espdl\\.venv\\Scripts\\python.exe 运行，或 pip install pillow")

ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
HEADER_RE = re.compile(r"([A-Za-z0-9_\-]+\.jpe?g)\s*=>\s*(\d+)\s+detections")
DET_RE = re.compile(
    r"\[\s*\d+\s*\]\s+category\s*=\s*(\d+)\s+score\s*=\s*([0-9.]+)\s+"
    r"box\s*=\s*\(\s*(-?\d+)\s*,\s*(-?\d+)\s*,\s*(-?\d+)\s*,\s*(-?\d+)\s*\)"
)
DONE_RE = re.compile(r"All tests complete", re.I)

BOX_COLOR = (255, 60, 60)


class BoardParser:
    """把板子日志解析成 {图片名: [(category, score, (x1, y1, x2, y2)), ...]}"""

    def __init__(self):
        self.runs = OrderedDict()
        self.cur_name = None
        self.cur_list = None
        self.finished = False

    def feed_line(self, line):
        line = ANSI_RE.sub("", line).strip()
        if not line:
            return
        m = HEADER_RE.search(line)
        if m:
            self._finish_current()
            self.cur_name = m.group(1)
            self.cur_list = []
            return
        m = DET_RE.search(line)
        if m and self.cur_name is not None:
            cat = int(m.group(1))
            score = float(m.group(2))
            box = tuple(int(m.group(i)) for i in range(3, 7))
            self.cur_list.append((cat, score, box))
            return
        if DONE_RE.search(line):
            self._finish_current()
            self.finished = True

    def _finish_current(self):
        if self.cur_name is not None:
            self.runs[self.cur_name] = self.cur_list
            self.cur_name = None
            self.cur_list = None

    def finish(self):
        self._finish_current()
        return self.runs


def load_font(size):
    for name in ("arial.ttf", "msyh.ttc", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except Exception:
            pass
    return ImageFont.load_default()


def draw_detections(img, dets):
    img = img.convert("RGB")
    draw = ImageDraw.Draw(img)
    font = load_font(max(14, img.width // 38))
    for _cat, score, (x1, y1, x2, y2) in dets:
        x1, x2 = sorted((x1, x2))
        y1, y2 = sorted((y1, y2))
        x1 = max(0, min(img.width - 1, x1))
        x2 = max(0, min(img.width - 1, x2))
        y1 = max(0, min(img.height - 1, y1))
        y2 = max(0, min(img.height - 1, y2))
        draw.rectangle([x1, y1, x2, y2], outline=BOX_COLOR, width=3)
        label = f"part {score:.2f}"
        try:
            bbox = draw.textbbox((0, 0), label, font=font)
            tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
        except Exception:
            tw, th = len(label) * 8, 14
        ly = max(0, y1 - th - 6)
        draw.rectangle([x1, ly, x1 + tw + 8, ly + th + 6], fill=BOX_COLOR)
        draw.text((x1 + 4, ly + 2), label, fill=(255, 255, 255), font=font)
    return img


def make_grid(runs, images_dir, max_cell_w=640):
    cells = []
    for name, dets in runs.items():
        path = images_dir / name
        if not path.exists():
            print(f"[warn] 找不到图片 {path}，跳过", file=sys.stderr)
            continue
        img = Image.open(path).convert("RGB")
        img = draw_detections(img, dets)
        if img.width > max_cell_w:
            ratio = max_cell_w / img.width
            img = img.resize((int(img.width * ratio), int(img.height * ratio)), Image.LANCZOS)
        cells.append((name, len(dets), img))
    if not cells:
        return None

    cols = 2 if len(cells) > 1 else 1
    rows = (len(cells) + cols - 1) // cols
    cell_w = max(c[2].width for c in cells)
    cell_h = max(c[2].height for c in cells) + 30
    canvas = Image.new("RGB", (cols * cell_w, rows * cell_h), (30, 30, 30))
    draw = ImageDraw.Draw(canvas)
    font = load_font(16)
    for i, (name, n, im) in enumerate(cells):
        r, c = divmod(i, cols)
        x = c * cell_w + (cell_w - im.width) // 2
        y = r * cell_h + 26
        canvas.paste(im, (x, y))
        draw.text((c * cell_w + 8, r * cell_h + 4), f"{name}   {n} detections",
                  fill=(255, 255, 255), font=font)
    return canvas


def read_serial(port, baud, parser, idle_timeout):
    try:
        import serial
    except ImportError:
        sys.exit("需要 pyserial：pip install pyserial，或用 --log 解析已保存的日志")
    ser = serial.Serial(port, baud, timeout=0.5)
    print(f"[serial] 已打开 {port} @ {baud}，等待板子输出（Ctrl+C 结束）...", file=sys.stderr)
    last_data = time.time()
    started = False
    try:
        while True:
            raw = ser.readline()
            if raw:
                last_data = time.time()
                started = True
                line = raw.decode("utf-8", errors="ignore")
                parser.feed_line(line)
                clean = ANSI_RE.sub("", line)
                m = HEADER_RE.search(clean)
                if m:
                    print(f"[board] {m.group(1)} => {m.group(2)} detections")
                if parser.finished:
                    break
            elif idle_timeout and started and (time.time() - last_data) > idle_timeout:
                print(f"[serial] {idle_timeout}s 无新数据，结束读取", file=sys.stderr)
                break
    except KeyboardInterrupt:
        print("\n[serial] 手动结束", file=sys.stderr)
    finally:
        ser.close()


def read_log(path, parser):
    if path == "-":
        for line in sys.stdin:
            parser.feed_line(line)
    else:
        with open(path, "r", encoding="utf-8", errors="ignore") as f:
            for line in f:
                parser.feed_line(line)


def read_paste(parser):
    print("请粘贴板子日志（整段多行一起贴），粘贴完成后按 Ctrl+Z 再回车（Linux/macOS 为 Ctrl+D）：",
          file=sys.stderr)
    for line in sys.stdin:
        parser.feed_line(line)


def main():
    ap = argparse.ArgumentParser(description="解析板子检测日志并把框画到测试图上显示")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="串口，如 COM9")
    src.add_argument("--log", help="日志文件路径，- 表示从标准输入读")
    src.add_argument("--paste", action="store_true",
                     help="交互式粘贴板子日志（粘贴完按 Ctrl+Z 回车 / Ctrl+D 结束）")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--images-dir", default=str(Path(__file__).resolve().parent / "main"),
                    help="测试图片所在目录（默认脚本同级的 main/）")
    ap.add_argument("--out", default=str(Path(__file__).resolve().parent / "board_output.png"),
                    help="输出图片路径")
    ap.add_argument("--idle-timeout", type=float, default=0.0,
                    help="串口模式下多少秒无新数据后结束读取（默认 0=一直等）")
    ap.add_argument("--no-show", action="store_true", help="只保存图片，不弹窗")
    args = ap.parse_args()

    parser = BoardParser()
    if args.port:
        read_serial(args.port, args.baud, parser, args.idle_timeout)
    elif args.paste:
        read_paste(parser)
    else:
        read_log(args.log, parser)

    runs = parser.finish()
    if not runs:
        sys.exit("没有解析到任何检测结果。板子日志应包含 't1.jpg => N detections' 和 "
                 "'[0] category=0 score=... box=(x1,y1,x2,y2)'")

    for name, dets in runs.items():
        print(f"{name}: {len(dets)} detections")
        for i, (_cat, score, box) in enumerate(dets):
            print(f"  [{i}] score={score:.4f} box={box}")

    canvas = make_grid(runs, Path(args.images_dir))
    if canvas is None:
        sys.exit("没有可绘制的图片（--images-dir 中找不到日志里的 jpg）")
    canvas.save(args.out)
    print(f"已保存: {args.out}")
    if not args.no_show:
        canvas.show()


if __name__ == "__main__":
    main()
