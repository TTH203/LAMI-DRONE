#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
tao_anh_thu.py - Tạo bộ ảnh thử cho stitching.py từ MỘT ảnh rộng hoặc MỘT video.

Cách dùng:
    1. Chạy file này (bấm nút Run trong VS Code, hoặc gõ: python tao_anh_thu.py)
    2. Dán đường dẫn của một ảnh rộng hoặc một video, rồi nhấn Enter
    3. Các ảnh được lưu trong thư mục data/<tên file>/ cạnh file code
    4. Chạy stitching.py và dán đường dẫn thư mục vừa được in ra

- Ảnh rộng: cắt thành N ảnh, hai ảnh liền nhau có phần chung theo ý bạn (mặc định 60%).
- Video: lấy N khung hình cách đều nhau. Phần chung giữa các khung phụ thuộc vào tốc độ
  di chuyển của camera, nên hãy chọn đoạn video quay chậm và đều.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2 as cv
import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
DATA_DIR = SCRIPT_DIR / "data"
VIDEO_EXT = {".mp4", ".mov", ".avi", ".mkv", ".m4v", ".wmv"}
IMAGE_EXT = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff"}
MIN_WIDTH = 200  # chiều rộng tối thiểu của mỗi ảnh cắt ra (pixel)


def read_image(path: Path):
    data = np.fromfile(str(path), dtype=np.uint8)
    return cv.imdecode(data, cv.IMREAD_COLOR) if data.size else None


def write_image(path: Path, image) -> None:
    ok, buf = cv.imencode(path.suffix or ".jpg", image, [cv.IMWRITE_JPEG_QUALITY, 95])
    if not ok:
        raise RuntimeError(f"Không lưu được ảnh {path.name}")
    buf.tofile(str(path))


def split_image(image, n: int, overlap: float) -> list:
    """Cắt ảnh rộng thành n ảnh, hai ảnh liền nhau có phần chung = overlap."""
    h, w = image.shape[:2]
    win = int(w / (1 + (n - 1) * (1 - overlap)))   # chiều rộng mỗi ảnh
    step = int(win * (1 - overlap))                # bước dịch giữa hai ảnh
    if win < MIN_WIDTH:
        raise ValueError("Ảnh chưa đủ rộng cho số ảnh và phần chung này. Hãy giảm số ảnh hoặc dùng ảnh rộng hơn.")
    return [image[:, i * step: i * step + win] for i in range(n)]


def sample_video(path: Path, n: int) -> list:
    """Lấy n khung hình cách đều nhau từ video."""
    cap = cv.VideoCapture(str(path))
    total = int(cap.get(cv.CAP_PROP_FRAME_COUNT))
    if not cap.isOpened() or total <= 0:
        cap.release()
        raise ValueError("Chưa mở được video này. Thử video định dạng .mp4, hoặc đặt file ở đường dẫn không có ký tự đặc biệt.")
    frames = []
    for idx in np.linspace(0, total - 1, n).astype(int):
        cap.set(cv.CAP_PROP_POS_FRAMES, int(idx))
        ok, frame = cap.read()
        if ok:
            frames.append(frame)
    cap.release()
    if len(frames) < 2:
        raise ValueError("Chưa lấy đủ khung hình từ video.")
    return frames


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="tao_anh_thu.py", description="Tạo bộ ảnh thử từ một ảnh rộng hoặc một video.")
    p.add_argument("source", type=Path, nargs="?", default=None,
                   help="đường dẫn ảnh rộng hoặc video (bỏ trống thì chương trình hỏi khi chạy)")
    p.add_argument("-n", "--num", type=int, default=5, help="số ảnh tạo ra (mặc định: %(default)s)")
    p.add_argument("--overlap", type=float, default=0.6,
                   help="phần chung giữa hai ảnh liền nhau, từ 0 đến 0.9 (mặc định: %(default)s). Chỉ dùng cho ảnh rộng")
    return p


def main(argv: list[str] | None = None) -> int:
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(encoding="utf-8")
        except (AttributeError, ValueError):
            pass
    args = build_parser().parse_args(argv)

    source = args.source
    asked = source is None
    if asked:
        try:
            typed = input("Dán đường dẫn của một ảnh rộng hoặc một video rồi nhấn Enter: ")
        except EOFError:
            typed = ""
        typed = typed.strip().strip('"').strip("'")
        source = Path(typed).expanduser() if typed else None

    code = _run(source, args.num, args.overlap)
    if asked and sys.stdin is not None and sys.stdin.isatty() and sys.platform == "win32":
        try:
            input("\nNhấn Enter để đóng...")
        except EOFError:
            pass
    return code


def _run(source: Path | None, n: int, overlap: float) -> int:
    if source is None or not source.is_file():
        print("Chưa tìm thấy file này. Kiểm tra lại đường dẫn.", file=sys.stderr)
        return 1
    if n < 2:
        print("Số ảnh cần từ 2 trở lên.", file=sys.stderr)
        return 1
    if not 0 <= overlap <= 0.9:
        print("Phần chung cần nằm trong khoảng từ 0 đến 0.9.", file=sys.stderr)
        return 1

    ext = source.suffix.lower()
    try:
        if ext in VIDEO_EXT:
            images = sample_video(source, n)
            kind = "video"
        elif ext in IMAGE_EXT:
            image = read_image(source)
            if image is None:
                print("Chưa đọc được ảnh này.", file=sys.stderr)
                return 1
            images = split_image(image, n, overlap)
            kind = "ảnh"
        else:
            print("Định dạng này chưa được hỗ trợ. Dùng ảnh (.jpg .png ...) hoặc video (.mp4 .mov ...).", file=sys.stderr)
            return 1
    except ValueError as exc:
        print(exc, file=sys.stderr)
        return 1

    out_dir = DATA_DIR / source.stem
    out_dir.mkdir(parents=True, exist_ok=True)
    for old in out_dir.glob("*.jpg"):   # làm mới thư mục: chỉ giữ bộ ảnh vừa tạo
        old.unlink()
    for i, img in enumerate(images, start=1):
        write_image(out_dir / f"{i}.jpg", img)

    print(f"Đã tạo {len(images)} ảnh từ {kind} '{source.name}'.")
    print(f"Thư mục: {out_dir}")
    print("\nBước tiếp theo: chạy stitching.py và dán đường dẫn bên dưới:")
    print(f"  {out_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
