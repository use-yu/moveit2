#!/usr/bin/env python3
"""
生成 AprilTag tag36h11 或 ArUco 4x4_50 标签，保存为带打印尺寸的 PNG。
修改下方配置后运行 python3 camera/generate_marker.py，图片保存在脚本同目录。
打印时选择实际大小（100%），关闭适应纸张，量取黑框外边长核对尺寸。
依赖：opencv-contrib-python、Pillow。
"""
from pathlib import Path

import cv2
from PIL import Image, ImageOps

# ===== 用户配置 =====
MARKER_TYPE = "tag36h11"  # "aruco" 或 "tag36h11"
MARKER_ID = 0         # ArUco 为 0~49，tag36h11 为 0~586
SIZE_MM = 50.0         # 黑框外边长（毫米），不含四周白边
# ====================


def main():
    families = {
        "aruco": cv2.aruco.DICT_4X4_50,
        "tag36h11": cv2.aruco.DICT_APRILTAG_36h11,
    }
    if MARKER_TYPE not in families:
        raise ValueError("MARKER_TYPE 请填写 aruco 或 tag36h11")
    dictionary = cv2.aruco.getPredefinedDictionary(families[MARKER_TYPE])
    count = len(dictionary.bytesList)
    if not isinstance(MARKER_ID, int) or not 0 <= MARKER_ID < count:
        raise ValueError(f"{MARKER_TYPE} 编号须为 0~{count - 1} 的整数")
    if SIZE_MM <= 0:
        raise ValueError("标签边长必须大于 0 毫米")

    # 每格使用整数个像素，按实际像素数写入接近 600 DPI 的打印分辨率。
    cells = dictionary.markerSize + 2  # 两侧各一格黑框
    cell_px = max(1, round(SIZE_MM / 25.4 * 600 / cells))
    side_px = cells * cell_px
    dpi = side_px * 25.4 / SIZE_MM
    marker = cv2.aruco.generateImageMarker(dictionary, MARKER_ID, side_px)
    image = ImageOps.expand(Image.fromarray(marker), border=cell_px, fill=255)

    path = Path(__file__).resolve().with_name(f"{MARKER_TYPE}_{MARKER_ID}_{SIZE_MM:g}mm.png")
    image.save(path, dpi=(dpi, dpi))
    print(f"已生成 {path}，黑框外边长 {SIZE_MM:g} mm")


if __name__ == "__main__":
    main()
