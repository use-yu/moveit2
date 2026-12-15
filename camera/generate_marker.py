#!/usr/bin/env python3
"""
生成 AprilTag tag36h11 或 ArUco 4x4_50 标签，保存为带打印尺寸的 PNG。
修改下方配置后运行 python3 camera/generate_marker.py，图片保存在脚本同目录。
打印时选择实际大小（100%），关闭适应纸张，量取黑框外边长核对尺寸。
AprilTag 使用 pupil-apriltags 自带的官方 tag36h11 码表，方向与 AprilRobotics 官方 PNG 一致。
两种标签均需 Pillow，ArUco 另需 opencv-contrib-python。
"""
from pathlib import Path

from PIL import Image, ImageOps

# ===== 用户配置 =====
MARKER_TYPE = "tag36h11"  # "aruco" 或 "tag36h11"
MARKER_ID = 0         # ArUco 为 0~49，tag36h11 为 0~586
SIZE_MM = 50.0         # 黑框外边长（毫米），不含四周白边
# ====================


def april_tag(marker_id):
    import ctypes
    import pupil_apriltags
    from pupil_apriltags.bindings import _ApriltagFamily

    # 使用与识别端相同的 AprilTag 3 库，直接按官方码字及位坐标绘制。
    root = Path(pupil_apriltags.__file__).parent
    library = next((path for folder in ("lib", "lib64")
                    for path in (root / folder).glob("libapriltag.so*")), None)
    if library is None:
        raise RuntimeError("未找到 pupil-apriltags 的 libapriltag.so")
    lib = ctypes.CDLL(str(library))
    lib.tag36h11_create.restype = ctypes.POINTER(_ApriltagFamily)
    lib.tag36h11_destroy.argtypes = [ctypes.POINTER(_ApriltagFamily)]
    lib.tag36h11_destroy.restype = None
    family = lib.tag36h11_create()
    if not family:
        raise RuntimeError("无法创建 tag36h11 标签族")
    try:
        tag = family.contents
        if not 0 <= marker_id < tag.ncodes:
            raise ValueError(f"tag36h11 编号须为 0~{tag.ncodes - 1}")
        code = tag.codes[marker_id]
        image = Image.new("L", (tag.width_at_border, tag.width_at_border), 0)
        for i in range(tag.nbits):
            if code & (1 << (tag.nbits - 1 - i)):
                image.putpixel((tag.bit_x[i], tag.bit_y[i]), 255)
        return image
    finally:
        lib.tag36h11_destroy(family)


def aruco_marker(marker_id):
    import cv2

    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if not 0 <= marker_id < len(dictionary.bytesList):
        raise ValueError("ArUco 编号须为 0~49")
    return Image.fromarray(cv2.aruco.generateImageMarker(dictionary, marker_id, dictionary.markerSize + 2))


def main():
    if not isinstance(MARKER_ID, int):
        raise ValueError("标签编号必须是整数")
    if SIZE_MM <= 0:
        raise ValueError("标签边长必须大于 0 毫米")
    if MARKER_TYPE == "tag36h11":
        marker = april_tag(MARKER_ID)
    elif MARKER_TYPE == "aruco":
        marker = aruco_marker(MARKER_ID)
    else:
        raise ValueError("MARKER_TYPE 请填写 aruco 或 tag36h11")

    # 黑框外边长决定打印尺寸，另加一格白边，最近邻放大保持边缘清晰。
    cells = marker.width
    cell_px = max(1, round(SIZE_MM / 25.4 * 600 / cells))
    dpi = cells * cell_px * 25.4 / SIZE_MM
    side = (cells + 2) * cell_px
    image = ImageOps.expand(marker, border=1, fill=255).resize((side, side), Image.NEAREST)

    path = Path(__file__).resolve().with_name(f"{MARKER_TYPE}_{MARKER_ID}_{SIZE_MM:g}mm.png")
    image.save(path, dpi=(dpi, dpi))
    print(f"已生成 {path}，黑框外边长 {SIZE_MM:g} mm")


if __name__ == "__main__":
    main()
