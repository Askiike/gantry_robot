#!/usr/bin/env python3
"""
深度图单帧快照 - 只取一帧，保存诊断信息和掩码图像
用法: python3 snapshot_depth.py
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import numpy as np
import cv2
import os
import sys


OUT_DIR = os.path.dirname(os.path.abspath(__file__))


class DepthSnapshot(Node):
    def __init__(self):
        super().__init__('depth_snapshot')
        self.bridge = CvBridge()
        self.depth_msg = None
        self.rgb_msg = None

        self.depth_sub = self.create_subscription(
            Image, '/mycar/mycar_depth_camera/depth/image_raw',
            self.depth_callback, 1
        )
        self.rgb_sub = self.create_subscription(
            Image, '/mycar/mycar_depth_camera/image_raw',
            self.rgb_callback, 1
        )

        print("\n⏳ 等待一帧深度图 + RGB图...\n")

        # 每 0.5 秒检查是否已收到数据
        self.timer = self.create_timer(0.5, self.check_and_process)

    def rgb_callback(self, msg):
        if self.rgb_msg is None:
            self.rgb_msg = msg

    def depth_callback(self, msg):
        if self.depth_msg is None:
            self.depth_msg = msg

    def check_and_process(self):
        if self.depth_msg is not None and self.rgb_msg is not None:
            self.process(self.depth_msg, self.rgb_msg)
            rclpy.shutdown()

    def process(self, depth_msg, rgb_msg):
        # 解码图像
        depth_img = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
        rgb_img = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding="bgr8")

        h, w = depth_img.shape
        inf_mask = np.isinf(depth_img)
        nan_mask = np.isnan(depth_img)
        zero_mask = (depth_img == 0)
        invalid_mask = inf_mask | nan_mask | zero_mask
        valid_mask = ~invalid_mask

        inf_count = int(inf_mask.sum())
        total = depth_img.size
        invalid_ratio = inf_count / total * 100

        # ====== 终端诊断 ======
        report_lines = []
        report_lines.append("=" * 60)
        report_lines.append("  深度图单帧诊断")
        report_lines.append("=" * 60)
        report_lines.append(f"  分辨率:      {w} x {h}  ({total} 像素)")
        report_lines.append(f"  数据类型:    {depth_img.dtype}")
        report_lines.append(f"  -inf 像素:   {inf_count}  ({invalid_ratio:.1f}%)")
        report_lines.append(f"  NaN  像素:   {int(nan_mask.sum())}")
        report_lines.append(f"  零值 像素:   {int(zero_mask.sum())}")

        if valid_mask.any():
            vals = depth_img[valid_mask]
            report_lines.append(f"  有效值范围:  [{float(vals.min()):.3f}, {float(vals.max()):.3f}]")
            report_lines.append(f"  平均值:      {float(vals.mean()):.3f}")
            report_lines.append(f"  中值:        {float(np.median(vals)):.3f}")

        # 行/列分布
        row_ratio = inf_mask.mean(axis=1)
        col_ratio = inf_mask.mean(axis=0)
        report_lines.append("")
        report_lines.append("  -inf 行分布:")
        report_lines.append(f"    顶行(row 0):     {row_ratio[0]:.1%}")
        report_lines.append(f"    1/4处(row {h//4}):   {row_ratio[h//4]:.1%}")
        report_lines.append(f"    中间(row {h//2}):   {row_ratio[h//2]:.1%}")
        report_lines.append(f"    3/4处(row {3*h//4}): {row_ratio[3*h//4]:.1%}")
        report_lines.append(f"    底行(row {h-1}):   {row_ratio[-1]:.1%}")
        report_lines.append("  -inf 列分布:")
        report_lines.append(f"    左列(col 0):     {col_ratio[0]:.1%}")
        report_lines.append(f"    1/4处(col {w//4}):   {col_ratio[w//4]:.1%}")
        report_lines.append(f"    中间(col {w//2}):   {col_ratio[w//2]:.1%}")
        report_lines.append(f"    3/4处(col {3*w//4}): {col_ratio[3*w//4]:.1%}")
        report_lines.append(f"    右列(col {w-1}):   {col_ratio[-1]:.1%}")
        report_lines.append("=" * 60)

        report = "\n".join(report_lines)
        print(report)

        # 保存报告
        report_path = os.path.join(OUT_DIR, "depth_report.txt")
        with open(report_path, "w") as f:
            f.write(report + "\n")

        # ====== 保存图像 ======
        # 1. 二值掩码: 黑色=-inf, 白色=有效
        binary = (~inf_mask * 255).astype(np.uint8)
        cv2.imwrite(os.path.join(OUT_DIR, "mask_binary.png"), binary)

        # 2. 深度伪彩色: -inf=红色
        depth_vis = np.where(inf_mask, 0.0, np.clip(depth_img, 0, 20))
        vmax = float(depth_vis.max())
        depth_u8 = (depth_vis / vmax * 255).astype(np.uint8) if vmax > 0 else np.zeros_like(depth_vis, dtype=np.uint8)
        depth_color = cv2.applyColorMap(depth_u8, cv2.COLORMAP_JET)
        depth_color[inf_mask] = (0, 0, 255)
        cv2.imwrite(os.path.join(OUT_DIR, "mask_color.png"), depth_color)

        # 3. RGB + -inf 红色叠加
        rgb = cv2.resize(rgb_img, (w, h))
        if len(rgb.shape) == 2:
            rgb = cv2.cvtColor(rgb, cv2.COLOR_GRAY2BGR)
        overlay = rgb.copy()
        overlay[inf_mask] = (0, 0, 255)
        blended = cv2.addWeighted(rgb, 0.6, overlay, 0.4, 0)
        cv2.imwrite(os.path.join(OUT_DIR, "mask_overlay.png"), blended)

        print(f"\n✓ 诊断结果已保存到 {OUT_DIR}/:")
        print(f"  depth_report.txt  — 文本报告")
        print(f"  mask_binary.png   — 二值掩码 (黑色=-inf)")
        print(f"  mask_color.png    — 深度伪彩色 (红色=-inf)")
        print(f"  mask_overlay.png  — RGB叠加掩码 (红色=-inf)")
        print()


def main():
    rclpy.init()
    node = DepthSnapshot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
