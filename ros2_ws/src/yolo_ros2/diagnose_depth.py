#!/usr/bin/env python3
"""
深度图诊断脚本 - 检查深度传感器是否正常工作
用法: python3 diagnose_depth.py
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import numpy as np
import cv2
import os
import sys


class DepthDiagnozer(Node):
    def __init__(self):
        super().__init__('depth_diagnozer')
        self.bridge = CvBridge()
        self.received_depth = False
        self.received_rgb = False
        self.latest_rgb = None
        self.saved = False  # 只保存一次
        
        # 订阅深度图和RGB图
        self.depth_sub = self.create_subscription(
            Image, '/mycar/mycar_depth_camera/depth/image_raw', self.depth_callback, 1
        )
        self.rgb_sub = self.create_subscription(
            Image, '/mycar/mycar_depth_camera/image_raw', self.rgb_callback, 1
        )
        
        # 5秒后自动诊断
        self.timer = self.create_timer(5.0, self.diagnose)
        self.timer_count = 0

    def rgb_callback(self, msg):
        self.received_rgb = True
        try:
            self.latest_rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception:
            pass
        self.get_logger().info(f"✓ RGB图像: {msg.encoding} {msg.width}x{msg.height}")

    def depth_callback(self, msg):
        self.received_depth = True
        try:
            depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
            
            print("\n" + "="*70)
            print("📊 深度图详细诊断")
            print("="*70)
            
            # 基本信息
            print(f"✓ 原始编码格式:     {msg.encoding}")
            print(f"✓ 转换后数据类型:   {depth_image.dtype}")
            print(f"✓ 分辨率:          {msg.width}x{msg.height}")
            print(f"✓ 总像素数:        {depth_image.size}")
            
            # 数据统计
            print("\n📈 数据统计:")
            
            # 检查特殊值
            inf_count = np.isinf(depth_image).sum()
            nan_count = np.isnan(depth_image).sum()
            zero_count = (depth_image == 0).sum()
            
            print(f"  • 无穷大(-inf)像素:  {inf_count}")
            print(f"  • NaN像素:          {nan_count}")
            print(f"  • 零值像素:         {zero_count}")
            
            # 有效值分析
            valid_mask = ~(np.isinf(depth_image) | np.isnan(depth_image) | (depth_image == 0))
            total_invalid = (~valid_mask).sum()
            invalid_ratio = total_invalid / depth_image.size * 100
            
            print(f"  • 无效像素总数:     {total_invalid} ({invalid_ratio:.1f}%)")
            
            if valid_mask.any():
                valid_values = depth_image[valid_mask]
                print(f"\n✓ 有效值范围: [{np.min(valid_values):.1f}, {np.max(valid_values):.1f}]")
                print(f"  • 平均值: {np.mean(valid_values):.1f}")
                print(f"  • 中值:   {np.median(valid_values):.1f}")
                print(f"  • 标准差: {np.std(valid_values):.1f}")
            else:
                print(f"\n❌ 无有效值！深度图完全无效")
            
            # 格式诊断
            print("\n🔍 格式诊断:")
            if msg.encoding == 'passthrough':
                print(f"  ⚠️  编码格式为 'passthrough'，自动检测数据类型")
            
            print(f"  数据类型 {depth_image.dtype} 说明:")
            if depth_image.dtype == np.uint16:
                print(f"    → 16位无符号整数 (0-65535)")
                print(f"    → 常见于RealSense (单位:毫米)")
            elif depth_image.dtype == np.float32:
                print(f"    → 32位浮点数")
                print(f"    → 常见于Kinect、模拟器")
            elif depth_image.dtype == np.uint8:
                print(f"    → 8位无符号整数 (0-255)")
                print(f"    → ⚠️  精度太低，可能有问题")
            else:
                print(f"    → 其他数据类型")

            # 保存 -inf 掩码图像（仅首次）
            if not self.saved:
                self._save_inf_mask(depth_image)
                self.saved = True

            print("\n" + "="*70)

        except Exception as e:
            print(f"❌ 深度图转换失败: {str(e)}")
            print(f"   原始编码格式: {msg.encoding}")

    def _save_inf_mask(self, depth_image):
        """保存 -inf 掩码图像，用于可视化无效像素分布"""
        out_dir = "/tmp"
        h, w = depth_image.shape
        inf_mask = np.isinf(depth_image)

        print("\n>>> [深度诊断] 开始保存 -inf 掩码图像到", out_dir)

        # 1. 二值掩码图：黑色=-inf, 白色=有效
        try:
            valid_binary = (~inf_mask * 255).astype(np.uint8)
            path1 = os.path.join(out_dir, "inf_mask_binary.png")
            ok = cv2.imwrite(path1, valid_binary)
            print(f">>> 二值掩码: {path1} {'✓ 保存成功' if ok else '✗ 保存失败'} (黑色=-inf)")
        except Exception as e:
            print(f">>> 二值掩码保存出错: {e}")

        # 2. 深度图伪彩色可视化：-inf区域标红
        try:
            depth_vis = np.where(inf_mask, 0.0, np.clip(depth_image, 0, 20))
            valid_max = float(np.max(depth_vis))
            if valid_max > 0:
                depth_uint8 = (depth_vis / valid_max * 255).astype(np.uint8)
            else:
                depth_uint8 = np.zeros_like(depth_vis, dtype=np.uint8)
            depth_color = cv2.applyColorMap(depth_uint8, cv2.COLORMAP_JET)
            depth_color[inf_mask] = (0, 0, 255)
            path2 = os.path.join(out_dir, "inf_mask_color.png")
            ok = cv2.imwrite(path2, depth_color)
            print(f">>> 伪彩色图: {path2} {'✓ 保存成功' if ok else '✗ 保存失败'} (红色=-inf)")
        except Exception as e:
            print(f">>> 伪彩色图保存出错: {e}")

        # 3. RGB+掩码叠加图
        if self.latest_rgb is not None:
            try:
                rgb = cv2.resize(self.latest_rgb, (w, h))
                if len(rgb.shape) == 2:
                    rgb = cv2.cvtColor(rgb, cv2.COLOR_GRAY2BGR)
                overlay = rgb.copy()
                overlay[inf_mask] = (0, 0, 255)
                blended = cv2.addWeighted(rgb, 0.6, overlay, 0.4, 0)
                path3 = os.path.join(out_dir, "inf_mask_overlay.png")
                ok = cv2.imwrite(path3, blended)
                print(f">>> RGB叠加图: {path3} {'✓ 保存成功' if ok else '✗ 保存失败'} (红色=-inf)")
            except Exception as e:
                print(f">>> RGB叠加图保存出错: {e}")
        else:
            print(">>> RGB叠加图: 跳过 (尚未收到RGB图像)")

        # 终端打印分布特征
        row_inf_ratio = inf_mask.mean(axis=1)
        col_inf_ratio = inf_mask.mean(axis=0)
        print(f">>> -inf 行分布: 顶行={row_inf_ratio[0]:.1%}, "
              f"中间={row_inf_ratio[h//2]:.1%}, 底行={row_inf_ratio[-1]:.1%}")
        print(f">>> -inf 列分布: 左列={col_inf_ratio[0]:.1%}, "
              f"中间={col_inf_ratio[w//2]:.1%}, 右列={col_inf_ratio[-1]:.1%}")
        print(">>> [深度诊断] 掩码保存完成\n")

    def diagnose(self):
        """定期诊断"""
        self.timer_count += 1
        
        if self.timer_count == 1:
            print("\n⏳ 等待接收数据...\n")
        elif self.timer_count == 2:
            # 2次定时器触发后诊断
            print("\n" + "="*70)
            print("📋 连接状态诊断")
            print("="*70)
            
            if self.received_rgb:
                print("✓ RGB话题接收正常")
            else:
                print("❌ RGB话题未接收 (检查话题名称是否正确)")
            
            if self.received_depth:
                print("✓ 深度话题接收正常")
            else:
                print("❌ 深度话题未接收 (检查话题名称是否正确)")
                print("\n建议检查以下内容:")
                print("  1. 深度话题是否在发布中: ros2 topic list")
                print("  2. 话题名称是否正确: /camera_sensor/depth")
                print("  3. 深度传感器是否启动")
            
            print("="*70 + "\n")
            rclpy.shutdown()


def main():
    rclpy.init()
    node = DepthDiagnozer()
    
    print("\n🔍 深度图诊断工具启动...")
    print("   等待接收深度图数据...\n")
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n诊断终止")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
