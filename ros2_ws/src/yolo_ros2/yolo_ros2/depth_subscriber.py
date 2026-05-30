#!/usr/bin/env python3
"""
订阅深度图像话题并输出中心点的坐标和深度值
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import numpy as np
import cv2


class DepthSubscriber(Node):
    def __init__(self):
        super().__init__('depth_subscriber')
        
        # 创建订阅
        self.depth_sub = self.create_subscription(
            Image,
            '/camera_sensor/depth/image_raw',
            self.depth_callback,
            10
        )
        
        self.bridge = CvBridge()
        self.frame_count = 0
        
        self.get_logger().info("深度图像订阅器已启动，监听 /camera_sensor/depth/image_raw")
    
    def depth_callback(self, msg):
        """处理深度图像"""
        try:
            # 将ROS消息转换为OpenCV图像
            depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
            
            # 获取图像尺寸
            height, width = depth_image.shape[:2]
            center_x = width // 2
            center_y = height // 2
            
            # 获取中心点的深度值
            center_depth = depth_image[center_y, center_x]
            
            self.frame_count += 1
            
            # 输出统计信息（每10帧输出一次）
            if self.frame_count % 10 == 0:
                # 获取有效深度值的统计信息
                valid_mask = ~(np.isinf(depth_image) | np.isnan(depth_image))
                
                self.get_logger().info(
                    f"\n" +
                    f"{'='*60}\n" +
                    f"📷 深度图像信息:\n" +
                    f"   编码格式: {msg.encoding}\n" +
                    f"   数据类型: {depth_image.dtype}\n" +
                    f"   分辨率: {width}x{height}\n" +
                    f"   图像中心坐标: ({center_x}, {center_y})\n" +
                    f"   中心点深度值: {center_depth}\n"
                )
                
                if valid_mask.any():
                    valid_values = depth_image[valid_mask]
                    min_val = np.min(valid_values)
                    max_val = np.max(valid_values)
                    mean_val = np.mean(valid_values)
                    invalid_ratio = (~valid_mask).sum() / depth_image.size * 100
                    
                    self.get_logger().info(
                        f"   有效值范围: [{min_val:.1f}, {max_val:.1f}]\n" +
                        f"   平均深度: {mean_val:.1f}\n" +
                        f"   无效像素比例: {invalid_ratio:.1f}%\n" +
                        f"{'='*60}\n"
                    )
                else:
                    self.get_logger().warn(
                        f"   ⚠️  深度图全为无效值！\n" +
                        f"{'='*60}\n"
                    )
            
            # 实时输出中心点深度值（每帧都输出）
            self.get_logger().debug(f"中心点({center_x}, {center_y})深度值: {center_depth}")
        
        except Exception as e:
            self.get_logger().error(f"处理深度图像失败: {str(e)}")


def main(args=None):
    rclpy.init(args=args)
    node = DepthSubscriber()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("用户中断程序")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
