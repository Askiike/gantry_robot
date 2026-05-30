#!/usr/bin/env python3
"""
YOLO 检测 + 深度 + TF 变换 → 发布 odom 世界坐标系下的 3D 道钉坐标。
基于 yolo_detector_depth_claude.py，修复 frame_id → camera_link，
增加 TF2 变换，同时发布 camera 和 odom 两个坐标系的结果。
"""
import json
from datetime import datetime

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridgeError
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped
import message_filters

# TF2
import tf2_ros
import tf2_geometry_msgs

from yolo_ros_interfaces.msg import Detection, DetectionArray
from yolo_ros2.node_core import BaseYOLONode, ControlMixin, run_node


class YOLODetectorWorld(BaseYOLONode, ControlMixin):
    def __init__(self):
        BaseYOLONode.__init__(self, 'yolo_detector_world')
        ControlMixin._init_control(self)

        # TF2
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # 相机内参
        self._ensure_param('camera_info_topic', '/rail_cart/depth_camera/camera_info')
        self.setup_camera_info(self.get_parameter('camera_info_topic').value)

        self._json_file = None
        self._depth_shape = None
        self._kp = 1.0

        for name, default in [
            ('large_deviation', 50.0),
            ('small_deviation', 10.0),
            ('color_image_topic', '/rail_cart/depth_camera/image_raw'),
            ('depth_image_topic', '/rail_cart/depth_camera/depth/image_raw'),
        ]:
            self._ensure_param(name, default)

        color_topic = self.get_parameter('color_image_topic').value
        depth_topic = self.get_parameter('depth_image_topic').value

        self.color_sub = message_filters.Subscriber(self, Image, color_topic)
        self.depth_sub = message_filters.Subscriber(self, Image, depth_topic)
        self._sync = message_filters.ApproximateTimeSynchronizer(
            [self.color_sub, self.depth_sub], queue_size=10, slop=0.1)
        self._sync.registerCallback(self.synchronized_callback)

        # 相机坐标系 3D → 世界坐标系 3D
        self.target_3d_cam_pub = self.create_publisher(
            PointStamped, 'target_position_3d_camera', 10)
        self.target_3d_odom_pub = self.create_publisher(
            PointStamped, 'target_position_3d_odom', 10)

        self.get_logger().info(
            f'YOLO+TF 世界坐标节点已启动 | 目标: {self.target_label}'
        )

    # ── 深度提取（同原版）────────────────────────────
    def _depth_from_msg(self, msg):
        if msg.encoding in ('16UC1', 'mono16'):
            img = self.bridge.imgmsg_to_cv2(msg, '16UC1')
            return img.astype(np.float32) / 1000.0
        elif msg.encoding == '32FC1':
            return self.bridge.imgmsg_to_cv2(msg, '32FC1')
        return self.bridge.imgmsg_to_cv2(msg, 'passthrough')

    def _extract_depth_3layer(self, depth_image, valid_mask, x, y, w, h):
        H, W = depth_image.shape[:2]
        if not (0 <= x < W and 0 <= y < H):
            return None
        if valid_mask[y, x]:
            return float(depth_image[y, x])
        y1, y2 = max(0, y - 2), min(H, y + 3)
        x1, x2 = max(0, x - 2), min(W, x + 3)
        region = valid_mask[y1:y2, x1:x2]
        if np.any(region):
            return float(np.median(depth_image[y1:y2, x1:x2][region]))
        by1, by2 = max(0, y - h // 2), min(H, y + h // 2)
        bx1, bx2 = max(0, x - w // 2), min(W, x + w // 2)
        box = depth_image[by1:by2, bx1:bx2]
        box_v = valid_mask[by1:by2, bx1:bx2]
        if np.any(box_v):
            return float(np.median(box[box_v]))
        return None

    # ── TF 变换 core ──────────────────────────────────
    def _transform_to_odom(self, cam_xyz, stamp):
        """camera_link → odom 坐标变换。使用最新 TF 时间（避免时间戳对齐失败）。"""
        try:
            p_cam = PointStamped()
            p_cam.header.frame_id = 'camera_link'
            p_cam.header.stamp = stamp
            p_cam.point.x, p_cam.point.y, p_cam.point.z = cam_xyz

            # 查最新的 odom→camera_link 变换（不要求精确时间戳对齐）
            transform = self.tf_buffer.lookup_transform(
                'odom', 'camera_link', rclpy.time.Time())
            p_odom = tf2_geometry_msgs.do_transform_point(p_cam, transform)
            return (p_odom.point.x, p_odom.point.y, p_odom.point.z)
        except Exception as e:
            self.get_logger().warn(
                f'TF 变换失败: {e}', throttle_duration_sec=5.0)
            return None

    # ── 同步回调 ──────────────────────────────────────
    def synchronized_callback(self, color_msg, depth_msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(color_msg, 'bgr8')
            depth_image = self._depth_from_msg(depth_msg)
            self._init_video_writer(cv_image)

            if self._depth_shape is None:
                self._depth_shape = (depth_image.shape[1], depth_image.shape[0])

            valid_mask = (np.isfinite(depth_image) & (depth_image > 0.05) & (depth_image < 50.0))
            valid_pct = np.count_nonzero(valid_mask) / depth_image.size * 100

            results = self.model(cv_image)
            annotated = results[0].plot()
            detection_array = DetectionArray()

            # 存储所有检测到的道钉（用于去重）
            spikes_this_frame = []
            if not hasattr(self, '_last_spikes'):
                self._last_spikes = []  # 上一帧的道钉（深度失效时回退）

            for result in results:
                boxes = result.boxes
                if boxes is None:
                    continue
                for box in boxes:
                    cls_id = int(box.cls[0])
                    label = self.model.names[cls_id]
                    if label != self.target_label:
                        continue
                    x, y, w_box, h_box = map(int, box.xywh[0])
                    conf = float(box.conf[0])

                    depth = self._extract_depth_3layer(
                        depth_image, valid_mask, x, y, w_box, h_box)
                    if depth is not None and not (0.05 < depth < 50.0):
                        depth = None

                    det = Detection()
                    det.label = label
                    det.confidence = conf
                    det.x = x
                    det.y = y
                    det.width = w_box
                    det.height = h_box
                    det.depth = depth if depth is not None else -1.0
                    detection_array.detections.append(det)

                    # 3D 投影
                    if depth is not None:
                        cam_xyz = self.pixel_to_3d(x, y, depth)
                        if cam_xyz is not None:
                            spikes_this_frame.append({
                                'cam_xyz': cam_xyz,
                                'conf': conf,
                                'pixel': (x, y),
                                'depth': depth,
                            })

            self.detection_pub.publish(detection_array)

            # 当前帧深度全部失效 → 回退到上一帧的道钉坐标
            if not spikes_this_frame and self._last_spikes:
                spikes_this_frame = [
                    {**s, 'conf': s['conf'] * 0.8}  # 降低置信度标记为陈旧
                    for s in self._last_spikes
                ]

            if spikes_this_frame:
                self._last_spikes = spikes_this_frame

            # ── 发布 3D 坐标（每个道钉一条消息）─────
            for spike in spikes_this_frame:
                cam_xyz = spike['cam_xyz']

                # 1. 相机坐标系
                p_cam = PointStamped()
                p_cam.header.stamp = color_msg.header.stamp
                p_cam.header.frame_id = 'camera_link'   # ← 修复: 匹配 TF 树
                p_cam.point.x, p_cam.point.y, p_cam.point.z = cam_xyz
                self.target_3d_cam_pub.publish(p_cam)

                # 2. 世界/odom 坐标系
                odom_xyz = self._transform_to_odom(cam_xyz, color_msg.header.stamp)
                if odom_xyz is not None:
                    p_odom = PointStamped()
                    p_odom.header.stamp = color_msg.header.stamp
                    p_odom.header.frame_id = 'odom'
                    p_odom.point.x, p_odom.point.y, p_odom.point.z = odom_xyz
                    self.target_3d_odom_pub.publish(p_odom)

                    self.get_logger().info(
                        f'📐 cam=({cam_xyz[0]:.3f},{cam_xyz[1]:.3f},{cam_xyz[2]:.3f}) → '
                        f'odom=({odom_xyz[0]:.3f},{odom_xyz[1]:.3f},{odom_xyz[2]:.3f}) '
                        f'| conf={spike["conf"]:.2f}')

            # ── 标注 ──────────────────────
            color = (0, 255, 0) if valid_pct > 50 else (0, 165, 255) if valid_pct > 20 else (0, 0, 255)
            cv2.putText(annotated, f'Valid Depth: {valid_pct:.1f}%',
                        (10, annotated.shape[0] - 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

            if spikes_this_frame:
                cv2.putText(annotated, f'Targets: {len(spikes_this_frame)}',
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
                for i, sp in enumerate(spikes_this_frame):
                    cv2.putText(annotated,
                                f'  #{i}: d={sp["depth"]:.2f}m c={sp["conf"]:.2f}',
                                (10, 60 + i * 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                                (0, 255, 0), 2)

            # ── 速度控制 ──────────────────
            if spikes_this_frame:
                best = max(spikes_this_frame, key=lambda s: s['conf'])
                tx = best['pixel'][0]
                center_x = self._image_shape[0] / 2 if self._image_shape else 320
                angular = -self._kp * (tx - center_x) / center_x
                angular = max(-1.0, min(1.0, angular))
                d = best['depth']
                if d is not None:
                    linear = self.align_speed * (0.3 if d < 0.5 else 1.5 if d > 2.0 else 1.0)
                else:
                    linear = self.align_speed * 0.5
                self.set_velocity(linear, angular)
            else:
                self.set_velocity(0.0, 0.0)

            # ── JSON 日志 ─────────────────
            if spikes_this_frame:
                json_data = {
                    'timestamp': self.get_clock().now().nanoseconds / 1e9,
                    'spikes': [
                        {
                            'conf': s['conf'],
                            'depth_m': round(s['depth'], 4),
                            'cam_xyz': [round(v, 4) for v in s['cam_xyz']],
                        }
                        for s in spikes_this_frame
                    ],
                    'depth_quality_pct': round(valid_pct, 1),
                }
                if self._json_file is None:
                    ts = datetime.now().strftime('%Y%m%d_%H%M%S')
                    self._json_file = open(
                        f'{self._subdirs["json"]}/{ts}_detections.jsonl', 'w')
                self._json_file.write(json.dumps(json_data) + '\n')
                self._json_file.flush()

            self.write_video_frame(annotated, bool(spikes_this_frame))
            self.show_frame(annotated)

        except CvBridgeError as e:
            self.get_logger().error(f'图像转换失败: {e}')
        except Exception as e:
            self.get_logger().error(f'回调错误: {e}')

    def destroy_node(self):
        if self._json_file:
            self._json_file.close()
        self._control_destroy()
        super().destroy_node()


def main():
    run_node(YOLODetectorWorld)


if __name__ == '__main__':
    main()
