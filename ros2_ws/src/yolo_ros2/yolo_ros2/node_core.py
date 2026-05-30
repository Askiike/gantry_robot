"""
Base classes for YOLO ROS2 detector nodes.
"""
import os
import sys
import json
import math
from datetime import datetime

import cv2
import numpy as np
from cv_bridge import CvBridge

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Twist, PointStamped
from nav_msgs.msg import Odometry
from yolo_ros_interfaces.msg import Detection, DetectionArray


# ──────────────────────────────────────────────
#  BaseYOLONode — 检测节点通用基类
# ──────────────────────────────────────────────

class BaseYOLONode(Node):
    """封装 YOLO 模型加载、视频/JOSN 保存、检测解析、图像显示的通用基类。"""

    def __init__(self, node_name, *, enable_video=True, enable_json=True,
                 result_root='~/yolo_detection_results'):
        super().__init__(node_name)

        # --- 参数声明（子类可在 super().__init__ 前自定义默认值）---
        self._ensure_param('model_path', '~/下载/best.pt')
        self._ensure_param('conf_threshold', 0.5)
        self._ensure_param('target_label', 'elastic_rod_type_fastening')
        self._ensure_param('save_video', True)
        self._ensure_param('video_save_all_frames', True)
        self._ensure_param('video_fps', 10.0)
        self._ensure_param('video_codec', 'mp4v')

        # 参数读取
        model_path = os.path.expanduser(self.get_parameter('model_path').value)
        self.conf_threshold = self.get_parameter('conf_threshold').value
        self.target_label = self.get_parameter('target_label').value
        self._save_video = enable_video and self.get_parameter('save_video').value
        self._video_all_frames = self.get_parameter('video_save_all_frames').value
        self._video_fps = self.get_parameter('video_fps').value
        self._video_codec = self.get_parameter('video_codec').value
        self._enable_json = enable_json

        # --- YOLO 模型 ---
        self._load_yolo_model(model_path)
        self.bridge = CvBridge()

        # --- 结果目录 ---
        self._result_root = os.path.abspath(os.path.expanduser(result_root))
        self._subdirs = {}
        for d in ['images', 'json', 'videos']:
            p = os.path.join(self._result_root, d)
            os.makedirs(p, exist_ok=True)
            self._subdirs[d] = p
        self.get_logger().info(f'结果根目录: {self._result_root}')

        # --- 视频（延迟初始化）---
        self._video_writer = None
        self._video_path = None
        self._image_shape = None  # (w, h)

        # --- 检测结果发布 ---
        self.detection_pub = self.create_publisher(DetectionArray, 'detections', 10)

    # ── 参数辅助 ──────────────────────────────────
    def _ensure_param(self, name, default):
        """如果参数尚未声明则声明，避免子类重复声明时报错。"""
        try:
            self.declare_parameter(name, default)
        except rclpy.exceptions.ParameterAlreadyDeclaredException:
            pass

    # ── YOLO 加载 ─────────────────────────────────
    def _load_yolo_model(self, path):
        if not os.path.exists(path):
            self.get_logger().error(f'模型文件不存在: {path}')
            raise FileNotFoundError(f'模型文件不存在: {path}')
        from ultralytics import YOLO
        try:
            self.model = YOLO(path)
            self.get_logger().info(f'成功加载YOLO模型: {path}')
        except Exception as e:
            self.get_logger().error(f'加载YOLO模型失败: {e}')
            raise

    # ── 检测解析 ──────────────────────────────────
    def parse_detections(self, results, filter_label=None):
        """解析 YOLO results → DetectionArray。

        Args:
            results: ultralytics YOLO results 对象
            filter_label: 如果给定，只返回匹配此标签的最高置信度目标信息

        Returns:
            (detection_array, target_info_or_None)
        """
        detection_array = DetectionArray()
        target = None
        max_conf = 0.0

        for result in results:
            boxes = result.boxes
            if boxes is None:
                continue
            for box in boxes:
                conf = float(box.conf[0])
                cls_id = int(box.cls[0])
                label = self.model.names[cls_id]
                x, y, w, h = map(int, box.xywh[0])

                det = Detection()
                det.label = label
                det.confidence = conf
                det.x = x
                det.y = y
                det.width = w
                det.height = h
                det.depth = -1.0
                detection_array.detections.append(det)

                if filter_label and label == filter_label and conf > max_conf:
                    max_conf = conf
                    target = {'x': x, 'y': y, 'width': w, 'height': h,
                              'conf': conf, 'label': label}

        return detection_array, target

    # ── 视频录制 ──────────────────────────────────
    def _init_video_writer(self, frame):
        if not self._save_video or self._video_writer is not None:
            return
        h, w = frame.shape[:2]
        self._image_shape = (w, h)
        ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        ext = '.mp4' if self._video_codec.lower() == 'mp4v' else '.avi'
        self._video_path = os.path.join(self._subdirs['videos'], f'{ts}_video{ext}')
        fourcc = cv2.VideoWriter_fourcc(*self._video_codec)
        self._video_writer = cv2.VideoWriter(
            self._video_path, fourcc, self._video_fps, (w, h))
        if self._video_writer.isOpened():
            self.get_logger().info(f'视频编码器初始化完成: {self._video_path}')
        else:
            self.get_logger().error('视频编码器创建失败，停止保存视频')
            self._save_video = False

    def write_video_frame(self, frame, has_detections=False):
        if not self._save_video or self._video_writer is None:
            return
        if self._video_all_frames or has_detections:
            self._video_writer.write(frame)

    def _release_video(self):
        if self._video_writer is not None:
            self._video_writer.release()
            self._video_writer = None
            if self._video_path:
                self.get_logger().info(f'视频保存完成: {self._video_path}')

    # ── JSON 保存 ──────────────────────────────────
    def save_detection_json(self, detections, stamp, image_path, extra=None):
        if not self._enable_json:
            return
        ts = datetime.now().strftime('%Y%m%d_%H%M%S_%f')[:-3]
        for idx, det in enumerate(detections.detections, 1):
            data = {
                'ros_header_time': {'sec': stamp.sec, 'nanosec': stamp.nanosec},
                'image_path': image_path,
                'detection': {
                    'label': det.label, 'confidence': round(det.confidence, 4),
                    'x': det.x, 'y': det.y, 'width': det.width, 'height': det.height,
                },
                'save_time': datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
            }
            if extra:
                data.update(extra)
            path = os.path.join(
                self._subdirs['json'], f'{ts}_{det.label}_{idx}.json')
            with open(path, 'w', encoding='utf-8') as f:
                json.dump(data, f, ensure_ascii=False, indent=4)

    # ── 图像显示 ──────────────────────────────────
    def show_frame(self, frame, texts=None):
        """显示图像，可叠加多行文字。texts: [(text, y_offset, color), ...]"""
        if texts:
            for text, y, color in texts:
                cv2.putText(frame, text, (10, y),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
        cv2.imshow(self.get_name(), frame)
        key = cv2.waitKey(1)
        if key == 27:  # ESC
            self.destroy_node()
            rclpy.shutdown()

    # ── 生命周期 ──────────────────────────────────
    def destroy_node(self):
        self._release_video()
        cv2.destroyAllWindows()
        super().destroy_node()


# ──────────────────────────────────────────────
#  ControlMixin — 速度控制、里程计、深度提取
# ──────────────────────────────────────────────

class ControlMixin:
    """混入类：提供速度控制、里程计、深度提取、3D 投影能力。

    用法：
        class MyNode(BaseYOLONode, ControlMixin):
            def __init__(self):
                BaseYOLONode.__init__(self, 'my_node')
                ControlMixin.__init__(self)
    """

    def _init_control(self):
        """在 BaseYOLONode.__init__ 之后调用。"""
        self._ensure_control_params()

        # 控制状态
        self.current_vel = self.init_speed
        self.current_angular = 0.0

        # 里程计
        self.total_distance = 0.0
        self.last_position = None
        self.distance_log = []
        self._last_log_time = self.get_clock().now()

        # 深度
        self.depth_image = None
        self.camera_matrix = None
        self.camera_info_ok = False
        self.depth_scale = getattr(self, 'depth_scale', 1.0)

        # 速度发布
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._vel_timer = self.create_timer(0.1, self._publish_velocity)

    def _ensure_control_params(self):
        for name, default in [
            ('init_speed', 0.3),
            ('align_speed', 0.1),
            ('stop_speed', 0.0),
            ('stop_duration', 3.0),
            ('resume_move_duration', 2.0),
            ('max_angular_speed', 0.5),
            ('save_distance_log', True),
            ('distance_log_interval', 1.0),
            ('depth_scale', 1.0),
        ]:
            self._ensure_param(name, default)

        self.init_speed = self.get_parameter('init_speed').value
        self.align_speed = self.get_parameter('align_speed').value
        self.stop_speed = self.get_parameter('stop_speed').value
        self.stop_duration = self.get_parameter('stop_duration').value
        self.resume_move_duration = self.get_parameter('resume_move_duration').value
        self.max_angular_speed = self.get_parameter('max_angular_speed').value
        self._save_dist_log = self.get_parameter('save_distance_log').value
        self._dist_log_interval = self.get_parameter('distance_log_interval').value
        self.depth_scale = self.get_parameter('depth_scale').value

        if 'distance_logs' not in self._subdirs:
            p = os.path.join(self._result_root, 'distance_logs')
            os.makedirs(p, exist_ok=True)
            self._subdirs['distance_logs'] = p

    # ── 速度发布 ──────────────────────────────────
    def _publish_velocity(self):
        twist = Twist()
        twist.linear.x = self.current_vel
        twist.angular.z = self.current_angular
        self.cmd_vel_pub.publish(twist)

    def set_velocity(self, linear=None, angular=None):
        if linear is not None:
            self.current_vel = linear
        if angular is not None:
            self.current_angular = angular

    # ── 里程计 ─────────────────────────────────────
    def setup_odometry(self):
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)

    def odom_callback(self, msg):
        now = self.get_clock().now()
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y

        if self.last_position is None:
            self.last_position = (x, y)
            return

        dx = x - self.last_position[0]
        dy = y - self.last_position[1]
        dist = math.hypot(dx, dy)
        if dist > 1e-6:
            self.total_distance += dist

        if self._save_dist_log:
            elapsed = (now - self._last_log_time).nanoseconds / 1e9
            if elapsed >= self._dist_log_interval:
                entry = {
                    'timestamp': now.nanoseconds / 1e9,
                    'total_distance_m': round(self.total_distance, 3),
                    'x': round(x, 4), 'y': round(y, 4),
                    'delta_m': round(dist, 6),
                    'speed_mps': round(msg.twist.twist.linear.x, 3),
                }
                self.distance_log.append(entry)
                log_file = os.path.join(
                    self._subdirs['distance_logs'],
                    f'{datetime.now().strftime("%Y%m%d_%H%M%S")}_distance.json')
                with open(log_file, 'a') as f:
                    json.dump(entry, f, ensure_ascii=False)
                    f.write('\n')
                self._last_log_time = now

        self.last_position = (x, y)

    def _save_final_distance_log(self):
        if self._save_dist_log and self.distance_log:
            path = os.path.join(
                self._subdirs['distance_logs'],
                f'{datetime.now().strftime("%Y%m%d_%H%M%S")}_final.json')
            with open(path, 'w') as f:
                json.dump(self.distance_log, f, ensure_ascii=False, indent=4)
            self.get_logger().info(
                f'路程日志已保存: {path} | 总路程: {self.total_distance:.3f}m')

    # ── 深度提取 ──────────────────────────────────
    def setup_depth_subscriber(self, topic='/camera_sensor/depth/image_raw'):
        self.depth_sub = self.create_subscription(
            Image, topic, self._depth_callback, 10)

    def _depth_callback(self, msg):
        try:
            self.depth_image = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='passthrough')
        except Exception:
            pass

    # ── 相机内参 ──────────────────────────────────
    def setup_camera_info(self, topic='/camera_sensor/camera_info'):
        self.camera_info_sub = self.create_subscription(
            CameraInfo, topic, self._camera_info_callback, 10)

    def _camera_info_callback(self, msg):
        if not self.camera_info_ok:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.camera_info_ok = True
            self.get_logger().info(
                f'相机内参: fx={self.camera_matrix[0,0]:.1f}, '
                f'fy={self.camera_matrix[1,1]:.1f}, '
                f'cx={self.camera_matrix[0,2]:.1f}, '
                f'cy={self.camera_matrix[1,2]:.1f}')

    def get_depth_at(self, x, y, search_radius=5):
        """在深度图中提取 (x,y) 处的有效深度值。策略：中心→5x5中值→全图均值。"""
        if self.depth_image is None:
            return None
        h, w = self.depth_image.shape[:2]
        if not (0 <= x < w and 0 <= y < h):
            return None

        # 策略1：中心点
        val = self.depth_image[y, x]
        if self._valid_depth(val):
            return float(val) * self.depth_scale

        # 策略2：周围区域中值
        r = search_radius
        y1, y2 = max(0, y - r), min(h, y + r + 1)
        x1, x2 = max(0, x - r), min(w, x + r + 1)
        region = self.depth_image[y1:y2, x1:x2]
        valid = region[np.isfinite(region) & (region > 0)]
        if len(valid) > 0:
            return float(np.median(valid)) * self.depth_scale

        # 策略3：全图中值
        all_valid = self.depth_image[np.isfinite(self.depth_image) & (self.depth_image > 0)]
        if len(all_valid) > 0:
            return float(np.median(all_valid)) * self.depth_scale
        return None

    @staticmethod
    def _valid_depth(v):
        if v is None:
            return False
        if isinstance(v, (float, np.floating)):
            return bool(np.isfinite(v) and v > 0)
        if isinstance(v, (int, np.integer)):
            return v > 0
        return False

    # ── 3D 投影 ───────────────────────────────────
    def pixel_to_3d(self, px, py, depth):
        """像素坐标 + 深度 → 相机坐标系下的 3D 坐标 (x, y, z)，单位米。"""
        if self.camera_matrix is None or depth is None or depth <= 0:
            return None
        fx = self.camera_matrix[0, 0]
        fy = self.camera_matrix[1, 1]
        cx = self.camera_matrix[0, 2]
        cy = self.camera_matrix[1, 2]
        if fx == 0 or fy == 0:
            return None
        return ((px - cx) * depth / fx,
                (py - cy) * depth / fy,
                depth)

    # ── 扩展 destroy ──────────────────────────────
    def _control_destroy(self):
        """子类 destroy_node 中调用。"""
        self._save_final_distance_log()
        self._release_video()
        self.set_velocity(self.stop_speed, 0.0)
        self._publish_velocity()
        cv2.destroyAllWindows()


# ──────────────────────────────────────────────
#  通用 main 入口
# ──────────────────────────────────────────────

def run_node(node_class, args=None):
    rclpy.init(args=args)
    node = node_class()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('用户按下Ctrl+C，关闭节点...')
    finally:
        node.destroy_node()
        rclpy.shutdown()
