"""Timer驱动检测节点：缓存最新图像/深度帧，定时执行YOLO推理+3D坐标反投影。"""
import cv2
import numpy as np
from sensor_msgs.msg import Image, CameraInfo

from yolo_ros_interfaces.msg import Detection
from yolo_ros2.node_core import BaseYOLONode, run_node


class TimerYOLODetector(BaseYOLONode):
    """Timer 驱动的 YOLO 检测节点 — 解耦图像接收和推理频率。"""

    def __init__(self):
        super().__init__('timer_yolo_detector')

        # 话题参数
        for name, default in [
            ('depth_topic', '/camera/depth/image_raw'),
            ('image_topic', '/camera/color/image_raw'),
            ('cam_info_topic', '/camera/depth/camera_info'),
            ('view_image', True),
        ]:
            self._ensure_param(name, default)

        self._view_img = self.get_parameter('view_image').value
        self._depth_msg = None
        self._image_msg = None
        self._K_inv = np.eye(3)

        self.image_sub = self.create_subscription(
            Image, self.get_parameter('image_topic').value, self._image_cb, 10)
        self.depth_sub = self.create_subscription(
            Image, self.get_parameter('depth_topic').value, self._depth_cb, 10)
        self.caminfo_sub = self.create_subscription(
            CameraInfo, self.get_parameter('cam_info_topic').value, self._caminfo_cb, 10)

        self.image_pub = self.create_publisher(Image, '/detect_track', 10)
        self.detection_pub_single = self.create_publisher(Detection, '/detection', 10)

        # 1Hz 定时推理
        self._timer = self.create_timer(1.0, self.timer_callback)

        self.get_logger().info('Timer驱动检测节点已启动')

    def _caminfo_cb(self, msg):
        self._K_inv = np.linalg.inv(np.array(msg.k).reshape(3, 3))

    def _depth_cb(self, msg):
        self._depth_msg = msg

    def _image_cb(self, msg):
        self._image_msg = msg

    def timer_callback(self):
        if self._depth_msg is None or self._image_msg is None:
            return

        dep = self.bridge.imgmsg_to_cv2(self._depth_msg, desired_encoding='passthrough')
        img0 = self.bridge.imgmsg_to_cv2(self._image_msg, desired_encoding='bgr8')

        results = self.model.predict(img0, verbose=False)
        annotated = results[0].plot()

        res = results[0]
        boxes = res.boxes.xyxy.cpu().numpy() if res.boxes is not None else np.empty((0, 4))
        confs = res.boxes.conf.cpu().numpy() if res.boxes is not None else np.empty(0)
        clses = res.boxes.cls.cpu().numpy() if res.boxes is not None else np.empty(0)

        for (x1, y1, x2, y2), conf, cls_id in zip(boxes, confs, clses):
            cx, cy = int((x1 + x2) / 2), int((y1 + y2) / 2)
            Z = float(dep[cy, cx]) * 1e-3

            detection = Detection()
            detection.label = self.model.names[int(cls_id)]
            detection.confidence = float(conf)
            detection.x = cx
            detection.y = cy
            detection.width = int(x2 - x1)
            detection.height = int(y2 - y1)
            detection.depth = Z

            if Z > 0 and not np.isnan(Z):
                self.get_logger().info(f'检测到 {detection.label} | 深度: {Z:.3f}m')
                # 3D 反投影
                uv1 = np.array([cx, cy, 1.0])
                xyz = self._K_inv @ uv1 * Z
                self.get_logger().info(f'  3D坐标: ({xyz[0]:.3f}, {xyz[1]:.3f}, {xyz[2]:.3f})')

            self.detection_pub_single.publish(detection)

        if self._view_img:
            cv2.circle(annotated, (img0.shape[1] // 2, img0.shape[0] // 2),
                       3, (0, 0, 255), -1)
            self.show_frame(annotated)
            img_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
            img_msg.header.stamp = self.get_clock().now().to_msg()
            self.image_pub.publish(img_msg)


def main():
    run_node(TimerYOLODetector)

if __name__ == '__main__':
    main()
