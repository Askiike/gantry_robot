#!/usr/bin/env python3
"""
Depth Camera Adapter Layer
==========================

Provides abstraction layer between simulated and real depth cameras.
Implements sensor-agnostic interface enabling seamless transition from
Gazebo simulation (depth camera) to real hardware (RealSense D435).

Features:
- Unified API for simulation and real depth cameras
- Automatic noise filtering for simulation data
- Frame dropout simulation for testing robustness
- Camera intrinsics calibration management
- Temporal and spatial filtering
- Quality metrics monitoring

Usage:
    # Auto-detect camera source and create adapter
    adapter = DepthCameraFactory.create_auto()
    
    # Or explicitly specify source
    adapter = DepthCameraFactory.create_simulation()
    
    # Access depth frames
    depth_frame = adapter.get_depth_frame()
    confidence = adapter.get_quality_metrics()
"""

import numpy as np
import cv2
import threading
import time
from abc import ABC, abstractmethod
from collections import deque
from typing import Tuple, Optional, Dict, Any
from dataclasses import dataclass
from enum import Enum
import logging

# Configure logging
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


# ============================================================================
# Data Structures
# ============================================================================

@dataclass
class CameraIntrinsics:
    """Camera calibration intrinsic parameters."""
    fx: float      # Focal length X (pixels)
    fy: float      # Focal length Y (pixels)
    cx: float      # Principal point X (pixels)
    cy: float      # Principal point Y (pixels)
    width: int     # Image width
    height: int    # Image height
    d_coeffs: np.ndarray  # Distortion coefficients [k1, k2, p1, p2, k3]
    
    def to_matrix(self) -> np.ndarray:
        """Convert to 3x3 camera matrix."""
        return np.array([
            [self.fx, 0, self.cx],
            [0, self.fy, self.cy],
            [0, 0, 1]
        ])
    
    @staticmethod
    def realsense_d435() -> 'CameraIntrinsics':
        """RealSense D435 standard calibration."""
        return CameraIntrinsics(
            fx=612.0, fy=612.0, cx=320.0, cy=240.0,
            width=640, height=480,
            d_coeffs=np.array([0.0, 0.0, 0.0, 0.0, 0.0])
        )
    
    @staticmethod
    def simulated_camera() -> 'CameraIntrinsics':
        """Gazebo simulated camera parameters."""
        # Gazebo default: 60° horizontal FOV = 1.047 rad for 640px width
        fx = fy = 640 / (2 * np.tan(1.047198 / 2))  # ~611.66
        return CameraIntrinsics(
            fx=fx, fy=fx, cx=320.0, cy=240.0,
            width=640, height=480,
            d_coeffs=np.array([0.0, 0.0, 0.0, 0.0, 0.0])
        )


@dataclass
class FrameMetadata:
    """Metadata for depth frame."""
    timestamp: float
    frame_id: int
    source: str  # 'simulation' or 'realsense'
    quality_score: float  # 0.0-1.0
    noise_level: float    # 0.0-1.0
    missing_pixels: int   # Count of invalid depth pixels


class CameraSource(Enum):
    """Supported camera sources."""
    GAZEBO_SIMULATION = "gazebo_simulation"
    REALSENSE_HARDWARE = "realsense_hardware"
    UNKNOWN = "unknown"


# ============================================================================
# Filtering Utilities
# ============================================================================

class DepthFilters:
    """Collection of filters for depth image processing."""
    
    @staticmethod
    def bilateral_filter(depth_frame: np.ndarray, d: int = 9,
                        sigma_color: float = 75, sigma_space: float = 75
                        ) -> np.ndarray:
        """
        Bilateral filter - preserves edges while reducing noise.
        
        Args:
            depth_frame: Input depth image (uint16)
            d: Diameter of pixel neighborhood
            sigma_color: Filter sigma in the color space
            sigma_space: Filter sigma in the coordinate space
        
        Returns:
            Filtered depth image
        """
        if depth_frame.dtype == np.uint16:
            # Convert to 8-bit for processing
            frame_8bit = (depth_frame / 255).astype(np.uint8)
            filtered = cv2.bilateralFilter(frame_8bit, d, sigma_color, sigma_space)
            return (filtered * 255).astype(np.uint16)
        return cv2.bilateralFilter(depth_frame, d, sigma_color, sigma_space)
    
    @staticmethod
    def morphological_filter(depth_frame: np.ndarray,
                           operation: str = 'opening',
                           kernel_size: int = 5) -> np.ndarray:
        """
        Morphological operations for hole filling.
        
        Args:
            depth_frame: Input depth image
            operation: 'opening', 'closing', or 'open_close'
            kernel_size: Size of morphological kernel
        
        Returns:
            Filtered depth image
        """
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, 
                                          (kernel_size, kernel_size))
        
        if operation == 'opening':
            return cv2.morphologyEx(depth_frame, cv2.MORPH_OPEN, kernel)
        elif operation == 'closing':
            return cv2.morphologyEx(depth_frame, cv2.MORPH_CLOSE, kernel)
        elif operation == 'open_close':
            opened = cv2.morphologyEx(depth_frame, cv2.MORPH_OPEN, kernel)
            return cv2.morphologyEx(opened, cv2.MORPH_CLOSE, kernel)
        return depth_frame
    
    @staticmethod
    def temporal_filter(frame: np.ndarray, frame_buffer: deque,
                       buffer_size: int = 3, threshold: int = 50) -> np.ndarray:
        """
        Temporal filtering using frame buffer.
        
        Args:
            frame: Current depth frame
            frame_buffer: Deque of previous frames
            buffer_size: Number of frames to average
            threshold: Outlier detection threshold
        
        Returns:
            Temporally filtered frame
        """
        frame_buffer.append(frame.copy())
        
        if len(frame_buffer) < buffer_size:
            return frame
        
        # Keep only last buffer_size frames
        while len(frame_buffer) > buffer_size:
            frame_buffer.popleft()
        
        # Compute median across temporal window
        frame_stack = np.stack(list(frame_buffer), axis=0)
        filtered = np.median(frame_stack, axis=0).astype(frame.dtype)
        
        return filtered
    
    @staticmethod
    def outlier_removal(depth_frame: np.ndarray, low_percentile: float = 1.0,
                       high_percentile: float = 99.0) -> np.ndarray:
        """
        Remove outlier depth values.
        
        Args:
            depth_frame: Input depth image
            low_percentile: Lower percentile threshold
            high_percentile: Upper percentile threshold
        
        Returns:
            Outlier-removed depth image
        """
        valid_mask = depth_frame > 0
        if not np.any(valid_mask):
            return depth_frame
        
        valid_depths = depth_frame[valid_mask]
        low_thresh = np.percentile(valid_depths, low_percentile)
        high_thresh = np.percentile(valid_depths, high_percentile)
        
        result = depth_frame.copy()
        result[(result < low_thresh) | (result > high_thresh)] = 0
        
        return result
    
    @staticmethod
    def add_simulation_noise(depth_frame: np.ndarray, noise_level: float = 0.02,
                            dropout_rate: float = 0.01) -> np.ndarray:
        """
        Add realistic noise to simulated depth data.
        
        Args:
            depth_frame: Input depth image (meter values as uint16)
            noise_level: Gaussian noise std dev (meters)
            dropout_rate: Fraction of pixels to drop
        
        Returns:
            Noisy depth image
        """
        noisy = depth_frame.astype(np.float32)
        valid_mask = depth_frame > 0
        
        # Add Gaussian noise only to valid pixels
        if np.any(valid_mask):
            noise = np.random.normal(0, noise_level * 1000, depth_frame.shape)
            noisy[valid_mask] += noise[valid_mask]
            noisy[valid_mask] = np.maximum(noisy[valid_mask], 0)
        
        # Simulate dropout (invalid pixels)
        if dropout_rate > 0:
            dropout_mask = np.random.random(depth_frame.shape) < dropout_rate
            noisy[dropout_mask & valid_mask] = 0
        
        return np.uint16(np.clip(noisy, 0, 65535))


# ============================================================================
# Base Camera Interface
# ============================================================================

class DepthCameraBase(ABC):
    """Abstract base class for depth camera implementations."""
    
    def __init__(self, name: str = "DepthCamera"):
        """
        Initialize camera interface.
        
        Args:
            name: Name identifier for this camera instance
        """
        self.name = name
        self.is_connected = False
        self.frame_count = 0
        self.intrinsics: Optional[CameraIntrinsics] = None
        self._lock = threading.Lock()
        logger.info(f"Initialized {name}")
    
    @abstractmethod
    def connect(self) -> bool:
        """Connect to camera device."""
        pass
    
    @abstractmethod
    def disconnect(self):
        """Disconnect from camera device."""
        pass
    
    @abstractmethod
    def get_depth_frame(self) -> Tuple[Optional[np.ndarray], Optional[FrameMetadata]]:
        """
        Retrieve current depth frame.
        
        Returns:
            Tuple of (depth_frame, metadata) or (None, None) if unavailable
            depth_frame: 2D array, uint16 or float32 (depth in mm or meters)
            metadata: FrameMetadata object with frame information
        """
        pass
    
    @abstractmethod
    def get_color_frame(self) -> Optional[np.ndarray]:
        """Retrieve RGB frame if available."""
        pass
    
    def get_intrinsics(self) -> CameraIntrinsics:
        """Get camera intrinsic parameters."""
        if self.intrinsics is None:
            logger.warning(f"{self.name}: Intrinsics not set, using defaults")
            self.intrinsics = CameraIntrinsics.simulated_camera()
        return self.intrinsics
    
    def get_quality_metrics(self) -> Dict[str, float]:
        """
        Get current quality metrics.
        
        Returns:
            Dict with keys: 'frame_rate', 'missing_pixels', 'noise_estimate'
        """
        return {
            'frame_rate': 30.0,
            'missing_pixels': 0.0,
            'noise_estimate': 0.0,
            'source': 'unknown'
        }


# ============================================================================
# Gazebo Simulation Camera
# ============================================================================

class SimulationCamera(DepthCameraBase):
    """Interface to Gazebo simulated depth camera."""
    
    def __init__(self, ros_depth_topic: str = "/mycar/depth/depth_raw",
                 ros_camera_info_topic: str = "/mycar/camera_info"):
        """
        Initialize Gazebo depth camera subscriber.
        
        Args:
            ros_depth_topic: ROS topic for depth image
            ros_camera_info_topic: ROS topic for camera calibration
        """
        super().__init__("SimulationCamera")
        
        self.ros_depth_topic = ros_depth_topic
        self.ros_camera_info_topic = ros_camera_info_topic
        self.ros_node = None
        self.depth_sub = None
        self.camera_info_sub = None
        
        self.current_depth_frame: Optional[np.ndarray] = None
        self.current_metadata: Optional[FrameMetadata] = None
        self.filter_buffer = deque(maxlen=3)
        
        # Noise simulation parameters
        self.simulation_noise_level = 0.02  # meters (1-3cm variation)
        self.frame_dropout_rate = 0.02       # 2% frame loss
        self.add_noise = True
        
        self.intrinsics = CameraIntrinsics.simulated_camera()
    
    def connect(self) -> bool:
        """
        Connect to ROS2 depth camera topics.
        
        Returns:
            True if connection successful
        """
        try:
            import rclpy
            from rclpy.node import Node
            from sensor_msgs.msg import Image, CameraInfo
            from cv_bridge import CvBridge
            
            if not rclpy.ok():
                rclpy.init()
            
            self.ros_node = Node('depth_camera_reader')
            self.bridge = CvBridge()
            
            # Subscribe to depth and camera info
            self.depth_sub = self.ros_node.create_subscription(
                Image, self.ros_depth_topic, self._depth_callback, 10
            )
            self.camera_info_sub = self.ros_node.create_subscription(
                CameraInfo, self.ros_camera_info_topic, self._camera_info_callback, 10
            )
            
            self.is_connected = True
            logger.info(f"{self.name}: Connected to {self.ros_depth_topic}")
            
            return True
            
        except ImportError as e:
            logger.error(f"{self.name}: ROS2 not available - {e}")
            return False
        except Exception as e:
            logger.error(f"{self.name}: Connection failed - {e}")
            return False
    
    def disconnect(self):
        """Disconnect from ROS2 topics."""
        if self.ros_node:
            self.ros_node.destroy_node()
            self.is_connected = False
            logger.info(f"{self.name}: Disconnected")
    
    def _depth_callback(self, msg):
        """ROS callback for depth image."""
        try:
            from cv_bridge import CvBridge
            bridge = CvBridge()
            
            # Convert ROS Image message to OpenCV Mat
            depth_cv = bridge.imgmsg_to_cv2(msg, desired_encoding="16UC1")
            
            # Apply noise if enabled
            if self.add_noise:
                depth_cv = DepthFilters.add_simulation_noise(
                    depth_cv,
                    noise_level=self.simulation_noise_level,
                    dropout_rate=self.frame_dropout_rate
                )
            
            # Apply temporal filtering
            depth_filtered = DepthFilters.temporal_filter(
                depth_cv, self.filter_buffer, buffer_size=3
            )
            
            with self._lock:
                self.current_depth_frame = depth_filtered
                self.frame_count += 1
                
                # Calculate metadata
                missing = np.sum(depth_filtered == 0)
                self.current_metadata = FrameMetadata(
                    timestamp=time.time(),
                    frame_id=self.frame_count,
                    source='simulation',
                    quality_score=0.92,  # Slightly lower than real hardware
                    noise_level=self.simulation_noise_level,
                    missing_pixels=missing
                )
                
        except Exception as e:
            logger.error(f"{self.name}: Depth callback error - {e}")
    
    def _camera_info_callback(self, msg):
        """ROS callback for camera info."""
        try:
            with self._lock:
                # Update intrinsics from camera info message
                self.intrinsics = CameraIntrinsics(
                    fx=msg.K[0], fy=msg.K[4], cx=msg.K[2], cy=msg.K[5],
                    width=msg.width, height=msg.height,
                    d_coeffs=np.array(msg.D) if len(msg.D) > 0 else np.zeros(5)
                )
        except Exception as e:
            logger.error(f"{self.name}: Camera info callback error - {e}")
    
    def get_depth_frame(self) -> Tuple[Optional[np.ndarray], Optional[FrameMetadata]]:
        """Get current depth frame."""
        with self._lock:
            return self.current_depth_frame, self.current_metadata
    
    def get_color_frame(self) -> Optional[np.ndarray]:
        """Gazebo depth camera doesn't provide color frames."""
        return None
    
    def get_quality_metrics(self) -> Dict[str, float]:
        """Get quality metrics for simulated camera."""
        with self._lock:
            if self.current_metadata is None:
                return {'frame_rate': 0, 'missing_pixels': 0, 'noise_estimate': 0, 'source': 'simulation'}
            
            total_pixels = self.intrinsics.width * self.intrinsics.height
            return {
                'frame_rate': 30.0,
                'missing_pixels_pct': (self.current_metadata.missing_pixels / total_pixels) * 100,
                'noise_estimate': self.simulation_noise_level,
                'source': 'simulation'
            }
    
    def set_noise_parameters(self, noise_level: float = 0.02, dropout_rate: float = 0.02):
        """
        Configure simulation noise parameters.
        
        Args:
            noise_level: Gaussian noise std dev (meters)
            dropout_rate: Fraction of pixels to drop
        """
        self.simulation_noise_level = noise_level
        self.frame_dropout_rate = dropout_rate
        logger.info(f"{self.name}: Noise updated (level={noise_level}, dropout={dropout_rate})")


# ============================================================================
# Real Hardware Camera (RealSense)
# ============================================================================

class RealSenseCamera(DepthCameraBase):
    """Interface to Intel RealSense D435 depth camera."""
    
    def __init__(self, device_id: int = 0):
        """
        Initialize RealSense D435 interface.
        
        Args:
            device_id: USB device ID (0 for first device)
        """
        super().__init__("RealSenseCamera")
        
        self.device_id = device_id
        self.pipeline = None
        self.profile = None
        self.filter_buffer = deque(maxlen=3)
        
        # RealSense-specific parameters
        self.depth_scale = 1.0  # mm to meters conversion
        
        self.intrinsics = CameraIntrinsics.realsense_d435()
    
    def connect(self) -> bool:
        """
        Connect to RealSense device.
        
        Returns:
            True if connection successful
        """
        try:
            import pyrealsense2 as rs
            
            self.pipeline = rs.pipeline()
            config = rs.config()
            
            # Configure streams
            config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
            config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
            
            # Start pipeline
            self.profile = self.pipeline.start(config)
            
            # Get depth scale for unit conversion
            depth_sensor = self.profile.get_device().first_depth_sensor()
            self.depth_scale = depth_sensor.get_depth_scale()
            
            self.is_connected = True
            logger.info(f"{self.name}: Connected (depth_scale={self.depth_scale})")
            
            return True
            
        except ImportError:
            logger.error(f"{self.name}: pyrealsense2 not installed")
            return False
        except Exception as e:
            logger.error(f"{self.name}: Connection failed - {e}")
            return False
    
    def disconnect(self):
        """Disconnect from RealSense device."""
        if self.pipeline:
            self.pipeline.stop()
            self.is_connected = False
            logger.info(f"{self.name}: Disconnected")
    
    def get_depth_frame(self) -> Tuple[Optional[np.ndarray], Optional[FrameMetadata]]:
        """Get current depth frame from RealSense."""
        if not self.is_connected:
            return None, None
        
        try:
            frames = self.pipeline.wait_for_frames()
            depth_frame = frames.get_depth_frame()
            
            if not depth_frame:
                return None, None
            
            # Convert to numpy array
            depth_data = np.asanyarray(depth_frame.get_data())
            
            # Convert from mm to meters (RealSense uses mm)
            depth_meters = (depth_data * self.depth_scale).astype(np.float32)
            
            # Apply filtering
            depth_filtered = DepthFilters.morphological_filter(depth_meters, 'open_close')
            depth_filtered = DepthFilters.bilateral_filter(depth_filtered)
            depth_filtered = DepthFilters.temporal_filter(
                depth_filtered, self.filter_buffer, buffer_size=3
            )
            
            self.frame_count += 1
            
            # Calculate quality metrics
            valid_mask = depth_filtered > 0
            missing_pixels = np.sum(~valid_mask)
            
            metadata = FrameMetadata(
                timestamp=time.time(),
                frame_id=self.frame_count,
                source='realsense',
                quality_score=0.95,
                noise_level=0.005,  # ~0.5cm for real hardware
                missing_pixels=missing_pixels
            )
            
            return depth_filtered, metadata
            
        except Exception as e:
            logger.error(f"{self.name}: Frame capture failed - {e}")
            return None, None
    
    def get_color_frame(self) -> Optional[np.ndarray]:
        """Get RGB frame from RealSense."""
        if not self.is_connected:
            return None
        
        try:
            frames = self.pipeline.wait_for_frames()
            color_frame = frames.get_color_frame()
            
            if not color_frame:
                return None
            
            return np.asanyarray(color_frame.get_data())
            
        except Exception as e:
            logger.error(f"{self.name}: Color frame capture failed - {e}")
            return None
    
    def get_quality_metrics(self) -> Dict[str, float]:
        """Get quality metrics for RealSense camera."""
        return {
            'frame_rate': 30.0,
            'missing_pixels_pct': 0.5,  # Typical 0.5% invalid pixels
            'noise_estimate': 0.005,    # ~0.5cm
            'source': 'realsense'
        }


# ============================================================================
# Factory Pattern for Camera Creation
# ============================================================================

class DepthCameraFactory:
    """Factory for creating appropriate depth camera instance."""
    
    @staticmethod
    def create_simulation(add_noise: bool = True) -> SimulationCamera:
        """
        Create Gazebo simulation camera interface.
        
        Args:
            add_noise: Whether to add realistic noise to simulated data
        
        Returns:
            SimulationCamera instance
        """
        camera = SimulationCamera()
        camera.add_noise = add_noise
        
        if not camera.connect():
            logger.warning("Gazebo camera connection failed")
        
        return camera
    
    @staticmethod
    def create_realsense() -> RealSenseCamera:
        """
        Create RealSense hardware camera interface.
        
        Returns:
            RealSenseCamera instance
        """
        camera = RealSenseCamera()
        
        if not camera.connect():
            logger.warning("RealSense camera connection failed")
        
        return camera
    
    @staticmethod
    def create_auto() -> DepthCameraBase:
        """
        Auto-detect and create appropriate camera interface.
        
        Priority: Check RealSense hardware first, fall back to Gazebo simulation.
        
        Returns:
            DepthCameraBase instance (SimulationCamera or RealSenseCamera)
        """
        # Try RealSense first
        try:
            realsense = RealSenseCamera()
            if realsense.connect():
                logger.info("Auto-detection: Using RealSense hardware")
                return realsense
        except Exception as e:
            logger.debug(f"RealSense not available: {e}")
        
        # Fall back to Gazebo simulation
        try:
            simulation = SimulationCamera()
            if simulation.connect():
                logger.info("Auto-detection: Using Gazebo simulation")
                return simulation
        except Exception as e:
            logger.debug(f"Gazebo simulation not available: {e}")
        
        # If both fail, return simulation (won't be connected)
        logger.warning("Auto-detection: No camera source available, returning disconnected SimulationCamera")
        return SimulationCamera()


# ============================================================================
# Convenience Functions
# ============================================================================

def get_depth_camera() -> DepthCameraBase:
    """
    Get depth camera instance (convenience function).
    
    Returns:
        DepthCameraBase instance (auto-detected)
    """
    return DepthCameraFactory.create_auto()


def process_depth_frame(depth_frame: np.ndarray, filter_type: str = 'bilateral'
                       ) -> np.ndarray:
    """
    Process depth frame with specified filter.
    
    Args:
        depth_frame: Input depth image
        filter_type: 'bilateral', 'morphological', or 'outlier'
    
    Returns:
        Filtered depth image
    """
    if filter_type == 'bilateral':
        return DepthFilters.bilateral_filter(depth_frame)
    elif filter_type == 'morphological':
        return DepthFilters.morphological_filter(depth_frame)
    elif filter_type == 'outlier':
        return DepthFilters.outlier_removal(depth_frame)
    else:
        logger.warning(f"Unknown filter type: {filter_type}")
        return depth_frame


# ============================================================================
# Example Usage
# ============================================================================

if __name__ == "__main__":
    """
    Example: Using the depth camera adapter layer.
    """
    # Create camera (auto-detect source)
    camera = DepthCameraFactory.create_auto()
    
    if not camera.is_connected:
        logger.warning("Camera not connected, using mock data")
    
    # Get intrinsics
    intrinsics = camera.get_intrinsics()
    print(f"Camera intrinsics: {intrinsics}")
    
    # Simulate frame capture
    for i in range(5):
        depth_frame, metadata = camera.get_depth_frame()
        
        if depth_frame is not None:
            print(f"Frame {i}: size={depth_frame.shape}, type={depth_frame.dtype}")
            print(f"  Metadata: {metadata}")
        else:
            print(f"Frame {i}: No frame available")
        
        time.sleep(0.1)
    
    camera.disconnect()
    logger.info("Example completed")
