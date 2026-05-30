#!/usr/bin/env python3
"""
Depth Camera Filtering Utilities
=================================

Specialized filters for depth image processing and noise reduction.
Optimized for both simulated (Gazebo) and real (RealSense) depth cameras.

Filtering Pipeline:
1. Outlier removal (remove extreme values)
2. Morphological filtering (fill holes)
3. Bilateral filtering (preserve edges)
4. Temporal filtering (multi-frame averaging)

Performance Metrics:
- Bilateral filter: ~50ms for 640x480
- Morphological: ~10ms
- Temporal: varies with buffer size
- Outlier removal: ~5ms
"""

import numpy as np
import cv2
from collections import deque
from typing import Optional, Tuple, List
from dataclasses import dataclass
import logging

logger = logging.getLogger(__name__)


@dataclass
class FilterConfig:
    """Configuration for depth filtering pipeline."""
    bilateral_enabled: bool = True
    bilateral_d: int = 9
    bilateral_sigma_color: float = 75.0
    bilateral_sigma_space: float = 75.0
    
    morpho_enabled: bool = True
    morpho_operation: str = 'open_close'  # 'opening', 'closing', 'open_close'
    morpho_kernel_size: int = 5
    
    temporal_enabled: bool = True
    temporal_buffer_size: int = 3
    
    outlier_enabled: bool = True
    outlier_low_percentile: float = 1.0
    outlier_high_percentile: float = 99.0
    
    # Source-specific settings
    is_simulation: bool = False
    
    @staticmethod
    def for_simulation() -> 'FilterConfig':
        """Optimized config for Gazebo simulated camera."""
        return FilterConfig(
            bilateral_enabled=True, bilateral_d=5,
            morpho_enabled=True,
            temporal_enabled=True, temporal_buffer_size=5,
            outlier_enabled=True, outlier_low_percentile=2.0,
            is_simulation=True
        )
    
    @staticmethod
    def for_realsense() -> 'FilterConfig':
        """Optimized config for RealSense hardware."""
        return FilterConfig(
            bilateral_enabled=True, bilateral_d=9,
            morpho_enabled=True, morpho_kernel_size=3,
            temporal_enabled=True, temporal_buffer_size=2,
            outlier_enabled=False,  # RealSense is more reliable
            is_simulation=False
        )


class NoiseModel:
    """Noise models for different camera types."""
    
    @staticmethod
    def gaussian_noise(value: float, std_dev: float) -> np.ndarray:
        """Generate single Gaussian noise value."""
        return np.random.normal(value, std_dev, size=1)[0]
    
    @staticmethod
    def depth_dependent_noise(depth: float) -> float:
        """
        Realistic depth-dependent noise model.
        
        RealSense D435 noise increases with depth:
        - 0.5m: ~0.5mm
        - 1.0m: ~2mm
        - 1.5m: ~5mm
        """
        if depth < 0.1:
            return 0.0001  # 0.1mm
        elif depth > 1.5:
            return 0.005   # 5mm
        else:
            # Linear interpolation
            return 0.0001 + (depth - 0.1) * (0.005 - 0.0001) / (1.5 - 0.1)
    
    @staticmethod
    def multipath_interference(pixel_x: int, pixel_y: int,
                              scene_brightness: float = 0.5) -> float:
        """
        Simulate multipath interference (common in reflective surfaces).
        
        Args:
            pixel_x: Image X coordinate
            pixel_y: Image Y coordinate
            scene_brightness: 0.0 (dark) to 1.0 (bright). Brighter = more interference
        
        Returns:
            Noise offset (meters)
        """
        # Create spatial pattern
        pattern = np.sin(pixel_x * 0.01) * np.cos(pixel_y * 0.01)
        interference = abs(pattern) * scene_brightness * 0.01  # Up to 1cm
        return interference
    
    @staticmethod
    def reflection_noise(normal_angle: float, material_reflectivity: float
                        ) -> float:
        """
        Surface reflection noise based on angle and material.
        
        Args:
            normal_angle: Angle from surface normal (radians, 0=perpendicular)
            material_reflectivity: 0.0 (absorbing) to 1.0 (reflective)
        
        Returns:
            Noise magnitude (meters)
        """
        # Grazing angles have worse performance
        grazing_factor = max(0.8, np.cos(normal_angle))
        return (1.0 - grazing_factor) * material_reflectivity * 0.02


class DepthFilters:
    """Collection of spatial and temporal filters for depth images."""
    
    # ========================================================================
    # Spatial Filters
    # ========================================================================
    
    @staticmethod
    def bilateral_filter(depth_frame: np.ndarray,
                         d: int = 9,
                         sigma_color: float = 75.0,
                         sigma_space: float = 75.0) -> np.ndarray:
        """
        Bilateral filter - reduces noise while preserving edges.
        
        This is the primary smoothing filter. It's edge-preserving, making it
        ideal for depth images where edges mark object boundaries.
        
        Args:
            depth_frame: Input depth image (uint16 or float32)
            d: Diameter of pixel neighborhood (larger = stronger filtering)
            sigma_color: Filter sigma in the color/depth space (larger = blurs more)
            sigma_space: Filter sigma in coordinate space (larger = affects larger areas)
        
        Returns:
            Filtered depth image (same dtype as input)
        
        Performance: ~50ms for 640x480 with d=9
        """
        if not isinstance(depth_frame, np.ndarray):
            logger.error("Invalid input type for bilateral filter")
            return depth_frame
        
        if depth_frame.size == 0:
            return depth_frame
        
        original_dtype = depth_frame.dtype
        
        # OpenCV bilateral filter needs 8-bit or 32-bit float
        if depth_frame.dtype == np.uint16:
            # Convert 16-bit to 8-bit for filtering (preserve relative values)
            frame_scaled = (depth_frame / 256).astype(np.uint8)
            filtered = cv2.bilateralFilter(frame_scaled, d, sigma_color / 256, sigma_space)
            return (filtered.astype(np.uint16) * 256).clip(0, 65535)
        else:
            # Float32 path
            filtered = cv2.bilateralFilter(depth_frame.astype(np.float32), 
                                          d, sigma_color, sigma_space)
            return filtered.astype(original_dtype)
    
    @staticmethod
    def morphological_filter(depth_frame: np.ndarray,
                            operation: str = 'opening',
                            kernel_size: int = 5) -> np.ndarray:
        """
        Morphological operations for hole filling and noise removal.
        
        - Opening: Remove small noise spots (erosion then dilation)
        - Closing: Fill small holes (dilation then erosion)
        - Open-close: Combined for balanced noise/hole removal
        
        Args:
            depth_frame: Input depth image
            operation: 'opening', 'closing', or 'open_close'
            kernel_size: Size of structuring element (larger = stronger effect)
        
        Returns:
            Filtered depth image
        
        Performance: ~10ms for 640x480
        """
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, 
                                          (kernel_size, kernel_size))
        
        try:
            if operation == 'opening':
                return cv2.morphologyEx(depth_frame, cv2.MORPH_OPEN, kernel)
            elif operation == 'closing':
                return cv2.morphologyEx(depth_frame, cv2.MORPH_CLOSE, kernel)
            elif operation == 'open_close':
                opened = cv2.morphologyEx(depth_frame, cv2.MORPH_OPEN, kernel)
                return cv2.morphologyEx(opened, cv2.MORPH_CLOSE, kernel)
            else:
                logger.warning(f"Unknown morphological operation: {operation}")
                return depth_frame
        except Exception as e:
            logger.error(f"Morphological filter error: {e}")
            return depth_frame
    
    @staticmethod
    def median_filter(depth_frame: np.ndarray, kernel_size: int = 5) -> np.ndarray:
        """
        Median filter - very effective for salt-and-pepper noise.
        
        Args:
            depth_frame: Input depth image
            kernel_size: Size of median filter kernel (must be odd)
        
        Returns:
            Filtered depth image
        
        Performance: ~30ms for 640x480 with kernel_size=5
        """
        if kernel_size % 2 == 0:
            kernel_size += 1
        
        try:
            return cv2.medianBlur(depth_frame, kernel_size)
        except Exception as e:
            logger.error(f"Median filter error: {e}")
            return depth_frame
    
    @staticmethod
    def guided_filter(depth_frame: np.ndarray, guide_image: Optional[np.ndarray] = None,
                     radius: int = 8, eps: float = 0.01) -> np.ndarray:
        """
        Guided filter - uses guide image to preserve edges.
        
        If no guide image provided, uses depth image itself.
        
        Args:
            depth_frame: Input depth image
            guide_image: Optional guide image (e.g., RGB for edge preservation)
            radius: Filter kernel radius
            eps: Regularization parameter
        
        Returns:
            Filtered depth image
        """
        if guide_image is None:
            guide_image = depth_frame
        
        try:
            # Convert to float32
            depth_f32 = depth_frame.astype(np.float32)
            guide_f32 = guide_image.astype(np.float32)
            
            # Normalize if needed
            if depth_f32.max() > 1:
                depth_f32 = depth_f32 / depth_f32.max()
            if guide_f32.max() > 1:
                guide_f32 = guide_f32 / guide_f32.max()
            
            # Apply guided filter (simplified version)
            # Full implementation would use separable convolution
            mean_I = cv2.blur(guide_f32, (radius, radius))
            mean_p = cv2.blur(depth_f32, (radius, radius))
            mean_Ip = cv2.blur(guide_f32 * depth_f32, (radius, radius))
            cov_Ip = mean_Ip - mean_I * mean_p
            
            mean_II = cv2.blur(guide_f32 * guide_f32, (radius, radius))
            var_I = mean_II - mean_I * mean_I
            
            a = cov_Ip / (var_I + eps)
            b = mean_p - a * mean_I
            
            mean_a = cv2.blur(a, (radius, radius))
            mean_b = cv2.blur(b, (radius, radius))
            
            result = mean_a * guide_f32 + mean_b
            return (result * depth_frame.max()).astype(depth_frame.dtype)
            
        except Exception as e:
            logger.error(f"Guided filter error: {e}")
            return depth_frame
    
    # ========================================================================
    # Temporal Filters
    # ========================================================================
    
    @staticmethod
    def temporal_median_filter(frame: np.ndarray, frame_buffer: deque,
                              buffer_size: int = 3) -> np.ndarray:
        """
        Temporal median filtering across frame buffer.
        
        Takes median depth value across multiple frames. Very robust to outliers.
        
        Args:
            frame: Current depth frame
            frame_buffer: Deque of previous frames
            buffer_size: Number of frames to include in median
        
        Returns:
            Temporally filtered frame
        
        Performance: ~5ms for 640x480 with 3 frames
        """
        frame_buffer.append(frame.copy())
        
        # Keep only last buffer_size frames
        while len(frame_buffer) > buffer_size:
            frame_buffer.popleft()
        
        if len(frame_buffer) < buffer_size:
            return frame
        
        try:
            # Stack frames and compute median
            frame_stack = np.stack(list(frame_buffer), axis=-1)
            filtered = np.median(frame_stack, axis=-1).astype(frame.dtype)
            return filtered
        except Exception as e:
            logger.error(f"Temporal median filter error: {e}")
            return frame
    
    @staticmethod
    def temporal_exponential_filter(new_frame: np.ndarray,
                                   prev_frame: Optional[np.ndarray],
                                   alpha: float = 0.3) -> np.ndarray:
        """
        Exponential temporal filter (running average).
        
        Less memory intensive than buffer-based filtering.
        alpha=1.0: Use only current frame, alpha=0.0: Use only previous frame
        
        Args:
            new_frame: Current depth frame
            prev_frame: Previous filtered frame (None for first frame)
            alpha: Blending factor, 0.0-1.0
        
        Returns:
            Filtered frame
        """
        if prev_frame is None:
            return new_frame
        
        try:
            filtered = (new_frame * alpha + prev_frame * (1.0 - alpha)).astype(new_frame.dtype)
            return filtered
        except Exception as e:
            logger.error(f"Temporal exponential filter error: {e}")
            return new_frame
    
    @staticmethod
    def persistence_filter(new_frame: np.ndarray,
                          prev_frame: Optional[np.ndarray],
                          max_delta: float = 0.01) -> np.ndarray:
        """
        Persistence filter - only update if change is above threshold.
        
        Useful for reducing jitter in stable scenes.
        
        Args:
            new_frame: Current depth frame
            prev_frame: Previous frame (None for first frame)
            max_delta: Maximum allowed change (meters)
        
        Returns:
            Filtered frame
        """
        if prev_frame is None:
            return new_frame
        
        try:
            delta = np.abs(new_frame.astype(np.float32) - prev_frame.astype(np.float32))
            mask = delta <= max_delta
            result = np.where(mask, new_frame, prev_frame)
            return result.astype(new_frame.dtype)
        except Exception as e:
            logger.error(f"Persistence filter error: {e}")
            return new_frame
    
    # ========================================================================
    # Outlier Removal
    # ========================================================================
    
    @staticmethod
    def outlier_removal(depth_frame: np.ndarray,
                       low_percentile: float = 1.0,
                       high_percentile: float = 99.0) -> np.ndarray:
        """
        Remove outlier depth values using percentile thresholding.
        
        Args:
            depth_frame: Input depth image
            low_percentile: Lower percentile threshold
            high_percentile: Upper percentile threshold
        
        Returns:
            Outlier-removed depth image (invalid pixels set to 0)
        """
        # Identify valid pixels (non-zero)
        valid_mask = depth_frame > 0
        
        if not np.any(valid_mask):
            return depth_frame
        
        try:
            # Get valid depth values
            valid_depths = depth_frame[valid_mask]
            
            # Compute percentile thresholds
            low_thresh = np.percentile(valid_depths, low_percentile)
            high_thresh = np.percentile(valid_depths, high_percentile)
            
            # Create output
            result = depth_frame.copy()
            outlier_mask = (result < low_thresh) | (result > high_thresh)
            result[outlier_mask & valid_mask] = 0
            
            return result
        except Exception as e:
            logger.error(f"Outlier removal error: {e}")
            return depth_frame
    
    @staticmethod
    def statistical_outlier_filter(depth_frame: np.ndarray,
                                   std_dev_threshold: float = 2.0) -> np.ndarray:
        """
        Remove outliers using statistical method (mean ± n*std_dev).
        
        Args:
            depth_frame: Input depth image
            std_dev_threshold: Number of standard deviations
        
        Returns:
            Filtered depth image
        """
        valid_mask = depth_frame > 0
        
        if not np.any(valid_mask):
            return depth_frame
        
        try:
            valid_depths = depth_frame[valid_mask].astype(np.float32)
            mean = np.mean(valid_depths)
            std = np.std(valid_depths)
            
            lower_bound = mean - std_dev_threshold * std
            upper_bound = mean + std_dev_threshold * std
            
            result = depth_frame.copy()
            result[(result < lower_bound) | (result > upper_bound)] = 0
            
            return result
        except Exception as e:
            logger.error(f"Statistical outlier filter error: {e}")
            return depth_frame
    
    # ========================================================================
    # Simulation Enhancement
    # ========================================================================
    
    @staticmethod
    def add_realistic_noise(depth_frame: np.ndarray,
                           noise_type: str = 'gaussian',
                           noise_level: float = 0.02,
                           dropout_rate: float = 0.01) -> np.ndarray:
        """
        Add realistic noise to simulated depth data.
        
        This makes Gazebo simulation more closely match real hardware characteristics.
        
        Args:
            depth_frame: Input depth image
            noise_type: 'gaussian' (recommended), 'perlin', or 'multipath'
            noise_level: Gaussian noise std dev (meters)
            dropout_rate: Fraction of pixels to drop (0.0-1.0)
        
        Returns:
            Noisy depth image
        """
        noisy = depth_frame.astype(np.float32)
        valid_mask = depth_frame > 0
        
        if not np.any(valid_mask):
            return depth_frame
        
        try:
            if noise_type == 'gaussian':
                # Standard Gaussian noise
                noise = np.random.normal(0, noise_level * 1000, depth_frame.shape)
                noisy[valid_mask] += noise[valid_mask]
                
            elif noise_type == 'depth_dependent':
                # Depth-dependent noise (more realistic)
                for i in range(len(valid_mask)):
                    for j in range(len(valid_mask[0])):
                        if valid_mask[i, j]:
                            depth = depth_frame[i, j] / 1000.0  # Convert to meters
                            noise_std = NoiseModel.depth_dependent_noise(depth)
                            noise = np.random.normal(0, noise_std * 1000)
                            noisy[i, j] += noise
            
            # Clamp to valid range
            noisy[valid_mask] = np.maximum(noisy[valid_mask], 100)  # 0.1m minimum
            noisy[valid_mask] = np.minimum(noisy[valid_mask], 1500)  # 1.5m maximum
            
            # Simulate dropout
            if dropout_rate > 0:
                dropout_mask = np.random.random(depth_frame.shape) < dropout_rate
                noisy[dropout_mask & valid_mask] = 0
            
            return np.uint16(np.clip(noisy, 0, 65535))
            
        except Exception as e:
            logger.error(f"Add realistic noise error: {e}")
            return depth_frame
    
    @staticmethod
    def simulate_frame_delay(frame_history: deque, current_frame: np.ndarray,
                            delay_frames: int = 1) -> np.ndarray:
        """
        Simulate sensor delay (common in real cameras).
        
        Args:
            frame_history: Deque of previous frames
            current_frame: New frame to add to history
            delay_frames: Number of frames to delay output
        
        Returns:
            Delayed frame (or current if history too short)
        """
        frame_history.append(current_frame)
        
        if len(frame_history) > delay_frames:
            return frame_history[-delay_frames-1]
        else:
            return current_frame


class FilterPipeline:
    """Complete filtering pipeline combining multiple filters."""
    
    def __init__(self, config: Optional[FilterConfig] = None):
        """
        Initialize filtering pipeline.
        
        Args:
            config: FilterConfig object (uses defaults if None)
        """
        self.config = config or FilterConfig()
        self.frame_buffer = deque(maxlen=self.config.temporal_buffer_size)
        self.prev_frame = None
    
    def process(self, depth_frame: np.ndarray) -> np.ndarray:
        """
        Apply complete filtering pipeline to depth frame.
        
        Execution order:
        1. Outlier removal
        2. Morphological filtering
        3. Bilateral filtering
        4. Temporal filtering
        
        Args:
            depth_frame: Input depth image
        
        Returns:
            Fully filtered depth image
        """
        result = depth_frame.copy()
        
        # Step 1: Remove outliers
        if self.config.outlier_enabled:
            result = DepthFilters.outlier_removal(
                result,
                self.config.outlier_low_percentile,
                self.config.outlier_high_percentile
            )
        
        # Step 2: Morphological filtering
        if self.config.morpho_enabled:
            result = DepthFilters.morphological_filter(
                result,
                self.config.morpho_operation,
                self.config.morpho_kernel_size
            )
        
        # Step 3: Bilateral filtering
        if self.config.bilateral_enabled:
            result = DepthFilters.bilateral_filter(
                result,
                self.config.bilateral_d,
                self.config.bilateral_sigma_color,
                self.config.bilateral_sigma_space
            )
        
        # Step 4: Temporal filtering
        if self.config.temporal_enabled:
            result = DepthFilters.temporal_median_filter(
                result, self.frame_buffer, self.config.temporal_buffer_size
            )
        
        self.prev_frame = result
        return result
    
    def reset(self):
        """Reset pipeline state (clear frame buffer etc)."""
        self.frame_buffer.clear()
        self.prev_frame = None


# Convenience functions
def create_default_pipeline(is_simulation: bool = False) -> FilterPipeline:
    """Create pipeline with appropriate defaults."""
    if is_simulation:
        config = FilterConfig.for_simulation()
    else:
        config = FilterConfig.for_realsense()
    return FilterPipeline(config)
