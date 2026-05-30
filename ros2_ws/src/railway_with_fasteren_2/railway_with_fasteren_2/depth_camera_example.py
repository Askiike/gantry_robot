#!/usr/bin/env python3
"""
Example: Depth Camera for Simulation to Reality Transition
==========================================================

This example demonstrates:
1. Auto-detecting camera source (simulation or RealSense)
2. Applying appropriate filtering pipeline
3. Monitoring quality metrics
4. Publishing processed depth data as ROS2 topic

Run in simulation:
  ros2 run railway_with_fasteren_2 depth_camera_example.py

Or directly:
  python3 depth_camera_example.py
"""

import sys
import time
import numpy as np
from typing import Optional

# Import camera modules
from railway_with_fasteren_2.depth_camera_adapter import (
    DepthCameraFactory,
    DepthCameraBase,
    CameraIntrinsics,
    FrameMetadata
)
from railway_with_fasteren_2.camera_filters import FilterPipeline, FilterConfig, DepthFilters


class DepthCameraProcessor:
    """Process depth camera frames with filtering and publishing."""
    
    def __init__(self, use_simulation: bool = True):
        """
        Initialize depth camera processor.
        
        Args:
            use_simulation: Force use of simulation (else auto-detect)
        """
        self.use_simulation = use_simulation
        self.camera: Optional[DepthCameraBase] = None
        self.filter_pipeline: Optional[FilterPipeline] = None
        self.ros_publisher = None
        
        # Statistics
        self.frame_count = 0
        self.frames_processed = 0
        self.processing_times = []
        self.publish_success_count = 0
        self.publish_fail_count = 0
    
    def initialize(self) -> bool:
        """
        Initialize camera and filtering pipeline.
        
        Returns:
            True if initialization successful
        """
        print("=" * 60)
        print("Depth Camera Processor Initialization")
        print("=" * 60)
        
        # Step 1: Create camera
        print("\n[1/3] Creating camera interface...")
        if self.use_simulation:
            print("      鈫?Using Gazebo simulation camera")
            self.camera = DepthCameraFactory.create_simulation(add_noise=True)
        else:
            print("      鈫?Auto-detecting camera source...")
            self.camera = DepthCameraFactory.create_auto()
        
        if not self.camera.is_connected:
            print("      鉁?Camera connection failed")
            print("      Hint: Ensure Gazebo is running with 'mycar' model,")
            print("            or connect RealSense hardware")
            return False
        
        print(f"      鉁?Camera connected: {self.camera.name}")
        
        # Step 2: Get camera intrinsics
        print("\n[2/3] Getting camera calibration...")
        intrinsics = self.camera.get_intrinsics()
        print(f"      鉁?Intrinsics: {intrinsics.width}x{intrinsics.height}")
        print(f"        fx={intrinsics.fx:.1f}, fy={intrinsics.fy:.1f}")
        print(f"        cx={intrinsics.cx:.1f}, cy={intrinsics.cy:.1f}")
        
        # Step 3: Initialize filter pipeline
        print("\n[3/3] Initializing filtering pipeline...")
        is_sim = isinstance(self.camera, type(DepthCameraFactory.create_simulation()))
        config = FilterConfig.for_simulation() if is_sim else FilterConfig.for_realsense()
        self.filter_pipeline = FilterPipeline(config)
        print(f"      鉁?Filter pipeline configured for {'simulation' if is_sim else 'hardware'}")
        
        # Step 4: Optional: Initialize ROS2 publisher
        print("\n[4/3] checking ROS2 environment...")
        if self._initialize_ros_publisher():
            print("      鉁?ROS2 publisher ready")
        else:
            print("      鈩?ROS2 not available (running in standalone mode)")
        
        print("\n" + "=" * 60)
        print("Initialization Complete!")
        print("=" * 60 + "\n")
        
        return True
    
    def _initialize_ros_publisher(self) -> bool:
        """Initialize ROS2 publisher for processed depth frames."""
        try:
            import rclpy
            from rclpy.node import Node
            from sensor_msgs.msg import Image
            from cv_bridge import CvBridge
            
            if not rclpy.ok():
                rclpy.init()
            
            self.ros_node = Node('depth_camera_processor')
            self.ros_bridge = CvBridge()
            self.ros_publisher = self.ros_node.create_publisher(
                Image, '/mycar/depth/processed', 10
            )
            
            return True
        except (ImportError, Exception) as e:
            return False
    
    def process_frame(self) -> Optional[np.ndarray]:
        """
        Capture and process single depth frame.
        
        Returns:
            Processed depth frame or None if capture failed
        """
        start_time = time.time()
        
        # Step 1: Capture raw frame
        raw_frame, metadata = self.camera.get_depth_frame()
        
        if raw_frame is None:
            self.publish_fail_count += 1
            return None
        
        self.frame_count += 1
        
        # Step 2: Apply filtering pipeline
        processed_frame = self.filter_pipeline.process(raw_frame)
        
        # Step 3: Publish (optional)
        if self.ros_publisher:
            self._publish_ros_image(processed_frame, metadata)
        
        # Step 4: Update statistics
        self.frames_processed += 1
        elapsed = time.time() - start_time
        self.processing_times.append(elapsed)
        
        return processed_frame
    
    def _publish_ros_image(self, frame: np.ndarray, metadata: Optional[FrameMetadata]):
        """Publish processed frame to ROS2 topic."""
        try:
            if self.ros_publisher and self.ros_bridge:
                # Convert to ROS Image message
                msg = self.ros_bridge.cv2_to_imgmsg(frame, encoding="16UC1")
                msg.header.stamp = self.ros_node.get_clock().now().to_msg()
                msg.header.frame_id = "camera_link"
                
                self.ros_publisher.publish(msg)
                self.publish_success_count += 1
        except Exception as e:
            self.publish_fail_count += 1
    
    def run_continuous(self, duration: float = 10.0, visualization: bool = False):
        """
        Run continuous frame processing.
        
        Args:
            duration: How long to run (seconds)
            visualization: Show processed frames (requires OpenCV display)
        """
        print(f"Processing frames for {duration:.1f} seconds...")
        print("-" * 60)
        
        start_time = time.time()
        
        try:
            while (time.time() - start_time) < duration:
                processed = self.process_frame()
                
                if processed is not None:
                    # Print statistics periodically
                    if self.frames_processed % 30 == 0:
                        metrics = self.get_metrics()
                        print(f"Frame {self.frames_processed:4d} | "
                              f"Rate: {metrics['fps']:.1f}Hz | "
                              f"Proc: {metrics['avg_processing_time']*1000:.1f}ms | "
                              f"Valid Pixels: {metrics['valid_pixel_pct']:.1f}%")
                    
                    # Optional: Display frame
                    if visualization:
                        self._display_frame(processed)
                
                # Limit to 30Hz processing
                time.sleep(0.01)
        
        except KeyboardInterrupt:
            print("\nStopped by user")
        
        print("-" * 60)
        print("Processing complete!")
    
    def _display_frame(self, frame: np.ndarray):
        """Display depth frame (requires OpenCV window support)."""
        try:
            import cv2
            
            # Normalize for display
            display = (frame / frame.max() * 255).astype(np.uint8) if frame.max() > 0 else frame
            display_3channel = cv2.cvtColor(display, cv2.COLOR_GRAY2BGR)
            
            cv2.imshow("Processed Depth", display_3channel)
            cv2.waitKey(1)
        except Exception:
            pass
    
    def get_metrics(self) -> dict:
        """Get processing statistics."""
        if not self.processing_times:
            return {
                'fps': 0.0,
                'avg_processing_time': 0.0,
                'valid_pixel_pct': 0.0,
                'publish_success': 0,
                'publish_fail': 0
            }
        
        times = np.array(self.processing_times[-30:])  # Last 30 frames
        
        return {
            'fps': 1.0 / (times.mean() + 0.001),
            'avg_processing_time': times.mean(),
            'min_processing_time': times.min(),
            'max_processing_time': times.max(),
            'frames_processed': self.frames_processed,
            'publish_success': self.publish_success_count,
            'publish_fail': self.publish_fail_count
        }
    
    def print_summary(self):
        """Print processing summary."""
        print("\n" + "=" * 60)
        print("Processing Summary")
        print("=" * 60)
        
        metrics = self.get_metrics()
        
        print(f"Total frames captured:     {self.frame_count}")
        print(f"Frames successfully processed: {self.frames_processed}")
        print(f"Success rate:              {100*self.frames_processed/max(1,self.frame_count):.1f}%")
        print()
        print(f"Average processing time:   {metrics['avg_processing_time']*1000:.2f}ms")
        print(f"Min processing time:       {metrics['min_processing_time']*1000:.2f}ms")
        print(f"Max processing time:       {metrics['max_processing_time']*1000:.2f}ms")
        print(f"Average frame rate:        {metrics['fps']:.1f}Hz")
        print()
        
        if metrics['publish_success'] + metrics['publish_fail'] > 0:
            publish_rate = 100 * metrics['publish_success'] / (metrics['publish_success'] + metrics['publish_fail'])
            print(f"ROS2 publishing success rate: {publish_rate:.1f}%")
        
        print("=" * 60 + "\n")
    
    def cleanup(self):
        """Clean up resources."""
        if self.camera:
            self.camera.disconnect()
        
        if hasattr(self, 'ros_node'):
            try:
                self.ros_node.destroy_node()
            except:
                pass


def demonstrate_filter_comparison():
    """
    Demonstrate effect of different filters.
    This shows the difference between raw, single-filter,
    and full-pipeline processed frames.
    """
    print("\n" + "=" * 60)
    print("Filter Comparison Demo")
    print("=" * 60)
    
    processor = DepthCameraProcessor(use_simulation=True)
    
    if not processor.initialize():
        print("Failed to initialize camera")
        return
    
    print("\nCapturing comparison frames...")
    
    for i in range(5):
        raw_frame, _ = processor.camera.get_depth_frame()
        
        if raw_frame is not None:
            print(f"\n--- Frame {i+1} ---")
            
            # Apply different filters
            bilateral = DepthFilters.bilateral_filter(raw_frame)
            morpho = DepthFilters.morphological_filter(raw_frame)
            outlier = DepthFilters.outlier_removal(raw_frame)
            
            # Print statistics
            print(f"Raw frame         - Valid pixels: {np.sum(raw_frame>0)} max depth: {raw_frame.max()}")
            print(f"Bilateral filter  - Valid pixels: {np.sum(bilateral>0)} max depth: {bilateral.max()}")
            print(f"Morphological     - Valid pixels: {np.sum(morpho>0)} max depth: {morpho.max()}")
            print(f"Outlier removed   - Valid pixels: {np.sum(outlier>0)} max depth: {outlier.max()}")
        
        time.sleep(0.2)
    
    processor.cleanup()


def main():
    """Main entry point."""
    
    # Parse arguments
    import argparse
    parser = argparse.ArgumentParser(description="Depth Camera Processor Example")
    parser.add_argument('--duration', type=float, default=10.0,
                       help='Processing duration in seconds (default: 10)')
    parser.add_argument('--source', choices=['auto', 'simulation', 'realsense'],
                       default='auto', help='Camera source (default: auto-detect)')
    parser.add_argument('--demo', action='store_true',
                       help='Run filter comparison demo instead of continuous processing')
    parser.add_argument('--display', action='store_true',
                       help='Display processed frames (requires X11/display server)')
    
    args = parser.parse_args()
    
    # Determine camera source
    use_simulation = args.source in ['auto', 'simulation']
    if args.source == 'realsense':
        use_simulation = False
    
    if args.demo:
        # Run demonstration
        demonstrate_filter_comparison()
    else:
        # Run normal processing
        processor = DepthCameraProcessor(use_simulation=use_simulation)
        
        if not processor.initialize():
            print("\nFailed to initialize depth camera processor")
            return 1
        
        # Run continuous processing
        processor.run_continuous(duration=args.duration, visualization=args.display)
        
        # Print summary
        processor.print_summary()
        
        # Cleanup
        processor.cleanup()
    
    return 0


if __name__ == "__main__":
    sys.exit(main())

