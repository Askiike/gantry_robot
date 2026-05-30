#!/usr/bin/env python3
"""
位置关系配置生成工具

用途: 快速生成不同场景的URDF配置
使用: python3 generate_position_config.py --help
"""

import argparse
import math
import os
from pathlib import Path
from typing import Tuple


class PositionConfigGenerator:
    """URDF位置配置生成器"""
    
    # 轨道基础配置
    RAIL_BASE_TEMPLATE = """  <!-- ================= 轨道基础 ================= -->
  <link name="rail_base">
    <inertial>
      <mass value="5000.0" />
      <inertia ixx="2000" ixy="0" ixz="0" iyy="2000" iyz="0" izz="2000" />
    </inertial>
    
    <visual>
      <geometry>
        <box size="{length} {width} {height}" />
      </geometry>
      <material name="rail_color">
        <color rgba="0.3 0.3 0.3 1" />
      </material>
    </visual>
    
    <collision>
      <geometry>
        <box size="{length} {width} {height}" />
      </geometry>
    </collision>
  </link>
  
  <joint name="world_to_rail" type="fixed">
    <parent link="world" />
    <child link="rail_base" />
    <origin xyz="{rail_x} {rail_y} {rail_z}" rpy="0 0 0" />
  </joint>
"""
    
    MYCAR_TEMPLATE = """  <!-- ================= 小车模块 ================= -->
  <link name="mycar_frame" />
  
  <joint name="mycar_joint" type="fixed">
    <parent link="rail_base" />
    <child link="mycar_frame" />
    <origin xyz="{mycar_x} {mycar_y} {mycar_z}" rpy="{roll} {pitch} {yaw}" />
  </joint>
  
  <xacro:include filename="$(find railway_with_fasteren_2)/urdf/models/mycar/mycar.urdf" />
"""
    
    GANTRY_TEMPLATE = """  <!-- ================= 龙门架模块 ================= -->
  <link name="gantry_frame" />
  
  <joint name="gantry_joint" type="fixed">
    <parent link="rail_base" />
    <child link="gantry_frame" />
    <origin xyz="{gantry_x} {gantry_y} {gantry_z}" rpy="{gantry_roll} {gantry_pitch} {gantry_yaw}" />
  </joint>
  
  <xacro:include filename="$(find railway_with_fasteren_2)/urdf/models/gantry/gantry.urdf" />
"""
    
    def __init__(self):
        """初始化配置生成器"""
        # 默认值
        self.rail_length = 20.0
        self.rail_width = 1.0
        self.rail_height = 0.2
        self.rail_x = 0.0
        self.rail_y = 0.0
        self.rail_z = 0.0
        
        # 小车
        self.mycar_x = 1.0
        self.mycar_y = 0.62
        self.mycar_z = 0.1
        self.mycar_roll = 0.0
        self.mycar_pitch = 0.0
        self.mycar_yaw = 1.5708
        
        # 龙门架
        self.gantry_x = 8.0
        self.gantry_y = 0.0
        self.gantry_z = 0.2
        self.gantry_roll = 0.0
        self.gantry_pitch = 0.0
        self.gantry_yaw = 0.0
    
    def set_rail(self, length: float, width: float, height: float,
                x: float = 0.0, y: float = 0.0, z: float = 0.0):
        """设置轨道参数"""
        self.rail_length = length
        self.rail_width = width
        self.rail_height = height
        self.rail_x = x
        self.rail_y = y
        self.rail_z = z
    
    def set_mycar(self, x: float, y: float, z: float,
                  roll: float = 0.0, pitch: float = 0.0, yaw: float = 1.5708):
        """设置小车位置"""
        self.mycar_x = x
        self.mycar_y = y
        self.mycar_z = z
        self.mycar_roll = roll
        self.mycar_pitch = pitch
        self.mycar_yaw = yaw
    
    def set_gantry(self, x: float, y: float, z: float,
                   roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0):
        """设置龙门架位置"""
        self.gantry_x = x
        self.gantry_y = y
        self.gantry_z = z
        self.gantry_roll = roll
        self.gantry_pitch = pitch
        self.gantry_yaw = yaw
    
    def calculate_distance(self) -> float:
        """计算小车与龙门架之间的距离"""
        dx = self.gantry_x - self.mycar_x
        dy = self.gantry_y - self.mycar_y
        dz = self.gantry_z - self.mycar_z
        return math.sqrt(dx**2 + dy**2 + dz**2)
    
    def generate_config(self) -> str:
        """生成URDF配置"""
        rail_config = self.RAIL_BASE_TEMPLATE.format(
            length=self.rail_length,
            width=self.rail_width,
            height=self.rail_height,
            rail_x=self.rail_x,
            rail_y=self.rail_y,
            rail_z=self.rail_z
        )
        
        mycar_config = self.MYCAR_TEMPLATE.format(
            mycar_x=self.mycar_x,
            mycar_y=self.mycar_y,
            mycar_z=self.mycar_z,
            roll=self.mycar_roll,
            pitch=self.mycar_pitch,
            yaw=self.mycar_yaw
        )
        
        gantry_config = self.GANTRY_TEMPLATE.format(
            gantry_x=self.gantry_x,
            gantry_y=self.gantry_y,
            gantry_z=self.gantry_z,
            gantry_roll=self.gantry_roll,
            gantry_pitch=self.gantry_pitch,
            gantry_yaw=self.gantry_yaw
        )
        
        return rail_config + mycar_config + gantry_config
    
    def print_info(self):
        """打印配置信息"""
        print("\n" + "="*60)
        print("位置配置信息")
        print("="*60)
        
        print("\n【轨道基础】")
        print(f"  尺寸: {self.rail_length}m × {self.rail_width}m × {self.rail_height}m")
        print(f"  位置: X={self.rail_x}, Y={self.rail_y}, Z={self.rail_z}")
        
        print("\n【小车】")
        print(f"  位置: X={self.mycar_x}, Y={self.mycar_y}, Z={self.mycar_z}")
        print(f"  旋转: Roll={self.mycar_roll:.4f}, Pitch={self.mycar_pitch:.4f}, Yaw={self.mycar_yaw:.4f}")
        print(f"  旋转(度): Roll={math.degrees(self.mycar_roll):.1f}°, Pitch={math.degrees(self.mycar_pitch):.1f}°, Yaw={math.degrees(self.mycar_yaw):.1f}°")
        
        print("\n【龙门架】")
        print(f"  位置: X={self.gantry_x}, Y={self.gantry_y}, Z={self.gantry_z}")
        print(f"  旋转: Roll={self.gantry_roll:.4f}, Pitch={self.gantry_pitch:.4f}, Yaw={self.gantry_yaw:.4f}")
        
        print("\n【相对关系】")
        print(f"  小车到龙门架的距离: {self.calculate_distance():.2f}m")
        print(f"  X轴分离: {self.gantry_x - self.mycar_x:.2f}m")
        print(f"  Y轴分离: {self.gantry_y - self.mycar_y:.2f}m")
        print(f"  Z轴分离: {self.gantry_z - self.mycar_z:.2f}m")
        print("="*60 + "\n")


def create_scenario(name: str, gen: PositionConfigGenerator):
    """创建预定义场景"""
    
    if name == "default":
        # 默认配置
        gen.set_mycar(1, 0.62, 0.1, yaw=1.5708)
        gen.set_gantry(8, 0, 0.2)
    
    elif name == "close":
        # 小车接近龙门架
        gen.set_mycar(7.7, 0, 0.2, yaw=0)
        gen.set_gantry(8, 0, 0.2)
    
    elif name == "aligned":
        # 小车与龙门架对齐
        gen.set_mycar(8, 0, 0.2, yaw=0)
        gen.set_gantry(8, 0, 0.2)
    
    elif name == "vertical":
        # 小车在龙门架下方
        gen.set_mycar(8, 0.62, -0.5, yaw=1.5708)
        gen.set_gantry(8, 0, 0.2)
    
    elif name == "parallel":
        # 小车与龙门架并排
        gen.set_mycar(8, -0.5, 0.1, yaw=0)
        gen.set_gantry(8, 0.5, 0.2)
    
    elif name == "series":
        # 多个小车（需要额外处理）
        print("Warning: 'series' 场景需要修改URDF结构，请手动编辑。")


def main():
    """主程序"""
    parser = argparse.ArgumentParser(
        description="位置关系配置生成工具",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
使用示例:

  # 查看默认配置
  python3 generate_position_config.py --info

  # 生成"小车接近龙门架"场景
  python3 generate_position_config.py --scenario close --info

  # 自定义配置: 小车在X=5, Y=0, Z=0.2
  python3 generate_position_config.py --mycar-x 5 --mycar-y 0 --mycar-z 0.2 --info

  # 生成配置文件
  python3 generate_position_config.py --scenario default --output config.urdf

  # 设置轨道长度为30m，小车初始位置X=2
  python3 generate_position_config.py --rail-length 30 --mycar-x 2 --info

预定义场景:
  default   - 默认: 小车领先龙门架
  close     - 小车接近龙门架(0.3m间隙)
  aligned   - 小车与龙门架水平对齐
  vertical  - 小车在龙门架下方
  parallel  - 小车与龙门架并排
        """
    )
    
    # 轨道参数
    parser.add_argument('--rail-length', type=float, default=20.0, help='轨道长度(m)')
    parser.add_argument('--rail-width', type=float, default=1.0, help='轨道宽度(m)')
    parser.add_argument('--rail-height', type=float, default=0.2, help='轨道高度(m)')
    
    # 小车参数
    parser.add_argument('--mycar-x', type=float, help='小车X位置(m)')
    parser.add_argument('--mycar-y', type=float, help='小车Y位置(m)')
    parser.add_argument('--mycar-z', type=float, help='小车Z位置(m)')
    parser.add_argument('--mycar-yaw', type=float, help='小车Yaw旋转(弧度)')
    
    # 龙门架参数
    parser.add_argument('--gantry-x', type=float, help='龙门架X位置(m)')
    parser.add_argument('--gantry-y', type=float, help='龙门架Y位置(m)')
    parser.add_argument('--gantry-z', type=float, help='龙门架Z位置(m)')
    
    # 场景
    parser.add_argument('--scenario', choices=['default', 'close', 'aligned', 'vertical', 'parallel', 'series'],
                       help='使用预定义场景')
    
    # 输出
    parser.add_argument('--info', action='store_true', help='显示配置信息')
    parser.add_argument('--output', help='输出配置到文件(YAML格式)')
    parser.add_argument('--distance', action='store_true', help='计算小车到龙门架的距离')
    
    args = parser.parse_args()
    
    # 创建生成器
    gen = PositionConfigGenerator()
    
    # 设置轨道
    gen.set_rail(args.rail_length, args.rail_width, args.rail_height)
    
    # 应用场景
    if args.scenario:
        create_scenario(args.scenario, gen)
    
    # 覆盖单个参数
    if args.mycar_x is not None:
        gen.mycar_x = args.mycar_x
    if args.mycar_y is not None:
        gen.mycar_y = args.mycar_y
    if args.mycar_z is not None:
        gen.mycar_z = args.mycar_z
    if args.mycar_yaw is not None:
        gen.mycar_yaw = args.mycar_yaw
    
    if args.gantry_x is not None:
        gen.gantry_x = args.gantry_x
    if args.gantry_y is not None:
        gen.gantry_y = args.gantry_y
    if args.gantry_z is not None:
        gen.gantry_z = args.gantry_z
    
    # 显示信息
    if args.info:
        gen.print_info()
    
    # 计算距离
    if args.distance:
        dist = gen.calculate_distance()
        print(f"小车到龙门架的距离: {dist:.3f}m")
    
    # 输出配置
    if args.output:
        config = gen.generate_config()
        with open(args.output, 'w') as f:
            f.write(config)
        print(f"配置已保存到: {args.output}")
    elif not args.info and not args.distance:
        # 默认显示配置信息
        gen.print_info()


if __name__ == '__main__':
    main()
