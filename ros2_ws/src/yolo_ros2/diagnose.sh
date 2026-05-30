#!/bin/bash
# 快速诊断深度图的格式问题

echo ""
echo "==============================================="
echo "🔍 深度图格式诊断"
echo "==============================================="
echo ""

echo "1️⃣  查看深度话题信息:"
echo "---"
ros2 topic info /camera_sensor/depth/image_raw --verbose 2>/dev/null || echo "❌ 找不到话题"
echo ""

echo "2️⃣  查看深度图编码格式和分辨率:"
echo "---"
timeout 2 ros2 topic echo /camera_sensor/depth/image_raw 2>/dev/null | head -20 || echo "❌ 无数据"
echo ""

echo "3️⃣  查看相机信息:"
echo "---"
timeout 1 ros2 topic echo /camera_sensor/camera_info 2>/dev/null | head -30 || echo "❌ 找不到话题"
echo ""

echo "4️⃣  列出所有相机相关话题:"
echo "---"
ros2 topic list | grep -E "camera|depth|image" || echo "❌ 找不到相关话题"
echo ""

echo "==============================================="
echo "💡 诊断建议:"
echo "  如果第1步显示话题存在但第2步无数据:"
echo "    → 1. 检查深度传感器是否启动"
echo "    → 2. 检查话题发布频率"
echo "    → 3. 查看原始编码格式 (encoding 字段)"
echo ""
echo "  如果第3步显示焦距为0:"
echo "    → 相机标定参数错误或未加载"
echo ""
echo "  如果第4步无任何话题:"
echo "    → 检查相机驱动是否启动"
echo "==============================================="
echo ""
