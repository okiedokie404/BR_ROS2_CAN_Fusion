#!/bin/bash
# Quick build script for can_fusion_odom package

set -e

echo "==================================="
echo "Building can_fusion_odom package"
echo "==================================="

# Check if we're in a ROS2 workspace
if [ ! -f "../../install/setup.bash" ]; then
    echo "Error: Not in a ROS2 workspace src directory"
    echo "Expected structure: ~/ros2_ws/src/can_fusion_odom"
    echo ""
    echo "To setup:"
    echo "  mkdir -p ~/ros2_ws/src"
    echo "  cd ~/ros2_ws/src"
    echo "  cp -r /path/to/can_fusion_odom ."
    echo "  cd ~/ros2_ws"
    echo "  ./src/can_fusion_odom/build.sh"
    exit 1
fi

cd ../..

echo ""
echo "Building can_fusion_odom package..."
colcon build --packages-select can_fusion_odom

echo ""
echo "==================================="
echo "Build complete!"
echo "==================================="
echo ""
echo "Source the workspace:"
echo "  source install/setup.bash"
echo ""
echo "Before running, set up CAN interface:"
echo "  sudo ip link set can0 type can bitrate 500000 sample-point 0.8"
echo "  sudo ip link set can0 up"
echo ""
echo "Run the node:"
echo "  ros2 launch can_fusion_odom can_fusion_odom.launch.py"
echo ""
echo "Or run directly:"
echo "  ros2 run can_fusion_odom can_fusion_odom_node"
echo ""
echo "Check topics:"
echo "  ros2 topic list"
echo "  ros2 topic echo /pose"
echo "  ros2 topic echo /odom_raw"
echo ""
