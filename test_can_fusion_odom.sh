#!/bin/bash
# Test script for CAN Fusion Odometry ROS2 node

echo "==================================="
echo "CAN Fusion Odometry Test Script"
echo "==================================="
echo ""

# Check if ROS2 is sourced
if ! command -v ros2 &> /dev/null; then
    echo "Error: ROS2 not found. Please source your workspace:"
    echo "  source ~/ros2_ws/install/setup.bash"
    exit 1
fi

echo "1. Checking CAN interface..."
if ip link show can0 &> /dev/null; then
    echo "   ✓ can0 interface exists"

    # Check if can0 is up
    if ip link show can0 | grep -q "UP"; then
        echo "   ✓ can0 is UP"
    else
        echo "   ✗ can0 is DOWN"
        echo ""
        echo "   Bring it up with:"
        echo "   sudo ip link set can0 type can bitrate 500000 sample-point 0.8"
        echo "   sudo ip link set can0 up"
        exit 1
    fi
else
    echo "   ✗ can0 interface not found"
    echo ""
    echo "   Enable CAN in orangepi-config and reboot"
    exit 1
fi

echo ""
echo "2. Checking for CAN traffic (5 seconds)..."
timeout 5 candump can0 > /tmp/can_test.log 2>&1 &
CANDUMP_PID=$!
sleep 5
kill $CANDUMP_PID 2>/dev/null || true

if [ -s /tmp/can_test.log ]; then
    echo "   ✓ CAN traffic detected"
    echo "   Sample frames:"
    head -5 /tmp/can_test.log | sed 's/^/     /'
else
    echo "   ✗ No CAN traffic detected"
    echo ""
    echo "   Check:"
    echo "   - ESP32 is powered and running"
    echo "   - CAN bitrate matches (500000 or 1000000)"
    echo "   - CANH/CANL wiring is correct"
    echo "   - 120Ω termination resistors present"
fi

echo ""
echo "3. Checking if can_fusion_odom node is running..."
if ros2 node list 2>/dev/null | grep -q "can_fusion_odom"; then
    echo "   ✓ can_fusion_odom node is running"
else
    echo "   ✗ can_fusion_odom node not found"
    echo ""
    echo "   Start the node with:"
    echo "   ros2 launch can_fusion_odom can_fusion_odom.launch.py"
    exit 1
fi

echo ""
echo "4. Available topics:"
ros2 topic list | grep -E "/(pose|odom_raw|distance|imu)"

echo ""
echo "5. Checking data rate on /pose (5 seconds)..."
timeout 5 ros2 topic hz /pose 2>&1 | grep "average rate" || echo "   No data received"

echo ""
echo "6. Sample pose data (1 message):"
timeout 2 ros2 topic echo /pose --once 2>&1 || echo "   No data received"

echo ""
echo "==================================="
echo "Test complete!"
echo "==================================="
echo ""
echo "To monitor data continuously:"
echo "  ros2 topic echo /pose"
echo "  ros2 topic echo /odom_raw"
echo "  ros2 topic echo /distance"
echo ""
echo "Expected data rate: ~100 Hz (from ESP32)"
echo ""

# Cleanup
rm -f /tmp/can_test.log
