#!/bin/bash

echo "🛑 Emergency ROS2 shutdown initiated..."

# Kill the main launch process first
echo "🔪 Killing ros2 launch processes..."
pkill -f "ros2 launch" -TERM
sleep 1

# Force kill gscam nodes (they don't respond to SIGTERM well)
echo "🔪 Force killing gscam nodes..."
pkill -f gscam_node -KILL

# Kill republish nodes
echo "🔪 Killing image transport republish nodes..."
pkill -f republish -KILL

# Kill matplotlib plotter processes
echo "🔪 Killing matplotlib plotter processes..."
pkill -9 -f matplotlib_plotter.py
pkill -9 -f "python.*matplotlib"

# Kill any remaining ROS2 nodes
echo "🔪 Cleaning up remaining ROS2 processes..."
pkill -f "batman_interface" -KILL
pkill -f "joy_node" -KILL
pkill -f "rviz2" -KILL
pkill -f "image_processor" -KILL
pkill -f "mavros" -KILL
pkill -f "rosbag2" -KILL
pkill -f "robot_localization/ekf_node" -TERM
pkill -f "robot_localization/ekf_node" -KILL

# Clean up any zombie processes
echo "🧹 Cleaning up zombie processes..."
killall -9 gscam_node 2>/dev/null || true
killall -9 python3 2>/dev/null || true

# Verify matplotlib processes are gone
remaining=$(pgrep -f matplotlib_plotter.py | wc -l)
if [ $remaining -gt 0 ]; then
    echo "⚠️  Warning: $remaining matplotlib process(es) still running, force killing..."
    pkill -9 -f matplotlib_plotter.py
    sleep 1
fi

# Show status
echo ""
echo "📊 Process cleanup summary:"
echo "  - ROS2 launch processes: $(pgrep -f 'ros2 launch' | wc -l) remaining"
echo "  - GSCam nodes: $(pgrep -f gscam_node | wc -l) remaining"
echo "  - Matplotlib plotters: $(pgrep -f matplotlib_plotter.py | wc -l) remaining"
echo "  - RViz2: $(pgrep -f rviz2 | wc -l) remaining"
echo "  - Batman interface: $(pgrep -f batman_interface | wc -l) remaining"
echo "  - Joy nodes: $(pgrep -f joy_node | wc -l) remaining"
echo "  - MAVROS nodes: $(pgrep -f mavros | wc -l) remaining"
echo "  - Rosbag2 recorders: $(pgrep -f rosbag2 | wc -l) remaining"
echo "  - EKF nodes: $(pgrep -f 'robot_localization/ekf_node' | wc -l) remaining"
echo ""

echo "✅ Shutdown complete! Terminal should be responsive now."
