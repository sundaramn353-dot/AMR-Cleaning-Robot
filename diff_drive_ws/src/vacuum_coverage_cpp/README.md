# Vacuum Coverage C++

This package provides a ROS 2 C++ node that intercepts standard RViz "2D Goal Poses" and converts them into Boustrophedon (zigzag) coverage paths using the Fields2Cover library. The generated path is then sent to Nav2's `FollowWaypoints` action server to be executed by your vacuum cleaning robot.

## Build Instructions

If you are setting this up from scratch, you would normally create the package like this:
`ros2 pkg create --build-type ament_cmake vacuum_coverage_cpp`
*(Note: Because the CMakeLists.txt and package.xml are already provided, you do not need to run the above command!)*

To build the package alongside your existing workspace:
```bash
cd ~/Desktop/KKR_TASK/diff_drive_ws
colcon build --packages-select vacuum_coverage_cpp
source install/setup.bash
```

## Running the Coverage Interceptor

1. First, launch your robot, Gazebo, and Nav2 stack as you normally would (e.g. `ros2 launch robot_bringup robot_bringeup.launch.py` and `ros2 launch robot_navigation navigation.launch.py`).
2. Then, in a new terminal, launch the interceptor node:
```bash
ros2 launch vacuum_coverage_cpp coverage_interceptor.launch.py
```

## How to Test

1. Ensure the interceptor node is running.
2. Open RViz and ensure the **Path** display is active and subscribed to the topic `/coverage_path`.
3. Click the **2D Goal Pose** button in the top toolbar of RViz.
4. Click anywhere on the map.
5. The interceptor will catch the goal, compute a 3x3m zigzag path using Fields2Cover, and send it to Nav2. You will see the zigzag path appear in RViz, and the robot will start following it!

## Configuration

You can change the coverage zone size on the fly using standard ROS 2 parameter tools. For example, to change the coverage area to 5m x 5m:

```bash
ros2 param set /coverage_goal_interceptor zone_width 5.0
ros2 param set /coverage_goal_interceptor zone_height 5.0
```
