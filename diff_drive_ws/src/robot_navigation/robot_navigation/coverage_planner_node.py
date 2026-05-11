#!/usr/bin/env python3
"""
Coverage Planner Node

This node uses fields2cover to generate a boustrophedon path for a vacuum robot
based on a given room polygon. It then sends the generated waypoints to Nav2
using the nav2_simple_commander API.

Subscribes:
    - /room_goal (geometry_msgs/msg/Polygon): The boundary of the room to cover.
Publishes:
    - /coverage_path (nav_msgs/msg/Path): The generated coverage path for visualization.
    - /cleaning_status (std_msgs/msg/String): Current status of the robot ("IDLE", "NAVIGATING_TO_ROOM", "COVERING", "DONE").
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Polygon, PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import String

from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

try:
    import fields2cover as f2c
except ImportError:
    # Print a warning if fields2cover is not available, but don't crash immediately 
    # to allow the node structure to be inspected if needed.
    print("WARNING: fields2cover is not installed. Please install it to use this node.")
    f2c = None


class CoveragePlannerNode(Node):
    def __init__(self):
        super().__init__('coverage_planner_node')
        
        self.get_logger().info("Coverage Planner Node started.")
        
        # Publishers and Subscribers
        self.room_goal_sub = self.create_subscription(
            Polygon,
            '/room_goal',
            self.room_goal_callback,
            10
        )
        
        self.path_pub = self.create_publisher(Path, '/coverage_path', 10)
        self.status_pub = self.create_publisher(String, '/cleaning_status', 10)
        
        # Initialize Nav2 Simple Commander
        self.navigator = BasicNavigator()
        
        # Set initial status
        self.set_status("IDLE")

        # Robot parameters
        self.robot_width = 0.35  # Vacuum brush width in meters
        
        # Wait for Nav2
        self.get_logger().info("Waiting for Nav2 to become active...")
        # Note: navigator.waitUntilNav2Active() blocks, so doing it here means it will block startup.
        # But for this implementation, we assume Nav2 is brought up with or before this node.
        self.navigator.waitUntilNav2Active(localizer='amcl')
        self.get_logger().info("Nav2 is active! Ready to receive room goals.")

    def set_status(self, status_str):
        """Update and publish current cleaning status."""
        msg = String()
        msg.data = status_str
        self.status_pub.publish(msg)
        self.get_logger().info(f"Status changed to: {status_str}")

    def room_goal_callback(self, msg):
        """Callback when a new room polygon is received."""
        if not f2c:
            self.get_logger().error("fields2cover not installed. Cannot plan coverage.")
            return

        self.get_logger().info("Received new room goal. Starting coverage planning...")
        self.set_status("COVERING")
        
        try:
            # 1. Convert geometry_msgs/Polygon to fields2cover format
            poly = f2c.F2CLinearRing()
            for point in msg.points:
                poly.addPoint(point.x, point.y)
            
            # Close the polygon if not already closed
            if msg.points:
                first_pt = msg.points[0]
                last_pt = msg.points[-1]
                if first_pt.x != last_pt.x or first_pt.y != last_pt.y:
                    poly.addPoint(first_pt.x, first_pt.y)
                    
            f2c_poly = f2c.F2CPolygon()
            f2c_poly.addRing(poly)
            
            cells = f2c.F2CCells()
            cells.addGeometry(f2c_poly)
            
            # 2. Setup robot parameters
            robot = f2c.Robot(self.robot_width, self.robot_width)
            
            # 3. Generate Swaths (BruteForce)
            sg = f2c.SG_BruteForce()
            swaths = sg.generateSwaths(math.pi / 2.0, robot.op_width, cells.getGeometry(0))
            
            # 4. Route Planning (Boustrophedon)
            rp = f2c.RP_Boustrophedon()
            route = rp.genRoute(swaths)
            
            # 5. Extract Waypoints
            poses = []
            
            path_msg = Path()
            path_msg.header.frame_id = 'map'
            path_msg.header.stamp = self.get_clock().now().to_msg()
            
            for i in range(route.size()):
                swath = route.getSwath(i)
                path = swath.getPath()
                for j in range(path.size()):
                    pt = path.getPoint(j)
                    
                    pose = PoseStamped()
                    pose.header.frame_id = 'map'
                    pose.header.stamp = self.get_clock().now().to_msg()
                    
                    pose.pose.position.x = pt.getX()
                    pose.pose.position.y = pt.getY()
                    pose.pose.position.z = 0.0
                    
                    # For simplicity, keep orientation pointing in +x, or we could calculate heading.
                    # Boustrophedon paths are lines, so heading could be derived from consecutive points,
                    # but nav2 waypoint follower mostly cares about positions unless explicitly configured.
                    pose.pose.orientation.w = 1.0 
                    
                    poses.append(pose)
            
            self.get_logger().info(f"Generated {len(poses)} waypoints for coverage.")
            
            if len(poses) == 0:
                self.get_logger().warn("Coverage path generated 0 waypoints!")
                self.set_status("IDLE")
                return

            # Publish the path for RViz
            path_msg.poses = poses
            self.path_pub.publish(path_msg)
            
            # 6. Execute Path via Nav2 Waypoint Follower
            self.get_logger().info("Sending waypoints to Nav2...")
            self.navigator.followWaypoints(poses)
            
            # A background timer to check the status of the navigator
            self.timer = self.create_timer(1.0, self.check_navigation_status)

        except Exception as e:
            self.get_logger().error(f"Error during coverage planning: {str(e)}")
            self.set_status("IDLE")

    def check_navigation_status(self):
        """Timer callback to monitor waypoint following status."""
        if not self.navigator.isTaskComplete():
            # Still working
            feedback = self.navigator.getFeedback()
            if feedback:
                self.get_logger().info(
                    f"Executing waypoint {feedback.current_waypoint}/{len(self.navigator.getFeedback().current_waypoint) if hasattr(feedback, 'current_waypoint') else '?'}",
                    throttle_duration_sec=5.0
                )
        else:
            # Task finished
            result = self.navigator.getResult()
            if result == TaskResult.SUCCEEDED:
                self.get_logger().info('Coverage completed successfully!')
                self.set_status("DONE")
            elif result == TaskResult.CANCELED:
                self.get_logger().info('Coverage was canceled!')
                self.set_status("IDLE")
            elif result == TaskResult.FAILED:
                self.get_logger().error('Coverage failed!')
                self.set_status("IDLE")
            
            # Stop the timer since we're done
            self.timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = CoveragePlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard interrupt, shutting down.\n")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
