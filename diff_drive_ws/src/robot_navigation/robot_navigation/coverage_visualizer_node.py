#!/usr/bin/env python3
"""
Coverage Visualizer Node

This node tracks the robot's movement via the `/odom` topic and updates a 
virtual occupancy grid showing the cleaned areas. It publishes this grid 
to the `/cleaned_cells` topic. It also listens to `/coverage_path` to 
reset the cleaned area when a new path is generated.

Subscribes:
    - /odom (nav_msgs/msg/Odometry): Robot's odometry to track position.
    - /coverage_path (nav_msgs/msg/Path): The generated path, used here to reset the map.
Publishes:
    - /cleaned_cells (nav_msgs/msg/OccupancyGrid): Grid showing cleaned areas.
"""

import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from std_msgs.msg import Header


class CoverageVisualizerNode(Node):
    def __init__(self):
        super().__init__('coverage_visualizer_node')
        
        self.get_logger().info("Coverage Visualizer Node started.")
        
        # Grid parameters
        self.resolution = 0.1  # 0.1m per cell
        self.width = 200       # 200 cells = 20m
        self.height = 200      # 200 cells = 20m
        self.origin_x = -10.0  # Center the grid
        self.origin_y = -10.0
        
        # Cleaning brush radius
        self.brush_radius = 0.35 / 2.0  # 0.35m width from the coverage planner
        
        # Grid data: 100 = cleaned, 0 = uncleaned, -1 = unknown
        # Start all uncleaned (0)
        self.grid_data = [0] * (self.width * self.height)
        
        # Publishers and Subscribers
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )
        
        self.path_sub = self.create_subscription(
            Path,
            '/coverage_path',
            self.path_callback,
            10
        )
        
        self.grid_pub = self.create_publisher(OccupancyGrid, '/cleaned_cells', 10)
        
        # Timer to publish grid periodically instead of on every odom message
        self.create_timer(1.0, self.publish_grid)

    def path_callback(self, msg):
        """Reset the grid when a new coverage path is published."""
        self.get_logger().info("New coverage path received. Resetting cleaned cells.")
        self.grid_data = [0] * (self.width * self.height)
        self.publish_grid()

    def odom_callback(self, msg):
        """Update the grid based on the robot's current position."""
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        
        # Mark cells within brush radius as cleaned
        # Calculate bounding box in grid coordinates
        min_x = x - self.brush_radius
        max_x = x + self.brush_radius
        min_y = y - self.brush_radius
        max_y = y + self.brush_radius
        
        min_col = int(math.floor((min_x - self.origin_x) / self.resolution))
        max_col = int(math.ceil((max_x - self.origin_x) / self.resolution))
        min_row = int(math.floor((min_y - self.origin_y) / self.resolution))
        max_row = int(math.ceil((max_y - self.origin_y) / self.resolution))
        
        # Iterate over bounding box and mark cells
        for row in range(min_row, max_row + 1):
            for col in range(min_col, max_col + 1):
                # Check grid bounds
                if 0 <= row < self.height and 0 <= col < self.width:
                    # Cell center coordinates
                    cell_x = self.origin_x + (col + 0.5) * self.resolution
                    cell_y = self.origin_y + (row + 0.5) * self.resolution
                    
                    # Distance from robot center to cell center
                    dist = math.sqrt((x - cell_x)**2 + (y - cell_y)**2)
                    
                    # If within brush radius, mark as cleaned (100)
                    if dist <= self.brush_radius:
                        idx = row * self.width + col
                        self.grid_data[idx] = 100

    def publish_grid(self):
        """Publish the occupancy grid to /cleaned_cells."""
        try:
            grid_msg = OccupancyGrid()
            
            grid_msg.header = Header()
            grid_msg.header.stamp = self.get_clock().now().to_msg()
            grid_msg.header.frame_id = "map"
            
            grid_msg.info.resolution = self.resolution
            grid_msg.info.width = self.width
            grid_msg.info.height = self.height
            grid_msg.info.origin.position.x = self.origin_x
            grid_msg.info.origin.position.y = self.origin_y
            grid_msg.info.origin.position.z = 0.0
            grid_msg.info.origin.orientation.w = 1.0
            
            grid_msg.data = self.grid_data
            
            self.grid_pub.publish(grid_msg)
            
        except Exception as e:
            self.get_logger().error(f"Failed to publish cleaned cells grid: {str(e)}")


def main(args=None):
    rclpy.init(args=args)
    node = CoverageVisualizerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard interrupt, shutting down.\n")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
