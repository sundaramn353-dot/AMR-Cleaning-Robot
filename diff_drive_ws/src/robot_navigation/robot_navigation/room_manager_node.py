#!/usr/bin/env python3
"""
Room Manager Node

This node stores a hardcoded dictionary of room definitions (boundaries).
It listens for an integer ID on the `/select_room` topic. When a valid
room ID is received, it publishes the corresponding room's polygon to 
`/room_goal` for the coverage planner to process. It also publishes a 
visualization marker to `/room_marker` to show the room bounds in RViz.

Subscribes:
    - /select_room (std_msgs/msg/Int32): The ID of the room to clean.
Publishes:
    - /room_goal (geometry_msgs/msg/Polygon): The boundary polygon of the selected room.
    - /room_marker (visualization_msgs/msg/Marker): An RViz marker showing the room boundary.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from geometry_msgs.msg import Polygon, Point32, Point
from visualization_msgs.msg import Marker


class RoomManagerNode(Node):
    def __init__(self):
        super().__init__('room_manager_node')
        
        self.get_logger().info("Room Manager Node started.")
        
        # Hardcoded room definitions
        # Format: { room_id: {"name": str, "boundary": [(x, y), ...]} }
        self.rooms = {
            1: {
                "name": "Room 1 (0,0 to 3,3)",
                "boundary": [(0.0, 0.0), (3.0, 0.0), (3.0, 3.0), (0.0, 3.0)]
            },
            2: {
                "name": "Room 2 (3,0 to 6,3)",
                "boundary": [(3.0, 0.0), (6.0, 0.0), (6.0, 3.0), (3.0, 3.0)]
            },
            3: {
                "name": "Room 3 (0,3 to 6,6)",
                "boundary": [(0.0, 3.0), (6.0, 3.0), (6.0, 6.0), (0.0, 6.0)]
            }
        }
        
        self.get_logger().info(f"Loaded {len(self.rooms)} rooms.")
        
        # Publishers and Subscribers
        self.room_sub = self.create_subscription(
            Int32,
            '/select_room',
            self.select_room_callback,
            10
        )
        
        self.poly_pub = self.create_publisher(Polygon, '/room_goal', 10)
        self.marker_pub = self.create_publisher(Marker, '/room_marker', 10)

    def select_room_callback(self, msg):
        """Handle incoming room selection."""
        room_id = msg.data
        
        if room_id not in self.rooms:
            self.get_logger().error(f"Invalid room ID: {room_id}. Available IDs: {list(self.rooms.keys())}")
            return
            
        room = self.rooms[room_id]
        self.get_logger().info(f"Selected Room {room_id}: {room['name']}")
        
        self.publish_room_polygon(room['boundary'])
        self.publish_room_marker(room['boundary'], room_id)

    def publish_room_polygon(self, boundary_coords):
        """Publish the room boundary as a geometry_msgs/Polygon."""
        try:
            poly_msg = Polygon()
            for x, y in boundary_coords:
                pt = Point32()
                pt.x = float(x)
                pt.y = float(y)
                pt.z = 0.0
                poly_msg.points.append(pt)
                
            self.poly_pub.publish(poly_msg)
            self.get_logger().debug("Published room polygon to /room_goal")
        except Exception as e:
            self.get_logger().error(f"Failed to publish polygon: {str(e)}")

    def publish_room_marker(self, boundary_coords, room_id):
        """Publish the room boundary as a visualization_msgs/Marker for RViz."""
        try:
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "rooms"
            marker.id = room_id
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            
            # Line width
            marker.scale.x = 0.05
            
            # Color (Cyan)
            marker.color.r = 0.0
            marker.color.g = 1.0
            marker.color.b = 1.0
            marker.color.a = 1.0
            
            # Add points to LINE_STRIP, close the loop by adding the first point at the end
            for x, y in boundary_coords:
                pt = Point()
                pt.x = float(x)
                pt.y = float(y)
                pt.z = 0.0
                marker.points.append(pt)
                
            if boundary_coords:
                first_pt = Point()
                first_pt.x = float(boundary_coords[0][0])
                first_pt.y = float(boundary_coords[0][1])
                first_pt.z = 0.0
                marker.points.append(first_pt)
                
            self.marker_pub.publish(marker)
            self.get_logger().debug("Published room marker to /room_marker")
        except Exception as e:
            self.get_logger().error(f"Failed to publish marker: {str(e)}")


def main(args=None):
    rclpy.init(args=args)
    node = RoomManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard interrupt, shutting down.\n")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
