#!/usr/bin/env python3
"""
Test Coverage Algorithm

A standalone Python script to test the fields2cover boustrophedon algorithm.
It defines a 5x4m rectangular room, generates a coverage path for a 0.35m 
brush, prints the waypoints, and plots the result using matplotlib.

Run with: python3 test_coverage_algorithm.py
"""

import math
try:
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon as PlotPolygon
except ImportError:
    print("WARNING: matplotlib is required for visualization.")
    plt = None

try:
    import fields2cover as f2c
except ImportError:
    print("ERROR: fields2cover is not installed. Please install it to run this test.")
    exit(1)


def test_algorithm():
    print("Starting Boustrophedon Coverage Test...")
    
    # 1. Define Room Polygon (5m x 4m)
    # Origin (0,0) to (5,4)
    boundary_coords = [(0.0, 0.0), (5.0, 0.0), (5.0, 4.0), (0.0, 4.0), (0.0, 0.0)]
    
    poly = f2c.F2CLinearRing()
    for x, y in boundary_coords:
        poly.addPoint(x, y)
        
    f2c_poly = f2c.F2CPolygon()
    f2c_poly.addRing(poly)
    
    cells = f2c.F2CCells()
    cells.addGeometry(f2c_poly)
    
    print("Room defined: 5m x 4m rectangle.")
    
    # 2. Setup robot parameters
    robot_width = 0.35
    robot = f2c.Robot(robot_width, robot_width)
    print(f"Robot width set to: {robot_width}m")
    
    # 3. Generate Swaths (BruteForce)
    # Using angle pi/2 (vertical sweeps) or 0 (horizontal sweeps)
    # Let's try 0.0 for horizontal sweeps (along the 5m side)
    sg = f2c.SG_BruteForce()
    swaths = sg.generateSwaths(0.0, robot.op_width, cells.getGeometry(0))
    print(f"Generated {swaths.size()} swaths.")
    
    # 4. Route Planning (Boustrophedon)
    rp = f2c.RP_Boustrophedon()
    route = rp.genRoute(swaths)
    
    # 5. Extract Waypoints
    x_coords = []
    y_coords = []
    
    print("\nGenerated Waypoints:")
    print("--------------------")
    for i in range(route.size()):
        swath = route.getSwath(i)
        path = swath.getPath()
        for j in range(path.size()):
            pt = path.getPoint(j)
            x, y = pt.getX(), pt.getY()
            x_coords.append(x)
            y_coords.append(y)
            print(f"Waypoint {len(x_coords)}: (x={x:.3f}, y={y:.3f})")

    # 6. Visualization
    if plt:
        print("\nPlotting results...")
        fig, ax = plt.subplots(figsize=(8, 6))
        
        # Plot room boundary
        room_poly = PlotPolygon(boundary_coords, closed=True, edgecolor='blue', facecolor='lightblue', alpha=0.3, label='Room')
        ax.add_patch(room_poly)
        
        # Plot path
        ax.plot(x_coords, y_coords, color='red', marker='o', markersize=3, linestyle='-', linewidth=1.5, label='Coverage Path')
        
        # Plot start and end points
        if x_coords:
            ax.plot(x_coords[0], y_coords[0], color='green', marker='s', markersize=8, label='Start')
            ax.plot(x_coords[-1], y_coords[-1], color='black', marker='X', markersize=8, label='End')
            
        ax.set_title("Boustrophedon Coverage Path")
        ax.set_xlabel("X (meters)")
        ax.set_ylabel("Y (meters)")
        ax.set_aspect('equal')
        ax.grid(True)
        ax.legend()
        plt.show()

if __name__ == "__main__":
    test_algorithm()
