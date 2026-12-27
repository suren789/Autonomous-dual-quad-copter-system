
# Area Processing and Coverage Path Planning

## 1. Overview

This module implements area processing and coverage path planning for the Autonomous Dual Quadcopter System.

It processes geographical boundary information from KML files, converts GPS coordinates into a local Cartesian coordinate system, generates polygon-based coverage paths, and integrates the generated paths with ArduPilot through ROS/MAVROS.

## 2. Implementations

### 2.1 KML Processing and Coordinate Conversion

Extracts geographical coordinates from KML files and converts them into local X-Y coordinates in meters.

### 2.2 Manual Polygon Coverage Planning

Generates a snake-fill coverage path using manually defined polygon coordinates and visualises the trajectory.

### 2.3 KML-Based Polygon Visualization

Reads a KML file, converts its geographical coordinates into local coordinates, and generates a snake-fill coverage path.

### 2.4 ArduPilot Integration with Manual Polygon

Generates coverage waypoints from manually entered polygon coordinates and executes the trajectory using ROS/MAVROS.

### 2.5 ArduPilot Integration with KML Input

Processes a KML-defined area, generates coverage waypoints and interfaces with ArduPilot for path execution.

## 3. Directory Structure

- scripts/: Python implementations.
- requirements.txt: Python dependencies.

## 4. Dependencies

- Python 3
- Shapely
- Matplotlib
- ROS
- MAVROS
- ArduPilot

## 5. Execution

Individual scripts can be executed using Python 3.

ROS/MAVROS-based implementations must be run within a correctly configured ROS environment with a connected flight controller or SITL instance.

## 6. Notes

The KML input file path and simulation or hardware connection settings must be configured before execution.

Real-flight operation requires appropriate testing, geofence configuration, and safety checks.
