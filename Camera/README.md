
# Camera-Based Object Detection and Distance Estimation

## 1. Overview

This module implements camera-based object detection, camera calibration, and distance estimation for the Autonomous Dual Quadcopter System.

It uses OpenCV for image processing, YOLOv8 for object detection, and stereo-camera triangulation for estimating the 3D position of detected objects.

## 2. Implementations

### 2.1 Basic Distance Calculation
Estimates the 3D position of an object using two camera views and triangulation.

### 2.2 YOLOv8 Camera Detection
Uses a webcam and YOLOv8 to detect people in real time.

### 2.3 Camera Calibration
Uses checkerboard images to calculate camera intrinsic and distortion parameters.

### 2.4 Stereo Camera Distance Estimation
Detects objects in two images and estimates their 3D position using camera parameters.

### 2.5 Updated Stereo Distance Estimation
Provides an updated implementation with configurable camera positions, detection settings, and improved detection-result handling.

## 3. Directory Structure

- scripts/: Python implementations.
- models/: YOLO model weights, if required.
- requirements.txt: Python dependencies.

## 4. Dependencies

- Python 3
- NumPy
- OpenCV
- SciPy
- Ultralytics YOLO

## 5. Installation

Install dependencies using:

pip install -r requirements.txt

## 6. Execution

Run individual scripts using Python 3.

Example:

python scripts/02_camera_detection_yolo.py

## 7. Configuration

Before execution, configure:
- Camera index and connection.
- Camera calibration images and checkerboard dimensions.
- Camera intrinsic and extrinsic parameters.
- Image paths.
- YOLO model weights and detection settings.
