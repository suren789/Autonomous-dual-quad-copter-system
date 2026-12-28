
# Camera Module

## 1. Overview

The Camera module implements camera-based object detection, image acquisition, camera calibration, and distance estimation for the Autonomous Dual Quadcopter System.

It uses OpenCV for image processing, YOLOv8 for human detection, and geometric triangulation for estimating object positions.

The module contains two categories of implementations:

- Basic Camera Processing
- ROS-Based Camera Processing

## 2. Directory Structure

```text
Camera/
├── scripts/
│   ├── basic_camera/
│   │   ├── 01_distance_calculation_basic.py
│   │   ├── 02_camera_detection_yolo.py
│   │   ├── 03_camera_calibration.py
│   │   ├── 04_distance_estimation_stereo.py
│   │   └── 05_distance_estimation_stereo_updated.py
│   │
│   └── ros_nodes/
│       ├── 01_webcam_publisher.py
│       ├── 02_human_detector.py
│       ├── 03_human_gps_logger.py
│       ├── 04_distance_estimation_rotation.py
│       └── 05_rtsp_camera_publisher.py
│
├── models/
├── requirements.txt
└── README.md
```

## 3. Basic Camera Processing

### 3.1 Basic Distance Calculation
Estimates the 3D position of an object using camera geometry and triangulation.

### 3.2 YOLOv8 Camera Detection
Uses a webcam and YOLOv8 to detect people in real time.

### 3.3 Camera Calibration
Calculates camera intrinsic parameters and distortion coefficients using checkerboard images.

### 3.4 Stereo Distance Estimation
Estimates the 3D position of an object using two camera views and triangulation.

### 3.5 Updated Stereo Distance Estimation
Provides an updated implementation with configurable detection parameters and camera positions.

## 4. ROS-Based Camera Processing

### 4.1 Webcam Publisher
Captures video from a mobile camera stream and publishes images to a ROS topic.

### 4.2 Human Detection
Uses YOLOv8 to detect people from ROS camera images and publishes detection results and pixel coordinates.

### 4.3 Human GPS Logger
Associates human detection pixel coordinates with drone GPS positions and publishes the corresponding GPS information.

### 4.4 Distance Estimation Using Rotation Matrices
Uses camera geometry, drone orientation and triangulation to estimate the 3D position of a detected person.

### 4.5 RTSP Camera Publisher
Receives an RTSP camera stream and publishes video frames as ROS image messages.

## 5. Dependencies

### Python Libraries
- NumPy
- OpenCV
- SciPy
- Ultralytics YOLO

### ROS Dependencies
- rospy
- cv_bridge
- sensor_msgs
- std_msgs
- geometry_msgs
- tf

## 6. Installation

Install the Python dependencies:

```bash
pip install -r requirements.txt
```

ROS dependencies must be installed separately using the package manager for the selected ROS distribution.

## 7. Execution

### Basic Camera Scripts

Example:

```bash
python scripts/basic_camera/02_camera_detection_yolo.py
```

### ROS Nodes

First source the ROS environment:

```bash
source /opt/ros/noetic/setup.bash
```

Then execute a ROS node:

```bash
rosrun <your_package> <node_script.py>
```

Alternatively, use Python:

```bash
python3 scripts/ros_nodes/01_webcam_publisher.py
```

A running ROS master is required for ROS-based communication.

## 8. Configuration

Before running the programs, configure:

- Camera index or stream URL.
- Camera intrinsic and extrinsic parameters.
- Checkerboard dimensions and square size.
- Input image paths.
- YOLO model weights.
- ROS topic names.
- Camera positions and orientations.

## 9. Notes

- The models directory can store custom-trained YOLO weights.
- The default Ultralytics model weights may be downloaded automatically.
- ROS nodes require a correctly configured ROS environment.
- GStreamer support is required for the RTSP camera publisher.
- All camera calibration and geometric parameters should be verified against the actual hardware before use.

### RTSP Camera Setup (GStreamer)

The RTSP camera publisher uses OpenCV with GStreamer support to receive and process the camera stream.

**1. Install GStreamer on Ubuntu**

```bash
sudo apt update

sudo apt install gstreamer1.0-tools \
gstreamer1.0-plugins-base \
gstreamer1.0-plugins-good \
gstreamer1.0-plugins-bad \
gstreamer1.0-plugins-ugly \
gstreamer1.0-libav
```

**2. Verify OpenCV GStreamer support**

Run:

```bash
python3 -c "import cv2; print(cv2.getBuildInformation())"
```

Find the `GStreamer` section in the output. It should say:

```text
GStreamer: YES
```

**3. Important**

Installing GStreamer alone does not guarantee that OpenCV supports it. OpenCV must be built with GStreamer support enabled.

The RTSP publisher uses:

```python
cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
```

If GStreamer support is unavailable, the RTSP stream may not open.

### ROS and OpenCV Compatibility

The ROS camera nodes use `cv_bridge` to convert ROS image messages into OpenCV images.

- `rospy`, `cv_bridge`, `sensor_msgs`, `std_msgs`, `geometry_msgs`, and `tf` are ROS dependencies.
- Install ROS dependencies using the package manager for your ROS distribution.
- `cv_bridge` may depend on the system OpenCV installation.

**Important:** Avoid installing a separate pip version of OpenCV (`opencv-python`) into the same Python environment used by ROS without checking compatibility. It may conflict with the OpenCV version used by `cv_bridge`.

Test the ROS camera nodes after installing the ROS dependencies and verify that image conversion works correctly.
