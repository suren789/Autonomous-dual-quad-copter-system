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
│   │   ├── 05_distance_estimation_stereo_updated.py
│   │   └── 06_stereo_distance_estimation_two_images.py
│   │
│   └── ros_nodes/
│       ├── 01_webcam_publisher.py
│       ├── 02_human_detector.py
│       ├── 03_human_gps_logger.py
│       ├── 04_distance_estimation_rotation.py
│       ├── 05_rtsp_camera_publisher.py
│       └── 06_camera_angle_optimisation.py
│
├── models/
├── requirements.txt
└── README.md
```

## 3. Basic Camera Processing

These programs perform camera processing and geometric calculations independently of ROS.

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

### 3.6 Stereo Distance Estimation Using Two Images

Uses YOLOv8 to detect an object in two images and estimates its 3D position through geometric triangulation using camera intrinsic parameters and camera positions.

## 4. ROS-Based Camera Processing

These programs integrate camera processing with ROS for communication between different components of the autonomous dual-quadcopter system.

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

### 4.6 Camera Angle Optimisation

Uses ROS-based human detection, drone GPS and orientation data, and camera geometry to estimate a person's 3D position for different camera-angle adjustments.

It evaluates triangulation results across a range of candidate camera angles.

**Note:** The current implementation evaluates candidate angles but does not yet establish a fully validated optimal-angle selection.

## 5. Dependencies

### Python Libraries

- NumPy
- OpenCV
- SciPy
- Ultralytics YOLO

Install these dependencies using the provided `requirements.txt` file.

### ROS Dependencies

- rospy
- cv_bridge
- sensor_msgs
- std_msgs
- geometry_msgs
- tf

ROS dependencies must be installed separately using the package manager for the selected ROS distribution.

## 6. Installation

### 6.1 Install Python Dependencies

```bash
pip install -r requirements.txt
```

### 6.2 Install ROS Dependencies

Install the required ROS packages according to your ROS distribution.

For ROS Noetic on Ubuntu:

```bash
sudo apt update

sudo apt install ros-noetic-cv-bridge \
ros-noetic-tf \
ros-noetic-geometry-msgs \
ros-noetic-sensor-msgs \
ros-noetic-std-msgs
```

Source the ROS environment:

```bash
source /opt/ros/noetic/setup.bash
```

**Important:** The ROS distribution and Python environment must be compatible with the installed ROS packages.

## 7. Execution

### 7.1 Basic Camera Scripts

Navigate to the Camera directory and execute the required script.

Example:

```bash
python3 scripts/basic_camera/02_camera_detection_yolo.py
```

Other scripts can be executed similarly by replacing the filename.

### 7.2 ROS Nodes

First, source the ROS environment:

```bash
source /opt/ros/noetic/setup.bash
```

Start the ROS master:

```bash
roscore
```

In another terminal, source the ROS environment and execute the required node.

Using `rosrun`:

```bash
rosrun <your_package> <node_script.py>
```

Alternatively, execute the Python script directly:

```bash
python3 scripts/ros_nodes/01_webcam_publisher.py
```

A running ROS master is required for ROS-based communication.

**Note:** The `rosrun` command requires the scripts to be part of a properly configured ROS package. Direct Python execution can be used when the ROS environment and dependencies are correctly configured.

## 8. Configuration

Before running the programs, configure the following parameters according to the camera and drone hardware:

- Camera index or stream URL.
- Camera intrinsic and extrinsic parameters.
- Checkerboard dimensions and square size.
- Input image paths.
- YOLO model weights.
- ROS topic names.
- Camera positions and orientations.
- Camera angle search range and step size.
- Camera-to-drone extrinsic transformation.
- Drone pose and GPS reference alignment.
- Camera positions for stereo triangulation.

Ensure that camera calibration parameters and coordinate transformations are consistent with the actual hardware configuration.

## 9. Notes

- The `models/` directory can store custom-trained YOLO weights.
- Default Ultralytics model weights may be downloaded automatically when required.
- ROS nodes require a correctly configured ROS environment.
- GStreamer support is required for the RTSP camera publisher.
- All camera calibration and geometric parameters should be verified against the actual hardware before use.
- Stereo triangulation requires appropriate camera geometry and consistent coordinate frames.
- GPS and local position references must be aligned when combining drone position data with camera-based estimates.

### 9.1 RTSP Camera Setup (GStreamer)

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

**2. Verify OpenCV GStreamer Support**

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

### 9.2 ROS and OpenCV Compatibility

The ROS camera nodes use `cv_bridge` to convert ROS image messages into OpenCV images.

- `rospy`, `cv_bridge`, `sensor_msgs`, `std_msgs`, `geometry_msgs`, and `tf` are ROS dependencies.
- Install ROS dependencies using the package manager for your ROS distribution.
- `cv_bridge` may depend on the system OpenCV installation.

**Important:** Avoid installing a separate pip version of OpenCV (`opencv-python`) into the same Python environment used by ROS without checking compatibility. It may conflict with the OpenCV version used by `cv_bridge`.

Test the ROS camera nodes after installing the ROS dependencies and verify that image conversion works correctly.
