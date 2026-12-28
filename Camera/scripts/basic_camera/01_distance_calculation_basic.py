import numpy as np
import cv2
from scipy.spatial.transform import Rotation as R

# ---------------------------------------------
# STEP 1: Define Camera Intrinsics
# ---------------------------------------------
# Example: 320x240 image
fx, fy = 300, 300
cx, cy = 160, 120
K = np.array([
    [fx, 0, cx],
    [0, fy, cy],
    [0,  0,  1]
])

# ---------------------------------------------
# STEP 2: 2D Pixel Detections in Two Views
# ---------------------------------------------
# Coordinates of the detected object in pixels (u, v)
pt1 = np.array([150, 130])  # image 1
pt2 = np.array([145, 132])  # image 2

# Convert to normalized camera coordinates
def pixel_to_cam_norm(pt, K):
    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[0, 2], K[1, 2]
    x = (pt[0] - cx) / fx
    y = (pt[1] - cy) / fy
    return np.array([x, y, 1.0])

ray1 = pixel_to_cam_norm(pt1, K)
ray2 = pixel_to_cam_norm(pt2, K)

# Normalize
ray1 = ray1 / np.linalg.norm(ray1)
ray2 = ray2 / np.linalg.norm(ray2)

# ---------------------------------------------
# STEP 3: Define Drone Poses
# ---------------------------------------------
# Camera 1 at (0, 0, 100), looking straight down
C1 = np.array([0.0, 0.0, 100.0])
R1 = np.eye(3)  # identity (no rotation)

# Camera 2 at (10, 0, 100), 10m to the right, slight yaw
C2 = np.array([10.0, 0.0, 100.0])
R2 = R.from_euler('y', 5, degrees=True).as_matrix()  # slight yaw to left

# Transform rays into world coordinates
ray1_world = R1 @ ray1
ray2_world = R2 @ ray2

# ---------------------------------------------
# STEP 4: Triangulate Closest Point Between Rays
# ---------------------------------------------
# Ray equations: P1(t1) = C1 + t1 * d1, P2(t2) = C2 + t2 * d2
# Solve for closest point between two skew lines
def triangulate_rays(C1, d1, C2, d2):
    d1 = d1 / np.linalg.norm(d1)
    d2 = d2 / np.linalg.norm(d2)
    cross = np.cross(d1, d2)
    denom = np.linalg.norm(cross) ** 2

    if denom == 0:
        raise ValueError("Rays are parallel")

    t1 = np.dot(np.cross((C2 - C1), d2), cross) / denom
    t2 = np.dot(np.cross((C2 - C1), d1), cross) / denom

    P1 = C1 + t1 * d1
    P2 = C2 + t2 * d2
    midpoint = (P1 + P2) / 2.0
    return midpoint, np.linalg.norm(P1 - P2)

X, err = triangulate_rays(C1, ray1_world, C2, ray2_world)

# ---------------------------------------------
# STEP 5: Display Result
# ---------------------------------------------
print("Estimated 3D position of object:", X)
print("Ray intersection error (meters):", err)
