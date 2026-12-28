import numpy as np
import cv2
from ultralytics import YOLO

# ----------------------------------------------------
# Camera Intrinsics and Extrinsics
# ----------------------------------------------------
K = np.array([
    [1.37989484e+03, 0.0, 8.04172326e+02],
    [0.0, 1.36984258e+03, 6.16769380e+02],
    [0.0, 0.0, 1.0]
])

R1 = np.eye(3)
C1 = np.array([0.0, 0.0, 0.0])  # camera center 1
R2 = np.eye(3)
C2 = np.array([-0.40, 0.0, 0.0])  # camera center 2 (5cm right)

# ----------------------------------------------------
# Helper Functions
# ----------------------------------------------------
def pixel_to_cam_norm(pt, K):
    x = (pt[0] - K[0, 2]) / K[0, 0]
    y = (pt[1] - K[1, 2]) / K[1, 1]
    return np.array([x, y, 1.0])

def triangulate_rays(C1, d1, C2, d2):
    d1 = d1 / np.linalg.norm(d1)
    d2 = d2 / np.linalg.norm(d2)
    cross = np.cross(d1, d2)
    denom = np.linalg.norm(cross)**2
    if denom == 0:
        raise ValueError("Parallel rays")
    t1 = np.dot(np.cross(C2 - C1, d2), cross) / denom
    t2 = np.dot(np.cross(C2 - C1, d1), cross) / denom
    P1 = C1 + t1 * d1
    P2 = C2 + t2 * d2
    return (P1 + P2) / 2.0, np.linalg.norm(P1 - P2)

# ----------------------------------------------------
# Load YOLO Model
# ----------------------------------------------------
model = YOLO("yolov8n.pt")
class_id = 39  # person

# ----------------------------------------------------
# Load Images
# ----------------------------------------------------
img1_path = r"C:\Users\suren\OneDrive\Desktop\NIDAR\img4.jpg"  # replace with your uploaded image path
img2_path = r"C:\Users\suren\OneDrive\Desktop\NIDAR\img5.jpg"

img1 = cv2.imread(img1_path)
img2 = cv2.imread(img2_path)
if img1 is None or img2 is None:
    raise FileNotFoundError("One or both images could not be loaded.")

# ----------------------------------------------------
# Detect Person in First Image
# ----------------------------------------------------
result1 = model(img1,conf=0.0005)[0]
detections1 = [b for b in result1.boxes.data.cpu().numpy() if int(b[5]) == class_id]
if not detections1:
    raise ValueError("No person detected in image 1.")
largest1 = max(detections1, key=lambda b: (b[2]-b[0])*(b[3]-b[1]))
x1, y1, x2, y2 = largest1[:4]
u1, v1 = int((x1 + x2)/2), int((y1 + y2)/2)
ray1 = pixel_to_cam_norm([u1, v1], K)
ray1 = R1 @ (ray1 / np.linalg.norm(ray1))

# ----------------------------------------------------
# Detect Person in Second Image
# ----------------------------------------------------
result2 = model(img2,conf=0.0005)[0]
detections2 = [b for b in result2.boxes.data.cpu().numpy() if int(b[5]) == class_id]
if not detections2:
    raise ValueError("No person detected in image 2.")
largest2 = max(detections2, key=lambda b: (b[2]-b[0])*(b[3]-b[1]))
x1, y1, x2, y2 = largest2[:4]
u2, v2 = int((x1 + x2)/2), int((y1 + y2)/2)
ray2 = pixel_to_cam_norm([u2, v2], K)
ray2 = R2 @ (ray2 / np.linalg.norm(ray2))

# ----------------------------------------------------
# Triangulation
# ----------------------------------------------------
X, err = triangulate_rays(C1, ray1, C2, ray2)
print("\nEstimated 3D position of the person (XYZ in meters):")
print("XYZ:", np.round(X, 3).tolist())
print("Triangulation Error:", round(err, 4))

# ------------------ DRAW DETECTION ON IMAGE 1 ------------------
cv2.rectangle(img1, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
cv2.circle(img1, (u1, v1), 6, (0, 0, 255), -1)
cv2.putText(img1, "Detection 1", (u1 - 50, v1 - 15),
            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 0), 2)

# ------------------ DRAW DETECTION ON IMAGE 2 ------------------
cv2.rectangle(img2, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
cv2.circle(img2, (u2, v2), 6, (0, 0, 255), -1)
cv2.putText(img2, "Detection 2", (u2 - 50, v2 - 15),
            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 0), 2)

# ------------------ RESIZE IMAGES FOR DISPLAY ------------------
scale = 0.5   # change to 0.3, 0.4, 0.6 etc. to adjust size

img1_small = cv2.resize(img1, None, fx=scale, fy=scale)
img2_small = cv2.resize(img2, None, fx=scale, fy=scale)

# ------------------ SHOW IMAGES ------------------
cv2.imshow("Image 1 Detection", img1_small)
cv2.imshow("Image 2 Detection", img2_small)
cv2.waitKey(0)
cv2.destroyAllWindows()
