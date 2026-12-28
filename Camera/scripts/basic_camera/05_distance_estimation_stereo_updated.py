import numpy as np
import cv2
from ultralytics import YOLO
import sys

# ------------------- USER CONFIG (edit these) -------------------
# Camera intrinsics (pixels)
fx, fy = 1.37989484e+03, 1.36984258e+03
cx, cy = 8.04172326e+02, 6.16769380e+02

# Hardcoded image paths (edit to your files)
img1_path = "/home/aatif/camera_calibration/AAtif_hot_photos/fifth.jpeg"
img2_path = "/home/aatif/camera_calibration/AAtif_hot_photos/sixth.jpeg"

# YOLO model path (change if your weights are elsewhere)
model_path = "yolov8n.pt"   # try yolov8s.pt or yolov8m.pt if recall is low

# Detection tuning (make more permissive by lowering conf)
CONF = 0.20 	# model confidence threshold (try 0.25 -> 0.15 -> 0.10)
IMG_SIZE = 1280 # inference size (higher helps small objects; slower)
IOU = 0.40  	# NMS IoU
DEVICE = None   # e.g. "cpu" or "cuda:0" or None to let ultralytics choose

# Triangulation duplicate tolerance (meters)
DUP_ATOL = 1e-2
# ----------------------------------------------------------------

# Validate intrinsics
if fx <= 0 or fy <= 0:
	raise ValueError("Camera focal lengths must be positive.")
K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=float)

# Prompt for class and camera centers
class_id = int(input("Enter YOLO class number to detect (e.g., 0=person, 2=car): ").strip())
if not (0 <= class_id <= 79):
	raise ValueError("Class number must be between 0 and 79 for YOLOv8 COCO.")

def parse_point(s: str):
	parts = [p.strip() for p in s.split(',')]
	if len(parts) != 3:
    	raise ValueError("Enter 3 comma-separated values (x,y,z). Example: 0.0,0.0,0.27")
	return np.array([float(parts[0]), float(parts[1]), float(parts[2])], dtype=float)

c1_str = input("Enter camera center C1 as x,y,z (meters). Example: 0.0,0.0,0.27 : ").strip()
c2_str = input("Enter camera center C2 as x,y,z (meters). Example: 0.05,0.0,0.27 : ").strip()
C1 = parse_point(c1_str)
C2 = parse_point(c2_str)

# Rotations (edit in-code if required)
R1 = np.eye(3)
R2 = np.eye(3)

# ------------------- Helper functions -------------------
def pixel_to_cam_norm(pt, K):
	fx, fy = K[0, 0], K[1, 1]
	cx, cy = K[0, 2], K[1, 2]
	x = (pt[0] - cx) / fx
	y = (pt[1] - cy) / fy
	return np.array([x, y, 1.0], dtype=float)

def triangulate_rays(C1, d1, C2, d2):
	d1 = d1 / np.linalg.norm(d1)
	d2 = d2 / np.linalg.norm(d2)
	cross = np.cross(d1, d2)
	denom = np.linalg.norm(cross) ** 2
	if denom < 1e-12:
    	raise ValueError("Rays are parallel or nearly parallel")
	t1 = np.dot(np.cross((C2 - C1), d2), cross) / denom
	t2 = np.dot(np.cross((C2 - C1), d1), cross) / denom
	P1 = C1 + t1 * d1
	P2 = C2 + t2 * d2
	return (P1 + P2) / 2.0, np.linalg.norm(P1 - P2)

def extract_boxes_from_result(r):
	"""
	Try several common ultralytics result formats and return numpy array shaped (N, >=6)
	with columns: x1,y1,x2,y2,score,class (if available).
	"""
	boxes_np = None
	# new API: r.boxes.data
	try:
    	if hasattr(r, "boxes") and hasattr(r.boxes, "data"):
        	boxes_np = r.boxes.data.cpu().numpy()
        	return boxes_np
	except Exception:
    	boxes_np = None
	# fallback: r.boxes.xyxy + r.boxes.conf + r.boxes.cls
	try:
    	if hasattr(r, "boxes") and hasattr(r.boxes, "xyxy"):
        	xy = r.boxes.xyxy.cpu().numpy()   # shape (N,4)
        	confs = None
        	clss = None
        	try:
            	confs = r.boxes.conf.cpu().numpy()
        	except Exception:
            	pass
        	try:
            	clss = r.boxes.cls.cpu().numpy().astype(int)
        	except Exception:
            	pass
        	if xy is not None:
            	N = xy.shape[0]
            	out = []
            	for i in range(N):
                	row = list(xy[i])
                	if confs is not None:
                    	row.append(float(confs[i]))
                	else:
                    	row.append(0.0)
                	if clss is not None:
                    	row.append(int(clss[i]))
                	out.append(row)
            	return np.array(out)
	except Exception:
    	pass
	return None

def run_detection(img, model, conf=0.005, imgsz=1280, iou=0.40, device=None):
	"""
	Run model.predict with explicit args. Returns boxes numpy array or None.
	"""
	# ensure RGB ordering for ultralytics
	img_in = img[..., ::-1]
	kwargs = {"source": img_in, "conf": conf, "imgsz": imgsz, "iou": iou}
	if device is not None:
    	kwargs["device"] = device
	results = model.predict(**kwargs)
	if len(results) == 0:
    	return None
	r = results[0]
	boxes_np = extract_boxes_from_result(r)
	return boxes_np

def pick_largest_from_boxes(boxes_np, class_id, conf_thresh=0.0):
	"""
	boxes_np: numpy array rows with at least x1,y1,x2,y2 and ideally score,class.
	Returns (u,v), (x1,y1,x2,y2), score  or None if nothing matches.
	"""
	if boxes_np is None or boxes_np.size == 0:
    	return None
	cand = []
	for b in boxes_np:
    	# ensure length
    	b = np.asarray(b)
    	if b.size < 6:
        	continue
    	x1, y1, x2, y2 = float(b[0]), float(b[1]), float(b[2]), float(b[3])
    	score = float(b[4])
    	cls = int(b[5])
    	if cls == class_id and score >= conf_thresh:
        	cand.append((x1, y1, x2, y2, score, cls))
	if not cand:
    	return None
	# choose largest area
	largest = max(cand, key=lambda t: (t[2] - t[0]) * (t[3] - t[1]))
	x1, y1, x2, y2, score, cls = largest
	u = float((x1 + x2) / 2.0)
	v = float((y1 + y2) / 2.0)
	return (u, v), (x1, y1, x2, y2), score

def draw_all_boxes(img, boxes_np, model_names=None, window_name=None):
	if boxes_np is None or boxes_np.size == 0:
    	return img
	out = img.copy()
	for b in boxes_np:
    	b = np.asarray(b)
    	if b.size < 5:
        	continue
    	x1, y1, x2, y2 = int(round(b[0])), int(round(b[1])), int(round(b[2])), int(round(b[3]))
    	score = float(b[4]) if b.size > 4 else 0.0
    	cls = int(b[5]) if b.size > 5 else -1
    	cv2.rectangle(out, (x1, y1), (x2, y2), (0,255,0), 2)
    	label = f"{model_names.get(cls,cls) if model_names else cls}:{score:.2f}"
    	cv2.putText(out, label, (x1, max(15, y1-6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,0), 1)
	if window_name:
    	cv2.imshow(window_name, out)
	return out

# ------------------- Load model -------------------
print("Loading YOLO model:", model_path)
model = YOLO(model_path)

print("Model class mapping (partial):")
try:
	# model.names may be dict or list
	print(model.names)
except Exception:
	pass

# ------------------- Load images -------------------
img1 = cv2.imread(img1_path)
img2 = cv2.imread(img2_path)
if img1 is None:
	print(f"ERROR: could not read image: {img1_path}")
	sys.exit(1)
if img2 is None:
	print(f"ERROR: could not read image: {img2_path}")
	sys.exit(1)

# ------------------- Run permissive detection -------------------
print("\nRunning detection on image 1...")
boxes1 = run_detection(img1, model, conf=CONF, imgsz=IMG_SIZE, iou=IOU, device=DEVICE)
print("boxes1:", None if boxes1 is None else boxes1.shape)

print("Running detection on image 2...")
boxes2 = run_detection(img2, model, conf=CONF, imgsz=IMG_SIZE, iou=IOU, device=DEVICE)
print("boxes2:", None if boxes2 is None else boxes2.shape)

# Draw debug windows of all boxes
draw_all_boxes(img1, boxes1, model_names=getattr(model, "names", None), window_name="All detections image1")
draw_all_boxes(img2, boxes2, model_names=getattr(model, "names", None), window_name="All detections image2")
print("Showing all detected boxes annotated. Check the windows to inspect detections.")

# ------------------- Pick largest detection per class -------------------
det1 = pick_largest_from_boxes(boxes1, class_id, conf_thresh=0.0)
det2 = pick_largest_from_boxes(boxes2, class_id, conf_thresh=0.0)

if det1 is None:
	print("No detection of the requested class found in image 1 (after filtering).")
	# print all classes present for debugging
	if boxes1 is not None and boxes1.size:
    	present = sorted(set(int(b[5]) for b in boxes1 if b.size > 5))
    	print("Classes present in image1:", present)
	sys.exit(1)
if det2 is None:
	print("No detection of the requested class found in image 2 (after filtering).")
	if boxes2 is not None and boxes2.size:
    	present = sorted(set(int(b[5]) for b in boxes2 if b.size > 5))
    	print("Classes present in image2:", present)
	sys.exit(1)

(u1, v1), box1, score1 = det1
(u2, v2), box2, score2 = det2

print(f"\nChosen detections:")
print(f"Image1: center = ({u1:.1f}, {v1:.1f}), box = {box1}, score={score1:.3f}")
print(f"Image2: center = ({u2:.1f}, {v2:.1f}), box = {box2}, score={score2:.3f}")

# ------------------- Triangulate -------------------
ray_cam1 = pixel_to_cam_norm((u1, v1), K)
ray_cam1 = ray_cam1 / np.linalg.norm(ray_cam1)
ray1 = R1 @ ray_cam1

ray_cam2 = pixel_to_cam_norm((u2, v2), K)
ray_cam2 = ray_cam2 / np.linalg.norm(ray_cam2)
ray2 = R2 @ ray_cam2

try:
	X, residual = triangulate_rays(C1, ray1, C2, ray2)
	print("\nTriangulated 3D point (meters):", np.round(X, 4).tolist())
	print("Residual distance between rays at closest approach (meters):", round(float(residual), 6))
except ValueError as e:
	print("Triangulation failed:", str(e))
	sys.exit(1)

# ------------------- Show final annotated chosen boxes -------------------
# draw chosen boxes with a thicker outline
def draw_chosen(img, box, center, score, window_name):
	x1,y1,x2,y2 = map(int, box)
	out = img.copy()
	cv2.rectangle(out, (x1,y1), (x2,y2), (0,0,255), 3)  # red box
	u,v = int(round(center[0])), int(round(center[1]))
	cv2.circle(out, (u,v), 5, (255,0,0), -1)
	cv2.putText(out, f"score:{score:.2f}", (x1, max(15,y1-6)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,0,255), 2)
	cv2.imshow(window_name, out)

draw_chosen(img1, box1, (u1, v1), score1, "Chosen detection image1")
draw_chosen(img2, box2, (u2, v2), score2, "Chosen detection image2")

print("\nPress any key in the image windows to exit.")
cv2.waitKey(0)
cv2.destroyAllWindows()
