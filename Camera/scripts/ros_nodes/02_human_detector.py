#!/usr/bin/env python3
import rospy
import cv2
import threading
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
from ultralytics import YOLO
from std_msgs.msg import Bool, Int32MultiArray


class HumanDetector:
    def __init__(self):
        rospy.init_node('detect', anonymous=True)

        # Load YOLO model
        try:
            self.model = YOLO("yolov8s.pt")
            rospy.loginfo("Loaded YOLO model")
        except Exception as e:
            rospy.logerr("Failed to load YOLO model: %s", e)
            raise

        self.bridge = CvBridge()

        # Shared data between callback and main loop
        self.lock = threading.Lock()
        self.annotated = None  # last annotated frame

        # Subscribe to camera topic
        self.image_sub = rospy.Subscriber(
            '/camera/image_raw', Image, self.image_callback, queue_size=1
        )

        # Publisher for annotated frames
        self.detection_pub = rospy.Publisher(
            '/camera/detection_result', Image, queue_size=1
        )

        # NEW: Publisher for "person detected?" flag (Bool)
        self.person_detected_pub = rospy.Publisher(
            '/human_detector/person_detected', Bool, queue_size=10
        )

        # NEW: Publisher for pixel locations of detections
        # Int32MultiArray will contain [x1,y1,x2,y2, x1,y1,x2,y2, ...] for each person bbox
        self.person_pixels_pub = rospy.Publisher(
            '/human_detector/person_pixels', Int32MultiArray, queue_size=10
        )

        # OpenCV window
        self.window_name = "YOLOv8 Person Detection (ROS)"
        cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)

        rospy.loginfo("Human Detector node started successfully")

    def image_callback(self, msg):
        rospy.loginfo_throttle(1, "Received image with encoding: %s", msg.encoding)

        # Convert ROS Image -> OpenCV BGR
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as e:
            rospy.logerr("CvBridge conversion failed: %s", e)
            return

        if frame is None or frame.size == 0:
            rospy.logerr("Frame None/empty after conversion")
            return

        # Run YOLO (person class 0)
        try:
            results = self.model(frame, classes=[0])
        except Exception as e:
            rospy.logerr("YOLO inference failed: %s", e)
            return

        annotated = frame.copy()

        # NEW: track if at least one person is found, and store pixel coords
        person_found = False
        pixel_list = []  # [x1,y1,x2,y2, x1,y1,x2,y2, ...]

        try:
            for r in results:
                boxes = getattr(r, "boxes", [])
                for box in boxes:
                    try:
                        xyxy = box.xyxy[0]
                        x1, y1, x2, y2 = map(int, map(float, xyxy))
                        conf = float(box.conf[0]) if hasattr(box, "conf") else 0.0
                        cls_idx = int(box.cls[0]) if hasattr(box, "cls") else -1
                        label = r.names[cls_idx] if (
                            hasattr(r, "names") and cls_idx in r.names
                        ) else str(cls_idx)

                        # Since model(..., classes=[0]) is person, any box means a person
                        person_found = True

                        # Store bbox pixel coordinates
                        pixel_list.extend([x1, y1, x2, y2])

                        # Draw bbox for visualization
                        cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 0), 2)
                        text = f"{label}: {conf:.2f}"
                        cv2.putText(
                            annotated, text, (x1, max(y1 - 10, 0)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2
                        )
                    except Exception:
                        continue
        except Exception as e:
            rospy.logwarn("Error iterating YOLO results: %s", e)

        # NEW: publish person_found flag
        try:
            self.person_detected_pub.publish(Bool(data=person_found))
        except Exception as e:
            rospy.logwarn("Error publishing person_detected: %s", e)

        # NEW: publish pixel bbox list (empty list if no detections)
        try:
            pixels_msg = Int32MultiArray()
            pixels_msg.data = pixel_list
            self.person_pixels_pub.publish(pixels_msg)
        except Exception as e:
            rospy.logwarn("Error publishing person_pixels: %s", e)

        # Publish detection result (annotated frame)
        try:
            detection_msg = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
            self.detection_pub.publish(detection_msg)
        except CvBridgeError as e:
            rospy.logwarn("Error converting annotated frame for publish: %s", e)

        # Store the latest annotated frame for display (no imshow here)
        with self.lock:
            self.annotated = annotated

    def run(self):
        rate = rospy.Rate(30)  # 30 Hz GUI update
        while not rospy.is_shutdown():
            frame_to_show = None
            with self.lock:
                if self.annotated is not None:
                    frame_to_show = self.annotated.copy()

            if frame_to_show is not None:
                cv2.imshow(self.window_name, frame_to_show)
                key = cv2.waitKey(1) & 0xFF
                if key == ord('q'):
                    rospy.loginfo("Quit by 'q' key")
                    rospy.signal_shutdown("User requested shutdown")
                    break

            rate.sleep()

        cv2.destroyAllWindows()


if __name__ == '__main__':
    try:
        node = HumanDetector()
        node.run()
    except rospy.ROSInterruptException:
        pass
