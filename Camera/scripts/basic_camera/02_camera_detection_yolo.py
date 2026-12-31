from ultralytics import YOLO
import cv2

# Load YOLOv8 model
model = YOLO("yolov8s.pt") 

# Start webcam
cap = cv2.VideoCapture("http://ip address:4747/video") # use droid cam software to get the ip address and connect both devices on the same wifi network
print("Camera Opened:", cap.isOpened())

try:
    while cap.isOpened():
        ret, frame = cap.read()
        if not ret:
            break

        # Run inference 
        results = model(frame, classes=[0])

        # Get detection results
        for r in results:
            boxes = r.boxes
            for box in boxes:
                # Bounding box coordinates
                x1, y1, x2, y2 = map(int, box.xyxy[0])  # top-left and bottom-right

                # Confidence score
                conf = float(box.conf[0])
                label = r.names[int(box.cls[0])]  # class name

                # Draw rectangle
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)

                # Put label + confidence
                text = f"{label}: {conf:.2f}"
                cv2.putText(frame, text, (x1, y1 - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        # Show frame
        cv2.imshow("YOLOv8 Person Detection (with Confidence)", frame)

        # Quit on 'q'
        if cv2.waitKey(1) & 0xFF == ord("q"):
            print("Quit by 'q' key")
            break

except KeyboardInterrupt:
    print("Interrupted by stop button")

finally:
    cap.release()
    cv2.destroyAllWindows()
