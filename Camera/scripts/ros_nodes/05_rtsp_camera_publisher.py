#!/usr/bin/env python3

import rospy
import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

def main():
    rospy.init_node("rtsp_camera_publisher")

    pub = rospy.Publisher(
        "/camera/image_raw",
        Image,
        queue_size=1
    )

    bridge = CvBridge()

    pipeline = (
        "rtspsrc location=rtsp://192.168.144.25:8554/main.264 latency=300 ! "
        "decodebin ! videoconvert ! appsink"
    )

    cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)

    if not cap.isOpened():
        rospy.logerr("❌ Cannot open RTSP stream")
        return

    rospy.loginfo("✅ RTSP stream opened")

    rate = rospy.Rate(30)

    while not rospy.is_shutdown():
        ret, frame = cap.read()
        if not ret:
            rospy.logwarn("⚠️ Failed to read frame")
            continue

        try:
            ros_img = bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            ros_img.header.stamp = rospy.Time.now()
            pub.publish(ros_img)
        except Exception as e:
            rospy.logerr("Image conversion error: %s", str(e))

        rate.sleep()

    cap.release()

if __name__ == "__main__":
    main()
