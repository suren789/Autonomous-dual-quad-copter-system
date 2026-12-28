#!/usr/bin/env python3
import rospy
import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

def webcam_publisher():
    rospy.init_node('img_pub')
    pub = rospy.Publisher('/camera/image_raw', Image, queue_size=10)
    bridge = CvBridge()
    
    # URL from IP Webcam
    url = 'http://172.23.68.100:8080/video'
    cap = cv2.VideoCapture(url)
    
    # Check if camera opened successfully
    if not cap.isOpened():
        rospy.logerr("Cannot open camera stream! Check URL and connection.")
        return
    
    rospy.loginfo("Mobile camera publisher started successfully")
    
    rate = rospy.Rate(30)  # 30Hz
    
    while not rospy.is_shutdown():
        ret, frame = cap.read()
        if ret:
            try:
                ros_image = bridge.cv2_to_imgmsg(frame, "bgr8")
                pub.publish(ros_image)
            except Exception as e:
                rospy.logerr("Error converting image: %s", str(e))
        else:
            rospy.logwarn("Failed to grab frame from camera")
            
        rate.sleep()
    
    # Release the camera when done
    cap.release()

if __name__ == '__main__':
    try:
        webcam_publisher()
    except rospy.ROSInterruptException:
        pass
