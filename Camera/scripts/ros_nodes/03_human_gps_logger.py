#!/usr/bin/env python3
import rospy
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Int32MultiArray

class HumanGPSLogger:

    def __init__(self):
        rospy.init_node("gps_detected", anonymous=True)

        self.gps_topic = rospy.get_param(
            "~gps_topic", "/drone1/mavros/global_position/global"
        )
        self.pixel_topic = rospy.get_param(
            "~pixel_topic", "/human_detector/person_pixels"
        )
        self.output_topic = rospy.get_param(
            "~output_topic", "/human_detections/gps"
        )

        self.last_gps = None
        self.detections = []   # list of dicts (stores center + GPS)

        self.gps_sub = rospy.Subscriber(
            self.gps_topic, NavSatFix, self.gps_cb, queue_size=10
        )
        self.pixel_sub = rospy.Subscriber(
            self.pixel_topic, Int32MultiArray, self.pixel_cb, queue_size=10
        )

        self.gps_pub = rospy.Publisher(
            self.output_topic, NavSatFix, queue_size=10
        )

        rospy.loginfo("Human GPS Logger started")
        rospy.loginfo("Computing CENTER pixel coordinates...")

    def gps_cb(self, msg):
        self.last_gps = msg

    def pixel_cb(self, msg):
        if not msg.data:
            return

        if self.last_gps is None:
            rospy.logwarn_throttle(5, "Detection received but GPS not yet available")
            return

        lat = self.last_gps.latitude
        lon = self.last_gps.longitude
        alt = self.last_gps.altitude

        n = len(msg.data) // 4  # number of people

        rospy.loginfo("--------------------------------------------------")
        rospy.loginfo("HUMAN DETECTED @ GPS [%.7f, %.7f, %.2f]", lat, lon, alt)
        rospy.loginfo("People detected: %d", n) 

        for i in range(n):
            x1, y1, x2, y2 = msg.data[i*4:(i+1)*4]

            # ✅ CENTER COORDINATES
            cx = int((x1 + x2) / 2)
            cy = int((y1 + y2) / 2)

            detection = {
                "lat": lat,
                "lon": lon,
                "alt": alt,
                "center": (cx, cy)
            }
            self.detections.append(detection)

            rospy.loginfo(
                "Person %d CENTER: (cx=%d, cy=%d)", i + 1, cx, cy
            )

        rospy.loginfo("Total detections stored: %d", len(self.detections))
        rospy.loginfo("--------------------------------------------------")

        # ✅ still publish GPS for external nodes
        gps_msg = NavSatFix()
        gps_msg.header.stamp = rospy.Time.now()
        gps_msg.header.frame_id = "gps"
        gps_msg.status = self.last_gps.status
        gps_msg.latitude = lat
        gps_msg.longitude = lon
        gps_msg.altitude = alt
        gps_msg.position_covariance = self.last_gps.position_covariance
        gps_msg.position_covariance_type = self.last_gps.position_covariance_type

        self.gps_pub.publish(gps_msg)

    def run(self):
        rospy.spin()


if __name__ == "__main__":
    try:
        node = HumanGPSLogger()
        node.run()
    except rospy.ROSInterruptException:
        pass
