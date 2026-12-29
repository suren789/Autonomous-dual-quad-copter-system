#!/usr/bin/env python3

import rospy
import math
import numpy as np
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Int32MultiArray
from geometry_msgs.msg import PoseStamped
from tf.transformations import euler_from_quaternion
from scipy.spatial.transform import Rotation as Rot


def gps_distance(lat1, lon1, lat2, lon2):
    R = 6371000.0
    lat1, lon1, lat2, lon2 = map(math.radians, [lat1, lon1, lat2, lon2])
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    a = math.sin(dlat/2)**2 + math.cos(lat1)*math.cos(lat2)*math.sin(dlon/2)**2
    return R * 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))


def enu_to_gps(E, N, U, lat0, lon0, alt0):
    R = 6378137.0  # WGS84
    dlat = N / R
    dlon = E / (R * math.cos(math.radians(lat0)))
    lat = lat0 + math.degrees(dlat)
    lon = lon0 + math.degrees(dlon)
    alt = alt0 + U
    return lat, lon, alt


class HumanGPSLogger:

    def __init__(self):
        rospy.init_node("gps_detected", anonymous=True)

        # ---------------- Topics ----------------
        self.gps_topic   = rospy.get_param("~gps_topic",  "/drone1/mavros/global_position/global")
        self.pixel_topic = rospy.get_param("~pixel_topic","/human_detector/person_pixels")
        self.pose_topic  = rospy.get_param("~pose_topic", "/drone1/mavros/local_position/pose")

        # ---------------- Camera intrinsics ----------------
        self.fx = rospy.get_param("~fx", 688.906)
        self.fy = rospy.get_param("~fy", 684.405)
        self.cx = rospy.get_param("~cx", 645.278)
        self.cy = rospy.get_param("~cy", 366.345)

        # ---------------- Camera extrinsics (base) ----------------
        self.R_b_c_base = np.array([
            [ 0.0, -1.0,  0.0],
            [-1.0,  0.0,  0.0],
            [ 0.0,  0.0, -1.0],
        ])
        self.t_b_c = np.array([0.07, 0.03, -0.11])

        # ---------------- Angle sweep parameters ----------------
        self.angle_min = rospy.get_param("~angle_min_deg", -5.0)
        self.angle_max = rospy.get_param("~angle_max_deg",  5.0)
        self.angle_step = rospy.get_param("~angle_step_deg", 0.5)

        # ---------------- Timing ----------------
        self.t1 = rospy.get_param("~t1", 30.0)
        self.t2 = rospy.get_param("~t2", 50.0)
        self.t3 = rospy.get_param("~t3", 40.0)

        # ---------------- State ----------------
        self.last_gps = None
        self.last_pose = None
        self.last_pose_rpy = None
        self.ref_gps = None

        self.state = "IDLE"
        self.first_time = None
        self.cooldown_start = None

        self.center1 = self.center2 = None
        self.pose1 = self.pose2 = None
        self.pose1_rpy = self.pose2_rpy = None

        # ---------------- ROS ----------------
        rospy.Subscriber(self.gps_topic, NavSatFix, self.gps_cb, queue_size=10)
        rospy.Subscriber(self.pixel_topic, Int32MultiArray, self.pixel_cb, queue_size=10)
        rospy.Subscriber(self.pose_topic, PoseStamped, self.pose_cb, queue_size=10)

        rospy.loginfo("Human GPS Logger started")
        rospy.loginfo("Angle sweep: %.2f → %.2f deg (step %.2f)",
                      self.angle_min, self.angle_max, self.angle_step)

    # ------------------------------------------------------------------
    def pixel_to_cam_norm(self, pt):
        u, v = pt
        x = (u - self.cx) / self.fx
        y = (v - self.cy) / self.fy
        return np.array([x, y, -1.0])

    @staticmethod
    def triangulate_rays(C1, d1, C2, d2):
        d1 /= np.linalg.norm(d1)
        d2 /= np.linalg.norm(d2)
        cross = np.cross(d1, d2)
        denom = np.linalg.norm(cross)**2
        if denom < 1e-9:
            raise ValueError("Parallel rays")
        t1 = np.dot(np.cross((C2-C1), d2), cross) / denom
        t2 = np.dot(np.cross((C2-C1), d1), cross) / denom
        P1 = C1 + t1*d1
        P2 = C2 + t2*d2
        return 0.5*(P1+P2), np.linalg.norm(P1-P2)

    # ------------------------------------------------------------------
    def gps_cb(self, msg):
        self.last_gps = msg
        if self.ref_gps is None:
            self.ref_gps = (msg.latitude, msg.longitude, msg.altitude)

    def pose_cb(self, msg):
        self.last_pose = msg
        q = msg.pose.orientation
        self.last_pose_rpy = euler_from_quaternion([q.x, q.y, q.z, q.w])

    # ------------------------------------------------------------------
    def pixel_cb(self, msg):
        if not msg.data or self.last_pose is None:
            return

        x1, y1, x2, y2 = msg.data[:4]
        cx = int((x1 + x2) / 2)
        cy = int((y1 + y2) / 2)
        now = rospy.Time.now()

        if self.state == "IDLE":
            self.store_first(cx, cy)
            self.first_time = now
            self.state = "WAITING_SECOND"

        elif self.state == "WAITING_SECOND":
            dt = (now - self.first_time).to_sec()
            if self.t1 <= dt <= self.t3:
                self.store_second_and_triangulate(cx, cy)
                self.cooldown_start = now
                self.state = "COOLDOWN"
            elif dt > self.t3:
                self.store_first(cx, cy)
                self.first_time = now

        elif self.state == "COOLDOWN":
            if (now - self.cooldown_start).to_sec() >= self.t2:
                self.store_first(cx, cy)
                self.first_time = now
                self.state = "WAITING_SECOND"

    # ------------------------------------------------------------------
    def store_first(self, cx, cy):
        pos = self.last_pose.pose.position
        self.center1 = (cx, cy)
        self.pose1 = np.array([pos.x, pos.y, pos.z])
        self.pose1_rpy = self.last_pose_rpy

    def store_second_and_triangulate(self, cx, cy):
        pos = self.last_pose.pose.position
        self.center2 = (cx, cy)
        self.pose2 = np.array([pos.x, pos.y, pos.z])
        self.pose2_rpy = self.last_pose_rpy

        R1 = Rot.from_euler('xyz', self.pose1_rpy).as_matrix()
        R2 = Rot.from_euler('xyz', self.pose2_rpy).as_matrix()

        C1 = self.pose1 + R1 @ self.t_b_c
        C2 = self.pose2 + R2 @ self.t_b_c

        rospy.loginfo("======= ANGLE SWEEP RESULTS =======")

        for angle_deg in np.arange(self.angle_min,
                                   self.angle_max + 1e-6,
                                   self.angle_step):

            theta = math.radians(angle_deg)
            R_z = np.array([
                [math.cos(theta), -math.sin(theta), 0],
                [math.sin(theta),  math.cos(theta), 0],
                [0,               0,               1]
            ])

            R_b_c = self.R_b_c_base @ R_z

            ray1 = R1 @ R_b_c @ self.pixel_to_cam_norm(self.center1)
            ray2 = R2 @ R_b_c @ self.pixel_to_cam_norm(self.center2)

            try:
                person_X, err = self.triangulate_rays(C1, ray1, C2, ray2)
                dist = np.linalg.norm(person_X - C1)

                rospy.loginfo(
                    "[%.2f deg] ENU: X=%.2f Y=%.2f Z=%.2f | err=%.3f m | dist=%.2f m",
                    angle_deg,
                    person_X[0], person_X[1], person_X[2],
                    err, dist
                )

                if self.ref_gps is not None:
                    lat0, lon0, alt0 = self.ref_gps
                    plat, plon, palt = enu_to_gps(
                        person_X[0], person_X[1], person_X[2],
                        lat0, lon0, alt0
                    )

                    rospy.loginfo(
                        "[%.2f deg] GPS: lat=%.7f lon=%.7f alt=%.2f",
                        angle_deg, plat, plon, palt
                    )

            except Exception as e:
                rospy.logwarn("[%.2f deg] triangulation failed: %s", angle_deg, e)

        rospy.loginfo("===================================")

    # ------------------------------------------------------------------
    def run(self):
        rospy.spin()


if __name__ == "__main__":
    HumanGPSLogger().run()
