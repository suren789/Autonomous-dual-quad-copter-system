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
    """
    Returns distance in meters between two GPS coordinates (Haversine formula).
    """
    R_earth = 6371000.0  # Earth radius (meters)

    lat1_r = math.radians(lat1)
    lat2_r = math.radians(lat2)
    lon1_r = math.radians(lon1)
    lon2_r = math.radians(lon2)

    dlat = lat2_r - lat1_r
    dlon = lon2_r - lon1_r

    a = math.sin(dlat / 2.0) ** 2 + math.cos(lat1_r) * math.cos(lat2_r) * math.sin(dlon / 2.0) ** 2
    c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))

    return R_earth * c


class HumanGPSLogger:

    def __init__(self):
        rospy.init_node("gps_detected", anonymous=True)

        # ---------------------------------------------------------------
        # Topics (can be overridden via ROS params)
        # ---------------------------------------------------------------
        self.gps_topic = rospy.get_param(
            "~gps_topic", "/drone1/mavros/global_position/global"
        )
        self.pixel_topic = rospy.get_param(
            "~pixel_topic", "/human_detector/person_pixels"
        )
        self.output_topic = rospy.get_param(
            "~output_topic", "/human_detections/gps"
        )
        self.pose_topic = rospy.get_param(
            "~pose_topic", "/drone1/mavros/local_position/pose"
        )

        # ---------------------------------------------------------------
        # Camera intrinsics (px) - CHANGE THESE TO MATCH YOUR CAMERA
        # ---------------------------------------------------------------
        self.fx = rospy.get_param("~fx", 300.0)
        self.fy = rospy.get_param("~fy", 300.0)
        self.cx = rospy.get_param("~cx", 160.0)
        self.cy = rospy.get_param("~cy", 120.0)
        self.K = np.array([
            [self.fx, 0.0,       self.cx],
            [0.0,       self.fy, self.cy],
            [0.0,       0.0,     1.0]
        ], dtype=float)

        # ---------------------------------------------------------------
        # Camera ↔ body extrinsics: forward-looking camera
        #
        # Body frame (b):  X_b forward, Y_b left, Z_b up (FLU)
        # Camera frame (c): X_c right,  Y_c down, Z_c forward (OpenCV)
        #
        # Define R_b_c such that: v_b = R_b_c @ v_c
        #
        # Mapping chosen:
        #   X_c (right)   -> -Y_b
        #   Y_c (down)    -> -Z_b
        #   Z_c (forward) ->  X_b
        #
        # Columns of R_b_c are camera axes expressed in body frame:
        #   e_xc^b = [ 0, -1,  0]
        #   e_yc^b = [ 0,  0, -1]
        #   e_zc^b = [ 1,  0,  0]
        # ---------------------------------------------------------------
        self.R_b_c = np.array([
            [0.0,  0.0,  1.0],
            [-1.0, 0.0,  0.0],
            [0.0, -1.0, 0.0],
        ], dtype=float)

        # ---------------------------------------------------------------
        # Time constants (seconds) - adjustable
        # ---------------------------------------------------------------
        self.t1 = rospy.get_param("~t1", 2.0)   # MIN gap between GPS1 and GPS2
        self.t2 = rospy.get_param("~t2", 10.0)  # cooldown after storing a valid pair
        self.t3 = rospy.get_param("~t3", 5.0)   # MAX gap allowed between GPS1 and GPS2

        # Internal state
        self.last_gps = None          # latest NavSatFix
        self.last_pose = None         # latest PoseStamped
        self.last_pose_rpy = None     # latest (roll, pitch, yaw)
        self.detections = []          # list of pair records

        # State machine: "idle" -> "waiting_second" -> "cooldown"
        self.state = "idle"
        self.first_time = None        # time when first detection was stored
        self.cooldown_start = None    # time when second detection was stored

        # First & second pair data
        self.gps1 = None      # (lat, lon, alt)
        self.center1 = None   # (cx, cy)
        self.pose1 = None     # (x, y, z) in local ENU
        self.pose1_rpy = None # (roll, pitch, yaw)

        self.gps2 = None      # (lat, lon, alt)
        self.center2 = None   # (cx, cy)
        self.pose2 = None     # (x, y, z) in local ENU
        self.pose2_rpy = None # (roll, pitch, yaw)

        # Subscribers
        self.gps_sub = rospy.Subscriber(
            self.gps_topic, NavSatFix, self.gps_cb, queue_size=10
        )
        self.pixel_sub = rospy.Subscriber(
            self.pixel_topic, Int32MultiArray, self.pixel_cb, queue_size=10
        )
        self.pose_sub = rospy.Subscriber(
            self.pose_topic, PoseStamped, self.pose_cb, queue_size=10
        )

        # Publisher for drone GPS at detection times (for logging/monitoring)
        self.gps_pub = rospy.Publisher(
            self.output_topic, NavSatFix, queue_size=10
        )

        rospy.loginfo("Human GPS Logger started")
        rospy.loginfo(" Subscribed GPS    : %s", self.gps_topic)
        rospy.loginfo(" Subscribed Pixels : %s", self.pixel_topic)
        rospy.loginfo(" Subscribed Pose   : %s", self.pose_topic)
        rospy.loginfo(" Publishing to     : %s", self.output_topic)
        rospy.loginfo(" Using t1 = %.2f s (min), t3 = %.2f s (max), t2 = %.2f s (cooldown)",
                      self.t1, self.t3, self.t2)
        rospy.loginfo(" Camera intrinsics: fx=%.1f fy=%.1f cx=%.1f cy=%.1f",
                      self.fx, self.fy, self.cx, self.cy)

    # ------------------------------------------------------------------
    # Helpers: pixel -> normalized camera ray, and triangulation
    # ------------------------------------------------------------------
    def pixel_to_cam_norm(self, pt):
        """
        pt: (u, v) pixel coordinate
        returns: 3D direction [x, y, 1] in camera frame (not unit-length yet)
        """
        u, v = pt
        x = (u - self.cx) / self.fx
        y = (v - self.cy) / self.fy
        return np.array([x, y, 1.0], dtype=float)

    @staticmethod
    def triangulate_rays(C1, d1, C2, d2):
        """
        C1, C2: 3D points (camera centers) in world/local frame
        d1, d2: 3D unit direction vectors in world/local frame

        returns: (midpoint, error)
          midpoint: estimated 3D point where rays come closest
          error   : distance between the closest points on the two rays
        """
        d1 = d1 / np.linalg.norm(d1)
        d2 = d2 / np.linalg.norm(d2)
        cross = np.cross(d1, d2)
        denom = np.linalg.norm(cross) ** 2

        if denom == 0.0:
            raise ValueError("Rays are parallel or nearly parallel")

        t1 = np.dot(np.cross((C2 - C1), d2), cross) / denom
        t2 = np.dot(np.cross((C2 - C1), d1), cross) / denom

        P1 = C1 + t1 * d1
        P2 = C2 + t2 * d2
        midpoint = 0.5 * (P1 + P2)
        error = np.linalg.norm(P1 - P2)
        return midpoint, error

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def gps_cb(self, msg):
        """Store the latest GPS fix."""
        self.last_gps = msg

    def pose_cb(self, msg):
        """Store the latest local pose + roll/pitch/yaw."""
        self.last_pose = msg
        q = msg.pose.orientation
        quat = (q.x, q.y, q.z, q.w)
        r, p, y = euler_from_quaternion(quat)
        self.last_pose_rpy = (r, p, y)

    def pixel_cb(self, msg):
        """
        Called on every pixel-coordinates message.

        State machine:

            idle -> (first detection) -> waiting_second

            waiting_second:
              dt = now - first_time
              - if dt <  t1: ignore (too early for second)
              - if t1 <= dt <= t3: accept as second, triangulate -> cooldown
              - if dt >  t3: discard old first, treat this as NEW first

            cooldown:
              - ignore detections until dt >= t2
              - then treat next detection as new FIRST (-> waiting_second)
        """
        if not msg.data:
            # No person(s) in this frame
            return

        if self.last_gps is None:
            rospy.logwarn_throttle(5.0, "Detection received but GPS not yet available")
            return

        if len(msg.data) < 4:
            rospy.logwarn_throttle(5.0, "Pixel message has < 4 values, skipping")
            return

        # Use only the FIRST detected person in this message for pairing
        x1, y1, x2, y2 = msg.data[0:4]
        cx = int((x1 + x2) / 2)
        cy = int((y1 + y2) / 2)

        now = rospy.Time.now()

        if self.state == "idle":
            # First detection in a new cycle: store GPS1, center1, pose1
            self.store_detection(now, cx, cy, tag="FIRST")
            self.first_time = now
            self.state = "waiting_second"
            rospy.loginfo("State transition: IDLE -> WAITING_SECOND")

        elif self.state == "waiting_second":
            dt = (now - self.first_time).to_sec()

            if dt < self.t1:
                rospy.loginfo_throttle(
                    5.0,
                    "Waiting for t1 before accepting second (dt=%.2f < t1=%.2f)",
                    dt, self.t1
                )
                return

            if self.t1 <= dt <= self.t3:
                # Valid second detection (within time window [t1, t3])
                self.store_detection(now, cx, cy, tag="SECOND")
                self.cooldown_start = now
                self.state = "cooldown"
                rospy.loginfo(
                    "State transition: WAITING_SECOND -> COOLDOWN "
                    "(dt=%.2f within [t1=%.2f, t3=%.2f])",
                    dt, self.t1, self.t3
                )
            else:
                # dt > t3: too late; discard old first and use this as new first
                rospy.loginfo(
                    "dt=%.2f > t3=%.2f: discarding previous FIRST and using this as NEW FIRST",
                    dt, self.t3
                )
                self.store_detection(now, cx, cy, tag="FIRST_DISCARDED_PREV")
                self.first_time = now

        elif self.state == "cooldown":
            dt = (now - self.cooldown_start).to_sec()
            if dt >= self.t2:
                # Cooldown over; treat this as new FIRST for next pair
                self.store_detection(now, cx, cy, tag="FIRST_AFTER_COOLDOWN")
                self.first_time = now
                self.state = "waiting_second"
                rospy.loginfo(
                    "State transition: COOLDOWN -> WAITING_SECOND "
                    "(new cycle, dt=%.2f >= t2=%.2f)",
                    dt, self.t2
                )
            else:
                rospy.loginfo_throttle(
                    5.0,
                    "Cooldown active, ignoring detections (dt=%.2f < t2=%.2f)",
                    dt, self.t2
                )

    # ------------------------------------------------------------------
    # Core storage / logging
    # ------------------------------------------------------------------
    def store_detection(self, now, cx, cy, tag):
        """
        Store as first or second detection, publish GPS, and when SECOND is stored
        compute:
          - distance between GPS1 and GPS2,
          - triangulated person's 3D position (local ENU),
          - distance from FIRST drone pose to person.
        """
        lat = self.last_gps.latitude
        lon = self.last_gps.longitude
        alt = self.last_gps.altitude

        # Take a snapshot of current pose (if available)
        pose_xyz = None
        pose_rpy = None
        if self.last_pose is not None:
            pos = self.last_pose.pose.position
            pose_xyz = (pos.x, pos.y, pos.z)
        if self.last_pose_rpy is not None:
            pose_rpy = self.last_pose_rpy

        if tag in ["FIRST", "FIRST_AFTER_COOLDOWN", "FIRST_DISCARDED_PREV"]:
            # Store first detection (GPS1 + CENTER1 + POSE1)
            self.gps1 = (lat, lon, alt)
            self.center1 = (cx, cy)
            self.pose1 = pose_xyz
            self.pose1_rpy = pose_rpy

            rospy.loginfo("========== %s DETECTION ==========", tag)
            rospy.loginfo("GPS1       : %.7f, %.7f, %.2f", lat, lon, alt)
            rospy.loginfo("CENTER1    : (%d, %d)", cx, cy)

            if self.pose1 is not None and self.pose1_rpy is not None:
                x, y, z = self.pose1
                r, p, yaw = self.pose1_rpy
                rospy.loginfo("POSE1 (local ENU) : x=%.3f, y=%.3f, z=%.3f", x, y, z)
                rospy.loginfo("RPY1 (rad)        : roll=%.3f, pitch=%.3f, yaw=%.3f", r, p, yaw)
            else:
                rospy.logwarn("POSE1 not available at FIRST detection")

            rospy.loginfo("===================================")

        elif tag == "SECOND":
            # Store second detection (GPS2 + CENTER2 + POSE2)
            self.gps2 = (lat, lon, alt)
            self.center2 = (cx, cy)
            self.pose2 = pose_xyz
            self.pose2_rpy = pose_rpy

            rospy.loginfo("========== SECOND DETECTION =========")
            rospy.loginfo("GPS2       : %.7f, %.7f, %.2f", lat, lon, alt)
            rospy.loginfo("CENTER2    : (%d, %d)", cx, cy)

            if self.pose2 is not None and self.pose2_rpy is not None:
                x2, y2, z2 = self.pose2
                r2, p2, yaw2 = self.pose2_rpy
                rospy.loginfo("POSE2 (local ENU) : x=%.3f, y=%.3f, z=%.3f", x2, y2, z2)
                rospy.loginfo("RPY2 (rad)        : roll=%.3f, pitch=%.3f, yaw=%.3f", r2, p2, yaw2)
            else:
                rospy.logwarn("POSE2 not available at SECOND detection")

            # Distance between GPS positions of drone
            if self.gps1 is not None and self.gps2 is not None:
                d = gps_distance(self.gps1[0], self.gps1[1],
                                 self.gps2[0], self.gps2[1])
            else:
                d = float('nan')

            rospy.loginfo("============= DRONE DISTANCE ==============")
            rospy.loginfo("D (GPS1->GPS2) = %.2f meters", d)
            rospy.loginfo("===========================================")

            # ---------- Triangulate person's 3D position ----------
            person_X = None
            tri_err = None
            obj_dist_from_first = None

            if (self.pose1 is not None and self.pose2 is not None and
                    self.pose1_rpy is not None and self.pose2_rpy is not None and
                    self.center1 is not None and self.center2 is not None):

                try:
                    # Camera centers in local ENU (assume camera at drone origin)
                    C1 = np.array(self.pose1, dtype=float)
                    C2 = np.array(self.pose2, dtype=float)

                    # World<-body rotations from RPY
                    R_w_b1 = Rot.from_euler('xyz', self.pose1_rpy).as_matrix()
                    R_w_b2 = Rot.from_euler('xyz', self.pose2_rpy).as_matrix()

                    # World<-camera rotations: R_w_c = R_w_b * R_b_c
                    R_w_c1 = R_w_b1 @ self.R_b_c
                    R_w_c2 = R_w_b2 @ self.R_b_c

                    # Pixel centers -> rays in camera frame
                    pt1 = np.array(self.center1, dtype=float)
                    pt2 = np.array(self.center2, dtype=float)

                    ray1_cam = self.pixel_to_cam_norm(pt1)
                    ray2_cam = self.pixel_to_cam_norm(pt2)

                    ray1_cam /= np.linalg.norm(ray1_cam)
                    ray2_cam /= np.linalg.norm(ray2_cam)

                    # Rays in world/local ENU
                    ray1_world = R_w_c1 @ ray1_cam
                    ray2_world = R_w_c2 @ ray2_cam

                    # Triangulate person position
                    person_X, tri_err = self.triangulate_rays(C1, ray1_world, C2, ray2_world)

                    # Distance from drone at FIRST position to person (3D)
                    obj_dist_from_first = np.linalg.norm(person_X - C1)

                    rospy.loginfo("=========== PERSON TRIANGULATION ===========")
                    rospy.loginfo("Person position (local ENU): "
                                  "X=%.3f, Y=%.3f, Z=%.3f",
                                  person_X[0], person_X[1], person_X[2])
                    rospy.loginfo("Ray intersection error: %.3f m", tri_err)
                    rospy.loginfo("Distance from FIRST drone pose to person: %.3f m",
                                  obj_dist_from_first)
                    rospy.loginfo("============================================")

                except Exception as e:
                    rospy.logwarn("Triangulation failed: %s", e)

            else:
                rospy.logwarn("Cannot triangulate: missing pose/pixels from FIRST or SECOND")

            # Store combined pair record (including triangulation result if available)
            record = {
                "time": now.to_sec(),
                "gps1": self.gps1,
                "center1": self.center1,
                "pose1_xyz": self.pose1,
                "pose1_rpy": self.pose1_rpy,
                "gps2": self.gps2,
                "center2": self.center2,
                "pose2_xyz": self.pose2,
                "pose2_rpy": self.pose2_rpy,
                "distance_m": d,
                "person_position_xyz": person_X.tolist() if person_X is not None else None,
                "triangulation_error": float(tri_err) if tri_err is not None else None,
                "object_distance_from_first_m": float(obj_dist_from_first)
                    if obj_dist_from_first is not None else None
            }
            self.detections.append(record)

            rospy.loginfo("Total PAIRS stored: %d", len(self.detections))

        # Publish GPS for this detection (both FIRST & SECOND & any FIRST_* tags)
        gps_msg = NavSatFix()
        gps_msg.header.stamp = now
        gps_msg.header.frame_id = "gps"
        gps_msg.status = self.last_gps.status
        gps_msg.latitude = lat
        gps_msg.longitude = lon
        gps_msg.altitude = alt
        gps_msg.position_covariance = self.last_gps.position_covariance
        gps_msg.position_covariance_type = self.last_gps.position_covariance_type

        self.gps_pub.publish(gps_msg)

    # ------------------------------------------------------------------
    def run(self):
        rospy.spin()


if __name__ == "__main__":
    try:
        node = HumanGPSLogger()
        node.run()
    except rospy.ROSInterruptException:
        pass
