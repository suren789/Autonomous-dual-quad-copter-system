#!/usr/bin/env python3

import rospy
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL
from mavros_msgs.msg import State
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import TwistStamped, PoseStamped
from nav_msgs.msg import Path
import math
from shapely.geometry import Polygon, LineString

# ─── Polygon Definitions ──────────────────────────────────────
poly = [
    (0, 0),
    (10, 5),
    (10, 10),
    (0, 10),
]

# ─── Point Inside Polygon Check ───────────────────────────────
def point_in_poly(x, y, poly):
    inside = False
    for i in range(len(poly)):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % len(poly)]
        if ((y0 > y) != (y1 > y)):
            x_intersect = (x1 - x0) * (y - y0) / (y1 - y0 + 1e-9) + x0
            if x < x_intersect:
                inside = not inside
    return inside

# ─── Snake-Fill Path Generation ───────────────────────────────
from shapely.geometry import Polygon, LineString

def fill_polygon_snake(poly, step):
    polygon = Polygon(poly)
    minx, miny, maxx, maxy = polygon.bounds

    waypoints = []
    y = miny
    left2right = True

    while y <= maxy:
        # Create a horizontal line at height y
        scan_line = LineString([(minx - 1, y), (maxx + 1, y)])
        # Get intersections with the polygon
        intersection = polygon.intersection(scan_line)

        segments = []
        if intersection.is_empty:
            y += step
            continue

        # intersection could be a MultiLineString or LineString
        if intersection.geom_type == 'MultiLineString':
            for segment in intersection.geoms:
                segments.append(segment.bounds)
        elif intersection.geom_type == 'LineString':
            segments.append(intersection.bounds)

        # Add waypoints within each intersection segment
        for xmin, ymin_, xmax, ymax_ in segments:
            xs = list(frange(xmin, xmax, step))
            if not left2right:
                xs.reverse()
            for x in xs:
                waypoints.append((x, y))
            left2right = not left2right

        y += step

    return waypoints

def frange(start, stop, step):
    while start <= stop:
        yield round(start, 2)
        start += step


def transition_path(p_from, p_to, poly):
    (x0, y0), (x1, y1) = p_from, p_to
    distance = math.hypot(x1 - x0, y1 - y0)

    # Dynamically adjust steps based on distance (e.g., 2 waypoints per meter)
    steps = max(5, int(distance * 2))

    # If the points are the same, no transition needed
    if distance < 0.01:
        return [(x0, y0)]

    # Generate the transition waypoints
    return [
        (x0 + (x1 - x0) * t / steps, y0 + (y1 - y0) * t / steps)
        for t in range(1, steps + 1)
        if point_in_poly(x0 + (x1 - x0) * t / steps, y0 + (y1 - y0) * t / steps, poly)
    ]



# ─── Complete Path Generation ─────────────────────────────────
def generate_path():
    path = []
    drone_start = poly[0]
    path.append(drone_start)

    # Fill inside the polygon, not the bounding box
    fill_pts = fill_polygon_snake(poly, step = 2)

    if not fill_pts:
        rospy.logwarn("No points generated in polygon fill!")
        return path

    # Transition from start to first fill point
    path.extend(transition_path(drone_start, fill_pts[0], poly))

    # Add all fill points
    path.extend(fill_pts)

    # Return to start
    path.extend(transition_path(fill_pts[-1], drone_start, poly))

    return path


def remove_duplicate_waypoints(path):
    if not path:
        return []
    filtered = [path[0]]
    for point in path[1:]:
        if point != filtered[-1]:
            filtered.append(point)
    return filtered

def simplify_path(path, min_dist=0.05):
    if not path:
        return []
    simplified = [path[0]]
    for p in path[1:]:
        last = simplified[-1]
        if math.hypot(p[0] - last[0], p[1] - last[1]) >= min_dist:
            simplified.append(p)
    return simplified



# ─── Drone Control ─────────────────────────────────────────────
current_state = None
current_gps = None
current_pose = None

def state_cb(msg):
    global current_state
    current_state = msg

def gps_cb(msg):
    global current_gps
    current_gps = msg

def pose_cb(msg):
    global current_pose
    current_pose = msg

def move_to_waypoints(vel_pub, path_points, path_pub, nav_path, velocity_mps):
    rate = rospy.Rate(20)
    hold_time = 0.5

    for i in range(1, len(path_points)):
        x0, y0 = path_points[i - 1]
        x1, y1 = path_points[i]

        dx = x1 - x0
        dy = y1 - y0
        distance = math.hypot(dx, dy)
        duration = distance / velocity_mps

        vx = velocity_mps * dx / distance if distance != 0 else 0
        vy = velocity_mps * dy / distance if distance != 0 else 0

        rospy.loginfo(f"Moving from {x0:.2f},{y0:.2f} to {x1:.2f},{y1:.2f} with velocity ({vx:.2f}, {vy:.2f})")

        vel_msg = TwistStamped()
        vel_msg.twist.linear.z = 0.0

        move_steps = int(duration * 20)
        for _ in range(move_steps):
            vel_msg.twist.linear.x = vx
            vel_msg.twist.linear.y = vy
            vel_msg.header.stamp = rospy.Time.now()
            vel_pub.publish(vel_msg)

            if current_pose:
                pose = PoseStamped()
                pose.header.frame_id = "map"
                pose.header.stamp = rospy.Time.now()
                pose.pose = current_pose.pose
                nav_path.poses.append(pose)
                nav_path.header.stamp = rospy.Time.now()
                path_pub.publish(nav_path)

            rate.sleep()

        # Stop briefly
        vel_msg.twist.linear.x = 0
        vel_msg.twist.linear.y = 0
        vel_pub.publish(vel_msg)
        rospy.sleep(hold_time)

def main():
    global current_state, current_gps

    rospy.init_node("drone_polygon_follower", anonymous=True)

    rospy.Subscriber("/mavros/state", State, state_cb)
    rospy.Subscriber("/mavros/global_position/global", NavSatFix, gps_cb)
    rospy.Subscriber("/mavros/local_position/pose", PoseStamped, pose_cb)

    arming_client = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
    mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)
    takeoff_client = rospy.ServiceProxy("/mavros/cmd/takeoff", CommandTOL)

    vel_pub = rospy.Publisher("/mavros/setpoint_velocity/cmd_vel", TwistStamped, queue_size=10)
    path_pub = rospy.Publisher("/drone_path", Path, queue_size=10)

    nav_path = Path()
    nav_path.header.frame_id = "map"

    rate = rospy.Rate(10)

    # Wait for FCU and GPS
    rospy.loginfo("Waiting for FCU...")
    while not rospy.is_shutdown() and (current_state is None or not current_state.connected):
        rate.sleep()
    rospy.loginfo("✅ FCU Connected")

    rospy.loginfo("Waiting for GPS...")
    while not rospy.is_shutdown() and (current_gps is None or current_gps.status.status < 0):
        rospy.logwarn_throttle(5, "Waiting for GPS fix...")
        rate.sleep()
    rospy.loginfo("✅ GPS Fix Acquired")

    # Set mode to GUIDED
    mode_client(base_mode=0, custom_mode="GUIDED")
    rospy.sleep(2)

    # Arm the drone
    arming_client(True)
    rospy.sleep(2)

    # Takeoff
    altitude = 5
    takeoff_client(altitude=altitude, latitude=0, longitude=0, min_pitch=0, yaw=0)
    rospy.loginfo(f"🚀 Taking off to {altitude}m")
    rospy.sleep(8)

    # Generate Path (same logic as Code 2)
    path_points = generate_path()
    rospy.loginfo(f"Generated {len(path_points)} waypoints for polygon coverage.")

    path_points = remove_duplicate_waypoints(path_points)

    path_points = simplify_path(path_points)


    # Move through waypoints and publish the path
    move_to_waypoints(vel_pub, path_points, path_pub, nav_path, velocity_mps=1)

    rospy.loginfo("✅ Completed polygon traversal.")
    rospy.loginfo("🔙 Switching to RTL mode...")
    mode_client(base_mode=0, custom_mode="RTL")
    rospy.spin()

if _name_ == "_main_":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
