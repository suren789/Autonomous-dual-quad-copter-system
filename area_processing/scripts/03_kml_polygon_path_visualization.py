import xml.etree.ElementTree as ET
import math
import turtle

# ──────────────────────────────────────────────────────────────────────────────
# STEP 1: PARSE KML AND CONVERT TO LOCAL COORDINATES
# ──────────────────────────────────────────────────────────────────────────────

def parse_kml_and_convert_to_local(kml_file):
    # Parse the KML file
    tree = ET.parse(kml_file)
    root = tree.getroot()

    namespace = {'kml': 'http://www.opengis.net/kml/2.2'}

    # Extract coordinates from <Point> tags inside <Placemark>
    points = []
    for placemark in root.findall('.//kml:Placemark', namespace):
        coords = placemark.find('.//kml:Point/kml:coordinates', namespace)
        if coords is not None:
            lon, lat, *_ = map(float, coords.text.strip().split(','))
            points.append((lat, lon))  # Store as (lat, lon)

    # Close the polygon (repeat the first point at the end)
    polygon_points = points + [points[0]]

    # Use the first point as the origin (0,0)
    ref_lat, ref_lon = polygon_points[0]

    # Conversion function from GPS to local XY
    def gps_to_local(lat, lon, ref_lat, ref_lon):
        R = 6378137  # Earth radius in meters
        d_lat = math.radians(lat - ref_lat)
        d_lon = math.radians(lon - ref_lon)
        x = d_lon * R * math.cos(math.radians((lat + ref_lat) / 2))
        y = d_lat * R
        return x, y

    # Convert all GPS coordinates to local XY
    local_coords = []
    for lat, lon in polygon_points:
        x, y = gps_to_local(lat, lon, ref_lat, ref_lon)
        local_coords.append((x, y))

    # Return the polygon (excluding the duplicate last point)
    return local_coords[:-1]

# ──────────────────────────────────────────────────────────────────────────────
# STEP 2: GEOMETRY UTILITIES
# ──────────────────────────────────────────────────────────────────────────────

def point_in_poly(x, y, poly):
    inside = False
    for i in range(len(poly)):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % len(poly)]
        if ((y0 > y) != (y1 > y)) and (x < (x1 - x0) * (y - y0) / (y1 - y0) + x0):
            inside = not inside
    return inside

def fill_rectangle_snake(rect, poly, step=0.2):
    x0, y0, x1, y1 = rect
    pts = []
    y = y0
    left2right = True
    while y <= y1:
        row = []
        x = x0
        while x <= x1:
            if point_in_poly(x, y, poly):
                row.append((x, y))
            x += step
        if not left2right:
            row.reverse()
        pts.extend(row)
        left2right = not left2right
        y += step
    return pts

def transition_path(p_from, p_to, steps=50):
    (x0, y0), (x1, y1) = p_from, p_to
    path = []
    for i in range(1, steps + 1):
        t = i / steps
        x = x0 + (x1 - x0) * t
        y = y0 + (y1 - y0) * t
        if point_in_poly(x, y, poly):
            path.append((x, y))
    return path

def dist(p1, p2):
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1])

# ──────────────────────────────────────────────────────────────────────────────
# STEP 3: MAIN PROGRAM
# ──────────────────────────────────────────────────────────────────────────────

# Load the polygon from the KML file
kml_file = r"C:\Users\suren\Downloads\kml_3.kml"
poly = parse_kml_and_convert_to_local(kml_file)

# Compute bounding box
xs, ys = zip(*poly)
min_x, min_y = min(xs), min(ys)
max_x, max_y = max(xs), max(ys)
bounding_box = (min_x, min_y, max_x, max_y)

# Set a start point inside the polygon
drone_start = poly[0]

# Turtle screen size in pixels
screen_width = 400
screen_height = 400

# Calculate scale to fit the polygon nicely
scale_x = (screen_width * 0.8) / (max_x - min_x) if (max_x - min_x) != 0 else 1
scale_y = (screen_height * 0.8) / (max_y - min_y) if (max_y - min_y) != 0 else 1
S = min(scale_x, scale_y)

# Center the polygon in the turtle window
DX = -(min_x + max_x) / 2 * S
DY = -(min_y + max_y) / 2 * S

# Get snake-fill points
path_points = fill_rectangle_snake(bounding_box, poly, step=0.5)

# Start at the closest point to the start position
closest_idx = min(range(len(path_points)), key=lambda i: dist(drone_start, path_points[i]))
path_points = path_points[closest_idx:] + path_points[:closest_idx]

# ──────────────────────────────────────────────────────────────────────────────
# STEP 4: DRAW THE PATH USING TURTLE
# ──────────────────────────────────────────────────────────────────────────────

wn = turtle.Screen()
wn.setup(600, 600)
wn.title("Geofenced Continuous Snake-Fill")
t = turtle.Turtle()
t.hideturtle()
t.speed(0)
t.width(1)

# # scale & shift (to fit the screen)
# S, DX, DY = 30, -200, +200

def mv(p):
    t.goto(p[0] * S + DX, p[1] * S + DY)

# Draw the polygon in red
t.color("red")
t.penup()
mv(poly[0])
t.pendown()
for v in poly[1:] + [poly[0]]:
    mv(v)

# Transition to first fill point
t.color("black")
t.penup()
mv(drone_start)
t.pendown()

transition = transition_path(drone_start, path_points[0])
for p in transition:
    mv(p)

# Draw the snake-fill path
for p in path_points:
    mv(p)

# Return to the start
return_path = transition_path(path_points[-1], drone_start)
for p in return_path:
    mv(p)

wn.mainloop()
