import xml.etree.ElementTree as ET 
import math
from shapely.geometry import Polygon

# ----------- STEP 1: Parse KML and Extract Points ---------------------------
# Path to your KML file
kml_file = r"C:\Users\suren\Downloads\kml_3.kml"

# Parse the KML
tree = ET.parse(kml_file)
root = tree.getroot()

# Namespace for KML
namespace = {'kml': 'http://www.opengis.net/kml/2.2'}

# Extract coordinates from all <Point> tags inside <Placemark>
points = []
for placemark in root.findall('.//kml:Placemark', namespace):
    coords = placemark.find('.//kml:Point/kml:coordinates', namespace)
    if coords is not None:
        lon, lat, *_ = map(float, coords.text.strip().split(','))
        points.append((lat, lon))  # (lat, lon)

# Print extracted points
print("Extracted Points (lat, lon):")
for point in points:
    print(point)

# ----------- STEP 2: Close the Polygon --------------------------------------
polygon_points = points + [points[0]]  # Close the loop by adding first point again

# ----------- STEP 3: Distance Calculation (Haversine Formula) ----------------
def haversine(coord1, coord2):
    lat1, lon1 = coord1
    lat2, lon2 = coord2
    # Convert degrees to radians
    lat1, lon1, lat2, lon2 = map(math.radians, [lat1, lon1, lat2, lon2])

    # Haversine formula
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    a = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
    c = 2 * math.asin(math.sqrt(a))
    radius = 6371000  # Radius of the Earth in meters
    return c * radius

# Calculate distances for each side
distances = []
for i in range(len(polygon_points) - 1):
    distance = haversine(polygon_points[i], polygon_points[i + 1])
    distances.append(distance)

# ----------- STEP 4: Output the distances -----------------------------------
print("\nDistances of polygon sides (in meters):")
for i, dist in enumerate(distances, start=1):
    print(f"Side {i}: {dist:.2f} meters")

# ----------- STEP 5: (Optional) Create a Polygon Using Shapely ---------------
# Shapely expects coordinates as (lon, lat)
shapely_polygon = Polygon([(lon, lat) for lat, lon in polygon_points])

# Validate the polygon
print("\nIs the polygon valid?", shapely_polygon.is_valid)

import matplotlib.pyplot as plt

# ----------- STEP 6: Plot the Polygon ---------------------------------------

# Extract latitude and longitude lists
lats, lons = zip(*polygon_points)

# Create the plot
plt.figure(figsize=(8, 8))
plt.plot(lons, lats, marker='o', linestyle='-', color='blue', label='Polygon Path')
plt.fill(lons, lats, color='skyblue', alpha=0.2)

# Mark the points
for i, (lat, lon) in enumerate(zip(lats, lons)):
    plt.text(lon, lat, f'{i+1}', fontsize=12, ha='right', va='bottom')

plt.title("Polygon Visualization")
plt.xlabel("Longitude")
plt.ylabel("Latitude")
plt.legend()
plt.grid(True)
plt.show()
# ----------- STEP 3: Convert GPS coordinates to Local XY ---------------------
# Reference point (origin) - first point
ref_lat, ref_lon = polygon_points[0]

# Approximate conversions
def gps_to_local(lat, lon, ref_lat, ref_lon):
    # Earth radius in meters
    R = 6378137

    # Convert degrees to radians
    d_lat = math.radians(lat - ref_lat)
    d_lon = math.radians(lon - ref_lon)

    # Calculate x, y distances
    x = d_lon * R * math.cos(math.radians((lat + ref_lat) / 2))
    y = d_lat * R

    return x, y

# Convert all polygon points
local_coords = []
for lat, lon in polygon_points:
    x, y = gps_to_local(lat, lon, ref_lat, ref_lon)
    local_coords.append((x, y))

# Print Local Coordinates
print("\nLocal Coordinates (in meters, relative to first point as origin):")
for i, (x, y) in enumerate(local_coords, start=1):
    print(f"Point {i}: x={x:.2f} m, y={y:.2f} m")
# ----------- STEP 7: Plot Local Polygon --------------------------------------
import matplotlib.pyplot as plt
xs, ys = zip(*local_coords)

plt.figure(figsize=(8, 8))
plt.plot(xs, ys, marker='o', linestyle='-', color='green', label='Local Polygon Path')
plt.fill(xs, ys, color='lightgreen', alpha=0.3)

# Mark the points
for i, (x, y) in enumerate(zip(xs, ys)):
    plt.text(x, y, f'{i+1}', fontsize=12, ha='right', va='bottom')

plt.title("Local Coordinate Polygon Visualization")
plt.xlabel("X (meters)")
plt.ylabel("Y (meters)")
plt.legend()
plt.grid(True)
plt.axis('equal')
plt.show()
