import math

# ─── 1) GEO-FENCE POLYGON ─────────────────────────────────────────────────
poly = [
    (0,0),
    (10,5),
    (10,10),
    (0,10),
]

def point_in_poly(x, y, poly):
    inside = False
    for i in range(len(poly)):
        x0, y0 = poly[i]
        x1, y1 = poly[(i+1) % len(poly)]
        if ((y0 > y) != (y1 > y)) and (x < (x1 - x0) * (y - y0) / (y1 - y0) + x0):
            inside = not inside
    return inside

# ─── 2) COMPUTE BOUNDING BOX OF THE POLYGON ──────────────────────────────
xs, ys = zip(*poly)
min_x, min_y = min(xs), min(ys)
max_x, max_y = max(xs), max(ys)
bounding_box = (min_x, min_y, max_x, max_y)

# ─── 3) SNAKE‑FILL UTILS ─────────────────────────────────────────────────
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
        if point_in_poly(x, y, poly):  # Only move through inside points
            path.append((x, y))
    return path

# Function to compute distance
def dist(p1, p2):
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1])



# ─── 4) DRAWING ───────────────────────────────────────────────────────────
import turtle
wn = turtle.Screen()
wn.setup(800, 800)
wn.title("Geofenced Continuous Snake‑Fill")
t = turtle.Turtle()
t.hideturtle()
t.speed(0)
t.width(1)

# scale & shift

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


def mv(p):
    t.goto(p[0] * S + DX, p[1] * S + DY)

drone_start = poly[0]



# 2) Get the snake-fill path (full bounding box)
path_points = fill_rectangle_snake(bounding_box, poly, step=0.2)

closest_idx = min(range(len(path_points)), key=lambda i: dist(drone_start, path_points[i]))
path_points = path_points[closest_idx:] + path_points[:closest_idx]

# Draw the geo-fence in red
t.color("red")
t.penup()
mv(poly[0])
t.pendown()
for v in poly[1:] + [poly[0]]:
    mv(v)

# Transition to the first fill point
t.color("black")
t.penup()
mv(drone_start)
t.pendown()

transition = transition_path(drone_start, path_points[0])
for p in transition:
    mv(p)

# Draw the path
for p in path_points:
    mv(p)

# Return to start
return_path = transition_path(path_points[-1], drone_start)
for p in return_path:
    mv(p)

wn.mainloop()
