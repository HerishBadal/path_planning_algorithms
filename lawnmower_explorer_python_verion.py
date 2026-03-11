# =====================================================
# IMPORTS
# =====================================================
import shapely
import shapely.ops
import shapely.plotting
import shapely.affinity

import numpy as np
import matplotlib.pyplot as plt

from pyproj import Transformer
from shapely.geometry import Polygon
from shapely.geometry import LineString

# =====================================================
# TEST POLYGON (hard-coded GPS coordinates)
# =====================================================

# List of GPS points (lon, lat)
polygon_coords = [
    (-2.6021, 51.4545),
    (-2.6018, 51.4545),
    (-2.6018, 51.4548),
    (-2.6021, 51.4548)
]
# =====================================================
# CONVERT GPS COORDINATES TO UTM METERS
# =====================================================

# EPSG:4326 = GPS lon/lat
# EPSG:32630 = UTM Zone 30N
to_meters = Transformer.from_crs("EPSG:4326", "EPSG:32630", always_xy=True)

# Convert (lon, lat) -> (x, y) in meters
meter_coords = [to_meters.transform(lon, lat) for lon, lat in polygon_coords]

# Create Shapely polygon in meters
#my_polygon = Polygon(meter_coords)
# below line to debug and compare to teh original Colab
my_polygon = shapely.Polygon([(0,0),(10,0),(15,8),(15,10),(9,8),(0,12)])
print("First GPS coordinate:", polygon_coords[0])
print("First projected coordinate:", meter_coords[0])
print("Polygon created:", my_polygon)

# =================FUNCTIONS- START=========================
#
# =====================================================

# =====================================================
# SPLIT POLYGON INTO STRIPS
# =====================================================
def split_poly(poly, width):

    x_min, y_min, x_max, y_max = poly.bounds

    y_splits = np.arange(y_min + width, y_max, width)

    res = poly

    for y in y_splits:
        split_line = shapely.LineString([(x_min, y), (x_max, y)])
        res = shapely.MultiPolygon(shapely.ops.split(res, split_line))

    return res
# =====================================================
# CONVERT SPLIT SEGMENTS INTO RECTANGULAR STRIPS
# =====================================================
def make_strips(splits):
    return shapely.MultiPolygon([g.envelope for g in splits.geoms])

# =====================================================
# BUILD SIMPLE LAWNMOWER PATH
# =====================================================
def build_path_simple(strips):
    points = []

    for i, s in enumerate(strips.geoms):
        x_min, y_min, x_max, y_max = s.bounds

        pt_left = shapely.Point(x_min, 0.5 * (y_min + y_max))
        pt_right = shapely.Point(x_max, 0.5 * (y_min + y_max))

        if i % 2 == 0:
            points.append(pt_left)
            points.append(pt_right)
        else:
            points.append(pt_right)
            points.append(pt_left)

    return shapely.LineString(points)
# =====================================================
# BUILD GREEDY LAWNMOWER PATH
# =====================================================
def build_path_greedy(strips):
    pairs = []

    for i, s in enumerate(strips.geoms):
        x_min, y_min, x_max, y_max = s.bounds

        pt_left = shapely.Point(x_min, 0.5 * (y_min + y_max))
        pt_right = shapely.Point(x_max, 0.5 * (y_min + y_max))

        pairs.append((pt_left, pt_right))

    path = []
    current_pt = shapely.Point(0, 0)

    while pairs:
        dists = [
            (current_pt.distance(pt_left), current_pt.distance(pt_right))
            for pt_left, pt_right in pairs
        ]

        next_strip = np.argmin([min(ds) for ds in dists])
        next_end = np.argmin(dists[next_strip])

        path.append(pairs[next_strip][next_end])
        path.append(pairs[next_strip][1 - next_end])

        current_pt = pairs[next_strip][1 - next_end]
        pairs.pop(next_strip)

    return shapely.LineString(path)
# =====================================================
#  ⭐COMPLETE LAWNMOWER PLANNER WITH ROTATION⭐
# =====================================================
def lawnmower(poly, width, angle=0, use_radians=False):
    poly_r = shapely.affinity.rotate(poly, -angle, origin=(0, 0), use_radians=use_radians)

    splits_r = split_poly(poly_r, width)
    strips_r = make_strips(splits_r)
    path_r = build_path_greedy(strips_r)

    strips = shapely.affinity.rotate(strips_r, angle, origin=(0, 0), use_radians=use_radians)
    path = shapely.affinity.rotate(path_r, angle, origin=(0, 0), use_radians=use_radians)

    return path, strips
# =====================================================

# ================FUNCTIONS- END=========================



# =========VISUALIZATION FUNCTIONS- START==========

# =====================================================
# PLOT RAW POLYGON (DEBUG VISUALIZATION)
# =====================================================
def plot_polygon(poly):

    fig, ax = plt.subplots()

    shapely.plotting.plot_polygon(poly, ax=ax)

    ax.set_aspect("equal")
    plt.title("Polygon shape")
    plt.show()
# =====================================================
# PLOT THE RESULT OF SPLIT_POLY
# =====================================================
def plot_splits(poly, splits):

    fig, ax = plt.subplots()

    shapely.plotting.plot_polygon(poly, ax=ax)
    shapely.plotting.plot_polygon(splits, ax=ax)

    ax.set_aspect("equal")
    plt.title("Polygon split into strips")
    plt.show()
# =====================================================
# PLOT RECTANGULAR STRIPS
# =====================================================
def plot_strips(poly, strips):

    fig, ax = plt.subplots()

    shapely.plotting.plot_polygon(poly, ax=ax)
    shapely.plotting.plot_polygon(strips, ax=ax)

    ax.set_aspect("equal")
    plt.title("Rectangular strip envelopes")
    plt.show()
# =====================================================
# PLOT SIMPLE PATH
# =====================================================
 #un improved version
def plot_path(poly, strips, path):

    fig, ax = plt.subplots()

    shapely.plotting.plot_polygon(poly, ax=ax)
    shapely.plotting.plot_polygon(strips, ax=ax, alpha=0.3)
    shapely.plotting.plot_line(path, ax=ax)

    ax.set_aspect("equal")
    plt.title("Simple lawnmower path")
    plt.show()
# =====================================================
# PLOT FINAL PATH RESULT
# =====================================================
def plot_result(poly, strips, path):

    _, ax = plt.subplots(figsize=(8, 8))

    shapely.plotting.plot_polygon(poly, ax=ax, color='g', add_points=False)
    shapely.plotting.plot_polygon(strips, ax=ax, color='b', alpha=0.1, add_points=False)
    shapely.plotting.plot_line(path, ax=ax)

    ax.set_aspect("equal")
    ax.set_title(f"Length = {path.length:.1f}")

    plt.tight_layout()
    plt.show()

# ==========VISUALIZATION FUNCTIONS- START===========


# =====================================================
# MAIN
# =====================================================
def main():

    # 1. Show polygon
    plot_polygon(my_polygon)

    # 2. Split polygon
    splits = split_poly(my_polygon, 1.2)
    plot_splits(my_polygon, splits)

    # 3. Convert to strips
    strips = make_strips(splits)
    plot_strips(my_polygon, strips)

    # 4. Build simple lawnmower path
    path = build_path_simple(strips)

    # 5. Final visualization
    plot_result(my_polygon, strips, path)
    #6 . Create + Plot an improved greedy path
    greedy_path = build_path_greedy(strips)
    print("Greedy path:", greedy_path)
    print(f"Greedy path length: {greedy_path.length:.2f} meters")
    plot_result(my_polygon, strips, greedy_path)




if __name__ == "__main__":
    main()