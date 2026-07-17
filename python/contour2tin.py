#!/usr/bin/env python3
"""
contour2tin_optimized.py
Optimized version with fewer boundary points and better performance.
"""
import sys
import math
import numpy as np
import ezdxf
import triangle as tr

SNAP_XY = 0.001
Z_TOL = 0.01
OUT_LAYER = "TIN_3DFACE"

def add_boundary_points(pts, z_values, spacing=100.0):  # Αυξήσαμε το spacing
    """Add boundary points with larger spacing"""
    if not pts:
        return []
    
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    xmin, xmax = min(xs), max(xs)
    ymin, ymax = min(ys), max(ys)
    
    margin_x = (xmax - xmin) * 0.05
    margin_y = (ymax - ymin) * 0.05
    
    xmin -= margin_x
    xmax += margin_x
    ymin -= margin_y
    ymax += margin_y
    
    avg_z = sum(z_values) / len(z_values) if z_values else 0
    
    # Λιγότερα σημεία στα όρια
    num_points = int(max((xmax - xmin), (ymax - ymin)) / spacing)
    num_points = max(num_points, 10)  # Μειώσαμε από 20 σε 10
    
    boundary_points = []
    
    # Μόνο στις γωνίες και σε λίγα σημεία ανά πλευρά
    for i in range(num_points + 1):
        t = i / num_points
        # Bottom
        x = xmin + t * (xmax - xmin)
        boundary_points.append((x, ymin, avg_z))
        # Top
        boundary_points.append((x, ymax, avg_z))
        # Left (avoid duplicates)
        if 0 < i < num_points:
            y = ymin + t * (ymax - ymin)
            boundary_points.append((xmin, y, avg_z))
            boundary_points.append((xmax, y, avg_z))
    
    print(f"Added {len(boundary_points)} boundary points (optimized)")
    return boundary_points

def main(src, dst):
    print("Reading DXF...")
    doc = ezdxf.readfile(src)
    msp = doc.modelspace()

    raw = []
    all_pts = []
    
    # Read 3D polylines
    for e in msp.query("POLYLINE"):
        if not e.is_3d_polyline:
            continue
        pts = [(float(v.dxf.location.x),
                float(v.dxf.location.y),
                float(v.dxf.location.z)) for v in e.vertices]
        if len(pts) >= 2:
            raw.append(pts)
            all_pts.extend(pts)

    if not raw:
        raise RuntimeError("No 3D POLYLINE entities found.")

    # Remove duplicates
    unique = []
    seen = set()
    for pts in raw:
        key1 = tuple((round(x, 6), round(y, 6), round(z, 6)) for x, y, z in pts)
        key2 = tuple(reversed(key1))
        key = min(key1, key2)
        if key not in seen:
            seen.add(key)
            unique.append(pts)

    constant = []
    varying = []
    for pts in unique:
        zs = [p[2] for p in pts]
        if max(zs) - min(zs) <= Z_TOL:
            constant.append(pts)
        else:
            varying.append(pts)

    print(f"3D polylines read       : {len(raw)}")
    print(f"Unique 3D polylines     : {len(unique)}")
    print(f"Constant-Z contours     : {len(constant)}")
    print(f"Varying-Z breaklines    : {len(varying)}")

    # Build vertex list
    vertices = []
    zvals = []
    vertex_index = {}
    segments = []
    source_segments = []

    def add_vertex(p):
        x, y, z = p
        key = (round(x / SNAP_XY), round(y / SNAP_XY))
        if key in vertex_index:
            i = vertex_index[key]
            if abs(zvals[i] - z) > Z_TOL:
                raise RuntimeError(f"Conflicting Z at ({x:.3f}, {y:.3f})")
            return i
        i = len(vertices)
        vertex_index[key] = i
        vertices.append((x, y))
        zvals.append(z)
        return i

    # Add polyline vertices
    for pts in unique:
        ids = [add_vertex(p) for p in pts]
        for a, b, pa, pb in zip(ids[:-1], ids[1:], pts[:-1], pts[1:]):
            if a != b:
                segments.append((a, b))
                source_segments.append((pa, pb))

    # Add boundary points (sparse)
    if all_pts:
        z_values = [p[2] for p in all_pts]
        boundary_pts = add_boundary_points(all_pts, z_values, spacing=100.0)
        boundary_indices = []
        for pt in boundary_pts:
            idx = add_vertex(pt)
            boundary_indices.append(idx)
        
        # Create convex hull from boundary points
        if boundary_indices:
            boundary_coords = [vertices[i] for i in boundary_indices]
            cx = sum(v[0] for v in boundary_coords) / len(boundary_coords)
            cy = sum(v[1] for v in boundary_coords) / len(boundary_coords)
            boundary_sorted = sorted(
                boundary_indices,
                key=lambda i: math.atan2(vertices[i][1] - cy, vertices[i][0] - cx)
            )
            for i in range(len(boundary_sorted)):
                a = boundary_sorted[i]
                b = boundary_sorted[(i + 1) % len(boundary_sorted)]
                if a != b:
                    segments.append((a, b))

    print(f"Total vertices          : {len(vertices)}")
    print(f"Total segments          : {len(segments)}")
    print("Triangulating... (this may take a moment)")

    # Triangulate
    A = {
        "vertices": np.asarray(vertices, dtype=float),
        "segments": np.asarray(segments, dtype=np.int32),
    }

    # Use fewer options for speed
    B = tr.triangulate(A, "pQ")

    if "triangles" not in B:
        raise RuntimeError("Triangulation failed.")

    out_xy = B["vertices"]
    in_count = len(vertices)

    # Interpolate Z for new vertices
    out_z = list(zvals)
    for i in range(in_count, len(out_xy)):
        x, y = out_xy[i]
        best_d2 = float("inf")
        best_z = None
        for p0, p1 in source_segments:
            x0, y0, z0 = p0
            x1, y1, z1 = p1
            dx, dy = x1-x0, y1-y0
            den = dx*dx + dy*dy
            if den == 0:
                continue
            t = ((x-x0)*dx + (y-y0)*dy) / den
            t = max(0.0, min(1.0, t))
            px, py = x0+t*dx, y0+t*dy
            d2 = (x-px)**2 + (y-py)**2
            if d2 < best_d2:
                best_d2 = d2
                best_z = z0 + t*(z1-z0)
        if best_z is None:
            best_z = sum(zvals) / len(zvals) if zvals else 0
        out_z.append(best_z)

    # Write output
    print("Writing output...")
    out = ezdxf.new("R2010")
    out.units = doc.units
    out.layers.add(OUT_LAYER)
    omsp = out.modelspace()

    written = 0
    for tri in B["triangles"]:
        pts3 = [(float(out_xy[i][0]), float(out_xy[i][1]), float(out_z[i]))
                for i in tri]
        (x1,y1,_),(x2,y2,_),(x3,y3,_) = pts3
        area2 = abs((x2-x1)*(y3-y1) - (y2-y1)*(x3-x1))
        if area2 < 1e-10:
            continue
        omsp.add_3dface(pts3, dxfattribs={"layer": OUT_LAYER})
        written += 1

    out.saveas(dst)

    print(f"TIN vertices            : {len(out_xy)}")
    print(f"TIN 3DFACE triangles    : {written}")
    print(f"Output                  : {dst}")

if __name__ == "__main__":
    if len(sys.argv) != 3:
        print("Usage: python contour2tin_optimized.py input.dxf output_tin.dxf")
        sys.exit(1)
    main(sys.argv[1], sys.argv[2])
