#!/usr/bin/env python3
"""Build an OpenStreetMap background for the VO trajectory window.

The KITTI odometry poses carry no GPS, so the map is placed automatically: starting
from the sequence's approximate GPS origin, the script searches heading and offset
for the placement where the ground-truth path lies best on roads. The result is
rendered directly in the odometry frame (top-down: +x right, +z forward up), so the
VO node only has to load a PNG and a few numbers.

Run once per sequence (needs internet; tiles are cached):
    python3 build_osm_background.py \
        --poses .../data_odometry_poses/dataset/poses/00.txt \
        --lat 48.982545 --lon 8.390366 \
        --out ../config/osm_kitti00.yaml
"""
import argparse
import math
import os
import time
import urllib.request

import cv2
import numpy as np

TILE = 256
R_EARTH = 6378137.0
USER_AGENT = "super-visual-odometry-trajectory-viewer/0.1"
TILE_URL = "https://tile.openstreetmap.org/{z}/{x}/{y}.png"

# OSM Carto road fill colours (BGR) besides plain white minor roads.
ROAD_COLOURS_BGR = np.array([
    (162, 146, 232),  # motorway  #e892a2
    (156, 178, 249),  # trunk     #f9b29c
    (164, 214, 252),  # primary   #fcd6a4
    (191, 250, 247),  # secondary #f7fabf
], dtype=np.int16)


# ----------------------------------------------------------------------------- tiles
def latlon_to_global_px(lat, lon, zoom):
    n = TILE * 2 ** zoom
    x = (np.asarray(lon) + 180.0) / 360.0 * n
    lat_r = np.radians(lat)
    y = (1.0 - np.arcsinh(np.tan(lat_r)) / math.pi) / 2.0 * n
    return x, y


def fetch_tile(z, x, y, cache_dir):
    path = os.path.join(cache_dir, str(z), str(x), f"{y}.png")
    if not os.path.exists(path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        req = urllib.request.Request(TILE_URL.format(z=z, x=x, y=y),
                                     headers={"User-Agent": USER_AGENT})
        with urllib.request.urlopen(req, timeout=20) as resp:
            data = resp.read()
        with open(path, "wb") as f:
            f.write(data)
        time.sleep(0.05)  # be gentle with the public tile server
    img = cv2.imread(path, cv2.IMREAD_COLOR)
    if img is None:
        raise RuntimeError(f"could not decode tile {path}")
    return img


def stitched_map(lat0, lon0, radius_m, zoom, cache_dir):
    """Mosaic of tiles covering a square of +-radius_m around (lat0, lon0)."""
    dlat = math.degrees(radius_m / R_EARTH)
    dlon = math.degrees(radius_m / (R_EARTH * math.cos(math.radians(lat0))))
    x_min, y_min = latlon_to_global_px(lat0 + dlat, lon0 - dlon, zoom)
    x_max, y_max = latlon_to_global_px(lat0 - dlat, lon0 + dlon, zoom)
    tx0, ty0 = int(x_min // TILE), int(y_min // TILE)
    tx1, ty1 = int(x_max // TILE), int(y_max // TILE)
    count = (tx1 - tx0 + 1) * (ty1 - ty0 + 1)
    print(f"  zoom {zoom}: {count} tiles")
    mosaic = np.zeros(((ty1 - ty0 + 1) * TILE, (tx1 - tx0 + 1) * TILE, 3), np.uint8)
    for ty in range(ty0, ty1 + 1):
        for tx in range(tx0, tx1 + 1):
            mosaic[(ty - ty0) * TILE:(ty - ty0 + 1) * TILE,
                   (tx - tx0) * TILE:(tx - tx0 + 1) * TILE] = fetch_tile(zoom, tx, ty, cache_dir)
    return mosaic, (tx0 * TILE, ty0 * TILE)


# ----------------------------------------------------------------------- geometry
def odom_to_enu(x, z, heading):
    """Odometry (x right, z forward) -> local east/north, forward pointing at `heading`
    (radians, counter-clockwise from east). A pure rotation: no mirroring."""
    s, c = math.sin(heading), math.cos(heading)
    return x * s + z * c, -x * c + z * s


def sample_map(mosaic, mosaic_origin, lat0, lon0, zoom, east, north):
    """Sample the mosaic at local east/north coordinates (arrays of any shape)."""
    lat = lat0 + np.degrees(north / R_EARTH)
    lon = lon0 + np.degrees(east / (R_EARTH * math.cos(math.radians(lat0))))
    gx, gy = latlon_to_global_px(lat, lon, zoom)
    map_x = (gx - mosaic_origin[0]).astype(np.float32)
    map_y = (gy - mosaic_origin[1]).astype(np.float32)
    return cv2.remap(mosaic, map_x, map_y, cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0))


def road_mask(img_bgr):
    px = img_bgr.astype(np.int16)
    white = np.all(px >= 250, axis=2)
    coloured = np.zeros(white.shape, bool)
    for col in ROAD_COLOURS_BGR:
        coloured |= np.all(np.abs(px - col) <= 12, axis=2)
    return (white | coloured).astype(np.float32)


# ---------------------------------------------------------------------- alignment
def align(xs, zs, enu_map, res, search_m):
    """Find heading and east/north offset that put the path on roads.

    enu_map: map sampled on a north-up grid centred on the GPS origin, `res` m/px.
    Translation is found for each heading with one FFT cross-correlation.
    """
    size = enu_map.shape[0]
    centre = size // 2
    mask = cv2.dilate(road_mask(enu_map), np.ones((3, 3), np.uint8))
    mask_f = np.fft.rfft2(mask)
    max_shift = int(search_m / res)

    def score_heading(heading):
        e, n = odom_to_enu(xs, zs, heading)
        pts = np.stack([centre + e / res, centre - n / res], axis=1).astype(np.int32)
        path = np.zeros((size, size), np.float32)
        cv2.polylines(path, [pts.reshape(-1, 1, 2)], False, 1.0, 1)
        path /= max(path.sum(), 1.0)
        corr = np.fft.irfft2(mask_f * np.conj(np.fft.rfft2(path)), s=mask.shape)
        corr = np.fft.fftshift(corr)  # shift (0, 0) -> centre
        win = corr[centre - max_shift:centre + max_shift + 1,
                   centre - max_shift:centre + max_shift + 1]
        iy, ix = np.unravel_index(np.argmax(win), win.shape)
        return win[iy, ix], (ix - max_shift) * res, -(iy - max_shift) * res

    best = (-1.0, 0.0, 0.0, 0.0)
    for deg in np.arange(0.0, 360.0, 1.0):
        s, de, dn = score_heading(math.radians(deg))
        if s > best[0]:
            best = (s, deg, de, dn)
    coarse = best[1]
    for deg in np.arange(coarse - 1.0, coarse + 1.0, 0.1):
        s, de, dn = score_heading(math.radians(deg))
        if s > best[0]:
            best = (s, deg, de, dn)
    return best


# --------------------------------------------------------------------------- main
def load_poses(path):
    poses = np.loadtxt(path).reshape(-1, 12)
    return poses[:, 3], poses[:, 11]  # x, z of the camera centre


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--poses", required=True, help="KITTI poses file (e.g. 00.txt)")
    ap.add_argument("--lat", type=float, required=True, help="approx. latitude of frame 0")
    ap.add_argument("--lon", type=float, required=True, help="approx. longitude of frame 0")
    ap.add_argument("--out", required=True, help="output .yaml (a .png is written beside it)")
    ap.add_argument("--search", type=float, default=200.0,
                    help="max. error of --lat/--lon to search, in metres")
    ap.add_argument("--margin", type=float, default=80.0, help="map margin around the path, m")
    ap.add_argument("--max-px", type=int, default=1000, help="longest side of the image")
    ap.add_argument("--heading", type=float, default=None,
                    help="skip the search: heading in degrees (with --offset-east/north)")
    ap.add_argument("--offset-east", type=float, default=0.0)
    ap.add_argument("--offset-north", type=float, default=0.0)
    ap.add_argument("--cache", default=os.path.expanduser("~/.cache/osm_tiles"))
    args = ap.parse_args()

    xs, zs = load_poses(args.poses)
    path_radius = float(np.max(np.hypot(xs, zs)))
    print(f"Loaded {len(xs)} poses, path radius {path_radius:.0f} m")

    # ---- alignment (1 m/px, zoom 17)
    if args.heading is None:
        res, zoom = 1.0, 17
        radius = path_radius + args.search + args.margin
        print("Fetching tiles for alignment...")
        mosaic, origin = stitched_map(args.lat, args.lon, radius, zoom, args.cache)
        half = int(radius / res)
        grid = (np.arange(-half, half, dtype=np.float64) + 0.5) * res
        east, north = np.meshgrid(grid, -grid)
        enu_map = sample_map(mosaic, origin, args.lat, args.lon, zoom, east, north)
        print("Searching heading and offset...")
        score, heading_deg, off_e, off_n = align(xs, zs, enu_map, res, args.search)
        print(f"  heading {heading_deg:.1f} deg, offset east {off_e:.0f} m, "
              f"north {off_n:.0f} m, {100 * score:.0f}% of the path on roads")
    else:
        score, heading_deg = float("nan"), args.heading
        off_e, off_n = args.offset_east, args.offset_north

    # ---- render in the odometry frame
    x_min, x_max = xs.min() - args.margin, xs.max() + args.margin
    z_min, z_max = zs.min() - args.margin, zs.max() + args.margin
    ppm = args.max_px / max(x_max - x_min, z_max - z_min)
    width, height = int(round((x_max - x_min) * ppm)), int(round((z_max - z_min) * ppm))
    origin_u, origin_v = -x_min * ppm, z_max * ppm

    lat_c = math.radians(args.lat)
    zoom = 18
    while zoom > 12 and 156543.03 * math.cos(lat_c) / 2 ** (zoom - 1) <= 1.0 / ppm:
        zoom -= 1
    corners = [(x_min, z_min), (x_min, z_max), (x_max, z_min), (x_max, z_max)]
    radius = max(math.hypot(x, z) for x, z in corners) + math.hypot(off_e, off_n) + 10
    print("Fetching tiles for the background...")
    mosaic, origin = stitched_map(args.lat, args.lon, radius, zoom, args.cache)

    u, v = np.meshgrid(np.arange(width) + 0.5, np.arange(height) + 0.5)
    x = u / ppm + x_min
    z = z_max - v / ppm
    east, north = odom_to_enu(x, z, math.radians(heading_deg))
    background = sample_map(mosaic, origin, args.lat, args.lon, zoom,
                            east + off_e, north + off_n)

    attribution = "(c) OpenStreetMap contributors"
    (tw, th), _ = cv2.getTextSize(attribution, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
    cv2.rectangle(background, (width - tw - 12, height - th - 12), (width, height),
                  (255, 255, 255), -1)
    cv2.putText(background, attribution, (width - tw - 6, height - 7),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (60, 60, 60), 1, cv2.LINE_AA)

    out_yaml = os.path.abspath(args.out)
    out_png = os.path.splitext(out_yaml)[0] + ".png"
    cv2.imwrite(out_png, background)
    with open(out_yaml, "w") as f:
        f.write("%YAML:1.0\n")
        f.write("# Trajectory-window background, generated by build_osm_background.py\n")
        f.write("# Map data (c) OpenStreetMap contributors, ODbL.\n")
        f.write(f'image: "{os.path.basename(out_png)}"\n')
        f.write(f"pixels_per_meter: {ppm:.6f}\n")
        f.write(f"origin_u: {origin_u:.3f}\n")
        f.write(f"origin_v: {origin_v:.3f}\n")
        f.write(f"heading_deg: {heading_deg:.2f}\n")
        f.write(f"offset_east: {off_e:.2f}\n")
        f.write(f"offset_north: {off_n:.2f}\n")
        f.write(f"lat0: {args.lat:.7f}\n")
        f.write(f"lon0: {args.lon:.7f}\n")
    print(f"Wrote {out_png} ({width}x{height}, {ppm:.2f} px/m) and {out_yaml}")


if __name__ == "__main__":
    main()
