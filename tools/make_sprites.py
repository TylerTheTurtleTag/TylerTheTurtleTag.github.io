"""Make the TurtleTag game sprites from the two Onshape top-view screenshots.

Usage:  python tools/make_sprites.py HAT_SCREENSHOT.png TYLER_SCREENSHOT.png

For each screenshot this
  1. paints over the small CAD origin marker with the surrounding colour,
  2. rotates the view so the wheel axle is exactly vertical (forward = +x),
  3. makes the white background transparent (also through the plate holes),
     with soft, colour-decontaminated edges,
  4. drops stray bits outside the robot (the hat shot has a view-cube corner),
  5. crops, rescales to 1000 px per metre and writes img/game/*.png.
It prints the anchor (axle midpoint) and geometry that game/sim.js uses.
Scale comes from the TurtleBot3 Burger wheel separation, 0.160 m.
"""
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage

WHEEL_SEPARATION = 0.160   # m, centre to centre (Burger)
OUT_PX_PER_M = 1000.0
ROOT = Path(__file__).resolve().parent.parent


def find_dot(rgb, approx, radius=40):
    """Centre of the white origin ring near `approx`."""
    x0, y0 = approx
    win = rgb[y0 - radius:y0 + radius, x0 - radius:x0 + radius].min(axis=2)
    ys, xs = np.nonzero(win >= 200)
    return xs.mean() + x0 - radius, ys.mean() + y0 - radius


def paint_over(rgb, centre, r_fill=15, r_ring=(17, 22)):
    h, w, _ = rgb.shape
    yy, xx = np.mgrid[0:h, 0:w]
    d = np.hypot(xx - centre[0], yy - centre[1])
    ring = (d >= r_ring[0]) & (d <= r_ring[1])
    rgb[d <= r_fill] = rgb[ring].mean(axis=0).astype(rgb.dtype)
    return rgb


def wheel_centres(rgb):
    """Centres of the top and bottom tyres from their outer tread rows."""
    nonwhite = rgb.min(axis=2) < 235
    nonwhite[:, int(rgb.shape[1] * 0.95):] = False      # ignore the view-cube corner
    rows = np.nonzero(nonwhite.any(axis=1))[0]
    top_row, bot_row = rows.min() + 7, rows.max() - 7
    centres = []
    for row, step in ((top_row, 1), (bot_row, -1)):
        xs = np.nonzero(nonwhite[row])[0]
        col = xs.max() - 25
        ys = np.nonzero(nonwhite[:, col])[0]
        ys = ys if step == 1 else ys[::-1]
        run = [ys[0]]
        for y in ys[1:]:
            if y != run[-1] + step:
                break
            run.append(y)
        centres.append(((xs.min() + xs.max()) / 2.0, (min(run) + max(run)) / 2.0))
    return centres


def make(path, dot_approx, out_name, hat=False):
    rgb = np.asarray(Image.open(path).convert("RGB")).copy()
    rgb = paint_over(rgb, find_dot(rgb, dot_approx))

    (tx, ty), (bx, by) = wheel_centres(rgb)
    tilt = np.degrees(np.arctan2(tx - bx, by - ty))     # >0: top tyre leans right
    axle = ((tx + bx) / 2.0, (ty + by) / 2.0)
    px_per_m = np.hypot(tx - bx, by - ty) / WHEEL_SEPARATION
    img = Image.fromarray(rgb).rotate(tilt, resample=Image.BICUBIC,
                                      center=axle, fillcolor=(255, 255, 255))
    rgb = np.asarray(img).astype(float)

    # white -> transparent, soft edges, decontaminated colour
    mn, mx = rgb.min(axis=2), rgb.max(axis=2)
    neutral = (mx - mn) <= 24                         # saturated colour is never background
    alpha = np.where(neutral, np.clip((250.0 - mn) / 25.0, 0.0, 1.0), 1.0)
    # The CAD outline is a dark line anti-aliased into white, which leaves light grey
    # pixels at the edge. Next to the background, un-blend those against a dark ink
    # (value 25) so the edge fades out instead of leaving a light rim.
    near_bg = ndimage.distance_transform_edt(alpha > 0.05) <= 5.0
    band = near_bg & neutral & (alpha > 0.05)
    alpha[band] = np.clip((255.0 - mn[band]) / 230.0, 0.0, 1.0)
    safe = np.maximum(alpha, 1e-3)[..., None]
    rgb = np.clip((rgb - (1.0 - alpha[..., None]) * 255.0) / safe, 0, 255)

    # keep the robot, drop stray specks outside it
    labels, n = ndimage.label(alpha > 0.05)
    sizes = ndimage.sum(np.ones_like(alpha), labels, index=range(1, n + 1))
    main = int(np.argmax(sizes)) + 1
    ys, xs = np.nonzero(labels == main)
    x0, x1, y0, y1 = xs.min(), xs.max(), ys.min(), ys.max()
    keep = np.zeros(n + 1, bool)
    for lab, sl in enumerate(ndimage.find_objects(labels), start=1):
        if sl and sl[0].start >= y0 and sl[0].stop <= y1 + 1 and sl[1].start >= x0 and sl[1].stop <= x1 + 1:
            keep[lab] = True
    alpha[~keep[labels]] = 0.0

    pad = 3
    x0, y0, x1, y1 = x0 - pad, y0 - pad, x1 + pad + 1, y1 + pad + 1
    rgba = np.dstack([rgb, alpha * 255.0])[y0:y1, x0:x1].round().astype(np.uint8)
    sprite = Image.fromarray(rgba, "RGBA")
    scale = OUT_PX_PER_M / px_per_m
    size = (round(sprite.width * scale), round(sprite.height * scale))
    sprite = sprite.convert("RGBa").resize(size, Image.LANCZOS).convert("RGBA")
    sprite.save(ROOT / "img" / "game" / out_name, optimize=True)

    info = {
        "file": f"img/game/{out_name}",
        "size_px": list(size),
        "px_per_m": OUT_PX_PER_M,
        "anchor_px": [round((axle[0] - x0) * scale, 1), round((axle[1] - y0) * scale, 1)],
        "tilt_corrected_deg": round(float(tilt), 3),
        "source_px_per_m": round(float(px_per_m), 1),
    }
    if hat:
        a = np.asarray(img).astype(int)
        blue = (a[:, :, 2] > 120) & (a[:, :, 0] < 110) & (a[:, :, 1] < 110)
        bys, bxs = np.nonzero(blue)
        cx, cy = (bxs.min() + bxs.max()) / 2.0, (bys.min() + bys.max()) / 2.0
        info["hat_ellipse_m"] = {
            "centre_x": round((cx - axle[0]) / px_per_m, 4),     # + forward
            "centre_y": round(-(cy - axle[1]) / px_per_m, 4),    # + left
            "semi_x": round((bxs.max() - bxs.min()) / 2.0 / px_per_m, 4),
            "semi_y": round((bys.max() - bys.min()) / 2.0 / px_per_m, 4),
        }
    info["body_m"] = {                                  # extent around the axle
        "back": round((axle[0] - (x0 + pad)) / px_per_m, 4),
        "front": round(((x1 - pad - 1) - axle[0]) / px_per_m, 4),
        "half_width": round(((y1 - pad - 1) - (y0 + pad)) / 2.0 / px_per_m, 4),
    }
    return info


if __name__ == "__main__":
    hat_png, tyler_png = sys.argv[1], sys.argv[2]
    print(json.dumps({
        "hat_robot": make(hat_png, (815, 765), "hat-robot.png", hat=True),
        "tyler": make(tyler_png, (546, 764), "tyler.png"),
    }, indent=2))
