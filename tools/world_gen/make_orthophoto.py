"""Generate the synthetic orthophoto that the `fields` world is paved with.

Usage (from the repo root; the output is committed, so this is only needed
to change the scenery):
    python3 tools/world_gen/make_orthophoto.py

Writes drone_sim/models/fields_ortho/materials/textures/fields_ortho.jpg and
the georeference next to the model (georef.json). The image is north-up: its
top edge is north, its right edge east, like a map. Everything is drawn from
a seeded RNG, so the same seed gives the same picture.

The scenery is farmland seen from above: parcels with crop rows, roads,
buildings, trees and parked vehicles. It only has to do two things for the
map-matcher: offer plenty of corners, and not repeat itself, so that a patch
seen by the camera fits in exactly one place.
"""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

MODEL_DIR = (
    Path(__file__).resolve().parents[2] / "ros2_ws/src/drone_sim/models/fields_ortho"
)
TEXTURE = "materials/textures/fields_ortho.jpg"

SIZE_PX = 2048
METRES_PER_PIXEL = 0.1
# Geodetic position of the world origin: the same as PX4's default world.
ORIGIN_LATITUDE_DEG = 47.397971057728974
ORIGIN_LONGITUDE_DEG = 8.546163739800146

# BGR colours.
FIELD_COLOURS = [
    (60, 120, 70),
    (70, 140, 95),
    (55, 105, 60),
    (80, 150, 140),
    (95, 160, 175),
    (70, 110, 140),
    (90, 125, 150),
    (60, 95, 110),
    (110, 170, 120),
    (75, 135, 60),
]
ROOF_COLOURS = [
    (60, 70, 170),
    (70, 80, 150),
    (140, 140, 145),
    (90, 95, 100),
    (160, 170, 185),
    (50, 60, 120),
    (120, 110, 95),
]
VEHICLE_COLOURS = [
    (230, 230, 230),
    (30, 30, 35),
    (40, 40, 190),
    (180, 80, 40),
    (60, 170, 200),
    (120, 120, 125),
]


def metres(value: float) -> int:
    return max(1, round(value / METRES_PER_PIXEL))


def parcels(rng, x0, y0, x1, y1, out) -> None:
    """Split the area into field parcels by recursive, slightly uneven cuts."""
    width, height = x1 - x0, y1 - y0
    small = max(width, height) < metres(55)
    if small and (max(width, height) < metres(22) or rng.random() < 0.5):
        out.append((x0, y0, x1, y1))
        return
    if width >= height:
        cut = x0 + int(width * rng.uniform(0.35, 0.65))
        parcels(rng, x0, y0, cut, y1, out)
        parcels(rng, cut, y0, x1, y1, out)
    else:
        cut = y0 + int(height * rng.uniform(0.35, 0.65))
        parcels(rng, x0, y0, x1, cut, out)
        parcels(rng, x0, cut, x1, y1, out)


def draw_parcel(rng, image, box) -> None:
    """Fill one parcel with its crop: a colour, rows at some angle, mottling."""
    x0, y0, x1, y1 = box
    height, width = y1 - y0, x1 - x0
    colour = np.array(FIELD_COLOURS[rng.integers(len(FIELD_COLOURS))], np.float32)
    colour += rng.normal(0.0, 8.0, 3)

    ys, xs = np.mgrid[0:height, 0:width].astype(np.float32)
    angle = rng.uniform(0.0, np.pi)
    period = metres(rng.uniform(0.8, 2.5))
    rows = np.sin((xs * np.cos(angle) + ys * np.sin(angle)) * 2.0 * np.pi / period)
    mottle = cv2.GaussianBlur(
        rng.normal(0.0, 1.0, (height, width)).astype(np.float32), (0, 0), metres(1.5)
    )
    mottle /= max(float(np.abs(mottle).max()), 1e-6)
    shade = 1.0 + rng.uniform(0.03, 0.12) * rows + 0.18 * mottle
    image[y0:y1, x0:x1] = colour[None, None, :] * shade[:, :, None]
    # Field boundary: a strip of rough grass.
    cv2.rectangle(image, (x0, y0), (x1 - 1, y1 - 1), (50, 90, 60), metres(0.6))


def rotated_box(centre, size, angle_deg) -> np.ndarray:
    return cv2.boxPoints((centre, size, angle_deg)).astype(np.int32)


def draw_roads(rng, image) -> list[tuple[np.ndarray, np.ndarray]]:
    """A few straight roads right across the scene; returns their centre lines."""
    roads = []
    for _ in range(5):
        if rng.random() < 0.5:
            a = np.array([0.0, rng.uniform(0.1, 0.9) * SIZE_PX])
            b = np.array([SIZE_PX - 1.0, rng.uniform(0.1, 0.9) * SIZE_PX])
        else:
            a = np.array([rng.uniform(0.1, 0.9) * SIZE_PX, 0.0])
            b = np.array([rng.uniform(0.1, 0.9) * SIZE_PX, SIZE_PX - 1.0])
        paved = rng.random() < 0.6
        width = metres(rng.uniform(4.5, 7.0) if paved else rng.uniform(2.5, 3.5))
        colour = (105, 105, 105) if paved else (120, 150, 175)
        pa, pb = tuple(int(v) for v in a), tuple(int(v) for v in b)
        cv2.line(image, pa, pb, colour, width, cv2.LINE_AA)
        if paved:
            # Dashed centre line.
            length = float(np.linalg.norm(b - a))
            step = metres(6.0)
            for start in range(0, int(length), step):
                p = a + (b - a) * (start / length)
                q = a + (b - a) * (min(start + metres(3.0), length) / length)
                cv2.line(
                    image,
                    tuple(int(v) for v in p),
                    tuple(int(v) for v in q),
                    (225, 225, 225),
                    metres(0.25),
                    cv2.LINE_AA,
                )
        roads.append((a, b))
    return roads


def draw_buildings(rng, image) -> None:
    for _ in range(70):
        centre = (rng.uniform(0, SIZE_PX), rng.uniform(0, SIZE_PX))
        size = (metres(rng.uniform(5.0, 16.0)), metres(rng.uniform(4.0, 10.0)))
        angle = rng.uniform(0.0, 180.0)
        colour = ROOF_COLOURS[rng.integers(len(ROOF_COLOURS))]
        # Yard, then a shadow to the north-east, then the roof with its ridge.
        yard = (size[0] + metres(6.0), size[1] + metres(6.0))
        cv2.fillPoly(image, [rotated_box(centre, yard, angle)], (135, 150, 160))
        shadow = (centre[0] + metres(0.8), centre[1] - metres(0.8))
        cv2.fillPoly(image, [rotated_box(shadow, size, angle)], (35, 40, 40))
        cv2.fillPoly(image, [rotated_box(centre, size, angle)], colour)
        ridge = (size[0], metres(0.3))
        lighter = tuple(min(255, c + 35) for c in colour)
        cv2.fillPoly(image, [rotated_box(centre, ridge, angle)], lighter)


def draw_trees(rng, image) -> None:
    for _ in range(900):
        centre = (int(rng.uniform(0, SIZE_PX)), int(rng.uniform(0, SIZE_PX)))
        radius = metres(rng.uniform(0.8, 3.2))
        green = int(rng.uniform(55, 110))
        cv2.circle(
            image,
            (centre[0] + radius // 3, centre[1] - radius // 3),
            radius,
            (30, 45, 35),
            -1,
        )
        cv2.circle(image, centre, radius, (35, green, 40), -1, cv2.LINE_AA)
        highlight = (centre[0] - radius // 3, centre[1] + radius // 4)
        cv2.circle(image, highlight, max(1, radius // 2), (55, green + 35, 60), -1)


def draw_vehicles(rng, image, roads) -> None:
    """Vehicles parked along the roads and scattered equipment in the fields."""
    for _ in range(160):
        if rng.random() < 0.6:
            a, b = roads[rng.integers(len(roads))]
            along = rng.uniform(0.0, 1.0)
            direction = (b - a) / np.linalg.norm(b - a)
            normal = np.array([-direction[1], direction[0]])
            centre = a + (b - a) * along + normal * metres(rng.uniform(-6.0, 6.0))
            angle = np.degrees(np.arctan2(direction[1], direction[0]))
        else:
            centre = rng.uniform(0, SIZE_PX, 2)
            angle = rng.uniform(0.0, 180.0)
        size = (metres(rng.uniform(3.8, 6.5)), metres(rng.uniform(1.7, 2.4)))
        colour = VEHICLE_COLOURS[rng.integers(len(VEHICLE_COLOURS))]
        centre = (float(centre[0]), float(centre[1]))
        cv2.fillPoly(image, [rotated_box(centre, size, angle)], colour)
        cabin = (size[0] * 0.45, size[1] * 0.8)
        cv2.fillPoly(image, [rotated_box(centre, cabin, angle)], (40, 35, 30))


def make_orthophoto(seed: int) -> np.ndarray:
    rng = np.random.default_rng(seed)
    image = np.zeros((SIZE_PX, SIZE_PX, 3), np.float32)

    boxes: list[tuple[int, int, int, int]] = []
    parcels(rng, 0, 0, SIZE_PX, SIZE_PX, boxes)
    for box in boxes:
        draw_parcel(rng, image, box)
    image = np.clip(image, 0, 255).astype(np.uint8)

    roads = draw_roads(rng, image)
    draw_buildings(rng, image)
    draw_trees(rng, image)
    draw_vehicles(rng, image, roads)

    # Fine grain, then a touch of blur: no detail finer than a pixel survives
    # in a real orthophoto either.
    grain = rng.normal(0.0, 5.0, image.shape[:2]).astype(np.float32)
    image = np.clip(image.astype(np.float32) + grain[:, :, None], 0, 255)
    return cv2.GaussianBlur(image.astype(np.uint8), (0, 0), 0.7)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--seed", type=int, default=7)
    args = parser.parse_args()

    texture = MODEL_DIR / TEXTURE
    texture.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(
        str(texture), make_orthophoto(args.seed), [cv2.IMWRITE_JPEG_QUALITY, 92]
    )

    georef = {
        "image": TEXTURE,
        "seed": args.seed,
        "metres_per_pixel": METRES_PER_PIXEL,
        "width_px": SIZE_PX,
        "height_px": SIZE_PX,
        # World coordinates (east, north) of the image centre. Pixel columns
        # run east, pixel rows run south.
        "centre_east_m": 0.0,
        "centre_north_m": 0.0,
        "origin_latitude_deg": ORIGIN_LATITUDE_DEG,
        "origin_longitude_deg": ORIGIN_LONGITUDE_DEG,
    }
    (MODEL_DIR / "georef.json").write_text(json.dumps(georef, indent=2) + "\n")
    print(f"wrote {texture} ({texture.stat().st_size / 1e6:.1f} MB) and georef.json")


if __name__ == "__main__":
    main()
