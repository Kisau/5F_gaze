#!/usr/bin/python3
"""Apply the six red additions and three purple removals from the user's photo."""
from pathlib import Path
import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent
SOURCE = ROOT / 'upstream_native_nav2/maps/map_20261212_034225.pgm'
PHOTO = Path('/home/ee720a/Downloads/S__76652546.jpg')
OUT = ROOT / 'map_edited.pgm'
PREVIEW = ROOT / 'gazebo_map_topdown_edited.png'

# SIFT/RANSAC alignment of the previous 2x PNG to the marked photograph:
# photo_x = 1.57217 * map_x + 34.37; photo_y = 1.57217 * map_y + 43.09.
SCALE = 1.57217
OFFSET_X = 34.37
OFFSET_Y = 43.09


def map_point(x, y):
    return (round((x - OFFSET_X) / SCALE), round((y - OFFSET_Y) / SCALE))


def main():
    source = cv2.imread(str(SOURCE), cv2.IMREAD_GRAYSCALE)
    photo = cv2.imread(str(PHOTO))
    if source is None or photo is None:
        raise FileNotFoundError('Original map or annotated photograph missing')
    edited = source.copy()

    # Clear each purple rectangle's interior, leaving its label outside.
    remove_boxes = [(19, 833, 155, 966), (1267, 492, 1418, 642),
                    (1155, 680, 1258, 868)]
    for x0, y0, x1, y1 in remove_boxes:
        a, b = map_point(x0, y0), map_point(x1, y1)
        cv2.rectangle(edited, a, b, 254, -1)

    # Isolate the six line strokes; the number circles lie outside these ROIs.
    hsv = cv2.cvtColor(photo, cv2.COLOR_BGR2HSV)
    red = (cv2.inRange(hsv, (0, 80, 40), (12, 255, 255)) |
           cv2.inRange(hsv, (170, 80, 40), (179, 255, 255)))
    line_rois = [
        (455, 570, 465, 650),    # 1: curved wall
        (499, 705, 517, 733),    # 2: curved wall to vertical
        (512, 832, 519, 852),    # 3: lower vertical gap
        (599, 466, 606, 770),    # 4: long vertical wall
        (1038, 351, 1093, 358),  # 5: upper right horizontal wall
        (155, 872, 168, 916),    # 6: lower left corner
    ]
    additions = np.zeros_like(red)
    for x0, y0, x1, y1 in line_rois:
        additions[y0:y1, x0:x1] = red[y0:y1, x0:x1]
    # Red stroke antialiasing is captured by a one-pixel dilation before
    # downsampling to the 0.05 m map resolution.
    additions = cv2.dilate(additions, np.ones((3, 3), np.uint8))
    transform = np.array([[1/SCALE, 0, -OFFSET_X/SCALE],
                          [0, 1/SCALE, -OFFSET_Y/SCALE]], dtype=np.float32)
    wall_pixels = cv2.warpAffine(additions, transform,
                                 (source.shape[1], source.shape[0]),
                                 flags=cv2.INTER_NEAREST)
    edited[wall_pixels > 0] = 0

    # Extend the stroke ends into the neighboring existing gray walls where
    # the hand-drawn red lines stop a few pixels short.
    joins = [
        ((462, 570), (465, 560)),
        ((502, 709), (506, 701)),
        ((515, 729), (516, 741)),
        ((515, 848), (516, 859)),
        ((601, 468), (595, 419)),
        ((604, 767), (607, 784)),
        ((1039, 354), (1015, 354)),
        ((1090, 354), (1091, 352)),
        ((158, 873), (154, 864)),
        ((165, 913), (166, 944)),
    ]
    for p0, p1 in joins:
        cv2.line(edited, map_point(*p0), map_point(*p1), 0, 1)

    cv2.imwrite(str(OUT), edited)
    preview = np.full((*edited.shape, 3), (227, 237, 240), dtype=np.uint8)
    preview[edited <= 89] = (145, 125, 89)
    cv2.imwrite(str(PREVIEW), cv2.resize(preview, None, fx=2, fy=2,
                                        interpolation=cv2.INTER_NEAREST))
    (ROOT / 'map_edited.yaml').write_text(yaml.safe_dump({
        'image': OUT.name, 'mode': 'trinary', 'resolution': 0.05,
        'origin': [-4.69, -11.7, 0], 'negate': 0,
        'occupied_thresh': 0.65, 'free_thresh': 0.19}, sort_keys=False))
    print(f'Wrote {OUT.name}, map_edited.yaml, {PREVIEW.name}')


if __name__ == '__main__':
    main()
