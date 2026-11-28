"""Arducam IMX219 plate with GoPro-style fingers, for the Devastator.

Run with any Python that has CadQuery, for example the ultraFord environment:
    ~/Development/ultraFord/.venv/bin/python build_mount.py

Writes arducam_gopro_mount.stl and .step beside this file.

Axes: x is the width and the tilt axis, y is up, z points out of the lens.
The part stands on the y = 0 plane exactly as it should be printed: no supports.
"""
from pathlib import Path

import cadquery as cq

# ---- camera board (Raspberry Pi camera v2 layout, which the Arducam IMX219 copies) ----
HOLE_DX = 21.0        # hole spacing across the board
HOLE_DY = 12.5        # hole spacing along the board; measures as "about 13" with a ruler
BOARD_H = 23.9        # board length, ribbon edge to far edge
FAR_EDGE_TO_HOLE = 2.0  # far edge to the nearest hole row

# ---- plate ----
PLATE_W = 29.0
PLATE_T = 3.0
BOARD_LIFT = 1.0      # far edge of the board sits this far above the print bed plane
PLATE_H = BOARD_LIFT + FAR_EDGE_TO_HOLE + HOLE_DY + 4.0  # stops short of the ribbon connector

# ---- standoffs: the board has parts and the ribbon connector on its back ----
BOSS_D = 4.6
BOSS_H = 4.0
PILOT_D = 1.8         # an M2 screw cuts its own thread in this

# ---- GoPro fingers: two prongs, the camera side of the standard mount ----
PRONGS = 2
PRONG_T = 2.9         # standard is 3.0; printed slightly thin so it slides in
PRONG_GAP = 3.3
PIVOT_D = 5.2         # M5 thumbscrew
PRONG_R = 7.5
PIVOT_BACK = 10.0     # pivot centre behind the plate's back face
FLAT = 0.6            # shaved off the bottom of the round end so it sits on the bed


def boss(x, y, to_bed):
    """A standoff. Shaped so it prints without support when the part stands on y = 0."""
    r = BOSS_D / 2
    shape = cq.Workplane("XY").circle(r).extrude(BOSS_H)
    if to_bed:
        # a foot straight down to the bed
        shape = shape.union(cq.Workplane("XY").rect(BOSS_D, y, centered=(True, False)).extrude(BOSS_H).translate((0, -y, 0)))
    else:
        # a 45 degree point underneath, like an upside-down teardrop
        k = r * 0.7071
        shape = shape.union(cq.Workplane("XY").polyline([(-k, -k), (0, -r * 1.4142), (k, -k)]).close().extrude(BOSS_H))
    return shape.translate((x, y, PLATE_T))


def prong(x_centre):
    pivot_y = PRONG_R - FLAT
    side = (
        cq.Workplane("YZ")
        .moveTo(0, 0)
        .rect(2 * PRONG_R - FLAT, PIVOT_BACK, centered=False)   # y from 0 up, z from 0 toward +z
    )
    block = side.extrude(PRONG_T).translate((0, 0, -PIVOT_BACK))
    round_end = cq.Workplane("YZ").center(pivot_y, -PIVOT_BACK).circle(PRONG_R).extrude(PRONG_T)
    body = block.union(round_end)
    body = body.cut(cq.Workplane("XZ").rect(100, 100).extrude(50))  # nothing below the bed plane
    hole = cq.Workplane("YZ").center(pivot_y, -PIVOT_BACK).circle(PIVOT_D / 2).extrude(PRONG_T)
    return body.cut(hole).translate((x_centre - PRONG_T / 2, 0, 0))


def build():
    plate = (
        cq.Workplane("XY")
        .rect(PLATE_W, PLATE_H, centered=(True, False))
        .extrude(PLATE_T)
        .edges("|Z").edges(">Y").fillet(2.0)
    )
    y_far = BOARD_LIFT + FAR_EDGE_TO_HOLE
    y_near = y_far + HOLE_DY
    part = plate
    holes = []
    for x in (-HOLE_DX / 2, HOLE_DX / 2):
        part = part.union(boss(x, y_far, to_bed=True))
        part = part.union(boss(x, y_near, to_bed=False))
        holes += [(x, y_far), (x, y_near)]
    part = part.cut(cq.Workplane("XY").pushPoints(holes).circle(PILOT_D / 2).extrude(PLATE_T + BOSS_H))

    pitch = PRONG_T + PRONG_GAP
    first = -pitch * (PRONGS - 1) / 2
    for i in range(PRONGS):
        part = part.union(prong(first + i * pitch))
    return part


if __name__ == "__main__":
    here = Path(__file__).resolve().parent
    part = build()
    cq.exporters.export(part, str(here / "arducam_gopro_mount.stl"), tolerance=0.02, angularTolerance=0.1)
    cq.exporters.export(part, str(here / "arducam_gopro_mount.step"))
    box = part.val().BoundingBox()
    print(f"size: {box.xlen:.1f} wide x {box.ylen:.1f} tall x {box.zlen:.1f} deep mm")
    print(f"lowest point y = {box.ymin:.2f} (should be 0: it stands on the bed)")
    print(f"volume: {part.val().Volume() / 1000:.2f} cm3")
    print(f"solids: {part.solids().size()} (should be 1)")
