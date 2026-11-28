"""Arducam IMX219 plate with GoPro-style fingers, for the Devastator.

Run with any Python that has CadQuery, for example the ultraFord environment:
    ~/Development/ultraFord/.venv/bin/python build_mount.py

Writes arducam_gopro_mount.stl and .step beside this file.

The plate sits above the mount like a GoPro camera does: two fingers hang down from its bottom
edge and drop between the three fingers of a standard mount. The pivot runs side to side, so the
camera tilts up and down through its whole range.

Axes: x is the width and the tilt axis, y is up, z points out of the lens.
The part lies on its back (z = 0) exactly as it should be printed: no supports.
"""
from pathlib import Path

import cadquery as cq

# ---- camera board (Raspberry Pi camera v2 layout, which the Arducam IMX219 copies) ----
HOLE_DX = 21.0          # hole spacing across the board
HOLE_DY = 12.5          # hole spacing along the board; reads as "about 13" on a ruler
FAR_EDGE_TO_HOLE = 2.0  # far edge of the board to the nearest hole row

# ---- plate ----
PLATE_W = 29.0
PLATE_T = 3.0
BOARD_LIFT = 1.0        # far edge of the board sits this far above y = 0
PLATE_TOP = BOARD_LIFT + FAR_EDGE_TO_HOLE + HOLE_DY + 4.0  # stops short of the ribbon connector
FOOT = 4.0              # the plate carries on this far below y = 0 to anchor the fingers

# ---- standoffs: the board has parts and the ribbon connector on its back ----
BOSS_D = 4.6
BOSS_H = 4.0
PILOT_D = 1.8           # an M2 screw cuts its own thread in this

# ---- GoPro fingers: two prongs, the camera side of the standard joint ----
PRONGS = 2
PRONG_T = 2.9           # standard is 3.0; printed slightly thin so it slides in
PRONG_GAP = 3.3         # the mount's middle finger goes here
PIVOT_D = 5.2           # M5 thumbscrew
PRONG_R = 7.5
PIVOT_DOWN = 12.5       # pivot centre below y = 0: clears the mount's finger tips under the foot
FLAT = 0.6              # shaved off the round end so it sits flat on the bed

PRONG_H = 2 * PRONG_R - FLAT   # how far the fingers stand up from the bed
PIVOT_Z = PRONG_R - FLAT


def prong(x_centre):
    """One finger: a wall standing on the bed, running down from y = 0 to a round end."""
    neck = cq.Workplane("XY").box(PRONG_T, PIVOT_DOWN, PRONG_H, centered=(True, False, False)).translate((0, -PIVOT_DOWN, 0))
    end = cq.Workplane("YZ").center(-PIVOT_DOWN, PIVOT_Z).circle(PRONG_R).extrude(PRONG_T / 2, both=True)
    body = neck.union(end)
    body = body.cut(cq.Workplane("XY").box(100, 100, 50, centered=(True, True, False)).translate((0, 0, -50)))
    hole = cq.Workplane("YZ").center(-PIVOT_DOWN, PIVOT_Z).circle(PIVOT_D / 2).extrude(PRONG_T, both=True)
    return body.cut(hole).translate((x_centre, 0, 0))


def build():
    plate = (
        cq.Workplane("XY")
        .box(PLATE_W, PLATE_TOP + FOOT, PLATE_T, centered=(True, False, False))
        .translate((0, -FOOT, 0))
        .edges("|Z").fillet(2.0)
    )
    part = plate

    y_far = BOARD_LIFT + FAR_EDGE_TO_HOLE
    holes = [(x, y) for x in (-HOLE_DX / 2, HOLE_DX / 2) for y in (y_far, y_far + HOLE_DY)]
    part = part.union(cq.Workplane("XY").workplane(offset=PLATE_T).pushPoints(holes).circle(BOSS_D / 2).extrude(BOSS_H))
    part = part.cut(cq.Workplane("XY").pushPoints(holes).circle(PILOT_D / 2).extrude(PLATE_T + BOSS_H))

    pitch = PRONG_T + PRONG_GAP
    first = -pitch * (PRONGS - 1) / 2
    span = pitch * (PRONGS - 1) + PRONG_T
    # A solid block on the plate's foot ties the fingers together and to the plate.
    part = part.union(cq.Workplane("XY").box(span, FOOT, PRONG_H, centered=(True, False, False)).translate((0, -FOOT, 0)))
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
    print(f"lowest point z = {box.zmin:.2f} (should be 0: it lies on the bed)")
    print(f"volume: {part.val().Volume() / 1000:.2f} cm3")
    print(f"solids: {part.solids().size()} (should be 1)")
