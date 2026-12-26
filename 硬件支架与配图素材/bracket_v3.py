"""Editable CadQuery model for the XT-M60 and H30 mounting bracket.

Dimensions are in mm. Assembly axes are X forward, Y left, Z up.
X=0 is the front of the radar model, and Z=0 is the bracket underside.
Run with Python 3.12 and CadQuery 2.8 to regenerate the STEP and print STL.
"""
from pathlib import Path
import argparse

import cadquery as cq


RADAR_WIDTH = 38.5
RADAR_HEIGHT = 65.0
RADAR_BASE_Z = 12.0
TOP_AIR_GAP = 8.0
TRAY_THICKNESS = 7.0
FRONT_X = -4.0
BASE_REAR_X = -50.0
IMU_CENTER_X = -31.5
IMU_HOLES_X = 26.0
IMU_HOLES_Y = 49.5
IMU_CLEARANCE_DIAMETER = 3.5
RADAR_BOLT_X = -33.63
RADAR_BOLT_Z = RADAR_BASE_Z + 33.06
RADAR_BOLT_DIAMETER = 7.2
RADAR_BOLT_SLOT_TRAVEL = 2.4

# The reference XT-M60 STEP has a coaxial bore here. Verify the instrument's
# actual thread and usable blind depth before selecting a second fastener.
RADAR_BOTTOM_BOLT_X = -36.45
RADAR_BOTTOM_BOLT_Y = 0.0
RADAR_BOTTOM_CLEARANCE_DIAMETER = 7.2
BOTTOM_COUNTERBORE_DIAMETER = 18.0
BOTTOM_COUNTERBORE_DEPTH = 6.5

TRAY_BOTTOM = RADAR_BASE_Z + RADAR_HEIGHT + TOP_AIR_GAP
TRAY_TOP = TRAY_BOTTOM + TRAY_THICKNESS
EXPORT_NAME = "XT-M60_H30_bracket_V3"


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def xz_prism(profile, y0, y1):
    wire = cq.Wire.makePolygon([cq.Vector(x, y0, z) for x, z in profile], close=True)
    return cq.Solid.extrudeLinear(wire, [], cq.Vector(0, y1 - y0, 0))


def cylinder(origin, axis, diameter, length):
    return cq.Solid.makeCylinder(diameter / 2.0, length, cq.Vector(*origin), cq.Vector(*axis))


def imu_holes():
    return [
        (IMU_CENTER_X + x_sign * IMU_HOLES_X / 2, y_sign * IMU_HOLES_Y / 2)
        for x_sign in (-1, 1)
        for y_sign in (-1, 1)
    ]


def make_bracket():
    # The flat front edges share one plane so the frame has a broad print footprint.
    base = box(BASE_REAR_X, FRONT_X, -28, 28, 0, RADAR_BASE_Z)
    tray = box(IMU_CENTER_X - 25.5, FRONT_X, -33, 33, TRAY_BOTTOM, TRAY_TOP)
    inner = RADAR_WIDTH / 2.0 + 0.75
    right_outer = -24.6
    profile = [
        (FRONT_X, RADAR_BASE_Z - 1), (-47, RADAR_BASE_Z - 1), (-47, 17),
        (-43, 25), (-43, 53), (-36, TRAY_BOTTOM - 12),
        (-30, TRAY_BOTTOM + 1), (FRONT_X, TRAY_BOTTOM + 1),
    ]
    left = xz_prism(profile, inner, 25.5)
    right = xz_prism(profile, right_outer, -inner)
    # The pad seats on the actual side surface with the 1/4-20 tripod thread.
    pad = cylinder((RADAR_BOLT_X, -inner - 0.25, RADAR_BOLT_Z), (0, 1, 0),
                   16.0, inner + 0.25 - RADAR_WIDTH / 2)
    body = base.fuse(left, right, tray, pad).clean()

    x0 = RADAR_BOLT_X - RADAR_BOLT_SLOT_TRAVEL / 2
    x1 = RADAR_BOLT_X + RADAR_BOLT_SLOT_TRAVEL / 2
    radius = RADAR_BOLT_DIAMETER / 2
    slot = box(x0, x1, -29, -18, RADAR_BOLT_Z - radius, RADAR_BOLT_Z + radius)
    for x in (x0, x1):
        slot = slot.fuse(cylinder((x, -29, RADAR_BOLT_Z), (0, 1, 0),
                                  RADAR_BOLT_DIAMETER, 11))
    body = body.cut(slot)

    # Drill from the underside, leaving a flat annular seat for a washer.
    bottom_axis = (RADAR_BOTTOM_BOLT_X, RADAR_BOTTOM_BOLT_Y, -1.0)
    clearance = cylinder(bottom_axis, (0, 0, 1),
                         RADAR_BOTTOM_CLEARANCE_DIAMETER, RADAR_BASE_Z + 2.0)
    counterbore = cylinder(bottom_axis, (0, 0, 1),
                          BOTTOM_COUNTERBORE_DIAMETER, BOTTOM_COUNTERBORE_DEPTH + 1.0)
    body = body.cut(clearance, counterbore)

    # The M3 hex nuts slide in from the tray edges; the slot walls retain the flats.
    for x, y in imu_holes():
        hole = cylinder((x, y, TRAY_BOTTOM - 1), (0, 0, 1), IMU_CLEARANCE_DIAMETER,
                        TRAY_THICKNESS + 2)
        reach = abs(y) - 3.35
        ymin, ymax = (reach, 34) if y > 0 else (-34, -reach)
        trap = box(x - 2.9, x + 2.9, ymin, ymax, TRAY_TOP - 4.9, TRAY_TOP - 2.1)
        body = body.cut(hole, trap)

    usb_notch = box(IMU_CENTER_X - 27, IMU_CENTER_X - 22, -9, 9,
                    TRAY_TOP - 2.0, TRAY_TOP + 1)
    body = body.cut(usb_notch).clean()
    if len(body.Solids()) != 1 or not body.isValid():
        raise ValueError("The bracket must be one valid solid")
    return body


def print_orientation(shape):
    return shape.rotate((0, 0, 0), (0, 1, 0), 90).translate((0, 0, FRONT_X))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parent)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    bracket = make_bracket()
    cq.exporters.export(bracket, str(args.output_dir / f"{EXPORT_NAME}.step"))
    cq.exporters.export(print_orientation(bracket), str(args.output_dir / f"{EXPORT_NAME}.stl"),
                        tolerance=0.06, angularTolerance=0.12)
    b = bracket.BoundingBox()
    print(f"Bracket assembly envelope: {b.xlen:.1f} x {b.ylen:.1f} x {b.zlen:.1f} mm")
    print(f"Solid volume: {bracket.Volume() / 1000:.1f} cubic cm")


if __name__ == "__main__":
    main()

