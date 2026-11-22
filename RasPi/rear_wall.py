"""Parking alignment from the unmasked REAR of one robot-frame LiDAR scan, and the
hallway centre for the leaving straight from the walls ahead and behind (2026-11-20).

This is orientation and position evidence only. It never clears an obstacle or
chooses a parking distance. The configured mounting rotation/reflection has already
been applied by the scan producer; no side-wall heading or learned offset is used.
"""
from dataclasses import dataclass
import math

from hallway_geometry import fit_wall, np, WALL_INLIER_TOLERANCE_CM


@dataclass(frozen=True)
class RearWallFit:
    distance_cm: float
    heading_deg: float  # chassis relative to the wall normal, positive = left


# A return this close to the fitted parking wall's line is part of that wall.
PARKING_WALL_TOLERANCE_CM = WALL_INLIER_TOLERANCE_CM + 1.0


def parking_wall_points(frame, fit):
    """Boolean array over the frame's points: True for a return on the fitted
    parking wall behind the robot (2026-11-18), or None without a fit.

    Used only while the robot backs into its parking spot, to keep the wall it is
    parking against from holding the backing (owner: "don't read the wall at the
    back as a problem since you will be close to that wall"). Anything that is
    not on that one straight line, a bin, a person, a box in front of the wall,
    still holds the robot.
    """
    if frame is None or fit is None or np is None or len(frame) == 0:
        return None
    u, v = frame.ys, -frame.xs
    angle = math.radians(-fit.heading_deg)
    residual = v * math.cos(angle) - u * math.sin(angle) - fit.distance_cm
    return (np.abs(residual) <= PARKING_WALL_TOLERANCE_CM) & (v > 0.0)


def fit_rear_wall(frame, geometry):
    return _fit_end_wall(frame, geometry, ahead=False)


def fit_front_wall(frame, geometry):
    """The wall straight ahead, fitted like the rear wall (2026-11-20): a long straight line
    across the robot's path, crossing its centreline. Distance from the LiDAR, heading
    positive = the chassis rotated left of the wall normal, as for the rear wall."""
    return _fit_end_wall(frame, geometry, ahead=True)


def _fit_end_wall(frame, geometry, ahead):
    if frame is None or np is None:
        return None
    # Rotate the coordinate axes, not the sensor mounting: u goes across the
    # wall, v goes towards it (backwards for the rear wall, forwards for the front
    # one). The wall is then a "left" line v=a+b*u. Both are proper rotations, so
    # the fitted angle has the same sign convention for either wall.
    u, v = (-frame.ys, frame.xs) if ahead else (frame.ys, -frame.xs)
    half_span = max(120.0, geometry.half_width_cm + 60.0)
    wall = fit_wall(u, v, "left", 10.0, behind_cm=half_span, ahead_cm=half_span,
                    min_span_cm=max(80.0, geometry.width_cm + 20.0))
    if wall is None:
        return None
    angle = math.radians(wall.angle_deg)
    residual = v * math.cos(angle) - u * math.sin(angle) - wall.distance_cm
    hits = u[(np.abs(residual) <= WALL_INLIER_TOLERANCE_CM)
             & (v > 0.0) & (np.abs(u) <= half_span)]
    # The broad surface must cross the rear centreline and cover both halves of
    # the approach. A wall step can hide one outer corner (the recorded station
    # does): orientation needs a long line, not a claim that every corner is clear.
    # Clearance is independently enforced by R/B/T and is never changed here.
    support = min(20.0, geometry.half_width_cm)
    if (int(np.sum(hits <= -support)) < 3 or int(np.sum(hits >= support)) < 3
            or int(np.sum(np.abs(hits) <= support)) < 5):
        return None
    corridor = np.sort(hits[(hits >= -support) & (hits <= support)])
    if len(corridor) < 2 or float(np.max(np.diff(corridor))) > 20.0:
        return None
    return RearWallFit(wall.distance_cm, round(-wall.angle_deg, 2))


# ---------------------------------------------------------------------------
# The hallway centre on a leaving straight (owner, 2026-11-20)
# ---------------------------------------------------------------------------
# "Instead of having the step for it with 8200 let's just make the lidar work for it. Make use
# of lidar to make sure that garby was center of the hallway for best accuracy." Leaving its
# parking spot GARBY drives straight across the hallway: the wall it parked against is behind
# it, the far wall ahead. The centre line of the hallway is their midpoint.
CENTRE_WALLS_AGREE_DEG = 3.0     # the wall ahead and the wall behind must be parallel
CENTRE_MIN_WIDTH_CM = 120.0      # as the hallway objects accept (scene_objects)
CENTRE_MAX_WIDTH_CM = 450.0


def crossing_centre_cm(front, rear, geometry):
    """Forward travel of the spin centre still to the midpoint between the wall ahead and the
    wall behind, along the robot's heading (cm, negative = past it), or None.

    The spin centre stands ``rotation_x_cm`` ahead of the LiDAR, so after the turn at the
    centre the LiDAR's lateral position in the hallway is the spin centre's. Needs both walls,
    parallel within CENTRE_WALLS_AGREE_DEG, a plausible hallway width between them. Position
    evidence for the executor's leaving straight only (C lines); never clearance.
    """
    if front is None or rear is None:
        return None
    if abs(front.heading_deg - rear.heading_deg) > CENTRE_WALLS_AGREE_DEG:
        return None
    width = front.distance_cm + rear.distance_cm
    if not CENTRE_MIN_WIDTH_CM <= width <= CENTRE_MAX_WIDTH_CM:
        return None
    cosine = math.cos(math.radians(0.5 * (front.heading_deg + rear.heading_deg)))
    return round((front.distance_cm - rear.distance_cm) / (2.0 * cosine) - geometry.rotation_x_cm, 1)
