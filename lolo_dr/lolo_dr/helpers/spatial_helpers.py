#!/usr/bin/env python3

# General imports
import math

import numpy as np

# Functions fo converting between ENU yaw and compass heading
def normalize_angle_rad(angle: float) -> float:
    """Normalize angle to [-π, π)."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def normalize_angle_deg(angle: float) -> float:
    """Normalize angle to [0, 360).

    Headings go out in a Float32, which rounds anything within half a float32 ulp of 360
    (about 1.53e-5) up to 360.0, and % gives 360.0 for a tiny negative angle,
    so both come back as 0.0.
    """
    wrapped = angle % 360.0
    return 0.0 if np.float32(wrapped) >= 360.0 else wrapped


# --- Conversion Functions ---
def heading_to_yaw(heading_deg: float) -> float:
    """Convert heading in degrees (North=0°, East=90°) to ENU yaw in radians."""
    yaw = math.radians(90 - heading_deg)
    return normalize_angle_rad(yaw)


def yaw_to_heading(yaw_rad: float) -> float:
    """Convert ENU yaw in radians to heading in degrees."""
    heading = 90 - math.degrees(yaw_rad)
    return normalize_angle_deg(heading)