"""Map printer coordinates in millimetres to Gazebo joint positions in metres.

Bed slinger layout (see simulation/gazebo/models/tokos_printer/model.sdf):
  x_joint moves the carriage, so joint = X - half bed width.
  y_joint moves the bed. Raising Y moves the bed toward the front, so joint = half bed depth - Y.
  z_joint moves the gantry up, so joint = Z.
"""
from __future__ import annotations


def mm_to_joint_m(x_mm: float, y_mm: float, z_mm: float,
                  bed_x_mm: float = 220.0, bed_y_mm: float = 220.0) -> tuple[float, float, float]:
    return (x_mm / 1000.0 - bed_x_mm / 2000.0,
            bed_y_mm / 2000.0 - y_mm / 1000.0,
            z_mm / 1000.0)
