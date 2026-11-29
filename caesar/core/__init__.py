"""Public trajectory calculation API; retained as a stable import path."""
from .clsTrajectoryCalculation import (
    WellTrajectory, target_reached, spatial_angle, gamma_factor,
    deg2rad, rad2deg, normalize_angle_deg, normalize_angle_rad,
)
__all__ = ["WellTrajectory", "target_reached", "spatial_angle", "gamma_factor",
           "deg2rad", "rad2deg", "normalize_angle_deg", "normalize_angle_rad"]
