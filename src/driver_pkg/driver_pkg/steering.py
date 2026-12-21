"""Shared Ackermann geometry for signed rear-axle centre radii."""

from dataclasses import dataclass
import math
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from dotenv import load_dotenv


@dataclass(frozen=True)
class SteeringGeometry:
    wheelbase: float
    pivot_track: float
    inward_limit: float
    outward_limit: float

    @classmethod
    def from_config(cls):
        path = Path(__file__).resolve().parents[2] / 'config.env'
        if not path.exists():
            path = Path(get_package_share_directory('driver_pkg')) / 'config.env'
        load_dotenv(path)
        return cls(float(os.environ['L']), float(os.environ['K1']),
                   float(os.environ['STEERING_INWARD_LIMIT']),
                   float(os.environ['STEERING_OUTWARD_LIMIT']))

    @property
    def min_radius(self):
        """Both wheels must stay within their steering stops."""
        half_track = self.pivot_track / 2
        return max(self.wheelbase / math.tan(self.inward_limit) + half_track,
                   self.wheelbase / math.tan(self.outward_limit) - half_track)

    def clamp_radius(self, radius):
        """Preserve turn direction and straight travel, ignoring invalid commands."""
        if radius == 0 or math.isnan(radius):
            return None
        return math.copysign(max(abs(radius), self.min_radius), radius)
