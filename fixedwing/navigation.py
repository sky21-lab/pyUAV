"""Short local waypoint legs for the desktop simulator, in north/east metres."""

from dataclasses import dataclass
from math import atan2, hypot, isfinite, pi, radians


def number(value, lower, upper):
    return type(value) in (float, int) and isfinite(value) and lower <= value <= upper


@dataclass(frozen=True)
class Mission:
    latitude: float = 53.35
    longitude: float = -6.33
    capture_m: float = 60.0
    points: tuple = ((550, 0), (820, 600), (300, 930), (-130, 480))

    def __post_init__(self):
        if not number(self.latitude, -80, 80) or not number(self.longitude, -180, 180):
            raise ValueError("Check map origin (latitude ±80°, longitude ±180°)")
        if not number(self.capture_m, 5, 250):
            raise ValueError("Set waypoint capture radius between 5 and 250 m")
        if (
            not isinstance(self.points, (list, tuple))
            or not 1 <= len(self.points) <= 24
        ):
            raise ValueError("Provide 1 to 24 waypoints")
        for p in self.points:
            if (
                not isinstance(p, (list, tuple))
                or len(p) != 2
                or not all(number(v, -10000, 10000) for v in p)
            ):
                raise ValueError("Each waypoint needs north and east within ±10 km")
        object.__setattr__(self, "points", tuple(map(tuple, self.points)))


class WaypointNavigator:
    """Track ordered horizontal targets. Continue on the final commanded heading."""

    def __init__(self, mission, scenario):
        if scenario.mode == "open" or any(
            (
                scenario.climb,
                scenario.radius,
                scenario.heading_step,
                scenario.speed_step,
                scenario.height_step,
            )
        ):
            raise ValueError(
                "Use closed-loop level trim and zero command steps for waypoints"
            )
        self.mission = mission
        self.arrivals = []
        self.heading = None
        self.last = 0.0

    def __call__(self, s, trim, time, x):
        if self.heading is None:
            self.heading = float(trim.x[5])
        while len(self.arrivals) < len(self.mission.points):
            north, east = self.mission.points[len(self.arrivals)]
            dn, de = north - x[0], east - x[1]
            if hypot(dn, de) <= self.mission.capture_m:
                self.arrivals.append(time)
                continue
            # Slew the shortest signed heading change through the existing LQR.
            error = (atan2(de, dn) - self.heading + pi) % (2 * pi) - pi
            limit = (
                radians(s.waypoint_rate) * (time - self.last) if s.waypoint_rate else pi
            )
            self.heading += min(limit, max(-limit, error))
            break
        self.last = time
        return s.speed, s.altitude, self.heading
