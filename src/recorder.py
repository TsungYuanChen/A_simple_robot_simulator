"""Record waypoints (joint positions + end-effector pose) and play them back.

Pure Python/numpy: no MuJoCo and no GUI code. The core computes the
end-effector pose for each waypoint and applies the played-back joint
positions to the simulation.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Waypoint:
    joints: tuple[float, ...]  # joint positions in model units (rad / m), in JointInfo order
    ee_frame: str | None = None  # end-effector label, e.g. "site: attachment_site"
    ee_pos: tuple[float, float, float] | None = None  # world frame, m
    ee_rpy: tuple[float, float, float] | None = None  # world frame, rad


def _smoothstep(u: float) -> float:
    """Ease in and out, so each move starts and stops without a jump in speed."""
    return u * u * (3.0 - 2.0 * u)


class Player:
    """Interpolates joint positions through a list of waypoints in joint space.

    The first move goes from `start` (the robot's pose when Play was pressed)
    to waypoint 1; every move takes `move_time` seconds.
    """

    def __init__(self, start, waypoints: list[Waypoint], move_time: float, loop: bool = False):
        if not waypoints:
            raise ValueError("Nothing to play: record at least one waypoint.")
        self.points = [np.asarray(start, dtype=float)] + [np.asarray(w.joints, dtype=float)
                                                         for w in waypoints]
        self.move_time = max(float(move_time), 1e-3)
        self.loop = loop
        self.n_waypoints = len(waypoints)

    def sample(self, t: float) -> tuple[np.ndarray, int, bool]:
        """Joint positions `t` seconds after Play.

        Returns (joint positions, index of the waypoint being moved to
        (0-based), finished). With loop on, after the last waypoint the
        motion continues to waypoint 1 and never finishes.
        """
        move = int(t // self.move_time)
        u = (t - move * self.move_time) / self.move_time
        if move < self.n_waypoints:
            a, b, target = self.points[move], self.points[move + 1], move
        elif not self.loop:
            return self.points[-1].copy(), self.n_waypoints - 1, True
        else:
            # Loop moves: last -> 1 -> 2 -> ... -> last -> 1 ...
            k = (move - self.n_waypoints) % self.n_waypoints
            if k == 0:
                a, b, target = self.points[-1], self.points[1], 0
            else:
                a, b, target = self.points[k], self.points[k + 1], k
        return a + (b - a) * _smoothstep(u), target, False
