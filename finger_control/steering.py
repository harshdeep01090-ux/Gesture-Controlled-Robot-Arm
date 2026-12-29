"""Turns hand movement in the picture into arm movement in metres.

  hand right (as in the mirrored picture)  ->  arm to the right in RViz  (+y)
  hand up                                  ->  arm up                    (+z)
  hand clearly towards the camera          ->  arm away from you         (-x)
"""
import math

import numpy as np

GAIN = (1.2, 2.0, 2.0)    # arm movement per hand movement: x (depth), y, z
DEPTH_START = 0.05        # metres towards or away from the camera before the arm goes along
LENS = 0.9                # focal length in picture widths, typical for laptop webcams
PALM = (0, 5, 9, 13, 17)  # these points move least when the fingers move


def hand_position(points, solid, width, height):
    """The palm in the picture, in pixels to the right and down, and pixels per metre there.

    points: the 21 points in the picture, 0 to 1. solid: the same points in metres.
    """
    pixels = (np.asarray(points, dtype=float) * (width, height))[list(PALM)]
    metres = np.asarray(solid, dtype=float)[list(PALM), :2]
    # Turning the hand changes both sizes alike. Fingers are left out, as they bend.
    scale = (np.linalg.norm(pixels - pixels.mean(axis=0))
             / max(np.linalg.norm(metres - metres.mean(axis=0)), 1e-6))
    return np.array([*pixels.mean(axis=0), scale])


class Smoother:
    """One Euro filter: steady while the hand is still, quick while it moves."""

    def __init__(self, slowest, quickness):
        self.slowest = np.asarray(slowest, dtype=float)      # Hz, lower is steadier
        self.quickness = np.asarray(quickness, dtype=float)  # higher follows fast moves better
        self.value = None

    def __call__(self, value, now):
        if self.value is None:
            self.value, self.rate, self.time = value, np.zeros_like(value), now
            return value
        dt = max(now - self.time, 1e-3)
        self.time = now
        self.rate = self.rate + part(1.0, dt) * ((value - self.value) / dt - self.rate)
        cutoff = self.slowest + self.quickness * np.abs(self.rate)
        self.value = self.value + part(cutoff, dt) * (value - self.value)
        return self.value


def part(cutoff, dt):
    return 1 / (1 + 1 / (2 * math.pi * cutoff * dt))


class HandSteering:
    """Arm offset in metres since the pinch began."""

    def __init__(self):
        self.begin = None

    def start(self):
        # Depth comes from the hand's size in the picture, which is noisier
        self.smooth = Smoother(slowest=(1.2, 1.2, 0.5), quickness=(12.0, 12.0, 3.0))
        self.begin = None

    def offset(self, position, width, now):
        """position: from hand_position. width: of the picture. Returns x, y, z for the arm."""
        if self.begin is None:
            self.begin = position
        across, down, scale = position
        # Sideways and up use the size from the start, so that a wrong size cannot disturb them
        steady = self.smooth(np.array([
            (across - self.begin[0]) / self.begin[2], (down - self.begin[1]) / self.begin[2],
            LENS * width * (1 / scale - 1 / self.begin[2])]), now)
        right, low, away = steady
        # The size also changes a little when the hand turns, so small changes do not count
        away = math.copysign(max(abs(away) - DEPTH_START, 0.0), away)
        return float(GAIN[0] * away), float(GAIN[1] * right), float(-GAIN[2] * low)
