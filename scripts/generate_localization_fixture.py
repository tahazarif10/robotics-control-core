#!/usr/bin/env python3
"""Regenerate the deterministic synthetic wheel/heading replay fixture."""

from __future__ import annotations

import math
from pathlib import Path

SEED = 20261208
TRACK_WIDTH_M = 0.42
SAMPLE_PERIOD_S = 0.05
SAMPLE_COUNT = 400
WHEEL_NOISE_STDDEV_M = 0.0018
HEADING_NOISE_STDDEV_RAD = 0.025


class DeterministicNoise:
    """Small cross-language xorshift generator with a CLT normal approximation."""

    def __init__(self, seed: int) -> None:
        self.state = seed & 0xFFFFFFFF

    def uniform(self) -> float:
        value = self.state
        value ^= (value << 13) & 0xFFFFFFFF
        value ^= value >> 17
        value ^= (value << 5) & 0xFFFFFFFF
        self.state = value & 0xFFFFFFFF
        return self.state / 4294967296.0

    def normal(self) -> float:
        return sum(self.uniform() for _ in range(12)) - 6.0


def normalize_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def integrate_arc(distance_m: float, heading_delta_rad: float, yaw_rad: float) -> tuple[float, float]:
    if abs(heading_delta_rad) < 1e-5:
        squared = heading_delta_rad * heading_delta_rad
        sinc = 1.0 - squared / 24.0 + squared * squared / 1920.0
    else:
        sinc = 2.0 * math.sin(heading_delta_rad / 2.0) / heading_delta_rad
    midpoint_yaw = yaw_rad + heading_delta_rad / 2.0
    scale = distance_m * sinc
    return scale * math.cos(midpoint_yaw), scale * math.sin(midpoint_yaw)


def main() -> None:
    rng = DeterministicNoise(SEED)
    x_m = 0.0
    y_m = 0.0
    yaw_rad = 0.0
    rows = []

    for index in range(1, SAMPLE_COUNT + 1):
        elapsed_s = index * SAMPLE_PERIOD_S
        linear_mps = 0.25 + 0.07 * math.sin(0.37 * elapsed_s)
        angular_rps = 0.14 * math.sin(0.53 * elapsed_s) + 0.035 * math.cos(0.19 * elapsed_s)
        left_true_m = (linear_mps - angular_rps * TRACK_WIDTH_M / 2.0) * SAMPLE_PERIOD_S
        right_true_m = (linear_mps + angular_rps * TRACK_WIDTH_M / 2.0) * SAMPLE_PERIOD_S

        dx, dy = integrate_arc((left_true_m + right_true_m) / 2.0,
                               (right_true_m - left_true_m) / TRACK_WIDTH_M, yaw_rad)
        x_m += dx
        y_m += dy
        yaw_rad = normalize_angle(yaw_rad + (right_true_m - left_true_m) / TRACK_WIDTH_M)

        left_noisy_m = left_true_m + rng.normal() * WHEEL_NOISE_STDDEV_M
        right_noisy_m = right_true_m + rng.normal() * WHEEL_NOISE_STDDEV_M

        heading_field = ""
        variance_field = ""
        if index % 5 == 0 and not (80 <= index <= 110 or 205 <= index <= 220):
            heading = normalize_angle(yaw_rad + rng.normal() * HEADING_NOISE_STDDEV_RAD)
            if index in (70, 180, 300):
                heading = normalize_angle(heading + 1.1)
            heading_field = f"{heading:.12f}"
            variance_field = f"{HEADING_NOISE_STDDEV_RAD ** 2:.12f}"

        rows.append(
            f"{index * 50},{left_noisy_m:.12f},{right_noisy_m:.12f},{heading_field},"
            f"{variance_field},{x_m:.12f},{y_m:.12f},{yaw_rad:.12f}"
        )

    fixture = Path(__file__).resolve().parents[1] / "tests" / "fixtures" / "localization_replay.csv"
    fixture.parent.mkdir(parents=True, exist_ok=True)
    fixture.write_text(
        "timestamp_ms,left_distance_m,right_distance_m,heading_rad,heading_variance_rad2,"
        "true_x_m,true_y_m,true_yaw_rad\n" + "\n".join(rows) + "\n",
        encoding="utf-8",
    )
    print(f"Wrote {len(rows)} deterministic samples to {fixture}")


if __name__ == "__main__":
    main()
