"""Tests for the planner and the performance model."""

import math

import pytest

from src.path_planning import Map2D, Obstacle, apf_rrt, path_length
from src.performance import (
    DroneSpec, required_thrust_n, thrust_per_motor_n,
    discharge_rate_a, evaluate_modes,
)


@pytest.fixture
def world():
    return Map2D(50, 50, [Obstacle(20, 20, 6), Obstacle(30, 35, 5), Obstacle(12, 38, 4)])


# --- planner ---------------------------------------------------------------

def test_finds_and_avoids(world):
    path = apf_rrt(world, (2, 2), (46, 46), seed=1, margin=1.0)
    assert path is not None
    assert path[0] == (2, 2) and path[-1] == (46, 46)
    for a, b in zip(path, path[1:]):
        assert world.collision_free(a, b, margin=0.5)


def test_path_is_reasonably_direct(world):
    path = apf_rrt(world, (2, 2), (46, 46), seed=1)
    assert path_length(path) < 3 * math.hypot(44, 44)


def test_rejects_start_inside_obstacle(world):
    with pytest.raises(ValueError):
        apf_rrt(world, (20, 20), (46, 46), seed=1)


# --- performance model (matches report Table 12.1) -------------------------

def test_weight_and_thrust_match_report():
    spec = DroneSpec()
    assert spec.total_weight_g == 1700
    assert abs(required_thrust_n(spec) - 33.32) < 0.01
    assert abs(thrust_per_motor_n(spec) - 8.33) < 0.01
    assert abs(discharge_rate_a(spec) - 157.5) < 0.01


def test_mode_figures_match_report_table():
    modes = {m.name: m for m in evaluate_modes(DroneSpec())}
    assert abs(modes["Average mode"].power_w - 369.852) < 0.5
    assert abs(modes["Hover mode"].current_a - 24.99) < 0.05
    assert modes["Hover mode"].flight_time_min > modes["Maximum throttle"].flight_time_min
