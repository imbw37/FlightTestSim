import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
import compare  # noqa: E402


def test_fischer_altitude_known_point():
    lat, lon, h = math.radians(28.608422), math.radians(-80.604133), 111.65
    r = compare.geodetic_to_ecef(lat, lon, h, compare.FISCHER_A, compare.FISCHER_F)
    lat2, lon2, h2 = compare.ecef_to_geodetic(np.array([r]), compare.FISCHER_A, compare.FISCHER_F)
    assert h2[0] == pytest.approx(111.65, abs=1e-3)
    assert math.degrees(lat2[0]) == pytest.approx(28.608422, abs=1e-9)


def test_time_mapping():
    assert compare.range_time(0.0, 0.24) == pytest.approx(0.24)
    assert compare.program_time(161.20, 0.24) == pytest.approx(160.96)


def test_fpa_definitions():
    R, v = 6.4e6, 2000.0
    g = math.radians(10.0)
    r = np.array([[R, 0.0, 0.0]])
    vel = np.array([[v * math.sin(g), v * math.cos(g), 0.0]])
    assert math.degrees(compare.fpa(r, vel)[0]) == pytest.approx(10.0, abs=1e-12)


def test_heading_east_and_north():
    r = np.array([[6.4e6, 0.0, 0.0]])
    assert compare.heading_deg(r, np.array([[0.0, 1.0, 0.0]]))[0] == pytest.approx(90.0)
    assert compare.heading_deg(r, np.array([[0.0, 0.0, 1.0]]))[0] == pytest.approx(0.0)
