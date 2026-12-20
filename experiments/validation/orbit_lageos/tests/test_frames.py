import os
import sys

import numpy as np
import pytest
from astropy import units as u
from astropy.time import Time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
import frames  # noqa: E402

SP3 = os.environ.get("LAGEOS_SP3")


@pytest.fixture(scope="module")
def sp3():
    if not SP3 or not os.path.exists(SP3):
        pytest.skip("set LAGEOS_SP3 to the downloaded SP3 file")
    return frames.read_sp3(SP3)


def test_read_sp3_first_record(sp3):
    t, r, v = sp3
    assert len(t) == 5040
    assert t[0].scale == "utc"
    assert t[0].isot == "2020-11-22T00:00:00.000"
    np.testing.assert_allclose(r[0], [2346618.463, -6552725.325, -10161347.892], rtol=0, atol=1e-6)
    np.testing.assert_allclose(v[0], [-4951.0058015, 2217.7280588, -2552.9560523], rtol=0, atol=1e-9)
    assert (t[1] - t[0]).to_value(u.s) == pytest.approx(120.0, abs=1e-6)


def test_program_and_rigorous_agree_at_t0(sp3):
    t, r, v = sp3
    t0 = t[0]
    ep = frames.program_epoch(t0)
    ri, vi = frames.itrs_to_rigorous(t[:1], r[:1], v[:1], t0)
    rp, vp = frames.itrs_to_program(t[:1], r[:1], v[:1], t0, ep["theta0_rad"])
    assert np.linalg.norm(ri[0] - rp[0]) < 30.0
    assert np.linalg.norm(vi[0] - vp[0]) < 0.01


def test_rigorous_velocity_matches_finite_difference(sp3):
    t, r, v = sp3
    t0 = t[0]
    # 1 mm/s of start-velocity error is about 300 m along-track after 7 days: require 1e-5 m/s
    h = 0.1
    rp, _ = frames.itrs_to_rigorous(t[:1] + h * u.s, r[:1] + h * v[:1], v[:1], t0)
    rm, _ = frames.itrs_to_rigorous(t[:1] - h * u.s, r[:1] - h * v[:1], v[:1], t0)
    _, vi = frames.itrs_to_rigorous(t[:1], r[:1], v[:1], t0)
    np.testing.assert_allclose((rp[0] - rm[0]) / (2.0 * h), vi[0], rtol=0, atol=1e-5)


def test_program_epoch_at_j2000():
    t0 = Time(2451545.0, format="jd", scale="tt")
    ep = frames.program_epoch(t0)
    assert ep["moon_days0"] == pytest.approx(0.0, abs=1e-9)
    assert ep["theta0_rad"] == pytest.approx(frames.gast(t0), abs=1e-9)
    # the Sun near the winter solstice at J2000: apparent longitude about 280.0 deg
    assert np.degrees(ep["sun_lon0_rad"]) == pytest.approx(280.0, abs=0.5)


def test_rtn_unit():
    out = frames.rtn(np.array([[1.0, 0, 0]]), np.array([[0, 1.0, 0]]), np.array([[1.0, 2, 3]]))
    np.testing.assert_allclose(out[0], [1, 2, 3], atol=1e-15)
