"""SP3 reading and the time and frame conversions of validation case 1 (LAGEOS-1).

All values are SI (m, m/s, rad). Two ways to put the Earth-fixed reference orbit into the
program's inertial frame:
- itrs_to_rigorous: ITRS -> GCRS with the real Earth orientation (IERS data bundled with astropy),
  then a fixed rotation to the true equator and equinox of t0 (the program's axes at t0).
- itrs_to_program: the program's own Earth model, a uniform rotation theta0 + omega (t - t0)
  about the z axis (no polar motion, precession, nutation or UT1 variation).
"""
import gzip

import numpy as np
import erfa
from astropy import units as u
from astropy.coordinates import (GCRS, ITRS, CartesianDifferential, CartesianRepresentation,
                                 GeocentricTrueEcliptic, get_body)
from astropy.time import Time
from astropy.utils import iers

iers.conf.auto_download = False

OMEGA_EARTH = 7.292115e-5  # rad/s, physics/include/fts/constants.hpp


def read_sp3(path, sat="L51"):
    """Positions (km) and velocities (dm/s) of one satellite from an SP3-c/d file."""
    opener = gzip.open if str(path).endswith(".gz") else open
    with opener(path, "rt") as f:
        lines = f.read().splitlines()
    scale = None
    for line in lines:
        if line.startswith("%c") and scale is None:
            scale = line[9:12].strip().lower()
    if scale not in ("utc", "gps", "tai"):
        raise ValueError(f"unsupported SP3 time system: {scale!r}")
    epochs, r, v = [], [], []
    cur = None
    for line in lines:
        if line.startswith("* "):
            f = line[2:].split()
            cur = "{}-{:02d}-{:02d}T{:02d}:{:02d}:{:09.6f}".format(
                int(f[0]), int(f[1]), int(f[2]), int(f[3]), int(f[4]), float(f[5]))
        elif line.startswith("P" + sat):
            epochs.append(cur)
            r.append([float(line[4 + 14 * k:4 + 14 * (k + 1)]) for k in range(3)])
        elif line.startswith("V" + sat):
            v.append([float(line[4 + 14 * k:4 + 14 * (k + 1)]) for k in range(3)])
    if len(v) != len(r):
        raise ValueError("position and velocity record counts differ")
    if scale == "gps":
        t = Time(epochs, scale="tai") + 19 * u.s
    else:
        t = Time(epochs, scale=scale)
    return t, np.array(r) * 1e3, np.array(v) * 0.1


def rot_z(angle, vec):
    """Rotate vectors (N,3) by angle (N,) about z: the program's rot_z(r, angle)."""
    c, s = np.cos(angle), np.sin(angle)
    x, y, z = vec[:, 0], vec[:, 1], vec[:, 2]
    return np.stack([c * x - s * y, s * x + c * y, z], axis=1)


def gast(t):
    return t.sidereal_time("apparent", "greenwich").to_value(u.rad)


def program_epoch(t0):
    """WorldEpoch values that put the program's Earth, Sun and Moon at the real ones at t0."""
    sun = get_body("sun", t0).transform_to(GeocentricTrueEcliptic(equinox=t0, obstime=t0))
    return {
        "sun_lon0_rad": float(sun.lon.to_value(u.rad)),
        "theta0_rad": float(gast(t0)),
        "moon_days0": float((t0.tt.jd1 - 2451545.0) + t0.tt.jd2),
    }


def t0_matrix(t0):
    """GCRS -> true equator and equinox of t0 (IAU 2006/2000A)."""
    tt = t0.tt
    return erfa.pnm06a(tt.jd1, tt.jd2)


def itrs_to_rigorous(t, r, v, t0):
    rep = CartesianRepresentation(r.T * u.m, differentials=CartesianDifferential(v.T * u.m / u.s))
    g = ITRS(rep, obstime=t).transform_to(GCRS(obstime=t))
    rg = g.cartesian.xyz.to_value(u.m).T
    vg = g.velocity.d_xyz.to_value(u.m / u.s).T
    m = t0_matrix(t0)
    return rg @ m.T, vg @ m.T


def itrs_to_program(t, r, v, t0, theta0):
    dt = (t - t0).to_value(u.s)
    th = theta0 + OMEGA_EARTH * dt
    wxr = np.stack([-OMEGA_EARTH * r[:, 1], OMEGA_EARTH * r[:, 0], np.zeros(len(r))], axis=1)
    return rot_z(th, r), rot_z(th, v + wxr)


def rtn(r_ref, v_ref, dr):
    """Radial, along-track (transverse) and cross-track components of dr."""
    rh = r_ref / np.linalg.norm(r_ref, axis=1)[:, None]
    h = np.cross(r_ref, v_ref)
    nh = h / np.linalg.norm(h, axis=1)[:, None]
    th = np.cross(nh, rh)
    return np.stack([np.sum(dr * rh, 1), np.sum(dr * th, 1), np.sum(dr * nh, 1)], axis=1)


def sun_moon_rigorous(t, t0):
    """Real geocentric Sun and Moon positions in the t0 true-equator axes (m)."""
    m = t0_matrix(t0)
    out = []
    for body in ("sun", "moon"):
        p = get_body(body, t).transform_to(GCRS(obstime=t)).cartesian.xyz.to_value(u.m).T
        out.append(p @ m.T)
    return out


def lagrange_velocity(r, k, half=6, step=120.0):
    """Velocity at epoch k from the positions alone: derivative of the Lagrange polynomial
    through epochs k-half .. k+half (equally spaced by step). Needs half <= k < len(r) - half."""
    if k < half or k + half >= len(r):
        raise ValueError("not enough epochs around k")
    tt = np.arange(-half, half + 1) * step
    w = np.zeros(len(tt))
    for j in range(len(tt)):
        acc = 0.0
        for m in range(len(tt)):
            if m == j:
                continue
            p = 1.0 / (tt[j] - tt[m])
            for q in range(len(tt)):
                if q not in (j, m):
                    p *= (0.0 - tt[q]) / (tt[j] - tt[q])
            acc += p
        w[j] = acc
    return w @ r[k - half:k + half + 1]
