"""world.py - constants, Earth, gravity, atmosphere, aero tables, vehicles.

D4 guidance feasibility prototype (3DOF point mass, ECI frame, z = spin axis).
Pure-python scalar math (no numpy in the hot path) for speed.
"""
import csv
import math
import os
from math import sqrt, sin, cos, exp, log, atan2, asin, acos, pi

# ----------------------------------------------------------------------------
# constants (as given by the coordinator)
MU = 3.986004415e14          # m^3/s^2
RE_GRAV = 6378136.3          # m, reference radius of the gravity model
J2 = 1.0826267e-3
OMEGA = 7.292115e-5          # rad/s
WGS_A = 6378137.0
WGS_F = 1.0 / 298.257223563
WGS_B = WGS_A * (1.0 - WGS_F)
WGS_E2 = WGS_F * (2.0 - WGS_F)
WGS_EP2 = (WGS_A * WGS_A - WGS_B * WGS_B) / (WGS_B * WGS_B)
G0 = 9.80665
R_ALT_REF = 6378137.0        # target altitudes are above this radius
P_SL = 101325.0
DEG = pi / 180.0

AERO_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "d2_aero", "results")


# ----------------------------------------------------------------------------
# small vector helpers (tuples of 3 floats)
def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm(a):
    return sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def unit(a):
    n = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
    return (a[0] / n, a[1] / n, a[2] / n)


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def scale(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def axpy(a, x, y):
    """a*x + y"""
    return (a * x[0] + y[0], a * x[1] + y[1], a * x[2] + y[2])


def angle_between(a, b):
    c = dot(a, b) / (norm(a) * norm(b))
    return acos(max(-1.0, min(1.0, c)))


# ----------------------------------------------------------------------------
# gravity
_K_J2 = 1.5 * J2 * RE_GRAV * RE_GRAV


def gravity(x, y, z, j2=True):
    r2 = x * x + y * y + z * z
    r = sqrt(r2)
    mur3 = MU / (r2 * r)
    if j2:
        k = _K_J2 / r2
        zz = 5.0 * z * z / r2
        fxy = 1.0 + k * (1.0 - zz)
        fz = 1.0 + k * (3.0 - zz)
        return (-mur3 * x * fxy, -mur3 * y * fxy, -mur3 * z * fz)
    return (-mur3 * x, -mur3 * y, -mur3 * z)


def potential_energy(x, y, z, j2=True):
    """specific potential energy U such that E = v^2/2 + U is conserved."""
    r2 = x * x + y * y + z * z
    r = sqrt(r2)
    u = -MU / r
    if j2:
        u += MU * J2 * RE_GRAV * RE_GRAV * (3.0 * z * z / r2 - 1.0) / (2.0 * r2 * r)
    return u


# ----------------------------------------------------------------------------
# geometry
def site_frame(lat_deg):
    """Site on the WGS84 ellipsoid, altitude 0, longitude 0 (ECI at t=0).
    returns r_site, up (geodetic normal), east, north."""
    lat = lat_deg * DEG
    s, c = sin(lat), cos(lat)
    n = WGS_A / sqrt(1.0 - WGS_E2 * s * s)
    r = (n * c, 0.0, n * (1.0 - WGS_E2) * s)
    up = (c, 0.0, s)
    east = (0.0, 1.0, 0.0)
    north = (-s, 0.0, c)
    return r, up, east, north


def altitude(x, y, z):
    """height above the WGS84 ellipsoid measured along the geocentric radius
    (differs from the geodetic height by < 1e-5 relative; used for the atmosphere)."""
    r2 = x * x + y * y + z * z
    r = sqrt(r2)
    return r - WGS_A / sqrt(1.0 + WGS_EP2 * z * z / r2)


def rotz(v, ang):
    c, s = cos(ang), sin(ang)
    return (c * v[0] - s * v[1], s * v[0] + c * v[1], v[2])


# ----------------------------------------------------------------------------
# atmosphere: US Standard Atmosphere 1976
_R0 = 6356766.0
_RGAS = 8314.32 / 28.9644
_GAMMA = 1.4
_LAYERS = [  # geopotential base (m), base temperature (K), lapse (K/m)
    (0.0, 288.15, -6.5e-3),
    (11000.0, 216.65, 0.0),
    (20000.0, 216.65, 1.0e-3),
    (32000.0, 228.65, 2.8e-3),
    (47000.0, 270.65, 0.0),
    (51000.0, 270.65, -2.8e-3),
    (71000.0, 214.65, -2.0e-3),
    (84852.0, 186.946, 0.0),
]
_PBASE = [P_SL]
for _i in range(1, len(_LAYERS)):
    _hb, _tb, _lr = _LAYERS[_i - 1]
    _h1 = _LAYERS[_i][0]
    if _lr == 0.0:
        _PBASE.append(_PBASE[-1] * exp(-G0 * (_h1 - _hb) / (_RGAS * _tb)))
    else:
        _t1 = _tb + _lr * (_h1 - _hb)
        _PBASE.append(_PBASE[-1] * (_tb / _t1) ** (G0 / (_RGAS * _lr)))


def ussa76_low(h):
    """0..86 km geometric altitude: returns (rho, p, a, T). Standard layer formulae."""
    hg = _R0 * h / (_R0 + h)
    i = 0
    while i < 6 and hg >= _LAYERS[i + 1][0]:
        i += 1
    hb, tb, lr = _LAYERS[i]
    if lr == 0.0:
        t = tb
        p = _PBASE[i] * exp(-G0 * (hg - hb) / (_RGAS * tb))
    else:
        t = tb + lr * (hg - hb)
        p = _PBASE[i] * (tb / t) ** (G0 / (_RGAS * lr))
    return p / (_RGAS * t), p, sqrt(_GAMMA * _RGAS * t), t


# 86..1000 km: USSA-1976 table values (geometric altitude km, pressure Pa, density kg/m^3),
# typed in from memory of the standard's table (NOT read from an external file);
# log-linear interpolation between nodes.  Above 1000 km: density = 0.
_UPPER = [
    (86, 3.7338e-1, 6.958e-6), (90, 1.8359e-1, 3.416e-6), (95, 7.5966e-2, 1.393e-6),
    (100, 3.2011e-2, 5.604e-7), (105, 1.4477e-2, 2.325e-7), (110, 7.1042e-3, 9.708e-8),
    (115, 4.0096e-3, 4.289e-8), (120, 2.5382e-3, 2.222e-8), (130, 1.2505e-3, 8.152e-9),
    (140, 7.2028e-4, 3.831e-9), (150, 4.5422e-4, 2.076e-9), (160, 3.0395e-4, 1.233e-9),
    (170, 2.1210e-4, 7.815e-10), (180, 1.5271e-4, 5.194e-10), (190, 1.1266e-4, 3.581e-10),
    (200, 8.4736e-5, 2.541e-10), (220, 5.0149e-5, 1.367e-10), (240, 3.1059e-5, 7.858e-11),
    (260, 1.9894e-5, 4.742e-11), (280, 1.3088e-5, 2.971e-11), (300, 8.7704e-6, 1.916e-11),
    (350, 3.4498e-6, 7.014e-12), (400, 1.4518e-6, 2.803e-12), (450, 6.4468e-7, 1.184e-12),
    (500, 3.0236e-7, 5.215e-13), (600, 8.2130e-8, 1.137e-13), (700, 3.1908e-8, 3.070e-14),
    (800, 1.7036e-8, 1.136e-14), (900, 1.0873e-8, 5.759e-15), (1000, 7.5138e-9, 3.561e-15),
]

# uniform lookup tables (ln rho, ln p, a):  0..86 km every 100 m ; 86..1000 km every 1 km
_DH_LO = 100.0
_N_LO = 860
_LO_LR, _LO_LP, _LO_A = [], [], []
for _i in range(_N_LO + 2):
    _h = min(_i * _DH_LO, 86000.0)
    _rho, _p, _a, _t = ussa76_low(_h)
    _LO_LR.append(log(_rho)); _LO_LP.append(log(_p)); _LO_A.append(_a)
A_86 = _LO_A[_N_LO]
_DH_UP = 1000.0
_N_UP = 914
_UP_LR, _UP_LP = [], []
# make the upper table continuous with the layer model at 86 km
_UPPER[0] = (86, exp(_LO_LP[_N_LO]), exp(_LO_LR[_N_LO]))
_j = 0
for _i in range(_N_UP + 2):
    _hk = min(86.0 + _i, 1000.0)
    while _j < len(_UPPER) - 2 and _hk > _UPPER[_j + 1][0]:
        _j += 1
    _h0, _p0, _r0 = _UPPER[_j]
    _h1, _p1, _r1 = _UPPER[_j + 1]
    _f = (_hk - _h0) / (_h1 - _h0)
    _UP_LR.append(log(_r0) + _f * (log(_r1) - log(_r0)))
    _UP_LP.append(log(_p0) + _f * (log(_p1) - log(_p0)))


def atmosphere(h):
    """returns (rho, p, a) at geometric altitude h [m].
    0-86 km: USSA76 layers (tabulated every 100 m, log-linear interpolation; relative error < 6e-6 except in the
    six 100 m cells that contain a layer boundary, where it reaches 4.4e-4 in density and 2.2e-4 in sound speed).
    86-1000 km: USSA76 table (log-linear).  > 1000 km: rho = p = 0.
    Speed of sound above 86 km is held at the 86 km value (USSA76 does not define it there)."""
    if h < 86000.0:
        if h < 0.0:
            h = 0.0
        u = h * 0.01
        i = int(u)
        f = u - i
        return (exp(_LO_LR[i] + f * (_LO_LR[i + 1] - _LO_LR[i])),
                exp(_LO_LP[i] + f * (_LO_LP[i + 1] - _LO_LP[i])),
                _LO_A[i] + f * (_LO_A[i + 1] - _LO_A[i]))
    if h < 1.0e6:
        u = (h - 86000.0) * 0.001
        i = int(u)
        f = u - i
        return (exp(_UP_LR[i] + f * (_UP_LR[i + 1] - _UP_LR[i])),
                exp(_UP_LP[i] + f * (_UP_LP[i + 1] - _UP_LP[i])),
                A_86)
    return (0.0, 0.0, A_86)


# ----------------------------------------------------------------------------
# aero: CA0(M) tables
def load_ca0(name):
    path = os.path.join(AERO_DIR, "v7_%s_curves.csv" % name)
    mach, on, off = [], [], []
    with open(path) as f:
        for row in csv.DictReader(f):
            mach.append(float(row["mach"]))
            on.append(float(row["ca0_on"]))
            off.append(float(row["ca0_off"]))
    dm = mach[1] - mach[0]
    for i in range(len(mach)):
        assert abs(mach[i] - i * dm) < 1e-9, "aero table is expected to be uniform in Mach"
    # pad one element so that the interpolation at the last node is safe
    on.append(on[-1]); off.append(off[-1])
    return dm, len(mach) - 1, on, off


# ----------------------------------------------------------------------------
# vehicles
class Stage:
    def __init__(self, dry, prop, f_vac, isp_vac, isp_sl=None):
        self.dry = dry
        self.prop = prop
        self.f_vac = f_vac
        self.isp_vac = isp_vac
        self.isp_sl = isp_sl
        self.vex = isp_vac * G0
        self.mdot = f_vac / self.vex
        if isp_sl is None:
            self.ae = 0.0
        else:
            self.ae = (f_vac - f_vac * isp_sl / isp_vac) / P_SL
        self.tb = prop / self.mdot


class Vehicle:
    def __init__(self, name, diameter, stages, fairing, payload):
        self.name = name
        self.d = diameter
        self.s_ref = pi * diameter * diameter / 4.0
        self.stages = stages
        self.fairing = fairing
        self.payload = payload
        self.ca_dm, self.ca_n, self.ca_on, self.ca_off = load_ca0(name)

    def mass_above(self, i, payload, fairing_on):
        """mass of everything above stage i (stages i+1.., payload, fairing)"""
        m = payload + (self.fairing if fairing_on else 0.0)
        for s in self.stages[i + 1:]:
            m += s.dry + s.prop
        return m

    def liftoff_mass(self, payload):
        return self.mass_above(-1, payload, True)


def vehicle_A(payload=300.0):
    return Vehicle("A", 1.4,
                   [Stage(1250.0, 14500.0, 286e3, 312.0, 285.0),
                    Stage(260.0, 2600.0, 32e3, 345.0)],
                   120.0, payload)


def vehicle_B(payload=5000.0):
    return Vehicle("B", 3.0,
                   [Stage(9000.0, 125000.0, 2600e3, 312.0, 285.0),
                    Stage(2600.0, 30000.0, 480e3, 345.0),
                    Stage(700.0, 6000.0, 80e3, 345.0)],
                   900.0, payload)


# ----------------------------------------------------------------------------
# orbit utilities (two-body, mu only)
def elements(r, v):
    """returns a, e, inc(rad, relative to z axis), plus rp, ra"""
    rn = norm(r)
    v2 = dot(v, v)
    h = cross(r, v)
    hn = norm(h)
    energy = 0.5 * v2 - MU / rn
    a = -MU / (2.0 * energy)
    rv = dot(r, v)
    ex = ((v2 - MU / rn) * r[0] - rv * v[0]) / MU
    ey = ((v2 - MU / rn) * r[1] - rv * v[1]) / MU
    ez = ((v2 - MU / rn) * r[2] - rv * v[2]) / MU
    e = sqrt(ex * ex + ey * ey + ez * ez)
    inc = acos(max(-1.0, min(1.0, h[2] / hn)))
    return a, e, inc, a * (1.0 - e), a * (1.0 + e)


def flight_path_angle(r, v):
    return asin(max(-1.0, min(1.0, dot(r, v) / (norm(r) * norm(v)))))


def stumpff(psi):
    if psi > 1e-6:
        sp = sqrt(psi)
        return (1.0 - cos(sp)) / psi, (sp - sin(sp)) / (sp * psi)
    if psi < -1e-6:
        sp = sqrt(-psi)
        return (1.0 - math.cosh(sp)) / psi, (math.sinh(sp) - sp) / (sp * -psi)
    return 0.5 - psi / 24.0 + psi * psi / 720.0, 1.0 / 6.0 - psi / 120.0 + psi * psi / 5040.0


def kepler(r0, v0, dt, mu=MU):
    """two-body propagation by universal variables. returns (r, v)."""
    r0n = norm(r0)
    v02 = dot(v0, v0)
    rdv = dot(r0, v0)
    sm = sqrt(mu)
    alpha = 2.0 / r0n - v02 / mu
    chi = sm * dt * alpha if alpha > 1e-12 else sm * dt / r0n
    c2 = c3 = psi = 0.0
    rr = r0n
    for _ in range(60):
        chi2 = chi * chi
        psi = chi2 * alpha
        c2, c3 = stumpff(psi)
        rr = chi2 * c2 + rdv / sm * chi * (1.0 - psi * c3) + r0n * (1.0 - psi * c2)
        dchi = (sm * dt - chi2 * chi * c3 - rdv / sm * chi2 * c2 - r0n * chi * (1.0 - psi * c3)) / rr
        chi += dchi
        if abs(dchi) < 1e-11 * (abs(chi) + 1.0):
            break
    chi2 = chi * chi
    psi = chi2 * alpha
    c2, c3 = stumpff(psi)
    f = 1.0 - chi2 * c2 / r0n
    g = dt - chi2 * chi * c3 / sm
    r = (f * r0[0] + g * v0[0], f * r0[1] + g * v0[1], f * r0[2] + g * v0[2])
    rn = norm(r)
    gd = 1.0 - chi2 * c2 / rn
    fd = sm / (rn * r0n) * chi * (psi * c3 - 1.0)
    v = (fd * r0[0] + gd * v0[0], fd * r0[1] + gd * v0[1], fd * r0[2] + gd * v0[2])
    return r, v


def propagate_grav(r0, v0, dt, j2=True, nmin=4, hmax=10.0):
    """RK4 propagation under point-mass (+J2) gravity only. returns (r, v)."""
    n = max(nmin, int(math.ceil(abs(dt) / hmax)))
    h = dt / n
    x, y, z = r0
    vx, vy, vz = v0
    h2 = 0.5 * h
    h6 = h / 6.0
    for _ in range(n):
        a1 = gravity(x, y, z, j2)
        x2 = x + h2 * vx; y2 = y + h2 * vy; z2 = z + h2 * vz
        ux2 = vx + h2 * a1[0]; uy2 = vy + h2 * a1[1]; uz2 = vz + h2 * a1[2]
        a2 = gravity(x2, y2, z2, j2)
        x3 = x + h2 * ux2; y3 = y + h2 * uy2; z3 = z + h2 * uz2
        ux3 = vx + h2 * a2[0]; uy3 = vy + h2 * a2[1]; uz3 = vz + h2 * a2[2]
        a3 = gravity(x3, y3, z3, j2)
        x4 = x + h * ux3; y4 = y + h * uy3; z4 = z + h * uz3
        ux4 = vx + h * a3[0]; uy4 = vy + h * a3[1]; uz4 = vz + h * a3[2]
        a4 = gravity(x4, y4, z4, j2)
        x += h6 * (vx + 2.0 * ux2 + 2.0 * ux3 + ux4)
        y += h6 * (vy + 2.0 * uy2 + 2.0 * uy3 + uy4)
        z += h6 * (vz + 2.0 * uz2 + 2.0 * uz3 + uz4)
        vx += h6 * (a1[0] + 2.0 * a2[0] + 2.0 * a3[0] + a4[0])
        vy += h6 * (a1[1] + 2.0 * a2[1] + 2.0 * a3[1] + a4[1])
        vz += h6 * (a1[2] + 2.0 * a2[2] + 2.0 * a3[2] + a4[2])
    return (x, y, z), (vx, vy, vz)


# ----------------------------------------------------------------------------
# launch azimuth first guess (REFERENCES 5.2)
def azimuth_guess(lat_deg, inc_deg, v_t, southerly=False):
    """returns (inertial azimuth, earth-relative azimuth) in degrees, or None if infeasible.
    Uses the geocentric latitude of the site (inclination is measured from the z axis)."""
    r_site, up, east, north = site_frame(lat_deg)
    lat_gc = asin(r_site[2] / norm(r_site))
    s = cos(inc_deg * DEG) / cos(lat_gc)
    if abs(s) > 1.0:
        return None
    az_i = asin(s)
    if southerly:
        az_i = pi - az_i
    v_e = OMEGA * sqrt(r_site[0] ** 2 + r_site[1] ** 2)
    az_r = atan2(v_t * sin(az_i) - v_e, v_t * cos(az_i))
    return (az_i / DEG) % 360.0, (az_r / DEG) % 360.0


def target_plane_normal(r, v, inc):
    """unit angular-momentum direction h of the plane that (a) contains r, (b) has
    inclination inc (rad, relative to +z), (c) is closest to the current plane (r x v).
    If no plane through r has that inclination (|lat| > inc), the closest achievable
    one is returned.  Second return value: True if clamped."""
    rh = unit(r)
    zc = (0.0 - rh[2] * rh[0], 0.0 - rh[2] * rh[1], 1.0 - rh[2] * rh[2])
    e1 = unit(zc)                      # local north
    e2 = cross(rh, e1)                 # local west (r x north)
    c = cos(inc) / dot(e1, (0.0, 0.0, 1.0))
    clamped = False
    if c > 1.0:
        c, clamped = 1.0, True
    elif c < -1.0:
        c, clamped = -1.0, True
    al = acos(c)
    hcur = unit(cross(r, v))
    h1 = (c * e1[0] + sin(al) * e2[0], c * e1[1] + sin(al) * e2[1], c * e1[2] + sin(al) * e2[2])
    h2 = (c * e1[0] - sin(al) * e2[0], c * e1[1] - sin(al) * e2[1], c * e1[2] - sin(al) * e2[2])
    return (h1 if dot(h1, hcur) >= dot(h2, hcur) else h2), clamped
