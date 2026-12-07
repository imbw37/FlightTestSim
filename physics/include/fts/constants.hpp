#pragma once

namespace fts::c {

inline constexpr double PI = 3.14159265358979323846;
inline constexpr double DEG = PI / 180.0;
inline constexpr double DAY = 86400.0;
inline constexpr double SIDEREAL_YEAR_DAYS = 365.256363;

inline constexpr double GM_EARTH = 3.986004415e14;   // m^3/s^2
inline constexpr double R_EGM = 6378136.3;           // m
inline constexpr double OMEGA_EARTH = 7.292115e-5;   // rad/s
inline constexpr double WGS84_A = 6378137.0;         // m
inline constexpr double WGS84_F = 1.0 / 298.257223563;
inline constexpr double GM_SUN = 1.32712440018e20;   // m^3/s^2
inline constexpr double GM_MOON = 4.902800066e12;    // m^3/s^2
inline constexpr double AU = 1.495978707e11;         // m
inline constexpr double P_SUN = 4.56e-6;             // N/m^2
inline constexpr double OBLIQUITY_RAD = 23.4392911 * DEG;
inline constexpr double R_SUN = 6.957e8;             // m
inline constexpr double G0 = 9.80665;                // m/s^2

}  // namespace fts::c
