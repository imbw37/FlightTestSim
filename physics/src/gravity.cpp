#include "fts/gravity.hpp"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

#include "fts/constants.hpp"

namespace fts {

namespace {
constexpr int kMaxDegree = 120;

double parse_double(std::string s) {
  for (char& ch : s)
    if (ch == 'd' || ch == 'D') ch = 'e';
  return std::strtod(s.c_str(), nullptr);
}

// Normalization factor N_nm = sqrt((2-delta_m0)(2n+1)(n-m)!/(n+m)!), evaluated
// as exp(0.5*log(...)) in plain double so (n-m)!/(n+m)! cannot underflow.
double norm_factor(int n, int m) {
  return std::exp(0.5 * (std::log((m == 0 ? 1.0 : 2.0) * (2 * n + 1)) + std::lgamma(n - m + 1.0) -
                         std::lgamma(n + m + 1.0)));
}
}  // namespace

GravityField GravityField::load_gfc(const std::filesystem::path& path, int nmax) {
  std::ifstream f(path);
  if (!f) {
    const std::u8string name = path.u8string();  // UTF-8 message text
    throw std::runtime_error("cannot open gravity file: " + std::string(name.begin(), name.end()));
  }
  return parse_gfc(f, nmax);
}

GravityField GravityField::parse_gfc(std::istream& in, int nmax) {
  if (nmax < 2 || nmax > kMaxDegree)
    throw std::invalid_argument("gravity degree must be in 2..120");
  GravityField g;
  g.nmax_ = nmax;
  const size_t sz = static_cast<size_t>(nmax + 1) * (nmax + 1);
  g.C_.assign(sz, 0.0);
  g.S_.assign(sz, 0.0);
  int file_max = 0;
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream ls(line);
    std::string tag, sn, sm, sc, ss;
    if (!(ls >> tag) || tag != "gfc") continue;
    if (!(ls >> sn >> sm >> sc >> ss)) continue;
    int n = std::atoi(sn.c_str()), m = std::atoi(sm.c_str());
    if (n < 0 || m < 0 || m > n) continue;
    ++g.parsed_lines_;
    if (n > file_max) file_max = n;
    if (n > nmax) continue;
    double nf = norm_factor(n, m);
    g.C_[g.idx(n, m)] = nf * parse_double(sc);
    g.S_[g.idx(n, m)] = nf * parse_double(ss);
  }
  if (nmax > file_max)
    throw std::invalid_argument("requested gravity degree exceeds file maximum degree");
  return g;
}

// V,W flat arrays of stride (degree+2), valid for n<=degree+1.
void GravityField::fill_vw(const Vec3& r, int degree, std::vector<double>& V,
                           std::vector<double>& W) const {
  const int N = degree + 1;
  const size_t stride = static_cast<size_t>(N) + 1;
  V.assign(stride * stride, 0.0);
  W.assign(stride * stride, 0.0);
  auto at = [stride](int n, int m) { return static_cast<size_t>(n) * stride + m; };
  const double R = c::R_EGM;
  const double r2 = r.x * r.x + r.y * r.y + r.z * r.z;
  const double rn = std::sqrt(r2);
  const double rho = R * R / r2;
  const double x0 = r.x * R / r2, y0 = r.y * R / r2, z0 = r.z * R / r2;
  V[at(0, 0)] = R / rn;
  for (int m = 0; m <= N; ++m) {
    if (m > 0) {
      double vp = V[at(m - 1, m - 1)], wp = W[at(m - 1, m - 1)];
      V[at(m, m)] = (2 * m - 1) * (x0 * vp - y0 * wp);
      W[at(m, m)] = (2 * m - 1) * (x0 * wp + y0 * vp);
    }
    if (m + 1 <= N) {
      V[at(m + 1, m)] = (2 * m + 1) * z0 * V[at(m, m)];
      W[at(m + 1, m)] = (2 * m + 1) * z0 * W[at(m, m)];
    }
    for (int n = m + 2; n <= N; ++n) {
      V[at(n, m)] = ((2 * n - 1) * z0 * V[at(n - 1, m)] - (n + m - 1) * rho * V[at(n - 2, m)]) / (n - m);
      W[at(n, m)] = ((2 * n - 1) * z0 * W[at(n - 1, m)] - (n + m - 1) * rho * W[at(n - 2, m)]) / (n - m);
    }
  }
}

Vec3 GravityField::accel_ecef(const Vec3& r, int degree) const {
  if (degree < 2 || degree > nmax_) throw std::invalid_argument("gravity degree out of range");
  std::vector<double> V, W;
  fill_vw(r, degree, V, W);
  const size_t stride = static_cast<size_t>(degree) + 2;
  auto at = [stride](int n, int m) { return static_cast<size_t>(n) * stride + m; };
  double ax = 0, ay = 0, az = 0;
  for (int n = 0; n <= degree; ++n) {
    {
      double C = C_[idx(n, 0)];
      ax += -C * V[at(n + 1, 1)];
      ay += -C * W[at(n + 1, 1)];
      az += (n + 1) * (-C * V[at(n + 1, 0)]);
    }
    for (int m = 1; m <= n; ++m) {
      double C = C_[idx(n, m)], S = S_[idx(n, m)];
      double f = static_cast<double>(n - m + 2) * (n - m + 1);
      ax += 0.5 * ((-C * V[at(n + 1, m + 1)] - S * W[at(n + 1, m + 1)]) +
                   f * (C * V[at(n + 1, m - 1)] + S * W[at(n + 1, m - 1)]));
      ay += 0.5 * ((-C * W[at(n + 1, m + 1)] + S * V[at(n + 1, m + 1)]) +
                   f * (-C * W[at(n + 1, m - 1)] + S * V[at(n + 1, m - 1)]));
      az += (n - m + 1) * (-C * V[at(n + 1, m)] - S * W[at(n + 1, m)]);
    }
  }
  const double k = c::GM_EARTH / (c::R_EGM * c::R_EGM);
  return {ax * k, ay * k, az * k};
}

double GravityField::potential(const Vec3& r, int degree) const {
  if (degree < 2 || degree > nmax_) throw std::invalid_argument("gravity degree out of range");
  std::vector<double> V, W;
  fill_vw(r, degree, V, W);
  const size_t stride = static_cast<size_t>(degree) + 2;
  // Central term uses the file's C00 (same as accel_ecef); n >= 1 terms use Neumaier summation.
  double sum = 0, comp = 0;
  auto add = [&](double x) {
    double t = sum + x;
    comp += (std::abs(sum) >= std::abs(x)) ? (sum - t) + x : (x - t) + sum;
    sum = t;
  };
  for (int n = 1; n <= degree; ++n)
    for (int m = 0; m <= n; ++m) {
      size_t k = static_cast<size_t>(n) * stride + m;
      add(C_[idx(n, m)] * V[k] + S_[idx(n, m)] * W[k]);
    }
  const double rn = std::sqrt(r.x * r.x + r.y * r.y + r.z * r.z);
  return c::GM_EARTH / rn * C_[idx(0, 0)] + c::GM_EARTH / c::R_EGM * (sum + comp);
}

}  // namespace fts
