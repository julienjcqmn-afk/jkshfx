// Small shared helpers for the JKSH FX sound engines (plain C++, no JUCE: testable on its own).
#pragma once
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>

namespace jfx {

constexpr double kPi = 3.14159265358979323846;

inline double db_to_gain(double db) { return std::pow(10.0, db / 20.0); }
inline double gain_to_db(double g) { return 20.0 * std::log10(std::max(g, 1e-12)); }
inline float flush(float v) { return std::abs(v) < 1e-20f ? 0.0f : v; }  // keeps decaying states out of denormals

// one-pole smoothing coefficient for a time constant (time to reach ~63%)
inline double smooth_coef(double ms, double sr) { return ms <= 0 ? 0.0 : std::exp(-1000.0 / (ms * sr)); }

// a value that glides towards its target (parameter changes without clicks)
struct Smoothed {
  double value = 0, target = 0, coef = 0;
  void setup(double ms, double sr) { coef = smooth_coef(ms, sr); }
  void reset(double v) { value = target = v; }
  void set(double v) { target = v; }
  double next() { value = target + (value - target) * coef; return value; }
  // advance n samples at once (for per-block coefficient updates)
  double skip(int n) { value = target + (value - target) * std::pow(coef, n); return value; }
  bool settled() const { return std::abs(value - target) < 1e-6 * (1 + std::abs(target)); }
};

// small fast random numbers (xorshift32), uniform in [-1, 1)
struct Rng {
  uint32_t s = 0x9E3779B9u;
  explicit Rng(uint32_t seed = 1) : s(seed ? seed * 2654435761u : 0x9E3779B9u) {}
  float next() {
    s ^= s << 13; s ^= s >> 17; s ^= s << 5;
    return float(int32_t(s)) * (1.0f / 2147483648.0f);
  }
};

// ---------- filters ----------

// Topology-preserving state-variable filter (Simper/Cytomic). Safe to retune every sample; its response equals the
// analog prototype H(s) = (m0 s^2 + (m0 k + m1) s + m0 + m2) / (s^2 + k s + 1), mapped with the bilinear transform.
struct Svf {
  enum Type { Bell, LowShelf, HighShelf, LowPass, HighPass, Notch, BandPass, AllPass };
  double a1 = 1, a2 = 0, a3 = 0, m0 = 1, m1 = 0, m2 = 0, k = 1, g = 0;
  double ic1[2] = {0, 0}, ic2[2] = {0, 0};

  void set(Type t, double freq, double q, double gain_db, double sr) {
    freq = std::clamp(freq, 1.0, sr * 0.49);
    q = std::max(q, 0.025);
    const double A = std::pow(10.0, gain_db / 40.0);
    g = std::tan(kPi * freq / sr);
    k = 1.0 / q;
    switch (t) {
      case Bell: k = 1.0 / (q * A); m0 = 1; m1 = k * (A * A - 1); m2 = 0; break;
      case LowShelf: g /= std::sqrt(A); m0 = 1; m1 = k * (A - 1); m2 = A * A - 1; break;
      case HighShelf: g *= std::sqrt(A); m0 = A * A; m1 = k * (1 - A) * A; m2 = 1 - A * A; break;
      case LowPass: m0 = 0; m1 = 0; m2 = 1; break;
      case HighPass: m0 = 1; m1 = -k; m2 = -1; break;
      case Notch: m0 = 1; m1 = -k; m2 = 0; break;
      case BandPass: m0 = 0; m1 = k; m2 = 0; break;  // 0 dB at the centre
      case AllPass: m0 = 1; m1 = -2 * k; m2 = 0; break;
    }
    a1 = 1 / (1 + g * (g + k)); a2 = g * a1; a3 = g * a2;
  }
  // any stable digital biquad (b0 + b1 z^-1 + b2 z^-2) / (1 + a1 z^-1 + a2 z^-2), run in this structure
  void set_biquad(double b0, double b1, double b2, double a1, double a2) {
    const double d0 = 1 + a1 + a2, d1 = 2 * (1 - a2), d2 = 1 - a1 + a2;  // the same filter, written in s
    const double n0 = b0 + b1 + b2, n1 = 2 * (b0 - b2), n2 = b0 - b1 + b2;
    g = std::sqrt(std::max(d0, 1e-30) / d2);
    k = d1 / (d2 * g);
    m0 = n2 / d2;
    m1 = n1 / (d2 * g) - m0 * k;
    m2 = n0 / std::max(d0, 1e-30) - m0;
    this->a1 = 1 / (1 + g * (g + k)); this->a2 = g * this->a1; a3 = g * this->a2;
  }
  inline float tick(float x, int c) {
    const double v3 = x - ic2[c];
    const double v1 = a1 * ic1[c] + a2 * v3;
    const double v2 = ic2[c] + a2 * ic1[c] + a3 * v3;
    ic1[c] = 2 * v1 - ic1[c];
    ic2[c] = 2 * v2 - ic2[c];
    if (std::abs(ic1[c]) < 1e-20) ic1[c] = 0;
    if (std::abs(ic2[c]) < 1e-20) ic2[c] = 0;
    return float(m0 * x + m1 * v1 + m2 * v2);
  }
  void reset() { ic1[0] = ic1[1] = ic2[0] = ic2[1] = 0; }
  // complex response at a frequency (for drawing and tests)
  std::complex<double> response(double f, double sr) const {
    const std::complex<double> s(0, std::tan(kPi * std::min(f, sr * 0.4999) / sr) / g);
    return (m0 * s * s + (m0 * k + m1) * s + (m0 + m2)) / (s * s + k * s + 1.0);
  }
};

// The ideal (analog) curve of an Svf type: H(S) = (m0 S^2 + (m0 k + m1) S + m0 + m2) / (S^2 + k S + 1), S = j f / fp.
struct Analog2 {
  double k = 1, m0 = 1, m1 = 0, m2 = 0, fp = 1000;
  static Analog2 make(Svf::Type t, double freq, double q, double gain_db) {
    Analog2 a;
    q = std::max(q, 0.025);
    const double A = std::pow(10.0, gain_db / 40.0);
    a.k = 1 / q; a.fp = freq;
    switch (t) {
      case Svf::Bell: a.k = 1 / (q * A); a.m1 = a.k * (A * A - 1); break;
      case Svf::LowShelf: a.fp /= std::sqrt(A); a.m1 = a.k * (A - 1); a.m2 = A * A - 1; break;
      case Svf::HighShelf: a.fp *= std::sqrt(A); a.m0 = A * A; a.m1 = a.k * (1 - A) * A; a.m2 = 1 - A * A; break;
      case Svf::LowPass: a.m0 = 0; a.m2 = 1; break;
      case Svf::HighPass: a.m1 = -a.k; a.m2 = -1; break;
      case Svf::Notch: a.m1 = -a.k; break;
      case Svf::BandPass: a.m0 = 0; a.m1 = a.k; break;
      case Svf::AllPass: a.m1 = -2 * a.k; break;
    }
    return a;
  }
  std::complex<double> at(double f) const {
    const std::complex<double> s(0, f / fp);
    return (m0 * s * s + (m0 * k + m1) * s + (m0 + m2)) / (s * s + k * s + 1.0);
  }
  double mag2(double f) const {  // |H|^2, in real arithmetic (it runs 64 times per filter design)
    const double x = f / fp, x2 = x * x;
    const double nr = (m0 + m2) - m0 * x2, ni = (m0 * k + m1) * x, dr = 1 - x2, di = k * x;
    return (nr * nr + ni * ni) / (dr * dr + di * di);
  }
};

// Sets an Svf to a digital filter whose curve follows the analog one up to the top of the audio range, without the
// "cramping" of the plain bilinear design (bells narrowing, shelves bending near half the sample rate). The poles are
// placed where the analog poles map exactly (impulse invariance); the zeros are fitted to the analog loudness curve
// at 64 frequencies (least squares on the relative error of |H|^2, which is linear in the three unknowns; after
// M. Vicanek, "Matched Second Order Digital Filters", 2016). When that fit is poor (a resonant shelf whose pole lies
// above the top of the range) the bilinear poles are tried too and the closer fit is kept. The result runs in the
// same modulation-safe Svf structure.
namespace detail {
struct Fit { double b0, b1, b2, err; };
}  // namespace detail
// fitting frequencies for set_matched: 64 points, log-spaced from 20 Hz to just below half the sample rate. Owners
// (the EQ engine) keep one per sample rate; without one, set_matched builds it on the stack (display, tests).
struct FitGrid {
  static constexpr int kN = 64;
  double sr = 0, f[kN], p0[kN], p1[kN], p2[kN];
  void init(double rate) {
    sr = rate;
    for (int i = 0; i < kN; ++i) {
      f[i] = 20 * std::pow(rate * 0.49 / 20, i / double(kN - 1));
      p1[i] = std::pow(std::sin(kPi * f[i] / rate), 2); p0[i] = 1 - p1[i]; p2[i] = 4 * p0[i] * p1[i];
    }
  }
};
namespace detail {
inline Fit fit_zeros(const Analog2& an, Svf::Type t, double a1, double a2, double freq, double sr, const FitGrid& G) {
  using Grid = FitGrid;
  const double A0 = (1 + a1 + a2) * (1 + a1 + a2), A1 = (1 - a1 + a2) * (1 - a1 + a2), A2 = -4 * a2;
  const int nu = t == Svf::HighPass ? 1 : t == Svf::BandPass ? 2 : 3;  // high pass: double zero at 0 Hz
  double T[Grid::kN], M[3][3] = {}, v[3] = {};
  auto add = [&](double p0, double p1, double p2, double target, double weight) {
    double bas[3];
    if (nu == 1) bas[0] = p1 * p1;
    else if (nu == 2) { bas[0] = p1; bas[1] = p2; }
    else { bas[0] = p0; bas[1] = p1; bas[2] = p2; }
    const double wt = weight / target;
    for (int a = 0; a < nu; ++a) {
      v[a] += bas[a] * wt * weight;
      for (int b = 0; b < nu; ++b) M[a][b] += bas[a] * bas[b] * wt * wt;
    }
  };
  for (int i = 0; i < Grid::kN; ++i) {
    T[i] = an.mag2(G.f[i]) * (A0 * G.p0[i] + A1 * G.p1[i] + A2 * G.p2[i]);
    if (T[i] >= 1e-30) add(G.p0[i], G.p1[i], G.p2[i], T[i], 1);
  }
  {  // the band's own frequency counts extra: that's where you hear and see the setting
    const double fc = std::min(freq, sr * 0.49);
    const double p1 = std::pow(std::sin(kPi * fc / sr), 2), p0 = 1 - p1, p2 = 4 * p0 * p1;
    const double tc = an.mag2(fc) * (A0 * p0 + A1 * p1 + A2 * p2);
    if (tc >= 1e-30) add(p0, p1, p2, tc, 6);
  }
  double x[3] = {0, 0, 0};
  for (int c = 0; c < nu; ++c) {  // Gaussian elimination with pivoting
    int p = c;
    for (int r = c + 1; r < nu; ++r) if (std::abs(M[r][c]) > std::abs(M[p][c])) p = r;
    for (int b = 0; b < 3; ++b) std::swap(M[c][b], M[p][b]);
    std::swap(v[c], v[p]);
    if (std::abs(M[c][c]) < 1e-300) return {1, 0, 0, 1e9};
    for (int r = c + 1; r < nu; ++r) {
      const double k = M[r][c] / M[c][c];
      for (int b = c; b < nu; ++b) M[r][b] -= k * M[c][b];
      v[r] -= k * v[c];
    }
  }
  for (int c = nu - 1; c >= 0; --c) {
    double sum = v[c];
    for (int b = c + 1; b < nu; ++b) sum -= M[c][b] * x[b];
    x[c] = sum / M[c][c];
  }
  double B0, B1, B2;
  if (nu == 1) { B0 = 0; B1 = x[0]; B2 = -x[0] / 4; }
  else if (nu == 2) { B0 = 0; B1 = x[0]; B2 = x[1]; }
  else { B0 = x[0]; B1 = x[1]; B2 = x[2]; }
  B0 = std::max(B0, 0.0); B1 = std::max(B1, 0.0);
  const double s0 = std::sqrt(B0), s1 = std::sqrt(B1), W = 0.5 * (s0 + s1);
  Fit f;
  f.b0 = 0.5 * (W + std::sqrt(std::max(0.0, W * W + B2)));
  f.b1 = 0.5 * (s0 - s1);
  f.b2 = W - f.b0;
  // worst error of the realised filter at the fitting points, in dB
  const double C0 = (f.b0 + f.b1 + f.b2) * (f.b0 + f.b1 + f.b2), C1 = (f.b0 - f.b1 + f.b2) * (f.b0 - f.b1 + f.b2), C2 = -4 * f.b0 * f.b2;
  double worst = 1;
  for (int i = 0; i < Grid::kN; ++i) {
    if (T[i] < 1e-30) continue;
    const double ratio = std::max(C0 * G.p0[i] + C1 * G.p1[i] + C2 * G.p2[i], 1e-30) / T[i];
    worst = std::max(worst, std::max(ratio, 1 / ratio));
  }
  f.err = 10 * std::log10(worst);
  return f;
}
}  // namespace detail

inline void set_matched(Svf& f, Svf::Type t, double freq, double q, double gain_db, double sr,
                        const FitGrid* grid = nullptr) {
  FitGrid local;
  if (!grid || grid->sr != sr) { local.init(sr); grid = &local; }
  const double nyq = sr / 2;
  freq = std::clamp(freq, 1.0, nyq * 0.995);
  q = std::max(q, 0.025);
  const Analog2 an = Analog2::make(t, freq, q, gain_db);
  const double w = 2 * kPi * std::min(an.fp, nyq * 0.995) / sr, zeta = an.k / 2, r = std::exp(-zeta * w);
  double a1 = zeta <= 1 ? -2 * r * std::cos(std::sqrt(1 - zeta * zeta) * w)
                        : -2 * r * std::cosh(std::sqrt(zeta * zeta - 1) * w);
  double a2 = r * r;
  if (t == Svf::Notch) {  // zeros exactly on the notch frequency, unity at 0 Hz
    const double c = std::cos(2 * kPi * freq / sr), sc = (1 + a1 + a2) / (2 - 2 * c);
    f.set_biquad(sc, -2 * c * sc, sc, a1, a2);
    return;
  }
  detail::Fit best = detail::fit_zeros(an, t, a1, a2, freq, sr, *grid);
  Svf blt;
  if (best.err > 0.5) {  // try the bilinear poles as well
    blt.set(t, freq, q, gain_db, sr);
    const double d2 = 1 / (blt.g * blt.g), d1 = blt.k / blt.g, d0 = 1, n = d0 + d1 + d2;
    const double c1 = (2 * d0 - 2 * d2) / n, c2 = (d0 - d1 + d2) / n;
    const detail::Fit other = detail::fit_zeros(an, t, c1, c2, freq, sr, *grid);
    if (other.err < best.err) { best = other; a1 = c1; a2 = c2; }
    // neither fits (a very narrow shelf at the very top): the plain bilinear shelf is closer there
    if (best.err > 3 && (t == Svf::LowShelf || t == Svf::HighShelf)) { f = blt; return; }
  }
  f.set_biquad(best.b0, best.b1, best.b2, a1, a2);
}

// first-order low/high pass with the same idea: exact pole, loudness matched at 0 Hz and half the sample rate
struct FirstOrder {
  double b0 = 1, b1 = 0, a1 = 0;
  double z[2] = {0, 0};
  void set(bool highpass, double freq, double sr) {
    freq = std::clamp(freq, 1.0, sr * 0.4975);
    const double p = std::exp(-2 * kPi * freq / sr), x = (sr / 2) / freq;
    const double ny = 1 / std::sqrt(1 + x * x);  // analog low pass at half the sample rate (high pass: x * ny)
    if (highpass) { b0 = 0.5 * (1 + p) * x * ny; b1 = -b0; }
    else { const double s0 = 1 - p, s1 = (1 + p) * ny; b0 = 0.5 * (s0 + s1); b1 = 0.5 * (s0 - s1); }
    a1 = -p;
  }
  inline float tick(float xin, int c) {  // transposed direct form II, double precision
    const double y = b0 * xin + z[c];
    z[c] = b1 * xin - a1 * y;
    if (std::abs(z[c]) < 1e-20) z[c] = 0;
    return float(y);
  }
  void reset() { z[0] = z[1] = 0; }
  std::complex<double> response(double f, double sr) const {
    const std::complex<double> zi = std::polar(1.0, -2 * kPi * f / sr);
    return (b0 + b1 * zi) / (1.0 + a1 * zi);
  }
};

// first-order TPT low/high pass (6 dB/oct)
struct OnePole {
  double G = 0, g = 0;
  double st[2] = {0, 0};
  bool high = false;
  void set(bool highpass, double freq, double sr) {
    high = highpass;
    g = std::tan(kPi * std::clamp(freq, 1.0, sr * 0.49) / sr);
    G = g / (1 + g);
  }
  inline float tick(float x, int c) {
    const double v = (x - st[c]) * G, lp = v + st[c];
    st[c] = lp + v;
    if (std::abs(st[c]) < 1e-20) st[c] = 0;
    return float(high ? x - lp : lp);
  }
  void reset() { st[0] = st[1] = 0; }
  std::complex<double> response(double f, double sr) const {
    const std::complex<double> s(0, std::tan(kPi * std::min(f, sr * 0.4999) / sr) / g);
    return high ? s / (s + 1.0) : 1.0 / (s + 1.0);
  }
};

// simple DC blocker (high pass ~5 Hz)
struct DcBlock {
  double r = 0.9995, x1[2] = {0, 0}, y1[2] = {0, 0};
  void setup(double sr) { r = std::exp(-2 * kPi * 5.0 / sr); }
  inline float tick(float x, int c) {
    const double y = x - x1[c] + r * y1[c];
    x1[c] = x; y1[c] = std::abs(y) < 1e-20 ? 0 : y;
    return float(y);
  }
  void reset() { x1[0] = x1[1] = y1[0] = y1[1] = 0; }
};

}  // namespace jfx
