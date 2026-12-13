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
