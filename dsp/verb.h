// JKSH Verb engine: algorithmic reverb.
// Input -> pre-delay -> diffuser (4 steps of 8-channel delays, polarity flips and Hadamard mixing: turns a click
// into a dense cloud) -> feedback delay network (8 delay lines, Householder mixing, per-line decay set from the
// decay time, damping filter and slow modulation in the loop). The diffuser's output is the early sound, the
// network's output the tail.
#pragma once
#include "util.h"

namespace jfx::verb {

enum Mode { Room, Hall, Plate, kModes };
constexpr int N = 8;

struct Params {
  int mode = Hall;
  double size = 0.5, decay_s = 2.5, predelay_ms = 20, damp_hz = 7000, low_cut = 80, high_cut = 16000;
  double mix = 0.25, width = 1, mod = 0.3, early = 0.5;  // early: level of the early reflections (0..1)
};

struct ModeShape { double min_ms, max_ms, diffusion_ms, early_gain; };
inline constexpr ModeShape kShapes[kModes] = {
    {18, 55, 20, 0.8},    // Room: short lines, clear early reflections
    {55, 150, 55, 0.45},  // Hall: long lines, slow build-up
    {12, 38, 10, 0.15}};  // Plate: very dense, almost no distinct early sound

inline void hadamard(double* x) {  // in-place 8-point Hadamard, scaled to keep energy
  for (int h = 1; h < N; h *= 2)
    for (int i = 0; i < N; i += 2 * h)
      for (int j = i; j < i + h; ++j) { const double a = x[j], b = x[j + h]; x[j] = a + b; x[j + h] = a - b; }
  const double s = 1 / std::sqrt(double(N));
  for (int i = 0; i < N; ++i) x[i] *= s;
}
inline void householder(double* x) {
  double sum = 0;
  for (int i = 0; i < N; ++i) sum += x[i];
  sum *= 2.0 / N;
  for (int i = 0; i < N; ++i) x[i] -= sum;
}

struct Line {  // a delay line read with linear interpolation (modulated) or at integer delay
  std::vector<float> b;
  int w = 0;
  void init(int len) { b.assign(size_t(std::max(len, 4)), 0.0f); w = 0; }
  void clear() { std::fill(b.begin(), b.end(), 0.0f); w = 0; }
  void push(float v) { b[size_t(w)] = v; if (++w >= int(b.size())) w = 0; }
  float at(int d) const { int i = w - d; if (i < 0) i += int(b.size()); return b[size_t(i)]; }
  float frac(double d) const {
    double rp = w - d;
    if (rp < 0) rp += double(b.size());
    const int i = int(rp);
    const double f = rp - i;
    const int j = (i + 1) % int(b.size());
    return float(b[size_t(i)] + f * (b[size_t(j)] - b[size_t(i)]));
  }
};

class Engine {
 public:
  void prepare(double sr) {
    sr_ = sr;
    pre_[0].init(int(0.5 * sr) + 4); pre_[1].init(int(0.5 * sr) + 4);
    const double max_ms = 150 * 2.0 * 1.15 + 5;  // largest mode, size 1, spread, modulation
    for (auto& l : fdn_) l.init(int(max_ms * sr / 1000) + 8);
    for (auto& step : diff_) for (auto& l : step) l.init(int(60 * sr / 1000) + 4);
    mix_.setup(20, sr);
    configured_ = false;
    reset();
  }
  void reset() {
    pre_[0].clear(); pre_[1].clear();
    for (auto& l : fdn_) l.clear();
    for (auto& step : diff_) for (auto& l : step) l.clear();
    for (auto& d : damp_) d.reset();
    lc_.reset(); hc_.reset();
    first_ = true;
  }
  void set(const Params& p) {
    const bool geometry = !configured_ || p.mode != p_.mode || p.size != p_.size;
    p_ = p;
    if (geometry) layout();
    for (int c = 0; c < N; ++c) {
      gain_[c] = std::pow(10.0, -3.0 * (delay_[c] / sr_) / std::max(0.05, p.decay_s));
      damp_[c].set(false, std::min(p.damp_hz, sr_ * 0.45), sr_);
    }
    pre_len_ = std::clamp(int(p.predelay_ms * sr_ / 1000), 0, int(pre_[0].b.size()) - 2);
    lc_.set(Svf::HighPass, std::max(20.0, p.low_cut), 0.7071, 0, sr_);
    hc_.set(Svf::LowPass, std::min(p.high_cut, sr_ * 0.45), 0.7071, 0, sr_);
    mix_.set(p.mix);
    mod_depth_ = p.mod * 0.0012 * sr_;  // up to 1.2 ms of slow wobble
    early_ = kShapes[p.mode].early_gain * p.early;
  }

  void process(float* const* ch, int nch, int n) {
    if (first_) { mix_.reset(mix_.target); first_ = false; }
    for (int i = 0; i < n; ++i) {
      const float inL = ch[0][i], inR = nch > 1 ? ch[1][i] : inL;
      pre_[0].push(inL); pre_[1].push(inR);
      const double l = pre_len_ ? pre_[0].at(pre_len_) : inL, r = pre_len_ ? pre_[1].at(pre_len_) : inR;
      // spread over 8 channels, then diffuse
      double x[N];
      for (int c = 0; c < N; ++c) x[c] = (c % 2 ? r : l) * (c & 2 ? -1 : 1);
      for (int s = 0; s < 4; ++s) {
        for (int c = 0; c < N; ++c) {
          diff_[s][c].push(float(x[c]));
          x[c] = diff_[s][c].at(diff_len_[s][c]) * (flip_[s][c] ? -1 : 1);
        }
        hadamard(x);
      }
      // feedback network
      double y[N];
      for (int c = 0; c < N; ++c) {
        lfo_[c] += lfo_inc_[c]; if (lfo_[c] > 2 * kPi) lfo_[c] -= 2 * kPi;
        const double d = delay_[c] + mod_depth_ * std::sin(lfo_[c]);
        y[c] = fdn_[c].frac(std::max(2.0, d));
      }
      double fb[N];
      for (int c = 0; c < N; ++c) fb[c] = damp_[c].tick(float(y[c] * gain_[c]), 0);
      householder(fb);
      for (int c = 0; c < N; ++c) fdn_[c].push(flush(float(fb[c] + x[c] * 0.6)));
      // outputs: tail from the network, early sound from the diffuser
      double outL = 0, outR = 0;
      for (int c = 0; c < N; ++c) {
        const double v = y[c] + early_ * x[c];
        outL += (c % 2 ? -1 : 1) * v * kOutL[c];
        outR += kOutR[c] * v;
      }
      outL *= 0.5; outR *= 0.5;
      double wl = lc_.tick(float(outL), 0), wr = lc_.tick(float(outR), 1);
      wl = hc_.tick(float(wl), 0); wr = hc_.tick(float(wr), 1);
      const double mid = 0.5 * (wl + wr), side = 0.5 * (wl - wr) * p_.width;
      wl = mid + side; wr = mid - side;
      const double mix = mix_.next();
      if (nch > 1) {
        ch[0][i] = float(inL * (1 - mix) + wl * mix);
        ch[1][i] = float(inR * (1 - mix) + wr * mix);
      } else {
        ch[0][i] = float(inL * (1 - mix) + 0.5 * (wl + wr) * mix);
      }
    }
  }

 private:
  static constexpr double kOutL[N] = {1, 1, 1, 1, 1, 1, 1, 1};
  static constexpr double kOutR[N] = {1, -1, -1, 1, 1, -1, -1, 1};
  void layout() {
    configured_ = true;
    const auto& sh = kShapes[p_.mode];
    const double base = sh.min_ms + p_.size * (sh.max_ms - sh.min_ms);
    Rng rng(1234 + p_.mode);
    for (int c = 0; c < N; ++c) {  // spread between base and 2x base (exponential), slightly jittered
      const double ms = base * std::pow(2.0, (c + 0.5 + 0.4 * rng.next()) / N);
      delay_[c] = ms * sr_ / 1000;
      lfo_inc_[c] = 2 * kPi * (0.15 + 0.11 * c) / sr_;
      lfo_[c] = c * 0.7;
    }
    // diffuser: step lengths halve; each channel delayed by a random amount within its slice
    double range = sh.diffusion_ms * (0.6 + 0.8 * p_.size);
    for (int s = 0; s < 4; ++s) {
      range *= 0.5;
      for (int c = 0; c < N; ++c) {
        const double lo = range * c / N, hi = range * (c + 1) / N;
        const double ms = lo + (hi - lo) * (0.5 + 0.5 * rng.next());
        diff_len_[s][c] = std::clamp(int(ms * sr_ / 1000), 1, int(diff_[s][c].b.size()) - 2);
        flip_[s][c] = rng.next() > 0;
      }
    }
  }
  double sr_ = 48000;
  Params p_;
  bool configured_ = false, first_ = true;
  Line pre_[2], fdn_[N], diff_[4][N];
  int pre_len_ = 0, diff_len_[4][N] = {};
  bool flip_[4][N] = {};
  double delay_[N] = {}, gain_[N] = {}, lfo_[N] = {}, lfo_inc_[N] = {};
  double mod_depth_ = 0, early_ = 0.5;
  OnePole damp_[N];
  Svf lc_, hc_;
  Smoothed mix_;
};

}  // namespace jfx::verb
