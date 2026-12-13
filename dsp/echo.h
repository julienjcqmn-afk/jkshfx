// JKSH Echo engine: a tape-style delay.
// The delay time glides like a tape machine changing speed (pitch bends instead of clicks); wow (slow) and
// flutter (fast) wobble it; each repeat runs through low/high cut and a soft saturator, so repeats get darker
// and rounder. Ping-pong bounces repeats between left and right. Ducking turns the echoes down while you play.
#pragma once
#include "util.h"

namespace jfx::echo {

struct Params {
  double time_ms = 375, feedback = 0.4, mix = 0.3, low_cut = 120, high_cut = 6000, drive = 0.2;
  double wow = 0.2, flutter = 0.15, width = 1, duck = 0, offset_ms = 0;  // offset: right channel later/earlier
  bool ping_pong = false;
};

class Engine {
 public:
  static constexpr double kMaxMs = 2500;
  void prepare(double sr) {
    sr_ = sr;
    len_ = int(std::ceil((kMaxMs + 60) * sr / 1000)) + 8;
    for (auto& b : buf_) b.assign(size_t(len_), 0.0f);
    time_.setup(120, sr); off_.setup(120, sr);
    mix_.setup(20, sr); fb_.setup(20, sr);
    duck_att_ = smooth_coef(5, sr); duck_rel_ = smooth_coef(250, sr);
    reset();
  }
  void reset() {
    for (auto& b : buf_) std::fill(b.begin(), b.end(), 0.0f);
    w_ = 0; lc_.reset(); hc_.reset(); env_ = 0; ph_wow_ = 0; ph_flut_ = 0.3; drift_ = 0; drift_target_ = 0;
    first_ = true;
  }
  void set(const Params& p) {
    p_ = p;
    time_.set(std::clamp(p.time_ms, 1.0, kMaxMs) * sr_ / 1000);
    off_.set(std::clamp(p.offset_ms, -50.0, 50.0) * sr_ / 1000);
    mix_.set(p.mix); fb_.set(std::clamp(p.feedback, 0.0, 1.1));
    lc_.set(Svf::HighPass, std::max(20.0, p.low_cut), 0.6, 0, sr_);
    hc_.set(Svf::LowPass, std::min(p.high_cut, sr_ * 0.45), 0.6, 0, sr_);
  }

  // in place; channels 1 or 2 (mono in, stereo out is handled by the plug-in copying the input first)
  void process(float* const* ch, int nch, int n) {
    if (first_) {
      time_.reset(time_.target); off_.reset(off_.target); mix_.reset(mix_.target); fb_.reset(fb_.target);
      first_ = false;
    }
    const double wow_depth = p_.wow * 0.004 * sr_, flut_depth = p_.flutter * 0.0004 * sr_;  // up to 4 ms / 0.4 ms
    const double wow_inc = 2 * kPi * 0.6 / sr_, flut_inc = 2 * kPi * 7.3 / sr_;
    const double drive = 1 + 4 * p_.drive;
    for (int i = 0; i < n; ++i) {
      const double base = time_.next(), off = off_.next(), mix = mix_.next(), fb = fb_.next();
      ph_wow_ += wow_inc; if (ph_wow_ > 2 * kPi) ph_wow_ -= 2 * kPi;
      ph_flut_ += flut_inc; if (ph_flut_ > 2 * kPi) ph_flut_ -= 2 * kPi;
      if ((i & 255) == 0) drift_target_ = rng_.next();  // slow random wander on top of the wow
      drift_ += (drift_target_ - drift_) * 0.0005;
      const double mod = wow_depth * (0.7 * std::sin(ph_wow_) + 0.3 * drift_) + flut_depth * std::sin(ph_flut_);
      const float inL = ch[0][i], inR = nch > 1 ? ch[1][i] : inL;
      // ducking: follow the input level
      const double lvl = std::max(std::abs(inL), std::abs(inR));
      env_ = lvl + (env_ - lvl) * (lvl > env_ ? duck_att_ : duck_rel_);
      const double duck = 1 / (1 + p_.duck * 12 * env_);
      float wet[2];
      for (int c = 0; c < 2; ++c) {
        double d = base + mod + (c == 1 ? off : 0) + (c == 1 ? flut_depth * 0.3 * std::cos(ph_flut_) : 0);
        d = std::clamp(d, 3.0, double(len_ - 4));  // 3: Hermite reads two samples ahead
        wet[c] = read(c, d);
      }
      // feedback path: filters + soft saturation
      float fbk[2];
      for (int c = 0; c < 2; ++c) {
        double v = lc_.tick(wet[c], c);
        v = hc_.tick(float(v), c);
        v = std::tanh(v * drive) / drive;
        fbk[c] = float(v * fb);
      }
      if (p_.ping_pong) {  // input enters on the left only; repeats cross over
        buf_[0][size_t(w_)] = flush(float(0.5 * (inL + inR) + fbk[1]));
        buf_[1][size_t(w_)] = flush(fbk[0]);
      } else {
        buf_[0][size_t(w_)] = flush(inL + fbk[0]);
        buf_[1][size_t(w_)] = flush(inR + fbk[1]);
      }
      if (++w_ >= len_) w_ = 0;
      // width on the echoes, then mix
      double wl = wet[0], wr = wet[1];
      const double mid = 0.5 * (wl + wr), side = 0.5 * (wl - wr) * p_.width;
      wl = (mid + side) * duck; wr = (mid - side) * duck;
      if (nch > 1) {
        ch[0][i] = float(inL * (1 - mix) + wl * mix);
        ch[1][i] = float(inR * (1 - mix) + wr * mix);
      } else {
        ch[0][i] = float(inL * (1 - mix) + 0.5 * (wl + wr) * mix);
      }
    }
  }

 private:
  // 4-point Hermite interpolation, d samples behind the write position
  float read(int c, double d) const {
    double rp = w_ - d;
    while (rp < 0) rp += len_;
    const int i1 = int(rp);
    const double f = rp - i1;
    const int i0 = (i1 - 1 + len_) % len_, i2 = (i1 + 1) % len_, i3 = (i1 + 2) % len_;
    const auto& b = buf_[c];
    const double y0 = b[size_t(i0)], y1 = b[size_t(i1)], y2 = b[size_t(i2)], y3 = b[size_t(i3)];
    const double c1 = 0.5 * (y2 - y0), c2 = y0 - 2.5 * y1 + 2 * y2 - 0.5 * y3, c3 = 0.5 * (y3 - y0) + 1.5 * (y1 - y2);
    return float(((c3 * f + c2) * f + c1) * f + y1);
  }
  double sr_ = 48000;
  Params p_;
  std::vector<float> buf_[2];
  int len_ = 1, w_ = 0;
  Smoothed time_, off_, mix_, fb_;
  Svf lc_, hc_;
  Rng rng_{7};
  double env_ = 0, duck_att_ = 0, duck_rel_ = 0, ph_wow_ = 0, ph_flut_ = 0, drift_ = 0, drift_target_ = 0;
  bool first_ = true;
};

// note lengths for tempo sync, in beats
struct NoteValue { const char* name; double beats; };
inline constexpr NoteValue kNotes[] = {
    {"1/64", 1.0 / 16}, {"1/32T", 1.0 / 12}, {"1/32", 1.0 / 8}, {"1/16T", 1.0 / 6}, {"1/32D", 3.0 / 16},
    {"1/16", 1.0 / 4},  {"1/8T", 1.0 / 3},   {"1/16D", 3.0 / 8}, {"1/8", 1.0 / 2},   {"1/4T", 2.0 / 3},
    {"1/8D", 3.0 / 4},  {"1/4", 1.0},        {"1/2T", 4.0 / 3},  {"1/4D", 3.0 / 2},  {"1/2", 2.0},
    {"1/1T", 8.0 / 3},  {"1/2D", 3.0},       {"1/1", 4.0}};
inline constexpr int kNumNotes = int(sizeof(kNotes) / sizeof(kNotes[0]));

}  // namespace jfx::echo
