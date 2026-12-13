// JKSH Comp engine: a compressor with five characters.
//   Clean   - feed-forward, peak detection: precise, transparent
//   Punch   - feedback (listens to its own output): lets the attack of a hit through, then grabs
//   Glue    - feed-forward RMS detection with a two-speed release: smooth bus compression
//   Opto    - RMS, and the release slows down the longer it has been compressing (like an optical cell)
//   Vintage - fast peak detection plus a touch of saturation that grows with the gain reduction
// Gain reduction is computed in dB with a soft knee and smoothed with separate attack and release.
#pragma once
#include "util.h"

namespace jfx::comp {

enum Style { Clean, Punch, Glue, Opto, Vintage, kStyles };

struct Params {
  double threshold = -18, ratio = 4, attack_ms = 10, release_ms = 120, knee_db = 6;
  double makeup_db = 0, mix = 1, sc_hpf_hz = 0, link = 1, lookahead_ms = 0;
  bool auto_makeup = false;
  int style = Clean;
};

// static curve: gain change in dB (<= 0) for an input level in dB
inline double static_gain(double x, double T, double R, double W) {
  const double over = x - T;
  if (W > 0 && 2 * std::abs(over) <= W) return (1 / R - 1) * (over + W / 2) * (over + W / 2) / (2 * W);
  if (over <= (W > 0 ? W / 2 : 0)) return 0;
  return (1 / R - 1) * over;
}
// same for the feedback style, where the level is the output's: gain = -(R-1) * over keeps the overall ratio R
inline double feedback_gain(double y, double T, double R, double W) {
  const double over = y - T;
  if (W > 0 && 2 * std::abs(over) <= W) return -(R - 1) * (over + W / 2) * (over + W / 2) / (2 * W);
  if (over <= (W > 0 ? W / 2 : 0)) return 0;
  return -(R - 1) * over;
}

inline double auto_makeup_db(const Params& p) {
  return -0.5 * static_gain(0, p.threshold, p.ratio, p.knee_db);
}

class Engine {
 public:
  static constexpr double kMaxLookaheadMs = 10;
  void prepare(double sr, int max_block) {
    sr_ = sr;
    delay_len_ = int(std::ceil(kMaxLookaheadMs * sr / 1000)) + 2;
    for (auto& d : delay_) d.assign(size_t(delay_len_), 0.0f);
    (void)max_block;
    mix_.setup(20, sr); makeup_.setup(20, sr);
    reset();
  }
  void reset() {
    for (auto& d : delay_) std::fill(d.begin(), d.end(), 0.0f);
    wpos_ = 0;
    for (int c = 0; c < 2; ++c) { gr_[c] = 0; rms_[c] = 0; slow_[c] = 0; held_[c] = 0; last_out_[c] = 0; }
    hpf_.reset();
    first_ = true;
  }
  void set(const Params& p) {
    p_ = p;
    hpf_.set(Svf::HighPass, std::max(10.0, p.sc_hpf_hz), 0.7071, 0, sr_);
    la_ = std::clamp(int(std::lround(p.lookahead_ms * sr_ / 1000)), 0, delay_len_ - 2);
    mix_.set(p.mix);
    makeup_.set(db_to_gain(p.makeup_db + (p.auto_makeup ? auto_makeup_db(p) : 0)));
    const double att = std::max(0.02, p.attack_ms), rel = std::max(1.0, p.release_ms);
    att_ = smooth_coef(att, sr_); rel_ = smooth_coef(rel, sr_);
    rel_slow_ = smooth_coef(rel * 6, sr_);
    att_slow_ = smooth_coef(std::max(150.0, att * 15), sr_);  // only a squeeze that lasts charges the slow follower
    rms_coef_ = smooth_coef(p.style == Glue ? 8.0 : 20.0, sr_);
    hold_coef_ = smooth_coef(1500, sr_);
  }
  int latency() const { return la_; }

  // main: the audio, processed in place; side: detector input (nullptr = the audio itself)
  // returns the deepest gain reduction in this block (dB, <= 0)
  float process(float* const* main, int nch, const float* const* side, int sch, int n) {
    if (first_) { mix_.reset(mix_.target); makeup_.reset(makeup_.target); first_ = false; }
    const bool fb = p_.style == Punch;
    const bool rms = p_.style == Glue || p_.style == Opto;
    const double T = p_.threshold, R = std::max(1.0, p_.ratio), W = std::max(0.0, p_.knee_db);
    float deepest = 0;
    for (int i = 0; i < n; ++i) {
      // detector levels (dB) per channel
      double lvl[2];
      for (int c = 0; c < nch && c < 2; ++c) {
        double x;
        if (fb) x = last_out_[c];
        else {
          const float* s = (side && sch > 0) ? side[std::min(c, sch - 1)] : main[c];
          x = s[i];
          if (p_.sc_hpf_hz > 0) x = hpf_.tick(float(x), c);
        }
        if (rms) {
          rms_[c] = x * x + (rms_[c] - x * x) * rms_coef_;
          lvl[c] = 10 * std::log10(std::max(rms_[c] * 2, 1e-20));  // a sine reads like its peak
        } else {
          lvl[c] = 20 * std::log10(std::max(std::abs(x), 1e-10));
        }
      }
      if (nch == 2) {
        const double mx = std::max(lvl[0], lvl[1]);
        lvl[0] = p_.link * mx + (1 - p_.link) * lvl[0];
        lvl[1] = p_.link * mx + (1 - p_.link) * lvl[1];
      }
      // delayed audio (lookahead)
      float dry[2] = {0, 0};
      for (int c = 0; c < nch && c < 2; ++c) {
        delay_[c][size_t(wpos_)] = main[c][i];
        int rp = wpos_ - la_; if (rp < 0) rp += delay_len_;
        dry[c] = delay_[c][size_t(rp)];
      }
      if (++wpos_ >= delay_len_) wpos_ = 0;
      const double mix = mix_.next(), mk = makeup_.next();
      for (int c = 0; c < nch && c < 2; ++c) {
        const double target = fb ? feedback_gain(lvl[c], T, R, W) : static_gain(lvl[c], T, R, W);
        double& g = gr_[c];
        if (p_.style == Glue)  // a slow follower: once a dip has lasted, it holds the release back
          slow_[c] = target + (slow_[c] - target) * (target < slow_[c] ? att_slow_ : rel_slow_);
        if (target < g) {
          g = target + (g - target) * att_;
        } else if (p_.style == Glue) {  // two-speed release: fast after short peaks, slow after long squeezes
          g = target + (g - target) * rel_;
          g = std::min(g, 0.5 * (g + slow_[c]));
        } else {
          double rc = rel_;
          if (p_.style == Opto) {  // the longer it held, the slower it lets go (up to 5x)
            const double slowdown = 1 + 4 * std::clamp(held_[c] / 6.0, 0.0, 1.0);
            rc = std::pow(rel_, 1 / slowdown);
          }
          g = target + (g - target) * rc;
        }
        held_[c] = -g + (held_[c] + g) * hold_coef_;
        if (g > -1e-9) g = 0;
        double y = dry[c] * db_to_gain(g);
        if (p_.style == Vintage && g < -0.5) {  // colour that grows with the squeeze
          const double drive = 1 + std::min(2.0, -g / 12);
          y = std::tanh(y * drive) / drive;
        }
        last_out_[c] = y;
        y *= mk;
        main[c][i] = float(dry[c] + mix * (y - dry[c]));
        deepest = std::min(deepest, float(g));
      }
    }
    return deepest;
  }

 private:
  double sr_ = 48000;
  Params p_;
  Svf hpf_;
  std::vector<float> delay_[2];
  int delay_len_ = 1, wpos_ = 0, la_ = 0;
  double gr_[2] = {0, 0}, rms_[2] = {0, 0}, slow_[2] = {0, 0}, held_[2] = {0, 0}, last_out_[2] = {0, 0};
  double att_ = 0, rel_ = 0, rel_slow_ = 0, att_slow_ = 0, rms_coef_ = 0, hold_coef_ = 0;
  Smoothed mix_, makeup_;
  bool first_ = true;
};

}  // namespace jfx::comp
