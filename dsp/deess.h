// JKSH DeEss engine: turns down sharp "s", "sh" and "t" sounds.
// - Detection: the signal through a high-pass (24 dB/oct) or a band-pass at the chosen frequency, peak level with a
//   short hold. Absolute: the threshold is that level in dBFS. Relative: the threshold is how loud the sibilance is
//   compared to the whole signal, so it works the same on a quiet and a loud take.
// - Split: only the highs above the frequency are turned down (lows = 4th-order low-pass, highs = input - lows, so with
//   nothing to reduce the output is exactly the input). Wideband: the whole signal is turned down.
// - Range: the most it will ever reduce. Lookahead delays the audio so the reduction is in place before the "s".
#pragma once
#include "comp.h"

namespace jfx::deess {

struct Params {
  double freq = 6000, threshold = -30, range_db = 8, release_ms = 60, lookahead_ms = 0, link = 1;
  bool split = true, band = false, relative = false, listen = false;
};

class Engine {
 public:
  static constexpr double kMaxLookaheadMs = 10;
  void prepare(double sr) {
    sr_ = sr;
    len_ = int(std::ceil(kMaxLookaheadMs * sr / 1000)) + 2;
    for (auto& d : delay_) d.assign(size_t(len_), 0.0f);
    att_ = smooth_coef(0.5, sr);
    hold_len_ = int(0.005 * sr);
    peak_rel_ = smooth_coef(10, sr);
    configured_ = false;
    reset();
  }
  void reset() {
    for (auto& d : delay_) std::fill(d.begin(), d.end(), 0.0f);
    w_ = 0;
    for (auto& f : det_) f.reset();
    for (auto& f : lp_) f.reset();
    for (auto& f : lis_) f.reset();
    for (int c = 0; c < 2; ++c) { gr_[c] = 0; pk_[c] = 0; full_[c] = 0; hold_[c] = 0; hold_full_[c] = 0; }
  }
  void set(const Params& p) {
    const bool refilter = !configured_ || p.freq != p_.freq || p.band != p_.band;
    p_ = p;
    if (refilter) {
      const double f = std::clamp(p.freq, 1000.0, sr_ * 0.45);
      if (p.band) { det_[0].set(Svf::BandPass, f, 1.4, 0, sr_); det_[1].set(Svf::Bell, f, 1, 0, sr_); }  // second stage: flat
      else for (auto& d : det_) d.set(Svf::HighPass, f, 0.70710678, 0, sr_);
      for (int k = 0; k < 2; ++k) lis_[k] = det_[k], lis_[k].reset();
      for (auto& l : lp_) l.set(Svf::LowPass, f, 0.70710678, 0, sr_);
      configured_ = true;
    }
    la_ = std::clamp(int(std::lround(p.lookahead_ms * sr_ / 1000)), 0, len_ - 2);
    rel_ = smooth_coef(std::max(5.0, p.release_ms), sr_);
  }
  int latency() const { return la_; }

  // in place; returns the deepest reduction in this block (dB, <= 0)
  float process(float* const* ch, int nch, int n) {
    nch = std::min(nch, 2);
    float deepest = 0;
    const double R = 4, knee = 6;
    for (int i = 0; i < n; ++i) {
      double lvl[2] = {-200, -200}, det[2] = {0, 0};
      for (int c = 0; c < nch; ++c) {
        const float x = ch[c][i];
        det[c] = det_[1].tick(det_[0].tick(x, c), c);
        lvl[c] = 20 * std::log10(std::max(peak(pk_[c], hold_[c], std::abs(det[c])), 1e-10));
        if (p_.relative) {  // sibilance compared to the whole; below -60 dBFS there's nothing to de-ess (pauses)
          const double full = peak(full_[c], hold_full_[c], std::abs(x));
          lvl[c] = full < 1e-3 ? -200 : lvl[c] - 20 * std::log10(full);
        }
      }
      if (nch == 2) {
        const double mx = std::max(lvl[0], lvl[1]);
        for (auto& l : lvl) l = p_.link * mx + (1 - p_.link) * l;
      }
      int r = w_ - la_; if (r < 0) r += len_;
      for (int c = 0; c < nch; ++c) {
        const float x = ch[c][i];
        delay_[c][size_t(w_)] = x;
        const float d = delay_[c][size_t(r)];
        const double target = std::max(-p_.range_db, comp::static_gain(lvl[c], p_.threshold, R, knee));
        double& g = gr_[c];
        g = target + (g - target) * (target < g ? att_ : rel_);
        if (g > -1e-9) g = 0;
        deepest = std::min(deepest, float(g));
        // every filter keeps running in every mode, so switching modes never pops
        const double lo = lp_[1].tick(lp_[0].tick(d, c), c);
        const double heard = lis_[1].tick(lis_[0].tick(d, c), c);  // the detector's band, in time with the audio
        const double gain = db_to_gain(g);
        if (p_.listen) ch[c][i] = float(heard);
        else if (p_.split) ch[c][i] = float(lo + (d - lo) * gain);
        else ch[c][i] = float(d * gain);
      }
      if (++w_ >= len_) w_ = 0;
    }
    return deepest;
  }

 private:
  double peak(double& pk, int& hold, double ax) const {
    if (ax >= pk) { pk = ax; hold = hold_len_; }
    else if (hold > 0) --hold;
    else pk *= peak_rel_;
    return pk;
  }
  double sr_ = 48000;
  Params p_;
  Svf det_[2], lp_[2], lis_[2];
  std::vector<float> delay_[2];
  int len_ = 1, w_ = 0, la_ = 0, hold_len_ = 240, hold_[2] = {0, 0}, hold_full_[2] = {0, 0};
  double gr_[2] = {0, 0}, pk_[2] = {0, 0}, full_[2] = {0, 0}, att_ = 0, rel_ = 0, peak_rel_ = 0;
  bool configured_ = false;
};

}  // namespace jfx::deess
