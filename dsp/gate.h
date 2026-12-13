// JKSH Gate engine: gate, downward expander and ducker.
// - Gate: opens when the level goes over the threshold, closes again when it drops hysteresis dB below it and the hold
//   time has passed; closed = turned down by the range.
// - Expander: below the threshold the level drops ratio times faster (ratio 2: 10 dB under -> 10 dB quieter), at most
//   by the range.
// - Ducker: while the detector (usually the sidechain) is over the threshold, the audio is turned down by the range.
// Detection: peak level of the detector signal through a low cut and a high cut (the track itself or the sidechain).
// Attack: how fast it opens (gate/expander) or ducks; release: how fast it closes or comes back. Lookahead delays the
// audio so the gate is already open when a hit arrives.
#pragma once
#include "util.h"

namespace jfx::gate {

enum Mode { Gate, Expand, Duck };

struct Params {
  int mode = Gate;
  double threshold = -40, range_db = 40, ratio = 2, attack_ms = 0.5, hold_ms = 20, release_ms = 100, hyst_db = 3;
  double lookahead_ms = 0, sc_low_hz = 20, sc_high_hz = 20000, link = 1;
  bool listen = false;
};

class Engine {
 public:
  static constexpr double kMaxLookaheadMs = 10;
  void prepare(double sr) {
    sr_ = sr;
    len_ = int(std::ceil(kMaxLookaheadMs * sr / 1000)) + 2;
    for (auto& d : delay_) d.assign(size_t(len_), 0.0f);
    for (auto& d : ddet_) d.assign(size_t(len_), 0.0f);
    pk_rel_ = smooth_coef(10, sr);
    configured_ = false;
    reset();
  }
  void reset() {
    for (auto& d : delay_) std::fill(d.begin(), d.end(), 0.0f);
    for (auto& d : ddet_) std::fill(d.begin(), d.end(), 0.0f);
    w_ = 0;
    lc_.reset(); hc_.reset();
    for (int c = 0; c < 2; ++c) { pk_[c] = 0; g_[c] = p_.mode == Duck ? 0 : -p_.range_db; open_[c] = false; hold_[c] = 0; }
  }
  void set(const Params& p) {
    const bool refilter = !configured_ || p.sc_low_hz != p_.sc_low_hz || p.sc_high_hz != p_.sc_high_hz;
    p_ = p;
    if (refilter) {
      lc_.set(Svf::HighPass, std::clamp(p.sc_low_hz, 10.0, sr_ * 0.45), 0.70710678, 0, sr_);
      hc_.set(Svf::LowPass, std::clamp(p.sc_high_hz, 20.0, sr_ * 0.45), 0.70710678, 0, sr_);
      configured_ = true;
    }
    la_ = std::clamp(int(std::lround(p.lookahead_ms * sr_ / 1000)), 0, len_ - 2);
    att_ = smooth_coef(std::max(0.01, p.attack_ms), sr_);
    rel_ = smooth_coef(std::max(1.0, p.release_ms), sr_);
    hold_len_ = int(std::max(0.0, p.hold_ms) * sr_ / 1000);
  }
  int latency() const { return la_; }
  bool is_open() const { return open_[0] || open_[1]; }

  // in place; side: the detector input (nullptr = the audio itself). Returns the deepest gain change (dB, <= 0).
  float process(float* const* ch, int nch, int n, const float* const* side = nullptr, int nside = 0) {
    nch = std::min(nch, 2);
    float deepest = 0;
    const bool low_on = p_.sc_low_hz > 20.5, high_on = p_.sc_high_hz < 19500;
    for (int i = 0; i < n; ++i) {
      double lvl[2] = {-200, -200}, det[2] = {0, 0};
      for (int c = 0; c < nch; ++c) {
        double x = side && nside > 0 ? side[std::min(c, nside - 1)][i] : ch[c][i];
        if (low_on) x = lc_.tick(float(x), c);
        if (high_on) x = hc_.tick(float(x), c);
        det[c] = x;
        const double ax = std::abs(x);
        pk_[c] = ax >= pk_[c] ? ax : pk_[c] * pk_rel_;
        lvl[c] = 20 * std::log10(std::max(pk_[c], 1e-10));
      }
      if (nch == 2) {
        const double mx = std::max(lvl[0], lvl[1]);
        for (auto& l : lvl) l = p_.link * mx + (1 - p_.link) * l;
      }
      int r = w_ - la_; if (r < 0) r += len_;
      for (int c = 0; c < nch; ++c) {
        // over the threshold opens (and restarts the hold); it closes below threshold - hysteresis once the hold ran out
        const double open_at = p_.threshold, close_at = p_.threshold - (p_.mode == Expand ? 0 : p_.hyst_db);
        if (lvl[c] >= open_at) { open_[c] = true; hold_[c] = hold_len_; }
        else if (hold_[c] > 0) --hold_[c];
        else if (lvl[c] < close_at) open_[c] = false;
        double target;
        switch (p_.mode) {
          case Expand:
            target = open_[c] ? 0 : std::max(-p_.range_db, (lvl[c] - p_.threshold) * (std::max(1.0, p_.ratio) - 1));
            break;
          case Duck: target = open_[c] ? -p_.range_db : 0; break;
          default: target = open_[c] ? 0 : -p_.range_db;
        }
        // attack = opening (or ducking), release = closing (or coming back)
        const bool attacking = p_.mode == Duck ? target < g_[c] : target > g_[c];
        g_[c] = target + (g_[c] - target) * (attacking ? att_ : rel_);
        deepest = std::min(deepest, float(g_[c]));
        const float x = ch[c][i];
        delay_[c][size_t(w_)] = x;
        const float d = delay_[c][size_t(r)];
        ddet_[c][size_t(w_)] = float(det[c]);  // listen: the detector, in time with the audio
        ch[c][i] = p_.listen ? ddet_[c][size_t(r)] : float(d * db_to_gain(g_[c]));
      }
      if (++w_ >= len_) w_ = 0;
    }
    return deepest;
  }

 private:
  double sr_ = 48000;
  Params p_;
  Svf lc_, hc_;
  std::vector<float> delay_[2], ddet_[2];
  int len_ = 1, w_ = 0, la_ = 0, hold_len_ = 0, hold_[2] = {0, 0};
  double pk_[2] = {0, 0}, g_[2] = {0, 0}, att_ = 0, rel_ = 0, pk_rel_ = 0;
  bool open_[2] = {false, false}, configured_ = false;
};

}  // namespace jfx::gate
