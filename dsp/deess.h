// JKSH DeEss engine: turns down sharp "s", "sh" and "t" sounds.
// - Detection: the signal through a high-pass (24 dB/oct) or a band-pass at the chosen frequency, peak level with a
//   short hold. Absolute: the threshold is that level in dBFS. Relative: the threshold is how loud the sibilance is
//   compared to the whole signal, so it works the same on a quiet and a loud take.
// - Split: only the highs above the frequency are turned down (lows = 4th-order low-pass, highs = input - lows, so with
//   nothing to reduce the output is exactly the input). Wideband: the whole signal is turned down.
// - Range: the most it will ever reduce. Lookahead delays the audio so the reduction is in place before the "s".
// Made for the stage too:
// - Live: no lookahead, so no delay at all (the lookahead setting is ignored and the latency is 0).
// - Auto threshold: relative detection against a threshold that follows how bright this singer normally is (a slow
//   average of the relative level while there is signal), so only what sticks out is reduced, whatever the mic
//   distance or level. Sensitivity sets how far above that average it starts (100 % = 3 dB, 0 % = 21 dB).
// - Auto frequency: a bank of band-passes listens while something sibilant is going on and moves the frequency to
//   the band where this singer's "s" is loudest (only when another band is clearly louder, so it doesn't wander).
// - Bleed guard: cymbals and hi-hats spread up into the air band (above 13 kHz) about as loud as their main band; an
//   "s" falls off there. The more cymbal-like, the less it counts, scaled by the guard amount.
// - Switching mode or listen crossfades (20 ms) and the frequency can move while playing, so nothing clicks.
#pragma once
#include "comp.h"

namespace jfx::deess {

struct Params {
  double freq = 6000, threshold = -30, range_db = 8, release_ms = 60, lookahead_ms = 0, link = 1;
  bool split = true, band = false, relative = false, listen = false;
  bool live = false, auto_threshold = false, auto_freq = false;
  double sensitivity = 50, guard = 0;  // % / 0..1
};

class Engine {
 public:
  static constexpr double kMaxLookaheadMs = 10;
  static constexpr int kBands = 8;
  static constexpr double kCentres[kBands] = {3500, 4200, 5000, 6000, 7100, 8400, 10000, 11800};

  void prepare(double sr) {
    sr_ = sr;
    len_ = int(std::ceil(kMaxLookaheadMs * sr / 1000)) + 2;
    for (auto& d : delay_) d.assign(size_t(len_), 0.0f);
    att_ = smooth_coef(0.5, sr);
    hold_len_ = int(0.005 * sr);
    peak_rel_ = smooth_coef(10, sr);
    avg_up_ = smooth_coef(6000, sr);
    avg_down_ = smooth_coef(1500, sr);
    energy_k_ = smooth_coef(3000, sr);
    blend_k_ = smooth_coef(20, sr);
    nb_ = 0;
    for (int b = 0; b < kBands; ++b)
      if (kCentres[b] < sr * 0.42) bank_[nb_++].set(Svf::BandPass, kCentres[b], 2.5, 0, sr);
    for (auto& f : sib_hp_) f.set(Svf::HighPass, 3000, 0.70710678, 0, sr);
    has_air_ = sr * 0.45 > 14500;
    for (auto& f : air_) f.set(Svf::HighPass, 13000, 0.70710678, 0, sr);
    configured_ = false;
    reset();
  }
  void reset() {
    for (auto& d : delay_) std::fill(d.begin(), d.end(), 0.0f);
    w_ = 0;
    for (auto& f : det_) f.reset();
    for (auto& f : lp_) f.reset();
    for (auto& f : lis_) f.reset();
    for (auto& f : bank_) f.reset();
    for (auto& f : sib_hp_) f.reset();
    for (auto& f : air_) f.reset();
    for (int c = 0; c < 2; ++c) {
      gr_[c] = 0; pk_[c] = 0; full_[c] = 0; hold_[c] = 0; hold_full_[c] = 0; avg_[c] = kStartAvg;
    }
    for (auto& e : energy_) e = 0;
    air_pk_ = sib_pk_ = mono_full_ = s_pk_ = 0; air_hold_ = sib_hold_ = mono_hold_ = s_hold_ = 0;
    split_m_ = p_.split ? 1 : 0;
    listen_m_ = p_.listen ? 1 : 0;
  }
  void set(const Params& p) {
    const bool first = !configured_;
    const bool auto_changed = p.auto_freq != p_.auto_freq;
    const bool refilter = first || p.band != p_.band || auto_changed || (!p.auto_freq && p.freq != p_.freq);
    p_ = p;
    if (first || auto_changed) best_ = nearest_band(p.band ? p.freq : p.freq / 0.72);
    if (refilter) retune(p.auto_freq ? auto_target() : p.freq, first);
    if (first) { split_m_ = p.split ? 1 : 0; listen_m_ = p.listen ? 1 : 0; }
    configured_ = true;
    la_ = p.live ? 0 : std::clamp(int(std::lround(p.lookahead_ms * sr_ / 1000)), 0, len_ - 2);
    rel_ = smooth_coef(std::max(5.0, p.release_ms), sr_);
  }
  int latency() const { return la_; }
  double frequency() const { return freq_; }  // in use now (moves in auto)
  // the threshold in use (dB; relative to the whole signal in relative/auto mode)
  double threshold() const {
    const double avg = nch_ == 2 ? std::max(avg_[0], avg_[1]) : avg_[0];  // (mono: the second one never moves)
    return p_.auto_threshold ? std::clamp(avg, -50.0, -3.0) + margin() : p_.threshold;
  }

  // in place; returns the deepest reduction in this block (dB, <= 0)
  float process(float* const* ch, int nch, int n) {
    nch = std::min(nch, 2);
    nch_ = nch;
    float deepest = 0;
    const double R = 4, knee = 6;
    const bool rel = p_.relative || p_.auto_threshold;
    const double split_t = p_.split ? 1 : 0, listen_t = p_.listen ? 1 : 0;
    for (int i = 0; i < n; ++i) {
      double lvl[2] = {-200, -200}, thr[2] = {p_.threshold, p_.threshold};
      double det_max = 0;
      for (int c = 0; c < nch; ++c) {
        const float x = ch[c][i];
        const double det = det_[1].tick(det_[0].tick(x, c), c);
        det_max = std::max(det_max, std::abs(det));
        lvl[c] = 20 * std::log10(std::max(peak(pk_[c], hold_[c], std::abs(det)), 1e-10));
        if (rel) {  // sibilance compared to the whole; below -60 dBFS there's nothing to de-ess (pauses)
          const double full = peak(full_[c], hold_full_[c], std::abs(x));
          lvl[c] = full < 1e-3 ? -200 : lvl[c] - 20 * std::log10(full);
          if (p_.auto_threshold && full >= 1e-3) {  // learn this singer's normal brightness
            const double a = std::clamp(lvl[c], -60.0, 0.0);
            avg_[c] = a + (avg_[c] - a) * (a > avg_[c] ? avg_up_ : avg_down_);
          }
          if (p_.auto_threshold) thr[c] = std::clamp(avg_[c], -50.0, -3.0) + margin();
        }
      }
      // mono analysis: auto frequency and bleed guard
      const double mono = nch == 2 ? 0.5 * (double(ch[0][i]) + ch[1][i]) : ch[0][i];
      if (p_.auto_freq || p_.guard > 0) {
        const double mfull = peak(mono_full_, mono_hold_, std::abs(mono));
        const double s = sib_hp_[1].tick(sib_hp_[0].tick(float(mono), 0), 0);
        // the highs carry much of it right now (held levels: a per-sample test would favour one phase of the wave)
        const bool sibilant = mfull > 1e-3 && peak(s_pk_, s_hold_, std::abs(s)) > 0.25 * mfull;
        if (p_.auto_freq)
          for (int b = 0; b < nb_; ++b) {
            const double y = bank_[b].tick(float(mono), 0);
            energy_[b] = energy_[b] * energy_k_ + (sibilant ? y * y : 0.0);
          }
        if (p_.guard > 0 && has_air_) {
          const double a = air_[1].tick(air_[0].tick(float(mono), 0), 0);
          const double air_db = 20 * std::log10(std::max(peak(air_pk_, air_hold_, std::abs(a)), 1e-10));
          const double sib_db = 20 * std::log10(std::max(peak(sib_pk_, sib_hold_, det_max), 1e-10));
          const double penalty = std::min(p_.guard, 1.0) * std::clamp((air_db - sib_db + 9) * 1.5, 0.0, 18.0);
          for (auto& l : lvl) l -= penalty;
        }
      }
      if (nch == 2) {  // link: both channels follow the one furthest over its threshold
        const double mx = std::max(lvl[0] - thr[0], lvl[1] - thr[1]);
        for (int c = 0; c < 2; ++c) lvl[c] = thr[c] + p_.link * mx + (1 - p_.link) * (lvl[c] - thr[c]);
      }
      split_m_ = split_t + (split_m_ - split_t) * blend_k_;
      listen_m_ = listen_t + (listen_m_ - listen_t) * blend_k_;
      int r = w_ - la_; if (r < 0) r += len_;
      for (int c = 0; c < nch; ++c) {
        const float x = ch[c][i];
        delay_[c][size_t(w_)] = x;
        const float d = delay_[c][size_t(r)];
        const double target = std::max(-p_.range_db, comp::static_gain(lvl[c], thr[c], R, knee));
        double& g = gr_[c];
        g = target + (g - target) * (target < g ? att_ : rel_);
        if (g > -1e-9) g = 0;
        deepest = std::min(deepest, float(g));
        // every filter keeps running in every mode, so switching modes never pops
        const double lo = lp_[1].tick(lp_[0].tick(d, c), c);
        const double heard = lis_[1].tick(lis_[0].tick(d, c), c);  // the detector's band, in time with the audio
        const double gain = db_to_gain(g);
        const double split_out = lo + (d - lo) * gain, wide_out = d * gain;
        double y = split_m_ >= 1 ? split_out : split_m_ <= 0 ? wide_out : split_m_ * split_out + (1 - split_m_) * wide_out;
        if (listen_m_ > 1e-6) y = listen_m_ * heard + (1 - listen_m_) * y;
        ch[c][i] = float(y);
      }
      if (++w_ >= len_) w_ = 0;
    }
    if (std::abs(split_m_ - split_t) < 1e-6) split_m_ = split_t;
    if (std::abs(listen_m_ - listen_t) < 1e-6) listen_m_ = listen_t;
    if (p_.auto_freq && nb_ > 0) {  // move only when another band is clearly louder
      int top = 0;
      for (int b = 1; b < nb_; ++b) if (energy_[b] > energy_[top]) top = b;
      if (top != best_ && energy_[top] > 1.4 * energy_[best_] && energy_[top] > 1e-6) {
        best_ = top;
        retune(auto_target(), false);
      }
    }
    return deepest;
  }

 private:
  static constexpr double kStartAvg = -24;
  double margin() const { return 21 - 0.18 * std::clamp(p_.sensitivity, 0.0, 100.0); }
  int nearest_band(double f) const {
    int b = 0;
    for (int k = 1; k < nb_; ++k) if (std::abs(std::log(kCentres[k] / f)) < std::abs(std::log(kCentres[b] / f))) b = k;
    return b;
  }
  // band detection listens at the "s" itself; high-pass detection and the split start a bit below it
  double auto_target() const { return nb_ ? kCentres[best_] * (p_.band ? 1.0 : 0.72) : p_.freq; }
  void retune(double f, bool clear) {
    f = std::clamp(f, 1000.0, sr_ * 0.45);
    freq_ = f;
    if (p_.band) { det_[0].set(Svf::BandPass, f, 1.4, 0, sr_); det_[1].set(Svf::Bell, f, 1, 0, sr_); }  // second stage: flat
    else for (auto& d : det_) d.set(Svf::HighPass, f, 0.70710678, 0, sr_);
    for (int k = 0; k < 2; ++k) {  // same tuning as the detector, own state
      const Svf keep = lis_[k];
      lis_[k] = det_[k];
      for (int c = 0; c < 2; ++c) {
        lis_[k].ic1[c] = clear ? 0 : keep.ic1[c];
        lis_[k].ic2[c] = clear ? 0 : keep.ic2[c];
      }
    }
    for (auto& l : lp_) l.set(Svf::LowPass, f, 0.70710678, 0, sr_);
  }
  double peak(double& pk, int& hold, double ax) const {
    if (ax >= pk) { pk = ax; hold = hold_len_; }
    else if (hold > 0) --hold;
    else pk *= peak_rel_;
    return pk;
  }
  double sr_ = 48000;
  Params p_;
  Svf det_[2], lp_[2], lis_[2], bank_[kBands], sib_hp_[2], air_[2];
  std::vector<float> delay_[2];
  int len_ = 1, w_ = 0, la_ = 0, hold_len_ = 240, hold_[2] = {0, 0}, hold_full_[2] = {0, 0};
  int nch_ = 2, nb_ = 0, best_ = 0, air_hold_ = 0, sib_hold_ = 0, mono_hold_ = 0, s_hold_ = 0;
  double gr_[2] = {0, 0}, pk_[2] = {0, 0}, full_[2] = {0, 0}, att_ = 0, rel_ = 0, peak_rel_ = 0;
  double avg_[2] = {kStartAvg, kStartAvg}, avg_up_ = 0, avg_down_ = 0, energy_[kBands] = {}, energy_k_ = 0;
  double air_pk_ = 0, sib_pk_ = 0, mono_full_ = 0, s_pk_ = 0, freq_ = 6000, split_m_ = 1, listen_m_ = 0, blend_k_ = 0;
  bool configured_ = false, has_air_ = false;
};

}  // namespace jfx::deess
