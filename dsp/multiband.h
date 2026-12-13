// JKSH MultiComp engine: splits the sound into up to 4 bands and compresses each on its own.
// - Crossovers: Linkwitz-Riley 24 dB/oct (two 12 dB Butterworth sections per side). Low and high of one split add
//   back to a flat all-pass, and every band gets the all-pass of the splits it didn't go through, so with nothing
//   compressing the bands add up to the input with a flat level (only a gentle phase turn at the crossovers).
// - Per band: threshold, ratio, attack, release, gain, bypass, solo. Feed-forward detection on the band itself
//   (or on the same band of the sidechain), soft knee, stereo-linked by default.
#pragma once
#include "comp.h"

namespace jfx::mb {

constexpr int kMaxBands = 4;

struct BandParams {
  double threshold = -20, ratio = 2, attack_ms = 10, release_ms = 150, gain_db = 0;
  bool bypass = false, solo = false;
};

struct Params {
  int bands = 3;                                  // 1..4
  double xover[kMaxBands - 1] = {120, 1000, 6000};  // Hz, ascending
  BandParams band[kMaxBands];
  double knee_db = 6, mix = 1, output_db = 0, link = 1;
  bool rms = false;      // RMS detection (smoother) instead of peak
  bool sidechain = false;  // detect on the external sidechain's bands
};

// Linkwitz-Riley 4th order split: lo + hi = 2nd-order all-pass (Q 0.707) at the same frequency
struct Split {
  Svf lp[2], hp[2];
  void set(double f, double sr) {
    for (auto& s : lp) s.set(Svf::LowPass, f, 0.70710678, 0, sr);
    for (auto& s : hp) s.set(Svf::HighPass, f, 0.70710678, 0, sr);
  }
  void reset() { for (auto& s : lp) s.reset(); for (auto& s : hp) s.reset(); }
  void tick(float x, int c, float& lo, float& hi) {
    lo = lp[1].tick(lp[0].tick(x, c), c);
    hi = hp[1].tick(hp[0].tick(x, c), c);
  }
};

// a tree of splits: band 0 = below xover 0, band 1 between 0 and 1, ...; phase-aligned with all-passes
struct Crossover {
  Split split[kMaxBands - 1];
  Svf ap[kMaxBands][kMaxBands - 1];  // ap[band][split]: the all-pass of a split this band didn't go through
  int nb = 1;
  void set(int bands, const double* f, double sr) {
    nb = bands;
    for (int s = 0; s < nb - 1; ++s) split[s].set(f[s], sr);
    for (int b = 0; b < kMaxBands; ++b)
      for (int s = 0; s < kMaxBands - 1; ++s) ap[b][s].set(Svf::AllPass, s < nb - 1 ? f[s] : 1000, 0.70710678, 0, sr);
  }
  void reset() {
    for (auto& s : split) s.reset();
    for (auto& row : ap) for (auto& a : row) a.reset();
  }
  // x -> out[0..nb-1]
  void tick(float x, int c, float* out) {
    float rest = x;
    for (int s = 0; s < nb - 1; ++s) {
      float lo, hi;
      split[s].tick(rest, c, lo, hi);
      out[s] = lo;
      rest = hi;
    }
    out[nb - 1] = rest;
    // band b went through splits 0..b (as low) or all of them (last band); the splits above b it skipped:
    for (int b = 0; b < nb - 1; ++b)
      for (int s = b + 1; s < nb - 1; ++s) out[b] = ap[b][s].tick(out[b], c);
  }
};

class Engine {
 public:
  void prepare(double sr) {
    sr_ = sr;
    mix_.setup(20, sr); out_.setup(20, sr);
    for (auto& m : makeup_) m.setup(20, sr);
    for (auto& a : active_) a.setup(15, sr);
    for (auto& h : heard_) h.setup(15, sr);
    configured_ = false;
    reset();
  }
  void reset() {
    xo_.reset(); xo_sc_.reset();
    for (int b = 0; b < kMaxBands; ++b) for (int c = 0; c < 2; ++c) { gr_[b][c] = 0; env_[b][c] = 0; hold_[b][c] = 0; }
    first_ = true;
  }
  void set(const Params& p_in) {
    Params p = p_in;  // clamp first, then compare with what is running (so a pushed-back crossover isn't redone every block)
    p.bands = std::clamp(p.bands, 1, kMaxBands);
    for (int s = 0; s < kMaxBands - 1; ++s) {  // keep them ascending and apart (a third of an octave at least)
      const double lo = s == 0 ? 20.0 : p.xover[s - 1] * 1.26;
      p.xover[s] = std::clamp(p.xover[s], lo, sr_ * 0.45);
    }
    const bool split_changed = !configured_ || p.bands != p_.bands ||
                               !std::equal(p.xover, p.xover + kMaxBands - 1, p_.xover);
    p_ = p;
    if (split_changed) { xo_.set(p_.bands, p_.xover, sr_); xo_sc_.set(p_.bands, p_.xover, sr_); configured_ = true; }
    for (int b = 0; b < kMaxBands; ++b) {
      const auto& bp = p_.band[b];
      att_[b] = smooth_coef(std::max(0.05, bp.attack_ms), sr_);
      rel_[b] = smooth_coef(std::max(1.0, bp.release_ms), sr_);
      makeup_[b].set(db_to_gain(bp.gain_db));
      active_[b].set(bp.bypass ? 0.0 : 1.0);
    }
    bool any_solo = false;
    for (int b = 0; b < p_.bands; ++b) any_solo |= p_.band[b].solo;
    for (int b = 0; b < kMaxBands; ++b) heard_[b].set(!any_solo || p_.band[b].solo ? 1.0 : 0.0);
    rms_coef_ = smooth_coef(10, sr_);
    hold_len_ = int(0.02 * sr_);
    peak_rel_ = smooth_coef(20, sr_);
    mix_.set(std::clamp(p.mix, 0.0, 1.0));
    out_.set(db_to_gain(p.output_db));
  }
  // deepest gain reduction per band in the last block (dB, <= 0), for the meters
  double gr_db(int b) const { return last_gr_[b]; }

  void process(float* const* ch, int nch, int n, const float* const* sc = nullptr, int nsc = 0) {
    if (first_) {
      mix_.reset(mix_.target); out_.reset(out_.target);
      for (auto& m : makeup_) m.reset(m.target);
      for (auto& a : active_) a.reset(a.target);
      for (auto& h : heard_) h.reset(h.target);
      first_ = false;
    }
    const int nb = p_.bands;
    const bool use_sc = p_.sidechain && sc && nsc > 0;
    double deepest[kMaxBands] = {0, 0, 0, 0};
    nch = std::min(nch, 2);
    for (int i = 0; i < n; ++i) {
      float band[2][kMaxBands], det[2][kMaxBands];
      for (int c = 0; c < nch; ++c) {
        xo_.tick(ch[c][i], c, band[c]);
        if (use_sc) xo_sc_.tick(sc[std::min(c, nsc - 1)][i], c, det[c]);
        else std::copy(band[c], band[c] + nb, det[c]);
      }
      const double mix = mix_.next(), og = out_.next();
      float y[2] = {0, 0};
      for (int b = 0; b < nb; ++b) {
        const auto& bp = p_.band[b];
        // bypass and solo fade (15 ms) instead of clicking
        const double act = active_[b].next(), hear = heard_[b].next();
        const double mk = 1 + (makeup_[b].next() - 1) * act;
        double lvl[2] = {-200, -200};
        for (int c = 0; c < nch; ++c) {
          const double x = det[c][b];
          if (p_.rms) {
            env_[b][c] = x * x + (env_[b][c] - x * x) * rms_coef_;
            lvl[c] = 10 * std::log10(std::max(env_[b][c] * 2, 1e-20));
          } else {  // peak, held 20 ms (a whole wave down to 50 Hz) so the reading doesn't sag between peaks
            double& pk = env_[b][c];
            const double ax = std::abs(x);
            if (ax >= pk) { pk = ax; hold_[b][c] = hold_len_; }
            else if (hold_[b][c] > 0) --hold_[b][c];
            else pk *= peak_rel_;
            lvl[c] = 20 * std::log10(std::max(pk, 1e-10));
          }
        }
        if (nch == 2) {
          const double mx = std::max(lvl[0], lvl[1]);
          for (auto& l : lvl) l = p_.link * mx + (1 - p_.link) * l;
        }
        for (int c = 0; c < nch; ++c) {
          double g = 0;
          if (act > 0) {
            const double target = comp::static_gain(lvl[c], bp.threshold, std::max(1.0, bp.ratio), p_.knee_db);
            double& s = gr_[b][c];
            s = target + (s - target) * (target < s ? att_[b] : rel_[b]);
            if (s > -1e-9) s = 0;
            g = s * act;
            if (!bp.bypass) deepest[b] = std::min(deepest[b], s);
          } else {
            gr_[b][c] = 0;
          }
          const double dry = band[c][b];
          const double wet = dry * db_to_gain(g) * mk;
          y[c] += float((dry + mix * (wet - dry)) * hear);
        }
      }
      for (int c = 0; c < nch; ++c) ch[c][i] = float(y[c] * og);
    }
    for (int b = 0; b < kMaxBands; ++b) last_gr_[b] = deepest[b];
  }

 private:
  double sr_ = 48000;
  Params p_;
  Crossover xo_, xo_sc_;
  double gr_[kMaxBands][2] = {}, env_[kMaxBands][2] = {}, att_[kMaxBands] = {}, rel_[kMaxBands] = {};
  double rms_coef_ = 0, peak_rel_ = 0, last_gr_[kMaxBands] = {};
  int hold_[kMaxBands][2] = {}, hold_len_ = 960;
  Smoothed makeup_[kMaxBands], active_[kMaxBands], heard_[kMaxBands], mix_, out_;
  bool first_ = true, configured_ = false;
};

}  // namespace jfx::mb
