// JKSH MultiDrive engine: splits the sound into up to 4 bands (the same phase-aligned crossovers as MultiComp) and
// saturates each with its own character and amount (the four JKSH Drive curves). Runs at the rate it is given: the
// plug-in oversamples 4x around it. Per band: style, drive, mix, level, bypass, solo; auto gain keeps each band's
// level while it is pushed.
#pragma once
#include "drive.h"
#include "multiband.h"
#include <array>

namespace jfx::mdrive {

constexpr int kMaxBands = mb::kMaxBands;

struct BandParams {
  int style = drive::Tube;
  double drive_db = 6, mix = 1, level_db = 0;
  bool bypass = false, solo = false;
};

struct Params {
  int bands = 3;
  double xover[kMaxBands - 1] = {150, 1500, 7000};
  BandParams band[kMaxBands];
  double mix = 1, output_db = 0;
  bool auto_gain = true;
};

class Engine {
 public:
  // rate: the (oversampled) rate it runs at; max_n: the most samples per call
  void prepare(double rate, int max_n) {
    rate_ = rate;
    max_n_ = std::max(1, max_n);
    for (auto& b : buf_) for (auto& c : b) c.assign(size_t(max_n_), 0.0f);
    for (auto& b : dry_) for (auto& c : b) c.assign(size_t(max_n_), 0.0f);
    for (auto& s : shaper_) s.prepare(rate);
    for (int b = 0; b < kMaxBands; ++b) { level_[b].setup(20, rate); mixb_[b].setup(20, rate); act_[b].setup(15, rate); hear_[b].setup(15, rate); }
    mix_.setup(20, rate); out_.setup(20, rate);
    configured_ = false;
    last_style_.fill(-1);
    reset();
  }
  void reset() {
    xo_.reset();
    for (auto& s : shaper_) s.reset();
    first_ = true;
  }
  void set(const Params& p_in) {
    Params p = p_in;  // clamp first, then compare with what is running (so a pushed-back crossover isn't redone every block)
    p.bands = std::clamp(p.bands, 1, kMaxBands);
    for (int s = 0; s < kMaxBands - 1; ++s) {
      const double lo = s == 0 ? 20.0 : p.xover[s - 1] * 1.26;
      p.xover[s] = std::clamp(p.xover[s], lo, std::min(20000.0, rate_ * 0.45));
    }
    const bool split_changed = !configured_ || p.bands != p_.bands ||
                               !std::equal(p.xover, p.xover + kMaxBands - 1, p_.xover);
    p_ = p;
    if (split_changed) { xo_.set(p_.bands, p_.xover, rate_); configured_ = true; }
    bool any_solo = false;
    for (int b = 0; b < p_.bands; ++b) any_solo |= p_.band[b].solo;
    for (int b = 0; b < kMaxBands; ++b) {
      const auto& bp = p_.band[b];
      shaper_[b].set(bp.style, bp.drive_db);
      if (bp.style != last_style_[size_t(b)] || bp.drive_db != last_drive_[b]) {  // auto gain for this curve and drive
        const double g = db_to_gain(bp.drive_db);
        comp_[b] = g / std::max(1e-6, drive::curve_gain(bp.style, g));
        last_style_[size_t(b)] = bp.style; last_drive_[b] = bp.drive_db;
      }
      level_[b].set(db_to_gain(bp.level_db) * (p.auto_gain ? comp_[b] : 1.0));
      mixb_[b].set(std::clamp(bp.mix, 0.0, 1.0));
      act_[b].set(bp.bypass ? 0.0 : 1.0);
      hear_[b].set(!any_solo || bp.solo ? 1.0 : 0.0);
    }
    mix_.set(std::clamp(p.mix, 0.0, 1.0));
    out_.set(db_to_gain(p.output_db));
  }

  // in place, at the engine's rate; n <= max_n
  void process(float* const* ch, int nch, int n) {
    nch = std::min(nch, 2);
    n = std::min(n, max_n_);
    if (first_) {
      for (int b = 0; b < kMaxBands; ++b) { level_[b].reset(level_[b].target); mixb_[b].reset(mixb_[b].target); act_[b].reset(act_[b].target); hear_[b].reset(hear_[b].target); }
      mix_.reset(mix_.target); out_.reset(out_.target);
      first_ = false;
    }
    const int nb = p_.bands;
    // split
    for (int c = 0; c < nch; ++c)
      for (int i = 0; i < n; ++i) {
        float bands[kMaxBands];
        xo_.tick(ch[c][i], c, bands);
        for (int b = 0; b < nb; ++b) buf_[b][c][size_t(i)] = dry_[b][c][size_t(i)] = bands[b];
      }
    // saturate each band
    for (int b = 0; b < nb; ++b) {
      float* bc[2] = {buf_[b][0].data(), buf_[b][1].data()};
      shaper_[b].process(bc, nch, n);
    }
    // per band: mix and level, bypass and solo fades; then the global mix against the plain sum and the output level
    for (int i = 0; i < n; ++i) {
      double lv[kMaxBands], mx[kMaxBands], ac[kMaxBands], hr[kMaxBands];
      for (int b = 0; b < nb; ++b) { lv[b] = level_[b].next(); mx[b] = mixb_[b].next(); ac[b] = act_[b].next(); hr[b] = hear_[b].next(); }
      const double gm = mix_.next(), go = out_.next();
      for (int c = 0; c < nch; ++c) {
        double wet = 0, dry = 0;
        for (int b = 0; b < nb; ++b) {
          const double d = dry_[b][c][size_t(i)];
          const double w = d + mx[b] * (buf_[b][c][size_t(i)] * lv[b] - d);
          wet += (d + ac[b] * (w - d)) * hr[b];
          dry += d * hr[b];
        }
        ch[c][i] = float((dry + gm * (wet - dry)) * go);
      }
    }
  }

 private:
  double rate_ = 192000;
  int max_n_ = 1;
  Params p_;
  mb::Crossover xo_;
  drive::Shaper shaper_[kMaxBands];
  std::vector<float> buf_[kMaxBands][2], dry_[kMaxBands][2];
  Smoothed level_[kMaxBands], mixb_[kMaxBands], act_[kMaxBands], hear_[kMaxBands], mix_, out_;
  std::array<int, kMaxBands> last_style_{};
  double last_drive_[kMaxBands] = {-1, -1, -1, -1}, comp_[kMaxBands] = {1, 1, 1, 1};
  bool first_ = true, configured_ = false;
};

}  // namespace jfx::mdrive
