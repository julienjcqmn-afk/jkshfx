// JKSH Drive engine: saturation with four characters.
//   Tube       - asymmetric soft curve: adds even harmonics (warm, thick)
//   Tape       - soft curve with high-frequency pre/de-emphasis (highs saturate first) and a small low bump
//   Transistor - firmer symmetric knee: odd harmonics (edgy, forward)
//   Fuzz       - hard asymmetric clipping (broken, aggressive)
// The shaper runs at the (oversampled) rate it is given; the plug-in oversamples 4x around it.
#pragma once
#include "util.h"

namespace jfx::drive {

enum Style { Tube, Tape, Transistor, Fuzz, kStyles };

struct Params {
  double drive_db = 12, tone = 0, low_cut = 20, high_cut = 20000, mix = 1, output_db = 0;
  bool auto_gain = true;
  int style = Tube;
};

inline double shape(int style, double x) {
  switch (style) {
    case Tube: {  // tanh around a bias point, re-centred and normalised to unity slope at zero
      constexpr double b = 0.35;
      const double t0 = std::tanh(b), slope = 1 - t0 * t0;
      return (std::tanh(x + b) - t0) / slope;
    }
    case Tape: return std::tanh(x);
    case Transistor: { const double x4 = x * x * x * x; return x / std::sqrt(std::sqrt(1 + x4)); }
    case Fuzz: return std::clamp(x * 1.2, -0.55, 0.9) / 0.9;
    default: return x;
  }
}

// output/input level ratio for a -12 dBFS sine through the curve at this drive (for auto gain)
inline double curve_gain(int style, double drive) {
  const double a = 0.25;
  double ein = 0, eout = 0, mean = 0;
  constexpr int N = 128;
  double ys[N];
  for (int i = 0; i < N; ++i) {
    const double x = a * std::sin(2 * kPi * (i + 0.5) / N);
    ys[i] = shape(style, x * drive);
    mean += ys[i];
    ein += x * x;
  }
  mean /= N;
  for (double y : ys) eout += (y - mean) * (y - mean);
  return std::sqrt(eout / std::max(ein, 1e-12));
}

// runs at the oversampled rate (filters that shape the tone run at the normal rate in the plug-in)
class Shaper {
 public:
  void prepare(double os_rate) {
    rate_ = os_rate;
    pre_.set(Svf::HighShelf, 3500, 0.6, 9, os_rate);
    post_.set(Svf::HighShelf, 3500, 0.6, -9, os_rate);
    dc_.setup(os_rate);
    drive_.setup(20, os_rate);
    reset();
  }
  void reset() { pre_.reset(); post_.reset(); dc_.reset(); first_ = true; }
  void set(int style, double drive_db) {
    style_ = style;
    drive_.set(db_to_gain(drive_db));
  }
  void process(float* const* ch, int nch, int n) {
    if (first_) { drive_.reset(drive_.target); first_ = false; }
    for (int c = 0; c < nch; ++c) {
      Smoothed d = drive_;
      float* x = ch[c];
      for (int i = 0; i < n; ++i) {
        const double g = d.next();
        double v = x[i];
        if (style_ == Tape) v = pre_.tick(float(v), c);
        v = shape(style_, v * g) / g;  // keep the level: the curve only bends the loud parts
        if (style_ == Tape) v = post_.tick(float(v), c);
        if (style_ == Tube || style_ == Fuzz) v = dc_.tick(float(v), c);  // asymmetric curves shift DC
        x[i] = float(v);
      }
      if (c == nch - 1) drive_ = d;
    }
  }

 private:
  double rate_ = 192000;
  int style_ = Tube;
  Svf pre_, post_;
  DcBlock dc_;
  Smoothed drive_;
  bool first_ = true;
};

// normal-rate tone stage after the shaper: low cut, tilt, high cut, tape's low bump
class Tone {
 public:
  void prepare(double sr) { sr_ = sr; reset(); }
  void reset() { lc_.reset(); hc_.reset(); tilt_.reset(); bump_.reset(); }
  void set(const Params& p) {
    lc_on_ = p.low_cut > 21;
    hc_on_ = p.high_cut < 19900;
    lc_.set(Svf::HighPass, p.low_cut, 0.7071, 0, sr_);
    hc_.set(Svf::LowPass, std::min(p.high_cut, sr_ * 0.45), 0.7071, 0, sr_);
    tilt_.set(Svf::HighShelf, 1000, 0.5, p.tone * 2, sr_);  // tone ±6 -> ±12 dB across the range, centred
    tilt_gain_ = db_to_gain(-p.tone);
    bump_on_ = p.style == Tape;
    bump_.set(Svf::Bell, 90, 0.9, 1.5, sr_);
  }
  void process(float* const* ch, int nch, int n) {
    for (int c = 0; c < nch; ++c)
      for (int i = 0; i < n; ++i) {
        float v = ch[c][i];
        if (lc_on_) v = lc_.tick(v, c);
        if (bump_on_) v = bump_.tick(v, c);
        v = float(tilt_.tick(v, c) * tilt_gain_);
        if (hc_on_) v = hc_.tick(v, c);
        ch[c][i] = v;
      }
  }

 private:
  double sr_ = 48000, tilt_gain_ = 1;
  bool lc_on_ = false, hc_on_ = false, bump_on_ = false;
  Svf lc_, hc_, tilt_, bump_;
};

}  // namespace jfx::drive
