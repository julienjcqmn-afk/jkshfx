// JKSH EQ engine: up to 24 bands, each a bell, shelf, cut, notch, band pass or tilt, on stereo / left / right /
// mid / side. Changes glide (no clicks); a band turned on or off fades in 10 ms.
#pragma once
#include "util.h"

namespace jfx::eq {

constexpr int kBands = 24;
enum Type { Bell, LowShelf, HighShelf, LowCut, HighCut, Notch, BandPass, Tilt, kTypes };
enum Place { Stereo, Left, Right, Mid, Side, kPlaces };
constexpr int kSlopes[] = {6, 12, 18, 24, 36, 48, 72, 96};  // dB per octave, for the cuts
constexpr int kNumSlopes = 8;

struct BandParams {
  bool on = false;
  int type = Bell;
  double freq = 1000, gain = 0, q = 0.7071;
  int slope = 1;  // index in kSlopes
  int place = Stereo;
  bool operator==(const BandParams& o) const {
    return on == o.on && type == o.type && freq == o.freq && gain == o.gain && q == o.q && slope == o.slope &&
           place == o.place;
  }
};

// the filters of one band (a steep cut is several sections)
struct BandFilter {
  int nsec = 0;
  bool first = false;  // an extra 6 dB/oct section
  FirstOrder op;
  Svf sec[8];
  double out_gain = 1;

  void design(int type, double freq, double gain, double q, int slope, double sr) {
    first = false; nsec = 0; out_gain = 1;
    switch (type) {
      // every section follows the analog curve up to the top of the range (set_matched: no cramping)
      case Bell: set_matched(sec[0], Svf::Bell, freq, q, gain, sr); nsec = 1; break;
      case LowShelf: set_matched(sec[0], Svf::LowShelf, freq, q, gain, sr); nsec = 1; break;
      case HighShelf: set_matched(sec[0], Svf::HighShelf, freq, q, gain, sr); nsec = 1; break;
      case Notch: set_matched(sec[0], Svf::Notch, freq, q, 0, sr); nsec = 1; break;
      case BandPass: set_matched(sec[0], Svf::BandPass, freq, q, 0, sr); nsec = 1; break;
      case Tilt:  // +gain/2 above, -gain/2 below the frequency
        set_matched(sec[0], Svf::HighShelf, freq, q, gain, sr); nsec = 1; out_gain = db_to_gain(-gain / 2); break;
      case LowCut: case HighCut: {
        const int order = kSlopes[std::clamp(slope, 0, kNumSlopes - 1)] / 6;
        const bool hp = type == LowCut;
        if (order % 2) { first = true; op.set(hp, freq, sr); }
        nsec = order / 2;
        // Butterworth sections; the user's Q (0.707 = flat) sets the resonance of the sharpest section
        for (int i = 0; i < nsec; ++i) {
          const double theta = kPi * (2.0 * (i + 1) - 1) / (2.0 * order);
          double qi = order == 1 ? 0.7071 : 1.0 / (2.0 * std::cos(theta));
          if (i == nsec - 1) qi *= q / 0.7071;
          set_matched(sec[i], hp ? Svf::HighPass : Svf::LowPass, freq, qi, 0, sr);
        }
        break;
      }
      default: break;
    }
  }
  inline float tick(float x, int c) {
    if (first) x = op.tick(x, c);
    for (int i = 0; i < nsec; ++i) x = sec[i].tick(x, c);
    return float(x * out_gain);
  }
  void reset() { op.reset(); for (auto& s : sec) s.reset(); }
  std::complex<double> response(double f, double sr) const {
    std::complex<double> h = out_gain;
    if (first) h *= op.response(f, sr);
    for (int i = 0; i < nsec; ++i) h *= sec[i].response(f, sr);
    return h;
  }
};

// response of one band with these settings (for the display)
inline std::complex<double> band_response(const BandParams& b, double f, double sr) {
  BandFilter bf;
  bf.design(b.type, b.freq, b.gain, b.q, b.slope, sr);
  return bf.response(f, sr);
}

class Engine {
 public:
  void prepare(double sr) {
    sr_ = sr;
    for (auto& b : bands_) {
      b.lfreq.setup(25, sr / kStep); b.gain.setup(25, sr / kStep); b.lq.setup(25, sr / kStep);
      b.mix.setup(10, sr);
      b.ready = false;
    }
    out_.setup(20, sr);
    if (!started_) out_.reset(out_.target ? out_.target : 1.0);
    reset();
  }
  void reset() {
    for (auto& b : bands_) b.filt.reset();
  }
  void set_band(int i, const BandParams& p) { bands_[i].want = p; }
  void set_output_db(double db) { out_.set(db_to_gain(db)); }

  // channels: 1 or 2; processes in place
  void process(float* const* ch, int nch, int n) {
    if (!started_) { out_.reset(out_.target); started_ = true; }
    for (int pos = 0; pos < n; pos += kStep) {
      const int m = std::min(kStep, n - pos);
      update();
      for (auto& b : bands_) {
        if (!b.active()) continue;
        float* L = ch[0] + pos;
        float* R = nch > 1 ? ch[1] + pos : nullptr;
        const int place = b.cur.place;
        for (int i = 0; i < m; ++i) {
          const double w = b.mix.next();
          if (!R) {  // mono: everything but side applies to the one channel
            if (place != Side) L[i] = float(L[i] + w * (b.filt.tick(L[i], 0) - L[i]));
            continue;
          }
          switch (place) {
            case Stereo:
              L[i] = float(L[i] + w * (b.filt.tick(L[i], 0) - L[i]));
              R[i] = float(R[i] + w * (b.filt.tick(R[i], 1) - R[i]));
              break;
            case Left: L[i] = float(L[i] + w * (b.filt.tick(L[i], 0) - L[i])); break;
            case Right: R[i] = float(R[i] + w * (b.filt.tick(R[i], 1) - R[i])); break;
            default: {
              double mid = 0.5 * (L[i] + R[i]), side = 0.5 * (L[i] - R[i]);
              if (place == Mid) mid += w * (b.filt.tick(float(mid), 0) - mid);
              else side += w * (b.filt.tick(float(side), 0) - side);
              L[i] = float(mid + side); R[i] = float(mid - side);
            }
          }
        }
      }
      for (int c = 0; c < nch; ++c) {
        Smoothed o = out_;
        for (int i = 0; i < m; ++i) ch[c][pos + i] *= float(o.next());
        if (c == nch - 1) out_ = o;
      }
    }
  }

 private:
  static constexpr int kStep = 16;  // coefficients are updated every 16 samples
  struct Band {
    BandParams want, cur;
    BandFilter filt;
    Smoothed lfreq, gain, lq, mix;
    bool ready = false;
    bool active() const { return mix.value > 1e-6 || mix.target > 0; }
  };
  void update() {
    for (auto& b : bands_) {
      const BandParams& w = b.want;
      if (!b.ready) {
        b.lfreq.reset(std::log(w.freq)); b.gain.reset(w.gain); b.lq.reset(std::log(w.q));
        b.mix.reset(w.on ? 1 : 0);
        b.cur = w;
        b.filt.design(w.type, w.freq, w.gain, w.q, w.slope, sr_);
        b.ready = true;
        continue;
      }
      b.mix.set(w.on ? 1 : 0);
      if (!b.active()) {  // silent band: jump straight to the new settings
        if (!(b.cur == w)) {
          b.lfreq.reset(std::log(w.freq)); b.gain.reset(w.gain); b.lq.reset(std::log(w.q));
          b.cur = w; b.filt.reset();
          b.filt.design(w.type, w.freq, w.gain, w.q, w.slope, sr_);
        }
        continue;
      }
      const bool shape = w.type != b.cur.type || w.slope != b.cur.slope || w.place != b.cur.place;
      if (w.place != b.cur.place) b.filt.reset();
      b.cur.type = w.type; b.cur.slope = w.slope; b.cur.place = w.place; b.cur.on = w.on;
      b.lfreq.set(std::log(w.freq)); b.gain.set(w.gain); b.lq.set(std::log(w.q));
      if (shape || !b.lfreq.settled() || !b.gain.settled() || !b.lq.settled()) {
        b.cur.freq = std::exp(b.lfreq.next()); b.cur.gain = b.gain.next(); b.cur.q = std::exp(b.lq.next());
        b.filt.design(b.cur.type, b.cur.freq, b.cur.gain, b.cur.q, b.cur.slope, sr_);
      }
    }
  }
  double sr_ = 48000;
  bool started_ = false;
  Band bands_[kBands];
  Smoothed out_{1, 1, 0};
};

}  // namespace jfx::eq
