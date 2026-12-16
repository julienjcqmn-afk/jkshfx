// Measures the JKSH FX engines against what they should do. Run: dsp_tests [name] (eq, comp, limiter, loudness,
// drive, echo, verb).
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <chrono>
#include <thread>
#include "../dsp/comp.h"
#include "../dsp/drive.h"
#include "../dsp/echo.h"
#include "../dsp/eq.h"
#include "../dsp/multiband.h"
#include "../dsp/deess.h"
#include "../dsp/gate.h"
#include "../dsp/multidrive.h"
#include "../dsp/filter.h"
#include "../dsp/eqmatch.h"
#include "../dsp/limiter.h"
#include "../dsp/verb.h"

using namespace jfx;

static int failures = 0;
static void check(bool ok, const char* what, double value = NAN) {
  if (std::isnan(value)) std::printf("  %s %s\n", ok ? "PASS" : "FAIL", what);
  else std::printf("  %s %s  (%.3f)\n", ok ? "PASS" : "FAIL", what, value);
  if (!ok) ++failures;
}
static bool near(double a, double b, double tol) { return std::abs(a - b) <= tol; }

constexpr double SR = 48000;

static std::vector<float> sine(double f, double amp, int n, double phase = 0) {
  std::vector<float> v(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i) v[size_t(i)] = float(amp * std::sin(2 * kPi * f * i / SR + phase));
  return v;
}
static double rms(const std::vector<float>& v, size_t from = 0, size_t to = 0) {
  if (!to) to = v.size();
  double e = 0;
  for (size_t i = from; i < to; ++i) e += double(v[i]) * v[i];
  return std::sqrt(e / double(to - from));
}
static double peak(const std::vector<float>& v, size_t from = 0) {
  double p = 0;
  for (size_t i = from; i < v.size(); ++i) p = std::max(p, double(std::abs(v[i])));
  return p;
}
static bool finite(const std::vector<float>& v) {
  for (float x : v) if (!std::isfinite(x)) return false;
  return true;
}
// amplitude of one frequency (single-bin DFT over a whole number of cycles)
static double tone_amp(const std::vector<float>& v, double f, size_t from, size_t n) {
  double re = 0, im = 0;
  for (size_t i = 0; i < n; ++i) {
    const double ph = 2 * kPi * f * double(i) / SR;
    re += v[from + i] * std::cos(ph); im += v[from + i] * std::sin(ph);
  }
  return 2 * std::sqrt(re * re + im * im) / double(n);
}
// true peak of a signal, measured offline by 8x band-limited interpolation
static double true_peak(const std::vector<float>& v, size_t from) {
  double best = 0;
  const int H = 32;
  for (size_t m = from + H; m + H < v.size(); ++m)
    for (int p = 0; p < 8; ++p) {
      const double t = p / 8.0;
      double s = 0;
      for (int j = -H + 1; j <= H; ++j) {
        const double x = j - t;
        const double sinc = std::abs(x) < 1e-12 ? 1 : std::sin(kPi * x) / (kPi * x);
        const double w = 0.5 + 0.5 * std::cos(kPi * x / H);
        s += v[m + size_t(j)] * sinc * w;
      }
      best = std::max(best, std::abs(s));
    }
  return best;
}

// ---------- EQ ----------
static double eq_gain_db(eq::Engine& e, double f, int nch = 2, bool side = false) {
  const int n = int(SR);
  auto a = sine(f, 0.1, n), b = side ? sine(f, -0.1, n) : a;
  float* ch[2] = {a.data(), b.data()};
  e.reset();
  e.process(ch, nch, n);
  return gain_to_db(rms(a, size_t(n / 2)) / (0.1 / std::sqrt(2.0)));
}
static void test_eq() {
  std::printf("eq\n");
  eq::Engine e;
  e.prepare(SR);
  eq::BandParams b;
  b.on = true; b.type = eq::Bell; b.freq = 1000; b.gain = 6; b.q = 1;
  e.set_band(0, b);
  check(near(eq_gain_db(e, 1000), 6, 0.15), "bell +6 dB at its frequency", eq_gain_db(e, 1000));
  check(near(eq_gain_db(e, 100), 0, 0.3), "bell leaves 100 Hz alone", eq_gain_db(e, 100));
  {
    bool ok = true;
    for (double f : {200.0, 700.0, 1300.0, 5000.0})
      ok &= near(eq_gain_db(e, f), gain_to_db(std::abs(eq::band_response(b, f, SR))), 0.1);
    check(ok, "drawn curve = what you hear (bell)");
  }
  b.type = eq::LowCut; b.freq = 100; b.slope = 3; b.q = 0.7071;  // 24 dB/oct
  e.set_band(0, b);
  check(near(eq_gain_db(e, 100), -3, 0.3), "low cut 24 dB/oct: -3 dB at the corner", eq_gain_db(e, 100));
  check(near(eq_gain_db(e, 50), -24.1, 1.0), "low cut 24 dB/oct: -24 dB an octave below", eq_gain_db(e, 50));
  check(near(eq_gain_db(e, 2000), 0, 0.1), "low cut leaves highs alone", eq_gain_db(e, 2000));
  b.type = eq::HighCut; b.freq = 1000; b.slope = 7;  // 96 dB/oct
  e.set_band(0, b);
  check(near(eq_gain_db(e, 2000), -96.3, 3), "high cut 96 dB/oct: -96 dB an octave above", eq_gain_db(e, 2000));
  check(near(eq_gain_db(e, 1000), -3, 0.3), "high cut 96 dB/oct: -3 dB at the corner", eq_gain_db(e, 1000));
  b.type = eq::HighCut; b.slope = 0;  // 6 dB/oct
  e.set_band(0, b);
  check(near(eq_gain_db(e, 4000), -12.3, 0.6), "high cut 6 dB/oct", eq_gain_db(e, 4000));
  b.type = eq::Tilt; b.freq = 1000; b.gain = 6; b.q = 0.7071;
  e.set_band(0, b);
  check(near(eq_gain_db(e, 15000), 3, 0.4) && near(eq_gain_db(e, 40), -3, 0.4), "tilt +6: +3 dB top, -3 dB bottom");
  b.type = eq::Bell; b.gain = 6; b.place = eq::Side; b.q = 1;
  e.set_band(0, b);
  check(near(eq_gain_db(e, 1000), 0, 0.05), "side band leaves a centred sound alone");
  check(near(eq_gain_db(e, 1000, 2, true), 6, 0.15), "side band boosts the sides");
  // 24 bands at once, swept wildly: stays finite, no runaway
  eq::Engine e2;
  e2.prepare(SR);
  Rng rng(3);
  std::vector<float> l(size_t(SR * 2)), r(l.size());
  for (size_t i = 0; i < l.size(); ++i) { l[i] = 0.3f * rng.next(); r[i] = 0.3f * rng.next(); }
  bool ok = true;
  for (int blk = 0; blk < int(l.size()) / 256; ++blk) {
    for (int k = 0; k < eq::kBands; ++k) {
      eq::BandParams p;
      p.on = rng.next() > -0.5f; p.type = int((rng.next() + 1) * 4) % eq::kTypes;
      p.freq = 20 * std::pow(1000.0, (rng.next() + 1) / 2); p.gain = 18 * rng.next();
      p.q = 0.1 * std::pow(180.0, (rng.next() + 1) / 2); p.slope = int((rng.next() + 1) * 4) % 8;
      p.place = int((rng.next() + 1) * 2.5) % 5;
      if (blk % 20 == 0) e2.set_band(k, p);
    }
    float* ch[2] = {l.data() + blk * 256, r.data() + blk * 256};
    e2.process(ch, 2, 256);
  }
  ok = finite(l) && finite(r) && peak(l) < 1000;
  check(ok, "24 bands swept wildly: finite, no runaway");
  // turning a band on fades in (no jump)
  eq::Engine e3;
  e3.prepare(SR);
  auto s = sine(1000, 0.5, 9600);
  eq::BandParams g; g.on = false; g.type = eq::Bell; g.freq = 1000; g.gain = 18; g.q = 2;
  e3.set_band(0, g);
  float* c1[1] = {s.data()};
  e3.process(c1, 1, 4800);
  g.on = true; e3.set_band(0, g);
  float* c2[1] = {s.data() + 4800};
  e3.process(c2, 1, 4800);
  double maxstep = 0;
  for (size_t i = 4801; i < 4800 + 48; ++i) maxstep = std::max(maxstep, double(std::abs(s[i] - s[i - 1])));
  check(maxstep < 0.2, "turning a band on fades in", maxstep);
}

// ---------- compressor ----------
// how close the bands stay to the ideal analog curve up to 20 kHz (at 44.1 kHz, where it's hardest)
static void test_eq_analog() {
  const double sr = 44100;
  struct Case { Svf::Type t; const char* name; };
  const Case cases[] = {{Svf::Bell, "bell"}, {Svf::LowShelf, "low shelf"}, {Svf::HighShelf, "high shelf"},
                        {Svf::LowPass, "high cut section"}, {Svf::HighPass, "low cut section"}};
  for (const auto& c : cases) {
    double worst = 0, old_worst = 0;
    for (double f0 : {1000.0, 5000.0, 10000.0, 15000.0, 19000.0})
      for (double g : {-12.0, 12.0})
        for (double q : {0.5, 0.71, 1.0, 2.0}) {
          const Analog2 an = Analog2::make(c.t, f0, q, g);
          Svf now, old;
          set_matched(now, c.t, f0, q, g, sr);
          old.set(c.t, f0, q, g, sr);
          for (double f = 20; f <= 20000; f *= 1.02) {
            const double ideal = 10 * std::log10(an.mag2(f));
            if (ideal < -30) continue;  // deep in a cut's stop band
            worst = std::max(worst, std::abs(gain_to_db(std::abs(now.response(f, sr))) - ideal));
            old_worst = std::max(old_worst, std::abs(gain_to_db(std::abs(old.response(f, sr))) - ideal));
          }
        }
    char what[160];
    std::snprintf(what, sizeof what, "%s follows the analog curve to 20 kHz within 2.7 dB, Q up to 2 (plain bilinear: %.1f dB off)",
                  c.name, old_worst);
    check(worst < 2.7, what, worst);
  }
  // and what the engine plays matches: a 15 kHz bell, measured with a sine
  eq::Engine e;
  e.prepare(sr);
  eq::BandParams b; b.on = true; b.type = eq::Bell; b.freq = 15000; b.gain = 9; b.q = 1;
  e.set_band(0, b);
  const int n = int(sr);
  std::vector<float> l(static_cast<size_t>(n)), r(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i) l[size_t(i)] = r[size_t(i)] = float(0.1 * std::sin(2 * kPi * 15000 * i / sr));
  float* ch[2] = {l.data(), r.data()};
  e.process(ch, 2, n);
  double acc_c = 0, acc_s = 0;
  for (int i = n / 2; i < n; ++i) {
    acc_c += l[size_t(i)] * std::cos(2 * kPi * 15000 * i / sr);
    acc_s += l[size_t(i)] * std::sin(2 * kPi * 15000 * i / sr);
  }
  const double got = gain_to_db(2 * std::hypot(acc_c, acc_s) / (n / 2) / 0.1);
  check(near(got, 9, 0.3), "bell +9 dB at 15 kHz (44.1 kHz) really gives +9 dB", got);
}

// dynamic and spectral bands
static double run_eq_tone(eq::Engine& e, double f, double amp, const std::vector<float>* sc_sig, double extra_f = 0,
                          double extra_amp = 0, double* extra_out = nullptr) {
  const int n = int(SR * 2);
  std::vector<float> l(static_cast<size_t>(n)), r(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i)
    l[size_t(i)] = r[size_t(i)] = float(amp * std::sin(2 * kPi * f * i / SR) + extra_amp * std::sin(2 * kPi * extra_f * i / SR));
  std::vector<float> sl, sr2;
  if (sc_sig) { sl = *sc_sig; sr2 = *sc_sig; }
  float* ch[2] = {l.data(), r.data()};
  const float* sc[2] = {sc_sig ? sl.data() : nullptr, sc_sig ? sr2.data() : nullptr};
  for (int pos = 0; pos < n; pos += 512) {
    float* c2[2] = {ch[0] + pos, ch[1] + pos};
    const float* s2[2] = {sc_sig ? sc[0] + pos : nullptr, sc_sig ? sc[1] + pos : nullptr};
    e.process(c2, 2, std::min(512, n - pos), sc_sig ? s2 : nullptr, sc_sig ? 2 : 0);
  }
  if (extra_out) *extra_out = gain_to_db(tone_amp(l, extra_f, size_t(SR), size_t(SR / 2)) / extra_amp);
  return gain_to_db(tone_amp(l, f, size_t(SR), size_t(SR / 2)) / amp);
}

static void test_eq_dynamic() {
  auto band = [](double f, double range, double thr) {
    eq::BandParams b; b.on = true; b.type = eq::Bell; b.freq = f; b.gain = 0; b.q = 1;
    b.dyn = true; b.range = range; b.thr = thr; b.att = 5; b.rel = 80;
    return b;
  };
  {
    eq::Engine e; e.prepare(SR); e.set_band(0, band(1000, -9, -30));
    const double g = run_eq_tone(e, 1000, db_to_gain(-10), nullptr);
    check(near(g, -9, 1.0), "dynamic bell: a loud tone in the band is cut by the range (-9 dB)", g);
  }
  {
    eq::Engine e; e.prepare(SR); e.set_band(0, band(1000, -9, -30));
    const double g = run_eq_tone(e, 1000, db_to_gain(-50), nullptr);
    check(near(g, 0, 0.2), "dynamic bell: a quiet tone (below the threshold) is left alone", g);
  }
  {
    eq::Engine e; e.prepare(SR); e.set_band(0, band(1000, -9, -30));
    const double g = run_eq_tone(e, 1000, db_to_gain(-24), nullptr);
    check(g < -1 && g > -6, "dynamic bell: 6 dB over the threshold moves part of the way", g);
  }
  {
    eq::Engine e; e.prepare(SR); e.set_band(0, band(1000, -9, -30));
    run_eq_tone(e, 6000, db_to_gain(-6), nullptr);
    check(std::abs(e.moved_db(0)) < 1.5, "dynamic bell at 1 kHz hardly reacts to a loud 6 kHz tone", e.moved_db(0));
  }
  {
    eq::Engine e; e.prepare(SR); e.set_band(0, band(1000, 6, -30));
    const double g = run_eq_tone(e, 1000, db_to_gain(-10), nullptr);
    check(near(g, 6, 1.0), "positive range: boosts when loud", g);
  }
  {  // sidechain: a loud tone on the sidechain ducks a quiet tone in the track
    eq::Engine e; e.prepare(SR);
    auto b = band(1000, -9, -30); b.sidechain = true;
    e.set_band(0, b);
    const auto sc = sine(1000, db_to_gain(-6), int(SR * 2));
    const double g = run_eq_tone(e, 1000, db_to_gain(-40), &sc);
    check(near(g, -9, 1.0), "sidechain band: the sidechain's level moves the band", g);
    eq::Engine e2; e2.prepare(SR); e2.set_band(0, b);
    const double g2 = run_eq_tone(e2, 1000, db_to_gain(-6), nullptr);
    check(near(g2, 0, 0.2), "sidechain band without a sidechain connected rests", g2);
  }
  {  // spectral: the loud slice is cut, a quiet slice in the same band is not
    eq::Engine e; e.prepare(SR);
    auto b = band(2000, -12, -40); b.spec = true; b.q = 0.7;
    e.set_band(0, b);
    check(e.latency() == 1024, "spectral band: latency is one frame (1024 samples at 48 kHz)", e.latency());
    double quiet = 0;
    const double loud = run_eq_tone(e, 2000, db_to_gain(-10), nullptr, 1500, db_to_gain(-55), &quiet);
    check(near(loud, -12, 1.5), "spectral band: the loud 2 kHz tone is cut by the range", loud);
    check(std::abs(quiet) < 1.5, "spectral band: a quiet 1.5 kHz tone in the same band stays (the plain dynamic band would cut it too)", quiet);
    eq::Engine p; p.prepare(SR);
    auto b2 = b; b2.spec = false;
    p.set_band(0, b2);
    double quiet2 = 0;
    run_eq_tone(p, 2000, db_to_gain(-10), nullptr, 1500, db_to_gain(-55), &quiet2);
    std::printf("    (plain dynamic band cuts the quiet tone by %.1f dB)\n", quiet2);
  }
  {  // spectral band with nothing over the threshold: the sound comes out unchanged, one frame later
    eq::Engine e; e.prepare(SR);
    auto b = band(3000, -12, 0); b.spec = true;
    e.set_band(0, b);
    const int n = int(SR);
    Rng rng(7);
    std::vector<float> in(static_cast<size_t>(n)), l, r;
    for (auto& v : in) v = 0.25f * rng.next();
    l = in; r = in;
    // let it fill up and crossfade in first
    std::vector<float> pre(static_cast<size_t>(8192), 0.0f), pre2 = pre;
    float* pc[2] = {pre.data(), pre2.data()};
    e.process(pc, 2, 8192);
    float* ch[2] = {l.data(), r.data()};
    e.process(ch, 2, n);
    const int lat = e.latency();
    double err = 0;
    for (int i = lat + 2048; i < n; ++i) err = std::max(err, double(std::abs(l[size_t(i)] - in[size_t(i - lat)])));
    check(gain_to_db(err) < -80, "spectral band at rest: output = input delayed by the latency (difference below -80 dB)", gain_to_db(err));
  }
}

static void test_eq_extras() {
  {  // all-pass: flat loudness
    eq::BandParams b; b.on = true; b.type = eq::AllPass; b.freq = 1000; b.q = 1;
    double worst = 0;
    for (double f : {50.0, 300.0, 1000.0, 3000.0, 15000.0}) worst = std::max(worst, std::abs(gain_to_db(std::abs(eq::band_response(b, f, SR)))));
    eq::Engine e; e.prepare(SR); e.set_band(0, b);
    worst = std::max(worst, std::abs(eq_gain_db(e, 1000)));
    check(worst < 0.05, "all-pass band leaves the loudness flat", worst);
  }
  {  // brickwall: 192 dB/oct, stable
    eq::BandParams b; b.on = true; b.type = eq::HighCut; b.freq = 1000; b.q = 0.7071; b.slope = 8;
    const double half_oct = gain_to_db(std::abs(eq::band_response(b, 1414, SR)));
    const double corner = gain_to_db(std::abs(eq::band_response(b, 1000, SR)));
    check(half_oct < -80 && near(corner, -3, 0.5), "brickwall high cut: -3 dB at the corner, below -80 dB half an octave up", half_oct);
    eq::Engine e; e.prepare(SR); e.set_band(0, b);
    check(near(eq_gain_db(e, 500), 0, 0.2), "brickwall leaves the passband alone", eq_gain_db(e, 500));
    std::vector<float> l(static_cast<size_t>(SR)), r(static_cast<size_t>(SR));
    Rng rng(3);
    for (size_t i = 0; i < l.size(); ++i) l[i] = r[i] = 0.5f * rng.next();
    float* ch[2] = {l.data(), r.data()};
    e.process(ch, 2, int(SR));
    check(finite(l) && peak(l) < 2, "brickwall on noise: stable", peak(l));
  }
  {  // auto gain: a +12 dB bell is compensated so the overall level stays about the same
    eq::BandParams b; b.on = true; b.type = eq::Bell; b.freq = 1000; b.gain = 12; b.q = 1;
    eq::Engine e; e.prepare(SR); e.set_band(0, b); e.set_auto_gain(true); e.set_output_db(0);
    const int n = int(SR * 2);
    // pink-ish noise: white noise through a -3 dB/oct tilt is overkill here; use several sines spread over the range
    std::vector<float> l(static_cast<size_t>(n)), r(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) {
      double v = 0;
      for (double f = 40; f < 16000; f *= 1.19) v += std::sin(2 * kPi * f * i / SR + f);
      l[size_t(i)] = r[size_t(i)] = float(0.02 * v);
    }
    const double in_rms = rms(l, size_t(SR), size_t(n));
    float* ch[2] = {l.data(), r.data()};
    for (int pos = 0; pos < n; pos += 512) { float* c2[2] = {ch[0] + pos, ch[1] + pos}; e.process(c2, 2, std::min(512, n - pos)); }
    const double change = gain_to_db(rms(l, size_t(SR), size_t(n)) / in_rms);
    check(e.auto_gain_db() < -1 && std::abs(change) < 1.5, "auto gain: a +12 dB bell, overall level within 1.5 dB", change);
  }
  {  // listen: only the band's region comes through
    eq::BandParams b; b.on = true; b.type = eq::Bell; b.freq = 1000; b.gain = 0; b.q = 2;
    eq::Engine e; e.prepare(SR); e.set_band(0, b); e.set_listen(0);
    const double at = eq_gain_db(e, 1000), away = eq_gain_db(e, 6000);
    check(near(at, 0, 1) && away < -20, "listen: the band's frequency passes, 6 kHz is filtered out", away);
  }
}

static void test_eq_match() {
  // the "reference minus track" difference made by three known bands: the fit must rebuild it closely
  std::vector<double> fr, diff;
  eq::BandFilter f1, f2, f3;
  f1.design(eq::Bell, 200, 4, 1, 1, SR);
  f2.design(eq::Bell, 3000, -5, 2, 1, SR);
  f3.design(eq::HighShelf, 9000, 3, 0.7, 1, SR);
  for (int i = 0; i < 400; ++i) {
    const double f = 20 * std::pow(1000.0, i / 399.0);
    fr.push_back(f);
    diff.push_back(gain_to_db(std::abs(f1.response(f, SR) * f2.response(f, SR) * f3.response(f, SR))) + 2.0);  // +2: level
  }
  const auto m = eq::match_bands(fr, diff, 8, SR);
  std::printf("    %d bands, biggest difference left %.2f dB\n", int(m.bands.size()), m.residual_db);
  check(!m.bands.empty() && m.bands.size() <= 8 && m.residual_db < 1.0, "EQ match: rebuilds a 3-band difference within 1 dB", m.residual_db);
  // a flat difference (only a level change) needs no bands
  std::vector<double> flat(fr.size(), 5.0);
  check(eq::match_bands(fr, flat, 8, SR).bands.empty(), "EQ match: a pure level difference adds no bands");
}

static void test_eq_linear() {
  auto make = [](eq::Engine& e, int mode, const std::vector<eq::BandParams>& bands) {
    e.prepare(SR);
    for (size_t i = 0; i < bands.size(); ++i) e.set_band(int(i), bands[i]);
    e.set_phase_mode(mode);
    e.start_linear();
    e.settle();
  };
  eq::BandParams bell; bell.on = true; bell.type = eq::Bell; bell.freq = 1000; bell.gain = 6; bell.q = 1;
  {
    eq::Engine e; make(e, 1, {bell});
    const int lat = e.latency();
    check(lat == 256 + 2048, "linear phase (low latency): latency 2304 samples at 48 kHz", lat);
    check(near(eq_gain_db(e, 1000), 6, 0.2), "linear phase: bell +6 dB on 1 kHz", eq_gain_db(e, 1000));
    check(near(eq_gain_db(e, 100), 0, 0.2), "linear phase: leaves 100 Hz alone", eq_gain_db(e, 100));
    // the impulse response is symmetric around the latency: every frequency delayed the same
    e.reset();
    const int n = lat * 2 + 4096;
    std::vector<float> l(static_cast<size_t>(n), 0.0f), r(static_cast<size_t>(n), 0.0f);
    l[0] = r[0] = 1;
    float* ch[2] = {l.data(), r.data()};
    e.process(ch, 2, n);
    double asym = 0, pk = 0;
    for (int k = 0; k < 2000; ++k) {
      asym = std::max(asym, double(std::abs(l[size_t(lat + k)] - l[size_t(lat - k)])));
      pk = std::max(pk, double(std::abs(l[size_t(lat + k)])));
    }
    check(asym < 1e-5 * pk + 1e-7 && std::abs(l[size_t(lat)]) == float(pk), "linear phase: impulse response symmetric around the latency", asym);
  }
  {
    eq::Engine e; make(e, 2, {bell});
    check(e.latency() == 256 + 8192, "linear phase (high quality): latency 8448 samples", e.latency());
    eq::BandParams lc; lc.on = true; lc.type = eq::LowCut; lc.freq = 60; lc.slope = 3; lc.q = 0.7071;
    eq::Engine e2; make(e2, 2, {lc});
    check(near(eq_gain_db(e2, 60), -3, 0.6) && eq_gain_db(e2, 30) < -20, "linear phase HQ: 24 dB/oct low cut at 60 Hz holds", eq_gain_db(e2, 30));
  }
  {  // mid/side in linear phase
    eq::BandParams side = bell; side.place = eq::Side;
    eq::Engine e; make(e, 1, {side});
    check(near(eq_gain_db(e, 1000), 0, 0.1) && near(eq_gain_db(e, 1000, 2, true), 6, 0.2), "linear phase: side band boosts only the sides");
  }
  {  // a dynamic band still works in linear phase (its move on top of the FIR)
    eq::BandParams d = bell; d.gain = 0; d.dyn = true; d.range = -9; d.thr = -30; d.att = 5; d.rel = 80;
    eq::Engine e; make(e, 1, {d});
    const double g = run_eq_tone(e, 1000, db_to_gain(-10), nullptr);
    check(near(g, -9, 1.0), "linear phase + dynamic band: loud tone cut by the range", g);
  }
  {  // switching while playing: fades out, switches, comes back; latency follows
    eq::Engine e; make(e, 0, {bell});
    check(e.latency() == 0, "zero latency mode: no latency", e.latency());
    e.set_phase_mode(1);
    e.start_linear();
    Rng rng(5);
    std::vector<float> l(512), r(512);
    bool ok = true;
    for (int k = 0; k < 400 && e.phase_mode() == 0; ++k) {
      for (size_t i = 0; i < 512; ++i) l[i] = r[i] = 0.3f * rng.next();
      float* ch[2] = {l.data(), r.data()};
      e.process(ch, 2, 512);
      ok &= finite(l);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));  // the design thread works meanwhile
    }
    check(ok && e.phase_mode() == 1 && e.latency() == 2304, "switching to linear phase while playing", e.latency());
  }
}

// worst case: 24 dynamic + spectral bands, linear phase HQ, sidechain (run with: dsp_tests eqcpu)
static void test_eq_cpu() {
  for (int mode = 0; mode <= 2; ++mode) {
    eq::Engine e;
    e.prepare(SR);
    for (int i = 0; i < 24; ++i) {
      eq::BandParams b; b.on = true; b.type = i % 3 == 0 ? eq::LowShelf : eq::Bell; b.freq = 40 * std::pow(1.3, i); b.gain = 3; b.q = 1.5;
      b.dyn = true; b.spec = (i % 2 == 0); b.range = -6; b.thr = -40; b.sidechain = (i % 4 == 0);
      e.set_band(i, b);
    }
    e.set_phase_mode(mode); e.start_linear(); e.settle();
    Rng rng(3);
    const int n = int(SR * 10);
    std::vector<float> l(512), r(512), sl(512), sr2(512);
    auto t0 = std::chrono::steady_clock::now();
    for (int pos = 0; pos < n; pos += 512) {
      for (size_t i = 0; i < 512; ++i) { l[i] = 0.3f * rng.next(); r[i] = 0.3f * rng.next(); sl[i] = sr2[i] = 0.2f * rng.next(); }
      float* ch[2] = {l.data(), r.data()};
      const float* sc[2] = {sl.data(), sr2.data()};
      e.process(ch, 2, 512, sc, 2);
    }
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("  EQ worst case, phase mode %d: %.2f %% of one core (10 s of stereo audio in %.3f s)\n", mode, 100 * secs / 10, secs);
    check(secs < 10 * 0.25, "EQ worst case stays under a quarter of one core", 100 * secs / 10);
  }
}

// ---------- multiband compressor ----------
static double mb_gain_db(mb::Engine& e, double f, double amp, const std::vector<float>* sc_sig = nullptr) {
  const int n = int(SR * 1.5);
  auto a = sine(f, amp, n), b = a;
  std::vector<float> s1, s2;
  if (sc_sig) { s1 = *sc_sig; s2 = *sc_sig; }
  float* ch[2] = {a.data(), b.data()};
  const float* sc[2] = {sc_sig ? s1.data() : nullptr, sc_sig ? s2.data() : nullptr};
  e.reset();
  for (int pos = 0; pos < n; pos += 256) {
    float* c2[2] = {ch[0] + pos, ch[1] + pos};
    const float* s3[2] = {sc[0] ? sc[0] + pos : nullptr, sc[1] ? sc[1] + pos : nullptr};
    e.process(c2, 2, std::min(256, n - pos), sc_sig ? s3 : nullptr, sc_sig ? 2 : 0);
  }
  return gain_to_db(rms(a, size_t(n / 3)) / (amp / std::sqrt(2.0)));
}
static void test_multiband() {
  std::printf("multiband\n");
  for (int nb = 2; nb <= 4; ++nb) {  // nothing compressing: the bands add back up flat
    mb::Engine e; e.prepare(SR);
    mb::Params p; p.bands = nb;
    for (auto& b : p.band) b.threshold = 0;
    e.set(p);
    double worst = 0;
    for (double f : {30.0, 80.0, 120.0, 300.0, 1000.0, 2500.0, 6000.0, 12000.0, 18000.0})
      worst = std::max(worst, std::abs(mb_gain_db(e, f, 0.1)));
    check(worst < 0.05, ("bands add back up flat (" + std::to_string(nb) + " bands)").c_str(), worst);
  }
  mb::Params p; p.bands = 3; p.knee_db = 0; p.xover[0] = 100; p.xover[1] = 8000;  // a wide middle band: its centre is clean
  for (auto& b : p.band) b.threshold = 0;
  p.band[1].threshold = -30; p.band[1].ratio = 4; p.band[1].attack_ms = 1; p.band[1].release_ms = 50;
  {
    mb::Engine e; e.prepare(SR); e.set(p);
    const double g = mb_gain_db(e, 900, db_to_gain(-10));  // -10 dB in the middle band: -30 + 20/4 = -25 -> -15 dB
    check(near(g, -15, 0.7), "middle band: ratio 4 above -30 dB gives -15 dB on a -10 dB tone", g);
    const double lo = mb_gain_db(e, 25, db_to_gain(-10)), hi = mb_gain_db(e, 19000, db_to_gain(-10));
    check(std::abs(lo) < 0.3 && std::abs(hi) < 0.3, "the other bands are left alone", std::max(std::abs(lo), std::abs(hi)));
  }
  {  // band gain, bypass, solo
    mb::Params q = p; q.band[1].gain_db = 6; q.band[1].bypass = true;
    mb::Engine e; e.prepare(SR); e.set(q);
    check(std::abs(mb_gain_db(e, 400, db_to_gain(-10))) < 0.3, "bypassed band passes untouched (its gain too)");
    q.band[1].bypass = false; q.band[1].threshold = 0; e.set(q);
    check(near(mb_gain_db(e, 400, 0.1), 6, 0.3), "band gain +6 dB", mb_gain_db(e, 400, 0.1));
    q.band[1].gain_db = 0; q.band[2].solo = true; e.set(q);
    check(mb_gain_db(e, 400, 0.1) < -30 && std::abs(mb_gain_db(e, 19000, 0.1)) < 0.3, "solo: only the soloed band is heard",
          mb_gain_db(e, 400, 0.1));
  }
  {  // sidechain: a loud low tone on the sidechain ducks only the low band
    mb::Params q; q.bands = 2; q.knee_db = 0; q.sidechain = true; q.xover[0] = 1000;
    for (auto& b : q.band) { b.threshold = -30; b.ratio = 10; b.attack_ms = 1; }
    mb::Engine e; e.prepare(SR); e.set(q);
    const auto sc = sine(60, 0.5, int(SR * 1.5));
    const double low = mb_gain_db(e, 300, 0.01, &sc), high = mb_gain_db(e, 5000, 0.01, &sc);
    check(low < -10 && std::abs(high) < 0.3, "sidechain: the low band ducks, the high band doesn't", low);
  }
  {  // mix 0: back to the (flat) unprocessed sum
    mb::Params q = p; q.mix = 0;
    mb::Engine e; e.prepare(SR); e.set(q);
    check(std::abs(mb_gain_db(e, 400, db_to_gain(-10))) < 0.1, "mix 0: unprocessed");
  }
}

// ---------- de-esser ----------
// level change (dB) of tone f in the output, with an optional second tone mixed in
static void test_deess_live();
static double de_run(deess::Engine& e, double f, double amp, double f2 = 0, double amp2 = 0, double* g2 = nullptr) {
  const int n = int(SR);
  std::vector<float> a(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i) a[size_t(i)] = float(amp * std::sin(2 * kPi * f * i / SR) + amp2 * std::sin(2 * kPi * f2 * i / SR));
  auto b = a;
  float* ch[2] = {a.data(), b.data()};
  e.reset();
  for (int pos = 0; pos < n; pos += 256) {
    float* c2[2] = {ch[0] + pos, ch[1] + pos};
    e.process(c2, 2, std::min(256, n - pos));
  }
  if (g2) *g2 = gain_to_db(tone_amp(a, f2, size_t(SR / 2), size_t(SR / 2)) / amp2);
  return gain_to_db(tone_amp(a, f, size_t(SR / 2), size_t(SR / 2)) / amp);
}
static void test_deess() {
  std::printf("deess\n");
  deess::Params p; p.freq = 5000; p.threshold = -30; p.range_db = 8;
  {
    deess::Engine e; e.prepare(SR); e.set(p);
    const double g = de_run(e, 8000, db_to_gain(-10));
    check(near(g, -8, 0.6), "loud 8 kHz: turned down by the range (8 dB)", g);
    check(std::abs(de_run(e, 300, db_to_gain(-6))) < 0.1, "300 Hz on its own: untouched");
    check(std::abs(de_run(e, 8000, db_to_gain(-50))) < 0.1, "quiet 8 kHz (below the threshold): untouched");
    double low = 0;
    de_run(e, 8000, db_to_gain(-10), 200, db_to_gain(-10), &low);
    check(std::abs(low) < 0.5, "split: a 200 Hz tone next to the \"s\" keeps its level", low);
  }
  {
    deess::Params q = p; q.split = false;
    deess::Engine e; e.prepare(SR); e.set(q);
    double low = 0;
    de_run(e, 8000, db_to_gain(-10), 200, db_to_gain(-10), &low);
    check(near(low, -8, 0.8), "wideband: the whole signal goes down with the \"s\"", low);
  }
  {  // relative: a quiet take with the same balance is treated like a loud one
    deess::Params q = p; q.relative = true; q.threshold = -12;
    deess::Engine e; e.prepare(SR); e.set(q);
    double g_loud = 0, g_quiet = 0, dummy = 0;
    g_loud = de_run(e, 8000, db_to_gain(-10), 300, db_to_gain(-10), &dummy);
    g_quiet = de_run(e, 8000, db_to_gain(-40), 300, db_to_gain(-40), &dummy);
    check(g_loud < -4 && std::abs(g_loud - g_quiet) < 0.5, "relative: same reduction on a loud and a quiet take", g_quiet);
    std::vector<float> z(4800, 0.0f), z2(4800, 0.0f);
    float* zc[2] = {z.data(), z2.data()};
    e.reset();
    check(e.process(zc, 2, 4800) > -0.01f, "relative: silence is not turned down");
  }
  {  // at rest the output is exactly the input (split complement), and lookahead is reported and real
    deess::Params q = p; q.threshold = 0; q.lookahead_ms = 2;
    deess::Engine e; e.prepare(SR); e.set(q);
    check(e.latency() == 96, "lookahead 2 ms = 96 samples of latency", e.latency());
    Rng rng(2);
    std::vector<float> a(4096), b(4096);
    for (auto& v : a) v = 0.1f * rng.next();
    b = a;
    auto in = a;
    float* ch[2] = {a.data(), b.data()};
    e.process(ch, 2, 4096);
    double err = 0;
    for (size_t i = 96; i < 4096; ++i) err = std::max(err, double(std::abs(a[i] - in[i - 96])));
    check(err < 1e-5, "nothing to reduce: output = input, delayed by the lookahead", err);
  }
  test_deess_live();
}

// ---------- de-esser: the stage features ----------
// A "voice": 300 Hz body plus a steady high part; "s" bursts of 100 ms every 500 ms. Blocks of 240 samples line up
// with the bursts. Returns the deepest reduction during the bursts and the shallowest-but-worst outside them
// (second half of each gap), over the last two seconds.
struct DeRun { double in_s = 0, between = 0; };
static DeRun de_voice(deess::Engine& e, double secs, double body, double hi_f, double hi_amp, double s_f, double s_amp,
                      bool reset = true) {
  if (reset) e.reset();
  const int n = int(secs * SR), blk = 240;
  std::vector<float> a(static_cast<size_t>(blk)), b(static_cast<size_t>(blk));
  DeRun r;
  for (int pos = 0; pos < n; pos += blk) {
    const int ph = pos % 24000;
    const bool s = ph < 4800;
    for (int i = 0; i < blk; ++i) {
      const double t = double(pos + i) / SR;
      double x = body * std::sin(2 * kPi * 300 * t) + hi_amp * std::sin(2 * kPi * hi_f * t);
      if (s) x += s_amp * std::sin(2 * kPi * s_f * t);
      a[size_t(i)] = b[size_t(i)] = float(x);
    }
    float* ch[2] = {a.data(), b.data()};
    const double g = e.process(ch, 2, blk);
    if (pos < n - int(2 * SR)) continue;
    if (s && ph >= 2400) r.in_s = std::min(r.in_s, g);
    if (!s && ph >= 14400) r.between = std::min(r.between, g);
  }
  return r;
}
// level change (dB, from per-block reduction) of noise through a filter, averaged over the second half
// (noise high-passed at lo, low-passed at hi; hi 0 = all the way up)
static double de_noise(deess::Engine& e, double lo, double hi, double amp) {
  e.reset();
  Svf a, b;
  a.set(Svf::HighPass, lo, 0.70710678, 0, SR);
  if (hi > 0) b.set(Svf::LowPass, hi, 0.70710678, 0, SR);
  else b.set(Svf::Bell, 1000, 1, 0, SR);  // flat
  Rng rng(9);
  const int n = int(SR), blk = 256;
  std::vector<float> x(static_cast<size_t>(blk)), y(static_cast<size_t>(blk));
  double sum = 0; int cnt = 0;
  for (int pos = 0; pos < n; pos += blk) {
    for (int i = 0; i < blk; ++i) x[size_t(i)] = y[size_t(i)] = float(amp * b.tick(a.tick(rng.next(), 0), 0));
    float* ch[2] = {x.data(), y.data()};
    const double g = e.process(ch, 2, blk);
    if (pos >= n / 2) { sum += g; ++cnt; }
  }
  return sum / cnt;
}
static void test_deess_live() {
  std::printf("deess (live)\n");
  {  // live: no latency even with lookahead set, and nothing reduced = output is the input, sample for sample
    deess::Params p; p.threshold = 0; p.lookahead_ms = 5; p.live = true;
    deess::Engine e; e.prepare(SR); e.set(p);
    check(e.latency() == 0, "live: latency 0 with lookahead 5 ms");
    Rng rng(4);
    std::vector<float> a(4096), b(4096);
    for (auto& v : a) v = 0.1f * rng.next();
    b = a; const auto in = a;
    float* ch[2] = {a.data(), b.data()};
    e.process(ch, 2, 4096);
    double err = 0;
    for (size_t i = 0; i < 4096; ++i) err = std::max(err, double(std::abs(a[i] - in[i])));
    check(err < 1e-5, "live: at rest the output is the input, no delay", err);
  }
  deess::Params p; p.auto_threshold = true; p.sensitivity = 50; p.range_db = 10; p.freq = 5000;
  {  // auto threshold: the "s" bursts are reduced, the voice between them is not, on a loud and on a quiet take
    deess::Engine e; e.prepare(SR); e.set(p);
    const auto loud = de_voice(e, 6, 0.25, 7000, 0.005, 7000, 0.2);
    check(loud.in_s < -3, "auto threshold: \"s\" bursts reduced", loud.in_s);
    check(loud.between > -0.5, "auto threshold: the voice between them untouched", loud.between);
    const auto quiet = de_voice(e, 6, 0.025, 7000, 0.0005, 7000, 0.02);
    check(std::abs(quiet.in_s - loud.in_s) < 1.5, "auto threshold: 20 dB quieter take, same reduction", quiet.in_s);
    // a singer who is bright all the time: the steady highs are learned as normal and left alone
    const auto bright = de_voice(e, 8, 0.25, 7000, 0.08, 7000, 0.0);
    check(bright.between > -1 && bright.in_s > -1, "auto threshold: steady bright voice learned, not reduced", bright.between);
    deess::Params q = p; q.auto_threshold = false; q.relative = true; q.threshold = -15;
    deess::Engine f; f.prepare(SR); f.set(q);
    const auto fixed = de_voice(f, 8, 0.25, 7000, 0.08, 7000, 0.0);
    check(fixed.between < -1, "(a fixed relative threshold would turn it down)", fixed.between);
  }
  {  // auto frequency: moves to where the "s" is, and stays put when it's already right
    deess::Params q; q.auto_freq = true; q.freq = 4300; q.threshold = -30;
    deess::Engine e; e.prepare(SR); e.set(q);
    const double start = e.frequency();
    de_voice(e, 4, 0.25, 7000, 0.0, 10000, 0.2);
    check(near(e.frequency(), 10000 * 0.72, 1), "auto frequency: \"s\" at 10 kHz -> high-pass at 7.2 kHz", e.frequency());
    de_voice(e, 6, 0.25, 7000, 0.0, 5000, 0.2, false);
    check(near(e.frequency(), 5000 * 0.72, 1), "auto frequency: then a 5 kHz \"s\" -> 3.6 kHz", e.frequency());
    deess::Engine g; g.prepare(SR); g.set(q);
    const double s0 = g.frequency();
    de_voice(g, 4, 0.25, 7000, 0.0, 6000, 0.2);
    check(near(g.frequency(), s0, 1) && near(start, s0, 1), "auto frequency: \"s\" already in its band -> no move", g.frequency());
    q.band = true;
    deess::Engine h; h.prepare(SR); h.set(q);
    de_voice(h, 4, 0.25, 7000, 0.0, 8400, 0.2);
    check(near(h.frequency(), 8400, 1), "auto frequency, band detection: centred on the \"s\" (8.4 kHz)", h.frequency());
  }
  {  // bleed guard: cymbal-like noise (all the way up) counts far less than an "s" (falls off above 9 kHz)
    deess::Params q; q.threshold = -20; q.range_db = 24; q.freq = 5000; q.guard = 0;
    deess::Engine e; e.prepare(SR); e.set(q);
    const double s_off = de_noise(e, 5000, 9000, 0.6), c_off = de_noise(e, 5000, 0, 0.25);
    q.guard = 1; e.set(q);
    const double s_on = de_noise(e, 5000, 9000, 0.6), c_on = de_noise(e, 5000, 0, 0.25);
    std::printf("    guard off: s %.1f dB, cymbal %.1f dB; on: s %.1f dB, cymbal %.1f dB\n", s_off, c_off, s_on, c_on);
    check(s_off < -3 && c_off < -3, "guard off: both reduced");
    check(std::abs(s_on - s_off) < 1.5, "guard on: the \"s\" is still reduced the same", s_on);
    check(c_on > c_off + 4, "guard on: the cymbal is reduced much less", c_on);
  }
  {  // switching split -> wideband while reducing fades over ~20 ms instead of jumping
    deess::Params q; q.threshold = -40; q.range_db = 12; q.freq = 5000;
    deess::Engine a, b, w; a.prepare(SR); b.prepare(SR); w.prepare(SR);
    a.set(q); b.set(q);
    deess::Params qw = q; qw.split = false; w.set(qw);
    const int n = 9600, sw = 4800;
    std::vector<float> s(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) s[size_t(i)] = float(0.3 * std::sin(2 * kPi * 300 * i / SR) + 0.3 * std::sin(2 * kPi * 8000 * i / SR));
    auto ya = s, yb = s, yw = s, ya2 = s, yb2 = s, yw2 = s;
    float* ca[2] = {ya.data(), ya2.data()}; float* cb[2] = {yb.data(), yb2.data()}; float* cw[2] = {yw.data(), yw2.data()};
    a.process(ca, 2, sw); b.process(cb, 2, sw); w.process(cw, 2, sw);
    a.set(qw);  // a switches; b stays split; w was wideband all along
    float* ca2[2] = {ya.data() + sw, ya2.data() + sw}; float* cb2[2] = {yb.data() + sw, yb2.data() + sw}; float* cw2[2] = {yw.data() + sw, yw2.data() + sw};
    a.process(ca2, 2, n - sw); b.process(cb2, 2, n - sw); w.process(cw2, 2, n - sw);
    double first = 0, full = 0;
    for (int i = sw; i < sw + 24; ++i) {
      first = std::max(first, double(std::abs(ya[size_t(i)] - yb[size_t(i)])));
      full = std::max(full, double(std::abs(yw[size_t(i)] - yb[size_t(i)])));
    }
    check(full > 0.05 && first < 0.05 * full, "mode switch: the first 0.5 ms moves less than 5 % of the way", first / full);
    double late = 0;
    for (int i = n - 480; i < n; ++i) late = std::max(late, double(std::abs(ya[size_t(i)] - yw[size_t(i)])));
    check(late < 0.01, "mode switch: after 100 ms it is fully wideband", late);
  }
  {  // CPU with everything on (stereo, 48 kHz), compared to the plain de-esser
    auto time = [](const deess::Params& q) {
      deess::Engine e; e.prepare(SR); e.set(q);
      const int n = int(SR) * 20;
      std::vector<float> a(512), b(512);
      Rng rng(5);
      const auto t0 = std::chrono::steady_clock::now();
      for (int pos = 0; pos < n; pos += 512) {
        for (int i = 0; i < 512; ++i) a[size_t(i)] = b[size_t(i)] = 0.2f * rng.next();
        float* ch[2] = {a.data(), b.data()};
        e.process(ch, 2, 512);
      }
      return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    };
    deess::Params q = p; q.auto_freq = true; q.guard = 0.5; q.live = true;
    const double plain = time(deess::Params{}), all = time(q);
    std::printf("    20 s of stereo: plain %.0f ms, everything on %.0f ms (%.0fx real time)\n", plain * 1000, all * 1000, 20 / all);
    const double secs = all;
    check(secs < 3 * plain, "CPU: everything on costs less than 3x the plain de-esser", secs / plain);
  }
}

// ---------- gate / expander / ducker ----------
static double gate_run(gate::Engine& e, double f, double amp, const std::vector<float>* sc_sig = nullptr) {
  const int n = int(SR);
  auto a = sine(f, amp, n), b = a;
  std::vector<float> s1, s2;
  if (sc_sig) { s1 = *sc_sig; s2 = *sc_sig; }
  float* ch[2] = {a.data(), b.data()};
  e.reset();
  for (int pos = 0; pos < n; pos += 256) {
    float* c2[2] = {ch[0] + pos, ch[1] + pos};
    const float* s3[2] = {sc_sig ? s1.data() + pos : nullptr, sc_sig ? s2.data() + pos : nullptr};
    e.process(c2, 2, std::min(256, n - pos), sc_sig ? s3 : nullptr, sc_sig ? 2 : 0);
  }
  return gain_to_db(rms(a, size_t(n / 2)) / (amp / std::sqrt(2.0)));
}
static void test_gate() {
  std::printf("gate\n");
  gate::Params p; p.threshold = -40; p.range_db = 40;
  {
    gate::Engine e; e.prepare(SR); e.set(p);
    check(std::abs(gate_run(e, 500, db_to_gain(-20))) < 0.1, "gate: a loud tone passes untouched", gate_run(e, 500, db_to_gain(-20)));
    check(near(gate_run(e, 500, db_to_gain(-55)), -40, 0.5), "gate: a quiet tone is turned down by the range", gate_run(e, 500, db_to_gain(-55)));
    // hysteresis: opened by a loud start, a tone 2 dB under the threshold keeps it open (closes only 3 dB under)
    const int n = int(SR);
    std::vector<float> a(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) a[size_t(i)] = float((i < 4800 ? db_to_gain(-30) : db_to_gain(-42)) * std::sin(2 * kPi * 500 * i / SR));
    auto b = a;
    float* ch[2] = {a.data(), b.data()};
    e.reset();
    e.process(ch, 2, n);
    check(near(gain_to_db(rms(a, size_t(n / 2)) / (db_to_gain(-42) / std::sqrt(2.0))), 0, 0.2), "gate: hysteresis keeps it open just under the threshold");
  }
  {  // hold: after the signal drops away, the gate stays open for the hold time, then closes over the release
    gate::Params q = p; q.hold_ms = 100; q.release_ms = 5;
    gate::Engine e; e.prepare(SR); e.set(q);
    const int n = int(SR / 2);
    std::vector<float> a(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) a[size_t(i)] = float((i < 4800 ? 0.3 : 0.003) * std::sin(2 * kPi * 500 * i / SR));
    auto b = a, in = a;
    float* ch[2] = {a.data(), b.data()};
    e.process(ch, 2, n);
    const double during = rms(a, 4800 + 1200, 4800 + 3600) / rms(in, 4800 + 1200, 4800 + 3600);
    const double after = rms(a, 4800 + 9600, 4800 + 14400) / rms(in, 4800 + 9600, 4800 + 14400);
    check(near(gain_to_db(during), 0, 0.5) && gain_to_db(after) < -30, "gate: open through the hold, closed after it", gain_to_db(after));
  }
  {  // expander: 10 dB under the threshold with ratio 2 -> 10 dB quieter
    gate::Params q = p; q.mode = gate::Expand; q.ratio = 2;
    gate::Engine e; e.prepare(SR); e.set(q);
    check(near(gate_run(e, 500, db_to_gain(-50)), -10, 0.7), "expander: ratio 2, 10 dB under -> -10 dB", gate_run(e, 500, db_to_gain(-50)));
    check(std::abs(gate_run(e, 500, db_to_gain(-20))) < 0.1, "expander: over the threshold untouched");
  }
  {  // ducker: a loud sidechain turns the track down by the range; a quiet one doesn't
    gate::Params q = p; q.mode = gate::Duck; q.threshold = -30; q.range_db = 12;
    gate::Engine e; e.prepare(SR); e.set(q);
    const auto loud = sine(100, 0.5, int(SR)), quiet = sine(100, 0.001, int(SR));
    check(near(gate_run(e, 1000, 0.1, &loud), -12, 0.3), "ducker: loud sidechain -> down 12 dB", gate_run(e, 1000, 0.1, &loud));
    check(std::abs(gate_run(e, 1000, 0.1, &quiet)) < 0.1, "ducker: quiet sidechain -> untouched");
  }
  {  // sidechain high cut: a loud low tone doesn't open the gate when the detector only listens above 1 kHz
    gate::Params q = p; q.sc_low_hz = 1000;
    gate::Engine e; e.prepare(SR); e.set(q);
    check(gate_run(e, 60, db_to_gain(-30)) < -30, "detector low cut: a 60 Hz rumble can't open it", gate_run(e, 60, db_to_gain(-30)));
  }
  {
    gate::Params q = p; q.lookahead_ms = 2;
    gate::Engine e; e.prepare(SR); e.set(q);
    check(e.latency() == 96, "lookahead 2 ms = 96 samples", e.latency());
  }
}

// ---------- multiband saturation (runs at 4x 48 kHz, like in the plug-in) ----------
static std::vector<float> md_run(mdrive::Engine& e, double f, double amp, double rate) {
  const int n = int(rate);
  auto a = std::vector<float>(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i) a[size_t(i)] = float(amp * std::sin(2 * kPi * f * i / rate));
  auto b = a;
  e.reset();
  for (int pos = 0; pos < n; pos += 2048) {
    float* c2[2] = {a.data() + pos, b.data() + pos};
    e.process(c2, 2, std::min(2048, n - pos));
  }
  return a;
}
static void test_multidrive() {
  std::printf("multidrive\n");
  const double R = SR * 4;
  // tone_amp counts in 48 kHz samples: at 4x the rate a tone f looks like f / 4
  auto amp_at = [&](const std::vector<float>& v, double f) { return tone_amp(v, f / 4, size_t(R / 2), size_t(R / 2)); };
  {  // mix 0: the plain band sum, flat
    mdrive::Engine e; e.prepare(R, 2048);
    mdrive::Params p; p.mix = 0;
    e.set(p);
    double worst = 0;
    for (double f : {40.0, 150.0, 600.0, 1500.0, 4000.0, 7000.0, 15000.0})
      worst = std::max(worst, std::abs(gain_to_db(amp_at(md_run(e, f, 0.3, R), f) / 0.3)));
    check(worst < 0.05, "mix 0: the bands add back up flat", worst);
  }
  {  // drive only the low band: a 100 Hz tone gets harmonics, a 4 kHz tone stays clean
    mdrive::Engine e; e.prepare(R, 2048);
    mdrive::Params p;
    for (auto& b : p.band) b.drive_db = 0;
    p.band[0].drive_db = 24; p.band[0].style = drive::Transistor;
    e.set(p);
    auto lo = md_run(e, 100, 0.25, R);  // -12 dBFS: the level auto gain is set for
    auto hi = md_run(e, 4000, 0.25, R);
    const double h_lo = gain_to_db(amp_at(lo, 300) / amp_at(lo, 100)), h_hi = gain_to_db(amp_at(hi, 12000) / amp_at(hi, 4000));
    check(h_lo > -25 && h_hi < h_lo - 20, "only the driven band distorts (3rd harmonic: low band vs high band)", h_hi);
    const double lvl = gain_to_db(rms(lo, size_t(R / 2)) / (0.25 / std::sqrt(2.0)));
    check(std::abs(lvl) < 3, "auto gain keeps the driven band's level (within 3 dB)", lvl);
  }
  {  // solo
    mdrive::Engine e; e.prepare(R, 2048);
    mdrive::Params p; p.band[2].solo = true;
    for (auto& b : p.band) b.drive_db = 0;
    e.set(p);
    check(amp_at(md_run(e, 100, 0.1, R), 100) < 0.001 && std::abs(gain_to_db(amp_at(md_run(e, 15000, 0.1, R), 15000) / 0.1)) < 0.3,
          "solo: only the soloed band is heard");
  }
}

// ---------- filter with LFO and envelope ----------
static double filt_gain(filt::Engine& e, double f, double amp = 0.05) {
  const int n = int(SR);
  auto a = sine(f, amp, n), b = a;
  float* ch[2] = {a.data(), b.data()};
  e.reset();
  e.process(ch, 2, n);
  return gain_to_db(tone_amp(a, f, size_t(SR / 2), size_t(SR / 2)) / amp);
}
static void test_filter() {
  std::printf("filter\n");
  filt::Params p; p.cutoff = 1000; p.reso = 0;
  {
    filt::Engine e; e.prepare(SR); e.set(p);
    const double pass = filt_gain(e, 100), stop = filt_gain(e, 4000);
    check(std::abs(pass) < 0.5 && stop < -40, "24 dB/oct low-pass at 1 kHz: 100 Hz passes, 4 kHz (2 octaves up) down > 40 dB", stop);
    filt::Params q = p; q.steep = false; e.set(q);
    const double stop12 = filt_gain(e, 4000);
    check(stop12 < -20 && stop12 > -30, "12 dB/oct: 2 octaves up about -24 dB", stop12);
    q = p; q.type = filt::HighPass; e.set(q);
    check(filt_gain(e, 100) < -40 && std::abs(filt_gain(e, 8000)) < 0.5, "high-pass: lows gone, highs kept");
    q = p; q.reso = 0.8; e.set(q);
    check(filt_gain(e, 1000) > 6, "resonance: a peak at the cutoff", filt_gain(e, 1000));
  }
  {  // LFO: the cutoff swings depth octaves both ways; the right channel follows the stereo phase
    filt::Params q = p; q.lfo_hz = 2; q.lfo_depth_oct = 2; q.lfo_phase_deg = 180;
    filt::Engine e; e.prepare(SR); e.set(q);
    std::vector<float> a(512, 0.0f), b(512, 0.0f);
    double lo = 1e9, hi = 0, worst_sum = 0;
    for (int k = 0; k < int(SR) / 512; ++k) {
      float* ch[2] = {a.data(), b.data()};
      e.process(ch, 2, 512);
      lo = std::min(lo, e.cutoff_now(0)); hi = std::max(hi, e.cutoff_now(0));
      worst_sum = std::max(worst_sum, std::abs(std::log2(e.cutoff_now(0) / 1000) + std::log2(e.cutoff_now(1) / 1000)));
    }
    check(near(std::log2(lo / 1000), -2, 0.1) && near(std::log2(hi / 1000), 2, 0.1), "LFO depth 2 octaves: 250 Hz .. 4 kHz", lo);
    check(worst_sum < 0.15, "stereo phase 180: right goes up while left goes down", worst_sum);
  }
  {  // envelope: a loud input opens the filter, silence leaves it at the cutoff
    filt::Params q = p; q.env_depth_oct = 3; q.env_att_ms = 1;
    filt::Engine e; e.prepare(SR); e.set(q);
    auto a = sine(200, 0.9, 9600), b = a;
    float* ch[2] = {a.data(), b.data()};
    e.process(ch, 2, 9600);
    const double open = e.cutoff_now(0);
    check(open > 6000, "envelope +3 octaves: a loud input opens 1 kHz to ~8 kHz", open);
    std::vector<float> z(96000, 0.0f), z2(96000, 0.0f);
    float* zc[2] = {z.data(), z2.data()};
    e.process(zc, 2, 96000);
    check(near(e.cutoff_now(0), 1000, 30), "envelope: back to the cutoff in silence", e.cutoff_now(0));
  }
  {  // random LFO with a stereo offset: both channels glide, no jumps (and each changes once per cycle)
    filt::Params q = p; q.shape = filt::Random; q.lfo_hz = 4; q.lfo_depth_oct = 2; q.lfo_phase_deg = 90;
    filt::Engine e; e.prepare(SR); e.set(q);
    std::vector<float> a(16, 0.0f), b(16, 0.0f);
    double prev[2] = {e.cutoff_now(0), e.cutoff_now(1)}, worst = 0;
    for (int k = 0; k < int(SR) / 16; ++k) {
      float* ch[2] = {a.data(), b.data()};
      e.process(ch, 2, 16);
      if (k > 0) for (int c = 0; c < 2; ++c) worst = std::max(worst, std::abs(std::log2(e.cutoff_now(c) / prev[c])));
      for (int c = 0; c < 2; ++c) prev[c] = e.cutoff_now(c);
    }
    check(worst < 0.1, "random LFO with stereo offset: smooth on both channels (largest step in octaves)", worst);
  }
  {  // mix 0: untouched
    filt::Params q = p; q.mix = 0;
    filt::Engine e; e.prepare(SR); e.set(q);
    check(std::abs(filt_gain(e, 4000)) < 0.01, "mix 0: untouched");
  }
}

static void test_comp() {
  std::printf("comp\n");
  for (int style = 0; style < comp::kStyles; ++style) {
    comp::Engine c;
    c.prepare(SR, 512);
    comp::Params p;
    p.threshold = -20; p.ratio = 4; p.knee_db = 0; p.attack_ms = 1; p.release_ms = 200; p.style = style;
    c.set(p);
    auto a = sine(1000, 1.0, int(SR)), b = a;
    float* ch[2] = {a.data(), b.data()};
    c.process(ch, 2, nullptr, 0, int(a.size()));
    const double out = gain_to_db(peak(a, size_t(SR / 2)));
    const char* names[] = {"Clean", "Punch", "Glue", "Opto", "Vintage"};
    char what[96];
    std::snprintf(what, sizeof what, "%s: 0 dB in, threshold -20, ratio 4 -> about -15 dB out", names[style]);
    check(near(out, -15, 2.0) && finite(a), what, out);
  }
  {  // attack time
    comp::Engine c;
    c.prepare(SR, 512);
    comp::Params p;
    p.threshold = -30; p.ratio = 100; p.knee_db = 0; p.attack_ms = 10; p.release_ms = 100;
    c.set(p);
    std::vector<float> a(size_t(SR / 2), 0.0f);
    for (size_t i = size_t(SR / 10); i < a.size(); ++i) a[i] = 1.0f;  // DC step from silence to 0 dB
    float* ch[1] = {a.data()};
    c.process(ch, 1, nullptr, 0, int(a.size()));
    // gain reduction aims for -30 dB; after one attack time it should be ~63% of the way (-19 dB)
    const double at = gain_to_db(a[size_t(SR / 10 + SR * 0.010)]);
    check(near(at, -19, 2), "attack: 63% of the reduction after the attack time", at);
  }
  {  // Glue: a short peak lets go quickly, a long squeeze lets go slowly
    auto recovery = [](int burst_ms) {
      comp::Engine c;
      c.prepare(SR, 512);
      comp::Params p;
      p.threshold = -30; p.ratio = 10; p.knee_db = 0; p.attack_ms = 1; p.release_ms = 50; p.style = comp::Glue;
      c.set(p);
      const int burst = int(SR * burst_ms / 1000), n = burst + int(SR);
      std::vector<float> a(size_t(n), 0.01f);  // quiet level (-40 dB): no compression
      for (int i = 0; i < burst; ++i) a[size_t(i)] = 1.0f;
      float* ch[1] = {a.data()};
      c.process(ch, 1, nullptr, 0, n);
      // time after the burst until the quiet signal is back within 3 dB
      for (int i = burst; i < n; ++i)
        if (std::abs(a[size_t(i)]) > 0.01f * 0.708f) return double(i - burst) / SR * 1000;
      return 1e9;
    };
    const double fast = recovery(5), slow = recovery(1500);
    std::printf("    recovery: %.0f ms after a 5 ms peak, %.0f ms after a 1.5 s squeeze\n", fast, slow);
    check(fast < 300 && slow > 1.5 * fast, "Glue: quick release after a short peak, slower after a long squeeze", slow / fast);
  }
  {  // ratio 1 and mix 0 leave the sound untouched
    comp::Engine c;
    c.prepare(SR, 512);
    comp::Params p; p.ratio = 1; c.set(p);
    auto a = sine(440, 0.9, 4800), ref = a;
    float* ch[1] = {a.data()};
    c.process(ch, 1, nullptr, 0, 4800);
    double diff = 0;
    for (size_t i = 0; i < a.size(); ++i) diff = std::max(diff, double(std::abs(a[i] - ref[i])));
    check(diff < 1e-6, "ratio 1: untouched");
    p.ratio = 10; p.threshold = -40; p.mix = 0; c.reset(); c.set(p);
    a = ref;
    c.process(ch, 1, nullptr, 0, 4800);
    diff = 0;
    for (size_t i = 0; i < a.size(); ++i) diff = std::max(diff, double(std::abs(a[i] - ref[i])));
    check(diff < 1e-6, "mix 0: untouched");
  }
  {  // lookahead: output delayed by exactly the reported latency
    comp::Engine c;
    c.prepare(SR, 512);
    comp::Params p; p.ratio = 1; p.lookahead_ms = 5; c.set(p);
    std::vector<float> a(4800, 0.0f);
    a[100] = 1;
    float* ch[1] = {a.data()};
    c.process(ch, 1, nullptr, 0, 4800);
    check(c.latency() == 240 && near(a[size_t(100 + c.latency())], 1, 1e-6), "lookahead: delay = reported latency");
  }
  {  // external sidechain: quiet main signal ducked by a loud key
    comp::Engine c;
    c.prepare(SR, 512);
    comp::Params p; p.threshold = -30; p.ratio = 10; p.knee_db = 0; c.set(p);
    auto a = sine(200, 0.1, int(SR)), key = sine(60, 1.0, int(SR));
    float* ch[1] = {a.data()};
    const float* sc[1] = {key.data()};
    c.process(ch, 1, sc, 1, int(SR));
    check(gain_to_db(peak(a, size_t(SR / 2))) < -40, "external sidechain ducks the main signal");
  }
}

// ---------- limiter ----------
static void test_limiter() {
  std::printf("limiter\n");
  for (bool tp : {false, true}) {
    limiter::Engine L;
    L.prepare(SR);
    limiter::Params p; p.ceiling_db = -1; p.input_db = 12; p.true_peak = tp; p.lookahead_ms = 1.5;
    L.set(p);
    Rng rng(9);
    std::vector<float> a(size_t(SR * 3)), b(a.size());
    for (size_t i = 0; i < a.size(); ++i) {  // drums-like: noise bursts plus a loud high sine
      const double env = std::exp(-double(i % 12000) / 2000.0);
      a[i] = float(0.5 * rng.next() * env + 0.3 * std::sin(2 * kPi * 9000 * double(i) / SR));
      b[i] = float(0.5 * rng.next() * env + 0.3 * std::sin(2 * kPi * 11000 * double(i) / SR + 1));
    }
    for (size_t pos = 0; pos < a.size(); pos += 512) {
      const int m = int(std::min<size_t>(512, a.size() - pos));
      float* ch[2] = {a.data() + pos, b.data() + pos};
      L.process(ch, 2, m);
    }
    const double sp = gain_to_db(std::max(peak(a, 4800), peak(b, 4800)));
    check(sp <= -1.0 + 1e-4, tp ? "true peak on: samples never above the ceiling" : "samples never above the ceiling", sp);
    if (tp) {
      const double t = gain_to_db(std::max(true_peak(a, 4800), true_peak(b, 4800)));
      check(t <= -1.0 + 0.3, "true peak on: true peak within 0.3 dB of the ceiling", t);
    }
  }
  {  // below the ceiling: bit-identical, just delayed
    limiter::Engine L;
    L.prepare(SR);
    limiter::Params p; p.ceiling_db = -0.1; L.set(p);
    auto a = sine(1000, 0.5, 9600), ref = a;
    float* ch[1] = {a.data()};
    L.process(ch, 1, 9600);
    const int D = L.latency();
    double diff = 0;
    for (size_t i = size_t(D); i < a.size(); ++i) diff = std::max(diff, double(std::abs(a[i] - ref[i - size_t(D)])));
    check(diff < 1e-6, "below the ceiling: untouched (delayed by the latency)", diff);
  }
  {  // a steady loud sine is turned down cleanly (no distortion)
    limiter::Engine L;
    L.prepare(SR);
    limiter::Params p; p.ceiling_db = -6; p.true_peak = false; p.release_ms = 100; L.set(p);
    auto a = sine(1000, 1.0, int(SR));
    float* ch[1] = {a.data()};
    L.process(ch, 1, int(SR));
    const double fund = tone_amp(a, 1000, 24000, 24000), h3 = tone_amp(a, 3000, 24000, 24000);
    check(near(gain_to_db(fund), -6, 0.3), "steady sine limited to the ceiling", gain_to_db(fund));
    check(h3 / fund < 0.003, "steady sine: distortion below 0.3%", h3 / fund * 100);
  }
}

static void test_loudness() {
  std::printf("loudness\n");
  limiter::Loudness m;
  m.prepare(SR);
  const double a = db_to_gain(-23);
  auto l = sine(1000, a, int(SR * 10)), r = l;
  for (size_t pos = 0; pos < l.size(); pos += 480) {
    const float* ch[2] = {l.data() + pos, r.data() + pos};
    m.process(ch, 2, 480);
  }
  check(near(m.integrated(), -23, 0.1), "1 kHz stereo sine at -23 dBFS reads -23 LUFS (EBU R128)", m.integrated());
  check(near(m.momentary(), -23, 0.1) && near(m.short_term(), -23, 0.1), "momentary and short-term agree");
  // the gate: silence after the tone doesn't pull the integrated value down
  std::vector<float> z(size_t(SR * 10), 0.0f);
  for (size_t pos = 0; pos < z.size(); pos += 480) {
    const float* ch[2] = {z.data() + pos, z.data() + pos};
    m.process(ch, 2, 480);
  }
  check(near(m.integrated(), -23, 0.1), "silence is gated out of the integrated loudness", m.integrated());
}

// ---------- drive ----------
static void test_drive() {
  std::printf("drive\n");
  const double f = 1000;
  for (int style = 0; style < drive::kStyles; ++style) {
    drive::Shaper s;
    s.prepare(SR);
    s.set(style, 18);
    auto a = sine(f, 0.5, int(SR));
    float* ch[1] = {a.data()};
    s.process(ch, 1, int(SR));
    const double h1 = tone_amp(a, f, 24000, 24000), h2 = tone_amp(a, 2 * f, 24000, 24000),
                 h3 = tone_amp(a, 3 * f, 24000, 24000);
    const char* names[] = {"Tube", "Tape", "Transistor", "Fuzz"};
    char what[96];
    std::snprintf(what, sizeof what, "%s: finite, saturates (3rd harmonic present)", names[style]);
    check(finite(a) && h3 / h1 > 0.01, what, h3 / h1);
    if (style == drive::Tube) check(h2 / h1 > 0.02, "Tube: even (2nd) harmonic present", h2 / h1);
    if (style == drive::Transistor) check(h2 / h1 < 0.001, "Transistor: symmetric (no 2nd harmonic)", h2 / h1);
  }
  {  // quiet signals pass almost clean
    drive::Shaper s;
    s.prepare(SR);
    s.set(drive::Tape, 0);
    auto a = sine(f, 0.01, int(SR));
    float* ch[1] = {a.data()};
    s.process(ch, 1, int(SR));
    check(near(gain_to_db(tone_amp(a, f, 24000, 24000) / 0.01), 0, 0.3), "quiet signal at 0 dB drive: level kept");
  }
  check(drive::curve_gain(drive::Tube, 4) > 0.5, "auto-gain curve measured");
}

// ---------- echo ----------
static void test_echo() {
  std::printf("echo\n");
  echo::Engine e;
  e.prepare(SR);
  echo::Params p;
  p.time_ms = 100; p.feedback = 0.5; p.mix = 1; p.wow = 0; p.flutter = 0; p.drive = 0; p.low_cut = 20; p.high_cut = 22000;
  e.set(p);
  std::vector<float> l(size_t(SR), 0.0f), r(l.size(), 0.0f);
  l[0] = r[0] = 0.5f;
  float* ch[2] = {l.data(), r.data()};
  e.process(ch, 2, int(SR));
  size_t first = 0;
  for (size_t i = 1; i < l.size(); ++i) if (std::abs(l[i]) > std::abs(l[first])) first = i;
  check(first == 4800, "first echo exactly 100 ms later", double(first));
  // loudness of the repeats: a 5 ms 1 kHz burst
  e.reset(); e.set(p);
  std::fill(l.begin(), l.end(), 0.0f); std::fill(r.begin(), r.end(), 0.0f);
  for (size_t i = 0; i < 240; ++i) l[i] = r[i] = float(0.5 * std::sin(2 * kPi * 1000 * double(i) / SR));
  e.process(ch, 2, int(SR));
  const double ratio = rms(l, 9600, 9840) / std::max(1e-9, rms(l, 4800, 5040));
  check(ratio > 0.4 && ratio < 0.55, "feedback 50%: second echo about half as loud", ratio);
  {  // ping-pong: first echo left, second right
    echo::Engine pp;
    pp.prepare(SR);
    p.ping_pong = true; p.width = 1;
    pp.set(p);
    std::vector<float> a(size_t(SR), 0.0f), b(a.size(), 0.0f);
    a[0] = b[0] = 0.5f;
    float* c2[2] = {a.data(), b.data()};
    pp.process(c2, 2, int(SR));
    check(std::abs(a[4800]) > 10 * std::abs(b[4800]) && std::abs(b[9600]) > 10 * std::abs(a[9600]),
          "ping-pong: repeats alternate left / right");
  }
  {  // feedback past 100% with drive and wobble: loud but bounded
    echo::Engine hot;
    hot.prepare(SR);
    echo::Params q; q.time_ms = 50; q.feedback = 1.1; q.drive = 0.6; q.mix = 1; q.wow = 1; q.flutter = 1;
    hot.set(q);
    Rng rng(5);
    std::vector<float> a(size_t(SR * 20)), b(a.size());
    for (size_t i = 0; i < 4800; ++i) { a[i] = rng.next(); b[i] = rng.next(); }
    for (size_t pos = 0; pos < a.size(); pos += 512) {
      float* c3[2] = {a.data() + pos, b.data() + pos};
      hot.process(c3, 2, int(std::min<size_t>(512, a.size() - pos)));
    }
    check(finite(a) && peak(a) < 4, "feedback 110%: self-oscillates but stays bounded", peak(a));
  }
  {  // time changes glide (tape) instead of clicking
    echo::Engine g;
    g.prepare(SR);
    echo::Params q; q.time_ms = 200; q.feedback = 0; q.mix = 1; q.wow = 0; q.flutter = 0; q.low_cut = 20;
    g.set(q);
    auto a = sine(300, 0.5, int(SR)), b = a;
    float* c4[2] = {a.data(), b.data()};
    g.process(c4, 2, 24000);
    q.time_ms = 50; g.set(q);
    float* c5[2] = {a.data() + 24000, b.data() + 24000};
    g.process(c5, 2, 24000);
    double maxstep = 0;
    for (size_t i = 24001; i < a.size(); ++i) maxstep = std::max(maxstep, double(std::abs(a[i] - a[i - 1])));
    check(maxstep < 0.12, "changing the time glides (no click)", maxstep);
  }
}

// ---------- reverb ----------
static double rt60(const std::vector<float>& l) {
  // Schroeder backward integration; slope between -5 and -25 dB, extrapolated to 60 dB
  std::vector<double> edc(l.size());
  double acc = 0;
  for (size_t i = l.size(); i-- > 0;) { acc += double(l[i]) * l[i]; edc[i] = acc; }
  const double e0 = edc[0];
  double t5 = -1, t25 = -1;
  for (size_t i = 0; i < edc.size(); ++i) {
    const double db = 10 * std::log10(edc[i] / e0);
    if (t5 < 0 && db <= -5) t5 = double(i) / SR;
    if (t25 < 0 && db <= -25) { t25 = double(i) / SR; break; }
  }
  return (t25 - t5) * 3;
}
static void test_verb() {
  std::printf("verb\n");
  for (int mode = 0; mode < verb::kModes; ++mode)
    for (double decay : {0.8, 3.0}) {
      verb::Engine v;
      v.prepare(SR);
      verb::Params p; p.mode = mode; p.decay_s = decay; p.mix = 1; p.damp_hz = 20000; p.low_cut = 20;
      p.high_cut = 20000; p.predelay_ms = 0; p.mod = 0.2;
      v.set(p);
      std::vector<float> l(size_t(SR * (decay * 2.5 + 0.5)), 0.0f), r(l.size(), 0.0f);
      l[0] = r[0] = 1;
      float* ch[2] = {l.data(), r.data()};
      v.process(ch, 2, int(l.size()));
      const double t = rt60(l);
      const char* names[] = {"Room", "Hall", "Plate"};
      char what[96];
      std::snprintf(what, sizeof what, "%s: decay %.1f s measured within 20%%", names[mode], decay);
      check(finite(l) && near(t / decay, 1, 0.2), what, t);
      if (decay > 1) {
        double lr = 0, ll = 0, rr = 0;
        for (size_t i = size_t(SR * 0.2); i < size_t(SR * 1.2); ++i) { lr += l[i] * r[i]; ll += l[i] * l[i]; rr += r[i] * r[i]; }
        std::snprintf(what, sizeof what, "%s: wide stereo tail (L/R correlation < 0.3)", names[mode]);
        check(std::abs(lr / std::sqrt(ll * rr)) < 0.3, what, lr / std::sqrt(ll * rr));
      }
    }
  {  // level: an impulse's tail is in the same range as the dry sound (no huge jump when mixing in)
    verb::Engine v;
    v.prepare(SR);
    verb::Params p; p.mix = 1; p.decay_s = 2; v.set(p);
    Rng rng(4);
    std::vector<float> l(size_t(SR * 3)), r(l.size());
    for (size_t i = 0; i < l.size(); ++i) { l[i] = 0.3f * rng.next(); r[i] = 0.3f * rng.next(); }
    const double in = rms(l);
    float* ch[2] = {l.data(), r.data()};
    v.process(ch, 2, int(l.size()));
    const double ratio = gain_to_db(rms(l, size_t(SR)) / in);
    check(near(ratio, 0, 8), "wet level within 8 dB of the dry level (noise in)", ratio);
  }
  {  // 20 s decay, long noise: bounded
    verb::Engine v;
    v.prepare(SR);
    verb::Params p; p.mix = 1; p.decay_s = 20; p.damp_hz = 20000; p.mode = verb::Plate; v.set(p);
    Rng rng(8);
    std::vector<float> l(size_t(SR * 10)), r(l.size());
    for (size_t i = 0; i < l.size(); ++i) { l[i] = 0.5f * rng.next(); r[i] = 0.5f * rng.next(); }
    float* ch[2] = {l.data(), r.data()};
    v.process(ch, 2, int(l.size()));
    check(finite(l) && peak(l) < 20, "20 s decay with constant noise stays bounded", peak(l));
  }
  {  // mix 0: dry
    verb::Engine v;
    v.prepare(SR);
    verb::Params p; p.mix = 0; v.set(p);
    auto a = sine(500, 0.5, 4800), ref = a;
    float* ch[1] = {a.data()};
    v.process(ch, 1, 4800);
    double diff = 0;
    for (size_t i = 0; i < a.size(); ++i) diff = std::max(diff, double(std::abs(a[i] - ref[i])));
    check(diff < 1e-6, "mix 0: untouched");
  }
}

int main(int argc, char** argv) {
  const std::string only = argc > 1 ? argv[1] : "";
  const std::pair<const char*, std::function<void()>> tests[] = {
      {"eq", test_eq}, {"eqanalog", test_eq_analog}, {"eqdyn", test_eq_dynamic}, {"eqextra", test_eq_extras}, {"eqmatch", test_eq_match}, {"eqlinear", test_eq_linear}, {"eqcpu", test_eq_cpu}, {"multiband", test_multiband}, {"deess", test_deess}, {"gate", test_gate}, {"multidrive", test_multidrive}, {"filter", test_filter}, {"comp", test_comp}, {"limiter", test_limiter}, {"loudness", test_loudness},
      {"drive", test_drive}, {"echo", test_echo}, {"verb", test_verb}};
  for (const auto& t : tests)
    if ((only.empty() && t.first != std::string("eqcpu")) || only == t.first) t.second();
  std::printf(failures ? "%d FAILED\n" : "all passed\n", failures);
  return failures ? 1 : 0;
}
