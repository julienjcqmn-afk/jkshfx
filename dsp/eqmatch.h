// EQ match for JKSH EQ: turns "how the reference differs from my track" (dB per frequency, averaged over a while)
// into a few bell bands. Greedy fit: smooth the difference to 1/3 octave, take out the overall level (matching shapes
// the tone, not the volume), then repeatedly put a bell on the biggest remaining difference, sized to its width, and
// fine-tune its gain and Q against the remaining curve.
#pragma once
#include "eq.h"

namespace jfx::eq {

struct MatchResult {
  std::vector<BandParams> bands;
  double residual_db = 0;  // biggest difference left over (40 Hz - 15 kHz)
};

// freqs: ascending, log-spaced; diff_db: reference minus track at those frequencies
inline MatchResult match_bands(const std::vector<double>& freqs, std::vector<double> diff_db, int max_bands, double sr,
                               double amount = 1.0) {
  const size_t n = std::min(freqs.size(), diff_db.size());
  MatchResult out;
  if (n < 8) return out;
  // 1/3-octave smoothing
  std::vector<double> r(n);
  for (size_t i = 0; i < n; ++i) {
    double sum = 0, wsum = 0;
    for (size_t j = 0; j < n; ++j) {
      const double oct = std::abs(std::log2(freqs[j] / freqs[i]));
      if (oct > 1.0 / 6) continue;
      sum += diff_db[j]; wsum += 1;
    }
    r[i] = wsum > 0 ? sum / wsum : 0;
  }
  // only 40 Hz - 15 kHz counts; the overall level is taken out
  auto in_range = [&](size_t i) { return freqs[i] >= 40 && freqs[i] <= 15000; };
  double mean = 0; int cnt = 0;
  for (size_t i = 0; i < n; ++i) if (in_range(i)) { mean += r[i]; ++cnt; }
  mean = cnt ? mean / cnt : 0;
  for (auto& v : r) v = std::clamp((v - mean) * amount, -12.0, 12.0);

  auto err_with = [&](const BandParams& b, std::vector<double>* apply) {
    BandFilter f;
    f.design(b.type, b.freq, b.gain, b.q, b.slope, sr);
    double e = 0;
    for (size_t i = 0; i < n; ++i) {
      if (!in_range(i)) continue;
      const double d = r[i] - gain_to_db(std::abs(f.response(freqs[i], sr)));
      e += d * d;
      if (apply) (*apply)[i] = d;
    }
    return e;
  };

  for (int k = 0; k < max_bands; ++k) {
    size_t best = n;
    for (size_t i = 0; i < n; ++i)
      if (in_range(i) && (best == n || std::abs(r[i]) > std::abs(r[best]))) best = i;
    if (best == n || std::abs(r[best]) < 0.75) break;
    const double g = r[best];
    size_t lo = best, hi = best;
    while (lo > 0 && r[lo - 1] * g > 0 && std::abs(r[lo - 1]) > std::abs(g) / 2) --lo;
    while (hi + 1 < n && r[hi + 1] * g > 0 && std::abs(r[hi + 1]) > std::abs(g) / 2) ++hi;
    const double bw = std::clamp(std::log2(freqs[hi] / std::max(freqs[lo], 1.0)), 0.25, 4.0);
    const double q0 = std::sqrt(std::pow(2.0, bw)) / (std::pow(2.0, bw) - 1);
    BandParams b;
    b.on = true; b.type = Bell; b.freq = freqs[best]; b.gain = g; b.q = q0;
    double be = err_with(b, nullptr);
    for (double qs : {0.6, 0.8, 1.25, 1.6})
      for (double gs : {0.8, 1.0, 1.2}) {
        BandParams t = b;
        t.q = std::clamp(q0 * qs, 0.1, 10.0);
        t.gain = std::clamp(g * gs, -12.0, 12.0);
        const double e = err_with(t, nullptr);
        if (e < be) { be = e; b = t; }
      }
    std::vector<double> left(n, 0.0);
    err_with(b, &left);
    for (size_t i = 0; i < n; ++i) if (in_range(i)) r[i] = left[i];
    out.bands.push_back(b);
  }
  for (size_t i = 0; i < n; ++i) if (in_range(i)) out.residual_db = std::max(out.residual_db, std::abs(r[i]));
  return out;
}

}  // namespace jfx::eq
