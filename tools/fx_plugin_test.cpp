// Runs every JKSH FX plug-in without a host:
//   fx_plugin_test [only-name] [--shots DIR]
// For each: audio stays finite and sensible, the reported latency is the real one, settings survive save/restore,
// garbage or another plug-in's state is ignored, mono and other sample rates work, oversized blocks are handled,
// CPU time, and (with --shots) a screenshot of the window.
#include <chrono>
#include <cstdio>
#include <functional>
#include "../plugins/comp/Comp.h"
#include "../plugins/drive/Drive.h"
#include "../plugins/echo/Echo.h"
#include "../plugins/eq/Eq.h"
#include "../plugins/limit/Limit.h"
#include "../plugins/multi/Multi.h"
#include "../plugins/deess/DeEss.h"
#include "../plugins/gate/Gate.h"
#include "../plugins/mdrive/MultiDrive.h"
#include "../plugins/filter/Filter.h"
#include "../plugins/verb/Verb.h"

using namespace jksh;

static int failures = 0;
static void check(bool ok, const char* what, double value = NAN) {
  if (std::isnan(value)) std::printf("  %s %s\n", ok ? "PASS" : "FAIL", what);
  else std::printf("  %s %s  (%.3f)\n", ok ? "PASS" : "FAIL", what, value);
  if (!ok) ++failures;
}

// a parameter's value as the plug-in would really use it (switches and menus snap to their steps)
static float snapped(juce::AudioProcessorParameter* prm) {
  if (auto* r = dynamic_cast<juce::RangedAudioParameter*>(prm))
    return r->getNormalisableRange().snapToLegalValue(r->convertFrom0to1(prm->getValue()));
  return prm->getValue();
}
static bool same_settings(FxProcessor& a, FxProcessor& b) {
  bool same = true;
  for (int i = 0; i < a.getParameters().size(); ++i) {
    const float x = snapped(a.getParameters()[i]), y = snapped(b.getParameters()[i]);
    if (std::abs(x - y) > 1e-4f * (1 + std::abs(x))) {
      same = false;
      std::printf("    differs: %s %g vs %g\n", a.getParameters()[i]->getName(40).toRawUTF8(), double(x), double(y));
    }
  }
  return same;
}

static void set_param(FxProcessor& p, const char* id, float plain) {
  auto* prm = p.apvts.getParameter(id);
  if (!prm) { std::printf("  (no parameter %s)\n", id); ++failures; return; }
  prm->setValueNotifyingHost(prm->convertTo0to1(plain));
}

// runs a signal through in blocks; returns the output
static juce::AudioBuffer<float> run(FxProcessor& p, const juce::AudioBuffer<float>& in, int block, int out_ch = 2) {
  const int n = in.getNumSamples();
  juce::AudioBuffer<float> out(std::max(out_ch, in.getNumChannels()), n);
  out.clear();
  for (int c = 0; c < in.getNumChannels(); ++c) out.copyFrom(c, 0, in, c, 0, n);
  juce::MidiBuffer midi;
  for (int pos = 0; pos < n; pos += block) {
    const int m = std::min(block, n - pos);
    juce::AudioBuffer<float> view(out.getArrayOfWritePointers(), out.getNumChannels(), pos, m);
    p.processBlock(view, midi);
  }
  return out;
}

static juce::AudioBuffer<float> noise(int n, float amp, int ch = 2, uint32_t seed = 1) {
  juce::AudioBuffer<float> b(ch, n);
  jfx::Rng r(seed);
  for (int c = 0; c < ch; ++c)
    for (int i = 0; i < n; ++i) b.setSample(c, i, amp * r.next());
  return b;
}
static juce::AudioBuffer<float> sine(int n, double f, float amp, double sr = 48000, int ch = 2) {
  juce::AudioBuffer<float> b(ch, n);
  for (int c = 0; c < ch; ++c)
    for (int i = 0; i < n; ++i) b.setSample(c, i, amp * float(std::sin(2 * jfx::kPi * f * i / sr)));
  return b;
}
static bool finite(const juce::AudioBuffer<float>& b) {
  for (int c = 0; c < b.getNumChannels(); ++c)
    for (int i = 0; i < b.getNumSamples(); ++i)
      if (!std::isfinite(b.getSample(c, i))) return false;
  return true;
}
static double rms_db(const juce::AudioBuffer<float>& b, int c, int from, int to) {
  return jfx::gain_to_db(b.getRMSLevel(c, from, to - from));
}

struct Plugin {
  const char* name;
  std::function<std::unique_ptr<FxProcessor>()> make;
  std::function<void(FxProcessor&)> specific;  // its own checks (at 48 kHz, stereo, prepared for 512)
  bool mono_to_stereo = false;
  bool builds_up = false;  // feedback past 100% may grow on purpose (until its saturation holds it)
};

static void prepare(FxProcessor& p, double sr, int block, int in_ch = 2, int out_ch = 2) {
  juce::AudioProcessor::BusesLayout l = p.getBusesLayout();
  l.inputBuses.getReference(0) = in_ch == 1 ? juce::AudioChannelSet::mono() : juce::AudioChannelSet::stereo();
  l.outputBuses.getReference(0) = out_ch == 1 ? juce::AudioChannelSet::mono() : juce::AudioChannelSet::stereo();
  p.setBusesLayout(l);
  p.setRateAndBufferSizeDetails(sr, block);
  p.prepareToPlay(sr, block);
}

// the plug-in's delay, measured: where a click comes out (with everything else at its defaults)
static int measured_latency(FxProcessor& p) {
  juce::AudioBuffer<float> in(2, 9600);
  in.clear();
  in.setSample(0, 100, 1.0f); in.setSample(1, 100, 1.0f);
  auto out = run(p, in, 512);
  int best = 0;
  for (int i = 0; i < out.getNumSamples(); ++i) if (std::abs(out.getSample(0, i)) > std::abs(out.getSample(0, best))) best = i;
  return best - 100;
}

static void test_plugin(const Plugin& pl, const juce::String& shots) {
  std::printf("%s\n", pl.name);
  auto p = pl.make();
  prepare(*p, 48000, 512);
  // defaults: noise in, finite and not silent out
  {
    auto out = run(*p, noise(48000, 0.3f), 512);
    check(finite(out) && out.getMagnitude(0, out.getNumSamples()) > 1e-4f, "defaults: finite, audible");
  }
  pl.specific(*p);
  {  // undo / redo and A / B (every plug-in has them)
    auto q = pl.make();
    auto* prm = q->getParameters()[0];
    auto get = [&] { return prm->getValue(); };
    prm->setValueNotifyingHost(0.0f);
    q->history_commit();
    prm->setValueNotifyingHost(1.0f);
    q->history_commit();
    q->undo();
    const bool undone = get() < 0.01f;
    q->redo();
    const bool redone = get() > 0.99f;
    q->ab_switch(1);  // B starts as a copy
    prm->setValueNotifyingHost(0.0f);
    q->ab_switch(0);
    const bool a_back = get() > 0.99f;
    q->ab_switch(1);
    const bool b_back = get() < 0.01f;
    // each slot has its own history: undo in B steps back through B's changes, never into A's settings
    prm->setValueNotifyingHost(0.5f);
    q->history_commit();
    q->undo();
    const bool b_undo = get() < 0.01f;
    q->undo();  // B's history starts at the copy of A (1.0), and goes no further
    const bool b_start = get() > 0.99f && !q->can_undo();
    q->ab_switch(0);
    const bool a_kept = get() > 0.99f && q->can_undo();
    check(undone && redone && a_back && b_back && b_undo && b_start && a_kept, "undo, redo, A/B (own history per slot)");
  }
  // every parameter set at random, many times, with audio running
  {
    auto q = pl.make();
    prepare(*q, 48000, 512);
    juce::Random rnd(42);
    bool ok = true;
    float worst_growth = 0, worst_peak = 0;
    for (int k = 0; k < 40; ++k) {
      for (auto* prm : q->getParameters()) prm->setValueNotifyingHost(rnd.nextFloat());
      q->prepareToPlay(48000, 512);  // also covers latency changes
      auto out = run(*q, noise(19200, 0.5f, 2, uint32_t(k + 1)), 512);
      ok &= finite(out);
      worst_peak = std::max(worst_peak, out.getMagnitude(0, out.getNumSamples()));
      // stable: with steady noise in, the last part is not much louder than the middle (big boosts are allowed)
      const float mid = out.getRMSLevel(0, 7200, 4800), last = out.getRMSLevel(0, 14400, 4800);
      worst_growth = std::max(worst_growth, last / std::max(mid, 1e-6f));
      if (last / std::max(mid, 1e-6f) > 4) {
        std::printf("    grew %.2fx with:", double(last / std::max(mid, 1e-6f)));
        for (auto* prm : q->getParameters()) std::printf(" %s=%s", prm->getName(20).toRawUTF8(), prm->getCurrentValueAsText().toRawUTF8());
        std::printf("\n    rms by 2400-sample piece:");
        for (int k2 = 0; k2 < 8; ++k2) std::printf(" %.4f", double(out.getRMSLevel(0, k2 * 2400, 2400)));
        std::printf("\n");
      }
    }
    if (pl.builds_up) check(ok && worst_peak < 8, "random settings: finite, feedback stays bounded", worst_peak);
    else check(ok && worst_growth < 4, "random settings: finite and stable", worst_growth);
  }
  // reported latency = measured latency (defaults, a click)
  {
    auto q = pl.make();
    prepare(*q, 48000, 512);
    if (std::string(pl.name) == "JKSH Echo" || std::string(pl.name) == "JKSH Verb" || std::string(pl.name) == "JKSH Filter")
      set_param(*q, "mix", 0);  // their sound smears a click by design: measure the path itself
    const int m = measured_latency(*q);
    // crossovers (Multi...) turn the phase, which moves a click's peak by a sample or two without delaying anything
    const int tol = std::string(pl.name).find("Multi") != std::string::npos ? 2 : 0;
    std::printf("    latency: reported %d, measured %d\n", q->getLatencySamples(), m);
    check(std::abs(m - q->getLatencySamples()) <= tol, "reported latency is the real delay", m);
  }
  // state: save with random values, restore into a fresh instance
  {
    auto a = pl.make();
    juce::Random rnd(7);
    for (auto* prm : a->getParameters()) prm->setValueNotifyingHost(rnd.nextFloat());
    juce::MemoryBlock mb;
    a->getStateInformation(mb);
    auto b = pl.make();
    b->setStateInformation(mb.getData(), int(mb.getSize()));
    check(same_settings(*a, *b), "settings survive save and restore");
    // garbage and other plug-ins' state leave the settings alone
    const char junk[] = "not a saved state at all";
    b->setStateInformation(junk, int(sizeof junk));
    auto other = std::string(pl.name) == "JKSH Drive" ? std::unique_ptr<FxProcessor>(new rvb::Processor())
                                                     : std::unique_ptr<FxProcessor>(new drv::Processor());
    juce::MemoryBlock ob;
    other->getStateInformation(ob);
    b->setStateInformation(ob.getData(), int(ob.getSize()));
    check(same_settings(*a, *b), "garbage and another plug-in's settings are ignored");
  }
  // mono, mono -> stereo, other rates, oversized blocks
  {
    auto q = pl.make();
    prepare(*q, 44100, 256, 1, 1);
    auto out = run(*q, noise(44100, 0.3f, 1), 256, 1);
    check(finite(out) && out.getMagnitude(0, 0, out.getNumSamples()) > 1e-4f, "mono at 44.1 kHz");
    if (pl.mono_to_stereo) {
      prepare(*q, 48000, 512, 1, 2);
      auto o2 = run(*q, noise(48000, 0.3f, 1), 512, 2);
      check(finite(o2) && o2.getMagnitude(1, 0, o2.getNumSamples()) > 1e-4f, "mono in, stereo out");
    }
    prepare(*q, 96000, 128);
    auto o3 = run(*q, noise(96000, 0.3f), 4096);  // blocks much larger than announced
    check(finite(o3) && o3.getMagnitude(0, 0, o3.getNumSamples()) > 1e-4f, "96 kHz, blocks 32x larger than announced");
  }
  // CPU: 10 s of stereo audio at 48 kHz
  {
    auto q = pl.make();
    prepare(*q, 48000, 512);
    auto in = noise(480000, 0.3f);
    const auto t0 = std::chrono::steady_clock::now();
    run(*q, in, 512);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::printf("    cpu: %.0f ms for 10 s of audio (%.2f%% of one core)\n", ms, ms / 100);
    check(ms < 1500, "cpu below 15% of one core");
  }
  // window screenshot
  if (shots.isNotEmpty()) {
    auto q = pl.make();
    prepare(*q, 48000, 512);
    if (std::string(pl.name) == "JKSH EQ") {  // a typical vocal curve, so the screenshot shows bands
      const float bands[][5] = {{0, 3200, 2.5f, 0.9f, 1}, {3, 80, 0, 0.71f, 3}, {0, 220, -3, 1.2f, 1}, {2, 11000, 3, 0.7f, 1}, {5, 6400, 0, 6, 1}};
      for (int b = 0; b < 5; ++b) {
        const juce::String n = "b" + juce::String(b + 1) + "_";
        set_param(*q, (n + "on").toRawUTF8(), 1); set_param(*q, (n + "type").toRawUTF8(), bands[b][0]);
        set_param(*q, (n + "freq").toRawUTF8(), bands[b][1]); set_param(*q, (n + "gain").toRawUTF8(), bands[b][2]);
        set_param(*q, (n + "q").toRawUTF8(), bands[b][3]); set_param(*q, (n + "slope").toRawUTF8(), bands[b][4]);
      }
      // band 1 dynamic (so the screenshot shows the dynamics row and the moving curve)
      set_param(*q, "b1_dyn", 1); set_param(*q, "b1_range", -7); set_param(*q, "b1_thr", -45);
      set_param(*q, "piano", 1); set_param(*q, "autogain", 1);
    }
    std::unique_ptr<juce::AudioProcessorEditor> ed(q->createEditor());
    // feed some audio so the meters and displays show something
    for (int k = 0; k < 20; ++k) {
      run(*q, noise(2400, 0.4f, 2, uint32_t(k + 3)), 512);
      juce::MessageManager::getInstance()->runDispatchLoopUntil(34);
    }
    const auto img = ed->createComponentSnapshot(ed->getLocalBounds());
    const auto file = juce::File(shots).getChildFile(juce::String(pl.name).replaceCharacter(' ', '_') + ".png");
    file.deleteFile();
    juce::FileOutputStream os(file);
    juce::PNGImageFormat().writeImageToStream(img, os);
    std::printf("    saved %s (%dx%d)\n", file.getFullPathName().toRawUTF8(), img.getWidth(), img.getHeight());
    // a larger window (resizing scales everything)
    ed->setSize(ed->getWidth() * 5 / 4, ed->getHeight() * 5 / 4);
    check(ed->getWidth() > 0, "window resizes");
  }
}

int main(int argc, char** argv) {
  juce::ScopedJuceInitialiser_GUI gui;
  juce::String only, shots;
  for (int i = 1; i < argc; ++i) {
    const juce::String a(argv[i]);
    if (a == "--shots" && i + 1 < argc) shots = argv[++i];
    else only = a;
  }
  const double sr = 48000;
  std::vector<Plugin> plugins = {
      {"JKSH EQ", [] { return std::unique_ptr<FxProcessor>(new eqp::Processor()); },
       [sr](FxProcessor& p) {
         // a bell at +6 dB on 1 kHz
         set_param(p, "b1_on", 1); set_param(p, "b1_type", 0); set_param(p, "b1_freq", 1000);
         set_param(p, "b1_gain", 6); set_param(p, "b1_q", 1);
         auto out = run(p, sine(48000, 1000, 0.1f, sr), 512);
         const double g = rms_db(out, 0, 24000, 48000) - jfx::gain_to_db(0.1 / std::sqrt(2.0));
         check(std::abs(g - 6) < 0.2, "bell +6 dB on 1 kHz", g);
         // dynamic: the same band with range -9 dB, threshold -30 dB, a loud tone -> cut instead
         set_param(p, "b1_gain", 0); set_param(p, "b1_dyn", 1); set_param(p, "b1_range", -9); set_param(p, "b1_thr", -30);
         auto dyn = run(p, sine(48000, 1000, 0.316f, sr), 512);
         const double gd = rms_db(dyn, 0, 24000, 48000) - jfx::gain_to_db(0.316 / std::sqrt(2.0));
         check(std::abs(gd + 9) < 1, "dynamic band: loud tone cut by the range", gd);
         // spectral: latency reported to the host = the real delay; back to 0 when it's off
         set_param(p, "b1_spec", 1); set_param(p, "b1_thr", 0);
         p.prepareToPlay(sr, 512);
         const int lat = measured_latency(p);
         check(p.getLatencySamples() == 1024 && lat == 1024, "spectral band: reported latency = measured (1024)", lat);
         set_param(p, "b1_spec", 0); set_param(p, "b1_dyn", 0);
         run(p, sine(4800, 1000, 0.1f, sr), 512);
         check(p.getLatencySamples() == 0, "spectral off: no latency", p.getLatencySamples());
         check(p.getBusCount(true) == 2, "offers a sidechain input");
         {  // linear phase through the plug-in: reported latency = measured, bell still +6 dB
           set_param(p, "b1_on", 1); set_param(p, "b1_gain", 6); set_param(p, "b1_dyn", 0); set_param(p, "b1_spec", 0);
           set_param(p, "phase", 1);
           p.prepareToPlay(sr, 512);
           const int lat = measured_latency(p);
           check(p.getLatencySamples() == 2304 && std::abs(lat - 2304) <= 1, "linear phase: reported latency = measured (2304)", lat);
           auto lo = run(p, sine(48000, 1000, 0.1f, sr), 512);
           const double gl = rms_db(lo, 0, 24000, 48000) - jfx::gain_to_db(0.1 / std::sqrt(2.0));
           check(std::abs(gl - 6) < 0.25, "linear phase: bell +6 dB on 1 kHz", gl);
           set_param(p, "phase", 0); set_param(p, "b1_gain", 0);
           p.prepareToPlay(sr, 512);
         }
         {  // EQ match plumbing: with the sidechain connected and Match listening, the reference reaches its spectrum tap
           auto& eqp = dynamic_cast<eqp::Processor&>(p);
           juce::AudioProcessor::BusesLayout l = p.getBusesLayout();
           l.inputBuses.getReference(1) = juce::AudioChannelSet::stereo();
           const bool sc_ok = p.setBusesLayout(l);
           p.prepareToPlay(sr, 512);
           eqp.matching.store(true);
           const uint32_t before = eqp.sc.written.load(), pre_before = eqp.pre.written.load();
           juce::AudioBuffer<float> in(4, 9600);
           in.clear();
           auto ns = noise(9600, 0.3f);
           in.copyFrom(2, 0, ns, 0, 0, 9600); in.copyFrom(3, 0, ns, 1, 0, 9600);  // reference on the sidechain
           in.copyFrom(0, 0, ns, 0, 0, 9600); in.copyFrom(1, 0, ns, 1, 0, 9600);
           run(p, in, 512);
           eqp.matching.store(false);
           check(sc_ok && eqp.sc.written.load() - before == 9600 && eqp.pre.written.load() - pre_before == 9600,
                 "EQ match: track and sidechain reference reach the analyser");
           l.inputBuses.getReference(1) = juce::AudioChannelSet::disabled();
           p.setBusesLayout(l);
           p.prepareToPlay(sr, 512);
         }
         set_param(p, "b1_on", 0);
         p.prepareToPlay(sr, 512);
       }},
      {"JKSH Comp", [] { return std::unique_ptr<FxProcessor>(new cmp::Processor()); },
       [sr](FxProcessor& p) {
         set_param(p, "threshold", -20); set_param(p, "ratio", 4); set_param(p, "knee", 0); set_param(p, "makeup", 0);
         set_param(p, "auto_makeup", 0); set_param(p, "mix", 100); set_param(p, "attack", 1); set_param(p, "release", 200);
         auto out = run(p, sine(48000, 1000, 1.0f, sr), 512);
         const double pk = jfx::gain_to_db(out.getMagnitude(0, 24000, 24000));
         check(std::abs(pk + 15) < 2, "0 dB sine, -20 / 4:1 -> about -15 dB", pk);
       }},
      {"JKSH MultiComp", [] { return std::unique_ptr<FxProcessor>(new mbc::Processor()); },
       [sr](FxProcessor& p) {
         // a loud tone in the middle band is compressed; the same tone in the top band (left at 0 dB threshold) is not
         set_param(p, "bands", 2); set_param(p, "knee", 0);
         set_param(p, "x1", 120); set_param(p, "x2", 8000);
         set_param(p, "b2_thr", -30); set_param(p, "b2_ratio", 4); set_param(p, "b2_att", 1);
         set_param(p, "b3_thr", 0);
         auto mid = run(p, sine(48000, 1000, 0.316f, sr), 512);
         const double g = rms_db(mid, 0, 24000, 48000) - jfx::gain_to_db(0.316 / std::sqrt(2.0));
         check(std::abs(g + 15) < 1, "middle band: -10 dB tone, -30 dB / 4:1 -> about -15 dB", g);
         auto top = run(p, sine(48000, 16000, 0.316f, sr), 512);
         const double t = rms_db(top, 0, 24000, 48000) - jfx::gain_to_db(0.316 / std::sqrt(2.0));
         check(std::abs(t) < 0.5, "top band (threshold 0 dB) untouched", t);
         check(measured_latency(p) <= 3, "no latency (the crossovers only turn the phase: a click peaks within 3 samples)", measured_latency(p));
         set_param(p, "b2_thr", -20); set_param(p, "b2_ratio", 2); set_param(p, "b2_att", 10); set_param(p, "b3_thr", -20);
         set_param(p, "x1", 120); set_param(p, "x2", 1000);
       }},
      {"JKSH DeEss", [] { return std::unique_ptr<FxProcessor>(new des::Processor()); },
       [sr](FxProcessor& p) {
         // a new instance starts ready for the stage
         check(p.on("live") && p.on("auto_thr") && p.on("auto_freq") && p.getLatencySamples() == 0,
               "new instance: live, auto threshold and auto frequency on, no latency");
         {  // a project saved before the stage features loads with them off (it sounds as it did)
           auto old = p.apvts.copyState();
           for (const char* id : {"live", "auto_thr", "sens", "auto_freq", "guard"})
             if (auto c = old.getChildWithProperty("id", id); c.isValid()) old.removeChild(c, nullptr);
           juce::MemoryBlock mb;
           auto xml = old.createXml();
           xml->setAttribute("plugin", "JKSH DeEss");
           juce::AudioProcessor::copyXmlToBinary(*xml, mb);
           auto fresh = std::make_unique<des::Processor>();
           fresh->setStateInformation(mb.getData(), int(mb.getSize()));
           check(!fresh->on("live") && !fresh->on("auto_thr") && !fresh->on("auto_freq") && fresh->value("guard") == 0,
                 "older project: stage features off");
           juce::MemoryBlock now;
           p.getStateInformation(now);
           fresh->setStateInformation(now.getData(), int(now.getSize()));
           check(fresh->on("live") && fresh->on("auto_freq"), "current project: stage features kept");
         }
         // live: lookahead is ignored, nothing is delayed
         set_param(p, "lookahead", 5);
         { juce::AudioBuffer<float> d(2, 512); d.clear(); juce::MidiBuffer m; p.processBlock(d, m); }
         check(p.getLatencySamples() == 0 && measured_latency(p) == 0, "live: 0 latency with lookahead 5 ms", measured_latency(p));
         set_param(p, "live", 0); set_param(p, "auto_thr", 0); set_param(p, "auto_freq", 0); set_param(p, "guard", 0);
         // a loud 8 kHz tone is turned down by the range; 300 Hz is left alone; latency follows the lookahead
         set_param(p, "freq", 5000); set_param(p, "threshold", -30); set_param(p, "range", 8); set_param(p, "lookahead", 0);
         auto s = run(p, sine(48000, 8000, 0.316f, sr), 512);
         const double g = rms_db(s, 0, 24000, 48000) - jfx::gain_to_db(0.316 / std::sqrt(2.0));
         check(std::abs(g + 8) < 1, "loud 8 kHz: down by the range", g);
         auto lo = run(p, sine(48000, 300, 0.316f, sr), 512);
         const double l = rms_db(lo, 0, 24000, 48000) - jfx::gain_to_db(0.316 / std::sqrt(2.0));
         check(std::abs(l) < 0.3, "300 Hz untouched", l);
         set_param(p, "lookahead", 2); set_param(p, "threshold", 0);
         juce::AudioBuffer<float> dummy(2, 512); dummy.clear(); juce::MidiBuffer midi; p.processBlock(dummy, midi);
         check(p.getLatencySamples() == 96 && measured_latency(p) == 96, "lookahead 2 ms: 96 samples reported and measured",
               measured_latency(p));
         set_param(p, "lookahead", 1); set_param(p, "threshold", -30);
         set_param(p, "live", 1); set_param(p, "auto_thr", 1); set_param(p, "auto_freq", 1); set_param(p, "guard", 50);
       }},
      {"JKSH Gate", [] { return std::unique_ptr<FxProcessor>(new gte::Processor()); },
       [sr](FxProcessor& p) {
         set_param(p, "threshold", -40); set_param(p, "range", 40);
         auto loud = run(p, sine(48000, 500, 0.1f, sr), 512);
         const double l = rms_db(loud, 0, 24000, 48000) - jfx::gain_to_db(0.1 / std::sqrt(2.0));
         check(std::abs(l) < 0.2, "gate: -20 dB tone passes", l);
         auto quiet = run(p, sine(48000, 500, 0.002f, sr), 512);
         const double q = rms_db(quiet, 0, 24000, 48000) - jfx::gain_to_db(0.002 / std::sqrt(2.0));
         check(std::abs(q + 40) < 1, "gate: -54 dB tone turned down 40 dB", q);
         set_param(p, "mode", 2); set_param(p, "threshold", -30); set_param(p, "range", 12); set_param(p, "sc_ext", 1);
         { // ducker on the sidechain bus
           juce::AudioBuffer<float> buf(4, 48000);
           for (int i = 0; i < 48000; ++i) {
             const float x = 0.1f * float(std::sin(2 * jfx::kPi * 1000 * i / sr)), s = 0.5f * float(std::sin(2 * jfx::kPi * 100 * i / sr));
             buf.setSample(0, i, x); buf.setSample(1, i, x); buf.setSample(2, i, s); buf.setSample(3, i, s);
           }
           juce::MidiBuffer midi;
           for (int pos = 0; pos < 48000; pos += 512) {
             juce::AudioBuffer<float> blk(buf.getArrayOfWritePointers(), 4, pos, std::min(512, 48000 - pos));
             p.processBlock(blk, midi);
           }
           const double d = rms_db(buf, 0, 24000, 48000) - jfx::gain_to_db(0.1 / std::sqrt(2.0));
           check(std::abs(d + 12) < 1, "ducker: loud sidechain turns the track down 12 dB", d);
         }
         set_param(p, "mode", 0); set_param(p, "threshold", -40); set_param(p, "range", 40); set_param(p, "sc_ext", 0);
       }},
      {"JKSH MultiDrive", [] { return std::unique_ptr<FxProcessor>(new mdr::Processor()); },
       [sr](FxProcessor& p) {
         // auto gain keeps the level of a -12 dBFS tone in a hard-driven band; the latency is the oversampler's
         set_param(p, "b1_drive", 24);
         auto out = run(p, sine(48000, 100, 0.25f, sr), 512);
         const double g = rms_db(out, 0, 24000, 48000) - jfx::gain_to_db(0.25 / std::sqrt(2.0));
         check(std::abs(g) < 3, "low band +24 dB drive: level kept within 3 dB", g);
         set_param(p, "b1_drive", 6);
         check(std::abs(measured_latency(p) - p.getLatencySamples()) <= 2, "latency reported = measured",
               measured_latency(p));
       }},
      {"JKSH Filter", [] { return std::unique_ptr<FxProcessor>(new flt::Processor()); },
       [sr](FxProcessor& p) {
         set_param(p, "cutoff", 1000); set_param(p, "reso", 0); set_param(p, "lfo_depth", 0); set_param(p, "env_amount", 0);
         auto lo = run(p, sine(48000, 100, 0.1f, sr), 512), hi = run(p, sine(48000, 4000, 0.1f, sr), 512);
         const double gl = rms_db(lo, 0, 24000, 48000) - jfx::gain_to_db(0.1 / std::sqrt(2.0));
         const double gh = rms_db(hi, 0, 24000, 48000) - jfx::gain_to_db(0.1 / std::sqrt(2.0));
         check(std::abs(gl) < 0.5 && gh < -40, "low-pass 1 kHz: 100 Hz passes, 4 kHz down > 40 dB", gh);
         // synced LFO without a host: 120 BPM, 1/4 -> 2 Hz; the cutoff moves
         set_param(p, "lfo_depth", 2);
         run(p, sine(48000, 100, 0.1f, sr), 512);
         auto* fp = dynamic_cast<flt::Processor*>(&p);
         check(fp && std::abs(fp->params().lfo_hz - 2) < 1e-9, "sync 1/4 at 120 BPM = 2 Hz", fp ? fp->params().lfo_hz : -1);
         set_param(p, "lfo_depth", 0); set_param(p, "reso", 30);
       }},
      {"JKSH Limit", [] { return std::unique_ptr<FxProcessor>(new lim::Processor()); },
       [sr](FxProcessor& p) {
         set_param(p, "input", 12); set_param(p, "ceiling", -1);
         auto out = run(p, noise(96000, 0.5f), 512);
         const double pk = jfx::gain_to_db(std::max(out.getMagnitude(0, 0, 96000), out.getMagnitude(1, 0, 96000)));
         check(pk <= -1 + 1e-3, "+12 dB into a -1 dB ceiling: never above", pk);
         set_param(p, "input", 0);
       }},
      {"JKSH Drive", [] { return std::unique_ptr<FxProcessor>(new drv::Processor()); },
       [sr](FxProcessor& p) {
         for (int style = 0; style < 4; ++style) {
           set_param(p, "style", float(style)); set_param(p, "drive", 24);
           auto out = run(p, sine(48000, 200, 0.25f, sr), 512);
           const double g = rms_db(out, 0, 24000, 48000) - jfx::gain_to_db(0.25 / std::sqrt(2.0));
           check(std::abs(g) < 3, "auto gain keeps the level (within 3 dB)", g);
         }
         set_param(p, "drive", 12); set_param(p, "style", 0);
       },
       false},
      {"JKSH Echo", [] { return std::unique_ptr<FxProcessor>(new ech::Processor()); },
       [](FxProcessor& p) {
         set_param(p, "sync", 0); set_param(p, "time", 250); set_param(p, "mix", 100); set_param(p, "wow", 0);
         set_param(p, "flutter", 0);
         p.prepareToPlay(48000, 512);  // start fresh: otherwise the time glides from the old one, like tape
         juce::AudioBuffer<float> in(2, 48000);
         in.clear();
         in.setSample(0, 0, 1); in.setSample(1, 0, 1);
         auto out = run(p, in, 512);
         int best = 1;
         for (int i = 1; i < 30000; ++i) if (std::abs(out.getSample(0, i)) > std::abs(out.getSample(0, best))) best = i;
         check(best == 12000, "first echo after 250 ms", best);
         set_param(p, "sync", 1);
         set_param(p, "mix", 30);
       },
       true, true},
      {"JKSH Verb", [] { return std::unique_ptr<FxProcessor>(new rvb::Processor()); },
       [](FxProcessor& p) {
         set_param(p, "mix", 100); set_param(p, "decay", 2); set_param(p, "predelay", 0);
         set_param(p, "damp", 20000); set_param(p, "low_cut", 20); set_param(p, "high_cut", 20000);
         p.prepareToPlay(48000, 512);
         juce::AudioBuffer<float> in(2, 96000);
         in.clear();
         in.setSample(0, 0, 1); in.setSample(1, 0, 1);
         auto out = run(p, in, 512);
         // 2 s to fall 60 dB: one second later it should be ~30 dB down
         const double early = rms_db(out, 0, 14400, 24000), late = rms_db(out, 0, 62400, 72000);
         check(early - late > 25 && early - late < 35, "decay 2 s: 30 dB lower one second later", early - late);
         set_param(p, "damp", 7000); set_param(p, "low_cut", 80); set_param(p, "high_cut", 14000);
         set_param(p, "mix", 25);
       },
       true},
  };
  for (const auto& pl : plugins)
    if (only.isEmpty() || only == pl.name) test_plugin(pl, shots);
  std::printf(failures ? "%d FAILED\n" : "all passed\n", failures);
  return failures ? 1 : 0;
}
