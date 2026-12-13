#include "Filter.h"

namespace jksh::flt {

using namespace jfx;

static juce::String hz(double f) { return f >= 999.5 ? juce::String(f / 1000, f < 9995 ? 2 : 1) + " kHz" : juce::String(f, 0) + " Hz"; }
static const juce::StringArray kNotes{"4 bars", "2 bars", "1 bar", "1/2", "1/4", "1/8", "1/16", "1/32",
                                      "1/4 dotted", "1/8 dotted", "1/4 triplet", "1/8 triplet"};

double Processor::beats_per_cycle(int note) {
  static const double q[] = {16, 8, 4, 2, 1, 0.5, 0.25, 0.125, 1.5, 0.75, 2.0 / 3, 1.0 / 3};
  return q[std::clamp(note, 0, 11)];
}

static Layout layout() {
  Layout l;
  add_choice(l, "type", "Type", {"Low-pass", "High-pass", "Band-pass", "Notch", "Peak"}, 0);
  add_choice(l, "slope", "Slope", {"12 dB/oct", "24 dB/oct"}, 1);
  add_float(l, "cutoff", "Cutoff", {20, 20000, 1000}, 1000, "Hz", 0, [](float v) { return hz(v); });
  add_float(l, "reso", "Resonance", {0, 100, 0}, 30, "%", 0);
  add_float(l, "drive", "Drive", {0, 24, 0}, 0, "dB");
  add_float(l, "peak", "Peak gain", {-18, 18, 0}, 9, "dB");
  add_choice(l, "lfo_shape", "LFO shape", {"Sine", "Triangle", "Saw up", "Saw down", "Square", "Random"}, 0);
  add_bool(l, "lfo_sync", "LFO sync", true);
  add_float(l, "lfo_rate", "LFO rate", {0.02, 20, 1}, 1, "Hz", 2,
            [](float v) { return format_value(v, "Hz", v < 1 ? 2 : 1); });
  add_choice(l, "lfo_note", "LFO length", kNotes, 4);
  add_float(l, "lfo_depth", "LFO depth", {0, 4, 0}, 0, "oct", 2);
  add_float(l, "lfo_phase", "Stereo phase", {0, 180, 0}, 0, "deg", 0);
  add_float(l, "env_amount", "Envelope amount", {-4, 4, 0}, 0, "oct", 2);
  add_float(l, "env_attack", "Envelope attack", {0.1, 500, 20}, 10, "ms", 1);
  add_float(l, "env_release", "Envelope release", {5, 2000, 200}, 200, "ms", 0);
  add_float(l, "mix", "Mix", {0, 100, 0}, 100, "%", 0);
  add_float(l, "output", "Output", {-24, 24, 0}, 0, "dB");
  return l;
}

Processor::Processor() : FxProcessor({"JKSH Filter"}, layout()) {
  cutoff_now[0] = cutoff_now[1] = 1000;
}

filt::Params Processor::params() const {
  filt::Params p;
  p.type = index("type");
  p.steep = index("slope") == 1;
  p.cutoff = value("cutoff");
  p.reso = value("reso") / 100.0;
  p.drive_db = value("drive");
  p.peak_db = value("peak");
  p.shape = index("lfo_shape");
  p.lfo_hz = on("lfo_sync") ? bpm_.load(std::memory_order_relaxed) / 60.0 / beats_per_cycle(index("lfo_note")) : value("lfo_rate");
  p.lfo_depth_oct = value("lfo_depth");
  p.lfo_phase_deg = value("lfo_phase");
  p.env_depth_oct = value("env_amount");
  p.env_att_ms = value("env_attack");
  p.env_rel_ms = value("env_release");
  p.mix = value("mix") / 100.0;
  p.output_db = value("output");
  return p;
}

void Processor::prepareToPlay(double sr, int) {
  rate_ = sr;
  engine_.prepare(sr);
  engine_.set(params());
  setLatencySamples(0);
}

void Processor::processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer&) {
  juce::ScopedNoDenormals nd;
  auto main = getBusBuffer(buffer, true, 0);
  const int nch = std::min(2, main.getNumChannels()), n = buffer.getNumSamples();
  if (n == 0 || nch == 0) return;
  meter_in(main, nch);
  // tempo and song position from the host: a synced LFO follows the tempo and stays locked to the bars while playing
  bool playing = false;
  double ppq = 0;
  if (auto* ph = getPlayHead())
    if (auto pos = ph->getPosition()) {
      if (auto b = pos->getBpm()) bpm_.store(std::clamp(*b, 20.0, 999.0), std::memory_order_relaxed);
      if (auto q = pos->getPpqPosition()) { ppq = *q; playing = pos->getIsPlaying(); }
    }
  engine_.set(params());
  if (playing && on("lfo_sync")) engine_.sync_phase(ppq / beats_per_cycle(index("lfo_note")));
  float* ch[2] = {main.getWritePointer(0), nch > 1 ? main.getWritePointer(1) : nullptr};
  engine_.process(ch, nch, n);
  cutoff_now[0].store(float(engine_.cutoff_now(0)), std::memory_order_relaxed);
  cutoff_now[1].store(float(engine_.cutoff_now(nch > 1 ? 1 : 0)), std::memory_order_relaxed);
  meter_out(main, nch);
}

// ---------- editor ----------
// the filter's response now (left and right), the static curve faint, and the LFO's sweep range shaded
class Display : public juce::Component {
 public:
  explicit Display(Processor& p) : p_(p) {}
  float x_of(double f) const { return float(std::log(f / 20.0) / std::log(1000.0)) * float(getWidth()); }
  float y_of(double db) const { return float(getHeight()) * float((18 - db) / 66); }  // +18 .. -48 dB

  void paint(juce::Graphics& g) override {
    using namespace colours;
    const auto pr = p_.params();
    const float w = float(getWidth()), h = float(getHeight());
    g.setColour(bg.brighter(0.02f));
    g.fillRoundedRectangle(getLocalBounds().toFloat(), 6);
    g.setFont(juce::FontOptions(11.0f));
    const std::pair<double, const char*> marks[] = {{50, "50"}, {100, "100"}, {200, "200"}, {500, "500"}, {1000, "1k"},
                                                    {2000, "2k"}, {5000, "5k"}, {10000, "10k"}};
    for (const auto& [f, name] : marks) {
      g.setColour(grid); g.drawVerticalLine(int(x_of(f)), 0, h);
      g.setColour(dim); g.drawText(name, int(x_of(f)) + 3, int(h) - 16, 40, 14, juce::Justification::left);
    }
    for (int d : {12, 0, -12, -24, -36}) {
      g.setColour(d == 0 ? grid.brighter(0.15f) : grid); g.drawHorizontalLine(int(y_of(d)), 0, w);
      g.setColour(dim); g.drawText(juce::String(d) + " dB", int(w) - 46, int(y_of(d)) - 13, 42, 12, juce::Justification::right);
    }
    // LFO sweep range
    if (pr.lfo_depth_oct > 0.01) {
      const double lo = std::max(20.0, pr.cutoff / std::exp2(pr.lfo_depth_oct)), hi = std::min(20000.0, pr.cutoff * std::exp2(pr.lfo_depth_oct));
      g.setColour(look_accent().withAlpha(0.08f));
      g.fillRect(x_of(lo), 0.0f, x_of(hi) - x_of(lo), h);
    }
    g.setColour(text.withAlpha(0.25f));
    g.strokePath(curve(pr, pr.cutoff), juce::PathStrokeType(1.5f));
    const float l = p_.cutoff_now[0].load(), r = p_.cutoff_now[1].load();
    if (std::abs(std::log2(l / r)) > 0.02) {
      g.setColour(look_accent().withAlpha(0.55f));
      g.strokePath(curve(pr, r), juce::PathStrokeType(2.0f));
    }
    g.setColour(look_accent());
    g.strokePath(curve(pr, l), juce::PathStrokeType(2.5f));
    g.setFont(juce::FontOptions(12.0f, juce::Font::bold));
    g.setColour(text);
    g.drawText(hz(l) + (std::abs(std::log2(l / r)) > 0.02 ? "  /  " + hz(r) : juce::String()), 10, 8, 200, 16, juce::Justification::left);
  }
  void set_accent(juce::Colour c) { accent_ = c; }

 private:
  juce::Colour look_accent() const { return accent_; }
  juce::Path curve(const filt::Params& pr, double f0) const {
    Svf a, b;
    const double sr = p_.rate();
    const double q = 0.5 + 19.5 * std::pow(std::clamp(pr.reso, 0.0, 1.0), 2.0);
    const double q1 = pr.steep && (pr.type == filt::LowPass || pr.type == filt::HighPass) ? std::max(0.54, q * 0.6) : q;
    f0 = std::clamp(f0, 20.0, sr * 0.45);
    switch (pr.type) {
      case filt::HighPass: a.set(Svf::HighPass, f0, q1, 0, sr); b.set(Svf::HighPass, f0, 0.54, 0, sr); break;
      case filt::BandPass: a.set(Svf::BandPass, f0, std::max(0.5, q), 0, sr); b.set(Svf::BandPass, f0, std::max(0.5, q * 0.7), 0, sr); break;
      case filt::Notch: a.set(Svf::Notch, f0, std::max(0.5, q * 0.5), 0, sr); b.set(Svf::Notch, f0, std::max(0.5, q * 0.5), 0, sr); break;
      case filt::Peak: a.set(Svf::Bell, f0, std::max(0.5, q), pr.peak_db, sr); b.set(Svf::Bell, f0, 1, 0, sr); break;
      default: a.set(Svf::LowPass, f0, q1, 0, sr); b.set(Svf::LowPass, f0, 0.54, 0, sr);
    }
    juce::Path pth;
    const int W = std::max(2, getWidth());
    for (int i = 0; i <= W; i += 2) {
      const double f = 20.0 * std::pow(1000.0, double(i) / W);
      std::complex<double> H = a.response(f, sr);  // complex: dry and filtered add with their phases, like the audio
      if (pr.steep) H *= b.response(f, sr);
      const double mixed = std::clamp(gain_to_db(std::abs((1.0 - pr.mix) + pr.mix * H)), -60.0, 24.0) + pr.output_db;
      const float y = juce::jlimit(-2.0f, float(getHeight()) + 2, y_of(mixed));
      if (i == 0) pth.startNewSubPath(float(i), y); else pth.lineTo(float(i), y);
    }
    return pth;
  }
  Processor& p_;
  juce::Colour accent_{0xff38d6ff};
};

class Editor : public FxEditor {
 public:
  explicit Editor(Processor& p)
      : FxEditor(p, "JKSH Filter", "filter  ·  LFO  ·  envelope", juce::Colour(0xff38d6ff), 1000, 600),
        p_(p), display_(p),
        type_(choice("type", "Type")), slope_(choice("slope", "Slope")),
        cutoff_(knob("cutoff", "Cutoff")), reso_(knob("reso", "Resonance")), drive_(knob("drive", "Drive")), peak_(knob("peak", "Peak gain")),
        shape_(choice("lfo_shape", "Shape")), note_(choice("lfo_note", "Length")), sync_(toggle("lfo_sync", "Sync to tempo")),
        rate_(knob("lfo_rate", "Rate")), depth_(knob("lfo_depth", "Depth")), phase_(knob("lfo_phase", "Stereo")),
        env_(knob("env_amount", "Amount")), att_(knob("env_attack", "Attack")), rel_(knob("env_release", "Release")),
        mix_(knob("mix", "Mix")), out_(knob("output", "Output")) {
    display_.set_accent(look_.accent);
    add(display_);
    layout_content();
  }

 protected:
  void layout_content() override {
    display_.setBounds(16, 66, 968, 230);
    filter_ = {16, 308, 330, 280};
    lfo_ = {356, 308, 330, 280};
    env_area_ = {696, 308, 288, 280};
    auto f = filter_.reduced(10, 0).withTrimmedTop(26).withTrimmedBottom(8);
    row(f.removeFromTop(52), {&type_, &slope_});
    f.removeFromTop(8);
    auto f1 = f.removeFromTop(f.getHeight() / 2);
    row(f1, {&cutoff_, &reso_});
    row(f, {&drive_, &peak_});
    auto l = lfo_.reduced(10, 0).withTrimmedTop(26).withTrimmedBottom(8);
    auto top = l.removeFromTop(52);
    row(top, {&shape_, &note_});
    l.removeFromTop(4);
    sync_.setBounds(l.removeFromTop(26).reduced(4, 0));
    l.removeFromTop(4);
    row(l, {&rate_, &depth_, &phase_});
    auto e = env_area_.reduced(10, 0).withTrimmedTop(26).withTrimmedBottom(8);
    auto e1 = e.removeFromTop(e.getHeight() / 2);
    row(e1, {&env_, &att_, &rel_});
    row(e, {&mix_, &out_});
  }
  void paint_content(juce::Graphics& g) override {
    section(g, filter_, "FILTER");
    section(g, lfo_, "LFO");
    section(g, env_area_, "ENVELOPE  /  OUTPUT");
  }
  void tick() override {
    const bool sync = p_.on("lfo_sync"), peak = p_.index("type") == filt::Peak;
    if (rate_.isEnabled() == sync) { rate_.setEnabled(!sync); rate_.setAlpha(sync ? 0.4f : 1.0f); note_.setEnabled(sync); note_.setAlpha(sync ? 1.0f : 0.4f); }
    if (peak_.isEnabled() != peak) {
      peak_.setEnabled(peak); peak_.setAlpha(peak ? 1.0f : 0.4f);
      slope_.setEnabled(!peak); slope_.setAlpha(peak ? 0.4f : 1.0f);  // a peak is one bell: the slope doesn't apply
    }
    display_.repaint();
  }

 private:
  Processor& p_;
  Display display_;
  Choice &type_, &slope_;
  Knob &cutoff_, &reso_, &drive_, &peak_;
  Choice &shape_, &note_;
  Toggle& sync_;
  Knob &rate_, &depth_, &phase_, &env_, &att_, &rel_, &mix_, &out_;
  juce::Rectangle<int> filter_, lfo_, env_area_;
};

juce::AudioProcessorEditor* Processor::createEditor() { return new Editor(*this); }

}  // namespace jksh::flt
