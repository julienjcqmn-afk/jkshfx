#include "Verb.h"

namespace jksh::rvb {

using namespace jfx;

static Layout layout() {
  Layout l;
  add_choice(l, "mode", "Mode", {"Room", "Hall", "Plate"}, 1);
  add_float(l, "size", "Size", {0, 100, 0}, 50, "%", 0);
  add_float(l, "decay", "Decay", {0.1, 20, 2}, 2.2, "s", 2,
            [](float v) { return juce::String(v, v < 10 ? 2 : 1) + " s"; });
  add_float(l, "predelay", "Pre-delay", {0, 250, 40}, 20, "ms", 0);
  add_float(l, "damp", "Damping", {1000, 20000, 6000}, 7000, "Hz", 0,
            [](float v) { return v >= 19950 ? juce::String("Off") : format_value(v, "Hz", 0); });
  add_float(l, "low_cut", "Low cut", {20, 1000, 150}, 80, "Hz", 0,
            [](float v) { return v <= 20.5f ? juce::String("Off") : format_value(v, "Hz", 0); });
  add_float(l, "high_cut", "High cut", {1000, 20000, 6000}, 14000, "Hz", 0,
            [](float v) { return v >= 19950 ? juce::String("Off") : format_value(v, "Hz", 0); });
  add_float(l, "mix", "Mix", {0, 100, 0}, 25, "%", 0);
  add_float(l, "width", "Width", {0, 150, 0}, 100, "%", 0);
  add_float(l, "mod", "Modulation", {0, 100, 0}, 30, "%", 0);
  add_float(l, "early", "Early", {0, 100, 0}, 50, "%", 0);
  return l;
}

Processor::Processor() : FxProcessor({"JKSH Verb", true, false, 20.0}, layout()) {}

verb::Params Processor::params() const {
  verb::Params p;
  p.mode = index("mode");
  p.size = value("size") / 100.0;
  p.decay_s = value("decay");
  p.predelay_ms = value("predelay");
  p.damp_hz = value("damp") >= 19950 ? 24000 : value("damp");
  p.low_cut = value("low_cut");
  p.high_cut = value("high_cut") >= 19950 ? 24000 : value("high_cut");
  p.mix = value("mix") / 100.0;
  p.width = value("width") / 100.0;
  p.mod = value("mod") / 100.0;
  p.early = value("early") / 100.0;
  return p;
}

void Processor::prepareToPlay(double sr, int) {
  engine_.prepare(sr);
  engine_.set(params());
}

void Processor::processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer&) {
  juce::ScopedNoDenormals nd;
  const int nch = std::min(2, main_out()), n = buffer.getNumSamples();
  if (n == 0 || nch <= 0) return;
  for (int c = main_in(); c < nch; ++c) buffer.copyFrom(c, 0, buffer, 0, 0, n);  // mono in, stereo out
  meter_in(buffer, nch);
  engine_.set(params());
  float* ch[2] = {buffer.getWritePointer(0), nch > 1 ? buffer.getWritePointer(1) : nullptr};
  engine_.process(ch, nch, n);
  meter_out(buffer, nch);
}

// ---------- editor ----------
class Editor : public FxEditor {
 public:
  explicit Editor(Processor& p)
      : FxEditor(p, "JKSH Verb", "reverb  ·  room · hall · plate", juce::Colour(0xffb48cff), 900, 470),
        p_(p),
        mode_(choice("mode", "Mode")),
        size_(knob("size", "Size")),
        decay_(knob("decay", "Decay")),
        pre_(knob("predelay", "Pre-delay")),
        damp_(knob("damp", "Damping")),
        lc_(knob("low_cut", "Low cut")),
        hc_(knob("high_cut", "High cut")),
        mix_(knob("mix", "Mix")),
        width_(knob("width", "Width")),
        mod_(knob("mod", "Modulation")),
        early_(knob("early", "Early")),
        in_(meter()), out_(meter()) {
    layout_content();
  }

 protected:
  void layout_content() override {
    shape_ = {16, 70, 600, 220};
    big_ = {628, 70, 172, 220};
    meters_ = {812, 70, 72, 386};
    tone_ = {16, 302, 784, 154};
    mode_.setBounds(shape_.getRight() - 170, shape_.getY() + 6, 158, 40);
    auto b = big_.reduced(10, 8);
    decay_.setBounds(b.removeFromTop(b.getHeight() / 2).reduced(16, 2));
    mix_.setBounds(b.reduced(16, 2));
    auto r = tone_.reduced(10, 0).withTrimmedTop(26).withTrimmedBottom(8);
    row(r, {&size_, &pre_, &damp_, &lc_, &hc_, &width_, &mod_, &early_});
    auto m = meters_.reduced(14, 0).withTrimmedTop(30).withTrimmedBottom(26);
    in_.setBounds(m.getX(), m.getY(), 14, m.getHeight());
    out_.setBounds(m.getRight() - 14, m.getY(), 14, m.getHeight());
  }
  void paint_content(juce::Graphics& g) override {
    using namespace colours;
    section(g, shape_, "DECAY");
    section(g, big_, "");
    section(g, meters_, "");
    section(g, tone_, "SPACE & TONE");
    g.setColour(dim);
    g.setFont(juce::FontOptions(11.0f));
    g.drawText("IN", meters_.getX() + 8, meters_.getBottom() - 22, 26, 14, juce::Justification::centred);
    g.drawText("OUT", meters_.getRight() - 34, meters_.getBottom() - 22, 26, 14, juce::Justification::centred);
    // energy over time (dB): pre-delay gap, early build-up, then the decay line; the highs decay faster with damping
    const auto pr = p_.params();
    const auto h = shape_.reduced(16).withTrimmedTop(40).toFloat();
    const double span = std::max(1.0, std::min(30.0, pr.predelay_ms / 1000 + pr.decay_s * 1.3));
    auto x_of = [&](double t) { return h.getX() + float(t / span) * h.getWidth(); };
    auto y_of = [&](double db) { return h.getY() + h.getHeight() * float(std::clamp(-db / 70, 0.0, 1.0)); };
    g.setColour(grid);
    for (int d = 10; d < 70; d += 20) g.drawLine(h.getX(), y_of(-d), h.getRight(), y_of(-d));
    const double pre = pr.predelay_ms / 1000, build = 0.01 + 0.06 * pr.size * (pr.mode == verb::Hall ? 1.5 : 1.0);
    // the highs (8 kHz) lose extra level per pass through the damping filter
    const double hf_loss_db = -20 * std::log10(1 / std::sqrt(1 + std::pow(8000 / std::max(100.0, pr.damp_hz), 2)));
    const double pass_s = (verb::kShapes[pr.mode].min_ms + pr.size * (verb::kShapes[pr.mode].max_ms - verb::kShapes[pr.mode].min_ms)) * 1.4 / 1000;
    auto curve = [&](double extra_db_per_s, juce::Colour col, bool fill) {
      juce::Path p;
      p.startNewSubPath(x_of(0), y_of(-70));
      p.lineTo(x_of(pre), y_of(-70));
      for (int i = 0; i <= 200; ++i) {
        const double t = pre + (span - pre) * i / 200.0;
        const double since = t - pre;
        double db = since < build ? -24 * (1 - since / build) : -60 * (since - build) / pr.decay_s - extra_db_per_s * (since - build);
        p.lineTo(x_of(t), y_of(db));
      }
      if (fill) { p.lineTo(x_of(span), y_of(-70)); p.closeSubPath(); g.setColour(col); g.fillPath(p); }
      else { g.setColour(col); g.strokePath(p, juce::PathStrokeType(2.0f)); }
    };
    curve(0, look_.accent.withAlpha(0.35f), true);
    curve(0, look_.accent, false);
    curve(hf_loss_db / pass_s, text.withAlpha(0.6f), false);
    g.setColour(dim);
    g.setFont(juce::FontOptions(11.0f));
    g.drawText("highs", int(h.getX()) + 6, int(h.getBottom()) - 16, 60, 12, juce::Justification::left);
    for (double t = 0; t <= span + 1e-9; t += span > 8 ? 2 : span > 3 ? 1 : 0.5)
      g.drawText(juce::String(t, t < 10 && span <= 3 ? 1 : 0) + " s", int(x_of(t)) - 20, int(h.getBottom()) + 2, 40, 12,
                 juce::Justification::centred);
  }
  void tick() override {
    in_.set(float(gain_to_db(std::max(p_.in_peak[0].take(), p_.in_peak[1].take()))));
    out_.set(float(gain_to_db(std::max(p_.out_peak[0].take(), p_.out_peak[1].take()))));
    refresh(shape_);
  }

 private:
  Processor& p_;
  Choice& mode_;
  Knob &size_, &decay_, &pre_, &damp_, &lc_, &hc_, &mix_, &width_, &mod_, &early_;
  MeterBar &in_, &out_;
  juce::Rectangle<int> shape_, big_, meters_, tone_;
};

juce::AudioProcessorEditor* Processor::createEditor() { return new Editor(*this); }

}  // namespace jksh::rvb
