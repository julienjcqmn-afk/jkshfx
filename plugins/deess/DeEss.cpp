#include "DeEss.h"

namespace jksh::des {

using namespace jfx;

static juce::String khz(float v) { return juce::String(v / 1000, v < 9995 ? 2 : 1) + " kHz"; }

static Layout layout() {
  Layout l;
  add_float(l, "freq", "Frequency", {2000, 16000, 6000}, 6000, "Hz", 0, khz);
  add_float(l, "threshold", "Threshold", {-60, 0, 0}, -30, "dB");
  add_float(l, "range", "Range", {0, 24, 0}, 8, "dB");
  add_float(l, "release", "Release", {10, 500, 80}, 60, "ms", 0);
  add_float(l, "lookahead", "Lookahead", {0, 10, 2}, 1, "ms", 1);
  add_float(l, "link", "Stereo link", {0, 100, 0}, 100, "%", 0);
  add_choice(l, "mode", "Mode", {"Split (highs only)", "Wideband"}, 0);
  add_choice(l, "detect", "Detection", {"High-pass", "Band"}, 0);
  add_bool(l, "relative", "Relative threshold", false);
  add_bool(l, "listen", "Listen", false);
  return l;
}

Processor::Processor() : FxProcessor({"JKSH DeEss"}, layout()) {}

deess::Params Processor::params() const {
  deess::Params p;
  p.freq = value("freq");
  p.threshold = value("threshold");
  p.range_db = value("range");
  p.release_ms = value("release");
  p.lookahead_ms = value("lookahead");
  p.link = value("link") / 100.0;
  p.split = index("mode") == 0;
  p.band = index("detect") == 1;
  p.relative = on("relative");
  p.listen = on("listen");
  return p;
}

void Processor::prepareToPlay(double sr, int) {
  engine_.prepare(sr);
  engine_.set(params());
  setLatencySamples(engine_.latency());
}

void Processor::processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer&) {
  juce::ScopedNoDenormals nd;
  auto main = getBusBuffer(buffer, true, 0);
  const int nch = std::min(2, main.getNumChannels()), n = buffer.getNumSamples();
  if (n == 0 || nch == 0) return;
  meter_in(main, nch);
  engine_.set(params());
  if (engine_.latency() != getLatencySamples()) setLatencySamples(engine_.latency());
  float* ch[2] = {main.getWritePointer(0), nch > 1 ? main.getWritePointer(1) : nullptr};
  gr.push(engine_.process(ch, nch, n));
  meter_out(main, nch);
}

// ---------- editor ----------
class Editor : public FxEditor {
 public:
  explicit Editor(Processor& p)
      : FxEditor(p, "JKSH DeEss", "de-esser  ·  split or wideband", juce::Colour(0xffb48cff), 900, 500),
        p_(p),
        freq_(knob("freq", "Frequency")), thr_(knob("threshold", "Threshold")), range_(knob("range", "Range")),
        rel_(knob("release", "Release")), la_(knob("lookahead", "Lookahead")), link_(knob("link", "Link")),
        mode_(choice("mode", "Mode")), detect_(choice("detect", "Detection")),
        relative_(toggle("relative", "Relative")), listen_(toggle("listen", "Listen")),
        in_(meter()), grm_(meter(MeterBar::Reduction)), out_(meter()) {
    history_.assign(240, 0.0f);
    layout_content();
  }

 protected:
  void layout_content() override {
    hist_ = {16, 66, 700, 260};
    meters_ = {728, 66, 156, 260};
    main_ = {16, 338, 868, 150};
    listen_.setBounds(hist_.getRight() - 110, hist_.getY() + 8, 100, 26);
    auto r = main_.reduced(10, 0).withTrimmedTop(24).withTrimmedBottom(8);
    auto right = r.removeFromRight(260);
    row(r, {&freq_, &thr_, &range_, &rel_, &la_, &link_});
    auto top = right.removeFromTop(right.getHeight() / 2 + 6);
    row(top, {&mode_, &detect_});
    row(right.withSizeKeepingCentre(right.getWidth(), 28), {&relative_});
    auto m = meters_.reduced(30, 0).withTrimmedTop(34).withTrimmedBottom(28);
    const int w = 14, gap = (m.getWidth() - 3 * w) / 2;
    in_.setBounds(m.getX(), m.getY(), w, m.getHeight());
    grm_.setBounds(m.getX() + w + gap, m.getY(), w, m.getHeight());
    out_.setBounds(m.getRight() - w, m.getY(), w, m.getHeight());
  }
  void paint_content(juce::Graphics& g) override {
    using namespace colours;
    section(g, hist_, "REDUCTION");
    section(g, meters_, "");
    section(g, main_, "DE-ESSER");
    g.setColour(dim);
    g.setFont(juce::FontOptions(11.0f));
    const int mx = meters_.getX() + 30, mw = meters_.getWidth() - 60;
    g.drawText("IN", mx - 6, meters_.getBottom() - 24, 26, 14, juce::Justification::centred);
    g.drawText("GR", mx + mw / 2 - 13, meters_.getBottom() - 24, 26, 14, juce::Justification::centred);
    g.drawText("OUT", mx + mw - 20, meters_.getBottom() - 24, 26, 14, juce::Justification::centred);
    g.setColour(text);
    g.setFont(juce::FontOptions(13.0f));
    g.drawText(juce::String(gr_now_, 1) + " dB", meters_.getX(), meters_.getY() + 10, meters_.getWidth(), 16,
               juce::Justification::centred);
    // reduction over the last 8 seconds, from the top; the range as a dashed limit
    const auto h = hist_.reduced(14).withTrimmedTop(32).toFloat();
    const float scale = 24;
    g.setFont(juce::FontOptions(11.0f));
    for (int d = 6; d < 24; d += 6) {
      const float y = h.getY() + h.getHeight() * float(d) / scale;
      g.setColour(grid);
      g.drawLine(h.getX(), y, h.getRight(), y);
      g.setColour(dim);
      g.drawText("-" + juce::String(d) + " dB", int(h.getRight()) - 44, int(y) - 14, 42, 12, juce::Justification::right);
    }
    const float ry = h.getY() + h.getHeight() * juce::jlimit(0.0f, 1.0f, p_.value("range") / scale);
    juce::Path lim;
    lim.startNewSubPath(h.getX(), ry); lim.lineTo(h.getRight(), ry);
    juce::Path dashed;
    const float dash[] = {6, 5};
    juce::PathStrokeType(1.2f).createDashedStroke(dashed, lim, dash, 2);
    g.setColour(look_.accent.withAlpha(0.6f));
    g.fillPath(dashed);
    g.drawText("range", int(h.getX()) + 4, int(ry) + 2, 60, 12, juce::Justification::left);
    const int N = int(history_.size());
    juce::Path grp;
    grp.startNewSubPath(h.getX(), h.getY());
    for (int i = 0; i < N; ++i) {
      const float x = h.getX() + h.getWidth() * float(i) / float(N - 1);
      grp.lineTo(x, h.getY() + h.getHeight() * juce::jlimit(0.0f, 1.0f, -history_[size_t((pos_ + i) % N)] / scale));
    }
    grp.lineTo(h.getRight(), h.getY()); grp.closeSubPath();
    g.setColour(look_.accent.withAlpha(0.35f));
    g.fillPath(grp);
    g.setColour(look_.accent);
    g.strokePath(grp, juce::PathStrokeType(1.5f));
    if (p_.on("listen")) {
      g.setColour(look_.accent);
      g.setFont(juce::FontOptions(12.0f, juce::Font::bold));
      g.drawText("LISTENING TO THE DETECTOR", hist_.reduced(16, 10), juce::Justification::topLeft);
    }
  }
  void tick() override {
    const float g = p_.gr.take();
    in_.set(float(gain_to_db(std::max(p_.in_peak[0].take(), p_.in_peak[1].take()))));
    out_.set(float(gain_to_db(std::max(p_.out_peak[0].take(), p_.out_peak[1].take()))));
    grm_.set(g);
    gr_now_ = g;
    history_[size_t(pos_)] = g;
    pos_ = (pos_ + 1) % int(history_.size());
    refresh(hist_);
    refresh(meters_.withHeight(34));
  }

 private:
  Processor& p_;
  Knob &freq_, &thr_, &range_, &rel_, &la_, &link_;
  Choice &mode_, &detect_;
  Toggle &relative_, &listen_;
  MeterBar &in_, &grm_, &out_;
  juce::Rectangle<int> hist_, meters_, main_;
  std::vector<float> history_;
  int pos_ = 0;
  float gr_now_ = 0;
};

juce::AudioProcessorEditor* Processor::createEditor() { return new Editor(*this); }

}  // namespace jksh::des
