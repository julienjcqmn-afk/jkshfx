#include "Limit.h"

namespace jksh::lim {

using namespace jfx;

static Layout layout() {
  Layout l;
  add_float(l, "input", "Input gain", {0, 30, 0}, 0, "dB");
  add_float(l, "ceiling", "Ceiling", {-12, 0, 0}, -1, "dB", 1);
  add_float(l, "release", "Release", {1, 1000, 80}, 80, "ms", 0);
  add_bool(l, "auto_release", "Auto release", true);
  add_float(l, "lookahead", "Lookahead", {0.2, 10, 2}, 1.5, "ms", 1);
  add_bool(l, "true_peak", "True peak", true);
  add_float(l, "link", "Stereo link", {0, 100, 0}, 100, "%", 0);
  return l;
}

Processor::Processor() : FxProcessor({"JKSH Limit"}, layout()) {}

limiter::Params Processor::params() const {
  limiter::Params p;
  p.input_db = value("input");
  p.ceiling_db = value("ceiling");
  p.release_ms = value("release");
  p.auto_release = on("auto_release");
  p.lookahead_ms = value("lookahead");
  p.true_peak = on("true_peak");
  p.link = value("link") / 100.0;
  return p;
}

void Processor::prepareToPlay(double sr, int) {
  engine_.prepare(sr);
  engine_.set(params());
  loud_.prepare(sr);
  tp_meter_.reset();
  tp_max_ = 0;
  setLatencySamples(engine_.latency());
}

void Processor::processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer&) {
  juce::ScopedNoDenormals nd;
  const int nch = std::min(2, main_out()), n = buffer.getNumSamples();
  if (n == 0 || nch <= 0) return;
  for (int c = main_in(); c < nch; ++c) buffer.copyFrom(c, 0, buffer, 0, 0, n);
  meter_in(buffer, nch);
  engine_.set(params());
  if (engine_.latency() != getLatencySamples()) setLatencySamples(engine_.latency());
  float* ch[2] = {buffer.getWritePointer(0), nch > 1 ? buffer.getWritePointer(1) : nullptr};
  gr.push(engine_.process(ch, nch, n));
  meter_out(buffer, nch);
  // loudness and true peak of what comes out
  if (reset_loudness.exchange(false)) { loud_.reset(); tp_max_ = 0; tp_meter_.reset(); }
  const float* rc[2] = {ch[0], ch[1]};
  loud_.process(rc, nch, n);
  for (int c = 0; c < nch; ++c)
    for (int i = 0; i < n; ++i) tp_max_ = std::max(tp_max_, tp_meter_.push(ch[c][i], c, true));
  momentary = float(loud_.momentary());
  short_term = float(loud_.short_term());
  integrated = float(loud_.integrated());
  max_tp = float(gain_to_db(tp_max_));
}

// ---------- editor ----------
class Editor : public FxEditor {
 public:
  explicit Editor(Processor& p)
      : FxEditor(p, "JKSH Limit", "limiter  ·  true peak  ·  loudness", juce::Colour(0xffff5c6c), 900, 470),
        p_(p),
        input_(knob("input", "Input gain")),
        ceiling_(knob("ceiling", "Ceiling")),
        release_(knob("release", "Release")),
        la_(knob("lookahead", "Lookahead")),
        link_(knob("link", "Link")),
        auto_(toggle("auto_release", "Auto release")),
        tp_(toggle("true_peak", "True peak")),
        in_l_(meter()), in_r_(meter()), grm_(meter(MeterBar::Reduction)), out_l_(meter()), out_r_(meter()) {
    reset_.setButtonText("Reset");
    reset_.onClick = [this] { p_.reset_loudness = true; };
    add(reset_);
    hist_in_.assign(300, -100.0f); hist_out_.assign(300, -100.0f); hist_gr_.assign(300, 0.0f);
    layout_content();
  }

 protected:
  void layout_content() override {
    wave_ = {16, 70, 560, 250};
    loud_ = {588, 70, 200, 250};
    meters_ = {800, 70, 84, 386};
    knobs_ = {16, 332, 772, 124};
    reset_.setBounds(loud_.getX() + 14, loud_.getBottom() - 40, loud_.getWidth() - 28, 26);
    auto r = knobs_.reduced(12, 0).withTrimmedTop(22).withTrimmedBottom(4);
    auto t = r.removeFromRight(150);
    row(r, {&input_, &ceiling_, &release_, &la_, &link_});
    auto_.setBounds(t.removeFromTop(t.getHeight() / 2).withSizeKeepingCentre(140, 28));
    tp_.setBounds(t.withSizeKeepingCentre(140, 28));
    auto m = meters_.reduced(8, 0).withTrimmedTop(30).withTrimmedBottom(26);
    const int w = 10;
    in_l_.setBounds(m.getX(), m.getY(), w, m.getHeight());
    in_r_.setBounds(m.getX() + w + 2, m.getY(), w, m.getHeight());
    grm_.setBounds(m.getCentreX() - 5, m.getY(), w, m.getHeight());
    out_l_.setBounds(m.getRight() - 2 * w - 2, m.getY(), w, m.getHeight());
    out_r_.setBounds(m.getRight() - w, m.getY(), w, m.getHeight());
  }
  void paint_content(juce::Graphics& g) override {
    using namespace colours;
    section(g, wave_, "LEVELS");
    section(g, loud_, "LOUDNESS");
    section(g, meters_, "");
    section(g, knobs_, "LIMITER");
    g.setColour(dim);
    g.setFont(juce::FontOptions(11.0f));
    g.drawText("IN", meters_.getX() + 6, meters_.getBottom() - 22, 24, 14, juce::Justification::centred);
    g.drawText("GR", meters_.getCentreX() - 12, meters_.getBottom() - 22, 24, 14, juce::Justification::centred);
    g.drawText("OUT", meters_.getRight() - 30, meters_.getBottom() - 22, 26, 14, juce::Justification::centred);
    g.drawText(juce::String(gr_now_, 1) + " dB", meters_.getX(), meters_.getY() + 8, meters_.getWidth(), 14,
               juce::Justification::centred);
    // scrolling levels: input (dim), output (accent), gain reduction (from the top), 10 s
    const auto h = wave_.reduced(14).withTrimmedTop(16).toFloat();
    const float ceil_db = p_.value("ceiling");
    auto y_of = [&](float db) { return h.getBottom() - h.getHeight() * juce::jlimit(0.0f, 1.0f, (db + 36) / 36); };
    g.setColour(grid);
    for (int d = -30; d < 0; d += 6) g.drawLine(h.getX(), y_of(float(d)), h.getRight(), y_of(float(d)));
    const int N = int(hist_in_.size());
    auto fill = [&](const std::vector<float>& v, juce::Colour col) {
      juce::Path p;
      p.startNewSubPath(h.getX(), h.getBottom());
      for (int i = 0; i < N; ++i)
        p.lineTo(h.getX() + h.getWidth() * float(i) / float(N - 1), y_of(v[size_t((pos_ + i) % N)]));
      p.lineTo(h.getRight(), h.getBottom());
      p.closeSubPath();
      g.setColour(col);
      g.fillPath(p);
    };
    fill(hist_in_, track.brighter(0.15f));
    fill(hist_out_, look_.accent.withAlpha(0.55f));
    juce::Path grp;
    grp.startNewSubPath(h.getX(), h.getY());
    for (int i = 0; i < N; ++i)
      grp.lineTo(h.getX() + h.getWidth() * float(i) / float(N - 1), h.getY() + h.getHeight() * juce::jlimit(0.0f, 1.0f, -hist_gr_[size_t((pos_ + i) % N)] / 36));
    g.setColour(text.withAlpha(0.85f));
    g.strokePath(grp, juce::PathStrokeType(1.5f));
    g.setColour(look_.accent);
    g.drawLine(h.getX(), y_of(ceil_db), h.getRight(), y_of(ceil_db), 1.5f);
    g.setColour(dim);
    g.drawText("ceiling " + juce::String(ceil_db, 1) + " dB", int(h.getX()) + 4, int(y_of(ceil_db)) + 3, 160, 14,
               juce::Justification::left);
    // loudness numbers
    auto lu = [](float v) { return v <= -99 ? juce::String("--") : juce::String(v, 1); };
    struct Row { const char* name; juce::String value; const char* unit; };
    const Row rows[] = {{"Momentary", lu(p_.momentary.load()), "LUFS"},
                        {"Short-term", lu(p_.short_term.load()), "LUFS"},
                        {"Integrated", lu(p_.integrated.load()), "LUFS"},
                        {"True peak max", lu(p_.max_tp.load()), "dBTP"}};
    int y = loud_.getY() + 30;
    for (const auto& r : rows) {
      g.setColour(dim);
      g.setFont(juce::FontOptions(12.0f));
      g.drawText(r.name, loud_.getX() + 14, y, 120, 14, juce::Justification::left);
      g.setColour(text);
      g.setFont(juce::FontOptions(22.0f, juce::Font::bold));
      g.drawText(r.value, loud_.getX() + 14, y + 14, 110, 26, juce::Justification::left);
      g.setColour(dim);
      g.setFont(juce::FontOptions(12.0f));
      g.drawText(r.unit, loud_.getX() + 120, y + 22, 60, 14, juce::Justification::left);
      y += 46;
    }
  }
  void tick() override {
    const float il = p_.in_peak[0].take(), ir = p_.in_peak[1].take();
    const float ol = p_.out_peak[0].take(), orr = p_.out_peak[1].take();
    const float g = p_.gr.take();
    in_l_.set(float(gain_to_db(il))); in_r_.set(float(gain_to_db(ir)));
    out_l_.set(float(gain_to_db(ol))); out_r_.set(float(gain_to_db(orr)));
    grm_.set(g);
    gr_now_ = g;
    hist_in_[size_t(pos_)] = float(gain_to_db(std::max(il, ir)) + p_.value("input"));
    hist_out_[size_t(pos_)] = float(gain_to_db(std::max(ol, orr)));
    hist_gr_[size_t(pos_)] = g;
    pos_ = (pos_ + 1) % int(hist_in_.size());
    refresh(wave_);
    refresh(loud_);
    refresh(meters_.withHeight(30));
  }

 private:
  Processor& p_;
  Knob &input_, &ceiling_, &release_, &la_, &link_;
  Toggle &auto_, &tp_;
  MeterBar &in_l_, &in_r_, &grm_, &out_l_, &out_r_;
  juce::TextButton reset_;
  juce::Rectangle<int> wave_, loud_, meters_, knobs_;
  std::vector<float> hist_in_, hist_out_, hist_gr_;
  int pos_ = 0;
  float gr_now_ = 0;
};

juce::AudioProcessorEditor* Processor::createEditor() { return new Editor(*this); }

}  // namespace jksh::lim
