#include "Echo.h"

namespace jksh::ech {

using namespace jfx;

static juce::StringArray note_names() {
  juce::StringArray s;
  for (const auto& n : echo::kNotes) s.add(n.name);
  return s;
}

static Layout layout() {
  Layout l;
  add_bool(l, "sync", "Tempo sync", true);
  add_float(l, "time", "Time", {1, 2500, 300}, 375, "ms", 0);
  add_choice(l, "note", "Note", note_names(), 10);  // 1/8 dotted
  add_float(l, "feedback", "Feedback", {0, 110, 0}, 35, "%", 0);
  add_float(l, "mix", "Mix", {0, 100, 0}, 30, "%", 0);
  add_float(l, "low_cut", "Low cut", {20, 1000, 150}, 150, "Hz", 0,
            [](float v) { return v <= 20.5f ? juce::String("Off") : format_value(v, "Hz", 0); });
  add_float(l, "high_cut", "High cut", {1000, 20000, 5000}, 6000, "Hz", 0,
            [](float v) { return v >= 19950 ? juce::String("Off") : format_value(v, "Hz", 0); });
  add_float(l, "drive", "Tape drive", {0, 100, 0}, 20, "%", 0);
  add_float(l, "wow", "Wow", {0, 100, 0}, 15, "%", 0);
  add_float(l, "flutter", "Flutter", {0, 100, 0}, 10, "%", 0);
  add_bool(l, "ping_pong", "Ping-pong", false);
  add_float(l, "width", "Width", {0, 100, 0}, 100, "%", 0);
  add_float(l, "duck", "Ducking", {0, 100, 0}, 0, "%", 0);
  add_float(l, "offset", "Stereo offset", {-50, 50, 0}, 0, "ms", 1);
  return l;
}

Processor::Processor() : FxProcessor({"JKSH Echo", true, false, 3.0}, layout()) {}

echo::Params Processor::params(double bpm) const {
  echo::Params p;
  const int note = std::clamp(index("note"), 0, echo::kNumNotes - 1);
  p.time_ms = on("sync") ? std::min(echo::Engine::kMaxMs, 60000.0 / std::max(20.0, bpm) * echo::kNotes[note].beats)
                         : value("time");
  p.feedback = value("feedback") / 100.0;
  p.mix = value("mix") / 100.0;
  p.low_cut = value("low_cut");
  p.high_cut = value("high_cut") >= 19950 ? 22000 : value("high_cut");
  p.drive = value("drive") / 100.0;
  p.wow = value("wow") / 100.0;
  p.flutter = value("flutter") / 100.0;
  p.ping_pong = on("ping_pong");
  p.width = value("width") / 100.0;
  p.duck = value("duck") / 100.0;
  p.offset_ms = value("offset");
  return p;
}

void Processor::prepareToPlay(double sr, int) {
  engine_.prepare(sr);
  engine_.set(params(bpm_));
}

void Processor::processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer&) {
  juce::ScopedNoDenormals nd;
  const int nch = std::min(2, main_out()), n = buffer.getNumSamples();
  if (n == 0 || nch <= 0) return;
  for (int c = main_in(); c < nch; ++c) buffer.copyFrom(c, 0, buffer, 0, 0, n);  // mono in, stereo out
  meter_in(buffer, nch);
  if (auto* ph = getPlayHead())
    if (auto pos = ph->getPosition())
      if (auto bpm = pos->getBpm())
        if (*bpm > 1) bpm_ = *bpm;
  const auto p = params(bpm_);
  engine_.set(p);
  time_now = float(p.time_ms);
  bpm_now = float(bpm_);
  float* ch[2] = {buffer.getWritePointer(0), nch > 1 ? buffer.getWritePointer(1) : nullptr};
  engine_.process(ch, nch, n);
  meter_out(buffer, nch);
}

// ---------- editor ----------
class Editor : public FxEditor {
 public:
  explicit Editor(Processor& p)
      : FxEditor(p, "JKSH Echo", "tape delay  ·  sync · wow & flutter · ping-pong", juce::Colour(0xff6fe39a), 940, 470),
        p_(p),
        sync_(toggle("sync", "Sync")),
        note_(choice("note", "Note")),
        time_(knob("time", "Time")),
        fb_(knob("feedback", "Feedback")),
        mix_(knob("mix", "Mix")),
        lc_(knob("low_cut", "Low cut")),
        hc_(knob("high_cut", "High cut")),
        drive_(knob("drive", "Tape drive")),
        wow_(knob("wow", "Wow")),
        flutter_(knob("flutter", "Flutter")),
        width_(knob("width", "Width")),
        duck_(knob("duck", "Ducking")),
        offset_(knob("offset", "Offset")),
        pp_(toggle("ping_pong", "Ping-pong")),
        in_(meter()), out_(meter()) {
    layout_content();
  }

 protected:
  void layout_content() override {
    taps_ = {16, 70, 590, 210};
    timebox_ = {618, 70, 210, 210};
    meters_ = {840, 70, 84, 386};
    tone_ = {16, 292, 400, 164};
    space_ = {428, 292, 400, 164};
    auto t = timebox_.reduced(14).withTrimmedTop(74);
    sync_.setBounds(t.removeFromTop(28));
    t.removeFromTop(4);
    const bool sync = p_.on("sync");
    auto rest = t;
    note_.setBounds(rest.withSizeKeepingCentre(rest.getWidth(), 48).withY(rest.getY()));
    time_.setBounds(rest.withSizeKeepingCentre(100, rest.getHeight()));
    note_.setVisible(sync);
    time_.setVisible(!sync);
    auto a = tone_.reduced(10, 0).withTrimmedTop(24).withTrimmedBottom(6);
    auto a1 = a.removeFromTop(a.getHeight());
    row(a1, {&fb_, &lc_, &hc_, &drive_});
    auto b = space_.reduced(10, 0).withTrimmedTop(24).withTrimmedBottom(6);
    auto pp = b.removeFromRight(118);
    row(b, {&mix_, &width_, &duck_, &offset_});
    wow_.setVisible(true); flutter_.setVisible(true);
    pp_.setBounds(pp.withSizeKeepingCentre(118, 28));
    auto m = meters_.reduced(14, 0).withTrimmedTop(30).withTrimmedBottom(26);
    in_.setBounds(m.getX(), m.getY(), 14, m.getHeight());
    out_.setBounds(m.getRight() - 14, m.getY(), 14, m.getHeight());
    // wow and flutter sit in the timeline panel's corner
    wow_.setBounds(taps_.getRight() - 176, taps_.getY() + 6, 82, 92);
    flutter_.setBounds(taps_.getRight() - 90, taps_.getY() + 6, 82, 92);
  }
  void paint_content(juce::Graphics& g) override {
    using namespace colours;
    section(g, taps_, "REPEATS");
    section(g, timebox_, "TIME");
    section(g, meters_, "");
    section(g, tone_, "TAPE");
    section(g, space_, "SPACE");
    g.setColour(dim);
    g.setFont(juce::FontOptions(11.0f));
    g.drawText("IN", meters_.getX() + 8, meters_.getBottom() - 22, 26, 14, juce::Justification::centred);
    g.drawText("OUT", meters_.getRight() - 34, meters_.getBottom() - 22, 26, 14, juce::Justification::centred);
    // the delay time in use
    const float ms = p_.time_now.load();
    g.setColour(text);
    g.setFont(juce::FontOptions(30.0f, juce::Font::bold));
    g.drawText(ms >= 1000 ? juce::String(ms / 1000, 2) + " s" : juce::String(juce::roundToInt(ms)) + " ms",
               timebox_.getX(), timebox_.getY() + 26, timebox_.getWidth(), 34, juce::Justification::centred);
    g.setColour(dim);
    g.setFont(juce::FontOptions(12.0f));
    if (p_.on("sync"))
      g.drawText(juce::String(p_.bpm_now.load(), 1) + " BPM", timebox_.getX(), timebox_.getY() + 58, timebox_.getWidth(), 14,
                 juce::Justification::centred);
    // repeats on a timeline: height = loudness, colour fades with darker tone; ping-pong alternates up / down
    const auto h = taps_.reduced(16).withTrimmedTop(96).toFloat();
    const float mid = h.getCentreY();
    const bool pp = p_.on("ping_pong");
    const double fb = p_.value("feedback") / 100.0, span = std::max(ms * 8.0, 400.0);
    g.setColour(grid);
    g.drawLine(h.getX(), mid, h.getRight(), mid);
    g.setColour(text);
    g.fillRect(h.getX(), h.getY(), 3.0f, h.getHeight());  // the dry hit
    double amp = 1;
    for (int k = 1; k < 64; ++k) {
      const double t = k * ms;
      if (t > span) break;
      if (k > 1) amp *= std::min(1.0, fb);
      if (amp < 0.01) break;
      const float x = h.getX() + float(t / span) * h.getWidth();
      const float len = float(amp) * h.getHeight() / 2;
      const float bright = float(std::pow(0.82, k - 1));
      g.setColour(look_.accent.withMultipliedBrightness(0.45f + 0.55f * bright));
      if (!pp) g.fillRect(x - 2, mid - len, 4.0f, 2 * len);
      else if (k % 2) g.fillRect(x - 2, mid - len, 4.0f, len);  // left
      else g.fillRect(x - 2, mid, 4.0f, len);                    // right
    }
    if (pp) {
      g.setColour(dim);
      g.drawText("L", int(h.getX()) - 12, int(h.getY()), 10, 12, juce::Justification::left);
      g.drawText("R", int(h.getX()) - 12, int(h.getBottom()) - 12, 10, 12, juce::Justification::left);
    }
  }
  void tick() override {
    in_.set(float(gain_to_db(std::max(p_.in_peak[0].take(), p_.in_peak[1].take()))));
    out_.set(float(gain_to_db(std::max(p_.out_peak[0].take(), p_.out_peak[1].take()))));
    const bool sync = p_.on("sync");
    if (sync != note_.isVisible()) layout_content();
    refresh(taps_);
    refresh(timebox_.withHeight(76));
  }

 private:
  Processor& p_;
  Toggle& sync_;
  Choice& note_;
  Knob &time_, &fb_, &mix_, &lc_, &hc_, &drive_, &wow_, &flutter_, &width_, &duck_, &offset_;
  Toggle& pp_;
  MeterBar &in_, &out_;
  juce::Rectangle<int> taps_, timebox_, meters_, tone_, space_;
};

juce::AudioProcessorEditor* Processor::createEditor() { return new Editor(*this); }

}  // namespace jksh::ech
