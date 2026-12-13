#include "Eq.h"

namespace jksh::eqp {

using namespace jfx;

static const juce::StringArray kTypeNames{"Bell", "Low shelf", "High shelf", "Low cut", "High cut", "Notch", "Band pass", "Tilt", "All pass"};
static const juce::StringArray kPlaceNames{"Stereo", "Left", "Right", "Mid", "Side"};
static juce::StringArray slope_names() {
  juce::StringArray s;
  for (int v : eq::kSlopes) s.add(v == 192 ? juce::String("Brickwall") : juce::String(v) + " dB/oct");
  return s;
}
static const juce::Colour kBandColours[] = {
    juce::Colour(0xff46c2ff), juce::Colour(0xffffb347), juce::Colour(0xff6fe39a), juce::Colour(0xffff6f91),
    juce::Colour(0xffb48cff), juce::Colour(0xfff9e04b), juce::Colour(0xff4be0d0), juce::Colour(0xffff8a5c)};

juce::String band_id(int band, const char* what) { return "b" + juce::String(band + 1) + "_" + what; }

static Layout layout() {
  Layout l;
  for (int b = 0; b < eq::kBands; ++b) {
    const juce::String n = "Band " + juce::String(b + 1) + " ";
    const double f = 30 * std::pow(16000.0 / 30, b / double(eq::kBands - 1));
    add_bool(l, band_id(b, "on"), n + "on", false);
    add_choice(l, band_id(b, "type"), n + "shape", kTypeNames, eq::Bell);
    add_float(l, band_id(b, "freq"), n + "frequency", {10, 22000, 800}, f, "Hz", 0,
              [](float v) { return format_value(v, "Hz", v < 100 ? 1 : 0); });
    add_float(l, band_id(b, "gain"), n + "gain", {-30, 30, 0}, 0, "dB", 1);
    add_float(l, band_id(b, "q"), n + "Q", {0.025, 40, 1}, 1, "", 2);
    add_choice(l, band_id(b, "slope"), n + "slope", slope_names(), 1);
    add_choice(l, band_id(b, "place"), n + "channels", kPlaceNames, eq::Stereo);
    // dynamics (added in 0.2; new IDs only)
    add_bool(l, band_id(b, "dyn"), n + "dynamic", false);
    add_bool(l, band_id(b, "spec"), n + "spectral", false);
    add_choice(l, band_id(b, "src"), n + "listens to", {"Track", "Sidechain"}, 0);
    add_float(l, band_id(b, "range"), n + "range", {-30, 30, 0}, -6, "dB", 1);
    add_float(l, band_id(b, "thr"), n + "threshold", {-80, 0, -30}, -30, "dB", 1);
    add_float(l, band_id(b, "att"), n + "attack", {0.1, 200, 10}, 10, "ms", 1);
    add_float(l, band_id(b, "rel"), n + "release", {5, 2000, 150}, 120, "ms", 0);
  }
  add_float(l, "output", "Output", {-24, 24, 0}, 0, "dB");
  add_float(l, "scale", "Gain scale", {0, 200, 100}, 100, "%", 0);
  add_bool(l, "autogain", "Auto gain", false);
  add_bool(l, "piano", "Piano keys", false);
  add_choice(l, "phase", "Phase", {"Zero latency", "Linear phase", "Linear phase HQ"}, 0);
  add_choice(l, "analyzer", "Analyzer", {"Off", "After", "Before + after"}, 1);
  add_choice(l, "range", "Range", {"6 dB", "12 dB", "24 dB", "30 dB"}, 1);
  return l;
}

Processor::Processor() : FxProcessor({"JKSH EQ", false, true}, layout()) {
  const char* names[] = {"on", "type", "freq", "gain", "q", "slope", "place", "dyn", "spec", "src", "range", "thr", "att", "rel"};
  for (int b = 0; b < eq::kBands; ++b)
    for (size_t k = 0; k < kRaw; ++k) raw_[size_t(b)][k] = apvts.getRawParameterValue(band_id(b, names[k]));
  scale_ = apvts.getRawParameterValue("scale");
  startTimer(200);
}

void Processor::timerCallback() {
  if (index("phase") > 0) engine_.start_linear();
}

// read straight from the parameters (no lookups by name: this runs on the audio thread every block)
eq::BandParams Processor::band(int i) const {
  const auto& r = raw_[size_t(i)];
  eq::BandParams b;
  b.on = r[0]->load() > 0.5f;
  b.type = int(std::lround(r[1]->load()));
  b.freq = r[2]->load();
  const float scale = scale_->load() * 0.01f;  // gain scale: all gains (and dynamic ranges) at once
  b.gain = r[3]->load() * scale;
  b.q = r[4]->load();
  b.slope = int(std::lround(r[5]->load()));
  b.place = int(std::lround(r[6]->load()));
  b.dyn = r[7]->load() > 0.5f;
  b.spec = r[8]->load() > 0.5f;
  b.sidechain = r[9]->load() > 0.5f;
  b.range = r[10]->load() * scale;
  b.thr = r[11]->load();
  b.att = r[12]->load();
  b.rel = r[13]->load();
  return b;
}

void Processor::prepareToPlay(double sr, int) {
  rate_ = sr;
  engine_.prepare(sr);
  for (int b = 0; b < eq::kBands; ++b) engine_.set_band(b, band(b));
  engine_.set_output_db(value("output"));
  engine_.set_phase_mode(index("phase"));
  if (index("phase") > 0) engine_.start_linear();
  engine_.settle();
  setLatencySamples(engine_.latency());
}

void Processor::processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer&) {
  juce::ScopedNoDenormals nd;
  auto main = getBusBuffer(buffer, true, 0);
  const int nch = std::min(2, main.getNumChannels()), n = buffer.getNumSamples();
  if (n == 0 || nch <= 0) return;
  meter_in(main, nch);
  float* ch[2] = {main.getWritePointer(0), nch > 1 ? main.getWritePointer(1) : nullptr};
  if (index("analyzer") == 2 || matching.load(std::memory_order_relaxed)) pre.push(ch[0], ch[1], n);
  for (int b = 0; b < eq::kBands; ++b) engine_.set_band(b, band(b));
  engine_.set_output_db(value("output"));
  engine_.set_auto_gain(on("autogain"));
  engine_.set_phase_mode(index("phase"));
  engine_.set_listen(listen.load(std::memory_order_relaxed));
  const float* side[2] = {nullptr, nullptr};
  int sch = 0;
  if (getBusCount(true) > 1 && getBus(true, 1)->isEnabled()) {
    auto sc = getBusBuffer(buffer, true, 1);
    sch = std::min(2, sc.getNumChannels());
    for (int c = 0; c < sch; ++c) side[c] = sc.getReadPointer(c);
    if (sch > 0 && matching.load(std::memory_order_relaxed)) this->sc.push(side[0], sch > 1 ? side[1] : nullptr, n);
  }
  engine_.process(ch, nch, n, sch ? side : nullptr, sch);
  if (engine_.latency() != getLatencySamples()) setLatencySamples(engine_.latency());
  for (int b = 0; b < eq::kBands; ++b) moved[size_t(b)].store(float(engine_.moved_db(b)), std::memory_order_relaxed);
  auto_db.store(float(engine_.auto_gain_db()), std::memory_order_relaxed);
  if (index("analyzer") >= 1) post.push(ch[0], ch[1], n);
  meter_out(main, nch);
}

// ---------- the curve display ----------
class Display : public juce::Component {
 public:
  Display(Processor& p, Look& look, std::function<void(int)> on_select) : p_(p), look_(look), on_select_(std::move(on_select)) {
    fft_ = std::make_unique<juce::dsp::FFT>(kOrder);
    window_.resize(kFft);
    for (int i = 0; i < kFft; ++i) window_[size_t(i)] = float(0.5 - 0.5 * std::cos(2 * kPi * i / (kFft - 1)));
    work_.resize(kFft * 2);
    spec_post_.assign(kPoints, -120.0f);
    spec_pre_.assign(kPoints, -120.0f);
    match_.setTooltip("EQ match: send the reference track to JKSH EQ's sidechain, play both, then Apply");
    match_.onClick = [this] { if (learning_) match_apply(); else match_start(); };
    cancel_.onClick = [this] { match_stop(); };
    addAndMakeVisible(match_);
    addChildComponent(cancel_);
    match_buttons();
  }
  ~Display() override { p_.matching.store(false); }
  void resized() override {
    plot_ = getLocalBounds().toFloat().reduced(34, 14).withTrimmedBottom(10);
    match_.setBounds(int(plot_.getRight()) - 116, int(plot_.getY()) + 6, 110, 24);
    cancel_.setBounds(match_.getX() - 76, match_.getY(), 70, 24);
  }
  int selected() const { return selected_; }
  void select(int b) {
    if (b == selected_) return;
    selected_ = b;
    on_select_(b);
    repaint();
  }
  void update_spectrum() {
    match_tick();
    if (note_ticks_ > 0) --note_ticks_;
    const int mode = p_.index("analyzer");
    if (mode >= 1) analyse(p_.post, spec_post_);
    if (mode == 2) analyse(p_.pre, spec_pre_);
    repaint();
  }

  void paint(juce::Graphics& g) override {
    using namespace colours;
    const auto r = getLocalBounds().toFloat();
    g.setColour(panel);
    g.fillRoundedRectangle(r, 8);
    const double range = range_db();
    // grid
    g.setFont(juce::FontOptions(11.0f));
    for (double f : {20.0, 50.0, 100.0, 200.0, 500.0, 1000.0, 2000.0, 5000.0, 10000.0, 20000.0}) {
      const float x = x_of(f);
      g.setColour(grid);
      g.drawLine(x, plot_.getY(), x, plot_.getBottom());
      g.setColour(dim);
      g.drawText(f >= 1000 ? juce::String(int(f / 1000)) + "k" : juce::String(int(f)), int(x) - 20, int(plot_.getBottom()) + 2,
                 40, 12, juce::Justification::centred);
    }
    const double step = range <= 6 ? 2 : range <= 12 ? 3 : 6;
    for (double d = -range; d <= range + 1e-9; d += step) {
      const float y = y_of(d);
      g.setColour(d == 0 ? track.brighter(0.25f) : grid);
      g.drawLine(plot_.getX(), y, plot_.getRight(), y);
      g.setColour(dim);
      g.drawText((d > 0 ? "+" : "") + juce::String(int(d)), int(plot_.getX()) - 32, int(y) - 6, 28, 12,
                 juce::Justification::right);
    }
    // spectrum (its own scale: 0 dB at the top, 78 dB down at the bottom); curves stay inside the graph
    juce::Graphics::ScopedSaveState clip(g);
    g.reduceClipRegion(plot_.toNearestInt().expanded(1));
    const int mode = p_.index("analyzer");
    auto draw_spec = [&](const std::vector<float>& s, juce::Colour fill, juce::Colour line) {
      juce::Path pth;
      pth.startNewSubPath(plot_.getX(), plot_.getBottom());
      for (int i = 0; i < kPoints; ++i) {
        const float x = plot_.getX() + plot_.getWidth() * float(i) / float(kPoints - 1);
        const float y = plot_.getY() + plot_.getHeight() * juce::jlimit(0.0f, 1.0f, -s[size_t(i)] / 78.0f);
        pth.lineTo(x, y);
      }
      pth.lineTo(plot_.getRight(), plot_.getBottom());
      pth.closeSubPath();
      g.setColour(fill);
      g.fillPath(pth);
      g.setColour(line);
      g.strokePath(pth, juce::PathStrokeType(1.0f));
    };
    if (mode == 2) draw_spec(spec_pre_, juce::Colours::transparentBlack, dim.withAlpha(0.45f));
    if (mode >= 1) draw_spec(spec_post_, look_.accent.withAlpha(0.08f), look_.accent.withAlpha(0.25f));
    if (p_.on("piano")) {  // piano keys along the bottom (C labels), to match bands to notes
      const float kh = 16, top = plot_.getBottom() - kh;
      for (int note = 15; note <= 136; ++note) {
        const double f = 440 * std::pow(2.0, (note - 69) / 12.0);
        const double lo = f * std::pow(2.0, -1 / 24.0), hi = f * std::pow(2.0, 1 / 24.0);
        if (hi < 20 || lo > 20000) continue;
        const float x0 = x_of(std::max(lo, 20.0)), x1 = x_of(std::min(hi, 20000.0));
        const int pc = note % 12;
        const bool black = pc == 1 || pc == 3 || pc == 6 || pc == 8 || pc == 10;
        g.setColour(black ? juce::Colour(0xff15181d) : juce::Colour(0xffc9ced6).withAlpha(0.55f));
        g.fillRect(x0, black ? top : top, std::max(0.6f, x1 - x0 - 0.4f), black ? kh * 0.62f : kh);
        if (pc == 0 && x1 - x0 > 1.2f) {
          g.setColour(colours::bg);
          g.setFont(juce::FontOptions(8.5f, juce::Font::bold));
          g.drawText("C" + juce::String(note / 12 - 1), int(x0) - 6, int(top + kh - 10), 18, 10, juce::Justification::centred);
        }
      }
    }
    // each band's own curve (faint), the selected one stronger, then the total
    const double sr = p_.rate();
    std::vector<double> total(size_t(kPoints), 0.0);
    for (int b = 0; b < eq::kBands; ++b) {
      const auto bp = p_.band(b);
      if (!bp.on) continue;
      eq::BandFilter bf;  // designed once, evaluated at every point
      bf.design(bp.type, bp.freq, bp.gain, bp.q, bp.slope, sr);
      // a dynamic band: also its curve as it is right now (the area between the two is what the dynamics do)
      const bool dyn = bp.dyn && eq::can_dyn(bp.type);
      const double moved = dyn ? double(p_.moved[size_t(b)].load(std::memory_order_relaxed)) : 0.0;
      eq::BandFilter live;
      if (dyn) live.design(bp.type, bp.freq, bp.gain + moved, bp.q, bp.slope, sr);
      juce::Path pth, area;
      for (int i = 0; i < kPoints; ++i) {
        const double f = f_of_point(i);
        const double db = gain_to_db(std::abs(bf.response(f, sr)));
        const double now = dyn ? gain_to_db(std::abs(live.response(f, sr))) : db;
        if (bp.place == eq::Stereo || bp.place == eq::Mid || bp.place == eq::Left || bp.place == eq::Right) total[size_t(i)] += now;
        const float x = plot_.getX() + plot_.getWidth() * float(i) / float(kPoints - 1), y = y_of(db);
        if (i == 0) pth.startNewSubPath(x, y); else pth.lineTo(x, y);
        if (dyn) { if (i == 0) area.startNewSubPath(x, y_of(now)); else area.lineTo(x, y_of(now)); }
      }
      const auto col = kBandColours[b % 8];
      if (dyn && std::abs(moved) > 0.05) {
        for (int i = kPoints - 1; i >= 0; --i)
          area.lineTo(plot_.getX() + plot_.getWidth() * float(i) / float(kPoints - 1),
                      y_of(gain_to_db(std::abs(bf.response(f_of_point(i), sr)))));
        area.closeSubPath();
        g.setColour(col.withAlpha(0.30f));
        g.fillPath(area);
      }
      g.setColour(col.withAlpha(b == selected_ ? 0.9f : 0.28f));
      g.strokePath(pth, juce::PathStrokeType(b == selected_ ? 1.6f : 1.0f));
    }
    juce::Path tot;
    for (int i = 0; i < kPoints; ++i) {
      const float x = plot_.getX() + plot_.getWidth() * float(i) / float(kPoints - 1), y = y_of(total[size_t(i)]);
      if (i == 0) tot.startNewSubPath(x, y); else tot.lineTo(x, y);
    }
    g.setColour(text);
    g.strokePath(tot, juce::PathStrokeType(2.4f));
    g.restoreState();
    g.saveState();  // nodes and readouts may sit on the edge of the graph
    g.reduceClipRegion(getLocalBounds());
    // nodes
    for (int b = 0; b < eq::kBands; ++b) {
      const auto bp = p_.band(b);
      if (!bp.on) continue;
      const auto c = node_pos(bp);
      const auto col = kBandColours[b % 8];
      const float rad = b == selected_ ? 9.0f : 7.5f;
      if (bp.dyn && eq::can_dyn(bp.type)) {  // dynamic: a line to where the range can take it, and a ring
        const float scale = bp.type == eq::Tilt ? 0.5f : 1.0f;
        const float ty = y_of((bp.gain + bp.range) * scale);
        g.setColour(col.withAlpha(0.7f));
        g.drawLine(c.x, c.y, c.x, ty, 1.5f);
        g.drawLine(c.x - 5, ty, c.x + 5, ty, 1.5f);
        g.drawEllipse(c.x - rad - 3.5f, c.y - rad - 3.5f, (rad + 3.5f) * 2, (rad + 3.5f) * 2, 1.5f);
        g.setFont(juce::FontOptions(10.0f, juce::Font::bold));
        g.drawText(bp.spec && eq::can_spec(bp.type) ? "SPEC" : "DYN", int(c.x) - 30, int(c.y) + 12, 60, 12, juce::Justification::centred);
      }
      g.setColour(col.withAlpha(b == hover_ || b == selected_ ? 1.0f : 0.85f));
      g.fillEllipse(c.x - rad, c.y - rad, rad * 2, rad * 2);
      if (p_.listen.load() == b) {  // being listened to: a pulsing outer ring
        g.setColour(colours::text.withAlpha(0.8f));
        g.drawEllipse(c.x - rad - 7, c.y - rad - 7, (rad + 7) * 2, (rad + 7) * 2, 1.2f);
      }
      g.setColour(bg);
      g.setFont(juce::FontOptions(10.5f, juce::Font::bold));
      g.drawText(juce::String(b + 1), int(c.x) - 10, int(c.y) - 6, 20, 12, juce::Justification::centred);
      if (bp.place != eq::Stereo) {
        g.setColour(col);
        g.setFont(juce::FontOptions(10.0f, juce::Font::bold));
        g.drawText(juce::String("SLRMS").substring(bp.place, bp.place + 1), int(c.x) + 8, int(c.y) - 18, 12, 12,
                   juce::Justification::centred);
      }
    }
    // readout for the band being dragged or hovered
    const int show = drag_ >= 0 ? drag_ : hover_;
    if (show >= 0) {
      const auto bp = p_.band(show);
      juce::String s = format_value(float(bp.freq), "Hz", bp.freq < 100 ? 1 : 0);
      if (p_.on("piano")) s << " (" << note_name(bp.freq) << ")";
      if (has_gain(bp.type)) s << "   " << (bp.gain > 0 ? "+" : "") << juce::String(bp.gain, 1) << " dB";
      if (bp.type != eq::LowCut && bp.type != eq::HighCut) s << "   Q " << juce::String(bp.q, 2);
      else s << "   " << eq::kSlopes[bp.slope] << " dB/oct";
      if (bp.dyn && eq::can_dyn(bp.type))
        s << "   range " << (bp.range > 0 ? "+" : "") << juce::String(bp.range, 1) << " dB";
      const auto c = node_pos(bp);
      auto box = juce::Rectangle<float>(c.x - 130, c.y - 40, 260, 22);
      box = box.constrainedWithin(plot_);
      g.setColour(bg.withAlpha(0.9f));
      g.fillRoundedRectangle(box, 4);
      g.setColour(text);
      g.setFont(juce::FontOptions(12.0f));
      g.drawText(s, box, juce::Justification::centred);
    }
    if (learning_ || note_ticks_ > 0) {  // EQ match status
      juce::String msg = match_note_;
      if (learning_)
        msg = match_frames_ > 0 ? "Listening to your track and the reference... play the busiest part, then Apply"
              : match_ticks_ > 90 ? "No reference heard: send the reference track to JKSH EQ's sidechain input and play"
                                  : "Play your track, with the reference on JKSH EQ's sidechain input";
      g.setColour(bg.withAlpha(0.85f));
      const auto box = juce::Rectangle<float>(plot_.getX() + 8, plot_.getY() + 6, plot_.getWidth() - 220, 24);
      g.fillRoundedRectangle(box, 4);
      g.setColour(text);
      g.setFont(juce::FontOptions(12.5f));
      g.drawText(msg, box.reduced(8, 0), juce::Justification::centredLeft);
    }
    if (count_on() == 0) {
      g.setColour(dim);
      g.setFont(juce::FontOptions(15.0f));
      g.drawText("Double-click anywhere on the curve to add a band", plot_.toNearestInt().withHeight(int(plot_.getHeight() * 0.4f)),
                 juce::Justification::centred);
    }
  }

  void mouseMove(const juce::MouseEvent& e) override {
    const int h = hit(e.position);
    if (h != hover_) { hover_ = h; repaint(); }
  }
  void mouseExit(const juce::MouseEvent&) override { hover_ = -1; repaint(); }
  void mouseDown(const juce::MouseEvent& e) override {
    const int h = hit(e.position);
    if (e.mods.isPopupMenu()) {
      if (h >= 0) { select(h); menu(h); }
      return;
    }
    if (h < 0) return;
    select(h);
    drag_ = h;
    start_ = p_.band(h);
    drag_range_ = e.mods.isAltDown() && can_dyn_ui(start_.type);
    if (drag_range_) {  // Alt-drag: the dynamic range (turns the band dynamic)
      set_gesture(h, "dyn", 1);
      if (auto* prm = param(h, "range")) prm->beginChangeGesture();
      return;
    }
    for (const char* w : {"freq", "gain"}) if (auto* prm = param(h, w)) prm->beginChangeGesture();
  }
  void mouseDrag(const juce::MouseEvent& e) override {
    if (drag_ < 0) return;
    const float fine = e.mods.isShiftDown() ? 0.15f : 1.0f;
    const auto start_pos = node_pos(start_);
    const float x = start_pos.x + float(e.getDistanceFromDragStartX()) * fine;
    const float y = start_pos.y + float(e.getDistanceFromDragStartY()) * fine;
    if (drag_range_) {
      const double scale = start_.type == eq::Tilt ? 2.0 : 1.0;
      set(drag_, "range", float(std::clamp(db_of_y(start_pos.y + float(e.getDistanceFromDragStartY()) * fine) * scale - start_.gain + start_.range, -30.0, 30.0)));
      repaint();
      return;
    }
    set(drag_, "freq", float(std::clamp(f_of_x(x), 10.0, 22000.0)));
    // the tilt's point sits at half its gain (the curve's height at that frequency)
    const double scale = start_.type == eq::Tilt ? 2.0 : 1.0;
    if (has_gain(start_.type)) set(drag_, "gain", float(std::clamp(db_of_y(y) * scale, -30.0, 30.0)));
    repaint();
  }
  void mouseUp(const juce::MouseEvent&) override {
    if (drag_ >= 0 && drag_range_) { if (auto* prm = param(drag_, "range")) prm->endChangeGesture(); }
    else if (drag_ >= 0)
      for (const char* w : {"freq", "gain"}) if (auto* prm = param(drag_, w)) prm->endChangeGesture();
    drag_ = -1;
    drag_range_ = false;
  }
  void mouseDoubleClick(const juce::MouseEvent& e) override {
    const int h = hit(e.position);
    if (h >= 0) { set_gesture(h, "on", 0); if (selected_ == h) select(-1); repaint(); return; }  // remove
    if (!plot_.contains(e.position)) return;
    int free = -1;
    for (int b = 0; b < eq::kBands && free < 0; ++b) if (!p_.band(b).on) free = b;
    if (free < 0) return;
    const double f = std::clamp(f_of_x(e.position.x), 10.0, 22000.0);
    // at the edges a cut is the likely wish; elsewhere a bell at the clicked gain
    const int type = f < 35 ? eq::LowCut : f > 15000 ? eq::HighCut : eq::Bell;
    set_gesture(free, "type", float(type));
    set_gesture(free, "freq", float(f));
    set_gesture(free, "gain", type == eq::Bell ? float(std::clamp(db_of_y(e.position.y), -30.0, 30.0)) : 0.0f);
    set_gesture(free, "q", type == eq::Bell ? 1.0f : 0.7071f);
    set_gesture(free, "slope", 3);
    set_gesture(free, "place", float(eq::Stereo));
    set_gesture(free, "on", 1);
    select(free);
    repaint();
  }
  void mouseWheelMove(const juce::MouseEvent& e, const juce::MouseWheelDetails& w) override {
    int b = hit(e.position);
    if (b < 0) b = selected_;
    if (b < 0) return;
    const auto bp = p_.band(b);
    if (bp.type == eq::LowCut || bp.type == eq::HighCut) {
      if (std::abs(w.deltaY) > 0.01f) set_gesture(b, "slope", float(std::clamp(bp.slope + (w.deltaY > 0 ? 1 : -1), 0, 7)));
    } else {
      set_gesture(b, "q", float(std::clamp(bp.q * std::pow(2.0, w.deltaY * 1.5), 0.025, 40.0)));
    }
    repaint();
  }

 private:
  static constexpr int kOrder = 12, kFft = 1 << kOrder, kPoints = 400;
  static bool can_dyn_ui(int type) { return eq::can_dyn(type); }
  static juce::String note_name(double f) {
    static const char* names[] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
    const double m = 69 + 12 * std::log2(f / 440);
    const int n = int(std::lround(m));
    const int cents = int(std::lround((m - n) * 100));
    juce::String s = juce::String(names[((n % 12) + 12) % 12]) + juce::String(n / 12 - 1);
    if (cents != 0) s << " " << (cents > 0 ? "+" : juce::String::fromUTF8("\xe2\x88\x92")) << std::abs(cents) << juce::String::fromUTF8("\xc2\xa2");
    return s;
  }
  static bool has_gain(int type) { return type == eq::Bell || type == eq::LowShelf || type == eq::HighShelf || type == eq::Tilt; }
  double range_db() const { const double r[] = {6, 12, 24, 30}; return r[std::clamp(p_.index("range"), 0, 3)]; }
  float x_of(double f) const { return plot_.getX() + plot_.getWidth() * float(std::log(f / 20) / std::log(1000.0)); }
  double f_of_x(float x) const { return 20 * std::pow(1000.0, (x - plot_.getX()) / plot_.getWidth()); }
  double f_of_point(int i) const { return 20 * std::pow(1000.0, i / double(kPoints - 1)); }
  float y_of(double db) const { return plot_.getCentreY() - float(db / range_db()) * plot_.getHeight() / 2; }
  double db_of_y(float y) const { return (plot_.getCentreY() - y) / (plot_.getHeight() / 2) * range_db(); }
  juce::Point<float> node_pos(const eq::BandParams& b) const {
    return {x_of(b.freq), y_of(has_gain(b.type) ? (b.type == eq::Tilt ? b.gain / 2 : b.gain) : 0)};
  }
  int hit(juce::Point<float> pos) const {
    int best = -1;
    float bd = 12;
    for (int b = 0; b < eq::kBands; ++b) {
      const auto bp = p_.band(b);
      if (!bp.on) continue;
      const float d = node_pos(bp).getDistanceFrom(pos);
      if (d < bd) { bd = d; best = b; }
    }
    return best;
  }
  int count_on() const { int n = 0; for (int b = 0; b < eq::kBands; ++b) n += p_.band(b).on; return n; }
  juce::RangedAudioParameter* param(int b, const char* what) const { return p_.apvts.getParameter(band_id(b, what)); }
  void set(int b, const char* what, float v) { if (auto* prm = param(b, what)) prm->setValueNotifyingHost(prm->convertTo0to1(v)); }
  void set_gesture(int b, const char* what, float v) {
    if (auto* prm = param(b, what)) {
      prm->beginChangeGesture();
      prm->setValueNotifyingHost(prm->convertTo0to1(v));
      prm->endChangeGesture();
    }
  }
  void menu(int b) {
    const auto bp = p_.band(b);
    juce::PopupMenu m, types, places;
    for (int t = 0; t < eq::kTypes; ++t) types.addItem(100 + t, kTypeNames[t], true, bp.type == t);
    for (int pl = 0; pl < eq::kPlaces; ++pl) places.addItem(200 + pl, kPlaceNames[pl], true, bp.place == pl);
    m.addSectionHeader("Band " + juce::String(b + 1));
    m.addSubMenu("Shape", types);
    m.addSubMenu("Channels", places);
    m.addItem(2, "Reset gain", has_gain(bp.type));
    m.addSeparator();
    m.addItem(3, "Dynamic", eq::can_dyn(bp.type), bp.dyn);
    m.addItem(4, "Spectral (per frequency slice)", eq::can_spec(bp.type), bp.spec);
    m.addItem(5, "Listen to the sidechain", eq::can_dyn(bp.type), bp.sidechain);
    m.addSeparator();
    m.addItem(6, "Listen to this band on its own", true, p_.listen.load() == b);
    m.addItem(1, "Remove band");
    m.showMenuAsync(juce::PopupMenu::Options().withTargetComponent(this).withMousePosition(),
                    [safe = juce::Component::SafePointer<Display>(this), b](int r) {
                      if (!safe || r == 0) return;
                      if (r == 1) { safe->set_gesture(b, "on", 0); safe->select(-1); }
                      else if (r == 2) safe->set_gesture(b, "gain", 0);
                      else if (r == 6) safe->p_.listen.store(safe->p_.listen.load() == b ? -1 : b);
                      else if (r == 3) safe->set_gesture(b, "dyn", safe->p_.band(b).dyn ? 0.0f : 1.0f);
                      else if (r == 4) {
                        const bool on = !safe->p_.band(b).spec;
                        safe->set_gesture(b, "spec", on ? 1.0f : 0.0f);
                        if (on) safe->set_gesture(b, "dyn", 1);
                      } else if (r == 5) {
                        const bool on = !safe->p_.band(b).sidechain;
                        safe->set_gesture(b, "src", on ? 1.0f : 0.0f);
                        if (on) safe->set_gesture(b, "dyn", 1);
                      }
                      else if (r >= 200) safe->set_gesture(b, "place", float(r - 200));
                      else if (r >= 100) safe->set_gesture(b, "type", float(r - 100));
                      safe->repaint();
                    });
  }
  void analyse(const Tap& tap, std::vector<float>& out) {
    raw_spectrum(tap, raw_);
    for (int i = 0; i < kPoints; ++i) {
      const float v = raw_[size_t(i)];
      out[size_t(i)] = v > out[size_t(i)] ? v : std::max(v, out[size_t(i)] - 1.5f);  // fall ~45 dB/s
    }
  }
  void raw_spectrum(const Tap& tap, std::vector<float>& out) {
    tap.latest(work_.data(), kFft);
    for (int i = 0; i < kFft; ++i) work_[size_t(i)] *= window_[size_t(i)];
    std::fill(work_.begin() + kFft, work_.end(), 0.0f);
    fft_->performFrequencyOnlyForwardTransform(work_.data(), true);
    const double sr = p_.rate(), bin_hz = sr / kFft;
    for (int i = 0; i < kPoints; ++i) {
      const double f0 = f_of_point(i) / std::pow(1000.0, 0.5 / kPoints), f1 = f_of_point(i) * std::pow(1000.0, 0.5 / kPoints);
      int b0 = int(f0 / bin_hz), b1 = std::max(b0, int(f1 / bin_hz));
      b0 = std::clamp(b0, 1, kFft / 2 - 1); b1 = std::clamp(b1, 1, kFft / 2 - 1);
      float mag = 0;
      for (int k = b0; k <= b1; ++k) mag = std::max(mag, work_[size_t(k)]);
      // amplitude of a full-scale sine reads 0 dB; tilt +4.5 dB/oct (around 1 kHz) so music looks level
      double db = gain_to_db(mag * 4.0 / kFft) + 4.5 * std::log2(f_of_point(i) / 1000.0);
      out[size_t(i)] = float(std::max(-120.0, db));
    }
  }

  // ---- EQ match: average the track (before the EQ) and the reference (sidechain), then fit bands ----
  void match_start() {
    acc_t_.assign(kPoints, 0.0); acc_r_.assign(kPoints, 0.0);
    match_frames_ = 0; match_ticks_ = 0;
    p_.matching.store(true);
    learning_ = true;
    match_buttons();
  }
  void match_stop() { learning_ = false; p_.matching.store(false); match_buttons(); repaint(); }
  void match_tick() {
    if (!learning_) return;
    ++match_ticks_;
    std::vector<float> t(kPoints), r(kPoints);
    raw_spectrum(p_.pre, t);
    raw_spectrum(p_.sc, r);
    double et = 0, er = 0;
    for (int i = 0; i < kPoints; ++i) { et += db_to_gain(t[size_t(i)]); er += db_to_gain(r[size_t(i)]); }
    if (gain_to_db(et / kPoints) > -75 && gain_to_db(er / kPoints) > -75) {  // both playing
      for (int i = 0; i < kPoints; ++i) {
        acc_t_[size_t(i)] += std::pow(10.0, t[size_t(i)] / 10);
        acc_r_[size_t(i)] += std::pow(10.0, r[size_t(i)] / 10);
      }
      ++match_frames_;
    }
    match_buttons();
  }
  void match_apply() {
    if (match_frames_ < 30) return;
    std::vector<double> fr(kPoints), diff(kPoints);
    for (int i = 0; i < kPoints; ++i) {
      fr[size_t(i)] = f_of_point(i);
      diff[size_t(i)] = 10 * std::log10(std::max(acc_r_[size_t(i)], 1e-20) / std::max(acc_t_[size_t(i)], 1e-20));
    }
    std::vector<int> free;
    for (int b = 0; b < eq::kBands; ++b) if (!p_.band(b).on) free.push_back(b);
    const auto m = eq::match_bands(fr, diff, std::min<int>(8, int(free.size())), p_.rate());
    for (size_t k = 0; k < m.bands.size(); ++k) {
      const int b = free[k];
      const auto& mb = m.bands[k];
      set_gesture(b, "type", float(eq::Bell)); set_gesture(b, "freq", float(mb.freq)); set_gesture(b, "gain", float(mb.gain));
      set_gesture(b, "q", float(mb.q)); set_gesture(b, "place", float(eq::Stereo)); set_gesture(b, "dyn", 0);
      set_gesture(b, "on", 1);
    }
    match_note_ = m.bands.empty() ? juce::String("Already a close match: no bands needed.")
                                  : "Added " + juce::String(int(m.bands.size())) + " bands (adjust or remove them as you like).";
    note_ticks_ = 150;
    match_stop();
  }
  void match_buttons() {
    const double secs = match_frames_ / 30.0;
    match_.setButtonText(!learning_ ? juce::String("Match") : match_frames_ < 30 ? juce::String("Listening...")
                                                            : "Apply (" + juce::String(int(secs)) + " s)");
    match_.setEnabled(!learning_ || match_frames_ >= 30);
    cancel_.setVisible(learning_);
  }

  juce::TextButton match_, cancel_{"Cancel"};
  bool learning_ = false;
  std::vector<double> acc_t_, acc_r_;
  std::vector<float> raw_ = std::vector<float>(size_t(kPoints), -120.0f);
  int match_frames_ = 0, match_ticks_ = 0, note_ticks_ = 0;
  juce::String match_note_;
  Processor& p_;
  Look& look_;
  std::function<void(int)> on_select_;
  juce::Rectangle<float> plot_;
  int selected_ = -1, hover_ = -1, drag_ = -1;
  bool drag_range_ = false;
  eq::BandParams start_;
  std::unique_ptr<juce::dsp::FFT> fft_;
  std::vector<float> window_, work_, spec_post_, spec_pre_;
};

// ---------- editor ----------
class Editor : public FxEditor {
 public:
  ~Editor() override { p_.listen.store(-1); }  // closing the window stops listening
  explicit Editor(Processor& p)
      : FxEditor(p, "JKSH EQ", "24-band dynamic equalizer", juce::Colour(0xff46c2ff), 1100, 740),
        p_(p),
        display_(p, look_, [this](int b) { bind(b); }),
        output_(knob("output", "Output")),
        scale_(knob("scale", "Gain scale")),
        autogain_(toggle("autogain", "Auto gain")),
        piano_(toggle("piano", "Piano")),
        analyzer_(choice("analyzer", "Analyzer")),
        range_(choice("range", "Range")),
        phase_(choice("phase", "Phase")),
        out_l_(meter()), out_r_(meter()) {
    add(display_);
    listen_.setClickingTogglesState(false);
    listen_.onClick = [this] {
      const int b = display_.selected();
      p_.listen.store(p_.listen.load() == b ? -1 : b);
    };
    add(listen_);
    tips_.setText(juce::String::fromUTF8("Double-click: add / remove a band  \xc2\xb7  drag: frequency and gain  \xc2\xb7  scroll: Q  "
                                         "\xc2\xb7  Alt-drag: dynamic range  \xc2\xb7  right-click: more"),
                  juce::dontSendNotification);
    tips_.setColour(juce::Label::textColourId, colours::dim);
    tips_.setFont(juce::FontOptions(12.0f));
    tips_.setJustificationType(juce::Justification::centred);
    add(tips_);
    hint_.setText("Select a band on the curve to edit it here.", juce::dontSendNotification);
    hint_.setColour(juce::Label::textColourId, colours::dim);
    hint_.setJustificationType(juce::Justification::centred);
    add(hint_);
    for (int b = 0; b < eq::kBands; ++b)
      if (p.band(b).on) { display_.select(b); break; }
    if (display_.selected() < 0) bind(-1);
    layout_content();
  }

 protected:
  void layout_content() override {
    display_.setBounds(16, 66, 1068, 360);
    strip_ = {16, 438, 800, 286};
    global_ = {828, 438, 256, 286};
    hint_.setBounds(strip_.reduced(10));
    tips_.setBounds(strip_.getX() + 10, strip_.getBottom() - 30, strip_.getWidth() - 20, 22);
    listen_.setBounds(strip_.getRight() - 86, strip_.getY() + 6, 76, 22);
    listen_.setVisible(band_on_ != nullptr);
    if (band_on_) {
      auto all = strip_.reduced(10, 0).withTrimmedTop(26).withTrimmedBottom(8);
      auto r = all.removeFromTop(102);
      all.removeFromTop(12);
      dyn_line_ = {all.getX(), all.getY() - 4, all.getWidth(), 1};
      auto d = all.withTrimmedTop(6).withHeight(102);
      auto dl = d.removeFromLeft(150);
      band_dyn_->setBounds(dl.removeFromTop(30));
      dl.removeFromTop(8);
      band_spec_->setBounds(dl.removeFromTop(30));
      auto dr = d.removeFromRight(150);
      band_src_->setBounds(dr.removeFromTop(48));
      row(d.reduced(8, 0), {band_range_.get(), band_thr_.get(), band_att_.get(), band_rel_.get()});
      auto left = r.removeFromLeft(150);
      band_on_->setBounds(left.removeFromTop(30));
      left.removeFromTop(6);
      band_type_->setBounds(left.removeFromTop(48));
      auto right = r.removeFromRight(150);
      band_slope_->setBounds(right.removeFromTop(48));
      right.removeFromTop(6);
      band_place_->setBounds(right.removeFromTop(48));
      row(r.reduced(8, 0), {band_freq_.get(), band_gain_.get(), band_q_.get()});
    }
    auto g = global_.reduced(10, 0).withTrimmedTop(26).withTrimmedBottom(8);
    auto m = g.removeFromRight(30);
    out_l_.setBounds(m.getX(), m.getY(), 12, m.getHeight());
    out_r_.setBounds(m.getX() + 15, m.getY(), 12, m.getHeight());
    row(g.removeFromTop(102), {&output_, &scale_});
    g.removeFromTop(6);
    auto t = g.removeFromTop(30);
    autogain_.setBounds(t.removeFromLeft(t.getWidth() * 3 / 5));
    piano_.setBounds(t);
    g.removeFromTop(8);
    row(g.removeFromTop(48), {&analyzer_, &range_});
    g.removeFromTop(6);
    phase_.setBounds(g.removeFromTop(48).reduced(3, 0));
  }
  void paint_content(juce::Graphics& g) override {

    section(g, strip_, band_on_ ? "BAND " + juce::String(display_.selected() + 1) : juce::String("BAND"));
    if (band_on_) {
      g.setColour(colours::grid);
      g.fillRect(dyn_line_.withTrimmedLeft(70));
      g.setColour(colours::dim);
      g.setFont(juce::FontOptions(11.0f, juce::Font::bold));
      g.drawText("DYNAMICS", dyn_line_.getX(), dyn_line_.getY() - 6, 66, 12, juce::Justification::left);
    }
    section(g, global_, "OUTPUT");
  }
  void tick() override {
    out_l_.set(float(gain_to_db(p_.out_peak[0].take())));
    out_r_.set(float(gain_to_db(p_.out_peak[1].take())));
    p_.in_peak[0].take(); p_.in_peak[1].take();
    display_.update_spectrum();
    if (band_on_) {
      const bool l = p_.listen.load() == display_.selected();
      listen_.setToggleState(l, juce::dontSendNotification);
      listen_.setButtonText(l ? "Listening" : "Listen");
    }
    {  // auto gain shows its current correction
      const float a = p_.auto_db.load();
      autogain_.button.setButtonText(p_.on("autogain") ? "Auto " + juce::String(a >= 0 ? "+" : "") + juce::String(a, 1) + " dB" : "Auto gain");
    }
    if (band_on_) {  // dynamics controls are dim while the band isn't dynamic (or can't be)
      const auto bp = p_.band(display_.selected());
      const bool can = eq::can_dyn(bp.type), live = can && bp.dyn;
      band_dyn_->setAlpha(can ? 1.0f : 0.4f);
      band_spec_->setAlpha(live && eq::can_spec(bp.type) ? 1.0f : 0.4f);
      for (juce::Component* c : {static_cast<juce::Component*>(band_src_.get()), static_cast<juce::Component*>(band_range_.get()),
                                 static_cast<juce::Component*>(band_thr_.get()), static_cast<juce::Component*>(band_att_.get()),
                                 static_cast<juce::Component*>(band_rel_.get())})
        c->setAlpha(live ? 1.0f : 0.4f);
    }
  }

 private:
  // the strip below the curve edits the selected band
  void bind(int b) {
    if (p_.listen.load() >= 0 && p_.listen.load() != b) p_.listen.store(-1);  // listening follows the selection
    band_on_.reset(); band_type_.reset(); band_freq_.reset(); band_gain_.reset(); band_q_.reset();
    band_slope_.reset(); band_place_.reset();
    band_dyn_.reset(); band_spec_.reset(); band_src_.reset(); band_range_.reset(); band_thr_.reset(); band_att_.reset(); band_rel_.reset();
    hint_.setVisible(b < 0);
    if (b >= 0) {
      band_on_ = std::make_unique<Toggle>(p_, band_id(b, "on"), "On");
      band_type_ = std::make_unique<Choice>(p_, band_id(b, "type"), "Shape");
      band_freq_ = std::make_unique<Knob>(p_, band_id(b, "freq"), "Frequency");
      band_gain_ = std::make_unique<Knob>(p_, band_id(b, "gain"), "Gain");
      band_q_ = std::make_unique<Knob>(p_, band_id(b, "q"), "Q");
      band_slope_ = std::make_unique<Choice>(p_, band_id(b, "slope"), "Slope (cuts)");
      band_place_ = std::make_unique<Choice>(p_, band_id(b, "place"), "Channels");
      band_dyn_ = std::make_unique<Toggle>(p_, band_id(b, "dyn"), "Dynamic");
      band_spec_ = std::make_unique<Toggle>(p_, band_id(b, "spec"), "Spectral");
      band_src_ = std::make_unique<Choice>(p_, band_id(b, "src"), "Listens to");
      band_range_ = std::make_unique<Knob>(p_, band_id(b, "range"), "Range");
      band_thr_ = std::make_unique<Knob>(p_, band_id(b, "thr"), "Threshold");
      band_att_ = std::make_unique<Knob>(p_, band_id(b, "att"), "Attack");
      band_rel_ = std::make_unique<Knob>(p_, band_id(b, "rel"), "Release");
      for (juce::Component* c : {static_cast<juce::Component*>(band_dyn_.get()), static_cast<juce::Component*>(band_spec_.get()),
                                 static_cast<juce::Component*>(band_src_.get()), static_cast<juce::Component*>(band_range_.get()),
                                 static_cast<juce::Component*>(band_thr_.get()), static_cast<juce::Component*>(band_att_.get()),
                                 static_cast<juce::Component*>(band_rel_.get())})
        add(*c);
      for (juce::Component* c : {static_cast<juce::Component*>(band_on_.get()), static_cast<juce::Component*>(band_type_.get()),
                                 static_cast<juce::Component*>(band_freq_.get()), static_cast<juce::Component*>(band_gain_.get()),
                                 static_cast<juce::Component*>(band_q_.get()), static_cast<juce::Component*>(band_slope_.get()),
                                 static_cast<juce::Component*>(band_place_.get())})
        add(*c);
    }
    layout_content();
    refresh(strip_);
  }
  Processor& p_;
  Display display_;
  Knob& output_;
  Knob& scale_;
  Toggle &autogain_, &piano_;
  juce::TextButton listen_{"Listen"};
  juce::Label tips_;
  Choice &analyzer_, &range_, &phase_;
  MeterBar &out_l_, &out_r_;
  juce::Label hint_;
  std::unique_ptr<Toggle> band_on_, band_dyn_, band_spec_;
  std::unique_ptr<Choice> band_type_, band_slope_, band_place_, band_src_;
  std::unique_ptr<Knob> band_freq_, band_gain_, band_q_, band_range_, band_thr_, band_att_, band_rel_;
  juce::Rectangle<int> strip_, global_, dyn_line_;
};

juce::AudioProcessorEditor* Processor::createEditor() { return new Editor(*this); }

}  // namespace jksh::eqp
