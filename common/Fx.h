// Shared plug-in framework for JKSH FX: the processor base (parameters, state, bus layouts, meters) and the
// editor base (header, knobs, menus, switches, meters, resizable window).
#pragma once
#include <atomic>
#include <functional>
#include <map>
#include <string>
#include <string_view>
#include <juce_audio_processors/juce_audio_processors.h>
#include <juce_gui_basics/juce_gui_basics.h>

namespace jksh {

// ---------- parameters ----------
using Layout = juce::AudioProcessorValueTreeState::ParameterLayout;

struct Range { double lo, hi, centre; };  // centre: value at the middle of the knob (log-like feel), 0 = linear

// value -> text with a unit and a sensible number of digits
juce::String format_value(float v, const juce::String& unit, int decimals);

void add_float(Layout&, const juce::String& id, const juce::String& name, Range r, double def, const juce::String& unit,
               int decimals = 1, std::function<juce::String(float)> text = nullptr);
void add_choice(Layout&, const juce::String& id, const juce::String& name, const juce::StringArray& items, int def);
void add_bool(Layout&, const juce::String& id, const juce::String& name, bool def);

// ---------- processor base ----------
struct Meter {  // the audio thread keeps the largest value since the editor last looked
  std::atomic<float> v{0};
  void push(float x) { float old = v.load(std::memory_order_relaxed); while (x > old && !v.compare_exchange_weak(old, x)) {} }
  float take() { return v.exchange(0); }
};
struct MinMeter {  // same for gain reduction (most negative)
  std::atomic<float> v{0};
  void push(float x) { float old = v.load(std::memory_order_relaxed); while (x < old && !v.compare_exchange_weak(old, x)) {} }
  float take() { return v.exchange(0); }
};

class FxProcessor : public juce::AudioProcessor {
 public:
  struct Options {
    const char* name;
    bool mono_to_stereo = false;  // also offer mono in -> stereo out (reverb, delay)
    bool sidechain = false;       // an optional sidechain input (compressor)
    double tail_seconds = 0;
  };
  FxProcessor(const Options&, Layout);
  using juce::AudioProcessor::processBlock;  // the double-precision version stays JUCE's (converts to float)

  const juce::String getName() const override { return opts_.name; }
  bool acceptsMidi() const override { return false; }
  bool producesMidi() const override { return false; }
  double getTailLengthSeconds() const override { return opts_.tail_seconds; }
  int getNumPrograms() override { return 1; }
  int getCurrentProgram() override { return 0; }
  void setCurrentProgram(int) override {}
  const juce::String getProgramName(int) override { return {}; }
  void changeProgramName(int, const juce::String&) override {}
  bool hasEditor() const override { return true; }
  bool isBusesLayoutSupported(const BusesLayout&) const override;
  void getStateInformation(juce::MemoryBlock&) override;
  void setStateInformation(const void*, int) override;
  void releaseResources() override {}

  // parameter values by id; lookups build no strings (safe on the audio thread)
  float value(std::string_view id) const {
    const auto it = params_.find(id);
    jassert(it != params_.end());
    return it != params_.end() ? it->second->load(std::memory_order_relaxed) : 0.0f;
  }
  int index(std::string_view id) const { return int(std::lround(value(id))); }
  bool on(std::string_view id) const { return value(id) > 0.5f; }
  // the main bus' channel count in and out
  int main_in() const { return getMainBusNumInputChannels(); }
  int main_out() const { return getMainBusNumOutputChannels(); }
  // levels for the meters: per block peaks (linear) of input and output, max of the channels
  Meter in_peak[2], out_peak[2];
  void meter_in(const juce::AudioBuffer<float>&, int nch);
  void meter_out(const juce::AudioBuffer<float>&, int nch);

  juce::AudioProcessorValueTreeState apvts;

  // undo/redo and A/B comparison (message thread only; kept while the plug-in is loaded, not saved in projects)
  void history_commit();  // remembers the current settings if they changed since the last step
  bool can_undo() const { return hist_pos_[ab_] > 0; }
  bool can_redo() const { return hist_pos_[ab_] >= 0 && hist_pos_[ab_] + 1 < int(hist_[ab_].size()); }
  void undo();
  void redo();
  int ab() const { return ab_; }
  void ab_switch(int slot);  // 0 = A, 1 = B: keeps the current settings in the slot you leave
  void ab_copy();            // copies the current settings to the other slot

 private:
  void load_state(const juce::ValueTree&);
  std::vector<juce::ValueTree> hist_[2];  // A and B each keep their own undo history
  int hist_pos_[2] = {-1, -1};
  juce::ValueTree slot_[2];
  int ab_ = 0;
  static BusesProperties buses(const Options&);
  Options opts_;
  std::map<std::string, std::atomic<float>*, std::less<>> params_;
};

// ---------- look ----------
namespace colours {
inline const juce::Colour bg{0xff0f1217}, panel{0xff171b22}, track{0xff262c36}, text{0xffe8ecf2}, dim{0xff8a93a3},
    grid{0xff222833};
}

class Look : public juce::LookAndFeel_V4 {
 public:
  explicit Look(juce::Colour accent);
  juce::Colour accent;
  void drawRotarySlider(juce::Graphics&, int x, int y, int w, int h, float pos, float start, float end, juce::Slider&) override;
  void drawButtonBackground(juce::Graphics&, juce::Button&, const juce::Colour&, bool over, bool down) override;
  void drawToggleButton(juce::Graphics&, juce::ToggleButton&, bool over, bool down) override;
  void drawComboBox(juce::Graphics&, int w, int h, bool down, int, int, int, int, juce::ComboBox&) override;
  juce::Font getComboBoxFont(juce::ComboBox&) override { return juce::FontOptions(13.0f); }
  juce::Font getPopupMenuFont() override { return juce::FontOptions(14.0f); }
  juce::Label* createSliderTextBox(juce::Slider&) override;
};

// ---------- editor base ----------
class FxEditor;

class Knob : public juce::Component {
 public:
  Knob(FxProcessor&, const juce::String& id, const juce::String& label);
  void resized() override;
  juce::Slider slider;
  juce::Label label;
 private:
  std::unique_ptr<juce::AudioProcessorValueTreeState::SliderAttachment> attach_;
};

class Choice : public juce::Component {
 public:
  Choice(FxProcessor&, const juce::String& id, const juce::String& label);
  void resized() override;
  juce::ComboBox box;
  juce::Label label;
 private:
  std::unique_ptr<juce::AudioProcessorValueTreeState::ComboBoxAttachment> attach_;
};

class Toggle : public juce::Component {
 public:
  Toggle(FxProcessor&, const juce::String& id, const juce::String& label);
  void resized() override { button.setBounds(getLocalBounds()); }
  juce::ToggleButton button;
 private:
  std::unique_ptr<juce::AudioProcessorValueTreeState::ButtonAttachment> attach_;
};

// vertical meter: levels (dB, bottom up) or gain reduction (top down)
class MeterBar : public juce::Component {
 public:
  enum Kind { Level, Reduction };
  explicit MeterBar(Kind k = Level) : kind_(k), shown_(k == Level ? -100.0f : 0.0f) {}
  void set(float db);  // call from the editor's timer
  void paint(juce::Graphics&) override;
 private:
  Kind kind_;
  float shown_ = -100, hold_ = -100;
  int hold_age_ = 0;
};

class FxEditor : public juce::AudioProcessorEditor, private juce::Timer {
 public:
  FxEditor(FxProcessor&, const char* title, const char* subtitle_utf8, juce::Colour accent, int w, int h);
  ~FxEditor() override;
  void paint(juce::Graphics&) override;
  void resized() override;

 protected:
  // what the plug-in's editor fills in
  virtual void paint_content(juce::Graphics&) {}
  virtual void layout_content() {}
  virtual void tick() {}  // 30 times a second

  // helpers: add controls to the content panel
  Knob& knob(const juce::String& id, const juce::String& label);
  Choice& choice(const juce::String& id, const juce::String& label = {});
  Toggle& toggle(const juce::String& id, const juce::String& label);
  MeterBar& meter(MeterBar::Kind k = MeterBar::Level);
  void add(juce::Component& c) { content_.addAndMakeVisible(c); }
  void update_buttons();  // undo/redo and A/B state (after changing settings from code)
  void refresh(juce::Rectangle<int> r) { content_.repaint(r); }  // repaint part of the panel
  // a panel with a small title, drawn in paint_content
  void section(juce::Graphics&, juce::Rectangle<int>, const juce::String& title) const;
  // lays out items side by side in a row (equal widths)
  static void row(juce::Rectangle<int> area, std::initializer_list<juce::Component*> items, int gap = 6);
  juce::Rectangle<int> body() const { return {0, kHeader, design_w_, design_h_ - kHeader}; }
  int design_w() const { return design_w_; }

  FxProcessor& proc_;
  Look look_;
  static constexpr int kHeader = 54;

 private:
  class Content : public juce::Component {
   public:
    explicit Content(FxEditor& e) : e_(e) {}
    void paint(juce::Graphics& g) override;
    void resized() override { e_.layout_content(); }
   private:
    FxEditor& e_;
  };
  void timerCallback() override;
  void mouseUp(const juce::MouseEvent&) override { commit_in_ = 4; }
  void mouseWheelMove(const juce::MouseEvent&, const juce::MouseWheelDetails&) override { commit_in_ = 15; }
  Content content_{*this};
  juce::TextButton undo_{"Undo"}, redo_{"Redo"}, a_{"A"}, b_{"B"}, copy_;
  int commit_in_ = 0;  // ticks until the settings are remembered as an undo step (after a click or scroll)
  juce::String title_, subtitle_;
  int design_w_, design_h_;
  std::vector<std::unique_ptr<juce::Component>> owned_;
  std::vector<MeterBar*> meters_;
};

}  // namespace jksh
