cmake_minimum_required(VERSION 3.22)
if(NOT DEFINED JKSH_BUILD)
  set(JKSH_BUILD 0)
endif()
project(JkshFX VERSION 0.1.${JKSH_BUILD} LANGUAGES C CXX)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(MSVC)
  add_compile_definitions(_USE_MATH_DEFINES NOMINMAX)
  add_compile_options(/permissive- /utf-8 /bigobj /MP)
  set(JKSH_WARN /W3)
else()
  set(JKSH_WARN -Wall -Wextra)
endif()

# the sound engines are header-only plain C++ (dsp/); these tests measure them
add_executable(dsp_tests tests/dsp_tests.cpp)
target_compile_options(dsp_tests PRIVATE ${JKSH_WARN})

# ---------- plug-ins (JUCE) ----------
option(JKSH_PLUGINS "Build the JUCE plug-ins and their test tool" ON)
if(JKSH_PLUGINS)
  add_subdirectory(third_party/JUCE EXCLUDE_FROM_ALL)
  if(APPLE)
    set(JKSH_FORMATS AU VST3)
  else()
    set(JKSH_FORMATS VST3)
  endif()
  # JUCE modules compile into each target that links them, so the shared code is compiled per plug-in too
  set(JKSH_DEFS JUCE_WEB_BROWSER=0 JUCE_USE_CURL=0 JUCE_VST3_CAN_REPLACE_VST2=0)
  set(JKSH_ALL_SOURCES "")
  # jksh_fx(<target> <product name> <code> <dir> <class source> <vst3 category...>)
  function(jksh_fx target product code dir source)
    juce_add_plugin(${target}
      COMPANY_NAME "Jackysheitan"
      COMPANY_WEBSITE "https://jackysheitan.tailbe95bb.ts.net/hub/jkshfx/"
      BUNDLE_ID "net.jackysheitan.${target}"
      PRODUCT_NAME "${product}"
      PLUGIN_MANUFACTURER_CODE Jksh
      PLUGIN_CODE ${code}
      FORMATS ${JKSH_FORMATS}
      IS_SYNTH FALSE NEEDS_MIDI_INPUT FALSE NEEDS_MIDI_OUTPUT FALSE IS_MIDI_EFFECT FALSE
      VST3_CATEGORIES ${ARGN}
      AU_MAIN_TYPE kAudioUnitType_Effect
      COPY_PLUGIN_AFTER_BUILD FALSE)
    target_sources(${target} PRIVATE common/Fx.cpp plugins/${dir}/${source} plugins/${dir}/Entry.cpp)
    target_compile_definitions(${target} PUBLIC ${JKSH_DEFS})
    target_link_libraries(${target} PRIVATE juce::juce_audio_utils juce::juce_dsp
      PUBLIC juce::juce_recommended_config_flags juce::juce_recommended_warning_flags)
    set(JKSH_ALL_SOURCES ${JKSH_ALL_SOURCES} plugins/${dir}/${source} PARENT_SCOPE)
  endfunction()

  jksh_fx(JkshEQ "JKSH EQ" JEq1 eq Eq.cpp Fx EQ)
  jksh_fx(JkshComp "JKSH Comp" JCp1 comp Comp.cpp Fx Dynamics)
  jksh_fx(JkshLimit "JKSH Limit" JLm1 limit Limit.cpp Fx Dynamics)
  jksh_fx(JkshDrive "JKSH Drive" JDr1 drive Drive.cpp Fx Distortion)
  jksh_fx(JkshEcho "JKSH Echo" JEc1 echo Echo.cpp Fx Delay)
  jksh_fx(JkshVerb "JKSH Verb" JVb1 verb Verb.cpp Fx Reverb)
  jksh_fx(JkshMulti "JKSH MultiComp" JMc1 multi Multi.cpp Fx Dynamics)
  jksh_fx(JkshDeEss "JKSH DeEss" JDs1 deess DeEss.cpp Fx Dynamics)
  jksh_fx(JkshGate "JKSH Gate" JGt1 gate Gate.cpp Fx Dynamics)
  jksh_fx(JkshMultiDrive "JKSH MultiDrive" JMd1 mdrive MultiDrive.cpp Fx Distortion)
  jksh_fx(JkshFilter "JKSH Filter" JFl1 filter Filter.cpp Fx Filter)

  # runs every plug-in without a host: audio checks, state, layouts, timing, screenshots
  juce_add_console_app(fx_plugin_test PRODUCT_NAME "fx_plugin_test")
  target_sources(fx_plugin_test PRIVATE tools/fx_plugin_test.cpp common/Fx.cpp ${JKSH_ALL_SOURCES})
  target_compile_definitions(fx_plugin_test PRIVATE ${JKSH_DEFS} JUCE_MODAL_LOOPS_PERMITTED=1)
  target_link_libraries(fx_plugin_test PRIVATE juce::juce_audio_utils juce::juce_dsp)
endif()
