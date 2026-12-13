# JKSH FX

Six mixing plug-ins (AU + VST3 on Mac, VST3 on Windows), with one shared look:

| Plug-in | What it does |
|---|---|
| JKSH EQ | 24 bands (bell, shelves, cuts 6-96 dB/oct, notch, band pass, tilt), stereo / L / R / mid / side, live spectrum |
| JKSH Comp | compressor: clean, punch (feedback), glue (RMS, two-speed release), opto (program-dependent), vintage; sidechain, lookahead, mix |
| JKSH Limit | lookahead brickwall limiter, true-peak detection, LUFS meter (BS.1770 / EBU R128) |
| JKSH Drive | saturation: tube, tape, transistor, fuzz; 4x oversampled, auto gain |
| JKSH Echo | tape delay: tempo sync, wow & flutter, darkening/saturating repeats, ping-pong, ducking |
| JKSH Verb | algorithmic reverb (diffuser + 8-line feedback delay network): room, hall, plate |

- `dsp/` the sound engines: plain C++ headers, no JUCE (tested by `tests/dsp_tests.cpp`)
- `common/` the shared plug-in base: parameters, state, buses, look, knobs, meters, resizable window
- `plugins/<name>/` each plug-in's processor and window
- `tools/fx_plugin_test.cpp` runs every plug-in without a host (audio, latency, state, layouts, CPU, screenshots)

## Build and test (Linux, in Docker)

    ./build.sh
    docker run --rm -v "$PWD":/src -w /src tonebox-dev ./build/dsp_tests
    # whole plug-ins + screenshots (needs a virtual screen):
    docker run --rm -v "$PWD":/src -v /tmp/shots:/shots -w /tmp tonebox-dev sh -c \
      'Xvfb :99 & sleep 1; DISPLAY=:99 /src/build/fx_plugin_test_artefacts/Release/fx_plugin_test --shots /shots'

Mac and Windows builds come from GitHub Actions; `publish.sh` puts the newest on the hub page.
