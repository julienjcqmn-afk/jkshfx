# JKSH FX notes
- User's request (2026-12-13): "make the Sound Toys 5 VST, FabFilter Total bundle". Not copied (names, looks and
  designs belong to those companies): our own plug-ins that do the same jobs. User OK'd the plan and the name
  JKSH FX; first batch = EQ, Comp, Limit, Drive, Echo, Verb. Second batch offered (after they try the first):
  multiband, de-esser, gate, filter, chorus/flanger/phaser, doubler, shimmer. Don't use the brands' names or looks.
- Engines in dsp/ are header-only and JUCE-free; dsp_tests measure them against what they should do (EQ curves
  vs the drawn response, compressor ratios/attack, limiter ceiling + true peak + EBU R128 loudness, harmonics,
  echo timing, reverb RT60). Keep every engine change covered there.
- Audio-thread rules: no allocation, no string building, no locks in processBlock. Plug-ins that oversample (Drive)
  process in chunks of the announced block size: hosts may send bigger blocks.
- No compilers on the host: ./build.sh uses Tonebox's tonebox-dev image. GUI tests need Xvfb started by hand
  (xvfb-run hangs in that image).
- Plug-in codes: manufacturer Jksh; JEq1 JCp1 JLm1 JDr1 JEc1 JVb1 JMc1 (MultiComp) JDs1 (DeEss) JGt1 (Gate) JMd1 (MultiDrive) JFl1 (Filter) (AU type aufx). Never change them (projects
  would lose the plug-ins). Parameter IDs are saved in projects too: only add, never rename.
- Commit as jackysheitan <jackysheitan@users.noreply.github.com>.
- DeEss stage upgrade (2026-12-16, user: "make the deesser really good for live performance"): params live, auto_thr,
  sens, auto_freq, guard (new instances: live/auto on, guard 50 %). Projects saved before have no "live" PARAM:
  setStateInformation writes those switches as off before loading, so old projects sound unchanged. Presets live in
  the editor (not host programs) and set every relevant parameter. Engine tests: dsp_tests deess.
