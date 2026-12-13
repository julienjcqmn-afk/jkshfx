#include "DeEss.h"
juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new jksh::des::Processor(); }
