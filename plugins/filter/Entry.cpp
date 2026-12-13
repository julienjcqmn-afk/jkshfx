#include "Filter.h"
juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new jksh::flt::Processor(); }
