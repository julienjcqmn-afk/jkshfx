#include "Verb.h"
juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new jksh::rvb::Processor(); }
