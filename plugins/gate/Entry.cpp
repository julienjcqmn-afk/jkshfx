#include "Gate.h"
juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new jksh::gte::Processor(); }
