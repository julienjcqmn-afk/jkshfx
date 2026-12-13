#include "Echo.h"
juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new jksh::ech::Processor(); }
