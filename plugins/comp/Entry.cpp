#include "Comp.h"
juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new jksh::cmp::Processor(); }
