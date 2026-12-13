#include "Multi.h"
juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new jksh::mbc::Processor(); }
