#pragma once
#include "core.hpp"
namespace mp {
Result externalSampling(const Scene&, World&, const Options&, const std::string&, const json&);
Result externalRRT(const Scene&, World&, const Options&, const json&);
Result externalCG(const Scene&, World&, const Options&, const Result&, const json&);
Result externalOptimize(const Scene&, World&, const Options&, const std::string&, const Result&, const json&);
}
