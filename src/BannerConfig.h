#pragma once

#include <string>

namespace BP {
    // The physics file to create this banner with, relative to Data: a converted copy of the one its model names, or
    // empty to let hdtSMP64 use the model's own.
    std::string BannerPhysicsFile(RE::NiNode* root);
}
