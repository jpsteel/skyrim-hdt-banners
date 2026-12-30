#ifndef FSMP_BRIDGE_H
#define FSMP_BRIDGE_H
#include "PluginAPI.h"

namespace BP {
    bool connect(hdt::PluginInterface*);
    hdt::PluginInterface* api();
    bool loading();
}

#endif
