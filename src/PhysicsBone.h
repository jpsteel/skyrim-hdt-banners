#ifndef BANNER_PHYSICS_BONE_H
#define BANNER_PHYSICS_BONE_H
#include "PluginSystemAPI.h"
#include <LinearMath/btVector3.h>

namespace BP {
    inline hdt::Vec3 ToVec3(const btVector3& v) {
        return {v.x(), v.y(), v.z()};
    }

    class Bone {
    public:
        Bone() = default;
        Bone(hdt::IPluginSystem* system, std::uint32_t index) : system(system), index(index) {}

        explicit operator bool() const {
            return system != nullptr;
        }

        bool operator==(const Bone&) const = default;

        btVector3 position() const {
            hdt::BodyState state;
            return system->getBodyState(index, state) ? btVector3(state.position.x, state.position.y, state.position.z)
                                                      : btVector3(0, 0, 0);
        }

        btVector3 linearVelocity() const {
            hdt::BodyState state;
            return system->getBodyState(index, state)
                       ? btVector3(state.linearVelocity.x, state.linearVelocity.y, state.linearVelocity.z)
                       : btVector3(0, 0, 0);
        }

        float inverseMass() const {
            return system->getInverseMass(index);
        }

        bool isFixed() const {
            return system->isBoneKinematic(index);
        }

        std::uint32_t id() const {
            return index;
        }

        float scale() const {
            return system->getBoneScale(index);
        }

        const char* name() const {
            return system->boneName(index);
        }

        RE::NiNode* node() const {
            return system->boneNode(index);
        }

    private:
        hdt::IPluginSystem* system = nullptr;
        std::uint32_t index = 0;
    };
}

namespace hdt {
    inline btVector3 convertNi(const RE::NiPoint3& v) {
        return btVector3(v.x, v.y, v.z);
    }

    inline RE::NiPoint3 convertBt(const btVector3& v) {
        return RE::NiPoint3(v.x(), v.y(), v.z());
    }
}

#endif
