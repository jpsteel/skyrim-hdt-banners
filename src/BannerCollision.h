#ifndef BANNER_COLLISION_H
#define BANNER_COLLISION_H

#include "Utility.h"
#include <LinearMath/btVector3.h>
#include <algorithm>
#include <cmath>
#include <array>
#include <LinearMath/btTransform.h>
#include <cstdint>
#include <RE/H/hkpClosestRayHitCollector.h>
#include <RE/H/hkpCollidable.h>
#include <RE/H/hkpShapeContainer.h>
#include <RE/H/hkpWorldObject.h>
#include <RE/T/TESHavokUtilities.h>

namespace hdt {
    struct BannerActorCapsule {
        btVector3 a, b;
        float radius;
    };

    inline BannerActorCapsule MakeBannerHeadCapsule(const btVector3& head, const btVector3& neck,
                                                    const btVector3& actorUp, float scale) {
        auto up = head - neck;
        if (up.length2() < .01f || up.length2() > 1024.f * scale * scale) {
            up = actorUp;
        }
        if (up.length2() < .01f) {
            up = {0, 0, 1};
        }
        up.normalize();
        return {head - up * (.5f * scale), head + up * (3.5f * scale), 7.5f * scale + .5f};
    }

    inline bool ExpandBannerHeadForEquipment(BannerActorCapsule& capsule, const btVector3& head,
                                             const btVector3& center, float radius, float scale) {
        if (!std::isfinite(radius) || radius < 2.f * scale || radius > 18.f * scale || !std::isfinite(center.x()) ||
            !std::isfinite(center.y()) || !std::isfinite(center.z()) ||
            (center - head).length2() > 576.f * scale * scale) {
            return false;
        }
        auto up = capsule.b - capsule.a;
        if (up.length2() < .001f) {
            return false;
        }
        up.normalize();
        const float height = (center - head).dot(up);
        const auto lateral = center - head - up * height;
        capsule.radius = std::max(capsule.radius, std::min(12.f * scale + .5f, radius + lateral.length() + .5f));
        const float upper = std::clamp(height, -2.f * scale, 6.f * scale);
        if ((capsule.b - head).dot(up) < upper) {
            capsule.b = head + up * upper;
        }
        if ((capsule.a - head).dot(up) > upper) {
            capsule.a = head + up * upper;
        }
        return true;
    }

}

namespace hdt {
    struct BannerTriangleContact {
        btVector3 cloth, capsule, weights;
        float axisFraction = 0;
    };

    inline btVector3 BannerClosestTriangle(const btVector3& p, const std::array<btVector3, 3>& tri) {
        const auto ab = tri[1] - tri[0], ac = tri[2] - tri[0], ap = p - tri[0];
        if (ab.cross(ac).length2() < 1e-10f) {
            btVector3 best(1, 0, 0);
            float distance = (p - tri[0]).length2();
            for (int edge = 0; edge < 3; ++edge) {
                const int next = (edge + 1) % 3;
                const auto delta = tri[next] - tri[edge];
                const float fraction =
                    delta.length2() > 1e-10f ? std::clamp((p - tri[edge]).dot(delta) / delta.length2(), 0.0f, 1.0f) : 0;
                const float squared = (p - tri[edge] - delta * fraction).length2();
                if (squared < distance) {
                    distance = squared;
                    best.setZero();
                    best[edge] = 1 - fraction;
                    best[next] = fraction;
                }
            }
            return best;
        }
        const float d1 = ab.dot(ap), d2 = ac.dot(ap);
        if (d1 <= 0 && d2 <= 0) {
            return {1, 0, 0};
        }
        const auto bp = p - tri[1];
        const float d3 = ab.dot(bp), d4 = ac.dot(bp);
        if (d3 >= 0 && d4 <= d3) {
            return {0, 1, 0};
        }
        const float vc = d1 * d4 - d3 * d2;
        if (vc <= 0 && d1 >= 0 && d3 <= 0) {
            const float v = d1 / (d1 - d3);
            return {1 - v, v, 0};
        }
        const auto cp = p - tri[2];
        const float d5 = ab.dot(cp), d6 = ac.dot(cp);
        if (d6 >= 0 && d5 <= d6) {
            return {0, 0, 1};
        }
        const float vb = d5 * d2 - d1 * d6;
        if (vb <= 0 && d2 >= 0 && d6 <= 0) {
            const float w = d2 / (d2 - d6);
            return {1 - w, 0, w};
        }
        const float va = d3 * d6 - d5 * d4;
        if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
            const float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
            return {0, 1 - w, w};
        }
        const float sum = va + vb + vc;
        if (std::abs(sum) < 1e-10f) {
            return {1, 0, 0};
        }
        return {va / sum, vb / sum, vc / sum};
    }

    inline btVector3 BannerTrianglePoint(const std::array<btVector3, 3>& tri, const btVector3& weights) {
        return tri[0] * weights.x() + tri[1] * weights.y() + tri[2] * weights.z();
    }

    inline BannerTriangleContact BannerClosestCapsuleTriangle(const BannerActorCapsule& cap,
                                                              const std::array<btVector3, 3>& tri) {
        const auto axis = cap.b - cap.a;
        float fraction, u, v;
        if (BannerSegmentHit(cap.a, axis, tri[0], tri[1], tri[2], fraction, u, v)) {
            const auto p = cap.a + axis * fraction;
            return {p, p, btVector3(1 - u - v, u, v), fraction};
        }
        auto weights = BannerClosestTriangle(cap.a, tri);
        BannerTriangleContact best{BannerTrianglePoint(tri, weights), cap.a, weights, 0};
        float bestDistance = (best.cloth - best.capsule).length2();
        auto consider = [&](const btVector3& w, float s) {
            const auto cloth = BannerTrianglePoint(tri, w), capsule = cap.a + axis * s;
            const float distance = (cloth - capsule).length2();
            if (distance < bestDistance) {
                bestDistance = distance;
                best = {cloth, capsule, w, s};
            }
        };
        consider(BannerClosestTriangle(cap.b, tri), 1);
        for (int edge = 0; edge < 3; ++edge) {
            const int next = (edge + 1) % 3;
            const auto e = tri[next] - tri[edge], r = cap.a - tri[edge];
            const float a = axis.length2(), b = axis.dot(e), c = e.length2(), d = axis.dot(r), f = e.dot(r);
            float s = 0, t = 0;
            if (a < 1e-8f) {
                t = c > 1e-8f ? std::clamp(f / c, 0.0f, 1.0f) : 0;
            } else if (c < 1e-8f) {
                s = std::clamp(-d / a, 0.0f, 1.0f);
            } else {
                const float denominator = a * c - b * b;
                s = denominator > 1e-8f ? std::clamp((b * f - c * d) / denominator, 0.0f, 1.0f) : 0;
                t = (b * s + f) / c;
                if (t < 0) {
                    t = 0;
                    s = std::clamp(-d / a, 0.0f, 1.0f);
                } else if (t > 1) {
                    t = 1;
                    s = std::clamp((b - d) / a, 0.0f, 1.0f);
                }
            }
            btVector3 w(0, 0, 0);
            w[edge] = 1 - t;
            w[next] = t;
            consider(w, s);
        }
        return best;
    }

    struct BannerSweptActorContact {
        btVector3 weights, normal;
        float axisFraction = 0, fraction = 0;
    };

    inline bool SweepBannerActorTriangle(const BannerActorCapsule& oldCap, const BannerActorCapsule& cap,
                                         const std::array<btVector3, 3>& oldTri, const std::array<btVector3, 3>& tri,
                                         BannerSweptActorContact& result) {
        const float radius = std::max(oldCap.radius, cap.radius);
        for (int axis = 0; axis < 3; ++axis) {
            float tmin = tri[0][axis], tmax = tmin;
            for (int i = 0; i < 3; ++i) {
                tmin = std::min({tmin, tri[i][axis], oldTri[i][axis]});
                tmax = std::max({tmax, tri[i][axis], oldTri[i][axis]});
            }
            const float cmin = std::min({oldCap.a[axis], oldCap.b[axis], cap.a[axis], cap.b[axis]}) - radius;
            const float cmax = std::max({oldCap.a[axis], oldCap.b[axis], cap.a[axis], cap.b[axis]}) + radius;
            if (tmin > cmax || tmax < cmin) {
                return false;
            }
        }
        float clothMotion = 0;
        for (int i = 0; i < 3; ++i) {
            clothMotion = std::max(clothMotion, (tri[i] - oldTri[i]).length());
        }
        const float speed = clothMotion + std::max((cap.a - oldCap.a).length(), (cap.b - oldCap.b).length());
        float time = 0;
        for (int iteration = 0; iteration < 160; ++iteration) {
            std::array<btVector3, 3> moving;
            for (int i = 0; i < 3; ++i) {
                moving[i] = oldTri[i].lerp(tri[i], time);
            }
            const BannerActorCapsule movingCap{oldCap.a.lerp(cap.a, time), oldCap.b.lerp(cap.b, time), radius};
            const auto closest = BannerClosestCapsuleTriangle(movingCap, moving);
            auto normal = closest.cloth - closest.capsule;
            const float distance = normal.length();
            if (distance <= radius + 0.01f) {
                if (distance > 0.0001f) {
                    normal /= distance;
                } else {
                    normal = (moving[1] - moving[0]).cross(moving[2] - moving[0]);
                    if (normal.length2() < 1e-8f) {
                        return false;
                    }
                    normal.normalize();
                    const auto relative = (cap.a - oldCap.a).lerp(cap.b - oldCap.b, closest.axisFraction) -
                                          BannerTrianglePoint(tri, closest.weights) +
                                          BannerTrianglePoint(oldTri, closest.weights);
                    if (normal.dot(relative) < 0) {
                        normal = -normal;
                    }
                }
                result = {closest.weights, normal, closest.axisFraction, time};
                return true;
            }
            if (speed < 1e-8f) {
                return false;
            }
            time += (distance - radius) / speed;
            if (time > 1) {
                return false;
            }
        }
        return false;
    }
}

namespace hdt {
    struct BannerActorShape {
        BannerActorCapsule capsule;
        std::uintptr_t identity;
        RE::EnchantmentItem* enchantment = nullptr;
        RE::NiPointer<RE::NiAVObject> node;
        btVector3 localA{0, 0, 0}, localB{0, 0, 0};
        float localRadius = 0;
        bool sweep = false;
    };

    inline void BannerAttachCapsuleNode(BannerActorShape& shape, RE::NiAVObject* node, bool sweep) {
        if (!node || !std::isfinite(node->world.scale) || node->world.scale <= 0) {
            return;
        }
        const auto inverse = node->world.rotate.Transpose();
        auto local = [&](const btVector3& world) {
            const auto point = inverse * (RE::NiPoint3(world.x(), world.y(), world.z()) - node->world.translate);
            return btVector3(point.x, point.y, point.z) / node->world.scale;
        };
        shape.node = RE::NiPointer<RE::NiAVObject>(node);
        shape.localA = local(shape.capsule.a);
        shape.localB = local(shape.capsule.b);
        shape.localRadius = shape.capsule.radius / node->world.scale;
        shape.sweep = sweep;
    }

    inline bool BannerActorCanSweep(const BannerActorShape& before, const BannerActorShape& current) {
        return before.identity == current.identity &&
               std::max((before.capsule.a - current.capsule.a).length2(),
                        (before.capsule.b - current.capsule.b).length2()) < 2048.0f * 2048.0f;
    }

    // The smaller of the world and body-relative speeds, so walking, turning and looking around are not swings.
    inline float BannerSwingSpeed(const BannerActorCapsule& before, const BannerActorCapsule& current,
                                  const BannerActorCapsule& localBefore, const BannerActorCapsule& localCurrent,
                                  float elapsed) {
        const float a = std::min((current.a - before.a).length(), (localCurrent.a - localBefore.a).length());
        const float b = std::min((current.b - before.b).length(), (localCurrent.b - localBefore.b).length());
        return std::max(a, b) / elapsed;
    }

    struct BannerSwingGate {
        bool active = false;
        unsigned fastFrames = 0;
        float slowTime = 0;

        // Units per second at the weapon's fastest end; one unit is about 1.4 cm.
        static constexpr float kStartSpeed = 210.0f, kStopSpeed = 105.0f, kTrackingJump = 4000.0f;
        static constexpr float kStopSeconds = 0.05f;

        // Returns true when a new swing starts.
        bool update(float speed, float elapsed) {
            if (!std::isfinite(speed) || speed > kTrackingJump) {
                fastFrames = 0;
                return false;
            }
            if (active) {
                slowTime = speed < kStopSpeed ? slowTime + elapsed : 0;
                if (slowTime >= kStopSeconds) {
                    *this = {};
                }
                return false;
            }
            fastFrames = speed >= kStartSpeed ? fastFrames + 1 : 0;
            active = fastFrames >= 2;
            return active;
        }
    };

    inline bool MakeBannerWeaponCapsule(const btVector3& minimum, const btVector3& maximum, const btTransform& world,
                                        float scale, BannerActorCapsule& capsule) {
        const auto extent = maximum - minimum;
        if (!std::isfinite(scale) || scale <= 0 || extent.x() < 0 || extent.y() < 0 || extent.z() < 0) {
            return false;
        }
        int axis = 0;
        if (extent.y() > extent[axis]) {
            axis = 1;
        }
        if (extent.z() > extent[axis]) {
            axis = 2;
        }
        if (extent[axis] < 2 || extent[axis] * scale > 600) {
            return false;
        }
        const float widthA = extent[(axis + 1) % 3] * 0.5f, widthB = extent[(axis + 2) % 3] * 0.5f;
        const float radius =
            std::min(extent[axis] * 0.5f, std::clamp(std::sqrt(widthA * widthA + widthB * widthB), 1.5f, 8.0f));
        auto a = (minimum + maximum) * 0.5f, b = a;
        a[axis] = minimum[axis] + radius;
        b[axis] = maximum[axis] - radius;
        capsule = {world * (a * scale), world * (b * scale), radius * scale + 0.5f};
        return true;
    }
}

namespace BP {
    class BannerVisibilityCache {
        std::unordered_map<const RE::hkpCollidable*, bool> values;

    public:
        void clear() {
            values.clear();
        }

        template <class Query> bool accepts(const RE::hkpCollidable& root, Query query) {
            if (auto it = values.find(&root); it != values.end()) {
                return it->second;
            }
            const bool result = query(root);
            if (values.size() < 1024) {
                values.emplace(&root, result);
            }
            return result;
        }
    };

    inline thread_local BannerVisibilityCache bannerVisibilityCache;

    inline void BeginBannerWorldQueries() {
        bannerVisibilityCache.clear();
    }

    inline bool SolidBannerLayer(RE::COL_LAYER layer) {
        using L = RE::COL_LAYER;
        switch (layer) {
            case L::kStatic:
            case L::kAnimStatic:
            case L::kTransparent:
            case L::kClutter:
            case L::kWeapon:
            case L::kTrees:
            case L::kProps:
            case L::kTerrain:
            case L::kTrap:
            case L::kGround:
            case L::kDebrisSmall:
            case L::kDebrisLarge:
            case L::kTransparentSmall:
            case L::kTransparentSmallAnim:
                return true;
            default:
                return false;
        }
    }

    inline bool SolidBannerFilter(const RE::CFilter& filter) {
        return !(filter.filter & RE::CFilter::Flags::kNoCollision) &&
               SolidBannerLayer(static_cast<RE::COL_LAYER>(filter.filter & RE::CFilter::Flags::kLayerMask));
    }

    inline bool SolidBannerRoot(const RE::hkpCollidable& root) {
        return root.broadPhaseHandle.type == static_cast<int>(RE::hkpWorldObject::BroadPhaseType::kEntity) &&
               SolidBannerFilter(root.broadPhaseHandle.collisionFilterInfo);
    }

    struct AcceptBannerCollision {
        bool operator()(const RE::hkpCollidable&) const {
            return true;
        }
    };

    template <class Query, class Accept = AcceptBannerCollision>
    bool PickBannerSolidQuery(RE::bhkPickData& pick, Query query, Accept accept = {}) {
        const auto from = pick.rayInput.from;
        const auto originalRay = pick.ray;
        const auto delta = pick.rayInput.to - from;
        alignas(16) float d[4];
        _mm_store_ps(d, delta.quad);
        const float length = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        const float epsilon = std::clamp(.0001f / std::max(length, .0001f), .000001f, .001f);
        float offset = 0;
        auto restore = [&]() {
            pick.rayInput.from = from;
            pick.ray = originalRay;
        };
        for (int skipped = 0; skipped < 8; ++skipped) {
            pick.rayOutput.Reset();
            query(pick);
            if (!pick.rayOutput.HasHit()) {
                restore();
                return false;
            }
            const float hit = offset + (1 - offset) * pick.rayOutput.hitFraction;
            if (SolidBannerRoot(*pick.rayOutput.rootCollidable) && accept(*pick.rayOutput.rootCollidable)) {
                pick.rayOutput.hitFraction = hit;
                restore();
                return true;
            }
            offset = std::max(hit + epsilon, offset + epsilon);
            if (offset >= 1) {
                break;
            }
            pick.rayInput.from = from + delta * RE::hkVector4(offset);
            pick.ray = pick.rayInput.to - pick.rayInput.from;
        }
        pick.rayOutput.Reset();
        restore();
        return false;
    }

    inline bool PickBannerSolid(RE::bhkWorld* world, RE::bhkPickData& pick) {
        return PickBannerSolidQuery(
            pick,
            [&](RE::bhkPickData& ray) {
                world->PickObject(ray);
            },
            [](const RE::hkpCollidable& root) {
                return bannerVisibilityCache.accepts(root, [](const RE::hkpCollidable& candidate) {
                    auto* ref = RE::TESHavokUtilities::FindCollidableRef(candidate);
                    auto* object = ref ? ref->Get3D() : nullptr;
                    for (auto* node = object; node; node = node->parent) {
                        if (node->GetAppCulled()) {
                            return false;
                        }
                    }
                    return true;
                });
            });
    }
}

#endif
