#include "BannerCollision.h"
#include "BannerRuntime.h"
#include "PhysicsBone.h"

namespace hdt {
    namespace {
        // VR keeps a first and a third person weapon model; the one in the player's hand is the one that swings.
        const RE::BipedAnim* HeldWeaponBiped(RE::PlayerCharacter* player) {
            const auto* nodes = player->GetVRNodeData();
            const RE::BipedAnim* held = nullptr;
            float gap = -1.0f;
            for (const bool firstPerson : {false, true}) {
                const auto* biped = player->GetBiped(firstPerson).get();
                if (!biped || !nodes) {
                    continue;
                }
                for (const auto& part : biped->objects) {
                    const auto* weapon = part.item ? part.item->As<RE::TESObjectWEAP>() : nullptr;
                    if (!weapon || !weapon->IsMelee() || !part.partClone || part.partClone->GetAppCulled()) {
                        continue;
                    }
                    for (const auto& hand : {nodes->LeftMeleeWeaponOffsetNode, nodes->RightMeleeWeaponOffsetNode}) {
                        if (!hand) {
                            continue;
                        }
                        const float distance =
                            part.partClone->world.translate.GetDistance(hand->world.translate);
                        if (gap < 0 || distance < gap) {
                            gap = distance;
                            held = biped;
                        }
                    }
                }
            }
            return held ? held : player->GetCurrentBiped().get();
        }

        BannerActorCapsule BannerLocalCapsule(const BannerActorCapsule& capsule, const RE::NiTransform& root) {
            const auto inverse = root.rotate.Transpose();
            const auto origin = convertNi(root.translate);
            return {convertNi(inverse * convertBt(capsule.a - origin)),
                    convertNi(inverse * convertBt(capsule.b - origin)), capsule.radius};
        }
    }

    void BannerRuntime::DetectBannerActorHits() {
        if (m_loading || m_bannerInstances.empty()) {
            ClearActorCaches();
            return;
        }
        if (!RE::UI::GetSingleton() || RE::UI::GetSingleton()->GameIsPaused()) {
            return;
        }
        auto* player = RE::PlayerCharacter::GetSingleton();
        if (!player) {
            return;
        }
        auto& actors = m_hitActors;
        auto& previous = m_hitPrevious;
        auto& poseNames = m_poseNames;
        auto& poseGeneration = m_poseGeneration;
        const float dt = std::clamp(RE::GetSecondsSinceLastFrame(), 0.001f, 0.25f);
        m_hitScan -= dt;
        if (m_hitScan <= 0) {
            actors.clear();
            m_hitScan = 0.25f;
            ++poseGeneration;
            if (auto* tes = RE::TES::GetSingleton()) {
                tes->ForEachReferenceInRange(player, kBannerActivationRadius, [&](RE::TESObjectREFR* ref) {
                    if (ref->As<RE::Actor>() && ref->Get3D2() && !ref->IsDisabled()) {
                        actors.push_back(ref->GetHandle());
                    }
                    return RE::BSContainer::ForEachResult::kContinue;
                });
            }
            if (std::none_of(actors.begin(), actors.end(), [&](const auto& handle) {
                    return handle.get().get() == player;
                })) {
                actors.push_back(player->GetHandle());
            }
        }

        struct Segment {
            const char* a;
            const char* b;
            float radius;
        };

        static const Segment segments[] = {{"NPC Pelvis [Pelv]", "NPC Spine1 [Spn1]", 11},
                                           {"NPC Spine1 [Spn1]", "NPC Neck [Neck]", 13},
                                           {"NPC Head [Head]", "NPC Head [Head]", 8},
                                           {"NPC Neck [Neck]", "NPC Head [Head]", 4.25f},
                                           {"NPC L UpperArm [LUar]", "NPC L Forearm [LLar]", 5},
                                           {"NPC L Forearm [LLar]", "NPC L Hand [LHnd]", 4},
                                           {"NPC R UpperArm [RUar]", "NPC R Forearm [RLar]", 5},
                                           {"NPC R Forearm [RLar]", "NPC R Hand [RHnd]", 4},
                                           {"NPC L Thigh [LThg]", "NPC L Calf [LClf]", 7},
                                           {"NPC L Calf [LClf]", "NPC L Foot [Lft ]", 5},
                                           {"NPC R Thigh [RThg]", "NPC R Calf [RClf]", 7},
                                           {"NPC R Calf [RClf]", "NPC R Foot [Rft ]", 5}};
        std::unordered_map<RE::FormID, std::vector<BannerActorShape>> next, colliders;
        for (const auto& handle : actors) {
            const auto ref = handle.get();
            if (!ref || ref->IsDisabled()) {
                continue;
            }
            auto* root = ref->Get3D2();
            if (!root) {
                continue;
            }
            const float scale = std::clamp(root->world.scale, 0.1f, 10.0f);
            std::vector<BannerActorShape> capsules;
            auto& pose = poseNames[ref->GetFormID()];
            if (pose.root.get() != root || pose.generation != poseGeneration) {
                pose.root = hdt::make_nismart(root);
                pose.generation = poseGeneration;
                for (size_t i = 0; i < std::size(segments); ++i) {
                    pose.nodes[i * 2] = hdt::make_nismart(root->GetObjectByName(segments[i].a));
                    pose.nodes[i * 2 + 1] = hdt::make_nismart(root->GetObjectByName(segments[i].b));
                }
                pose.headgear.clear();
                if (auto* actor = ref->As<RE::Actor>()) {
                    if (const auto& worn = actor->GetBiped(false); worn) {
                        std::unordered_set<RE::NiAVObject*> visited;
                        auto collect = [&](auto&& self, RE::NiAVObject* object) -> void {
                            if (!object || pose.headgear.size() >= 32 || !visited.insert(object).second) {
                                return;
                            }
                            if (object->AsGeometry()) {
                                pose.headgear.push_back(hdt::make_nismart(object));
                            }
                            if (auto* node = object->AsNode()) {
                                for (auto& child : node->GetChildren()) {
                                    self(self, child.get());
                                }
                            }
                        };
                        for (const auto& part : worn->objects) {
                            auto* armor = part.item ? part.item->As<RE::TESObjectARMO>() : nullptr;
                            using Slot = RE::BGSBipedObjectForm::BipedObjectSlot;
                            if (armor && armor->GetSlotMask().any(Slot::kHead, Slot::kHair, Slot::kLongHair,
                                                                  Slot::kCirclet, Slot::kEars)) {
                                collect(collect, part.partClone.get());
                            }
                        }
                    }
                }
            }
            size_t segmentIndex = 0;
            for (const auto& segment : segments) {
                auto* a = pose.nodes[segmentIndex++].get();
                auto* b = pose.nodes[segmentIndex++].get();
                if (!a || !b) {
                    continue;
                }
                const auto pa = a->world.translate, pb = b->world.translate;
                BannerActorCapsule contact{convertNi(pa), convertNi(pb), segment.radius * scale + 0.75f};
                if (std::string_view(segment.a) == "NPC Head [Head]") {
                    const auto* neck = pose.nodes[3].get();
                    contact =
                        MakeBannerHeadCapsule(convertNi(pa), neck ? convertNi(neck->world.translate) : convertNi(pa),
                                              convertNi(root->world.rotate * RE::NiPoint3(0, 0, 1)), scale);
                    for (const auto& gear : pose.headgear) {
                        const auto& bound = gear->worldBound;
                        ExpandBannerHeadForEquipment(contact, convertNi(pa), convertNi(bound.center), bound.radius,
                                                     scale);
                    }
                }
                capsules.push_back({contact, reinterpret_cast<std::uintptr_t>(a)});
                BannerAttachCapsuleNode(capsules.back(), a, false);
            }
            const size_t bodyCapsuleCount = capsules.size();
            if (auto* actor = ref->As<RE::Actor>();
                actor && actor->AsActorState()->GetWeaponState() == RE::WEAPON_STATE::kDrawn) {
                const bool vrPlayer = REL::Module::IsVR() && actor == player;
                const auto* biped = vrPlayer ? HeldWeaponBiped(player) : actor->GetCurrentBiped().get();
                if (biped) {
                    auto* left = actor->GetEquippedObject(true);
                    auto* right = actor->GetEquippedObject(false);
                    std::unordered_set<RE::NiAVObject*> visited;
                    for (const auto& part : biped->objects) {
                        auto* weapon = part.item ? part.item->As<RE::TESObjectWEAP>() : nullptr;
                        auto* model = part.partClone.get();
                        if (!weapon || !weapon->IsMelee() || (part.item != left && part.item != right) || !model ||
                            model->GetAppCulled() || !visited.insert(model).second) {
                            continue;
                        }
                        const auto& lower = weapon->boundData.boundMin;
                        const auto& upper = weapon->boundData.boundMax;
                        btTransform world;
                        world.setIdentity();
                        world.setOrigin(convertNi(model->world.translate));
                        const auto x = convertNi(model->world.rotate * RE::NiPoint3(1, 0, 0));
                        const auto y = convertNi(model->world.rotate * RE::NiPoint3(0, 1, 0));
                        const auto z = convertNi(model->world.rotate * RE::NiPoint3(0, 0, 1));
                        world.setBasis(btMatrix3x3(x.x(), y.x(), z.x(), x.y(), y.y(), z.y(), x.z(), y.z(), z.z()));
                        BannerActorCapsule capsule;
                        if (MakeBannerWeaponCapsule(btVector3(lower.x, lower.y, lower.z),
                                                    btVector3(upper.x, upper.y, upper.z), world, model->world.scale,
                                                    capsule)) {
                            const auto identity = reinterpret_cast<std::uintptr_t>(model) ^
                                                  (static_cast<std::uintptr_t>(weapon->GetFormID()) << 32);
                            const bool leftHand =
                                part.item == left &&
                                (part.item != right || &part == &biped->objects[RE::BIPED_OBJECT::kShield]);
                            auto* entry = actor->GetEquippedEntryData(leftHand);
                            auto* enchantment = entry ? entry->GetEnchantment() : nullptr;
                            const auto charge = entry ? entry->GetEnchantmentCharge() : std::nullopt;
                            if (charge && (!std::isfinite(*charge) || *charge <= 0)) {
                                enchantment = nullptr;
                            }
                            capsules.push_back({capsule, identity, enchantment});
                            BannerAttachCapsuleNode(capsules.back(), model, true);
                        }
                    }
                }
            }
            if (capsules.empty()) {
                continue;
            }
            const auto old = previous.find(ref->GetFormID());
            const auto* attacker = ref->As<RE::Actor>();
            auto& attackCycle = m_bannerAttackCycles[ref->GetFormID()];
            // Swinging a VR controller does not set the attack state.
            if (REL::Module::IsVR() && attacker == player) {
                float speed = 0;
                if (old != previous.end() && attackCycle.hasRoot) {
                    for (size_t i = bodyCapsuleCount; i < std::min(capsules.size(), old->second.size()); ++i) {
                        if (BannerActorCanSweep(old->second[i], capsules[i])) {
                            const auto &before = old->second[i].capsule, &current = capsules[i].capsule;
                            speed = std::max(speed, BannerSwingSpeed(before, current,
                                                                     BannerLocalCapsule(before, attackCycle.root),
                                                                     BannerLocalCapsule(current, root->world), dt));
                        }
                    }
                }
                attackCycle.root = root->world;
                attackCycle.hasRoot = true;
                if (attackCycle.swing.update(speed, dt)) {
                    ++attackCycle.serial;
                }
            }
            const bool attacking = attacker && (attacker->IsAttacking() || attackCycle.swing.active);
            const auto attackState = attacker ? attacker->GetAttackState() : RE::ATTACK_STATE_ENUM::kNone;
            if (attacking && !attackCycle.swing.active && (!attackCycle.attacking ||
                              (attackState == RE::ATTACK_STATE_ENUM::kDraw && attackCycle.state != attackState) ||
                              (attackState == RE::ATTACK_STATE_ENUM::kSwing && attackCycle.state != attackState &&
                               attackCycle.state != RE::ATTACK_STATE_ENUM::kDraw))) {
                ++attackCycle.serial;
            }
            attackCycle.state = attackState;
            attackCycle.attacking = attacking;
            bool nearBanner = false;
            const bool sweepWeapons = BP::Settings::bEnableDegradation && attacking && capsules.size() > bodyCapsuleCount;
            BannerBounds actorBounds;
            for (const auto& shape : capsules) {
                actorBounds.include(shape.capsule.a, shape.capsule.radius);
                actorBounds.include(shape.capsule.b, shape.capsule.radius);
            }
            if (old != previous.end()) {
                for (const auto& shape : old->second) {
                    actorBounds.include(shape.capsule.a, shape.capsule.radius);
                    actorBounds.include(shape.capsule.b, shape.capsule.radius);
                }
            }
            for (auto& banner : m_bannerInstances) {
                const unsigned gridStep = BannerGridStep(banner.bones);
                const auto owner = banner.reference.get();
                if (!owner || !banner.pose.captured) {
                    continue;
                }
                const auto delta = owner->GetPosition() - ref->GetPosition();
                if (delta.x * delta.x + delta.y * delta.y + delta.z * delta.z > 600.0f * 600.0f) {
                    continue;
                }
                nearBanner = true;
                if (!sweepWeapons) {
                    for (size_t index = 0; index < banner.bones.size(); ++index) {
                        if (banner.bones[index]) {
                            banner.previousPositions[index] = banner.pose.position[index];
                        }
                    }
                    banner.worldContactInitialized = true;
                    continue;
                }
                std::array<BP::Bone, 88> bones{};
                std::array<btVector3, 88> positions{}, starts{};
                for (size_t index = 0; index < bones.size(); ++index) {
                    bones[index] = banner.bones[index];
                    if (!bones[index]) {
                        continue;
                    }
                    positions[index] = banner.pose.position[index];
                    starts[index] = banner.worldContactInitialized ? banner.previousPositions[index] : positions[index];
                    if ((positions[index] - starts[index]).length2() > 2048.0f * 2048.0f) {
                        starts[index] = positions[index];
                    }
                }
                const auto observed = positions;
                BannerBounds clothBounds;
                for (size_t index = 0; index < bones.size(); ++index) {
                    if (bones[index]) {
                        clothBounds.include(positions[index], .1f);
                        clothBounds.include(starts[index], .1f);
                    }
                }

                if (!clothBounds.overlaps(actorBounds)) {
                    continue;
                }
                auto detect = [&](const std::array<size_t, 3>& indices, const BannerActorCapsule& before,
                                  const BannerActorCapsule& current, float elapsed, RE::EnchantmentItem* enchantment) {
                    if (!bones[indices[0]] || !bones[indices[1]] || !bones[indices[2]] ||
                        !banner.pose.whole(indices[0], indices[1], indices[2])) {
                        return;
                    }
                    const std::array<btVector3, 3> start{starts[indices[0]], starts[indices[1]], starts[indices[2]]};
                    const std::array<btVector3, 3> end{positions[indices[0]], positions[indices[1]],
                                                       positions[indices[2]]};
                    const std::array<uint8_t, 3> ids{static_cast<uint8_t>(indices[0]), static_cast<uint8_t>(indices[1]),
                                                     static_cast<uint8_t>(indices[2])};
                    BannerSweptActorContact contact;
                    if (!SweepBannerActorTriangle(before, current, start, end, contact)) {
                        return;
                    }
                    if (banner.damageApplied &&
                        !BannerDamageTrianglePointPresent(
                            ids, {contact.weights.x(), contact.weights.y(), contact.weights.z()}, banner.damageMask)) {
                        return;
                    }
                    if (std::max((current.a - before.a).length2(), (current.b - before.b).length2()) >
                        625.0f * elapsed * elapsed) {
                        auto* eligible = FindBannerStringData(banner.root.get(), "BP_BannerDamageShapes");
                        if (eligible && eligible->value && *eligible->value) {
                            auto* cell = owner->GetParentCell();
                            auto& state = m_bannerDamage[owner->GetFormID()];
                            state.reference = banner.reference;
                            state.cell = cell ? cell->GetFormID() : 0;
                            if (state.coverage[0].empty()) {
                                for (int stage = 1; stage <= 4; ++stage) {
                                    const auto name = "BP_BannerDamageMask" + std::to_string(stage);
                                    if (auto* mask = FindBannerStringData(banner.root.get(), name.c_str());
                                        mask && mask->value) {
                                        state.coverage[stage - 1] = mask->value;
                                    }
                                }
                            }
                            const bool freshHit =
                                state.lastHitActor != ref->GetFormID() || state.lastHitSwing != attackCycle.serial;
                            RegisterBannerWeaponHit(state.hits, state.lastHitActor, state.lastHitSwing,
                                                    ref->GetFormID(), attackCycle.serial);
                            if (freshHit) {
                                state.lastHitActor = ref->GetFormID();
                                state.lastHitSwing = attackCycle.serial;
                                if (indices[0] < 75) {
                                    ApplyBannerEnchantmentHit(enchantment, banner.reference);
                                }
                            }
                            QueueBannerTear(owner->GetFormID(), before.a, before.b, current.a, current.b, state.hits);
                        }
                    }
                };
                for (size_t i = bodyCapsuleCount; i < capsules.size(); ++i) {
                    auto before = capsules[i].capsule;
                    if (old != previous.end() && i < old->second.size() &&
                        BannerActorCanSweep(old->second[i], capsules[i])) {
                        before = old->second[i].capsule;
                    }
                    if (std::max((capsules[i].capsule.a - before.a).length2(),
                                 (capsules[i].capsule.b - before.b).length2()) <= 625.0f * dt * dt) {
                        continue;
                    }
                    for (size_t row = 0; row < 14; row += gridStep) {
                        for (size_t col = 0; col < 4; col += gridStep) {
                            const size_t a = row * 5 + col, b = a + gridStep, c = a + 5 * gridStep, d = c + gridStep;
                            detect({a, b, c}, before, capsules[i].capsule, dt, capsules[i].enchantment);
                            detect({b, d, c}, before, capsules[i].capsule, dt, capsules[i].enchantment);
                        }
                    }
                    for (size_t index = 75; index < 88; ++index) {
                        if (!bones[index] || banner.pose.fixed[index]) {
                            continue;
                        }
                        detect({index, index, index}, before, capsules[i].capsule, dt, capsules[i].enchantment);
                    }
                }
                for (size_t index = 0; index < bones.size(); ++index) {
                    if (bones[index]) {
                        banner.previousPositions[index] = observed[index];
                    }
                }
                banner.worldContactInitialized = true;
            }
            if (nearBanner) {
                colliders.emplace(ref->GetFormID(), capsules);
            }
            next.emplace(ref->GetFormID(), std::move(capsules));
        }
        previous = std::move(next);
        m_colliderShapes = std::move(colliders);
        for (auto it = poseNames.begin(); it != poseNames.end();) {
            if (!previous.contains(it->first)) {
                it = poseNames.erase(it);
            } else {
                ++it;
            }
        }
        for (auto& [id, cycle] : m_bannerAttackCycles) {
            if (!previous.contains(id)) {
                cycle.attacking = false;
                cycle.state = RE::ATTACK_STATE_ENUM::kNone;
            }
        }
    }

    void BannerRuntime::ClearActorCaches() {
        m_hitActors.clear();
        m_hitPrevious.clear();
        m_poseNames.clear();
        m_colliderShapes.clear();
        m_hitScan = 0;
    }

    void BannerRuntime::RemoveActorColliders() {
        if (auto* api = BP::api()) {
            for (const auto& [id, entries] : m_actorColliders) {
                for (const auto& entry : entries) {
                    api->removeCapsuleCollider(entry.handle);
                }
            }
        }
        m_actorColliders.clear();
    }

    void BannerRuntime::SyncActorColliders() {
        auto* api = BP::api();
        if (!api) {
            return;
        }
        if (m_loading || m_bannerInstances.empty()) {
            RemoveActorColliders();
            m_colliderShapes.clear();
            return;
        }
        auto distinct = [](const btVector3& x, const btVector3& y, float tolerance) {
            return (x - y).length2() > tolerance * tolerance;
        };
        std::vector<std::pair<float, RE::FormID>> order;
        const auto* player = RE::PlayerCharacter::GetSingleton();
        const auto here = player ? convertNi(player->GetPosition()) : btVector3(0, 0, 0);
        for (const auto& [id, shapes] : m_colliderShapes) {
            float distance = std::numeric_limits<float>::max();
            for (const auto& shape : shapes) {
                distance = std::min(distance, (shape.capsule.a - here).length2());
            }
            order.emplace_back(id == 0x14 ? -1.f : distance, id);
        }
        std::sort(order.begin(), order.end());
        constexpr size_t kMaxColliderActors = 4;
        if (order.size() > kMaxColliderActors) {
            order.resize(kMaxColliderActors);
        }
        std::unordered_set<RE::FormID> wanted;
        for (const auto& [rank, id] : order) {
            wanted.insert(id);
        }
        for (auto it = m_actorColliders.begin(); it != m_actorColliders.end();) {
            if (wanted.contains(it->first)) {
                ++it;
                continue;
            }
            for (const auto& entry : it->second) {
                api->removeCapsuleCollider(entry.handle);
            }
            it = m_actorColliders.erase(it);
        }
        for (const auto& [rank, id] : order) {
            const auto& shapes = m_colliderShapes.at(id);
            auto& entries = m_actorColliders[id];
            std::vector<ActorCollider> kept;
            for (const auto& shape : shapes) {
                if (!shape.node) {
                    continue;
                }
                auto found = std::find_if(entries.begin(), entries.end(), [&](const ActorCollider& entry) {
                    return entry.identity == shape.identity && entry.node == shape.node;
                });
                if (found != entries.end()) {
                    if (distinct(found->a, shape.localA, .5f) || distinct(found->b, shape.localB, .5f) ||
                        std::abs(found->radius - shape.localRadius) > .1f) {
                        api->setCapsuleCollider(found->handle, BP::ToVec3(shape.localA), BP::ToVec3(shape.localB),
                                                shape.localRadius);
                        found->a = shape.localA;
                        found->b = shape.localB;
                        found->radius = shape.localRadius;
                    }
                    kept.push_back(std::move(*found));
                    entries.erase(found);
                    continue;
                }
                hdt::CapsuleColliderDesc desc;
                desc.node = shape.node.get();
                desc.a = BP::ToVec3(shape.localA);
                desc.b = BP::ToVec3(shape.localB);
                desc.radius = shape.localRadius;
                desc.sweep = shape.sweep;
                if (const auto handle = api->addCapsuleCollider(desc)) {
                    kept.push_back({shape.identity, handle, shape.node, shape.localA, shape.localB, shape.localRadius});
                }
            }
            for (const auto& stale : entries) {
                api->removeCapsuleCollider(stale.handle);
            }
            entries = std::move(kept);
        }
    }
}
