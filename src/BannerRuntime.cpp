#include "BannerRuntime.h"
#include "BannerConfig.h"
#include "PhysicsBone.h"
#include "FSMPBridge.h"

namespace {
    float BannerBoundDistanceSquared(RE::BSMultiBound* bound, const RE::NiPoint3& point) {
        auto* box = bound && bound->data ? netimmerse_cast<RE::BSMultiBoundAABB*>(bound->data.get()) : nullptr;
        if (!box || box->size.x < 0 || box->size.y < 0 || box->size.z < 0) {
            return std::numeric_limits<float>::infinity();
        }
        auto delta = point - box->center;
        if (auto* oriented = netimmerse_cast<RE::BSMultiBoundOBB*>(box)) {
            delta = oriented->rotation.Transpose() * delta;
        }
        delta.x = std::max(std::abs(delta.x) - box->size.x, 0.0f);
        delta.y = std::max(std::abs(delta.y) - box->size.y, 0.0f);
        delta.z = std::max(std::abs(delta.z) - box->size.z, 0.0f);
        return delta.SqrLength();
    }

    RE::BSMultiBoundRoom* NearestBannerRoom(const RE::BSTArray<RE::NiPointer<RE::BSMultiBoundRoom>>& rooms,
                                            const RE::NiPoint3& center, float range) {
        if (!std::isfinite(range) || range <= 0) {
            return nullptr;
        }
        RE::BSMultiBoundRoom* selected = nullptr;
        float nearest = range * range;
        bool tied = false;
        for (const auto& room : rooms) {
            if (!room) {
                continue;
            }
            float distance = BannerBoundDistanceSquared(room->GetRuntimeData().multiBound.get(), center);
            for (const auto& joined : room->GetMultiBoundRoomRuntimeData().joinedMultiBoundList) {
                distance = std::min(distance, BannerBoundDistanceSquared(joined.get(), center));
            }
            if (!std::isfinite(distance)) {
                continue;
            }
            if (distance < nearest) {
                selected = room.get();
                nearest = distance;
                tied = false;
            } else if (distance == nearest && selected && selected != room.get()) {
                tied = true;
            }
        }
        return tied ? nullptr : selected;
    }

    bool BannerRoomContains(RE::BSMultiBoundRoom* room, const RE::NiPoint3& point) {
        auto* bound = room ? room->GetRuntimeData().multiBound.get() : nullptr;
        if (!bound) {
            return false;
        }
        if (bound->QWithinPoint(point)) {
            return true;
        }
        for (const auto& joined : room->GetMultiBoundRoomRuntimeData().joinedMultiBoundList) {
            if (joined && joined->QWithinPoint(point)) {
                return true;
            }
        }
        return false;
    }

    RE::BSMultiBoundRoom* SelectBannerRoom(const RE::BSTArray<RE::NiPointer<RE::BSMultiBoundRoom>>& rooms,
                                           RE::BSMultiBoundRoom* current, const RE::NiPoint3& anchor,
                                           const RE::NiPoint3& center) {
        std::vector<RE::BSMultiBoundRoom*> centers, anchors;
        for (const auto& room : rooms) {
            auto* bound = room ? room->GetRuntimeData().multiBound.get() : nullptr;
            if (!bound) {
                continue;
            }
            if (BannerRoomContains(room.get(), center)) {
                centers.push_back(room.get());
            }
            if (BannerRoomContains(room.get(), anchor)) {
                anchors.push_back(room.get());
            }
        }
        if (std::find(centers.begin(), centers.end(), current) != centers.end()) {
            return current;
        }
        if (centers.size() == 1) {
            return centers.front();
        }
        if (centers.empty() && anchors.size() == 1) {
            return anchors.front();
        }
        const auto& candidates = centers.empty() ? anchors : centers;
        RE::BSMultiBoundRoom* selected = nullptr;
        float nearest = std::numeric_limits<float>::max();
        bool tied = false;
        for (auto* room : candidates) {
            auto* bound = room->GetRuntimeData().multiBound.get();
            if (!bound || !bound->data) {
                continue;
            }
            RE::NiBound roomBound;
            bound->data->GetNiBound(&roomBound);
            const auto delta = center - roomBound.center;
            const float distance = delta.SqrLength();
            if (!std::isfinite(distance)) {
                continue;
            }
            if (distance < nearest) {
                nearest = distance;
                selected = room;
                tied = false;
            } else if (distance == nearest && selected != room) {
                tied = true;
            }
        }
        return tied ? nullptr : selected;
    }
}

namespace hdt {
    BannerRuntime& BannerRuntime::GetSingleton() {
        static BannerRuntime runtime;
        return runtime;
    }

    void BannerRuntime::DestroyBannerSystem(hdt::IPluginSystem* system) {
        if (!system) {
            return;
        }
        std::erase_if(m_pendingFields, [system](const auto& pending) {
            return pending.first == system;
        });
        {
            std::lock_guard guard(m_windLock);
            m_windSystems.erase(system);
        }
        system->destroy();
        // The game can reuse the model, and the next wall check and system start from its nodes.
        if (const auto saved = m_savedPoses.extract(system)) {
            for (const auto& [node, local] : saved.mapped()) {
                node->local = local;
            }
            for (const auto& [node, local] : saved.mapped()) {
                if (node->parent) {
                    RE::NiUpdateData updateData;
                    node->UpdateWorldData(&updateData);
                }
            }
        }
    }

    void BannerRuntime::SaveBannerPose(hdt::IPluginSystem* system) {
        std::vector<std::pair<int, std::uint32_t>> order;
        for (std::uint32_t i = 0; i < system->boneCount(); ++i) {
            int depth = 0;
            for (const RE::NiAVObject* node = system->boneNode(i); node; node = node->parent) {
                ++depth;
            }
            if (depth) {
                order.emplace_back(depth, i);
            }
        }
        std::ranges::sort(order);
        auto& saved = m_savedPoses[system];
        saved.clear();
        for (const auto& [depth, index] : order) {
            auto* node = system->boneNode(index);
            saved.emplace_back(hdt::make_nismart(node), node->local);
        }
    }

    void BannerRuntime::PreStep() {
        std::lock_guard guard(m_windLock);
        for (const auto& [system, bones] : m_windSystems) {
            for (const auto& bone : bones) {
                hdt::Vec3 stock;
                if (!system->getWindForce(bone.index, stock)) {
                    continue;
                }
                const btVector3 force(stock.x, stock.y, stock.z);
                const float length = force.length();
                if (length <= 0.f) {
                    continue;
                }
                const float multiplier = BannerWindScaleFactor(system->getBoneScale(bone.index));
                const float edge = static_cast<float>(bone.column - 2);
                btVector3 side(1, 0, 0);
                hdt::BodyState body;
                if (system->getBodyState(bone.index, body)) {
                    const btQuaternion q(body.rotation.x, body.rotation.y, body.rotation.z, body.rotation.w);
                    side = quatRotate(q, btVector3(1, 0, 0));
                }
                const auto wind = force * multiplier;
                const auto extra = force * (multiplier - 1.0f) + wind * (edge * .225f) + side * (wind.length() * edge * .2f);
                system->applyCentralForce(bone.index, {extra.x(), extra.y(), extra.z()});
            }
        }
    }

    void BannerRuntime::BeforeFrame(bool gamePaused) {
        m_loading = BP::loading();
        if (m_loading) {
            m_wallChecks.clear();
            for (auto& instance : m_bannerInstances) {
                instance.calmSeconds = 0;
            }
        }
        m_stepIdle = gamePaused;
        BP::BeginBannerWorldQueries();
        SnapshotProjectiles();
        SyncAllBanners();
        ResolveBannerRooms();
        SyncBannerMagic();
        SyncBannerDamage();
        SyncActorColliders();
    }

    void BannerRuntime::BeforeWrite() {
        m_loading = BP::loading();
        if (m_loading) {
            m_pendingFields.clear();
            return;
        }
        BP::BeginBannerWorldQueries();
        ApplyBannerTuning();
        DetectBannerActorHits();
        for (const auto& [system, field] : m_pendingFields) {
            system->applyForceField(field);
            for (auto& instance : m_bannerInstances) {
                if (instance.system == system) {
                    instance.pullSeconds = kBannerPullSeconds;
                }
            }
        }
        m_pendingFields.clear();
        ApplyBannerArrowPins();
        ApplyBannerTearing();
        KeepBannersOffWalls();
    }

    void BannerRuntime::KeepBannersOffWalls() {
        // A bone that swings around a corner is let out over a few frames.
        constexpr float maxPush = 10.f;
        constexpr float maxSlope = .5f;
        constexpr int passes = 2;
        for (auto& instance : m_bannerInstances) {
            const auto& wall = instance.wall;
            const std::size_t step = BannerGridStep(instance.bones);
            if (!instance.system || !step || wall.side == 0) {
                continue;
            }
            const auto moved = [&](std::size_t pin, std::size_t bone) {
                const auto* node = instance.bones[bone] ? instance.bones[bone].node() : nullptr;
                return node && (node->world.translate - wall.pins[pin]).SqrLength() > 4.f;
            };
            if (moved(0, 0) || moved(1, 4)) {
                continue;
            }
            const auto origin = convertNi(wall.origin), xAxis = convertNi(wall.xAxis), zAxis = convertNi(wall.zAxis);
            const auto out = convertNi(wall.yAxis) * -wall.side;
            std::array<hdt::BodyState, 75> bodies{};
            std::array<btVector3, 75> positions{};
            std::array<bool, 75> free{};
            std::array<float, 75> pushed{};
            for (std::size_t i = 0; i < positions.size(); ++i) {
                if (instance.bones[i] && instance.system->getBodyState(instance.bones[i].id(), bodies[i])) {
                    positions[i] = {bodies[i].position.x, bodies[i].position.y, bodies[i].position.z};
                    free[i] = !instance.bones[i].isFixed();
                }
            }
            for (const auto& [id, arrow] : instance.arrows) {
                for (const auto bone : arrow.piercedBones) {
                    if (arrow.pinned && bone < free.size()) {
                        free[bone] = false;
                    }
                }
            }
            for (int pass = 0; pass < passes; ++pass) {
                for (std::size_t node = 0; node < positions.size(); ++node) {
                    // The cloth between bones has to stay out as well.
                    const std::size_t row = node / 5, column = node % 5;
                    const std::size_t top = row - row % step, left = column - column % step;
                    const std::size_t bottom = row % step ? top + step : top, right = column % step ? left + step : left;
                    const std::array<std::size_t, 4> ids{top * 5 + left, top * 5 + right, bottom * 5 + left,
                                                         bottom * 5 + right};
                    btVector3 at(0, 0, 0);
                    float give = 0;
                    std::array<float, 4> weights{};
                    bool whole = true;
                    for (std::size_t i = 0; i < ids.size(); ++i) {
                        whole = whole && instance.bones[ids[i]] && instance.pose.piece[ids[i]] == instance.pose.piece[ids[0]];
                        at += positions[ids[i]] * .25f;
                        for (const auto other : ids) {
                            weights[i] += other == ids[i] ? .25f : 0.f;
                        }
                        give += free[ids[i]] ? .25f * weights[i] : 0.f;
                    }
                    if (!whole || give <= 0) {
                        continue;
                    }
                    const auto offset = at - origin;
                    const float distance = wall.At(offset.dot(xAxis), offset.dot(zAxis));
                    if (distance == BannerWallSurface::kNone) {
                        continue;
                    }
                    float depth = kBannerWallMargin - offset.dot(out) - distance;
                    if (instance.loose[instance.pose.piece[ids[0]]]) {
                        // A piece that fell past the wall stays there.
                        if (depth > kBannerWallMaxShift) {
                            continue;
                        }
                    } else {
                        // The top row can hang inside the wall, and pulling the cloth far out of it would tear it.
                        const float room = maxSlope * wall.drop * static_cast<float>(row);
                        depth = std::min(depth + wall.folds[node], room - (at - positions[left]).dot(out));
                    }
                    if (depth <= 0) {
                        continue;
                    }
                    for (std::size_t i = 0; i < ids.size(); ++i) {
                        // Corners that are the same bone share its push.
                        if (free[ids[i]]) {
                            const float push = std::min(depth * .25f / give, maxPush - pushed[ids[i]]);
                            positions[ids[i]] += out * push;
                            pushed[ids[i]] += push;
                        }
                    }
                }
            }
            for (std::size_t i = 0; i < positions.size(); ++i) {
                if (pushed[i] <= 0) {
                    continue;
                }
                auto& body = bodies[i];
                btVector3 velocity(body.linearVelocity.x, body.linearVelocity.y, body.linearVelocity.z);
                velocity -= out * std::min(velocity.dot(out), 0.f);
                body.position = BP::ToVec3(positions[i]);
                body.linearVelocity = BP::ToVec3(velocity);
                instance.system->setBodyState(instance.bones[i].id(), body);
            }
        }
    }

    void BannerRuntime::ApplyBannerTuning() {
        for (auto& instance : m_bannerInstances) {
            if (instance.tuned || !instance.system) {
                continue;
            }
            instance.tuned = true;
            if (BP::Settings::bEnableTearing) {
                hdt::MeshSeparationOptions separation;
                separation.enabled = true;
                separation.smoothing = static_cast<std::uint32_t>(BP::Settings::iTearSmoothing);
                separation.splitWeights = BP::Settings::bTearSplitWeights;
                separation.frayDepth = BP::Settings::fTearFray;
                separation.frayMaxTriangles = BP::Settings::kTearFrayMaxTriangles;
                instance.system->setMeshSeparation(separation);
            }
            for (std::uint32_t i = 0; i < instance.system->boneCount(); ++i) {
                const BP::Bone bone(instance.system, i);
                if (bone.isFixed()) {
                    continue;
                }
                const std::string_view name(bone.name());
                if (name.starts_with("BP_FSMP_") || name.starts_with("BP_RopeBone_")) {
                    instance.system->setMassScale(i, BP::Settings::fBannerWeightMult);
                }
                instance.system->setAngularFactor(i, {0, 0, 0});
            }
        }
    }

    void BannerRuntime::CapturePoses() {
        for (auto& instance : m_bannerInstances) {
            instance.pose.captured = true;
            for (std::size_t i = 0; i < instance.bones.size(); ++i) {
                const auto& bone = instance.bones[i];
                instance.pose.valid[i] = static_cast<bool>(bone);
                if (bone) {
                    instance.pose.position[i] = bone.position();
                    instance.pose.fixed[i] = bone.isFixed();
                }
            }
        }
    }

    void BannerRuntime::SnapshotProjectiles() {
        m_projectiles.clear();
        m_projectilesFlying = 0;
        if (m_bannerInstances.empty()) {
            return;
        }
        if (auto* manager = RE::Projectile::Manager::GetSingleton()) {
            RE::BSSpinLockGuard guard(manager->projectileLock);
            for (auto h : manager->limited) {
                m_projectiles.push_back(h);
            }
            for (auto h : manager->unlimited) {
                m_projectiles.push_back(h);
            }
            m_projectilesFlying = m_projectiles.size();
            for (auto h : manager->pending) {
                m_projectiles.push_back(h);
            }
        }
    }

    void BannerRuntime::AfterWrite() {
        if (BP::loading()) {
            return;
        }
        CapturePoses();
        for (auto& instance : m_bannerInstances) {
            if (instance.system && instance.root) {
                for (std::uint32_t i = 0; i < instance.system->boneCount(); ++i) {
                    if (BP::Bone(instance.system, i).isFixed()) {
                        continue;
                    }
                    auto* node = instance.system->boneNode(i);
                    if (!node || !node->parent || node->parent->world.scale <= 0) {
                        continue;
                    }
                    const auto& parent = node->parent->world;
                    node->local.rotate = parent.rotate.Transpose() * node->world.rotate;
                    node->local.translate =
                        (parent.rotate.Transpose() * (node->world.translate - parent.translate)) / parent.scale;
                    node->local.scale = node->world.scale / parent.scale;
                }
            }
        }
    }

    void BannerRuntime::ResolveBannerRooms() {
        auto* player = RE::PlayerCharacter::GetSingleton();
        auto* ui = RE::UI::GetSingleton();
        auto* cell = player ? player->GetParentCell() : nullptr;
        if (m_loading || !ui || ui->GameIsPaused() || !cell || !cell->IsInteriorCell() || !cell->IsAttached()) {
            return;
        }
        auto* loaded = cell->GetRuntimeData().loadedData;
        if (!loaded || !loaded->refsFullyLoaded || loaded->criticalQueuedRefCount || loaded->queuedRefCount) {
            return;
        }
        auto* graph = loaded->portalGraph.get();
        if (!graph || graph->cellID != cell->GetFormID() || graph->rooms.empty() || graph->rooms.size() > 4096 ||
            graph->alwaysRenderChildren.size() > 100000) {
            return;
        }
        for (auto& instance : m_bannerInstances) {
            if (instance.roomResolved) {
                continue;
            }
            auto ref = instance.reference.get();
            auto* root = instance.root.get();
            if (!ref || ref->IsDisabled() || !root || ref->Get3D() != root || ref->GetParentCell() != cell) {
                continue;
            }
            if (std::any_of(graph->alwaysRenderChildren.begin(), graph->alwaysRenderChildren.end(),
                            [root](const auto& child) {
                                return child.get() == root;
                            })) {
                instance.roomResolved = true;
                continue;
            }
            RE::BSMultiBoundRoom* current = nullptr;
            auto* ancestor = root->parent;
            for (unsigned depth = 0; ancestor && depth < 32; ++depth, ancestor = ancestor->parent) {
                current = netimmerse_cast<RE::BSMultiBoundRoom*>(ancestor);
                if (current) {
                    break;
                }
            }
            RE::NiPoint3 center{};
            unsigned count = 0;
            for (unsigned i = 0; i < 75; ++i) {
                auto bone = instance.bones[i];
                auto* node = bone ? bone.node() : nullptr;
                if (node) {
                    center += node->world.translate;
                    ++count;
                }
            }
            center = count ? center / static_cast<float>(count) : root->worldBound.center;
            auto* selected = SelectBannerRoom(graph->rooms, current, root->world.translate, center);
            instance.roomResolved = true;
            unsigned centerRooms = 0, anchorRooms = 0;
            for (const auto& room : graph->rooms) {
                centerRooms += BannerRoomContains(room.get(), center);
                anchorRooms += BannerRoomContains(room.get(), root->world.translate);
            }
            if (!selected && !centerRooms && !anchorRooms) {
                float extentSquared = 0;
                for (unsigned i = 0; i < 75; ++i) {
                    auto bone = instance.bones[i];
                    auto* node = bone ? bone.node() : nullptr;
                    if (node) {
                        extentSquared = std::max(extentSquared, (node->world.translate - center).SqrLength());
                    }
                }
                const float range = 2.0f * std::sqrt(extentSquared);
                selected = NearestBannerRoom(graph->rooms, center, range);
            }
            if (!selected || selected == current || selected->world.scale <= .0001f) {
                continue;
            }
            bool cycle = false;
            ancestor = selected;
            for (unsigned depth = 0; ancestor && depth < 32; ++depth, ancestor = ancestor->parent) {
                if (ancestor == root) {
                    cycle = true;
                    break;
                }
            }
            if (cycle) {
                continue;
            }
            const auto world = root->world;
            const auto& parent = selected->world;
            RE::NiTransform local;
            local.rotate = parent.rotate.Transpose() * world.rotate;
            local.translate = (parent.rotate.Transpose() * (world.translate - parent.translate)) / parent.scale;
            local.scale = world.scale / parent.scale;
            selected->AttachChild(root, true);
            if (root->parent == selected) {
                root->local = local;
            } else {
                logger::error("Banner room attachment failed for {:08X}", ref->GetFormID());
            }
        }
    }

    void BannerRuntime::Shutdown() {
        for (auto& [id, state] : m_bannerDamage) {
            RestoreBannerDamage(state);
        }
        m_bannerDamage.clear();
        m_bannerAttackCycles.clear();
        for (auto& instance : m_bannerInstances) {
            DestroyBannerSystem(instance.system);
        }
        m_pendingFields.clear();
        ClearActorCaches();
        m_projectiles.clear();
        m_projectilesFlying = 0;
        m_actorColliders.clear();
        m_bannerMagic.clear();
        m_areaHazards.clear();
        m_hazardScanAge = .5f;
        m_bannerInstances.clear();
        m_wallChecks.clear();
        m_bannerReference = {};
        m_bannerRoot.reset();
        m_bannerSystem = nullptr;
        m_damageSlots.clear();
        m_damageTextureModels.clear();
        m_damageWearRanks.clear();
        m_damageGlowTextures.clear();
        m_damageGlowModels.clear();
        std::lock_guard guard(m_damageEventLock);
        m_detachedBannerReferences.clear();
        m_areaCasts.clear();
        m_damageResetRequested = false;
    }

}

namespace hdt {
    bool BannerRuntime::WallsLoaded(RE::TESObjectREFR* reference) {
        constexpr auto patience = std::chrono::seconds(5);
        constexpr float reach = 200.f;
        const auto loaded = [](RE::TESObjectCELL* cell) {
            const auto* data = cell && cell->IsAttached() ? cell->GetRuntimeData().loadedData : nullptr;
            return data && data->refsFullyLoaded && !data->criticalQueuedRefCount && !data->queuedRefCount;
        };
        if (std::chrono::steady_clock::now() - m_wallChecks[reference->GetFormID()].seen > patience) {
            return true;
        }
        auto* cell = reference->GetParentCell();
        auto* tes = RE::TES::GetSingleton();
        if (!loaded(cell) || cell->IsInteriorCell() || !tes) {
            return loaded(cell);
        }
        for (const float x : {-reach, reach}) {
            for (const float y : {-reach, reach}) {
                if (!loaded(tes->GetCell(reference->GetPosition() + RE::NiPoint3{x, y, 0}))) {
                    return false;
                }
            }
        }
        return true;
    }

    void BannerRuntime::SyncBannerInstance(RE::TESObjectREFR* candidate) {
        auto* player = RE::PlayerCharacter::GetSingleton();
        auto* ui = RE::UI::GetSingleton();
        const auto owner = m_bannerReference.get();
        bool valid = player && owner && !m_loading && !owner->IsDisabled() && IsBannerCellAllowed(owner.get()) &&
                     owner->Get3D() == m_bannerRoot.get() && m_bannerRoot;
        if (valid) {
            const auto d = owner->GetPosition() - player->GetPosition();
            valid = d.x * d.x + d.y * d.y + d.z * d.z <= kBannerActivationRadius * kBannerActivationRadius;
            if (valid && m_bannerRoot->world.scale > 0.0f) {
                auto* node = m_bannerRoot->GetObjectByName("BP_PlayerCollider");
                if (node) {
                    auto center = player->GetPosition();
                    center.z += 65.0f;
                    node->local.translate =
                        (m_bannerRoot->world.rotate.Transpose() * (center - m_bannerRoot->world.translate)) /
                        m_bannerRoot->world.scale;
                    RE::NiUpdateData updateData;
                    node->UpdateWorldData(&updateData);
                }
            }
        }
        if (m_bannerSystem && !valid) {
            DestroyBannerSystem(m_bannerSystem);
            m_bannerSystem = nullptr;
            m_bannerRoot.reset();
            m_bannerReference = {};
        }
        if (m_bannerSystem || m_loading || !player || !ui || ui->GameIsPaused()) {
            return;
        }
        RE::TESObjectREFR* selected = candidate;
        if (!selected || !IsBannerCellAllowed(selected)) {
            return;
        }
        auto* object = selected->Get3D();
        auto* root = object ? object->AsNode() : nullptr;
        if (!root || !BP::api()) {
            return;
        }
        if (root->world.scale > 0.0f) {
            if (auto* node = root->GetObjectByName("BP_PlayerCollider")) {
                auto center = player->GetPosition();
                center.z += 65.0f;
                node->local.translate =
                    (root->world.rotate.Transpose() * (center - root->world.translate)) / root->world.scale;
            }
        }
        const auto physicsFile = BP::BannerPhysicsFile(root);
        hdt::SystemOptions options;
        options.physicsFile = physicsFile.c_str();
        options.gripFlags = hdt::kGripBones;
        auto* system = BP::api()->createSystem(root, options);
        if (!system) {
            logger::error("Failed to create world cloth system");
            return;
        }
        if (system->findBone("BP_FSMP_0_0") < 0) {
            logger::warn("Marker found but physics path is invalid");
            system->destroy();
            return;
        }
        m_bannerReference = selected->GetHandle();
        m_bannerRoot = hdt::make_nismart(root);
        m_bannerSystem = system;
    }

    void BannerRuntime::SyncAllBanners() {
        for (auto it = m_bannerInstances.begin(); it != m_bannerInstances.end();) {
            m_bannerReference = it->reference;
            m_bannerRoot = it->root;
            m_bannerSystem = it->system;
            SyncBannerInstance(nullptr);
            if (!m_bannerSystem) {
                it = m_bannerInstances.erase(it);
            } else {
                ++it;
            }
        }
        auto* player = RE::PlayerCharacter::GetSingleton();
        auto* ui = RE::UI::GetSingleton();
        m_bannerScanTimer -= std::clamp(RE::GetSecondsSinceLastFrame(), 0.0f, 0.1f);
        if (!m_loading && player && ui && !ui->GameIsPaused() && m_bannerScanTimer <= 0 &&
            BP::Settings::iMaxPhysicsBanners > 0) {
            m_bannerScanTimer = 1;
            std::vector<RE::ObjectRefHandle> candidates;
            if (auto* tes = RE::TES::GetSingleton()) {
                tes->ForEachReferenceInRange(player, kBannerActivationRadius, [&](RE::TESObjectREFR* ref) {
                    if (!ref || ref->IsDisabled() || !IsBannerCellAllowed(ref) || !ref->Get3D()) {
                        return RE::BSContainer::ForEachResult::kContinue;
                    }
                    auto* root = ref->Get3D()->AsNode();
                    if (!root || !root->GetObjectByName("BP_FSMP_0_0")) {
                        return RE::BSContainer::ForEachResult::kContinue;
                    }
                    for (const auto& i : m_bannerInstances) {
                        if (i.reference.get().get() == ref) {
                            return RE::BSContainer::ForEachResult::kContinue;
                        }
                    }
                    candidates.push_back(ref->GetHandle());
                    return RE::BSContainer::ForEachResult::kContinue;
                });
            }
            auto distanceToPlayer = [&](RE::ObjectRefHandle handle) {
                auto ref = handle.get();
                if (!ref) {
                    return std::numeric_limits<float>::max();
                }
                const auto d = ref->GetPosition() - player->GetPosition();
                return d.x * d.x + d.y * d.y + d.z * d.z;
            };
            std::sort(candidates.begin(), candidates.end(), [&](auto a, auto b) {
                return distanceToPlayer(a) < distanceToPlayer(b);
            });
            BannerWalls walls;
            constexpr auto wallTimePerFrame = std::chrono::milliseconds(4);
            std::chrono::steady_clock::duration wallTime{};
            std::erase_if(m_wallChecks, [&](const auto& check) {
                return std::ranges::none_of(candidates, [&](auto handle) {
                    const auto ref = handle.get();
                    return ref && ref->GetFormID() == check.first;
                });
            });
            for (auto handle : candidates) {
                if (const auto waiting = handle.get(); BP::Settings::bClearWalls && waiting) {
                    if (!WallsLoaded(waiting.get())) {
                        continue;
                    }
                    if (wallTime > wallTimePerFrame) {
                        m_bannerScanTimer = 0;
                        break;
                    }
                }
                if (m_bannerInstances.size() >= static_cast<size_t>(BP::Settings::iMaxPhysicsBanners)) {
                    auto farthest = std::max_element(
                        m_bannerInstances.begin(), m_bannerInstances.end(), [&](const auto& a, const auto& b) {
                            return distanceToPlayer(a.reference) < distanceToPlayer(b.reference);
                        });
                    if (distanceToPlayer(handle) >= distanceToPlayer(farthest->reference) * .9f) {
                        break;
                    }
                    DestroyBannerSystem(farthest->system);
                    m_bannerInstances.erase(farthest);
                }
                auto ref = handle.get();
                if (!ref) {
                    continue;
                }
                m_bannerReference = {};
                m_bannerRoot.reset();
                m_bannerSystem = nullptr;
                auto* model = ref->Get3D() ? ref->Get3D()->AsNode() : nullptr;
                auto& wall = m_wallChecks[ref->GetFormID()].wall;
                if (BP::Settings::bClearWalls && model && !wall) {
                    const auto start = std::chrono::steady_clock::now();
                    wall = walls.MoveOut(ref.get(), model);
                    wallTime += std::chrono::steady_clock::now() - start;
                }
                SyncBannerInstance(ref.get());
                if (m_bannerSystem) {
                    logger::info("Banner system created for reference {:08X}", ref->GetFormID());
                    m_bannerInstances.push_back({m_bannerReference, m_bannerRoot, m_bannerSystem, {}});
                    auto& cached = m_bannerInstances.back();
                    cached.wall = std::exchange(wall, {}).value_or(BannerWallSurface{});
                    SaveBannerPose(cached.system);
                    for (size_t i = 0; i < cached.bones.size(); ++i) {
                        const auto name = i < 75 ? "BP_FSMP_" + std::to_string(i / 5) + "_" + std::to_string(i % 5)
                                                 : "BP_RopeBone_" + std::to_string(i - 75);
                        const auto bone = cached.system->findBone(name.c_str());
                        if (bone >= 0) {
                            cached.bones[i] = BP::Bone(cached.system, static_cast<std::uint32_t>(bone));
                        }
                    }
                    if (!BannerGridStep(cached.bones)) {
                        logger::error("Unsupported banner cloth grid; skipped");
                        DestroyBannerSystem(cached.system);
                        m_bannerInstances.pop_back();
                    } else {
                        std::vector<WindBone> wind;
                        for (std::size_t i = 0; i < 75; ++i) {
                            if (cached.bones[i]) {
                                wind.push_back({cached.bones[i].id(), static_cast<int>(i % 5)});
                            }
                        }
                        std::lock_guard guard(m_windLock);
                        m_windSystems[cached.system] = std::move(wind);
                    }
                }
            }
        }
        std::vector<RE::ProjectileHandle> flying;
        for (std::size_t i = 0; i < m_projectilesFlying && i < m_projectiles.size(); ++i) {
            auto projectile = m_projectiles[i].get();
            if (projectile && projectile->As<RE::ArrowProjectile>()) {
                flying.push_back(m_projectiles[i]);
            }
        }
        for (auto& instance : m_bannerInstances) {
            m_bannerReference = instance.reference;
            m_bannerRoot = instance.root;
            m_bannerSystem = instance.system;
            SyncBannerArrows(instance.arrows, instance.bones, instance.pose, flying);
        }
        m_bannerReference = {};
        m_bannerRoot.reset();
        m_bannerSystem = nullptr;
    }
}
