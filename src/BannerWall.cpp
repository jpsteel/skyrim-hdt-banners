#include "BannerWall.h"
#include "Utility.h"

#include <chrono>

namespace hdt {
    namespace {
        constexpr std::size_t kMaxClothSamples = 600;
        constexpr float kMinFacing = .5f;
        constexpr float kMinHang = .9f;

        const float* Position(const std::uint8_t* vertices, std::uint32_t stride, std::size_t index) {
            return reinterpret_cast<const float*>(vertices + stride * index);
        }

        bool IsWall(RE::BSTriShape* shape) {
            using Flag = RE::BSShaderProperty::EShaderPropertyFlag;
            const auto type = shape->GetType().get();
            if (type != RE::BSGeometry::Type::kTriShape && type != RE::BSGeometry::Type::kMeshLODTriShape &&
                type != RE::BSGeometry::Type::kSubIndexTriShape) {
                return false;
            }
            const auto& data = shape->GetGeometryRuntimeData();
            return !data.skinInstance && !(data.alphaProperty && data.alphaProperty->GetAlphaBlending()) &&
                   netimmerse_cast<RE::BSLightingShaderProperty*>(data.shaderProperty.get()) &&
                   !data.shaderProperty->flags.any(Flag::kDecal, Flag::kDynamicDecal,
                                                      // A sheet has no inside for the cloth to be hidden in.
                                                      Flag::kTwoSided);
        }

        void Collect(RE::NiAVObject* object, std::vector<RE::BSTriShape*>& shapes) {
            if (!object || object->GetFlags().any(RE::NiAVObject::Flag::kHidden)) {
                return;
            }
            if (auto* shape = object->AsTriShape()) {
                if (IsWall(shape)) {
                    shapes.push_back(shape);
                }
            } else if (auto* node = object->AsNode()) {
                for (const auto& child : node->GetChildren()) {
                    Collect(child.get(), shapes);
                }
            }
        }

        // The cloth as it hangs in the model, from the copy of its vertices that the game keeps.
        std::vector<RE::NiPoint3> ClothPoints(RE::NiNode* root) {
            std::vector<RE::NiPoint3> points;
            RE::BSVisit::TraverseScenegraphGeometries(root, [&](RE::BSGeometry* geometry) {
                const auto& skin = geometry->GetGeometryRuntimeData().skinInstance;
                if (!skin || !skin->skinPartition || !skin->skinData || !skin->bones || !skin->skinPartition->numPartitions) {
                    return RE::BSVisit::BSVisitControl::kContinue;
                }
                const RE::NiAVObject* bone = nullptr;
                std::uint32_t slot = 0;
                for (; slot < skin->skinData->GetBoneCount(); ++slot) {
                    if (skin->bones[slot] && skin->bones[slot]->name == "BP_FSMP_0_0") {
                        bone = skin->bones[slot];
                        break;
                    }
                }
                auto& partition = skin->skinPartition->partitions[0];
                const auto* data = partition.buffData;
                const auto count = skin->skinPartition->vertexCount;
                if (!bone || !data || !data->rawVertexData || !count ||
                    !data->vertexDesc.HasFlag(RE::BSGraphics::Vertex::VF_VERTEX)) {
                    return RE::BSVisit::BSVisitControl::kContinue;
                }
                auto description = data->vertexDesc;
                const auto stride = description.GetSize();
                const auto toWorld = bone->world * skin->skinData->GetBoneDataSkinToBone(slot);
                const std::size_t step = (count + kMaxClothSamples - 1) / kMaxClothSamples;
                for (std::size_t i = 0; i < count; i += step) {
                    const auto* p = Position(data->rawVertexData, stride, i);
                    points.push_back(toWorld * RE::NiPoint3{p[0], p[1], p[2]});
                }
                return RE::BSVisit::BSVisitControl::kContinue;
            });
            return points;
        }

        RE::NiMatrix3 AxisAngle(const RE::NiPoint3& axis, float sine, float cosine) {
            const float t = 1 - cosine, x = axis.x, y = axis.y, z = axis.z;
            RE::NiMatrix3 m;
            m.entry[0][0] = cosine + x * x * t;
            m.entry[0][1] = x * y * t - z * sine;
            m.entry[0][2] = x * z * t + y * sine;
            m.entry[1][0] = x * y * t + z * sine;
            m.entry[1][1] = cosine + y * y * t;
            m.entry[1][2] = y * z * t - x * sine;
            m.entry[2][0] = x * z * t - y * sine;
            m.entry[2][1] = y * z * t + x * sine;
            m.entry[2][2] = cosine + z * z * t;
            return m;
        }
    }

    void BannerWalls::Gather() {
        m_gathered = true;
        auto* tes = RE::TES::GetSingleton();
        if (!tes) {
            return;
        }
        tes->ForEachReference([&](RE::TESObjectREFR* ref) {
            const auto* base = ref && !ref->IsDisabled() ? ref->GetBaseObject() : nullptr;
            auto* model = base && base->Is(RE::FormType::Static) ? ref->Get3D() : nullptr;
            if (model && !model->GetObjectByName("BP_FSMP_0_0")) {
                Collect(model, m_shapes);
            }
            return RE::BSContainer::ForEachResult::kContinue;
        });
        m_unreadable = std::erase_if(m_shapes, [](RE::BSTriShape* shape) {
            const auto* data = shape->GetGeometryRuntimeData().rendererData;
            return !data || !data->rawVertexData || !data->rawIndexData ||
                   !data->vertexDesc.HasFlag(RE::BSGraphics::Vertex::VF_VERTEX);
        });
    }

    BannerWallSurface BannerWalls::MoveOut(RE::TESObjectREFR* reference, RE::NiNode* root) {
        BannerWallSurface surface;
        const auto start = std::chrono::steady_clock::now();
        const auto* corner = root->GetObjectByName("BP_FSMP_0_0");
        const auto* across = root->GetObjectByName("BP_FSMP_0_4");
        const auto* below = root->GetObjectByName("BP_FSMP_14_0");
        if (!corner || !across || !below || !root->parent || root->parent->world.scale <= 0) {
            return surface;
        }
        auto xAxis = across->world.translate - corner->world.translate;
        const float columns = xAxis.Unitize();
        auto zAxis = below->world.translate - corner->world.translate;
        zAxis -= xAxis * zAxis.Dot(xAxis);
        const float height = zAxis.Unitize();
        if (columns < 1 || height < 1) {
            return surface;
        }
        const auto world = ClothPoints(root);
        const auto frame = [](const RE::NiPoint3& at, const RE::NiPoint3& origin, const RE::NiPoint3& x,
                              const RE::NiPoint3& y, const RE::NiPoint3& z) {
            const auto d = at - origin;
            return BannerWallPoint{d.Dot(x), d.Dot(y), d.Dot(z)};
        };
        // The cloth reaches past the outer bones; ropes and rods reach farther and don't count.
        const float reach = columns * .25f;
        const auto modelY = zAxis.Cross(xAxis);
        // The bones hang straight below their pins, so where the model has them swaying in and out is left out.
        std::array<std::array<float, 3>, 8> bones{};
        for (unsigned row = 0; row < bones.size(); ++row) {
            for (unsigned column = 0; column < 3; ++column) {
                const auto* bone = root->GetObjectByName(std::format("BP_FSMP_{}_{}", row * 2, column * 2));
                if (!bone) {
                    return surface;
                }
                bones[row][column] = frame(bone->world.translate, corner->world.translate, xAxis, modelY, zAxis).y;
            }
        }
        const auto bend = [&](float x, float z) {
            const float atColumn = std::clamp(x / columns * 2, 0.f, 1.999f), atRow = std::clamp(z / height * 7, 0.f, 6.999f);
            const auto column = static_cast<std::size_t>(atColumn), row = static_cast<std::size_t>(atRow);
            const auto along = [&](std::size_t at) {
                return std::lerp(bones[at][column], bones[at][column + 1], atColumn - static_cast<float>(column));
            };
            return std::lerp(along(row), along(row + 1), atRow - static_cast<float>(row));
        };
        const auto sway = [&](float x, float z) {
            return bend(x, z) - bend(x, 0);
        };
        std::vector<BannerWallPoint> cloth;
        float first = 0, last = columns;
        for (const auto& at : world) {
            const auto p = frame(at, corner->world.translate, xAxis, modelY, zAxis);
            if (p.x >= -reach && p.x <= columns + reach && p.z >= 0 && p.z <= height && std::abs(p.y) < reach) {
                cloth.push_back(p);
                first = std::min(first, p.x);
                last = std::max(last, p.x);
            }
        }
        std::array<std::array<float, 75>, 2> folds{};
        for (const auto& p : cloth) {
            const auto column = std::clamp(std::lround(p.x / columns * 4), 0l, 4l);
            const auto row = std::clamp(std::lround(p.z / height * 14), 0l, 14l);
            const float y = p.y - bend(p.x, p.z);
            for (int i = 0; i < 2; ++i) {
                auto& fold = folds[i][row * 5 + column];
                fold = std::max(fold, i ? -y : y);
            }
        }
        const float width = last - first;
        const auto origin = corner->world.translate + xAxis * first;
        for (auto& p : cloth) {
            p.y -= sway(p.x, p.z);
            p.x -= first;
        }
        // Models are often placed leaning with their wall, but simulated cloth hangs straight down from its top row.
        const RE::NiPoint3 down{0, 0, -1};
        if (zAxis.Dot(down) < kMinHang) {
            return surface;
        }
        zAxis = down;
        xAxis -= zAxis * xAxis.Dot(zAxis);
        xAxis.Unitize();
        const auto yAxis = zAxis.Cross(xAxis);
        const auto toBanner = [&](const RE::NiPoint3& at) {
            return frame(at, origin, xAxis, yAxis, zAxis);
        };
        if (!m_gathered) {
            Gather();
        }
        const auto gathered = std::chrono::steady_clock::now();

        const auto middle = origin + xAxis * (width / 2) + zAxis * (height / 2);
        const float limit = 2 * kBannerWallMaxShift;
        const float swing = std::hypot(width / 2 + BannerWallSurface::kSway, height / 2 + BannerWallSurface::kAbove,
                                       BannerWallSurface::kReach);
        std::vector<BannerWallTriangle> triangles, around;
        std::vector<BannerWallPoint> vertices;
        std::string names;
        for (auto* shape : m_shapes) {
            if ((shape->worldBound.center - middle).Length() > shape->worldBound.radius + swing) {
                continue;
            }
            const auto& counts = shape->GetTrishapeRuntimeData();
            const auto* data = shape->GetGeometryRuntimeData().rendererData;
            auto description = data->vertexDesc;
            const auto stride = description.GetSize();
            vertices.resize(counts.vertexCount);
            for (std::size_t i = 0; i < vertices.size(); ++i) {
                const auto* p = Position(data->rawVertexData, stride, i);
                vertices[i] = toBanner(shape->world * RE::NiPoint3{p[0], p[1], p[2]});
            }
            const auto before = triangles.size();
            for (std::size_t i = 0; i < counts.triangleCount; ++i) {
                const auto* index = data->rawIndexData + 3 * i;
                if (std::max({index[0], index[1], index[2]}) >= vertices.size()) {
                    break;
                }
                const auto &a = vertices[index[0]], &b = vertices[index[1]], &c = vertices[index[2]];
                around.push_back({a, b, c});
                if (std::max({a.x, b.x, c.x}) < 0 || std::min({a.x, b.x, c.x}) > width ||
                    std::max({a.z, b.z, c.z}) < -kBannerWallRodReach || std::min({a.z, b.z, c.z}) > height ||
                    std::max({a.y, b.y, c.y}) < -limit || std::min({a.y, b.y, c.y}) > limit) {
                    continue;
                }
                const btVector3 normal =
                    btVector3(b.x - a.x, b.y - a.y, b.z - a.z).cross(btVector3(c.x - a.x, c.y - a.y, c.z - a.z));
                if (std::abs(normal.y()) >= kMinFacing * normal.length() && normal.length2() > 0) {
                    triangles.push_back({a, b, c});
                }
            }
            if (BP::Settings::bDebug && triangles.size() > before) {
                names += std::format(" {}:{}", shape->name.c_str(), triangles.size() - before);
            }
        }

        std::array<BannerWallMove, 2> moves{};
        std::array<unsigned, 2> hidden{};
        std::array<float, 2> deepest{};
        std::array<BannerWallResult, 2> results{};
        for (std::size_t i = 0; i < 2; ++i) {
            results[i] = FindBannerWallMove(triangles, cloth, width, height, i ? -1.f : 1.f, moves[i], hidden[i],
                                            deepest[i]);
        }
        const auto cost = [&](std::size_t side) {
            return results[side] == BannerWallResult::Move ? moves[side].left + moves[side].right
                                                           : std::numeric_limits<float>::max();
        };
        const std::size_t out = cost(1) < cost(0);
        const auto& move = moves[out];
        const bool moving = results[out] == BannerWallResult::Move;
        surface.Build(around, width, height, moving ? (out ? 1.f : -1.f) : 0.f);
        surface.folds = folds[surface.side < 0];
        surface.origin = origin;
        surface.xAxis = xAxis;
        surface.yAxis = yAxis;
        surface.zAxis = zAxis;
        surface.pins = {corner->world.translate, across->world.translate};
        const auto microseconds = [](auto duration) {
            return std::chrono::duration_cast<std::chrono::microseconds>(duration).count();
        };
        if (BP::Settings::bDebug) {
            logger::info(
                "Wall check {:08X}: cloth points {} of {}, width {:.1f}, height {:.1f}, shapes {} unreadable {}, triangles {}, "
                "wall side {}, hidden {}/{}, deepest {:.2f}/{:.2f}, result {}, move {:.2f} {:.2f}, gather {} us, check {} us, walls{}, "
                "corners {:.1f},{:.1f},{:.1f} {:.1f},{:.1f},{:.1f}",
                reference->GetFormID(), cloth.size(), world.size(), width, height, m_shapes.size(), m_unreadable,
                triangles.size(), surface.side, hidden[0], hidden[1], deepest[0], deepest[1], static_cast<int>(results[out]), move.left,
                move.right, microseconds(gathered - start),
                microseconds(std::chrono::steady_clock::now() - gathered), names, corner->world.translate.x,
                corner->world.translate.y, corner->world.translate.z, across->world.translate.x,
                across->world.translate.y, across->world.translate.z);
        }
        if (!moving) {
            return surface;
        }
        const auto outward = out ? -yAxis : yAxis;
        const float rise = move.right - move.left, length = std::hypot(rise, width);
        const auto turn = AxisAngle(xAxis.Cross(outward), rise / length, width / length);
        auto moved = root->world;
        moved.rotate = turn * moved.rotate;
        moved.translate = turn * (moved.translate - origin) + origin + outward * move.left;
        const auto& parent = root->parent->world;
        root->local.rotate = parent.rotate.Transpose() * moved.rotate;
        root->local.translate = (parent.rotate.Transpose() * (moved.translate - parent.translate)) / parent.scale;
        RE::NiUpdateData update;
        root->Update(update);
        surface.pins = {corner->world.translate, across->world.translate};
        logger::info("Banner {:08X} moved out of the wall by {:.1f} and {:.1f} units", reference->GetFormID(), move.left,
                     move.right);
        return surface;
    }
}
