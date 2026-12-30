#ifndef UTILITY_H
#define UTILITY_H

#include <filesystem>
#include <istream>
#include <string>
#include <string_view>
#include <cctype>
#include <charconv>
#include <cmath>
#include <REL/Version.h>
#include <cstdint>
#include <LinearMath/btVector3.h>
#include <array>
#include <algorithm>
#include <vector>

bool SetupLog();

namespace BP {
    // Empty when the game's folder can't be found.
    std::filesystem::path DataFolder();
}

namespace BP::Settings {
    inline bool bEnableDegradation = true;
    inline bool bEnableMagicDegradation = true;
    inline bool bEnableEnchantedBurnEffect = true;
    inline std::vector<std::string> increaseDegradationKeywords{"MagicDamageFire", "MagicDamageShock"};
    inline std::vector<std::string> triggerBurnKeywords{"MagicDamageFire", "MagicDamageShock"};
    inline bool bEnableInterior = true;
    inline int iMaxPhysicsBanners = 64;
    inline float fBannerWeightMult = 1.f;
    inline bool bDebug = false;
    inline bool bEnableTearing = false;
    inline float fTearStretch = 1.6f;
    inline float fTearSeconds = 0.15f;
    inline int iTearHits = 3;
    inline int iTearSmoothing = 2;
    inline bool bTearSplitWeights = true;
    inline float fTearFray = 2.6f;
    inline float fFallenPieceSeconds = 30.f;
    inline bool bClearWalls = true;
    // Bounds the cost of redrawing a heavily torn banner.
    inline constexpr std::uint32_t kTearFrayMaxTriangles = 8192;

    struct Values {
        bool degradation = true;
        bool magicDegradation = true;
        bool enchantedBurnEffect = true;
        std::vector<std::string> increaseDegradationKeywords{"MagicDamageFire", "MagicDamageShock"};
        std::vector<std::string> triggerBurnKeywords{"MagicDamageFire", "MagicDamageShock"};
        bool interior = true;
        int maxPhysicsBanners = 64;
        float bannerWeightMult = 1.f;
        bool debug = false;
        bool tearing = false;
        float tearStretch = 1.6f;
        float tearSeconds = 0.15f;
        int tearHits = 3;
        int tearSmoothing = 2;
        bool tearSplitWeights = true;
        float tearFray = 2.6f;
        float fallenPieceSeconds = 30.f;
        bool clearWalls = true;
    };

    inline Values Read(std::istream& input) {
        Values settings;
        bool inGeneral = false, inMagic = false, magicOverride = false;
        std::string line;
        auto trim = [](std::string_view value) {
            const auto first = value.find_first_not_of(" \t\r\n");
            if (first == value.npos) {
                return std::string_view{};
            }
            return value.substr(first, value.find_last_not_of(" \t\r\n") - first + 1);
        };
        auto equal = [](std::string_view a, std::string_view b) {
            if (a.size() != b.size()) {
                return false;
            }
            for (size_t i = 0; i < a.size(); ++i) {
                if (std::tolower(static_cast<unsigned char>(a[i])) != std::tolower(static_cast<unsigned char>(b[i]))) {
                    return false;
                }
            }
            return true;
        };
        while (std::getline(input, line)) {
            std::string_view value = line;
            if (value.starts_with("\xEF\xBB\xBF")) {
                value.remove_prefix(3);
            }
            value = trim(value.substr(0, value.find_first_of(";#")));
            if (value.empty()) {
                continue;
            }
            if (value.front() == '[' && value.back() == ']') {
                const auto section = trim(value.substr(1, value.size() - 2));
                inGeneral = equal(section, "General");
                inMagic = equal(section, "Magic");
                continue;
            }
            if (!inGeneral && !inMagic) {
                continue;
            }
            const auto split = value.find('=');
            if (split == value.npos) {
                continue;
            }
            const auto key = trim(value.substr(0, split)), setting = trim(value.substr(split + 1));
            if (inMagic) {
                if (equal(key, "bEnableMagicDegradation")) {
                    if (setting == "0" || setting == "1") {
                        settings.magicDegradation = setting == "1";
                        magicOverride = true;
                    }
                } else if (equal(key, "bEnableEnchantedBurnEffect")) {
                    if (setting == "0" || setting == "1") {
                        settings.enchantedBurnEffect = setting == "1";
                    }
                } else if (equal(key, "sIncreaseDegradation") || equal(key, "sTriggerBurnEffect")) {
                    auto& keywords = equal(key, "sIncreaseDegradation") ? settings.increaseDegradationKeywords
                                                                        : settings.triggerBurnKeywords;
                    keywords.clear();
                    auto remaining = setting;
                    while (!remaining.empty()) {
                        const auto separator = remaining.find('|');
                        const auto keyword = trim(remaining.substr(0, separator));
                        if (!keyword.empty() &&
                            std::none_of(keywords.begin(), keywords.end(), [&](const auto& existing) {
                                return equal(existing, keyword);
                            })) {
                            keywords.emplace_back(keyword);
                        }
                        if (separator == remaining.npos) {
                            break;
                        }
                        remaining.remove_prefix(separator + 1);
                    }
                }
                continue;
            }
            if (equal(key, "bEnableDegradation")) {
                if (setting == "0") {
                    settings.degradation = false;
                } else if (setting == "1") {
                    settings.degradation = true;
                }
            } else if (equal(key, "bEnableMagicDegradation") && !magicOverride) {
                if (setting == "0") {
                    settings.magicDegradation = false;
                } else if (setting == "1") {
                    settings.magicDegradation = true;
                }
            } else if (equal(key, "bEnableInterior")) {
                if (setting == "0") {
                    settings.interior = false;
                } else if (setting == "1") {
                    settings.interior = true;
                }
            } else if (equal(key, "iMaxPhysicsBanners")) {
                int count = 0;
                auto result = std::from_chars(setting.data(), setting.data() + setting.size(), count);
                if (result.ec == std::errc{} && result.ptr == setting.data() + setting.size() && count >= 0) {
                    settings.maxPhysicsBanners = count;
                }
            } else if (equal(key, "bDebug")) {
                if (setting == "0" || setting == "1") {
                    settings.debug = setting == "1";
                }
            } else if (equal(key, "bEnableTearing")) {
                if (setting == "0" || setting == "1") {
                    settings.tearing = setting == "1";
                }
            } else if (equal(key, "bClearWalls")) {
                if (setting == "0" || setting == "1") {
                    settings.clearWalls = setting == "1";
                }
            } else if (equal(key, "bTearSplitWeights")) {
                if (setting == "0" || setting == "1") {
                    settings.tearSplitWeights = setting == "1";
                }
            } else if (equal(key, "iTearSmoothing")) {
                const auto count = std::atoi(std::string(setting).c_str());
                if (count >= 0 && count <= 16) {
                    settings.tearSmoothing = count;
                }
            } else if (equal(key, "iTearHits")) {
                const auto count = std::atoi(std::string(setting).c_str());
                if (count >= 1 && count <= 50) {
                    settings.tearHits = count;
                }
            } else if (equal(key, "fTearStretch") || equal(key, "fTearSeconds") || equal(key, "fTearFray") ||
                       equal(key, "fFallenPieceSeconds")) {
                float number = 0;
                auto result = std::from_chars(setting.data(), setting.data() + setting.size(), number);
                if (result.ec == std::errc{} && result.ptr == setting.data() + setting.size() &&
                    std::isfinite(number)) {
                    if (equal(key, "fTearStretch") && number >= 1.1f && number <= 10.f) {
                        settings.tearStretch = number;
                    } else if (equal(key, "fTearSeconds") && number >= 0.f && number <= 10.f) {
                        settings.tearSeconds = number;
                    } else if (equal(key, "fTearFray") && number >= 0.f && number <= 10.f) {
                        settings.tearFray = number;
                    } else if (equal(key, "fFallenPieceSeconds") && number >= 0.f && number <= 3600.f) {
                        settings.fallenPieceSeconds = number;
                    }
                }
            } else if (equal(key, "fBannerWeightMult")) {
                float multiplier = 1;
                auto result = std::from_chars(setting.data(), setting.data() + setting.size(), multiplier);
                if (result.ec == std::errc{} && result.ptr == setting.data() + setting.size() &&
                    std::isfinite(multiplier) && multiplier >= .01f && multiplier <= 100.f) {
                    settings.bannerWeightMult = multiplier;
                }
            }
        }
        return settings;
    }

    void Load();
}

namespace BP {
    inline constexpr REL::Version runtimeSE{1, 5, 97, 0};
    inline constexpr REL::Version runtimeCurrent{1, 7, 104, 0};

    inline constexpr bool supportsRuntime(REL::Version version) {
        return version == runtimeSE || (version.major() == 1 && version.minor() == 4 && version.patch() == 15) ||
               (version.major() == 1 && version.minor() == 6) || version == runtimeCurrent;
    }
}

namespace BP {
    inline bool BannerCellContext(bool sameCell, bool bannerInterior, bool playerInterior, bool sameWorldspace) {
        return sameCell || (!bannerInterior && !playerInterior && sameWorldspace);
    }
}

namespace hdt {

    template <class Bones> unsigned BannerGridStep(const Bones& bones) {
        bool full = true;
        for (unsigned i = 0; i < 75; ++i) {
            full &= bool(bones[i]);
        }
        if (full) {
            return 1;
        }
        for (unsigned row = 0; row < 15; row += 2) {
            for (unsigned col = 0; col < 5; col += 2) {
                if (!bones[row * 5 + col]) {
                    return 0;
                }
            }
        }
        return 2;
    }

    inline std::array<unsigned, 3> BannerGridFace(unsigned face, unsigned step) {
        const unsigned columns = 4 / step, cell = face / 2;
        const unsigned a = (cell / columns) * step * 5 + (cell % columns) * step;
        return face % 2 ? std::array<unsigned, 3>{a + step, a + 6 * step, a + 5 * step}
                        : std::array<unsigned, 3>{a, a + step, a + 5 * step};
    }

    struct BannerBounds {
        btVector3 low{BT_LARGE_FLOAT, BT_LARGE_FLOAT, BT_LARGE_FLOAT},
            high{-BT_LARGE_FLOAT, -BT_LARGE_FLOAT, -BT_LARGE_FLOAT};

        void include(const btVector3& p, float radius = 0) {
            const btVector3 pad(radius, radius, radius);
            low.setMin(p - pad);
            high.setMax(p + pad);
        }

        bool overlaps(const BannerBounds& other) const {
            for (int axis = 0; axis < 3; ++axis) {
                if (low[axis] > other.high[axis] || high[axis] < other.low[axis]) {
                    return false;
                }
            }
            return true;
        }
    };
}

namespace hdt {
    inline bool BannerSegmentHit(const btVector3& origin, const btVector3& delta, const btVector3& a,
                                 const btVector3& b, const btVector3& c, float& fraction, float& u, float& v) {
        const auto e1 = b - a, e2 = c - a, p = delta.cross(e2);
        const float determinant = e1.dot(p);
        if (std::abs(determinant) < 0.00001f) {
            return false;
        }
        const auto t = origin - a;
        u = t.dot(p) / determinant;
        if (u < 0 || u > 1) {
            return false;
        }
        const auto q = t.cross(e1);
        v = delta.dot(q) / determinant;
        if (v < 0 || u + v > 1) {
            return false;
        }
        fraction = e2.dot(q) / determinant;
        return fraction >= 0 && fraction <= 1;
    }
}

namespace hdt {
    constexpr int kBannerDamageMaskSize = 128;

    inline bool BannerDamageMaskPresent(std::string_view mask, float u, float v) {
        if (mask.size() != kBannerDamageMaskSize * kBannerDamageMaskSize) {
            return true;
        }
        if (u < 0 || u > 1 || v < 0 || v > 1) {
            return false;
        }
        const auto x = std::clamp(static_cast<int>(u * kBannerDamageMaskSize), 0, kBannerDamageMaskSize - 1);
        const auto y = std::clamp(static_cast<int>(v * kBannerDamageMaskSize), 0, kBannerDamageMaskSize - 1);
        return mask[y * kBannerDamageMaskSize + x] == '1';
    }

    inline bool BannerDamageFabricPresent(float u, float v) {
        const float x = (u - .5f) / .27f;
        const float y = (v - .49f - .12f * (u - .5f)) / .065f;
        if (x * x + y * y < 1.0f) {
            return false;
        }
        return true;
    }

    inline bool BannerDamageTrianglePointPresent(const std::array<uint8_t, 3>& indices,
                                                 const std::array<float, 3>& weights, std::string_view mask = {}) {
        // Real tears replace the ready-made holes.
        if (BP::Settings::bEnableTearing) {
            return true;
        }
        float u = 0, v = 0;
        for (size_t i = 0; i < 3; ++i) {
            u += (indices[i] % 5) * weights[i] / 4.0f;
            v += (indices[i] / 5) * weights[i] / 14.0f;
        }
        return mask.empty() ? BannerDamageFabricPresent(u, v) : BannerDamageMaskPresent(mask, u, v);
    }
}

namespace hdt {
    inline bool ParseBannerDamageEntry(std::string_view line, std::string_view& shape, unsigned& layout) {
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ' || line.back() == '\t')) {
            line.remove_suffix(1);
        }
        const auto tab = line.find('\t');
        if (tab == std::string_view::npos || tab == 0) {
            return false;
        }
        shape = line.substr(0, tab);
        const auto id = line.substr(tab + 1);
        auto result = std::from_chars(id.data(), id.data() + id.size(), layout);
        return result.ec == std::errc{} && result.ptr == id.data() + id.size() && layout < 512;
    }
}

namespace hdt {
    inline bool RegisterBannerWeaponHit(uint8_t& hits, uint32_t& lastActor, uint64_t& lastSwing, uint32_t actor,
                                        uint64_t swing) {
        if (hits < 20 && (actor != lastActor || swing != lastSwing)) {
            lastActor = actor;
            lastSwing = swing;
            ++hits;
        }
        return hits >= 2;
    }

}

namespace hdt {
    inline float BannerWindScaleFactor(float scale) {
        if (!std::isfinite(scale) || scale <= 1.0f) {
            return 1.0f;
        }
        const float factor = scale * scale;
        return std::isfinite(factor) ? factor : 1.0f;
    }
}

namespace hdt {
    inline RE::NiStringExtraData* FindBannerStringData(RE::NiNode* node, const char* key) {
        if (!node) {
            return nullptr;
        }
        for (uint16_t i = 0; i < node->extraDataSize; ++i) {
            auto* value = netimmerse_cast<RE::NiStringExtraData*>(node->extra[i]);
            if (value && value->name == key) {
                return value;
            }
        }
        return nullptr;
    }

    inline bool IsBannerCellAllowed(RE::TESObjectREFR* ref) {
        auto* cell = ref ? ref->GetParentCell() : nullptr;
        auto* player = RE::PlayerCharacter::GetSingleton();
        auto* current = player ? player->GetParentCell() : nullptr;
        if (!cell || !current || (!BP::Settings::bEnableInterior && cell->IsInteriorCell())) {
            return false;
        }
        const auto world = cell->GetRuntimeData().worldSpace;
        return BP::BannerCellContext(cell == current, cell->IsInteriorCell(), current->IsInteriorCell(),
                                     world && world == current->GetRuntimeData().worldSpace);
    }

    inline constexpr float kBannerActivationRadius = 10000.0f;

    inline std::string CanonicalBannerTexturePath(std::string_view path) {
        std::string result(path);
        std::transform(result.begin(), result.end(), result.begin(), [](unsigned char c) {
            return c == '\\' ? '/' : static_cast<char>(std::tolower(c));
        });
        if (result.starts_with("data/")) {
            result.erase(0, 5);
        }
        if (!result.empty() && !result.starts_with("textures/")) {
            result.insert(0, "textures/");
        }
        return result;
    }
}

namespace hdt {
    inline constexpr float kBannerWearTransitionSeconds = .75f;

    inline float BannerFireHeat(float heat, bool contact, float dt) {
        if (!std::isfinite(heat)) {
            heat = 0;
        }
        heat = std::clamp(heat, 0.f, 1.f);
        if (!std::isfinite(dt) || dt <= 0) {
            return heat;
        }
        return std::clamp(heat + (contact ? dt / 1.5f : -dt / 3.5f), 0.f, 1.f);
    }

    inline float BannerFireCooldown(float releaseHeat, float elapsed) {
        if (!std::isfinite(releaseHeat) || !std::isfinite(elapsed)) {
            return 0;
        }
        return std::clamp(releaseHeat, 0.f, 1.f) * (1.f - std::clamp(elapsed / 3.5f, 0.f, 1.f));
    }

    inline unsigned BannerFireWidth(float intensity) {
        return intensity >= .85f ? 8u : intensity >= .5f ? 6u : intensity >= .2f ? 3u : 2u;
    }

    inline std::array<float, 3> BannerFireTint(float intensity) {
        const float heat = std::isfinite(intensity) ? std::clamp(intensity, 0.f, 1.f) : 0.f;
        return {1.f, .025f + .975f * heat * heat, .01f + .99f * heat * heat * heat};
    }

    inline float BannerFireIntensity(float heat) {
        heat = std::isfinite(heat) ? std::clamp(heat, 0.f, 1.f) : 0;
        return heat * heat * (3.f - 2.f * heat);
    }

    inline int BannerWearTargetStage(uint8_t hits) {
        return hits ? std::min((int(hits) + 4) / 5, 4) : 0;
    }

    inline float BannerWearTargetAge(uint8_t hits, int stage) {
        if (stage < 1 || stage > 4) {
            return 0;
        }
        return kBannerWearTransitionSeconds * std::clamp((int(hits) - (stage - 1) * 5) / 5.f, 0.f, 1.f);
    }

    inline uint8_t BannerWearCutoff(float elapsed) {
        if (!std::isfinite(elapsed) || elapsed <= 0) {
            return 0;
        }
        if (elapsed >= kBannerWearTransitionSeconds) {
            return 254;
        }
        const float t = elapsed / kBannerWearTransitionSeconds;
        return static_cast<uint8_t>(std::lround(254.f * t));
    }
}

#endif
