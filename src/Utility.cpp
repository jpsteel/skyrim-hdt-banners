#include "Utility.h"
#include <mutex>
#include <spdlog/sinks/basic_file_sink.h>

bool SetupLog() {
    auto path = SKSE::log::log_directory();
    if (!path) {
        return false;
    }
    *path /= "BannerPhysics.log";
    auto sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>(path->string(), true);
    auto log = std::make_shared<spdlog::logger>("BannerPhysics", std::move(sink));
    spdlog::set_default_logger(log);
    spdlog::set_level(spdlog::level::info);
    spdlog::flush_on(spdlog::level::info);
    return true;
}

namespace BP {
    std::filesystem::path DataFolder() {
        std::array<wchar_t, 32768> executable{};
        const auto size = GetModuleFileNameW(nullptr, executable.data(), static_cast<DWORD>(executable.size()));
        if (!size || size >= executable.size()) {
            return {};
        }
        return std::filesystem::path(executable.data()).parent_path() / L"Data";
    }
}

namespace BP::Settings {
    void Load() {
        bEnableDegradation = true;
        bEnableMagicDegradation = true;
        bEnableEnchantedBurnEffect = true;
        increaseDegradationKeywords = {"MagicDamageFire", "MagicDamageShock"};
        triggerBurnKeywords = {"MagicDamageFire", "MagicDamageShock"};
        bEnableInterior = true;
        iMaxPhysicsBanners = 64;
        fBannerWeightMult = 1.f;
        bDebug = false;
        bEnableTearing = false;
        fTearStretch = 1.6f;
        fTearSeconds = 0.15f;
        iTearHits = 3;
        iTearSmoothing = 2;
        bTearSplitWeights = true;
        fTearFray = 2.6f;
        fFallenPieceSeconds = 30.f;
        bClearWalls = true;
        const auto data = DataFolder();
        if (data.empty()) {
            logger::warn("Could not locate BannerPhysics.ini; using defaults");
            return;
        }
        const auto path = data / L"SKSE/Plugins/BannerPhysics.ini";
        std::ifstream input(path);
        const bool loaded = input.is_open();
        if (loaded) {
            const auto settings = Read(input);
            bEnableDegradation = settings.degradation;
            bEnableMagicDegradation = settings.magicDegradation;
            bEnableEnchantedBurnEffect = settings.enchantedBurnEffect;
            increaseDegradationKeywords = settings.increaseDegradationKeywords;
            triggerBurnKeywords = settings.triggerBurnKeywords;
            bEnableInterior = settings.interior;
            iMaxPhysicsBanners = settings.maxPhysicsBanners;
            fBannerWeightMult = settings.bannerWeightMult;
            bDebug = settings.debug;
            bEnableTearing = settings.tearing;
            fTearStretch = settings.tearStretch;
            fTearSeconds = settings.tearSeconds;
            iTearHits = settings.tearHits;
            iTearSmoothing = settings.tearSmoothing;
            bTearSplitWeights = settings.tearSplitWeights;
            fTearFray = settings.tearFray;
            fFallenPieceSeconds = settings.fallenPieceSeconds;
            bClearWalls = settings.clearWalls;
        }
    }
}

