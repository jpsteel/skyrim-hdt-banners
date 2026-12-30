#ifndef BANNER_RUNTIME_H
#define BANNER_RUNTIME_H
#include "FSMPBridge.h"
#include "BannerCollision.h"
#include "BannerTear.h"
#include "BannerWall.h"
#include "PhysicsBone.h"
#include <d3d11.h>
#include <wrl/client.h>

namespace hdt {
    class BannerRuntime : public RE::BSTEventSink<RE::TESCellAttachDetachEvent>,
                          public RE::BSTEventSink<RE::TESSpellCastEvent> {
    public:
        static BannerRuntime& GetSingleton();
        void BeforeFrame(bool gamePaused);
        void BeforeWrite();
        void AfterWrite();
        void Shutdown();

        void DestroyBannerSystem(hdt::IPluginSystem*);
        void SaveBannerPose(hdt::IPluginSystem*);
        void PreStep();
        void ApplyBannerArrowPins();
        void ApplyBannerTearing();
        void QueueBannerTear(RE::FormID reference, const btVector3& beforeA, const btVector3& beforeB,
                             const btVector3& currentA, const btVector3& currentB, unsigned hits);
        void QueueBannerPush(hdt::IPluginSystem*, const btVector3& center, const btVector3& direction, float radius,
                             float falloffPower, float impulse);
        void KeepBannersOffWalls();
        void ApplyBannerTuning();
        RE::BSEventNotifyControl ProcessEvent(const RE::TESCellAttachDetachEvent*,
                                              RE::BSTEventSource<RE::TESCellAttachDetachEvent>*) override;
        void QueueBannerDamageReset();
        RE::BSEventNotifyControl ProcessEvent(const RE::TESSpellCastEvent*,
                                              RE::BSTEventSource<RE::TESSpellCastEvent>*) override;

    private:
        struct BannerTearRequest {
            RE::FormID reference = 0;
            btVector3 beforeA{0, 0, 0}, beforeB{0, 0, 0}, currentA{0, 0, 0}, currentB{0, 0, 0};
            unsigned hits = 0;
        };
        std::vector<BannerTearRequest> m_tearRequests;
        std::mutex m_tearLock;

        struct BannerArrowState {
            RE::NiPoint3 position;
            bool hit = false;
            bool ropeHit = false;
            RE::ProjectileHandle projectile;
            btVector3 direction{0, 0, 0};
            std::array<uint8_t, 3> piercedBones{};
            btVector3 weights{0, 0, 0}, piercedPoint{0, 0, 0};
            btVector3 pinLocal{0, 0, 0}, pinTarget{0, 0, 0}, pinVelocity{0, 0, 0};
            float ageAfterHit = 0;
            btVector3 pinSurface{0, 0, 0}, pinNormal{0, 0, 0};
            float pinStrain = 0;
            bool pinned = false;
            bool dampPending = false;
        };

        void SyncBannerInstance(RE::TESObjectREFR* candidate);
        // Whether the walls around a banner are there to check. Gives up waiting after a few seconds.
        bool WallsLoaded(RE::TESObjectREFR* reference);
        void SyncAllBanners();
        void ResolveBannerRooms();
        void SyncBannerMagic();
        void ApplyBannerEnchantmentHit(RE::EnchantmentItem* enchantment, RE::ObjectRefHandle reference);

        struct BannerMagicState {
            RE::ProjectileHandle projectile;
            RE::NiPoint3 position;
            float livingTime = 0;
            std::unordered_set<RE::FormID> pushed, blasted, damaged;
        };

        std::unordered_map<RE::FormID, BannerMagicState> m_bannerMagic;
        void DetectBannerActorHits();
        void ClearActorCaches();
        void SnapshotProjectiles();
        void CapturePoses();

        struct PoseNames {
            RE::NiPointer<RE::NiAVObject> root;
            std::array<RE::NiPointer<RE::NiAVObject>, 24> nodes;
            std::vector<RE::NiPointer<RE::NiAVObject>> headgear;
            unsigned generation = 0;
        };

        std::vector<RE::ObjectRefHandle> m_hitActors;
        std::unordered_map<RE::FormID, std::vector<BannerActorShape>> m_hitPrevious;
        std::unordered_map<RE::FormID, PoseNames> m_poseNames;
        unsigned m_poseGeneration = 1;
        float m_hitScan = 0;
        std::vector<RE::ProjectileHandle> m_projectiles;
        std::size_t m_projectilesFlying = 0;
        bool m_stepIdle = false;
        void SyncActorColliders();
        void RemoveActorColliders();
        struct ActorCollider {
            std::uintptr_t identity = 0;
            std::uint32_t handle = 0;
            RE::NiPointer<RE::NiAVObject> node;
            btVector3 a{0, 0, 0}, b{0, 0, 0};
            float radius = 0;
        };
        std::unordered_map<RE::FormID, std::vector<BannerActorShape>> m_colliderShapes;
        std::unordered_map<RE::FormID, std::vector<ActorCollider>> m_actorColliders;
        void SyncBannerDamage();
        struct BannerPose {
            std::array<btVector3, 88> position{};
            std::array<bool, 88> valid{};
            std::array<bool, 88> fixed{};
            // False until the first simulated pose has been read.
            bool captured = false;
            BannerPieces piece{};

            bool whole(std::size_t a, std::size_t b, std::size_t c) const {
                return piece[a] == piece[b] && piece[a] == piece[c];
            }
        };
        void SyncBannerArrows(std::unordered_map<RE::FormID, BannerArrowState>& arrows,
                              const std::array<BP::Bone, 88>& bones, const BannerPose& pose,
                              const std::vector<RE::ProjectileHandle>& flying);
        RE::ObjectRefHandle m_bannerReference;
        RE::NiPointer<RE::NiNode> m_bannerRoot;
        hdt::IPluginSystem* m_bannerSystem = nullptr;
        std::vector<std::pair<hdt::IPluginSystem*, hdt::ForceField>> m_pendingFields;
        float m_bannerScanTimer = 0.0f;
        struct WallCheck {
            std::chrono::steady_clock::time_point seen = std::chrono::steady_clock::now();
            std::optional<BannerWallSurface> wall;
        };
        // For banners that have no physics system yet.
        std::unordered_map<RE::FormID, WallCheck> m_wallChecks;

        bool m_loading = false;

        struct WindBone {
            std::uint32_t index;
            int column;
        };
        std::mutex m_windLock;
        std::unordered_map<hdt::IPluginSystem*, std::vector<WindBone>> m_windSystems;
        // Bone nodes as the model had them before the simulation moved them, parents first.
        std::unordered_map<hdt::IPluginSystem*, std::vector<std::pair<RE::NiPointer<RE::NiNode>, RE::NiTransform>>> m_savedPoses;

        struct BannerInstance {
            RE::ObjectRefHandle reference;
            RE::NiPointer<RE::NiNode> root;
            hdt::IPluginSystem* system = nullptr;
            std::unordered_map<RE::FormID, BannerArrowState> arrows;
            std::array<btVector3, 88> previousPositions{};
            std::array<BP::Bone, 88> bones{};
            BannerPose pose;
            bool worldContactInitialized = false;
            bool roomResolved = false;
            bool tuned = false;
            bool damageApplied = false;
            std::string damageMask;
            std::vector<float> springStrain;
            float calmSeconds = 0, pullSeconds = 0;
            // Per piece, named as in pose.piece.
            std::array<bool, 88> loose{}, parked{};
            std::array<BannerRest, 88> rest{};
            // Per piece: how long it has been loose, how long it was pushed over, how far it has sunk, whether it is gone.
            std::array<float, 88> age{}, pushed{}, sunk{};
            std::array<bool, 88> gone{};
            // Per bone: what holds it while its piece is parked.
            std::array<RE::NiPointer<RE::NiNode>, 88> anchors;
            // Per bone: its turn relative to the cloth around it when it came loose.
            std::array<btQuaternion, 88> turn{};
            std::array<bool, 88> turns{};
            BannerWallSurface wall;
        };

        bool ActorTouchesBanner(const BannerInstance& instance) const;
        void ReleaseBannerPieces(BannerInstance& instance);
        void SettleBannerPieces(BannerInstance& instance, float dt);
        void ParkBannerPiece(BannerInstance& instance, std::size_t piece, bool park);
        void SinkBannerPiece(BannerInstance& instance, std::size_t piece, float dt);
        std::vector<BannerInstance> m_bannerInstances;

        struct BannerDamagePart {
            RE::NiPointer<RE::BSTriShape> geometry;
            RE::NiPointer<RE::BSShaderProperty> originalShader;
            RE::BSTSmartPointer<RE::BSShaderMaterial> originalMaterial;
            RE::NiPointer<RE::NiAlphaProperty> originalAlpha, animatedAlpha;
            RE::BSTSmartPointer<RE::BSShaderMaterial> cooledMaterial, fireMaterial;
            RE::BSShaderMaterial* cooledLiveMaterial = nullptr;
            std::unique_ptr<RE::NiColor> fireColor;
            RE::NiColor* originalEmissiveColor = nullptr;
            float originalEmissiveMult = 0;
            bool originalOwnEmit = false, originalGlowMap = false, fireGlowActive = false;
            bool originalNoTransparencyMultiSample = false;
            Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> wearRanks;
            RE::NiPointer<RE::NiSourceTexture> wearTexture;
            int wearCutoff = -1, glowCutoff = -1;
            unsigned glowWidth = 0;
            unsigned layout = 0;
            unsigned ordinal = 0;
            int stage = 0;
        };

        struct BannerDamageState {
            RE::ObjectRefHandle reference;
            RE::FormID cell = 0;
            std::array<std::string, 4> coverage;
            uint8_t hits = 0;
            float magicDamageCooldown = 0;
            float fireContactTime = 0, fireGlowHeat = 0, fireGlowReleaseHeat = 0, fireGlowCooldownAge = 0;
            RE::FormID lastHitActor = 0;
            uint64_t lastHitSwing = 0;
            RE::NiPointer<RE::NiNode> root;
            std::vector<BannerDamagePart> parts;
            bool applied = false;
            int appliedStage = 0;
            int completedStage = 0;
            float transitionAge = 0;
        };

        void RestoreBannerDamage(BannerDamageState&);
        void UpdateBannerFireGlow(BannerDamagePart&, float);
        bool ApplyBannerDamagePart(BannerDamageState&, RE::NiNode*, RE::BSTriShape*, unsigned, unsigned, int);
        std::unordered_map<RE::FormID, BannerDamageState> m_bannerDamage;

        struct BannerAttackCycle {
            RE::ATTACK_STATE_ENUM state = RE::ATTACK_STATE_ENUM::kNone;
            bool attacking = false;
            uint64_t serial = 0;
            BannerSwingGate swing;
            RE::NiTransform root;
            bool hasRoot = false;
        };

        std::unordered_map<RE::FormID, BannerAttackCycle> m_bannerAttackCycles;
        std::unordered_map<std::string, std::size_t> m_damageSlots;
        std::unordered_map<std::string, RE::NiPointer<RE::NiNode>> m_damageTextureModels;
        std::unordered_map<std::string, Microsoft::WRL::ComPtr<ID3D11ShaderResourceView>> m_damageWearRanks;
        std::unordered_map<std::string, RE::NiPointer<RE::NiSourceTexture>> m_damageGlowTextures;
        std::unordered_map<std::string, RE::NiPointer<RE::NiNode>> m_damageGlowModels;
        std::mutex m_damageEventLock;
        std::vector<std::pair<RE::ObjectRefHandle, RE::FormID>> m_areaCasts;
        std::vector<RE::ObjectRefHandle> m_areaHazards;
        float m_hazardScanAge = .5f;
        std::vector<RE::FormID> m_detachedBannerReferences;
        bool m_damageResetRequested = false;
    };
}

#endif
