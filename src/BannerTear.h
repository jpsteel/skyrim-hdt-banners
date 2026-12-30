#ifndef BANNER_TEAR_H
#define BANNER_TEAR_H
#include <LinearMath/btMatrix3x3.h>
#include <algorithm>
#include <array>
#include <cstdint>
#include <vector>

namespace hdt {
    constexpr std::size_t kBannerClothBones = 75;
    constexpr std::size_t kBannerBones = 88;
    constexpr std::size_t kBannerColumns = 5;
    // How long new cloth must hang within its limits before stretching can rip it.
    constexpr float kBannerCalmSeconds = 1.0f;
    // How long stretching can rip cloth after an actor, weapon, arrow or spell last touched it. Wind alone never does.
    constexpr float kBannerPullSeconds = 1.0f;
    constexpr float kBannerTouchDistance = 4.0f;

    // The piece of torn cloth each bone belongs to, named by the lowest bone in it.
    using BannerPieces = std::array<std::uint8_t, kBannerBones>;

    struct BannerLink {
        std::size_t a = kBannerBones, b = kBannerBones;
        bool broken = false;
    };

    // Diagonal and bend springs only shape the cloth, so on their own they hold nothing.
    inline bool BannerLinkIsWeave(const BannerLink& link, unsigned gridStep) {
        const bool clothA = link.a < kBannerClothBones, clothB = link.b < kBannerClothBones;
        if (clothA != clothB) {
            return true;
        }
        const auto gap = [](std::size_t a, std::size_t b) { return std::max(a, b) - std::min(a, b); };
        if (!clothA) {
            return gap(link.a, link.b) == 1;
        }
        const auto rows = gap(link.a / kBannerColumns, link.b / kBannerColumns);
        const auto columns = gap(link.a % kBannerColumns, link.b % kBannerColumns);
        return (rows == 0 && columns == gridStep) || (columns == 0 && rows == gridStep);
    }

    // Bend links span two grid steps and keep the cloth from folding.
    inline bool BannerLinkIsBend(const BannerLink& link, unsigned gridStep) {
        return link.a < kBannerClothBones && link.b < kBannerClothBones && BannerLinkIsWeave(link, 2 * gridStep);
    }

    inline BannerPieces FindBannerPieces(const std::vector<BannerLink>& links, unsigned gridStep) {
        BannerPieces piece{};
        for (std::size_t i = 0; i < piece.size(); ++i) {
            piece[i] = static_cast<std::uint8_t>(i);
        }
        const auto find = [&](std::size_t bone) {
            while (piece[bone] != bone) {
                bone = piece[bone];
            }
            return bone;
        };
        for (const auto& link : links) {
            if (!link.broken && link.a < kBannerBones && link.b < kBannerBones && BannerLinkIsWeave(link, gridStep)) {
                const auto a = find(link.a), b = find(link.b);
                piece[std::max(a, b)] = static_cast<std::uint8_t>(std::min(a, b));
            }
        }
        for (std::size_t i = 0; i < piece.size(); ++i) {
            piece[i] = static_cast<std::uint8_t>(find(i));
        }
        return piece;
    }

    // The cloth's axes at a bone, from its neighbours in the same piece. False where the cloth is too thin or folded.
    inline bool BannerClothFrame(const std::array<btVector3, kBannerBones>& position,
                                 const std::array<bool, kBannerBones>& valid, const BannerPieces& piece,
                                 std::size_t bone, unsigned gridStep, btMatrix3x3& out) {
        if (bone >= kBannerClothBones || !gridStep) {
            return false;
        }
        const auto neighbour = [&](bool exists, std::size_t other) {
            return exists && valid[other] && piece[other] == piece[bone] ? position[other] : position[bone];
        };
        const std::size_t column = bone % kBannerColumns, rowStep = gridStep * kBannerColumns;
        btVector3 across = neighbour(column + gridStep < kBannerColumns, bone + gridStep) -
                           neighbour(column >= gridStep, bone - gridStep);
        btVector3 down = neighbour(bone + rowStep < kBannerClothBones, bone + rowStep) -
                         neighbour(bone >= rowStep, bone - rowStep);
        if (across.length2() < 0.01f || down.length2() < 0.01f) {
            return false;
        }
        across.normalize();
        down.normalize();
        btVector3 normal = across.cross(down);
        if (normal.length2() < 0.04f) {
            return false;
        }
        normal.normalize();
        down = normal.cross(across);
        out.setValue(across.x(), down.x(), normal.x(), across.y(), down.y(), normal.y(), across.z(), down.z(),
                     normal.z());
        return true;
    }

    // Whether a piece still stands on its edge, given the size of the box around it.
    inline bool BannerPieceUpright(const btVector3& size) {
        return size.z() > 20.0f && size.z() > 0.35f * size.length();
    }

    // Tells when a loose piece has come to rest, however much its corners still twitch.
    struct BannerRest {
        btVector3 center{0, 0, 0};
        float calm = 0;

        // An upright piece gets longer to fall over; one that leans on something may never do so.
        static constexpr float kDrift = 3.0f, kSeconds = 1.0f, kUprightSeconds = 6.0f;

        bool update(const btVector3& now, float elapsed, bool upright) {
            if ((now - center).length2() > kDrift * kDrift) {
                center = now;
                calm = 0;
            } else {
                calm += elapsed;
            }
            return calm >= (upright ? kUprightSeconds : kSeconds);
        }
    };
}

#endif
