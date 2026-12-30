#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace hdt {
    // Coordinates of a hanging banner: x runs across it from 0 to its width, y points out of its face, z runs along it.
    struct BannerWallPoint {
        float x = 0, y = 0, z = 0;
    };
    using BannerWallTriangle = std::array<BannerWallPoint, 3>;

    inline constexpr float kBannerWallMargin = 1.5f;
    inline constexpr float kBannerWallMaxShift = 16.f;
    inline constexpr float kBannerWallMaxSlope = .1405f;  // 8 degrees
    inline constexpr float kBannerWallMinDepth = .1f;
    inline constexpr float kBannerWallMinBacked = .6f;
    inline constexpr float kBannerWallRodReach = 8.f;
    inline constexpr unsigned kBannerWallBins = 8;

    // How far each side edge of the banner moves along y.
    struct BannerWallMove {
        float left = 0, right = 0;
    };

    // The nearest surface from a point along y, and whether it is seen from behind.
    struct BannerWallHit {
        float distance = std::numeric_limits<float>::max();
        bool fromBehind = false;

        bool close() const {
            return distance <= kBannerWallMaxShift;
        }
    };

    inline BannerWallHit FindBannerWall(const std::vector<BannerWallTriangle>& triangles, const BannerWallPoint& p,
                                        float side) {
        BannerWallHit hit;
        for (const auto& [a, b, c] : triangles) {
            const float area = (b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x);
            if (std::abs(area) < 1.0e-6f) {
                continue;
            }
            const float v = ((p.x - a.x) * (c.z - a.z) - (p.z - a.z) * (c.x - a.x)) / area;
            const float w = ((b.x - a.x) * (p.z - a.z) - (b.z - a.z) * (p.x - a.x)) / area;
            if (v < 0 || w < 0 || v + w > 1) {
                continue;
            }
            const float distance = (a.y + v * (b.y - a.y) + w * (c.y - a.y) - p.y) * side;
            if (distance > 0 && distance < hit.distance) {
                // The y part of the triangle's normal is -area.
                hit = {distance, area * side < 0};
            }
        }
        return hit;
    }

    // Whether the top row runs through something thin. A rod is often an object of its own, which would stay behind.
    inline bool HangsOnRod(const std::vector<BannerWallTriangle>& triangles, float width) {
        constexpr int samples = 16;
        const auto inside = [&](float x, float z) {
            const BannerWallPoint p{x, 0, z};
            const auto front = FindBannerWall(triangles, p, 1.f), back = FindBannerWall(triangles, p, -1.f);
            return front.fromBehind && back.fromBehind && front.distance + back.distance <= kBannerWallMaxShift;
        };
        int held = 0;
        for (int i = 0; i < samples; ++i) {
            const float x = width * (i + .5f) / samples;
            // A thin wall goes on below the top row, a rod doesn't.
            if (inside(x, 2 * kBannerWallRodReach)) {
                continue;
            }
            for (float z = -kBannerWallRodReach; z < kBannerWallRodReach; z += 1.f) {
                if (inside(x, z)) {
                    ++held;
                    break;
                }
            }
        }
        return held >= samples / 2;
    }

    // The smallest move that brings every x in front of its wanted distance, or nothing when it would take too much.
    inline bool SolveBannerWallMove(const std::vector<std::pair<float, float>>& wanted, float width, BannerWallMove& move) {
        auto points = wanted;
        points.emplace_back(0.f, 0.f);
        points.emplace_back(width, 0.f);
        float highest = 0, best = std::numeric_limits<float>::max();
        for (const auto& [x, y] : points) {
            highest = std::max(highest, y);
        }
        bool found = false;
        auto consider = [&](float left, float right) {
            if (left < -.001f || right < -.001f || std::max(left, right) > kBannerWallMaxShift + .001f ||
                std::abs(right - left) > kBannerWallMaxSlope * width + .001f || left + right >= best) {
                return;
            }
            for (const auto& [x, y] : points) {
                if (left + (right - left) * x / width < y - .001f) {
                    return;
                }
            }
            best = left + right;
            move = {std::max(left, 0.f), std::max(right, 0.f)};
            found = true;
        };
        consider(highest, highest);
        for (std::size_t i = 0; i < points.size(); ++i) {
            const auto& [x, y] = points[i];
            for (std::size_t j = i + 1; j < points.size(); ++j) {
                const float run = points[j].first - x;
                if (std::abs(run) > .001f * width) {
                    const float slope = (points[j].second - y) / run;
                    consider(y - slope * x, y + slope * (width - x));
                }
            }
            if (x > .001f * width) {
                consider(kBannerWallMaxShift, kBannerWallMaxShift + (y - kBannerWallMaxShift) * width / x);
            }
            if (x < .999f * width) {
                consider(kBannerWallMaxShift + (y - kBannerWallMaxShift) * width / (width - x), kBannerWallMaxShift);
            }
            for (const float slope : {-kBannerWallMaxSlope, kBannerWallMaxSlope}) {
                consider(y - slope * x, y + slope * (width - x));
            }
        }
        return found;
    }

    enum class BannerWallResult { Clear, Move, TooDeep };

    // side is +1 or -1: the direction along y in which the banner comes out.
    inline BannerWallResult FindBannerWallMove(const std::vector<BannerWallTriangle>& triangles,
                                               const std::vector<BannerWallPoint>& cloth, float width, float height,
                                               float side, BannerWallMove& move, unsigned& hidden,
                                               float& deepest) {
        std::array<std::array<bool, kBannerWallBins>, kBannerWallBins> rows{};
        std::vector<std::pair<float, float>> wanted;
        std::size_t backed = 0;
        for (const auto& p : cloth) {
            // Only a surface seen from behind has the point inside the wall.
            const auto front = FindBannerWall(triangles, p, side);
            const float depth = front.fromBehind && front.close() ? front.distance : 0.f;
            if (depth > 0) {
                ++backed;
                wanted.emplace_back(std::clamp(p.x, 0.f, width), depth + kBannerWallMargin);
            }
            if (depth <= 0) {
                const auto back = FindBannerWall(triangles, p, -side);
                backed += !back.fromBehind && back.close();
            }
            if (depth > kBannerWallMinDepth) {
                ++hidden;
                deepest = std::max(deepest, depth);
                const auto bin = [](float at) {
                    return static_cast<unsigned>(std::clamp(at, 0.f, .999f) * kBannerWallBins);
                };
                rows[bin(p.x / width)][bin(p.z / height)] = true;
            }
        }
        const bool buried = std::ranges::any_of(rows, [](const auto& column) {
            return std::ranges::count(column, true) >= kBannerWallBins / 2;
        });
        // A banner in an archway can touch a pillar with one edge, but it doesn't hang on it.
        if (!buried || backed < cloth.size() * kBannerWallMinBacked || HangsOnRod(triangles, width)) {
            return BannerWallResult::Clear;
        }
        // Only the farthest point of each strip matters, and the pairs below would be too many otherwise.
        std::array<std::pair<float, float>, 32> strips{};
        for (const auto& [x, y] : wanted) {
            auto& strip = strips[static_cast<std::size_t>(std::min(x / width, .999f) * strips.size())];
            if (y > strip.second) {
                strip = {x, y};
            }
        }
        wanted.clear();
        std::ranges::copy_if(strips, std::back_inserter(wanted), [](const auto& strip) {
            return strip.second > 0;
        });
        return SolveBannerWallMove(wanted, width, move) ? BannerWallResult::Move : BannerWallResult::TooDeep;
    }

    // The visible wall behind a banner as a height map, in the coordinates of the hanging banner.
    struct BannerWallSurface {
        static constexpr float kCell = 6.f;
        static constexpr float kSway = 128.f;
        static constexpr float kAbove = 32.f, kBelow = 16.f;
        static constexpr float kReach = 96.f;
        static constexpr float kMaxBuried = 32.f;
        static constexpr float kNone = std::numeric_limits<float>::max();

        // The wall lies toward side * y; 0 means the banner has none behind it.
        float side = 0;
        int columns = 0, rows = 0;
        std::vector<float> distances;
        // How far the folds of the cloth reach toward the wall, for the 5 by 15 grid of its bones.
        std::array<float, 75> folds{};
        RE::NiPoint3 origin, xAxis, yAxis, zAxis;
        // Where the ends of the top row are, and how far apart the rows of the grid hang.
        std::array<RE::NiPoint3, 2> pins{};
        float drop = 0;

        // Takes the wall on the given side, or for 0 finds the side.
        void Build(const std::vector<BannerWallTriangle>& triangles, float width, float height, float wanted = 0) {
            drop = height / 14;
            columns = static_cast<int>((width + 2 * kSway) / kCell) + 1;
            rows = static_cast<int>((height + kAbove + kBelow) / kCell) + 1;
            std::array<std::vector<BannerWallHit>, 2> hits;
            hits.fill(std::vector<BannerWallHit>(static_cast<std::size_t>(columns) * rows));
            const auto range = [](float low, float high, float start, int count) {
                return std::pair{std::max(0, static_cast<int>(std::ceil((low - start) / kCell))),
                                 std::min(count - 1, static_cast<int>(std::floor((high - start) / kCell)))};
            };
            for (const auto& [a, b, c] : triangles) {
                const float area = (b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x);
                if (std::abs(area) < 1.0e-6f) {
                    continue;
                }
                const auto [left, right] = range(std::min({a.x, b.x, c.x}), std::max({a.x, b.x, c.x}), -kSway, columns);
                const auto [top, bottom] = range(std::min({a.z, b.z, c.z}), std::max({a.z, b.z, c.z}), -kAbove, rows);
                for (int row = top; row <= bottom; ++row) {
                    for (int column = left; column <= right; ++column) {
                        const float x = column * kCell - kSway, z = row * kCell - kAbove;
                        const float v = ((x - a.x) * (c.z - a.z) - (z - a.z) * (c.x - a.x)) / area;
                        const float w = ((b.x - a.x) * (z - a.z) - (b.z - a.z) * (x - a.x)) / area;
                        if (v < 0 || w < 0 || v + w > 1) {
                            continue;
                        }
                        const float y = a.y + v * (b.y - a.y) + w * (c.y - a.y);
                        auto& hit = hits[y > 0 ? 0 : 1][static_cast<std::size_t>(row) * columns + column];
                        if (std::abs(y) < hit.distance) {
                            hit = {std::abs(y), area * y < 0};
                        }
                    }
                }
            }
            // Of the sides with a wall behind most of the banner, the nearest wall counts.
            float nearest = kNone;
            side = 0;
            for (int i = 0; i < 2; ++i) {
                const float direction = i ? -1.f : 1.f;
                if (wanted != 0 && wanted != direction) {
                    continue;
                }
                std::vector<float> found(hits[0].size(), kNone);
                float sum = 0;
                int cells = 0, backed = 0;
                for (int row = 0; row < rows; ++row) {
                    for (int column = 0; column < columns; ++column) {
                        const std::size_t at = static_cast<std::size_t>(row) * columns + column;
                        const auto &ahead = hits[i][at], &out = hits[1 - i][at];
                        if (!ahead.fromBehind && ahead.distance <= kReach) {
                            found[at] = ahead.distance;
                        } else if (out.fromBehind && out.distance <= kMaxBuried) {
                            found[at] = -out.distance;
                        }
                        const float x = column * kCell - kSway, z = row * kCell - kAbove;
                        if (x >= 0 && x <= width && z >= 0 && z <= height) {
                            ++cells;
                            if (found[at] != kNone) {
                                ++backed;
                                sum += std::abs(found[at]);
                            }
                        }
                    }
                }
                sum += static_cast<float>(cells - backed) * kReach;
                if (backed && backed * 2 >= cells && sum < nearest) {
                    nearest = sum;
                    side = direction;
                    distances = std::move(found);
                }
            }
        }

        // How far the wall is from the plane in which the banner hangs, or kNone.
        float At(float x, float z) const {
            const float column = (x + kSway) / kCell, row = (z + kAbove) / kCell;
            if (!(column >= 0 && row >= 0 && column < columns - 1 && row < rows - 1)) {
                return kNone;
            }
            const auto c = static_cast<std::size_t>(column), r = static_cast<std::size_t>(row);
            const float u = column - c, v = row - r;
            const auto* top = &distances[r * columns + c];
            const auto* bottom = top + columns;
            const auto [low, high] = std::minmax({top[0], top[1], bottom[0], bottom[1]});
            if (high - low > 2 * kCell) {
                return (v < .5f ? top : bottom)[u < .5f ? 0 : 1];
            }
            return std::lerp(std::lerp(top[0], top[1], u), std::lerp(bottom[0], bottom[1], u), v);
        }
    };

    // The visible static geometry around the player, gathered once for all the banners of one scan.
    class BannerWalls {
    public:
        // Moves and turns the model until no static hides its cloth, and returns the wall behind it. Call before the
        // physics system is created.
        BannerWallSurface MoveOut(RE::TESObjectREFR* reference, RE::NiNode* root);

    private:
        void Gather();

        bool m_gathered = false;
        std::vector<RE::BSTriShape*> m_shapes;
        std::size_t m_unreadable = 0;
    };
}
