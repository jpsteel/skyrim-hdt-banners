#include "BannerConfig.h"
#include "Utility.h"

#include <filesystem>

namespace {
    constexpr std::string_view kSpringLimits =
        "    <limit-mode>hard</limit-mode>{0}    <solver-iterations>24</solver-iterations>{0}  ";
    constexpr std::string_view kNoRotation = R"(<angular-factor x="0" y="0" z="0"/>)";
    constexpr std::string_view kWallContact =
        "><world-contact>surface</world-contact><world-contact-margin>{}</world-contact-margin></bone>";
    constexpr std::string_view kClothMargin = ".75";
    constexpr std::string_view kRopeMargin = "1.25";
    // The rows above hang from the pole and never reach the wall.
    constexpr int kFirstContactRow = 2;

    std::string_view TrimEnd(std::string_view text, std::string_view characters) {
        return text.substr(0, text.find_last_not_of(characters) + 1);
    }

    // Runs edit on the body of every <tag> element that does not contain marker yet.
    template <class Edit>
    std::string EditElements(std::string_view text, std::string_view tag, std::string_view marker, Edit edit) {
        const auto open = std::format("<{}", tag), close = std::format("</{}>", tag);
        std::string result;
        for (;;) {
            const auto start = text.find(open);
            const auto body = start == text.npos ? start : text.find('>', start);
            const auto end = body == text.npos ? body : text.find(close, body);
            if (end == text.npos) {
                return result.append(text);
            }
            const auto content = text.substr(body + 1, end - body - 1);
            result.append(text.substr(0, body + 1));
            if (content.contains(marker)) {
                result.append(content);
            } else {
                result.append(edit(content, content.contains("\r\n") ? "\r\n"sv : "\n"sv));
            }
            result.append(close);
            text.remove_prefix(end + close.size());
        }
    }

    // The wall margin for a bone that should touch walls, or empty.
    std::string_view ContactMargin(std::string_view name, std::string_view kind) {
        constexpr auto cloth = "BP_FSMP_"sv, rope = "BP_RopeBone_"sv;
        if (kind == "rope" && name.starts_with(rope)) {
            return kRopeMargin;
        }
        int row = 0;
        if (kind != "cloth" || !name.starts_with(cloth) ||
            std::from_chars(name.data() + cloth.size(), name.data() + name.size(), row).ec != std::errc{}) {
            return {};
        }
        return row >= kFirstContactRow ? kClothMargin : std::string_view{};
    }

    std::string AddWallContact(std::string_view text) {
        constexpr auto open = "<bone name=\""sv, middle = "\" template=\""sv;
        std::string result;
        for (;;) {
            const auto start = text.find(open);
            if (start == text.npos) {
                return result.append(text);
            }
            const auto end = text.find('>', start);
            if (end == text.npos) {
                return result.append(text);
            }
            const auto element = text.substr(start + open.size(), end - start - open.size());
            const auto split = element.find(middle);
            const auto quote = split == element.npos ? split : element.find('"', split + middle.size());
            std::string_view margin;
            if (quote != element.npos && element.substr(quote + 1).find_first_not_of(" \t\r\n") != element.npos &&
                TrimEnd(element.substr(quote + 1), "/").find_first_not_of(" \t\r\n") == element.npos) {
                margin = ContactMargin(element.substr(0, split),
                                       element.substr(split + middle.size(), quote - split - middle.size()));
            }
            if (margin.empty()) {
                result.append(text.substr(0, end + 1));
            } else {
                result.append(text.substr(0, start + open.size() + quote + 1));
                result.append(std::format(kWallContact, margin));
            }
            text.remove_prefix(end + 1);
        }
    }

    // Banner configs written for older hdtSMP64 versions lack the limits, rotation lock and wall contact that
    // the cloth needs. Returns the text unchanged when it has them.
    std::string ConvertConfig(std::string_view text) {
        const auto springs = EditElements(text, "stiffspring-constraint-default", "<limit-mode>",
                                          [](std::string_view body, std::string_view newline) {
                                              return std::string(TrimEnd(body, " ")) +
                                                     std::vformat(kSpringLimits, std::make_format_args(newline));
                                          });
        const auto bones = EditElements(springs, "bone-default", "<angular-factor",
                                        [](std::string_view body, std::string_view newline) {
                                            const bool lines = body.contains(newline);
                                            return std::format("{}{}{}{}", TrimEnd(body, " \t\r\n"),
                                                               lines ? std::format("{}    ", newline) : "", kNoRotation,
                                                               lines ? std::format("{}  ", newline) : "");
                                        });
        return AddWallContact(bones);
    }

    std::string ReadGameFile(const std::string& path) {
        RE::BSResourceNiBinaryStream stream(path);
        if (!stream.good()) {
            return {};
        }
        std::string text(stream.stream->totalSize, '\0');
        return stream.read(text.data(), static_cast<std::uint32_t>(text.size())) ? text : std::string{};
    }

    std::string ConvertedCopy(const std::string& source) {
        const auto text = ReadGameFile(source);
        const auto converted = ConvertConfig(text);
        if (converted == text) {
            return {};
        }
        std::string name = source;
        std::ranges::replace_if(name, [](char c) { return c == '\\' || c == '/' || c == ':'; }, '_');
        const auto path = "SKSE\\Plugins\\BannerPhysics\\" + name;
        if (ReadGameFile(path) == converted) {
            return path;
        }
        const auto file = BP::DataFolder() / path;
        std::error_code error;
        std::filesystem::create_directories(file.parent_path(), error);
        std::ofstream output(file, std::ios::binary);
        output << converted;
        output.close();
        if (!output || ReadGameFile(path) != converted) {
            logger::warn("Could not write {}; using {} without wall contact and spring limits", path, source);
            return {};
        }
        logger::info("Converted {}", source);
        return path;
    }
}

namespace BP {
    std::string BannerPhysicsFile(RE::NiNode* root) {
        const auto* data = root ? root->GetExtraData<RE::NiStringExtraData>("HDT Skinned Mesh Physics Object") : nullptr;
        if (!data || !data->value) {
            return {};
        }
        static std::unordered_map<std::string, std::string> files;
        const auto [entry, added] = files.try_emplace(data->value);
        if (added) {
            entry->second = ConvertedCopy(entry->first);
        }
        return entry->second;
    }
}
