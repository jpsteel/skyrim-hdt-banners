#pragma once

#pragma warning(push)
#include <RE/Skyrim.h>
#include <REL/Relocation.h>
#include <SKSE/SKSE.h>

#ifdef NDEBUG
#include <spdlog/sinks/basic_file_sink.h>
#else
#include <spdlog/sinks/msvc_sink.h>
#endif
#pragma warning(pop)

#include <algorithm>
#include <atomic>
#include <cinttypes>
#include <clocale>
#include <d3d11.h>
#include <format>
#include <fstream>
#include <functional>
#include <iostream>
#include <mutex>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tbb/tbb.h>
#include <unordered_map>
#include <unordered_set>
#include <vector>

using namespace std::literals;

namespace logger = SKSE::log;

namespace util {
    using SKSE::stl::report_and_fail;
}

namespace RE {
    template <class T1, class T2> [[nodiscard]] constexpr bool operator==(const BSTSmartPointer<T1>& a_lhs, T2* a_rhs) {
        return a_lhs.get() == a_rhs;
    }

    template <class T1, class T2> [[nodiscard]] constexpr bool operator!=(const BSTSmartPointer<T1>& a_lhs, T2* a_rhs) {
        return !(a_lhs.get() == a_rhs);
    }

    template <class T1, class T2> [[nodiscard]] constexpr bool operator==(const NiPointer<T1>& a_lhs, T2* a_rhs) {
        return a_lhs.get() == a_rhs;
    }

    template <class T1, class T2> [[nodiscard]] constexpr bool operator!=(const NiPointer<T1>& a_lhs, T2* a_rhs) {
        return !(a_lhs.get() == a_rhs);
    }
}

namespace hdt {
    template <class T> [[nodiscard]] RE::NiPointer<T> make_nismart(T* a_ptr) {
        RE::NiPointer<T> result;
        result.reset(a_ptr);
        return result;
    }

    template <class T> [[nodiscard]] RE::BSTSmartPointer<T> make_smart(T* a_ptr) {
        RE::BSTSmartPointer<T> result;
        result.reset(a_ptr);
        return result;
    }
}

#define DLLEXPORT __declspec(dllexport)
