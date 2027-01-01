#pragma once

#include <cstddef>
#include <cstring>
#include <type_traits>

namespace wdf {

/// A class lists its running state once, and every use walks that list, as an emulator's save states do: to count its
/// bytes, to save and restore them, or to copy it from a twin.
struct StateWalk {
    enum Mode { count, save, restore, copy } mode = count;
    std::byte* at = nullptr;
    std::size_t bytes = 0;

    template <class T> void operator()(T& value, const T& twin) {
        if (mode == copy)
            value = twin;
        else if constexpr (std::is_trivially_copyable_v<T>)
            move(&value, sizeof value);
        else
            move(value.data(), value.size() * sizeof *value.data());
    }
    template <class T> void operator()(T& value) { (*this)(value, value); }

    void move(void* value, std::size_t size) noexcept {
        bytes += size;
        if (mode == count || size == 0)
            return;
        mode == save ? std::memcpy(at, value, size) : std::memcpy(value, at, size);
        at += size;
    }
};

}  // namespace wdf
