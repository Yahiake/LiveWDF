#include "AudioDevice.h"

#include <stdexcept>

#include "NullDevice.h"
#if LIVEWDF_IO_JACK
#include "JackDevice.h"
#endif

namespace livewdf::io {

std::vector<std::string> backendNames() {
#if LIVEWDF_IO_JACK
    return {"jack", "null"};
#else
    return {"null"};
#endif
}

std::unique_ptr<AudioDevice> makeDevice(std::string_view backend) {
#if LIVEWDF_IO_JACK
    if (backend == "jack")
        return std::make_unique<JackDevice>();
#endif
    if (backend == "null")
        return std::make_unique<NullDevice>();
    throw std::runtime_error("This build has no '" + std::string(backend) + "' audio backend");
}

}  // namespace livewdf::io
