#pragma once

#include "../../../src/platform_backend.h"

#include <filesystem>

namespace huxerui::sensors::detail {

/// Writes one IIO control attribute and returns zero or an errno value. The injected writer lets tests
/// exercise kernel rejections while using the real discovery, read, and subscription paths.
using IioAttributeWriter = std::function<int(const std::filesystem::path&, int)>;

/// Creates the Linux adapter for the given IIO discovery and device-node directories.
std::shared_ptr<PlatformBackend> CreateLinuxBackend(std::filesystem::path devices,
                                                    std::filesystem::path nodes,
                                                    IioAttributeWriter write = {});

} // namespace huxerui::sensors::detail
