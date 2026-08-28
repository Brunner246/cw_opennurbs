#pragma once

#include "domain/GeometryDefinition.h"

#include <expected>
#include <filesystem>
#include <string>
#include <string_view>

namespace cw::config
{

/// Parses a geometry document from JSON text. Kept separate from the file overload so tests stay
/// hermetic - no temporary files needed to exercise the schema rules.
[[nodiscard]] std::expected<domain::GeometryDocument, std::string> parseGeometryDocument(std::string_view aJson);

[[nodiscard]] std::expected<domain::GeometryDocument, std::string> readGeometryDocument(
    const std::filesystem::path& aFile);

} // namespace cw::config
