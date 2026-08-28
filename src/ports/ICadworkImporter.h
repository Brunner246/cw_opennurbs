#pragma once

#include <cstdint>
#include <expected>
#include <filesystem>
#include <string>
#include <vector>

namespace cw::ports
{

/// Driven port
class ICadworkImporter
{
public:
    virtual ~ICadworkImporter() = default;

    ICadworkImporter(const ICadworkImporter&) = delete;
    ICadworkImporter& operator=(const ICadworkImporter&) = delete;
    ICadworkImporter(ICadworkImporter&&) = delete;
    ICadworkImporter& operator=(ICadworkImporter&&) = delete;

    [[nodiscard]] virtual std::expected<std::vector<std::uint64_t>, std::string> importFile(
        const std::filesystem::path& aFile) const = 0;

protected:
    ICadworkImporter() = default;
};

} // namespace cw::ports
