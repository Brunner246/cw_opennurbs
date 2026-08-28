#pragma once

#include "domain/GeometryDefinition.h"

#include <expected>
#include <filesystem>
#include <string>

namespace cw::ports
{

/// Driven port
class IGeometryExporter
{
public:
    virtual ~IGeometryExporter() = default;

    IGeometryExporter(const IGeometryExporter &) = delete;
    IGeometryExporter &operator=(const IGeometryExporter &) = delete;
    IGeometryExporter(IGeometryExporter &&) = delete;
    IGeometryExporter &operator=(IGeometryExporter &&) = delete;

    [[nodiscard]] virtual std::expected<void, std::string>
    exportDocument(const domain::GeometryDocument &aDocument, const std::filesystem::path &aTargetFile) const = 0;

protected:
    IGeometryExporter() = default;
};

} // namespace cw::ports
