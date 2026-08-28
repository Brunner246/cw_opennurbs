#pragma once

#include "ports/IGeometryExporter.h"

namespace cw::adapters
{

/// Writes a geometry document to a Rhino .3dm file.
///
/// This is the only place in the plugin that knows openNURBS exists - no ON_* type appears in this
/// header, so nothing downstream can accidentally depend on the kernel.
class OpenNurbsExporter final : public ports::IGeometryExporter
{
public:
    OpenNurbsExporter() = default;

    [[nodiscard]] std::expected<void, std::string> exportDocument(const domain::GeometryDocument& aDocument,
                                                                  const std::filesystem::path& aTargetFile)
        const override;
};

} // namespace cw::adapters
