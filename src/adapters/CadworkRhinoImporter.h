#pragma once

#include "ports/ICadworkImporter.h"

namespace CwAPI3D::Interfaces
{
class ICwAPI3DControllerFactory;
}

namespace cw::adapters
{

/// Hands a .3dm file to the running cadwork 3D instance through the CwAPI3D file controller.
///
/// This is the only place in the plugin that knows CwAPI3D exists. The factory is forward declared
/// so no CwAPI3D header leaks through this port implementation's interface.
class CadworkRhinoImporter final : public ports::ICadworkImporter
{
public:
    explicit CadworkRhinoImporter(CwAPI3D::Interfaces::ICwAPI3DControllerFactory* aFactory) noexcept;

    [[nodiscard]] std::expected<std::vector<std::uint64_t>, std::string> importFile(
        const std::filesystem::path& aFile) const override;

private:
    CwAPI3D::Interfaces::ICwAPI3DControllerFactory* mFactory;
};

} // namespace cw::adapters
