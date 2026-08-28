#include "adapters/CadworkRhinoImporter.h"

#include <format>

#pragma warning(push, 0)
#include <cwapi3d/CwAPI3D.h>
#pragma warning(pop)

namespace cw::adapters
{

CadworkRhinoImporter::CadworkRhinoImporter(CwAPI3D::Interfaces::ICwAPI3DControllerFactory* aFactory) noexcept
    : mFactory(aFactory)
{
}

std::expected<std::vector<std::uint64_t>, std::string> CadworkRhinoImporter::importFile(
    const std::filesystem::path& aFile) const
{
    if (mFactory == nullptr)
    {
        return std::unexpected("no cadwork controller factory available");
    }

    auto* const fileController = mFactory->getFileController();
    if (fileController == nullptr)
    {
        return std::unexpected("cadwork provided no file controller");
    }

    auto* const importedIds = fileController->importRhinoFile(aFile.wstring().c_str(), /*aWithoutDialog*/ true);
    if (importedIds == nullptr)
    {
        return std::unexpected(std::format("cadwork could not import \"{}\"", aFile.string()));
    }

    const std::uint32_t count = importedIds->count();

    std::vector<std::uint64_t> elementIds;
    elementIds.reserve(count);
    for (std::uint32_t i = 0; i < count; ++i)
    {
        elementIds.push_back(importedIds->at(i));
    }

    if (elementIds.empty())
    {
        return std::unexpected(std::format("cadwork read \"{}\" but created no elements from it", aFile.string()));
    }

    return elementIds;
}

} // namespace cw::adapters
