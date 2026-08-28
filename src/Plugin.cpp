#include "Plugin.h"

#include "adapters/CadworkRhinoImporter.h"
#include "adapters/OpenNurbsExporter.h"
#include "config/JsonGeometryReader.h"

#include <exception>
#include <filesystem>
#include <format>
#include <string>
#include <string_view>

namespace
{

constexpr auto kJsonFilter = L"*.json";
constexpr auto kExportFileName = L"cw-opennurbs-demo.3dm";

[[nodiscard]] std::wstring toWideString(CwAPI3D::Interfaces::ICwAPI3DString *aString)
{
    if (aString == nullptr || aString->data() == nullptr) {
        return {};
    }

    return {aString->data()};
}

[[nodiscard]] std::wstring widen(std::string_view aText) { return {aText.begin(), aText.end()}; }

void runDemo(CwAPI3D::ControllerFactory *aFactory)
{
    auto *const utility = aFactory->getUtilityController();
    if (utility == nullptr) {
        return;
    }

    const std::filesystem::path examplesPath =
        std::filesystem::path(toWideString(utility->getPluginPath())) / L"examples";

    const std::wstring configFile =
        toWideString(utility->getUserFileFromDialogInPath(kJsonFilter, examplesPath.wstring().c_str()));
    if (configFile.empty()) {
        utility->printMessage(L"cw_opennurbs: no configuration selected.");
        return;
    }

    const auto document = cw::config::readGeometryDocument(configFile);
    if (!document) {
        utility->printError(std::format(L"cw_opennurbs: {}", widen(document.error())).c_str());
        return;
    }

    const std::filesystem::path targetFile = std::filesystem::temp_directory_path() / kExportFileName;

    const cw::adapters::OpenNurbsExporter exporter;
    if (const auto exported = exporter.exportDocument(*document, targetFile); !exported) {
        utility->printError(std::format(L"cw_opennurbs: export failed - {}", widen(exported.error())).c_str());
        return;
    }

    const cw::adapters::CadworkRhinoImporter importer{aFactory};
    const auto importedIds = importer.importFile(targetFile);
    if (!importedIds) {
        utility->printError(std::format(L"cw_opennurbs: import failed - {}", widen(importedIds.error())).c_str());
        return;
    }

    utility->printMessage(
        std::format(L"cw_opennurbs: imported {} element(s) from {}", importedIds->size(), targetFile.wstring())
            .c_str());
}

void reportUnexpectedFailure(CwAPI3D::ControllerFactory *aFactory, std::string_view aDetail) noexcept
{
    auto *const utility = aFactory->getUtilityController();
    if (utility == nullptr) {
        return;
    }

    try {
        utility->printError(std::format(L"cw_opennurbs: unexpected failure - {}", widen(aDetail)).c_str());
    }
    catch (...) {
        // Reporting the detail allocates; a bare literal cannot fail.
        utility->printError(L"cw_opennurbs: unexpected failure.");
    }
}

} // namespace

CWAPI3D_PLUGIN bool plugin_x64_init(CwAPI3D::ControllerFactory *aFactory) noexcept
{
    if (aFactory == nullptr) {
        return false;
    }

    try {
        runDemo(aFactory);
    }
    catch (const std::exception &error) {
        reportUnexpectedFailure(aFactory, error.what());
    }
    catch (...) {
        reportUnexpectedFailure(aFactory, "unknown error");
    }

    return true;
}
