#include "adapters/OpenNurbsExporter.h"

#include <format>
#include <string>

#pragma warning(push, 0)
#include <opennurbs_public.h>
#pragma warning(pop)

namespace cw::adapters
{

namespace
{

using domain::ControlPoint;
using domain::CurveDefinition;
using domain::GeometryDocument;
using domain::SurfaceDefinition;

// Rhino File version
constexpr int kRhinoFileVersion = 80;

constexpr double kAbsoluteTolerance = 1e-7; // ensure that the exported geometry is valid in cadwork
constexpr double kRelativeTolerance = 1e-2;


class OpenNurbsRuntime final
{
public:
    OpenNurbsRuntime()
    {
        ON::Begin();
    }

    ~OpenNurbsRuntime()
    {
        ON::End();
    }

    OpenNurbsRuntime(const OpenNurbsRuntime&) = delete;
    OpenNurbsRuntime& operator=(const OpenNurbsRuntime&) = delete;
    OpenNurbsRuntime(OpenNurbsRuntime&&) = delete;
    OpenNurbsRuntime& operator=(OpenNurbsRuntime&&) = delete;
};

void ensureOpenNurbsInitialized()
{
    static const OpenNurbsRuntime runtime;
    (void) runtime;
}

/// The domain stores the full clamped knot vector (controlPoints + degree + 1 entries), the way most
/// CAD kernels state it. openNURBS drops the two superfluous outer knots, so its m_knot[] holds
/// order + cvCount - 2 == degree + cvCount - 1 entries. Everything in between is copied verbatim.
template<typename SetKnotFn>
[[nodiscard]] bool copyInnerKnots(const std::vector<double>& aKnots, const int aExpectedCount, SetKnotFn aSetKnot)
{
    if (static_cast<int>(aKnots.size()) - 2 != aExpectedCount)
    {
        return false;
    }

    for (int i = 0; i < aExpectedCount; ++i)
    {
        if (!aSetKnot(i, aKnots[static_cast<std::size_t>(i) + 1]))
        {
            return false;
        }
    }

    return true;
}

[[nodiscard]] ON_4dPoint toHomogeneous(const ControlPoint& aPoint) noexcept
{
    // openNURBS stores rational control points pre-multiplied by their weight.
    return ON_4dPoint(aPoint.x * aPoint.w, aPoint.y * aPoint.w, aPoint.z * aPoint.w, aPoint.w);
}

[[nodiscard]] bool setControlPoint(ON_NurbsCurve& aCurve, const int aIndex, const ControlPoint& aPoint, const bool aIsRational)
{
    return aIsRational ? aCurve.SetCV(aIndex, toHomogeneous(aPoint))
                       : aCurve.SetCV(aIndex, ON_3dPoint(aPoint.x, aPoint.y, aPoint.z));
}

[[nodiscard]] bool setControlPoint(ON_NurbsSurface& aSurface, const int aU, const int aV, const ControlPoint& aPoint, const bool aIsRational)
{
    return aIsRational ? aSurface.SetCV(aU, aV, toHomogeneous(aPoint))
                       : aSurface.SetCV(aU, aV, ON_3dPoint(aPoint.x, aPoint.y, aPoint.z));
}

[[nodiscard]] std::string flatten(const ON_wString& aText)
{
    ON_wString text = aText;
    text.Replace(L'\r', L' ');
    text.Replace(L'\n', L' ');
    text.TrimLeftAndRight();

    const ON_String narrowed(text);
    const auto characters = static_cast<const char*>(narrowed);
    return characters != nullptr ? std::string(characters) : std::string("no diagnosis available");
}

[[nodiscard]] std::expected<void, std::string> requireValid(const ON_Geometry& aGeometry, std::string_view aWhat,
                                                            std::string_view aLabel)
{
    ON_wString diagnosis;
    ON_TextLog log(diagnosis);

    if (aGeometry.IsValid(&log))
    {
        return {};
    }

    return std::unexpected(
        std::format("{}: openNURBS reports the {} as invalid - {}", aLabel, aWhat, flatten(diagnosis)));
}

[[nodiscard]] std::expected<ON_NurbsCurve, std::string> buildCurve(const CurveDefinition& aCurve,
                                                                   std::string_view aLabel)
{
    const bool isRational = aCurve.isRational();
    const auto controlPointCount = static_cast<int>(aCurve.controlPoints.size());

    ON_NurbsCurve curve;
    if (!curve.Create(3, isRational, aCurve.degree + 1, controlPointCount))
    {
        return std::unexpected(std::format("{}: openNURBS rejected degree {} with {} control points", aLabel,
                                           aCurve.degree, controlPointCount));
    }

    for (int i = 0; i < controlPointCount; ++i)
    {
        if (!setControlPoint(curve, i, aCurve.controlPoints[static_cast<std::size_t>(i)], isRational))
        {
            return std::unexpected(std::format("{}: could not set control point {}", aLabel, i));
        }
    }

    const bool knotsCopied = copyInnerKnots(aCurve.knots, curve.KnotCount(),
                                            [&curve](const int aIndex, const double aValue)
                                            {
                                                return curve.SetKnot(aIndex, aValue);
                                            });
    if (!knotsCopied)
    {
        return std::unexpected(std::format("{}: could not transfer the knot vector", aLabel));
    }

    if (const auto valid = requireValid(curve, "curve", aLabel); !valid)
    {
        return std::unexpected(valid.error());
    }

    return curve;
}

[[nodiscard]] std::expected<ON_NurbsSurface, std::string> buildNurbsSurface(const SurfaceDefinition& aSurface,
                                                                            std::string_view aLabel)
{
    const bool isRational = aSurface.isRational();

    ON_NurbsSurface surface;
    if (!surface.Create(3, isRational, aSurface.uDegree + 1, aSurface.vDegree + 1, aSurface.uCount, aSurface.vCount))
    {
        return std::unexpected(std::format("{}: openNURBS rejected a {}x{} grid of degree {}/{}", aLabel,
                                           aSurface.uCount, aSurface.vCount, aSurface.uDegree, aSurface.vDegree));
    }

    for (int u = 0; u < aSurface.uCount; ++u)
    {
        for (int v = 0; v < aSurface.vCount; ++v)
        {
            const auto index = static_cast<std::size_t>(u) * static_cast<std::size_t>(aSurface.vCount)
                             + static_cast<std::size_t>(v);
            if (!setControlPoint(surface, u, v, aSurface.controlPoints[index], isRational))
            {
                return std::unexpected(std::format("{}: could not set control point ({}, {})", aLabel, u, v));
            }
        }
    }

    const bool uKnotsCopied = copyInnerKnots(aSurface.uKnots, surface.KnotCount(0),
                                             [&surface](const int aIndex, const double aValue)
                                             {
                                                 return surface.SetKnot(0, aIndex, aValue);
                                             });
    const bool vKnotsCopied = copyInnerKnots(aSurface.vKnots, surface.KnotCount(1),
                                             [&surface](const int aIndex, const double aValue)
                                             {
                                                 return surface.SetKnot(1, aIndex, aValue);
                                             });
    if (!uKnotsCopied || !vKnotsCopied)
    {
        return std::unexpected(std::format("{}: could not transfer the knot vectors", aLabel));
    }

    if (const auto valid = requireValid(surface, "surface", aLabel); !valid)
    {
        return std::unexpected(valid.error());
    }

    return surface;
}


[[nodiscard]] std::expected<ON_Brep, std::string> buildSurfaceBrep(const SurfaceDefinition& aSurface,
                                                                   std::string_view aLabel)
{
    const auto surface = buildNurbsSurface(aSurface, aLabel);
    if (!surface)
    {
        return std::unexpected(surface.error());
    }

    ON_Brep brep;
    if (brep.NewFace(*surface) == nullptr)
    {
        return std::unexpected(std::format("{}: openNURBS could not build a face from the surface", aLabel));
    }

    for (int i = 0; i < brep.m_E.Count(); ++i)
    {
        brep.m_E[i].m_tolerance = 0.0;
    }

    brep.SetTolerancesBoxesAndFlags(/*bLazy*/ false, /*bSetVertexTolerances*/ true,
                                    /*bSetEdgeTolerances*/ false, /*bSetTrimTolerances*/ true,
                                    /*bSetTrimIsoFlags*/ true, /*bSetTrimTypeFlags*/ true,
                                    /*bSetLoopTypeFlags*/ true, /*bSetTrimBoxes*/ true);

    if (const auto valid = requireValid(brep, "surface brep", aLabel); !valid)
    {
        return std::unexpected(valid.error());
    }

    return brep;
}

[[nodiscard]] ON_3dmObjectAttributes namedAttributes(const std::string_view aName)
{
    ON_3dmObjectAttributes attributes;
    attributes.m_name = ON_wString(std::string(aName).c_str());
    return attributes;
}

void prepareModel(ONX_Model& aModel)
{
    ON_3dmUnitsAndTolerances& units = aModel.m_settings.m_ModelUnitsAndTolerances;
    units.m_unit_system.SetUnitSystem(ON::LengthUnitSystem::Millimeters);
    units.m_absolute_tolerance = kAbsoluteTolerance;
    units.m_angle_tolerance = ON_PI / 180.0;
    units.m_relative_tolerance = kRelativeTolerance;

    aModel.AddDefaultLayer(nullptr, ON_Color::UnsetColor);
    aModel.AddDefaultDimensionStyle(nullptr, ON::LengthUnitSystem::Millimeters, kAbsoluteTolerance);
}

} // namespace

std::expected<void, std::string> OpenNurbsExporter::exportDocument(const GeometryDocument& aDocument,
                                                                   const std::filesystem::path& aTargetFile) const
{
    ensureOpenNurbsInitialized();

    ONX_Model model;
    prepareModel(model);

    for (std::size_t i = 0; i < aDocument.curves.size(); ++i)
    {
        const auto& definition = aDocument.curves[i];
        const std::string label = std::format("{}[{}]", domain::toString(definition.kind), i);

        const auto curve = buildCurve(definition, label);
        if (!curve)
        {
            return std::unexpected(curve.error());
        }

        const ON_3dmObjectAttributes attributes = namedAttributes(label);
        model.AddModelGeometryComponent(&*curve, &attributes);
    }

    for (std::size_t i = 0; i < aDocument.surfaces.size(); ++i)
    {
        const std::string label = std::format("surface[{}]", i);

        const auto brep = buildSurfaceBrep(aDocument.surfaces[i], label);
        if (!brep)
        {
            return std::unexpected(brep.error());
        }

        const ON_3dmObjectAttributes attributes = namedAttributes(label);
        model.AddModelGeometryComponent(&*brep, &attributes);
    }

    std::error_code creationError;
    std::filesystem::create_directories(aTargetFile.parent_path(), creationError);

    if (!model.Write(aTargetFile.wstring().c_str(), kRhinoFileVersion))
    {
        return std::unexpected(std::format("could not write \"{}\"", aTargetFile.string()));
    }

    return {};
}

} // namespace cw::adapters
