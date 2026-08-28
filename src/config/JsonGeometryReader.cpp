#include "config/JsonGeometryReader.h"

#include <format>
#include <fstream>
#include <sstream>
#include <utility>

#pragma warning(push, 0)
#include <nlohmann/json.hpp>
#pragma warning(pop)

namespace cw::config
{

namespace
{

using nlohmann::json;

using domain::ControlPoint;
using domain::CurveDefinition;
using domain::CurveKind;
using domain::GeometryDocument;
using domain::SurfaceDefinition;

[[nodiscard]] std::expected<CurveKind, std::string> parseCurveKind(const json& aCurve, std::string_view aLabel)
{
    const auto type = aCurve.find("type");
    if (type == aCurve.end() || !type->is_string())
    {
        return std::unexpected(std::format("{}: missing string field \"type\"", aLabel));
    }

    const auto value = type->get<std::string>();
    if (value == "nurbs")
    {
        return CurveKind::Nurbs;
    }
    if (value == "bspline")
    {
        return CurveKind::BSpline;
    }
    if (value == "bezier")
    {
        return CurveKind::Bezier;
    }

    return std::unexpected(
        std::format("{}: unknown type \"{}\" - expected \"nurbs\", \"bspline\" or \"bezier\"", aLabel, value));
}

[[nodiscard]] std::expected<ControlPoint, std::string> parseControlPoint(const json& aPoint, std::string_view aLabel)
{
    if (!aPoint.is_array() || (aPoint.size() != 3 && aPoint.size() != 4))
    {
        return std::unexpected(std::format("{}: a control point must be [x, y, z] or [x, y, z, w]", aLabel));
    }

    ControlPoint point{};
    double* const components[]{&point.x, &point.y, &point.z, &point.w};

    for (std::size_t i = 0; i < aPoint.size(); ++i)
    {
        if (!aPoint[i].is_number())
        {
            return std::unexpected(std::format("{}: component {} is not a number", aLabel, i));
        }
        *components[i] = aPoint[i].get<double>();
    }

    if (point.w <= 0.0)
    {
        return std::unexpected(std::format("{}: weight must be positive, got {}", aLabel, point.w));
    }

    return point;
}

[[nodiscard]] std::expected<std::vector<ControlPoint>, std::string> parseControlPoints(const json& aOwner,
                                                                                       std::string_view aLabel)
{
    const auto points = aOwner.find("controlPoints");
    if (points == aOwner.end() || !points->is_array() || points->empty())
    {
        return std::unexpected(std::format("{}: missing non-empty array field \"controlPoints\"", aLabel));
    }

    std::vector<ControlPoint> parsed;
    parsed.reserve(points->size());

    for (std::size_t i = 0; i < points->size(); ++i)
    {
        const auto point = parseControlPoint((*points)[i], std::format("{}.controlPoints[{}]", aLabel, i));
        if (!point)
        {
            return std::unexpected(point.error());
        }
        parsed.push_back(*point);
    }

    return parsed;
}

[[nodiscard]] std::expected<std::vector<double>, std::string> parseOptionalKnots(const json& aOwner,
                                                                                 std::string_view aField,
                                                                                 std::string_view aLabel)
{
    const auto knots = aOwner.find(aField);
    if (knots == aOwner.end())
    {
        return std::vector<double>{};
    }

    if (!knots->is_array())
    {
        return std::unexpected(std::format("{}: \"{}\" must be an array of numbers", aLabel, aField));
    }

    std::vector<double> parsed;
    parsed.reserve(knots->size());

    for (std::size_t i = 0; i < knots->size(); ++i)
    {
        if (!(*knots)[i].is_number())
        {
            return std::unexpected(std::format("{}: {}[{}] is not a number", aLabel, aField, i));
        }
        parsed.push_back((*knots)[i].get<double>());
    }

    return parsed;
}

[[nodiscard]] std::expected<int, std::string> parseInteger(const json& aOwner, std::string_view aField,
                                                           std::string_view aLabel)
{
    const auto value = aOwner.find(aField);
    if (value == aOwner.end() || !value->is_number_integer())
    {
        return std::unexpected(std::format("{}: missing integer field \"{}\"", aLabel, aField));
    }

    return value->get<int>();
}

[[nodiscard]] std::expected<CurveDefinition, std::string> parseCurve(const json& aCurve, std::size_t aIndex)
{
    const std::string label = std::format("curves[{}]", aIndex);

    if (!aCurve.is_object())
    {
        return std::unexpected(std::format("{}: expected an object", label));
    }

    const auto kind = parseCurveKind(aCurve, label);
    if (!kind)
    {
        return std::unexpected(kind.error());
    }

    auto controlPoints = parseControlPoints(aCurve, label);
    if (!controlPoints)
    {
        return std::unexpected(controlPoints.error());
    }

    // A Bezier spans exactly one segment, so its degree follows from the control point count.
    // Every other kind has to state the degree, because the same points admit many degrees.
    int degree{};
    if (*kind == CurveKind::Bezier && !aCurve.contains("degree"))
    {
        degree = static_cast<int>(controlPoints->size()) - 1;
    }
    else
    {
        const auto stated = parseInteger(aCurve, "degree", label);
        if (!stated)
        {
            return std::unexpected(stated.error());
        }
        degree = *stated;
    }

    auto knots = parseOptionalKnots(aCurve, "knots", label);
    if (!knots)
    {
        return std::unexpected(knots.error());
    }

    if (knots->empty())
    {
        if (*kind == CurveKind::Nurbs)
        {
            return std::unexpected(std::format("{}: a nurbs curve must state its \"knots\" explicitly", label));
        }

        *knots = *kind == CurveKind::Bezier ? domain::makeBezierKnots(degree)
                                            : domain::makeClampedUniformKnots(degree, controlPoints->size());
    }

    return domain::makeCurve(*kind, degree, std::move(*controlPoints), std::move(*knots));
}

[[nodiscard]] std::expected<SurfaceDefinition, std::string> parseSurface(const json& aSurface, std::size_t aIndex)
{
    const std::string label = std::format("surfaces[{}]", aIndex);

    if (!aSurface.is_object())
    {
        return std::unexpected(std::format("{}: expected an object", label));
    }

    const auto uDegree = parseInteger(aSurface, "uDegree", label);
    if (!uDegree)
    {
        return std::unexpected(uDegree.error());
    }

    const auto vDegree = parseInteger(aSurface, "vDegree", label);
    if (!vDegree)
    {
        return std::unexpected(vDegree.error());
    }

    const auto uCount = parseInteger(aSurface, "uCount", label);
    if (!uCount)
    {
        return std::unexpected(uCount.error());
    }

    const auto vCount = parseInteger(aSurface, "vCount", label);
    if (!vCount)
    {
        return std::unexpected(vCount.error());
    }

    auto controlPoints = parseControlPoints(aSurface, label);
    if (!controlPoints)
    {
        return std::unexpected(controlPoints.error());
    }

    auto uKnots = parseOptionalKnots(aSurface, "uKnots", label);
    if (!uKnots)
    {
        return std::unexpected(uKnots.error());
    }

    auto vKnots = parseOptionalKnots(aSurface, "vKnots", label);
    if (!vKnots)
    {
        return std::unexpected(vKnots.error());
    }

    if (uKnots->empty() && *uCount > 0)
    {
        *uKnots = domain::makeClampedUniformKnots(*uDegree, static_cast<std::size_t>(*uCount));
    }

    if (vKnots->empty() && *vCount > 0)
    {
        *vKnots = domain::makeClampedUniformKnots(*vDegree, static_cast<std::size_t>(*vCount));
    }

    return domain::makeSurface(*uDegree, *vDegree, *uCount, *vCount, std::move(*controlPoints), std::move(*uKnots),
                               std::move(*vKnots));
}

} // namespace

std::expected<GeometryDocument, std::string> parseGeometryDocument(std::string_view aJson)
{
    const json root = json::parse(aJson, nullptr, /*allow_exceptions*/ false);
    if (root.is_discarded())
    {
        return std::unexpected("document is not valid JSON");
    }

    if (!root.is_object())
    {
        return std::unexpected("document root must be a JSON object");
    }

    GeometryDocument document;

    if (const auto name = root.find("name"); name != root.end() && name->is_string())
    {
        document.name = name->get<std::string>();
    }

    if (const auto curves = root.find("curves"); curves != root.end())
    {
        if (!curves->is_array())
        {
            return std::unexpected("\"curves\" must be an array");
        }

        for (std::size_t i = 0; i < curves->size(); ++i)
        {
            auto curve = parseCurve((*curves)[i], i);
            if (!curve)
            {
                return std::unexpected(curve.error());
            }
            document.curves.push_back(std::move(*curve));
        }
    }

    if (const auto surfaces = root.find("surfaces"); surfaces != root.end())
    {
        if (!surfaces->is_array())
        {
            return std::unexpected("\"surfaces\" must be an array");
        }

        for (std::size_t i = 0; i < surfaces->size(); ++i)
        {
            auto surface = parseSurface((*surfaces)[i], i);
            if (!surface)
            {
                return std::unexpected(surface.error());
            }
            document.surfaces.push_back(std::move(*surface));
        }
    }

    if (document.isEmpty())
    {
        return std::unexpected("document contains neither curves nor surfaces");
    }

    return document;
}

std::expected<GeometryDocument, std::string> readGeometryDocument(const std::filesystem::path& aFile)
{
    std::ifstream stream(aFile, std::ios::binary);
    if (!stream)
    {
        return std::unexpected(std::format("cannot open \"{}\"", aFile.string()));
    }

    std::ostringstream buffer;
    buffer << stream.rdbuf();

    auto document = parseGeometryDocument(buffer.str());
    if (!document)
    {
        return std::unexpected(std::format("{}: {}", aFile.filename().string(), document.error()));
    }

    return document;
}

} // namespace cw::config
