#include "domain/GeometryDefinition.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <ranges>

namespace cw::domain
{

namespace
{

constexpr double kWeightTolerance = 1e-12;

[[nodiscard]] bool anyPointIsWeighted(const std::vector<ControlPoint> &aControlPoints) noexcept
{
    return std::ranges::any_of(aControlPoints,
                               [](const ControlPoint &aPoint) noexcept
                               { return std::abs(aPoint.w - 1.0) > kWeightTolerance; });
}

[[nodiscard]] std::expected<void, std::string>
validateKnots(std::string_view aLabel, int aDegree, std::size_t aControlPointCount, const std::vector<double> &aKnots)
{
    const std::size_t expectedSize = aControlPointCount + static_cast<std::size_t>(aDegree) + 1;
    if (aKnots.size() != expectedSize) {
        return std::unexpected(std::format("{}: expected {} knots for {} control points of degree {}, got {}",
                                           aLabel,
                                           expectedSize,
                                           aControlPointCount,
                                           aDegree,
                                           aKnots.size()));
    }

    if (!std::ranges::is_sorted(aKnots)) {
        return std::unexpected(std::format("{}: knot vector must be non-decreasing", aLabel));
    }

    if (aKnots.front() >= aKnots.back()) {
        return std::unexpected(std::format("{}: knot vector spans an empty parameter interval", aLabel));
    }

    return {};
}

[[nodiscard]] std::expected<void, std::string>
validateDegreeAndCount(std::string_view aLabel, int aDegree, std::size_t aControlPointCount)
{
    if (aDegree < 1) {
        return std::unexpected(std::format("{}: degree must be at least 1, got {}", aLabel, aDegree));
    }

    if (aControlPointCount <= static_cast<std::size_t>(aDegree)) {
        return std::unexpected(std::format("{}: degree {} needs at least {} control points, got {}",
                                           aLabel,
                                           aDegree,
                                           aDegree + 1,
                                           aControlPointCount));
    }

    return {};
}

} // namespace

std::string_view toString(const CurveKind aKind) noexcept
{
    switch (aKind) {
    case CurveKind::Nurbs:
        return "nurbs";
    case CurveKind::BSpline:
        return "bspline";
    case CurveKind::Bezier:
        return "bezier";
    }
    return "unknown";
}

bool CurveDefinition::isRational() const noexcept { return anyPointIsWeighted(controlPoints); }

bool SurfaceDefinition::isRational() const noexcept { return anyPointIsWeighted(controlPoints); }

bool GeometryDocument::isEmpty() const noexcept { return curves.empty() && surfaces.empty(); }

std::vector<double> makeClampedUniformKnots(const int aDegree, const std::size_t aControlPointCount)
{
    const auto degree = static_cast<std::size_t>(std::max(aDegree, 0));
    if (aControlPointCount <= degree) {
        return {};
    }

    const std::size_t spanCount = aControlPointCount - degree;

    std::vector<double> knots;
    knots.reserve(aControlPointCount + degree + 1);
    knots.insert(knots.end(), degree + 1, 0.0);
    for (std::size_t i = 1; i < spanCount; ++i) {
        knots.push_back(static_cast<double>(i) / static_cast<double>(spanCount));
    }
    knots.insert(knots.end(), degree + 1, 1.0);

    return knots;
}

std::vector<double> makeBezierKnots(const int aDegree)
{
    const auto degree = static_cast<std::size_t>(std::max(aDegree, 0));

    std::vector<double> knots;
    knots.reserve(2 * (degree + 1));
    knots.insert(knots.end(), degree + 1, 0.0);
    knots.insert(knots.end(), degree + 1, 1.0);

    return knots;
}

std::expected<CurveDefinition, std::string>
makeCurve(const CurveKind aKind, int aDegree, std::vector<ControlPoint> aControlPoints, std::vector<double> aKnots)
{
    const std::string label = std::format("curve[{}]", toString(aKind));

    if (const auto valid = validateDegreeAndCount(label, aDegree, aControlPoints.size()); !valid) {
        return std::unexpected(valid.error());
    }

    if (aKind == CurveKind::Bezier && aControlPoints.size() != static_cast<std::size_t>(aDegree) + 1) {
        return std::unexpected(std::format("{}: a Bezier curve of degree {} needs exactly {} control points, got {}",
                                           label,
                                           aDegree,
                                           aDegree + 1,
                                           aControlPoints.size()));
    }

    if (const auto valid = validateKnots(label, aDegree, aControlPoints.size(), aKnots); !valid) {
        return std::unexpected(valid.error());
    }

    if (aKind == CurveKind::BSpline && anyPointIsWeighted(aControlPoints)) {
        return std::unexpected(std::format("{}: a B-Spline is non-rational - every weight must be 1.0", label));
    }

    return CurveDefinition{
        .kind = aKind, .degree = aDegree, .controlPoints = std::move(aControlPoints), .knots = std::move(aKnots)};
}

std::expected<SurfaceDefinition, std::string> makeSurface(const int aUDegree,
                                                          const int aVDegree,
                                                          int aUCount,
                                                          int aVCount,
                                                          std::vector<ControlPoint> aControlPoints,
                                                          std::vector<double> aUKnots,
                                                          std::vector<double> aVKnots)
{
    constexpr std::string_view label = "surface";

    if (aUCount < 1 || aVCount < 1) {
        return std::unexpected(
            std::format("{}: uCount and vCount must be positive, got {} and {}", label, aUCount, aVCount));
    }

    const auto uCount = static_cast<std::size_t>(aUCount);
    const auto vCount = static_cast<std::size_t>(aVCount);

    if (aControlPoints.size() != uCount * vCount) {
        return std::unexpected(std::format("{}: expected {} control points for a {}x{} grid, got {}",
                                           label,
                                           uCount * vCount,
                                           aUCount,
                                           aVCount,
                                           aControlPoints.size()));
    }

    if (const auto valid = validateDegreeAndCount(std::format("{} (u)", label), aUDegree, uCount); !valid) {
        return std::unexpected(valid.error());
    }

    if (const auto valid = validateDegreeAndCount(std::format("{} (v)", label), aVDegree, vCount); !valid) {
        return std::unexpected(valid.error());
    }

    if (const auto valid = validateKnots(std::format("{} (u)", label), aUDegree, uCount, aUKnots); !valid) {
        return std::unexpected(valid.error());
    }

    if (const auto valid = validateKnots(std::format("{} (v)", label), aVDegree, vCount, aVKnots); !valid) {
        return std::unexpected(valid.error());
    }

    return SurfaceDefinition{.uDegree = aUDegree,
                             .vDegree = aVDegree,
                             .uCount = aUCount,
                             .vCount = aVCount,
                             .controlPoints = std::move(aControlPoints),
                             .uKnots = std::move(aUKnots),
                             .vKnots = std::move(aVKnots)};
}

} // namespace cw::domain
