#pragma once

#include <cstddef>
#include <expected>
#include <string>
#include <string_view>
#include <vector>

namespace cw::domain
{

/// A weighted control point. A weight of 1.0 for every point makes the geometry non-rational.
struct ControlPoint final
{
    double x{};
    double y{};
    double z{};
    double w{1.0};
};

enum class CurveKind
{
    Nurbs,
    BSpline,
    Bezier
};

[[nodiscard]] std::string_view toString(CurveKind aKind) noexcept;

/// Knots are the *full* clamped vector (`controlPoints.size() + degree + 1` entries), the way every
/// CAD kernel other than openNURBS states them. Build instances through makeCurve() only.
struct CurveDefinition final
{
    CurveKind kind{CurveKind::Bezier};
    int degree{};
    std::vector<ControlPoint> controlPoints;
    std::vector<double> knots;

    [[nodiscard]] bool isRational() const noexcept;
};

/// Control points are row-major: index `u * vCount + v`. Both knot vectors are full and clamped.
/// Build instances through makeSurface() only.
struct SurfaceDefinition final
{
    int uDegree{};
    int vDegree{};
    int uCount{};
    int vCount{};
    std::vector<ControlPoint> controlPoints;
    std::vector<double> uKnots;
    std::vector<double> vKnots;

    [[nodiscard]] bool isRational() const noexcept;
};

struct GeometryDocument final
{
    std::string name;
    std::vector<CurveDefinition> curves;
    std::vector<SurfaceDefinition> surfaces;

    [[nodiscard]] bool isEmpty() const noexcept;
};

/// Clamped uniform knot vector: `degree + 1` zeros, evenly spaced interior knots, `degree + 1` ones.
[[nodiscard]] std::vector<double> makeClampedUniformKnots(int aDegree, std::size_t aControlPointCount);

/// Knot vector of a single Bezier span: `degree + 1` zeros followed by `degree + 1` ones.
[[nodiscard]] std::vector<double> makeBezierKnots(int aDegree);

/// The only sanctioned way to build a CurveDefinition - rejects every malformed combination up front
/// so an invalid definition can never reach the exporter.
[[nodiscard]] std::expected<CurveDefinition, std::string> makeCurve(CurveKind aKind, int aDegree,
                                                                    std::vector<ControlPoint> aControlPoints,
                                                                    std::vector<double> aKnots);

[[nodiscard]] std::expected<SurfaceDefinition, std::string> makeSurface(int aUDegree, int aVDegree, int aUCount,
                                                                        int aVCount,
                                                                        std::vector<ControlPoint> aControlPoints,
                                                                        std::vector<double> aUKnots,
                                                                        std::vector<double> aVKnots);

} // namespace cw::domain
