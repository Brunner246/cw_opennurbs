# cw-opennurbs

A demo cadwork 3D plugin that shows the full round trip:

```
examples/*.json  ->  openNURBS  ->  %TEMP%/cw-opennurbs-demo.3dm  ->  FileController::importRhinoFile  ->  cadwork model
```

Run it from the cadwork plugin menu. It opens a file dialog on its own `examples/` folder, builds the
geometry described by the file you pick, writes a Rhino `.3dm`, and imports that file back into the
active document.

## What it demonstrates

| Kind | Example |
|---|---|
| Bezier curve | `examples/bezier-curve.json` |
| B-Spline curve | `examples/bspline-curve.json` |
| NURBS curve (rational, exact circle) | `examples/nurbs-curve-circle.json` |
| NURBS surface | `examples/nurbs-surface.json` |
| all of the above at once | `examples/all-geometry.json` |

## Structure

Ports and adapters, kept deliberately thin. The point is that the two SDKs never meet:

```
src/domain/GeometryDefinition.h    value types + validating factories (no SDK, no Qt)
src/ports/IGeometryExporter.h      document -> file
src/ports/ICadworkImporter.h       file -> element ids (plain uint64_t)
src/config/JsonGeometryReader.*    the only place nlohmann is used
src/adapters/OpenNurbsExporter.*   the only place ON_* is used
src/adapters/CadworkRhinoImporter.* the only place CwAPI3D is used
src/Plugin.*                       composition root and plugin_x64_init
```

## JSON schema

```jsonc
{
  "name": "optional label",
  "curves": [
    {
      "type": "nurbs" | "bspline" | "bezier",
      "degree": 3,                       // derived for "bezier" when omitted
      "controlPoints": [[x, y, z], [x, y, z, w]],
      "knots": [ ... ]                   // derived for "bezier"/"bspline" when omitted
    }
  ],
  "surfaces": [
    {
      "uDegree": 3, "vDegree": 3,
      "uCount": 4,  "vCount": 4,
      "controlPoints": [ ... ],          // row-major: index u * vCount + v
      "uKnots": [ ... ], "vKnots": [ ... ]  // derived when omitted
    }
  ]
}
```

A control point is `[x, y, z]` (weight 1) or `[x, y, z, w]`. Coordinates are millimetres.

What each type may omit is the whole point of the distinction:

* **bezier** - one span only, so `degree = controlPoints - 1` and the knot vector is fully determined.
* **bspline** - non-rational by definition; a weight other than 1 is rejected. Knots default to
  clamped uniform.
* **nurbs** - nothing is derived. Weights and knots must be stated, because that is what a NURBS is
  for.

### Knot vector convention

Configs and the domain model store the **full clamped knot vector**, `controlPoints + degree + 1`
entries, the way most CAD kernels state it. openNURBS drops the two superfluous outer knots, so its
`m_knot[]` holds `degree + controlPoints - 1` entries. That conversion happens once, inside
`OpenNurbsExporter`, and nowhere else.

### Surfaces are written as single-face BREPs

A patch leaves the exporter as an `ON_Brep` with one face, not as a top-level `ON_NurbsSurface`.

Writing the bare surface is legal `.3dm` - it is what Rhino itself does, because Rhino rebuilds the
face when it reads the file back - but the object then carries no topology at all: no face, no outer
loop, no trims, no edges, no vertices. cadwork's Rhino reader builds its bodies from that topology,
so a bare surface object gives it nothing to convert and `importRhinoFile` creates **no element** for
the patch, while the curves in the same file come in fine. `ON_NurbsSurface::IsValid()` passing
proves the mathematics, not the importability.

`ON_Brep::NewFace()` copies the surface into the brep and adds the four corner vertices, the four
boundary edges and the outer loop's four trims (south, east, north, west);
`SetTolerancesBoxesAndFlags()` then finishes the vertex and trim tolerances, the trim iso/type flags,
the loop type and the trim boxes.

Edge tolerances are the one thing it is asked *not* to touch, and the exporter sets them itself.
`ON_Brep::SetEdgeTolerance()` is a stub in the public toolkit: for any edge that carries trims it
writes `ON_UNSET_VALUE` and leaves the real computation to Rhino's internal `TL_Brep` override, so
letting it run poisons every edge of a freshly built face and `IsValid()` rejects the brep. A natural
boundary edge *is* the surface's iso-curve, so it is exact and `0.0` is the truthful value - the
toolkit simply has no way to derive that.

Like the knot conversion, all of this lives inside `OpenNurbsExporter` - the domain still knows only
`SurfaceDefinition`.

## Build

openNURBS is not in vcpkg and is fetched and built from source on first configure, which takes a
while. Everything else comes from vcpkg (`D:/vcpkg`, which carries the `cwapi3d` port).

```bash
"C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" -vcvars_ver=14.44
cmake --preset local-debug -DCADWORK_API_DIR="<cadwork install>/API.x64"
cmake --build out/build/local-debug
ctest --test-dir out/build/local-debug --output-on-failure
```

`CADWORK_API_DIR` is optional; when set, the DLL and `examples/` are copied to
`<CADWORK_API_DIR>/cw_opennurbs/` after every build.

## Tests

`tests/` uses GoogleTest and does not need a cadwork instance. The exporter tests write a real `.3dm`
and read it back through openNURBS, asserting degree, control point count, knot count, rationality
and - for the circle - that evaluating the curve really does give a constant radius. A file that
merely "did not throw" would prove nothing about the knot and weight plumbing.

Surfaces are asserted on the same way, plus their object form: that the model really carries an
`ON_Brep` and *no* top-level `ON_NurbsSurface`, that the brep has one face, one loop, four trims,
four edges and four vertices, and that evaluating the face at its four domain corners lands on the
corner control points. The first two are the regression cover for the bare-surface defect that made
cadwork import nothing.
