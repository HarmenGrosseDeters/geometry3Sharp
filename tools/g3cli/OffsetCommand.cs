// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json.Nodes;
using g3;

namespace g3cli
{
    /// <summary>
    /// offset: the offset surface of a closed mesh by marching cubes on a signed distance grid (docs/design/CLI_MCP_UPDATE.md section 1,
    /// owner decision Q1: LinearEdges as an option, enclosure_claim "none"), or, opt-in with method mesh_offset, by gs.MeshOffset
    /// (docs/design/MESH_OFFSET.md section 10: a band certificate, enclosure_claim "band"; coordinator decision 2026-11-13,
    /// the default stays sdf_mc).
    /// </summary>
    public static partial class Commands
    {
        const long OffsetDefaultMaxCells = 16000000, OffsetMaxCellsLimit = 400000000;

        static Command Offset()
        {
            var c = new Command() {
                Name = "offset",
                Description = "Offset surface of a closed mesh at a signed distance (positive outward, negative inward): MeshSignedDistanceGrid on a regular grid, then MarchingCubes at that " +
                    "iso value (the example of docs/examples/OffsetSurfaceExample.cs). The grid cell is cell_size (mesh units) or relative_cell_size (fraction of the bounding box diagonal, default 0.01); " +
                    "the result is as fine as the cell, and features thinner than the cell vanish. root_mode: how vertices are placed along cell edges; linear_edges is one linear interpolation of the " +
                    "original corner samples without the endpoint nudges (the mode of the conservative marching cubes audit): it requires finite samples, no sample exactly at the iso value and crossings " +
                    "strictly inside their edges and never repairs a violation (the command then fails with operation_failed and offset_status linear_edges_precondition, and writes nothing). " +
                    "The result states enclosure_claim \"none\": this command promises nothing about the offset surface enclosing the input; the signed distance of a mesh is sampled in float and is " +
                    "not the exact 1-Lipschitz field the enclosure recipe (docs/design/CONSERVATIVE_MC_AUDIT.md) assumes. Inputs that are not closed, or whose triangles face inward (negative volume), are refused (the sign comes from the inside test; a mesh with some components inside out is not detected). " +
                    "method mesh_offset (opt-in) uses MeshOffset instead: dual contouring of the exact distance field with sharp creases where offset sheets meet, the self-intersection test decided exactly " +
                    "(self_intersection_free), and a proven band (band_deviation: every point of the result has a signed distance within that of distance; missing_bound: every point of the offset surface is within that of the result; band_certified: both within half a cell, so no part of the offset surface is missing); " +
                    "enclosure_claim is then \"band\". It needs a cell of at most half of |distance| (cell_size or relative_cell_size as for sdf_mc; default |distance| / 4), max_cells bounds its grid nodes, root_mode other than " +
                    "single_lerp and root_steps are refused, and the input must also be free of self-intersections (not checked; the inside test assumes it). " +
                    "Its result reports band_deviation, band_certified, uncertified_triangles, surface_complete, missing_bound, missing_points and self_intersection_free (with a warning when one of them is not clean; " +
                    "enclosure_claim is \"none\" if the band bound is not finite) instead of the sdf_mc fields cells, grid_cells, root_mode and root_steps; both report method.",
            };
            c.Params.Add(Input());
            c.Params.Add(Output());
            c.Params.Add(new Param("method", ParamType.String, "sdf_mc: signed distance grid + marching cubes (default); mesh_offset: MeshOffset (exact distance field, dual contouring, band certificate)") { Default = "sdf_mc", Enum = new[] { "sdf_mc", "mesh_offset" } });
            c.Params.Add(new Param("distance", ParamType.Number, "offset distance in mesh units, positive outward, negative inward") { Required = true });
            c.Params.Add(new Param("cell_size", ParamType.Number, "grid cell size in mesh units"));
            c.Params.Add(new Param("relative_cell_size", ParamType.Number, "grid cell size as a fraction of the bounding box diagonal of the input (default 0.01; method mesh_offset: default cell |distance| / 4)"));
            c.Params.Add(new Param("root_mode", ParamType.String, "how vertices are placed along cell edges") { Default = "single_lerp", Enum = new[] { "single_lerp", "lerp_steps", "bisection", "linear_edges" } });
            c.Params.Add(new Param("root_steps", ParamType.Integer, "lerp_steps and bisection: number of steps, 1..64 (library default 5)"));
            c.Params.Add(new Param("max_cells", ParamType.Integer, "refuse a grid with more cells than this, counted for the marching cubes grid and the signed distance grid, which is wider by 4 times the band of the distance (default 16 million cells, 64 MB of float samples), at most 400 million; with method mesh_offset: refuse more grid nodes than this " +
                "(about 17 bytes each: 16 million nodes are about 270 MB; MeshOffset's own limit of 2^28 nodes applies above)"));
            c.Params.Add(new Param("refine_uncertified", ParamType.Boolean, "method mesh_offset: contour the cells around uncertified triangles again at finer cells (MeshOffset.RefineUncertified); changes only results that are not certified") { Default = false });
            c.Params.Add(new Param("fallback_to_finer_cell", ParamType.Boolean, "method mesh_offset: compute a result that is still not certified once more at half the cell (MeshOffset.FallbackToFinerCell, up to 8 times the grid nodes, within max_cells); on unless false is given; kept only where it is better"));
            c.Params.Add(new Param("refine_missing_surface", ParamType.Boolean, "method mesh_offset: where a part of the offset surface is missing (thinner than about a cell), contour the cells around it again at finer cells (MeshOffset.RefineMissingSurface); on unless false is given; changes only results that lack surface; max_missing_refine_cells limits its work"));
            c.Params.Add(new Param("max_missing_refine_cells", ParamType.Integer, "method mesh_offset: limit on the work of refine_missing_surface in contoured cells (MeshOffset.MaxMissingRefineCells; default 1000000, mostly 10 to 40 s on 4 cores, up to about five times that at a tight tolerance; 0: no limit, single results take minutes); what is still missing at the limit is reported"));
            c.Params.Add(new Param("parallel", ParamType.Boolean, "use all cores (the result does not depend on it)") { Default = true });
            c.Params.Add(SelfIntersections());
            c.Params.Add(Binary());
            c.Run = args => {
                MeshFiles.CheckWritable(args.String("output"));
                double distance = args.Number("distance");
                if (!double.IsFinite(distance))
                    throw new CommandException(ResultCodes.InvalidArguments, "'distance' must be a finite number");
                if (args.Has("cell_size") && args.Has("relative_cell_size"))
                    throw new CommandException(ResultCodes.InvalidArguments, "give cell_size or relative_cell_size, not both");
                if (args.Has("cell_size") && !(args.Number("cell_size") > 0 && double.IsFinite(args.Number("cell_size"))))
                    throw new CommandException(ResultCodes.InvalidArguments, "'cell_size' must be a finite number > 0");
                if (args.Has("relative_cell_size") && !(args.Number("relative_cell_size") > 0 && args.Number("relative_cell_size") <= 1))
                    throw new CommandException(ResultCodes.InvalidArguments, "'relative_cell_size' must be in (0, 1]");
                string rootMode = args.String("root_mode");
                bool meshOffset = args.String("method") == "mesh_offset";
                if (meshOffset && (rootMode != "single_lerp" || args.Has("root_steps")))
                    throw new CommandException(ResultCodes.InvalidArguments, "root_mode and root_steps are options of method sdf_mc (mesh_offset places its vertices by dual contouring)");
                if (!meshOffset && (args.Bool("refine_uncertified") || args.Has("fallback_to_finer_cell") || args.Has("refine_missing_surface") || args.Has("max_missing_refine_cells")))
                    throw new CommandException(ResultCodes.InvalidArguments, "refine_uncertified, fallback_to_finer_cell, refine_missing_surface and max_missing_refine_cells are options of method mesh_offset");
                if (args.Has("root_steps")) {
                    if (rootMode != "lerp_steps" && rootMode != "bisection")
                        throw new CommandException(ResultCodes.InvalidArguments, "'root_steps' is an option of root_mode lerp_steps and bisection");
                    if (args.Integer("root_steps") < 1 || args.Integer("root_steps") > 64)
                        throw new CommandException(ResultCodes.InvalidArguments, "'root_steps' must be in 1..64");
                }
                long maxCells = OffsetDefaultMaxCells;
                if (args.Has("max_cells")) {
                    maxCells = args.Integer("max_cells");
                    if (maxCells < 1 || maxCells > OffsetMaxCellsLimit)
                        throw new CommandException(ResultCodes.InvalidArguments, $"'max_cells' must be in 1..{OffsetMaxCellsLimit}");
                }
                var warnings = new List<string>();
                DMesh3 input = MeshFiles.Read(args.String("input"), warnings);
                if (MeshIterators.BoundaryEdges(input).Any())
                    throw new CommandException(ResultCodes.OperationFailed, "offset needs a closed mesh (it has boundary edges): the sign of the distance comes from the inside test; repair it first");
                bool selfInt = args.Bool("self_intersections");
                JsonObject inputMetrics = MeshReport.Metrics(input, selfInt);
                if (inputMetrics["volume"] != null && inputMetrics["volume"].GetValue<double>() < 0)
                    throw new CommandException(ResultCodes.OperationFailed, "the closed input has a negative volume (its triangles face inward): the inside test would take the outside for the inside; reorient it first (repair, or convert after flipping)",
                        new JsonObject() { ["offset_status"] = "inside_out_input", ["enclosure_claim"] = "none" });
                AxisAlignedBox3d box = input.CachedBounds;
                double diagonal = box.Diagonal.Length;
                if (!(diagonal > 0) || !double.IsFinite(diagonal))
                    throw new CommandException(ResultCodes.OperationFailed, "the input has no extent (or non-finite coordinates)");
                // default cell: a hundredth of the diagonal for sdf_mc; |distance| / 4 for mesh_offset (owner decision 2026-11-14), which needs a cell of at most |distance| / 2
                double cell = args.Has("cell_size") ? args.Number("cell_size")
                    : args.Has("relative_cell_size") ? args.Number("relative_cell_size") * diagonal
                    : meshOffset ? 0.25 * Math.Abs(distance) : 0.01 * diagonal;
                if (meshOffset)
                    return OffsetByMeshOffset(args, input, inputMetrics, distance, cell, maxCells, selfInt, warnings);
                // the grid covers the input, the offset and two cells of margin (as docs/examples/OffsetSurfaceExample.cs)
                double margin = Math.Max(distance, 0) + 2 * cell;
                var gridBox = new AxisAlignedBox3d(box.Min - margin * Vector3d.One, box.Max + margin * Vector3d.One);
                if (!(Math.Abs(distance) / cell < 1e6) || !(cell >= diagonal * 1e-9))
                    throw new CommandException(ResultCodes.InvalidArguments, "the offset distance is more than a million cells, or the cell is below 1e-9 of the diagonal");
                int band = (int)Math.Ceiling(Math.Abs(distance) / cell) + 2;
                // the cell budget counts both grids: the marching cubes grid, and the signed distance grid, which MeshSignedDistanceGrid pads by 2 * band cells on each side
                double cells = (gridBox.Width / cell + 1) * (gridBox.Height / cell + 1) * (gridBox.Depth / cell + 1);
                double sdfCells = (box.Width / cell + 4.0 * band + 1) * (box.Height / cell + 4.0 * band + 1) * (box.Depth / cell + 4.0 * band + 1);
                if (!(cells <= maxCells) || !(sdfCells <= maxCells))
                    throw new CommandException(ResultCodes.InvalidArguments,
                        $"the grids would have {cells:G4} (marching cubes) and {sdfCells:G4} (signed distance, 4 bytes each) cells (cell size {cell:G4}, distance {distance:G4}); " +
                        $"at most {maxCells} (max_cells): use a larger cell_size or relative_cell_size, or a smaller distance");

                bool parallel = args.Bool("parallel");
                var sdf = new MeshSignedDistanceGrid(input, cell) { ExactBandWidth = band, UseParallel = parallel };
                try {
                    sdf.Compute();
                } catch (ArgumentException e) {
                    throw new CommandException(ResultCodes.InvalidArguments, "the signed distance grid does not fit: " + e.Message);
                } catch (OutOfMemoryException) {
                    throw new CommandException(ResultCodes.OperationFailed, "out of memory for the signed distance grid: use a larger cell_size or a smaller distance");
                }
                var implicitF = new DenseGridTrilinearImplicit(sdf.Grid, sdf.GridOriginD, sdf.CellSize);
                var mc = new MarchingCubes() { Implicit = implicitF, IsoValue = distance, Bounds = gridBox, CubeSize = cell, ParallelCompute = parallel };
                switch (rootMode) {
                    case "lerp_steps": mc.RootMode = MarchingCubes.RootfindingModes.LerpSteps; break;
                    case "bisection": mc.RootMode = MarchingCubes.RootfindingModes.Bisection; break;
                    case "linear_edges": mc.RootMode = MarchingCubes.RootfindingModes.LinearEdges; break;
                    default: mc.RootMode = MarchingCubes.RootfindingModes.SingleLerp; break;
                }
                if (args.Has("root_steps")) mc.RootModeSteps = args.Integer("root_steps");
                try {
                    mc.Generate();
                } catch (Exception e) when (rootMode == "linear_edges" && (e is InvalidOperationException || e is ArgumentException)) {
                    // (LinearEdges never repairs a violation: the partial mesh must not be used)
                    throw new CommandException(ResultCodes.OperationFailed, "linear_edges: a precondition is violated: " + e.Message,
                        new JsonObject() { ["offset_status"] = "linear_edges_precondition", ["enclosure_claim"] = "none" });
                }
                DMesh3 result = mc.Mesh;
                if (result == null || result.TriangleCount == 0)
                    throw new CommandException(ResultCodes.OperationFailed, "the offset surface is empty (a negative distance beyond the inner half thickness, or a cell larger than the shape)",
                        new JsonObject() { ["offset_status"] = "empty", ["enclosure_claim"] = "none" });
                MeshFiles.Write(args.String("output"), result, args.Bool("binary"), warnings: warnings);
                var o = new JsonObject() {
                    ["input"] = args.String("input"), ["output"] = args.String("output"), ["offset_status"] = "ok", ["method"] = "sdf_mc",
                    ["distance"] = distance, ["cell_size"] = cell, ["cells"] = new JsonArray(mc.CellDimensions.x, mc.CellDimensions.y, mc.CellDimensions.z),
                    ["grid_cells"] = (long)mc.CellDimensions.x * mc.CellDimensions.y * mc.CellDimensions.z,
                    ["root_mode"] = rootMode, ["root_steps"] = (rootMode == "lerp_steps" || rootMode == "bisection") ? mc.RootModeSteps : (JsonNode)null,
                    ["enclosure_claim"] = "none",
                };
                o["input_mesh"] = inputMetrics;
                o["mesh"] = MeshReport.Metrics(result, selfInt);
                o["warnings"] = Warnings(warnings);
                return o;
            };
            return c;
        }

        /// <summary> method mesh_offset: a point of the result can be farther from the offset distance than the tolerance (half the requested cell). The way back to an input far from
        /// the origin adds its rounding after the triangles were counted, so the count alone does not say it </summary>
        internal static bool BeyondTheBand(int uncertified, double deviation, double tolerance) { return uncertified > 0 || deviation > tolerance; }

        // method mesh_offset: gs.MeshOffset with the command's cell and node budget
        static JsonObject OffsetByMeshOffset(Args args, DMesh3 input, JsonObject inputMetrics, double distance, double cell, long maxCells, bool selfInt, List<string> warnings)
        {
            if (distance == 0)
                throw new CommandException(ResultCodes.InvalidArguments, "method mesh_offset needs a nonzero distance");
            if (!(cell <= 0.5 * Math.Abs(distance)))
                throw new CommandException(ResultCodes.InvalidArguments,
                    $"method mesh_offset needs a cell of at most half of |distance| (cell {cell:G4}, distance {distance:G4}): use a smaller cell_size or relative_cell_size");
            long maxNodes = Math.Min(maxCells, 1L << 28);   // MeshOffset refuses grids above 2^28 nodes whatever MaxGridNodes says
            var o = new gs.MeshOffset(input, distance) { CellSize = cell, MaxGridNodes = maxNodes, UseParallel = args.Bool("parallel"),
                RefineUncertified = args.Bool("refine_uncertified"), FallbackToFinerCell = !args.Has("fallback_to_finer_cell") || args.Bool("fallback_to_finer_cell"),
                RefineMissingSurface = !args.Has("refine_missing_surface") || args.Bool("refine_missing_surface") };
            if (args.Has("max_missing_refine_cells")) o.MaxMissingRefineCells = args.Integer("max_missing_refine_cells");
            o.MaxStoredNodes = Math.Min(o.MaxStoredNodes, maxNodes);   // the sparse grid (where the dense one exceeds the limit) is bounded by the same --max-cells
            try {
                o.Compute();
            } catch (OutOfMemoryException) {
                throw new CommandException(ResultCodes.OperationFailed, "out of memory for the MeshOffset grid: use a larger cell_size or relative_cell_size, or a smaller max_cells",
                    new JsonObject() { ["offset_status"] = "failed", ["enclosure_claim"] = "none" });
            }
            switch (o.ResultStatus) {
                case gs.MeshOffset.Status.Success:
                    break;
                case gs.MeshOffset.Status.GridTooLarge:
                    throw new CommandException(ResultCodes.InvalidArguments, $"the narrow band would have more than {o.MaxStoredNodes} stored nodes (MaxStoredNodes, bounded by max_cells) or an axis of more than 2^21 cells: use a larger cell_size or relative_cell_size",
                        new JsonObject() { ["offset_status"] = "grid_too_large", ["enclosure_claim"] = "none" });
                case gs.MeshOffset.Status.Empty:
                    throw new CommandException(ResultCodes.OperationFailed, "nothing is left: a negative distance beyond the inner half thickness of every part removes it",
                        new JsonObject() { ["offset_status"] = "empty", ["enclosure_claim"] = "none" });
                case gs.MeshOffset.Status.LargePartMissing:
                    throw new CommandException(ResultCodes.OperationFailed, $"a large part of the offset surface is missing, up to {o.MissingDistance.ToString("G6", System.Globalization.CultureInfo.InvariantCulture)} away from the result (more than the distance): use a smaller cell_size than {o.UsedCellSize.ToString("G6", System.Globalization.CultureInfo.InvariantCulture)}"
                        + (o.RefineRejectReason == "work limit" ? ", or a larger max_missing_refine_cells" : o.RefineMissingSurface ? "" : ", or refine_missing_surface"),
                        new JsonObject() { ["offset_status"] = "large_part_missing", ["enclosure_claim"] = "none", ["missing_distance"] = MeshReport.Num(o.MissingDistance) });
                case gs.MeshOffset.Status.NotResolved:
                    throw new CommandException(ResultCodes.OperationFailed, (o.RefinementLimited
                        ? $"not resolved at this grid: a part thinner than about a cell may be left, and the refinement was stopped by the grid limits (max_cells or the refinement budget of {o.MaxRefinementNodes} nodes), not by the count of refinements: raise max_cells, or try cell_size {o.SuggestedCellSize.ToString("R", System.Globalization.CultureInfo.InvariantCulture)} (it may need a larger max_cells)"
                        : $"not resolved at this grid: a part thinner than about a cell may be left and was not found after {o.MaxCellRefinements} refinements; try cell_size {o.SuggestedCellSize.ToString("R", System.Globalization.CultureInfo.InvariantCulture)} or smaller"),
                        new JsonObject() { ["offset_status"] = "not_resolved", ["enclosure_claim"] = "none" });
                case gs.MeshOffset.Status.InvalidParameters:
                case gs.MeshOffset.Status.InvalidInput:
                case gs.MeshOffset.Status.NotClosed:
                case gs.MeshOffset.Status.InsideOut:
                    throw new CommandException(ResultCodes.InvalidArguments, "MeshOffset refused the input or the parameters: " + o.ResultStatus,
                        new JsonObject() { ["offset_status"] = "invalid", ["enclosure_claim"] = "none" });
                case gs.MeshOffset.Status.Failed:
                    throw new CommandException(ResultCodes.OperationFailed, "MeshOffset failed: " + o.ResultStatus + " (the contour is not closed and manifold)",
                        new JsonObject() { ["offset_status"] = "failed", ["enclosure_claim"] = "none" });
                default:
                    throw new CommandException(ResultCodes.OperationFailed, "MeshOffset stopped: " + o.ResultStatus,
                        new JsonObject() { ["offset_status"] = "failed", ["enclosure_claim"] = "none" });
            }
            // the band bound is proven whenever it is finite; an infinite one (a non-finite triangle bound) claims nothing
            bool bandFinite = double.IsFinite(o.BandDeviation);
            if (!bandFinite)
                warnings.Add("the band bound is not finite (a triangle bound was not finite): enclosure_claim none");
            else if (!o.BandCertified && BeyondTheBand(o.UncertifiedTriangles, o.BandDeviation, (o.FinerCellUsed ? 1 : 0.5) * o.UsedCellSize))
            {
                // name the options that bring most of these results within the band, as long as one is off
                var options = new List<string>();
                if (!args.Bool("refine_uncertified")) options.Add("refine_uncertified");
                if (!o.FallbackToFinerCell) options.Add("fallback_to_finer_cell");
                warnings.Add($"the result is not proven to be within half a cell of the offset distance: {o.UncertifiedTriangles} triangles exceed it, the proven bound is band_deviation"
                    + (options.Count == 2 ? $"; {options[0]} and {options[1]} bring most such results within it (slower)"
                        : options.Count == 1 ? $"; {options[0]} brings most such results within it (slower)" : "")
                    + (o.FinerCellTried && o.FinerCellStatus == gs.MeshOffset.Status.GridTooLarge
                        ? "; the finer grid of fallback_to_finer_cell did not fit the node limits (max_cells; at most 10 million stored nodes) or the memory" : ""));
            }
            if (!o.SelfIntersectionFree)
                warnings.Add("the result has self-intersections that the repair could not remove");
            bool thinPart = o.MissingThinDistance > 0 && o.MissingBound >= o.MissingThinDistance;       // (it alone makes the result incomplete: no refinement finds it)
            if (!o.SurfaceComplete && thinPart)
                warnings.Add("a part of the offset surface that is much thinner than a cell is missing in the result: it is up to missing_thin_distance away; only a much smaller cell_size can bring it back");
            if (!o.SurfaceComplete && (!thinPart || o.MissingPoints > 0))
                warnings.Add((o.MissingPoints > 0 ? "a part of the offset surface is missing in the result (thinner than about a cell): it is up to missing_bound away"
                        : "the result is not proven to hold all of the offset surface: a part of it can be up to missing_bound away")
                    + (o.RefineRejectReason == "work limit" ? "; max_missing_refine_cells 0 can bring it back (slower)" : o.RefineMissingSurface ? "; a smaller cell_size can bring it back" : "; refine_missing_surface brings most such parts back (slower)"));
            MeshFiles.Write(args.String("output"), o.Result, args.Bool("binary"), warnings: warnings);
            var r = new JsonObject() {
                ["input"] = args.String("input"), ["output"] = args.String("output"), ["offset_status"] = "ok", ["method"] = "mesh_offset",
                ["distance"] = distance, ["cell_size"] = o.UsedCellSize,
                ["band_deviation"] = MeshReport.Num(o.BandDeviation), ["band_certified"] = o.BandCertified, ["uncertified_triangles"] = o.UncertifiedTriangles,
                ["surface_complete"] = o.SurfaceComplete, ["missing_bound"] = MeshReport.Num(o.MissingBound), ["missing_points"] = o.MissingPoints,
                ["missing_thin_points"] = o.MissingThinPoints, ["missing_thin_distance"] = MeshReport.Num(o.MissingThinDistance),
                ["self_intersection_free"] = o.SelfIntersectionFree, ["enclosure_claim"] = bandFinite ? "band" : "none",
            };
            r["input_mesh"] = inputMetrics;
            r["mesh"] = MeshReport.Metrics(o.Result, selfInt);
            r["warnings"] = Warnings(warnings);
            return r;
        }
    }
}
