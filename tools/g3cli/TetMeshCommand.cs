// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json.Nodes;
using g3;
using gs;

namespace g3cli
{
    public static partial class Commands
    {
        // ---- tetmesh ----

        static TetMeshWriter.Format TetFormat(string format, string output)
        {
            switch (format) {
                case "medit": return TetMeshWriter.Format.Medit;
                case "msh41": return TetMeshWriter.Format.Msh41;
                case "msh22": return TetMeshWriter.Format.Msh22;
                case "vtk": return TetMeshWriter.Format.Vtk;
            }
            TetMeshWriter.Format? f = TetMeshWriter.FormatOfExtension(output);
            if (f == null)
                throw new CommandException(ResultCodes.UnknownFormat,
                    $"cannot write '{output}': the extension must be .mesh (Medit), .msh (Gmsh 4.1) or .vtk (VTK), or give --format medit, msh41, msh22 or vtk");
            return f.Value;
        }

        static Command TetMesh()
        {
            var c = new Command() {
                Name = "tetmesh",
                Description = "Tetrahedral mesh of any input (MeshTetrahedralization). A closed input without size or wrap options is meshed without a wrap, within 0.1 % of its diagonal (docs/algorithms/ENVELOPE_TET_MESHING.md); every other one, and one where " +
                    "that is refused, with an alpha wrap, Delaunay refinement, flips and smoothing (docs/algorithms/TET_MESHING.md): a boundary that encloses the input at about 'offset' and follows its detail down to about 'alpha' ('method' in the result says which). " +
                    "Either way a valid tet mesh of a closed, 2-manifold boundary. " +
                    "Writes Medit .mesh, Gmsh .msh (4.1, or 2.2 with --format msh22) or VTK legacy .vtk (ASCII); no reader exists. Every boundary triangle has a marker " +
                    "(the group id of the nearest input triangle if the input has triangle groups, else its triangle id) and every tet a region id " +
                    "(connected component); the file refs are marker + 1 and region + 1 (0 = unmarked). With the wrap, an input with an enclosed cavity fails with tet_status cavity_input unless fill_enclosed_cavities; without it the cavity stays empty. Result: tet_status (success, or " +
                    "point_limit_reached: a valid mesh, less refined (max_steiner_points or the work bound of the refinement), with a warning), counts, 'valid' (exact check), quality statistics and 'targets' " +
                    "(the min_dihedral and max_radius_edge targets checked on the output: counts and 'met' flags, not a proof), the marker distances " +
                    "(boundary centroid to nearest input triangle; with --deviation also the Hausdorff distance), and 'fidelity' (volume_drift against the input's signed volume, e.g. 0.41 for 41 % more, null for an open input, and the largest vertex distances both ways; success does not bound them). Other statuses fail with operation_failed " +
                    "and wrap_status or tet_status; nothing is written then.",
            };
            c.Params.Add(Input());
            c.Params.Add(new Param("output", ParamType.String, "output tet mesh file (.mesh Medit, .msh Gmsh, .vtk VTK; see 'format')") { Required = true, Positional = true });
            c.Params.Add(new Param("format", ParamType.String, "auto: by the extension (.msh is Gmsh 4.1); medit; msh41; msh22 (Gmsh 2.2); vtk") { Enum = new[] { "auto", "medit", "msh41", "msh22", "vtk" }, Default = "auto" });
            c.Params.Add(new Param("method", ParamType.String, "auto: without a wrap for a closed input if no size or wrap option is given (one given with its default value, eg relative_alpha 40, does not count), else, and if that is refused, with the alpha wrap; wrap: always the alpha wrap, whose tets enclose the input") { Enum = new[] { "auto", "wrap" }, Default = "auto" });
            c.Params.Add(new Param("relative_alpha", ParamType.Number, "bounding box diagonal divided by this gives the wrap's alpha (library default 40; larger follows the input more closely at more tets)"));
            c.Params.Add(new Param("relative_offset", ParamType.Number, "bounding box diagonal divided by this gives the wrap's offset (library default 600)"));
            c.Params.Add(new Param("min_dihedral", ParamType.Number, "target for the smallest dihedral angle in degrees (0 = off; library default 10): tets below it are worked on by the refinement and improvement, and counted in targets"));
            c.Params.Add(new Param("final_min_dihedral", ParamType.Number, "opt-in: the finished tets are improved once more until no dihedral angle is below this many degrees (15 suits most inputs, for about 10 % more time; 0 = off, the library default). Only above min_dihedral. The new tets are used only if they are no worse and still follow the input (steps.final_angle 1, else 0); the angle reached is in targets.worst_min_dihedral_degrees. More tets miss max_radius_edge then, and values above about 25 can take very long"));
            c.Params.Add(new Param("max_radius_edge", ParamType.Number, "target for the radius-edge ratio (library default 2): tets above it are refined where the fixed surface allows, and counted in targets"));
            c.Params.Add(new Param("max_circumradius", ParamType.Number, "size bound in mesh units: tets with a larger circumradius are refined (0 = none, the library default; at least 1/100 of the bounding box diagonal)"));
            c.Params.Add(new Param("target_edge_length", ParamType.Number, "interior size control, uniform target edge length in mesh units (0 = none, the library default; at least 1/200 of the bounding box diagonal). The boundary keeps the wrap's spacing (relative_alpha), so it takes effect for sizes below it; sizes below a quarter of alpha are clamped (steps.size_clamped_tets)"));
            c.Params.Add(new Param("grading_factor", ParamType.Number, "interior size control, automatic: the edge length grows with the distance d to the boundary as (mean boundary edge length) + grading_factor * d (0 = none, the library default; at most 100)"));
            c.Params.Add(new Param("curvature_sizing_factor", ParamType.Number, "opt-in curvature size field: target edge length factor / k_max from smoothed principal curvature on the wrap, graded into the interior and clamped by MinSizeFactor * alpha (0 = none, the library default; at most 100)"));
            c.Params.Add(new Param("target_tet_count", ParamType.Integer, "opt-in target tetrahedron count: estimates h and relative_alpha from volume with at most one global-scale retry outside [0.5x, 2x]; never exceeds max_steiner_points (0 = off, the library default; up to 10000000)"));
            c.Params.Add(new Param("boundary_follows_size", ParamType.Boolean, "opt-in boundary sizing: with target_edge_length or curvature_sizing_factor, re-wraps with a graded local alpha so boundary triangles match interior size (default false)") { Default = false });
            c.Params.Add(new Param("max_steiner_points", ParamType.Integer, "stop refining after this many inserted points (status point_limit_reached; library default 2000000; the library's work bound of the refinement gives the same status)"));
            c.Params.Add(new Param("fill_enclosed_cavities", ParamType.Boolean, "an input with an enclosed cavity (a closed inward shell inside an outward one: a hollow solid) fails with tet_status cavity_input by default, as the tets would fill the cavity; true meshes it with the cavity filled (the solid of the outer shell)") { Default = false });
            c.Params.Add(new Param("max_volume_error", ParamType.Number, "largest volume error against the input as a fraction (0.05 = 5 %, the library default; 0 = no limit, and none on the shape and the distance). Above it three finer wraps are tried (about 6 and 23 times the tets). If none is below it, the best one is written with tet_status input_not_followed and a warning; with this option given the command fails instead and writes nothing"));
            c.Params.Add(new Param("max_surface_distance", ParamType.Number, "largest distance between the surfaces of the tets and the input as a fraction of the bounding box diagonal (0.02 = 2 %, the library default; 0 = no limit). Finer wraps, result and failure as for max_volume_error"));
            c.Params.Add(new Param("improve", ParamType.Boolean, "flips, smoothing, splits and contractions after the refinement (library default true)"));
            c.Params.Add(new Param("markers", ParamType.Boolean, "compute the boundary markers and region ids and write them as refs (false: every ref is 0)") { Default = true });
            c.Params.Add(Deviation());
            c.Params.Add(SelfIntersections());
            c.Run = args => {
                string output = args.String("output");
                TetMeshWriter.Format format = TetFormat(args.String("format"), output);
                var tm = new MeshTetrahedralization((DMesh3)null) { MeasureDistance = true };
                if (args.String("method") == "wrap") tm.Method = MeshTetrahedralization.TetMethod.AlphaWrap;
                if (args.Has("relative_alpha")) tm.RelativeAlpha = AtMost(Positive(args, "relative_alpha"), 1000, "relative_alpha");
                if (args.Has("relative_offset")) tm.RelativeOffset = AtMost(Positive(args, "relative_offset"), 100000, "relative_offset");
                if (args.Has("min_dihedral")) {
                    double a = args.Number("min_dihedral");
                    if (!(a >= 0 && a <= 70))
                        throw new CommandException(ResultCodes.InvalidArguments, "'min_dihedral' must be in [0, 70] degrees");
                    tm.SliverDihedralDegrees = a;
                }
                if (args.Has("final_min_dihedral")) {
                    double a = args.Number("final_min_dihedral");
                    if (!(a >= 0 && a <= 70))
                        throw new CommandException(ResultCodes.InvalidArguments, "'final_min_dihedral' must be in [0, 70] degrees");
                    tm.FinalDihedralDegrees = a;
                }
                if (args.Has("max_radius_edge")) {
                    double r = args.Number("max_radius_edge");
                    if (!(r >= 1.5 && r <= 1000))
                        throw new CommandException(ResultCodes.InvalidArguments, "'max_radius_edge' must be in [1.5, 1000] (the refinement's theory needs more than 2; below 1.5 it can take minutes)");
                    tm.MaxRadiusEdgeRatio = r;
                }
                if (args.Has("max_steiner_points")) {
                    int n = args.Integer("max_steiner_points");
                    if (n < 1 || n > 2000000)
                        throw new CommandException(ResultCodes.InvalidArguments, "'max_steiner_points' must be in 1..2000000 (the library default)");
                    tm.MaxSteinerPoints = n;
                }
                if (args.Has("max_volume_error")) {
                    double v = args.Number("max_volume_error");
                    if (!(v >= 0 && v <= 10))
                        throw new CommandException(ResultCodes.InvalidArguments, "'max_volume_error' must be in [0, 10] (0.05 = 5 %, 0 = no limit)");
                    tm.MaxVolumeError = v; if (v == 0) tm.RequireSameTopology = false;       // (the first try as it is)
                }
                if (args.Has("max_surface_distance")) {
                    double v = args.Number("max_surface_distance");
                    if (!(v >= 0 && v <= 10))
                        throw new CommandException(ResultCodes.InvalidArguments, "'max_surface_distance' must be in [0, 10] (0.02 = 2 % of the bounding box diagonal, 0 = no limit)");
                    tm.MaxWholeDistance = v;
                }
                if (args.Has("improve")) tm.Improve = args.Bool("improve");
                tm.FillEnclosedCavities = args.Bool("fill_enclosed_cavities");
                if (args.Has("curvature_sizing_factor")) {
                    double cf = args.Number("curvature_sizing_factor");
                    if (!(cf >= 0 && cf <= 100))
                        throw new CommandException(ResultCodes.InvalidArguments, "'curvature_sizing_factor' must be in [0, 100] (0 = none)");
                    tm.CurvatureSizingFactor = cf;
                }
                if (args.Has("target_tet_count")) {
                    int tc = args.Integer("target_tet_count");
                    if (tc < 0 || tc > 10000000)
                        throw new CommandException(ResultCodes.InvalidArguments, "'target_tet_count' must be in 0..10000000 (0 = off)");
                    tm.TargetTetCount = tc;
                }
                if (args.Has("boundary_follows_size")) tm.BoundaryFollowsSize = args.Bool("boundary_follows_size");
                var warnings = new List<string>();
                DMesh3 input = MeshFiles.Read(args.String("input"), warnings);
                tm.Mesh = input;
                double diagonal = input.GetBounds().DiagonalLength;
                if (args.Has("max_circumradius")) {
                    double r = args.Number("max_circumradius");
                    if (!(r >= 0) || (r > 0 && diagonal / r > 100))
                        throw new CommandException(ResultCodes.InvalidArguments, "'max_circumradius' must be 0 (none) or at least 1/100 of the bounding box diagonal (" + diagonal / 100 + ")");
                    tm.MaxCircumradius = r;
                }
                if (args.Has("target_edge_length")) {
                    double h = args.Number("target_edge_length");
                    if (!(h >= 0) || (h > 0 && diagonal / h > 200))
                        throw new CommandException(ResultCodes.InvalidArguments, "'target_edge_length' must be 0 (none) or at least 1/200 of the bounding box diagonal (" + diagonal / 200 + ")");
                    tm.TargetEdgeLength = h;
                }
                if (args.Has("grading_factor")) {
                    double g = args.Number("grading_factor");
                    if (!(g >= 0 && g <= 100))
                        throw new CommandException(ResultCodes.InvalidArguments, "'grading_factor' must be in [0, 100] (0 = none)");
                    tm.GradingFactor = g;
                }
                tm.Compute();
                string tetStatus = ToSnake(tm.Status.ToString()), wrapStatus = ToSnake(tm.WrapStatus.ToString());
                // (with cavity_input the wrap did not run: no wrap_status)
                var failure = tm.Status == MeshTetrahedralization.TetStatus.CavityInput ? new JsonObject() { ["tet_status"] = tetStatus }
                    : new JsonObject() { ["tet_status"] = tetStatus, ["wrap_status"] = wrapStatus };
                if (tm.Status == MeshTetrahedralization.TetStatus.WrapFailed && tm.WrapStatus == MeshAlphaWrap.WrapStatus.InvalidParameters)
                    throw new CommandException(ResultCodes.InvalidArguments, "tet mesh: the alpha wrap has invalid parameters" + (tm.Wrap?.Error != null ? ": " + tm.Wrap.Error : ""), failure);
                bool usable = tm.Status == MeshTetrahedralization.TetStatus.Success || tm.Status == MeshTetrahedralization.TetStatus.PointLimitReached
                    || (tm.Status == MeshTetrahedralization.TetStatus.InputNotFollowed && !args.Has("max_volume_error") && !(args.Has("max_surface_distance") && tm.MaxWholeDistance > 0));
                if (!usable || tm.Result == null || tm.Result.Tets.Count == 0)
                    throw new CommandException(ResultCodes.OperationFailed, "tet mesh failed: " + tetStatus + (tm.Status == MeshTetrahedralization.TetStatus.WrapFailed ? " (" + wrapStatus + ")" : "")
                        + (tm.Error != null ? ": " + tm.Error.Replace("(FillEnclosedCavities)", "(--fill-enclosed-cavities)") : ""), failure);
                if (tm.Status == MeshTetrahedralization.TetStatus.PointLimitReached)
                    warnings.Add((tm.Counts.ContainsKey("work_limit_reached") ? "the refinement work bound was reached" : "max_steiner_points reached") + ": the tet mesh is valid but not fully refined (see targets)");

                TetMesh3 t = tm.Result;
                TetMeshMarkers markers = args.Bool("markers") ? TetMeshMarkers.Compute(t, input) : null;
                try {
                    string dir = Path.GetDirectoryName(Path.GetFullPath(output));
                    if (Directory.Exists(dir) == false)
                        throw new CommandException(ResultCodes.WriteError, $"cannot write '{output}': directory does not exist");
                    TetMeshWriter.Write(output, t, markers, format);
                } catch (CommandException) {
                    throw;
                } catch (Exception e) {
                    throw new CommandException(ResultCodes.WriteError, $"cannot write '{output}': {e.Message}");
                }

                var o = new JsonObject() { ["input"] = args.String("input"), ["output"] = output };
                o["tet_status"] = tetStatus;
                bool withoutWrap = tm.Counts.ContainsKey("envelope");
                o["method"] = withoutWrap ? "without_wrap" : "wrap";
                o["wrap_status"] = withoutWrap ? null : wrapStatus;
                if (tm.EnvelopeRefusal != null) o["without_wrap_refusal"] = tm.EnvelopeRefusal;
                if (tm.SmallPartsKept != null) o["small_parts_kept"] = tm.SmallPartsKept.Value;
                if (tm.SmallPartsKept == false) warnings.Add("parts or hollow spaces below 1 % of the diagonal were lost, added or joined to others (see steps, small_*)");
                o["format"] = ToSnake(format.ToString());
                o["used_alpha"] = Val(tm.UsedAlpha);
                o["used_offset"] = Val(tm.UsedOffset);
                o["counts"] = new JsonObject() {
                    ["vertices"] = t.Vertices.Count, ["tets"] = t.Tets.Count, ["boundary_triangles"] = t.BoundaryTriangles.Count,
                    ["regions"] = markers?.RegionCount
                };
                var steps = new JsonObject();
                foreach (var kv in tm.Counts.OrderBy(k => k.Key, StringComparer.Ordinal)) steps[kv.Key] = kv.Value;
                o["steps"] = steps;
                string notValid = TetMeshQuality.NotValidReason(t);
                o["valid"] = notValid == null;
                o["not_valid_reason"] = notValid;

                TetQualityStatistics q = TetMeshQuality.Measure(t);
                o["quality"] = new JsonObject() {
                    ["min_dihedral_degrees"] = new JsonObject() { ["worst"] = Val(q.MinDihedral.Worst), ["worst_1_percent"] = Val(q.MinDihedral.Worst1Percent), ["median"] = Val(q.MinDihedral.Median) },
                    ["max_dihedral_degrees"] = new JsonObject() { ["worst"] = Val(q.MaxDihedral.Worst), ["median"] = Val(q.MaxDihedral.Median) },
                    ["radius_edge"] = new JsonObject() { ["worst"] = Val(q.RadiusEdge.Worst), ["worst_1_percent"] = Val(q.RadiusEdge.Worst1Percent), ["median"] = Val(q.RadiusEdge.Median) },
                    ["tets_below_10_degrees"] = q.MinDihedralBelow10,
                    ["tets_radius_edge_above_2"] = q.RadiusEdgeAbove2,
                    ["total_volume"] = Val(q.TotalVolume),
                };
                TetTargetReport tr = tm.Targets;
                o["targets"] = new JsonObject() {
                    ["min_dihedral_degrees"] = Val(tr.MinDihedralDegrees),
                    ["max_radius_edge"] = Val(tr.MaxRadiusEdgeRatio),
                    ["tets_below_min_dihedral"] = tr.TetsBelowMinDihedral,
                    ["tets_above_max_radius_edge"] = tr.TetsAboveRadiusEdge,
                    ["worst_min_dihedral_degrees"] = Val(tr.WorstMinDihedral),
                    ["worst_radius_edge"] = Val(tr.WorstRadiusEdge),
                    ["min_dihedral_met"] = tr.MinDihedralMet,
                    ["radius_edge_met"] = tr.RadiusEdgeMet,
                    ["met"] = tr.Met,
                };

                if (tr.Met == false) {
                    var missed = new List<string>();
                    if (tr.MinDihedralMet == false) missed.Add($"{tr.TetsBelowMinDihedral} tets below the minimum dihedral {Val(tr.MinDihedralDegrees)} degrees (worst {Val(tr.WorstMinDihedral)})");
                    if (tr.RadiusEdgeMet == false) missed.Add($"{tr.TetsAboveRadiusEdge} tets above the radius-edge ratio {Val(tr.MaxRadiusEdgeRatio)} (worst {Val(tr.WorstRadiusEdge)})");
                    warnings.Add("the quality targets are not met: " + string.Join("; ", missed) + " (see targets)");
                }

                var dev = new JsonObject();
                if (markers != null) {
                    int distinct = markers.BoundaryMarker.Where(x => x >= 0).Distinct().Count();
                    o["markers"] = new JsonObject() {
                        ["kind"] = markers.MarkersAreGroups ? "group_id" : "triangle_id",
                        ["distinct"] = distinct,
                        ["ref_offset"] = 1,
                    };
                    dev["boundary_to_input_max"] = Val(markers.MaxBoundaryDistance);
                    dev["boundary_to_input_mean"] = Val(markers.MeanBoundaryDistance);
                    dev["boundary_to_input_max_relative"] = Val(diagonal > 0 ? markers.MaxBoundaryDistance / diagonal : 0);
                    dev["sampled_at"] = "boundary triangle centroids";
                }
                DMesh3 boundary = t.ToSurfaceMesh();
                if (args.Bool("deviation"))
                    dev["hausdorff"] = Hausdorff(input, boundary);
                o["deviation"] = dev;
                TetMeshFidelity fid = tm.Fidelity;
                o["fidelity"] = new JsonObject() {
                    ["volume_drift"] = Val(fid.VolumeDrift),
                    ["max_boundary_vertex_to_input"] = Val(fid.MaxBoundaryVertexToInput),
                    ["max_input_vertex_to_boundary"] = Val(fid.MaxInputVertexToBoundary),
                };
                if (double.IsNaN(fid.VolumeError) && !tm.FillEnclosedCavities) { fid.Judge(t, input); fid.CompareSolid(t, input); fid.MeasureWholeDistance(t, input); }       // (--max-volume-error 0)
                if (fid.VolumeError > 0.05)
                    warnings.Add(FormattableString.Invariant($"the tets do not follow the input: the volume is off by {100 * fid.VolumeError:0.#} % (a finer wrap: --relative-alpha and --relative-offset)"));
                double apart = double.IsNaN(fid.WholeSurfaceDistance) ? fid.SurfaceDistance : fid.WholeSurfaceDistance;
                if (apart > 0.02 * diagonal)
                    warnings.Add(FormattableString.Invariant($"the tets do not follow the input everywhere: the surfaces are up to {100 * apart / diagonal:0.#} % of the diagonal apart, eg a filled pocket"));
                if (fid.Topology == TetMeshFidelity.TopologyResult.Different)
                    warnings.Add("a through hole of the input is filled, separate parts are joined or a narrow gap is bridged in places");
                else if (fid.SolidTopology == TetMeshFidelity.TopologyResult.Different)
                    warnings.Add("the tets do not have the shape of the input, whose faces cross: " + fid.ShapeNote);
                o["fidelity"]["volume_error"] = Val(fid.VolumeError);
                o["fidelity"]["surface_distance"] = Val(fid.SurfaceDistance);
                o["fidelity"]["whole_surface_distance"] = Val(fid.WholeSurfaceDistance);
                o["fidelity"]["topology"] = ToSnake(fid.Topology.ToString());
                o["fidelity"]["solid_topology"] = ToSnake(fid.SolidTopology.ToString());
                o["fidelity"]["shape_note"] = fid.ShapeNote;
                o["input_mesh"] = MeshReport.Metrics(input, false);
                o["boundary_mesh"] = MeshReport.Metrics(boundary, args.Bool("self_intersections"));
                o["warnings"] = Warnings(warnings);
                return o;
            };
            return c;
        }
    }
}
