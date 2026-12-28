// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text.Json.Nodes;
using g3;
using gs;

namespace g3cli
{
    public static partial class Commands
    {
        static double[] ParseVec3(string csv, string name)
        {
            string[] parts = (csv ?? "").Split(',');
            if (parts.Length != 3)
                throw new CommandException(ResultCodes.InvalidArguments, $"'{name}' must be 'x,y,z'");
            var v = new double[3];
            for (int i = 0; i < 3; ++i) {
                if (!double.TryParse(parts[i].Trim(), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out v[i]) || !double.IsFinite(v[i]))
                    throw new CommandException(ResultCodes.InvalidArguments, $"'{name}' component {i} must be a finite number");
            }
            return v;
        }

        static JsonArray WarningsArr(List<string> warnings)
        {
            var a = new JsonArray();
            foreach (string w in warnings) a.Add(w);
            return a;
        }

        static Command Hull3d()
        {
            var c = new Command() {
                Name = "hull3d",
                Description = "Exact 3D convex hull of a mesh or point cloud (g3.ConvexHull3). Returns exact volume numerator/denominator, facet/vertex counts, and writes the closed hull mesh.",
            };
            c.Params.Add(Input());
            c.Params.Add(Output());
            c.Params.Add(new Param("merge_coplanar", ParamType.Boolean, "merge coplanar triangular facets into polygonal hull facets") { Default = true });
            c.Params.Add(SelfIntersections());
            c.Params.Add(Binary());
            c.Run = args => {
                MeshFiles.CheckWritable(args.String("output"));
                var warnings = new List<string>();
                DMesh3 input = MeshFiles.Read(args.String("input"), warnings, allowEmpty: true);
                if (input.VertexCount == 0)
                    throw new CommandException(ResultCodes.EmptyMesh, "input has no vertices");

                var pts = new List<Vector3d>(input.VertexCount);
                foreach (int vid in input.VertexIndices())
                    pts.Add(input.GetVertex(vid));

                var hull = new ConvexHull3(pts) {
                    BuildMesh = true,
                    MergeCoplanarFaces = args.Bool("merge_coplanar")
                };
                if (!hull.Compute() || hull.Result == null || hull.Result.TriangleCount == 0) {
                    throw new CommandException(ResultCodes.OperationFailed, $"hull3d failed: {hull.Status}",
                        new JsonObject() { ["hull_status"] = Snake(hull.Status.ToString()) });
                }

                hull.ComputeExactVolume(out BigInteger num, out BigInteger den);
                MeshFiles.Write(args.String("output"), hull.Result, args.Bool("binary"), warnings: warnings);

                return new JsonObject() {
                    ["input"] = args.String("input"),
                    ["output"] = args.String("output"),
                    ["hull_status"] = Snake(hull.Status.ToString()),
                    ["hull_vertices"] = hull.HullVertices.Length,
                    ["hull_facets"] = hull.HullFacets.Length,
                    ["hull_triangles"] = hull.HullTriangles.Length,
                    ["volume"] = MeshReport.Num(hull.Volume),
                    ["exact_volume_num"] = num.ToString(),
                    ["exact_volume_den"] = den.ToString(),
                    ["mesh"] = MeshReport.Metrics(hull.Result, args.Bool("self_intersections")),
                    ["warnings"] = WarningsArr(warnings),
                };
            };
            return c;
        }

        static Command PlaneCut()
        {
            var c = new Command() {
                Name = "plane_cut",
                Description = "Cut a mesh by a plane (origin, normal), removing the positive-side half-space and optionally filling the cut boundary loops (g3.MeshPlaneCut).",
            };
            c.Params.Add(Input());
            c.Params.Add(Output());
            c.Params.Add(new Param("origin", ParamType.String, "plane origin 'x,y,z'") { Required = true });
            c.Params.Add(new Param("normal", ParamType.String, "plane normal 'x,y,z' (positive side is removed)") { Required = true });
            c.Params.Add(new Param("fill_holes", ParamType.Boolean, "cap planar cut loops") { Default = true });
            c.Params.Add(new Param("collapse_degenerate", ParamType.Boolean, "collapse degenerate edges created on the cut") { Default = true });
            c.Params.Add(SelfIntersections());
            c.Params.Add(Binary());
            c.Run = args => {
                MeshFiles.CheckWritable(args.String("output"));
                double[] o = ParseVec3(args.String("origin"), "origin");
                double[] nArr = ParseVec3(args.String("normal"), "normal");
                var normal = new Vector3d(nArr[0], nArr[1], nArr[2]);
                if (normal.LengthSquared == 0.0)
                    throw new CommandException(ResultCodes.InvalidArguments, "'normal' must be non-zero");
                normal.Normalize();

                var warnings = new List<string>();
                DMesh3 input = MeshFiles.Read(args.String("input"), warnings);
                var mesh = new DMesh3(input, true);

                var cut = new MeshPlaneCut(mesh, new Vector3d(o[0], o[1], o[2]), normal) {
                    CollapseDegenerateEdgesOnCut = args.Bool("collapse_degenerate")
                };
                if (!cut.Cut())
                    throw new CommandException(ResultCodes.OperationFailed, "plane_cut failed");

                bool filled = false;
                if (args.Bool("fill_holes")) {
                    filled = cut.FillHoles();
                    if (!filled)
                        warnings.Add(cut.CapNotClean ? "plane_cut: a cap is degenerate or crosses the mesh (eg shells of the input that cross, or lie inside each other facing the same way)"
                            : "plane_cut: FillHoles did not close all cut loops");
                }
                // a closed input whose half is not a clean solid is cut again with the checked cut (a clean half stays as it is)
                bool exact = false;
                if (args.Bool("fill_holes") && input.IsClosed() && mesh.TriangleCount > 0) {
                    string reason = MeshRobustRepair.NotCleanReason(mesh);
                    if (reason == "" && cut.CapNotClean)
                        reason = "a cap lies on another cap";
                    if (reason != "") {
                        var solid = new SolidPlaneCut(input, cut.PlaneOrigin, normal) { ComputeRemoved = false };
                        if (solid.Compute()) {
                            mesh = solid.Kept;
                            exact = solid.IsExact;
                            filled = true;
                            warnings.RemoveAll(w => w.StartsWith("plane_cut:"));
                            if (solid.IsExact && (input.HasVertexNormals || input.HasVertexColors || input.HasVertexUVs))
                                warnings.Add("plane_cut: the exact cut keeps no vertex normals, colors or UVs");
                        } else
                            warnings.Add($"plane_cut: the result is not a clean solid ({reason}); the exact cut refused: {solid.Status} {solid.Error}");
                    }
                }
                if (mesh.TriangleCount == 0)
                    throw new CommandException(ResultCodes.EmptyMesh, "plane_cut removed all triangles");

                MeshFiles.Write(args.String("output"), mesh, args.Bool("binary"), warnings: warnings);
                return new JsonObject() {
                    ["input"] = args.String("input"),
                    ["output"] = args.String("output"),
                    ["origin"] = new JsonArray(o[0], o[1], o[2]),
                    ["normal"] = new JsonArray(normal.x, normal.y, normal.z),
                    ["cut_loops"] = cut.CutLoops?.Count ?? 0,
                    ["cut_loops_failed"] = cut.CutLoopsFailed,
                    ["holes_filled"] = filled,
                    ["exact_cut"] = exact,
                    ["mesh"] = MeshReport.Metrics(mesh, args.Bool("self_intersections")),
                    ["warnings"] = WarningsArr(warnings),
                };
            };
            return c;
        }

        static Command Partition()
        {
            var c = new Command() {
                Name = "partition",
                Description = "Exact multi-material conformal partition of 2 or more closed solids in a single exact arrangement (g3.ExactMeshPartition). " +
                    "Reports certified per-material volume intervals and the walls between the materials with their areas, and optionally writes one closed 2-manifold mesh per material into output_dir.",
            };
            c.Params.Add(new Param("inputs", ParamType.String, "comma-separated input mesh files (at least 2)") { Required = true, Positional = true });
            c.Params.Add(new Param("output_dir", ParamType.String, "optional directory to write mat_<id>.<ext> closed manifold meshes"));
            c.Params.Add(new Param("output_ext", ParamType.String, "extension for exported per-material meshes (default obj)") { Default = "obj", Enum = new[] { "obj", "stl", "ply", "off", "3mf", "gltf", "glb", "g3mesh" } });
            c.Params.Add(new Param("walls_output", ParamType.String, "optional .ply file with the walls of all materials, each once, with the face properties material_back and material_front (g3.MaterialComplexIO)"));
            c.Params.Add(new Param("rule", ParamType.String, "overlap resolution rule: lowest_index_wins or exact_occupancy_mask") { Default = "lowest_index_wins", Enum = new[] { "lowest_index_wins", "exact_occupancy_mask" } });
            c.Params.Add(new Param("strict_rounding", ParamType.Boolean, "enforce strict safe rounding") { Default = true });
            c.Params.Add(Binary());
            c.Run = args => {
                string[] paths = args.String("inputs").Split(',').Select(s => s.Trim()).Where(s => s.Length > 0).ToArray();
                if (paths.Length < 2)
                    throw new CommandException(ResultCodes.InvalidArguments, "'inputs' requires at least 2 comma-separated mesh files");

                string outDir = args.Has("output_dir") ? args.String("output_dir") : null;
                string outExt = args.String("output_ext");
                if (outDir != null) {
                    if (string.IsNullOrWhiteSpace(outDir))
                        throw new CommandException(ResultCodes.InvalidArguments, "'output_dir' must not be empty");
                    if (File.Exists(outDir))
                        throw new CommandException(ResultCodes.WriteError, $"output_dir '{outDir}' is an existing file");
                }
                string wallsFile = args.Has("walls_output") ? args.String("walls_output") : null;
                if (wallsFile != null) {
                    if (Path.GetExtension(wallsFile).ToLowerInvariant() != ".ply")
                        throw new CommandException(ResultCodes.UnknownFormat, $"cannot write '{wallsFile}': the walls are written as .ply");
                    // (in output_dir, which is made below, it must not replace the file of a material)
                    bool inOutDir = outDir != null && string.Equals(Path.GetDirectoryName(Path.GetFullPath(wallsFile)), Path.TrimEndingDirectorySeparator(Path.GetFullPath(outDir)),
                        OperatingSystem.IsLinux() ? StringComparison.Ordinal : StringComparison.OrdinalIgnoreCase);
                    if (inOutDir && System.Text.RegularExpressions.Regex.IsMatch(Path.GetFileName(wallsFile), "^mat_[0-9]+[.]" + outExt + "$", System.Text.RegularExpressions.RegexOptions.IgnoreCase))
                        throw new CommandException(ResultCodes.InvalidArguments, $"'walls_output' '{wallsFile}' has the name of a material's file in 'output_dir'");
                    if (!inOutDir)
                        MeshFiles.CheckOutputPath(wallsFile);
                }

                var warnings = new List<string>();
                var meshes = new List<DMesh3>(paths.Length);
                foreach (string p in paths)
                    meshes.Add(MeshFiles.Read(p, warnings));

                string ruleStr = args.String("rule");
                PartitionMaterialRule rule = ruleStr == "exact_occupancy_mask"
                    ? PartitionMaterialRule.ExactOccupancyMask
                    : PartitionMaterialRule.LowestIndexWins;

                var part = new ExactMeshPartition(meshes.ToArray()) {
                    Rule = rule,
                    StrictRounding = args.Bool("strict_rounding"),
                };
                if (!part.Compute()) {
                    throw new CommandException(ResultCodes.OperationFailed, $"partition failed: {part.Status}",
                        new JsonObject() { ["partition_status"] = Snake(part.Status.ToString()) });
                }

                if (outDir != null) {
                    try {
                        Directory.CreateDirectory(outDir);
                    } catch (Exception e) {
                        throw new CommandException(ResultCodes.WriteError, $"cannot create output_dir '{outDir}': {e.Message}");
                    }
                }

                var matsJson = new JsonArray();
                foreach (int matId in part.MaterialIds) {
                    var mObj = new JsonObject() { ["material_id"] = matId };
                    DMesh3 matMesh = part.ExtractMaterial(matId);
                    mObj["triangles"] = matMesh?.TriangleCount ?? 0;
                    mObj["vertices"] = matMesh?.VertexCount ?? 0;
                    mObj["volume"] = IntervalJson(part.ExactMaterialVolumes[matId]);
                    if (outDir != null && matMesh != null && matMesh.TriangleCount > 0) {
                        string outFile = Path.Combine(outDir, $"mat_{matId}.{outExt}");
                        MeshFiles.Write(outFile, matMesh, args.Bool("binary"), warnings: warnings);
                        mObj["output"] = outFile;
                    }
                    matsJson.Add(mObj);
                }

                var wallsJson = new JsonArray();
                foreach (MaterialInterface w in part.Interfaces())
                    wallsJson.Add(new JsonObject() { ["material_id"] = w.Material, ["other_id"] = w.Other, ["area"] = MeshReport.Num(w.Area), ["triangles"] = w.TriangleCount });

                if (wallsFile != null) {
                    IOWriteResult written = MaterialComplexIO.WriteFile(wallsFile, new MaterialComplex(part.Complex, part.InterfaceMaterials), args.Bool("binary"));
                    if (written.code != IOCode.Ok)
                        throw new CommandException(ResultCodes.WriteError, $"cannot write '{wallsFile}': {written.code}: {written.message}");
                }

                var result = new JsonObject() {
                    ["input_count"] = paths.Length,
                    ["rule"] = ruleStr,
                    ["partition_status"] = Snake(part.Status.ToString()),
                    ["rounding_clean"] = part.RoundingClean,
                    ["material_count"] = matsJson.Count,
                    ["materials"] = matsJson,
                    ["interfaces"] = wallsJson,
                    ["warnings"] = WarningsArr(warnings),
                };
                if (wallsFile != null)
                    result["walls_output"] = wallsFile;
                return result;
            };
            return c;
        }

        static JsonObject IntervalJson(MaterialVolumeInterval iv) => new JsonObject() {
            ["min"] = MeshReport.Num(iv.Lo),
            ["max"] = MeshReport.Num(iv.Hi),
        };

        static Command ToleranceBoolean()
        {
            var c = new Command() {
                Name = "tolerance_boolean",
                Description = "Certified 3-valued tolerance-band boolean (g3.ToleranceBandBoolean) on two nominal closed solids expanded by +/-tolerance. " +
                    "Reports certified Certain/Uncertain/Possible volume intervals and optionally writes the Certain and Possible meshes.",
            };
            c.Params.Add(new Param("input_a", ParamType.String, "first closed input mesh") { Required = true, Positional = true });
            c.Params.Add(new Param("input_b", ParamType.String, "second closed input mesh") { Required = true, Positional = true });
            c.Params.Add(new Param("op", ParamType.String, "boolean operation: union, intersection or difference") { Default = "difference", Enum = new[] { "union", "intersection", "difference" } });
            c.Params.Add(new Param("tolerance", ParamType.Number, "surface profile tolerance > 0") { Required = true });
            c.Params.Add(new Param("certain_output", ParamType.String, "optional output path for the Certain region mesh"));
            c.Params.Add(new Param("possible_output", ParamType.String, "optional output path for the Possible region mesh"));
            c.Params.Add(new Param("strict_rounding", ParamType.Boolean, "enforce strict safe rounding") { Default = true });
            c.Params.Add(Binary());
            c.Run = args => {
                double tau = args.Number("tolerance");
                if (!(tau > 0 && double.IsFinite(tau)))
                    throw new CommandException(ResultCodes.InvalidArguments, "'tolerance' must be a finite number > 0");
                if (args.Has("certain_output")) MeshFiles.CheckOutputPath(args.String("certain_output"));
                if (args.Has("possible_output")) MeshFiles.CheckOutputPath(args.String("possible_output"));

                var warnings = new List<string>();
                DMesh3 a = MeshFiles.Read(args.String("input_a"), warnings);
                DMesh3 b = MeshFiles.Read(args.String("input_b"), warnings);

                string opStr = args.String("op");
                ExactMeshBoolean.Operations op = opStr == "union"
                    ? ExactMeshBoolean.Operations.Union
                    : opStr == "intersection"
                        ? ExactMeshBoolean.Operations.Intersection
                        : ExactMeshBoolean.Operations.Difference;

                var tb = new ToleranceBandBoolean(
                    ToleranceSolid.FromNominal(a, tau),
                    ToleranceSolid.FromNominal(b, tau),
                    op) {
                    StrictRounding = args.Bool("strict_rounding")
                };
                if (!tb.Compute()) {
                    throw new CommandException(ResultCodes.OperationFailed, $"tolerance_boolean failed: {tb.Status}",
                        new JsonObject() { ["tolerance_status"] = Snake(tb.Status.ToString()) });
                }

                var o = new JsonObject() {
                    ["op"] = opStr,
                    ["tolerance"] = tau,
                    ["tolerance_status"] = Snake(tb.Status.ToString()),
                    ["certain_volume"] = IntervalJson(tb.CertainVolume),
                    ["uncertain_volume"] = IntervalJson(tb.UncertainVolume),
                    ["possible_volume"] = IntervalJson(tb.PossibleVolume),
                    ["volume_interval"] = IntervalJson(tb.VolumeInterval),
                };

                if (args.Has("certain_output")) {
                    DMesh3 cert = tb.CertainMesh ?? new DMesh3();
                    MeshFiles.Write(args.String("certain_output"), cert, args.Bool("binary"), warnings: warnings);
                    o["certain_output"] = args.String("certain_output");
                    o["certain_empty"] = cert.TriangleCount == 0;
                }
                if (args.Has("possible_output")) {
                    DMesh3 poss = tb.PossibleMesh ?? new DMesh3();
                    MeshFiles.Write(args.String("possible_output"), poss, args.Bool("binary"), warnings: warnings);
                    o["possible_output"] = args.String("possible_output");
                    o["possible_empty"] = poss.TriangleCount == 0;
                }
                o["warnings"] = WarningsArr(warnings);
                return o;
            };
            return c;
        }
    }
}
