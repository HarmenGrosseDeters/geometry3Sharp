// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Text.Json.Nodes;
using g3;
using gs;

namespace g3cli
{
    public static partial class Commands
    {
        static JsonArray ListWarnings(List<string> warnings)
        {
            var a = new JsonArray();
            foreach (string w in warnings) a.Add(w);
            return a;
        }

        static Command Icp()
        {
            var c = new Command() {
                Name = "icp",
                Description = "Rigid Iterative Closest Point alignment of a source mesh or point cloud onto a target mesh (g3.MeshICP). " +
                    "Returns translation, rotation quaternion, alignment error, and optionally writes the aligned source mesh.",
            };
            c.Params.Add(new Param("source", ParamType.String, $"source mesh or point cloud file ({string.Join(", ", MeshFiles.PointCloudReadFormats)})") { Required = true, Positional = true });
            c.Params.Add(new Param("target", ParamType.String, "target mesh file") { Required = true, Positional = true });
            c.Params.Add(new Param("output", ParamType.String, "optional output path for the aligned source mesh") { Positional = true });
            c.Params.Add(new Param("max_iterations", ParamType.Integer, "maximum ICP iterations") { Default = 25 });
            c.Params.Add(new Param("max_distance", ParamType.Number, "optional outlier correspondence cutoff distance"));
            c.Params.Add(Binary());
            c.Run = args => {
                if (args.Has("output")) MeshFiles.CheckWritable(args.String("output"));
                int maxIters = args.Integer("max_iterations");
                if (maxIters < 1 || maxIters > 1000)
                    throw new CommandException(ResultCodes.InvalidArguments, "'max_iterations' must be in 1..1000");
                double maxDist = args.Has("max_distance") ? args.Number("max_distance") : double.MaxValue;
                if (args.Has("max_distance") && !(maxDist > 0 && double.IsFinite(maxDist)))
                    throw new CommandException(ResultCodes.InvalidArguments, "'max_distance' must be a finite number > 0");

                var warnings = new List<string>();
                DMesh3 src = MeshFiles.Read(args.String("source"), warnings, allowEmpty: true, allowPointCloudFormats: true);
                if (src.VertexCount == 0) throw new CommandException(ResultCodes.EmptyMesh, "source has no vertices");
                DMesh3 target = MeshFiles.Read(args.String("target"), warnings);

                var tree = new DMeshAABBTree3(target, true);
                var icp = new MeshICP(src, tree) {
                    MaxIterations = maxIters,
                    MaxAllowableDistance = maxDist
                };
                icp.Solve(false);

                Quaterniond q = icp.Rotation;
                Vector3d t = icp.Translation;
                if (!icp.Converged)
                    warnings.Add($"ICP did not converge within max_iterations ({maxIters}); alignment error is {icp.Error.ToString("G6", System.Globalization.CultureInfo.InvariantCulture)}");
                var o = new JsonObject() {
                    ["source"] = args.String("source"),
                    ["target"] = args.String("target"),
                    ["converged"] = icp.Converged,
                    ["translation"] = MeshReport.Vec(t),
                    ["rotation_quaternion"] = new JsonArray(MeshReport.Num(q.x), MeshReport.Num(q.y), MeshReport.Num(q.z), MeshReport.Num(q.w)),
                    ["error"] = MeshReport.Num(icp.Error),
                    ["max_iterations"] = maxIters,
                };

                if (args.Has("output")) {
                    var aligned = new DMesh3(src, true);
                    MeshTransforms.Rotate(aligned, Vector3d.Zero, q);
                    MeshTransforms.Translate(aligned, t);
                    MeshFiles.Write(args.String("output"), aligned, args.Bool("binary"), warnings: warnings);
                    o["output"] = args.String("output");
                }
                o["warnings"] = ListWarnings(warnings);
                return o;
            };
            return c;
        }

        static Command PointCloud()
        {
            var c = new Command() {
                Name = "point_cloud",
                Description = "Reconstruct a closed manifold surface mesh (gs.PointCloudSurface, which estimates and orients normals outward via gs.PointCloudNormals) " +
                    "from a point cloud (.ply, .xyz via mesh reader) or mesh vertices.",
            };
            c.Params.Add(new Param("input", ParamType.String, $"input point cloud or mesh file ({string.Join(", ", MeshFiles.PointCloudReadFormats)})") { Required = true, Positional = true });
            c.Params.Add(Output());
            c.Params.Add(new Param("orient_normals", ParamType.Boolean, "consistently orient estimated normals outward (only true is supported by gs.PointCloudSurface)") { Default = true });
            c.Params.Add(SelfIntersections());
            c.Params.Add(Binary());
            c.Run = args => {
                if (args.Has("orient_normals") && !args.Bool("orient_normals"))
                    throw new CommandException(ResultCodes.InvalidArguments,
                        "'orient_normals=false' is not supported by gs.PointCloudSurface (which always orients normals outward)");
                MeshFiles.CheckWritable(args.String("output"));
                var warnings = new List<string>();
                DMesh3 input = MeshFiles.Read(args.String("input"), warnings, allowEmpty: true, allowPointCloudFormats: true);
                if (input.VertexCount == 0)
                    throw new CommandException(ResultCodes.EmptyMesh, "input has no vertices");

                var pts = new List<Vector3d>(input.VertexCount);
                foreach (int vid in input.VertexIndices())
                    pts.Add(input.GetVertex(vid));

                var surf = new PointCloudSurface(pts);
                if (!surf.Compute() || surf.Result == null || surf.Result.TriangleCount == 0) {
                    throw new CommandException(ResultCodes.OperationFailed,
                        $"point_cloud reconstruction failed: {surf.Status}" + (string.IsNullOrEmpty(surf.Error) ? "" : ": " + surf.Error),
                        new JsonObject() { ["surface_status"] = Snake(surf.Status.ToString()) });
                }

                MeshFiles.Write(args.String("output"), surf.Result, args.Bool("binary"), warnings: warnings);
                return new JsonObject() {
                    ["input"] = args.String("input"),
                    ["output"] = args.String("output"),
                    ["input_points"] = pts.Count,
                    ["surface_status"] = Snake(surf.Status.ToString()),
                    ["mesh"] = MeshReport.Metrics(surf.Result, args.Bool("self_intersections")),
                    ["warnings"] = ListWarnings(warnings),
                };
            };
            return c;
        }

        static Command RemeshQuality()
        {
            var c = new Command() {
                Name = "remesh_quality",
                Description = "Run the worst-first triangle quality post-pass (gs.RemeshQualityPass) certified within max_deviation of the input mesh " +
                    "(or an optional reference mesh). Never lowers the smallest triangle angle.",
            };
            c.Params.Add(Input());
            c.Params.Add(Output());
            c.Params.Add(new Param("reference", ParamType.String, "optional reference mesh path for the deviation band (defaults to input)"));
            c.Params.Add(new Param("relative_deviation", ParamType.Number, "deviation band as a fraction of the reference bounding-box diagonal") { Default = 0.005 });
            c.Params.Add(new Param("crease_angle", ParamType.Number, "feature crease angle in degrees (0..180)") { Default = 30.0 });
            c.Params.Add(SelfIntersections());
            c.Params.Add(Binary());
            c.Run = args => {
                MeshFiles.CheckWritable(args.String("output"));
                double relDev = args.Number("relative_deviation");
                if (!(relDev > 0 && relDev <= 1.0 && double.IsFinite(relDev)))
                    throw new CommandException(ResultCodes.InvalidArguments, "'relative_deviation' must be in (0, 1]");
                double crease = args.Number("crease_angle");
                if (!(crease >= 0 && crease <= 180 && double.IsFinite(crease)))
                    throw new CommandException(ResultCodes.InvalidArguments, "'crease_angle' must be in [0, 180]");

                var warnings = new List<string>();
                DMesh3 input = MeshFiles.Read(args.String("input"), warnings);
                DMesh3 reference = args.Has("reference") ? MeshFiles.Read(args.String("reference"), warnings) : new DMesh3(input, true);
                DMesh3 work = new DMesh3(input, true);

                double diag = reference.GetBounds().DiagonalLength;
                var pass = new RemeshQualityPass(work, reference) {
                    MaxDeviation = relDev * diag,
                    CreaseAngleDegrees = crease
                };
                RemeshQualityResult r = pass.Compute();
                if (r.Status != RemeshQualityStatus.Improved && r.Status != RemeshQualityStatus.Unchanged) {
                    throw new CommandException(ResultCodes.OperationFailed,
                        $"remesh_quality failed: {r.Status}" + (string.IsNullOrEmpty(r.Error) ? "" : ": " + r.Error),
                        new JsonObject() { ["quality_status"] = Snake(r.Status.ToString()) });
                }
                if (r.Status == RemeshQualityStatus.Unchanged)
                    warnings.Add("remesh_quality made no changes (status: unchanged)");
                if (!r.ResultWithinBand)
                    warnings.Add("remesh_quality result is not certified within max_deviation (within_band: false)");

                MeshFiles.Write(args.String("output"), work, args.Bool("binary"), warnings: warnings);
                return new JsonObject() {
                    ["input"] = args.String("input"),
                    ["output"] = args.String("output"),
                    ["quality_status"] = Snake(r.Status.ToString()),
                    ["min_angle_before"] = MeshReport.Num(r.MinAngleBefore),
                    ["min_angle_after"] = MeshReport.Num(r.MinAngleAfter),
                    ["within_band"] = r.ResultWithinBand,
                    ["max_deviation"] = MeshReport.Num(relDev * diag),
                    ["mesh"] = MeshReport.Metrics(work, args.Bool("self_intersections")),
                    ["warnings"] = ListWarnings(warnings),
                };
            };
            return c;
        }
    }
}
