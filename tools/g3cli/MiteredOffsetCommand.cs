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
        static Command MiteredOffset()
        {
            var c = new Command() {
                Name = "mitered_offset",
                Description = "Feature-preserving exact mitered offset or open-sheet thickening (gs.MeshMiteredOffset). " +
                    "Modes: outward (closed solid +distance), inward (closed solid -distance), or double_sided (open sheet/soup +/-distance, thickness 2*distance). " +
                    "Preserves sharp creases and flat faces via exact plane offsets and boolean assembly; bevel-clamps acute miters at miter_limit * distance.",
            };
            c.Params.Add(Input());
            c.Params.Add(Output());
            c.Params.Add(new Param("distance", ParamType.Number, "positive offset distance (half-thickness in double_sided mode)") { Required = true });
            c.Params.Add(new Param("mode", ParamType.String, "offset mode: outward, inward or double_sided") { Default = "outward", Enum = new[] { "outward", "inward", "double_sided" } });
            c.Params.Add(new Param("miter_limit", ParamType.Number, "maximum miter extrusion ratio in [1, 1e4]") { Default = 4.0 });
            c.Params.Add(new Param("safe_rounding", ParamType.Boolean, "strict safe rounding and cleanliness verification") { Default = true });
            c.Params.Add(new Param("outward_octree_drop", ParamType.Boolean, "opt-in certified octree drop of buried primitives in outward mode") { Default = false });
            c.Params.Add(new Param("max_pieces", ParamType.Integer, "optional limit on exact boolean arrangement pieces (0 = unlimited)") { Default = 0 });
            c.Params.Add(SelfIntersections());
            c.Params.Add(Binary());
            c.Run = args => {
                MeshFiles.CheckWritable(args.String("output"));
                double distance = args.Number("distance");
                if (!(distance > 0 && double.IsFinite(distance)))
                    throw new CommandException(ResultCodes.InvalidArguments, "'distance' must be a finite number > 0");
                double miterLimit = args.Number("miter_limit");
                if (!(miterLimit >= 1.0 && miterLimit <= 1e4 && double.IsFinite(miterLimit)))
                    throw new CommandException(ResultCodes.InvalidArguments, "'miter_limit' must be in [1, 1e4]");
                int maxPieces = args.Integer("max_pieces");
                if (maxPieces < 0)
                    throw new CommandException(ResultCodes.InvalidArguments, "'max_pieces' must be >= 0");

                string modeStr = args.String("mode");
                MeshMiteredOffset.OffsetModes mode = modeStr == "inward"
                    ? MeshMiteredOffset.OffsetModes.Inward
                    : modeStr == "double_sided"
                        ? MeshMiteredOffset.OffsetModes.DoubleSided
                        : MeshMiteredOffset.OffsetModes.Outward;

                var warnings = new List<string>();
                DMesh3 input = MeshFiles.Read(args.String("input"), warnings);
                if (input.TriangleCount == 0) throw new CommandException(ResultCodes.EmptyMesh, "input mesh has no triangles");

                var op = new MeshMiteredOffset {
                    Mesh = input,
                    Mode = mode,
                    Distance = distance,
                    MiterLimit = miterLimit,
                    SafeRounding = args.Bool("safe_rounding"),
                    OutwardOctreeDrop = args.Bool("outward_octree_drop"),
                    MaxPieces = maxPieces,
                    Cancellation = args.Cancellation
                };
                bool ok = op.Compute();
                if (op.Status == MeshMiteredOffset.OffsetStatus.Cancelled)
                    throw new CommandException(ResultCodes.Cancelled, "mitered_offset cancelled");
                if (!ok || op.Result == null || (op.Status != MeshMiteredOffset.OffsetStatus.Success && op.Status != MeshMiteredOffset.OffsetStatus.Empty)) {
                    throw new CommandException(ResultCodes.OperationFailed,
                        $"mitered_offset failed: {op.Status}" + (string.IsNullOrEmpty(op.Error) ? "" : ": " + op.Error),
                        new JsonObject() {
                            ["offset_status"] = Snake(op.Status.ToString()),
                            ["polyhedra_count"] = op.PolyhedraCount,
                        });
                }
                if (op.Status == MeshMiteredOffset.OffsetStatus.Empty || op.Result.TriangleCount == 0) {
                    throw new CommandException(ResultCodes.EmptyMesh, "inward mitered_offset consumed the entire solid",
                        new JsonObject() {
                            ["offset_status"] = Snake(op.Status.ToString()),
                            ["polyhedra_count"] = op.PolyhedraCount,
                        });
                }

                MeshFiles.Write(args.String("output"), op.Result, args.Bool("binary"), warnings: warnings);
                var wArr = new JsonArray();
                foreach (string w in warnings) wArr.Add(w);
                return new JsonObject() {
                    ["input"] = args.String("input"),
                    ["output"] = args.String("output"),
                    ["mode"] = modeStr,
                    ["distance"] = distance,
                    ["miter_limit"] = miterLimit,
                    ["offset_status"] = Snake(op.Status.ToString()),
                    ["polyhedra_count"] = op.PolyhedraCount,
                    ["contacts"] = op.Contacts,
                    ["rounding_clean"] = op.RoundingClean,
                    ["input_mesh"] = MeshReport.Metrics(input, false),
                    ["mesh"] = MeshReport.Metrics(op.Result, args.Bool("self_intersections")),
                    ["warnings"] = wArr,
                };
            };
            return c;
        }
    }
}
