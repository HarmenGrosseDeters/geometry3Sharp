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
        static Command TerrainBasinsCommand()
        {
            var c = new Command() {
                Name = "terrain_basins",
                ReadOnly = true,
                Description = "Compute depression (basin) merge tree, spill levels, depths, and lake capacities of a terrain mesh (gs.TerrainBasins). " +
                    "Supports optional water level queries (volume_below and area_below) and max_basins truncation for compact JSON output.",
            };
            c.Params.Add(Input());
            c.Params.Add(new Param("up_axis", ParamType.String, "height axis: z (default), y or x") { Default = "z", Enum = new[] { "x", "y", "z" } });
            c.Params.Add(new Param("level", ParamType.Number, "optional water level to evaluate volume_below and area_below on each reported basin"));
            c.Params.Add(new Param("closed_only", ParamType.Boolean, "report only closed depressions (exclude open outlets and roots)") { Default = false });
            c.Params.Add(new Param("max_basins", ParamType.Integer, "maximum number of basin nodes to emit (default 128, 0 = all)") { Default = 128 });
            c.Run = args => {
                string upStr = args.String("up_axis");
                TerrainUpAxis up = upStr == "x" ? TerrainUpAxis.X : upStr == "y" ? TerrainUpAxis.Y : TerrainUpAxis.Z;
                int maxBasins = args.Integer("max_basins");
                if (maxBasins < 0)
                    throw new CommandException(ResultCodes.InvalidArguments, "'max_basins' must be >= 0");
                bool hasLevel = args.Has("level");
                double level = hasLevel ? args.Number("level") : 0.0;
                if (hasLevel && !double.IsFinite(level))
                    throw new CommandException(ResultCodes.InvalidArguments, "'level' must be a finite number");
                bool closedOnly = args.Bool("closed_only");

                var warnings = new List<string>();
                DMesh3 input = MeshFiles.Read(args.String("input"), warnings);
                if (input.TriangleCount == 0) throw new CommandException(ResultCodes.EmptyMesh, "input mesh has no triangles");

                var tb = new TerrainBasins {
                    Terrain = input,
                    UpAxis = up,
                    CancelF = () => args.Cancellation.IsCancellationRequested
                };
                if (!tb.Compute()) {
                    if (tb.Status == TerrainBasinsStatus.Cancelled)
                        throw new CommandException(ResultCodes.Cancelled, "terrain_basins cancelled");
                    throw new CommandException(ResultCodes.OperationFailed,
                        $"terrain_basins failed: {tb.Status}" + (string.IsNullOrEmpty(tb.Message) ? "" : ": " + tb.Message),
                        new JsonObject() { ["basins_status"] = Snake(tb.Status.ToString()) });
                }

                var nodesJson = new JsonArray();
                int emitted = 0;
                int closedCount = 0;
                for (int i = 0; i < tb.Nodes.Count; ++i) {
                    TerrainBasinNode n = tb.Nodes[i];
                    bool isClosed = !n.IsOpen && !n.IsOutside && double.IsFinite(n.SpillLevel);
                    if (isClosed) closedCount++;
                    if (closedOnly && !isClosed) continue;
                    if (maxBasins > 0 && emitted >= maxBasins) continue;
                    var item = new JsonObject() {
                        ["id"] = n.Id,
                        ["parent"] = n.Parent,
                        ["is_leaf"] = n.IsLeaf,
                        ["is_outside"] = n.IsOutside,
                        ["is_open"] = n.IsOpen,
                        ["min_height"] = MeshReport.Num(n.MinHeight),
                        ["level"] = MeshReport.Num(n.Level),
                        ["spill_level"] = MeshReport.Num(n.SpillLevel),
                        ["depth"] = MeshReport.Num(n.Depth),
                        ["capacity"] = MeshReport.Num(tb.Capacity(n.Id)),
                    };
                    if (hasLevel) {
                        item["query_level"] = MeshReport.Num(level);
                        item["volume_below"] = MeshReport.Num(tb.VolumeBelow(n.Id, level));
                        item["area_below"] = MeshReport.Num(tb.AreaBelow(n.Id, level));
                    }
                    nodesJson.Add(item);
                    emitted++;
                }

                var rootsJson = new JsonArray();
                foreach (int r in tb.Roots) rootsJson.Add(r);

                return new JsonObject() {
                    ["input"] = args.String("input"),
                    ["up_axis"] = upStr,
                    ["node_count"] = tb.Nodes.Count,
                    ["leaf_count"] = tb.LeafCount,
                    ["closed_basin_count"] = closedCount,
                    ["roots"] = rootsJson,
                    ["emitted_count"] = emitted,
                    ["truncated"] = maxBasins > 0 && (closedOnly ? closedCount : tb.Nodes.Count) > emitted,
                    ["basins"] = nodesJson,
                    ["warnings"] = Warnings(warnings),
                };
            };
            return c;
        }
    }
}
