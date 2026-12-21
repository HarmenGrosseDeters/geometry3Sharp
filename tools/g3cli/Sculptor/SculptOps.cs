// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading;
using g3;
using gs;

namespace g3cli.Sculptor
{
    public static class SculptExactness
    {
        /// <summary> Exact predicate / exact arrangement / exact reflection with verified SafeRounding. </summary>
        public const string Exact = "exact";
        /// <summary> Exact distance-field contouring (MeshOffset) with certified deviation band. </summary>
        public const string BandCertified = "band_certified";

        public const string MethodExactArrangement = "exact_arrangement";
        public const string MethodExactReflection = "exact_reflection";
        public const string MethodBandCertified = "band_certified";
    }

    public sealed class SculptOp
    {
        public string Id;
        public string Type;
        public string Label;
        public JsonObject Params;

        public static readonly string[] SupportedTypes = {
            "add", "subtract", "intersect", "offset", "fillet", "mirror"
        };

        static readonly string[] EnvelopeKeys = { "id", "type", "label", "params" };
        static readonly string[] ApplyInputKeys = { "type", "label", "params" };
        static readonly string[] OffsetKeys = { "distance", "direction", "style", "miter_limit", "require_certified", "max_pieces" };
        static readonly string[] FilletKeys = { "radius", "style", "min_dihedral_deg", "mode", "require_certified", "max_pieces" };
        static readonly string[] MirrorKeys = { "axis", "offset", "mode", "max_pieces" };
        static readonly string[] BooleanParamKeys = { "primitive", "params", "transform", "max_pieces" };
        static readonly string[] Directions = { "outward", "inward" };
        static readonly string[] OffsetStyles = { "mitered", "rounded" };
        static readonly string[] FilletStyles = { "chamfer", "round" };
        static readonly string[] FilletModes = { "convex", "concave", "both" };
        static readonly string[] Axes = { "x", "y", "z" };
        static readonly string[] MirrorModes = { "flip", "union" };

        public static SculptOp ParseForApply(JsonElement el, string assignedId, string labelOverride, int maxTriangles)
        {
            SculptValidation.RequireObject(el, "op");
            SculptValidation.RejectUnknownKeys(el, "op", ApplyInputKeys);
            return ParseInternal(el, assignedId, labelOverride, maxTriangles, requireId: false);
        }

        public static SculptOp ParseFromLog(JsonElement el, string path, int maxTriangles)
        {
            SculptValidation.RequireObject(el, path);
            SculptValidation.RejectUnknownKeys(el, path, EnvelopeKeys);
            return ParseInternal(el, null, null, maxTriangles, requireId: true, path: path);
        }

        static SculptOp ParseInternal(JsonElement el, string assignedId, string labelOverride, int maxTriangles, bool requireId, string path = "op")
        {
            string id = requireId ? SculptValidation.RequireString(el, "id", path) : assignedId;
            string type = SculptValidation.RequireEnum(el, "type", path, SupportedTypes);
            SculptValidation.TryGetString(el, "label", path, out string inlineLabel);
            string label = SculptValidation.ValidateLabel(labelOverride ?? inlineLabel, $"{path}.label");

            JsonObject canonParams;
            switch (type) {
                case "add":
                case "subtract":
                case "intersect": {
                    if (!el.TryGetProperty("params", out JsonElement pEl))
                        throw SculptValidation.Invalid($"missing required object '{path}.params'");
                    SculptValidation.RequireObject(pEl, $"{path}.params");
                    SculptValidation.RejectUnknownKeys(pEl, $"{path}.params", BooleanParamKeys);
                    int maxPieces = SculptValidation.GetIntInRangeOrDefault(pEl, "max_pieces", $"{path}.params", 0, 0, SculptLimits.HardMaxPieces);
                    // Rebuild primitive element without max_pieces for SculptPrimitiveSpec.Parse.
                    var primObj = new JsonObject();
                    foreach (JsonProperty prop in pEl.EnumerateObject()) {
                        if (prop.Name == "max_pieces")
                            continue;
                        primObj[prop.Name] = JsonNode.Parse(prop.Value.GetRawText());
                    }
                    using var primDoc = JsonDocument.Parse(primObj.ToJsonString(Cli.Compact));
                    SculptPrimitiveSpec prim = SculptPrimitiveSpec.Parse(primDoc.RootElement, $"{path}.params", maxTriangles);
                    canonParams = prim.ToJson();
                    if (maxPieces > 0)
                        canonParams["max_pieces"] = maxPieces;
                    break;
                }
                case "offset": {
                    if (!el.TryGetProperty("params", out JsonElement pEl))
                        throw SculptValidation.Invalid($"missing required object '{path}.params'");
                    SculptValidation.RequireObject(pEl, $"{path}.params");
                    SculptValidation.RejectUnknownKeys(pEl, $"{path}.params", OffsetKeys);
                    double dist = SculptValidation.RequirePositiveDouble(pEl, "distance", $"{path}.params");
                    string dir = SculptValidation.GetEnumOrDefault(pEl, "direction", $"{path}.params", "outward", Directions);
                    string style = SculptValidation.GetEnumOrDefault(pEl, "style", $"{path}.params", "mitered", OffsetStyles);
                    double miterLimit = SculptValidation.GetPositiveDoubleOrDefault(pEl, "miter_limit", $"{path}.params", 4.0);
                    if (!(miterLimit >= 1.0 && miterLimit <= 1e4))
                        throw SculptValidation.Invalid($"'{path}.params.miter_limit' must be in [1, 1e4]");
                    bool requireCert = SculptValidation.GetBoolOrDefault(pEl, "require_certified", $"{path}.params", true);
                    int maxPieces = SculptValidation.GetIntInRangeOrDefault(pEl, "max_pieces", $"{path}.params", 0, 0, SculptLimits.HardMaxPieces);
                    canonParams = new JsonObject {
                        ["distance"] = dist,
                        ["direction"] = dir,
                        ["style"] = style,
                        ["miter_limit"] = miterLimit,
                        ["require_certified"] = requireCert
                    };
                    if (maxPieces > 0)
                        canonParams["max_pieces"] = maxPieces;
                    break;
                }
                case "fillet": {
                    if (!el.TryGetProperty("params", out JsonElement pEl))
                        throw SculptValidation.Invalid($"missing required object '{path}.params'");
                    SculptValidation.RequireObject(pEl, $"{path}.params");
                    SculptValidation.RejectUnknownKeys(pEl, $"{path}.params", FilletKeys);
                    double radius = SculptValidation.RequirePositiveDouble(pEl, "radius", $"{path}.params");
                    string style = SculptValidation.GetEnumOrDefault(pEl, "style", $"{path}.params", "chamfer", FilletStyles);
                    double minDihedral = SculptValidation.GetPositiveDoubleOrDefault(pEl, "min_dihedral_deg", $"{path}.params", 30.0);
                    if (!(minDihedral >= 5.0 && minDihedral <= 175.0))
                        throw SculptValidation.Invalid($"'{path}.params.min_dihedral_deg' must be in [5, 175]");
                    string mode = SculptValidation.GetEnumOrDefault(pEl, "mode", $"{path}.params", "convex", FilletModes);
                    if (style == "chamfer" && mode != "convex")
                        throw SculptValidation.Invalid($"'{path}.params.mode' must be 'convex' when style is 'chamfer' (use style 'round' for '{mode}')");
                    bool requireCert = SculptValidation.GetBoolOrDefault(pEl, "require_certified", $"{path}.params", true);
                    int maxPieces = SculptValidation.GetIntInRangeOrDefault(pEl, "max_pieces", $"{path}.params", 0, 0, SculptLimits.HardMaxPieces);
                    canonParams = new JsonObject {
                        ["radius"] = radius,
                        ["style"] = style,
                        ["min_dihedral_deg"] = minDihedral,
                        ["mode"] = mode,
                        ["require_certified"] = requireCert
                    };
                    if (maxPieces > 0)
                        canonParams["max_pieces"] = maxPieces;
                    break;
                }
                case "mirror": {
                    if (!el.TryGetProperty("params", out JsonElement pEl))
                        throw SculptValidation.Invalid($"missing required object '{path}.params'");
                    SculptValidation.RequireObject(pEl, $"{path}.params");
                    SculptValidation.RejectUnknownKeys(pEl, $"{path}.params", MirrorKeys);
                    string axis = SculptValidation.RequireEnum(pEl, "axis", $"{path}.params", Axes);
                    SculptValidation.TryGetFiniteDouble(pEl, "offset", $"{path}.params", out double offset);
                    string mode = SculptValidation.GetEnumOrDefault(pEl, "mode", $"{path}.params", "union", MirrorModes);
                    int maxPieces = SculptValidation.GetIntInRangeOrDefault(pEl, "max_pieces", $"{path}.params", 0, 0, SculptLimits.HardMaxPieces);
                    canonParams = new JsonObject {
                        ["axis"] = axis,
                        ["offset"] = offset,
                        ["mode"] = mode
                    };
                    if (maxPieces > 0)
                        canonParams["max_pieces"] = maxPieces;
                    break;
                }
                default:
                    throw SculptValidation.Invalid($"unsupported op type '{type}'");
            }

            return new SculptOp {
                Id = id,
                Type = type,
                Label = label,
                Params = canonParams
            };
        }

        public JsonObject ToJson()
        {
            var o = new JsonObject {
                ["id"] = Id,
                ["type"] = Type
            };
            if (!string.IsNullOrEmpty(Label))
                o["label"] = Label;
            o["params"] = Params.DeepClone();
            return o;
        }
    }

    public sealed class SculptMetrics
    {
        public int Vertices;
        public int Triangles;
        public int Edges;
        public int Components;
        public int BoundaryEdges;
        public int BowtieVertices;
        public int DegenerateTriangles;
        public int InconsistentOrientationEdges;
        public int InvertedComponents;
        public int SelfIntersections;
        public bool Closed;
        public bool Clean;
        public string NotCleanReason;
        public string NotCleanReasons;
        public double? Volume;
        public double Area;
        public int? Genus;
        public AxisAlignedBox3d Bounds;

        public JsonObject ToJson(double? volumeDelta = null)
        {
            var o = new JsonObject {
                ["clean"] = Clean,
                ["not_clean_reason"] = NotCleanReason,
                ["not_clean_reasons"] = NotCleanReasons,
                ["volume"] = Volume.HasValue ? MeshReport.Num(Volume.Value) : null,
                ["triangles"] = Triangles,
                ["vertices"] = Vertices,
                ["edges"] = Edges,
                ["area"] = MeshReport.Num(Area),
                ["closed"] = Closed,
                ["components"] = Components,
                ["single_component"] = Components == 1,
                ["genus"] = Genus.HasValue ? (JsonNode)Genus.Value : null,
                ["boundary_edges"] = BoundaryEdges,
                ["bowtie_vertices"] = BowtieVertices,
                ["degenerate_triangles"] = DegenerateTriangles,
                ["inconsistent_orientation_edges"] = InconsistentOrientationEdges,
                ["inverted_components"] = InvertedComponents,
                ["self_intersections"] = SelfIntersections,
                ["bounds"] = new JsonObject {
                    ["min"] = MeshReport.Vec(Bounds.Min),
                    ["max"] = MeshReport.Vec(Bounds.Max),
                    ["size"] = MeshReport.Vec(Bounds.Diagonal),
                    ["diagonal"] = MeshReport.Num(Bounds.DiagonalLength)
                }
            };
            if (volumeDelta.HasValue)
                o["volume_delta"] = MeshReport.Num(volumeDelta.Value);
            return o;
        }
    }

    public sealed class SculptStepOutcome
    {
        public int OpIndex;
        public string OpId;
        public string Type;
        public string Label;
        public string Exactness;
        public string ExactnessMethod;
        public bool BandCertified;
        public DMesh3 Mesh;
        public SculptMetrics Metrics;
        public double? VolumeDelta;

        public JsonObject ToSummaryJson()
        {
            return new JsonObject {
                ["op_index"] = OpIndex,
                ["op_id"] = OpId,
                ["type"] = Type,
                ["label"] = Label,
                ["exactness"] = Exactness,
                ["exactness_method"] = ExactnessMethod,
                ["clean"] = Metrics.Clean,
                ["volume"] = Metrics.Volume.HasValue ? MeshReport.Num(Metrics.Volume.Value) : null,
                ["volume_delta"] = VolumeDelta.HasValue ? MeshReport.Num(VolumeDelta.Value) : null,
                ["triangles"] = Metrics.Triangles,
                ["components"] = Metrics.Components,
                ["single_component"] = Metrics.Components == 1,
                ["genus"] = Metrics.Genus.HasValue ? (JsonNode)Metrics.Genus.Value : null,
                ["self_intersections"] = Metrics.SelfIntersections
            };
        }
    }

    public static class SculptOps
    {
        public static SculptMetrics ComputeMetrics(DMesh3 mesh, CancellationToken ct)
        {
            ct.ThrowIfCancellationRequested();
            var m = new SculptMetrics {
                Vertices = mesh.VertexCount,
                Triangles = mesh.TriangleCount,
                Edges = mesh.EdgeCount
            };

            if (mesh.TriangleCount == 0) {
                m.Bounds = AxisAlignedBox3d.Zero;
                m.NotCleanReason = "empty";
                m.NotCleanReasons = MeshRobustRepair.DescribeDefects(MeshRobustRepair.Defects.Empty);
                return m;
            }

            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            m.Components = comps.Count;

            m.BoundaryEdges = MeshIterators.BoundaryEdges(mesh).Count();
            m.BowtieVertices = MeshIterators.BowtieVertices(mesh).Count();
            m.Closed = m.BoundaryEdges == 0;

            m.Bounds = MeshRepairMetrics.TriangleBounds(mesh);
            double diag = m.Bounds.DiagonalLength;
            double areaEps = 1e-12 * diag * diag;
            m.DegenerateTriangles = mesh.TriangleIndices().Count(t => {
                double a = mesh.GetTriArea(t);
                return !double.IsFinite(a) || a < areaEps;
            });

            // Shift to triangle bounds center for accurate signed volume far from origin.
            Vector3d shift = m.Bounds.Center;
            Vector2d va = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), vid => mesh.GetVertex(vid) - shift);
            m.Volume = m.Closed && double.IsFinite(va.x) ? va.x : (double?)null;
            m.Area = va.y;

            MeshMeasurements.GenusResult genus = MeshMeasurements.Genus(mesh);
            m.Genus = genus.Valid ? genus.Genus : (int?)null;

            m.InconsistentOrientationEdges = MeshRepairMetrics.InconsistentlyOrientedEdges(mesh);
            ct.ThrowIfCancellationRequested();
            m.InvertedComponents = m.Closed ? MeshPostRepairCleanup.FindInvertedComponents(mesh).Count : 0;
            ct.ThrowIfCancellationRequested();
            m.SelfIntersections = MeshRepairMetrics.SelfIntersections(mesh);

            var defects = MeshRobustRepair.Defects.None;
            if (!m.Closed) defects |= MeshRobustRepair.Defects.NotClosed;
            if (m.BowtieVertices > 0) defects |= MeshRobustRepair.Defects.Bowties;
            if (m.DegenerateTriangles > 0) defects |= MeshRobustRepair.Defects.DegenerateTriangles;
            if (m.InconsistentOrientationEdges > 0) defects |= MeshRobustRepair.Defects.InconsistentOrientation;
            if (m.InvertedComponents > 0) defects |= MeshRobustRepair.Defects.InsideOutComponents;
            if (m.SelfIntersections > 0) defects |= MeshRobustRepair.Defects.SelfIntersections;

            m.NotCleanReason = !m.Closed ? "not closed"
                : m.BowtieVertices > 0 ? "bowties"
                : m.DegenerateTriangles > 0 ? "degenerate triangles"
                : m.InconsistentOrientationEdges > 0 ? "inconsistent orientation"
                : m.InvertedComponents > 0 ? "inside-out components"
                : m.SelfIntersections > 0 ? "self-intersections" : null;
            m.NotCleanReasons = defects == MeshRobustRepair.Defects.None ? null : MeshRobustRepair.DescribeDefects(defects);
            m.Clean = m.NotCleanReason == null;
            return m;
        }

        public static SculptStepOutcome Execute(DMesh3 current, SculptMetrics prevMetrics, SculptOp op, int opIndex, int maxTriangles, CancellationToken ct, int defaultMaxPieces = 0)
        {
            ct.ThrowIfCancellationRequested();
            DMesh3 next;
            string exactness;
            string method;
            bool bandCertified = true;

            switch (op.Type) {
                case "add":
                case "subtract":
                case "intersect": {
                    int maxPieces = op.Params.TryGetPropertyValue("max_pieces", out JsonNode mp) ? mp.GetValue<int>() : defaultMaxPieces;
                    var primObj = new JsonObject();
                    foreach (var kv in op.Params) {
                        if (kv.Key == "max_pieces")
                            continue;
                        primObj[kv.Key] = kv.Value?.DeepClone();
                    }
                    SculptPrimitiveSpec prim;
                    using (var primDoc = JsonDocument.Parse(primObj.ToJsonString(Cli.Compact)))
                        prim = SculptPrimitiveSpec.Parse(primDoc.RootElement, "op.params", maxTriangles);
                    DMesh3 tool = prim.Build(maxTriangles);

                    ExactMeshBoolean.Operations boolOp = op.Type == "add" ? ExactMeshBoolean.Operations.Union
                        : op.Type == "subtract" ? ExactMeshBoolean.Operations.Difference
                        : ExactMeshBoolean.Operations.Intersection;
                    next = RunExactBoolean(new[] { current, tool }, boolOp, maxPieces, op.Id, op.Type, ct);
                    exactness = SculptExactness.Exact;
                    method = SculptExactness.MethodExactArrangement;
                    break;
                }
                case "mirror": {
                    string axis = op.Params["axis"].GetValue<string>();
                    double offset = op.Params["offset"].GetValue<double>();
                    string mode = op.Params["mode"].GetValue<string>();
                    int maxPieces = op.Params.TryGetPropertyValue("max_pieces", out JsonNode mp) ? mp.GetValue<int>() : defaultMaxPieces;

                    DMesh3 reflected = ReflectMesh(current, axis, offset);
                    if (mode == "flip") {
                        next = reflected;
                        exactness = SculptExactness.Exact;
                        method = SculptExactness.MethodExactReflection;
                    } else {
                        next = RunExactBoolean(new[] { current, reflected }, ExactMeshBoolean.Operations.Union, maxPieces, op.Id, "mirror(union)", ct);
                        exactness = SculptExactness.Exact;
                        method = SculptExactness.MethodExactArrangement;
                    }
                    break;
                }
                case "offset": {
                    double dist = op.Params["distance"].GetValue<double>();
                    string dir = op.Params["direction"].GetValue<string>();
                    string style = op.Params["style"].GetValue<string>();
                    double miterLimit = op.Params["miter_limit"].GetValue<double>();
                    bool requireCert = op.Params["require_certified"].GetValue<bool>();
                    int maxPieces = op.Params.TryGetPropertyValue("max_pieces", out JsonNode mp) ? mp.GetValue<int>() : defaultMaxPieces;

                    if (style == "mitered") {
                        next = RunMiteredOffset(current, dist, dir, miterLimit, maxPieces, op.Id, ct);
                        exactness = SculptExactness.Exact;
                        method = SculptExactness.MethodExactArrangement;
                    } else {
                        double signedDist = dir == "inward" ? -dist : dist;
                        next = RunRoundedOffset(current, signedDist, requireCert, op.Id, ct, out bandCertified);
                        exactness = SculptExactness.BandCertified;
                        method = SculptExactness.MethodBandCertified;
                    }
                    break;
                }
                case "fillet": {
                    double radius = op.Params["radius"].GetValue<double>();
                    string style = op.Params["style"].GetValue<string>();
                    double minDihedral = op.Params["min_dihedral_deg"].GetValue<double>();
                    string mode = op.Params["mode"].GetValue<string>();
                    bool requireCert = op.Params["require_certified"].GetValue<bool>();
                    int maxPieces = op.Params.TryGetPropertyValue("max_pieces", out JsonNode mp) ? mp.GetValue<int>() : defaultMaxPieces;

                    if (style == "chamfer") {
                        if (mode != "convex")
                            throw SculptValidation.Invalid($"op '{op.Id}' (fillet chamfer) does not support mode '{mode}' (use style 'round')");
                        next = RunExactChamfer(current, radius, minDihedral, maxPieces, op.Id, ct);
                        exactness = SculptExactness.Exact;
                        method = SculptExactness.MethodExactArrangement;
                    } else {
                        next = RunRoundedFillet(current, radius, mode, requireCert, maxTriangles, op.Id, ct, out bandCertified);
                        exactness = SculptExactness.BandCertified;
                        method = SculptExactness.MethodBandCertified;
                    }
                    break;
                }
                default:
                    throw SculptValidation.Invalid($"unsupported op type '{op.Type}'");
            }

            if (next == null || next.TriangleCount == 0)
                throw new CommandException(ResultCodes.EmptyMesh, $"op '{op.Id}' ({op.Type}) produced an empty mesh; state unchanged");
            if (next.TriangleCount > maxTriangles)
                throw new CommandException(ResultCodes.PolicyRefused,
                    $"op '{op.Id}' ({op.Type}) produced {next.TriangleCount} triangles, exceeding max_triangles ({maxTriangles}); state unchanged");

            SculptMetrics metrics = ComputeMetrics(next, ct);
            if (!metrics.Clean)
                throw new CommandException(ResultCodes.OperationFailed,
                    $"op '{op.Id}' ({op.Type}) produced a non-clean mesh ({metrics.NotCleanReason}); state unchanged",
                    new JsonObject { ["not_clean_reason"] = metrics.NotCleanReason, ["not_clean_reasons"] = metrics.NotCleanReasons });

            double? volDelta = (prevMetrics?.Volume.HasValue == true && metrics.Volume.HasValue)
                ? metrics.Volume.Value - prevMetrics.Volume.Value
                : (double?)null;

            return new SculptStepOutcome {
                OpIndex = opIndex,
                OpId = op.Id,
                Type = op.Type,
                Label = op.Label,
                Exactness = exactness,
                ExactnessMethod = method,
                BandCertified = bandCertified,
                Mesh = next,
                Metrics = metrics,
                VolumeDelta = volDelta
            };
        }

        static DMesh3 RunExactBoolean(IEnumerable<DMesh3> meshes, ExactMeshBoolean.Operations op, int maxPieces, string opId, string opLabel, CancellationToken ct)
        {
            var boolOp = new ExactMeshBoolean(meshes, op) {
                SafeRounding = true,
                Seed = SculptLimits.FixedSeed,
                Cancellation = ct,
                MaxPieces = maxPieces > 0 ? maxPieces : 0
            };
            bool ok = boolOp.Compute();
            if (boolOp.Status == ExactMeshBoolean.BooleanStatus.Cancelled || ct.IsCancellationRequested)
                throw new OperationCanceledException(ct);
            if (!ok || boolOp.Status != ExactMeshBoolean.BooleanStatus.Success) {
                string reason = string.IsNullOrWhiteSpace(boolOp.Error) ? boolOp.Status.ToString() : boolOp.Error;
                throw new CommandException(ResultCodes.OperationFailed,
                    $"op '{opId}' ({opLabel}) exact boolean failed ({boolOp.Status}): {reason}; state unchanged");
            }
            if (!boolOp.RoundingClean)
                throw new CommandException(ResultCodes.OperationFailed,
                    $"op '{opId}' ({opLabel}) refused: SafeRounding did not verify a clean result; state unchanged");
            if (boolOp.Result == null || boolOp.Result.TriangleCount == 0)
                throw new CommandException(ResultCodes.EmptyMesh,
                    $"op '{opId}' ({opLabel}) produced an empty mesh; state unchanged");
            return boolOp.Result;
        }

        static DMesh3 ReflectMesh(DMesh3 source, string axis, double offset)
        {
            var copy = new DMesh3(source, false, false, false, false);
            foreach (int vid in copy.VertexIndices()) {
                Vector3d v = copy.GetVertex(vid);
                Vector3d r = axis == "x" ? new Vector3d(offset == 0.0 ? -v.x : 2.0 * offset - v.x, v.y, v.z)
                    : axis == "y" ? new Vector3d(v.x, offset == 0.0 ? -v.y : 2.0 * offset - v.y, v.z)
                    : new Vector3d(v.x, v.y, offset == 0.0 ? -v.z : 2.0 * offset - v.z);
                if (!double.IsFinite(r.x) || !double.IsFinite(r.y) || !double.IsFinite(r.z))
                    throw new CommandException(ResultCodes.InvalidArguments, "mirror produced non-finite coordinates");
                copy.SetVertex(vid, r);
            }
            // Reflection reverses handedness, so flip winding to keep outward normals and positive volume.
            copy.ReverseOrientation(false);
            return copy;
        }

        static DMesh3 RunMiteredOffset(DMesh3 current, double distance, string direction, double miterLimit, int maxPieces, string opId, CancellationToken ct)
        {
            var op = new MeshMiteredOffset {
                Mesh = current,
                Mode = direction == "inward" ? MeshMiteredOffset.OffsetModes.Inward : MeshMiteredOffset.OffsetModes.Outward,
                Distance = distance,
                MiterLimit = miterLimit,
                SafeRounding = true,
                MaxPieces = maxPieces > 0 ? maxPieces : 0,
                Cancellation = ct
            };
            bool ok = op.Compute();
            if (op.Status == MeshMiteredOffset.OffsetStatus.Cancelled || ct.IsCancellationRequested)
                throw new OperationCanceledException(ct);
            if (op.Status == MeshMiteredOffset.OffsetStatus.Empty)
                throw new CommandException(ResultCodes.EmptyMesh,
                    $"op '{opId}' (offset inward {distance}) consumed the entire solid; state unchanged");
            if (!ok || op.Status != MeshMiteredOffset.OffsetStatus.Success) {
                string reason = string.IsNullOrWhiteSpace(op.Error) ? op.Status.ToString() : op.Error;
                throw new CommandException(ResultCodes.OperationFailed,
                    $"op '{opId}' (offset mitered) failed ({op.Status}): {reason}; state unchanged");
            }
            if (!op.RoundingClean)
                throw new CommandException(ResultCodes.OperationFailed,
                    $"op '{opId}' (offset mitered) refused: SafeRounding did not verify a clean result; state unchanged");
            return op.Result;
        }

        static DMesh3 RunRoundedOffset(DMesh3 current, double signedDistance, bool requireCertified, string opId, CancellationToken ct, out bool bandCertified)
        {
            var op = new MeshOffset(current, signedDistance) {
                RelativeCellSize = 0.25,
                MaxGridNodes = 16_000_000,
                MaxStoredNodes = 4_000_000,
                UseParallel = true,
                CancelF = () => ct.IsCancellationRequested
            };
            bool ok = op.Compute();
            if (op.ResultStatus == MeshOffset.Status.Cancelled || ct.IsCancellationRequested)
                throw new OperationCanceledException(ct);
            if (op.ResultStatus == MeshOffset.Status.Empty)
                throw new CommandException(ResultCodes.EmptyMesh,
                    $"op '{opId}' (offset rounded {signedDistance}) consumed the entire solid; state unchanged");
            if (!ok || op.ResultStatus != MeshOffset.Status.Success || op.Result == null || op.Result.TriangleCount == 0)
                throw new CommandException(ResultCodes.OperationFailed,
                    $"op '{opId}' (offset rounded) failed ({op.ResultStatus}); state unchanged");
            bandCertified = op.BandCertified;
            if (!op.SelfIntersectionFree)
                throw new CommandException(ResultCodes.OperationFailed,
                    $"op '{opId}' (offset rounded) produced self-intersections; state unchanged");
            if (requireCertified && !op.BandCertified)
                throw new CommandException(ResultCodes.PolicyRefused,
                    $"op '{opId}' (offset rounded) was not band_certified ({op.UncertifiedTriangles} uncertified triangles); state unchanged");
            return op.Result;
        }

        static DMesh3 RunRoundedFillet(DMesh3 current, double radius, string mode, bool requireCertified, int maxTriangles, string opId, CancellationToken ct, out bool bandCertified)
        {
            bandCertified = true;
            DMesh3 work = current;
            if (mode == "convex" || mode == "both") {
                // Morphological opening: inward -r then outward +r rounds convex (exterior) edges.
                work = RunRoundedOffset(work, -radius, requireCertified, $"{opId}:open_in", ct, out bool c1);
                CheckIntermediateTriangles(work, maxTriangles, $"{opId}:open_in");
                bandCertified &= c1;
                work = RunRoundedOffset(work, radius, requireCertified, $"{opId}:open_out", ct, out bool c2);
                CheckIntermediateTriangles(work, maxTriangles, $"{opId}:open_out");
                bandCertified &= c2;
            }
            if (mode == "concave" || mode == "both") {
                // Morphological closing: outward +r then inward -r rounds concave (interior) edges.
                work = RunRoundedOffset(work, radius, requireCertified, $"{opId}:close_out", ct, out bool c3);
                CheckIntermediateTriangles(work, maxTriangles, $"{opId}:close_out");
                bandCertified &= c3;
                work = RunRoundedOffset(work, -radius, requireCertified, $"{opId}:close_in", ct, out bool c4);
                CheckIntermediateTriangles(work, maxTriangles, $"{opId}:close_in");
                bandCertified &= c4;
            }
            return work;
        }

        static void CheckIntermediateTriangles(DMesh3 mesh, int maxTriangles, string stage)
        {
            if (mesh != null && mesh.TriangleCount > maxTriangles)
                throw new CommandException(ResultCodes.PolicyRefused,
                    $"intermediate stage '{stage}' produced {mesh.TriangleCount} triangles, exceeding max_triangles ({maxTriangles}); state unchanged");
        }

        static DMesh3 RunExactChamfer(DMesh3 current, double radius, double minDihedralDeg, int maxPieces, string opId, CancellationToken ct)
        {
            AxisAlignedBox3d bounds = MeshRepairMetrics.TriangleBounds(current);
            double diag = bounds.DiagonalLength;
            if (!(radius < 0.49 * diag))
                throw new CommandException(ResultCodes.InvalidArguments,
                    $"op '{opId}' (fillet chamfer) radius {radius} is too large for solid diagonal {diag:G6}; state unchanged");

            double cosThreshold = Math.Cos(minDihedralDeg * MathUtil.Deg2Rad);

            // Identify vertices incident to any sharp concave edge so convex edge-prism cutters never pad
            // past a concave corner and gouge into interior perpendicular walls or flat faces.
            var concaveVerts = new HashSet<int>();
            int edgeCheck = 0;
            foreach (int eid in current.EdgeIndices()) {
                if ((++edgeCheck & 255) == 0)
                    ct.ThrowIfCancellationRequested();
                Index2i et = current.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID)
                    continue;
                Index2i ev = current.GetEdgeV(eid);
                Vector3d n0 = current.GetTriNormal(et.a);
                Vector3d n1 = current.GetTriNormal(et.b);
                double dot = MathUtil.Clamp(n0.Dot(n1), -1.0, 1.0);
                if (dot > cosThreshold)
                    continue;
                Index3i tb = current.GetTriangle(et.b);
                int oppB = (tb.a != ev.a && tb.a != ev.b) ? tb.a : (tb.b != ev.a && tb.b != ev.b) ? tb.b : tb.c;
                if ((current.GetVertex(oppB) - current.GetVertex(ev.a)).Dot(n0) > 0) {
                    concaveVerts.Add(ev.a);
                    concaveVerts.Add(ev.b);
                }
            }

            var cutters = new List<DMesh3>();
            edgeCheck = 0;

            // Build local closed triangular bevel-cut prisms hugging each sharp convex manifold edge
            // so chamfers never slice across internal bores or opposite faces.
            foreach (int eid in current.EdgeIndices()) {
                if ((++edgeCheck & 255) == 0)
                    ct.ThrowIfCancellationRequested();
                Index2i et = current.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID)
                    continue;
                Index2i ev = current.GetEdgeV(eid);
                Vector3d p0 = current.GetVertex(ev.a);
                Vector3d p1 = current.GetVertex(ev.b);
                Vector3d eVec = p1 - p0;
                double eLen = eVec.Length;
                if (!(eLen > 1e-12 * diag))
                    continue;

                Vector3d n0 = current.GetTriNormal(et.a);
                Vector3d n1 = current.GetTriNormal(et.b);
                double dot = MathUtil.Clamp(n0.Dot(n1), -1.0, 1.0);
                if (dot > cosThreshold)
                    continue; // smoother than threshold (or coplanar diagonal)

                // Check convexity: opposite vertex of tri b lies behind tri a's plane for a convex edge.
                Index3i tb = current.GetTriangle(et.b);
                int oppB = (tb.a != ev.a && tb.a != ev.b) ? tb.a : (tb.b != ev.a && tb.b != ev.b) ? tb.b : tb.c;
                Vector3d vOpp = current.GetVertex(oppB);
                if ((vOpp - p0).Dot(n0) >= 0)
                    continue;

                Vector3d tAxis = eVec / eLen;
                // Inward tangent directions along face a and face b perpendicular to edge (p0 -> p1).
                Vector3d into0 = n0.Cross(tAxis);
                Index3i ta = current.GetTriangle(et.a);
                int oppA = (ta.a != ev.a && ta.a != ev.b) ? ta.a : (ta.b != ev.a && ta.b != ev.b) ? ta.b : ta.c;
                if ((current.GetVertex(oppA) - p0).Dot(into0) < 0)
                    into0 = -into0;
                into0.Normalize();

                Vector3d into1 = n1.Cross(tAxis);
                if ((vOpp - p0).Dot(into1) < 0)
                    into1 = -into1;
                into1.Normalize();

                // Extend along the exact bevel line so both original faces are cleared without shifting the chamfer plane.
                double eps = 0.05 * radius;
                Vector3d c0 = radius * into0;
                Vector3d c1 = radius * into1;
                Vector3d bevelDir = c0 - c1;
                double bevelLen = bevelDir.Length;
                if (!(bevelLen > 1e-12 * diag))
                    continue;
                bevelDir /= bevelLen;
                Vector3d outBis = n0 + n1;
                double outLen = outBis.Length;
                if (!(outLen > 1e-9))
                    continue;
                outBis /= outLen;
                Vector3d apexOff = (eps * 4.0) * outBis;
                Vector3d q0Off = c0 + eps * bevelDir;
                Vector3d q1Off = c1 - eps * bevelDir;
                // Pad only at non-concave endpoints so intersecting convex bevel prisms meet cleanly without gouging concave corners.
                double padStart = concaveVerts.Contains(ev.a) ? 0.0 : Math.Min(radius, 0.5 * eLen);
                double padEnd = concaveVerts.Contains(ev.b) ? 0.0 : Math.Min(radius, 0.5 * eLen);
                Vector3d s = p0 - padStart * tAxis;
                Vector3d e = p1 + padEnd * tAxis;

                var prism = new DMesh3(false, false, false, false);
                int va = prism.AppendVertex(s + apexOff);
                int v0 = prism.AppendVertex(s + q0Off);
                int v1 = prism.AppendVertex(s + q1Off);
                int wa = prism.AppendVertex(e + apexOff);
                int w0 = prism.AppendVertex(e + q0Off);
                int w1 = prism.AppendVertex(e + q1Off);

                // Check cross-section orientation relative to tAxis so triangles are outward CCW.
                double orient = (q0Off - apexOff).Cross(q1Off - apexOff).Dot(tAxis);
                if (orient < 0) {
                    int tmp = v0; v0 = v1; v1 = tmp;
                    tmp = w0; w0 = w1; w1 = tmp;
                }

                // Start cap (normal -tAxis) and end cap (normal +tAxis)
                prism.AppendTriangle(va, v1, v0);
                prism.AppendTriangle(wa, w0, w1);
                // Three rectangular sides
                prism.AppendTriangle(va, v0, w0); prism.AppendTriangle(va, w0, wa);
                prism.AppendTriangle(v0, v1, w1); prism.AppendTriangle(v0, w1, w0);
                prism.AppendTriangle(v1, va, wa); prism.AppendTriangle(v1, wa, w1);

                cutters.Add(prism);
                if (cutters.Count > SculptLimits.MaxChamferEdges)
                    throw new CommandException(ResultCodes.PolicyRefused,
                        $"op '{opId}' (fillet chamfer) found more than {SculptLimits.MaxChamferEdges} sharp convex edges; reduce tessellation or raise min_dihedral_deg");
            }

            if (cutters.Count == 0)
                throw new CommandException(ResultCodes.InvalidArguments,
                    $"op '{opId}' (fillet chamfer) found no sharp convex edges >= {minDihedralDeg} deg; state unchanged");

            var operands = new List<DMesh3>(1 + cutters.Count) { current };
            operands.AddRange(cutters);
            return RunExactBoolean(operands, ExactMeshBoolean.Operations.Difference, maxPieces, opId, "fillet(chamfer)", ct);
        }
    }
}
