// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;
using g3.CoreMathPort;

namespace g3
{
    public sealed partial class MeshEdgeBevel
    {
        sealed class EdgeEndBuild
        {
            public int[] Vids = new int[0];
            public Vector3d[] Positions = new Vector3d[0];
            public Vector3d[] Normals = new Vector3d[0];
            public double Pullback;
        }

        sealed class SectorBuild
        {
            public int[] PointVids = new int[0];
            public Vector3d[] Points = new Vector3d[0];
            public double StartProj; // projection of first rail point onto start edge outward dir
            public double EndProj;   // projection of last rail point onto end edge outward dir
            public bool UsedCut;
            public bool Bridged;
            public bool CreaseSplit; // true when m == 1 and xStart != xEnd along single crease
            public bool StartCloserThanEndOnCrease;
            public int[] CreaseVids = new int[0]; // m == 1 merged: [x]; m == 1 split: [xStart, xEnd]; m >= 2: [x_0..x_{m-1}]
        }

        sealed class BuildContext
        {
            public readonly DMesh3 Input;
            public readonly DMesh3 OutMesh;
            public readonly Vector3d[] InputWorkPos;
            public readonly double DiagWork;
            public readonly double DegenerateAreaWork2;
            public readonly bool HasUVs;
            public readonly bool HasColors;
            public readonly List<Vector3d> WorkVerts = new List<Vector3d>();
            public readonly List<Vector2f> UVs = new List<Vector2f>();
            public readonly List<Vector3f> Colors = new List<Vector3f>();
            public readonly Dictionary<int, int> OrigToOut = new Dictionary<int, int>();
            public readonly Dictionary<int, Vector3d> ExactNormalSum = new Dictionary<int, Vector3d>();
            public readonly Dictionary<CornerKey, int[]> CornerMap = new Dictionary<CornerKey, int[]>();

            public BuildContext(DMesh3 input, Vector3d[] inputWorkPos, double diagWork, MeshEdgeBevelOptions options)
            {
                Input = input;
                OutMesh = new DMesh3();
                OutMesh.EnableTriangleGroups();
                InputWorkPos = inputWorkPos;
                DiagWork = diagWork;
                DegenerateAreaWork2 = 1e-12 * diagWork * diagWork;
                HasUVs = options.InterpolateUVs && input.HasVertexUVs;
                HasColors = options.InterpolateColors && input.HasVertexColors;
            }

            public int AddVertex(Vector3d pWork, Vector2f uv, Vector3f color)
            {
                int vid = OutMesh.AppendVertex(pWork);
                WorkVerts.Add(pWork);
                if (HasUVs) UVs.Add(SanitizeUV(uv));
                if (HasColors) Colors.Add(SanitizeColor(color));
                return vid;
            }

            public int GetOrCreateOrigVertex(int inputVid)
            {
                if (OrigToOut.TryGetValue(inputVid, out int existing))
                    return existing;
                Vector2f uv = HasUVs ? Input.GetVertexUV(inputVid) : Vector2f.Zero;
                Vector3f col = HasColors ? Input.GetVertexColor(inputVid) : Vector3f.One;
                int vid = AddVertex(InputWorkPos[inputVid], uv, col);
                OrigToOut[inputVid] = vid;
                return vid;
            }

            public void AddExactNormal(int outVid, Vector3d n)
            {
                if (!n.IsFinite)
                    return;
                if (ExactNormalSum.TryGetValue(outVid, out Vector3d prev))
                    ExactNormalSum[outVid] = prev + n;
                else
                    ExactNormalSum[outVid] = n;
            }

            public void InterpolateFromFace(CoplanarFace face, Vector3d pWork, out Vector2f uv, out Vector3f col)
            {
                uv = Vector2f.Zero;
                col = Vector3f.One;
                if (!HasUVs && !HasColors)
                    return;
                Vector2d q = face.Project(pWork);
                double bestDist2 = double.PositiveInfinity;
                int bestTid = face.Tris[0];
                double bu = 1.0, bv = 0.0, bw = 0.0;
                var tris2D = face.EnsureTriCache2D(Input, InputWorkPos);
                for (int ti = 0; ti < tris2D.Length; ++ti) {
                    ref readonly CachedTri2D ct = ref tris2D[ti];
                    if (q.x < ct.MinX || q.x > ct.MaxX || q.y < ct.MinY || q.y > ct.MaxY)
                        continue;
                    if (TryBarycentric2D(ct.A, ct.B, ct.C, q, out double u, out double v, out double w) &&
                        u >= 0.0 && v >= 0.0 && w >= 0.0) {
                        bestDist2 = 0.0;
                        bestTid = ct.Tid;
                        bu = u; bv = v; bw = w;
                        break;
                    }
                }
                if (bestDist2 > 0.0) {
                    for (int ti = 0; ti < tris2D.Length; ++ti) {
                        ref readonly CachedTri2D ct = ref tris2D[ti];
                        if (TryBarycentric2D(ct.A, ct.B, ct.C, q, out double u, out double v, out double w)) {
                            double cu = Clamp01(u), cv = Clamp01(v), cw = Clamp01(w);
                            double dist2 = (u - cu) * (u - cu) + (v - cv) * (v - cv) + (w - cw) * (w - cw);
                            if (dist2 < bestDist2) {
                                bestDist2 = dist2;
                                bestTid = ct.Tid;
                                double sum = cu + cv + cw;
                                if (sum > 0.0) { bu = cu / sum; bv = cv / sum; bw = cw / sum; }
                                if (dist2 == 0.0)
                                    break;
                            }
                        }
                    }
                }
                Index3i btv = Input.GetTriangle(bestTid);
                if (HasUVs) {
                    Vector2f ua = Input.GetVertexUV(btv.a);
                    Vector2f ub = Input.GetVertexUV(btv.b);
                    Vector2f uc = Input.GetVertexUV(btv.c);
                    uv = new Vector2f(
                        (float)(bu * ua.x + bv * ub.x + bw * uc.x),
                        (float)(bu * ua.y + bv * ub.y + bw * uc.y));
                }
                if (HasColors) {
                    Vector3f ca = Input.GetVertexColor(btv.a);
                    Vector3f cb = Input.GetVertexColor(btv.b);
                    Vector3f cc = Input.GetVertexColor(btv.c);
                    col = new Vector3f(
                        (float)(bu * ca.x + bv * cb.x + bw * cc.x),
                        (float)(bu * ca.y + bv * cb.y + bw * cc.y),
                        (float)(bu * ca.z + bv * cb.z + bw * cc.z));
                }
            }

            public void InterpolateLinear(int vidA, int vidB, double t, out Vector2f uv, out Vector3f col)
            {
                double s = 1.0 - t;
                uv = HasUVs
                    ? new Vector2f((float)(s * UVs[vidA].x + t * UVs[vidB].x), (float)(s * UVs[vidA].y + t * UVs[vidB].y))
                    : Vector2f.Zero;
                col = HasColors
                    ? new Vector3f(
                        (float)(s * Colors[vidA].x + t * Colors[vidB].x),
                        (float)(s * Colors[vidA].y + t * Colors[vidB].y),
                        (float)(s * Colors[vidA].z + t * Colors[vidB].z))
                    : Vector3f.One;
            }

            public void InterpolateWeighted(IReadOnlyList<int> vids, double[] weights, out Vector2f uv, out Vector3f col)
            {
                uv = Vector2f.Zero;
                col = Vector3f.One;
                if (HasUVs) {
                    double x = 0.0, y = 0.0;
                    for (int i = 0; i < vids.Count; ++i) {
                        x += weights[i] * UVs[vids[i]].x;
                        y += weights[i] * UVs[vids[i]].y;
                    }
                    uv = new Vector2f((float)x, (float)y);
                }
                if (HasColors) {
                    double x = 0.0, y = 0.0, z = 0.0;
                    for (int i = 0; i < vids.Count; ++i) {
                        x += weights[i] * Colors[vids[i]].x;
                        y += weights[i] * Colors[vids[i]].y;
                        z += weights[i] * Colors[vids[i]].z;
                    }
                    col = new Vector3f((float)x, (float)y, (float)z);
                }
            }

            static Vector2f SanitizeUV(Vector2f v)
            {
                return MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y) ? v : Vector2f.Zero;
            }

            static Vector3f SanitizeColor(Vector3f v)
            {
                return MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y) && MathUtil.IsFinite(v.z) ? v : Vector3f.One;
            }
        }

        MeshEdgeBevelStatus BuildAttempt(
            DMesh3 input,
            Vector3d[] wPos,
            WorkingFrame frame,
            CoplanarFaceSet faceSet,
            SelectedEdgeData[] edgeData,
            Dictionary<int, int> eidToSelIndex,
            VertexStar[] stars,
            Dictionary<int, int> vidToStar,
            MeshEdgeBevelOptions options,
            int effectiveSegments,
            int origGroupId,
            int stripGroupId,
            int cornerGroupId,
            bool inputClosed,
            int inputBoundaryLoopCount,
            out DMesh3? outputMesh,
            out string reason,
            out string notCleanReason,
            ref int attemptCorners,
            ref int attemptFallbacks,
            out bool retryWithBackoff)
        {
            outputMesh = null;
            reason = "";
            notCleanReason = "";
            retryWithBackoff = false;

            double diagWork = frame.WorkBounds.DiagonalLength;
            var ctx = new BuildContext(input, wPos, diagWork, options);
            var endBuilds = new EdgeEndBuild[edgeData.Length * 2];

            // 1. Build corners & endpoint profile rings for every affected vertex.
            for (int si = 0; si < stars.Length; ++si) {
                if (cancelToken.IsCancellationRequested) {
                    reason = "Cancelled during corner construction.";
                    return MeshEdgeBevelStatus.Cancelled;
                }
                VertexStar star = stars[si];
                var st = BuildVertexCorner(
                    ctx, star, faceSet, edgeData, endBuilds, options, effectiveSegments,
                    cornerGroupId, ref attemptCorners, ref attemptFallbacks, out reason, out retryWithBackoff);
                if (st != MeshEdgeBevelStatus.Success)
                    return st;
            }

            // 2. Emit bevel strips for all selected edges.
            for (int i = 0; i < edgeData.Length; ++i) {
                if (cancelToken.IsCancellationRequested) {
                    reason = "Cancelled during strip construction.";
                    return MeshEdgeBevelStatus.Cancelled;
                }
                ref readonly SelectedEdgeData e = ref edgeData[i];
                EdgeEndBuild endA = endBuilds[i * 2];
                EdgeEndBuild endB = endBuilds[i * 2 + 1];
                if (endA == null || endB == null) {
                    reason = "Missing endpoint profile ring on edge " + e.EdgeId + ".";
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
                if (e.Length - endA.Pullback - endB.Pullback <= 0.0) {
                    reason = "Edge " + e.EdgeId + " strip length collapsed (pullbacks exceed edge length).";
                    retryWithBackoff = true;
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
                for (int k = 0; k < effectiveSegments; ++k) {
                    int a0 = endA.Vids[k];
                    int a1 = endA.Vids[k + 1];
                    int b1 = endB.Vids[k + 1];
                    int b0 = endB.Vids[k];

                    Vector3d expectedN = endA.Normals[k] + endA.Normals[k + 1] + endB.Normals[k] + endB.Normals[k + 1];
                    if (!CheckEmittedTriangle(ctx, a0, a1, b1, expectedN, "strip edge " + e.EdgeId, out reason)) {
                        retryWithBackoff = true;
                        return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                    }
                    var st = AppendTriangleChecked(ctx.OutMesh, new Index3i(a0, a1, b1), stripGroupId, out reason);
                    if (st != MeshEdgeBevelStatus.Success)
                        return st;

                    if (!CheckEmittedTriangle(ctx, a0, b1, b0, expectedN, "strip edge " + e.EdgeId, out reason)) {
                        retryWithBackoff = true;
                        return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                    }
                    st = AppendTriangleChecked(ctx.OutMesh, new Index3i(a0, b1, b0), stripGroupId, out reason);
                    if (st != MeshEdgeBevelStatus.Success)
                        return st;
                }
            }

            // 3. Emit untouched and trimmed coplanar original face patches.
            for (int fi = 0; fi < faceSet.Faces.Length; ++fi) {
                if (cancelToken.IsCancellationRequested) {
                    reason = "Cancelled during face trimming.";
                    return MeshEdgeBevelStatus.Cancelled;
                }
                CoplanarFace face = faceSet.Faces[fi];
                if (!face.TouchesSelected) {
                    for (int ti = 0; ti < face.Tris.Length; ++ti) {
                        int tid = face.Tris[ti];
                        Index3i tv = input.GetTriangle(tid);
                        int oa = ctx.GetOrCreateOrigVertex(tv.a);
                        int ob = ctx.GetOrCreateOrigVertex(tv.b);
                        int oc = ctx.GetOrCreateOrigVertex(tv.c);
                        int gid = options.PreserveOriginalGroups
                            ? (input.HasTriangleGroups ? input.GetTriangleGroup(tid) : 0)
                            : origGroupId;
                        var st = AppendTriangleChecked(ctx.OutMesh, new Index3i(oa, ob, oc), gid, out reason);
                        if (st != MeshEdgeBevelStatus.Success)
                            return st;
                    }
                } else {
                    var st = EmitTrimmedCoplanarFace(ctx, face, options, origGroupId, out reason, out retryWithBackoff);
                    if (st != MeshEdgeBevelStatus.Success)
                        return st;
                }
            }

            // 4. Compute vertex normals in normalized work frame (before unscaling extreme 2^-540/2^540 coordinates).
            if (options.ComputeVertexNormals)
                ComputeOutputVertexNormals(ctx);

            // 5. Unscale output vertices to world coordinates and write attributes.
            DMesh3 outMesh = ctx.OutMesh;
            foreach (int vid in outMesh.VertexIndices()) {
                Vector3d pw = ctx.WorkVerts[vid];
                Vector3d world = new Vector3d(
                    frame.Origin.x + ExactPoint3.ScaleB(pw.x, frame.ScaleExp),
                    frame.Origin.y + ExactPoint3.ScaleB(pw.y, frame.ScaleExp),
                    frame.Origin.z + ExactPoint3.ScaleB(pw.z, frame.ScaleExp));
                if (!world.IsFinite) {
                    reason = "Output vertex " + vid + " became non-finite on unscaling.";
                    notCleanReason = "non-finite vertices";
                    return MeshEdgeBevelStatus.NotClean;
                }
                outMesh.SetVertex(vid, world);
            }
            if (ctx.HasUVs) {
                outMesh.EnableVertexUVs(Vector2f.Zero);
                for (int vid = 0; vid < ctx.UVs.Count; ++vid) {
                    if (outMesh.IsVertex(vid))
                        outMesh.SetVertexUV(vid, ctx.UVs[vid]);
                }
            }
            if (ctx.HasColors) {
                outMesh.EnableVertexColors(Vector3f.One);
                for (int vid = 0; vid < ctx.Colors.Count; ++vid) {
                    if (outMesh.IsVertex(vid))
                        outMesh.SetVertexColor(vid, ctx.Colors[vid]);
                }
            }

            // Charge output triangles built in this attempt (Class A/B).
            if (!ChargeWork(1 + outMesh.TriangleCount)) {
                reason = "Work budget exceeded (MaxWorkUnits).";
                return MeshEdgeBevelStatus.NotClean;
            }

            // 6. Mandatory final verification gate (closed NotCleanReason or 7-clause open-mesh gate).
            if (inputClosed) {
                notCleanReason = gs.MeshRobustRepair.NotCleanReason(outMesh, checkSelfIntersections: true);
                if (notCleanReason != "") {
                    reason = "Output failed cleanliness verification: " + notCleanReason + ".";
                    if (notCleanReason == "self-intersections") {
                        retryWithBackoff = true;
                        return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                    }
                    return MeshEdgeBevelStatus.NotClean;
                }
            } else {
                notCleanReason = CheckOpenMeshCleanliness(outMesh, inputBoundaryLoopCount);
                if (notCleanReason != "") {
                    reason = "Open output failed 7-clause cleanliness verification: " + notCleanReason + ".";
                    if (notCleanReason == "self-intersections") {
                        retryWithBackoff = true;
                        return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                    }
                    return MeshEdgeBevelStatus.NotClean;
                }
            }

            outputMesh = outMesh;
            return MeshEdgeBevelStatus.Success;
        }

        static string CheckOpenMeshCleanliness(DMesh3 output, int inputBoundaryLoopCount)
        {
            if (output.TriangleCount == 0)
                return "empty";
            for (int vid = 0; vid < output.MaxVertexID; ++vid) {
                if (output.IsVertex(vid) && output.IsBowtieVertex(vid))
                    return "bowties";
            }
            if (gs.MeshRobustRepair.HasDegenerateTriangles(output))
                return "degenerate triangles";
            if (gs.MeshRepairMetrics.InconsistentlyOrientedEdges(output) != 0)
                return "inconsistent orientation";
            if (gs.MeshPostRepairCleanup.OrientationFlips(output, null).Count != 0)
                return "inside-out components";
            if (gs.MeshRepairMetrics.HasSelfIntersections(output))
                return "self-intersections";
            var loops = new MeshBoundaryLoops(output);
            if (loops.Count != inputBoundaryLoopCount ||
                loops.SpanCount != 0 ||
                loops.SawOpenSpans ||
                loops.FellBackToSpansOnFailure ||
                loops.SawInconsistentOrientation)
                return "boundary loops invalid";
            return "";
        }

        MeshEdgeBevelStatus AppendTriangleChecked(DMesh3 mesh, Index3i tv, int gid, out string reason)
        {
            reason = "";
            if (!ChargeWork(1)) {
                reason = "Work budget exceeded (MaxWorkUnits).";
                return MeshEdgeBevelStatus.NotClean;
            }
            int tid = AppendTriangleForTests != null
                ? AppendTriangleForTests(mesh, tv, gid)
                : mesh.AppendTriangle(tv, gid);
            if (tid < 0) {
                string code = tid == DMesh3.NonManifoldID ? "NonManifoldID"
                    : (tid == DMesh3.InvalidID ? "InvalidID" : tid.ToString());
                reason = "AppendTriangle failed with " + code + " (" + tid + ").";
                return MeshEdgeBevelStatus.NotClean;
            }
            return MeshEdgeBevelStatus.Success;
        }

        static bool CheckEmittedTriangle(
            BuildContext ctx,
            int v0,
            int v1,
            int v2,
            Vector3d refNormal,
            string context,
            out string reason)
        {
            reason = "";
            if (v0 == v1 || v1 == v2 || v2 == v0) {
                reason = "Degenerate duplicate vertex triangle in " + context + ".";
                return false;
            }
            Vector3d a = ctx.WorkVerts[v0];
            Vector3d b = ctx.WorkVerts[v1];
            Vector3d c = ctx.WorkVerts[v2];
            if (!a.IsFinite || !b.IsFinite || !c.IsFinite) {
                reason = "Non-finite vertex in " + context + ".";
                return false;
            }
            Vector3d cr = (b - a).Cross(c - a);
            double area2 = ScaledLength(cr);
            if (!(area2 > 2.0 * ctx.DegenerateAreaWork2)) {
                reason = "Degenerate triangle area in " + context + ".";
                return false;
            }
            if (TryNormalizeScaled(refNormal, out Vector3d nUnit, out _)) {
                double maxEdge = Math.Max(ScaledLength(b - a), Math.Max(ScaledLength(c - b), ScaledLength(a - c)));
                double triScale = Math.Max(1e-12 * ctx.DiagWork, maxEdge);
                // Verify outward orientation via exact Orient3d against a point behind the triangle.
                if (ExactPredicates.Orient3d(a, b, c, a - triScale * nUnit) >= 0) {
                    reason = "Inverted triangle orientation in " + context + ".";
                    return false;
                }
            }
            return true;
        }

        MeshEdgeBevelStatus BuildVertexCorner(
            BuildContext ctx,
            VertexStar star,
            CoplanarFaceSet faceSet,
            SelectedEdgeData[] edgeData,
            EdgeEndBuild[] endBuilds,
            MeshEdgeBevelOptions options,
            int segs,
            int cornerGroupId,
            ref int attemptCorners,
            ref int attemptFallbacks,
            out string reason,
            out bool retryWithBackoff)
        {
            reason = "";
            retryWithBackoff = false;
            int vid = star.VertexId;
            int n = star.SelectedEdgeIndices.Length;

            if (star.IsBoundary)
                return BuildBoundaryVertex(ctx, star, faceSet, edgeData, endBuilds, options, segs, out reason, out retryWithBackoff);

            if (n == 1)
                return BuildValence1Vertex(ctx, star, faceSet, edgeData, endBuilds, options, segs, cornerGroupId, ref attemptCorners, out reason, out retryWithBackoff);

            return BuildValenceNVertex(ctx, star, faceSet, edgeData, endBuilds, options, segs, cornerGroupId, ref attemptCorners, ref attemptFallbacks, out reason, out retryWithBackoff);
        }

        MeshEdgeBevelStatus BuildBoundaryVertex(
            BuildContext ctx,
            VertexStar star,
            CoplanarFaceSet faceSet,
            SelectedEdgeData[] edgeData,
            EdgeEndBuild[] endBuilds,
            MeshEdgeBevelOptions options,
            int segs,
            out string reason,
            out bool retryWithBackoff)
        {
            reason = "";
            retryWithBackoff = false;
            if (star.SelectedEdgeIndices.Length != 1) {
                reason = "Open boundary vertex " + star.VertexId + " with " + star.SelectedEdgeIndices.Length + " selected edges is not supported in v1.";
                return MeshEdgeBevelStatus.RefusedGeometryTooThin;
            }
            ref readonly SelectedEdgeData e = ref edgeData[star.SelectedEdgeIndices[0]];
            VertexSector sec0 = star.Sectors[0];
            VertexSector sec1 = star.Sectors[1];
            if (!sec0.IsSingleFace || !sec1.IsSingleFace) {
                reason = "Open boundary vertex " + star.VertexId + " has non-coplanar boundary sector.";
                return MeshEdgeBevelStatus.RefusedGeometryTooThin;
            }

            bool left0 = e.IsLeftAtVertex(star.VertexId, sec0.LastTri);
            bool left1 = e.IsLeftAtVertex(star.VertexId, sec1.FirstTri);
            Vector3d b0Other = star.OrderedEdgeOtherPos[sec0.StartEdgePos];
            Vector3d b1Other = star.OrderedEdgeOtherPos[sec1.EndEdgePos];
            if (!TryIntersectRailWithEdge(star.Pos, b0Other, e.Setback, e.TangentForSide(left0), out double lam0, out Vector3d hit0) || !(lam0 < 1.0)) {
                reason = "Open boundary rail hit failed on vertex " + star.VertexId + ".";
                retryWithBackoff = true;
                return MeshEdgeBevelStatus.RefusedGeometryTooThin;
            }
            if (!TryIntersectRailWithEdge(star.Pos, b1Other, e.Setback, e.TangentForSide(left1), out double lam1, out Vector3d hit1) || !(lam1 < 1.0)) {
                reason = "Open boundary rail hit failed on vertex " + star.VertexId + ".";
                retryWithBackoff = true;
                return MeshEdgeBevelStatus.RefusedGeometryTooThin;
            }

            Vector3d eOut = e.OutwardDirFrom(star.VertexId);
            double s0 = (hit0 - star.Pos).Dot(eOut);
            double s1 = (hit1 - star.Pos).Dot(eOut);
            CoplanarFace f0 = faceSet.Faces[sec0.SubFaceIds[0]];
            CoplanarFace f1 = faceSet.Faces[sec1.SubFaceIds[0]];

            ctx.InterpolateFromFace(f0, hit0, out Vector2f uv0, out Vector3f col0);
            ctx.InterpolateFromFace(f1, hit1, out Vector2f uv1, out Vector3f col1);
            int vid0 = ctx.AddVertex(hit0, uv0, col0);
            int vid1 = ctx.AddVertex(hit1, uv1, col1);

            int k0 = left0 ? 0 : segs;
            int k1 = left1 ? 0 : segs;
            var vids = new int[segs + 1];
            var posArr = new Vector3d[segs + 1];
            var normArr = new Vector3d[segs + 1];
            vids[k0] = vid0; posArr[k0] = hit0; normArr[k0] = e.NormalForSide(left0);
            vids[k1] = vid1; posArr[k1] = hit1; normArr[k1] = e.NormalForSide(left1);

            for (int k = 1; k < segs; ++k) {
                double tFrom0 = k0 == 0 ? (double)k / segs : (double)(segs - k) / segs;
                double sK = (1.0 - tFrom0) * s0 + tFrom0 * s1;
                Vector3d pk = e.EvaluateProfilePoint(star.Pos + sK * eOut, k, segs, options.Profile, options.SuperEllipseExponent, out Vector3d nk);
                ctx.InterpolateLinear(vid0, vid1, tFrom0, out Vector2f uvk, out Vector3f colk);
                int vk = ctx.AddVertex(pk, uvk, colk);
                if (options.Profile != BevelProfile.Flat)
                    ctx.AddExactNormal(vk, nk);
                vids[k] = vk;
                posArr[k] = pk;
                normArr[k] = nk;
            }

            int endSlot = e.Index * 2 + (star.VertexId == e.A ? 0 : 1);
            endBuilds[endSlot] = new EdgeEndBuild {
                Vids = vids,
                Positions = posArr,
                Normals = normArr,
                Pullback = Math.Max(0.0, Math.Max(s0, s1))
            };

            ctx.CornerMap[new CornerKey(star.VertexId, e.EdgeId, sec0.StartEdgeId)] = new int[] { vid0 };
            ctx.CornerMap[new CornerKey(star.VertexId, sec1.EndEdgeId, e.EdgeId)] = new int[] { vid1 };
            return MeshEdgeBevelStatus.Success;
        }

        MeshEdgeBevelStatus BuildValence1Vertex(
            BuildContext ctx,
            VertexStar star,
            CoplanarFaceSet faceSet,
            SelectedEdgeData[] edgeData,
            EdgeEndBuild[] endBuilds,
            MeshEdgeBevelOptions options,
            int segs,
            int cornerGroupId,
            ref int attemptCorners,
            out string reason,
            out bool retryWithBackoff)
        {
            reason = "";
            retryWithBackoff = false;
            int vid = star.VertexId;
            ref readonly SelectedEdgeData e = ref edgeData[star.SelectedEdgeIndices[0]];
            VertexSector sec = star.Sectors[0];
            Vector3d eOut = e.OutwardDirFrom(vid);
            bool leftStart = e.IsLeftAtVertex(vid, sec.FirstTri);
            bool leftEnd = e.IsLeftAtVertex(vid, sec.LastTri);
            int startK = leftStart ? 0 : segs;
            int endK = leftEnd ? 0 : segs;
            int endSlot = e.Index * 2 + (vid == e.A ? 0 : 1);

            // Try primary construction: flush-end trimming (t_v = 0 on orthogonal ends).
            if (IsFlushEndEligible(star, faceSet, e, out CoplanarFace? endFace, out _)) {
                var fEnd = endFace!;
                double denom = eOut.Dot(fEnd.Normal);
                var pts = new Vector3d[segs + 1];
                var norms = new Vector3d[segs + 1];
                bool flushOk = true;
                double maxS = 0.0;
                for (int k = 0; k <= segs; ++k) {
                    Vector3d basePt = e.EvaluateProfilePoint(star.Pos, k, segs, options.Profile, options.SuperEllipseExponent, out Vector3d nk);
                    double sK = -((basePt - star.Pos).Dot(fEnd.Normal)) / denom;
                    if (!MathUtil.IsFinite(sK) || sK < -1e-12 * e.Setback || sK >= e.Length) {
                        flushOk = false;
                        break;
                    }
                    Vector3d pEnd = basePt + (Math.Abs(sK) <= 1e-15 * e.Setback ? 0.0 : sK) * eOut;
                    if (!pEnd.IsFinite || (k > 0 && k < segs && !PointStrictlyInsideFace2D(fEnd, fEnd.Project(pEnd)))) {
                        flushOk = false;
                        break;
                    }
                    pts[k] = pEnd;
                    norms[k] = nk;
                    if (sK > maxS) maxS = sK;
                }

                // Also verify endpoints match adjacent crease edges within tolerance.
                if (flushOk) {
                    int creaseStartPos = sec.InteriorCreaseEdgePos[0];
                    int creaseEndPos = sec.InteriorCreaseEdgePos[1];
                    if (!TryIntersectRailWithEdge(star.Pos, star.OrderedEdgeOtherPos[creaseStartPos], e.Setback, e.TangentForSide(leftStart), out double lamS, out Vector3d hitS) ||
                        !(lamS < 1.0) || ScaledLength(hitS - pts[startK]) > PointMergeRelTol * Math.Max(e.Setback, 1e-12))
                        flushOk = false;
                    Vector3d hitE = Vector3d.Zero;
                    if (flushOk && (!TryIntersectRailWithEdge(star.Pos, star.OrderedEdgeOtherPos[creaseEndPos], e.Setback, e.TangentForSide(leftEnd), out double lamE, out hitE) ||
                        !(lamE < 1.0) || ScaledLength(hitE - pts[endK]) > PointMergeRelTol * Math.Max(e.Setback, 1e-12)))
                        flushOk = false;

                    if (flushOk) {
                        pts[startK] = hitS;
                        pts[endK] = hitE;
                        var vids = new int[segs + 1];
                        ctx.InterpolateFromFace(faceSet.Faces[sec.SubFaceIds[0]], pts[startK], out Vector2f uvS, out Vector3f colS);
                        ctx.InterpolateFromFace(faceSet.Faces[sec.SubFaceIds[2]], pts[endK], out Vector2f uvE, out Vector3f colE);
                        vids[startK] = ctx.AddVertex(pts[startK], uvS, colS);
                        vids[endK] = ctx.AddVertex(pts[endK], uvE, colE);
                        for (int k = 1; k < segs; ++k) {
                            double tFromStart = startK == 0 ? (double)k / segs : (double)(segs - k) / segs;
                            ctx.InterpolateLinear(vids[startK], vids[endK], tFromStart, out Vector2f uvk, out Vector3f colk);
                            int vk = ctx.AddVertex(pts[k], uvk, colk);
                            if (options.Profile != BevelProfile.Flat)
                                ctx.AddExactNormal(vk, norms[k]);
                            vids[k] = vk;
                        }

                        endBuilds[endSlot] = new EdgeEndBuild {
                            Vids = vids,
                            Positions = pts,
                            Normals = norms,
                            Pullback = maxS
                        };

                        int creaseStartEid = sec.InteriorCreaseEdgeIds[0];
                        int creaseEndEid = sec.InteriorCreaseEdgeIds[1];
                        ctx.CornerMap[new CornerKey(vid, creaseStartEid, e.EdgeId)] = new int[] { vids[startK] };
                        ctx.CornerMap[new CornerKey(vid, e.EdgeId, creaseEndEid)] = new int[] { vids[endK] };

                        var endChain = new int[segs + 1];
                        int step = endK > startK ? -1 : 1;
                        for (int i = 0; i <= segs; ++i)
                            endChain[i] = vids[endK + i * step];
                        ctx.CornerMap[new CornerKey(vid, creaseEndEid, creaseStartEid)] = endChain;
                        return MeshEdgeBevelStatus.Success;
                    }
                }
            }

            // Non-planar or narrow-end fallback: tapered pinch cap (t_v = d_e).
            double tPinch = e.Setback;
            if (tPinch >= e.Length) {
                reason = "Pinch-cap pullback exceeds length of edge " + e.EdgeId + ".";
                retryWithBackoff = true;
                return MeshEdgeBevelStatus.RefusedGeometryTooThin;
            }
            Vector3d pPrime = star.Pos + tPinch * eOut;
            int vOrig = ctx.GetOrCreateOrigVertex(vid);
            var pVids = new int[segs + 1];
            var pPts = new Vector3d[segs + 1];
            var pNorms = new Vector3d[segs + 1];

            ctx.InterpolateFromFace(faceSet.Faces[sec.SubFaceIds[0]], e.EvaluateProfilePoint(pPrime, startK, segs, options.Profile, options.SuperEllipseExponent, out Vector3d nS), out Vector2f pUvS, out Vector3f pColS);
            ctx.InterpolateFromFace(faceSet.Faces[sec.SubFaceIds[sec.SubFaceIds.Length - 1]], e.EvaluateProfilePoint(pPrime, endK, segs, options.Profile, options.SuperEllipseExponent, out Vector3d nE), out Vector2f pUvE, out Vector3f pColE);
            pPts[startK] = e.EvaluateProfilePoint(pPrime, startK, segs, options.Profile, options.SuperEllipseExponent, out pNorms[startK]);
            pPts[endK] = e.EvaluateProfilePoint(pPrime, endK, segs, options.Profile, options.SuperEllipseExponent, out pNorms[endK]);
            pVids[startK] = ctx.AddVertex(pPts[startK], pUvS, pColS);
            pVids[endK] = ctx.AddVertex(pPts[endK], pUvE, pColE);
            for (int k = 1; k < segs; ++k) {
                pPts[k] = e.EvaluateProfilePoint(pPrime, k, segs, options.Profile, options.SuperEllipseExponent, out pNorms[k]);
                double tFromStart = startK == 0 ? (double)k / segs : (double)(segs - k) / segs;
                ctx.InterpolateLinear(pVids[startK], pVids[endK], tFromStart, out Vector2f uvk, out Vector3f colk);
                int vk = ctx.AddVertex(pPts[k], uvk, colk);
                if (options.Profile != BevelProfile.Flat)
                    ctx.AddExactNormal(vk, pNorms[k]);
                pVids[k] = vk;
            }

            endBuilds[endSlot] = new EdgeEndBuild {
                Vids = pVids,
                Positions = pPts,
                Normals = pNorms,
                Pullback = tPinch
            };

            bool isA = vid == e.A;
            for (int k = 0; k < segs; ++k) {
                int c1 = isA ? pVids[k + 1] : pVids[k];
                int c2 = isA ? pVids[k] : pVids[k + 1];
                Vector3d refN = (pPts[k] - star.Pos).Cross(pPts[k + 1] - star.Pos);
                if (isA) refN = -refN;
                if (!CheckEmittedTriangle(ctx, vOrig, c1, c2, refN, "pinch cap edge " + e.EdgeId, out reason)) {
                    retryWithBackoff = true;
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
                var st = AppendTriangleChecked(ctx.OutMesh, new Index3i(vOrig, c1, c2), cornerGroupId, out reason);
                if (st != MeshEdgeBevelStatus.Success)
                    return st;
            }

            int startCrease = sec.InteriorCreaseEdgeIds[0];
            int endCrease = sec.InteriorCreaseEdgeIds[sec.InteriorCreaseEdgeIds.Length - 1];
            ctx.CornerMap[new CornerKey(vid, startCrease, e.EdgeId)] = new int[] { vOrig, pVids[startK] };
            ctx.CornerMap[new CornerKey(vid, e.EdgeId, endCrease)] = new int[] { pVids[endK], vOrig };
            attemptCorners++;
            return MeshEdgeBevelStatus.Success;
        }

        MeshEdgeBevelStatus BuildValenceNVertex(
            BuildContext ctx,
            VertexStar star,
            CoplanarFaceSet faceSet,
            SelectedEdgeData[] edgeData,
            EdgeEndBuild[] endBuilds,
            MeshEdgeBevelOptions options,
            int segs,
            int cornerGroupId,
            ref int attemptCorners,
            ref int attemptFallbacks,
            out string reason,
            out bool retryWithBackoff)
        {
            reason = "";
            retryWithBackoff = false;
            int vid = star.VertexId;
            int n = star.SelectedEdgeIndices.Length;
            var plans = new SectorBuild[n];

            // Step 1: Plan every sector's rail / crease intersection vertices.
            for (int si = 0; si < n; ++si) {
                VertexSector sec = star.Sectors[si];
                ref readonly SelectedEdgeData eStart = ref edgeData[sec.StartSelIdx];
                ref readonly SelectedEdgeData eEnd = ref edgeData[sec.EndSelIdx];
                bool leftStart = eStart.IsLeftAtVertex(vid, sec.FirstTri);
                bool leftEnd = eEnd.IsLeftAtVertex(vid, sec.LastTri);
                Vector3d dStartOut = eStart.OutwardDirFrom(vid);
                Vector3d dEndOut = eEnd.OutwardDirFrom(vid);

                if (sec.IsSingleFace) {
                    CoplanarFace face = faceSet.Faces[sec.SubFaceIds[0]];
                    bool isConvexSector = SumSectorAngle(ctx.InputWorkPos, ctx.Input, vid, sec) < Math.PI - 1e-6;
                    Vector3d mPt = ComputeSingleFaceSectorCorner(
                        vid, star.Pos, face, eStart, leftStart, eEnd, leftEnd,
                        options.MiterLimit, isConvexSector, out bool usedCut, out Vector3d c0, out Vector3d c1, out bool bridged, out bool cutFailed);

                    if (cutFailed) {
                        reason = "MiterLimit cut failed or left convex sector wedge at vertex " + vid + ".";
                        retryWithBackoff = false;
                        return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                    }
                    if (!usedCut && !bridged) {
                        // Sector ordering check on convex (< pi) sectors.
                        if (isConvexSector) {
                            double maxD = Math.Max(eStart.Setback, eEnd.Setback);
                            double tol = -1e-12 * maxD;
                            Vector3d dm = mPt - star.Pos;
                            if (dm.Cross(dEndOut).Dot(face.Normal) < tol || dStartOut.Cross(dm).Dot(face.Normal) < tol) {
                                reason = "Miter vertex left convex sector wedge at vertex " + vid + ".";
                                retryWithBackoff = false;
                                return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                            }
                        }
                        plans[si] = new SectorBuild {
                            Points = new Vector3d[] { mPt },
                            StartProj = (mPt - star.Pos).Dot(dStartOut),
                            EndProj = (mPt - star.Pos).Dot(dEndOut)
                        };
                    } else if (usedCut) {
                        plans[si] = new SectorBuild {
                            Points = new Vector3d[] { c0, c1 },
                            StartProj = (c0 - star.Pos).Dot(dStartOut),
                            EndProj = (c1 - star.Pos).Dot(dEndOut),
                            UsedCut = true
                        };
                    } else {
                        Vector3d p0 = star.Pos + eStart.Setback * eStart.TangentForSide(leftStart);
                        Vector3d p1 = star.Pos + eEnd.Setback * eEnd.TangentForSide(leftEnd);
                        plans[si] = new SectorBuild {
                            Points = new Vector3d[] { p0, p1 },
                            StartProj = (p0 - star.Pos).Dot(dStartOut),
                            EndProj = (p1 - star.Pos).Dot(dEndOut),
                            Bridged = true
                        };
                    }
                } else {
                    int m = sec.InteriorCreaseEdgeIds.Length;
                    Vector3d firstOther = star.OrderedEdgeOtherPos[sec.InteriorCreaseEdgePos[0]];
                    Vector3d lastOther = star.OrderedEdgeOtherPos[sec.InteriorCreaseEdgePos[m - 1]];
                    Vector3d tStart = eStart.TangentForSide(leftStart);
                    Vector3d tEnd = eEnd.TangentForSide(leftEnd);
                    if (!TryIntersectRailWithEdge(star.Pos, firstOther, eStart.Setback, tStart, out double lamS, out Vector3d xStart) || !(lamS < 1.0)) {
                        reason = "Crease intersection failed at vertex " + vid + ", edge " + sec.InteriorCreaseEdgeIds[0] + ".";
                        retryWithBackoff = true;
                        return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                    }
                    if (!TryIntersectRailWithEdge(star.Pos, lastOther, eEnd.Setback, tEnd, out double lamE, out Vector3d xEnd) || !(lamE < 1.0)) {
                        reason = "Crease intersection failed at vertex " + vid + ", edge " + sec.InteriorCreaseEdgeIds[m - 1] + ".";
                        retryWithBackoff = true;
                        return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                    }

                    if (m == 1) {
                        double maxD = Math.Max(eStart.Setback, eEnd.Setback);
                        if (ScaledLength(xStart - xEnd) <= PointMergeRelTol * maxD || Math.Abs(lamS - lamE) <= 1e-9) {
                            double lamAvg = 0.5 * (lamS + lamE);
                            Vector3d xMid = star.Pos + lamAvg * (firstOther - star.Pos);
                            plans[si] = new SectorBuild {
                                Points = new Vector3d[] { xMid },
                                StartProj = (xMid - star.Pos).Dot(dStartOut),
                                EndProj = (xMid - star.Pos).Dot(dEndOut)
                            };
                        } else {
                            plans[si] = new SectorBuild {
                                Points = new Vector3d[] { xStart, xEnd },
                                StartProj = (xStart - star.Pos).Dot(dStartOut),
                                EndProj = (xEnd - star.Pos).Dot(dEndOut),
                                CreaseSplit = true,
                                StartCloserThanEndOnCrease = lamS < lamE
                            };
                        }
                    } else {
                        var pts = new Vector3d[m];
                        pts[0] = xStart;
                        pts[m - 1] = xEnd;
                        double lamMid = Math.Min(0.5, 0.5 * (lamS + lamE));
                        for (int j = 1; j < m - 1; ++j) {
                            Vector3d otherJ = star.OrderedEdgeOtherPos[sec.InteriorCreaseEdgePos[j]];
                            double lamJ = lamMid;
                            if (TryIntersectRailWithEdge(star.Pos, otherJ, eStart.Setback, tStart, out double lamJS, out _) &&
                                lamJS > 0.0 && lamJS < 1.0 &&
                                TryIntersectRailWithEdge(star.Pos, otherJ, eEnd.Setback, tEnd, out double lamJE, out _) &&
                                lamJE > 0.0 && lamJE < 1.0) {
                                double w = (double)j / (m - 1);
                                lamJ = (1.0 - w) * lamJS + w * lamJE;
                            }
                            pts[j] = star.Pos + lamJ * (otherJ - star.Pos);
                        }
                        plans[si] = new SectorBuild {
                            Points = pts,
                            StartProj = (xStart - star.Pos).Dot(dStartOut),
                            EndProj = (xEnd - star.Pos).Dot(dEndOut)
                        };
                    }
                }
            }

            // Step 2: Check valence-2 welded miter join.
            if (n == 2 &&
                plans[0].Points.Length == 1 && plans[1].Points.Length == 1 &&
                !plans[0].UsedCut && !plans[1].UsedCut &&
                !plans[0].Bridged && !plans[1].Bridged &&
                CanAttemptValence2Weld(star, edgeData[star.SelectedEdgeIndices[0]], edgeData[star.SelectedEdgeIndices[1]], faceSet, options)) {
                if (TryBuildValence2Weld(ctx, star, faceSet, edgeData, endBuilds, plans, options, segs, out bool welded)) {
                    if (welded) {
                        attemptCorners++;
                        return MeshEdgeBevelStatus.Success;
                    }
                }
            }

            // Step 3: Allocate sector point vertex IDs.
            for (int si = 0; si < n; ++si) {
                VertexSector sec = star.Sectors[si];
                SectorBuild plan = plans[si];
                var vids = new int[plan.Points.Length];
                for (int pi = 0; pi < plan.Points.Length; ++pi) {
                    int subFi = pi == 0 ? 0 : (pi == plan.Points.Length - 1 ? sec.SubFaceIds.Length - 1 : Math.Min(pi, sec.SubFaceIds.Length - 1));
                    ctx.InterpolateFromFace(faceSet.Faces[sec.SubFaceIds[subFi]], plan.Points[pi], out Vector2f uvp, out Vector3f colp);
                    vids[pi] = ctx.AddVertex(plan.Points[pi], uvp, colp);
                }
                plan.PointVids = vids;
                if (!sec.IsSingleFace)
                    plan.CreaseVids = vids;
            }

            // Step 4: Compute per-edge pullbacks and create/reuse profile ring vertices.
            var startKs = new int[n];
            var endKs = new int[n];
            for (int i = 0; i < n; ++i) {
                int prevSi = (i + n - 1) % n;
                VertexSector prevSec = star.Sectors[prevSi];
                VertexSector nextSec = star.Sectors[i];
                ref readonly SelectedEdgeData e = ref edgeData[star.SelectedEdgeIndices[i]];

                bool leftPrev = e.IsLeftAtVertex(vid, prevSec.LastTri);
                bool leftNext = e.IsLeftAtVertex(vid, nextSec.FirstTri);
                endKs[i] = leftPrev ? 0 : segs;
                startKs[i] = leftNext ? 0 : segs;

                double sPrev = plans[prevSi].EndProj;
                double sNext = plans[i].StartProj;
                double tEdge = Math.Max(0.0, Math.Max(sPrev, sNext));
                if (tEdge >= e.Length) {
                    reason = "Corner pullback exceeds length of edge " + e.EdgeId + " at vertex " + vid + ".";
                    retryWithBackoff = true;
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }

                Vector3d eOut = e.OutwardDirFrom(vid);
                Vector3d pPrime = star.Pos + tEdge * eOut;
                double mergeTol = PointMergeRelTol * Math.Max(e.Setback, 1e-12);
                bool reusePrev = Math.Abs(sPrev - tEdge) <= mergeTol;
                bool reuseNext = Math.Abs(sNext - tEdge) <= mergeTol;

                var ringVids = new int[segs + 1];
                var ringPts = new Vector3d[segs + 1];
                var ringNorms = new Vector3d[segs + 1];

                int prevCornerVid = plans[prevSi].PointVids[plans[prevSi].PointVids.Length - 1];
                int nextCornerVid = plans[i].PointVids[0];

                ringPts[endKs[i]] = reusePrev ? plans[prevSi].Points[plans[prevSi].Points.Length - 1]
                    : e.EvaluateProfilePoint(pPrime, endKs[i], segs, options.Profile, options.SuperEllipseExponent, out _);
                ringNorms[endKs[i]] = e.NormalForSide(leftPrev);
                if (reusePrev) {
                    ringVids[endKs[i]] = prevCornerVid;
                } else {
                    ctx.InterpolateFromFace(faceSet.Faces[prevSec.SubFaceIds[prevSec.SubFaceIds.Length - 1]], ringPts[endKs[i]], out Vector2f uvr, out Vector3f colr);
                    ringVids[endKs[i]] = ctx.AddVertex(ringPts[endKs[i]], uvr, colr);
                }

                ringPts[startKs[i]] = reuseNext ? plans[i].Points[0]
                    : e.EvaluateProfilePoint(pPrime, startKs[i], segs, options.Profile, options.SuperEllipseExponent, out _);
                ringNorms[startKs[i]] = e.NormalForSide(leftNext);
                if (reuseNext) {
                    ringVids[startKs[i]] = nextCornerVid;
                } else {
                    ctx.InterpolateFromFace(faceSet.Faces[nextSec.SubFaceIds[0]], ringPts[startKs[i]], out Vector2f uvr, out Vector3f colr);
                    ringVids[startKs[i]] = ctx.AddVertex(ringPts[startKs[i]], uvr, colr);
                }

                for (int k = 1; k < segs; ++k) {
                    ringPts[k] = e.EvaluateProfilePoint(pPrime, k, segs, options.Profile, options.SuperEllipseExponent, out ringNorms[k]);
                    double tFromStart = startKs[i] == 0 ? (double)k / segs : (double)(segs - k) / segs;
                    ctx.InterpolateLinear(ringVids[startKs[i]], ringVids[endKs[i]], tFromStart, out Vector2f uvk, out Vector3f colk);
                    int vk = ctx.AddVertex(ringPts[k], uvk, colk);
                    if (options.Profile != BevelProfile.Flat)
                        ctx.AddExactNormal(vk, ringNorms[k]);
                    ringVids[k] = vk;
                }

                int endSlot = e.Index * 2 + (vid == e.A ? 0 : 1);
                endBuilds[endSlot] = new EdgeEndBuild {
                    Vids = ringVids,
                    Positions = ringPts,
                    Normals = ringNorms,
                    Pullback = tEdge
                };
            }

            // Step 5: Record exact corner replacement chains for all faces around this vertex.
            for (int si = 0; si < n; ++si) {
                int nextEi = (si + 1) % n;
                VertexSector sec = star.Sectors[si];
                SectorBuild plan = plans[si];
                int startRingVid = endBuilds[edgeData[star.SelectedEdgeIndices[si]].Index * 2 + (vid == edgeData[star.SelectedEdgeIndices[si]].A ? 0 : 1)].Vids[startKs[si]];
                int endRingVid = endBuilds[edgeData[star.SelectedEdgeIndices[nextEi]].Index * 2 + (vid == edgeData[star.SelectedEdgeIndices[nextEi]].A ? 0 : 1)].Vids[endKs[nextEi]];

                if (sec.IsSingleFace) {
                    var chain = new List<int>(plan.PointVids.Length + 2);
                    AppendUniqueConsecutive(chain, endRingVid);
                    for (int pi = plan.PointVids.Length - 1; pi >= 0; --pi)
                        AppendUniqueConsecutive(chain, plan.PointVids[pi]);
                    AppendUniqueConsecutive(chain, startRingVid);
                    ctx.CornerMap[new CornerKey(vid, sec.EndEdgeId, sec.StartEdgeId)] = chain.ToArray();
                } else {
                    int m = sec.InteriorCreaseEdgeIds.Length;
                    if (m == 1) {
                        int cEid = sec.InteriorCreaseEdgeIds[0];
                        if (!plan.CreaseSplit) {
                            int xVid = plan.CreaseVids[0];
                            var cFirst = new List<int>();
                            AppendUniqueConsecutive(cFirst, xVid);
                            AppendUniqueConsecutive(cFirst, startRingVid);
                            ctx.CornerMap[new CornerKey(vid, cEid, sec.StartEdgeId)] = cFirst.ToArray();

                            var cLast = new List<int>();
                            AppendUniqueConsecutive(cLast, endRingVid);
                            AppendUniqueConsecutive(cLast, xVid);
                            ctx.CornerMap[new CornerKey(vid, sec.EndEdgeId, cEid)] = cLast.ToArray();
                        } else {
                            int xs = plan.CreaseVids[0];
                            int xe = plan.CreaseVids[1];
                            if (plan.StartCloserThanEndOnCrease) {
                                var cFirst = new List<int>();
                                AppendUniqueConsecutive(cFirst, xe);
                                AppendUniqueConsecutive(cFirst, xs);
                                AppendUniqueConsecutive(cFirst, startRingVid);
                                ctx.CornerMap[new CornerKey(vid, cEid, sec.StartEdgeId)] = cFirst.ToArray();

                                var cLast = new List<int>();
                                AppendUniqueConsecutive(cLast, endRingVid);
                                AppendUniqueConsecutive(cLast, xe);
                                ctx.CornerMap[new CornerKey(vid, sec.EndEdgeId, cEid)] = cLast.ToArray();
                            } else {
                                var cFirst = new List<int>();
                                AppendUniqueConsecutive(cFirst, xs);
                                AppendUniqueConsecutive(cFirst, startRingVid);
                                ctx.CornerMap[new CornerKey(vid, cEid, sec.StartEdgeId)] = cFirst.ToArray();

                                var cLast = new List<int>();
                                AppendUniqueConsecutive(cLast, endRingVid);
                                AppendUniqueConsecutive(cLast, xe);
                                AppendUniqueConsecutive(cLast, xs);
                                ctx.CornerMap[new CornerKey(vid, sec.EndEdgeId, cEid)] = cLast.ToArray();
                            }
                        }
                    } else {
                        var cFirst = new List<int>();
                        AppendUniqueConsecutive(cFirst, plan.CreaseVids[0]);
                        AppendUniqueConsecutive(cFirst, startRingVid);
                        ctx.CornerMap[new CornerKey(vid, sec.InteriorCreaseEdgeIds[0], sec.StartEdgeId)] = cFirst.ToArray();

                        for (int j = 1; j < m; ++j) {
                            ctx.CornerMap[new CornerKey(vid, sec.InteriorCreaseEdgeIds[j], sec.InteriorCreaseEdgeIds[j - 1])] =
                                new int[] { plan.CreaseVids[j], plan.CreaseVids[j - 1] };
                        }

                        var cLast = new List<int>();
                        AppendUniqueConsecutive(cLast, endRingVid);
                        AppendUniqueConsecutive(cLast, plan.CreaseVids[m - 1]);
                        ctx.CornerMap[new CornerKey(vid, sec.EndEdgeId, sec.InteriorCreaseEdgeIds[m - 1])] = cLast.ToArray();
                    }
                }
            }

            // Step 6: Assemble closed CCW boundary loop Gamma around corner patch.
            var gamma = new List<int>(n * (segs + 2));
            for (int i = 0; i < n; ++i) {
                ref readonly SelectedEdgeData e = ref edgeData[star.SelectedEdgeIndices[i]];
                EdgeEndBuild eb = endBuilds[e.Index * 2 + (vid == e.A ? 0 : 1)];
                int step = startKs[i] >= endKs[i] ? 1 : -1;
                for (int k = 0; k <= segs; ++k)
                    AppendUniqueConsecutive(gamma, eb.Vids[endKs[i] + k * step]);
                SectorBuild plan = plans[i];
                for (int pi = 0; pi < plan.PointVids.Length; ++pi)
                    AppendUniqueConsecutive(gamma, plan.PointVids[pi]);
            }
            if (gamma.Count > 1 && gamma[gamma.Count - 1] == gamma[0])
                gamma.RemoveAt(gamma.Count - 1);

            if (gamma.Count < 3) {
                reason = "Degenerate corner loop (< 3 vertices) at vertex " + vid + ".";
                retryWithBackoff = true;
                return MeshEdgeBevelStatus.RefusedGeometryTooThin;
            }
            // Verify distinct vertices in Gamma.
            var gSeen = new HashSet<int>();
            for (int i = 0; i < gamma.Count; ++i) {
                if (!gSeen.Add(gamma[i])) {
                    reason = "Corner loop pinched onto repeated vertex at input vertex " + vid + ".";
                    retryWithBackoff = true;
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
            }

            // Step 7: Dispatch valence-3 specialized patch or valence-n >= 4 / general CDT/QualityMesh2 patch.
            bool exactValence3 = (n == 3) && (gamma.Count == 3 * segs) &&
                star.Sectors[0].IsSingleFace && star.Sectors[1].IsSingleFace && star.Sectors[2].IsSingleFace &&
                plans[0].PointVids.Length == 1 && plans[1].PointVids.Length == 1 && plans[2].PointVids.Length == 1 &&
                !plans[0].UsedCut && !plans[1].UsedCut && !plans[2].UsedCut &&
                !plans[0].Bridged && !plans[1].Bridged && !plans[2].Bridged;

            if (exactValence3) {
                bool v3Ok = TryBuildValence3CornerPatch(
                    ctx, star, edgeData, endBuilds, plans, startKs, endKs, options, segs, cornerGroupId,
                    out string v3Reason, out bool v3Fatal);
                if (v3Fatal) {
                    reason = v3Reason;
                    return MeshEdgeBevelStatus.NotClean;
                }
                if (v3Ok) {
                    attemptCorners++;
                    return MeshEdgeBevelStatus.Success;
                }
                // Fall back to general §4.4 CDT/QualityMesh2 patch on any valence-3 verification issue.
            }

            var genStatus = BuildGeneralCornerPatch(
                ctx, star, faceSet, edgeData, gamma, options, segs, cornerGroupId,
                out reason, out retryWithBackoff);
            if (genStatus != MeshEdgeBevelStatus.Success)
                return genStatus;

            attemptCorners++;
            attemptFallbacks++;
            return MeshEdgeBevelStatus.Success;
        }

        static bool TryBuildValence2Weld(
            BuildContext ctx,
            VertexStar star,
            CoplanarFaceSet faceSet,
            SelectedEdgeData[] edgeData,
            EdgeEndBuild[] endBuilds,
            SectorBuild[] plans,
            MeshEdgeBevelOptions options,
            int segs,
            out bool welded)
        {
            welded = false;
            int vid = star.VertexId;
            ref readonly SelectedEdgeData e0 = ref edgeData[star.SelectedEdgeIndices[0]];
            ref readonly SelectedEdgeData e1 = ref edgeData[star.SelectedEdgeIndices[1]];
            Vector3d d0Out = e0.OutwardDirFrom(vid);
            Vector3d d1Out = e1.OutwardDirFrom(vid);
            bool e0LeftS0 = e0.IsLeftAtVertex(vid, star.Sectors[0].FirstTri);
            bool e1LeftS0 = e1.IsLeftAtVertex(vid, star.Sectors[0].LastTri);
            int k0Start = e0LeftS0 ? 0 : segs;
            int k0Step = e0LeftS0 ? 1 : -1;
            int k1Start = e1LeftS0 ? 0 : segs;
            int k1Step = e1LeftS0 ? 1 : -1;

            Vector3d m0 = plans[0].Points[0];
            Vector3d m1 = plans[1].Points[0];
            double maxD = Math.Max(e0.Setback, e1.Setback);
            var ringPts = new Vector3d[segs + 1];
            var ringN0 = new Vector3d[segs + 1];
            var ringN1 = new Vector3d[segs + 1];
            ringPts[0] = m0;
            ringPts[segs] = m1;
            ringN0[0] = e0.NormalForSide(e0LeftS0);
            ringN1[0] = e1.NormalForSide(e1LeftS0);
            ringN0[segs] = e0.NormalForSide(!e0LeftS0);
            ringN1[segs] = e1.NormalForSide(!e1LeftS0);

            double maxT0 = Math.Max(0.0, Math.Max((m0 - star.Pos).Dot(d0Out), (m1 - star.Pos).Dot(d0Out)));
            double maxT1 = Math.Max(0.0, Math.Max((m0 - star.Pos).Dot(d1Out), (m1 - star.Pos).Dot(d1Out)));

            for (int k = 1; k < segs; ++k) {
                Vector3d p0 = e0.EvaluateProfilePoint(star.Pos, k0Start + k0Step * k, segs, options.Profile, options.SuperEllipseExponent, out ringN0[k]);
                Vector3d p1 = e1.EvaluateProfilePoint(star.Pos, k1Start + k1Step * k, segs, options.Profile, options.SuperEllipseExponent, out ringN1[k]);
                Vector3d mk;
                if (ScaledLength(p0 - p1) <= PointMergeRelTol * maxD) {
                    // Collinear equal-width edges (e.g., subdivided straight CAD edges): weld directly.
                    mk = 0.5 * (p0 + p1);
                } else {
                    if (!TryIntersectLines3D(p0, d0Out, p1, d1Out, out mk, out double gap))
                        return true;
                    if (gap > SkewRelTol * maxD || ScaledLength(mk - star.Pos) > options.MiterLimit * maxD)
                        return true;
                }
                ringPts[k] = mk;
                maxT0 = Math.Max(maxT0, (mk - star.Pos).Dot(d0Out));
                maxT1 = Math.Max(maxT1, (mk - star.Pos).Dot(d1Out));
            }
            if (maxT0 >= e0.Length || maxT1 >= e1.Length)
                return true;

            ctx.InterpolateFromFace(faceSet.Faces[star.Sectors[0].SubFaceIds[0]], m0, out Vector2f uv0, out Vector3f col0);
            ctx.InterpolateFromFace(faceSet.Faces[star.Sectors[1].SubFaceIds[0]], m1, out Vector2f uv1, out Vector3f col1);
            var ringVids = new int[segs + 1];
            ringVids[0] = ctx.AddVertex(m0, uv0, col0);
            ringVids[segs] = ctx.AddVertex(m1, uv1, col1);
            for (int k = 1; k < segs; ++k) {
                double t = (double)k / segs;
                ctx.InterpolateLinear(ringVids[0], ringVids[segs], t, out Vector2f uvk, out Vector3f colk);
                int vk = ctx.AddVertex(ringPts[k], uvk, colk);
                if (options.Profile != BevelProfile.Flat) {
                    Vector3d nAvg = ringN0[k] + ringN1[k];
                    if (TryNormalizeScaled(nAvg, out Vector3d nUnit, out _))
                        ctx.AddExactNormal(vk, nUnit);
                }
                ringVids[k] = vk;
            }

            // Assign ringVids to e0 and e1 in each edge's own [0..segs] ordering.
            var e0Vids = new int[segs + 1];
            var e0Pts = new Vector3d[segs + 1];
            var e0Norms = new Vector3d[segs + 1];
            var e1Vids = new int[segs + 1];
            var e1Pts = new Vector3d[segs + 1];
            var e1Norms = new Vector3d[segs + 1];
            for (int k = 0; k <= segs; ++k) {
                int i0 = k0Start + k0Step * k;
                int i1 = k1Start + k1Step * k;
                e0Vids[i0] = ringVids[k]; e0Pts[i0] = ringPts[k]; e0Norms[i0] = ringN0[k];
                e1Vids[i1] = ringVids[k]; e1Pts[i1] = ringPts[k]; e1Norms[i1] = ringN1[k];
            }
            endBuilds[e0.Index * 2 + (vid == e0.A ? 0 : 1)] = new EdgeEndBuild { Vids = e0Vids, Positions = e0Pts, Normals = e0Norms, Pullback = maxT0 };
            endBuilds[e1.Index * 2 + (vid == e1.A ? 0 : 1)] = new EdgeEndBuild { Vids = e1Vids, Positions = e1Pts, Normals = e1Norms, Pullback = maxT1 };

            // Populate corner map for both sectors (single-face or 1-crease).
            for (int si = 0; si < 2; ++si) {
                VertexSector sec = star.Sectors[si];
                int mVid = si == 0 ? ringVids[0] : ringVids[segs];
                if (sec.IsSingleFace) {
                    ctx.CornerMap[new CornerKey(vid, sec.EndEdgeId, sec.StartEdgeId)] = new int[] { mVid };
                } else {
                    int cEid = sec.InteriorCreaseEdgeIds[0];
                    ctx.CornerMap[new CornerKey(vid, cEid, sec.StartEdgeId)] = new int[] { mVid };
                    ctx.CornerMap[new CornerKey(vid, sec.EndEdgeId, cEid)] = new int[] { mVid };
                }
            }
            welded = true;
            return true;
        }

        bool TryBuildValence3CornerPatch(
            BuildContext ctx,
            VertexStar star,
            SelectedEdgeData[] edgeData,
            EdgeEndBuild[] endBuilds,
            SectorBuild[] plans,
            int[] startKs,
            int[] endKs,
            MeshEdgeBevelOptions options,
            int segs,
            int cornerGroupId,
            out string fatalReason,
            out bool fatal)
        {
            fatalReason = "";
            fatal = false;
            int vid = star.VertexId;
            int q0Vid = plans[0].PointVids[0];
            int q1Vid = plans[1].PointVids[0];
            int q2Vid = plans[2].PointVids[0];
            Vector3d q0 = ctx.WorkVerts[q0Vid];
            Vector3d q1 = ctx.WorkVerts[q1Vid];
            Vector3d q2 = ctx.WorkVerts[q2Vid];

            if (!TryUnitCrossScaled(q1 - q0, q2 - q0, out Vector3d nRef))
                return false;

            if (segs == 1) {
                if (!CheckEmittedTriangle(ctx, q0Vid, q1Vid, q2Vid, nRef, "valence-3 corner " + vid, out _))
                    return false;
                var st = AppendTriangleChecked(ctx.OutMesh, new Index3i(q0Vid, q1Vid, q2Vid), cornerGroupId, out fatalReason);
                if (st != MeshEdgeBevelStatus.Success) { fatal = true; return false; }
                return true;
            }

            // Build symmetric barycentric grid V(i, j) with i + j + k = segs.
            // V(segs, 0) = Q0, V(0, segs) = Q1, V(0, 0) = Q2.
            // Defer appending interior vertices to ctx.OutMesh until all triangles pass checks (no orphan vertices on fallback).
            var grid = new int[segs + 1, segs + 1];
            var gridPts = new Vector3d[segs + 1, segs + 1];
            ref readonly SelectedEdgeData e0 = ref edgeData[star.SelectedEdgeIndices[0]];
            ref readonly SelectedEdgeData e1 = ref edgeData[star.SelectedEdgeIndices[1]];
            ref readonly SelectedEdgeData e2 = ref edgeData[star.SelectedEdgeIndices[2]];
            EdgeEndBuild eb0 = endBuilds[e0.Index * 2 + (vid == e0.A ? 0 : 1)];
            EdgeEndBuild eb1 = endBuilds[e1.Index * 2 + (vid == e1.A ? 0 : 1)];
            EdgeEndBuild eb2 = endBuilds[e2.Index * 2 + (vid == e2.A ? 0 : 1)];

            int step0 = startKs[0] >= endKs[0] ? 1 : -1; // Q2 (endKs) -> Q0 (startKs)
            int step1 = startKs[1] >= endKs[1] ? 1 : -1; // Q0 (endKs) -> Q1 (startKs)
            int step2 = startKs[2] >= endKs[2] ? 1 : -1; // Q1 (endKs) -> Q2 (startKs)

            for (int t = 0; t <= segs; ++t) {
                int v1 = eb1.Vids[endKs[1] + t * step1];
                grid[segs - t, t] = v1;
                gridPts[segs - t, t] = ctx.WorkVerts[v1];
                int v2 = eb2.Vids[endKs[2] + t * step2];
                grid[0, segs - t] = v2;
                gridPts[0, segs - t] = ctx.WorkVerts[v2];
                int v0 = eb0.Vids[endKs[0] + t * step0];
                grid[t, 0] = v0;
                gridPts[t, 0] = ctx.WorkVerts[v0];
            }

            bool useSphere = TryFindCommonRollingSphere(star.Pos, e0, e1, e2, options, out Vector3d sphCenter, out double sphRad);
            int cornerSign = e0.Sign;
            int[] cornerBoundaryVids = new int[] { q0Vid, q1Vid, q2Vid };

            var pendingPts = new List<Vector3d>();
            var pendingUVs = new List<Vector2f>();
            var pendingCols = new List<Vector3f>();
            var pendingExactN = new List<Vector3d>();
            var pendingHasExactN = new List<bool>();
            var pendingIsNew = new int[segs + 1, segs + 1];
            for (int i = 0; i <= segs; ++i)
                for (int j = 0; j <= segs; ++j)
                    pendingIsNew[i, j] = -1;

            bool patchOk = true;
            for (int i = 1; i < segs && patchOk; ++i) {
                for (int j = 1; j < segs - i && patchOk; ++j) {
                    int k = segs - i - j;
                    double b0 = (double)i / segs;
                    double b1 = (double)j / segs;
                    double b2 = (double)k / segs;
                    Vector3d pBary = b0 * q0 + b1 * q1 + b2 * q2;
                    Vector3d pt = pBary;

                    bool usedSphForPt = false;
                    if (useSphere) {
                        Vector3d diff = pBary - sphCenter;
                        double dLen = ScaledLength(diff);
                        if (dLen > 1e-12 * sphRad && TryNormalizeScaled(diff, out Vector3d dir, out _)) {
                            Vector3d pSph = sphCenter + sphRad * dir;
                            int o = ExactPredicates.Orient3d(q0, q1, q2, pSph);
                            if (cornerSign * o > 0) {
                                pt = pSph;
                                usedSphForPt = true;
                            }
                        }
                    }

                    if (!usedSphForPt) {
                        double u0 = b2 / (b1 + b2);
                        double u1 = b0 / (b2 + b0);
                        double u2 = b1 / (b0 + b1);
                        Vector3d c0 = SampleArcLinear(gridPts, 0, segs, 0, -1, u0);
                        Vector3d c1 = SampleArcLinear(gridPts, 0, 0, 1, 0, u1);
                        Vector3d c2 = SampleArcLinear(gridPts, segs, 0, -1, 1, u2);
                        Vector3d d0 = c0 - ((1.0 - u0) * q1 + u0 * q2);
                        Vector3d d1 = c1 - ((1.0 - u1) * q2 + u1 * q0);
                        Vector3d d2 = c2 - ((1.0 - u2) * q0 + u2 * q1);
                        double w0 = b1 * b2;
                        double w1 = b2 * b0;
                        double w2 = b0 * b1;
                        double wSum = w0 + w1 + w2;
                        Vector3d delta = (w0 * (1.0 - b0) * d0 + w1 * (1.0 - b1) * d1 + w2 * (1.0 - b2) * d2) / wSum;
                        pt = pBary + delta;
                    }

                    if (!pt.IsFinite) {
                        patchOk = false;
                        break;
                    }
                    double[] bw = new double[] { b0, b1, b2 };
                    ctx.InterpolateWeighted(cornerBoundaryVids, bw, out Vector2f uvPt, out Vector3f colPt);
                    int pi = pendingPts.Count;
                    pendingPts.Add(pt);
                    pendingUVs.Add(uvPt);
                    pendingCols.Add(colPt);
                    if (usedSphForPt && TryNormalizeScaled(pt - sphCenter, out Vector3d nSph, out _)) {
                        pendingExactN.Add(cornerSign * nSph);
                        pendingHasExactN.Add(true);
                    } else {
                        pendingExactN.Add(Vector3d.Zero);
                        pendingHasExactN.Add(false);
                    }
                    gridPts[i, j] = pt;
                    pendingIsNew[i, j] = pi;
                }
            }

            if (patchOk && !TryNormalizeScaled(nRef, out _, out _))
                patchOk = false;

            if (patchOk) {
                for (int i = 0; i < segs && patchOk; ++i) {
                    for (int j = 0; j < segs - i && patchOk; ++j) {
                        if (!CheckCandidateTriangle(ctx, gridPts[i + 1, j], gridPts[i, j + 1], gridPts[i, j], nRef)) {
                            patchOk = false;
                            break;
                        }
                        if (i + j + 1 < segs) {
                            if (!CheckCandidateTriangle(ctx, gridPts[i + 1, j], gridPts[i + 1, j + 1], gridPts[i, j + 1], nRef)) {
                                patchOk = false;
                                break;
                            }
                        }
                    }
                }
            }

            if (!patchOk)
                return false;

            for (int i = 1; i < segs; ++i) {
                for (int j = 1; j < segs - i; ++j) {
                    int pi = pendingIsNew[i, j];
                    int pv = ctx.AddVertex(pendingPts[pi], pendingUVs[pi], pendingCols[pi]);
                    if (pendingHasExactN[pi])
                        ctx.AddExactNormal(pv, pendingExactN[pi]);
                    grid[i, j] = pv;
                }
            }

            for (int i = 0; i < segs; ++i) {
                for (int j = 0; j < segs - i; ++j) {
                    int vA = grid[i + 1, j];
                    int vB = grid[i, j + 1];
                    int vC = grid[i, j];
                    var st = AppendTriangleChecked(ctx.OutMesh, new Index3i(vA, vB, vC), cornerGroupId, out fatalReason);
                    if (st != MeshEdgeBevelStatus.Success) { fatal = true; return false; }
                    if (i + j + 1 < segs) {
                        int vD = grid[i + 1, j + 1];
                        st = AppendTriangleChecked(ctx.OutMesh, new Index3i(vA, vD, vB), cornerGroupId, out fatalReason);
                        if (st != MeshEdgeBevelStatus.Success) { fatal = true; return false; }
                    }
                }
            }
            return true;
        }

        static bool CheckCandidateTriangle(BuildContext ctx, Vector3d a, Vector3d b, Vector3d c, Vector3d refNormal)
        {
            if (!a.IsFinite || !b.IsFinite || !c.IsFinite)
                return false;
            Vector3d cr = (b - a).Cross(c - a);
            if (!(ScaledLength(cr) > 2.0 * ctx.DegenerateAreaWork2))
                return false;
            if (TryNormalizeScaled(refNormal, out Vector3d nUnit, out _)) {
                double maxEdge = Math.Max(ScaledLength(b - a), Math.Max(ScaledLength(c - b), ScaledLength(a - c)));
                double triScale = Math.Max(1e-12 * ctx.DiagWork, maxEdge);
                if (ExactPredicates.Orient3d(a, b, c, a - triScale * nUnit) >= 0)
                    return false;
            }
            return true;
        }

        static Vector3d SampleArcLinear(Vector3d[,] gridPts, int i0, int j0, int di, int dj, double u)
        {
            int segs = gridPts.GetLength(0) - 1;
            double f = Clamp01(u) * segs;
            int idx = Math.Min(segs - 1, Math.Max(0, (int)Math.Floor(f)));
            double frac = f - idx;
            Vector3d a = gridPts[i0 + idx * di, j0 + idx * dj];
            Vector3d b = gridPts[i0 + (idx + 1) * di, j0 + (idx + 1) * dj];
            return (1.0 - frac) * a + frac * b;
        }

        MeshEdgeBevelStatus BuildGeneralCornerPatch(
            BuildContext ctx,
            VertexStar star,
            CoplanarFaceSet faceSet,
            SelectedEdgeData[] edgeData,
            List<int> gamma,
            MeshEdgeBevelOptions options,
            int segs,
            int cornerGroupId,
            out string reason,
            out bool retryWithBackoff)
        {
            reason = "";
            retryWithBackoff = false;
            int nb = gamma.Count;
            var gammaPos = new Vector3d[nb];
            Vector3d op = Vector3d.Zero;
            for (int i = 0; i < nb; ++i) {
                gammaPos[i] = ctx.WorkVerts[gamma[i]];
                op += gammaPos[i];
            }
            op /= nb;

            double cornerSpan = 0.0;
            for (int i = 0; i < nb; ++i) {
                double dist = ScaledLength(gammaPos[i] - op);
                if (dist > cornerSpan)
                    cornerSpan = dist;
            }
            double cornerDegenerateArea2 = Math.Min(ctx.DegenerateAreaWork2, 1e-12 * cornerSpan * cornerSpan);

            // Build deterministic candidate tangent planes:
            // 1. Shared-exponent area-weighted star normal
            // 2. Newell normal of the 3D corner boundary loop gammaPos (maximizes signed projected area)
            // 3. Unweighted average of unique sector face normals
            // 4. Individual sector face normals
            // 5. Algebraic tilted directions around the primary normal in the outward hemisphere
            var candidates = new List<Vector3d>(32);
            void AddCandidate(Vector3d nRaw)
            {
                if (!TryNormalizeScaled(nRaw, out Vector3d nUnit, out _))
                    return;
                for (int ci = 0; ci < candidates.Count; ++ci) {
                    if (ScaledLength(candidates[ci] - nUnit) < 1e-6)
                        return;
                }
                candidates.Add(nUnit);
            }

            bool hasPrimary = TryComputeSharedExponentStarNormal(ctx.Input, ctx.InputWorkPos, star, out Vector3d nPrimary);
            if (hasPrimary)
                AddCandidate(nPrimary);

            // Newell normal of gammaPos (centered at op for precision).
            Vector3d newell = Vector3d.Zero;
            for (int i = 0; i < nb; ++i) {
                Vector3d a = gammaPos[i] - op;
                Vector3d b = gammaPos[(i + 1) % nb] - op;
                newell += a.Cross(b);
            }
            if (TryNormalizeScaled(newell, out Vector3d nNewell, out _)) {
                if (!hasPrimary || nNewell.Dot(nPrimary) >= -1e-6)
                    AddCandidate(nNewell);
            }

            // Collect sector face normals and their unweighted average.
            var sectorNormals = new List<Vector3d>();
            Vector3d faceNormalSum = Vector3d.Zero;
            for (int si = 0; si < star.Sectors.Length; ++si) {
                VertexSector sec = star.Sectors[si];
                for (int fi = 0; fi < sec.SubFaceIds.Length; ++fi) {
                    Vector3d fn = faceSet.Faces[sec.SubFaceIds[fi]].Normal;
                    bool dup = false;
                    for (int k = 0; k < sectorNormals.Count; ++k) {
                        if (ScaledLength(sectorNormals[k] - fn) < 1e-6) { dup = true; break; }
                    }
                    if (!dup) {
                        sectorNormals.Add(fn);
                        faceNormalSum += fn;
                    }
                }
            }
            AddCandidate(faceNormalSum);
            for (int k = 0; k < sectorNormals.Count && candidates.Count < 24; ++k)
                AddCandidate(sectorNormals[k]);

            // Pure algebraic hemisphere perturbations around the first candidate (no platform libm).
            if (candidates.Count > 0) {
                Vector3d baseN = candidates[0];
                BuildTangentBasis(baseN, out Vector3d bU, out Vector3d bV);
                const double t30 = 0.57735026918962576; // tan(30 deg)
                const double t55 = 1.4281480067421145;  // tan(55 deg)
                const double d45 = 0.70710678118654752; // 1 / sqrt(2)
                double[] sx = { 1, -1, 0, 0, d45, -d45, d45, -d45 };
                double[] sy = { 0, 0, 1, -1, d45, d45, -d45, -d45 };
                for (int k = 0; k < 8; ++k)
                    AddCandidate(baseN + t30 * (sx[k] * bU + sy[k] * bV));
                for (int k = 0; k < 4; ++k)
                    AddCandidate(baseN + t55 * (sx[k] * bU + sy[k] * bV));
            }

            bool useSphere = TryFindCommonRollingSphereN(star.Pos, star, edgeData, options, gammaPos, out Vector3d sphCenter, out double sphRad);
            int sphSign = edgeData[star.SelectedEdgeIndices[0]].Sign;

            string lastReason = "No simple 2D tangent projection found for corner vertex " + star.VertexId + ".";
            bool anySimplePlane = false;

            for (int ci = 0; ci < candidates.Count; ++ci) {
                if (cancelToken.IsCancellationRequested) {
                    reason = "Cancelled during corner 2D projection.";
                    return MeshEdgeBevelStatus.Cancelled;
                }
                Vector3d nCand = candidates[ci];
                BuildTangentBasis(nCand, out Vector3d tU, out Vector3d tV);
                var p2 = new Vector2d[nb];
                for (int i = 0; i < nb; ++i) {
                    Vector3d d = gammaPos[i] - op;
                    p2[i] = new Vector2d(d.Dot(tU), d.Dot(tV));
                }
                if (!IsSimpleCCWPolygon2D(p2, out _)) {
                    if (!ChargeWork(1)) {
                        reason = "Work budget exceeded (MaxWorkUnits).";
                        return MeshEdgeBevelStatus.NotClean;
                    }
                    continue;
                }

                anySimplePlane = true;
                var tryStatus = TryTriangulateCornerOnPlane(
                    ctx, star, gamma, gammaPos, op, p2, nCand, tU, tV,
                    segs, cornerGroupId, cornerDegenerateArea2,
                    useSphere, sphCenter, sphRad, sphSign,
                    out string planeReason);
                if (tryStatus == MeshEdgeBevelStatus.Success)
                    return MeshEdgeBevelStatus.Success;
                if (tryStatus == MeshEdgeBevelStatus.Cancelled || tryStatus == MeshEdgeBevelStatus.NotClean) {
                    reason = planeReason;
                    return tryStatus;
                }
                lastReason = planeReason;
                if (!ChargeWork(1)) {
                    reason = "Work budget exceeded (MaxWorkUnits).";
                    return MeshEdgeBevelStatus.NotClean;
                }
            }

            reason = anySimplePlane ? lastReason : ("No simple 2D tangent projection found for corner vertex " + star.VertexId + ".");
            retryWithBackoff = true;
            return MeshEdgeBevelStatus.RefusedGeometryTooThin;
        }

        struct PendingCornerVertex
        {
            public Vector3d Pos;
            public Vector2f UV;
            public Vector3f Color;
            public bool HasExactNormal;
            public Vector3d ExactNormal;
        }

        MeshEdgeBevelStatus TryTriangulateCornerOnPlane(
            BuildContext ctx,
            VertexStar star,
            List<int> gamma,
            Vector3d[] gammaPos,
            Vector3d op,
            Vector2d[] chosenP2,
            Vector3d chosenN,
            Vector3d chosenU,
            Vector3d chosenV,
            int segs,
            int cornerGroupId,
            double cornerDegenerateArea2,
            bool useSphere,
            Vector3d sphCenter,
            double sphRad,
            int sphSign,
            out string reason)
        {
            reason = "";
            int nb = gamma.Count;
            if (!ChargeWork(16 + nb)) {
                reason = "Work budget exceeded (MaxWorkUnits).";
                return MeshEdgeBevelStatus.NotClean;
            }

            var input2 = new ConstrainedMesh2Input();
            for (int i = 0; i < nb; ++i)
                input2.Points.Add(chosenP2[i]);
            var ring = new int[nb];
            for (int i = 0; i < nb; ++i)
                ring[i] = i;
            input2.Rings.Add(new Mesh2Ring(ring, hole: false, marker: 0, locked: true));

            string lastErr = "Locked-boundary corner triangulation failed at vertex " + star.VertexId + ".";

            // Method 1 (curved profiles): QualityMesh2 with locked boundary.
            if (segs > 1) {
                var lens = new double[nb];
                for (int i = 0; i < nb; ++i) {
                    Vector2d d = chosenP2[(i + 1) % nb] - chosenP2[i];
                    lens[i] = Math.Sqrt(d.x * d.x + d.y * d.y);
                }
                Array.Sort(lens);
                double medLen = lens[nb / 2];
                double maxArea = 0.2 * medLen * medLen;
                long remaining = maxWorkUnits - globalWorkCount;
                if (remaining <= 0) {
                    reason = "Work budget exceeded (MaxWorkUnits).";
                    return MeshEdgeBevelStatus.NotClean;
                }
                int steinerCap = (int)Math.Min(1024L, remaining);
                var qm = new QualityMesh2 {
                    MinAngle = 20.0,
                    MaxArea = maxArea > 0.0 ? (double?)maxArea : null,
                    SteinerLimit = steinerCap
                };
                var qRes = qm.Compute(input2, cancelToken);
                if (cancelToken.IsCancellationRequested) {
                    reason = "Cancelled during corner 2D triangulation.";
                    return MeshEdgeBevelStatus.Cancelled;
                }
                if (qRes.Status == Triangulation2Status.Success && qRes.Mesh != null && !qRes.Mesh.SteinerLimitReached) {
                    var st = TryCommitConstrainedMeshCorner(
                        ctx, star, gamma, gammaPos, op, chosenP2, chosenN, chosenU, chosenV,
                        qRes.Mesh, cornerGroupId, cornerDegenerateArea2,
                        useSphere, sphCenter, sphRad, sphSign, out string err1);
                    if (st != MeshEdgeBevelStatus.RefusedGeometryTooThin) {
                        reason = err1;
                        return st;
                    }
                    lastErr = err1;
                }
            }

            // Method 2: ConstrainedDelaunayMesh2 (no Steiner refinement).
            var cdtRes = new ConstrainedDelaunayMesh2().Compute(input2, cancelToken);
            if (cancelToken.IsCancellationRequested) {
                reason = "Cancelled during corner 2D triangulation.";
                return MeshEdgeBevelStatus.Cancelled;
            }
            if (cdtRes.Status == Triangulation2Status.Success && cdtRes.Mesh != null) {
                var st = TryCommitConstrainedMeshCorner(
                    ctx, star, gamma, gammaPos, op, chosenP2, chosenN, chosenU, chosenV,
                    cdtRes.Mesh, cornerGroupId, cornerDegenerateArea2,
                    useSphere, sphCenter, sphRad, sphSign, out string err2);
                if (st != MeshEdgeBevelStatus.RefusedGeometryTooThin) {
                    reason = err2;
                    return st;
                }
                lastErr = err2;
            }

            // Method 3: Strict interior star-fan from the 2D polygon centroid (avoids collinear boundary-chord slivers).
            Vector2d centroid2 = Vector2d.Zero;
            for (int i = 0; i < nb; ++i)
                centroid2 += chosenP2[i];
            centroid2 /= nb;
            bool starShaped = true;
            for (int i = 0; i < nb; ++i) {
                if (ExactPredicates.Orient2d(chosenP2[i], chosenP2[(i + 1) % nb], centroid2) <= 0) {
                    starShaped = false;
                    break;
                }
            }
            if (starShaped) {
                if (TryLiftCornerInteriorPoint(
                        ctx, gamma, gammaPos, op, chosenP2, chosenN, chosenU, chosenV,
                        centroid2, useSphere, sphCenter, sphRad, sphSign, out PendingCornerVertex centerVert)) {
                    var fanTris = new List<Index3i>(nb);
                    bool fanOk = true;
                    for (int i = 0; i < nb; ++i) {
                        Vector3d a = gammaPos[i];
                        Vector3d b = gammaPos[(i + 1) % nb];
                        Vector3d c = centerVert.Pos;
                        if (!CheckCornerTriangle(ctx, a, b, c, chosenN, cornerDegenerateArea2)) {
                            fanOk = false;
                            break;
                        }
                        fanTris.Add(new Index3i(i, (i + 1) % nb, nb));
                    }
                    if (fanOk) {
                        int centerVid = ctx.AddVertex(centerVert.Pos, centerVert.UV, centerVert.Color);
                        if (centerVert.HasExactNormal)
                            ctx.AddExactNormal(centerVid, centerVert.ExactNormal);
                        for (int i = 0; i < nb; ++i) {
                            var st = AppendTriangleChecked(ctx.OutMesh, new Index3i(gamma[i], gamma[(i + 1) % nb], centerVid), cornerGroupId, out reason);
                            if (st != MeshEdgeBevelStatus.Success)
                                return st;
                        }
                        return MeshEdgeBevelStatus.Success;
                    }
                }
            }

            // Method 4: Exact Orient2d greedy max-area ear-clipping on the exact nb locked boundary vertices.
            // Never merges boundary vertices and never splits any locked boundary edge.
            if (TryEarClipSimplePolygon(chosenP2, gammaPos, out List<Index3i> earTris)) {
                bool earsOk = true;
                for (int ti = 0; ti < earTris.Count; ++ti) {
                    Index3i t = earTris[ti];
                    if (!CheckCornerTriangle(ctx, gammaPos[t.a], gammaPos[t.b], gammaPos[t.c], chosenN, cornerDegenerateArea2)) {
                        earsOk = false;
                        break;
                    }
                }
                if (earsOk) {
                    for (int ti = 0; ti < earTris.Count; ++ti) {
                        Index3i t = earTris[ti];
                        var st = AppendTriangleChecked(ctx.OutMesh, new Index3i(gamma[t.a], gamma[t.b], gamma[t.c]), cornerGroupId, out reason);
                        if (st != MeshEdgeBevelStatus.Success)
                            return st;
                    }
                    return MeshEdgeBevelStatus.Success;
                }
                lastErr = "Degenerate triangle area in general corner " + star.VertexId + ".";
            }

            reason = lastErr;
            return MeshEdgeBevelStatus.RefusedGeometryTooThin;
        }

        MeshEdgeBevelStatus TryCommitConstrainedMeshCorner(
            BuildContext ctx,
            VertexStar star,
            List<int> gamma,
            Vector3d[] gammaPos,
            Vector3d op,
            Vector2d[] chosenP2,
            Vector3d chosenN,
            Vector3d chosenU,
            Vector3d chosenV,
            ConstrainedMesh2 cm,
            int cornerGroupId,
            double cornerDegenerateArea2,
            bool useSphere,
            Vector3d sphCenter,
            double sphRad,
            int sphSign,
            out string reason)
        {
            reason = "";
            int nb = gamma.Count;
            int steinerCount = cm.Vertices.Count - nb;
            if (steinerCount > 0 && !ChargeWork(steinerCount)) {
                reason = "Work budget exceeded (MaxWorkUnits).";
                return MeshEdgeBevelStatus.NotClean;
            }

            // Verify injective InputToVertex on 0..nb-1 (catches 2^-41 auto-tolerance merges).
            var usedMapped = new HashSet<int>();
            var cmIsBoundary = new int[cm.Vertices.Count];
            for (int i = 0; i < cmIsBoundary.Length; ++i)
                cmIsBoundary[i] = -1;
            for (int i = 0; i < nb; ++i) {
                int mv = cm.InputToVertex[i];
                if (mv < 0 || mv >= cm.Vertices.Count || !usedMapped.Add(mv)) {
                    reason = "Corner triangulation merged boundary vertices at vertex " + star.VertexId + ".";
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
                cmIsBoundary[mv] = i;
            }

            // Verify every locked boundary edge appears intact (zero splits).
            var triEdgeSet = new HashSet<long>(EdgeKeyComparer.Instance);
            for (int ti = 0; ti < cm.Triangles.Count; ++ti) {
                Index3i t = cm.Triangles[ti];
                triEdgeSet.Add(EdgeKey(t.a, t.b));
                triEdgeSet.Add(EdgeKey(t.b, t.c));
                triEdgeSet.Add(EdgeKey(t.c, t.a));
            }
            for (int i = 0; i < nb; ++i) {
                int a = cm.InputToVertex[i];
                int b = cm.InputToVertex[(i + 1) % nb];
                if (!triEdgeSet.Contains(EdgeKey(a, b))) {
                    reason = "Locked boundary edge split in corner triangulation at vertex " + star.VertexId + ".";
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
            }

            // Pre-lift all interior Steiner vertices and validate EVERY triangle before mutating ctx.OutMesh.
            var liftedPositions = new Vector3d[cm.Vertices.Count];
            var pendingInterior = new Dictionary<int, PendingCornerVertex>();
            for (int mv = 0; mv < cm.Vertices.Count; ++mv) {
                if (cmIsBoundary[mv] >= 0) {
                    liftedPositions[mv] = gammaPos[cmIsBoundary[mv]];
                    continue;
                }
                if (!TryLiftCornerInteriorPoint(
                        ctx, gamma, gammaPos, op, chosenP2, chosenN, chosenU, chosenV,
                        cm.Vertices[mv], useSphere, sphCenter, sphRad, sphSign, out PendingCornerVertex pv)) {
                    reason = "Mean-value coordinate lift failed at vertex " + star.VertexId + ".";
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
                liftedPositions[mv] = pv.Pos;
                pendingInterior[mv] = pv;
            }

            for (int ti = 0; ti < cm.Triangles.Count; ++ti) {
                Index3i t = cm.Triangles[ti];
                if (t.a == t.b || t.b == t.c || t.c == t.a) {
                    reason = "Degenerate duplicate vertex triangle in general corner " + star.VertexId + ".";
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
                if (!CheckCornerTriangle(ctx, liftedPositions[t.a], liftedPositions[t.b], liftedPositions[t.c], chosenN, cornerDegenerateArea2)) {
                    reason = "Degenerate triangle area in general corner " + star.VertexId + ".";
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
            }

            // All checks passed: commit interior vertices and triangles to ctx.OutMesh.
            var cmToOut = new int[cm.Vertices.Count];
            for (int mv = 0; mv < cm.Vertices.Count; ++mv) {
                if (cmIsBoundary[mv] >= 0) {
                    cmToOut[mv] = gamma[cmIsBoundary[mv]];
                } else {
                    PendingCornerVertex pv = pendingInterior[mv];
                    int outVid = ctx.AddVertex(pv.Pos, pv.UV, pv.Color);
                    if (pv.HasExactNormal)
                        ctx.AddExactNormal(outVid, pv.ExactNormal);
                    cmToOut[mv] = outVid;
                }
            }

            for (int ti = 0; ti < cm.Triangles.Count; ++ti) {
                Index3i t = cm.Triangles[ti];
                var st = AppendTriangleChecked(ctx.OutMesh, new Index3i(cmToOut[t.a], cmToOut[t.b], cmToOut[t.c]), cornerGroupId, out reason);
                if (st != MeshEdgeBevelStatus.Success)
                    return st;
            }
            return MeshEdgeBevelStatus.Success;
        }

        static bool TryLiftCornerInteriorPoint(
            BuildContext ctx,
            List<int> gamma,
            Vector3d[] gammaPos,
            Vector3d op,
            Vector2d[] chosenP2,
            Vector3d chosenN,
            Vector3d chosenU,
            Vector3d chosenV,
            Vector2d q,
            bool useSphere,
            Vector3d sphCenter,
            double sphRad,
            int sphSign,
            out PendingCornerVertex result)
        {
            result = default;
            int nb = gamma.Count;
            var weights = new double[nb];
            Vector3d pt3;
            Vector2f uvPt;
            Vector3f colPt;
            if (TryComputeMeanValueWeights(chosenP2, q, weights, out int eA, out int eB, out double eT)) {
                pt3 = Vector3d.Zero;
                for (int i = 0; i < nb; ++i)
                    pt3 += weights[i] * gammaPos[i];
                ctx.InterpolateWeighted(gamma, weights, out uvPt, out colPt);
            } else if (eA >= 0) {
                pt3 = (1.0 - eT) * gammaPos[eA] + eT * gammaPos[eB];
                ctx.InterpolateLinear(gamma[eA], gamma[eB], eT, out uvPt, out colPt);
            } else {
                return false;
            }

            bool projectedSph = false;
            Vector3d exactN = Vector3d.Zero;
            if (useSphere) {
                Vector3d pXY = op + q.x * chosenU + q.y * chosenV;
                Vector3d dXY = pXY - sphCenter;
                double hu = dXY.Dot(chosenU);
                double hv = dXY.Dot(chosenV);
                double r2 = hu * hu + hv * hv;
                double rad2 = sphRad * sphRad;
                if (r2 < rad2 && sphSign * (pt3 - sphCenter).Dot(chosenN) > 0.0) {
                    double hz = sphSign * Math.Sqrt(rad2 - r2);
                    Vector3d pSph = sphCenter + hu * chosenU + hv * chosenV + hz * chosenN;
                    if (pSph.IsFinite) {
                        pt3 = pSph;
                        projectedSph = TryNormalizeScaled(pt3 - sphCenter, out Vector3d ns, out _);
                        if (projectedSph)
                            exactN = sphSign * ns;
                    }
                }
            }
            if (!pt3.IsFinite)
                return false;

            result = new PendingCornerVertex {
                Pos = pt3,
                UV = uvPt,
                Color = colPt,
                HasExactNormal = projectedSph,
                ExactNormal = exactN
            };
            return true;
        }

        static bool CheckCornerTriangle(
            BuildContext ctx,
            Vector3d a,
            Vector3d b,
            Vector3d c,
            Vector3d refNormal,
            double minArea2)
        {
            if (!a.IsFinite || !b.IsFinite || !c.IsFinite)
                return false;
            Vector3d cr = (b - a).Cross(c - a);
            double area2 = ScaledLength(cr);
            if (!(area2 > 2.0 * minArea2))
                return false;
            if (TryNormalizeScaled(refNormal, out Vector3d nUnit, out _)) {
                double maxEdge = Math.Max(ScaledLength(b - a), Math.Max(ScaledLength(c - b), ScaledLength(a - c)));
                double triScale = Math.Max(1e-12 * ctx.DiagWork, maxEdge);
                if (ExactPredicates.Orient3d(a, b, c, a - triScale * nUnit) >= 0)
                    return false;
            }
            return true;
        }

        // Exact Orient2d greedy ear-clipping for a simple CCW 2D polygon: preserves all nb locked boundary
        // edges with zero Steiner points and prefers ears with larger 3D quality (area / perimeter^2).
        static bool TryEarClipSimplePolygon(Vector2d[] p2, Vector3d[] pos3, out List<Index3i> tris)
        {
            int n = p2.Length;
            tris = new List<Index3i>(Math.Max(0, n - 2));
            if (n < 3)
                return false;
            if (n == 3) {
                tris.Add(new Index3i(0, 1, 2));
                return true;
            }

            var poly = new List<int>(n);
            for (int i = 0; i < n; ++i)
                poly.Add(i);

            while (poly.Count > 3) {
                int m = poly.Count;
                int bestIdx = -1;
                double bestScore = -1.0;

                for (int i = 0; i < m; ++i) {
                    int ia = poly[(i + m - 1) % m];
                    int ib = poly[i];
                    int ic = poly[(i + 1) % m];
                    Vector2d a = p2[ia], b = p2[ib], c = p2[ic];
                    if (ExactPredicates.Orient2d(a, b, c) <= 0)
                        continue;

                    bool empty = true;
                    for (int j = 0; j < m; ++j) {
                        int iv = poly[j];
                        if (iv == ia || iv == ib || iv == ic)
                            continue;
                        Vector2d q = p2[iv];
                        if (ExactPredicates.Orient2d(a, b, q) >= 0 &&
                            ExactPredicates.Orient2d(b, c, q) >= 0 &&
                            ExactPredicates.Orient2d(c, a, q) >= 0) {
                            empty = false;
                            break;
                        }
                    }
                    if (!empty)
                        continue;

                    Vector3d pa = pos3[ia], pb = pos3[ib], pc = pos3[ic];
                    double area2 = ScaledLength((pb - pa).Cross(pc - pa));
                    double perim = ScaledLength(pb - pa) + ScaledLength(pc - pb) + ScaledLength(pa - pc);
                    double score = perim > 0.0 ? area2 / (perim * perim) : 0.0;
                    if (score > bestScore) {
                        bestScore = score;
                        bestIdx = i;
                    }
                }

                if (bestIdx < 0)
                    return false;

                int ba = poly[(bestIdx + m - 1) % m];
                int bb = poly[bestIdx];
                int bc = poly[(bestIdx + 1) % m];
                tris.Add(new Index3i(ba, bb, bc));
                poly.RemoveAt(bestIdx);
            }

            if (ExactPredicates.Orient2d(p2[poly[0]], p2[poly[1]], p2[poly[2]]) <= 0)
                return false;
            tris.Add(new Index3i(poly[0], poly[1], poly[2]));
            return true;
        }

        static bool TryComputeSharedExponentStarNormal(
            DMesh3 input,
            Vector3d[] wPos,
            VertexStar star,
            out Vector3d normal)
        {
            normal = Vector3d.Zero;
            int m = star.OrderedTris.Length;
            if (m == 0)
                return false;
            var raws = new Vector3d[m];
            double maxComp = 0.0;
            for (int i = 0; i < m; ++i) {
                Index3i tv = input.GetTriangle(star.OrderedTris[i]);
                Vector3d cr = (wPos[tv.b] - wPos[tv.a]).Cross(wPos[tv.c] - wPos[tv.a]);
                raws[i] = cr;
                maxComp = Math.Max(maxComp, MaxAbsComponent(cr));
            }
            if (!(maxComp > 0.0) || !MathUtil.IsFinite(maxComp))
                return false;
            int e = Pow2Exp(maxComp);
            Vector3d sum = Vector3d.Zero;
            for (int i = 0; i < m; ++i)
                sum += ScaleVec(raws[i], -e);
            return TryNormalizeScaled(sum, out normal, out _);
        }

        internal static bool ValidateTrimmedFaceLoopAreas(IReadOnlyList<double> ringAreas, int faceId, out string reason)
        {
            reason = "";
            if (ringAreas.Count == 0) {
                reason = "Trimmed planar face " + faceId + " has no boundary loops.";
                return false;
            }
            bool hasOuter = false;
            for (int i = 0; i < ringAreas.Count; ++i) {
                double a = ringAreas[i];
                if (!MathUtil.IsFinite(a) || a == 0.0) {
                    reason = "Trimmed planar face " + faceId + " loop has zero or non-finite area.";
                    return false;
                }
                if (a > 0.0)
                    hasOuter = true;
            }
            if (ringAreas.Count == 1 && ringAreas[0] <= 0.0) {
                reason = "Trimmed planar face " + faceId + " single loop is inverted (area <= 0).";
                return false;
            }
            if (!hasOuter) {
                reason = "Trimmed planar face " + faceId + " has no outer CCW loop (all loops inverted).";
                return false;
            }
            return true;
        }

        MeshEdgeBevelStatus EmitTrimmedCoplanarFace(
            BuildContext ctx,
            CoplanarFace face,
            MeshEdgeBevelOptions options,
            int origGroupId,
            out string reason,
            out bool retryWithBackoff)
        {
            reason = "";
            retryWithBackoff = false;

            var ringsVids = new List<int[]>(face.BoundaryLoops.Count);
            var rings2D = new List<Vector2d[]>(face.BoundaryLoops.Count);
            var ringsArea = new List<double>(face.BoundaryLoops.Count);

            for (int li = 0; li < face.BoundaryLoops.Count; ++li) {
                var loop = face.BoundaryLoops[li];
                var rVids = new List<int>(loop.Count + 4);
                for (int i = 0; i < loop.Count; ++i) {
                    var he = loop[i];
                    var nextHe = loop[(i + 1) % loop.Count];
                    var key = new CornerKey(he.EndV, he.EdgeId, nextHe.EdgeId);
                    if (ctx.CornerMap.TryGetValue(key, out int[]? rep) && rep != null) {
                        for (int ri = 0; ri < rep.Length; ++ri)
                            AppendUniqueConsecutive(rVids, rep[ri]);
                    } else {
                        AppendUniqueConsecutive(rVids, ctx.GetOrCreateOrigVertex(he.EndV));
                    }
                }
                if (rVids.Count > 1 && rVids[rVids.Count - 1] == rVids[0])
                    rVids.RemoveAt(rVids.Count - 1);
                if (rVids.Count < 3) {
                    reason = "Trimmed planar face " + face.Id + " loop collapsed below 3 vertices.";
                    retryWithBackoff = true;
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }

                var r2 = new Vector2d[rVids.Count];
                for (int i = 0; i < rVids.Count; ++i)
                    r2[i] = face.Project(ctx.WorkVerts[rVids[i]]);

                double area2 = SignedArea2(r2);
                if (!MathUtil.IsFinite(area2) || area2 == 0.0) {
                    reason = "Trimmed planar face " + face.Id + " loop has zero or non-finite area.";
                    retryWithBackoff = true;
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }

                ringsVids.Add(rVids.ToArray());
                rings2D.Add(r2);
                ringsArea.Add(area2);
            }

            if (!ValidateTrimmedFaceLoopAreas(ringsArea, face.Id, out reason)) {
                retryWithBackoff = true;
                return MeshEdgeBevelStatus.RefusedGeometryTooThin;
            }

            // Fast path for single triangle or convex quad (no holes).
            if (ringsVids.Count == 1) {
                int[] rv = ringsVids[0];
                Vector2d[] r2 = rings2D[0];
                if (rv.Length == 3) {
                    if (ExactPredicates.Orient2d(r2[0], r2[1], r2[2]) <= 0) {
                        reason = "Trimmed triangle face " + face.Id + " inverted.";
                        retryWithBackoff = true;
                        return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                    }
                    int gid = ResolveFaceGroup(ctx, face, options, origGroupId, rv[0], rv[1], rv[2]);
                    return AppendTriangleChecked(ctx.OutMesh, new Index3i(rv[0], rv[1], rv[2]), gid, out reason);
                }
                if (rv.Length == 4 &&
                    ExactPredicates.Orient2d(r2[0], r2[1], r2[2]) > 0 &&
                    ExactPredicates.Orient2d(r2[1], r2[2], r2[3]) > 0 &&
                    ExactPredicates.Orient2d(r2[2], r2[3], r2[0]) > 0 &&
                    ExactPredicates.Orient2d(r2[3], r2[0], r2[1]) > 0) {
                    int gid0 = ResolveFaceGroup(ctx, face, options, origGroupId, rv[0], rv[1], rv[2]);
                    var st = AppendTriangleChecked(ctx.OutMesh, new Index3i(rv[0], rv[1], rv[2]), gid0, out reason);
                    if (st != MeshEdgeBevelStatus.Success)
                        return st;
                    int gid1 = ResolveFaceGroup(ctx, face, options, origGroupId, rv[0], rv[2], rv[3]);
                    return AppendTriangleChecked(ctx.OutMesh, new Index3i(rv[0], rv[2], rv[3]), gid1, out reason);
                }
            }

            // General locked-boundary ConstrainedDelaunayMesh2 for polygons with 5+ vertices, concavities, or holes.
            var input2 = new ConstrainedMesh2Input();
            var idxToOut = new List<int>();
            var outToInput = new Dictionary<int, int>();

            for (int li = 0; li < ringsVids.Count; ++li) {
                int[] rv = ringsVids[li];
                Vector2d[] r2 = rings2D[li];
                bool isHole = ringsArea[li] < 0.0;
                var ringIdx = new int[rv.Length];
                for (int i = 0; i < rv.Length; ++i) {
                    if (!outToInput.TryGetValue(rv[i], out int ptIdx)) {
                        ptIdx = input2.Points.Count;
                        input2.Points.Add(r2[i]);
                        idxToOut.Add(rv[i]);
                        outToInput[rv[i]] = ptIdx;
                    }
                    ringIdx[i] = ptIdx;
                }
                input2.Rings.Add(new Mesh2Ring(ringIdx, hole: isHole, marker: 0, locked: true));
            }

            if (!ChargeWork(16 + input2.Points.Count)) {
                reason = "Work budget exceeded (MaxWorkUnits).";
                return MeshEdgeBevelStatus.NotClean;
            }

            var res = new ConstrainedDelaunayMesh2().Compute(input2, cancelToken);
            if (cancelToken.IsCancellationRequested) {
                reason = "Cancelled during coplanar face triangulation.";
                return MeshEdgeBevelStatus.Cancelled;
            }
            if (res.Status != Triangulation2Status.Success || res.Mesh == null) {
                reason = "Trimmed planar face " + face.Id + " triangulation failed.";
                retryWithBackoff = true;
                return MeshEdgeBevelStatus.RefusedGeometryTooThin;
            }

            ConstrainedMesh2 cm = res.Mesh;
            if (cm.Vertices.Count != input2.Points.Count) {
                reason = "Trimmed planar face " + face.Id + " had crossing or split boundary edges.";
                retryWithBackoff = true;
                return MeshEdgeBevelStatus.RefusedGeometryTooThin;
            }
            var seenMapped = new HashSet<int>();
            var cmToOut = new int[cm.Vertices.Count];
            for (int i = 0; i < input2.Points.Count; ++i) {
                int mv = cm.InputToVertex[i];
                if (mv < 0 || mv >= cm.Vertices.Count || !seenMapped.Add(mv)) {
                    reason = "Trimmed planar face " + face.Id + " merged boundary vertices.";
                    retryWithBackoff = true;
                    return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                }
                cmToOut[mv] = idxToOut[i];
            }

            // Confirm every locked ring edge survived unsplit.
            var triEdges = new HashSet<long>(EdgeKeyComparer.Instance);
            for (int ti = 0; ti < cm.Triangles.Count; ++ti) {
                Index3i t = cm.Triangles[ti];
                triEdges.Add(EdgeKey(t.a, t.b));
                triEdges.Add(EdgeKey(t.b, t.c));
                triEdges.Add(EdgeKey(t.c, t.a));
            }
            for (int li = 0; li < input2.Rings.Count; ++li) {
                int[] ring = input2.Rings[li].Vertices;
                for (int i = 0; i < ring.Length; ++i) {
                    int a = cm.InputToVertex[ring[i]];
                    int b = cm.InputToVertex[ring[(i + 1) % ring.Length]];
                    if (!triEdges.Contains(EdgeKey(a, b))) {
                        reason = "Trimmed planar face " + face.Id + " lost a locked boundary edge.";
                        retryWithBackoff = true;
                        return MeshEdgeBevelStatus.RefusedGeometryTooThin;
                    }
                }
            }

            for (int ti = 0; ti < cm.Triangles.Count; ++ti) {
                Index3i t = cm.Triangles[ti];
                int v0 = cmToOut[t.a];
                int v1 = cmToOut[t.b];
                int v2 = cmToOut[t.c];
                int gid = ResolveFaceGroup(ctx, face, options, origGroupId, v0, v1, v2);
                var st = AppendTriangleChecked(ctx.OutMesh, new Index3i(v0, v1, v2), gid, out reason);
                if (st != MeshEdgeBevelStatus.Success)
                    return st;
            }
            return MeshEdgeBevelStatus.Success;
        }

        static int ResolveFaceGroup(BuildContext ctx, CoplanarFace face, MeshEdgeBevelOptions options, int origGroupId, int v0, int v1, int v2)
        {
            if (!options.PreserveOriginalGroups)
                return origGroupId;
            if (!face.HasMixedGroups)
                return ctx.Input.HasTriangleGroups ? face.PrimaryGroup : 0;

            Vector3d cent = (ctx.WorkVerts[v0] + ctx.WorkVerts[v1] + ctx.WorkVerts[v2]) / 3.0;
            Vector2d q = face.Project(cent);
            var tris2D = face.EnsureTriCache2D(ctx.Input, ctx.InputWorkPos);
            for (int ti = 0; ti < tris2D.Length; ++ti) {
                ref readonly CachedTri2D ct = ref tris2D[ti];
                if (q.x < ct.MinX || q.x > ct.MaxX || q.y < ct.MinY || q.y > ct.MaxY)
                    continue;
                if (ExactPredicates.Orient2d(ct.A, ct.B, q) >= 0 &&
                    ExactPredicates.Orient2d(ct.B, ct.C, q) >= 0 &&
                    ExactPredicates.Orient2d(ct.C, ct.A, q) >= 0)
                    return ctx.Input.GetTriangleGroup(ct.Tid);
            }
            return face.PrimaryGroup;
        }

        static void ComputeOutputVertexNormals(BuildContext ctx)
        {
            DMesh3 outMesh = ctx.OutMesh;
            outMesh.EnableVertexNormals(Vector3f.AxisY);
            var accum = new Vector3d[outMesh.MaxVertexID];

            foreach (int tid in outMesh.TriangleIndices()) {
                Index3i tv = outMesh.GetTriangle(tid);
                Vector3d a = ctx.WorkVerts[tv.a];
                Vector3d b = ctx.WorkVerts[tv.b];
                Vector3d c = ctx.WorkVerts[tv.c];
                if (!TryUnitCrossScaled(b - a, c - a, out Vector3d n))
                    continue;
                double wA = VertexAngleRad(b - a, c - a);
                double wB = VertexAngleRad(c - b, a - b);
                double wC = VertexAngleRad(a - c, b - c);
                accum[tv.a] += wA * n;
                accum[tv.b] += wB * n;
                accum[tv.c] += wC * n;
            }

            foreach (int vid in outMesh.VertexIndices()) {
                Vector3d n;
                if (ctx.ExactNormalSum.TryGetValue(vid, out Vector3d exact) && TryNormalizeScaled(exact, out Vector3d nExact, out _)) {
                    n = nExact;
                } else if (!TryNormalizeScaled(accum[vid], out n, out _)) {
                    n = Vector3d.AxisY;
                }
                if (n.IsFinite)
                    outMesh.SetVertexNormal(vid, new Vector3f((float)n.x, (float)n.y, (float)n.z));
            }
        }

        static double VertexAngleRad(Vector3d u, Vector3d v)
        {
            if (!TryNormalizeScaled(u, out Vector3d uu, out _) || !TryNormalizeScaled(v, out Vector3d vv, out _))
                return 0.0;
            return CoreMath.Atan2(ScaledLength(uu.Cross(vv)), uu.Dot(vv));
        }

        static double SumSectorAngle(Vector3d[] wPos, DMesh3 input, int vid, VertexSector sec)
        {
            double sum = 0.0;
            for (int i = 0; i < sec.Tris.Length; ++i) {
                Index3i tv = input.GetTriangle(sec.Tris[i]);
                int a, b;
                if (tv.a == vid) { a = tv.b; b = tv.c; }
                else if (tv.b == vid) { a = tv.c; b = tv.a; }
                else { a = tv.a; b = tv.b; }
                sum += VertexAngleRad(wPos[a] - wPos[vid], wPos[b] - wPos[vid]);
            }
            return sum;
        }

        static void AppendUniqueConsecutive(List<int> list, int vid)
        {
            if (list.Count == 0 || list[list.Count - 1] != vid)
                list.Add(vid);
        }

        static bool TryBarycentric2D(Vector2d a, Vector2d b, Vector2d c, Vector2d p, out double u, out double v, out double w)
        {
            double v0x = b.x - a.x, v0y = b.y - a.y;
            double v1x = c.x - a.x, v1y = c.y - a.y;
            double v2x = p.x - a.x, v2y = p.y - a.y;
            double denom = v0x * v1y - v1x * v0y;
            if (Math.Abs(denom) <= 0.0 || !MathUtil.IsFinite(denom)) {
                u = 1.0; v = 0.0; w = 0.0;
                return false;
            }
            v = (v2x * v1y - v1x * v2y) / denom;
            w = (v0x * v2y - v2x * v0y) / denom;
            u = 1.0 - v - w;
            return MathUtil.IsFinite(u) && MathUtil.IsFinite(v) && MathUtil.IsFinite(w);
        }

        static double Clamp01(double x)
        {
            if (x < 0.0) return 0.0;
            if (x > 1.0) return 1.0;
            return x;
        }
    }
}
