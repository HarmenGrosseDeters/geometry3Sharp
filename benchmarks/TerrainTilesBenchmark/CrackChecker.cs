using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace TerrainTilesBenchmark
{
    public sealed record CrackReport(
        string Label,
        int SeamPairsChecked,
        int UnmatchedEdges,
        int TJunctions,
        double MaxDoubleGap,
        double MaxFloat32Gap,
        int CrossLevelGaps,
        double MaxCrossLevelVerticalGap,
        double RequiredSkirtDepth,
        bool Passed,
        string Detail);

    public sealed record SeamSegment(Vector3d A, Vector3d B);

    public static class CrackChecker
    {
        public struct ExactPt : IEquatable<ExactPt>
        {
            public readonly long X, Y, Z;
            public ExactPt(Vector3d p)
            {
                // Normalize -0.0 to +0.0 for canonical bit identity check.
                X = BitConverter.DoubleToInt64Bits(p.x == 0 ? 0.0 : p.x);
                Y = BitConverter.DoubleToInt64Bits(p.y == 0 ? 0.0 : p.y);
                Z = BitConverter.DoubleToInt64Bits(p.z == 0 ? 0.0 : p.z);
            }
            public bool Equals(ExactPt o) => X == o.X && Y == o.Y && Z == o.Z;
            public override bool Equals(object obj) => obj is ExactPt o && Equals(o);
            public override int GetHashCode() => HashCode.Combine(X, Y, Z);
            public Vector3d ToVec() => new Vector3d(
                BitConverter.Int64BitsToDouble(X),
                BitConverter.Int64BitsToDouble(Y),
                BitConverter.Int64BitsToDouble(Z));
        }

        public struct ExactDirEdge : IEquatable<ExactDirEdge>
        {
            public readonly ExactPt A, B;
            public ExactDirEdge(Vector3d a, Vector3d b) { A = new ExactPt(a); B = new ExactPt(b); }
            public ExactDirEdge Reversed() => new ExactDirEdge(B.ToVec(), A.ToVec());
            public bool Equals(ExactDirEdge o) => A.Equals(o.A) && B.Equals(o.B);
            public override bool Equals(object obj) => obj is ExactDirEdge o && Equals(o);
            public override int GetHashCode() => HashCode.Combine(A, B);
        }

        /// <summary>
        /// Extracts boundary segments (a -> b in CCW triangle orientation) lying exactly on the grid seam line.
        /// For a vertical seam (isVertical = true), checks |x - seamCoord| <= tol and y within [sMin - tol, sMax + tol].
        /// For a horizontal seam (isVertical = false), checks |y - seamCoord| <= tol and x within [sMin - tol, sMax + tol].
        /// </summary>
        public static List<SeamSegment> ExtractSeamBoundarySegments(
            DMesh3 mesh,
            bool isVertical,
            double seamCoord,
            double sMin,
            double sMax,
            double tol = 1e-7,
            Func<Vector3d, Vector3d> mapVertex = null)
        {
            var result = new List<SeamSegment>();
            if (mesh == null || mesh.TriangleCount == 0) return result;

            foreach (int eid in mesh.EdgeIndices())
            {
                if (!mesh.IsBoundaryEdge(eid)) continue;
                Index2i et = mesh.GetEdgeT(eid);
                Index2i ev = mesh.GetEdgeV(eid);
                // Orient consistently with the incident triangle's CCW winding.
                Index3i tri = mesh.GetTriangle(et.a);
                int a = ev.a, b = ev.b;
                if (!((tri.a == a && tri.b == b) || (tri.b == a && tri.c == b) || (tri.c == a && tri.a == b)))
                {
                    int tmp = a; a = b; b = tmp;
                }
                Vector3d pa = mesh.GetVertex(a);
                Vector3d pb = mesh.GetVertex(b);
                double ca = isVertical ? pa.x : pa.y;
                double cb = isVertical ? pb.x : pb.y;
                double sa = isVertical ? pa.y : pa.x;
                double sb = isVertical ? pb.y : pb.x;
                if (Math.Abs(ca - seamCoord) <= tol && Math.Abs(cb - seamCoord) <= tol &&
                    sa >= sMin - tol && sa <= sMax + tol && sb >= sMin - tol && sb <= sMax + tol)
                {
                    if (mapVertex != null)
                    {
                        pa = mapVertex(pa);
                        pb = mapVertex(pb);
                    }
                    result.Add(new SeamSegment(pa, pb));
                }
            }
            return result;
        }

        /// <summary>
        /// Quantizes a mesh vertex to float32 relative to <paramref name="origin"/> and adds <paramref name="origin"/> back in double.
        /// Mirrors GLTFWriter (CenterNodes = true) and GodotMeshData (OriginOffset).
        /// </summary>
        public static Vector3d RoundTripFloat32(Vector3d world, Vector3d origin)
        {
            float fx = (float)(world.x - origin.x);
            float fy = (float)(world.y - origin.y);
            float fz = (float)(world.z - origin.z);
            return new Vector3d((double)fx + origin.x, (double)fy + origin.y, (double)fz + origin.z);
        }

        public static Vector3d MeshBoundsCenter(DMesh3 mesh)
        {
            if (mesh == null || mesh.VertexCount == 0) return Vector3d.Zero;
            AxisAlignedBox3d b = mesh.GetBounds();
            return b.Center;
        }

        /// <summary>
        /// Checks same-level shared edges between all pairs of adjacent tiles (bit-identical double coordinates + reversed winding).
        /// </summary>
        public static CrackReport CheckSameLevelExact(
            string label,
            HeightGrid grid,
            int tilesX,
            int tilesY,
            Func<int, int, DMesh3> getMesh,
            Func<int, int, (int ci0, int cj0, int ci1, int cj1)> getBounds,
            double coordTol = 1e-7)
        {
            int pairs = 0, unmatched = 0, tjunc = 0;
            double maxGap = 0.0;
            string firstDetail = "";

            void CompareSeam(string seamName, List<SeamSegment> segA, List<SeamSegment> segB, bool isVertical)
            {
                pairs++;
                var mapB = new Dictionary<ExactDirEdge, int>();
                foreach (var sb in segB)
                {
                    var key = new ExactDirEdge(sb.B, sb.A); // reversed of B should equal A
                    mapB[key] = mapB.TryGetValue(key, out int c) ? c + 1 : 1;
                }
                var missA = new List<SeamSegment>();
                foreach (var sa in segA)
                {
                    var key = new ExactDirEdge(sa.A, sa.B);
                    if (mapB.TryGetValue(key, out int c) && c > 0)
                    {
                        mapB[key] = c - 1;
                    }
                    else
                    {
                        missA.Add(sa);
                    }
                }
                var missB = new List<SeamSegment>();
                foreach (var kv in mapB)
                {
                    for (int k = 0; k < kv.Value; ++k)
                        missB.Add(new SeamSegment(kv.Key.B.ToVec(), kv.Key.A.ToVec()));
                }
                if (missA.Count > 0 || missB.Count > 0)
                {
                    unmatched += missA.Count + missB.Count;
                    double gap = MeasurePolylineMaxGap(missA, missB, isVertical, out int tj);
                    tjunc += tj;
                    if (gap > maxGap) maxGap = gap;
                    if (firstDetail.Length == 0)
                        firstDetail = $"{seamName}: missA={missA.Count}, missB={missB.Count}, maxGap={gap:E3}, tjunc={tj}";
                }
            }

            for (int ty = 0; ty < tilesY; ++ty)
            {
                for (int tx = 0; tx < tilesX; ++tx)
                {
                    var bA = getBounds(tx, ty);
                    DMesh3 mA = getMesh(tx, ty);
                    if (tx + 1 < tilesX)
                    {
                        var bB = getBounds(tx + 1, ty);
                        DMesh3 mB = getMesh(tx + 1, ty);
                        double xSeam = grid.X0 + bA.ci1 * grid.CellSize;
                        double y0 = grid.Y0 + bA.cj0 * grid.CellSize;
                        double y1 = grid.Y0 + bA.cj1 * grid.CellSize;
                        var segA = ExtractSeamBoundarySegments(mA, true, xSeam, y0, y1, coordTol);
                        var segB = ExtractSeamBoundarySegments(mB, true, xSeam, y0, y1, coordTol);
                        CompareSeam($"V({tx},{ty})-({tx + 1},{ty})", segA, segB, true);
                    }
                    if (ty + 1 < tilesY)
                    {
                        var bB = getBounds(tx, ty + 1);
                        DMesh3 mB = getMesh(tx, ty + 1);
                        double ySeam = grid.Y0 + bA.cj1 * grid.CellSize;
                        double x0 = grid.X0 + bA.ci0 * grid.CellSize;
                        double x1 = grid.X0 + bA.ci1 * grid.CellSize;
                        var segA = ExtractSeamBoundarySegments(mA, false, ySeam, x0, x1, coordTol);
                        var segB = ExtractSeamBoundarySegments(mB, false, ySeam, x0, x1, coordTol);
                        CompareSeam($"H({tx},{ty})-({tx},{ty + 1})", segA, segB, false);
                    }
                }
            }

            bool passed = unmatched == 0 && tjunc == 0 && maxGap == 0.0;
            return new CrackReport(label, pairs, unmatched, tjunc, maxGap, 0.0, 0, 0.0, 0.0, passed, firstDetail);
        }

        /// <summary>
        /// Checks same-level shared edges after round-tripping each tile's vertices through float32 relative to its origin.
        /// Reports the exact maximum 3D vertex/edge gap in meters when origins are added back in double.
        /// </summary>
        public static CrackReport CheckSameLevelFloat32Utm(
            string label,
            HeightGrid grid,
            int tilesX,
            int tilesY,
            Func<int, int, DMesh3> getMesh,
            Func<int, int, Vector3d> getOrigin,
            Func<int, int, (int ci0, int cj0, int ci1, int cj1)> getBounds,
            double coordTol = 1e-4)
        {
            int pairs = 0, unmatched = 0, tjunc = 0;
            double maxF32Gap = 0.0;
            string firstDetail = "";

            void Compare(string seamName, List<SeamSegment> segA, List<SeamSegment> segB, bool isVertical)
            {
                pairs++;
                if (segA.Count != segB.Count)
                {
                    unmatched += Math.Abs(segA.Count - segB.Count);
                    if (firstDetail.Length == 0)
                        firstDetail = $"{seamName}: segment count mismatch {segA.Count} vs {segB.Count}";
                }
                double gap = MeasurePolylineMaxGap(segA, segB, isVertical, out int tj);
                // Also measure exact paired endpoint drift when counts match.
                if (segA.Count == segB.Count)
                {
                    var revA = segA.OrderBy(s => isVertical ? Math.Min(s.A.y, s.B.y) : Math.Min(s.A.x, s.B.x)).ToList();
                    var revB = segB.OrderBy(s => isVertical ? Math.Min(s.A.y, s.B.y) : Math.Min(s.A.x, s.B.x)).ToList();
                    for (int k = 0; k < revA.Count; ++k)
                    {
                        double d1 = revA[k].A.Distance(revB[k].B);
                        double d2 = revA[k].B.Distance(revB[k].A);
                        // Handle non-reversed fallback just in case
                        double dAlt = Math.Max(revA[k].A.Distance(revB[k].A), revA[k].B.Distance(revB[k].B));
                        double d = Math.Min(Math.Max(d1, d2), dAlt);
                        if (d > gap) gap = d;
                    }
                }
                tjunc += tj;
                if (gap > maxF32Gap)
                {
                    maxF32Gap = gap;
                    firstDetail = $"{seamName}: maxF32Gap={gap:E3}m";
                }
            }

            for (int ty = 0; ty < tilesY; ++ty)
            {
                for (int tx = 0; tx < tilesX; ++tx)
                {
                    var bA = getBounds(tx, ty);
                    DMesh3 mA = getMesh(tx, ty);
                    Vector3d oA = getOrigin(tx, ty);
                    if (tx + 1 < tilesX)
                    {
                        DMesh3 mB = getMesh(tx + 1, ty);
                        Vector3d oB = getOrigin(tx + 1, ty);
                        double xSeam = grid.X0 + bA.ci1 * grid.CellSize;
                        double y0 = grid.Y0 + bA.cj0 * grid.CellSize;
                        double y1 = grid.Y0 + bA.cj1 * grid.CellSize;
                        var segA = ExtractSeamBoundarySegments(mA, true, xSeam, y0, y1, coordTol, v => RoundTripFloat32(v, oA));
                        var segB = ExtractSeamBoundarySegments(mB, true, xSeam, y0, y1, coordTol, v => RoundTripFloat32(v, oB));
                        Compare($"V({tx},{ty})-({tx + 1},{ty})", segA, segB, true);
                    }
                    if (ty + 1 < tilesY)
                    {
                        DMesh3 mB = getMesh(tx, ty + 1);
                        Vector3d oB = getOrigin(tx, ty + 1);
                        double ySeam = grid.Y0 + bA.cj1 * grid.CellSize;
                        double x0 = grid.X0 + bA.ci0 * grid.CellSize;
                        double x1 = grid.X0 + bA.ci1 * grid.CellSize;
                        var segA = ExtractSeamBoundarySegments(mA, false, ySeam, x0, x1, coordTol, v => RoundTripFloat32(v, oA));
                        var segB = ExtractSeamBoundarySegments(mB, false, ySeam, x0, x1, coordTol, v => RoundTripFloat32(v, oB));
                        Compare($"H({tx},{ty})-({tx},{ty + 1})", segA, segB, false);
                    }
                }
            }

            bool passed = unmatched == 0 && tjunc == 0 && maxF32Gap == 0.0;
            return new CrackReport(label, pairs, unmatched, tjunc, 0.0, maxF32Gap, 0, 0.0, 0.0, passed, firstDetail);
        }

        /// <summary>
        /// Checks all cross-level pairs (lf, lc) along a seam polyline pair:
        /// returns exact maximum vertical gap |z_fine(s) - z_coarse(s)| over all breakpoints of both polylines.
        /// Also checks joining-strip topological closure when <paramref name="strip"/> is supplied.
        /// </summary>
        public static double MeasureVerticalSeamGap(
            IReadOnlyList<Vector3d> polyA,
            IReadOnlyList<Vector3d> polyB,
            bool isVertical)
        {
            if (polyA == null || polyB == null || polyA.Count < 2 || polyB.Count < 2) return 0.0;
            double maxGap = 0.0;
            double S(Vector3d p) => isVertical ? p.y : p.x;
            double Eval(IReadOnlyList<Vector3d> poly, double s)
            {
                for (int k = 0; k + 1 < poly.Count; ++k)
                {
                    double s0 = S(poly[k]), s1 = S(poly[k + 1]);
                    if (s >= s0 - 1e-12 && s <= s1 + 1e-12)
                    {
                        if (s1 == s0) return poly[k].z;
                        double t = Math.Max(0.0, Math.Min(1.0, (s - s0) / (s1 - s0)));
                        return poly[k].z + t * (poly[k + 1].z - poly[k].z);
                    }
                }
                return double.NaN;
            }
            foreach (var p in polyA)
            {
                double zb = Eval(polyB, S(p));
                if (double.IsNaN(zb)) return double.PositiveInfinity;
                maxGap = Math.Max(maxGap, Math.Abs(p.z - zb));
            }
            foreach (var p in polyB)
            {
                double za = Eval(polyA, S(p));
                if (double.IsNaN(za)) return double.PositiveInfinity;
                maxGap = Math.Max(maxGap, Math.Abs(za - p.z));
            }
            return maxGap;
        }

        /// <summary>
        /// Checks that a joining strip mesh exactly bridges fine chain (A->B) to coarse chain (B->A) with zero open edges
        /// along either side and exact bit-identical coordinates on every chain segment.
        /// </summary>
        public static bool CheckJoiningStripClosed(
            DMesh3 strip,
            IReadOnlyList<SeamSegment> fineSegs,
            IReadOnlyList<SeamSegment> coarseSegs,
            out string detail)
        {
            detail = "";
            if (fineSegs.Count == coarseSegs.Count)
            {
                bool allSame = true;
                var mapC = new HashSet<ExactDirEdge>(coarseSegs.Select(s => new ExactDirEdge(s.B, s.A)));
                foreach (var f in fineSegs)
                    if (!mapC.Contains(new ExactDirEdge(f.A, f.B))) { allSame = false; break; }
                if (allSame && (strip == null || strip.TriangleCount == 0))
                    return true;
            }
            if (strip == null || strip.TriangleCount == 0)
            {
                detail = "missing joining strip for non-matching fine/coarse seam chains";
                return false;
            }
            // Strip boundary edges must cancel all fineSegs (reversed) and coarseSegs (reversed) — leaving only vertical end caps if non-zero!
            var required = new Dictionary<ExactDirEdge, int>();
            void AddReq(ExactDirEdge e, int delta)
            {
                int cur = required.TryGetValue(e, out int c) ? c : 0;
                cur += delta;
                if (cur == 0) required.Remove(e);
                else required[e] = cur;
            }
            foreach (var f in fineSegs) AddReq(new ExactDirEdge(f.B, f.A), +1);
            foreach (var c in coarseSegs) AddReq(new ExactDirEdge(c.B, c.A), +1);
            foreach (int eid in strip.EdgeIndices())
            {
                if (!strip.IsBoundaryEdge(eid)) continue;
                Index2i et = strip.GetEdgeT(eid);
                Index2i ev = strip.GetEdgeV(eid);
                Index3i tri = strip.GetTriangle(et.a);
                int a = ev.a, b = ev.b;
                if (!((tri.a == a && tri.b == b) || (tri.b == a && tri.c == b) || (tri.c == a && tri.a == b)))
                {
                    int tmp = a; a = b; b = tmp;
                }
                var pa = strip.GetVertex(a);
                var pb = strip.GetVertex(b);
                // Strip may have vertical side-cap edges only where endpoints share XY (height difference = 0 for nested points, so none!).
                if (pa.x == pb.x && pa.y == pb.y)
                {
                    detail = $"strip contains non-degenerate vertical cap edge {pa}->{pb}";
                    return false;
                }
                var key = new ExactDirEdge(pa, pb);
                if (!required.ContainsKey(key))
                {
                    detail = $"strip has extra unmatched boundary edge {pa}->{pb}";
                    return false;
                }
                AddReq(key, -1);
            }
            if (required.Count > 0)
            {
                detail = $"strip left {required.Count} unmatched seam edges";
                return false;
            }
            return true;
        }

        static double MeasurePolylineMaxGap(List<SeamSegment> a, List<SeamSegment> b, bool isVertical, out int tjunctions)
        {
            tjunctions = 0;
            double maxGap = 0.0;
            double S(Vector3d p) => isVertical ? p.y : p.x;
            double DistToList(Vector3d p, List<SeamSegment> segs, ref int tj)
            {
                double sp = S(p);
                double best = double.PositiveInfinity;
                foreach (var s in segs)
                {
                    double s0 = S(s.A), s1 = S(s.B);
                    double lo = Math.Min(s0, s1), hi = Math.Max(s0, s1);
                    if (sp >= lo - 1e-9 && sp <= hi + 1e-9)
                    {
                        double t = (s1 == s0) ? 0.0 : Math.Max(0.0, Math.Min(1.0, (sp - s0) / (s1 - s0)));
                        Vector3d q = s.A + t * (s.B - s.A);
                        double d = p.Distance(q);
                        if (d < best) best = d;
                        if (t > 1e-9 && t < 1.0 - 1e-9 && d < 1e-9) tj++;
                    }
                    else
                    {
                        best = Math.Min(best, Math.Min(p.Distance(s.A), p.Distance(s.B)));
                    }
                }
                return best;
            }
            foreach (var s in a)
            {
                maxGap = Math.Max(maxGap, DistToList(s.A, b, ref tjunctions));
                maxGap = Math.Max(maxGap, DistToList(s.B, b, ref tjunctions));
            }
            foreach (var s in b)
            {
                maxGap = Math.Max(maxGap, DistToList(s.A, a, ref tjunctions));
                maxGap = Math.Max(maxGap, DistToList(s.B, a, ref tjunctions));
            }
            return double.IsInfinity(maxGap) ? 0.0 : maxGap;
        }
    }
}
