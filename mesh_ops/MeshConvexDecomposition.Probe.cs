// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class MeshConvexDecomposition
    {
        // One planar cut opening tracked on a Tier-1 uncapped probe piece.
        // Boundary segments (A -> B) are oriented so the opening interior lies on their LEFT when viewed from +Normal.
        internal sealed class CutOpening
        {
            public readonly Vector3d Normal;
            public readonly double Offset;
            public readonly Vector3d BasisU, BasisV;
            public readonly List<(Vector3d A, Vector3d B)> Segments;

            public CutOpening(Vector3d normal, double offset, List<(Vector3d A, Vector3d B)> segments)
            {
                Normal = normal;
                Offset = offset;
                BuildOrthonormalBasis(normal, out BasisU, out BasisV);
                Segments = segments;
            }

            public double SignedArea2D()
            {
                double sum = 0.0;
                Vector3d p0 = Offset * Normal;
                for (int i = 0; i < Segments.Count; ++i) {
                    Vector3d a = Segments[i].A - p0;
                    Vector3d b = Segments[i].B - p0;
                    sum += a.Cross(b).Dot(Normal);
                }
                return 0.5 * sum;
            }

            // Distance from a 3D point q to the planar opening polygon K (or its boundary edges if outside K). A result at or below
            // <enough> can be any distance that is at or below it: the caller only asks whether the point is that near.
            public double DistanceToPoint(Vector3d q, double enough = -1.0)
            {
                if (Segments.Count == 0)
                    return double.PositiveInfinity;
                double signedDist = q.Dot(Normal) - Offset;
                Vector3d proj = q - signedDist * Normal;
                double qu = proj.Dot(BasisU);
                double qv = proj.Dot(BasisV);

                // Even-odd / winding ray cast along +U in (BasisU, BasisV)
                int winding = 0;
                for (int i = 0; i < Segments.Count; ++i) {
                    Vector3d a = Segments[i].A;
                    Vector3d b = Segments[i].B;
                    double au = a.Dot(BasisU), av = a.Dot(BasisV);
                    double bu = b.Dot(BasisU), bv = b.Dot(BasisV);

                    if (av <= qv) {
                        if (bv > qv && ((bu - au) * (qv - av) - (qu - au) * (bv - av)) > 0.0)
                            winding++;
                    } else {
                        if (bv <= qv && ((bu - au) * (qv - av) - (qu - au) * (bv - av)) < 0.0)
                            winding--;
                    }
                }

                if (winding != 0)
                    return Math.Abs(signedDist);

                // (the edges only for a point outside the polygon: most hull samples over an opening are inside it)
                double minSegDistSq = double.PositiveInfinity;
                for (int i = 0; i < Segments.Count; ++i) {
                    double dSq = PointToSegmentDistSq(q, Segments[i].A, Segments[i].B);
                    if (dSq < minSegDistSq) {
                        minSegDistSq = dSq;
                        if (Math.Sqrt(dSq) <= enough)
                            break;
                    }
                }
                return Math.Sqrt(minSegDistSq);
            }
        }

        internal sealed class ProbePiece
        {
            public readonly List<Vector3d> Vertices;
            public readonly List<Index3i> Tris;
            public readonly List<CutOpening> Openings;
            public readonly AxisAlignedBox3d Bounds;
            public readonly double Volume;
            public readonly double[] TriAreas;
            public readonly double SurfaceArea;
            // Hull volume minus piece volume, set by ComputeProbeConcavity.
            public double ExcessVolume;
            public double HullArea;

            // What the search of one piece already computed: the parts of this piece per plane (null: the plane does not split it) and
            // the concavity of this piece without direction 2. The rollouts and the tree evaluate the same planes many times.
            Dictionary<CuttingPlane, List<ProbePiece>> splits;
            double searchConcavity = double.NaN, twoSidedConcavity = double.NaN, confirmedConcavity = double.NaN;

            // Both directions with the samples of the rollouts, and with all samples (that one above the cutoff a lower bound).
            // All calls of one search have the same arguments.
            public double TwoSidedConcavity(double volumeWeight, int sampleCount)
            {
                if (double.IsNaN(twoSidedConcavity))
                    twoSidedConcavity = ComputeProbeConcavity(this, volumeWeight, sampleCount, computeHb: true, computeDir2: true, hullOverride: Hull()).Concavity;
                return twoSidedConcavity;
            }

            public double ConfirmedConcavity(double volumeWeight, int sampleCount, double maxCutoff)
            {
                if (double.IsNaN(confirmedConcavity))
                    confirmedConcavity = ComputeProbeConcavity(this, volumeWeight, sampleCount, computeHb: true, computeDir2: true, hullOverride: Hull(), maxCutoff: maxCutoff).Concavity;
                return confirmedConcavity;
            }

            // (kept: most pieces that look solved in direction 1 are measured again in both)
            ConvexHull3 hull;
            ConvexHull3 Hull()
            {
                if (hull == null) {
                    hull = new ConvexHull3(Vertices) { BuildMesh = false, MergeCoplanarFaces = true };
                    hull.Compute();
                }
                return hull;
            }

            // (one thread at a time per piece)
            public List<ProbePiece> SplitCached(CuttingPlane cp)
            {
                if (splits == null)
                    splits = new Dictionary<CuttingPlane, List<ProbePiece>>();
                if (!splits.TryGetValue(cp, out List<ProbePiece> parts)) {
                    if (!SplitProbeMulti(this, cp.Normal, cp.Offset, out parts))
                        parts = null;
                    splits[cp] = parts;
                }
                return parts;
            }

            // Concavity from direction 1 and the volume; above the cutoff a lower bound. All calls of one search have the same weight and sample count.
            public double SearchConcavity(double volumeWeight, int sampleCount, double maxCutoff = double.PositiveInfinity)
            {
                if (!double.IsNaN(searchConcavity))
                    return searchConcavity;
                double c = ComputeProbeConcavity(this, volumeWeight, sampleCount, computeHb: true, computeDir2: false, hullOverride: Hull(), maxCutoff: maxCutoff).Concavity;
                if (c <= maxCutoff)
                    searchConcavity = c;
                return c;
            }

            public ProbePiece(List<Vector3d> vertices, List<Index3i> tris, List<CutOpening> openings)
            {
                Vertices = vertices;
                Tris = tris;
                Openings = openings;

                AxisAlignedBox3d b = AxisAlignedBox3d.Empty;
                for (int i = 0; i < vertices.Count; ++i)
                    b.Contain(vertices[i]);
                Bounds = b;

                var triAreas = new double[tris.Count];
                double area = 0.0;
                for (int i = 0; i < tris.Count; ++i) {
                    Index3i t = tris[i];
                    double a = 0.5 * (vertices[t.b] - vertices[t.a]).Cross(vertices[t.c] - vertices[t.a]).Length;
                    triAreas[i] = a;
                    area += a;
                }
                TriAreas = triAreas;
                SurfaceArea = area;
                Volume = ComputeUncappedVolume(vertices, tris, openings, b.Center);
            }

            public static ProbePiece FromDMesh(DMesh3 mesh)
            {
                int maxV = mesh.MaxVertexID;
                var map = new int[maxV];
                for (int i = 0; i < maxV; ++i) map[i] = -1;
                var verts = new List<Vector3d>(mesh.VertexCount);
                var tris = new List<Index3i>(mesh.TriangleCount);
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    int a = map[t.a];
                    if (a < 0) { a = verts.Count; map[t.a] = a; verts.Add(mesh.GetVertex(t.a)); }
                    int b = map[t.b];
                    if (b < 0) { b = verts.Count; map[t.b] = b; verts.Add(mesh.GetVertex(t.b)); }
                    int c = map[t.c];
                    if (c < 0) { c = verts.Count; map[t.c] = c; verts.Add(mesh.GetVertex(t.c)); }
                    tris.Add(new Index3i(a, b, c));
                }
                return new ProbePiece(verts, tris, new List<CutOpening>());
            }

            public DMesh3 ToSurfaceDMesh()
            {
                var m = DMesh3.WithoutNormals();
                for (int i = 0; i < Vertices.Count; ++i)
                    m.AppendVertex(Vertices[i]);
                for (int i = 0; i < Tris.Count; ++i) {
                    Index3i t = Tris[i];
                    m.AppendTriangle(t.a, t.b, t.c);
                }
                return m;
            }

            /// <summary>
            /// Build a deterministic, rotation- and 2^k-scale-invariant grid-clustered <see cref="ProbePiece"/>
            /// in the piece's canonical PCA frame <c>(a0, a1, a2)</c>. Vertices falling into the same grid cell
            /// are averaged in ascending vertex-id order and collapsed triangles are dropped, preserving 2-cycle
            /// closure for Tier-1 plane search while leaving exact cutting and certification on the original mesh.
            /// </summary>
            public static ProbePiece FromGridCluster(DMesh3 mesh, Vector3d a0, Vector3d a1, Vector3d a2, int gridN)
            {
                if (mesh == null || mesh.TriangleCount < 4)
                    return null;
                int n = Math.Max(8, Math.Min(gridN, 256));
                List<int> usedVids = UsedVertexIdsSorted(mesh);
                if (usedVids.Count < 4)
                    return null;

                double min0 = double.PositiveInfinity, max0 = double.NegativeInfinity;
                double min1 = double.PositiveInfinity, max1 = double.NegativeInfinity;
                double min2 = double.PositiveInfinity, max2 = double.NegativeInfinity;
                for (int i = 0; i < usedVids.Count; ++i) {
                    Vector3d v = mesh.GetVertex(usedVids[i]);
                    double p0 = v.Dot(a0), p1 = v.Dot(a1), p2 = v.Dot(a2);
                    if (p0 < min0) min0 = p0; if (p0 > max0) max0 = p0;
                    if (p1 < min1) min1 = p1; if (p1 > max1) max1 = p1;
                    if (p2 < min2) min2 = p2; if (p2 > max2) max2 = p2;
                }
                double maxSpan = Math.Max(max0 - min0, Math.Max(max1 - min1, max2 - min2));
                if (!(maxSpan > 0.0) || !IsFinite(maxSpan))
                    return null;

                double invH = n / maxSpan;
                int stride = n + 2;
                int maxVid = mesh.MaxVertexID;
                var vidToCell = new int[maxVid];
                for (int i = 0; i < maxVid; ++i) vidToCell[i] = -1;

                var cellToIdx = new Dictionary<int, int>();
                var sums = new List<Vector3d>();
                var counts = new List<int>();

                for (int i = 0; i < usedVids.Count; ++i) {
                    int vid = usedVids[i];
                    Vector3d v = mesh.GetVertex(vid);
                    int ix = Math.Max(0, Math.Min(n, (int)Math.Floor((v.Dot(a0) - min0) * invH)));
                    int iy = Math.Max(0, Math.Min(n, (int)Math.Floor((v.Dot(a1) - min1) * invH)));
                    int iz = Math.Max(0, Math.Min(n, (int)Math.Floor((v.Dot(a2) - min2) * invH)));
                    int key = (ix * stride + iy) * stride + iz;
                    if (!cellToIdx.TryGetValue(key, out int ci)) {
                        ci = sums.Count;
                        cellToIdx[key] = ci;
                        sums.Add(v);
                        counts.Add(1);
                    } else {
                        sums[ci] += v;
                        counts[ci]++;
                    }
                    vidToCell[vid] = ci;
                }

                var verts = new List<Vector3d>(sums.Count);
                for (int i = 0; i < sums.Count; ++i)
                    verts.Add(sums[i] / counts[i]);

                var tris = new List<Index3i>(mesh.TriangleCount / 4);
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    int ca = vidToCell[t.a], cb = vidToCell[t.b], cc = vidToCell[t.c];
                    if (ca < 0 || cb < 0 || cc < 0 || ca == cb || cb == cc || ca == cc)
                        continue;
                    tris.Add(new Index3i(ca, cb, cc));
                }
                if (tris.Count < 4)
                    return null;
                return new ProbePiece(verts, tris, new List<CutOpening>());
            }
        }

        /// <summary>
        /// Exact uncapped multi-plane volume identity (docs/internal/design/CONVEX_DECOMPOSITION.md §3.2):
        /// 6*Vol = Σ det(a-p0, b-p0, c-p0) + Σ 2*(n_j·(x_j-p0))*Area2D(∂K_j).
        /// </summary>
        internal static double ComputeUncappedVolume(
            IReadOnlyList<Vector3d> verts,
            IReadOnlyList<Index3i> tris,
            IReadOnlyList<CutOpening> openings,
            Vector3d anchor)
        {
            double v6 = 0.0;
            for (int i = 0; i < tris.Count; ++i) {
                Index3i t = tris[i];
                Vector3d a = verts[t.a] - anchor;
                Vector3d b = verts[t.b] - anchor;
                Vector3d c = verts[t.c] - anchor;
                v6 += a.Dot(b.Cross(c));
            }
            if (openings != null) {
                for (int j = 0; j < openings.Count; ++j) {
                    CutOpening op = openings[j];
                    if (op.Segments.Count == 0) continue;
                    double h = op.Offset - op.Normal.Dot(anchor);
                    v6 += 2.0 * h * op.SignedArea2D();
                }
            }
            return v6 / 6.0;
        }

        /// <summary>
        /// Tier-1 fast uncapped probe split: splits triangles along <c>normal · x = offset</c>,
        /// clips ancestor cut openings against the new plane, and collects new 1D boundary segments
        /// without triangulating any cap.
        /// </summary>
        internal static bool SplitProbe(
            ProbePiece piece, Vector3d normal, double offset,
            out ProbePiece neg, out ProbePiece pos)
        {
            neg = null;
            pos = null;
            int nV = piece.Vertices.Count;
            if (nV == 0 || piece.Tris.Count == 0)
                return false;

            double diag = Math.Max(piece.Bounds.DiagonalLength, 1e-30);
            double tol = 1e-12 * diag;
            var dist = new double[nV];
            var side = new sbyte[nV];
            bool anyNeg = false, anyPos = false;
            for (int i = 0; i < nV; ++i) {
                double d = piece.Vertices[i].Dot(normal) - offset;
                dist[i] = d;
                if (d < -tol) { side[i] = -1; anyNeg = true; }
                else if (d > tol) { side[i] = 1; anyPos = true; }
                else side[i] = 0;
            }
            if (!anyNeg || !anyPos)
                return false;

            var negVerts = new List<Vector3d>(nV);
            var posVerts = new List<Vector3d>(nV);
            var negMap = new int[nV];
            var posMap = new int[nV];
            for (int i = 0; i < nV; ++i) { negMap[i] = -1; posMap[i] = -1; }
            var negTris = new List<Index3i>(piece.Tris.Count);
            var posTris = new List<Index3i>(piece.Tris.Count);
            var edgeCutPos = new Dictionary<long, Vector3d>(EdgeKeyComparer.Instance);
            var edgeCutNegIdx = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            var edgeCutPosIdx = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            var negSegs = new List<(Vector3d A, Vector3d B)>();
            var posSegs = new List<(Vector3d A, Vector3d B)>();

            int NegOrig(int v)
            {
                int idx = negMap[v];
                if (idx < 0) { idx = negVerts.Count; negMap[v] = idx; negVerts.Add(piece.Vertices[v]); }
                return idx;
            }
            int PosOrig(int v)
            {
                int idx = posMap[v];
                if (idx < 0) { idx = posVerts.Count; posMap[v] = idx; posVerts.Add(piece.Vertices[v]); }
                return idx;
            }

            Vector3d GetCutPoint(int u, int v)
            {
                int a = u < v ? u : v;
                int b = u < v ? v : u;
                long key = MakeDirectedEdgeKey(a, b);
                if (edgeCutPos.TryGetValue(key, out Vector3d pt))
                    return pt;
                double da = dist[a], db = dist[b];
                double t = da / (da - db);
                if (t < 0.0) t = 0.0;
                else if (t > 1.0) t = 1.0;
                pt = piece.Vertices[a] + t * (piece.Vertices[b] - piece.Vertices[a]);
                edgeCutPos[key] = pt;
                return pt;
            }

            int NegCut(int u, int v)
            {
                int a = u < v ? u : v;
                int b = u < v ? v : u;
                long key = MakeDirectedEdgeKey(a, b);
                if (edgeCutNegIdx.TryGetValue(key, out int idx))
                    return idx;
                Vector3d pt = GetCutPoint(a, b);
                idx = negVerts.Count;
                negVerts.Add(pt);
                edgeCutNegIdx[key] = idx;
                return idx;
            }

            int PosCut(int u, int v)
            {
                int a = u < v ? u : v;
                int b = u < v ? v : u;
                long key = MakeDirectedEdgeKey(a, b);
                if (edgeCutPosIdx.TryGetValue(key, out int idx))
                    return idx;
                Vector3d pt = GetCutPoint(a, b);
                idx = posVerts.Count;
                posVerts.Add(pt);
                edgeCutPosIdx[key] = idx;
                return idx;
            }

            void EmitSide(bool toNeg, Vector3d pa, Vector3d pb, Vector3d pc, int ia, int ib, int ic, bool onA, bool onB, bool onC)
            {
                if (toNeg) {
                    negTris.Add(new Index3i(ia, ib, ic));
                    if (onA && onB) negSegs.Add((pb, pa));
                    if (onB && onC) negSegs.Add((pc, pb));
                    if (onC && onA) negSegs.Add((pa, pc));
                } else {
                    posTris.Add(new Index3i(ia, ib, ic));
                    if (onA && onB) posSegs.Add((pb, pa));
                    if (onB && onC) posSegs.Add((pc, pb));
                    if (onC && onA) posSegs.Add((pa, pc));
                }
            }

            for (int ti = 0; ti < piece.Tris.Count; ++ti) {
                Index3i t = piece.Tris[ti];
                sbyte sa = side[t.a], sb = side[t.b], sc = side[t.c];
                Vector3d va = piece.Vertices[t.a], vb = piece.Vertices[t.b], vc = piece.Vertices[t.c];

                if (sa == 0 && sb == 0 && sc == 0) {
                    double dot = (vb - va).Cross(vc - va).Dot(normal);
                    if (dot > 0.0)
                        EmitSide(true, va, vb, vc, NegOrig(t.a), NegOrig(t.b), NegOrig(t.c), true, true, true);
                    else if (dot < 0.0)
                        EmitSide(false, va, vb, vc, PosOrig(t.a), PosOrig(t.b), PosOrig(t.c), true, true, true);
                    continue;
                }
                if (sa <= 0 && sb <= 0 && sc <= 0) {
                    EmitSide(true, va, vb, vc, NegOrig(t.a), NegOrig(t.b), NegOrig(t.c), sa == 0, sb == 0, sc == 0);
                    continue;
                }
                if (sa >= 0 && sb >= 0 && sc >= 0) {
                    EmitSide(false, va, vb, vc, PosOrig(t.a), PosOrig(t.b), PosOrig(t.c), sa == 0, sb == 0, sc == 0);
                    continue;
                }

                int a = t.a, b = t.b, c = t.c;
                int zeros = (sa == 0 ? 1 : 0) + (sb == 0 ? 1 : 0) + (sc == 0 ? 1 : 0);
                if (zeros == 1) {
                    if (sb == 0) { a = t.b; b = t.c; c = t.a; sa = sb; sb = side[b]; sc = side[c]; }
                    else if (sc == 0) { a = t.c; b = t.a; c = t.b; sa = sc; sb = side[b]; sc = side[c]; }
                    Vector3d pa = piece.Vertices[a], pb = piece.Vertices[b], pc = piece.Vertices[c];
                    Vector3d pm = GetCutPoint(b, c);
                    if (sb < 0) EmitSide(true, pa, pb, pm, NegOrig(a), NegOrig(b), NegCut(b, c), true, false, true);
                    else EmitSide(false, pa, pb, pm, PosOrig(a), PosOrig(b), PosCut(b, c), true, false, true);
                    if (sc < 0) EmitSide(true, pa, pm, pc, NegOrig(a), NegCut(b, c), NegOrig(c), true, true, false);
                    else EmitSide(false, pa, pm, pc, PosOrig(a), PosCut(b, c), PosOrig(c), true, true, false);
                } else {
                    int negCount = (sa < 0 ? 1 : 0) + (sb < 0 ? 1 : 0) + (sc < 0 ? 1 : 0);
                    sbyte iso = negCount == 1 ? (sbyte)-1 : (sbyte)1;
                    if (sb == iso) { a = t.b; b = t.c; c = t.a; sa = sb; }
                    else if (sc == iso) { a = t.c; b = t.a; c = t.b; sa = sc; }
                    Vector3d pa = piece.Vertices[a], pb = piece.Vertices[b], pc = piece.Vertices[c];
                    Vector3d mab = GetCutPoint(a, b), mac = GetCutPoint(a, c);
                    if (iso < 0) {
                        EmitSide(true, pa, mab, mac, NegOrig(a), NegCut(a, b), NegCut(a, c), false, true, true);
                        EmitSide(false, mab, pb, pc, PosCut(a, b), PosOrig(b), PosOrig(c), true, false, false);
                        EmitSide(false, mab, pc, mac, PosCut(a, b), PosOrig(c), PosCut(a, c), true, false, true);
                    } else {
                        EmitSide(false, pa, mab, mac, PosOrig(a), PosCut(a, b), PosCut(a, c), false, true, true);
                        EmitSide(true, mab, pb, pc, NegCut(a, b), NegOrig(b), NegOrig(c), true, false, false);
                        EmitSide(true, mab, pc, mac, NegCut(a, b), NegOrig(c), NegCut(a, c), true, false, true);
                    }
                }
            }

            if (negTris.Count == 0 || posTris.Count == 0)
                return false;

            // Clip ancestor cut openings along the new plane and transfer induced chord segments onto the new cut plane.
            var negOpenings = new List<CutOpening>();
            var posOpenings = new List<CutOpening>();
            for (int oi = 0; oi < piece.Openings.Count; ++oi) {
                ClipOpening(piece.Openings[oi], normal, offset, tol,
                    out CutOpening negOp, out CutOpening posOp,
                    out List<(Vector3d A, Vector3d B)> newNegChords,
                    out List<(Vector3d A, Vector3d B)> newPosChords);
                if (negOp != null) negOpenings.Add(negOp);
                if (posOp != null) posOpenings.Add(posOp);
                if (newNegChords != null) negSegs.AddRange(newNegChords);
                if (newPosChords != null) posSegs.AddRange(newPosChords);
            }

            if (negSegs.Count > 0) negOpenings.Add(new CutOpening(normal, offset, negSegs));
            if (posSegs.Count > 0) posOpenings.Add(new CutOpening(-normal, -offset, posSegs));

            neg = new ProbePiece(negVerts, negTris, negOpenings);
            pos = new ProbePiece(posVerts, posTris, posOpenings);
            return neg.Volume > 0.0 && pos.Volume > 0.0;
        }

        internal static bool SplitProbeMulti(
            ProbePiece piece, Vector3d normal, double offset,
            out List<ProbePiece> parts)
        {
            parts = null;
            if (!SplitProbe(piece, normal, offset, out ProbePiece neg, out ProbePiece pos))
                return false;

            parts = new List<ProbePiece>(4);
            AppendProbeComponents(neg, parts);
            AppendProbeComponents(pos, parts);
            return parts.Count >= 2;
        }

        static void AppendProbeComponents(ProbePiece side, List<ProbePiece> output)
        {
            int nV = side.Vertices.Count;
            int nT = side.Tris.Count;
            if (nV == 0 || nT == 0)
                return;

            // O(V+T) vertex union-find to detect disconnected components (e.g. HollowOpenBox walls).
            var parent = new int[nV];
            for (int i = 0; i < nV; ++i) parent[i] = i;

            int Find(int x)
            {
                while (parent[x] != x) {
                    parent[x] = parent[parent[x]];
                    x = parent[x];
                }
                return x;
            }
            void Union(int a, int b)
            {
                int ra = Find(a), rb = Find(b);
                if (ra != rb) {
                    if (ra < rb) parent[rb] = ra;
                    else parent[ra] = rb;
                }
            }

            for (int i = 0; i < nT; ++i) {
                Index3i t = side.Tris[i];
                Union(t.a, t.b);
                Union(t.b, t.c);
            }

            var rootToComp = new Dictionary<int, int>();
            var triComp = new int[nT];
            for (int i = 0; i < nT; ++i) {
                int r = Find(side.Tris[i].a);
                if (!rootToComp.TryGetValue(r, out int ci)) {
                    ci = rootToComp.Count;
                    rootToComp[r] = ci;
                }
                triComp[i] = ci;
            }

            int compCount = rootToComp.Count;
            if (compCount <= 1) {
                output.Add(side);
                return;
            }

            var compVerts = new List<Vector3d>[compCount];
            var compTris = new List<Index3i>[compCount];
            var compOpenings = new List<CutOpening>[compCount];
            var compBounds = new AxisAlignedBox3d[compCount];
            var compVMap = new Dictionary<int, int>[compCount];
            for (int c = 0; c < compCount; ++c) {
                compVerts[c] = new List<Vector3d>();
                compTris[c] = new List<Index3i>();
                compOpenings[c] = new List<CutOpening>();
                compBounds[c] = AxisAlignedBox3d.Empty;
                compVMap[c] = new Dictionary<int, int>();
            }

            for (int i = 0; i < nT; ++i) {
                int c = triComp[i];
                Index3i t = side.Tris[i];
                int MapV(int vid)
                {
                    if (compVMap[c].TryGetValue(vid, out int nv)) return nv;
                    Vector3d pt = side.Vertices[vid];
                    nv = compVerts[c].Count;
                    compVerts[c].Add(pt);
                    compBounds[c].Contain(pt);
                    compVMap[c][vid] = nv;
                    return nv;
                }
                compTris[c].Add(new Index3i(MapV(t.a), MapV(t.b), MapV(t.c)));
            }

            // Expand component AABBs slightly for robust segment matching.
            double diag = Math.Max(side.Bounds.DiagonalLength, 1e-30);
            double pad = 1e-6 * diag;
            var expBounds = new AxisAlignedBox3d[compCount];
            for (int c = 0; c < compCount; ++c) {
                expBounds[c] = compBounds[c];
                expBounds[c].Expand(pad);
            }

            // Assign each opening segment to its matching component.
            for (int oi = 0; oi < side.Openings.Count; ++oi) {
                CutOpening op = side.Openings[oi];
                var segLists = new List<(Vector3d A, Vector3d B)>[compCount];
                for (int si = 0; si < op.Segments.Count; ++si) {
                    var seg = op.Segments[si];
                    Vector3d mid = 0.5 * (seg.A + seg.B);
                    int bestC = -1;
                    double bestDistSq = double.PositiveInfinity;
                    for (int c = 0; c < compCount; ++c) {
                        if (expBounds[c].Contains(mid) && expBounds[c].Contains(seg.A) && expBounds[c].Contains(seg.B)) {
                            double dSq = mid.DistanceSquared(compBounds[c].Center);
                            if (dSq < bestDistSq) {
                                bestDistSq = dSq;
                                bestC = c;
                            }
                        }
                    }
                    if (bestC < 0) {
                        for (int c = 0; c < compCount; ++c) {
                            double dSq = mid.DistanceSquared(compBounds[c].Center);
                            if (dSq < bestDistSq) {
                                bestDistSq = dSq;
                                bestC = c;
                            }
                        }
                    }
                    if (segLists[bestC] == null)
                        segLists[bestC] = new List<(Vector3d A, Vector3d B)>();
                    segLists[bestC].Add(seg);
                }
                for (int c = 0; c < compCount; ++c) {
                    if (segLists[c] != null && segLists[c].Count > 0)
                        compOpenings[c].Add(new CutOpening(op.Normal, op.Offset, segLists[c]));
                }
            }

            var built = new List<ProbePiece>(compCount);
            double sumVol = 0.0;
            for (int c = 0; c < compCount; ++c) {
                var p = new ProbePiece(compVerts[c], compTris[c], compOpenings[c]);
                if (p.Volume <= 0.0) {
                    // Enclosed cavity shell or ambiguous opening assignment: keep unsplit side.
                    output.Add(side);
                    return;
                }
                sumVol += p.Volume;
                built.Add(p);
            }

            if (Math.Abs(sumVol - side.Volume) > 1e-3 * Math.Max(side.Volume, 1e-18)) {
                output.Add(side);
                return;
            }
            output.AddRange(built);
        }

        // Clip a planar cut opening's 1D boundary segments against normal·x = offset, closing clipped portions along
        // the line of intersection between the two planes (both for the opening and oppositely for the new cut plane).
        static void ClipOpening(
            CutOpening opening,
            Vector3d cutN, double cutD, double tol,
            out CutOpening negOp, out CutOpening posOp,
            out List<(Vector3d A, Vector3d B)> newNegChords,
            out List<(Vector3d A, Vector3d B)> newPosChords)
        {
            negOp = null;
            posOp = null;
            newNegChords = null;
            newPosChords = null;
            if (opening.Segments.Count == 0)
                return;

            var negSegs = new List<(Vector3d A, Vector3d B)>();
            var posSegs = new List<(Vector3d A, Vector3d B)>();
            var crossPts = new List<(double t, Vector3d pt)>();

            // Intersection line direction: dir = opening.Normal × cutN (points with neg side on LEFT on opening.Normal plane)
            Vector3d lineDir = opening.Normal.Cross(cutN);
            double lineLen = lineDir.Length;
            if (lineLen <= 1e-12) {
                // Parallel planes: assign whole opening to one side.
                double sd = opening.Offset * opening.Normal.Dot(cutN) - cutD;
                if (sd <= 0.0) negOp = opening;
                else posOp = opening;
                return;
            }
            lineDir /= lineLen;

            var chordPts = new List<(double s, Vector3d p, int delta)>(); // tracks exit/entry along lineDir on neg side

            for (int i = 0; i < opening.Segments.Count; ++i) {
                Vector3d a = opening.Segments[i].A;
                Vector3d b = opening.Segments[i].B;
                double da = a.Dot(cutN) - cutD;
                double db = b.Dot(cutN) - cutD;
                int sa = da < -tol ? -1 : (da > tol ? 1 : 0);
                int sb = db < -tol ? -1 : (db > tol ? 1 : 0);

                if (sa <= 0 && sb <= 0) {
                    if (sa == 0 && sb == 0) continue; // handled below if strictly collinear
                    negSegs.Add((a, b));
                    if (sa == 0) chordPts.Add((a.Dot(lineDir), a, +1)); // starts on plane going into neg
                    if (sb == 0) chordPts.Add((b.Dot(lineDir), b, -1)); // ends on plane coming from neg
                } else if (sa >= 0 && sb >= 0) {
                    posSegs.Add((a, b));
                } else {
                    double t = da / (da - db);
                    if (t < 0.0) t = 0.0;
                    else if (t > 1.0) t = 1.0;
                    Vector3d m = a + t * (b - a);
                    if (sa < 0) {
                        negSegs.Add((a, m));
                        posSegs.Add((m, b));
                        chordPts.Add((m.Dot(lineDir), m, -1)); // leaves neg at m
                    } else {
                        posSegs.Add((a, m));
                        negSegs.Add((m, b));
                        chordPts.Add((m.Dot(lineDir), m, +1)); // enters neg at m
                    }
                }
            }

            // Reconstruct exact chord intervals along the intersection line where neg winding > 0.
            // Tangent lineDir = opening.Normal × cutN has neg (cutN·x < cutD) on its RIGHT? Check:
            // On opening plane (+Z), cutN = (+1, 0, 0). lineDir = (0,0,1)×(1,0,0) = (0,1,0) (+Y).
            // Neg is x < 0 (LEFT of +Y!). So a CCW segment entering neg from +X crosses from right to left at m.
            // Along +Y, between entering/leaving points we track signed balance: neg is bounded on +X by segments going -Y.
            // Using (opening.Normal × cutN) orientation: on opening's neg boundary, chord runs -lineDir (wait: neg is LEFT of +lineDir,
            // so exterior is RIGHT of +lineDir; a CCW neg boundary has interior on LEFT => runs +lineDir!).
            // Let's verify using delta sign:
            // Square [(-1,-1),(1,-1),(1,1),(-1,1)] cut by x=0:
            // Bottom edge (-1,-1)->(1,-1) leaves neg at m1=(0,-1) => s=-1, delta=-1.
            // Top edge (1,1)->(-1,1) enters neg at m2=(0,1) => s=+1, delta=+1.
            // Running sum going ascending s: at s=-1, sum becomes -1 (inside!), at s=+1, sum returns to 0!
            // So segment with sum != 0 runs (m1 -> m2) = +lineDir on neg's opening, and opposite (m2 -> m1) on the new cut plane!
            if (chordPts.Count >= 2) {
                chordPts.Sort((x, y) => x.s.CompareTo(y.s));
                newNegChords = new List<(Vector3d A, Vector3d B)>();
                newPosChords = new List<(Vector3d A, Vector3d B)>();
                int bal = 0;
                for (int i = 0; i < chordPts.Count - 1; ++i) {
                    bal += chordPts[i].delta;
                    if (bal != 0) {
                        Vector3d p0 = chordPts[i].p;
                        Vector3d p1 = chordPts[i + 1].p;
                        if (p0.DistanceSquared(p1) > tol * tol) {
                            // Verify exact midpoint side with cross product for sign safety
                            if (bal < 0) {
                                negSegs.Add((p0, p1));
                                posSegs.Add((p1, p0));
                                newNegChords.Add((p1, p0));
                                newPosChords.Add((p0, p1));
                            } else {
                                negSegs.Add((p1, p0));
                                posSegs.Add((p0, p1));
                                newNegChords.Add((p0, p1));
                                newPosChords.Add((p1, p0));
                            }
                        }
                    }
                }
            }

            if (negSegs.Count > 0) negOp = new CutOpening(opening.Normal, opening.Offset, negSegs);
            if (posSegs.Count > 0) posOp = new CutOpening(opening.Normal, opening.Offset, posSegs);
        }

        internal readonly struct ProbeConcavityResult
        {
            public readonly double Concavity;
            public readonly double BoundaryHausdorff;
            public readonly double VolumeConcavityRv;
            public readonly double HullVolume;
            public readonly double PieceVolume;

            public ProbeConcavityResult(double conc, double hb, double rv, double hVol, double pVol)
            {
                Concavity = conc;
                BoundaryHausdorff = hb;
                VolumeConcavityRv = rv;
                HullVolume = hVol;
                PieceVolume = pVol;
            }
        }

        /// <summary>
        /// Compute CoACD collision-aware concavity max(H_b, k * R_v) on a Tier-1 probe piece
        /// using exact half-space distance from ∂C to ∂CH(C) (CONVEX_DECOMPOSITION.md §3.1)
        /// and deterministic area-stratified R2 sampling.
        /// When <paramref name="maxCutoff"/> triggers an early exit, the returned <see cref="ProbeConcavityResult.Concavity"/>
        /// is a lower bound strictly greater than <paramref name="maxCutoff"/> and <see cref="ProbeConcavityResult.BoundaryHausdorff"/>
        /// is a partial lower bound (possibly <c>0.0</c>), not the full distance.
        /// </summary>
        internal static ProbeConcavityResult ComputeProbeConcavity(
            ProbePiece piece,
            double volumeWeight,
            int sampleCount,
            bool computeHb = true,
            bool computeDir2 = true,
            ConvexHull3 hullOverride = null,
            double maxCutoff = double.PositiveInfinity)
        {
            ConvexHull3 hull = hullOverride;
            if (hull == null) {
                hull = new ConvexHull3(piece.Vertices) { BuildMesh = false, MergeCoplanarFaces = true };
                if (!hull.Compute())
                    return new ProbeConcavityResult(
                        double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity,
                        piece.Volume, piece.Volume);
            } else if (hull.Status != ConvexHull3.HullStatus.Success) {
                return new ProbeConcavityResult(
                    double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity,
                    piece.Volume, piece.Volume);
            }

            double hVol = hull.FastVolume();
            double pVol = piece.Volume;
            double dVol = Math.Max(0.0, hVol - pVol);
            piece.ExcessVolume = dVol;
            piece.HullArea = hull.FastSurfaceArea();
            double rv = DeterministicCbrt(3.0 * dVol / (4.0 * Math.PI));
            double weightedRv = volumeWeight * rv;
            if (weightedRv > maxCutoff)
                return new ProbeConcavityResult(weightedRv, 0.0, rv, hVol, pVol);

            double hb = 0.0;

            if (computeHb && sampleCount > 0 && hull.HullFacets.Length >= 4) {
                HullPlanes(hull, out List<Vector3d> fNormals, out List<double> fOffsets);
                int nF = fNormals.Count;

                // Direction 1 (exact): ∂C -> ∂CH(C) via min_f (d_f - n_f · x) with coherence hint & early exits.
                int cSamples = Math.Max(64, sampleCount / 2);
                var cPts = SampleTrianglesDeterministic(piece.Vertices, piece.Tris, cSamples, piece.TriAreas, piece.SurfaceArea);
                int lastFacet = 0;
                for (int i = 0; i < cPts.Count && nF > 0; ++i) {
                    Vector3d x = cPts[i];
                    double minDist = fOffsets[lastFacet] - fNormals[lastFacet].Dot(x);
                    if (minDist < 0.0) minDist = 0.0;
                    if (minDist > hb) {
                        for (int f = 0; f < nF; ++f) {
                            if (f == lastFacet) continue;
                            double d = fOffsets[f] - fNormals[f].Dot(x);
                            if (d < 0.0) d = 0.0;
                            if (d < minDist) {
                                minDist = d;
                                lastFacet = f;
                                if (minDist <= hb)
                                    break;
                            }
                        }
                        if (minDist > hb) {
                            hb = minDist;
                            if (hb > maxCutoff)
                                return new ProbeConcavityResult(Math.Max(hb, weightedRv), hb, rv, hVol, pVol);
                        }
                    }
                }

                // Direction 2: ∂CH(C) -> ∂C (against retained triangles AND planar cut openings).
                if (computeDir2) {
                    DMesh3 surf = piece.ToSurfaceDMesh();
                    var tree = new DMeshAABBTree3(surf, autoBuild: true);
                    int hSamples = Math.Max(64, sampleCount / 2);
                    var hPts = SampleTrianglesDeterministic(hull.HullVertices, hull.HullTriangles, hSamples);
                    // Only a sample farther than the worst so far counts: stop at the first triangle or opening within hb
                    // (early break, Taha and Hanbury 2015). Neighbouring samples mostly have the same nearest triangle.
                    int lastTid = DMesh3.InvalidID;
                    for (int i = 0; i < hPts.Count; ++i) {
                        Vector3d q = hPts[i];
                        if (lastTid != DMesh3.InvalidID && Math.Sqrt(Math.Max(0.0, MeshQueries.TriDistanceSqr(surf, lastTid, q))) <= hb)
                            continue;
                        double dist = double.PositiveInfinity;
                        for (int oi = 0; oi < piece.Openings.Count && dist > hb; ++oi)
                            dist = Math.Min(dist, piece.Openings[oi].DistanceToPoint(q, hb));
                        if (dist <= hb)
                            continue;
                        // (the margin: every triangle nearer than the openings, after rounding too)
                        double nearestSqr = dist < double.MaxValue ? dist * dist * (1.0 + 1e-12) + double.Epsilon : double.MaxValue;
                        bool within = tree.FindTriangleWithin(q, hb, ref nearestSqr, out int nearTid);
                        if (nearTid != DMesh3.InvalidID) {
                            lastTid = nearTid;
                            dist = Math.Min(dist, Math.Sqrt(Math.Max(0.0, nearestSqr)));
                        }
                        if (!within && dist < double.PositiveInfinity && dist > hb) {
                            hb = dist;
                            if (hb > maxCutoff)
                                return new ProbeConcavityResult(Math.Max(hb, weightedRv), hb, rv, hVol, pVol);
                        }
                    }
                }
            }

            double conc = Math.Max(hb, weightedRv);
            return new ProbeConcavityResult(conc, hb, rv, hVol, pVol);
        }

        // The planes of the facets of a hull, outward. The normal is that of the whole facet: its first three corners can be nearly in line.
        // Facets that are too thin for a normal are left out; the facets around them bound the hull there.
        internal static void HullPlanes(ConvexHull3 hull, out List<Vector3d> normals, out List<double> offsets)
        {
            Vector3d[] hv = hull.HullVertices;
            double diag = PointsBounds(hv).DiagonalLength;
            normals = new List<Vector3d>(hull.HullFacets.Length);
            offsets = new List<double>(hull.HullFacets.Length);
            foreach (int[] f in hull.HullFacets) {
                Vector3d n = Vector3d.Zero;
                for (int i = 1; i + 1 < f.Length; ++i)
                    n += (hv[f[i]] - hv[f[0]]).Cross(hv[f[i + 1]] - hv[f[0]]);
                double len = n.Length;
                if (!(len > 1e-9 * diag * diag))
                    continue;
                n /= len;
                normals.Add(n);
                offsets.Add(n.Dot(hv[f[0]]));
            }
        }

        // Deterministic area-stratified sampling with R2 low-discrepancy sequence (no shared RNG).
        internal static List<Vector3d> SampleTrianglesDeterministic(
            IReadOnlyList<Vector3d> verts,
            IReadOnlyList<Index3i> tris,
            int targetSamples,
            double[] precomputedAreas = null,
            double precomputedTotalArea = -1.0)
        {
            var pts = new List<Vector3d>(targetSamples + verts.Count);
            // Always include vertices for corner coverage
            int vertCap = Math.Min(verts.Count, Math.Max(64, targetSamples / 4));
            int step = Math.Max(1, verts.Count / Math.Max(1, vertCap));
            for (int i = 0; i < verts.Count; i += step)
                pts.Add(verts[i]);

            int tc = tris.Count;
            if (tc == 0 || targetSamples <= 0)
                return pts;

            double[] areas = precomputedAreas;
            double totalArea = precomputedTotalArea;
            if (areas == null || areas.Length != tc || totalArea < 0.0) {
                areas = new double[tc];
                totalArea = 0.0;
                for (int i = 0; i < tc; ++i) {
                    Index3i t = tris[i];
                    double a = 0.5 * (verts[t.b] - verts[t.a]).Cross(verts[t.c] - verts[t.a]).Length;
                    areas[i] = a;
                    totalArea += a;
                }
            }
            if (totalArea <= 0.0)
                return pts;

            const double g1 = 0.7548776662466927;
            const double g2 = 0.5698402909980532;
            double invTotal = targetSamples / totalArea;
            double accum = 0.0;
            int idx = 0;
            for (int i = 0; i < tc; ++i) {
                accum += areas[i] * invTotal;
                int n = (int)accum;
                accum -= n;
                if (n <= 0) continue;
                Index3i t = tris[i];
                Vector3d va = verts[t.a], vb = verts[t.b], vc = verts[t.c];
                for (int k = 0; k < n; ++k) {
                    idx++;
                    double u = (idx * g1) % 1.0;
                    double v = (idx * g2) % 1.0;
                    if (u + v > 1.0) { u = 1.0 - u; v = 1.0 - v; }
                    pts.Add(va + u * (vb - va) + v * (vc - va));
                }
            }
            return pts;
        }

        static double PointToSegmentDistSq(Vector3d p, Vector3d a, Vector3d b)
        {
            Vector3d ab = b - a;
            double lenSq = ab.LengthSquared;
            if (lenSq <= 0.0)
                return p.DistanceSquared(a);
            double t = (p - a).Dot(ab) / lenSq;
            if (t <= 0.0) return p.DistanceSquared(a);
            if (t >= 1.0) return p.DistanceSquared(b);
            return p.DistanceSquared(a + t * ab);
        }

        static void BuildOrthonormalBasis(Vector3d n, out Vector3d u, out Vector3d v)
        {
            Vector3d nu = NormalizeSafe(n, Vector3d.AxisZ);
            Vector3d pick = SmallestDotWorldAxisPerp(nu);
            u = NormalizeSafe(pick - pick.Dot(nu) * nu, Vector3d.AxisX);
            v = NormalizeSafe(nu.Cross(u), Vector3d.AxisY);
        }
    }
}
