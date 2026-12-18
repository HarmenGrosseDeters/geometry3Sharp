// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading.Tasks;
using g3;
using gs;

namespace MedialAxisPruningSpike
{
    public enum ShrinkingBallMutantMode
    {
        None = 0,
        DisableCanonicalSort = 1,
        DisableBallConsolidation = 2,
        DisableSurfaceCrossingGuard = 3,
        Disable3SimplexCollapse = 4,
        DisableInwardOrientationFix = 5
    }

    /// <summary>
    /// Pre-registered Round 3 alternative skeleton source (papers only, zero GPL):
    /// Sphere-Shrinking Medial Axis Extraction (Ma, Bae, Hu &amp; Kim 2012; Dey &amp; Zhao 2004;
    /// background shrinking-ball dual context: Jalba, Kustra &amp; Telea 2013; Peters 2018) with
    /// two-pass remesh-neutral ball consolidation, surface-pullback + 1.05-Gabriel edges,
    /// surface-crossing guard, and Whitehead / GF(2) 3-cell collapse producing a standard
    /// MedialExtractionResult for MedialPruningRunner.EvaluateRule.
    /// </summary>
    public sealed class ShrinkingBallMedialExtractor
    {
        public ShrinkingBallMutantMode Mutant { get; set; } = ShrinkingBallMutantMode.None;
        public bool ForceSerial { get; set; } = false;
        public double SeparationAngleDeg { get; set; } = 30.0;
        public double ConsolidationRadiusFactor { get; set; } = 0.25;
        public double SwallowScaleFactor { get; set; } = 1.05;
        public double ConsolidationMinDiagFactor { get; set; } = 0.0025;
        public double GabrielBeta { get; set; } = 1.05;
        public int MaxBallIterations { get; set; } = 32;

        // Per-instance cache invalidated on mesh reference, ShapeTimestamp, power-of-2 scale, or mutant mode.
        DMesh3 lastMesh;
        int lastStamp = -1;
        int lastExp;
        ShrinkingBallMutantMode lastMutant = ShrinkingBallMutantMode.None;
        DMesh3 lastNormMesh;
        DMeshAABBTree3 lastNormTree;
        bool[] lastFlipped;

        struct SeedTri
        {
            public Vector3d P;
            public Vector3d N;
            public double Area;
            public int SrcTid;
            public int SrcTid2;
            public (long, long, long) KeyA;
            public (long, long, long) KeyB;
            public (long, long, long) KeyC;
        }

        struct RawBall
        {
            public bool Valid;
            public bool UsedFallback;
            public Vector3d Center;
            public double Radius;
            public Vector3d P;
            public Vector3d Q;
            public Vector3d N;
            public double Area;
            public double SepDeg;
            public int SrcTid;
        }

        readonly struct WatertightRay
        {
            readonly Vector3d o, d, invD;
            readonly int kx, ky, kz;
            readonly double Sx, Sy, Sz;

            public WatertightRay(Vector3d origin, Vector3d dir)
            {
                o = origin;
                d = dir;
                invD = new Vector3d(
                    dir.x != 0.0 ? 1.0 / dir.x : double.PositiveInfinity,
                    dir.y != 0.0 ? 1.0 / dir.y : double.PositiveInfinity,
                    dir.z != 0.0 ? 1.0 / dir.z : double.PositiveInfinity);
                kz = (Math.Abs(dir.x) >= Math.Abs(dir.y))
                    ? (Math.Abs(dir.x) >= Math.Abs(dir.z) ? 0 : 2)
                    : (Math.Abs(dir.y) >= Math.Abs(dir.z) ? 1 : 2);
                kx = (kz + 1) % 3;
                ky = (kx + 1) % 3;
                if (dir[kz] < 0)
                    (kx, ky) = (ky, kx);
                Sx = dir[kx] / dir[kz];
                Sy = dir[ky] / dir[kz];
                Sz = 1.0 / dir[kz];
            }

            public bool Intersect(Vector3d v0, Vector3d v1, Vector3d v2, out double t)
            {
                t = double.NaN;
                Vector3d A = v0 - o, B = v1 - o, C = v2 - o;
                double Ax = A[kx] - Sx * A[kz], Ay = A[ky] - Sy * A[kz];
                double Bx = B[kx] - Sx * B[kz], By = B[ky] - Sy * B[kz];
                double Cx = C[kx] - Sx * C[kz], Cy = C[ky] - Sy * C[kz];
                double U = Cx * By - Cy * Bx;
                double V = Ax * Cy - Ay * Cx;
                double W = Bx * Ay - By * Ax;
                if ((U < 0 || V < 0 || W < 0) && (U > 0 || V > 0 || W > 0))
                    return false;
                double det = U + V + W;
                if (det == 0.0)
                    return false;
                double T = U * (Sz * A[kz]) + V * (Sz * B[kz]) + W * (Sz * C[kz]);
                t = T / det;
                return t > 0.0;
            }

            public bool HitsBox(AxisAlignedBox3f box, double pad, double maxT)
            {
                double t0 = 0.0, t1 = maxT;
                for (int k = 0; k < 3; ++k) {
                    double lo = box.Min[k] - pad, hi = box.Max[k] + pad;
                    if (d[k] == 0.0) {
                        if (o[k] < lo || o[k] > hi)
                            return false;
                        continue;
                    }
                    double ta = (lo - o[k]) * invD[k], tb = (hi - o[k]) * invD[k];
                    if (ta > tb)
                        (ta, tb) = (tb, ta);
                    t0 = Math.Max(t0, ta);
                    t1 = Math.Min(t1, tb);
                    if (t0 > t1)
                        return false;
                }
                return true;
            }
        }

        static double BoxDistanceSqr(AxisAlignedBox3f box, Vector3d p, double pad)
        {
            double dx = Math.Max(0.0, Math.Max(box.Min.x - pad - p.x, p.x - box.Max.x - pad));
            double dy = Math.Max(0.0, Math.Max(box.Min.y - pad - p.y, p.y - box.Max.y - pad));
            double dz = Math.Max(0.0, Math.Max(box.Min.z - pad - p.z, p.z - box.Max.z - pad));
            return dx * dx + dy * dy + dz * dz;
        }

        static (long, long, long) QuantKey(Vector3d p)
            => ((long)Math.Round(p.x * 1e9), (long)Math.Round(p.y * 1e9), (long)Math.Round(p.z * 1e9));

        static Vector3d CanonicalEdgeLerp(Vector3d p1, int k1, Vector3d p2, int k2, int denom, bool canonical)
        {
            if (canonical && MedialPruningRunner.CompareVecLex(p1, p2) > 0)
                return CanonicalEdgeLerp(p2, k2, p1, k1, denom, canonical);
            return ((double)k1 / denom) * p1 + ((double)k2 / denom) * p2;
        }

        public MedialExtractionResult Extract(DMesh3 mesh)
        {
            var sw = Stopwatch.StartNew();
            var res = new MedialExtractionResult();
            if (mesh == null || mesh.TriangleCount == 0)
                return res;

            res.InputTriangles = mesh.TriangleCount;
            res.InputVertices = mesh.VertexCount;

            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(tid);
                bounds.Contain(mesh.GetVertex(tv.a));
                bounds.Contain(mesh.GetVertex(tv.b));
                bounds.Contain(mesh.GetVertex(tv.c));
            }
            double maxExt = Math.Max(Math.Max(bounds.Width, bounds.Height), bounds.Depth);
            if (!(maxExt > 0.0) || double.IsNaN(maxExt) || double.IsInfinity(maxExt))
                return res;

            res.Diag = bounds.DiagonalLength;
            if (!double.IsFinite(res.Diag) || !(res.Diag > 0.0))
                return res;

            int exp = Math.ILogB(maxExt);
            res.ScaleExp = exp;

            Vector3d centerNorm = MedialPruningRunner.ScaleVector(bounds.Center, -exp);
            if (!MedialPruningRunner.IsFinite(centerNorm))
                return res;
            const double shiftThreshold = 3.5;
            Vector3d dyadicShift = (Math.Abs(centerNorm.x) > shiftThreshold || Math.Abs(centerNorm.y) > shiftThreshold || Math.Abs(centerNorm.z) > shiftThreshold)
                ? new Vector3d(Math.Round(centerNorm.x), Math.Round(centerNorm.y), Math.Round(centerNorm.z))
                : Vector3d.Zero;
            res.NormShift = dyadicShift;

            bool canonical = Mutant != ShrinkingBallMutantMode.DisableCanonicalSort;

            DMesh3 normMesh;
            DMeshAABBTree3 tree;
            bool[] flipped;

            bool cacheValid = ReferenceEquals(lastMesh, mesh)
                && lastStamp == mesh.ShapeTimestamp
                && lastExp == exp
                && lastMutant == Mutant
                && lastNormTree != null
                && lastNormMesh != null;

            if (cacheValid) {
                normMesh = lastNormMesh;
                tree = lastNormTree;
                flipped = lastFlipped;
            } else {
                var origVerts = new List<(int OrigVid, Vector3d Pos)>(mesh.VertexCount);
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d p = MedialPruningRunner.ScaleVector(mesh.GetVertex(vid), -exp) - dyadicShift;
                    origVerts.Add((vid, p));
                }
                if (canonical) {
                    origVerts.Sort((u, v) => {
                        int cmp = MedialPruningRunner.CompareVecLex(u.Pos, v.Pos);
                        return cmp != 0 ? cmp : u.OrigVid.CompareTo(v.OrigVid);
                    });
                }

                normMesh = new DMesh3(MeshComponents.None);
                int[] vMap = new int[mesh.MaxVertexID];
                Array.Fill(vMap, -1);
                for (int i = 0; i < origVerts.Count; ++i)
                    vMap[origVerts[i].OrigVid] = normMesh.AppendVertex(origVerts[i].Pos);

                var tris = new List<(int A, int B, int C)>(mesh.TriangleCount);
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    int a = vMap[t.a], b = vMap[t.b], c = vMap[t.c];
                    if (a < 0 || b < 0 || c < 0 || a == b || b == c || c == a)
                        continue;
                    if (canonical) {
                        if (b < a && b < c) (a, b, c) = (b, c, a);
                        else if (c < a && c < b) (a, b, c) = (c, a, b);
                    }
                    tris.Add((a, b, c));
                }
                if (canonical) {
                    tris.Sort((u, v) => {
                        int cmp = u.A.CompareTo(v.A);
                        if (cmp != 0) return cmp;
                        cmp = u.B.CompareTo(v.B);
                        return cmp != 0 ? cmp : u.C.CompareTo(v.C);
                    });
                }
                for (int i = 0; i < tris.Count; ++i)
                    normMesh.AppendTriangle(tris[i].A, tris[i].B, tris[i].C);

                flipped = MeshWallThickness.InvertedTriangles(normMesh);
                if (flipped != null && Mutant != ShrinkingBallMutantMode.DisableInwardOrientationFix) {
                    var orientedTris = new List<(int A, int B, int C)>(tris.Count);
                    foreach (int tid in normMesh.TriangleIndices()) {
                        Index3i t = normMesh.GetTriangle(tid);
                        int a = t.a, b = t.b, c = t.c;
                        if (tid < flipped.Length && flipped[tid])
                            (b, c) = (c, b);
                        if (canonical) {
                            if (b < a && b < c) (a, b, c) = (b, c, a);
                            else if (c < a && c < b) (a, b, c) = (c, a, b);
                        }
                        orientedTris.Add((a, b, c));
                    }
                    if (canonical) {
                        orientedTris.Sort((u, v) => {
                            int cmp = u.A.CompareTo(v.A);
                            if (cmp != 0) return cmp;
                            cmp = u.B.CompareTo(v.B);
                            return cmp != 0 ? cmp : u.C.CompareTo(v.C);
                        });
                    }
                    var orientedMesh = new DMesh3(MeshComponents.None);
                    foreach (int vid in normMesh.VertexIndices())
                        orientedMesh.AppendVertex(normMesh.GetVertex(vid));
                    for (int i = 0; i < orientedTris.Count; ++i)
                        orientedMesh.AppendTriangle(orientedTris[i].A, orientedTris[i].B, orientedTris[i].C);
                    normMesh = orientedMesh;
                    flipped = null;
                }
                tree = new DMeshAABBTree3(normMesh, true);
                tree.WindingNumber(Vector3d.Zero); // Initialize fast winding evaluator cleanly before parallel reads.

                lastMesh = mesh;
                lastStamp = mesh.ShapeTimestamp;
                lastExp = exp;
                lastMutant = Mutant;
                lastNormMesh = normMesh;
                lastNormTree = tree;
                lastFlipped = flipped;
            }

            var solidBetti = MedialPruningRunner.ComputeInputSolidBetti(normMesh);
            res.InputSolidBetti0 = solidBetti.Betti0;
            res.InputSolidBetti1 = solidBetti.Betti1;
            res.InputSolidBetti2 = solidBetti.Betti2;
            res.InputSolidManifold = solidBetti.IsManifold;

            AxisAlignedBox3d normBounds = normMesh.CachedBounds;
            double normDiag = normBounds.DiagonalLength;
            if (!(normDiag > 0.0) || !double.IsFinite(normDiag))
                return res;

            double normMaxAbs = Math.Max(normBounds.Min.MaxAbs, normBounds.Max.MaxAbs);
            double coordRounding = 64.0 * MathUtil.Epsilon * normMaxAbs;
            double eps = 1e-9 * normDiag + coordRounding;
            double tieTol = 1e-9 * normDiag + coordRounding;
            double boxPad = 1e-6 * normDiag + 2.5e-7 * normMaxAbs;
            double degenerateArea = 1e-12 * normDiag * normDiag;
            double shrinkTol = 1e-12 * normDiag + coordRounding;
            double segEps = 1e-7 * normDiag + coordRounding;

            int maxTid = normMesh.MaxTriangleID;
            var triV0 = new Vector3d[maxTid];
            var triV1 = new Vector3d[maxTid];
            var triV2 = new Vector3d[maxTid];
            var triNrm = new Vector3d[maxTid];
            var triArea = new double[maxTid];
            var triValid = new bool[maxTid];
            var triVertsIdx = new Index3i[maxTid];

            foreach (int tid in normMesh.TriangleIndices()) {
                Index3i tv = normMesh.GetTriangle(tid);
                triVertsIdx[tid] = tv;
                Vector3d a = normMesh.GetVertex(tv.a);
                Vector3d b = normMesh.GetVertex(tv.b);
                Vector3d c = normMesh.GetVertex(tv.c);
                triV0[tid] = a;
                triV1[tid] = b;
                triV2[tid] = c;
                double area;
                Vector3d n = MeshAnalysisNormals.TriNormal(normMesh, tid, out area);
                if (flipped != null && tid < flipped.Length && flipped[tid])
                    n = -n;
                triArea[tid] = area;
                if (area >= degenerateArea && n != Vector3d.Zero && double.IsFinite(n.x)) {
                    triNrm[tid] = n;
                    triValid[tid] = true;
                }
            }

            // Build canonical surface sample sites (for EvaluateSurfaceCoverage parity with Round 2)
            // and conformal sub-triangle centroids for shrinking-ball seeding + Rule E1 pullback adjacency.
            double normAreaTotal = 0.0;
            var sitePositions = new List<Vector3d>(normMesh.VertexCount * 2);
            var siteAreas = new List<double>(normMesh.VertexCount * 2);
            var vertKeyToSite = new Dictionary<(long, long, long), int>(normMesh.VertexCount * 2);

            int AddCoverageSite(Vector3d pos, double area)
            {
                var key = QuantKey(pos);
                if (vertKeyToSite.TryGetValue(key, out int idx)) {
                    siteAreas[idx] += area;
                    return idx;
                }
                idx = sitePositions.Count;
                vertKeyToSite[key] = idx;
                sitePositions.Add(pos);
                siteAreas.Add(area);
                return idx;
            }

            var seeds = new List<SeedTri>(normMesh.TriangleCount * 2);
            var origEdgeToId = new Dictionary<(int, int), int>(normMesh.TriangleCount * 2);
            var edgeSeedIncidence = new List<List<(int SeedIdx, int SrcTid, double Param)>>();

            int GetOrigEdgeId(int u, int v, out bool flippedDir)
            {
                if (u < v) {
                    flippedDir = false;
                } else {
                    (u, v) = (v, u);
                    flippedDir = true;
                }
                var key = (u, v);
                if (!origEdgeToId.TryGetValue(key, out int eid)) {
                    eid = edgeSeedIncidence.Count;
                    origEdgeToId[key] = eid;
                    edgeSeedIncidence.Add(new List<(int, int, double)>(2));
                }
                return eid;
            }

            void RecordBoundarySeed(int seedIdx, int srcTid, int u, int v, double paramAB)
            {
                int eid = GetOrigEdgeId(u, v, out bool rev);
                edgeSeedIncidence[eid].Add((seedIdx, srcTid, rev ? (1.0 - paramAB) : paramAB));
            }

            foreach (int tid in normMesh.TriangleIndices()) {
                double area = triArea[tid];
                if (!(area > 0.0) || double.IsNaN(area))
                    continue;
                normAreaTotal += area;

                Index3i tv = triVertsIdx[tid];
                Vector3d a = triV0[tid], b = triV1[tid], c = triV2[tid];
                Vector3d n = triNrm[tid];

                double maxEdgeLen = Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a)));
                int subdiv = 1;
                if (maxEdgeLen > 0.25) {
                    subdiv = (int)Math.Ceiling(maxEdgeLen / 0.14);
                    if (subdiv < 2) subdiv = 2;
                    if (subdiv > 6) subdiv = 6;
                }

                if (subdiv <= 1) {
                    double share = area / 3.0;
                    AddCoverageSite(a, share);
                    AddCoverageSite(b, share);
                    AddCoverageSite(c, share);

                    int sIdx = seeds.Count;
                    seeds.Add(new SeedTri {
                        P = (a + b + c) / 3.0,
                        N = n,
                        Area = area,
                        SrcTid = tid,
                        SrcTid2 = -1,
                        KeyA = QuantKey(a),
                        KeyB = QuantKey(b),
                        KeyC = QuantKey(c)
                    });
                    RecordBoundarySeed(sIdx, tid, tv.a, tv.b, 0.5);
                    RecordBoundarySeed(sIdx, tid, tv.b, tv.c, 0.5);
                    RecordBoundarySeed(sIdx, tid, tv.c, tv.a, 0.5);
                } else {
                    var localSamples = new List<Vector3d>();
                    var gridPts = new Vector3d[subdiv + 1, subdiv + 1];
                    var gridKeys = new (long, long, long)[subdiv + 1, subdiv + 1];

                    for (int iu = 0; iu <= subdiv; ++iu) {
                        for (int iv = 0; iv <= subdiv - iu; ++iv) {
                            int iw = subdiv - iu - iv;
                            Vector3d pt;
                            if (iu == subdiv) pt = a;
                            else if (iv == subdiv) pt = b;
                            else if (iw == subdiv) pt = c;
                            else if (iw == 0) pt = CanonicalEdgeLerp(a, iu, b, iv, subdiv, canonical);
                            else if (iv == 0) pt = CanonicalEdgeLerp(a, iu, c, iw, subdiv, canonical);
                            else if (iu == 0) pt = CanonicalEdgeLerp(b, iv, c, iw, subdiv, canonical);
                            else pt = ((double)iu / subdiv) * a + ((double)iv / subdiv) * b + ((double)iw / subdiv) * c;
                            gridPts[iu, iv] = pt;
                            gridKeys[iu, iv] = QuantKey(pt);
                            localSamples.Add(pt);
                        }
                    }

                    double siteShare = area / localSamples.Count;
                    for (int k = 0; k < localSamples.Count; ++k)
                        AddCoverageSite(localSamples[k], siteShare);

                    double subArea = area / (subdiv * subdiv);
                    void EmitSubTri(int i0, int j0, int i1, int j1, int i2, int j2, int abEdgeBound, int bcEdgeBound, int caEdgeBound)
                    {
                        Vector3d p0 = gridPts[i0, j0], p1 = gridPts[i1, j1], p2 = gridPts[i2, j2];
                        int sIdx = seeds.Count;
                        seeds.Add(new SeedTri {
                            P = (p0 + p1 + p2) / 3.0,
                            N = n,
                            Area = subArea,
                            SrcTid = tid,
                            SrcTid2 = -1,
                            KeyA = gridKeys[i0, j0],
                            KeyB = gridKeys[i1, j1],
                            KeyC = gridKeys[i2, j2]
                        });
                        if (abEdgeBound == 1) {
                            // Along edge a->b (iw == 0 -> i + j == subdiv): parameter t from a to b is j / subdiv.
                            double param = 0.5 * (j0 + j1) / subdiv;
                            RecordBoundarySeed(sIdx, tid, tv.a, tv.b, param);
                        }
                        if (bcEdgeBound == 1) {
                            // Along edge b->c (iu == 0): parameter t from b to c is (subdiv - j) / subdiv.
                            double param = 1.0 - 0.5 * (j1 + j2) / subdiv;
                            RecordBoundarySeed(sIdx, tid, tv.b, tv.c, param);
                        }
                        if (caEdgeBound == 1) {
                            // Along edge c->a (iv == 0): parameter t from c to a is i / subdiv.
                            double param = 0.5 * (i2 + i0) / subdiv;
                            RecordBoundarySeed(sIdx, tid, tv.c, tv.a, param);
                        }
                    }

                    for (int iu = 0; iu < subdiv; ++iu) {
                        for (int iv = 0; iv < subdiv - iu; ++iv) {
                            // Upward sub-triangle: (iu+1, iv), (iu, iv+1), (iu, iv)
                            int bBC = (iu == 0) ? 1 : 0;
                            int bCA = (iv == 0) ? 1 : 0;
                            int bAB = (iu + iv == subdiv - 1) ? 1 : 0;
                            EmitSubTri(iu + 1, iv, iu, iv + 1, iu, iv, bAB, bBC, bCA);

                            if (iu + iv <= subdiv - 2) {
                                // Downward sub-triangle: (iu+1, iv), (iu+1, iv+1), (iu, iv+1) — strictly interior boundaries
                                EmitSubTri(iu + 1, iv, iu + 1, iv + 1, iu, iv + 1, 0, 0, 0);
                            }
                        }
                    }
                }
            }

            int triSeedCount = seeds.Count;
            res.TotalSurfaceArea = Math.ScaleB(normAreaTotal, 2 * exp);
            res.SamplePositionsNorm = sitePositions.ToArray();
            res.SampleAreasNorm = siteAreas.ToArray();
            res.SampleSites = triSeedCount;

            if (triSeedCount > 0) {
                var edgeIncidentTris = new Dictionary<(int Lo, int Hi), List<int>>(normMesh.TriangleCount * 2);
                var longestEdges = new HashSet<(int Lo, int Hi)>(normMesh.TriangleCount);
                void RegLongestCheck(int u, int v, double len, double maxL, int tid)
                {
                    var key = u < v ? (u, v) : (v, u);
                    if (!edgeIncidentTris.TryGetValue(key, out var lst))
                        edgeIncidentTris[key] = lst = new List<int>(2);
                    lst.Add(tid);
                    if (len > 0.05 && len >= maxL - 1e-12)
                        longestEdges.Add(key);
                }
                foreach (int tid in normMesh.TriangleIndices()) {
                    if (!triValid[tid]) continue;
                    Index3i tv = triVertsIdx[tid];
                    Vector3d a = triV0[tid], b = triV1[tid], c = triV2[tid];
                    double dab = a.Distance(b), dbc = b.Distance(c), dca = c.Distance(a);
                    double maxL = Math.Max(dab, Math.Max(dbc, dca));
                    if (!(maxL > 0.05)) continue;
                    RegLongestCheck(tv.a, tv.b, dab, maxL, tid);
                    RegLongestCheck(tv.b, tv.c, dbc, maxL, tid);
                    RegLongestCheck(tv.c, tv.a, dca, maxL, tid);
                }

                var candEdgeKeys = new List<(int Lo, int Hi)>(longestEdges.Count);
                foreach (var ek in longestEdges) {
                    if (edgeIncidentTris.TryGetValue(ek, out var lst) && lst.Count == 2)
                        candEdgeKeys.Add(ek);
                }
                candEdgeKeys.Sort((x, y) => x.Lo != y.Lo ? x.Lo.CompareTo(y.Lo) : x.Hi.CompareTo(y.Hi));

                double cos30 = Math.Cos(30.0 * MathUtil.Deg2Rad);
                for (int i = 0; i < candEdgeKeys.Count; ++i) {
                    var (lo, hi) = candEdgeKeys[i];
                    var lst = edgeIncidentTris[(lo, hi)];
                    int t1 = lst[0] < lst[1] ? lst[0] : lst[1];
                    int t2 = lst[0] < lst[1] ? lst[1] : lst[0];
                    if (t1 == t2) continue;
                    if (Vector3d.Dot(triNrm[t1], triNrm[t2]) < cos30)
                        continue;
                    Vector3d nAvg = triNrm[t1] + triNrm[t2];
                    double lenSq = nAvg.LengthSquared;
                    if (!(lenSq > 1e-24))
                        continue;
                    nAvg /= Math.Sqrt(lenSq);
                    Vector3d pMid = 0.5 * (normMesh.GetVertex(lo) + normMesh.GetVertex(hi));
                    seeds.Add(new SeedTri {
                        P = pMid,
                        N = nAvg,
                        Area = 0.0,
                        SrcTid = t1,
                        SrcTid2 = t2,
                        KeyA = default,
                        KeyB = default,
                        KeyC = default
                    });
                }
            }

            int seedCount = seeds.Count;
            if (seedCount == 0) {
                res.Stage1BallsMs = sw.Elapsed.TotalMilliseconds;
                res.ExtractMs = res.Stage1BallsMs;
                return res;
            }

            bool SegmentHitsSurface(Vector3d a, Vector3d b)
            {
                Vector3d diff = b - a;
                double len = diff.Length;
                if (len <= 2.0 * segEps)
                    return false;
                Vector3d dir = diff / len;
                var ray = new WatertightRay(a, dir);
                double maxT = len - segEps;
                bool hit = false;
                tree.DoTraversal(new DMeshAABBTree3.TreeTraversal {
                    NextBoxF = (box, depth) => !hit && ray.HitsBox(box, boxPad, maxT),
                    NextTriangleF = (ti) => {
                        if (hit || !triValid[ti])
                            return;
                        if (ray.Intersect(triV0[ti], triV1[ti], triV2[ti], out double t)) {
                            if (t > segEps && t < maxT)
                                hit = true;
                        }
                    }
                });
                return hit;
            }

            double cosSep = Math.Cos(MathUtil.Clamp(SeparationAngleDeg, 0.0, 180.0) * MathUtil.Deg2Rad);
            double maxDist = normDiag;

            RawBall ComputeSeedBall(int seedIdx)
            {
                SeedTri s = seeds[seedIdx];
                var rb = new RawBall {
                    Valid = false,
                    P = s.P,
                    N = s.N,
                    Area = s.Area,
                    SrcTid = s.SrcTid
                };
                if (s.N == Vector3d.Zero || s.Area < 0.0 || (s.SrcTid >= 0 && !triValid[s.SrcTid]))
                    return rb;

                Vector3d p = s.P;
                Vector3d n = s.N;
                Vector3d dir = -n;
                var ray = new WatertightRay(p, dir);

                double bestExit = maxDist;
                int bestExitTri = -1;
                double bestExitDot = 0.0;

                double bestAny = maxDist;
                int bestAnyTri = -1;

                tree.DoTraversal(new DMeshAABBTree3.TreeTraversal {
                    NextBoxF = (box, depth) => ray.HitsBox(box, boxPad, bestExit),
                    NextTriangleF = (ti) => {
                        if (ti == s.SrcTid || ti == s.SrcTid2 || !triValid[ti])
                            return;
                        if (!ray.Intersect(triV0[ti], triV1[ti], triV2[ti], out double t))
                            return;
                        if (t <= eps || t > maxDist)
                            return;
                        if (t < bestAny - tieTol || (Math.Abs(t - bestAny) <= tieTol && ti < bestAnyTri)) {
                            bestAny = t;
                            bestAnyTri = ti;
                        }
                        if (t > bestExit + tieTol)
                            return;
                        double dot = Vector3d.Dot(triNrm[ti], dir);
                        if (bestExitTri >= 0 && Math.Abs(t - bestExit) <= tieTol) {
                            if (dot > bestExitDot || (dot == bestExitDot && ti < bestExitTri)) {
                                bestExitTri = ti;
                                bestExitDot = dot;
                            }
                            bestExit = Math.Min(bestExit, t);
                            return;
                        }
                        if (dot > 0.0) {
                            bestExit = t;
                            bestExitTri = ti;
                            bestExitDot = dot;
                        }
                    }
                });

                double tInit;
                bool usedFb = false;
                if (bestExitTri >= 0 && bestExitDot > 0.0) {
                    tInit = bestExit;
                } else if (bestAnyTri >= 0 && tree.WindingNumber(p + (0.5 * bestAny) * dir) > 0.5) {
                    tInit = bestAny;
                    usedFb = true;
                } else {
                    return rb;
                }

                double r = 0.5 * tInit;
                Vector3d qBest = p + tInit * dir;

                Vector3d c = Vector3d.Zero;
                double limitSqr = 0.0;
                double bestSqr = 0.0;
                Vector3d q = Vector3d.Zero;
                int qTri = int.MaxValue;
                bool found = false;
                var shrinkTrav = new DMeshAABBTree3.TreeTraversal {
                    NextBoxF = (box, depth) => BoxDistanceSqr(box, c, boxPad) < bestSqr,
                    NextTriangleF = (ti) => {
                        if (!triValid[ti])
                            return;
                        var tri = new Triangle3d(triV0[ti], triV1[ti], triV2[ti]);
                        double dsqr = DistPoint3Triangle3.DistanceSqr(ref c, ref tri, out Vector3d closest, out _);
                        if (!(dsqr < limitSqr) || dsqr > bestSqr)
                            return;
                        Vector3d w = closest - c;
                        double wl = w.Length;
                        if (wl > 0.0 && Vector3d.Dot(n, w) > cosSep * wl)
                            return;
                        if (dsqr < bestSqr || (dsqr == bestSqr && ti < qTri)) {
                            bestSqr = dsqr;
                            q = closest;
                            qTri = ti;
                            found = true;
                        }
                    }
                };

                for (int iter = 0; iter < MaxBallIterations; ++iter) {
                    c = p - r * n;
                    double rr = r;
                    limitSqr = (r - shrinkTol) * (r - shrinkTol);
                    if (!(limitSqr > 0.0))
                        break;
                    bestSqr = limitSqr;
                    q = Vector3d.Zero;
                    qTri = int.MaxValue;
                    found = false;

                    tree.DoTraversal(shrinkTrav);

                    if (!found)
                        break;
                    Vector3d dvec = q - p;
                    double dn = Vector3d.Dot(dvec, n);
                    if (dn >= -shrinkTol)
                        break;
                    double rNew = -dvec.LengthSquared / (2.0 * dn);
                    qBest = q;
                    if (!(rNew < rr * (1.0 - 1e-12)))
                        break;
                    r = rNew;
                }

                if (!(r > 0.0) || !double.IsFinite(r))
                    return rb;

                Vector3d cFinal = p - r * n;
                if (!MedialPruningRunner.IsFinite(cFinal))
                    return rb;

                Vector3d uP = (p - cFinal).Normalized;
                Vector3d uQ = (qBest - cFinal).Normalized;
                double sepCos = Math.Clamp(Vector3d.Dot(uP, uQ), -1.0, 1.0);
                rb.Valid = true;
                rb.UsedFallback = usedFb;
                rb.Center = cFinal;
                rb.Radius = r;
                rb.Q = qBest;
                rb.SepDeg = Math.Acos(sepCos) * (180.0 / Math.PI);
                return rb;
            }

            var rawBalls = new RawBall[seedCount];
            if (ForceSerial) {
                for (int i = 0; i < seedCount; ++i)
                    rawBalls[i] = ComputeSeedBall(i);
            } else {
                Parallel.For(0, seedCount, i => { rawBalls[i] = ComputeSeedBall(i); });
            }

            res.Stage1BallsMs = sw.Elapsed.TotalMilliseconds;
            var collapseSw = Stopwatch.StartNew();
            var stage2Sw = Stopwatch.StartNew();

            // Stage 2: Two-pass remesh-neutral ball consolidation + surface-crossing guard.
            var validOrder = new List<int>(seedCount);
            for (int i = 0; i < seedCount; ++i) {
                if (rawBalls[i].Valid)
                    validOrder.Add(i);
            }
            if (validOrder.Count == 0) {
                res.ExtractMs = sw.Elapsed.TotalMilliseconds;
                return res;
            }

            if (canonical) {
                validOrder.Sort((a, b) => {
                    int cmp = rawBalls[b].Radius.CompareTo(rawBalls[a].Radius);
                    if (cmp != 0) return cmp;
                    cmp = MedialPruningRunner.CompareVecLex(rawBalls[a].Center, rawBalls[b].Center);
                    return cmp != 0 ? cmp : a.CompareTo(b);
                });
            }

            bool useSurfaceGuard = Mutant != ShrinkingBallMutantMode.DisableSurfaceCrossingGuard;
            bool useConsolidation = Mutant != ShrinkingBallMutantMode.DisableBallConsolidation;

            int vCount = validOrder.Count;
            var seedToRep = new int[seedCount];
            Array.Fill(seedToRep, -1);

            var repCenters = new List<Vector3d>(Math.Min(vCount, 4096));
            var repRadii = new List<double>(Math.Min(vCount, 4096));
            var repContacts = new List<List<Vector3d>>(Math.Min(vCount, 4096));
            var repFootprints = new List<double>(Math.Min(vCount, 4096));
            var repFlowVols = new List<double>(Math.Min(vCount, 4096));
            var repSepAngles = new List<double>(Math.Min(vCount, 4096));

            double MinMergeRadius(double rRep) => Math.Max(ConsolidationRadiusFactor * rRep, ConsolidationMinDiagFactor * normDiag);

            if (!useConsolidation) {
                for (int oi = 0; oi < vCount; ++oi) {
                    int sIdx = validOrder[oi];
                    if (sIdx >= triSeedCount)
                        continue;
                    RawBall rb = rawBalls[sIdx];
                    int k = repCenters.Count;
                    seedToRep[sIdx] = k;
                    repCenters.Add(rb.Center);
                    repRadii.Add(rb.Radius);
                    repContacts.Add(new List<Vector3d> { rb.P, rb.Q });
                    double flow = rb.Area * Math.Max(0.0, Vector3d.Dot(rb.P - rb.Center, rb.N));
                    repFootprints.Add(rb.Area);
                    repFlowVols.Add(Math.Min(flow, (4.0 / 3.0) * Math.PI * rb.Radius * rb.Radius * rb.Radius));
                    repSepAngles.Add(rb.SepDeg);
                }
            } else {
                // Pass 2a: Dynamic Point BVH for greedy descending-radius representative selection.
                var cPosX = new double[vCount];
                var cPosY = new double[vCount];
                var cPosZ = new double[vCount];
                var cRad = new double[vCount];
                var cRho = new double[vCount];
                var cSearchPad = new double[vCount];
                var cRepId = new int[vCount];
                Array.Fill(cRepId, -1);
                var pOrder = new int[vCount];
                var pSortKeys = new double[vCount];

                for (int oi = 0; oi < vCount; ++oi) {
                    RawBall rb = rawBalls[validOrder[oi]];
                    cPosX[oi] = rb.Center.x;
                    cPosY[oi] = rb.Center.y;
                    cPosZ[oi] = rb.Center.z;
                    cRad[oi] = rb.Radius;
                    cRho[oi] = MinMergeRadius(rb.Radius);
                    cSearchPad[oi] = Math.Max(cRho[oi], SwallowScaleFactor * rb.Radius);
                    pOrder[oi] = oi;
                }

                int maxBvh = 2 * vCount + 4;
                var pParent = new int[maxBvh];
                var pLeft = new int[maxBvh];
                var pRight = new int[maxBvh];
                var pCount = new int[maxBvh];
                var pLeafOfItem = new int[vCount];
                var aMinX = new double[maxBvh];
                var aMinY = new double[maxBvh];
                var aMinZ = new double[maxBvh];
                var aMaxX = new double[maxBvh];
                var aMaxY = new double[maxBvh];
                var aMaxZ = new double[maxBvh];
                var aMaxSearchPad = new double[maxBvh];
                var aActiveCnt = new int[maxBvh];
                int bvhNodes = 0;

                int BuildDynBvh(int start, int count, int parent)
                {
                    int nodeId = bvhNodes++;
                    pParent[nodeId] = parent;
                    aMinX[nodeId] = double.PositiveInfinity;
                    aMinY[nodeId] = double.PositiveInfinity;
                    aMinZ[nodeId] = double.PositiveInfinity;
                    aMaxX[nodeId] = double.NegativeInfinity;
                    aMaxY[nodeId] = double.NegativeInfinity;
                    aMaxZ[nodeId] = double.NegativeInfinity;
                    aMaxSearchPad[nodeId] = 0.0;
                    aActiveCnt[nodeId] = 0;

                    if (count <= 16) {
                        pLeft[nodeId] = start;
                        pCount[nodeId] = count;
                        for (int idx = start; idx < start + count; ++idx)
                            pLeafOfItem[pOrder[idx]] = nodeId;
                        return nodeId;
                    }

                    double bMinX = double.PositiveInfinity, bMinY = double.PositiveInfinity, bMinZ = double.PositiveInfinity;
                    double bMaxX = double.NegativeInfinity, bMaxY = double.NegativeInfinity, bMaxZ = double.NegativeInfinity;
                    int end = start + count;
                    for (int idx = start; idx < end; ++idx) {
                        int j = pOrder[idx];
                        if (cPosX[j] < bMinX) bMinX = cPosX[j];
                        if (cPosX[j] > bMaxX) bMaxX = cPosX[j];
                        if (cPosY[j] < bMinY) bMinY = cPosY[j];
                        if (cPosY[j] > bMaxY) bMaxY = cPosY[j];
                        if (cPosZ[j] < bMinZ) bMinZ = cPosZ[j];
                        if (cPosZ[j] > bMaxZ) bMaxZ = cPosZ[j];
                    }
                    double spanX = bMaxX - bMinX, spanY = bMaxY - bMinY, spanZ = bMaxZ - bMinZ;
                    double maxSpan = Math.Max(spanX, Math.Max(spanY, spanZ));
                    if (maxSpan > 0.0) {
                        double[] coord = spanX >= spanY && spanX >= spanZ ? cPosX
                                       : (spanY >= spanZ ? cPosY : cPosZ);
                        for (int idx = start; idx < end; ++idx)
                            pSortKeys[idx] = coord[pOrder[idx]];
                        Array.Sort(pSortKeys, pOrder, start, count);
                    }
                    int mid = count / 2;
                    pCount[nodeId] = 0;
                    pLeft[nodeId] = BuildDynBvh(start, mid, nodeId);
                    pRight[nodeId] = BuildDynBvh(start + mid, count - mid, nodeId);
                    return nodeId;
                }

                int dynRoot = BuildDynBvh(0, vCount, -1);
                var bvhStack = new int[256];
                var candReps = new List<(double DistSq, int RepK)>(16);

                for (int oi = 0; oi < vCount; ++oi) {
                    int sIdx = validOrder[oi];
                    Vector3d ciPos = rawBalls[sIdx].Center;
                    double rQuery = cRad[oi];
                    double vx = ciPos.x, vy = ciPos.y, vz = ciPos.z;

                    bool merged = false;
                    candReps.Clear();
                    int sp = 0;
                    bvhStack[sp++] = dynRoot;
                    while (sp > 0 && !merged) {
                        int bn = bvhStack[--sp];
                        if (aActiveCnt[bn] == 0)
                            continue;
                        double pad = aMaxSearchPad[bn] + 1e-12;
                        if (vx < aMinX[bn] - pad || vx > aMaxX[bn] + pad ||
                            vy < aMinY[bn] - pad || vy > aMaxY[bn] + pad ||
                            vz < aMinZ[bn] - pad || vz > aMaxZ[bn] + pad)
                            continue;

                        int cnt = pCount[bn];
                        if (cnt > 0) {
                            int s = pLeft[bn];
                            for (int idx = s; idx < s + cnt; ++idx) {
                                int j = pOrder[idx];
                                int rk = cRepId[j];
                                if (rk < 0) continue;
                                double rK = cRad[j];
                                double rho = cRho[j];
                                double swallowMaxD = rQuery <= rK ? SwallowScaleFactor * rK - rQuery : 0.0;
                                double boxBound = Math.Max(rho, swallowMaxD) + 1e-12;
                                double dx = vx - cPosX[j];
                                if (dx > boxBound || dx < -boxBound) continue;
                                double dy = vy - cPosY[j];
                                if (dy > boxBound || dy < -boxBound) continue;
                                double dz = vz - cPosZ[j];
                                if (dz > boxBound || dz < -boxBound) continue;
                                double dSq = dx * dx + dy * dy + dz * dz;
                                if (dSq <= rho * rho || (rQuery <= rK && Math.Sqrt(dSq) + rQuery <= SwallowScaleFactor * rK)) {
                                    bool strictlyInsideEmptyBall = rK > 100.0 * shrinkTol && dSq < (0.98 * rK) * (0.98 * rK);
                                    if (!useSurfaceGuard || strictlyInsideEmptyBall) {
                                        merged = true;
                                        break;
                                    }
                                    candReps.Add((dSq, rk));
                                }
                            }
                        } else {
                            int L = pLeft[bn], R = pRight[bn];
                            if (aActiveCnt[L] > 0) bvhStack[sp++] = L;
                            if (aActiveCnt[R] > 0) bvhStack[sp++] = R;
                        }
                    }

                    if (!merged && candReps.Count > 0) {
                        candReps.Sort((a, b) => {
                            int c = a.DistSq.CompareTo(b.DistSq);
                            return c != 0 ? c : a.RepK.CompareTo(b.RepK);
                        });
                        for (int m = 0; m < candReps.Count; ++m) {
                            int rk = candReps[m].RepK;
                            double dSq = candReps[m].DistSq;
                            double rK = repRadii[rk];
                            bool strictlyInsideEmptyBall = rK > 100.0 * shrinkTol && dSq < (0.98 * rK) * (0.98 * rK);
                            if (!useSurfaceGuard || strictlyInsideEmptyBall || !SegmentHitsSurface(ciPos, repCenters[rk])) {
                                merged = true;
                                break;
                            }
                        }
                    }

                    if (merged)
                        continue;

                    // Reject exterior balls spawned by folded/noisy surface triangles on closed manifold meshes before spawning a representative.
                    if ((rawBalls[sIdx].UsedFallback || (solidBetti.IsManifold && solidBetti.Betti0 > 0)) && tree.WindingNumber(ciPos) <= 0.5) {
                        rawBalls[sIdx].Valid = false;
                        continue;
                    }

                    int newK = repCenters.Count;
                    cRepId[oi] = newK;
                    repCenters.Add(ciPos);
                    repRadii.Add(cRad[oi]);
                    repContacts.Add(new List<Vector3d>(8));
                    repFootprints.Add(0.0);
                    repFlowVols.Add(0.0);
                    repSepAngles.Add(0.0);
                    seedToRep[sIdx] = newK;

                    int cur = pLeafOfItem[oi];
                    while (cur >= 0) {
                        aActiveCnt[cur]++;
                        if (vx < aMinX[cur]) aMinX[cur] = vx;
                        if (vx > aMaxX[cur]) aMaxX[cur] = vx;
                        if (vy < aMinY[cur]) aMinY[cur] = vy;
                        if (vy > aMaxY[cur]) aMaxY[cur] = vy;
                        if (vz < aMinZ[cur]) aMinZ[cur] = vz;
                        if (vz > aMaxZ[cur]) aMaxZ[cur] = vz;
                        if (cSearchPad[oi] > aMaxSearchPad[cur]) aMaxSearchPad[cur] = cSearchPad[oi];
                        cur = pParent[cur];
                    }
                }

                // Pass 2b: Nearest-representative Voronoi assignment using static BVH over all K representatives.
                int K = repCenters.Count;
                if (K == 0) {
                    res.ExtractMs = sw.Elapsed.TotalMilliseconds;
                    return res;
                }

                var rPosX = new double[K];
                var rPosY = new double[K];
                var rPosZ = new double[K];
                var rRad = new double[K];
                var rRho = new double[K];
                var rSearchPad = new double[K];
                var rOrder = new int[K];
                var rSortKeys = new double[K];
                for (int k = 0; k < K; ++k) {
                    rPosX[k] = repCenters[k].x;
                    rPosY[k] = repCenters[k].y;
                    rPosZ[k] = repCenters[k].z;
                    rRad[k] = repRadii[k];
                    rRho[k] = MinMergeRadius(repRadii[k]);
                    rSearchPad[k] = Math.Max(rRho[k], SwallowScaleFactor * rRad[k]);
                    rOrder[k] = k;
                }

                int maxRBvh = 2 * K + 4;
                var rbMinX = new double[maxRBvh];
                var rbMinY = new double[maxRBvh];
                var rbMinZ = new double[maxRBvh];
                var rbMaxX = new double[maxRBvh];
                var rbMaxY = new double[maxRBvh];
                var rbMaxZ = new double[maxRBvh];
                var rbMaxR = new double[maxRBvh];
                var rbMaxSearchPad = new double[maxRBvh];
                var rbLeft = new int[maxRBvh];
                var rbRight = new int[maxRBvh];
                var rbCount = new int[maxRBvh];
                int rBvhNodes = 0;

                int BuildStaticRepBvh(int start, int count)
                {
                    int nodeId = rBvhNodes++;
                    double bMinX = double.PositiveInfinity, bMinY = double.PositiveInfinity, bMinZ = double.PositiveInfinity;
                    double bMaxX = double.NegativeInfinity, bMaxY = double.NegativeInfinity, bMaxZ = double.NegativeInfinity;
                    double bMaxR = 0.0;
                    double bMaxPad = 0.0;
                    int end = start + count;
                    for (int idx = start; idx < end; ++idx) {
                        int k = rOrder[idx];
                        if (rPosX[k] < bMinX) bMinX = rPosX[k];
                        if (rPosX[k] > bMaxX) bMaxX = rPosX[k];
                        if (rPosY[k] < bMinY) bMinY = rPosY[k];
                        if (rPosY[k] > bMaxY) bMaxY = rPosY[k];
                        if (rPosZ[k] < bMinZ) bMinZ = rPosZ[k];
                        if (rPosZ[k] > bMaxZ) bMaxZ = rPosZ[k];
                        if (rRad[k] > bMaxR) bMaxR = rRad[k];
                        if (rSearchPad[k] > bMaxPad) bMaxPad = rSearchPad[k];
                    }
                    rbMinX[nodeId] = bMinX; rbMaxX[nodeId] = bMaxX;
                    rbMinY[nodeId] = bMinY; rbMaxY[nodeId] = bMaxY;
                    rbMinZ[nodeId] = bMinZ; rbMaxZ[nodeId] = bMaxZ;
                    rbMaxR[nodeId] = bMaxR;
                    rbMaxSearchPad[nodeId] = bMaxPad;

                    if (count <= 16) {
                        rbLeft[nodeId] = start;
                        rbCount[nodeId] = count;
                        return nodeId;
                    }

                    double spanX = bMaxX - bMinX, spanY = bMaxY - bMinY, spanZ = bMaxZ - bMinZ;
                    double maxSpan = Math.Max(spanX, Math.Max(spanY, spanZ));
                    if (maxSpan > 0.0) {
                        double[] coord = spanX >= spanY && spanX >= spanZ ? rPosX
                                       : (spanY >= spanZ ? rPosY : rPosZ);
                        for (int idx = start; idx < end; ++idx)
                            rSortKeys[idx] = coord[rOrder[idx]];
                        Array.Sort(rSortKeys, rOrder, start, count);
                    }
                    int mid = count / 2;
                    rbCount[nodeId] = 0;
                    rbLeft[nodeId] = BuildStaticRepBvh(start, mid);
                    rbRight[nodeId] = BuildStaticRepBvh(start + mid, count - mid);
                    return nodeId;
                }

                int rRoot = BuildStaticRepBvh(0, K);

                void AssignPass2bSeed(int oi, int[] localStack, List<(double DistSq, int RepK)> localCandReps)
                {
                    int sIdx = validOrder[oi];
                    RawBall rb = rawBalls[sIdx];
                    if (!rb.Valid || seedToRep[sIdx] >= 0 || sIdx >= triSeedCount)
                        return;

                    int assignedK = -1;
                    Vector3d ciPos = rb.Center;
                    double rQuery = rb.Radius;
                    double vx = ciPos.x, vy = ciPos.y, vz = ciPos.z;
                    localCandReps.Clear();
                    int sp = 0;
                    localStack[sp++] = rRoot;
                    while (sp > 0) {
                        int bn = localStack[--sp];
                        double pad = rbMaxSearchPad[bn] + 1e-12;
                        if (vx < rbMinX[bn] - pad || vx > rbMaxX[bn] + pad ||
                            vy < rbMinY[bn] - pad || vy > rbMaxY[bn] + pad ||
                            vz < rbMinZ[bn] - pad || vz > rbMaxZ[bn] + pad)
                            continue;
                        int cnt = rbCount[bn];
                        if (cnt > 0) {
                            int s = rbLeft[bn];
                            for (int idx = s; idx < s + cnt; ++idx) {
                                int rk = rOrder[idx];
                                double rK = rRad[rk];
                                double rho = rRho[rk];
                                double swallowMaxD = rQuery <= rK ? SwallowScaleFactor * rK - rQuery : 0.0;
                                double boxBound = Math.Max(rho, swallowMaxD) + 1e-12;
                                double dx = vx - rPosX[rk];
                                if (dx > boxBound || dx < -boxBound) continue;
                                double dy = vy - rPosY[rk];
                                if (dy > boxBound || dy < -boxBound) continue;
                                double dz = vz - rPosZ[rk];
                                if (dz > boxBound || dz < -boxBound) continue;
                                double dSq = dx * dx + dy * dy + dz * dz;
                                if (dSq <= rho * rho || (rQuery <= rK && Math.Sqrt(dSq) + rQuery <= SwallowScaleFactor * rK))
                                    localCandReps.Add((dSq, rk));
                            }
                        } else {
                            localStack[sp++] = rbLeft[bn];
                            localStack[sp++] = rbRight[bn];
                        }
                    }

                    if (localCandReps.Count > 0) {
                        localCandReps.Sort((a, b) => {
                            int c = a.DistSq.CompareTo(b.DistSq);
                            return c != 0 ? c : a.RepK.CompareTo(b.RepK);
                        });
                        for (int m = 0; m < localCandReps.Count; ++m) {
                            int rk = localCandReps[m].RepK;
                            double dSq = localCandReps[m].DistSq;
                            double rK = repRadii[rk];
                            bool strictlyInside = rK > 100.0 * shrinkTol && dSq < (0.98 * rK) * (0.98 * rK);
                            if (!useSurfaceGuard || strictlyInside || !SegmentHitsSurface(ciPos, repCenters[rk])) {
                                assignedK = rk;
                                break;
                            }
                        }
                    }

                    if (assignedK < 0) {
                        // Nearest representative by ball surface proximity min(max(0, ||p - C_k|| - R_k)).
                        assignedK = FindNearestRepToPoint(rb.P, rRoot, rPosX, rPosY, rPosZ, rRad, rOrder, rbMinX, rbMinY, rbMinZ, rbMaxX, rbMaxY, rbMaxZ, rbMaxR, rbLeft, rbRight, rbCount);
                    }
                    seedToRep[sIdx] = assignedK;
                }

                if (ForceSerial || vCount < 128) {
                    for (int oi = 0; oi < vCount; ++oi)
                        AssignPass2bSeed(oi, bvhStack, candReps);
                } else {
                    Parallel.For(
                        0, vCount,
                        () => (new int[256], new List<(double DistSq, int RepK)>(16)),
                        (oi, state, loc) => {
                            AssignPass2bSeed(oi, loc.Item1, loc.Item2);
                            return loc;
                        },
                        _ => { });
                }

                for (int oi = 0; oi < vCount; ++oi) {
                    int sIdx = validOrder[oi];
                    RawBall rb = rawBalls[sIdx];
                    if (!rb.Valid)
                        continue;
                    int assignedK = seedToRep[sIdx];
                    if (assignedK >= 0) {
                        if (rb.Area > 0.0) {
                            repFootprints[assignedK] += rb.Area;
                            double radial = Math.Max(0.0, Vector3d.Dot(rb.P - repCenters[assignedK], rb.N));
                            repFlowVols[assignedK] += rb.Area * radial;
                        }
                        if (rb.SepDeg > repSepAngles[assignedK])
                            repSepAngles[assignedK] = rb.SepDeg;
                        repContacts[assignedK].Add(rb.P);
                        repContacts[assignedK].Add(rb.Q);
                    }
                }

                // Partition any invalid/degenerate seeds' surface area strictly so 100% of surface area is conserved.
                for (int sIdx = 0; sIdx < triSeedCount; ++sIdx) {
                    if (seedToRep[sIdx] >= 0)
                        continue;
                    SeedTri s = seeds[sIdx];
                    if (!(s.Area > 0.0))
                        continue;
                    int nearK = FindNearestRepToPoint(s.P, rRoot, rPosX, rPosY, rPosZ, rRad, rOrder, rbMinX, rbMinY, rbMinZ, rbMaxX, rbMaxY, rbMaxZ, rbMaxR, rbLeft, rbRight, rbCount);
                    if (nearK >= 0) {
                        seedToRep[sIdx] = nearK;
                        repFootprints[nearK] += s.Area;
                        double radial = s.N != Vector3d.Zero ? Math.Max(0.0, Vector3d.Dot(s.P - repCenters[nearK], s.N)) : 0.0;
                        repFlowVols[nearK] += s.Area * radial;
                    }
                }

                for (int k = 0; k < K; ++k) {
                    double rK = repRadii[k];
                    double sphereCap = (4.0 / 3.0) * Math.PI * rK * rK * rK;
                    if (repFlowVols[k] > sphereCap)
                        repFlowVols[k] = sphereCap;
                }

                // Compact away any representatives spawned by zero-area edge seeds that received zero surface area.
                bool anyZeroAreaRep = false;
                for (int k = 0; k < K; ++k) {
                    if (!(repFootprints[k] > 0.0)) { anyZeroAreaRep = true; break; }
                }
                if (anyZeroAreaRep) {
                    var keepCenters = new List<Vector3d>(K);
                    var keepRadii = new List<double>(K);
                    var keepContacts = new List<List<Vector3d>>(K);
                    var keepFootprints = new List<double>(K);
                    var keepFlowVols = new List<double>(K);
                    var keepSepAngles = new List<double>(K);
                    var oldToKeep = new int[K];
                    Array.Fill(oldToKeep, -1);
                    for (int k = 0; k < K; ++k) {
                        if (!(repFootprints[k] > 0.0)) continue;
                        oldToKeep[k] = keepCenters.Count;
                        keepCenters.Add(repCenters[k]);
                        keepRadii.Add(repRadii[k]);
                        keepContacts.Add(repContacts[k]);
                        keepFootprints.Add(repFootprints[k]);
                        keepFlowVols.Add(repFlowVols[k]);
                        keepSepAngles.Add(repSepAngles[k]);
                    }
                    repCenters = keepCenters;
                    repRadii = keepRadii;
                    repContacts = keepContacts;
                    repFootprints = keepFootprints;
                    repFlowVols = keepFlowVols;
                    repSepAngles = keepSepAngles;
                    for (int sIdx = 0; sIdx < triSeedCount; ++sIdx) {
                        int rk = seedToRep[sIdx];
                        if (rk >= 0) seedToRep[sIdx] = oldToKeep[rk];
                    }
                }
            }

            int repCount = repCenters.Count;
            if (repCount == 0) {
                res.Stage2ConsolidateMs = stage2Sw.Elapsed.TotalMilliseconds;
                res.BaseCollapseMs = collapseSw.Elapsed.TotalMilliseconds;
                res.ExtractMs = sw.Elapsed.TotalMilliseconds;
                return res;
            }

            // Compute exact contact miniball CircumradiusF per consolidated cluster (deterministic + 2^k bit-identical).
            var repCircumradii = new double[repCount];
            if (ForceSerial) {
                for (int k = 0; k < repCount; ++k)
                    repCircumradii[k] = ComputeContactCircumradius(repContacts[k], canonical);
            } else {
                Parallel.For(0, repCount, k => {
                    repCircumradii[k] = ComputeContactCircumradius(repContacts[k], canonical);
                });
            }

            res.Stage2ConsolidateMs = stage2Sw.Elapsed.TotalMilliseconds;
            var stage3Sw = Stopwatch.StartNew();

            // Stage 3: Build surface-crossing-free Medial 2-Complex (Rule E1 pullback + Rule E2 1.05-Gabriel + 3-cliques).
            var edgeSet = new HashSet<(int A, int B)>(repCount * 4);

            bool EdgePassesGuardRaw(int u, int v)
            {
                if (!useSurfaceGuard)
                    return true;
                Vector3d cu = repCenters[u], cv = repCenters[v];
                double ru = repRadii[u], rv = repRadii[v];
                double sumR = ru + rv;
                double d = cu.Distance(cv);
                if (Math.Min(ru, rv) > 100.0 * shrinkTol && d < 0.95 * sumR)
                    return true; // Segment lies strictly inside B_u U B_v (proven surface-crossing-free).
                return !SegmentHitsSurface(cu, cv);
            }

            var edgeGuardCache = new Dictionary<(int, int), bool>(repCount * 4);
            bool EdgePassesGuard(int u, int v)
            {
                if (!useSurfaceGuard)
                    return true;
                var key = u < v ? (u, v) : (v, u);
                if (edgeGuardCache.TryGetValue(key, out bool cached))
                    return cached;
                bool ok = EdgePassesGuardRaw(u, v);
                edgeGuardCache[key] = ok;
                return ok;
            }

            var faceGuardCache = new Dictionary<(int, int, int), bool>(repCount * 4);
            bool FacePassesGuard(int u, int v, int w)
            {
                if (!useSurfaceGuard)
                    return true;
                if (u > v) (u, v) = (v, u);
                if (v > w) (v, w) = (w, v);
                if (u > v) (u, v) = (v, u);
                var key = (u, v, w);
                if (faceGuardCache.TryGetValue(key, out bool cached))
                    return cached;
                Vector3d cu = repCenters[u], cv = repCenters[v], cw = repCenters[w];
                Vector3d g = (cu + cv + cw) / 3.0;
                double ru = repRadii[u], rv = repRadii[v], rw = repRadii[w];
                bool ok = (ru > 100.0 * shrinkTol && g.DistanceSquared(cu) < (0.98 * ru) * (0.98 * ru))
                    || (rv > 100.0 * shrinkTol && g.DistanceSquared(cv) < (0.98 * rv) * (0.98 * rv))
                    || (rw > 100.0 * shrinkTol && g.DistanceSquared(cw) < (0.98 * rw) * (0.98 * rw))
                    || (!SegmentHitsSurface(cu, 0.5 * (cv + cw))
                        && !SegmentHitsSurface(cv, 0.5 * (cw + cu))
                        && !SegmentHitsSurface(cw, 0.5 * (cu + cv)));
                faceGuardCache[key] = ok;
                return ok;
            }

            // Rule E1: Surface-pullback edges across shared sub-triangle edges and conformal boundary edges.
            var subEdgeToSeeds = new Dictionary<((long, long, long), (long, long, long)), List<int>>(triSeedCount * 2);
            void RegSubEdge((long, long, long) k1, (long, long, long) k2, int sIdx)
            {
                var key = CompareKey(k1, k2) <= 0 ? (k1, k2) : (k2, k1);
                if (!subEdgeToSeeds.TryGetValue(key, out var lst))
                    subEdgeToSeeds[key] = lst = new List<int>(2);
                lst.Add(sIdx);
            }
            for (int sIdx = 0; sIdx < triSeedCount; ++sIdx) {
                SeedTri s = seeds[sIdx];
                RegSubEdge(s.KeyA, s.KeyB, sIdx);
                RegSubEdge(s.KeyB, s.KeyC, sIdx);
                RegSubEdge(s.KeyC, s.KeyA, sIdx);
            }
            foreach (var kv in subEdgeToSeeds) {
                var lst = kv.Value;
                if (lst.Count < 2) continue;
                int s0 = lst[0];
                int r0 = seedToRep[s0];
                if (r0 < 0) continue;
                for (int i = 1; i < lst.Count; ++i) {
                    int r1 = seedToRep[lst[i]];
                    if (r1 >= 0 && r1 != r0) {
                        var ek = r0 < r1 ? (r0, r1) : (r1, r0);
                        if (!edgeSet.Contains(ek) && EdgePassesGuard(ek.Item1, ek.Item2))
                            edgeSet.Add(ek);
                    }
                }
            }
            // Also bridge any differing subdivision levels across original mesh edges cleanly via opposing closest-param matching.
            for (int eid = 0; eid < edgeSeedIncidence.Count; ++eid) {
                var lst = edgeSeedIncidence[eid];
                if (lst.Count < 2) continue;
                for (int i = 0; i < lst.Count; ++i) {
                    int tidI = lst[i].SrcTid;
                    int ra = seedToRep[lst[i].SeedIdx];
                    if (ra < 0) continue;
                    int bestJ = -1;
                    double bestDiff = double.PositiveInfinity;
                    for (int j = 0; j < lst.Count; ++j) {
                        if (lst[j].SrcTid == tidI) continue;
                        double dParam = Math.Abs(lst[j].Param - lst[i].Param);
                        if (dParam < bestDiff - 1e-12 || (Math.Abs(dParam - bestDiff) <= 1e-12 && lst[j].SeedIdx < lst[bestJ].SeedIdx)) {
                            bestDiff = dParam;
                            bestJ = j;
                        }
                    }
                    if (bestJ >= 0) {
                        int rb = seedToRep[lst[bestJ].SeedIdx];
                        if (rb >= 0 && rb != ra) {
                            var ek = ra < rb ? (ra, rb) : (rb, ra);
                            if (!edgeSet.Contains(ek) && EdgePassesGuard(ek.Item1, ek.Item2))
                                edgeSet.Add(ek);
                        }
                    }
                }
            }

            // Stage 3a: Vertex-star polygon triangulation around closed corner fans.
            {
                var cornerToSeeds = new Dictionary<(long, long, long), List<int>>(triSeedCount);
                void AddCornerSeed((long, long, long) k, int sIdx)
                {
                    if (!cornerToSeeds.TryGetValue(k, out var lst))
                        cornerToSeeds[k] = lst = new List<int>(6);
                    lst.Add(sIdx);
                }
                for (int sIdx = 0; sIdx < triSeedCount; ++sIdx) {
                    SeedTri s = seeds[sIdx];
                    AddCornerSeed(s.KeyA, sIdx);
                    AddCornerSeed(s.KeyB, sIdx);
                    AddCornerSeed(s.KeyC, sIdx);
                }

                var sortedCorners = cornerToSeeds.Keys.ToList();
                sortedCorners.Sort(CompareKey);

                void EmitSimpleCycle(List<int> rawCyc)
                {
                    if (rawCyc.Count < 3)
                        return;

                    var work = new Stack<List<int>>();
                    work.Push(rawCyc);
                    while (work.Count > 0) {
                        var cyc = work.Pop();
                        var cleaned = new List<int>(cyc.Count);
                        for (int i = 0; i < cyc.Count; ++i) {
                            if (cleaned.Count == 0 || cleaned[^1] != cyc[i])
                                cleaned.Add(cyc[i]);
                        }
                        while (cleaned.Count > 1 && cleaned[^1] == cleaned[0])
                            cleaned.RemoveAt(cleaned.Count - 1);
                        if (cleaned.Count < 3)
                            continue;

                        // Canonicalize cycle rotation/orientation before splitting.
                        int n = cleaned.Count;
                        int bestIdx = 0;
                        bool reverse = false;
                        for (int i = 0; i < n; ++i) {
                            int v = cleaned[i];
                            int vBest = cleaned[bestIdx];
                            int prevI = cleaned[(i + n - 1) % n], nextI = cleaned[(i + 1) % n];
                            int prevBest = cleaned[(bestIdx + n - 1) % n], nextBest = cleaned[(bestIdx + 1) % n];
                            bool revI = prevI < nextI;
                            int n1I = revI ? prevI : nextI, n2I = revI ? nextI : prevI;
                            int n1B = Math.Min(prevBest, nextBest), n2B = Math.Max(prevBest, nextBest);
                            if (v < vBest || (v == vBest && (n1I < n1B || (n1I == n1B && n2I < n2B)))) {
                                bestIdx = i;
                                reverse = revI;
                            }
                        }
                        var canon = new List<int>(n);
                        for (int step = 0; step < n; ++step) {
                            int idx = reverse ? (bestIdx - step + n) % n : (bestIdx + step) % n;
                            canon.Add(cleaned[idx]);
                        }

                        var firstSeen = new Dictionary<int, int>(n);
                        int dupI = -1, dupJ = -1;
                        for (int i = 0; i < n; ++i) {
                            if (firstSeen.TryGetValue(canon[i], out int prev)) {
                                dupI = prev;
                                dupJ = i;
                                break;
                            }
                            firstSeen[canon[i]] = i;
                        }
                        if (dupI >= 0) {
                            var sub1 = new List<int>(dupJ - dupI);
                            for (int i = dupI; i < dupJ; ++i) sub1.Add(canon[i]);
                            var sub2 = new List<int>(n - (dupJ - dupI));
                            for (int i = 0; i <= dupI; ++i) sub2.Add(canon[i]);
                            for (int i = dupJ + 1; i < n; ++i) sub2.Add(canon[i]);
                            work.Push(sub2);
                            work.Push(sub1);
                            continue;
                        }

                        if (canon.Count == 3) {
                            int a = canon[0], b = canon[1], c = canon[2];
                            if (EdgePassesGuard(a, b) && EdgePassesGuard(b, c) && EdgePassesGuard(a, c) && FacePassesGuard(a, b, c)) {
                                edgeSet.Add(a < b ? (a, b) : (b, a));
                                edgeSet.Add(b < c ? (b, c) : (c, b));
                                edgeSet.Add(a < c ? (a, c) : (c, a));
                            }
                            continue;
                        }

                        var poly = new List<int>(canon);
                        while (poly.Count >= 4) {
                            int m = poly.Count;
                            int bestEar = -1;
                            double bestChordSq = double.PositiveInfinity;
                            int bestLo = int.MaxValue, bestHi = int.MaxValue, bestMid = int.MaxValue;
                            for (int i = 0; i < m; ++i) {
                                int a = poly[i];
                                int b = poly[(i + 1) % m];
                                int c = poly[(i + 2) % m];
                                if (a == c || a == b || b == c) continue;
                                int lo = a < c ? a : c, hi = a < c ? c : a;
                                if (!edgeSet.Contains((lo, hi)) && !EdgePassesGuard(lo, hi))
                                    continue;
                                if (!EdgePassesGuard(a, b) || !EdgePassesGuard(b, c) || !FacePassesGuard(a, b, c))
                                    continue;
                                double dSq = repCenters[a].DistanceSquared(repCenters[c]);
                                if (dSq < bestChordSq - 1e-15 ||
                                    (Math.Abs(dSq - bestChordSq) <= 1e-15 && (lo < bestLo || (lo == bestLo && (hi < bestHi || (hi == bestHi && b < bestMid)))))) {
                                    bestChordSq = dSq;
                                    bestEar = (i + 1) % m;
                                    bestLo = lo;
                                    bestHi = hi;
                                    bestMid = b;
                                }
                            }
                            if (bestEar < 0)
                                break;
                            int prevIdx = (bestEar + m - 1) % m;
                            int nextIdx = (bestEar + 1) % m;
                            int va = poly[prevIdx], vb = poly[bestEar], vc = poly[nextIdx];
                            edgeSet.Add(va < vb ? (va, vb) : (vb, va));
                            edgeSet.Add(vb < vc ? (vb, vc) : (vc, vb));
                            edgeSet.Add(va < vc ? (va, vc) : (vc, va));
                            poly.RemoveAt(bestEar);
                        }
                        if (poly.Count == 3) {
                            int a = poly[0], b = poly[1], c = poly[2];
                            if (a != b && b != c && a != c &&
                                EdgePassesGuard(a, b) && EdgePassesGuard(b, c) && EdgePassesGuard(a, c) && FacePassesGuard(a, b, c)) {
                                edgeSet.Add(a < b ? (a, b) : (b, a));
                                edgeSet.Add(b < c ? (b, c) : (c, b));
                                edgeSet.Add(a < c ? (a, c) : (c, a));
                            }
                        }
                    }
                }

                for (int ci = 0; ci < sortedCorners.Count; ++ci) {
                    var vKey = sortedCorners[ci];
                    var incSeeds = cornerToSeeds[vKey];
                    if (incSeeds.Count < 3)
                        continue;

                    var spokes = new List<(int SeedIdx, (long, long, long) U, (long, long, long) V)>(incSeeds.Count);
                    for (int idx = 0; idx < incSeeds.Count; ++idx) {
                        int sIdx = incSeeds[idx];
                        SeedTri s = seeds[sIdx];
                        (long, long, long) k1, k2;
                        if (s.KeyA == vKey) { k1 = s.KeyB; k2 = s.KeyC; }
                        else if (s.KeyB == vKey) { k1 = s.KeyC; k2 = s.KeyA; }
                        else { k1 = s.KeyA; k2 = s.KeyB; }
                        if (k1 == vKey || k2 == vKey || k1 == k2)
                            continue;
                        if (CompareKey(k1, k2) > 0) (k1, k2) = (k2, k1);
                        spokes.Add((sIdx, k1, k2));
                    }
                    if (spokes.Count < 3)
                        continue;

                    spokes.Sort((x, y) => {
                        int cmp = CompareKey(x.U, y.U);
                        if (cmp != 0) return cmp;
                        cmp = CompareKey(x.V, y.V);
                        return cmp != 0 ? cmp : x.SeedIdx.CompareTo(y.SeedIdx);
                    });

                    var rayToSpokes = new Dictionary<(long, long, long), List<int>>(spokes.Count * 2);
                    for (int i = 0; i < spokes.Count; ++i) {
                        if (!rayToSpokes.TryGetValue(spokes[i].U, out var lu)) rayToSpokes[spokes[i].U] = lu = new List<int>(2);
                        lu.Add(i);
                        if (!rayToSpokes.TryGetValue(spokes[i].V, out var lv)) rayToSpokes[spokes[i].V] = lv = new List<int>(2);
                        lv.Add(i);
                    }

                    var visited = new bool[spokes.Count];
                    for (int start = 0; start < spokes.Count; ++start) {
                        if (visited[start]) continue;
                        var startRay = spokes[start].U;
                        var curRay = spokes[start].V;
                        if (rayToSpokes[startRay].Count < 2 || rayToSpokes[curRay].Count < 2)
                            continue;

                        visited[start] = true;
                        var ringReps = new List<int>(spokes.Count);
                        int rStart = seedToRep[spokes[start].SeedIdx];
                        if (rStart >= 0) ringReps.Add(rStart);

                        bool closed = false;
                        while (true) {
                            if (curRay == startRay) {
                                closed = true;
                                break;
                            }
                            if (!rayToSpokes.TryGetValue(curRay, out var adjSpokes))
                                break;
                            int nextSpoke = -1;
                            for (int k = 0; k < adjSpokes.Count; ++k) {
                                int cand = adjSpokes[k];
                                if (!visited[cand]) { nextSpoke = cand; break; }
                            }
                            if (nextSpoke < 0)
                                break;
                            visited[nextSpoke] = true;
                            int rNxt = seedToRep[spokes[nextSpoke].SeedIdx];
                            if (rNxt >= 0) ringReps.Add(rNxt);
                            curRay = spokes[nextSpoke].U == curRay ? spokes[nextSpoke].V : spokes[nextSpoke].U;
                        }
                        if (closed && ringReps.Count >= 3)
                            EmitSimpleCycle(ringReps);
                    }
                }
            }

            // Rule E2: Ball-overlap beta=1.05 Gabriel edges via static Point BVH.
            {
                var posX = new double[repCount];
                var posY = new double[repCount];
                var posZ = new double[repCount];
                var radii = new double[repCount];
                var order = new int[repCount];
                var sortKeys = new double[repCount];
                for (int k = 0; k < repCount; ++k) {
                    posX[k] = repCenters[k].x;
                    posY[k] = repCenters[k].y;
                    posZ[k] = repCenters[k].z;
                    radii[k] = repRadii[k];
                    order[k] = k;
                }

                int maxGBvh = 2 * repCount + 4;
                var gMinX = new double[maxGBvh];
                var gMinY = new double[maxGBvh];
                var gMinZ = new double[maxGBvh];
                var gMaxX = new double[maxGBvh];
                var gMaxY = new double[maxGBvh];
                var gMaxZ = new double[maxGBvh];
                var gMaxR = new double[maxGBvh];
                var gLeft = new int[maxGBvh];
                var gRight = new int[maxGBvh];
                var gCount = new int[maxGBvh];
                int gNodes = 0;

                int BuildRepBvh(int start, int count)
                {
                    int nodeId = gNodes++;
                    double bMinX = double.PositiveInfinity, bMinY = double.PositiveInfinity, bMinZ = double.PositiveInfinity;
                    double bMaxX = double.NegativeInfinity, bMaxY = double.NegativeInfinity, bMaxZ = double.NegativeInfinity;
                    double bMaxR = 0.0;
                    int end = start + count;
                    for (int idx = start; idx < end; ++idx) {
                        int k = order[idx];
                        if (posX[k] < bMinX) bMinX = posX[k];
                        if (posX[k] > bMaxX) bMaxX = posX[k];
                        if (posY[k] < bMinY) bMinY = posY[k];
                        if (posY[k] > bMaxY) bMaxY = posY[k];
                        if (posZ[k] < bMinZ) bMinZ = posZ[k];
                        if (posZ[k] > bMaxZ) bMaxZ = posZ[k];
                        if (radii[k] > bMaxR) bMaxR = radii[k];
                    }
                    gMinX[nodeId] = bMinX; gMaxX[nodeId] = bMaxX;
                    gMinY[nodeId] = bMinY; gMaxY[nodeId] = bMaxY;
                    gMinZ[nodeId] = bMinZ; gMaxZ[nodeId] = bMaxZ;
                    gMaxR[nodeId] = bMaxR;

                    if (count <= 16) {
                        gLeft[nodeId] = start;
                        gCount[nodeId] = count;
                        return nodeId;
                    }

                    double spanX = bMaxX - bMinX, spanY = bMaxY - bMinY, spanZ = bMaxZ - bMinZ;
                    double maxSpan = Math.Max(spanX, Math.Max(spanY, spanZ));
                    if (maxSpan > 0.0) {
                        double[] coord = spanX >= spanY && spanX >= spanZ ? posX
                                       : (spanY >= spanZ ? posY : posZ);
                        for (int idx = start; idx < end; ++idx)
                            sortKeys[idx] = coord[order[idx]];
                        Array.Sort(sortKeys, order, start, count);
                    }
                    int mid = count / 2;
                    gCount[nodeId] = 0;
                    gLeft[nodeId] = BuildRepBvh(start, mid);
                    gRight[nodeId] = BuildRepBvh(start + mid, count - mid);
                    return nodeId;
                }

                int gRoot = BuildRepBvh(0, repCount);
                double gabScale = 0.5 * GabrielBeta;

                static double BoxDistSq(double px, double py, double pz, double x0, double y0, double z0, double x1, double y1, double z1)
                {
                    double dx = px < x0 ? x0 - px : (px > x1 ? px - x1 : 0.0);
                    double dy = py < y0 ? y0 - py : (py > y1 ? py - y1 : 0.0);
                    double dz = pz < z0 ? z0 - pz : (pz > z1 ? pz - z1 : 0.0);
                    return dx * dx + dy * dy + dz * dz;
                }

                bool IsGabrielEmpty(int u, int v, double distUV, int[] localStk2)
                {
                    double mx = 0.5 * (posX[u] + posX[v]);
                    double my = 0.5 * (posY[u] + posY[v]);
                    double mz = 0.5 * (posZ[u] + posZ[v]);
                    double gr = gabScale * distUV;
                    double grSq = gr * gr;
                    int sp2 = 0;
                    localStk2[sp2++] = gRoot;
                    while (sp2 > 0) {
                        int bn = localStk2[--sp2];
                        if (mx < gMinX[bn] - gr || mx > gMaxX[bn] + gr ||
                            my < gMinY[bn] - gr || my > gMaxY[bn] + gr ||
                            mz < gMinZ[bn] - gr || mz > gMaxZ[bn] + gr)
                            continue;
                        int cnt = gCount[bn];
                        if (cnt > 0) {
                            int s = gLeft[bn];
                            for (int idx = s; idx < s + cnt; ++idx) {
                                int w = order[idx];
                                if (w == u || w == v) continue;
                                double dx = mx - posX[w];
                                if (dx >= gr || dx <= -gr) continue;
                                double dy = my - posY[w];
                                if (dy >= gr || dy <= -gr) continue;
                                double dz = mz - posZ[w];
                                if (dz >= gr || dz <= -gr) continue;
                                if (dx * dx + dy * dy + dz * dz < grSq)
                                    return false;
                            }
                        } else {
                            int L = gLeft[bn], R = gRight[bn];
                            double dlSq = BoxDistSq(mx, my, mz, gMinX[L], gMinY[L], gMinZ[L], gMaxX[L], gMaxY[L], gMaxZ[L]);
                            double drSq = BoxDistSq(mx, my, mz, gMinX[R], gMinY[R], gMinZ[R], gMaxX[R], gMaxY[R], gMaxZ[R]);
                            if (dlSq <= drSq) {
                                localStk2[sp2++] = R;
                                localStk2[sp2++] = L;
                            } else {
                                localStk2[sp2++] = L;
                                localStk2[sp2++] = R;
                            }
                        }
                    }
                    return true;
                }

                var e2Added = new List<int>[repCount];
                void ProcessRuleE2Vertex(int u, int[] stk1, int[] stk2)
                {
                    double ux = posX[u], uy = posY[u], uz = posZ[u], ur = radii[u];
                    List<int> localList = null;
                    int sp1 = 0;
                    stk1[sp1++] = gRoot;
                    while (sp1 > 0) {
                        int bn = stk1[--sp1];
                        double reach = ur + gMaxR[bn] + 1e-12;
                        if (ux < gMinX[bn] - reach || ux > gMaxX[bn] + reach ||
                            uy < gMinY[bn] - reach || uy > gMaxY[bn] + reach ||
                            uz < gMinZ[bn] - reach || uz > gMaxZ[bn] + reach)
                            continue;
                        int cnt = gCount[bn];
                        if (cnt > 0) {
                            int s = gLeft[bn];
                            for (int idx = s; idx < s + cnt; ++idx) {
                                int v = order[idx];
                                if (v <= u) continue;
                                double sumR = ur + radii[v];
                                double dx = posX[v] - ux;
                                if (dx > sumR || dx < -sumR) continue;
                                double dy = posY[v] - uy;
                                if (dy > sumR || dy < -sumR) continue;
                                double dz = posZ[v] - uz;
                                if (dz > sumR || dz < -sumR) continue;
                                double dSq = dx * dx + dy * dy + dz * dz;
                                if (dSq > sumR * sumR) continue;
                                double d = Math.Sqrt(dSq);
                                var ek = (u, v);
                                if (!edgeSet.Contains(ek) && IsGabrielEmpty(u, v, d, stk2) && EdgePassesGuardRaw(u, v))
                                    (localList ??= new List<int>(4)).Add(v);
                            }
                        } else {
                            stk1[sp1++] = gLeft[bn];
                            stk1[sp1++] = gRight[bn];
                        }
                    }
                    e2Added[u] = localList;
                }

                if (ForceSerial || repCount < 128) {
                    var stk1 = new int[256];
                    var stk2 = new int[256];
                    for (int u = 0; u < repCount; ++u)
                        ProcessRuleE2Vertex(u, stk1, stk2);
                } else {
                    Parallel.For(
                        0, repCount,
                        () => (new int[256], new int[256]),
                        (u, state, loc) => {
                            ProcessRuleE2Vertex(u, loc.Item1, loc.Item2);
                            return loc;
                        },
                        _ => { });
                }

                for (int u = 0; u < repCount; ++u) {
                    var list = e2Added[u];
                    if (list == null) continue;
                    for (int i = 0; i < list.Count; ++i)
                        edgeSet.Add((u, list[i]));
                }
            }

            bool IsPointInsideSolidBall(Vector3d pt, int a, int b, int c = -1)
            {
                if (!(solidBetti.IsManifold && solidBetti.Betti0 > 0))
                    return false;
                if (a >= 0) {
                    double rk = repRadii[a];
                    if (rk > 100.0 * shrinkTol && pt.DistanceSquared(repCenters[a]) < (0.95 * rk) * (0.95 * rk))
                        return true;
                }
                if (b >= 0) {
                    double rk = repRadii[b];
                    if (rk > 100.0 * shrinkTol && pt.DistanceSquared(repCenters[b]) < (0.95 * rk) * (0.95 * rk))
                        return true;
                }
                if (c >= 0) {
                    double rk = repRadii[c];
                    if (rk > 100.0 * shrinkTol && pt.DistanceSquared(repCenters[c]) < (0.95 * rk) * (0.95 * rk))
                        return true;
                }
                return false;
            }

            bool IsSegmentMidInsideSolidBalls(int p, int q)
            {
                if (!(solidBetti.IsManifold && solidBetti.Betti0 > 0))
                    return false;
                double rp = repRadii[p], rq = repRadii[q];
                if (Math.Min(rp, rq) > 100.0 * shrinkTol && repCenters[p].Distance(repCenters[q]) < 0.95 * (rp + rq))
                    return true;
                return IsPointInsideSolidBall(0.5 * (repCenters[p] + repCenters[q]), p, q);
            }

            // Stage 3b-i: Interior-guarded 4-cycle filling (restores planar quad diagonals blocked by beta=1.05 Gabriel, including thin sheets).
            {
                var symAdj = new List<int>[repCount];
                for (int i = 0; i < repCount; ++i)
                    symAdj[i] = new List<int>(6);
                foreach (var (a, b) in edgeSet) {
                    symAdj[a].Add(b);
                    symAdj[b].Add(a);
                }
                for (int i = 0; i < repCount; ++i)
                    symAdj[i].Sort();

                var pairCommon = new Dictionary<(int P, int Q), List<int>>(repCount);
                for (int u = 0; u < repCount; ++u) {
                    var nu = symAdj[u];
                    if (nu.Count < 2 || nu.Count > 64)
                        continue;
                    for (int i = 0; i < nu.Count; ++i) {
                        int p = nu[i];
                        for (int j = i + 1; j < nu.Count; ++j) {
                            int q = nu[j];
                            if (edgeSet.Contains((p, q)))
                                continue;
                            var key = (p, q);
                            if (!pairCommon.TryGetValue(key, out var common))
                                pairCommon[key] = common = new List<int>(2);
                            common.Add(u);
                        }
                    }
                }

                var candDiags = new List<(double DistSq, int P, int Q, List<int> ValidV)>(pairCommon.Count);
                foreach (var kv in pairCommon) {
                    var common = kv.Value;
                    if (common.Count < 2)
                        continue;
                    bool hasAnyNonEdgePair = false;
                    for (int i = 0; i < common.Count && !hasAnyNonEdgePair; ++i) {
                        int b = common[i];
                        for (int j = i + 1; j < common.Count; ++j) {
                            int d = common[j];
                            var bd = b < d ? (b, d) : (d, b);
                            if (!edgeSet.Contains(bd)) {
                                hasAnyNonEdgePair = true;
                                break;
                            }
                        }
                    }
                    if (!hasAnyNonEdgePair)
                        continue;
                    int p = kv.Key.P, q = kv.Key.Q;
                    if (!EdgePassesGuard(p, q))
                        continue;
                    if (useSurfaceGuard && !IsSegmentMidInsideSolidBalls(p, q) && tree.WindingNumber(0.5 * (repCenters[p] + repCenters[q])) <= 0.5)
                        continue;
                    var validV = new List<int>(common.Count);
                    foreach (int v in common) {
                        if (!FacePassesGuard(p, v, q))
                            continue;
                        Vector3d g = (repCenters[p] + repCenters[v] + repCenters[q]) / 3.0;
                        if (!useSurfaceGuard || IsPointInsideSolidBall(g, p, v, q) || tree.WindingNumber(g) > 0.5)
                            validV.Add(v);
                    }
                    if (validV.Count >= 2)
                        candDiags.Add((repCenters[p].DistanceSquared(repCenters[q]), p, q, validV));
                }

                candDiags.Sort((x, y) => {
                    int c = x.DistSq.CompareTo(y.DistSq);
                    if (c != 0) return c;
                    c = x.P.CompareTo(y.P);
                    return c != 0 ? c : x.Q.CompareTo(y.Q);
                });

                for (int idx = 0; idx < candDiags.Count; ++idx) {
                    var cand = candDiags[idx];
                    int p = cand.P, q = cand.Q;
                    if (edgeSet.Contains((p, q)))
                        continue;
                    var vv = cand.ValidV;
                    bool hasChordless4Cycle = false;
                    for (int i = 0; i < vv.Count && !hasChordless4Cycle; ++i) {
                        int b = vv[i];
                        for (int j = i + 1; j < vv.Count; ++j) {
                            int d = vv[j];
                            var bd = b < d ? (b, d) : (d, b);
                            if (!edgeSet.Contains(bd)) {
                                hasChordless4Cycle = true;
                                break;
                            }
                        }
                    }
                    if (hasChordless4Cycle)
                        edgeSet.Add((p, q));
                }
            }

            // Stage 3b-bridge: Isolated-component bridging via Kruskal MST + degree-0 dust folding.
            {
                int targetComp = Math.Max(1, solidBetti.Betti0);
                var uf = new int[repCount];
                var ufSize = new int[repCount];
                int InitUf()
                {
                    for (int i = 0; i < repCount; ++i) { uf[i] = i; ufSize[i] = 1; }
                    int comps = repCount;
                    foreach (var (a, b) in edgeSet) {
                        int ra = a; while (uf[ra] != ra) { uf[ra] = uf[uf[ra]]; ra = uf[ra]; }
                        int rb = b; while (uf[rb] != rb) { uf[rb] = uf[uf[rb]]; rb = uf[rb]; }
                        if (ra != rb) {
                            int lo = ra < rb ? ra : rb, hi = ra < rb ? rb : ra;
                            uf[hi] = lo;
                            ufSize[lo] += ufSize[hi];
                            comps--;
                        }
                    }
                    return comps;
                }
                int FindUf(int x) { while (uf[x] != x) { uf[x] = uf[uf[x]]; x = uf[x]; } return x; }

                int compCount = InitUf();
                if (compCount > targetComp && repCount > 1) {
                    var bPosX = new double[repCount];
                    var bPosY = new double[repCount];
                    var bPosZ = new double[repCount];
                    var bOrder = new int[repCount];
                    var bSortKeys = new double[repCount];
                    double maxRepR = 0.0;
                    for (int k = 0; k < repCount; ++k) {
                        bPosX[k] = repCenters[k].x;
                        bPosY[k] = repCenters[k].y;
                        bPosZ[k] = repCenters[k].z;
                        if (repRadii[k] > maxRepR) maxRepR = repRadii[k];
                        bOrder[k] = k;
                    }

                    int maxBBvh = 2 * repCount + 4;
                    var bbMinX = new double[maxBBvh];
                    var bbMaxX = new double[maxBBvh];
                    var bbMinY = new double[maxBBvh];
                    var bbMaxY = new double[maxBBvh];
                    var bbMinZ = new double[maxBBvh];
                    var bbMaxZ = new double[maxBBvh];
                    var bbLeft = new int[maxBBvh];
                    var bbRight = new int[maxBBvh];
                    var bbCount = new int[maxBBvh];
                    int bBvhNodes = 0;

                    int BuildBridgeBvh(int start, int count)
                    {
                        int nodeId = bBvhNodes++;
                        double mnX = double.PositiveInfinity, mnY = double.PositiveInfinity, mnZ = double.PositiveInfinity;
                        double mxX = double.NegativeInfinity, mxY = double.NegativeInfinity, mxZ = double.NegativeInfinity;
                        int end = start + count;
                        for (int idx = start; idx < end; ++idx) {
                            int k = bOrder[idx];
                            if (bPosX[k] < mnX) mnX = bPosX[k]; if (bPosX[k] > mxX) mxX = bPosX[k];
                            if (bPosY[k] < mnY) mnY = bPosY[k]; if (bPosY[k] > mxY) mxY = bPosY[k];
                            if (bPosZ[k] < mnZ) mnZ = bPosZ[k]; if (bPosZ[k] > mxZ) mxZ = bPosZ[k];
                        }
                        bbMinX[nodeId] = mnX; bbMaxX[nodeId] = mxX;
                        bbMinY[nodeId] = mnY; bbMaxY[nodeId] = mxY;
                        bbMinZ[nodeId] = mnZ; bbMaxZ[nodeId] = mxZ;
                        if (count <= 16) {
                            bbLeft[nodeId] = start;
                            bbCount[nodeId] = count;
                            return nodeId;
                        }
                        double spanX = mxX - mnX, spanY = mxY - mnY, spanZ = mxZ - mnZ;
                        if (Math.Max(spanX, Math.Max(spanY, spanZ)) > 0.0) {
                            double[] coord = spanX >= spanY && spanX >= spanZ ? bPosX : (spanY >= spanZ ? bPosY : bPosZ);
                            for (int idx = start; idx < end; ++idx)
                                bSortKeys[idx] = coord[bOrder[idx]];
                            Array.Sort(bSortKeys, bOrder, start, count);
                        }
                        int mid = count / 2;
                        bbCount[nodeId] = 0;
                        bbLeft[nodeId] = BuildBridgeBvh(start, mid);
                        bbRight[nodeId] = BuildBridgeBvh(start + mid, count - mid);
                        return nodeId;
                    }

                    int bRoot = BuildBridgeBvh(0, repCount);
                    var bStack = new int[256];
                    var nearCands = new List<(double DistSq, int V)>(64);

                    for (int bPass = 0; bPass < 2 && compCount > targetComp; ++bPass) {
                        var vRoot = new int[repCount];
                        for (int i = 0; i < repCount; ++i) vRoot[i] = FindUf(i);
                        int largestRoot = -1;
                        int largestSize = -1;
                        for (int i = 0; i < repCount; ++i) {
                            if (vRoot[i] == i && ufSize[i] > largestSize) {
                                largestSize = ufSize[i];
                                largestRoot = i;
                            }
                        }
                        var compHasCand = new bool[repCount];
                        var bridgeCands = new List<(double Gap, double Dist, int A, int B)>(repCount);

                        for (int u = 0; u < repCount; ++u) {
                            int ru = vRoot[u];
                            if (ru == largestRoot || ufSize[ru] >= repCount)
                                continue;
                            double ux = bPosX[u], uy = bPosY[u], uz = bPosZ[u];
                            double searchRad = Math.Max(4.0 * (repRadii[u] + maxRepR), 0.15 * normDiag);
                            double searchRadSq = searchRad * searchRad;

                            nearCands.Clear();
                            int sp = 0;
                            bStack[sp++] = bRoot;
                            while (sp > 0) {
                                int bn = bStack[--sp];
                                double pad = searchRad + 1e-12;
                                if (ux < bbMinX[bn] - pad || ux > bbMaxX[bn] + pad ||
                                    uy < bbMinY[bn] - pad || uy > bbMaxY[bn] + pad ||
                                    uz < bbMinZ[bn] - pad || uz > bbMaxZ[bn] + pad)
                                    continue;
                                int cnt = bbCount[bn];
                                if (cnt > 0) {
                                    int s = bbLeft[bn];
                                    for (int idx = s; idx < s + cnt; ++idx) {
                                        int v = bOrder[idx];
                                        if (vRoot[v] == ru) continue;
                                        double dx = bPosX[v] - ux; if (dx > searchRad || dx < -searchRad) continue;
                                        double dy = bPosY[v] - uy; if (dy > searchRad || dy < -searchRad) continue;
                                        double dz = bPosZ[v] - uz; if (dz > searchRad || dz < -searchRad) continue;
                                        double dSq = dx * dx + dy * dy + dz * dz;
                                        if (dSq <= searchRadSq)
                                            nearCands.Add((dSq, v));
                                    }
                                } else {
                                    bStack[sp++] = bbLeft[bn];
                                    bStack[sp++] = bbRight[bn];
                                }
                            }

                            nearCands.Sort((x, y) => {
                                int c = x.DistSq.CompareTo(y.DistSq);
                                return c != 0 ? c : x.V.CompareTo(y.V);
                            });

                            int kept = 0;
                            for (int i = 0; i < nearCands.Count && kept < 8 && i < 16; ++i) {
                                int v = nearCands[i].V;
                                if (!EdgePassesGuard(u, v))
                                    continue;
                                if (useSurfaceGuard && !IsSegmentMidInsideSolidBalls(u, v) && tree.WindingNumber(0.5 * (repCenters[u] + repCenters[v])) <= 0.5)
                                    continue;
                                double d = Math.Sqrt(nearCands[i].DistSq);
                                double gap = d - (repRadii[u] + repRadii[v]);
                                int a = Math.Min(u, v), b = Math.Max(u, v);
                                bridgeCands.Add((gap, d, a, b));
                                compHasCand[ru] = true;
                                kept++;
                            }
                        }

                        // Fallback full scan for tiny components (<= 4 nodes) with no local candidates.
                        for (int u = 0; u < repCount; ++u) {
                            int ru = vRoot[u];
                            if (ufSize[ru] > 4 || compHasCand[ru])
                                continue;
                            nearCands.Clear();
                            for (int v = 0; v < repCount; ++v) {
                                if (vRoot[v] != ru)
                                    nearCands.Add((repCenters[u].DistanceSquared(repCenters[v]), v));
                            }
                            nearCands.Sort((x, y) => {
                                int c = x.DistSq.CompareTo(y.DistSq);
                                return c != 0 ? c : x.V.CompareTo(y.V);
                            });
                            for (int i = 0; i < nearCands.Count && i < 16; ++i) {
                                int v = nearCands[i].V;
                                if (!EdgePassesGuard(u, v))
                                    continue;
                                if (useSurfaceGuard && !IsSegmentMidInsideSolidBalls(u, v) && tree.WindingNumber(0.5 * (repCenters[u] + repCenters[v])) <= 0.5)
                                    continue;
                                double d = Math.Sqrt(nearCands[i].DistSq);
                                double gap = d - (repRadii[u] + repRadii[v]);
                                int a = Math.Min(u, v), b = Math.Max(u, v);
                                bridgeCands.Add((gap, d, a, b));
                                break;
                            }
                        }

                        if (bridgeCands.Count == 0)
                            break;

                        bridgeCands.Sort((x, y) => {
                            int c = x.Gap.CompareTo(y.Gap);
                            if (c != 0) return c;
                            c = x.Dist.CompareTo(y.Dist);
                            if (c != 0) return c;
                            c = x.A.CompareTo(y.A);
                            return c != 0 ? c : x.B.CompareTo(y.B);
                        });

                        bool added = false;
                        for (int i = 0; i < bridgeCands.Count && compCount > targetComp; ++i) {
                            var cand = bridgeCands[i];
                            int ra = FindUf(cand.A), rb = FindUf(cand.B);
                            if (ra == rb) continue;
                            edgeSet.Add((cand.A, cand.B));
                            int lo = ra < rb ? ra : rb, hi = ra < rb ? rb : ra;
                            uf[hi] = lo;
                            ufSize[lo] += ufSize[hi];
                            compCount--;
                            added = true;
                        }
                        if (!added)
                            break;
                    }
                }

                // Fold remaining degree-0 isolated dust vertices into nearest positive-degree representative.
                compCount = InitUf();
                if (compCount > targetComp && repCount > 1) {
                    var deg = new int[repCount];
                    foreach (var (a, b) in edgeSet) {
                        deg[a]++;
                        deg[b]++;
                    }
                    bool hasPosDeg = false, hasZeroDeg = false;
                    for (int i = 0; i < repCount; ++i) {
                        if (deg[i] > 0) hasPosDeg = true;
                        else hasZeroDeg = true;
                    }
                    if (hasPosDeg && hasZeroDeg) {
                        var vDropped = new bool[repCount];
                        bool anyDropped = false;
                        for (int u = 0; u < repCount && compCount > targetComp; ++u) {
                            if (deg[u] != 0) continue;
                            int bestV = -1;
                            double bestDistSq = double.PositiveInfinity;
                            for (int v = 0; v < repCount; ++v) {
                                if (deg[v] <= 0) continue;
                                double dSq = repCenters[u].DistanceSquared(repCenters[v]);
                                if (dSq < bestDistSq) {
                                    bestDistSq = dSq;
                                    bestV = v;
                                }
                            }
                            if (bestV >= 0) {
                                repFootprints[bestV] += repFootprints[u];
                                repFlowVols[bestV] += repFlowVols[u];
                                vDropped[u] = true;
                                anyDropped = true;
                                compCount--;
                            }
                        }
                        if (anyDropped) {
                            var newCenters = new List<Vector3d>(repCount);
                            var newRadii = new List<double>(repCount);
                            var newFootprints = new List<double>(repCount);
                            var newFlowVols = new List<double>(repCount);
                            var newCircum = new List<double>(repCount);
                            var newSepAngles = new List<double>(repCount);
                            var mapIdx = new int[repCount];
                            Array.Fill(mapIdx, -1);
                            for (int i = 0; i < repCount; ++i) {
                                if (vDropped[i]) continue;
                                mapIdx[i] = newCenters.Count;
                                newCenters.Add(repCenters[i]);
                                newRadii.Add(repRadii[i]);
                                newFootprints.Add(repFootprints[i]);
                                newFlowVols.Add(repFlowVols[i]);
                                newCircum.Add(repCircumradii[i]);
                                newSepAngles.Add(repSepAngles[i]);
                            }
                            repCenters = newCenters;
                            repRadii = newRadii;
                            repFootprints = newFootprints;
                            repFlowVols = newFlowVols;
                            repCircumradii = newCircum.ToArray();
                            repSepAngles = newSepAngles;
                            repCount = repCenters.Count;

                            var newEdgeSet = new HashSet<(int A, int B)>(edgeSet.Count);
                            foreach (var (a, b) in edgeSet) {
                                int na = mapIdx[a], nb = mapIdx[b];
                                if (na >= 0 && nb >= 0 && na != nb)
                                    newEdgeSet.Add(na < nb ? (na, nb) : (nb, na));
                            }
                            edgeSet = newEdgeSet;
                            edgeGuardCache.Clear();
                            faceGuardCache.Clear();
                        }
                    }
                }
            }

            // Build sorted edge table + adjacency lists to enumerate 3-cliques deterministically.
            var sortedEdges = edgeSet.ToList();
            sortedEdges.Sort((x, y) => x.A != y.A ? x.A.CompareTo(y.A) : x.B.CompareTo(y.B));
            var edgeList = new List<MedialEdge>(sortedEdges.Count);
            var pairToEid = new Dictionary<(int, int), int>(sortedEdges.Count);
            var adjHi = new List<int>[repCount];
            for (int i = 0; i < repCount; ++i)
                adjHi[i] = new List<int>(6);

            for (int eid = 0; eid < sortedEdges.Count; ++eid) {
                var (a, b) = sortedEdges[eid];
                pairToEid[(a, b)] = eid;
                edgeList.Add(new MedialEdge { A = a, B = b, Length = repCenters[a].Distance(repCenters[b]) });
                adjHi[a].Add(b);
            }
            for (int i = 0; i < repCount; ++i)
                adjHi[i].Sort();

            // Enumerate 3-cliques (u < v < w).
            var faceTriples = new List<(int U, int V, int W)>();
            var faceSet = new HashSet<(int, int, int)>();
            var faceMap = new Dictionary<(int, int, int), int>();
            var rawFacePerims = new List<double>();
            var rawFaceMinR = new List<double>();

            for (int u = 0; u < repCount; ++u) {
                var nu = adjHi[u];
                for (int i = 0; i < nu.Count; ++i) {
                    int v = nu[i];
                    var nv = adjHi[v];
                    int iu = i + 1, iv = 0;
                    while (iu < nu.Count && iv < nv.Count) {
                        int a = nu[iu], b = nv[iv];
                        if (a == b) {
                            int w = a;
                            if (FacePassesGuard(u, v, w)) {
                                int fid = faceTriples.Count;
                                var key = (u, v, w);
                                faceTriples.Add(key);
                                faceSet.Add(key);
                                faceMap[key] = fid;
                                double perim = edgeList[pairToEid[(u, v)]].Length
                                             + edgeList[pairToEid[(v, w)]].Length
                                             + edgeList[pairToEid[(u, w)]].Length;
                                rawFacePerims.Add(perim);
                                rawFaceMinR.Add(Math.Min(repRadii[u], Math.Min(repRadii[v], repRadii[w])));
                            }
                            iu++; iv++;
                        } else if (a < b) {
                            iu++;
                        } else {
                            iv++;
                        }
                    }
                }
            }

            var nodeList = new List<MedialNode>(repCount);
            for (int k = 0; k < repCount; ++k) {
                nodeList.Add(new MedialNode {
                    Id = k,
                    Center = repCenters[k],
                    Radius = repRadii[k],
                    TetVolume = repFlowVols[k],
                    FootprintArea = repFootprints[k],
                    CircumradiusF = repCircumradii[k],
                    SeparationAngle = repSepAngles[k],
                    HasInteriorCircumcenter = true,
                    ContactSites = Array.Empty<int>()
                });
            }

            var preFaces = new List<MedialFace>(faceTriples.Count);
            for (int fid = 0; fid < faceTriples.Count; ++fid) {
                var (u, v, w) = faceTriples[fid];
                preFaces.Add(new MedialFace {
                    Id = fid,
                    VertexIds = new[] { u, v, w },
                    EdgeIds = new[] { pairToEid[(u, v)], pairToEid[(v, w)], pairToEid[(u, w)] }
                });
            }

            var preTopo = MedialPruningRunner.Compute2ComplexTopology(nodeList, edgeList, preFaces);
            res.RawInteriorTets = repCount;
            res.DelaunayCells = seedCount;
            res.RawPreNodes = repCount;
            res.RawPreEdges = edgeList.Count;
            res.RawPreFaces = preFaces.Count;
            res.RawPreSheets = preTopo.SheetCount;
            res.RawPreCurveBranches = preTopo.CurveBranches;
            res.RawPreRimChords = preTopo.RimChords;
            res.RawPreBranches = preTopo.SheetCount + (preTopo.CurveBranches - preTopo.RimChords);
            res.RawPreBetti0 = preTopo.Betti0;
            res.RawPreBetti1 = preTopo.Betti1;
            res.RawPreBetti2 = preTopo.Betti2;
            res.PartitionedFootprintArea = Math.ScaleB(repFootprints.Sum(), 2 * exp);

            // Stage 3c: Deterministic 4-clique 3-simplex Whitehead collapse + exact GF(2) Betti2 == 0 clearing,
            // followed by Stage 3b-ii Homology-Guided Interior Cycle Filler and ReduceBaseComplex.
            int nF = preFaces.Count;
            if (Mutant == ShrinkingBallMutantMode.Disable3SimplexCollapse) {
                var rawNodeItems = new List<(int OldId, MedialNode Node)>(repCount);
                for (int k = 0; k < repCount; ++k) rawNodeItems.Add((k, nodeList[k]));
                if (canonical) {
                    rawNodeItems.Sort((x, y) => {
                        int c = MedialPruningRunner.CompareVecLex(x.Node.Center, y.Node.Center);
                        return c != 0 ? c : x.OldId.CompareTo(y.OldId);
                    });
                }

                var rawOutNodes = new List<MedialNode>(repCount);
                int[] rawOldToNewV = new int[repCount];
                for (int i = 0; i < rawNodeItems.Count; ++i) {
                    rawOldToNewV[rawNodeItems[i].OldId] = i;
                    MedialNode nd = rawNodeItems[i].Node;
                    nd.Id = i;
                    rawOutNodes.Add(nd);
                }

                var rawOutEdgePairs = new List<(int A, int B)>(edgeList.Count);
                for (int eid = 0; eid < edgeList.Count; ++eid) {
                    MedialEdge e = edgeList[eid];
                    int na = rawOldToNewV[e.A], nb = rawOldToNewV[e.B];
                    rawOutEdgePairs.Add(na < nb ? (na, nb) : (nb, na));
                }
                if (canonical)
                    rawOutEdgePairs.Sort((x, y) => x.A != y.A ? x.A.CompareTo(y.A) : x.B.CompareTo(y.B));

                var rawOutEdges = new List<MedialEdge>(rawOutEdgePairs.Count);
                var rawOutPairToEid = new Dictionary<(int, int), int>(rawOutEdgePairs.Count);
                for (int eid = 0; eid < rawOutEdgePairs.Count; ++eid) {
                    var (a, b) = rawOutEdgePairs[eid];
                    rawOutPairToEid[(a, b)] = eid;
                    rawOutEdges.Add(new MedialEdge { A = a, B = b, Length = rawOutNodes[a].Center.Distance(rawOutNodes[b].Center) });
                }

                var rawOutFaces = new List<MedialFace>(nF);
                for (int fid = 0; fid < nF; ++fid) {
                    int[] ov = preFaces[fid].VertexIds;
                    int a = rawOldToNewV[ov[0]], b = rawOldToNewV[ov[1]], c = rawOldToNewV[ov[2]];
                    if (a > b) (a, b) = (b, a);
                    if (b > c) (b, c) = (c, b);
                    if (a > b) (a, b) = (b, a);
                    rawOutFaces.Add(new MedialFace {
                        VertexIds = new[] { a, b, c },
                        EdgeIds = new[] { rawOutPairToEid[(a, b)], rawOutPairToEid[(b, c)], rawOutPairToEid[(a, c)] }
                    });
                }
                if (canonical) {
                    rawOutFaces.Sort((x, y) => {
                        int c = x.VertexIds[0].CompareTo(y.VertexIds[0]);
                        if (c != 0) return c;
                        c = x.VertexIds[1].CompareTo(y.VertexIds[1]);
                        return c != 0 ? c : x.VertexIds[2].CompareTo(y.VertexIds[2]);
                    });
                }
                for (int i = 0; i < rawOutFaces.Count; ++i)
                    rawOutFaces[i].Id = i;

                collapseSw.Stop();
                res.BaseCollapseMs = collapseSw.Elapsed.TotalMilliseconds;
                res.Nodes = rawOutNodes;
                res.Edges = rawOutEdges;
                res.Faces = rawOutFaces;
                res.ExtractMs = sw.Elapsed.TotalMilliseconds;
                return res;
            }

            bool[] fAlive = new bool[nF];
            Array.Fill(fAlive, true);

            if (nF > 0) {
                // 1. Enumerate all 4-cliques (a < b < c < d) whose 4 faces exist in faceMap.
                var tets = new List<(int F0, int F1, int F2, int F3)>();
                var fTets = new List<int>[nF];
                for (int fid = 0; fid < nF; ++fid) fTets[fid] = new List<int>(2);

                for (int fid = 0; fid < nF; ++fid) {
                    var (a, b, c) = faceTriples[fid];
                    var nc = adjHi[c];
                    for (int idx = 0; idx < nc.Count; ++idx) {
                        int d = nc[idx];
                        if (faceMap.TryGetValue((a, b, d), out int fAbd)
                            && faceMap.TryGetValue((a, c, d), out int fAcd)
                            && faceMap.TryGetValue((b, c, d), out int fBcd)) {
                            int tid = tets.Count;
                            tets.Add((fid, fAbd, fAcd, fBcd));
                            fTets[fid].Add(tid);
                            fTets[fAbd].Add(tid);
                            fTets[fAcd].Add(tid);
                            fTets[fBcd].Add(tid);
                        }
                    }
                }

                if (tets.Count > 0) {
                    bool[] tetAlive = new bool[tets.Count];
                    Array.Fill(tetAlive, true);
                    int[] fTetCnt = new int[nF];
                    var pq = new PriorityQueue<(int Fid, int TetId), (double MinR, double NegPerim, int Fid)>();
                    for (int fid = 0; fid < nF; ++fid) {
                        fTetCnt[fid] = fTets[fid].Count;
                        if (fTetCnt[fid] == 1)
                            pq.Enqueue((fid, fTets[fid][0]), (rawFaceMinR[fid], -rawFacePerims[fid], fid));
                    }

                    void DropTetFromFace(int fOther, int tid)
                    {
                        fTetCnt[fOther]--;
                        if (!fAlive[fOther] || fTetCnt[fOther] != 1)
                            return;
                        foreach (int candT in fTets[fOther]) {
                            if (candT != tid && tetAlive[candT]) {
                                pq.Enqueue((fOther, candT), (rawFaceMinR[fOther], -rawFacePerims[fOther], fOther));
                                break;
                            }
                        }
                    }

                    while (pq.TryDequeue(out var entry, out _)) {
                        int fid = entry.Fid, tid = entry.TetId;
                        if (!fAlive[fid] || !tetAlive[tid] || fTetCnt[fid] != 1)
                            continue;
                        fAlive[fid] = false;
                        tetAlive[tid] = false;
                        var tf = tets[tid];
                        if (tf.F0 != fid) DropTetFromFace(tf.F0, tid);
                        if (tf.F1 != fid) DropTetFromFace(tf.F1, tid);
                        if (tf.F2 != fid) DropTetFromFace(tf.F2, tid);
                        if (tf.F3 != fid) DropTetFromFace(tf.F3, tid);
                    }
                }

                // 2. If solid has no interior voids (Betti2 == 0), eliminate any remaining non-clique closed 2-cycles
                //    via XOR-sum Whitehead 2->1 pre-peeling followed by GF(2) d_2-rank filtering on unpeeled core faces only.
                if (solidBetti.Betti2 == 0) {
                    int nEInit3c = edgeList.Count;
                    bool[] peelF = (bool[])fAlive.Clone();
                    bool[] peelE = new bool[nEInit3c];
                    int[] peCnt = new int[nEInit3c];
                    int[] peXor = new int[nEInit3c];
                    for (int fid = 0; fid < nF; ++fid) {
                        if (!peelF[fid]) continue;
                        int[] fe = preFaces[fid].EdgeIds;
                        for (int p = 0; p < 3; ++p) {
                            int e = fe[p];
                            peelE[e] = true;
                            peCnt[e]++;
                            peXor[e] ^= fid;
                        }
                    }
                    var pqE3c = new Queue<int>(nEInit3c);
                    for (int e = 0; e < nEInit3c; ++e) {
                        if (peelE[e] && peCnt[e] == 1) pqE3c.Enqueue(e);
                    }
                    while (pqE3c.Count > 0) {
                        int e = pqE3c.Dequeue();
                        if (!peelE[e] || peCnt[e] != 1) continue;
                        int fid = peXor[e];
                        if (fid < 0 || fid >= nF || !peelF[fid]) continue;
                        peelF[fid] = false;
                        peelE[e] = false;
                        int[] fe = preFaces[fid].EdgeIds;
                        for (int p = 0; p < 3; ++p) {
                            int e2 = fe[p];
                            if (e2 == e) continue;
                            peCnt[e2]--;
                            peXor[e2] ^= fid;
                            if (peelE[e2] && peCnt[e2] == 1) pqE3c.Enqueue(e2);
                        }
                    }

                    var coreFaceOrder = new List<int>(nF / 4 + 16);
                    for (int fid = 0; fid < nF; ++fid) {
                        if (peelF[fid]) coreFaceOrder.Add(fid);
                    }
                    if (coreFaceOrder.Count > 1) {
                        coreFaceOrder.Sort((x, y) => {
                            int c = rawFaceMinR[y].CompareTo(rawFaceMinR[x]);
                            if (c != 0) return c;
                            c = rawFacePerims[x].CompareTo(rawFacePerims[y]);
                            return c != 0 ? c : x.CompareTo(y);
                        });
                        var coreGf2 = new Dictionary<int, int[]>(Math.Max(16, coreFaceOrder.Count));
                        for (int i = 0; i < coreFaceOrder.Count; ++i) {
                            int fid = coreFaceOrder[i];
                            int[] col = (int[])preFaces[fid].EdgeIds.Clone();
                            Array.Sort(col);
                            bool independent = false;
                            while (col.Length > 0) {
                                int piv = col[0];
                                if (!coreGf2.TryGetValue(piv, out int[] pivCol)) {
                                    coreGf2[piv] = col;
                                    independent = true;
                                    break;
                                }
                                col = MedialPruningRunner.XorSortedArrays(col, pivCol);
                            }
                            if (!independent)
                                fAlive[fid] = false;
                        }
                    }
                }
            }

            // Stage 3b-ii: Homology-guided interior cycle filler (closes k=4..16 sheets holes when Betti1 > solidBetti1).
            var curEdges = new List<MedialEdge>(edgeList);
            var curPairToEid = new Dictionary<(int, int), int>(pairToEid);
            var curEdgeFaceCnt = new List<int>(edgeList.Count);
            var curAdj = new List<int>[repCount];
            for (int i = 0; i < repCount; ++i)
                curAdj[i] = new List<int>(6);
            for (int eid = 0; eid < curEdges.Count; ++eid) {
                curEdgeFaceCnt.Add(0);
                int ea = curEdges[eid].A, eb = curEdges[eid].B;
                curAdj[ea].Add(eb);
                curAdj[eb].Add(ea);
            }
            for (int i = 0; i < repCount; ++i)
                curAdj[i].Sort();

            var curFaces = new List<MedialFace>(nF);
            var curFaceSet = new HashSet<(int, int, int)>(nF);
            for (int fid = 0; fid < nF; ++fid) {
                if (!fAlive[fid]) continue;
                int[] fv = (int[])preFaces[fid].VertexIds.Clone();
                int[] fe = (int[])preFaces[fid].EdgeIds.Clone();
                curFaces.Add(new MedialFace { Id = curFaces.Count, VertexIds = fv, EdgeIds = fe });
                curFaceSet.Add((fv[0], fv[1], fv[2]));
                curEdgeFaceCnt[fe[0]]++;
                curEdgeFaceCnt[fe[1]]++;
                curEdgeFaceCnt[fe[2]]++;
            }

            var midTopo = MedialPruningRunner.Compute2ComplexTopology(nodeList, curEdges, curFaces);
            int curBetti1 = midTopo.Betti1;
            int targetBetti1 = Math.Max(0, solidBetti.Betti1);
            int cyclesFilled = 0;

            if (curBetti1 > targetBetti1 && curEdges.Count > 0) {
                // Build exact rank-ordered GF(2) core basis: XOR-sum Whitehead 2->1 peel on initial curFaces
                // assigns monotonic peel ranks to peeled edges so GF(2) elimination runs on unpeeled core faces only.
                int nEInit = curEdges.Count;
                int nFInit = curFaces.Count;
                int[] peelRank = new int[nEInit];
                int[] peelFaceE0 = new int[nFInit + 1];
                int[] peelFaceE1 = new int[nFInit + 1];
                int[] peelFaceE2 = new int[nFInit + 1];
                int peelCount = 0;

                bool[] pFAlive = new bool[nFInit];
                bool[] pEAlive = new bool[nEInit];
                int[] pECnt = new int[nEInit];
                int[] pEXor = new int[nEInit];
                Array.Fill(pFAlive, true);
                for (int fid = 0; fid < nFInit; ++fid) {
                    int[] fe = curFaces[fid].EdgeIds;
                    for (int p = 0; p < 3; ++p) {
                        int e = fe[p];
                        pEAlive[e] = true;
                        pECnt[e]++;
                        pEXor[e] ^= fid;
                    }
                }
                var peelQ = new Queue<int>(nEInit);
                for (int e = 0; e < nEInit; ++e) {
                    if (pEAlive[e] && pECnt[e] == 1) peelQ.Enqueue(e);
                }
                while (peelQ.Count > 0) {
                    int e = peelQ.Dequeue();
                    if (!pEAlive[e] || pECnt[e] != 1) continue;
                    int fid = pEXor[e];
                    if (fid < 0 || fid >= nFInit || !pFAlive[fid]) continue;
                    pFAlive[fid] = false;
                    pEAlive[e] = false;
                    peelCount++;
                    peelRank[e] = peelCount;
                    int[] fe = curFaces[fid].EdgeIds;
                    peelFaceE0[peelCount] = fe[0];
                    peelFaceE1[peelCount] = fe[1];
                    peelFaceE2[peelCount] = fe[2];
                    for (int p = 0; p < 3; ++p) {
                        int e2 = fe[p];
                        if (e2 == e) continue;
                        pECnt[e2]--;
                        pEXor[e2] ^= fid;
                        if (pEAlive[e2] && pECnt[e2] == 1) peelQ.Enqueue(e2);
                    }
                }

                var gf2CoreBasis = new Dictionary<int, int[]>(Math.Max(16, nFInit - peelCount));
                bool[] inCol = new bool[Math.Max(64, nEInit * 2)];
                var touched = new List<int>(64);
                var peelHeap = new PriorityQueue<int, int>();
                var coreList = new List<int>(32);

                int[] ReduceToCore(int[] inputEids)
                {
                    if (curEdges.Count > inCol.Length)
                        inCol = new bool[Math.Max(curEdges.Count * 2, inCol.Length * 2)];
                    touched.Clear();
                    coreList.Clear();

                    void Toggle(int e)
                    {
                        bool next = !inCol[e];
                        inCol[e] = next;
                        if (next) {
                            touched.Add(e);
                            if (e < nEInit) {
                                int r = peelRank[e];
                                if (r > 0) peelHeap.Enqueue(e, r);
                            }
                        }
                    }

                    for (int i = 0; i < inputEids.Length; ++i)
                        Toggle(inputEids[i]);

                    while (peelHeap.TryDequeue(out int pe, out int r)) {
                        if (!inCol[pe])
                            continue;
                        Toggle(peelFaceE0[r]);
                        Toggle(peelFaceE1[r]);
                        Toggle(peelFaceE2[r]);
                    }

                    for (int i = 0; i < touched.Count; ++i) {
                        int e = touched[i];
                        if (inCol[e]) {
                            inCol[e] = false;
                            coreList.Add(e);
                        }
                    }
                    if (coreList.Count == 0)
                        return Array.Empty<int>();
                    coreList.Sort();
                    int[] col = coreList.ToArray();
                    while (col.Length > 0) {
                        int piv = col[0];
                        if (!gf2CoreBasis.TryGetValue(piv, out int[] pivCol))
                            return col;
                        col = MedialPruningRunner.XorSortedArrays(col, pivCol);
                    }
                    return Array.Empty<int>();
                }

                bool IsCycleGf2Independent(int[] edgeColSorted) => ReduceToCore(edgeColSorted).Length > 0;

                void InsertFaceToGf2(int[] triEidsSorted)
                {
                    int[] col = ReduceToCore(triEidsSorted);
                    if (col.Length > 0)
                        gf2CoreBasis[col[0]] = col;
                }

                for (int fid = 0; fid < nFInit; ++fid) {
                    if (!pFAlive[fid]) continue;
                    int[] col = (int[])curFaces[fid].EdgeIds.Clone();
                    Array.Sort(col);
                    while (col.Length > 0) {
                        int piv = col[0];
                        if (!gf2CoreBasis.TryGetValue(piv, out int[] pivCol)) {
                            gf2CoreBasis[piv] = col;
                            break;
                        }
                        col = MedialPruningRunner.XorSortedArrays(col, pivCol);
                    }
                }

                int[] visStamp = new int[repCount];
                int[] parentArr = new int[repCount];
                int[] distArr = new int[repCount];
                int stamp = 0;
                var bfsQ = new Queue<int>(64);
                var backBuf = new List<int>(useSurfaceGuard ? 16 : 8);
                var bAdj = new List<int>[repCount];
                for (int i = 0; i < repCount; ++i)
                    bAdj[i] = new List<int>(4);
                var coreAdj = new List<int>[repCount];
                for (int i = 0; i < repCount; ++i)
                    coreAdj[i] = new List<int>(4);

                bool TryAdd3CycleFace(int c0, int c1, int c2)
                {
                    int ta = c0, tb = c1, tc = c2;
                    if (ta == tb || tb == tc || ta == tc) return false;
                    if (ta > tb) (ta, tb) = (tb, ta);
                    if (tb > tc) (tb, tc) = (tc, tb);
                    if (ta > tb) (ta, tb) = (tb, ta);
                    if (curFaceSet.Contains((ta, tb, tc)))
                        return false;
                    if (!curPairToEid.TryGetValue((ta, tb), out int e01)
                        || !curPairToEid.TryGetValue((tb, tc), out int e12)
                        || !curPairToEid.TryGetValue((ta, tc), out int e02))
                        return false;
                    var fCol = new[] { e01, e12, e02 };
                    Array.Sort(fCol);
                    if (!IsCycleGf2Independent(fCol))
                        return false;
                    if (!FacePassesGuard(ta, tb, tc))
                        return false;
                    Vector3d g = (repCenters[ta] + repCenters[tb] + repCenters[tc]) / 3.0;
                    if (useSurfaceGuard && !IsPointInsideSolidBall(g, ta, tb, tc) && tree.WindingNumber(g) <= 0.5)
                        return false;
                    curFaces.Add(new MedialFace {
                        Id = curFaces.Count,
                        VertexIds = new[] { ta, tb, tc },
                        EdgeIds = new[] { e01, e12, e02 }
                    });
                    curFaceSet.Add((ta, tb, tc));
                    curEdgeFaceCnt[e01]++;
                    curEdgeFaceCnt[e12]++;
                    curEdgeFaceCnt[e02]++;
                    InsertFaceToGf2(fCol);
                    return true;
                }

                for (int pass = 0; pass < 5 && curBetti1 > targetBetti1; ++pass) {
                    bool boundaryOnly = pass < 2;
                    bool mixedShortPass = pass == 2;
                    bool whiteheadCorePass = pass >= 3;
                    int passMaxLen = boundaryOnly
                        ? (useSurfaceGuard ? 12 : 8)
                        : (mixedShortPass ? 6 : (useSurfaceGuard ? 16 : 8));
                    int maxBfsDepth = passMaxLen - 2;
                    int baseEdgeCnt = curEdges.Count;
                    int maxVisits = boundaryOnly ? 2048 : (mixedShortPass ? 128 : 2048);

                    bool[] wEAlive = null;
                    List<int>[] bfsAdj = curAdj;
                    if (boundaryOnly) {
                        for (int i = 0; i < repCount; ++i)
                            bAdj[i].Clear();
                        for (int eid = 0; eid < baseEdgeCnt; ++eid) {
                            if (curEdgeFaceCnt[eid] > 1) continue;
                            int ea = curEdges[eid].A, eb = curEdges[eid].B;
                            bAdj[ea].Add(eb);
                            bAdj[eb].Add(ea);
                        }
                        for (int i = 0; i < repCount; ++i) {
                            if (bAdj[i].Count > 1) bAdj[i].Sort();
                        }
                        bfsAdj = bAdj;
                    } else if (whiteheadCorePass) {
                        int nW = repCount, eW = curEdges.Count, fW = curFaces.Count;
                        bool[] wVAlive = new bool[nW];
                        wEAlive = new bool[eW];
                        bool[] wFAlive = new bool[fW];
                        Array.Fill(wVAlive, true);
                        Array.Fill(wEAlive, true);
                        Array.Fill(wFAlive, true);
                        int[] wVDeg = new int[nW];
                        int[] wVEdgeXor = new int[nW];
                        for (int eid = 0; eid < eW; ++eid) {
                            int ea = curEdges[eid].A, eb = curEdges[eid].B;
                            wVDeg[ea]++; wVEdgeXor[ea] ^= eid;
                            wVDeg[eb]++; wVEdgeXor[eb] ^= eid;
                        }
                        int[] wVFaceCnt = new int[nW];
                        int[] wEFaceCnt = new int[eW];
                        int[] wEFaceXor = new int[eW];
                        for (int fid = 0; fid < fW; ++fid) {
                            int[] fv = curFaces[fid].VertexIds;
                            int[] fe = curFaces[fid].EdgeIds;
                            wVFaceCnt[fv[0]]++; wVFaceCnt[fv[1]]++; wVFaceCnt[fv[2]]++;
                            for (int p = 0; p < 3; ++p) {
                                int feid = fe[p];
                                wEFaceCnt[feid]++;
                                wEFaceXor[feid] ^= fid;
                            }
                        }

                        var wVq = new Queue<int>(nW);
                        var wEq = new Queue<int>(eW);
                        for (int vid = 0; vid < nW; ++vid)
                            if (wVFaceCnt[vid] == 0 && wVDeg[vid] == 1) wVq.Enqueue(vid);
                        for (int eid = 0; eid < eW; ++eid)
                            if (wEFaceCnt[eid] == 1) wEq.Enqueue(eid);

                        while (wVq.Count > 0 || wEq.Count > 0) {
                            while (wVq.Count > 0) {
                                int vid = wVq.Dequeue();
                                if (!wVAlive[vid] || wVFaceCnt[vid] != 0 || wVDeg[vid] != 1) continue;
                                int eid = wVEdgeXor[vid];
                                if (eid < 0 || eid >= eW || !wEAlive[eid] || wEFaceCnt[eid] != 0) continue;
                                int ea = curEdges[eid].A, eb = curEdges[eid].B;
                                int other = ea == vid ? eb : ea;
                                wVAlive[vid] = false;
                                wEAlive[eid] = false;
                                wVDeg[vid]--; wVEdgeXor[vid] ^= eid;
                                wVDeg[other]--; wVEdgeXor[other] ^= eid;
                                if (wVAlive[other] && wVFaceCnt[other] == 0 && wVDeg[other] == 1)
                                    wVq.Enqueue(other);
                            }
                            while (wEq.Count > 0) {
                                int eid = wEq.Dequeue();
                                if (!wEAlive[eid] || wEFaceCnt[eid] != 1) continue;
                                int fid = wEFaceXor[eid];
                                if (fid < 0 || fid >= fW || !wFAlive[fid]) continue;
                                int ea = curEdges[eid].A, eb = curEdges[eid].B;
                                wFAlive[fid] = false;
                                wEAlive[eid] = false;
                                wVDeg[ea]--; wVEdgeXor[ea] ^= eid;
                                wVDeg[eb]--; wVEdgeXor[eb] ^= eid;
                                int[] fv = curFaces[fid].VertexIds;
                                int[] fe = curFaces[fid].EdgeIds;
                                for (int p = 0; p < 3; ++p) {
                                    int feid = fe[p];
                                    wEFaceCnt[feid]--;
                                    wEFaceXor[feid] ^= fid;
                                }
                                for (int p = 0; p < 3; ++p)
                                    wVFaceCnt[fv[p]]--;
                                for (int p = 0; p < 3; ++p) {
                                    int feid = fe[p];
                                    if (wEAlive[feid] && wEFaceCnt[feid] == 1) wEq.Enqueue(feid);
                                }
                                for (int p = 0; p < 3; ++p) {
                                    int vx = fv[p];
                                    if (wVAlive[vx] && wVFaceCnt[vx] == 0 && wVDeg[vx] == 1)
                                        wVq.Enqueue(vx);
                                }
                            }
                        }

                        for (int i = 0; i < repCount; ++i)
                            coreAdj[i].Clear();
                        int coreEdgeCount = 0;
                        for (int eid = 0; eid < baseEdgeCnt; ++eid) {
                            if (!wEAlive[eid]) continue;
                            coreEdgeCount++;
                            int ea = curEdges[eid].A, eb = curEdges[eid].B;
                            coreAdj[ea].Add(eb);
                            coreAdj[eb].Add(ea);
                        }
                        for (int i = 0; i < repCount; ++i) {
                            if (coreAdj[i].Count > 1) coreAdj[i].Sort();
                        }
                        bfsAdj = coreAdj;
                        maxVisits = coreEdgeCount <= 2000 ? 2048 : (coreEdgeCount <= 8000 ? 512 : 192);
                    }

                    var candDict = new Dictionary<string, (int[] Canon, double Perim)>(256);

                    for (int edgeIdx = 0; edgeIdx < baseEdgeCnt; ++edgeIdx) {
                        if ((boundaryOnly || mixedShortPass) && curEdgeFaceCnt[edgeIdx] > 1)
                            continue;
                        if (wEAlive != null && !wEAlive[edgeIdx])
                            continue;
                        int u = curEdges[edgeIdx].A, v = curEdges[edgeIdx].B;
                        if (u == v) continue;

                        stamp++;
                        if (stamp == int.MaxValue) {
                            Array.Clear(visStamp, 0, visStamp.Length);
                            stamp = 1;
                        }
                        bfsQ.Clear();
                        visStamp[u] = stamp;
                        parentArr[u] = -1;
                        distArr[u] = 0;
                        bfsQ.Enqueue(u);
                        int visitedCount = 1;
                        bool capHit = false;

                        while (bfsQ.Count > 0 && !capHit) {
                            int x = bfsQ.Dequeue();
                            int dx = distArr[x];
                            if (dx >= maxBfsDepth)
                                continue;
                            var nx = bfsAdj[x];
                            for (int i = 0; i < nx.Count; ++i) {
                                int nb = nx[i];
                                if (nb == u || nb == v || visStamp[nb] == stamp)
                                    continue;
                                visStamp[nb] = stamp;
                                parentArr[nb] = x;
                                distArr[nb] = dx + 1;
                                bfsQ.Enqueue(nb);
                                visitedCount++;
                                if (visitedCount >= maxVisits) {
                                    capHit = true;
                                    break;
                                }
                            }
                        }

                        var nv = bfsAdj[v];
                        for (int i = 0; i < nv.Count; ++i) {
                            int w = nv[i];
                            if (w == u || visStamp[w] != stamp)
                                continue;
                            if (boundaryOnly) {
                                if (distArr[w] < 2)
                                    continue;
                            } else {
                                if (distArr[w] == 1) {
                                    int ta = u, tb = v, tc = w;
                                    if (ta > tb) (ta, tb) = (tb, ta);
                                    if (tb > tc) (tb, tc) = (tc, tb);
                                    if (ta > tb) (ta, tb) = (tb, ta);
                                    if (curFaceSet.Contains((ta, tb, tc)))
                                        continue;
                                } else if (distArr[w] < 1) {
                                    continue;
                                }
                            }

                            backBuf.Clear();
                            int cur = w;
                            while (cur >= 0) {
                                backBuf.Add(cur);
                                cur = parentArr[cur];
                            }
                            backBuf.Reverse();
                            backBuf.Add(v);

                            int k = backBuf.Count;
                            if (k < 3 || k > passMaxLen)
                                continue;

                            int minPos = 0;
                            for (int p = 1; p < k; ++p) {
                                if (backBuf[p] < backBuf[minPos])
                                    minPos = p;
                            }
                            bool dirRev = backBuf[(minPos + k - 1) % k] < backBuf[(minPos + 1) % k];
                            var canon = new int[k];
                            double perim = 0.0;
                            for (int p = 0; p < k; ++p)
                                canon[p] = backBuf[dirRev ? (minPos - p + k) % k : (minPos + p) % k];
                            for (int p = 0; p < k; ++p) {
                                int ca = canon[p], cb = canon[(p + 1) % k];
                                int lo = ca < cb ? ca : cb, hi = ca < cb ? cb : ca;
                                perim += curEdges[curPairToEid[(lo, hi)]].Length;
                            }
                            string cKey = string.Join(',', canon);
                            if (!candDict.ContainsKey(cKey))
                                candDict[cKey] = (canon, perim);
                        }
                    }

                    if (candDict.Count == 0) {
                        if (pass == 0) pass = 1;
                        else if (pass == 3) break;
                        continue;
                    }

                    var candList = new List<(int[] Canon, double Perim)>(candDict.Values);
                    candList.Sort((x, y) => {
                        int c = x.Canon.Length.CompareTo(y.Canon.Length);
                        if (c != 0) return c;
                        c = x.Perim.CompareTo(y.Perim);
                        if (c != 0) return c;
                        for (int i = 0; i < x.Canon.Length; ++i) {
                            c = x.Canon[i].CompareTo(y.Canon[i]);
                            if (c != 0) return c;
                        }
                        return 0;
                    });

                    int filledInPass = 0;
                    for (int ci = 0; ci < candList.Count && curBetti1 > targetBetti1; ++ci) {
                        int[] canon = candList[ci].Canon;
                        int k = canon.Length;
                        var cycEids = new int[k];
                        bool edgesOk = true;
                        for (int p = 0; p < k; ++p) {
                            int ca = canon[p], cb = canon[(p + 1) % k];
                            int lo = ca < cb ? ca : cb, hi = ca < cb ? cb : ca;
                            if (!curPairToEid.TryGetValue((lo, hi), out int ceid)) {
                                edgesOk = false;
                                break;
                            }
                            cycEids[p] = ceid;
                        }
                        if (!edgesOk) continue;
                        Array.Sort(cycEids);
                        if (!IsCycleGf2Independent(cycEids))
                            continue;

                        if (k == 3) {
                            if (TryAdd3CycleFace(canon[0], canon[1], canon[2])) {
                                curBetti1--;
                                cyclesFilled++;
                                filledInPass++;
                            }
                            continue;
                        }

                        var poly = new List<int>(canon);

                        // Strip any GF(2)-trivial ears across existing edges before chordless ear-clipping.
                        bool stripped = true;
                        while (poly.Count >= 4 && stripped) {
                            stripped = false;
                            int m = poly.Count;
                            int bestRemIdx = -1;
                            bool dropTwo = false;
                            int bestLo = int.MaxValue, bestHi = int.MaxValue, bestMid = int.MaxValue;
                            for (int i = 0; i < m; ++i) {
                                int idxMid = (i + 1) % m;
                                int idxC = (i + 2) % m;
                                int a = poly[i], b = poly[idxMid], c = poly[idxC];
                                if (a == c) {
                                    bestRemIdx = idxMid;
                                    dropTwo = true;
                                    break;
                                }
                                if (a == b || b == c) {
                                    bestRemIdx = idxMid;
                                    dropTwo = false;
                                    break;
                                }
                                int lo = a < c ? a : c, hi = a < c ? c : a;
                                if (!curPairToEid.TryGetValue((lo, hi), out int eAC))
                                    continue;
                                int loAB = a < b ? a : b, hiAB = a < b ? b : a;
                                int loBC = b < c ? b : c, hiBC = b < c ? c : b;
                                if (!curPairToEid.TryGetValue((loAB, hiAB), out int eAB)
                                    || !curPairToEid.TryGetValue((loBC, hiBC), out int eBC))
                                    continue;
                                var triCol = new[] { eAB, eBC, eAC };
                                Array.Sort(triCol);
                                if (!IsCycleGf2Independent(triCol)) {
                                    if (lo < bestLo || (lo == bestLo && (hi < bestHi || (hi == bestHi && b < bestMid)))) {
                                        bestRemIdx = idxMid;
                                        dropTwo = false;
                                        bestLo = lo;
                                        bestHi = hi;
                                        bestMid = b;
                                    }
                                }
                            }
                            if (bestRemIdx >= 0) {
                                stripped = true;
                                if (dropTwo) {
                                    int idxNext = (bestRemIdx + 1) % poly.Count;
                                    if (idxNext > bestRemIdx) {
                                        poly.RemoveAt(idxNext);
                                        poly.RemoveAt(bestRemIdx);
                                    } else {
                                        poly.RemoveAt(bestRemIdx);
                                        poly.RemoveAt(idxNext);
                                    }
                                } else {
                                    poly.RemoveAt(bestRemIdx);
                                }
                            }
                        }

                        if (poly.Count < 3)
                            continue;
                        if (poly.Count == 3) {
                            if (TryAdd3CycleFace(poly[0], poly[1], poly[2])) {
                                curBetti1--;
                                cyclesFilled++;
                                filledInPass++;
                            }
                            continue;
                        }

                        // Re-verify remaining simple cycle edges after GF(2) shortcut stripping.
                        var polyEids = new int[poly.Count];
                        bool polyOk = true;
                        for (int p = 0; p < poly.Count; ++p) {
                            int ca = poly[p], cb = poly[(p + 1) % poly.Count];
                            int lo = ca < cb ? ca : cb, hi = ca < cb ? cb : ca;
                            if (!curPairToEid.TryGetValue((lo, hi), out int peid)) {
                                polyOk = false;
                                break;
                            }
                            polyEids[p] = peid;
                        }
                        if (!polyOk) continue;
                        Array.Sort(polyEids);
                        if (!IsCycleGf2Independent(polyEids))
                            continue;

                        var newChords = new List<(int Lo, int Hi)>(poly.Count - 3);
                        var newChordSet = new HashSet<(int, int)>(poly.Count - 3);
                        var newTris = new List<(int A, int B, int C)>(poly.Count - 2);
                        var newTriSet = new HashSet<(int, int, int)>(poly.Count - 2);
                        bool clipOk = true;

                        while (poly.Count >= 4) {
                            int m = poly.Count;
                            int bestEar = -1;
                            double bestChordSq = double.PositiveInfinity;
                            int bestLo = int.MaxValue, bestHi = int.MaxValue, bestMid = int.MaxValue;
                            for (int i = 0; i < m; ++i) {
                                int a = poly[i];
                                int b = poly[(i + 1) % m];
                                int c = poly[(i + 2) % m];
                                if (a == b || b == c || a == c) continue;
                                int lo = a < c ? a : c, hi = a < c ? c : a;
                                if (curPairToEid.ContainsKey((lo, hi)) || newChordSet.Contains((lo, hi)))
                                    continue;
                                int ta = a, tb = b, tc = c;
                                if (ta > tb) (ta, tb) = (tb, ta);
                                if (tb > tc) (tb, tc) = (tc, tb);
                                if (ta > tb) (ta, tb) = (tb, ta);
                                if (curFaceSet.Contains((ta, tb, tc)) || newTriSet.Contains((ta, tb, tc)))
                                    continue;
                                if (!EdgePassesGuard(lo, hi) || !FacePassesGuard(ta, tb, tc))
                                    continue;
                                Vector3d g = (repCenters[ta] + repCenters[tb] + repCenters[tc]) / 3.0;
                                if (useSurfaceGuard && !IsPointInsideSolidBall(g, ta, tb, tc) && tree.WindingNumber(g) <= 0.5)
                                    continue;

                                double dSq = repCenters[a].DistanceSquared(repCenters[c]);
                                if (dSq < bestChordSq - 1e-15 ||
                                    (Math.Abs(dSq - bestChordSq) <= 1e-15 && (lo < bestLo || (lo == bestLo && (hi < bestHi || (hi == bestHi && b < bestMid)))))) {
                                    bestChordSq = dSq;
                                    bestEar = (i + 1) % m;
                                    bestLo = lo;
                                    bestHi = hi;
                                    bestMid = b;
                                }
                            }
                            if (bestEar < 0) {
                                clipOk = false;
                                break;
                            }
                            int prevIdx = (bestEar + m - 1) % m;
                            int nextIdx = (bestEar + 1) % m;
                            int va = poly[prevIdx], vb = poly[bestEar], vc = poly[nextIdx];
                            int cla = va < vc ? va : vc, clb = va < vc ? vc : va;
                            newChords.Add((cla, clb));
                            newChordSet.Add((cla, clb));
                            int t0 = va, t1 = vb, t2 = vc;
                            if (t0 > t1) (t0, t1) = (t1, t0);
                            if (t1 > t2) (t1, t2) = (t2, t1);
                            if (t0 > t1) (t0, t1) = (t1, t0);
                            newTris.Add((t0, t1, t2));
                            newTriSet.Add((t0, t1, t2));
                            poly.RemoveAt(bestEar);
                        }

                        if (!clipOk || poly.Count != 3)
                            continue;
                        {
                            int t0 = poly[0], t1 = poly[1], t2 = poly[2];
                            if (t0 == t1 || t1 == t2 || t0 == t2)
                                continue;
                            if (t0 > t1) (t0, t1) = (t1, t0);
                            if (t1 > t2) (t1, t2) = (t2, t1);
                            if (t0 > t1) (t0, t1) = (t1, t0);
                            if (curFaceSet.Contains((t0, t1, t2)) || newTriSet.Contains((t0, t1, t2)))
                                continue;
                            if (!FacePassesGuard(t0, t1, t2))
                                continue;
                            Vector3d gLast = (repCenters[t0] + repCenters[t1] + repCenters[t2]) / 3.0;
                            if (useSurfaceGuard && !IsPointInsideSolidBall(gLast, t0, t1, t2) && tree.WindingNumber(gLast) <= 0.5)
                                continue;
                            newTris.Add((t0, t1, t2));
                        }

                        for (int i = 0; i < newChords.Count; ++i) {
                            var (cla, clb) = newChords[i];
                            int newEid = curEdges.Count;
                            curPairToEid[(cla, clb)] = newEid;
                            curEdges.Add(new MedialEdge { A = cla, B = clb, Length = repCenters[cla].Distance(repCenters[clb]) });
                            curEdgeFaceCnt.Add(0);
                            curAdj[cla].Add(clb);
                            curAdj[clb].Add(cla);
                            curAdj[cla].Sort();
                            curAdj[clb].Sort();
                        }
                        for (int i = 0; i < newTris.Count; ++i) {
                            var (t0, t1, t2) = newTris[i];
                            int e01 = curPairToEid[(t0, t1)], e12 = curPairToEid[(t1, t2)], e02 = curPairToEid[(t0, t2)];
                            curFaces.Add(new MedialFace {
                                Id = curFaces.Count,
                                VertexIds = new[] { t0, t1, t2 },
                                EdgeIds = new[] { e01, e12, e02 }
                            });
                            curFaceSet.Add((t0, t1, t2));
                            curEdgeFaceCnt[e01]++;
                            curEdgeFaceCnt[e12]++;
                            curEdgeFaceCnt[e02]++;
                            var fCol = new[] { e01, e12, e02 };
                            Array.Sort(fCol);
                            InsertFaceToGf2(fCol);
                        }
                        curBetti1--;
                        cyclesFilled++;
                        filledInPass++;
                    }

                    if (filledInPass == 0) {
                        if (pass == 0) pass = 1;
                        else if (pass == 3) break;
                    }
                }
            }

            if (cyclesFilled > 0) {
                var afterTopo = MedialPruningRunner.Compute2ComplexTopology(nodeList, curEdges, curFaces);
                res.RawPreNodes = repCount;
                res.RawPreEdges = curEdges.Count;
                res.RawPreFaces = curFaces.Count;
                res.RawPreSheets = afterTopo.SheetCount;
                res.RawPreCurveBranches = afterTopo.CurveBranches;
                res.RawPreRimChords = afterTopo.RimChords;
                res.RawPreBranches = afterTopo.SheetCount + (afterTopo.CurveBranches - afterTopo.RimChords);
                res.RawPreBetti0 = afterTopo.Betti0;
                res.RawPreBetti1 = afterTopo.Betti1;
                res.RawPreBetti2 = afterTopo.Betti2;
            }

            MedialPruningRunner.ReduceBaseComplex(
                nodeList,
                curEdges,
                curFaces,
                canonical,
                out List<MedialNode> outNodes,
                out List<MedialEdge> outEdges,
                out List<MedialFace> outFaces,
                out _);

            // Post-ReduceBaseComplex junction-only enclosed-spur cleanup (spurBeta = 0.55):
            // collapses staggered off-axis degree-1 spurs at junctions (deg >= 3) or sheets (vFaceCnt > 0)
            // without ever shortening degree-2 chain tips.
            if (outNodes.Count > 1 && outEdges.Count > 0) {
                const double spurBeta = 0.55;
                int sNV = outNodes.Count;
                int sNE = outEdges.Count;
                int sNF = outFaces.Count;
                bool[] svAlive = new bool[sNV];
                bool[] seAlive = new bool[sNE];
                Array.Fill(svAlive, true);
                Array.Fill(seAlive, true);

                var svEdges = new HashSet<int>[sNV];
                for (int i = 0; i < sNV; ++i) svEdges[i] = new HashSet<int>(4);
                for (int eid = 0; eid < sNE; ++eid) {
                    svEdges[outEdges[eid].A].Add(eid);
                    svEdges[outEdges[eid].B].Add(eid);
                }
                var svFaceCnt = new int[sNV];
                for (int fid = 0; fid < sNF; ++fid) {
                    foreach (int vid in outFaces[fid].VertexIds)
                        svFaceCnt[vid]++;
                }

                var carriedSpurs = new List<int>[sNV];
                var svStamp = new int[sNV];

                bool TryCheckJunctionSpur(int u, out int eid, out int p, out double maxRatio)
                {
                    eid = -1; p = -1; maxRatio = 0.0;
                    if (!svAlive[u] || svFaceCnt[u] != 0 || svEdges[u].Count != 1)
                        return false;
                    foreach (int e in svEdges[u]) { eid = e; break; }
                    if (eid < 0 || !seAlive[eid])
                        return false;
                    p = outEdges[eid].A == u ? outEdges[eid].B : outEdges[eid].A;
                    if (!svAlive[p] || (svFaceCnt[p] == 0 && svEdges[p].Count < 3))
                        return false;
                    double rP = outNodes[p].Radius;
                    if (!(rP > 0.0))
                        return false;

                    Vector3d cP = outNodes[p].Center;
                    double exU = Math.Max(0.0, outNodes[u].Center.Distance(cP) + outNodes[u].Radius - rP);
                    double ratioU = exU / rP;
                    if (ratioU > spurBeta)
                        return false;
                    maxRatio = ratioU;

                    var cList = carriedSpurs[u];
                    if (cList != null) {
                        for (int i = 0; i < cList.Count; ++i) {
                            int b = cList[i];
                            double exB = Math.Max(0.0, outNodes[b].Center.Distance(cP) + outNodes[b].Radius - rP);
                            double ratioB = exB / rP;
                            if (ratioB > spurBeta)
                                return false;
                            if (ratioB > maxRatio) maxRatio = ratioB;
                        }
                    }
                    return true;
                }

                var spurPq = new PriorityQueue<(int U, int Stamp), (double MaxRatio, int U)>();
                void TryEnqueueSpur(int u)
                {
                    if (TryCheckJunctionSpur(u, out _, out _, out double maxRatio))
                        spurPq.Enqueue((u, ++svStamp[u]), (maxRatio, u));
                }

                for (int u = 0; u < sNV; ++u)
                    TryEnqueueSpur(u);

                bool anyCollapsed = false;
                while (spurPq.TryDequeue(out var entry, out _)) {
                    int u = entry.U;
                    if (entry.Stamp != svStamp[u] || !TryCheckJunctionSpur(u, out int eid, out int p, out _))
                        continue;

                    anyCollapsed = true;
                    svAlive[u] = false;
                    seAlive[eid] = false;
                    svEdges[u].Remove(eid);
                    svEdges[p].Remove(eid);

                    outNodes[p].TetVolume += outNodes[u].TetVolume;
                    outNodes[p].FootprintArea += outNodes[u].FootprintArea;
                    outNodes[p].CircumradiusF = Math.Max(outNodes[p].CircumradiusF, outNodes[u].CircumradiusF);
                    outNodes[p].SeparationAngle = Math.Max(outNodes[p].SeparationAngle, outNodes[u].SeparationAngle);

                    (carriedSpurs[p] ??= new List<int>()).Add(u);
                    if (carriedSpurs[u] != null) {
                        carriedSpurs[p].AddRange(carriedSpurs[u]);
                        carriedSpurs[u] = null;
                    }

                    TryEnqueueSpur(p);
                    foreach (int e2 in svEdges[p]) {
                        int other = outEdges[e2].A == p ? outEdges[e2].B : outEdges[e2].A;
                        TryEnqueueSpur(other);
                    }
                }

                if (anyCollapsed) {
                    var nodeItems = new List<(int OldId, MedialNode Node)>(sNV);
                    for (int i = 0; i < sNV; ++i)
                        if (svAlive[i]) nodeItems.Add((i, outNodes[i]));
                    if (canonical) {
                        nodeItems.Sort((x, y) => {
                            int c = MedialPruningRunner.CompareVecLex(x.Node.Center, y.Node.Center);
                            return c != 0 ? c : x.OldId.CompareTo(y.OldId);
                        });
                    }
                    var newNodes = new List<MedialNode>(nodeItems.Count);
                    var mapV = new int[sNV];
                    Array.Fill(mapV, -1);
                    for (int i = 0; i < nodeItems.Count; ++i) {
                        mapV[nodeItems[i].OldId] = i;
                        MedialNode nd = nodeItems[i].Node;
                        nd.Id = i;
                        newNodes.Add(nd);
                    }

                    var newEdgePairs = new List<(int A, int B)>(sNE);
                    for (int eid = 0; eid < sNE; ++eid) {
                        if (!seAlive[eid]) continue;
                        int a = mapV[outEdges[eid].A], b = mapV[outEdges[eid].B];
                        if (a >= 0 && b >= 0 && a != b)
                            newEdgePairs.Add(a < b ? (a, b) : (b, a));
                    }
                    if (canonical)
                        newEdgePairs.Sort((x, y) => x.A != y.A ? x.A.CompareTo(y.A) : x.B.CompareTo(y.B));

                    var newEdges = new List<MedialEdge>(newEdgePairs.Count);
                    var newPairToEid = new Dictionary<(int, int), int>(newEdgePairs.Count);
                    for (int eid = 0; eid < newEdgePairs.Count; ++eid) {
                        var (a, b) = newEdgePairs[eid];
                        newPairToEid[(a, b)] = eid;
                        newEdges.Add(new MedialEdge { A = a, B = b, Length = newNodes[a].Center.Distance(newNodes[b].Center) });
                    }

                    var newFaces = new List<MedialFace>(sNF);
                    for (int fid = 0; fid < sNF; ++fid) {
                        int[] ov = outFaces[fid].VertexIds;
                        int a = mapV[ov[0]], b = mapV[ov[1]], c = mapV[ov[2]];
                        if (a < 0 || b < 0 || c < 0 || a == b || b == c || a == c) continue;
                        if (a > b) (a, b) = (b, a);
                        if (b > c) (b, c) = (c, b);
                        if (a > b) (a, b) = (b, a);
                        newFaces.Add(new MedialFace {
                            VertexIds = new[] { a, b, c },
                            EdgeIds = new[] { newPairToEid[(a, b)], newPairToEid[(b, c)], newPairToEid[(a, c)] }
                        });
                    }
                    if (canonical) {
                        newFaces.Sort((x, y) => {
                            int c = x.VertexIds[0].CompareTo(y.VertexIds[0]);
                            if (c != 0) return c;
                            c = x.VertexIds[1].CompareTo(y.VertexIds[1]);
                            return c != 0 ? c : x.VertexIds[2].CompareTo(y.VertexIds[2]);
                        });
                    }
                    for (int i = 0; i < newFaces.Count; ++i)
                        newFaces[i].Id = i;

                    outNodes = newNodes;
                    outEdges = newEdges;
                    outFaces = newFaces;
                }
            }

            collapseSw.Stop();
            res.Stage3ComplexMs = stage3Sw.Elapsed.TotalMilliseconds;
            res.BaseCollapseMs = collapseSw.Elapsed.TotalMilliseconds;
            res.Nodes = outNodes;
            res.Edges = outEdges;
            res.Faces = outFaces;
            res.ExtractMs = sw.Elapsed.TotalMilliseconds;
            return res;
        }

        static int FindNearestRepToPoint(
            Vector3d pt,
            int root,
            double[] rPosX, double[] rPosY, double[] rPosZ, double[] rRad,
            int[] rOrder,
            double[] rbMinX, double[] rbMinY, double[] rbMinZ,
            double[] rbMaxX, double[] rbMaxY, double[] rbMaxZ,
            double[] rbMaxR,
            int[] rbLeft, int[] rbRight, int[] rbCount)
        {
            if (rOrder.Length == 0)
                return -1;
            int bestK = -1;
            double bestScore = double.PositiveInfinity;
            var stack = new int[256];
            var lbStack = new double[256];
            int sp = 0;
            stack[sp] = root;
            lbStack[sp] = 0.0;
            sp++;

            double px = pt.x, py = pt.y, pz = pt.z;
            while (sp > 0) {
                sp--;
                int bn = stack[sp];
                double nodeLb = lbStack[sp];
                if (nodeLb > bestScore * (1.0 + 1e-12) + 1e-15)
                    continue;
                int cnt = rbCount[bn];
                if (cnt > 0) {
                    int s = rbLeft[bn];
                    for (int idx = s; idx < s + cnt; ++idx) {
                        int k = rOrder[idx];
                        double dx = px - rPosX[k], dy = py - rPosY[k], dz = pz - rPosZ[k];
                        double d = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                        double gap = Math.Max(0.0, d - rRad[k]);
                        // Primary key: distance outside ball B(C_k, R_k); tie-break: distance to center C_k; then k.
                        double score = gap * 1e6 + d;
                        if (score < bestScore || (score == bestScore && k < bestK)) {
                            bestScore = score;
                            bestK = k;
                        }
                    }
                } else {
                    int L = rbLeft[bn], R = rbRight[bn];
                    double dl = BoxDist(px, py, pz, rbMinX[L], rbMinY[L], rbMinZ[L], rbMaxX[L], rbMaxY[L], rbMaxZ[L]);
                    double dr = BoxDist(px, py, pz, rbMinX[R], rbMinY[R], rbMinZ[R], rbMaxX[R], rbMaxY[R], rbMaxZ[R]);
                    double lbL = Math.Max(0.0, dl - rbMaxR[L]) * 1e6 + dl;
                    double lbR = Math.Max(0.0, dr - rbMaxR[R]) * 1e6 + dr;
                    double pruneLim = bestScore * (1.0 + 1e-12) + 1e-15;
                    bool pushL = lbL <= pruneLim;
                    bool pushR = lbR <= pruneLim;
                    if (pushL && pushR) {
                        if (lbL <= lbR) {
                            stack[sp] = R; lbStack[sp] = lbR; sp++;
                            stack[sp] = L; lbStack[sp] = lbL; sp++;
                        } else {
                            stack[sp] = L; lbStack[sp] = lbL; sp++;
                            stack[sp] = R; lbStack[sp] = lbR; sp++;
                        }
                    } else if (pushL) {
                        stack[sp] = L; lbStack[sp] = lbL; sp++;
                    } else if (pushR) {
                        stack[sp] = R; lbStack[sp] = lbR; sp++;
                    }
                }
            }
            return bestK;
        }

        static double BoxDist(double px, double py, double pz, double x0, double y0, double z0, double x1, double y1, double z1)
        {
            double dx = px < x0 ? x0 - px : (px > x1 ? px - x1 : 0.0);
            double dy = py < y0 ? y0 - py : (py > y1 ? py - y1 : 0.0);
            double dz = pz < z0 ? z0 - pz : (pz > z1 ? pz - z1 : 0.0);
            return Math.Sqrt(dx * dx + dy * dy + dz * dz);
        }

        static int CompareKey((long, long, long) a, (long, long, long) b)
        {
            int c = a.Item1.CompareTo(b.Item1);
            if (c != 0) return c;
            c = a.Item2.CompareTo(b.Item2);
            return c != 0 ? c : a.Item3.CompareTo(b.Item3);
        }

        static double ComputeContactCircumradius(List<Vector3d> rawPts, bool canonical)
        {
            if (rawPts == null || rawPts.Count < 2)
                return 0.0;

            var pts = new List<Vector3d>(rawPts);
            if (canonical) {
                pts.Sort(MedialPruningRunner.CompareVecLex);
                int w = 1;
                for (int i = 1; i < pts.Count; ++i) {
                    if (!pts[i].Equals(pts[w - 1]))
                        pts[w++] = pts[i];
                }
                if (w < pts.Count)
                    pts.RemoveRange(w, pts.Count - w);
            }

            int n = pts.Count;
            if (n < 2) return 0.0;
            var arr = pts.ToArray();
            if (n == 2) {
                double r2 = 0.5 * arr[0].Distance(arr[1]);
                return double.IsFinite(r2) ? r2 : 0.0;
            }

            static (Vector3d C, double R) Sphere2(Vector3d a, Vector3d b)
            {
                Vector3d c = 0.5 * (a + b);
                return (c, 0.5 * a.Distance(b));
            }

            static bool InSphere(Vector3d c, double r, Vector3d p)
            {
                double lim = r * (1.0 + 1e-10) + 1e-12;
                return c.DistanceSquared(p) <= lim * lim;
            }

            static bool EnclosesAll(Vector3d c, double r, List<Vector3d> ptsList)
            {
                double lim = r * (1.0 + 1e-10) + 1e-12;
                double limSq = lim * lim;
                for (int i = 0; i < ptsList.Count; ++i)
                    if (c.DistanceSquared(ptsList[i]) > limSq) return false;
                return true;
            }

            static (Vector3d C, double R) Sphere3(Vector3d a, Vector3d b, Vector3d c)
            {
                (Vector3d C, double R) best = (Vector3d.Zero, double.PositiveInfinity);
                var p0 = Sphere2(a, b); if (InSphere(p0.C, p0.R, c) && p0.R < best.R) best = p0;
                var p1 = Sphere2(b, c); if (InSphere(p1.C, p1.R, a) && p1.R < best.R) best = p1;
                var p2 = Sphere2(a, c); if (InSphere(p2.C, p2.R, b) && p2.R < best.R) best = p2;
                if (!double.IsPositiveInfinity(best.R)) return best;

                Vector3d ab = b - a, ac = c - a;
                Vector3d cr = ab.Cross(ac);
                double denom = 2.0 * cr.LengthSquared;
                if (denom > 1e-30) {
                    Vector3d cen = a + (ac.LengthSquared * cr.Cross(ab) + ab.LengthSquared * ac.Cross(cr)) / denom;
                    double rad = Math.Max(cen.Distance(a), Math.Max(cen.Distance(b), cen.Distance(c)));
                    if (double.IsFinite(rad))
                        return (cen, rad);
                }
                double dab = a.Distance(b), dbc = b.Distance(c), dac = a.Distance(c);
                return dab >= dbc && dab >= dac ? Sphere2(a, b) : (dbc >= dac ? Sphere2(b, c) : Sphere2(a, c));
            }

            static (Vector3d C, double R) Sphere4(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
            {
                (Vector3d C, double R) best = (Vector3d.Zero, double.PositiveInfinity);
                Vector3d[] q = { a, b, c, d };
                var cands = new List<(Vector3d C, double R)>(10);
                for (int i = 0; i < 4; ++i) {
                    for (int j = i + 1; j < 4; ++j) {
                        var s2 = Sphere2(q[i], q[j]);
                        cands.Add(s2);
                        bool ok = true;
                        for (int k = 0; k < 4; ++k)
                            if (k != i && k != j && !InSphere(s2.C, s2.R, q[k])) { ok = false; break; }
                        if (ok && s2.R < best.R) best = s2;
                    }
                }
                if (!double.IsPositiveInfinity(best.R)) return best;

                for (int skip = 0; skip < 4; ++skip) {
                    int idx = 0;
                    Vector3d u = Vector3d.Zero, v = Vector3d.Zero, w = Vector3d.Zero;
                    for (int i = 0; i < 4; ++i) {
                        if (i == skip) continue;
                        if (idx == 0) u = q[i]; else if (idx == 1) v = q[i]; else w = q[i];
                        idx++;
                    }
                    var s3 = Sphere3(u, v, w);
                    cands.Add(s3);
                    if (InSphere(s3.C, s3.R, q[skip]) && s3.R < best.R) best = s3;
                }
                if (!double.IsPositiveInfinity(best.R)) return best;

                double maxPair = 0.0;
                for (int i = 0; i < 4; ++i)
                    for (int j = i + 1; j < 4; ++j)
                        maxPair = Math.Max(maxPair, q[i].Distance(q[j]));

                Vector3d c4 = Delaunay3.Circumcenter(a, b, c, d);
                if (MedialPruningRunner.IsFinite(c4)) {
                    double r4 = Math.Max(Math.Max(c4.Distance(a), c4.Distance(b)), Math.Max(c4.Distance(c), c4.Distance(d)));
                    if (r4 <= maxPair
                        && InSphere(c4, r4, a) && InSphere(c4, r4, b) && InSphere(c4, r4, c) && InSphere(c4, r4, d))
                        return (c4, r4);
                }

                // Exact-enclosing fallback over all Sphere2/Sphere3 centers minimizing max vertex distance.
                (Vector3d C, double R) fallback = (0.25 * (a + b + c + d), double.PositiveInfinity);
                double rMid = Math.Max(Math.Max(fallback.C.Distance(a), fallback.C.Distance(b)), Math.Max(fallback.C.Distance(c), fallback.C.Distance(d)));
                fallback.R = double.IsFinite(rMid) ? rMid : 0.0;
                for (int i = 0; i < cands.Count; ++i) {
                    Vector3d cc = cands[i].C;
                    if (!MedialPruningRunner.IsFinite(cc)) continue;
                    double rMax = Math.Max(Math.Max(cc.Distance(a), cc.Distance(b)), Math.Max(cc.Distance(c), cc.Distance(d)));
                    if (double.IsFinite(rMax) && rMax < fallback.R)
                        fallback = (cc, rMax);
                }
                return fallback;
            }

            // Extremal 2-point seed (deterministic tie-break to earliest index).
            int idxA = 0;
            double bestSqA = -1.0;
            for (int i = 0; i < n; ++i) {
                double dSq = arr[i].DistanceSquared(arr[0]);
                if (dSq > bestSqA) { bestSqA = dSq; idxA = i; }
            }
            int idxB = 0;
            double bestSqB = -1.0;
            for (int i = 0; i < n; ++i) {
                double dSq = arr[i].DistanceSquared(arr[idxA]);
                if (dSq > bestSqB) { bestSqB = dSq; idxB = i; }
            }

            var active = new List<Vector3d>(5) { arr[idxA], arr[idxB] };
            var sph = Sphere2(arr[idxA], arr[idxB]);

            for (int iter = 0; iter < 64; ++iter) {
                int farIdx = -1;
                double maxDistSq = -1.0;
                for (int i = 0; i < n; ++i) {
                    double dSq = arr[i].DistanceSquared(sph.C);
                    if (dSq > maxDistSq) { maxDistSq = dSq; farIdx = i; }
                }
                double farDist = maxDistSq > 0.0 ? Math.Sqrt(maxDistSq) : 0.0;
                if (farDist <= sph.R * (1.0 + 1e-10) + 1e-12)
                    break;

                var candSet = new List<Vector3d>(active.Count + 1);
                for (int i = 0; i < active.Count; ++i) candSet.Add(active[i]);
                candSet.Add(arr[farIdx]);
                int m = candSet.Count;

                bool found = false;
                (Vector3d C, double R) bestSph = (Vector3d.Zero, double.PositiveInfinity);
                var bestSupport = new List<Vector3d>(4);

                for (int i = 0; i < m; ++i) {
                    for (int j = i + 1; j < m; ++j) {
                        var s2 = Sphere2(candSet[i], candSet[j]);
                        if (s2.R < bestSph.R && EnclosesAll(s2.C, s2.R, candSet)) {
                            found = true; bestSph = s2;
                            bestSupport.Clear(); bestSupport.Add(candSet[i]); bestSupport.Add(candSet[j]);
                        }
                    }
                }
                for (int i = 0; i < m; ++i) {
                    for (int j = i + 1; j < m; ++j) {
                        for (int k = j + 1; k < m; ++k) {
                            var s3 = Sphere3(candSet[i], candSet[j], candSet[k]);
                            if (s3.R < bestSph.R && EnclosesAll(s3.C, s3.R, candSet)) {
                                found = true; bestSph = s3;
                                bestSupport.Clear(); bestSupport.Add(candSet[i]); bestSupport.Add(candSet[j]); bestSupport.Add(candSet[k]);
                            }
                        }
                    }
                }
                for (int i = 0; i < m; ++i) {
                    for (int j = i + 1; j < m; ++j) {
                        for (int k = j + 1; k < m; ++k) {
                            for (int l = k + 1; l < m; ++l) {
                                var s4 = Sphere4(candSet[i], candSet[j], candSet[k], candSet[l]);
                                if (s4.R < bestSph.R && EnclosesAll(s4.C, s4.R, candSet)) {
                                    found = true; bestSph = s4;
                                    bestSupport.Clear(); bestSupport.Add(candSet[i]); bestSupport.Add(candSet[j]); bestSupport.Add(candSet[k]); bestSupport.Add(candSet[l]);
                                }
                            }
                        }
                    }
                }

                if (!found || !(bestSph.R > sph.R * (1.0 + 1e-12))) {
                    sph.R = Math.Max(sph.R, farDist);
                    break;
                }
                sph = bestSph;
                active = bestSupport;
            }

            double finalR = sph.R;
            for (int i = 0; i < n; ++i) {
                double d = sph.C.Distance(arr[i]);
                if (d > finalR) finalR = d;
            }
            return double.IsFinite(finalR) ? finalR : 0.0;
        }
    }
}
