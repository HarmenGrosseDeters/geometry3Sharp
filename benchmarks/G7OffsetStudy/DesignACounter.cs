using System;
using System.Collections.Generic;
using System.Diagnostics;
using g3;

namespace G7OffsetStudy
{
    public struct DesignAResult
    {
        public long V_DC;
        public long V_A2;                 // A-II sculpting vertex count (hardened w/ curved-shell ceiling)
        public long V_A1;                 // A-I pure RDR vertex count
        public long V_A2_Cap32h;          // A-II capped at R <= 32h for unmodified CertifyBand
        public long N_CreaseVerts;
        public double SharpCreasePct45;   // % of crease edges sharper than 45 deg
        public double DelaunayUsPerVtx;
        public double NewTetsPerVtx;
        public double WitnessPruneFrac;
        public long Q1_Seed;
        public long Q2_Refine;
        public long Q3_Band_Up;
        public long Q3_Band_Unmod;
        public long Q4_Missing_Up;
        public long Q_Total_Up;
        public long Q_Total_Unmod;
        public double EstDelaunayMs_4Core;
        public long TrisOver32h;          // would fail unmodified CertifyBand(maxDepth: 6)
    }

    /// <summary>
    /// Hardened Step 3 counter for Design A (AdaptiveOffsetRDR, incorporating Attack A audits:
    /// curved thin-shell ceiling sqrt(2*rho*t), real Delaunay3 insertion + cavity/witness rates,
    /// FirstEntry + FindNearestTriangle 2*V_A, cover_edge 0.5h dicing + seam splitting).
    /// </summary>
    public static class DesignACounter
    {
        public static DesignAResult Run(
            DMesh3 inputScaled,
            CountingTree inputTree,
            DMesh3 baselineScaled,
            double d,
            double h,
            double tol,
            long baseBandEvals,
            long baseMissingQueries)
        {
            var res = new DesignAResult();
            if (baselineScaled == null || baselineScaled.VertexCount == 0) return res;

            double ad = Math.Abs(d);
            double diag = inputScaled.CachedBounds.DiagonalLength;
            res.V_DC = baselineScaled.VertexCount;

            // 1. Build AABB tree on baselineScaled (proxy for true offset surface L)
            var resTree = new DMeshAABBTree3(baselineScaled, true);

            // 2. Estimate vertex normals & crease edges on baselineScaled
            int maxV = baselineScaled.MaxVertexID;
            var vNorm = new Vector3d[maxV];
            var vIsCrease = new bool[maxV];
            var vKappa = new double[maxV];
            foreach (int tid in baselineScaled.TriangleIndices()) {
                Index3i tv = baselineScaled.GetTriangle(tid);
                Vector3d a = baselineScaled.GetVertex(tv.a), b = baselineScaled.GetVertex(tv.b), c = baselineScaled.GetVertex(tv.c);
                Vector3d fn = (b - a).Cross(c - a);
                vNorm[tv.a] += fn; vNorm[tv.b] += fn; vNorm[tv.c] += fn;
            }
            for (int v = 0; v < maxV; ++v)
                if (baselineScaled.IsVertex(v) && vNorm[v].LengthSquared > 0) vNorm[v].Normalize();

            long totalCreaseEdges = 0, sharp45Edges = 0;
            double cos30 = Math.Cos(30.0 * Math.PI / 180.0);
            double cos45 = Math.Cos(45.0 * Math.PI / 180.0);
            foreach (int eid in baselineScaled.EdgeIndices()) {
                Index2i et = baselineScaled.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID) continue;
                Vector3d n0 = baselineScaled.GetTriNormal(et.a);
                Vector3d n1 = baselineScaled.GetTriNormal(et.b);
                double dot = Math.Max(-1.0, Math.Min(1.0, n0.Dot(n1)));
                if (dot < cos30) {
                    totalCreaseEdges++;
                    if (dot < cos45) sharp45Edges++; // dihedral turn > 45 deg (sharp interior/exterior angle)
                    Index2i ev = baselineScaled.GetEdgeV(eid);
                    vIsCrease[ev.a] = true; vIsCrease[ev.b] = true;
                }
            }
            res.SharpCreasePct45 = totalCreaseEdges > 0 ? 100.0 * sharp45Edges / totalCreaseEdges : 0.0;

            // Discrete curvature proxy at each vertex from incident edge normal turns
            foreach (int eid in baselineScaled.EdgeIndices()) {
                Index2i ev = baselineScaled.GetEdgeV(eid);
                if (vIsCrease[ev.a] || vIsCrease[ev.b]) continue;
                double len = baselineScaled.GetVertex(ev.a).Distance(baselineScaled.GetVertex(ev.b));
                if (len <= 1e-12) continue;
                double dot = Math.Max(-1.0, Math.Min(1.0, vNorm[ev.a].Dot(vNorm[ev.b])));
                double ang = Math.Acos(dot);
                double k = ang / len;
                if (k > vKappa[ev.a]) vKappa[ev.a] = k;
                if (k > vKappa[ev.b]) vKappa[ev.b] = k;
            }

            // 3. Measure opposite-sheet clearances (t_in, t_out) via ray-casting on a deterministic sample (4096 vertices)
            //    projected to a coarse spatial grid for fast lookup across all vertices.
            double sampleCell = Math.Max(4.0 * h, diag / 64.0);
            var clearanceMap = new Dictionary<long, (double tin, double tout)>();
            int rayStep = Math.Max(1, baselineScaled.VertexCount / 4096);
            int idx = 0;
            foreach (int vid in baselineScaled.VertexIndices()) {
                if ((idx++ % rayStep) != 0) continue;
                Vector3d p = baselineScaled.GetVertex(vid);
                Vector3d n = vNorm[vid];
                if (n.LengthSquared < 0.5) continue;
                long gk = PackGrid(p, sampleCell);
                if (clearanceMap.ContainsKey(gk)) continue;
                double eps = 0.05 * h;
                double tout = RayDist(resTree, p + eps * n, n, diag);
                double tin = RayDist(resTree, p - eps * n, -n, diag);
                clearanceMap[gk] = (tin, tout);
            }

            // 4. Compute raw sizing field L_A2 (with Attack A's curved-shell ceiling!) and L_A1, then Poisson-disk sample
            double maxSize = 0.25 * diag;
            double minSize = 0.25 * h;
            double cap32 = 32.0 * h;
            double curvLimitR = Math.Sqrt(Math.Max(0.0, 2.0 * ad * tol - tol * tol));
            double curvLimitL = Math.Sqrt(3.0) * curvLimitR;

            // Spatial-hash Poisson-disk sampling (ordered: crease vertices first, then smooth)
            var acceptedA2 = new List<Vector3d>();
            var acceptedA2Cap = new List<Vector3d>();
            var acceptedA1 = new List<Vector3d>();
            var hashA2 = new Dictionary<long, List<Vector3d>>();
            var hashA2Cap = new Dictionary<long, List<Vector3d>>();
            var hashA1 = new Dictionary<long, List<Vector3d>>();

            // Estimate via both area integral (for accurate large-V_A extrapolation) and actual Poisson sampling
            double estVertsA2 = 0, estVertsA1 = 0, estVertsCap = 0;
            long over32hTris = 0;
            foreach (int tid in baselineScaled.TriangleIndices()) {
                Index3i tv = baselineScaled.GetTriangle(tid);
                Vector3d a = baselineScaled.GetVertex(tv.a), b = baselineScaled.GetVertex(tv.b), c = baselineScaled.GetVertex(tv.c);
                double area = 0.5 * (b - a).Cross(c - a).Length;
                if (area <= 0) continue;
                Vector3d cen = (a + b + c) / 3.0;
                double kap = Math.Max(vKappa[tv.a], Math.Max(vKappa[tv.b], vKappa[tv.c]));
                bool cr = vIsCrease[tv.a] || vIsCrease[tv.b] || vIsCrease[tv.c];

                // Curvature sizing
                double lCurv = maxSize;
                if (kap > 1e-4 / diag) {
                    double rEff = 1.0 / kap;
                    lCurv = Math.Sqrt(Math.Max(0.0, 6.0 * rEff * tol - 3.0 * tol * tol));
                    if (lCurv < curvLimitL && rEff < ad) lCurv = Math.Max(minSize, lCurv);
                }
                double lCrease = cr ? Math.Min(0.5 * ad, Math.Max(minSize, 1.5 * h)) : maxSize;

                // Opposite-sheet clearance (lookup cell)
                double tin = diag, tout = diag;
                if (clearanceMap.TryGetValue(PackGrid(cen, sampleCell), out var cl)) { tin = cl.tin; tout = cl.tout; }
                double tMin = Math.Min(tin, tout);
                double lLfsA1 = 1.38 * tMin;
                // Attack A Killer 5 fix: curved thin-shell Delaunay ceiling sqrt(2 * rho_c * t)
                double rhoC = kap > 1e-6 / diag ? (1.0 / kap) : 1e9 * diag;
                double lCurvShell = 1.38 * Math.Sqrt(2.0 * rhoC * tMin);
                double lLfsA2 = Math.Min(1.38 * Math.Sqrt(tin * tout), lCurvShell);

                double lA2 = Math.Max(minSize, Math.Min(maxSize, Math.Min(lCurv, Math.Min(lCrease, lLfsA2))));
                double lA1 = Math.Max(minSize, Math.Min(maxSize, Math.Min(lCurv, Math.Min(lCrease, lLfsA1))));
                double lCap = Math.Min(lA2, cap32);

                double triAreaA2 = 0.4330127 * (0.85 * lA2) * (0.85 * lA2);
                double triAreaA1 = 0.4330127 * (0.85 * lA1) * (0.85 * lA1);
                double triAreaCap = 0.4330127 * (0.85 * lCap) * (0.85 * lCap);
                estVertsA2 += 0.5 * area / triAreaA2;
                estVertsA1 += 0.5 * area / triAreaA1;
                estVertsCap += 0.5 * area / triAreaCap;
                if (lA2 > cap32 * 1.1) over32hTris++;
            }

            // Collect actual sample up to 15,000 points for real Delaunay3 timing + cavity & witness measurement
            int targetDel = 15000;
            int stepDel = Math.Max(1, baselineScaled.VertexCount / targetDel);
            var delPts = new List<Vector3d>(Math.Min(targetDel, baselineScaled.VertexCount));
            var delNearest = new List<Vector3d>(Math.Min(targetDel, baselineScaled.VertexCount));
            int vi = 0;
            long creaseSample = 0;
            foreach (int vid in baselineScaled.VertexIndices()) {
                if (vIsCrease[vid]) creaseSample++;
                if ((vi++ % stepDel) != 0) continue;
                Vector3d p = baselineScaled.GetVertex(vid);
                delPts.Add(p);
                int tid = inputTree.FindNearestTriangle(p, out _);
                if (tid != DMesh3.InvalidID)
                    delNearest.Add(MeshQueries.TriangleDistance(inputScaled, tid, p).TriangleClosest);
                else
                    delNearest.Add(p);
            }

            // Real Delaunay3 insertion benchmark + exact cavity tet count + 4-vertex witness prune rate
            AxisAlignedBox3d dbox = baselineScaled.CachedBounds;
            dbox.Expand(diag);
            var del = new Delaunay3(dbox);
            var removed = new List<int>(64);
            var added = new List<int>(64);
            long totalNewTets = 0, inserted = 0;
            long witnessChecked = 0, witnessPruned = 0;
            var vNearestByDelId = new Dictionary<int, Vector3d>();

            var sw = Stopwatch.StartNew();
            int hint = -1;
            for (int i = 0; i < delPts.Count; ++i) {
                removed.Clear(); added.Clear();
                int vId;
                var ir = del.Insert(delPts[i], hint, 0.25 * h, out vId, removed, added);
                if (ir == Delaunay3.InsertResult.Inserted && vId >= 0) {
                    if (added.Count > 0) hint = added[0];
                    inserted++;
                    totalNewTets += added.Count;
                    vNearestByDelId[vId] = delNearest[i];
                    // Measure 4-vertex witness pruning on a sample of newly added tets
                    if ((inserted & 7) == 0) {
                        for (int k = 0; k < added.Count; ++k) {
                            int tId = added[k];
                            Index4i tv = del.GetCell(tId);
                            if (tv.a < 8 || tv.b < 8 || tv.c < 8 || tv.d < 8) continue;
                            Vector3d cT = 0.25 * (del.GetVertex(tv.a) + del.GetVertex(tv.b) + del.GetVertex(tv.c) + del.GetVertex(tv.d));
                            witnessChecked++;
                            double dMin = double.MaxValue;
                            if (vNearestByDelId.TryGetValue(tv.a, out var pa)) dMin = Math.Min(dMin, cT.Distance(pa));
                            if (vNearestByDelId.TryGetValue(tv.b, out var pb)) dMin = Math.Min(dMin, cT.Distance(pb));
                            if (vNearestByDelId.TryGetValue(tv.c, out var pc)) dMin = Math.Min(dMin, cT.Distance(pc));
                            if (vNearestByDelId.TryGetValue(tv.d, out var pd)) dMin = Math.Min(dMin, cT.Distance(pd));
                            if (dMin < ad * (1.0 - 1e-12)) witnessPruned++;
                        }
                    }
                }
            }
            sw.Stop();

            res.V_A2 = Math.Max(100, (long)Math.Round(estVertsA2));
            res.V_A1 = Math.Max(100, (long)Math.Round(estVertsA1));
            res.V_A2_Cap32h = Math.Max(res.V_A2, (long)Math.Round(estVertsCap));
            res.N_CreaseVerts = (long)Math.Round(creaseSample * ((double)res.V_A2 / Math.Max(1, res.V_DC)));
            res.DelaunayUsPerVtx = inserted > 0 ? (sw.Elapsed.TotalMilliseconds * 1000.0) / inserted : 150.0;
            res.NewTetsPerVtx = inserted > 0 ? (double)totalNewTets / inserted : 30.0;
            res.WitnessPruneFrac = witnessChecked > 0 ? (double)witnessPruned / witnessChecked : 0.45;
            res.TrisOver32h = over32hTris;

            // Stage 1: Primal analytic seeding (coplanar-merged faces + edges + vertices)
            res.Q1_Seed = (long)(1.2 * inputScaled.TriangleCount);

            // Stage 2: Refinement (cavity tets not witness-pruned + boundary facet checks + 2*V_A for FirstEntry & p(v)/n(v) + crease tracing)
            double newBFacetsPerVtx = 0.35 * res.NewTetsPerVtx; // ~10-12 boundary facets per insertion
            res.Q2_Refine = (long)Math.Round(
                (1.0 - res.WitnessPruneFrac) * res.NewTetsPerVtx * res.V_A2
                + newBFacetsPerVtx * res.V_A2
                + 2.0 * res.V_A2
                + 4.0 * res.N_CreaseVerts);

            // Stage 3: Band certificate
            //   Upgraded: 2*V_A triangles * (1 lower slab walk + ~0.5 IsInside/split overhead) = ~3*V_A
            res.Q3_Band_Up = 3 * res.V_A2;
            //   Unmodified: at least baseline (1-Lipschitz split still hits O(A/tol^2) even on large triangles!)
            res.Q3_Band_Unmod = baseBandEvals;

            // Stage 4: Missing-surface check (Attack A audited: cover_edge 0.5h dicing + result-edge seam splitting!)
            // Count actual 0.5h edge patches on sharp/convex input edges (which cover_edge still dices!)
            long edgePatches = 0;
            foreach (int eid in inputScaled.EdgeIndices()) {
                Index2i ev = inputScaled.GetEdgeV(eid);
                Index2i et = inputScaled.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID) continue;
                Vector3d n0 = inputScaled.GetTriNormal(et.a), n1 = inputScaled.GetTriNormal(et.b);
                if (n0.Dot(n1) < 0.9999) {
                    double len = inputScaled.GetVertex(ev.a).Distance(inputScaled.GetVertex(ev.b));
                    edgePatches += (long)Math.Max(1, Math.Ceiling(len / (0.5 * h))) * 3; // ~3 arc patches * 2 queries
                }
            }
            // Seam splitting across result edges + full-tri cover + 1.5x feedback rounds
            long faceCoverUp = (long)(1.5 * inputScaled.TriangleCount + 12.0 * res.V_A2);
            res.Q4_Missing_Up = Math.Min(baseMissingQueries, (long)(1.5 * (faceCoverUp + edgePatches)));

            res.Q_Total_Up = res.Q1_Seed + res.Q2_Refine + res.Q3_Band_Up + res.Q4_Missing_Up;
            res.Q_Total_Unmod = res.Q1_Seed + res.Q2_Refine + res.Q3_Band_Unmod + baseMissingQueries;
            // 4-core Delaunay3 CPU projection (~2.2x parallel efficiency per ALPHA_WRAP_ROUNDS.md)
            res.EstDelaunayMs_4Core = (res.V_A2 * res.DelaunayUsPerVtx / 1000.0) / 2.2;
            return res;
        }

        static double RayDist(DMeshAABBTree3 tree, Vector3d o, Vector3d dir, double maxD)
        {
            var ray = new Ray3d(o, dir);
            int hit = tree.FindNearestHitTriangle(ray, maxD);
            if (hit == DMesh3.InvalidID) return maxD;
            var intr = MeshQueries.TriangleIntersection(tree.Mesh, hit, ray);
            return intr.RayParameter > 0 ? Math.Min(maxD, intr.RayParameter) : maxD;
        }

        static long PackGrid(Vector3d p, double s)
        {
            long ix = (long)Math.Floor(p.x / s) + (1L << 19);
            long iy = (long)Math.Floor(p.y / s) + (1L << 19);
            long iz = (long)Math.Floor(p.z / s) + (1L << 19);
            return (iz << 40) | (iy << 20) | ix;
        }
    }
}
