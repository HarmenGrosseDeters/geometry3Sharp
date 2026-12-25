using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace TetNoWrapPrototype
{
    /// <summary>
    /// Stages 0-3 of Route A-Clean:
    ///   - Exact power-of-two ScaleB normalization into diagonal in [1, 2)
    ///   - Cavity stripping when FillEnclosedCavities == true (after MergeCoincidentEdges(0))
    ///   - Local wall-thickness & gap-aware envelope field eps_f (with analytical 0.02*(V/A) cap on closed solids)
    ///   - Envelope-preserving simplification via Reducer
    ///   - Unconstrained Delaunay3 background tetrahedralization (simplified vertices + padded box + voxel grid)
    /// </summary>
    internal static class EnvelopeSizing
    {
        public sealed class PrepResult
        {
            public DMesh3 MWork;              // normalized original (with cavities stripped only if fillCavities)
            public DMesh3 MSimplified;        // simplified surface to insert
            public DMesh3 SolidForExactVol;   // unscaled solid matching FillEnclosedCavities (for Judge/MeasureVolumesExactly)
            public int ScaleExponent;
            public double DiagonalUnit;
            public bool IsClosedInput;
            public int OpenEdgeCount;
            public bool HasSelfIntersections;
            public int EnclosedCavityCount;
            public double EpsGlobal;
            public double EpsReduce;
            public double EpsOpt;
            public double WallThicknessP10;
            public double WallThicknessMin;
            public double[] TriEps;
            public AxisAlignedBox3d PaddedBox;
        }

        public static int Pow2Exp(double x)
        {
            return MathUtil.FloorLog2(x);
        }

        public static int CountOpenEdges(DMesh3 m)
        {
            var ids = new Dictionary<Vector3d, int>();
            var count = new Dictionary<Index2i, int>();
            int Id(int v)
            {
                Vector3d p = m.GetVertex(v) + Vector3d.Zero;
                if (!ids.TryGetValue(p, out int i)) ids[p] = i = ids.Count;
                return i;
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                int a = Id(tv.a), b = Id(tv.b), c = Id(tv.c);
                if (a == b || b == c || a == c) continue;
                var edges = new[] { (a, b), (b, c), (c, a) };
                foreach (var (x, y) in edges) {
                    var k = new Index2i(Math.Min(x, y), Math.Max(x, y));
                    count.TryGetValue(k, out int n);
                    count[k] = n + (x < y ? 1 : -1);
                }
            }
            int open = 0;
            foreach (int n in count.Values) if (n != 0) open++;
            return open;
        }

        public static PrepResult Prepare(
            DMesh3 rawInput,
            bool fillEnclosedCavities = false,
            double relativeEnvelope = 0.001,
            bool simplify = true,
            Func<bool> cancelF = null)
        {
            var res = new PrepResult();
            // 1. Copy and weld bit-identical coincident edges FIRST (fixes unwelded STL cavity detection!)
            var welded = new DMesh3(rawInput, true);
            new MergeCoincidentEdges(welded) { MergeDistance = 0 }.Apply();
            welded = new DMesh3(welded, true);

            // 2. Detect enclosed cavities; strip ONLY if fillEnclosedCavities == true
            List<(int[] Cavity, int[] Encloser)> cavities = MeshPostRepairCleanup.FindEnclosedCavities(welded);
            res.EnclosedCavityCount = cavities.Count;
            DMesh3 solid = welded;
            if (fillEnclosedCavities && cavities.Count > 0) {
                var drop = new HashSet<int>();
                foreach (var c in cavities) drop.UnionWith(c.Cavity);
                var keep = new List<int>();
                foreach (int t in welded.TriangleIndices())
                    if (!drop.Contains(t)) keep.Add(t);
                solid = new DSubmesh3(welded, keep.ToArray()).SubMesh;
            }
            res.SolidForExactVol = solid;

            // 3. Power-of-two exact normalization to diagonal in [1, 2)
            double diag = solid.GetBounds().DiagonalLength;
            int exp = Pow2Exp(diag);
            res.ScaleExponent = exp;
            res.DiagonalUnit = ExactPoint3.ScaleB(diag, -exp);

            var mWork = new DMesh3(solid, true);
            foreach (int v in mWork.VertexIndices()) {
                Vector3d p = mWork.GetVertex(v);
                mWork.SetVertex(v, new Vector3d(
                    ExactPoint3.ScaleB(p.x, -exp),
                    ExactPoint3.ScaleB(p.y, -exp),
                    ExactPoint3.ScaleB(p.z, -exp)));
            }
            res.MWork = mWork;
            res.OpenEdgeCount = CountOpenEdges(mWork);
            res.IsClosedInput = res.OpenEdgeCount == 0;
            res.HasSelfIntersections = MeshRepairMetrics.HasSelfIntersections(mWork);

            // 4. Local thickness / volume-to-area envelope estimation
            double epsGlobal = relativeEnvelope * res.DiagonalUnit;
            double epsFloor = 1e-6 * res.DiagonalUnit;
            res.EpsGlobal = epsGlobal;

            // Analytical global V / A cap on closed non-degenerate solids (exact O(F) backup for thin plates!)
            double globalVolAreaCap = epsGlobal;
            if (res.IsClosedInput && !res.HasSelfIntersections) {
                Vector3d c0 = mWork.GetBounds().Center;
                Vector2d va = MeshMeasurements.VolumeArea(mWork, mWork.TriangleIndices(), vid => mWork.GetVertex(vid) - c0);
                double vol = Math.Abs(va.x), area = va.y;
                if (vol > 0 && area > 0) {
                    // For a plate of thickness h, V / A = h / 2 -> 0.02 * (V / A) = 0.01 * h (2% max 2-sided volume drift)
                    globalVolAreaCap = Math.Min(epsGlobal, 0.02 * (vol / area));
                }
            }

            // Sample local wall thickness & outward gap via rays on up to 8,000 triangles
            var tree = new DMeshAABBTree3(mWork, true);
            var thicknesses = new List<double>();
            var gaps = new List<double>();
            double hMin = double.PositiveInfinity;
            var triEps = new double[mWork.MaxTriangleID];
            Array.Fill(triEps, epsGlobal);

            int stride = Math.Max(1, mWork.TriangleCount / 8000);
            int counter = 0;
            double minRay = 1e-7 * res.DiagonalUnit;
            foreach (int tid in mWork.TriangleIndices()) {
                if ((counter++ % stride) != 0) continue;
                Vector3d a = Vector3d.Zero, b = a, c = a;
                mWork.GetTriVertices(tid, ref a, ref b, ref c);
                Vector3d n = (b - a).Cross(c - a);
                double len = n.Length;
                if (!(len > 1e-12)) continue;
                n /= len;
                Vector3d cen = (a + b + c) / 3.0;

                // Shoot inward ray (-n) and outward ray (+n) to catch both thin walls AND narrow exterior gaps
                double tIn = ray_hit_other(tree, mWork, tid, cen - minRay * n, -n);
                double tOut = ray_hit_other(tree, mWork, tid, cen + minRay * n, n);
                double hLocal = double.PositiveInfinity;
                if (tIn > minRay) {
                    thicknesses.Add(tIn);
                    if (tIn < hMin) hMin = tIn;
                    hLocal = Math.Min(hLocal, 0.015 * tIn);
                }
                if (tOut > minRay) {
                    gaps.Add(tOut);
                    hLocal = Math.Min(hLocal, 0.15 * tOut);
                }
                if (!double.IsInfinity(hLocal))
                    triEps[tid] = Math.Clamp(Math.Min(epsGlobal, hLocal), epsFloor, epsGlobal);
            }

            double p10 = res.DiagonalUnit;
            if (thicknesses.Count > 0) {
                thicknesses.Sort();
                p10 = thicknesses[(int)(0.10 * (thicknesses.Count - 1))];
            }
            double gapP10 = res.DiagonalUnit;
            if (gaps.Count > 0) {
                gaps.Sort();
                gapP10 = gaps[(int)(0.10 * (gaps.Count - 1))];
            }
            res.WallThicknessP10 = p10;
            res.WallThicknessMin = double.IsInfinity(hMin) ? p10 : hMin;

            // Safe reduction tolerance (global simplification): tight 0.015 * h_p10 & 0.02 * V/A keeps initial surface < 0.5% vol error.
            double epsReduce = Math.Min(0.8 * epsGlobal, Math.Min(globalVolAreaCap, Math.Min(0.015 * p10, 0.15 * gapP10)));
            epsReduce = Math.Clamp(epsReduce, epsFloor, 0.8 * epsGlobal);
            res.EpsReduce = epsReduce;

            // Local sliver-rescue envelope (ONLY used on < 6.5 deg slivers in Stage 6B Phase B and Stage 7!):
            // Still 12.5x thinner than wall thickness (0.08 * p10) and 4x smaller than gaps (0.25 * gapP10),
            // while large enough (atan(0.08) ~ 4.6 deg) to lift boundary slivers above 5-8 deg without bridging gaps!
            double optVolCap = Math.Min(epsGlobal, 2.5 * globalVolAreaCap);
            double epsOpt = Math.Min(0.8 * epsGlobal, Math.Min(optVolCap, Math.Min(0.08 * p10, 0.25 * gapP10)));
            res.EpsOpt = Math.Clamp(Math.Max(epsReduce, epsOpt), epsFloor, 0.8 * epsGlobal);

            // Fill unsampled triEps with capped baseline
            for (int tid = 0; tid < triEps.Length; ++tid)
                triEps[tid] = Math.Clamp(Math.Min(triEps[tid], Math.Max(epsReduce, globalVolAreaCap)), epsFloor, epsGlobal);
            res.TriEps = triEps;

            // 5. Envelope-preserving surface simplification (skip if already tiny, e.g. <= 200 tris)
            var mSimp = new DMesh3(mWork, true);
            if (simplify && mSimp.TriangleCount > 200) {
                var red = new Reducer(mSimp) {
                    EdgeFlipTolerance = -1,
                    MaxDeviation = epsReduce,
                    MaxDeviationTwoSided = true,
                    PreventSelfIntersections = true,
                    Progress = cancelF != null ? new ProgressCancel(cancelF) : null
                };
                red.ReduceToTriangleCount(4);
                mSimp = new DMesh3(mSimp, true);
            }
            res.MSimplified = mSimp;

            // Recompute per-triangle eps array sized to mSimp
            var simpEps = new double[mSimp.MaxTriangleID];
            Array.Fill(simpEps, Math.Clamp(Math.Max(epsReduce, globalVolAreaCap), epsFloor, epsGlobal));
            res.TriEps = simpEps;

            // 6. Padded bounding box (guaranteed >= 0.05 * diag margin so box-touching tets are strictly outside)
            AxisAlignedBox3d bb = mSimp.GetBounds();
            double pad = Math.Max(0.05 * res.DiagonalUnit, 4.0 * epsGlobal);
            bb.Expand(pad);
            res.PaddedBox = bb;
            return res;
        }

        static double ray_hit_other(DMeshAABBTree3 tree, DMesh3 m, int selfTid, Vector3d origin, Vector3d dir)
        {
            var ray = new Ray3d(origin, dir);
            int hit = tree.FindNearestHitTriangle(ray, double.MaxValue);
            if (hit < 0 || hit == selfTid) return double.PositiveInfinity;
            Vector3d a = Vector3d.Zero, b = a, c = a;
            m.GetTriVertices(hit, ref a, ref b, ref c);
            var tri = new Triangle3d(a, b, c);
            var intr = new IntrRay3Triangle3(ray, tri);
            return intr.Find() && intr.RayParameter > 0 ? intr.RayParameter : double.PositiveInfinity;
        }

        /// <summary>
        /// Stage 3: Build unconstrained Delaunay3 on simplified surface vertices + padded box + coarse interior/ambient grid.
        /// </summary>
        public static AmbientTetMesh BuildBackgroundMesh(PrepResult prep, int gridDivisions = 10, Func<bool> cancelF = null)
        {
            AxisAlignedBox3d box = prep.PaddedBox;
            var dt = new Delaunay3(box) { SymbolicPerturbation = true };
            double minSep = 1e-7 * prep.DiagonalUnit;
            int hint = -1;

            // Insert simplified surface vertices first
            foreach (int v in prep.MSimplified.VertexIndices()) {
                if (cancelF != null && cancelF()) return null;
                Vector3d p = prep.MSimplified.GetVertex(v);
                dt.Insert(p, hint, minSep, out _);
            }

            // Coarse ambient voxel grid so background tets across empty space / large faces aren't huge
            if (gridDivisions > 1) {
                var tree = new DMeshAABBTree3(prep.MSimplified, true);
                double step = prep.DiagonalUnit / gridDivisions;
                double clearDist2 = (0.35 * step) * (0.35 * step);
                int nx = Math.Max(1, (int)Math.Ceiling(box.Width / step));
                int ny = Math.Max(1, (int)Math.Ceiling(box.Height / step));
                int nz = Math.Max(1, (int)Math.Ceiling(box.Depth / step));
                nx = Math.Min(nx, gridDivisions + 2);
                ny = Math.Min(ny, gridDivisions + 2);
                nz = Math.Min(nz, gridDivisions + 2);

                for (int ix = 1; ix < nx; ++ix) {
                    double x = box.Min.x + box.Width * ix / nx;
                    for (int iy = 1; iy < ny; ++iy) {
                        double y = box.Min.y + box.Height * iy / ny;
                        for (int iz = 1; iz < nz; ++iz) {
                            if (cancelF != null && cancelF()) return null;
                            double z = box.Min.z + box.Depth * iz / nz;
                            var pt = new Vector3d(x, y, z);
                            double d2;
                            int near = tree.FindNearestTriangle(pt, out d2, clearDist2);
                            if (near >= 0 && d2 < clearDist2) continue;
                            dt.Insert(pt, hint, minSep, out _);
                        }
                    }
                }
            }

            return AmbientTetMesh.FromDelaunay3(dt, box, prep.DiagonalUnit / 20.0);
        }
    }
}
