// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Outline-based UV chart packer beside UVPacker (#4508).
// The coarse bitmask occupancy grid and dilation approach follows the idea of jpcy/xatlas (MIT License,
// https://github.com/jpcy/xatlas); this C# implementation is written from scratch and uses exact 2D
// triangle-AABB conservative rasterization, Euclidean disc Minkowski dilation (not Chebyshev), proper
// det=+1 0/90/180/270 degree rotations (no transpose/inversion), exact UVOverlap validation, and
// fallback to UVPacker whenever coverage does not improve or any check fails.
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Outline-based UV chart packer used beside <see cref="UVPacker"/>.
    /// Places true rasterized chart outlines (conservatively rasterized and dilated by Euclidean
    /// <see cref="Padding"/>) onto a coarse <c>ulong</c> bitmask grid, trying proper 0/90/180/270
    /// degree rotations so concave/curved strips can interlock and small charts can tuck into voids.
    /// Falls back to <see cref="UVPacker"/> if the outline layout does not strictly beat its coverage,
    /// lowers padding, overflows float, or introduces any overlap, inversion, or collapsed triangle.
    /// </summary>
    internal class UVOutlinePacker
    {
        public DMesh3 Mesh;
        /// <summary> UV per vertex id; null uses vertex UVs from <see cref="Mesh"/>. </summary>
        public IList<Vector2d> UV;
        /// <summary> Minimum gap between charts and to the unit-square border. </summary>
        public double Padding = 0.005;
        /// <summary> Scale each chart so its UV area matches its 3D surface area. </summary>
        public bool ScaleChartsToSurfaceArea = true;
        /// <summary> Coarse occupancy grid resolution (cells per unit-square side). Default 192 (3 exact 64-bit words per row, cell size 0.00521 >= default 0.005 padding). </summary>
        public int GridResolution = 192;
        /// <summary> Try 4 proper rotations (0, 90, 180, 270 deg) instead of 2 (0, 90 deg). </summary>
        public bool AllowFourRotations = true;
        /// <summary> Number of binary-search iterations on the uniform chart scale. </summary>
        public int ScaleSearchIterations = 12;
        /// <summary> Optional per-triangle chart ids (if null, connected UV components are used). </summary>
        public int[] InputTriangleChart;

        public ParameterizationResult Result;
        public int ChartCount;
        public int[] TriangleChart;
        public double Coverage;
        public double AchievedPadding;
        public bool UsedFallback;
        public string FallbackReason;
        public double ScaleUsed;
        public double GridCellSize;
        public double MinBorderDistance;
        public double MinChartGap;
        public UVOverlap FinalOverlap;
        public int CollapsedCount;
        public int BinarySearchSteps;
        public int PlacementChecks;

        public UVOutlinePacker(DMesh3 mesh)
        {
            Mesh = mesh;
        }

        class Chart
        {
            public int Index;
            public int MinTid;
            public List<int> Verts = new List<int>();
            public List<int> Tris = new List<int>(); // index triples into Verts (local indices)
            public Vector2d[] LocalP;                 // oriented to ContMinBox2, shifted to [0, W] x [0, H], surface-area scaled
            public double W, H;
            public double BoxArea;
            public double UvArea;
            public double SurfArea;
            public bool Degenerate;
        }

        struct NonZeroWord
        {
            public int Row;
            public int Word;
            public ulong Bits;
        }

        struct Mask
        {
            public int W, H;
            public int WordsPerRow;
            public ulong[] Data;
            public NonZeroWord[] NonZero; // sorted by descending popcount for fast early rejection
            public int RunRow, RunCol, RunLen; // the longest run of cells in a row of the mask
            public int ProbeRow;
            public int ProbeCol;
        }

        internal static int GRIDN = int.Parse(System.Environment.GetEnvironmentVariable("UVC_GRIDN") ?? "0"), GRIDR = int.Parse(System.Environment.GetEnvironmentVariable("UVC_GRIDR") ?? "512");
        static double STOL = double.Parse(System.Environment.GetEnvironmentVariable("UVC_STOL") ?? "0.005", System.Globalization.CultureInfo.InvariantCulture);
        internal double UsefulCoverage; // a trial pack that can't get above this coverage stops and returns the baseline
        internal static bool FAST = System.Environment.GetEnvironmentVariable("UVC_FASTPACK") == "1";
        internal bool Serial;
        public ParameterizationResult Compute()
        {
            var baseline = new UVPacker(Mesh) {
                UV = UV,
                Padding = Padding,
                ScaleChartsToSurfaceArea = ScaleChartsToSurfaceArea
            };
            ParameterizationResult baseRes = baseline.Compute();
            return ComputeWithBaseline(baseline, baseRes, true);
        }

        internal ParameterizationResult ComputeWithBaseline(UVPacker baseline, ParameterizationResult baseRes, bool computeBaselineOverlap)
        {
            UsedFallback = false;
            FallbackReason = null;
            BinarySearchSteps = 0;
            PlacementChecks = 0;
            ScaleUsed = 0;
            GridCellSize = 0;
            MinBorderDistance = 0;
            MinChartGap = 0;
            FinalOverlap = null;
            CollapsedCount = 0;
            Coverage = 0;
            AchievedPadding = 0;
            ChartCount = 0;
            TriangleChart = null;
            Result = null;

            if (!baseRes.Succeeded) {
                Result = baseRes;
                UsedFallback = true;
                FallbackReason = "baseline failed: " + baseRes.Error;
                return Result;
            }

            if (GridResolution < 32 || GridResolution > 2048) {
                return UseBaseline(baseline, baseRes, "unsupported grid resolution", computeBaselineOverlap);
            }
            if (Padding < 0 || Padding >= UVPacker.MaxPadding) {
                return UseBaseline(baseline, baseRes, "invalid padding", computeBaselineOverlap);
            }
            if (InputTriangleChart != null && InputTriangleChart.Length < Mesh.MaxTriangleID) {
                throw new ArgumentException("InputTriangleChart length must be at least Mesh.MaxTriangleID.", nameof(InputTriangleChart));
            }
            if (baseline.ChartCount <= 1) {
                return UseBaseline(baseline, baseRes, "single chart", computeBaselineOverlap);
            }

            if (GRIDN > 0 && baseline.ChartCount >= GRIDN) GridResolution = GRIDR; // prototype: finer cells where the pieces are tiny
            int G = GridResolution;
            GridCellSize = 1.0 / G;
            double padCellsF = Padding * G;
            int margin = (int)Math.Ceiling(padCellsF);
            int usable = G - 2 * margin;
            if (usable < 4) {
                return UseBaseline(baseline, baseRes, "padding leaves no grid room", computeBaselineOverlap);
            }

            // Fast exact scale-cap skip when UVPacker already oriented every chart to its ContMinBox2 frame.
            // Because UVOutlinePacker only tries 0/90/180/270 degree rotations of that same frame inside the
            // usable grid square, no scale above baseline is possible if either the longest chart side exceeds
            // usable / G or the packed area already exceeds (usable / G)^2.
            double usableFrac = (double)usable / G;
            if (baseline.Coverage >= usableFrac * usableFrac + 1e-9) {
                return UseBaseline(baseline, baseRes, "area already at grid ceiling", computeBaselineOverlap);
            }
            if (baseline.AllowRotation && baseline.UnrotatedCharts == 0 && baseline.ChartBounds != null && baseline.ChartBounds.Count == baseline.ChartCount) {
                double maxBoxDim = 0.0;
                for (int ci = 0; ci < baseline.ChartBounds.Count; ++ci) {
                    AxisAlignedBox2d b = baseline.ChartBounds[ci];
                    double d = Math.Max(b.Width, b.Height);
                    if (d > maxBoxDim) maxBoxDim = d;
                }
                if (maxBoxDim > usableFrac + 1e-9) {
                    return UseBaseline(baseline, baseRes, "longest chart caps scale at grid border", computeBaselineOverlap);
                }
            }

            IList<Vector2d> srcUV = UV;
            if (srcUV == null) {
                if (!Mesh.HasVertexUVs)
                    return UseBaseline(baseline, baseRes, "mesh has no vertex UVs", computeBaselineOverlap);
                var arr = new Vector2d[Mesh.MaxVertexID];
                foreach (int v in Mesh.VertexIndices())
                    arr[v] = (Vector2d)Mesh.GetVertexUV(v);
                srcUV = arr;
            }

            List<Chart> charts = ExtractCharts(srcUV, baseline.TriangleChart, baseline.ChartCount, out double totalSurfArea, out double totalUvArea);
            if (charts.Count == 0 || !(totalUvArea > 0)) {
                return UseBaseline(baseline, baseRes, "empty or zero-area charts", computeBaselineOverlap);
            }

            // Use baseline's exact uniform scale as the lower bracket.
            // In baseline, each chart's UV area in [0, 1]^2 sums to baseline.Coverage.
            // Since LocalP is already scaled so sum(LocalP tri area) == totalUvArea (or totalSurfArea),
            // chart scale s maps LocalP directly into unit square [0, 1]^2.
            double baseArea = 0.0;
            foreach (Chart c in charts) baseArea += c.UvArea;
            if (!(baseArea > 0) || !MathUtil.IsFinite(baseArea)) {
                return UseBaseline(baseline, baseRes, "invalid local UV area", computeBaselineOverlap);
            }

            // Precompute Euclidean disc dilation offsets for exact conservative separation >= Padding.
            // Two unit grid squares offset by (dx, dy) have minimum Euclidean distance
            // sqrt(max(0, |dx|-1)^2 + max(0, |dy|-1)^2). Block every offset strictly below padCellsF.
            var dilateOffsets = BuildDilateOffsets(padCellsF);

            // Compute scale bounds in LocalP -> [0, 1] units.
            double sBase = Math.Sqrt(baseline.Coverage / baseArea);
            double sMaxArea = Math.Sqrt(((double)usable * usable) / ((double)G * G * baseArea));
            double maxDim = 0.0;
            foreach (Chart c in charts) {
                double d = Math.Max(c.W, c.H);
                if (d > maxDim) maxDim = d;
            }
            double sMaxDim = maxDim > 0 ? (usable - 1e-9) / (G * maxDim) : sMaxArea;
            double hi = Math.Min(sMaxArea, sMaxDim);
            // Start lo slightly below sBase because coarse rounding can differ by ~1 cell.
            double lo = sBase * 0.99;

            if (!(hi > sBase)) {
                return UseBaseline(baseline, baseRes, "no scale room above baseline", computeBaselineOverlap);
            }

            // Sort charts deterministically: largest bounding-box area first.
            charts.Sort((a, b) => {
                int cmp = b.BoxArea.CompareTo(a.BoxArea);
                if (cmp != 0) return cmp;
                cmp = Math.Max(b.W, b.H).CompareTo(Math.Max(a.W, a.H));
                if (cmp != 0) return cmp;
                cmp = b.Verts.Count.CompareTo(a.Verts.Count);
                if (cmp != 0) return cmp;
                return a.MinTid.CompareTo(b.MinTid);
            });

            int rotCount = AllowFourRotations ? 4 : 2;
            int atlasWords = (G + 63) >> 6;
            var atlas = new ulong[G * atlasWords];

            // Record best valid placement.
            bool haveBest = false;
            double bestScale = 0.0;
            int[] bestX = new int[charts.Count];
            int[] bestY = new int[charts.Count];
            int[] bestRot = new int[charts.Count];
            int[] curX = new int[charts.Count];
            int[] curY = new int[charts.Count];
            int[] curRot = new int[charts.Count];

            // Binary search directly in [lo, hi] for strictly > baseline.Coverage.
            bool unitDilation = padCellsF > 0 && padCellsF <= 1.0;
            var rowFreeX = new int[G];
            var swS = System.Diagnostics.Stopwatch.StartNew();
            if (FAST) {
                int P = Serial || gParallel.SerialOnThisThread ? 1 : System.Environment.ProcessorCount;
                for (int it = 0; it < ScaleSearchIterations; ) {
                    if (hi <= sBase || hi - lo <= STOL * sBase) break;
                    if (hi * hi * baseArea < UsefulCoverage * (1 - 1e-9)) break;
                    // the next two levels of the search at once: mid, and the mid of both halves; the path taken is the one of the serial search
                    double m0 = 0.5 * (lo + hi); var q = P >= 3 ? new[] { m0, 0.5 * (lo + m0), 0.5 * (m0 + hi) } : new[] { m0 };
                    var ok = new bool[q.Length]; var X = new int[q.Length][]; var Y = new int[q.Length][]; var RR = new int[q.Length][];
                    Action<int> go = k => { X[k] = new int[charts.Count]; Y[k] = new int[charts.Count]; RR[k] = new int[charts.Count]; ok[k] = TryPackFast(charts, q[k], G, margin, atlasWords, dilateOffsets, unitDilation, rotCount, X[k], Y[k], RR[k]); };
                    if (q.Length == 1) go(0); else System.Threading.Tasks.Parallel.For(0, q.Length, go);
                    int at = 0;
                    for (int lev = 0; lev < (q.Length == 1 ? 1 : 2); ++lev) {
                        if (lev > 0 && (it >= ScaleSearchIterations || hi <= sBase || hi - lo <= STOL * sBase)) break;
                        BinarySearchSteps++; ++it;
                        if (ok[at]) { haveBest = true; bestScale = q[at]; bestX = X[at]; bestY = Y[at]; bestRot = RR[at]; lo = q[at]; at = 2; } else { hi = q[at]; at = 1; }
                    }
                }
                if (haveBest && bestScale * bestScale * baseArea < UsefulCoverage * (1 - 1e-9)) haveBest = false;
            } else
            for (int it = 0; it < ScaleSearchIterations; ++it) {
                if (hi <= sBase || hi - lo <= STOL * sBase)
                    break;
                double mid = 0.5 * (lo + hi);
                BinarySearchSteps++;
                if (TryPackAtScale(charts, mid, G, margin, atlasWords, atlas, rowFreeX, dilateOffsets, unitDilation, rotCount, curX, curY, curRot)) {
                    haveBest = true;
                    bestScale = mid;
                    Array.Copy(curX, bestX, charts.Count);
                    Array.Copy(curY, bestY, charts.Count);
                    Array.Copy(curRot, bestRot, charts.Count);
                    lo = mid;
                } else {
                    hi = mid;
                }
            }

            UVAtlasGenerator.tick("outline: search", swS); swS.Restart();
            if (!haveBest) {
                return UseBaseline(baseline, baseRes, "no outline layout fit above baseline scale", computeBaselineOverlap);
            }

            // Materialize double UVs in [0, 1]^2 using exact rotated integer cell extents matching RotateMask.
            Vector2d[] outUV = new Vector2d[Mesh.MaxVertexID];
            double cellInv = 1.0 / G;
            for (int ci = 0; ci < charts.Count; ++ci) {
                Chart c = charts[ci];
                double s = bestScale;
                double wCell = Math.Max(1, Math.Ceiling(c.W * s * G)) * cellInv;
                double hCell = Math.Max(1, Math.Ceiling(c.H * s * G)) * cellInv;
                double ox = bestX[ci] * cellInv;
                double oy = bestY[ci] * cellInv;
                int rot = bestRot[ci];
                for (int k = 0; k < c.Verts.Count; ++k) {
                    Vector2d p = c.LocalP[k];
                    double px = p.x * s;
                    double py = p.y * s;
                    // Proper CCW 90-degree rotations (det = +1): preserve exact triangle orientation and cell bounds.
                    double rx, ry;
                    switch (rot) {
                        case 1: rx = hCell - py; ry = px; break;
                        case 2: rx = wCell - px; ry = hCell - py; break;
                        case 3: rx = py; ry = wCell - px; break;
                        default: rx = px; ry = py; break;
                    }
                    outUV[c.Verts[k]] = new Vector2d(ox + rx, oy + ry);
                }
            }

            // Verify finite float UVs and coverage strictly above baseline.
            double cov = 0.0;
            foreach (int tid in Mesh.TriangleIndices()) {
                Index3i t = Mesh.GetTriangle(tid);
                cov += 0.5 * Math.Abs((outUV[t.b] - outUV[t.a]).Cross(outUV[t.c] - outUV[t.a]));
            }
            if (cov <= baseline.Coverage) {
                return UseBaseline(baseline, baseRes, $"outline coverage {cov:F4} <= baseline {baseline.Coverage:F4}", computeBaselineOverlap);
            }
            foreach (int vid in Mesh.VertexIndices()) {
                Vector2f f = (Vector2f)outUV[vid];
                if (!MathUtil.IsFinite(f.x) || !MathUtil.IsFinite(f.y) || f.x < 0 || f.x > 1 || f.y < 0 || f.y > 1)
                    return UseBaseline(baseline, baseRes, "non-finite or out-of-range float UV", computeBaselineOverlap);
            }

            // Exact overlap, inversion, and collapsed-triangle check across ALL charts (within + cross-chart).
            if (baseline.ExactCheck && baseline.ZeroAreaInputTriangles > 0)
                baseline.repairRounding(srcUV, outUV, baseline.roundingDefects(srcUV, outUV));
            UVOverlap ov = UVOverlap.Compute(Mesh, outUV);
            int collapsed = UVAtlasGenerator.CollapsedTriangles(Mesh, ov);
            if (ov.OverlappingPairs > 0 || ov.InvertedTriangles > 0 || collapsed > 0) {
                return UseBaseline(baseline, baseRes, $"exact check failed: ov={ov.OverlappingPairs} inv={ov.InvertedTriangles} col={collapsed}", computeBaselineOverlap);
            }

            // Exact Euclidean border & cross-chart separation check against requested Padding (or baseline's lowered padding).
            MeasurePadding(outUV, baseline.TriangleChart, out double minBorder, out double minGap);
            double minReqPad = Math.Min(Padding, baseline.AchievedPadding) - 1e-12;
            if (minBorder < minReqPad || minGap < minReqPad) {
                return UseBaseline(baseline, baseRes, $"achieved padding too small: border={minBorder:F6} gap={minGap:F6} req={minReqPad:F6}", computeBaselineOverlap);
            }

            UVAtlasGenerator.tick("outline: checks", swS);
            Result = new ParameterizationResult() {
                Status = ParameterizationStatus.Success,
                UV = outUV,
                Converged = true,
                Distortion = ParameterizationDistortion.Compute(Mesh, outUV)
            };
            ChartCount = baseline.ChartCount;
            TriangleChart = baseline.TriangleChart;
            Coverage = cov;
            AchievedPadding = Math.Min(minBorder, minGap);
            ScaleUsed = bestScale;
            MinBorderDistance = minBorder;
            MinChartGap = minGap;
            FinalOverlap = ov;
            CollapsedCount = collapsed;
            return Result;
        }

        ParameterizationResult UseBaseline(UVPacker baseline, ParameterizationResult baseRes, string reason, bool computeOverlap)
        {
            UsedFallback = true;
            FallbackReason = reason;
            Result = baseRes;
            ChartCount = baseline.ChartCount;
            TriangleChart = baseline.TriangleChart;
            Coverage = baseline.Coverage;
            AchievedPadding = baseline.AchievedPadding;
            if (computeOverlap) {
                FinalOverlap = UVOverlap.Compute(Mesh, baseRes.UV);
                CollapsedCount = UVAtlasGenerator.CollapsedTriangles(Mesh, FinalOverlap);
            }
            return Result;
        }

        List<Chart> ExtractCharts(IList<Vector2d> srcUV, int[] triChart, int chartCount, out double totalSurfArea, out double totalUvArea)
        {
            totalSurfArea = 0.0;
            totalUvArea = 0.0;
            var byChart = new Chart[chartCount];
            var vMaps = new Dictionary<int, int>[chartCount];
            for (int i = 0; i < chartCount; ++i) {
                byChart[i] = new Chart() { Index = i, MinTid = int.MaxValue };
                vMaps[i] = new Dictionary<int, int>();
            }
            foreach (int tid in Mesh.TriangleIndices()) {
                int ci = InputTriangleChart != null ? InputTriangleChart[tid] : triChart[tid];
                if (ci < 0 || ci >= chartCount) continue;
                Chart c = byChart[ci];
                if (tid < c.MinTid) c.MinTid = tid;
                Index3i t = Mesh.GetTriangle(tid);
                c.SurfArea += Mesh.GetTriArea(tid);
                c.UvArea += 0.5 * Math.Abs((srcUV[t.b] - srcUV[t.a]).Cross(srcUV[t.c] - srcUV[t.a]));
                var map = vMaps[ci];
                for (int j = 0; j < 3; ++j) {
                    int vid = t[j];
                    if (!map.TryGetValue(vid, out int li)) {
                        li = c.Verts.Count;
                        map[vid] = li;
                        c.Verts.Add(vid);
                    }
                    c.Tris.Add(li);
                }
            }

            var list = new List<Chart>(chartCount);
            foreach (Chart c in byChart) {
                if (c.Tris.Count == 0) continue;
                double s = 1.0;
                if (ScaleChartsToSurfaceArea && c.SurfArea > 0 && c.UvArea > 0)
                    s = Math.Sqrt(c.SurfArea / c.UvArea);
                else if (ScaleChartsToSurfaceArea && c.UvArea == 0)
                    c.Degenerate = true;

                // Scale before ContMinBox2 to match UVPacker.prepare() identically.
                var pts = new Vector2d[c.Verts.Count];
                for (int k = 0; k < c.Verts.Count; ++k) pts[k] = srcUV[c.Verts[k]] * s;

                // Orient each chart to its minimum-area bounding rectangle using a proper rotation (det = +1).
                Vector2d ax = Vector2d.AxisX, ay = Vector2d.AxisY;
                if (pts.Length >= 3) {
                    var mb = new ContMinBox2(pts, 1e-10, QueryNumberType.QT_DOUBLE, false).MinBox;
                    Vector2d pick = mb.Extent.y > mb.Extent.x ? mb.AxisY : mb.AxisX;
                    if (pick.Length > 0 && MathUtil.IsFinite(pick.x) && MathUtil.IsFinite(pick.y)) {
                        ax = pick.Normalized;
                        ay = new Vector2d(-ax.y, ax.x); // enforce right-handed det = +1
                    }
                }
                double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
                double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
                var lp = new Vector2d[pts.Length];
                for (int k = 0; k < pts.Length; ++k) {
                    double px = pts[k].Dot(ax);
                    double py = pts[k].Dot(ay);
                    lp[k] = new Vector2d(px, py);
                    if (px < minX) minX = px;
                    if (px > maxX) maxX = px;
                    if (py < minY) minY = py;
                    if (py > maxY) maxY = py;
                }
                for (int k = 0; k < lp.Length; ++k)
                    lp[k] = new Vector2d(lp[k].x - minX, lp[k].y - minY);

                c.LocalP = lp;
                c.W = Math.Max(0, maxX - minX);
                c.H = Math.Max(0, maxY - minY);
                c.BoxArea = c.W * c.H;
                c.UvArea = c.UvArea * s * s;
                totalSurfArea += c.SurfArea;
                totalUvArea += c.UvArea;
                list.Add(c);
            }
            return list;
        }

        static List<Index2i> BuildDilateOffsets(double padCellsF)
        {
            var offs = new List<Index2i>();
            int r = (int)Math.Ceiling(padCellsF) + 1;
            double r2 = padCellsF * padCellsF;
            for (int dy = -r; dy <= r; ++dy) {
                int ay = dy < 0 ? -dy : dy;
                double my = ay > 1 ? ay - 1 : 0;
                for (int dx = -r; dx <= r; ++dx) {
                    int ax = dx < 0 ? -dx : dx;
                    double mx = ax > 1 ? ax - 1 : 0;
                    if ((dx == 0 && dy == 0) || mx * mx + my * my < r2)
                        offs.Add(new Index2i(dx, dy));
                }
            }
            return offs;
        }

        bool TryPackAtScale(
            List<Chart> charts, double scale, int G, int margin, int atlasWords, ulong[] atlas, int[] rowFreeX,
            List<Index2i> dilateOffsets, bool unitDilation, int rotCount, int[] outX, int[] outY, int[] outRot)
        {
            Array.Clear(atlas, 0, atlas.Length);
            for (int i = 0; i < G; ++i) rowFreeX[i] = margin;
            int dilatePadY = 1;
            if (!unitDilation) {
                dilatePadY = 0;
                for (int i = 0; i < dilateOffsets.Count; ++i) {
                    int ay = dilateOffsets[i].b < 0 ? -dilateOffsets[i].b : dilateOffsets[i].b;
                    if (ay > dilatePadY) dilatePadY = ay;
                }
            }
            double sg = scale * G;
            int maxCoord = G - margin;
            int usedW = margin;
            int usedH = margin;

            var masks = new Mask[rotCount];
            for (int ci = 0; ci < charts.Count; ++ci) {
                Chart c = charts[ci];
                double wF = c.W * sg;
                double hF = c.H * sg;
                int w0 = Math.Max(1, (int)Math.Ceiling(wF));
                int h0 = Math.Max(1, (int)Math.Ceiling(hF));
                if (margin + w0 > maxCoord && margin + h0 > maxCoord) return false;
                if (margin + Math.Min(w0, h0) > maxCoord) return false;

                // 1x1 charts are invariant under rotation.
                int rc = (w0 == 1 && h0 == 1) ? 1 : rotCount;

                // Build masks for rotations (0, 90, 180, 270 deg).
                masks[0] = RasterizeChart(c, sg, w0, h0, 0);
                for (int r = 1; r < rc; ++r)
                    masks[r] = RotateMask(masks[0], r);

                // First chart goes directly at (margin, margin).
                if (ci == 0) {
                    int r0 = (margin + w0 <= maxCoord && margin + h0 <= maxCoord) ? 0 : 1;
                    Mask m0 = masks[r0];
                    if (margin + m0.W > maxCoord || margin + m0.H > maxCoord) return false;
                    outX[0] = margin;
                    outY[0] = margin;
                    outRot[0] = r0;
                    if (unitDilation) StampDilatedUnit(atlas, atlasWords, G, m0, margin, margin);
                    else StampDilated(atlas, atlasWords, G, m0, margin, margin, dilateOffsets);
                    UpdateRowFreeX(atlas, atlasWords, G, rowFreeX, margin - dilatePadY, margin + m0.H - 1 + dilatePadY, maxCoord);
                    usedW = margin + m0.W;
                    usedH = margin + m0.H;
                    continue;
                }

                // Step 1: fast early-exit pass looking for any position strictly inside [margin, usedW] x [margin, usedH].
                bool placed = false;
                int bx = 0, by = 0, br = 0;
                int bestArea = int.MaxValue;
                int bestMax = int.MaxValue;

                for (int r = 0; r < rc && !placed; ++r) {
                    Mask m = masks[r];
                    int limX = usedW - m.W;
                    int limY = usedH - m.H;
                    if (limX < margin || limY < margin) continue;
                    int pRow = m.ProbeRow, pCol = m.ProbeCol;
                    for (int y = margin; y <= limY && !placed; ++y) {
                        int x = Math.Max(margin, rowFreeX[y + pRow] - pCol);
                        if (x > limX) continue;
                        int aRowBase = (y + pRow) * atlasWords;
                        while (x <= limX) {
                            int nx = NextFreeX(atlas, aRowBase, x + pCol, limX + pCol) - pCol;
                            if (nx > limX) break;
                            PlacementChecks++;
                            if (CanPlace(atlas, atlasWords, m, nx, y)) {
                                bx = nx; by = y; br = r;
                                placed = true;
                                break;
                            }
                            x = nx + 1;
                        }
                    }
                }

                // Step 2: if no interior gap fit, search only the expansion border minimizing max(usedW, x+w)*max(usedH, y+h).
                if (!placed) {
                    for (int r = 0; r < rc; ++r) {
                        Mask m = masks[r];
                        int maxX = maxCoord - m.W;
                        int maxY = maxCoord - m.H;
                        if (maxX < margin || maxY < margin) continue;
                        int pRow = m.ProbeRow, pCol = m.ProbeCol;
                        int intLimY = usedH - m.H;
                        int intSkipX = Math.Max(margin, usedW - m.W + 1);
                        for (int y = margin; y <= maxY; ++y) {
                            int nh = Math.Max(usedH, y + m.H) - margin;
                            int xStart = y <= intLimY ? intSkipX : margin;
                            if (xStart > maxX) continue;
                            int minNw = Math.Max(usedW, xStart + m.W) - margin;
                            if (nh * minNw > bestArea) { if (y > intLimY) break; continue; }
                            int x = Math.Max(xStart, rowFreeX[y + pRow] - pCol);
                            if (x > maxX) continue;
                            int aRowBase = (y + pRow) * atlasWords;
                            while (x <= maxX) {
                                int nw = Math.Max(usedW, x + m.W) - margin;
                                int area = nw * nh;
                                if (area > bestArea) break;
                                int mx = Math.Max(nw, nh);
                                if (area == bestArea && mx >= bestMax) { x++; continue; }
                                int nx = NextFreeX(atlas, aRowBase, x + pCol, maxX + pCol) - pCol;
                                if (nx > maxX) break;
                                if (nx != x) { x = nx; continue; }
                                PlacementChecks++;
                                if (CanPlace(atlas, atlasWords, m, x, y)) {
                                    bestArea = area;
                                    bestMax = mx;
                                    bx = x; by = y; br = r;
                                    placed = true;
                                    break;
                                }
                                x++;
                            }
                        }
                    }
                }

                if (!placed) return false;
                Mask chosen = masks[br];
                outX[ci] = bx;
                outY[ci] = by;
                outRot[ci] = br;
                if (unitDilation) StampDilatedUnit(atlas, atlasWords, G, chosen, bx, by);
                else StampDilated(atlas, atlasWords, G, chosen, bx, by, dilateOffsets);
                UpdateRowFreeX(atlas, atlasWords, G, rowFreeX, by - dilatePadY, by + chosen.H - 1 + dilatePadY, maxCoord);
                if (bx + chosen.W > usedW) usedW = bx + chosen.W;
                if (by + chosen.H > usedH) usedH = by + chosen.H;
            }
            return true;
        }

        bool TryPackFast(
            List<Chart> charts, double scale, int G, int margin, int atlasWords,
            List<Index2i> dilateOffsets, bool unitDilation, int rotCount, int[] outX, int[] outY, int[] outRot)
        {
            var atlas = new ulong[G * atlasWords]; var rowFreeX = new int[G]; var rowRun = new int[G]; for (int i = 0; i < G; ++i) rowRun[i] = G; // upper bound of the longest free run of each row
            var seen = new Dictionary<MaskKey, Start>();
            for (int i = 0; i < G; ++i) rowFreeX[i] = margin;
            int dilatePadY = 1;
            if (!unitDilation) {
                dilatePadY = 0;
                for (int i = 0; i < dilateOffsets.Count; ++i) {
                    int ay = dilateOffsets[i].b < 0 ? -dilateOffsets[i].b : dilateOffsets[i].b;
                    if (ay > dilatePadY) dilatePadY = ay;
                }
            }
            double sg = scale * G;
            int maxCoord = G - margin;
            int usedW = margin;
            int usedH = margin;

            var masks = new Mask[rotCount];
            for (int ci = 0; ci < charts.Count; ++ci) {
                Chart c = charts[ci];
                double wF = c.W * sg;
                double hF = c.H * sg;
                int w0 = Math.Max(1, (int)Math.Ceiling(wF));
                int h0 = Math.Max(1, (int)Math.Ceiling(hF));
                if (margin + w0 > maxCoord && margin + h0 > maxCoord) return false;
                if (margin + Math.Min(w0, h0) > maxCoord) return false;

                // 1x1 charts are invariant under rotation.
                int rc = (w0 == 1 && h0 == 1) ? 1 : rotCount;

                // Build masks for rotations (0, 90, 180, 270 deg).
                masks[0] = RasterizeChart(c, sg, w0, h0, 0);
                int have = 1;

                // First chart goes directly at (margin, margin).
                if (ci == 0) {
                    int r0 = (margin + w0 <= maxCoord && margin + h0 <= maxCoord) ? 0 : 1; if (r0 == 1) { masks[1] = RotateMask(masks[0], 1); }
                    Mask m0 = masks[r0];
                    if (margin + m0.W > maxCoord || margin + m0.H > maxCoord) return false;
                    outX[0] = margin;
                    outY[0] = margin;
                    outRot[0] = r0;
                    if (unitDilation) StampDilatedUnit(atlas, atlasWords, G, m0, margin, margin);
                    else StampDilated(atlas, atlasWords, G, m0, margin, margin, dilateOffsets);
                    UpdateRowFreeX(atlas, atlasWords, G, rowFreeX, margin - dilatePadY, margin + m0.H - 1 + dilatePadY, maxCoord); UpdateRuns(atlas, atlasWords, G, rowRun, margin - dilatePadY, margin + m0.H - 1 + dilatePadY, margin, maxCoord);
                    usedW = margin + m0.W;
                    usedH = margin + m0.H;
                    continue;
                }

                // Step 1: fast early-exit pass looking for any position strictly inside [margin, usedW] x [margin, usedH].
                bool placed = false;
                int bx = 0, by = 0, br = 0;
                int bestArea = int.MaxValue;
                int bestMax = int.MaxValue;

                // an equal outline was placed before and the used area hasn't grown since: everything before its place is taken
                var key = new MaskKey(masks[0]); Start st; int sr = 0, sy = margin, sx = 0; if (seen.TryGetValue(key, out st) && st.UW == usedW && st.UH == usedH) { sr = st.R; sy = st.Y; sx = st.X; }
                for (int r = sr; r < rc && !placed; ++r) {
                    if (r >= have) { for (; have <= r; ++have) masks[have] = RotateMask(masks[0], have); }
                    Mask m = masks[r];
                    int limX = usedW - m.W;
                    int limY = usedH - m.H;
                    if (limX < margin || limY < margin) continue;
                    int pRow = m.RunRow, pCol = m.RunCol, pLen = m.RunLen;
                    for (int y = r == sr ? sy : margin; y <= limY && !placed; ++y) {
                        if (rowRun[y + pRow] < pLen) continue;
                        int x = Math.Max(margin, rowFreeX[y + pRow] - pCol); if (r == sr && y == sy && sx > x) x = sx;
                        if (x > limX) continue;
                        int aRowBase = (y + pRow) * atlasWords;
                        while (x <= limX) {
                            int nx = NextRun(atlas, aRowBase, x + pCol, limX + pCol, pLen) - pCol;
                            if (nx > limX) break;
                            if (CanPlace(atlas, atlasWords, m, nx, y)) {
                                bx = nx; by = y; br = r;
                                placed = true;
                                break;
                            }
                            x = nx + 1;
                        }
                    }
                }

                if (placed) seen[key] = new Start { UW = usedW, UH = usedH, R = br, Y = by, X = bx };
                // Step 2: if no interior gap fit, search only the expansion border minimizing max(usedW, x+w)*max(usedH, y+h).
                if (!placed) {
                    for (; have < rc; ++have) masks[have] = RotateMask(masks[0], have);
                    for (int r = 0; r < rc; ++r) {
                        Mask m = masks[r];
                        int maxX = maxCoord - m.W;
                        int maxY = maxCoord - m.H;
                        if (maxX < margin || maxY < margin) continue;
                        int pRow = m.RunRow, pCol = m.RunCol, pLen = m.RunLen;
                        int intLimY = usedH - m.H;
                        int intSkipX = Math.Max(margin, usedW - m.W + 1);
                        for (int y = margin; y <= maxY; ++y) {
                            int nh = Math.Max(usedH, y + m.H) - margin;
                            int xStart = y <= intLimY ? intSkipX : margin;
                            if (xStart > maxX) continue;
                            int minNw = Math.Max(usedW, xStart + m.W) - margin;
                            if (nh * minNw > bestArea) { if (y > intLimY) break; continue; }
                            if (rowRun[y + pRow] < pLen) continue;
                            int x = Math.Max(xStart, rowFreeX[y + pRow] - pCol);
                            if (x > maxX) continue;
                            int aRowBase = (y + pRow) * atlasWords;
                            while (x <= maxX) {
                                int nw = Math.Max(usedW, x + m.W) - margin;
                                int area = nw * nh;
                                if (area > bestArea) break;
                                int mx = Math.Max(nw, nh);
                                if (area == bestArea && mx >= bestMax) { x++; continue; }
                                int nx = NextRun(atlas, aRowBase, x + pCol, maxX + pCol, pLen) - pCol;
                                if (nx > maxX) break;
                                if (nx != x) { x = nx; continue; }
                                    if (CanPlace(atlas, atlasWords, m, x, y)) {
                                    bestArea = area;
                                    bestMax = mx;
                                    bx = x; by = y; br = r;
                                    placed = true;
                                    break;
                                }
                                x++;
                            }
                        }
                    }
                }

                if (!placed) return false;
                Mask chosen = masks[br];
                outX[ci] = bx;
                outY[ci] = by;
                outRot[ci] = br;
                if (unitDilation) StampDilatedUnit(atlas, atlasWords, G, chosen, bx, by);
                else StampDilated(atlas, atlasWords, G, chosen, bx, by, dilateOffsets);
                UpdateRowFreeX(atlas, atlasWords, G, rowFreeX, by - dilatePadY, by + chosen.H - 1 + dilatePadY, maxCoord); UpdateRuns(atlas, atlasWords, G, rowRun, by - dilatePadY, by + chosen.H - 1 + dilatePadY, margin, maxCoord);
                if (bx + chosen.W > usedW) usedW = bx + chosen.W;
                if (by + chosen.H > usedH) usedH = by + chosen.H;
            }
            return true;
        }

        struct Start { public int UW, UH, R, Y, X; }
        struct MaskKey : IEquatable<MaskKey> {
            readonly int W, H, Hash; readonly ulong[] D;
            public MaskKey(Mask m) { W = m.W; H = m.H; D = m.Data; ulong h = (ulong)(W * 65537 + H); foreach (ulong d in D) h = (h ^ d) * 0x9E3779B97F4A7C15UL ^ (h >> 29); Hash = (int)(h ^ (h >> 32)); }
            public bool Equals(MaskKey o) { if (W != o.W || H != o.H || Hash != o.Hash || D.Length != o.D.Length) return false; for (int i = 0; i < D.Length; ++i) if (D[i] != o.D[i]) return false; return true; }
            public override bool Equals(object o) { return o is MaskKey && Equals((MaskKey)o); }
            public override int GetHashCode() { return Hash; }
        }
        // first x' in [x, xMax] with len free cells from x' on; xMax + 1 if there is none
        static int NextRun(ulong[] atlas, int rowBase, int x, int xMax, int len) {
            while (true) {
                x = NextFreeX(atlas, rowBase, x, xMax); if (x > xMax) return xMax + 1;
                int p = x, end = x + len;
                while (p < end) { ulong b = atlas[rowBase + (p >> 6)] >> (p & 63); if (b != 0) { p += BitIndex(b & (ulong)-(long)b); break; } p = ((p >> 6) + 1) << 6; }
                if (p >= end) return x; x = p;
            }
        }
        static void UpdateRuns(ulong[] atlas, int atlasWords, int G, int[] rowRun, int y0, int y1, int x0, int x1) {
            if (y0 < 0) y0 = 0; if (y1 >= G) y1 = G - 1;
            for (int y = y0; y <= y1; ++y) {
                int rb = y * atlasWords, best = 0, x = x0;
                while (x < x1) {
                    x = NextFreeX(atlas, rb, x, x1 - 1); if (x >= x1) break; int p = x;
                    while (p < x1) { ulong b = atlas[rb + (p >> 6)] >> (p & 63); if (b != 0) { p += BitIndex(b & (ulong)-(long)b); break; } p = ((p >> 6) + 1) << 6; }
                    if (p > x1) p = x1; if (p - x > best) best = p - x; x = p;
                }
                rowRun[y] = best;
            }
        }

        static void UpdateRowFreeX(ulong[] atlas, int atlasWords, int G, int[] rowFreeX, int y0, int y1, int maxCoord)
        {
            if (y0 < 0) y0 = 0;
            if (y1 >= G) y1 = G - 1;
            for (int y = y0; y <= y1; ++y) {
                int x = rowFreeX[y];
                if (x >= maxCoord) continue;
                int rb = y * atlasWords;
                while (x < maxCoord) {
                    int wi = x >> 6;
                    int sh = x & 63;
                    ulong free = ~atlas[rb + wi] >> sh;
                    if (free != 0) {
                        x += BitIndex(free & (ulong)-(long)free);
                        break;
                    }
                    x = (wi + 1) << 6;
                }
                rowFreeX[y] = x > maxCoord ? maxCoord : x;
            }
        }

        static Mask RasterizeChart(Chart c, double sg, int w, int h, int rot)
        {
            int wpr = (w + 63) >> 6;
            var data = new ulong[h * wpr];
            Vector2d[] lp = c.LocalP;
            double wScaled = c.W * sg;
            double hScaled = c.H * sg;

            for (int t = 0; t < c.Tris.Count; t += 3) {
                Vector2d a = lp[c.Tris[t]] * sg;
                Vector2d b = lp[c.Tris[t + 1]] * sg;
                Vector2d d = lp[c.Tris[t + 2]] * sg;
                double minX = Math.Min(a.x, Math.Min(b.x, d.x));
                double maxX = Math.Max(a.x, Math.Max(b.x, d.x));
                double minY = Math.Min(a.y, Math.Min(b.y, d.y));
                double maxY = Math.Max(a.y, Math.Max(b.y, d.y));

                int x0 = Math.Max(0, Math.Min(w - 1, (int)Math.Floor(minX)));
                int x1 = Math.Max(0, Math.Min(w - 1, (int)Math.Floor(maxX)));
                int y0 = Math.Max(0, Math.Min(h - 1, (int)Math.Floor(minY)));
                int y1 = Math.Max(0, Math.Min(h - 1, (int)Math.Floor(maxY)));

                // Ensure CCW order for half-plane checks.
                double area2 = (b.x - a.x) * (d.y - a.y) - (b.y - a.y) * (d.x - a.x);
                if (area2 < 0) { Vector2d tmp = b; b = d; d = tmp; }

                // Edge normals pointing inward for CCW triangle (a, b, d).
                double n0x = -(b.y - a.y), n0y = b.x - a.x;
                double n1x = -(d.y - b.y), n1y = d.x - b.x;
                double n2x = -(a.y - d.y), n2y = a.x - d.x;
                double c0 = (n0x >= 0 ? 1 : 0) * n0x + (n0y >= 0 ? 1 : 0) * n0y;
                double c1 = (n1x >= 0 ? 1 : 0) * n1x + (n1y >= 0 ? 1 : 0) * n1y;
                double c2 = (n2x >= 0 ? 1 : 0) * n2x + (n2y >= 0 ? 1 : 0) * n2y;
                double eps = 1e-12 * Math.Max(1.0, Math.Max(wScaled, hScaled));
                bool degen = Math.Abs(area2) <= eps * eps;

                for (int cy = y0; cy <= y1; ++cy) {
                    int rowBase = cy * wpr;
                    for (int cx = x0; cx <= x1; ++cx) {
                        if (!degen) {
                            if (n0x * (cx - a.x) + n0y * (cy - a.y) + c0 < -eps) continue;
                            if (n1x * (cx - b.x) + n1y * (cy - b.y) + c1 < -eps) continue;
                            if (n2x * (cx - d.x) + n2y * (cy - d.y) + c2 < -eps) continue;
                        }
                        data[rowBase + (cx >> 6)] |= 1UL << (cx & 63);
                    }
                }
            }
            return FinalizeMask(w, h, wpr, data);
        }

        static Mask RotateMask(Mask src, int rot)
        {
            int w = (rot & 1) == 1 ? src.H : src.W;
            int h = (rot & 1) == 1 ? src.W : src.H;
            int wpr = (w + 63) >> 6;
            var data = new ulong[h * wpr];
            for (int y = 0; y < src.H; ++y) {
                int sBase = y * src.WordsPerRow;
                for (int sw = 0; sw < src.WordsPerRow; ++sw) {
                    ulong bits = src.Data[sBase + sw];
                    while (bits != 0) {
                        ulong lsb = bits & (ulong)-(long)bits;
                        int bit = BitIndex(lsb);
                        int x = (sw << 6) + bit;
                        bits ^= lsb;
                        int rx, ry;
                        switch (rot) {
                            case 1: rx = src.H - 1 - y; ry = x; break;
                            case 2: rx = src.W - 1 - x; ry = src.H - 1 - y; break;
                            case 3: rx = y; ry = src.W - 1 - x; break;
                            default: rx = x; ry = y; break;
                        }
                        data[ry * wpr + (rx >> 6)] |= 1UL << (rx & 63);
                    }
                }
            }
            return FinalizeMask(w, h, wpr, data);
        }

        static Mask FinalizeMask(int w, int h, int wpr, ulong[] data)
        {
            var nz = new List<NonZeroWord>();
            int bestRow = 0, bestRowBits = -1;
            int probeCol = 0;
            for (int y = 0; y < h; ++y) {
                int rb = y * wpr;
                int rowBits = 0;
                int firstCol = -1;
                for (int wi = 0; wi < wpr; ++wi) {
                    ulong b = data[rb + wi];
                    if (b != 0) {
                        nz.Add(new NonZeroWord() { Row = y, Word = wi, Bits = b });
                        rowBits += PopCount(b);
                        if (firstCol < 0) {
                            ulong lsb = b & (ulong)-(long)b;
                            firstCol = (wi << 6) + BitIndex(lsb);
                        }
                    }
                }
                if (rowBits > bestRowBits && firstCol >= 0) {
                    bestRowBits = rowBits;
                    bestRow = y;
                    probeCol = firstCol;
                }
            }
            int rr = 0, rc0 = 0, rl = 0;
            for (int y = 0; y < h; ++y) { int rb = y * wpr, run = 0; for (int x = 0; x < w; ++x) { if ((data[rb + (x >> 6)] >> (x & 63) & 1) != 0) { if (++run > rl) { rl = run; rr = y; rc0 = x - run + 1; } } else run = 0; } }
            nz.Sort((a, b) => PopCount(b.Bits).CompareTo(PopCount(a.Bits)));
            return new Mask() { W = w, H = h, WordsPerRow = wpr, Data = data, NonZero = nz.ToArray(), ProbeRow = bestRow, ProbeCol = probeCol, RunRow = rr, RunCol = rc0, RunLen = rl };
        }

        static int NextFreeX(ulong[] atlas, int rowBase, int x, int xMax)
        {
            while (x <= xMax) {
                int wi = x >> 6;
                int sh = x & 63;
                ulong free = ~atlas[rowBase + wi] >> sh;
                if (free != 0) {
                    ulong lsb = free & (ulong)-(long)free;
                    return x + BitIndex(lsb);
                }
                x = (wi + 1) << 6;
            }
            return xMax + 1;
        }

        static int PopCount(ulong x)
        {
            x -= (x >> 1) & 0x5555555555555555UL;
            x = (x & 0x3333333333333333UL) + ((x >> 2) & 0x3333333333333333UL);
            x = (x + (x >> 4)) & 0x0f0f0f0f0f0f0f0fUL;
            return (int)((x * 0x0101010101010101UL) >> 56);
        }

        static bool CanPlace(ulong[] atlas, int atlasWords, Mask m, int ox, int oy)
        {
            int shift = ox & 63;
            int wOff = ox >> 6;
            NonZeroWord[] nz = m.NonZero;
            if (shift == 0) {
                for (int i = 0; i < nz.Length; ++i) {
                    int ay = oy + nz[i].Row;
                    if ((atlas[ay * atlasWords + wOff + nz[i].Word] & nz[i].Bits) != 0)
                        return false;
                }
            } else {
                int rShift = 64 - shift;
                for (int i = 0; i < nz.Length; ++i) {
                    int ay = oy + nz[i].Row;
                    int idx = ay * atlasWords + wOff + nz[i].Word;
                    ulong b = nz[i].Bits;
                    if ((atlas[idx] & (b << shift)) != 0)
                        return false;
                    ulong hi = b >> rShift;
                    if (hi != 0 && (atlas[idx + 1] & hi) != 0)
                        return false;
                }
            }
            return true;
        }

        static void StampDilated(ulong[] atlas, int atlasWords, int G, Mask m, int ox, int oy, List<Index2i> dilateOffsets)
        {
            NonZeroWord[] nz = m.NonZero;
            for (int oi = 0; oi < dilateOffsets.Count; ++oi) {
                int dx = dilateOffsets[oi].a;
                int dy = dilateOffsets[oi].b;
                int bx = ox + dx;
                int by = oy + dy;
                // Clip horizontal words against [0, G-1] safely via per-word shift & mask.
                for (int i = 0; i < nz.Length; ++i) {
                    int ay = by + nz[i].Row;
                    if (ay < 0 || ay >= G) continue;
                    int sx = bx + (nz[i].Word << 6);
                    ulong b = nz[i].Bits;
                    int rb = ay * atlasWords;
                    if (sx >= 0) {
                        int wi = sx >> 6;
                        int sh = sx & 63;
                        if (wi < atlasWords) atlas[rb + wi] |= b << sh;
                        if (sh != 0 && wi + 1 < atlasWords) atlas[rb + wi + 1] |= b >> (64 - sh);
                    } else {
                        int left = -sx;
                        if (left < 64) atlas[rb] |= b >> left;
                    }
                }
            }
        }

        // Exact 3x3 Minkowski dilation for 0 < padCellsF <= 1.0 (matches BuildDilateOffsets without 9 loops).
        // Since ox >= margin >= 1 and oy >= margin >= 1, sx = ox + (word << 6) >= 1 and ay in [1, G-2].
        static void StampDilatedUnit(ulong[] atlas, int atlasWords, int G, Mask m, int ox, int oy)
        {
            NonZeroWord[] nz = m.NonZero;
            for (int i = 0; i < nz.Length; ++i) {
                int ay = oy + nz[i].Row;
                int sx = ox + (nz[i].Word << 6);
                ulong b = nz[i].Bits;
                int wi = sx >> 6;
                int sh = sx & 63;
                ulong lo = b << sh;
                ulong hi = sh != 0 ? (b >> (64 - sh)) : 0UL;
                // Since sh in [0, 63], bit 63 of hi is always 0, so hi >> 63 is always 0.
                ulong wPrev = lo << 63;
                ulong wCur = lo | (lo << 1) | (lo >> 1) | (hi << 63);
                ulong wNext = hi | (hi << 1) | (hi >> 1) | (lo >> 63);
                int y0 = ay > 0 ? ay - 1 : 0;
                int y1 = ay + 1 < G ? ay + 1 : G - 1;
                for (int y = y0; y <= y1; ++y) {
                    int rb = y * atlasWords;
                    if (wPrev != 0 && wi > 0) atlas[rb + wi - 1] |= wPrev;
                    if (wCur != 0 && wi < atlasWords) atlas[rb + wi] |= wCur;
                    if (wNext != 0 && wi + 1 < atlasWords) atlas[rb + wi + 1] |= wNext;
                }
            }
        }

        // De Bruijn bit index for a single set bit (netstandard2.0 compatible).
        static readonly int[] DeBruijn64 = {
             0,  1, 48,  2, 57, 49, 28,  3,
            61, 58, 50, 42, 38, 29, 17,  4,
            62, 55, 59, 36, 53, 51, 43, 22,
            45, 39, 33, 30, 24, 18, 12,  5,
            63, 47, 56, 27, 60, 41, 37, 16,
            54, 35, 52, 21, 44, 32, 23, 11,
            46, 26, 40, 15, 34, 20, 31, 10,
            25, 14, 19,  9, 13,  8,  7,  6
        };

        static int BitIndex(ulong lsb)
        {
            return DeBruijn64[(lsb * 0x03f79d71b4cb0a89UL) >> 58];
        }

        void MeasurePadding(Vector2d[] uv, int[] triChart, out double minBorder, out double minGap)
        {
            minBorder = double.PositiveInfinity;
            var edgeCount = new Dictionary<(int, int), (int Count, int Chart)>();
            foreach (int tid in Mesh.TriangleIndices()) {
                Index3i t = Mesh.GetTriangle(tid);
                int ci = triChart[tid];
                for (int j = 0; j < 3; ++j) {
                    Vector2d p = uv[t[j]];
                    double b = Math.Min(Math.Min(p.x, 1.0 - p.x), Math.Min(p.y, 1.0 - p.y));
                    if (b < minBorder) minBorder = b;
                    int u = t[j], v = t[(j + 1) % 3];
                    var key = u < v ? (u, v) : (v, u);
                    if (edgeCount.TryGetValue(key, out var e)) edgeCount[key] = (e.Count + 1, e.Chart);
                    else edgeCount[key] = (1, ci);
                }
            }
            var bEdges = new List<(Vector2d A, Vector2d B, int Chart, double MinX, double MaxX, double MinY, double MaxY)>();
            foreach (var kv in edgeCount) {
                if (kv.Value.Count == 1) {
                    Vector2d a = uv[kv.Key.Item1], b = uv[kv.Key.Item2];
                    bEdges.Add((a, b, kv.Value.Chart, Math.Min(a.x, b.x), Math.Max(a.x, b.x), Math.Min(a.y, b.y), Math.Max(a.y, b.y)));
                }
            }
            bEdges.Sort((x, y) => x.MinX.CompareTo(y.MinX));
            minGap = double.PositiveInfinity;
            for (int i = 0; i < bEdges.Count; ++i) {
                var ei = bEdges[i];
                for (int j = i + 1; j < bEdges.Count; ++j) {
                    var ej = bEdges[j];
                    if (ej.MinX - ei.MaxX >= minGap) break;
                    if (ei.Chart == ej.Chart) continue;
                    double dy = Math.Max(0, Math.Max(ei.MinY - ej.MaxY, ej.MinY - ei.MaxY));
                    if (dy >= minGap) continue;
                    double dx = Math.Max(0, Math.Max(ei.MinX - ej.MaxX, ej.MinX - ei.MaxX));
                    if (dx * dx + dy * dy >= minGap * minGap) continue;
                    double d = SegDist(ei.A, ei.B, ej.A, ej.B);
                    if (d < minGap) minGap = d;
                }
            }
        }

        static double SegDist(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            int o1 = ExactPredicates.Orient2d(a, b, c);
            int o2 = ExactPredicates.Orient2d(a, b, d);
            int o3 = ExactPredicates.Orient2d(c, d, a);
            int o4 = ExactPredicates.Orient2d(c, d, b);
            if (o1 != o2 && o3 != o4) return 0.0;
            if (o1 == 0 && OnSeg(a, c, b)) return 0.0;
            if (o2 == 0 && OnSeg(a, d, b)) return 0.0;
            if (o3 == 0 && OnSeg(c, a, d)) return 0.0;
            if (o4 == 0 && OnSeg(c, b, d)) return 0.0;
            return Math.Min(
                Math.Min(PtSegDist(a, c, d), PtSegDist(b, c, d)),
                Math.Min(PtSegDist(c, a, b), PtSegDist(d, a, b)));
        }

        static bool OnSeg(Vector2d a, Vector2d p, Vector2d b) =>
            p.x >= Math.Min(a.x, b.x) && p.x <= Math.Max(a.x, b.x) &&
            p.y >= Math.Min(a.y, b.y) && p.y <= Math.Max(a.y, b.y);

        static double PtSegDist(Vector2d p, Vector2d a, Vector2d b)
        {
            Vector2d ab = b - a;
            double l2 = ab.LengthSquared;
            if (l2 == 0) return p.Distance(a);
            double t = Math.Max(0, Math.Min(1, (p - a).Dot(ab) / l2));
            return p.Distance(a + t * ab);
        }
    }
}
