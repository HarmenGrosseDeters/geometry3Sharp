using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

namespace WnncProto
{
    public sealed class ProtoRunResult
    {
        public string PathUsed = "";           // "legacy-success", "legacy-other-refusal", "wnnc-refused", "wnnc-success"
        public string FinalStatus = "";        // "Success" or refusal reason
        public string LegacyNormalsStatus = "";
        public string LegacySurfaceStatus = "";
        public DMesh3 Result;
        public Vector3d[] Normals;
        public double Spacing;
        public double NoiseSigma;
        public double UsedCubeSize;
        public bool BitIdenticalToLegacy;
        // Doubt-check diagnostics
        public double PcaAlignMedian = double.NaN;
        public double PcaAlignGt05Frac = double.NaN;
        public double WnncAgreeFrac = double.NaN;
        public double ResidualRms = double.NaN;
        public double ResidualMean = double.NaN;
        public double ProbeAgreeFrac = double.NaN;
        public int ProbeConfidentCount;
        public double FarAreaFrac = double.NaN;
        public double UncoveredFrac = double.NaN;
        public int ComponentsRemoved;
        // Timings
        public long LegacyMs;
        public long OctreeMs;
        public long WnncMs;
        public long SurfaceMs;
        public long TotalMs;
    }

    public static class ProtoPipeline
    {
        // Purely geometric refusal thresholds (NOT tuned on Thingi10K models):
        const double MinPcaAlignMedian = 0.85;
        const double MinPcaAlignGt05Frac = 0.85;
        const double MinWnncAgreeFrac = 0.90;
        const double MaxResidualRms = 0.15;
        const double MinResidualMean = 0.35;
        const double MaxResidualMean = 0.65;
        const int MinProbeConfident = 20;
        const double MinProbeAgreeFrac = 0.90;
        const double MinComponentAreaFraction = 0.05;
        const double CoverFactor = 3.0;
        const double MaxUncoveredFraction = 0.05;
        const double FarFactor = 3.7;
        const double MaxFarAreaFraction = 0.05;

        public static Vector3d[] UniquePoints(IList<Vector3d> input, out int[] map)
        {
            int n = input.Count;
            map = new int[n];
            var seen = new Dictionary<Vector3d, int>(n);
            var list = new List<Vector3d>(n);
            for (int i = 0; i < n; i++) {
                Vector3d p = input[i];
                Vector3d key = new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);
                if (!seen.TryGetValue(key, out int idx)) {
                    idx = list.Count;
                    seen[key] = idx;
                    list.Add(p);
                }
                map[i] = idx;
            }
            return list.ToArray();
        }

        public static bool MeshesBitIdentical(DMesh3 a, DMesh3 b)
        {
            if (ReferenceEquals(a, b)) return true;
            if (a == null || b == null) return false;
            if (a.VertexCount != b.VertexCount || a.TriangleCount != b.TriangleCount) return false;
            if (a.MaxVertexID != b.MaxVertexID || a.MaxTriangleID != b.MaxTriangleID) return false;
            for (int v = 0; v < a.MaxVertexID; v++) {
                bool ea = a.IsVertex(v), eb = b.IsVertex(v);
                if (ea != eb) return false;
                if (!ea) continue;
                Vector3d pa = a.GetVertex(v), pb = b.GetVertex(v);
                if (BitConverter.DoubleToInt64Bits(pa.x) != BitConverter.DoubleToInt64Bits(pb.x) ||
                    BitConverter.DoubleToInt64Bits(pa.y) != BitConverter.DoubleToInt64Bits(pb.y) ||
                    BitConverter.DoubleToInt64Bits(pa.z) != BitConverter.DoubleToInt64Bits(pb.z))
                    return false;
            }
            for (int t = 0; t < a.MaxTriangleID; t++) {
                bool ea = a.IsTriangle(t), eb = b.IsTriangle(t);
                if (ea != eb) return false;
                if (!ea) continue;
                Index3i ta = a.GetTriangle(t), tb = b.GetTriangle(t);
                if (ta.a != tb.a || ta.b != tb.b || ta.c != tb.c) return false;
            }
            return true;
        }

        static double Median(List<double> vals)
        {
            if (vals.Count == 0) return double.NaN;
            vals.Sort();
            int mid = vals.Count / 2;
            return (vals.Count & 1) == 1 ? vals[mid] : 0.5 * (vals[mid - 1] + vals[mid]);
        }

        public static ProtoRunResult Run(Vector3d[] points, bool checkLegacyBitIdentity = false)
        {
            var r = new ProtoRunResult();
            var swTotal = Stopwatch.StartNew();
            var sw = Stopwatch.StartNew();

            // Step A: Today's default PointCloudSurface (untouched).
            var pcs = new PointCloudSurface(points);
            pcs.Compute();
            r.LegacyMs = sw.ElapsedMilliseconds;
            r.LegacySurfaceStatus = pcs.Status.ToString();
            r.LegacyNormalsStatus = pcs.NormalsStage != null ? pcs.NormalsStage.Status.ToString() : "None";
            r.Spacing = pcs.Spacing;
            r.NoiseSigma = pcs.NormalsStage != null ? pcs.NormalsStage.NoiseSigma : 0;

            if (pcs.NormalsStage != null && pcs.NormalsStage.Status == PointCloudNormals.NormalsStatus.Success) {
                r.PathUsed = "legacy-success";
                r.FinalStatus = pcs.Status.ToString();
                r.Result = pcs.Result;
                r.Normals = pcs.NormalsStage.Normals;
                r.UsedCubeSize = pcs.UsedCubeSize;
                r.TotalMs = swTotal.ElapsedMilliseconds;
                if (checkLegacyBitIdentity) {
                    var baseline = new PointCloudSurface(points);
                    baseline.Compute();
                    r.BitIdenticalToLegacy = pcs.Status == baseline.Status &&
                        (pcs.Status != PointCloudSurface.SurfaceStatus.Success || MeshesBitIdentical(pcs.Result, baseline.Result));
                }
                return r;
            }

            if (pcs.NormalsStage == null || pcs.NormalsStage.Status != PointCloudNormals.NormalsStatus.AmbiguousOrientation) {
                r.PathUsed = "legacy-other-refusal";
                r.FinalStatus = r.LegacyNormalsStatus;
                r.Normals = pcs.NormalsStage?.Normals;
                r.TotalMs = swTotal.ElapsedMilliseconds;
                return r;
            }

            // Step B: Only on AmbiguousOrientation, run clean-room WNNC on unique points.
            var normStage = pcs.NormalsStage;
            Vector3d[] uniqPts = UniquePoints(points, out int[] map);
            var wnnc = WnncOrient.Orient(uniqPts, normStage.NoiseSigma, new WnncOptions { Parallel = true });
            r.OctreeMs = wnnc.OctreeMs;
            r.WnncMs = wnnc.SolveMs;
            r.WnncAgreeFrac = wnnc.WnncAgreeFrac;
            r.ResidualRms = wnnc.ResidualRms;
            r.ResidualMean = wnnc.ResidualMean;

            var fullNormals = new Vector3d[points.Length];
            for (int i = 0; i < points.Length; i++) fullNormals[i] = wnnc.UnitNormals[map[i]];
            r.Normals = fullNormals;

            // Doubt check 1: PCA axis alignment on non-degenerate points
            var dots = new List<double>(points.Length);
            int gt05 = 0;
            for (int i = 0; i < points.Length; i++) {
                Vector3d a = normStage.Normals[i];
                if (a.LengthSquared < 1e-20) continue;
                Vector3d n = fullNormals[i];
                double ad = Math.Abs(n.Dot(a.Normalized));
                dots.Add(ad);
                if (ad > 0.5) gt05++;
            }
            r.PcaAlignMedian = Median(dots);
            r.PcaAlignGt05Frac = dots.Count > 0 ? (double)gt05 / dots.Count : 0;

            // Doubt check 3: Confident probe agreement (if >= 20 confident points)
            int confCnt = 0, confAgree = 0;
            for (int i = 0; i < points.Length; i++) {
                if (!normStage.Confident[i]) continue;
                confCnt++;
                if (fullNormals[i].Dot(normStage.Normals[i]) > 0) confAgree++;
            }
            r.ProbeConfidentCount = confCnt;
            r.ProbeAgreeFrac = confCnt > 0 ? (double)confAgree / confCnt : double.NaN;

            if (double.IsNaN(r.PcaAlignMedian) || r.PcaAlignMedian < MinPcaAlignMedian || r.PcaAlignGt05Frac < MinPcaAlignGt05Frac) {
                r.PathUsed = "wnnc-refused"; r.FinalStatus = "doubt:pca-misaligned"; r.TotalMs = swTotal.ElapsedMilliseconds; return r;
            }
            if (r.WnncAgreeFrac < MinWnncAgreeFrac) {
                r.PathUsed = "wnnc-refused"; r.FinalStatus = "doubt:wnnc-inconsistent"; r.TotalMs = swTotal.ElapsedMilliseconds; return r;
            }
            if (!double.IsFinite(r.ResidualRms) || r.ResidualRms > MaxResidualRms ||
                !double.IsFinite(r.ResidualMean) || r.ResidualMean < MinResidualMean || r.ResidualMean > MaxResidualMean) {
                r.PathUsed = "wnnc-refused"; r.FinalStatus = "doubt:residual-bad"; r.TotalMs = swTotal.ElapsedMilliseconds; return r;
            }
            if (confCnt >= MinProbeConfident && r.ProbeAgreeFrac < MinProbeAgreeFrac) {
                r.PathUsed = "wnnc-refused"; r.FinalStatus = "doubt:probe-disagrees"; r.TotalMs = swTotal.ElapsedMilliseconds; return r;
            }

            // Doubt check 4: Surface reconstruction using FastWindingNumber + MarchingCubes (same params as PointCloudSurface)
            sw.Restart();
            double spacing = normStage.Spacing;
            double cube = spacing > 0 ? spacing / 2.5 : 0;
            r.UsedCubeSize = cube;
            if (!(cube > 0) || !double.IsFinite(cube)) {
                r.PathUsed = "wnnc-refused"; r.FinalStatus = "surface:bad-cube"; r.TotalMs = swTotal.ElapsedMilliseconds; return r;
            }

            // Build unique DMesh3 with WNNC normals & PointArea
            var ps = new DMesh3(true, false, false, false);
            var areaList = new List<double>(uniqPts.Length);
            var seenU = new bool[uniqPts.Length];
            for (int i = 0; i < points.Length; i++) {
                int u = map[i];
                if (seenU[u]) continue;
                seenU[u] = true;
                ps.AppendVertex(new NewVertexInfo(uniqPts[u], new Vector3f(wnnc.UnitNormals[u])));
                areaList.Add(normStage.PointArea[i]);
            }
            int m = ps.VertexCount;
            double[] ptSpacing = new double[m];
            for (int i = 0; i < m; i++) ptSpacing[i] = Math.Sqrt(areaList[i]);
            var pointTree = new PointAABBTree3(ps, true);
            pointTree.FWNAreaEstimateF = (vid) => areaList[vid];
            pointTree.FastWindingNumber(ps.GetVertex(0));

            // Bounds: expand point bbox (no trusted wrap needed) + 4*spacing margin
            AxisAlignedBox3d bounds = ps.CachedBounds;
            bounds.Expand(Math.Max(4.0 * spacing, 4.0 * cube));
            double cells = (Math.Floor(bounds.Width / cube) + 2) * (Math.Floor(bounds.Height / cube) + 2) * (Math.Floor(bounds.Depth / cube) + 2);
            if (!(cells <= 64000000.0)) {
                r.PathUsed = "wnnc-refused"; r.FinalStatus = "surface:grid-too-large"; r.SurfaceMs = sw.ElapsedMilliseconds; r.TotalMs = swTotal.ElapsedMilliseconds; return r;
            }

            // Narrow-band evaluation around surface (exact mirror of PointCloudSurface idea, simplified memo)
            double ox = bounds.Min.x, oy = bounds.Min.y, oz = bounds.Min.z;
            int nodesX = (int)Math.Floor(bounds.Width / cube) + 3;
            int nodesY = (int)Math.Floor(bounds.Height / cube) + 3;
            int nodesZ = (int)Math.Floor(bounds.Depth / cube) + 3;
            long totalNodes = (long)nodesX * nodesY * nodesZ;
            const long UnknownBits = unchecked((long)0x7FF8000000000042UL);
            long[] memo = totalNodes <= 32000000L ? new long[totalNodes] : null;
            if (memo != null) Array.Fill(memo, UnknownBits);
            var bandMemo = memo == null ? new System.Collections.Concurrent.ConcurrentDictionary<long, double>() : null;
            var rootMemo = new System.Collections.Concurrent.ConcurrentDictionary<Vector3d, double>();

            double RawEval(Vector3d p)
            {
                double w = pointTree.FastWindingNumber(p);
                return (0.5 - w) * spacing;
            }

            Func<Vector3d, double> field = (p) => {
                double fx = (p.x - ox) / cube, fy = (p.y - oy) / cube, fz = (p.z - oz) / cube;
                double rx = Math.Round(fx), ry = Math.Round(fy), rz = Math.Round(fz);
                double tx = Math.Min(1e-6, 1e-9 + 8 * 2.3e-16 * Math.Max(Math.Abs(p.x), Math.Abs(ox)) / cube);
                double ty = Math.Min(1e-6, 1e-9 + 8 * 2.3e-16 * Math.Max(Math.Abs(p.y), Math.Abs(oy)) / cube);
                double tz = Math.Min(1e-6, 1e-9 + 8 * 2.3e-16 * Math.Max(Math.Abs(p.z), Math.Abs(oz)) / cube);
                if (Math.Abs(fx - rx) > tx || Math.Abs(fy - ry) > ty || Math.Abs(fz - rz) > tz)
                    return rootMemo.GetOrAdd(p, RawEval);
                int ix = (int)rx, iy = (int)ry, iz = (int)rz;
                if (ix < 0 || iy < 0 || iz < 0 || ix >= nodesX || iy >= nodesY || iz >= nodesZ)
                    return RawEval(p);
                long key = ((long)iz * nodesY + iy) * nodesX + ix;
                if (memo != null) {
                    long bits = System.Threading.Volatile.Read(ref memo[key]);
                    if (bits != UnknownBits) return BitConverter.Int64BitsToDouble(bits);
                    double v = RawEval(p);
                    System.Threading.Volatile.Write(ref memo[key], BitConverter.DoubleToInt64Bits(v));
                    return v;
                }
                return bandMemo.GetOrAdd(key, _ => RawEval(p));
            };

            if (memo != null) {
                int nx = (int)(Math.Max(bounds.Width, 0) / cube) + 1;
                int ny = (int)(Math.Max(bounds.Height, 0) / cube) + 1;
                int nz = (int)(Math.Max(bounds.Depth, 0) / cube) + 1;
                var visited = new bool[(long)nx * ny * nz];
                var frontier = new List<Vector3i>();
                void Visit(int x, int y, int z)
                {
                    if (x < 0 || y < 0 || z < 0 || x >= nx || y >= ny || z >= nz) return;
                    long c = ((long)z * ny + y) * nx + x;
                    if (visited[c]) return;
                    visited[c] = true;
                    frontier.Add(new Vector3i(x, y, z));
                }
                for (int vid = 0; vid < m; vid++) {
                    Vector3d p = ps.GetVertex(vid);
                    int x = (int)((p.x - ox) / cube), y = (int)((p.y - oy) / cube), z = (int)((p.z - oz) / cube);
                    for (int dz = -1; dz <= 1; dz++)
                        for (int dy = -1; dy <= 1; dy++)
                            for (int dx = -1; dx <= 1; dx++)
                                Visit(x + dx, y + dy, z + dz);
                }
                for (int z = 0; z < nz; z++)
                    for (int y = 0; y < ny; y++)
                        Visit(0, y, z);

                while (frontier.Count > 0) {
                    var cellsCur = frontier;
                    frontier = new List<Vector3i>();
                    var crossing = new bool[cellsCur.Count];
                    System.Threading.Tasks.Parallel.For(0, cellsCur.Count, (i) => {
                        Vector3i c = cellsCur[i];
                        int below = 0;
                        for (int k = 0; k < 8; k++) {
                            var q = new Vector3d(ox + cube * (c.x + (k & 1)), oy + cube * (c.y + ((k >> 1) & 1)), oz + cube * (c.z + (k >> 2)));
                            if (field(q) < 0) below++;
                        }
                        crossing[i] = below > 0 && below < 8;
                    });
                    for (int i = 0; i < cellsCur.Count; i++) {
                        if (!crossing[i]) continue;
                        Vector3i c = cellsCur[i];
                        Visit(c.x - 1, c.y, c.z); Visit(c.x + 1, c.y, c.z);
                        Visit(c.x, c.y - 1, c.z); Visit(c.x, c.y + 1, c.z);
                        Visit(c.x, c.y, c.z - 1); Visit(c.x, c.y, c.z + 1);
                    }
                }
                // Fill unvisited nodes from previous evaluated x-row sign (outside = +1)
                long posBits = BitConverter.DoubleToInt64Bits(spacing);
                long negBits = BitConverter.DoubleToInt64Bits(-spacing);
                for (int z = 0; z < nodesZ; z++) {
                    for (int y = 0; y < nodesY; y++) {
                        long rowBase = ((long)z * nodesY + y) * nodesX;
                        long last = posBits;
                        for (int x = 0; x < nodesX; x++) {
                            long b = memo[rowBase + x];
                            if (b != UnknownBits)
                                last = BitConverter.Int64BitsToDouble(b) < 0 ? negBits : posBits;
                            else
                                memo[rowBase + x] = last;
                        }
                    }
                }
            }

            var mc = new MarchingCubes {
                Implicit = new ImplicitFunc(field),
                Bounds = bounds,
                CubeSize = cube,
                IsoValue = 0,
                RootMode = MarchingCubes.RootfindingModes.LerpSteps,
                ParallelCompute = true
            };
            mc.Generate();
            DMesh3 built = mc.Mesh;
            if (built == null || built.TriangleCount == 0) {
                r.PathUsed = "wnnc-refused"; r.FinalStatus = "surface:empty"; r.SurfaceMs = sw.ElapsedMilliseconds; r.TotalMs = swTotal.ElapsedMilliseconds; return r;
            }

            var comps = new MeshConnectedComponents(built);
            comps.FindConnectedT();
            double[] areas = comps.Components.Select(c => c.Indices.Sum(t => built.GetTriArea(t))).ToArray();
            double biggest = areas.Max();
            int removedCnt = 0;
            for (int i = 0; i < areas.Length; i++) {
                if (areas[i] >= MinComponentAreaFraction * biggest) continue;
                foreach (int t in comps.Components[i].Indices) built.RemoveTriangle(t, true);
                removedCnt++;
            }
            r.ComponentsRemoved = removedCnt;
            r.Result = built;

            // Far-area check (catches invented closures on open sheets / terrain)
            double farArea = 0, totalArea = 0, farLimit = FarFactor * spacing;
            foreach (int t in built.TriangleIndices()) {
                double a = built.GetTriArea(t);
                totalArea += a;
                Vector3d c = built.GetTriCentroid(t);
                int j = pointTree.FindNearestPoint(c);
                if (ps.GetVertex(j).Distance(c) > farLimit) farArea += a;
            }
            r.FarAreaFrac = totalArea > 0 ? farArea / totalArea : 1.0;

            var resultTree = new DMeshAABBTree3(built, true);
            int uncovered = 0;
            for (int i = 0; i < m; i++) {
                int tid = resultTree.FindNearestTriangle(ps.GetVertex(i), out double sqr);
                if (tid == DMesh3.InvalidID || Math.Sqrt(sqr) > CoverFactor * ptSpacing[i]) uncovered++;
            }
            r.UncoveredFrac = (double)uncovered / m;
            r.SurfaceMs = sw.ElapsedMilliseconds;

            // Cleanliness & single-component check (exact mirror of PointCloudSurface)
            string reason = "";
            if (!built.IsClosed()) reason = "not closed";
            else if (built.Vertices().Any(v => !v.IsFinite)) reason = "non-finite vertices";
            else if (!built.CheckValidity(false, FailMode.ReturnOnly)) reason = "invalid mesh";
            else if ((reason = MeshRobustRepair.DescribeDefects(MeshRobustRepair.FindDefects(built, false) & ~MeshRobustRepair.Defects.DegenerateTriangles)) != "") { }
            else {
                var left = new MeshConnectedComponents(built);
                left.FindConnectedT();
                if (left.Count != 1) reason = left.Count + " components";
            }
            if (reason != "") {
                r.PathUsed = "wnnc-refused"; r.FinalStatus = "surface:not-clean:" + reason; r.TotalMs = swTotal.ElapsedMilliseconds; return r;
            }
            if (r.UncoveredFrac > MaxUncoveredFraction) {
                r.PathUsed = "wnnc-refused"; r.FinalStatus = "surface:data-dropped"; r.TotalMs = swTotal.ElapsedMilliseconds; return r;
            }
            if (r.FarAreaFrac > MaxFarAreaFraction) {
                r.PathUsed = "wnnc-refused"; r.FinalStatus = "surface:far-area"; r.TotalMs = swTotal.ElapsedMilliseconds; return r;
            }

            r.PathUsed = "wnnc-success";
            r.FinalStatus = "Success";
            r.TotalMs = swTotal.ElapsedMilliseconds;
            return r;
        }

        sealed class ImplicitFunc : BoundedImplicitFunction3d
        {
            readonly Func<Vector3d, double> fn;
            public ImplicitFunc(Func<Vector3d, double> f) { fn = f; }
            public double Value(ref Vector3d pt) => fn(pt);
            public AxisAlignedBox3d Bounds() => AxisAlignedBox3d.Infinite;
        }
    }
}
