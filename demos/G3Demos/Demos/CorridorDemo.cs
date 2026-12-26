using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

namespace G3Demos.Demos
{
    public sealed class CorridorParams
    {
        public double Level = 20;           // road level at the start (m)
        public double Grade = 2;            // constant longitudinal grade along the alignment (percent)
        public double HalfWidth = 4;        // half the road platform width (m)
        public double CutRatio = 1.0;       // cut slope 1 : CutRatio
        public double FillRatio = 2.0;      // fill slope 1 : FillRatio
        public bool Balance = false;        // search the level for a net volume of (nearly) zero: cut = fill, no borrow or waste
    }

    /// <summary> One evaluated design of the corridor (public for the tests) </summary>
    public sealed class CorridorOutcome
    {
        public TerrainSlopeDesign Design;
        public DMesh3 Terrain, Strip;
        public List<DMesh3> Legs = new List<DMesh3>();
        public List<Vector3d> Left, Right;
        public double Level, SideCut, SideFill, PlatformCut, PlatformFill, CompositeCut, CompositeFill;
        public double[] LegCut, LegFill;
        public double[] Station;
        public bool Ok;
        public string Message = "";
        public double Cut => SideCut + PlatformCut;
        public double Fill => SideFill + PlatformFill;
        public double Net => Fill - Cut;               // > 0: material is missing (borrow), < 0: surplus (waste)
    }

    /// <summary>
    /// Civil engineering demo, step 1 (docs/internal/design/CIVIL_CORRIDOR_DEMO.md): an earthworks corridor on procedural terrain. The road is an alignment
    /// (a polyline with a constant grade) with a platform of constant width; <see cref="TerrainSlopeDesign"/> builds the certified cut and fill slopes on
    /// both sides (open toes), <see cref="TerrainVolumeDifference"/> gives the exact earthwork of the platform and checks the slopes' volumes, and the
    /// balance search moves the level until cut equals fill.
    /// </summary>
    public static class CorridorDemo
    {
        // the alignment: the centre line in plan (m), the terrain is 120 m by 120 m around the origin
        public static readonly double[,] Centre = { { -50, -12 }, { -15, -8 }, { 15, 6 }, { 50, 10 } };

        // polynomial terrain only (no Math.Sin / Math.Cos: the same bits in the browser)
        public static double TerrainZ(double x, double y)
        {
            double u = x / 60.0, v = y / 60.0;
            return 20 + 9 * (u * u - v * v) + 5 * u * v * (1 - u) + 6 * (1 - u * u) * v + 3 * u;
        }

        public static DMesh3 BuildTerrain(int n = 48)
        {
            var t = new DMesh3();
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) {
                    double x = -60 + 120.0 * i / n, y = -60 + 120.0 * j / n;
                    t.AppendVertex(new Vector3d(x, y, TerrainZ(x, y)));
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int v = j * (n + 1) + i;
                    t.AppendTriangle(v, v + 1, v + n + 2);
                    t.AppendTriangle(v, v + n + 2, v + n + 1);
                }
            return t;
        }

        /// <summary> Evaluate one level: the slopes, the platform and the checks </summary>
        public static CorridorOutcome Evaluate(CorridorParams p, double level, DMesh3 terrain)
        {
            var o = new CorridorOutcome { Level = level, Terrain = terrain };
            int m = Centre.GetLength(0);
            var left = new List<Vector3d>(); var right = new List<Vector3d>();
            var station = new double[m];
            double s = 0;
            for (int k = 0; k < m; ++k) {
                if (k > 0) s += Math.Sqrt((Centre[k, 0] - Centre[k - 1, 0]) * (Centre[k, 0] - Centre[k - 1, 0]) + (Centre[k, 1] - Centre[k - 1, 1]) * (Centre[k, 1] - Centre[k - 1, 1]));
                station[k] = s;
                int a = Math.Max(0, k - 1), b = Math.Min(m - 1, k + 1);
                double dx = Centre[b, 0] - Centre[a, 0], dy = Centre[b, 1] - Centre[a, 1], l = Math.Sqrt(dx * dx + dy * dy);
                dx /= l; dy /= l;
                double z = level + p.Grade / 100.0 * s;
                left.Add(new Vector3d(Centre[k, 0] - dy * p.HalfWidth, Centre[k, 1] + dx * p.HalfWidth, z));
                right.Add(new Vector3d(Centre[k, 0] + dy * p.HalfWidth, Centre[k, 1] - dx * p.HalfWidth, z));
            }
            o.Left = left; o.Right = right; o.Station = station;

            var design = new TerrainSlopeDesign { Terrain = terrain, Tolerance = 0.05, BuildComposite = true, Direction = TerrainSlopeDesign.Directions.Auto };
            foreach (var (pts, side) in new[] { (left, SlopeToe.Sides.Left), (right, SlopeToe.Sides.Right) }) {
                SlopeToe toe = SlopeToe.Constant(pts, false, side, SlopeSpec.Ratio(p.CutRatio));
                toe.FillStart = Enumerable.Repeat(SlopeSpec.Ratio(p.FillRatio), toe.SegmentCount).ToArray();
                toe.FillEnd = (SlopeSpec[])toe.FillStart.Clone();
                design.Toes.Add(toe);
            }
            o.Design = design;
            try { design.Compute(); } catch (Exception e) { o.Message = e.GetType().Name + ": " + e.Message; return o; }
            if (design.Status != TerrainSlopeDesign.Statuses.Success) { o.Message = $"{design.Status} ({design.StatusKind}): {design.Message}"; return o; }
            o.SideCut = design.CutVolume; o.SideFill = design.FillVolume;

            // the platform: the road surface as its own height field over the strip; the difference to the terrain is exact over the strip
            DMesh3 strip = Strip(left, right, 0, m - 1);
            o.Strip = strip;
            var vp = new TerrainVolumeDifference(terrain, strip);
            if (!vp.Compute()) { o.Message = "TerrainVolumeDifference of the platform failed"; return o; }
            o.PlatformCut = vp.CutVolume; o.PlatformFill = vp.FillVolume;
            o.LegCut = new double[m - 1]; o.LegFill = new double[m - 1];
            for (int k = 0; k + 1 < m; ++k) {
                DMesh3 leg = Strip(left, right, k, k + 1);
                o.Legs.Add(leg);
                var vl = new TerrainVolumeDifference(terrain, leg);
                if (!vl.Compute()) { o.Message = $"TerrainVolumeDifference of leg {k + 1} failed"; return o; }
                o.LegCut[k] = vl.CutVolume; o.LegFill[k] = vl.FillVolume;
            }
            // an independent check of the slope volumes: the composite terrain against the original
            var vc = new TerrainVolumeDifference(terrain, design.Composite);
            if (!vc.Compute()) { o.Message = "TerrainVolumeDifference of the composite failed"; return o; }
            o.CompositeCut = vc.CutVolume; o.CompositeFill = vc.FillVolume;
            o.Ok = true;
            return o;
        }

        static DMesh3 Strip(List<Vector3d> left, List<Vector3d> right, int k0, int k1)
        {
            var strip = new DMesh3();
            var il = new int[k1 - k0 + 1]; var ir = new int[k1 - k0 + 1];
            for (int k = k0; k <= k1; ++k) { il[k - k0] = strip.AppendVertex(left[k]); ir[k - k0] = strip.AppendVertex(right[k]); }
            for (int k = 0; k < k1 - k0; ++k) {
                strip.AppendTriangle(il[k], ir[k + 1], ir[k]);
                strip.AppendTriangle(il[k], il[k + 1], ir[k + 1]);
            }
            return strip;
        }

        /// <summary> Bisect the level for Net == 0 (net grows with the level: a higher road needs more fill). Returns the last successful outcome </summary>
        public static CorridorOutcome Balance(CorridorParams p, DMesh3 terrain, out int evaluations, out bool converged, double lo = 14, double hi = 28, double relTol = 0.01, int maxIter = 14)
        {
            evaluations = 0; converged = false;
            CorridorOutcome best = null;
            for (int it = 0; it < maxIter; ++it) {
                double mid = (lo + hi) / 2;
                CorridorOutcome o = Evaluate(p, mid, terrain);
                ++evaluations;
                if (!o.Ok) return best ?? o;
                best = o;
                double scale = Math.Max(o.Cut + o.Fill, 1e-12);
                if (Math.Abs(o.Net) <= relTol * scale) { converged = true; break; }
                if (o.Net > 0) hi = mid; else lo = mid;
            }
            return best;
        }

        public static DemoResult Compute(CorridorParams p)
        {
            var res = new DemoResult { FitKey = "corridor" };
            var sw = Stopwatch.StartNew();
            DMesh3 terrain = BuildTerrain();
            int evals = 1;
            bool converged = true;
            CorridorOutcome o = p.Balance ? Balance(p, terrain, out evals, out converged) : Evaluate(p, p.Level, terrain);
            long ms = sw.ElapsedMilliseconds;

            var g = new StatusGroup("TerrainSlopeDesign corridor (open toes, certified slopes)")
                .Check("Status == Success", o.Design != null && o.Design.Status == TerrainSlopeDesign.Statuses.Success && o.Message == "", "Success", o.Message == "" ? "no result" : o.Message);
            res.Groups.Add(g);
            if (!o.Ok) {
                res.Headline = "Corridor design failed: " + o.Message;
                res.HeadlineState = RowState.Bad;
                if (o.Terrain != null) res.Meshes.Add(Colored(terrain, out _, out _));
                return res;
            }
            double resid = Math.Max(Math.Abs(o.SideCut - o.CompositeCut), Math.Abs(o.SideFill - o.CompositeFill));
            double scale = Math.Max(o.Cut + o.Fill, 1e-12);
            g.Add("road level at start / grade", $"{MeshCheck.F(Math.Round(o.Level * 1000) / 1000)} m / {p.Grade:F1} %")
             .Add("evaluations / time", $"{evals} / {ms} ms")
             .Add("UsedMinFeatureSize", MeshCheck.F(o.Design.UsedMinFeatureSize));
            res.Groups.Add(new StatusGroup("Earthwork (m^3)")
                .Add("slopes cut / fill (certified design)", $"{MeshCheck.F(o.SideCut)} / {MeshCheck.F(o.SideFill)}")
                .Add("platform cut / fill (exact, TerrainVolumeDifference)", $"{MeshCheck.F(o.PlatformCut)} / {MeshCheck.F(o.PlatformFill)}")
                .Add("total cut / fill", $"{MeshCheck.F(o.Cut)} / {MeshCheck.F(o.Fill)}")
                .Add(o.Net > 0 ? "net: borrow needed" : "net: surplus to waste", MeshCheck.F(Math.Abs(o.Net)), Math.Abs(o.Net) <= 0.01 * scale ? RowState.Good : RowState.Info)
                .Add("slope volumes vs composite terrain (independent)", MeshCheck.F(resid), resid <= 1e-6 * scale + 1e-9 ? RowState.Good : RowState.Warn));
            var legs = new StatusGroup("Platform per leg (m^3)");
            for (int k = 0; k < o.LegCut.Length; ++k)
                legs.Add($"leg {k + 1}: station {o.Station[k]:F0} to {o.Station[k + 1]:F0} m", $"cut {MeshCheck.F(o.LegCut[k])} / fill {MeshCheck.F(o.LegFill[k])}");
            res.Groups.Add(legs);

            res.Meshes.Add(Colored(o.Design.Composite, out double zMin, out double zMax));
            res.Meshes.Add(RenderMesh.Of(Lifted(o.Strip, 0.05), "#374151", edges: false));
            foreach (var line in o.Design.CatchLines)
                if (line.Points != null && line.Points.Count >= 2)
                    res.Meshes.Add(RenderMesh.Polyline(line.Points.Select(v => v + new Vector3d(0, 0, 0.15)).ToList(), "#e11d48", closed: line.Closed));
            res.Meshes.Add(RenderMesh.Polyline(o.Left.Select(v => v + new Vector3d(0, 0, 0.1)).ToList(), "#f59e0b"));
            res.Meshes.Add(RenderMesh.Polyline(o.Right.Select(v => v + new Vector3d(0, 0, 0.1)).ToList(), "#f59e0b"));
            res.ColorLegend = $"Terrain elevation Z: {zMin:F1} m (purple) -> {zMax:F1} m (yellow); grey = road platform, red = catch lines";
            res.ExportMesh = o.Design.Composite;
            res.InputHash = $"corridor:{p.Level:F2}:{p.Grade:F2}:{p.HalfWidth:F2}:{p.CutRatio:F2}:{p.FillRatio:F2}:{p.Balance}";
            res.OutputHash = $"{o.Level:G10}:{o.Cut:G8}:{o.Fill:G8}";
            if (p.Balance && !converged)
                g.Check("balance found (net within 1 % of cut + fill)", false, "yes", $"no: net {MeshCheck.F(o.Net)} m^3 after {evals} designs (no root in the level range, or a design failed)");
            res.Headline = $"Corridor: cut {o.Cut:F0} m^3, fill {o.Fill:F0} m^3, net {o.Net:F0} m^3 at level {o.Level:F2} m, {ms} ms";
            if (p.Balance && !converged) {
                res.Headline = "Balance NOT found: " + res.Headline;
                res.HeadlineState = RowState.Warn;
            } else res.HeadlineState = RowState.Good;
            return res;
        }

        static DMesh3 Lifted(DMesh3 m, double dz)
        {
            var c = new DMesh3(m);
            foreach (int v in c.VertexIndices()) c.SetVertex(v, c.GetVertex(v) + new Vector3d(0, 0, dz));
            return c;
        }

        static RenderMesh Colored(DMesh3 m, out double zMin, out double zMax)
        {
            double lo = double.MaxValue, hi = double.MinValue;
            foreach (int v in m.VertexIndices()) { double z = m.GetVertex(v).z; lo = Math.Min(lo, z); hi = Math.Max(hi, z); }
            zMin = lo; zMax = hi;
            double span = Math.Max(hi - lo, 1e-12);
            return RenderMesh.OfVertexColored(m, v => ColorMap.Viridis((m.GetVertex(v).z - lo) / span), edges: true);
        }
    }
}
