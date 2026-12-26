using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace LigniteDesktop
{
    // Residual pit lake of the lignite demo (docs/internal/design/MINE_PIT_LAKE.md): designed shore profile, dump of the shore wedge, filling water balance,
    // slope stability along the rising water level. NON-CERTIFIED demo estimate; the published figures it is checked against are listed in docs/sources/terrain-analysis-and-spatial.md.

    /// <summary> Designed shore of the lake, as published for the Rhenish pit lakes: 1:5 general slope, a wave zone of 100 m width at 1:25 around the final level, flat shore slope above water. Runs are horizontal per vertical metre. </summary>
    public sealed class ShoreDesign
    {
        public double GeneralRun { get; set; } = 5.0;
        public double WaveZoneRun { get; set; } = 25.0;
        public double WaveZoneWidthM { get; set; } = 100.0;
        public double AboveWaterRun { get; set; } = 3.0;
        /// <summary> run of the pit wall the dump is placed against (ASSUMED, not published) </summary>
        public double CutWallRun { get; set; } = 4.0;
        public double WaveHalfHeightM => 0.5 * WaveZoneWidthM / WaveZoneRun;

        /// <summary> Horizontal run per vertical metre at height z for a lake with final level finalZ. </summary>
        public double RunAt(double z, double finalZ)
        {
            double wh = WaveHalfHeightM;
            if (z > finalZ + wh) return AboveWaterRun;
            if (z >= finalZ - wh) return WaveZoneRun;
            return GeneralRun;
        }

        /// <summary> Ground polyline from the crest (x = 0) down to the floor, then flat for floorWidthM. x increases toward the lake. </summary>
        public List<(double x, double z)> Polyline(double crestZ, double floorZ, double finalZ, double floorWidthM = 400.0)
        {
            var pts = new List<(double x, double z)> { (-300.0, crestZ), (0.0, crestZ) };
            var breaks = new List<double> { finalZ + WaveHalfHeightM, finalZ - WaveHalfHeightM }.Where(b => b < crestZ && b > floorZ).OrderByDescending(b => b).ToList();
            double x = 0.0, z = crestZ;
            foreach (double b in breaks) { x += (z - b) * RunAt(0.5 * (z + b), finalZ); z = b; pts.Add((x, z)); }
            x += (z - floorZ) * RunAt(0.5 * (z + floorZ), finalZ); pts.Add((x, floorZ));
            pts.Add((x + floorWidthM, floorZ));
            return pts;
        }

        /// <summary> Width of the dump wedge (design minus pit wall, both anchored at the crest) at height z. </summary>
        public double WedgeWidthAt(double crestZ, double floorZ, double finalZ, double z)
        {
            const double dz = 0.25; double xd = 0, xc = 0;
            for (double h = crestZ; h > z + 1e-9; h -= dz) { double step = Math.Min(dz, h - z); double zm = h - 0.5 * step; xd += RunAt(zm, finalZ) * step; xc += CutWallRun * step; }
            return Math.Max(0.0, xd - xc);
        }

        /// <summary> Dump wedge cross-section (m2 per metre of shore) between the pit wall and the designed shore, below height zTop (clamped to the crest). </summary>
        public double WedgeAreaBelow(double crestZ, double floorZ, double finalZ, double zTop)
        {
            double top = Math.Min(zTop, crestZ);
            if (top <= floorZ) return 0.0;
            // integral of the wedge width (x_design - x_cut, both anchored at the crest) over z from the floor to top: trapezoids on 0.25 m steps, width linear within a step
            const double dz = 0.25;
            double a = 0.0, xd = 0.0, xc = 0.0, wUp = 0.0;
            for (double z = crestZ; z > floorZ + 1e-9; z -= dz) {
                double step = Math.Min(dz, z - floorZ), zm = z - 0.5 * step;
                xd += RunAt(zm, finalZ) * step; xc += CutWallRun * step;
                double wLow = Math.Max(0.0, xd - xc), zLow = z - step;
                if (zLow < top) {
                    double zHigh = Math.Min(z, top), wHigh = wLow + (wUp - wLow) * (zHigh - zLow) / step;
                    a += 0.5 * (wLow + wHigh) * (zHigh - zLow);
                }
                wUp = wLow;
            }
            return a;
        }
    }

    /// <summary> Stage-volume relation of the pit, reduced by the dump wedge of the shore design. </summary>
    public sealed class PitLakeBasin
    {
        readonly double[] _elev; readonly double _cellArea;
        public double FloorZ { get; }
        public double RimZ { get; }
        public double ShoreLengthM { get; }
        public ShoreDesign Shore { get; }
        public double FinalZ { get; }
        public double WedgeVolumeM3 { get; private set; }
        readonly double[] _levels; readonly double[] _vol; readonly double[] _wedgeCum;
        const int N = 400;

        public PitLakeBasin(IEnumerable<double> pitElevations, double cellAreaM2, double rimZ, double finalZ, ShoreDesign shore)
        {
            _elev = pitElevations.OrderBy(e => e).ToArray();
            if (_elev.Length == 0) throw new ArgumentException("no pit cells");
            _cellArea = cellAreaM2; Shore = shore ?? new ShoreDesign();
            FloorZ = _elev[0]; RimZ = Math.Max(FloorZ + 1.0, rimZ);
            FinalZ = Math.Max(FloorZ + 1.0, Math.Min(finalZ, RimZ - 1.0));                        // water never above the rim: freeboard 1 m
            ShoreLengthM = Perimeter(RimZ);
            _levels = new double[N + 1]; _vol = new double[N + 1]; _wedgeCum = new double[N + 1];
            double prev = 0.0, wedge = 0.0, dzs = (RimZ - FloorZ) / N;
            for (int i = 0; i <= N; ++i) {
                double z = FloorZ + dzs * i;
                if (i > 0) {                                              // dump wedge below z: width of the wedge at each height times the perimeter of the lake at that height
                    double zm = z - 0.5 * dzs;
                    wedge += Shore.WedgeWidthAt(RimZ, FloorZ, FinalZ, zm) * Perimeter(zm) * dzs;
                }
                double v = Math.Max(prev, Math.Max(0.0, PitVolumeAt(z) - wedge));   // cumulative maximum: the stage-volume curve never falls
                _levels[i] = z; _vol[i] = v; _wedgeCum[i] = wedge; prev = v;
            }
            WedgeVolumeM3 = wedge;
        }

        double Perimeter(double z) => 2.0 * Math.Sqrt(Math.PI * AreaPitAt(z));   // equivalent circle of the pit at height z

        double PitVolumeAt(double z) { double v = 0; foreach (double e in _elev) { if (e >= z) break; v += (z - e) * _cellArea; } return v; }
        double AreaPitAt(double z) { int c = 0; foreach (double e in _elev) { if (e >= z) break; ++c; } return Math.Max(_cellArea, c * _cellArea); }

        /// <summary> Highest level up to which the shore wedge is complete after cumulative dumped volume cum (bottom-up placement); the rim when the wedge is complete. </summary>
        public double LevelReachedByWedge(double cum) => cum >= WedgeVolumeM3 * (1.0 - 1e-9) ? RimZ : Interp(_wedgeCum, _levels, cum);
        public double VolumeAt(double z) => Interp(_levels, _vol, z);
        public double LevelAt(double vol) => Interp(_vol, _levels, vol);
        public double AreaAt(double z) { double h = (RimZ - FloorZ) / N; return Math.Max(_cellArea, (VolumeAt(z + h) - VolumeAt(z - h)) / (2 * h)); }
        public double FinalVolumeM3 => VolumeAt(FinalZ);

        static double Interp(double[] xs, double[] ys, double x)
        {
            if (x <= xs[0]) return ys[0];
            if (x >= xs[xs.Length - 1]) return ys[ys.Length - 1];
            int lo = 0, hi = xs.Length - 1;
            while (hi - lo > 1) { int m = (lo + hi) / 2; if (xs[m] <= x) lo = m; else hi = m; }
            double dx = xs[hi] - xs[lo];
            return dx <= 0 ? ys[lo] : ys[lo] + (ys[hi] - ys[lo]) * (x - xs[lo]) / dx;
        }
    }

    /// <summary> Simplified Bishop on a designed shore with a lake (external water load) and a horizontal pore-pressure level in the slope. </summary>
    public static class ShoreStability
    {
        public const double GammaW = 9.81;

        /// <summary> Lowest Bishop factor over a coarse grid of circles with a local refinement. lakeZ: external water level; waterTableZ: level of the (horizontal) water table in the slope. </summary>
        public static double MinFs(IReadOnlyList<(double x, double z)> ground, GeotechLayerProps dump, double gammaSat, double lakeZ, double waterTableZ, out double[] circle, double minChordM = 0.0, Func<double, double, double> head = null, double minDepthM = 0.0)
        {
            circle = null;
            double zTop = ground.Max(p => p.z), zFloor = ground.Min(p => p.z);
            double xTop = ground.Where(p => p.z >= zTop - 1e-9).Max(p => p.x), xEnd = ground[ground.Count - 1].x;
            double H = zTop - zFloor;
            double best = double.PositiveInfinity;
            double bx = 0, bz = 0, br = 0;
            // centres above the slope, radii that put the lowest point between the floor and the crest
            for (int i = 0; i < 14; ++i) for (int j = 0; j < 8; ++j) {
                double cx = xTop - 0.5 * H + 5.5 * H * i / 13, cz = zTop + 0.1 * H + 2.9 * H * j / 7;
                for (int k = 0; k < 12; ++k) {
                    double lowZ = zFloor + (zTop - zFloor) * (0.0 + 1.0 * k / 11.0), r = cz - lowZ;
                    double f = BishopCircle(ground, dump, gammaSat, lakeZ, waterTableZ, cx, cz, r, 80, minChordM, head, minDepthM);
                    if (f < best) { best = f; bx = cx; bz = cz; br = r; }
                }
            }
            if (double.IsInfinity(best)) return double.NaN;
            for (int pass = 0; pass < 3; ++pass) {        // local refinement around the best circle
                double sx = H * 0.25 / (1 << pass), sz = H * 0.15 / (1 << pass), sr = H * 0.15 / (1 << pass);
                double cx0 = bx, cz0 = bz, r0 = br;
                for (int i = -2; i <= 2; ++i) for (int j = -2; j <= 2; ++j) for (int k = -2; k <= 2; ++k) {
                    double r = r0 + k * sr * 0.5; if (r <= 1) continue;
                    double f = BishopCircle(ground, dump, gammaSat, lakeZ, waterTableZ, cx0 + i * sx * 0.5, cz0 + j * sz * 0.5, r, 80, minChordM, head, minDepthM);
                    if (f < best) { best = f; bx = cx0 + i * sx * 0.5; bz = cz0 + j * sz * 0.5; br = r; }
                }
            }
            circle = new[] { bx, bz, br };
            return best;
        }

        static double GroundZ(IReadOnlyList<(double x, double z)> g, double x)
        {
            if (x <= g[0].x) return g[0].z;
            for (int i = 1; i < g.Count; ++i)
                if (x <= g[i].x) { double dx = g[i].x - g[i - 1].x; return dx <= 0 ? g[i].z : g[i - 1].z + (g[i].z - g[i - 1].z) * (x - g[i - 1].x) / dx; }
            return g[g.Count - 1].z;
        }

        /// <summary> Bishop factor of one circle (NaN or +inf when the circle is not a valid slip surface). Sliding toward +x. </summary>
        public static double BishopCircle(IReadOnlyList<(double x, double z)> ground, GeotechLayerProps dump, double gammaSat, double lakeZ, double wtZ, double cx, double cz, double r, int n = 80, double minChordM = 0.0, Func<double, double, double> head = null, double minDepthM = 0.0)
        {
            double zFloor = ground.Min(p => p.z);
            if (cz - r < zFloor - 1e-9) return double.PositiveInfinity;
            double tanPhi = Math.Tan(dump.FrictionDeg * Math.PI / 180.0), gamma = dump.UnitWeightKNPerM3;
            // x range of the circle below the ground
            double xa = cx - r, xb = cx + r, x0 = double.NaN, x1 = double.NaN;
            const int scan = 400;
            for (int i = 0; i <= scan; ++i) {
                double x = xa + (xb - xa) * i / scan, zc = cz - Math.Sqrt(Math.Max(0, r * r - (x - cx) * (x - cx)));
                bool below = zc < GroundZ(ground, x) - 1e-9;
                if (below) { if (double.IsNaN(x0)) x0 = x; x1 = x; }
            }
            if (double.IsNaN(x0) || !(x1 > x0)) return double.PositiveInfinity;
            // lower half circle only, and the arc must leave the ground at both ends (no circle that sits below the ground over the whole domain edge)
            if (x0 <= ground[0].x + 1e-6 || x1 >= ground[ground.Count - 1].x - 1e-6) return double.PositiveInfinity;
            if (x1 - x0 < minChordM) return double.PositiveInfinity;
            double maxDepth = 0.0;
            double b = (x1 - x0) / n, drive = 0.0; var num = new double[n]; var sa = new double[n]; var ca = new double[n];
            for (int i = 0; i < n; ++i) {
                double xm = x0 + (i + 0.5) * b, dz = Math.Sqrt(Math.Max(0, r * r - (xm - cx) * (xm - cx))), zb = cz - dz, g = GroundZ(ground, xm);
                double h = g - zb; maxDepth = Math.Max(maxDepth, h);
                if (!(h > 0) || dz <= 1e-9) return double.PositiveInfinity;
                // lake and pore water by Archimedes: the hydrostatic part of the lake load (water on the slope surface and the matching base pressure) is a buoyancy of the soil below the lake level;
                // only the excess pore pressure of a water table above the lake (rapid drawdown) acts on the base. No large pressures cancel numerically on thin slices.
                // head: Darcy head field of the section (the water table at the base point of the slice); otherwise the horizontal water table wtZ. Seepage out of the lake into the dump is not credited (u never below the lake's hydrostatic value).
                double wtEff = Math.Max(head != null ? head(xm, zb) : wtZ, lakeZ);
                double soil = gamma * Math.Max(0, g - Math.Max(zb, wtEff)) + gammaSat * Math.Max(0, Math.Min(g, wtEff) - zb);
                double Wp = (soil - GammaW * Math.Max(0, Math.Min(g, lakeZ) - zb)) * b;
                double u = zb < lakeZ ? GammaW * (wtEff - lakeZ) : GammaW * Math.Max(0, wtEff - zb);
                double s = (cx - xm) / r; sa[i] = s; ca[i] = dz / r;
                num[i] = dump.CohesionKPa * b + Math.Max(0.0, Wp - u * b) * tanPhi;
                drive += Wp * s;
            }
            if (maxDepth < minDepthM) return double.PositiveInfinity;   // surficial slides are not the mechanism of the design check
            if (!(drive > 0)) return double.PositiveInfinity;
            double F = 1.5;
            for (int it = 0; it < 80; ++it) {
                double res = 0;
                for (int i = 0; i < n; ++i) { double m = ca[i] + sa[i] * tanPhi / F; if (m <= 0.05) return double.PositiveInfinity; res += num[i] / m; }
                double Fn = res / drive;
                if (!(Fn > 0.05)) return double.PositiveInfinity;   // the trivial root F = 0 of the fixed-point iteration is not a factor of safety
                if (Math.Abs(Fn - F) < 1e-8) return Fn;
                F = Fn;
            }
            return double.PositiveInfinity;
        }
    }


    /// <summary> Vertical section through the shore (one slab of tets, body fitted to the designed ground line) with the validated 3D Darcy solver of MineWater.cs:
    /// aquifer head on the landward face, lake head on the submerged ground, seepage face above the lake, impermeable base. Gives heads (pore pressure), and the lake-aquifer exchange per metre of shore. </summary>
    public sealed class ShoreSection
    {
        readonly TetMesh3 _mesh; readonly List<double> _k; readonly IReadOnlyList<(double x, double z)> _ground;
        readonly double _x0, _x1, _floor, _thick, _ss;
        public int TetCount => _mesh.Tets.Count;

        public ShoreSection(IReadOnlyList<(double x, double z)> ground, double kMps, double specificStoragePerM, int nx = 56, int nz = 22)
        {
            _ground = ground; _x0 = ground[0].x; _x1 = ground[ground.Count - 1].x; _floor = ground.Min(p => p.z); _ss = specificStoragePerM;
            double crest = ground.Max(p => p.z); _thick = (_x1 - _x0) / nx;
            var box = new TetMesh3();
            int Id(int i, int j, int k) => (k * 2 + j) * (nx + 1) + i;
            for (int k = 0; k <= nz; ++k) for (int j = 0; j <= 1; ++j) for (int i = 0; i <= nx; ++i) {
                double x = _x0 + (_x1 - _x0) * i / nx, z = _floor + (crest - _floor) * k / nz;
                box.Vertices.Add(new Vector3d(x, j * _thick, Math.Min(z, GroundAt(x))));        // nodes above the ground are projected vertically onto it: no spikes, no lost soil
            }
            int[,] perms = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 0, 2 }, { 1, 2, 0 }, { 2, 0, 1 }, { 2, 1, 0 } };
            _mesh = new TetMesh3(); var weld = new Dictionary<(double, double, double), int>(); var remap = new Dictionary<int, int>();
            int Map(int v) { if (!remap.TryGetValue(v, out int m)) { var q = box.Vertices[v]; if (!weld.TryGetValue((q.x, q.y, q.z), out m)) { m = _mesh.Vertices.Count; weld[(q.x, q.y, q.z)] = m; _mesh.Vertices.Add(q); } remap[v] = m; } return m; }
            for (int k = 0; k < nz; ++k) for (int i = 0; i < nx; ++i) for (int p = 0; p < 6; ++p) {
                int[] cur = { i, 0, k }; var v = new int[4]; v[0] = Id(i, 0, k);
                for (int s = 0; s < 3; ++s) { cur[perms[p, s]] += 1; v[s + 1] = Id(cur[0], cur[1], cur[2]); }
                Vector3d a = box.Vertices[v[0]], b = box.Vertices[v[1]], c = box.Vertices[v[2]], d = box.Vertices[v[3]];
                double vol = (b - a).Cross(c - a).Dot(d - a), e = 0;
                foreach (var (p1, p2) in new[] { (a, b), (a, c), (a, d), (b, c), (b, d), (c, d) }) e = Math.Max(e, p1.Distance(p2));
                if (Math.Abs(vol) <= 1e-6 * e * e * e) continue;                               // collapsed onto the ground line
                int vc = v[2], vd = v[3]; if (vol < 0) { vc = v[3]; vd = v[2]; }
                _mesh.Tets.Add(new Index4i(Map(v[0]), Map(v[1]), Map(vc), Map(vd)));
            }
            _k = Enumerable.Repeat(kMps, _mesh.Tets.Count).ToList();
        }

        double GroundAt(double x)
        {
            if (x <= _ground[0].x) return _ground[0].z;
            for (int i = 1; i < _ground.Count; ++i)
                if (x <= _ground[i].x) { double dx = _ground[i].x - _ground[i - 1].x; return dx <= 0 ? _ground[i].z : _ground[i - 1].z + (_ground[i].z - _ground[i - 1].z) * (x - _ground[i - 1].x) / dx; }
            return _ground[_ground.Count - 1].z;
        }

        void Boundary(double lakeZ, double aquiferHead, out List<int> dn, out List<double> dh, out List<int> sn, out List<double> sz, out List<int> lakeNodes)
        {
            dn = new List<int>(); dh = new List<double>(); sn = new List<int>(); sz = new List<double>(); lakeNodes = new List<int>();
            for (int i = 0; i < _mesh.Vertices.Count; ++i) {
                var v = _mesh.Vertices[i]; double g = GroundAt(v.x);
                bool onGround = Math.Abs(v.z - g) < 1e-9;
                if (onGround && g <= lakeZ + 1e-9) { dn.Add(i); dh.Add(lakeZ); lakeNodes.Add(i); }          // submerged ground (the flat toe included)
                else if (Math.Abs(v.x - _x0) < 1e-9 && v.z <= aquiferHead + 1e-9) { dn.Add(i); dh.Add(aquiferHead); }
                else if (onGround) { sn.Add(i); sz.Add(v.z); }                                              // seepage face above the lake
            }
        }

        /// <summary> Steady heads for a lake level and the aquifer head behind the dump; exchange: m3/s per metre of shore into the lake (negative = the lake loses water). </summary>
        public double[] SolveSteady(double lakeZ, double aquiferHead, out double exchangeM3PerSPerM, out bool converged)
        {
            Boundary(lakeZ, aquiferHead, out var dn, out var dh, out var sn, out var sz, out var lake);
            double[] h = DarcyGroundwater.SolveSteadyDarcy(_mesh, _k, dn, dh, new double[_mesh.Vertices.Count], sn, sz, 60, 1e-6, out double[] flux, out _, out _, out converged);
            double q = 0; foreach (int i in lake) q += flux[i];
            exchangeM3PerSPerM = -q / _thick;                                                               // the nodal "flux" of the solver is the net inflow into the domain through the node: the lake gains what the domain loses
            return h;
        }

        /// <summary> Pore pressure right after the lake falls from lakeOld to lakeNew: the water load on the ground above each node drops, and an undrained saturated soil follows with Skempton's B
        /// (Morgenstern 1963 for rapid drawdown): head falls by B x (lake column above the ground at the node, before minus after). B = 0 keeps the old field (no response, the most pessimistic bound). </summary>
        public double[] AfterLoadRemoval(double[] hOld, double lakeOld, double lakeNew, double b)
        {
            var h = (double[])hOld.Clone();
            for (int i = 0; i < h.Length; ++i) {
                var v = _mesh.Vertices[i]; double g = GroundAt(v.x);
                double column = Math.Max(0.0, lakeOld - g) - Math.Max(0.0, lakeNew - g);
                h[i] = column == 0.0 ? hOld[i] : Math.Max(v.z, hOld[i] - b * column);                                          // no negative pore pressure
            }
            return h;
        }

        /// <summary> Transient heads after the lake is lowered to newLakeZ at t = 0 (the aquifer head stays); hourly steps. </summary>
        public double[][] SolveDrawdown(double[] h0, double newLakeZ, double aquiferHead, int hours, out bool converged)
        {
            Boundary(newLakeZ, aquiferHead, out var dn, out var dh, out var sn, out var sz, out _);
            return DarcyGroundwater.SolveTransientDarcy(_mesh, _k, _ss, h0, dn, dh, _ => new double[_mesh.Vertices.Count], sn, sz, 3600.0, hours, 60, 1e-6, out _, out _, out converged);
        }

        /// <summary> Head at a point of the section (barycentric in the tet that holds it; nearest node outside). </summary>
        public Func<double, double, double> Head(double[] h)
        {
            const int B = 64; double cell = (_x1 - _x0) / B, zc = (_mesh.Vertices.Max(v => v.z) - _floor + 1e-9) / B;
            var bins = new List<int>[B * B]; double y = 0.5 * _thick;
            for (int t = 0; t < _mesh.Tets.Count; ++t) {
                var tt = _mesh.Tets[t]; double xa = double.MaxValue, xb = double.MinValue, za = double.MaxValue, zb = double.MinValue;
                foreach (int vi in new[] { tt.a, tt.b, tt.c, tt.d }) { var v = _mesh.Vertices[vi]; xa = Math.Min(xa, v.x); xb = Math.Max(xb, v.x); za = Math.Min(za, v.z); zb = Math.Max(zb, v.z); }
                for (int bx = Math.Max(0, (int)((xa - _x0) / cell)); bx <= Math.Min(B - 1, (int)((xb - _x0) / cell)); ++bx)
                    for (int bz = Math.Max(0, (int)((za - _floor) / zc)); bz <= Math.Min(B - 1, (int)((zb - _floor) / zc)); ++bz)
                        (bins[bz * B + bx] ??= new List<int>()).Add(t);
            }
            return (x, z) => {
                int bx = Math.Clamp((int)((x - _x0) / cell), 0, B - 1), bz = Math.Clamp((int)((z - _floor) / zc), 0, B - 1);
                double best = double.MaxValue, bestH = z;
                if (bins[bz * B + bx] != null)
                    foreach (int t in bins[bz * B + bx]) {
                        var tt = _mesh.Tets[t]; var p = new Vector3d(x, y, z);
                        Vector3d a = _mesh.Vertices[tt.a], b = _mesh.Vertices[tt.b], c = _mesh.Vertices[tt.c], d = _mesh.Vertices[tt.d];
                        double v6 = (b - a).Cross(c - a).Dot(d - a); if (Math.Abs(v6) < 1e-12) continue;
                        double wb = (p - a).Cross(c - a).Dot(d - a) / v6, wc = (b - a).Cross(p - a).Dot(d - a) / v6, wd = (b - a).Cross(c - a).Dot(p - a) / v6, wa = 1 - wb - wc - wd;
                        double mn = Math.Min(Math.Min(wa, wb), Math.Min(wc, wd));
                        if (mn >= -1e-9) return wa * h[tt.a] + wb * h[tt.b] + wc * h[tt.c] + wd * h[tt.d];
                        if (-mn < best) { best = -mn; bestH = wa * h[tt.a] + wb * h[tt.b] + wc * h[tt.c] + wd * h[tt.d]; }
                    }
                return best < 0.5 ? bestH : Math.Max(z, double.IsNaN(bestH) ? z : bestH);
            };
        }
    }

    public sealed class PitLakeOptions
    {
        /// <summary> published (Rhenish pit lake) reference volume the transfer rates refer to: 4.3 billion m3 </summary>
        public const double ReferenceVolumeM3 = 4.3e9;
        public int Years { get; set; } = 80;
        /// <summary> pipeline capacity for the lake at reference size (published: 13.8 m3/s for the large lake) </summary>
        public double TransferCapacityM3PerS { get; set; } = 13.8;
        /// <summary> mean share of the capacity that is available over the year (CALIBRATED so that the reference lake with the Darcy exchange fills in about 40 years, the published figure; not a measured figure) </summary>
        public double TransferMeanAvailability { get; set; } = 0.40;
        /// <summary> seasonal swing of the availability: low water in late summer (ASSUMED) </summary>
        public double SeasonalSwing { get; set; } = 0.4;
        /// <summary> scale the transfer to the volume of the demo's basin (the demo's pit is a cut-out of the real one) </summary>
        public bool ScaleTransferToVolume { get; set; } = true;
        /// <summary> dewatering water of the lake-side wells delivered to the lake until the final level is reached (published: used, rate not stated) </summary>
        public double WellInflowM3PerYear { get; set; } = 0.0;
        public double ExtraInflowM3PerYear { get; set; } = 0.0;
        public double RainMmPerYear { get; set; } = 720.0;
        public double EvapMmPerYear { get; set; } = 650.0;
        public double CatchmentM2 { get; set; } = 0.0;
        /// <summary> groundwater exchange from the Darcy section of the shore (<see cref="ShoreSection"/>): permeability of the dump (ASSUMED, sand and gravel), specific storage, and switch </summary>
        public bool GroundwaterExchangeEnabled { get; set; } = true;
        public double DumpPermeabilityMps { get; set; } = 1e-5;
        public double SpecificStoragePerM { get; set; } = 1e-4;
        public double RegionalHeadZ { get; set; } = double.NaN;
        /// <summary> regional recharge pulls the aquifer head behind the dump toward <see cref="RegionalHeadZ"/> with this time constant (ASSUMED) </summary>
        public double ReboundTimeConstantYears { get; set; } = 30.0;
        /// <summary> the aquifer behind the shore stores the exchange: storage area = shore length x influence distance x specific yield (both ASSUMED); the lake feeds the rebound it later draws on </summary>
        public double InfluenceDistanceM { get; set; } = 5000.0;
        public double SpecificYield { get; set; } = 0.15;
        /// <summary> optional replacement for the groundwater exchange: (level m, year) to m3 per year, positive into the lake </summary>
        public Func<double, double, double> GroundwaterExchange { get; set; }
        public GeotechLayerProps DumpMaterial { get; set; } = SlopeStability3D.LayerPropsForClass(PitSlopeSizing.DumpClass);
        /// <summary> saturated unit weight of the dump: unit weight + 2 kN/m3 (ASSUMED) </summary>
        public double DumpGammaSatKNPerM3 { get; set; } = SlopeStability3D.LayerPropsForClass(PitSlopeSizing.DumpClass).UnitWeightKNPerM3 + 2.0;
        public double MinFsFilling { get; set; } = 1.15;
        public double MinFsFinal { get; set; } = 1.25;
        public double MinFsDrawdown { get; set; } = 1.10;
        public double DrawdownM { get; set; } = 2.0;
        public int DrawdownHours { get; set; } = 24;
        /// <summary> Skempton's B of the saturated dump for the response to the drop of the water load (1 = fully saturated; ASSUMED) </summary>
        public double DrawdownB { get; set; } = 1.0;
        /// <summary> overburden that can be placed as shore per year (bank m3), e.g. the extraction schedule's rate; NaN = only the spreader capacity limits the dump </summary>
        public double DumpSupplyM3PerYear { get; set; } = double.NaN;
        /// <summary> deep-seated circles only: chord at least this share of the slope's horizontal run (reported beside the all-circle minimum) </summary>
        public double DeepChordShare { get; set; } = 0.3;
        public int StabilityLevels { get; set; } = 9;
        /// <summary> spreader capacity in loose m3 per hour, hours per year of the dump work, and availability (ASSUMED for availability) </summary>
        public double SpreaderCapacityM3PerH { get; set; } = 15_400.0;
        public int SpreaderCount { get; set; } = 2;
        public double SpreaderUtilisation { get; set; } = 0.35;
        public double SwellFactor { get; set; } = 1.2;
        public double DumpLiftM { get; set; } = 30.0;
    }

    public sealed class PitLakeYear
    {
        public int Year { get; set; }
        public double LevelZ { get; set; }
        public double VolumeM3 { get; set; }
        public double AreaM2 { get; set; }
        public double TransferInM3 { get; set; }
        public double WellInM3 { get; set; }
        public double ExtraInM3 { get; set; }
        public double GroundwaterNetM3 { get; set; }
        public double NetSurfaceM3 { get; set; }
        public double SpillM3 { get; set; }
        public double FsFilling { get; set; }
        public double WedgeLevelZ { get; set; }
        public double WedgeVolumePlacedM3 { get; set; }
    }

    public sealed class DumpYear { public int Year { get; set; } public double VolumeBankM3 { get; set; } public double CapacityBankM3 { get; set; } public double CumulativeBankM3 { get; set; } }

    public sealed class PitLakeReport
    {
        public List<PitLakeYear> Years { get; } = new List<PitLakeYear>();
        public List<DumpYear> Dump { get; } = new List<DumpYear>();
        public List<(double level, double fs)> StabilityCurve { get; } = new List<(double, double)>();
        public List<(double level, double fs)> DeepCurve { get; } = new List<(double, double)>();
        public double DeepFsDrawdown { get; set; }
        public double FsDrawdown24h { get; set; }
        /// <summary> rapid drawdown without any pore pressure response to the load removal (B = 0): an extreme bound, not a design value (shallow slides on the submerged face have no effective stress) </summary>
        public double FsDrawdownNoResponse { get; set; }
        /// <summary> deep-seated circles only, final state (regional head behind the dump) </summary>
        public double DeepFsFinal => DeepCurve.Count > 0 ? DeepCurve[DeepCurve.Count - 1].fs : double.NaN;
        public bool DumpSupplyLimited { get; set; }
        public int FillHeldMonths { get; set; }
        public double HeldTransferM3 { get; set; }
        public int ExchangeSolves { get; set; }
        public double WedgeVolumeM3 { get; set; }
        public double FinalVolumeM3 { get; set; }
        public double FinalLevelZ { get; set; }
        public int FillYears { get; set; }
        public int FillMonths { get; set; }
        public bool Filled { get; set; }
        public double MinFsFilling { get; set; }
        public double FsFinal { get; set; }
        public double FsDrawdown { get; set; }
        public double DumpFaceDegLimit { get; set; }
        public double DumpFaceDegUsed { get; set; }
        public double CumInM3 { get; set; }
        public double CumSpillM3 { get; set; }
        public double MassBalanceResidualM3 { get; set; }
        public List<string> Violations { get; } = new List<string>();
        public string Disclaimer => "NON-CERTIFIED demo estimate: shore design, filling and slope factors are not for design or permitting. Compaction, liquefaction (Setzungsfliessen), seepage and earthquake load cases are not modelled.";
    }

    public static class PitLakeSimulator
    {
        public static PitLakeReport Run(PitLakeBasin basin, PitLakeOptions o)
        {
            var rep = new PitLakeReport { WedgeVolumeM3 = basin.WedgeVolumeM3, FinalLevelZ = basin.FinalZ, FinalVolumeM3 = basin.FinalVolumeM3 };
            var shore = basin.Shore;
            var ground = shore.Polyline(basin.RimZ, basin.FloorZ, basin.FinalZ);

            // dump of the shore wedge: yearly volume never above the spreader capacity (bank m3 = loose / swell)
            double capSpreader = o.SpreaderCount * o.SpreaderCapacityM3PerH * 8760.0 * o.SpreaderUtilisation / Math.Max(1.0, o.SwellFactor);
            double capBank = double.IsNaN(o.DumpSupplyM3PerYear) ? capSpreader : Math.Min(capSpreader, Math.Max(1.0, o.DumpSupplyM3PerYear));
            rep.DumpSupplyLimited = capBank < capSpreader * (1.0 - 1e-9);
            double left = basin.WedgeVolumeM3, cum = 0; int dy = 0;
            while (left > 1e-6 && dy < 1000) { ++dy; double dv0 = Math.Min(capBank, left); left -= dv0; cum += dv0; rep.Dump.Add(new DumpYear { Year = dy, VolumeBankM3 = dv0, CapacityBankM3 = capBank, CumulativeBankM3 = cum }); }
            // lift faces: the steepest design slope (flat shore slopes) against what a dump face of one lift holds
            rep.DumpFaceDegLimit = PitSlopeSizing.DumpFaceDeg(o.DumpLiftM);
            rep.DumpFaceDegUsed = Math.Atan(1.0 / Math.Min(Math.Min(shore.GeneralRun, shore.WaveZoneRun), shore.AboveWaterRun)) * 180.0 / Math.PI;
            if (rep.DumpFaceDegUsed > rep.DumpFaceDegLimit + 1e-9) rep.Violations.Add($"shore slope {rep.DumpFaceDegUsed:F1} deg steeper than the stable dump face {rep.DumpFaceDegLimit:F1} deg");

            double hReg = double.IsNaN(o.RegionalHeadZ) ? basin.FinalZ : o.RegionalHeadZ, h0 = basin.FloorZ;
            ShoreSection sec = new ShoreSection(ground, o.DumpPermeabilityMps, o.SpecificStoragePerM);

            // stability along the rising level: while filling the groundwater is held at the lake level (the published conservative horizontal extension), so the Darcy field is hydrostatic;
            // the final state uses the regional head behind the dump and the Darcy seepage field; the drawdown is transient (the lake falls, the water in the dump follows by the Darcy solution)
            int nl = Math.Max(3, o.StabilityLevels);
            var lv = new SortedSet<double>();
            for (int i = 1; i <= nl; ++i) lv.Add(basin.FloorZ + (basin.FinalZ - basin.FloorZ) * i / (nl + 1.0));
            foreach (double f in new[] { 1.0 / 3, 0.5, 2.0 / 3 }) lv.Add(basin.FloorZ + f * (basin.RimZ - basin.FloorZ));
            lv.Add(basin.FinalZ);
            double deepChord = o.DeepChordShare * (ground[ground.Count - 2].x);
            double[] hFinal = null;
            foreach (double z in lv.Where(z => z <= basin.FinalZ + 1e-9)) {
                bool final = Math.Abs(z - basin.FinalZ) < 1e-9;
                double[] hz = sec.SolveSteady(z, final ? Math.Max(hReg, z) : z, out _, out _);
                if (final) hFinal = hz;
                var head = sec.Head(hz);
                rep.StabilityCurve.Add((z, ShoreStability.MinFs(ground, o.DumpMaterial, o.DumpGammaSatKNPerM3, z, z, out _, 0.0, head)));
                rep.DeepCurve.Add((z, ShoreStability.MinFs(ground, o.DumpMaterial, o.DumpGammaSatKNPerM3, z, z, out _, deepChord, head)));
            }
            rep.MinFsFilling = rep.StabilityCurve.Where(c => c.level < basin.FinalZ - 1e-9).Select(c => c.fs).DefaultIfEmpty(double.PositiveInfinity).Min();
            rep.FsFinal = rep.StabilityCurve.Last().fs;
            // rapid drawdown: the lake falls DrawdownM at once. Instant field: the pore pressure follows the removed water load with B (default 1); B = 0 (no response) is reported as the extreme bound;
            // then the transient Darcy field after DrawdownHours (dissipation toward the new lake level)
            double lowZ = basin.FinalZ - o.DrawdownM;
            double[] hInit = sec.AfterLoadRemoval(hFinal, basin.FinalZ, lowZ, o.DrawdownB);
            var hInst = sec.Head(hInit);
            rep.FsDrawdown = ShoreStability.MinFs(ground, o.DumpMaterial, o.DumpGammaSatKNPerM3, lowZ, lowZ, out _, 0.0, hInst);
            rep.DeepFsDrawdown = ShoreStability.MinFs(ground, o.DumpMaterial, o.DumpGammaSatKNPerM3, lowZ, lowZ, out _, deepChord, hInst);
            rep.FsDrawdownNoResponse = ShoreStability.MinFs(ground, o.DumpMaterial, o.DumpGammaSatKNPerM3, lowZ, lowZ, out _, 0.0, sec.Head(hFinal));
            var hist = sec.SolveDrawdown(hInit, lowZ, Math.Max(hReg, basin.FinalZ), Math.Max(1, o.DrawdownHours), out bool trConv);
            rep.FsDrawdown24h = trConv ? ShoreStability.MinFs(ground, o.DumpMaterial, o.DumpGammaSatKNPerM3, lowZ, lowZ, out _, 0.0, sec.Head(hist[hist.Length - 1])) : double.NaN;
            if (!(rep.MinFsFilling >= o.MinFsFilling)) rep.Violations.Add($"filling Fs {rep.MinFsFilling:F2} < {o.MinFsFilling:F2}");
            if (!(rep.FsFinal >= o.MinFsFinal)) rep.Violations.Add($"final Fs {rep.FsFinal:F2} < {o.MinFsFinal:F2}");
            if (!(rep.FsDrawdown >= o.MinFsDrawdown)) rep.Violations.Add($"rapid drawdown Fs {rep.FsDrawdown:F2} < {o.MinFsDrawdown:F2}");

            // lake-aquifer exchange from the Darcy section: steady solves on a grid of lake level and aquifer head, bilinear in between (m3 per year for the whole shore)
            Func<double, double, double> exchange = o.GroundwaterExchange;
            if (exchange == null && o.GroundwaterExchangeEnabled) {
                int nL = 9, nA = 7; double aMax = Math.Max(hReg, basin.FinalZ), aMin = basin.FloorZ;
                var q = new double[nL, nA]; var lvls = new double[nL]; var aqs = new double[nA];
                for (int i = 0; i < nL; ++i) lvls[i] = basin.FloorZ + (basin.FinalZ - basin.FloorZ) * i / (nL - 1.0);
                for (int j = 0; j < nA; ++j) aqs[j] = aMin + (aMax - aMin) * j / (nA - 1.0);
                for (int i = 0; i < nL; ++i) for (int j = 0; j < nA; ++j) { sec.SolveSteady(lvls[i], aqs[j], out double qm, out _); q[i, j] = qm * basin.ShoreLengthM * 365.25 * 86400.0; ++rep.ExchangeSolves; }
                exchange = (level, aq) => {
                    double fi = Math.Clamp((level - lvls[0]) / Math.Max(1e-9, lvls[nL - 1] - lvls[0]), 0, 1) * (nL - 1), fj = Math.Clamp((aq - aqs[0]) / Math.Max(1e-9, aqs[nA - 1] - aqs[0]), 0, 1) * (nA - 1);
                    int i0 = Math.Min(nL - 2, (int)fi), j0 = Math.Min(nA - 2, (int)fj); double ti = fi - i0, tj = fj - j0;
                    return (1 - ti) * ((1 - tj) * q[i0, j0] + tj * q[i0, j0 + 1]) + ti * ((1 - tj) * q[i0 + 1, j0] + tj * q[i0 + 1, j0 + 1]);
                };
            }

            // water balance, monthly steps
            double vRef = PitLakeOptions.ReferenceVolumeM3;
            double scale = o.ScaleTransferToVolume ? basin.FinalVolumeM3 / vRef : 1.0;
            double cap = o.TransferCapacityM3PerS * scale * 365.25 * 86400.0 / 12.0;        // m3 per month at full capacity
            double vFinal = basin.FinalVolumeM3, v = 0.0, startV = 0.0;
            double hgw = h0, storageM2 = Math.Max(1.0, basin.ShoreLengthM * o.InfluenceDistanceM * o.SpecificYield);
            double cumIn = 0, cumSpill = 0, cumOut = 0;
            double yExtra = 0, yIn = 0, yWell = 0, yGw = 0, ySurf = 0, ySpill = 0;
            int years = Math.Clamp(o.Years, 1, 400);
            for (int m = 1; m <= years * 12; ++m) {
                double tYr = (m - 0.5) / 12.0, level = basin.LevelAt(v), area = basin.AreaAt(level);
                double avail = o.TransferMeanAvailability * (1.0 + o.SeasonalSwing * Math.Cos(2 * Math.PI * (((m - 1) % 12) + 0.5 - 2.0) / 12.0));
                avail = Math.Clamp(avail, 0.0, 1.0);
                double transfer = v >= vFinal * (1.0 - 1e-9) ? 0.0 : cap * avail;                       // no transfer once the final level is held
                double well = v >= vFinal * (1.0 - 1e-9) ? 0.0 : o.WellInflowM3PerYear / 12.0 * scale;
                double gw = (exchange != null ? exchange(level, hgw) : 0.0) / 12.0;
                hgw = Math.Clamp(hgw + (hReg - hgw) / Math.Max(1e-6, o.ReboundTimeConstantYears) / 12.0 - gw / storageM2, h0, Math.Max(hReg, basin.FinalZ));   // water the lake loses raises the aquifer, water it gains lowers it
                double surf = (o.RainMmPerYear / 1000.0 * (o.CatchmentM2 + area) - o.EvapMmPerYear / 1000.0 * area) / 12.0;
                double extra = o.ExtraInflowM3PerYear / 12.0;
                // the water may not stand higher than the shore that is already dumped: the transfer is held back until the dump has caught up
                double cumDumped = Math.Min(basin.WedgeVolumeM3, DumpedBy(rep.Dump, m / 12.0));
                double vCap = Math.Min(vFinal, basin.VolumeAt(basin.LevelReachedByWedge(cumDumped)));
                double dv = transfer + well + extra + gw + surf, vNew = v + dv, spill = 0.0;
                if (vNew > vCap) { double cut = Math.Min(transfer, vNew - vCap); transfer -= cut; dv -= cut; vNew -= cut; rep.HeldTransferM3 += cut; if (cut > 0) ++rep.FillHeldMonths; }
                if (vNew > vCap) { spill = vNew - vCap; vNew = vCap; }                    // outflow at the final level: water never above it
                if (vNew < 0.0) { cumOut += -vNew; dv -= vNew; vNew = 0.0; }                    // a dry lake cannot lose more (reported as unmet loss)
                v = vNew;
                if (!rep.Filled && v >= vFinal * (1.0 - 1e-3)) { rep.Filled = true; rep.FillYears = (int)Math.Ceiling(m / 12.0); rep.FillMonths = m; }
                cumIn += dv; cumSpill += spill;
                yIn += transfer; yWell += well; yExtra += extra; yGw += gw; ySurf += surf; ySpill += spill;
                if (m % 12 == 0) {
                    double lev = basin.LevelAt(v);
                    var y = new PitLakeYear { Year = m / 12, LevelZ = lev, VolumeM3 = v, AreaM2 = basin.AreaAt(lev), TransferInM3 = yIn, WellInM3 = yWell, ExtraInM3 = yExtra, GroundwaterNetM3 = yGw, NetSurfaceM3 = ySurf, SpillM3 = ySpill, WedgeLevelZ = basin.LevelReachedByWedge(cumDumped), WedgeVolumePlacedM3 = cumDumped };
                    y.FsFilling = Fs(rep.DeepCurve, lev);
                    rep.Years.Add(y); yIn = yWell = yExtra = yGw = ySurf = ySpill = 0;
                    if (lev > basin.FinalZ + 1e-6 || lev > basin.RimZ + 1e-9) rep.Violations.Add($"water above the final level in year {m / 12}");
                }
            }
            rep.CumInM3 = cumIn; rep.CumSpillM3 = cumSpill;
            rep.MassBalanceResidualM3 = (v - startV) - (cumIn - cumSpill);
            if (!rep.Filled) rep.FillYears = years;
            return rep;
        }

        /// <summary> cumulative dumped volume after t years (yearly volumes spread evenly over the year) </summary>
        static double DumpedBy(List<DumpYear> dump, double t)
        {
            double c = 0; int full = (int)Math.Floor(t + 1e-12);
            for (int i = 0; i < dump.Count && i < full; ++i) c += dump[i].VolumeBankM3;
            if (full < dump.Count) c += dump[full].VolumeBankM3 * (t - full);
            return c;
        }

        static double Fs(List<(double level, double fs)> curve, double z)
        {
            if (curve.Count == 0) return double.NaN;
            if (z <= curve[0].level) return curve[0].fs;
            for (int i = 1; i < curve.Count; ++i)
                if (z <= curve[i].level) { double t = (z - curve[i - 1].level) / Math.Max(1e-9, curve[i].level - curve[i - 1].level); return curve[i - 1].fs + t * (curve[i].fs - curve[i - 1].fs); }
            return curve[curve.Count - 1].fs;
        }
    }
}
