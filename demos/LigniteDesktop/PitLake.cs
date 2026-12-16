using System;
using System.Collections.Generic;
using System.Linq;

namespace LigniteDesktop
{
    // Residual pit lake of the lignite demo (docs/design/MINE_PIT_LAKE.md): designed shore profile, dump of the shore wedge, filling water balance,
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
        readonly double[] _levels; readonly double[] _vol;
        const int N = 400;

        public PitLakeBasin(IEnumerable<double> pitElevations, double cellAreaM2, double rimZ, double finalZ, ShoreDesign shore)
        {
            _elev = pitElevations.OrderBy(e => e).ToArray();
            if (_elev.Length == 0) throw new ArgumentException("no pit cells");
            _cellArea = cellAreaM2; Shore = shore ?? new ShoreDesign();
            FloorZ = _elev[0]; RimZ = Math.Max(FloorZ + 1.0, rimZ);
            FinalZ = Math.Max(FloorZ + 1.0, Math.Min(finalZ, RimZ - 1.0));                        // water never above the rim: freeboard 1 m
            ShoreLengthM = Perimeter(RimZ);
            _levels = new double[N + 1]; _vol = new double[N + 1];
            double prev = 0.0, wedge = 0.0, dzs = (RimZ - FloorZ) / N;
            for (int i = 0; i <= N; ++i) {
                double z = FloorZ + dzs * i;
                if (i > 0) {                                              // dump wedge below z: width of the wedge at each height times the perimeter of the lake at that height
                    double zm = z - 0.5 * dzs;
                    wedge += Shore.WedgeWidthAt(RimZ, FloorZ, FinalZ, zm) * Perimeter(zm) * dzs;
                }
                double v = Math.Max(prev, Math.Max(0.0, PitVolumeAt(z) - wedge));   // cumulative maximum: the stage-volume curve never falls
                _levels[i] = z; _vol[i] = v; prev = v;
            }
            WedgeVolumeM3 = wedge;
        }

        double Perimeter(double z) => 2.0 * Math.Sqrt(Math.PI * AreaPitAt(z));   // equivalent circle of the pit at height z

        double PitVolumeAt(double z) { double v = 0; foreach (double e in _elev) { if (e >= z) break; v += (z - e) * _cellArea; } return v; }
        double AreaPitAt(double z) { int c = 0; foreach (double e in _elev) { if (e >= z) break; ++c; } return Math.Max(_cellArea, c * _cellArea); }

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
        public static double MinFs(IReadOnlyList<(double x, double z)> ground, GeotechLayerProps dump, double gammaSat, double lakeZ, double waterTableZ, out double[] circle, double minChordM = 0.0)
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
                    double f = BishopCircle(ground, dump, gammaSat, lakeZ, waterTableZ, cx, cz, r, 80, minChordM);
                    if (f < best) { best = f; bx = cx; bz = cz; br = r; }
                }
            }
            if (double.IsInfinity(best)) return double.NaN;
            for (int pass = 0; pass < 3; ++pass) {        // local refinement around the best circle
                double sx = H * 0.25 / (1 << pass), sz = H * 0.15 / (1 << pass), sr = H * 0.15 / (1 << pass);
                double cx0 = bx, cz0 = bz, r0 = br;
                for (int i = -2; i <= 2; ++i) for (int j = -2; j <= 2; ++j) for (int k = -2; k <= 2; ++k) {
                    double r = r0 + k * sr * 0.5; if (r <= 1) continue;
                    double f = BishopCircle(ground, dump, gammaSat, lakeZ, waterTableZ, cx0 + i * sx * 0.5, cz0 + j * sz * 0.5, r, 80, minChordM);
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
        public static double BishopCircle(IReadOnlyList<(double x, double z)> ground, GeotechLayerProps dump, double gammaSat, double lakeZ, double wtZ, double cx, double cz, double r, int n = 80, double minChordM = 0.0)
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
            double b = (x1 - x0) / n, drive = 0.0; var num = new double[n]; var sa = new double[n]; var ca = new double[n];
            for (int i = 0; i < n; ++i) {
                double xm = x0 + (i + 0.5) * b, dz = Math.Sqrt(Math.Max(0, r * r - (xm - cx) * (xm - cx))), zb = cz - dz, g = GroundZ(ground, xm);
                double h = g - zb;
                if (!(h > 0) || dz <= 1e-9) return double.PositiveInfinity;
                // lake and pore water by Archimedes: the hydrostatic part of the lake load (water on the slope surface and the matching base pressure) is a buoyancy of the soil below the lake level;
                // only the excess pore pressure of a water table above the lake (rapid drawdown) acts on the base. No large pressures cancel numerically on thin slices.
                double wtEff = Math.Max(wtZ, lakeZ);
                double soil = gamma * Math.Max(0, g - Math.Max(zb, wtEff)) + gammaSat * Math.Max(0, Math.Min(g, wtEff) - zb);
                double Wp = (soil - GammaW * Math.Max(0, Math.Min(g, lakeZ) - zb)) * b;
                double u = zb < lakeZ ? GammaW * (wtEff - lakeZ) : GammaW * Math.Max(0, wtEff - zb);
                double s = (cx - xm) / r; sa[i] = s; ca[i] = dz / r;
                num[i] = dump.CohesionKPa * b + Math.Max(0.0, Wp - u * b) * tanPhi;
                drive += Wp * s;
            }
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

    public sealed class PitLakeOptions
    {
        /// <summary> published (Rhenish pit lake) reference volume the transfer rates refer to: 4.3 billion m3 </summary>
        public const double ReferenceVolumeM3 = 4.3e9;
        public int Years { get; set; } = 80;
        /// <summary> pipeline capacity for the lake at reference size (published: 13.8 m3/s for the large lake) </summary>
        public double TransferCapacityM3PerS { get; set; } = 13.8;
        /// <summary> mean share of the capacity that is available over the year (CALIBRATED to the published filling time of about 40 years; not a measured figure) </summary>
        public double TransferMeanAvailability { get; set; } = 0.25;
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
        /// <summary> groundwater exchange T * L / d * (h_gw - level): transmissivity of the surrounding aquifer system, shore length L, influence distance d (ASSUMED; the hook below replaces it by a Darcy-derived value) </summary>
        public double TransmissivityM2PerDay { get; set; } = 100.0;
        public double InfluenceDistanceM { get; set; } = 5000.0;
        public double RegionalHeadZ { get; set; } = double.NaN;
        public double ReboundTimeConstantYears { get; set; } = 30.0;
        /// <summary> optional replacement for the groundwater exchange: (level m, year) to m3 per year, positive into the lake </summary>
        public Func<double, double, double> GroundwaterExchange { get; set; }
        public GeotechLayerProps DumpMaterial { get; set; } = SlopeStability3D.LayerPropsForClass(PitSlopeSizing.DumpClass);
        /// <summary> saturated unit weight of the dump: unit weight + 2 kN/m3 (ASSUMED) </summary>
        public double DumpGammaSatKNPerM3 { get; set; } = SlopeStability3D.LayerPropsForClass(PitSlopeSizing.DumpClass).UnitWeightKNPerM3 + 2.0;
        public double MinFsFilling { get; set; } = 1.15;
        public double MinFsFinal { get; set; } = 1.25;
        public double MinFsDrawdown { get; set; } = 1.10;
        public double DrawdownM { get; set; } = 2.0;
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
    }

    public sealed class DumpYear { public int Year { get; set; } public double VolumeBankM3 { get; set; } public double CapacityBankM3 { get; set; } public double CumulativeBankM3 { get; set; } }

    public sealed class PitLakeReport
    {
        public List<PitLakeYear> Years { get; } = new List<PitLakeYear>();
        public List<DumpYear> Dump { get; } = new List<DumpYear>();
        public List<(double level, double fs)> StabilityCurve { get; } = new List<(double, double)>();
        public List<(double level, double fs)> DeepCurve { get; } = new List<(double, double)>();
        public double DeepFsDrawdown { get; set; }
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
            double capBank = o.SpreaderCount * o.SpreaderCapacityM3PerH * 8760.0 * o.SpreaderUtilisation / Math.Max(1.0, o.SwellFactor);
            double left = basin.WedgeVolumeM3, cum = 0; int dy = 0;
            while (left > 1e-6 && dy < 1000) { ++dy; double dv0 = Math.Min(capBank, left); left -= dv0; cum += dv0; rep.Dump.Add(new DumpYear { Year = dy, VolumeBankM3 = dv0, CapacityBankM3 = capBank, CumulativeBankM3 = cum }); }
            // lift faces: the steepest design slope (flat shore slopes) against what a dump face of one lift holds
            rep.DumpFaceDegLimit = PitSlopeSizing.DumpFaceDeg(o.DumpLiftM);
            rep.DumpFaceDegUsed = Math.Atan(1.0 / Math.Min(Math.Min(shore.GeneralRun, shore.WaveZoneRun), shore.AboveWaterRun)) * 180.0 / Math.PI;
            if (rep.DumpFaceDegUsed > rep.DumpFaceDegLimit + 1e-9) rep.Violations.Add($"shore slope {rep.DumpFaceDegUsed:F1} deg steeper than the stable dump face {rep.DumpFaceDegLimit:F1} deg");

            // stability along the rising level: water table in the slope equals the lake level (the conservative horizontal extension)
            int nl = Math.Max(3, o.StabilityLevels);
            var lv = new SortedSet<double>();
            for (int i = 1; i <= nl; ++i) lv.Add(basin.FloorZ + (basin.FinalZ - basin.FloorZ) * i / (nl + 1.0));
            foreach (double f in new[] { 1.0 / 3, 0.5, 2.0 / 3 }) lv.Add(basin.FloorZ + f * (basin.RimZ - basin.FloorZ));
            lv.Add(basin.FinalZ);
            double deepChord = o.DeepChordShare * (ground[ground.Count - 2].x);
            foreach (double z in lv.Where(z => z <= basin.FinalZ + 1e-9)) {
                double fs = ShoreStability.MinFs(ground, o.DumpMaterial, o.DumpGammaSatKNPerM3, z, z, out _);
                rep.StabilityCurve.Add((z, fs));
                rep.DeepCurve.Add((z, ShoreStability.MinFs(ground, o.DumpMaterial, o.DumpGammaSatKNPerM3, z, z, out _, deepChord)));
            }
            rep.MinFsFilling = rep.StabilityCurve.Where(c => c.level < basin.FinalZ - 1e-9).Select(c => c.fs).DefaultIfEmpty(double.PositiveInfinity).Min();
            rep.FsFinal = rep.StabilityCurve.Last().fs;
            rep.FsDrawdown = ShoreStability.MinFs(ground, o.DumpMaterial, o.DumpGammaSatKNPerM3, basin.FinalZ - o.DrawdownM, basin.FinalZ, out _);
            rep.DeepFsDrawdown = ShoreStability.MinFs(ground, o.DumpMaterial, o.DumpGammaSatKNPerM3, basin.FinalZ - o.DrawdownM, basin.FinalZ, out _, deepChord);
            if (!(rep.MinFsFilling >= o.MinFsFilling)) rep.Violations.Add($"filling Fs {rep.MinFsFilling:F2} < {o.MinFsFilling:F2}");
            if (!(rep.FsFinal >= o.MinFsFinal)) rep.Violations.Add($"final Fs {rep.FsFinal:F2} < {o.MinFsFinal:F2}");
            if (!(rep.FsDrawdown >= o.MinFsDrawdown)) rep.Violations.Add($"rapid drawdown Fs {rep.FsDrawdown:F2} < {o.MinFsDrawdown:F2}");

            // water balance, monthly steps
            double vRef = PitLakeOptions.ReferenceVolumeM3;
            double scale = o.ScaleTransferToVolume ? basin.FinalVolumeM3 / vRef : 1.0;
            double cap = o.TransferCapacityM3PerS * scale * 365.25 * 86400.0 / 12.0;        // m3 per month at full capacity
            double hReg = double.IsNaN(o.RegionalHeadZ) ? basin.FinalZ : o.RegionalHeadZ, h0 = basin.FloorZ;
            double vFinal = basin.FinalVolumeM3, v = 0.0, startV = 0.0;
            double cumIn = 0, cumSpill = 0, cumOut = 0;
            double yExtra = 0, yIn = 0, yWell = 0, yGw = 0, ySurf = 0, ySpill = 0;
            int years = Math.Clamp(o.Years, 1, 400);
            for (int m = 1; m <= years * 12; ++m) {
                double tYr = (m - 0.5) / 12.0, level = basin.LevelAt(v), area = basin.AreaAt(level);
                double avail = o.TransferMeanAvailability * (1.0 + o.SeasonalSwing * Math.Cos(2 * Math.PI * (((m - 1) % 12) + 0.5 - 2.0) / 12.0));
                avail = Math.Clamp(avail, 0.0, 1.0);
                double transfer = v >= vFinal * (1.0 - 1e-9) ? 0.0 : cap * avail;                       // no transfer once the final level is held
                double well = v >= vFinal * (1.0 - 1e-9) ? 0.0 : o.WellInflowM3PerYear / 12.0 * scale;
                double hgw = hReg - (hReg - h0) * Math.Exp(-tYr / Math.Max(1e-6, o.ReboundTimeConstantYears));
                double gw = (o.GroundwaterExchange != null ? o.GroundwaterExchange(level, tYr) : o.TransmissivityM2PerDay * 365.25 * basin.ShoreLengthM / Math.Max(1.0, o.InfluenceDistanceM) * (hgw - level)) / 12.0;
                double surf = (o.RainMmPerYear / 1000.0 * (o.CatchmentM2 + area) - o.EvapMmPerYear / 1000.0 * area) / 12.0;
                double extra = o.ExtraInflowM3PerYear / 12.0;
                double dv = transfer + well + extra + gw + surf, vNew = v + dv, spill = 0.0;
                if (vNew > vFinal) { spill = vNew - vFinal; vNew = vFinal; }                    // outflow at the final level: water never above it
                if (vNew < 0.0) { cumOut += -vNew; dv -= vNew; vNew = 0.0; }                    // a dry lake cannot lose more (reported as unmet loss)
                v = vNew;
                if (!rep.Filled && v >= vFinal * (1.0 - 1e-3)) { rep.Filled = true; rep.FillYears = (int)Math.Ceiling(m / 12.0); rep.FillMonths = m; }
                cumIn += dv; cumSpill += spill;
                yIn += transfer; yWell += well; yExtra += extra; yGw += gw; ySurf += surf; ySpill += spill;
                if (m % 12 == 0) {
                    double lev = basin.LevelAt(v);
                    var y = new PitLakeYear { Year = m / 12, LevelZ = lev, VolumeM3 = v, AreaM2 = basin.AreaAt(lev), TransferInM3 = yIn, WellInM3 = yWell, ExtraInM3 = yExtra, GroundwaterNetM3 = yGw, NetSurfaceM3 = ySurf, SpillM3 = ySpill };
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
