using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

namespace LigniteDesktop
{
    // Water management of the lignite demo ("Suempfung"): well galleries lower the groundwater (Theis drawdown, superposed), the pit collects rain and the seepage that the
    // wells did not catch in one sump, pumps lift it out. Everything is a pure function of (original terrain, final terrain, water layout): fixed order of sums,
    // daily steps, no random numbers, no clock. Sources and the assumed values are in docs/internal/design/MINE_WATER_MANAGEMENT.md.

    public sealed class WaterWell
    {
        /// <summary> optional display name (e.g. W1) </summary>
        public string Name { get; set; } = "";
        /// <summary> terrain coordinates in metres (like the path marks) </summary>
        public double X { get; set; }
        public double Y { get; set; }
        /// <summary> total bore depth below surface in metres (validated, saved to JSON, and drawn in 3D overlay; not used by Stage-1 Theis drawdown, lift, or energy) </summary>
        public double DepthM { get; set; } = 120.0;
        /// <summary> top and bottom of the perforated screen interval below surface in metres (validated, saved to JSON, and drawn in 3D overlay; not used by Stage-1 Theis drawdown, lift, or energy) </summary>
        public double ScreenTopM { get; set; } = 40.0;
        /// <summary> bottom of the perforated screen interval below surface in metres (validated, saved to JSON, and drawn in 3D overlay; not used by Stage-1 Theis drawdown, lift, or energy) </summary>
        public double ScreenBottomM { get; set; } = 110.0;
        /// <summary> pumping rate in m3 per hour (assumed; the public sources give district totals only) </summary>
        public double QM3PerH { get; set; } = 300.0;
        /// <summary> day on which the well starts to pump (wells are sunk 5 to 10 years before the pit reaches the aquifer; a negative start means "already pumping") </summary>
        public double StartDay { get; set; } = 0.0;
    }

    public sealed class WaterPump
    {
        /// <summary> optional display name </summary>
        public string Name { get; set; } = "";
        /// <summary> capacity in m3 per hour, a flat limit (no pump curve) </summary>
        public double CapacityM3PerH { get; set; } = 800.0;
        /// <summary> pump on/off state </summary>
        public bool Enabled { get; set; } = true;
        /// <summary> -1 = pit sump pump; >= 0 = assigned to Wells[WellIndex] </summary>
        public int WellIndex { get; set; } = -1;
    }

    public sealed class WaterStorm
    {
        public int Day { get; set; }
        public double Mm { get; set; }
    }

    public sealed class PlanWater
    {
        public int HorizonDays { get; set; } = 365;
        public List<WaterWell> Wells { get; set; } = new List<WaterWell>();
        /// <summary> pumps at the sump of the pit: their capacities add up </summary>
        public List<WaterPump> Pumps { get; set; } = new List<WaterPump>();
        public List<WaterStorm> Storms { get; set; } = new List<WaterStorm>();

        // aquifer (one confined layer; assumed from the ranges of the public model report: kf 3e-6 .. 4e-3 m/s)
        public double KMps { get; set; } = 1e-4;
        public double ThicknessM { get; set; } = 100.0;
        public double Storativity { get; set; } = 1e-3;
        public double WaterTableDepthM { get; set; } = 10.0;

        public double RainMmPerYear { get; set; } = 650.0;
        public double PumpEfficiency { get; set; } = 0.65;
        /// <summary> pipe friction and riser losses added to the geodetic lift of the sump pumps (m) </summary>
        public double SumpLossM { get; set; } = 10.0;
        /// <summary> riser and column losses added to the lift of a well pump (m) </summary>
        public double WellLossM { get; set; } = 20.0;
        /// <summary> shares of the pumped water for ecological infiltration and for process or drinking water; the rest goes to the rivers </summary>
        public double EcoShare { get; set; } = 0.18;
        public double ProcessShare { get; set; } = 0.24;
        /// <summary> the drawdown that the permit line marks (the mining boundary is a 1 m drop) </summary>
        public double PermitLineM { get; set; } = 1.0;
        /// <summary> a cell of the final terrain counts as pit when this run excavated it (at least 1 m lower than at the start) or when it lies at least this far below the plateau reference level (an existing hole in the real terrain) </summary>
        public double PitMinDepthM { get; set; } = 40.0;
        public double ContourCellM { get; set; } = 50.0;

        /// <summary> throws <see cref="System.IO.InvalidDataException"/> when a value is out of range </summary>
        public void Validate()
        {
            Wells ??= new List<WaterWell>(); Pumps ??= new List<WaterPump>(); Storms ??= new List<WaterStorm>();
            void Range(string n, double v, double lo, double hi) { if (!(v >= lo && v <= hi)) throw new System.IO.InvalidDataException($"water.{n} must be {lo}..{hi}"); }
            if (Wells.Count > 100) throw new System.IO.InvalidDataException("water.wells: at most 100");
            if (Pumps.Count > 20) throw new System.IO.InvalidDataException("water.pumps: at most 20");
            if (Storms.Count > 50) throw new System.IO.InvalidDataException("water.storms: at most 50");
            foreach (var w in Wells) {
                if (w == null) throw new System.IO.InvalidDataException("water.wells: null entry");
                Range("wells.x", w.X, -1e7, 1e7); Range("wells.y", w.Y, -1e7, 1e7); Range("wells.qM3PerH", w.QM3PerH, 0, 20000); Range("wells.startDay", w.StartDay, -36500, 36500);
                Range("wells.depthM", w.DepthM, 1, 1000); Range("wells.screenTopM", w.ScreenTopM, 0, 1000); Range("wells.screenBottomM", w.ScreenBottomM, 0, 1000);
                if (w.ScreenTopM > w.ScreenBottomM || w.ScreenBottomM > w.DepthM)
                    throw new System.IO.InvalidDataException("water.wells: screenTop <= screenBottom <= depth");
            }
            foreach (var p in Pumps) {
                if (p == null) throw new System.IO.InvalidDataException("water.pumps: null entry");
                Range("pumps.capacityM3PerH", p.CapacityM3PerH, 0, 20000);
                if (p.WellIndex < -1 || p.WellIndex >= Wells.Count)
                    throw new System.IO.InvalidDataException($"water.pumps.wellIndex must be -1..{Wells.Count - 1}");
            }
            foreach (var s in Storms) { if (s == null) throw new System.IO.InvalidDataException("water.storms: null entry"); Range("storms.mm", s.Mm, 0, 500); }
            HorizonDays = Math.Clamp(HorizonDays, 1, 3650);
            Range("kMps", KMps, 1e-9, 1e-1); Range("thicknessM", ThicknessM, 1, 1000); Range("storativity", Storativity, 1e-6, 0.5); Range("waterTableDepthM", WaterTableDepthM, 0, 200);
            Range("rainMmPerYear", RainMmPerYear, 0, 5000); Range("pumpEfficiency", PumpEfficiency, 0.05, 1.0);
            Range("sumpLossM", SumpLossM, 0, 500); Range("wellLossM", WellLossM, 0, 500);
            Range("ecoShare", EcoShare, 0, 1); Range("processShare", ProcessShare, 0, 1);
            if (EcoShare + ProcessShare > 1.0 + 1e-12) throw new System.IO.InvalidDataException("water.ecoShare + water.processShare must be at most 1");
            Range("permitLineM", PermitLineM, 0.01, 100); Range("pitMinDepthM", PitMinDepthM, 1, 500); Range("contourCellM", ContourCellM, 5, 5000);
        }
    }

    public sealed class WaterMetrics
    {
        public int HorizonDays { get; set; }
        // pit geometry (end state of the excavation run, held constant over the horizon)
        public double PitFootprintM2 { get; set; }
        public double PitVoidM3 { get; set; }
        public double SumpFloorZ { get; set; }
        public double RimZ { get; set; }
        public double PitDepthBelowWaterTableM { get; set; }
        // balance of the pit
        public double RainInM3 { get; set; }
        public double SeepageInM3 { get; set; }
        public double SeepageWithoutWellsM3 { get; set; }
        public double SumpPumpedM3 { get; set; }
        public double OverflowM3 { get; set; }
        public double StandingWaterEndM3 { get; set; }
        public double StandingWaterPeakM3 { get; set; }
        public double WaterLevelEndZ { get; set; }
        public double PeakDepthOnFloorM { get; set; }
        public int DaysWithStandingWater { get; set; }
        public int DaysPumpsAtLimit { get; set; }
        public double SumpPumpCapacityM3PerDay { get; set; }
        // wells
        public double WellPumpedM3 { get; set; }
        public double DrawdownAtPitM { get; set; }
        public double MaxDrawdownM { get; set; }
        public double PermitAreaKm2 { get; set; }
        public double PermitMaxRadiusM { get; set; }
        // energy and use of the water
        public double SumpEnergyKWh { get; set; }
        public double WellEnergyKWh { get; set; }
        public double TotalEnergyKWh { get; set; }
        public double EnergyKWhPerM3 { get; set; }
        public double ToRiversM3 { get; set; }
        public double ToEcologicalInfiltrationM3 { get; set; }
        public double ToProcessM3 { get; set; }
        /// <summary> residual groundwater head behind the slope at the end over the pit depth (0..1): a coarse indicator for pore pressure, not a stability calculation </summary>
        public double SlopeRiskIndex { get; set; }
        public List<WellLiveMetrics> PerWell { get; set; } = new List<WellLiveMetrics>();
        public string Note { get; set; } = "";
    }

    public sealed class WellLiveMetrics
    {
        public int Index { get; set; }
        public string Name { get; set; } = "";
        public double EffectiveQM3PerH { get; set; }
        public double PumpedM3 { get; set; }
        public double EnergyKWh { get; set; }
        public double MeanHeadM { get; set; }
        public double DepthM { get; set; }
        public double ScreenTopM { get; set; }
        public double ScreenBottomM { get; set; }
    }

    public static class MineWater
    {
        const double Rho = 1000.0, G = 9.81, EulerGamma = 0.5772156649015329, WellRadiusM = 0.3;

        /// <summary> Theis well function W(u) = E1(u): series for u &lt;= 1, a continued fraction of fixed depth above (only + - * / and Log / Exp) </summary>
        public static double WellFunction(double u)
        {
            if (!(u > 0.0)) return double.PositiveInfinity;
            if (u > 700.0) return 0.0;
            if (u <= 1.0) {
                double sum = 0.0, term = 1.0;
                for (int k = 1; k <= 40; ++k) {
                    term *= u / k;                                  // u^k / k!
                    sum += ((k & 1) == 1 ? 1.0 : -1.0) * term / k;
                }
                return -EulerGamma - Math.Log(u) + sum;
            }
            double t = u + 2 * 60 + 1;
            for (int k = 60; k >= 1; --k) t = u + 2 * k - 1 - (double)k * k / t;
            return Math.Exp(-u) / t;
        }

        /// <summary> drawdown (m) at distance r from one well after t seconds of pumping at q m3/s: Q / (4 pi T) * W(r^2 S / (4 T t)) </summary>
        public static double Theis(double q, double r, double tSeconds, double transmissivity, double storativity)
        {
            if (tSeconds <= 0.0 || q <= 0.0) return 0.0;
            if (r < WellRadiusM) r = WellRadiusM;
            double u = r * r * storativity / (4.0 * transmissivity * tSeconds);
            return q / (4.0 * Math.PI * transmissivity) * WellFunction(u);
        }

        /// <summary>
        /// Effective pumping rate of well <paramref name="wellIndex"/> in m3/h (also drives <see cref="Drawdown"/> and well lift/energy):
        /// when one or more pumps are assigned to this well, caps the well demand <see cref="WaterWell.QM3PerH"/> by the sum of enabled assigned pump capacities
        /// (<c>min(QM3PerH, sum(enabled capacity))</c>, or <c>0</c> when all assigned pumps are disabled);
        /// otherwise falls back to <see cref="WaterWell.QM3PerH"/> for JSON compatibility.
        /// </summary>
        public static double EffectiveWellRateM3PerH(PlanWater w, int wellIndex)
        {
            if (w == null || wellIndex < 0 || wellIndex >= w.Wells.Count) return 0.0;
            bool hasAssigned = false;
            double sum = 0.0;
            foreach (var p in w.Pumps) {
                if (p.WellIndex == wellIndex) {
                    hasAssigned = true;
                    if (p.Enabled) sum += p.CapacityM3PerH;
                }
            }
            return hasAssigned ? Math.Min(w.Wells[wellIndex].QM3PerH, sum) : w.Wells[wellIndex].QM3PerH;
        }

        /// <summary> hydraulic energy in kWh: rho * g * head * volume / (efficiency * 3.6e6); returns 0 for non-positive or non-finite inputs </summary>
        public static double ComputeEnergyKWh(double volumeM3, double headM, double efficiency)
        {
            if (double.IsNaN(volumeM3) || double.IsInfinity(volumeM3) ||
                double.IsNaN(headM) || double.IsInfinity(headM) ||
                double.IsNaN(efficiency) || double.IsInfinity(efficiency) ||
                volumeM3 <= 0.0 || headM <= 0.0 || efficiency <= 0.0)
                return 0.0;
            return Rho * G * headM * volumeM3 / (efficiency * 3.6e6);
        }

        /// <summary> live evaluation against the current terrain state (no separate pre-excavation reference needed) </summary>
        public static WaterMetrics EvaluateLive(DgmTileStore terrain, PlanWater w, out List<float[]> contour)
            => Evaluate(terrain, terrain, w, out contour);

        /// <summary> drawdown at a point on a day: the wells superposed in list order, capped by the aquifer thickness </summary>
        public static double Drawdown(PlanWater w, double x, double y, double day, int skipWell = -1)
        {
            double T = w.KMps * w.ThicknessM, s = 0.0;
            for (int i = 0; i < w.Wells.Count; ++i) {
                if (i == skipWell) continue;
                var k = w.Wells[i];
                double qH = EffectiveWellRateM3PerH(w, i);
                double dx = x - k.X, dy = y - k.Y;
                s += Theis(qH / 3600.0, Math.Sqrt(dx * dx + dy * dy), (day - k.StartDay) * 86400.0, T, w.Storativity);
            }
            return Math.Min(s, w.ThicknessM);
        }

        sealed class Pit
        {
            public double CellArea, FootprintM2, VoidM3, FloorZ, RimZ, CentreX, CentreY, SurfaceZ;
            public double[] Z = new double[0], Prefix = new double[0];     // sorted heights of the pit cells and their running sums
            public double Volume(double level)
            {
                int lo = 0, hi = Z.Length;
                while (lo < hi) { int mid = (lo + hi) >> 1; if (Z[mid] < level) lo = mid + 1; else hi = mid; }
                return CellArea * (lo * level - (lo == 0 ? 0.0 : Prefix[lo - 1]));
            }
            public double Level(double volume)
            {
                if (volume <= 0.0) return FloorZ;
                double lo = FloorZ, hi = RimZ;
                if (Volume(hi) <= volume) return hi;
                for (int it = 0; it < 60; ++it) { double mid = 0.5 * (lo + hi); if (Volume(mid) < volume) lo = mid; else hi = mid; }
                return 0.5 * (lo + hi);
            }
        }

        /// <summary>
        /// The pit: the cells of a 25 m grid that this run excavated (at least 1 m below the start) or that lie at least <see cref="PlanWater.PitMinDepthM"/> below the plateau
        /// reference level <c>ZRef</c> (an existing hole). The ground surface and the rim of the pit are that reference level; heights are sorted for the hypsometric curve.
        /// </summary>
        static Pit FindPit(DgmTileStore before, DgmTileStore after, PlanWater w)
        {
            const double cell = 25.0, minDrop = 1.0;
            double zRef = before.ZRef;
            var p = new Pit { CellArea = cell * cell };
            var zs = new List<double>();
            double sx = 0, sy = 0;
            int nx = (int)(after.WidthMetres / cell), ny = (int)(after.HeightMetres / cell);
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    double x = (i + 0.5) * cell, y = (j + 0.5) * cell;
                    double z1 = after.SampleHeight(x, y);
                    if (!(before.SampleHeight(x, y) - z1 >= minDrop || z1 <= zRef - w.PitMinDepthM)) continue;
                    zs.Add(z1); sx += x; sy += y;
                }
            if (zs.Count == 0) return null;
            zs.Sort();
            p.Z = zs.ToArray();
            p.Prefix = new double[p.Z.Length];
            double acc = 0.0;
            for (int i = 0; i < p.Z.Length; ++i) { acc += p.Z[i]; p.Prefix[i] = acc; }
            p.FootprintM2 = p.Z.Length * p.CellArea;
            p.FloorZ = p.Z[0];
            p.SurfaceZ = zRef;
            p.RimZ = Math.Max(zRef, p.FloorZ + 1.0);
            p.CentreX = sx / p.Z.Length; p.CentreY = sy / p.Z.Length;
            p.VoidM3 = p.Volume(p.RimZ);
            return p;
        }

        sealed class Balance { public double Rain, Seep, Pumped, Overflow, EnergyKWh, Peak, EndV, EndLevel, PeakDepth, Head, Dd; public int DaysWater, DaysLimit; public double LastHeadRes; }

        static Balance RunPit(PlanWater w, Pit pit, bool useWells, double capDay)
        {
            var b = new Balance();
            double K = w.KMps, T = K * w.ThicknessM, rp = Math.Sqrt(pit.FootprintM2 / Math.PI);
            double zWater = pit.SurfaceZ - w.WaterTableDepthM, depth = Math.Max(0.0, zWater - pit.FloorZ);
            double rainDay = w.RainMmPerYear / 365.0 / 1000.0 * pit.FootprintM2, V = 0.0;
            for (int day = 1; day <= w.HorizonDays; ++day) {
                double rain = rainDay;
                foreach (var s in w.Storms) if (s.Day == day) rain += s.Mm / 1000.0 * pit.FootprintM2;
                double s0 = useWells ? Drawdown(w, pit.CentreX, pit.CentreY, day) : 0.0;
                double h = Math.Max(0.0, depth - s0);
                double seep = 0.0;
                if (h > 0.0) {
                    double R = Math.Max(3000.0 * h * Math.Sqrt(K), 1.5 * rp);       // Sichardt radius of influence
                    seep = 2.0 * Math.PI * T * h / Math.Log(R / rp) * 86400.0;      // Thiem
                }
                b.Rain += rain; b.Seep += seep; b.LastHeadRes = h; b.Dd = s0;
                V += rain + seep;
                double vCap = pit.Volume(pit.RimZ);
                if (V > vCap) { b.Overflow += V - vCap; V = vCap; }
                double level = pit.Level(V);
                double lift = Math.Max(0.0, pit.RimZ - level) + w.SumpLossM;
                double out_ = Math.Min(V, capDay);
                if (V > capDay && capDay >= 0.0) ++b.DaysLimit;
                b.EnergyKWh += Rho * G * lift * out_ / (w.PumpEfficiency * 3.6e6);
                b.Pumped += out_;
                V -= out_;
                if (V > 1e-9) ++b.DaysWater;
                if (V > b.Peak) b.Peak = V;
                double lv = pit.Level(V);
                if (lv - pit.FloorZ > b.PeakDepth) b.PeakDepth = lv - pit.FloorZ;
            }
            b.EndV = V; b.EndLevel = pit.Level(V);
            return b;
        }

        /// <summary> the whole water evaluation; <paramref name="contour"/> gets the permit line as segments (x0, y0, x1, y1) </summary>
        public static WaterMetrics Evaluate(DgmTileStore before, DgmTileStore after, PlanWater w, out List<float[]> contour)
        {
            w.Validate();
            contour = new List<float[]>();
            var m = new WaterMetrics { HorizonDays = w.HorizonDays };
            double T = w.KMps * w.ThicknessM;
            double endDay = w.HorizonDays;

            // wells: pumped volume and energy (the lift is the water table depth plus the drawdown at the well plus the riser losses)
            for (int i = 0; i < w.Wells.Count; ++i) {
                var k = w.Wells[i];
                double qH = EffectiveWellRateM3PerH(w, i);
                double wVol = 0.0, wEnergy = 0.0, headSum = 0.0;
                int activeDays = 0;
                for (int day = 1; day <= w.HorizonDays; ++day) {
                    if (day <= k.StartDay) continue;
                    double vol = qH * 24.0;
                    double sw = Math.Min(w.ThicknessM, Theis(qH / 3600.0, WellRadiusM, (day - k.StartDay) * 86400.0, T, w.Storativity) + Drawdown(w, k.X, k.Y, day, i));
                    double lift = w.WaterTableDepthM + sw + w.WellLossM;
                    double kwh = ComputeEnergyKWh(vol, lift, w.PumpEfficiency);
                    wVol += vol;
                    wEnergy += kwh;
                    headSum += lift;
                    ++activeDays;
                    m.WellPumpedM3 += vol;
                    m.WellEnergyKWh += kwh;
                }
                m.PerWell.Add(new WellLiveMetrics {
                    Index = i,
                    Name = string.IsNullOrWhiteSpace(k.Name) ? $"W{i + 1}" : k.Name,
                    EffectiveQM3PerH = qH,
                    PumpedM3 = wVol,
                    EnergyKWh = wEnergy,
                    MeanHeadM = activeDays > 0 ? headSum / activeDays : 0.0,
                    DepthM = k.DepthM,
                    ScreenTopM = k.ScreenTopM,
                    ScreenBottomM = k.ScreenBottomM
                });
            }

            var pit = FindPit(before, after, w);
            double capDay = 0.0;
            foreach (var p in w.Pumps) if (p.WellIndex < 0 && p.Enabled) capDay += p.CapacityM3PerH * 24.0;
            m.SumpPumpCapacityM3PerDay = capDay;
            if (pit != null) {
                m.PitFootprintM2 = pit.FootprintM2; m.PitVoidM3 = pit.VoidM3; m.SumpFloorZ = pit.FloorZ; m.RimZ = pit.RimZ;
                m.PitDepthBelowWaterTableM = Math.Max(0.0, pit.SurfaceZ - w.WaterTableDepthM - pit.FloorZ);
                var with = RunPit(w, pit, true, capDay);
                var without = RunPit(w, pit, false, capDay);
                m.RainInM3 = with.Rain; m.SeepageInM3 = with.Seep; m.SeepageWithoutWellsM3 = without.Seep;
                m.SumpPumpedM3 = with.Pumped; m.SumpEnergyKWh = with.EnergyKWh; m.OverflowM3 = with.Overflow;
                m.StandingWaterEndM3 = with.EndV; m.StandingWaterPeakM3 = with.Peak; m.WaterLevelEndZ = with.EndLevel;
                m.PeakDepthOnFloorM = with.PeakDepth; m.DaysWithStandingWater = with.DaysWater; m.DaysPumpsAtLimit = with.DaysLimit;
                m.DrawdownAtPitM = with.Dd;
                m.SlopeRiskIndex = m.PitDepthBelowWaterTableM > 0.0 ? Math.Min(1.0, with.LastHeadRes / m.PitDepthBelowWaterTableM) : 0.0;
            } else {
                m.Note = "no pit in the end state: the water balance of the pit is empty";
            }

            double pumped = m.WellPumpedM3 + m.SumpPumpedM3;
            m.TotalEnergyKWh = m.WellEnergyKWh + m.SumpEnergyKWh;
            m.EnergyKWhPerM3 = pumped > 0.0 ? m.TotalEnergyKWh / pumped : 0.0;
            m.ToEcologicalInfiltrationM3 = pumped * w.EcoShare;
            m.ToProcessM3 = pumped * w.ProcessShare;
            m.ToRiversM3 = pumped - m.ToEcologicalInfiltrationM3 - m.ToProcessM3;

            DrawdownMap(before, after, w, endDay, m, contour);
            return m;
        }

        /// <summary> drawdown on a grid over the terrain on the last day: maximum, the area and the farthest reach of the permit line, and the line itself (marching squares) </summary>
        static void DrawdownMap(DgmTileStore before, DgmTileStore after, PlanWater w, double day, WaterMetrics m, List<float[]> contour)
        {
            if (w.Wells.Count == 0) return;
            double W = after.WidthMetres, H = after.HeightMetres;
            double cell = Math.Max(w.ContourCellM, Math.Max(W, H) / 300.0);
            int nx = (int)Math.Ceiling(W / cell) + 1, ny = (int)Math.Ceiling(H / cell) + 1;
            var s = new double[nx * ny];
            double level = w.PermitLineM;
            long inside = 0; double maxR2 = 0.0;
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    double x = i * cell, y = j * cell, v = Drawdown(w, x, y, day);
                    s[j * nx + i] = v;
                    if (v > m.MaxDrawdownM) m.MaxDrawdownM = v;
                    if (v >= level) {
                        ++inside;
                        double best = double.MaxValue;
                        foreach (var k in w.Wells) { double dx = x - k.X, dy = y - k.Y, d2 = dx * dx + dy * dy; if (d2 < best) best = d2; }
                        if (best > maxR2) maxR2 = best;
                    }
                }
            m.PermitAreaKm2 = inside * cell * cell / 1e6;
            m.PermitMaxRadiusM = Math.Sqrt(maxR2);
            for (int j = 0; j + 1 < ny; ++j)
                for (int i = 0; i + 1 < nx; ++i) {
                    double a = s[j * nx + i], b = s[j * nx + i + 1], c = s[(j + 1) * nx + i + 1], d = s[(j + 1) * nx + i];
                    var pts = new List<(double x, double y)>(4);
                    double x0 = i * cell, y0 = j * cell;
                    void Edge(double va, double vb, double ax, double ay, double bx, double by)
                    {
                        if ((va >= level) == (vb >= level)) return;
                        double t = (level - va) / (vb - va);
                        pts.Add((ax + (bx - ax) * t, ay + (by - ay) * t));
                    }
                    Edge(a, b, x0, y0, x0 + cell, y0);                 // bottom
                    Edge(b, c, x0 + cell, y0, x0 + cell, y0 + cell);   // right
                    Edge(d, c, x0, y0 + cell, x0 + cell, y0 + cell);   // top
                    Edge(a, d, x0, y0, x0, y0 + cell);                 // left
                    if (pts.Count == 2) contour.Add(new[] { (float)pts[0].x, (float)pts[0].y, (float)pts[1].x, (float)pts[1].y });
                    else if (pts.Count == 4) {                         // saddle: join by the mean value of the cell
                        bool centreIn = (a + b + c + d) * 0.25 >= level;
                        if (centreIn == (a >= level)) {                // a and c are joined through the centre: the lines cut off b and d
                            contour.Add(new[] { (float)pts[0].x, (float)pts[0].y, (float)pts[1].x, (float)pts[1].y });
                            contour.Add(new[] { (float)pts[2].x, (float)pts[2].y, (float)pts[3].x, (float)pts[3].y });
                        } else {                                       // b and d are joined: the lines cut off a and c
                            contour.Add(new[] { (float)pts[0].x, (float)pts[0].y, (float)pts[3].x, (float)pts[3].y });
                            contour.Add(new[] { (float)pts[1].x, (float)pts[1].y, (float)pts[2].x, (float)pts[2].y });
                        }
                    }
                }
        }
    }

    public class DarcyOptions
    {
        public double KSandMps { get; set; } = 2e-4;
        public double KClayMps { get; set; } = 1e-7;
        public double KCoalMps { get; set; } = 5e-6;
        public double KTopsoilMps { get; set; } = 1e-5;
        public double? FarFieldHeadZOverride { get; set; }
        public int MaxSeepageIterations { get; set; } = 12;
        public double SeepageHeadTolM { get; set; } = 0.05;
        public int TargetTets { get; set; } = 2200;
        public int DomainGridN { get; set; } = 20;
    }

    public sealed class DarcyResult
    {
        public TetMesh3 Mesh { get; set; }
        public double[] HeadM { get; set; } = Array.Empty<double>();
        public double[] DrawdownM { get; set; } = Array.Empty<double>();
        public double[] NodalFluxM3PerS { get; set; } = Array.Empty<double>();
        public bool[] ActiveSeepage { get; set; } = Array.Empty<bool>();
        public double FarFieldHeadZ { get; set; }
        public double PitWaterLevelZ { get; set; }
        public double MinPitFloorZ { get; set; }
        public double MaxDrawdownM { get; set; }
        public double TotalSeepageM3PerDay { get; set; }
        public double TotalWellSinkM3PerDay { get; set; }
        public int SeepageIterations { get; set; }
        public int ActiveSeepageCount { get; set; }
        public bool Converged { get; set; }
        public double TetMs { get; set; }
        public int DegenerateTetCount { get; set; }
        public bool FactorizationFailed { get; set; }
        public bool Ok { get; set; }
        public string Error { get; set; }
        public bool Certified => false;
        public bool Synthetic => true;
        public string Disclaimer => "NON-CERTIFIED / synthetic demo estimate only; not for geotechnical or hydrogeological design.";
        public double SolveMs { get; set; }
        public double MinDihedralDeg { get; set; } = 180.0;
        public double MaxDihedralDeg { get; set; }
        public SubsurfaceMesh WaterTableSurface { get; set; } = new SubsurfaceMesh();
        public SubsurfaceMesh DrawdownMapSurface { get; set; } = new SubsurfaceMesh();
        /// <summary>Optional exact 3D head sampler (x, y, z) -> headZ for multi-storey stratified Darcy fields.</summary>
        public Func<double, double, double, double> CustomHeadSampler3D { get; set; }
        public List<string> Diagnostics { get; } = new List<string>();
    }

    public sealed class DarcyTransientOptions : DarcyOptions
    {
        public double TotalDays { get; set; } = 365.0;
        public int TimeSteps { get; set; } = 12;
        public double SpecificStoragePerM { get; set; } = 1e-4;
        public double RechargeMmPerYear { get; set; } = 180.0;
        public double EvaporationMmPerYear { get; set; } = 450.0;
        /// <summary>Enables a synthetic Erftsprung-style low-K fault barrier in the demo hydraulic model.</summary>
        public bool UseFaultBarrier { get; set; } = true;
        public double FaultBarrierKMps { get; set; } = 1e-8;
        public bool UsePumpCurve { get; set; } = true;
        public double PumpShutoffHeadM { get; set; } = 250.0;
    }

    public sealed class DarcyTransientStep
    {
        public double Day { get; set; }
        public double PitWaterLevelZ { get; set; }
        public double TotalSeepageM3PerDay { get; set; }
        public double TotalWellSinkM3PerDay { get; set; }
        public double MaxDrawdownM { get; set; }
        public int ActiveSeepageCount { get; set; }
    }

    public sealed class DarcyTransientResult
    {
        public TetMesh3 Mesh { get; set; }
        public List<DarcyTransientStep> Steps { get; } = new List<DarcyTransientStep>();
        public double[] FinalHeadM { get; set; } = Array.Empty<double>();
        public double[] FinalDrawdownM { get; set; } = Array.Empty<double>();
        public double FinalPitWaterLevelZ { get; set; }
        public double MinPitFloorZ { get; set; }
        public double FarFieldHeadZ { get; set; }
        public double MaxDrawdownM { get; set; }
        public double TotalWellSinkM3PerDay { get; set; }
        public bool Converged { get; set; }
        public double TetMs { get; set; }
        public double SolveMs { get; set; }
        public int DegenerateTetCount { get; set; }
        public bool FactorizationFailed { get; set; }
        public bool Ok { get; set; }
        public string Error { get; set; }
        public bool Certified => false;
        public bool Synthetic => true;
        public string Disclaimer => "NON-CERTIFIED / synthetic demo estimate only; not for geotechnical or hydrogeological design.";
        public double MinDihedralDeg { get; set; } = 180.0;
        public double MaxDihedralDeg { get; set; }
        public SubsurfaceMesh WaterTableSurface { get; set; } = new SubsurfaceMesh();
        public SubsurfaceMesh DrawdownMapSurface { get; set; } = new SubsurfaceMesh();
        /// <summary>Optional exact 3D head sampler (x, y, z) -> headZ for multi-storey stratified Darcy fields.</summary>
        public Func<double, double, double, double> CustomHeadSampler3D { get; set; }
        public List<string> Diagnostics { get; } = new List<string>();
    }

    public static class DarcyGroundwater
    {
        public static double PermeabilityForClass(int cls, DarcyOptions opts) => cls switch {
            0 => opts.KTopsoilMps,
            1 => opts.KSandMps,
            2 => opts.KClayMps,
            3 => opts.KCoalMps,
            _ => opts.KSandMps
        };

        public static double PumpCurveRateM3PerH(double nominalRateM3PerH, double liftM, double shutoffHeadM)
        {
            if (nominalRateM3PerH <= 0.0) return 0.0;
            if (shutoffHeadM <= 0.0 || liftM <= 0.0) return nominalRateM3PerH;
            double ratio = Math.Clamp(liftM / shutoffHeadM, 0.0, 1.0);
            return nominalRateM3PerH * Math.Max(0.0, 1.0 - ratio * ratio);
        }

        internal static Dictionary<int, double>[] AssembleDarcyMatrix(
            TetMesh3 mesh, IReadOnlyList<double> tetK, double specificStoragePerM, out double[] lumpedStorage)
        {
            return AssembleDarcyMatrix(mesh, tetK, specificStoragePerM, out lumpedStorage, out _, null);
        }

        internal static Dictionary<int, double>[] AssembleDarcyMatrix(
            TetMesh3 mesh, IReadOnlyList<double> tetK, double specificStoragePerM,
            out double[] lumpedStorage, out int degenerateTetCount, List<string> diagnostics = null)
        {
            int n = mesh.Vertices.Count;
            lumpedStorage = new double[n];
            degenerateTetCount = 0;
            var rows = new Dictionary<int, double>[n];
            for (int i = 0; i < n; ++i) rows[i] = new Dictionary<int, double>();
            void Accum(int r, int c, double v)
            {
                if (r < c) { int t = r; r = c; c = t; }
                rows[r][c] = rows[r].TryGetValue(c, out double cur) ? cur + v : v;
            }

            var opp = new (int i, int j, int k)[] { (1, 2, 3), (0, 2, 3), (0, 1, 3), (0, 1, 2) };
            var grad = new Vector3d[4];
            var pts = new Vector3d[4];
            int idx = 0;
            foreach (Index4i tet in mesh.Tets) {
                double kElem = idx < tetK.Count ? tetK[idx] : 1e-4;
                ++idx;
                pts[0] = mesh.Vertices[tet.a]; pts[1] = mesh.Vertices[tet.b]; pts[2] = mesh.Vertices[tet.c]; pts[3] = mesh.Vertices[tet.d];
                double maxEdge = 0.0;
                for (int a = 0; a < 4; ++a)
                    for (int b = a + 1; b < 4; ++b)
                        maxEdge = Math.Max(maxEdge, pts[a].Distance(pts[b]));
                double edgeScale3 = maxEdge * maxEdge * maxEdge;
                double vol = Math.Abs((pts[1] - pts[0]).Cross(pts[2] - pts[0]).Dot(pts[3] - pts[0]) / 6.0);
                if (edgeScale3 <= 0.0 || vol <= 1e-12 * edgeScale3) {
                    degenerateTetCount++;
                    continue;
                }

                if (specificStoragePerM > 0.0) {
                    double mNode = 0.25 * specificStoragePerM * vol;
                    lumpedStorage[tet.a] += mNode; lumpedStorage[tet.b] += mNode;
                    lumpedStorage[tet.c] += mNode; lumpedStorage[tet.d] += mNode;
                }
                if (!(kElem > 0.0)) continue;

                bool okTet = true;
                for (int a = 0; a < 4; ++a) {
                    var (i, j, k) = opp[a];
                    Vector3d c0 = (pts[j] - pts[i]).Cross(pts[k] - pts[i]);
                    double denom = c0.Dot(pts[a] - pts[i]);
                    if (Math.Abs(denom) <= 1e-12 * edgeScale3) { okTet = false; break; }
                    grad[a] = c0 / denom;
                }
                if (!okTet) {
                    degenerateTetCount++;
                    continue;
                }

                int[] nIds = { tet.a, tet.b, tet.c, tet.d };
                for (int a = 0; a < 4; ++a)
                    for (int b = a; b < 4; ++b)
                        Accum(nIds[a], nIds[b], kElem * vol * grad[a].Dot(grad[b]));
            }
            if (degenerateTetCount > 0)
                diagnostics?.Add($"Skipped {degenerateTetCount} degenerate tet(s) during Darcy assembly.");
            return rows;
        }

        internal static double[] SolveDarcyStep(
            int n,
            Dictionary<int, double>[] rows,
            bool[] fixedMask,
            double[] fixedVal,
            IReadOnlyList<double> nodalSourceM3PerS,
            double[] mOverDt,
            double[] hPrev,
            IReadOnlyList<int> seepList,
            double[] seepZ,
            bool[] activeSeepage,
            int maxSeepageIter,
            double seepageTolM,
            out double[] nodalFluxM3PerS,
            out int iterations,
            out bool converged,
            List<string> diagnostics = null)
        {
            nodalFluxM3PerS = new double[n];
            iterations = 0;
            converged = false;
            double[] h = new double[n];
            var freeIdx = new int[n];
            int maxIter = Math.Max(1, seepList.Count == 0 ? 1 : maxSeepageIter);

            for (int iter = 0; iter < maxIter; ++iter) {
                iterations = iter + 1;
                int freeCount = 0;
                for (int i = 0; i < n; ++i) {
                    bool pin = fixedMask[i] || activeSeepage[i];
                    freeIdx[i] = pin ? -1 : freeCount++;
                }

                if (freeCount == 0) {
                    for (int i = 0; i < n; ++i) h[i] = fixedMask[i] ? fixedVal[i] : seepZ[i];
                    converged = true;
                    break;
                }

                var chol = new SparseCholesky(freeCount);
                var rhs = new double[freeCount];
                for (int r = 0; r < n; ++r) {
                    double src = nodalSourceM3PerS != null && r < nodalSourceM3PerS.Count ? nodalSourceM3PerS[r] : 0.0;
                    double mdt = mOverDt != null ? mOverDt[r] : 0.0;
                    if (freeIdx[r] >= 0) {
                        rhs[freeIdx[r]] += src + (hPrev != null ? mdt * hPrev[r] : 0.0);
                        if (mdt > 0.0) chol.Add(freeIdx[r], freeIdx[r], mdt);
                    }
                    double rPin = fixedMask[r] ? fixedVal[r] : seepZ[r];

                    foreach (var kv in rows[r]) {
                        int c = kv.Key;
                        double v = kv.Value;
                        bool rFree = freeIdx[r] >= 0, cFree = freeIdx[c] >= 0;
                        if (rFree && cFree) {
                            chol.Add(freeIdx[r], freeIdx[c], v);
                        } else if (rFree && !cFree) {
                            double cPin = fixedMask[c] ? fixedVal[c] : seepZ[c];
                            rhs[freeIdx[r]] -= v * cPin;
                        } else if (!rFree && cFree && c != r) {
                            rhs[freeIdx[c]] -= v * rPin;
                        }
                    }
                }

                if (!chol.Factorize()) {
                    diagnostics?.Add($"SparseCholesky.Factorize failed on {freeCount} free DOFs: {chol.Error}");
                    converged = false;
                    return null;
                }

                var xFree = new double[freeCount];
                chol.Solve(rhs, xFree);
                for (int i = 0; i < n; ++i)
                    h[i] = freeIdx[i] >= 0 ? xFree[freeIdx[i]] : (fixedMask[i] ? fixedVal[i] : seepZ[i]);

                // Compute global nodal reaction vector q = K*h + (M/dt)*(h - hPrev) - source (positive = net inflow INTO domain)
                Array.Clear(nodalFluxM3PerS, 0, n);
                for (int r = 0; r < n; ++r) {
                    foreach (var kv in rows[r]) {
                        int c = kv.Key;
                        double v = kv.Value;
                        nodalFluxM3PerS[r] += v * h[c];
                        if (c != r) nodalFluxM3PerS[c] += v * h[r];
                    }
                    double mdt = mOverDt != null && hPrev != null ? mOverDt[r] : 0.0;
                    double src = nodalSourceM3PerS != null && r < nodalSourceM3PerS.Count ? nodalSourceM3PerS[r] : 0.0;
                    nodalFluxM3PerS[r] += mdt * (h[r] - (hPrev != null ? hPrev[r] : 0.0)) - src;
                }

                if (seepList.Count == 0) {
                    converged = true;
                    break;
                }

                bool changed = false;
                foreach (int vid in seepList) {
                    if (activeSeepage[vid]) {
                        if (nodalFluxM3PerS[vid] > 1e-11) {
                            activeSeepage[vid] = false;
                            changed = true;
                        }
                    } else if (h[vid] > seepZ[vid] + seepageTolM) {
                        activeSeepage[vid] = true;
                        changed = true;
                    }
                }
                if (!changed) {
                    converged = true;
                    break;
                }
            }
            return h;
        }

        /// <summary>
        /// Evaluates steady-state 3D Darcy flow (-div(K grad h) = q_source) using P1 linear tetrahedral finite elements,
        /// g3.SparseCholesky (Boost-1.0 sparse direct Cholesky), and an active-set seepage-face loop (h &lt;= z_surf, outflow &lt;= 0).
        /// </summary>
        public static double[] SolveSteadyDarcy(
            TetMesh3 mesh,
            IReadOnlyList<double> tetK,
            IReadOnlyList<int> dirichletNodes,
            IReadOnlyList<double> dirichletHead,
            IReadOnlyList<double> nodalSourceM3PerS,
            IReadOnlyList<int> seepageNodes,
            IReadOnlyList<double> seepageElevZ,
            int maxSeepageIter,
            double seepageTolM,
            out double[] nodalFluxM3PerS,
            out bool[] activeSeepage,
            out int iterations,
            out bool converged,
            List<string> diagnostics = null)
        {
            return SolveSteadyDarcy(
                mesh, tetK, dirichletNodes, dirichletHead, nodalSourceM3PerS,
                seepageNodes, seepageElevZ, maxSeepageIter, seepageTolM,
                out nodalFluxM3PerS, out activeSeepage, out iterations, out converged,
                out _, diagnostics);
        }

        public static double[] SolveSteadyDarcy(
            TetMesh3 mesh,
            IReadOnlyList<double> tetK,
            IReadOnlyList<int> dirichletNodes,
            IReadOnlyList<double> dirichletHead,
            IReadOnlyList<double> nodalSourceM3PerS,
            IReadOnlyList<int> seepageNodes,
            IReadOnlyList<double> seepageElevZ,
            int maxSeepageIter,
            double seepageTolM,
            out double[] nodalFluxM3PerS,
            out bool[] activeSeepage,
            out int iterations,
            out bool converged,
            out int degenerateTetCount,
            List<string> diagnostics = null)
        {
            int n = mesh.Vertices.Count;
            activeSeepage = new bool[n];
            var fixedMask = new bool[n];
            var fixedVal = new double[n];
            double maxDirHead = double.NegativeInfinity;
            if (dirichletNodes != null && dirichletHead != null) {
                for (int i = 0; i < dirichletNodes.Count; ++i) {
                    int vid = dirichletNodes[i];
                    if (vid < 0 || vid >= n) continue;
                    fixedMask[vid] = true;
                    fixedVal[vid] = dirichletHead[i];
                    if (dirichletHead[i] > maxDirHead) maxDirHead = dirichletHead[i];
                }
            }
            if (!double.IsFinite(maxDirHead)) maxDirHead = 0.0;

            var rows = AssembleDarcyMatrix(mesh, tetK, 0.0, out _, out degenerateTetCount, diagnostics);

            var seepZ = new double[n];
            var seepList = new List<int>();
            if (seepageNodes != null && seepageElevZ != null) {
                for (int i = 0; i < seepageNodes.Count; ++i) {
                    int vid = seepageNodes[i];
                    if (vid < 0 || vid >= n || fixedMask[vid]) continue;
                    seepZ[vid] = seepageElevZ[i];
                    seepList.Add(vid);
                    activeSeepage[vid] = seepageElevZ[i] < maxDirHead;
                }
            }

            return SolveDarcyStep(n, rows, fixedMask, fixedVal, nodalSourceM3PerS, null, null,
                seepList, seepZ, activeSeepage, maxSeepageIter, seepageTolM,
                out nodalFluxM3PerS, out iterations, out converged, diagnostics);
        }

        /// <summary>
        /// Solves transient 3D Darcy groundwater flow (Ss * dh/dt - div(K grad h) = q_source) via backward Euler
        /// with lumped nodal storage M_i and g3.SparseCholesky over <paramref name="timeSteps"/> steps of <paramref name="dtSeconds"/>.
        /// </summary>
        public static double[][] SolveTransientDarcy(
            TetMesh3 mesh,
            IReadOnlyList<double> tetK,
            double specificStoragePerM,
            IReadOnlyList<double> initialHeadM,
            IReadOnlyList<int> dirichletNodes,
            IReadOnlyList<double> dirichletHead,
            Func<int, double[]> sourceAtStepFn,
            IReadOnlyList<int> seepageNodes,
            IReadOnlyList<double> seepageElevZ,
            double dtSeconds,
            int timeSteps,
            int maxSeepageIter,
            double seepageTolM,
            out double[][] stepFluxM3PerS,
            out bool[][] stepActiveSeepage,
            out bool converged,
            List<string> diagnostics = null)
        {
            return SolveTransientDarcy(
                mesh, tetK, specificStoragePerM, initialHeadM, dirichletNodes, dirichletHead,
                sourceAtStepFn, seepageNodes, seepageElevZ, dtSeconds, timeSteps,
                maxSeepageIter, seepageTolM,
                out stepFluxM3PerS, out stepActiveSeepage, out converged, out _, diagnostics);
        }

        public static double[][] SolveTransientDarcy(
            TetMesh3 mesh,
            IReadOnlyList<double> tetK,
            double specificStoragePerM,
            IReadOnlyList<double> initialHeadM,
            IReadOnlyList<int> dirichletNodes,
            IReadOnlyList<double> dirichletHead,
            Func<int, double[]> sourceAtStepFn,
            IReadOnlyList<int> seepageNodes,
            IReadOnlyList<double> seepageElevZ,
            double dtSeconds,
            int timeSteps,
            int maxSeepageIter,
            double seepageTolM,
            out double[][] stepFluxM3PerS,
            out bool[][] stepActiveSeepage,
            out bool converged,
            out int degenerateTetCount,
            List<string> diagnostics = null)
        {
            int n = mesh.Vertices.Count;
            int steps = Math.Max(1, timeSteps);
            double dt = Math.Max(1.0, dtSeconds);
            var rows = AssembleDarcyMatrix(mesh, tetK, Math.Max(1e-12, specificStoragePerM), out double[] storage, out degenerateTetCount, diagnostics);
            var mOverDt = new double[n];
            for (int i = 0; i < n; ++i) mOverDt[i] = storage[i] / dt;

            var fixedMask = new bool[n];
            var fixedVal = new double[n];
            double maxDirHead = double.NegativeInfinity;
            if (dirichletNodes != null && dirichletHead != null) {
                for (int i = 0; i < dirichletNodes.Count; ++i) {
                    int vid = dirichletNodes[i];
                    if (vid < 0 || vid >= n) continue;
                    fixedMask[vid] = true;
                    fixedVal[vid] = dirichletHead[i];
                    if (dirichletHead[i] > maxDirHead) maxDirHead = dirichletHead[i];
                }
            }
            if (!double.IsFinite(maxDirHead)) maxDirHead = 0.0;

            var seepZ = new double[n];
            var seepList = new List<int>();
            var activeSeep = new bool[n];
            if (seepageNodes != null && seepageElevZ != null) {
                for (int i = 0; i < seepageNodes.Count; ++i) {
                    int vid = seepageNodes[i];
                    if (vid < 0 || vid >= n || fixedMask[vid]) continue;
                    seepZ[vid] = seepageElevZ[i];
                    seepList.Add(vid);
                    activeSeep[vid] = seepageElevZ[i] < maxDirHead;
                }
            }

            var hPrev = new double[n];
            for (int i = 0; i < n; ++i) hPrev[i] = initialHeadM != null && i < initialHeadM.Count ? initialHeadM[i] : maxDirHead;

            var headHistory = new double[steps][];
            stepFluxM3PerS = new double[steps][];
            stepActiveSeepage = new bool[steps][];
            converged = true;

            for (int step = 0; step < steps; ++step) {
                double[] src = sourceAtStepFn != null ? sourceAtStepFn(step) : null;
                double[] hNext = SolveDarcyStep(n, rows, fixedMask, fixedVal, src, mOverDt, hPrev,
                    seepList, seepZ, activeSeep, maxSeepageIter, seepageTolM,
                    out double[] flux, out _, out bool stepConv, diagnostics);
                if (hNext == null) {
                    converged = false;
                    return null;
                }
                converged &= stepConv;
                headHistory[step] = hNext;
                stepFluxM3PerS[step] = flux;
                stepActiveSeepage[step] = (bool[])activeSeep.Clone();
                hPrev = hNext;
            }
            return headHistory;
        }

        static DMesh3 BuildAquiferPrism(DgmTileStore store, double zBot, int gridN, out double minPitFloorZ)
        {
            double w = store.WidthMetres, h = store.HeightMetres;
            int n = Math.Max(4, gridN);
            double cellSpan = Math.Max(w, h) / n;
            minPitFloorZ = double.PositiveInfinity;

            double SampleTop(double x, double y)
            {
                double z = store.SampleHeight(x, y);
                double r = cellSpan * 0.35;
                if (r > 5.0) {
                    z = Math.Min(z, store.SampleHeight(Math.Clamp(x - r, 0, w - 1), y));
                    z = Math.Min(z, store.SampleHeight(Math.Clamp(x + r, 0, w - 1), y));
                    z = Math.Min(z, store.SampleHeight(x, Math.Clamp(y - r, 0, h - 1)));
                    z = Math.Min(z, store.SampleHeight(x, Math.Clamp(y + r, 0, h - 1)));
                }
                return Math.Max(zBot + 5.0, z);
            }

            var mesh = new DMesh3();
            var top = new int[n + 1, n + 1];
            var bot = new int[n + 1, n + 1];
            for (int j = 0; j <= n; ++j) {
                double y = h * j / n;
                for (int i = 0; i <= n; ++i) {
                    double x = w * i / n;
                    double zt = SampleTop(x, y);
                    if (zt < minPitFloorZ) minPitFloorZ = zt;
                    top[i, j] = mesh.AppendVertex(new Vector3d(x, y, zt));
                    bot[i, j] = mesh.AppendVertex(new Vector3d(x, y, zBot));
                }
            }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    mesh.AppendTriangle(top[i, j], top[i + 1, j], top[i + 1, j + 1]);
                    mesh.AppendTriangle(top[i, j], top[i + 1, j + 1], top[i, j + 1]);
                    mesh.AppendTriangle(bot[i, j], bot[i + 1, j + 1], bot[i + 1, j]);
                    mesh.AppendTriangle(bot[i, j], bot[i, j + 1], bot[i + 1, j + 1]);
                }
            for (int i = 0; i < n; ++i) {
                mesh.AppendTriangle(top[i, 0], bot[i, 0], bot[i + 1, 0]);
                mesh.AppendTriangle(top[i, 0], bot[i + 1, 0], top[i + 1, 0]);
                mesh.AppendTriangle(top[i, n], top[i + 1, n], bot[i + 1, n]);
                mesh.AppendTriangle(top[i, n], bot[i + 1, n], bot[i, n]);
            }
            for (int j = 0; j < n; ++j) {
                mesh.AppendTriangle(top[0, j], top[0, j + 1], bot[0, j + 1]);
                mesh.AppendTriangle(top[0, j], bot[0, j + 1], bot[0, j]);
                mesh.AppendTriangle(top[n, j], bot[n, j], bot[n, j + 1]);
                mesh.AppendTriangle(top[n, j], bot[n, j + 1], top[n, j + 1]);
            }
            return mesh;
        }

        public static DarcyResult SolveDarcyForTerrain(DgmTileStore store, PlanWater water, DarcyOptions opts = null)
        {
            var res = new DarcyResult();
            if (store == null || store.Tiles == null) {
                res.Diagnostics.Add("No terrain loaded.");
                return res;
            }
            opts ??= new DarcyOptions();
            water ??= new PlanWater();
            water.Validate();

            double zBot = store.ZRef - 480.0;
            DMesh3 solid = BuildAquiferPrism(store, zBot, opts.DomainGridN, out double minPitFloorZ);
            res.MinPitFloorZ = minPitFloorZ;

            double w = store.WidthMetres, hSpan = store.HeightMetres;
            double thick = Math.Max(50.0, store.ZRef + 100.0 - zBot);
            double span = Math.Max(w, hSpan);
            double zScale = span / thick > 20.0 ? Math.Clamp(span / (thick * 12.0), 1.0, 18.0) : 1.0;

            DMesh3 wrapIn = zScale > 1.0 ? new DMesh3(solid) : solid;
            if (zScale > 1.0) {
                foreach (int vid in wrapIn.VertexIndices()) {
                    Vector3d v = wrapIn.GetVertex(vid);
                    wrapIn.SetVertex(vid, new Vector3d(v.x, v.y, v.z * zScale));
                }
            }

            var swTet = Stopwatch.StartNew();
            var tetGen = new MeshTetrahedralization(wrapIn) {
                RelativeAlpha = 26.0,
                RelativeOffset = 450.0,
                TargetTetCount = opts.TargetTets
            };
            bool tetOk = tetGen.Compute();
            swTet.Stop();
            res.TetMs = swTet.Elapsed.TotalMilliseconds;

            // (a slab scaled in z at a fixed tet count: used as it is, the volume error is named)
            bool follows = tetGen.Status != MeshTetrahedralization.TetStatus.InputNotFollowed;
            if (!follows) res.Diagnostics.Add(tetGen.Error);
            if ((!tetOk && follows) || tetGen.Result == null || tetGen.Result.Tets.Count == 0) {
                res.Diagnostics.Add($"MeshTetrahedralization failed ({tetGen.Status}: {tetGen.Error}) on {solid.TriangleCount} tris.");
                return res;
            }

            TetMesh3 mesh = tetGen.Result;
            if (zScale > 1.0) {
                for (int i = 0; i < mesh.Vertices.Count; ++i) {
                    Vector3d v = mesh.Vertices[i];
                    mesh.Vertices[i] = new Vector3d(v.x, v.y, v.z / zScale);
                }
                res.Diagnostics.Add($"Aquifer domain scaled Z by {zScale:F1}x for thin-slab tet wrap ({solid.TriangleCount} tris -> {mesh.Tets.Count} tets).");
            }

            string invalid = TetMeshQuality.NotValidReason(mesh);
            if (invalid != null) res.Diagnostics.Add($"TetMeshQuality: {invalid}");
            foreach (Index4i tet in mesh.Tets) {
                TetMeshQuality.Measure(mesh.Vertices[tet.a], mesh.Vertices[tet.b], mesh.Vertices[tet.c], mesh.Vertices[tet.d],
                    out _, out double mind, out double maxd);
                if (mind < res.MinDihedralDeg) res.MinDihedralDeg = mind;
                if (maxd > res.MaxDihedralDeg) res.MaxDihedralDeg = maxd;
            }
            if (res.MinDihedralDeg < 5.0 || res.MaxDihedralDeg > 170.0)
                res.Diagnostics.Add($"Tet dihedral range {res.MinDihedralDeg:F2}°..{res.MaxDihedralDeg:F2}° on {mesh.Tets.Count} tets.");
            res.Mesh = mesh;

            // Layered permeability k per tet from DgmTileStore.LayerTable
            int nv = mesh.Vertices.Count;
            var tetK = new double[mesh.Tets.Count];
            for (int c = 0; c < mesh.Tets.Count; ++c) {
                Index4i t = mesh.Tets[c];
                Vector3d cent = 0.25 * (mesh.Vertices[t.a] + mesh.Vertices[t.b] + mesh.Vertices[t.c] + mesh.Vertices[t.d]);
                int cls = store.LayerClassAt(cent.x, cent.y, cent.z);
                tetK[c] = PermeabilityForClass(cls, opts);
            }

            // Boundary classification: outer rim Dirichlet, interior pit surface seepage face
            double x0 = double.MaxValue, x1 = double.MinValue, y0 = double.MaxValue, y1 = double.MinValue;
            foreach (var v in mesh.Vertices) {
                if (v.x < x0) x0 = v.x; if (v.x > x1) x1 = v.x;
                if (v.y < y0) y0 = v.y; if (v.y > y1) y1 = v.y;
            }
            double rimTol = Math.Max(20.0, span * 0.03);
            double farHead = opts.FarFieldHeadZOverride ?? (store.ZRef - water.WaterTableDepthM);
            res.FarFieldHeadZ = farHead;

            var bVertNormalZ = new Dictionary<int, double>();
            foreach (Index3i tri in mesh.BoundaryTriangles) {
                Vector3d nrm = (mesh.Vertices[tri.b] - mesh.Vertices[tri.a]).Cross(mesh.Vertices[tri.c] - mesh.Vertices[tri.a]);
                bVertNormalZ[tri.a] = (bVertNormalZ.TryGetValue(tri.a, out double sa) ? sa : 0.0) + nrm.z;
                bVertNormalZ[tri.b] = (bVertNormalZ.TryGetValue(tri.b, out double sb) ? sb : 0.0) + nrm.z;
                bVertNormalZ[tri.c] = (bVertNormalZ.TryGetValue(tri.c, out double sc) ? sc : 0.0) + nrm.z;
            }

            var dirNodes = new List<int>();
            var dirHeads = new List<double>();
            var seepNodes = new List<int>();
            var seepZ = new List<double>();
            foreach (var kv in bVertNormalZ) {
                int vid = kv.Key;
                Vector3d v = mesh.Vertices[vid];
                bool onOuterRim = v.x <= x0 + rimTol || v.x >= x1 - rimTol || v.y <= y0 + rimTol || v.y >= y1 - rimTol;
                if (onOuterRim) {
                    dirNodes.Add(vid);
                    dirHeads.Add(farHead);
                    continue;
                }
                double surfZ = store.SampleHeight(Math.Clamp(v.x, 0, w - 1), Math.Clamp(v.y, 0, hSpan - 1));
                if (kv.Value > 0.0 && surfZ < farHead - 0.5 && v.z >= surfZ - thick * 0.15) {
                    seepNodes.Add(vid);
                    seepZ.Add(surfZ);
                }
            }

            // Well sinks distributed along each well's filter screen vertices
            var sources = new double[nv];
            double totalWellSinkM3PerS = 0.0;
            for (int wi = 0; wi < water.Wells.Count; ++wi) {
                double qH = MineWater.EffectiveWellRateM3PerH(water, wi);
                if (qH <= 0.0) continue;
                var well = water.Wells[wi];
                double surfZ = store.SampleHeight(Math.Clamp(well.X, 0, w - 1), Math.Clamp(well.Y, 0, hSpan - 1));
                double zScrTop = surfZ - well.ScreenTopM;
                double zScrBot = surfZ - well.ScreenBottomM;
                double zMid = 0.5 * (zScrTop + zScrBot);

                var ranked = new List<(int vid, double dist2)>();
                double xyRadiusSq = Math.Pow(Math.Max(250.0, span * 0.05), 2);
                for (int vid = 0; vid < nv; ++vid) {
                    Vector3d v = mesh.Vertices[vid];
                    double dx = v.x - well.X, dy = v.y - well.Y, dxy2 = dx * dx + dy * dy;
                    if (dxy2 > xyRadiusSq && ranked.Count > 0) continue;
                    double dzPenalty = (v.z <= zScrTop && v.z >= zScrBot) ? 0.0 : (v.z - zMid) * (v.z - zMid);
                    ranked.Add((vid, dxy2 + dzPenalty));
                }
                ranked.Sort((a, b) => a.dist2.CompareTo(b.dist2));
                int take = Math.Min(4, ranked.Count);
                if (take > 0) {
                    double qS = qH / 3600.0;
                    totalWellSinkM3PerS += qS;
                    for (int k = 0; k < take; ++k) sources[ranked[k].vid] -= qS / take;
                }
            }
            res.TotalWellSinkM3PerDay = totalWellSinkM3PerS * 86400.0;

            var swSolve = Stopwatch.StartNew();
            double[] head = SolveSteadyDarcy(mesh, tetK, dirNodes, dirHeads, sources, seepNodes, seepZ,
                opts.MaxSeepageIterations, opts.SeepageHeadTolM,
                out double[] flux, out bool[] activeSeep, out int iters, out bool conv, out int degenerateTetCount, res.Diagnostics);
            swSolve.Stop();
            res.SolveMs = swSolve.Elapsed.TotalMilliseconds;
            res.DegenerateTetCount = degenerateTetCount;
            res.NodalFluxM3PerS = flux;
            res.ActiveSeepage = activeSeep;
            res.SeepageIterations = iters;
            res.Converged = conv;
            if (head == null) {
                res.FactorizationFailed = true;
                res.Converged = false;
                res.HeadM = null;
                res.PitWaterLevelZ = double.NaN;
                res.Ok = false;
                res.Error = res.Diagnostics.Count > 0
                    ? res.Diagnostics[res.Diagnostics.Count - 1]
                    : "Steady Darcy Cholesky factorization failed.";
                return res;
            }
            res.HeadM = head;
            res.Ok = true;

            var dd = new double[nv];
            double maxDd = 0.0;
            for (int i = 0; i < nv; ++i) {
                dd[i] = farHead - head[i];
                if (dd[i] > maxDd) maxDd = dd[i];
            }
            res.DrawdownM = dd;
            res.MaxDrawdownM = maxDd;

            double seepageOutM3PerS = 0.0;
            int activeCount = 0;
            foreach (int vid in seepNodes) {
                if (activeSeep[vid]) {
                    ++activeCount;
                    if (flux[vid] < 0.0) seepageOutM3PerS -= flux[vid];
                }
            }
            res.ActiveSeepageCount = activeCount;
            res.TotalSeepageM3PerDay = seepageOutM3PerS * 86400.0;

            double sumpCapM3PerDay = 0.0;
            foreach (var p in water.Pumps) if (p.WellIndex < 0 && p.Enabled) sumpCapM3PerDay += p.CapacityM3PerH * 24.0;

            double pitHeadMin = double.PositiveInfinity;
            double pitHeadWeighted = 0.0, pitWeightSum = 0.0;
            foreach (int vid in seepNodes) {
                if (head[vid] < pitHeadMin) pitHeadMin = head[vid];
                double wt = activeSeep[vid] && flux[vid] < 0 ? -flux[vid] : 1e-6;
                pitHeadWeighted += wt * head[vid];
                pitWeightSum += wt;
            }
            double floorRef = double.IsFinite(minPitFloorZ) ? minPitFloorZ : farHead - 20.0;
            if (seepNodes.Count == 0) {
                res.PitWaterLevelZ = floorRef;
            } else if (res.TotalSeepageM3PerDay <= sumpCapM3PerDay + 1e-6) {
                double loadFrac = sumpCapM3PerDay > 1.0 ? Math.Clamp(res.TotalSeepageM3PerDay / sumpCapM3PerDay, 0.0, 1.0) : 1.0;
                res.PitWaterLevelZ = floorRef + 2.5 * loadFrac;
            } else {
                double meanSeepZ = pitWeightSum > 0 ? pitHeadWeighted / pitWeightSum : floorRef;
                double excessRatio = Math.Clamp((res.TotalSeepageM3PerDay - sumpCapM3PerDay) / Math.Max(1.0, res.TotalSeepageM3PerDay), 0.0, 1.0);
                res.PitWaterLevelZ = Math.Clamp(floorRef + (Math.Max(floorRef, Math.Min(farHead, meanSeepZ)) - floorRef) * (0.25 + 0.75 * excessRatio), floorRef, farHead);
            }

            BuildDarcySurfaces(store, res, gridN: 28);
            return res;
        }

        public static DarcyTransientResult SolveTransientForTerrain(DgmTileStore store, PlanWater water, DarcyTransientOptions opts = null)
        {
            var res = new DarcyTransientResult();
            if (store == null || store.Tiles == null) {
                res.Diagnostics.Add("No terrain loaded.");
                return res;
            }
            opts ??= new DarcyTransientOptions();
            water ??= new PlanWater();
            water.Validate();

            double zBot = store.ZRef - 480.0;
            DMesh3 solid = BuildAquiferPrism(store, zBot, opts.DomainGridN, out double minPitFloorZ);
            res.MinPitFloorZ = minPitFloorZ;

            double w = store.WidthMetres, hSpan = store.HeightMetres;
            double thick = Math.Max(50.0, store.ZRef + 100.0 - zBot);
            double span = Math.Max(w, hSpan);
            double zScale = span / thick > 20.0 ? Math.Clamp(span / (thick * 12.0), 1.0, 18.0) : 1.0;

            DMesh3 wrapIn = zScale > 1.0 ? new DMesh3(solid) : solid;
            if (zScale > 1.0) {
                foreach (int vid in wrapIn.VertexIndices()) {
                    Vector3d v = wrapIn.GetVertex(vid);
                    wrapIn.SetVertex(vid, new Vector3d(v.x, v.y, v.z * zScale));
                }
            }

            var swTet = Stopwatch.StartNew();
            var tetGen = new MeshTetrahedralization(wrapIn) {
                RelativeAlpha = 26.0, RelativeOffset = 450.0, TargetTetCount = opts.TargetTets
            };
            bool tetOk = tetGen.Compute();
            swTet.Stop();
            res.TetMs = swTet.Elapsed.TotalMilliseconds;
            // (a slab scaled in z at a fixed tet count: used as it is, the volume error is named)
            bool follows = tetGen.Status != MeshTetrahedralization.TetStatus.InputNotFollowed;
            if (!follows) res.Diagnostics.Add(tetGen.Error);
            if ((!tetOk && follows) || tetGen.Result == null || tetGen.Result.Tets.Count == 0) {
                res.Diagnostics.Add($"MeshTetrahedralization failed ({tetGen.Status}: {tetGen.Error}).");
                return res;
            }

            TetMesh3 mesh = tetGen.Result;
            if (zScale > 1.0) {
                for (int i = 0; i < mesh.Vertices.Count; ++i) {
                    Vector3d v = mesh.Vertices[i];
                    mesh.Vertices[i] = new Vector3d(v.x, v.y, v.z / zScale);
                }
            }
            foreach (Index4i tet in mesh.Tets) {
                TetMeshQuality.Measure(mesh.Vertices[tet.a], mesh.Vertices[tet.b], mesh.Vertices[tet.c], mesh.Vertices[tet.d],
                    out _, out double mind, out double maxd);
                if (mind < res.MinDihedralDeg) res.MinDihedralDeg = mind;
                if (maxd > res.MaxDihedralDeg) res.MaxDihedralDeg = maxd;
            }
            res.Mesh = mesh;

            int nv = mesh.Vertices.Count;
            var tetK = new double[mesh.Tets.Count];
            double cx = w * 0.5, cy = hSpan * 0.5;
            for (int c = 0; c < mesh.Tets.Count; ++c) {
                Index4i t = mesh.Tets[c];
                Vector3d cent = 0.25 * (mesh.Vertices[t.a] + mesh.Vertices[t.b] + mesh.Vertices[t.c] + mesh.Vertices[t.d]);
                int cls = store.LayerClassAt(cent.x, cent.y, cent.z);
                double kVal = PermeabilityForClass(cls, opts);
                if (opts.UseFaultBarrier) {
                    double faultT = Math.Clamp(((cent.x - cx) * 0.7 - (cent.y - cy) * 0.7 - 1200.0) / 300.0, 0.0, 1.0);
                    if (faultT > 0.05 && faultT < 0.95) kVal = Math.Min(kVal, opts.FaultBarrierKMps);
                }
                tetK[c] = kVal;
            }

            double x0 = double.MaxValue, x1 = double.MinValue, y0 = double.MaxValue, y1 = double.MinValue;
            foreach (var v in mesh.Vertices) {
                if (v.x < x0) x0 = v.x; if (v.x > x1) x1 = v.x;
                if (v.y < y0) y0 = v.y; if (v.y > y1) y1 = v.y;
            }
            double rimTol = Math.Max(20.0, span * 0.03);
            double farHead = opts.FarFieldHeadZOverride ?? (store.ZRef - water.WaterTableDepthM);
            res.FarFieldHeadZ = farHead;

            var bVertNormalZ = new Dictionary<int, double>();
            var rechargeBase = new double[nv];
            double rechMps = Math.Max(0.0, opts.RechargeMmPerYear - 0.1 * opts.EvaporationMmPerYear) / 1000.0 / (365.0 * 86400.0);
            foreach (Index3i tri in mesh.BoundaryTriangles) {
                Vector3d nrm = (mesh.Vertices[tri.b] - mesh.Vertices[tri.a]).Cross(mesh.Vertices[tri.c] - mesh.Vertices[tri.a]);
                bVertNormalZ[tri.a] = (bVertNormalZ.TryGetValue(tri.a, out double sa) ? sa : 0.0) + nrm.z;
                bVertNormalZ[tri.b] = (bVertNormalZ.TryGetValue(tri.b, out double sb) ? sb : 0.0) + nrm.z;
                bVertNormalZ[tri.c] = (bVertNormalZ.TryGetValue(tri.c, out double sc) ? sc : 0.0) + nrm.z;
                if (nrm.z > 0.0) {
                    double cz = (mesh.Vertices[tri.a].z + mesh.Vertices[tri.b].z + mesh.Vertices[tri.c].z) / 3.0;
                    if (cz >= farHead - 1.0 && rechMps > 0.0) {
                        double qTri = 0.5 * Math.Abs(nrm.z) * rechMps / 3.0;
                        rechargeBase[tri.a] += qTri; rechargeBase[tri.b] += qTri; rechargeBase[tri.c] += qTri;
                    }
                }
            }

            var dirNodes = new List<int>();
            var dirHeads = new List<double>();
            var seepNodes = new List<int>();
            var seepZ = new List<double>();
            foreach (var kv in bVertNormalZ) {
                int vid = kv.Key;
                Vector3d v = mesh.Vertices[vid];
                bool onOuterRim = v.x <= x0 + rimTol || v.x >= x1 - rimTol || v.y <= y0 + rimTol || v.y >= y1 - rimTol;
                if (onOuterRim) { dirNodes.Add(vid); dirHeads.Add(farHead); continue; }
                double surfZ = store.SampleHeight(Math.Clamp(v.x, 0, w - 1), Math.Clamp(v.y, 0, hSpan - 1));
                if (kv.Value > 0.0 && surfZ < farHead - 0.5 && v.z >= surfZ - thick * 0.15) {
                    seepNodes.Add(vid); seepZ.Add(surfZ);
                }
            }

            // Precompute closest screen vertices for each well
            var wellTargets = new List<int>[water.Wells.Count];
            var wellLiftM = new double[water.Wells.Count];
            for (int wi = 0; wi < water.Wells.Count; ++wi) {
                var well = water.Wells[wi];
                double surfZ = store.SampleHeight(Math.Clamp(well.X, 0, w - 1), Math.Clamp(well.Y, 0, hSpan - 1));
                double zScrTop = surfZ - well.ScreenTopM, zScrBot = surfZ - well.ScreenBottomM, zMid = 0.5 * (zScrTop + zScrBot);
                wellLiftM[wi] = Math.Max(1.0, surfZ - zMid);
                var ranked = new List<(int vid, double dist2)>();
                for (int vid = 0; vid < nv; ++vid) {
                    Vector3d v = mesh.Vertices[vid];
                    double dx = v.x - well.X, dy = v.y - well.Y;
                    double dzPen = (v.z <= zScrTop && v.z >= zScrBot) ? 0.0 : (v.z - zMid) * (v.z - zMid);
                    ranked.Add((vid, dx * dx + dy * dy + dzPen));
                }
                ranked.Sort((a, b) => a.dist2.CompareTo(b.dist2));
                wellTargets[wi] = ranked.Take(4).Select(x => x.vid).ToList();
            }

            int steps = Math.Max(1, opts.TimeSteps);
            double totalDays = Math.Max(1.0, opts.TotalDays);
            double dtDays = totalDays / steps;
            double dtSeconds = dtDays * 86400.0;
            double sumpCapM3PerDay = 0.0;
            foreach (var p in water.Pumps) if (p.WellIndex < 0 && p.Enabled) sumpCapM3PerDay += p.CapacityM3PerH * 24.0;

            var initialHead = Enumerable.Repeat(farHead, nv).ToArray();
            var stepWellSinkDay = new double[steps];

            double[] SourceAtStep(int step)
            {
                double day = (step + 1) * dtDays;
                var src = (double[])rechargeBase.Clone();
                double wSinkS = 0.0;
                for (int wi = 0; wi < water.Wells.Count; ++wi) {
                    if (day <= water.Wells[wi].StartDay) continue;
                    double qH = MineWater.EffectiveWellRateM3PerH(water, wi);
                    if (opts.UsePumpCurve) qH = PumpCurveRateM3PerH(qH, wellLiftM[wi], opts.PumpShutoffHeadM);
                    if (qH <= 0.0 || wellTargets[wi].Count == 0) continue;
                    double qS = qH / 3600.0;
                    wSinkS += qS;
                    foreach (int vid in wellTargets[wi]) src[vid] -= qS / wellTargets[wi].Count;
                }
                stepWellSinkDay[step] = wSinkS * 86400.0;
                return src;
            }

            var swSolve = Stopwatch.StartNew();
            double[][] headHist = SolveTransientDarcy(mesh, tetK, opts.SpecificStoragePerM, initialHead,
                dirNodes, dirHeads, SourceAtStep, seepNodes, seepZ, dtSeconds, steps,
                Math.Min(6, opts.MaxSeepageIterations), opts.SeepageHeadTolM,
                out double[][] fluxHist, out bool[][] activeHist, out bool conv, out int degenerateTetCount, res.Diagnostics);
            swSolve.Stop();
            res.SolveMs = swSolve.Elapsed.TotalMilliseconds;
            res.DegenerateTetCount = degenerateTetCount;
            res.Converged = conv;
            if (headHist == null) {
                res.FactorizationFailed = true;
                res.Converged = false;
                res.FinalHeadM = null;
                res.FinalDrawdownM = null;
                res.FinalPitWaterLevelZ = double.NaN;
                res.Ok = false;
                res.Error = res.Diagnostics.Count > 0
                    ? res.Diagnostics[res.Diagnostics.Count - 1]
                    : "Transient Darcy Cholesky factorization failed.";
                return res;
            }
            res.Ok = true;

            double floorRef = double.IsFinite(minPitFloorZ) ? minPitFloorZ : farHead - 20.0;
            for (int step = 0; step < steps; ++step) {
                double[] hStep = headHist[step];
                double[] fStep = fluxHist[step];
                bool[] aStep = activeHist[step];
                double maxDd = 0.0;
                for (int i = 0; i < nv; ++i) {
                    double d = farHead - hStep[i];
                    if (d > maxDd) maxDd = d;
                }
                double seepOutS = 0.0;
                int actCnt = 0;
                double wSum = 0.0, hW = 0.0;
                foreach (int vid in seepNodes) {
                    if (aStep[vid]) {
                        ++actCnt;
                        if (fStep[vid] < 0.0) {
                            seepOutS -= fStep[vid];
                            hW += (-fStep[vid]) * hStep[vid];
                            wSum += -fStep[vid];
                        }
                    }
                }
                double seepDay = seepOutS * 86400.0;
                double pitZ = floorRef;
                if (seepNodes.Count > 0) {
                    if (seepDay <= sumpCapM3PerDay + 1e-6) {
                        double lf = sumpCapM3PerDay > 1.0 ? Math.Clamp(seepDay / sumpCapM3PerDay, 0.0, 1.0) : 1.0;
                        pitZ = floorRef + 2.5 * lf;
                    } else {
                        double meanS = wSum > 0 ? hW / wSum : floorRef;
                        double er = Math.Clamp((seepDay - sumpCapM3PerDay) / Math.Max(1.0, seepDay), 0.0, 1.0);
                        pitZ = Math.Clamp(floorRef + (Math.Max(floorRef, Math.Min(farHead, meanS)) - floorRef) * (0.25 + 0.75 * er), floorRef, farHead);
                    }
                }
                res.Steps.Add(new DarcyTransientStep {
                    Day = (step + 1) * dtDays,
                    PitWaterLevelZ = pitZ,
                    TotalSeepageM3PerDay = seepDay,
                    TotalWellSinkM3PerDay = stepWellSinkDay[step],
                    MaxDrawdownM = maxDd,
                    ActiveSeepageCount = actCnt
                });
            }

            res.FinalHeadM = headHist[steps - 1];
            res.FinalDrawdownM = new double[nv];
            double finalMaxDd = 0.0;
            for (int i = 0; i < nv; ++i) {
                res.FinalDrawdownM[i] = farHead - res.FinalHeadM[i];
                if (res.FinalDrawdownM[i] > finalMaxDd) finalMaxDd = res.FinalDrawdownM[i];
            }
            res.MaxDrawdownM = finalMaxDd;
            res.FinalPitWaterLevelZ = res.Steps[steps - 1].PitWaterLevelZ;
            res.TotalWellSinkM3PerDay = res.Steps[steps - 1].TotalWellSinkM3PerDay;

            var surfaceWrap = new DarcyResult {
                Mesh = mesh, HeadM = res.FinalHeadM, FarFieldHeadZ = farHead, MaxDrawdownM = finalMaxDd
            };
            BuildDarcySurfaces(store, surfaceWrap, gridN: 28);
            res.WaterTableSurface = surfaceWrap.WaterTableSurface;
            res.DrawdownMapSurface = surfaceWrap.DrawdownMapSurface;
            return res;
        }

        static void BuildDarcySurfaces(DgmTileStore store, DarcyResult res, int gridN)
        {
            var mesh = res.Mesh;
            if (mesh == null || mesh.Vertices.Count == 0) return;

            double w = store.WidthMetres, h = store.HeightMetres;
            int n = Math.Max(8, gridN);
            var posWT = new System.Numerics.Vector3[(n + 1) * (n + 1)];
            var colWT = new System.Numerics.Vector3[posWT.Length];
            var posDD = new System.Numerics.Vector3[posWT.Length];
            var colDD = new System.Numerics.Vector3[posWT.Length];

            // Collect 2D upper-aquifer column head estimates from mesh vertices nearest in XY and highest below surface
            var verts = mesh.Vertices;
            var heads = res.HeadM;
            double radiusSq = Math.Pow(Math.Max(w, h) / (n * 0.35), 2);
            double maxDd = Math.Max(1.0, res.MaxDrawdownM);

            for (int j = 0; j <= n; ++j) {
                double y = h * j / n;
                for (int i = 0; i <= n; ++i) {
                    double x = w * i / n;
                    double wSum = 0.0, hSum = 0.0;
                    for (int vi = 0; vi < verts.Count; ++vi) {
                        double dx = verts[vi].x - x, dy = verts[vi].y - y;
                        double d2 = dx * dx + dy * dy + 100.0;
                        if (d2 > radiusSq && wSum > 0.0) continue;
                        double wt = 1.0 / d2;
                        wSum += wt;
                        hSum += wt * heads[vi];
                    }
                    double hXY = wSum > 0.0 ? hSum / wSum : res.FarFieldHeadZ;
                    double surfZ = store.SampleHeight(Math.Clamp(x, 0, w - 1), Math.Clamp(y, 0, h - 1));
                    double dd = Math.Max(0.0, res.FarFieldHeadZ - hXY);
                    float u = (float)Math.Clamp(dd / maxDd, 0.0, 1.0);

                    int k = j * (n + 1) + i;
                    posWT[k] = new System.Numerics.Vector3((float)x, (float)y, (float)hXY);
                    colWT[k] = new System.Numerics.Vector3(0.08f, 0.55f + 0.30f * (1f - u), 0.95f);

                    posDD[k] = new System.Numerics.Vector3((float)x, (float)y, (float)surfZ + 3.0f);
                    colDD[k] = u < 0.5f
                        ? System.Numerics.Vector3.Lerp(new System.Numerics.Vector3(0.10f, 0.78f, 0.45f), new System.Numerics.Vector3(0.95f, 0.80f, 0.15f), u * 2f)
                        : System.Numerics.Vector3.Lerp(new System.Numerics.Vector3(0.95f, 0.80f, 0.15f), new System.Numerics.Vector3(0.92f, 0.18f, 0.18f), (u - 0.5f) * 2f);
                }
            }

            var idx = new List<uint>(n * n * 6);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    uint a = (uint)(j * (n + 1) + i), b = a + 1, c = a + (uint)(n + 1), d = c + 1;
                    idx.Add(a); idx.Add(b); idx.Add(d);
                    idx.Add(a); idx.Add(d); idx.Add(c);
                }
            uint[] idxArr = idx.ToArray();
            res.WaterTableSurface = new SubsurfaceMesh { Positions = posWT, Colors = colWT, Indices = idxArr };
            res.DrawdownMapSurface = new SubsurfaceMesh { Positions = posDD, Colors = colDD, Indices = idxArr };
        }
    }

    public enum DesignSituation
    {
        Permanent_BS_P = 0,
        Transient_BS_T = 1,
        Accidental_BS_A = 2
    }

    public readonly struct GeotechLayerProps
    {
        public readonly double UnitWeightKNPerM3;
        public readonly double CohesionKPa;
        public readonly double FrictionDeg;
        public readonly double YoungsKPa;
        public readonly double PoissonRatio;

        public GeotechLayerProps(double gamma, double c, double phiDeg, double eKPa, double nu)
        {
            UnitWeightKNPerM3 = gamma; CohesionKPa = c; FrictionDeg = phiDeg; YoungsKPa = eKPa; PoissonRatio = nu;
        }
    }

    public sealed class SlopeColumnMethodResult
    {
        public double HovlandFs { get; set; }
        /// <summary>Simplified Janbu 3D factor of safety with the empirical correction factor f0 (<see cref="JanbuF0"/> times <see cref="JanbuFsUncorrected"/>).</summary>
        public double JanbuFs { get; set; }
        /// <summary>Simplified Janbu 3D factor of safety before the f0 correction.</summary>
        public double JanbuFsUncorrected { get; set; }
        /// <summary>Janbu (1973) correction f0 = 1 + b1 (d/L - 1.4 (d/L)^2), 1 when no slide chord exists.</summary>
        public double JanbuF0 { get; set; } = 1.0;
        /// <summary>d/L of the slide: largest distance of the slip base from its end-to-end chord over the chord length (in the slide plane).</summary>
        public double JanbuDepthToLength { get; set; }
        public double BishopFs { get; set; }
        public bool BishopConverged { get; set; }
        public bool JanbuConverged { get; set; }
        public int BishopIterations { get; set; }
        public int JanbuIterations { get; set; }
        public bool FsClamped { get; set; }
        public bool ZeroDrivingForce { get; set; }
        public double Geo3PartialFactor { get; set; }
        public double Geo3Utilization => BishopFs > 1e-6 ? Geo3PartialFactor / BishopFs : 999.0;
        public int ActiveColumns { get; set; }
        public double SlidingVolumeM3 { get; set; }
        public double MeanPorePressureKPa { get; set; }
        public double SlipCenterX { get; set; }
        public double SlipCenterY { get; set; }
        public double SlipCenterZ { get; set; }
        public double RadiusX { get; set; }
        public double RadiusY { get; set; }
        public double RadiusZ { get; set; }
        public double SlideAzimuthRad { get; set; }
        public string Disclaimer { get; set; } = "NON-CERTIFIED — engineering demo estimate only (RfS/DIN 4084 reference)";
    }

    public sealed class FemSsrResult
    {
        public double StrengthReductionFactor { get; set; }
        /// <summary> "index" for the heuristic yield-fraction rule of <see cref="SlopeStability3D.EvaluateFemSsr"/>, "elasto-plastic" for <see cref="SlopeStability3D.EvaluateFemSsrElastoPlastic"/> </summary>
        public string Method { get; set; } = "index";
        public int Iterations { get; set; }
        /// <summary> the last converged trial used most of the iteration cap, so the factor may be lower than the true limit (P2 solver) </summary>
        public bool IterationLimited { get; set; }
        public int YieldedTets { get; set; }
        public int TotalTets { get; set; }
        public double MaxDisplacementM { get; set; }
        public double MeanPorePressureKPa { get; set; }
        public double SolveMs { get; set; }
        public bool Converged { get; set; }
        public bool Ok { get; set; }
        public bool FactorizationFailed { get; set; }
        public int DegenerateTetCount { get; set; }
        public string Error { get; set; }
        public bool Synthetic => true;
        public string Disclaimer { get; set; } = "NON-CERTIFIED — engineering demo estimate only";
    }

    public sealed class SlopeStabilityReport
    {
        public DesignSituation Situation { get; set; } = DesignSituation.Transient_BS_T;
        public double CenterX { get; set; }
        public double CenterY { get; set; }
        public double LocalSlopeDeg { get; set; }
        public string DominantLayerName { get; set; } = "";
        public bool DarcyCoupled { get; set; }
        public SlopeColumnMethodResult PumpedLem { get; set; } = new SlopeColumnMethodResult();
        public SlopeColumnMethodResult UnpumpedLem { get; set; } = new SlopeColumnMethodResult();
        public double DeltaFsFromPumping => PumpedLem.BishopFs - UnpumpedLem.BishopFs;
        public FemSsrResult PumpedFemSsr { get; set; } = new FemSsrResult();
        public FemSsrResult UnpumpedFemSsr { get; set; } = new FemSsrResult();
        public SubsurfaceMesh SlipSurfaceMesh { get; set; } = new SubsurfaceMesh();
        public List<string> Diagnostics { get; } = new List<string>();
        public bool Certified => false;
        public bool Synthetic => true;
        public string Disclaimer { get; set; } = "NON-CERTIFIED — engineering demo estimate only (see docs/internal/design/SLOPE_STABILITY_NRW.md)";
    }

    /// <summary> Test-only hooks of the P2 elasto-plastic solver (docs/internal/design/GEOTECH_ORACLES.md section 26.3); all default off: with the defaults the solver is unchanged. Not thread safe, set and reset around one call. </summary>
    internal static class SolverTestHooks
    {
        /// <summary> Position to prescribed displacement; null result = free node. Prescribed nodes lose all three dofs and their elastic stress is the initial stress. </summary>
        public static Func<Vector3d, Vector3d?> Prescribed;
        /// <summary> Upper clamp of the Poisson ratio (the solver uses 0.45 by default). </summary>
        public static double PoissonMax = 0.45;
        /// <summary> Receives the nodal positions (vertices, then edge midpoints) and the displacement vector (3 per node) after a single trial. </summary>
        public static Action<IReadOnlyList<Vector3d>, double[]> DisplacementSink;
        public static void Reset() { Prescribed = null; PoissonMax = 0.45; DisplacementSink = null; }
    }

    /// <summary>
    /// 3D slope stability (Hovland, Simplified Janbu without empirical f0 correction, Simplified Bishop on 3D columns with DIN 1054 / EC7 GEO-3 utilization,
    /// plus 3D P1 tetrahedral FEM strength reduction via g3.SparseCholesky) coupled with 3D Darcy groundwater pore pressures.
    /// NON-CERTIFIED for mining authority submission.
    /// </summary>

    public static class SlopeStability3D
    {
        public static double PartialSafetyFactor(DesignSituation sit) => sit switch {
            DesignSituation.Permanent_BS_P => 1.25,
            DesignSituation.Transient_BS_T => 1.15,
            DesignSituation.Accidental_BS_A => 1.10,
            _ => 1.25
        };

        /// <summary>
        /// Strictly parses a GEO-3 design situation token (canonical enum name or BS-P / BS-T / BS-A).
        /// Rejects arbitrary strings containing P/T/A substrings or numeric digits.
        /// </summary>
        public static bool TryParseDesignSituation(string raw, out DesignSituation situation)
        {
            situation = DesignSituation.Transient_BS_T;
            if (string.IsNullOrWhiteSpace(raw)) return false;
            switch (raw.Trim().ToUpperInvariant()) {
                case "PERMANENT_BS_P":
                case "PERSISTENT_BS_P":
                case "BS-P":
                case "BS_P":
                case "BSP":
                    situation = DesignSituation.Permanent_BS_P;
                    return true;
                case "TRANSIENT_BS_T":
                case "BS-T":
                case "BS_T":
                case "BST":
                    situation = DesignSituation.Transient_BS_T;
                    return true;
                case "ACCIDENTAL_BS_A":
                case "BS-A":
                case "BS_A":
                case "BSA":
                    situation = DesignSituation.Accidental_BS_A;
                    return true;
                default:
                    return false;
            }
        }

        public static GeotechLayerProps LayerPropsForClass(int cls) => cls switch {
            0 => new GeotechLayerProps(19.0, 12.0, 28.0, 35_000.0, 0.32),  // loess/topsoil
            1 => new GeotechLayerProps(20.0, 4.0, 33.0, 60_000.0, 0.30),   // Tertiary sand/gravel
            2 => new GeotechLayerProps(20.5, 25.0, 22.0, 25_000.0, 0.38),  // clay/silt
            3 => new GeotechLayerProps(12.8, 45.0, 30.0, 120_000.0, 0.28), // lignite
            _ => new GeotechLayerProps(18.5, 6.0, 27.0, 22_000.0, 0.33)    // spoil/reclaimed fill
        };

        public static int SampleLayerClassAt(DgmTileStore store, double x, double y, double z)
        {
            if (store == null) return 1;
            return store.LayerClassAt(x, y, z);
        }

        public static string LayerDisplayName(int cls) => cls switch {
            0 => "Topsoil / Loess",
            1 => "Sand / Gravel",
            2 => "Clay / Silt",
            3 => "Lignite Coal",
            _ => "Spoil / Fill"
        };

        public static GeotechLayerProps SampleLayerAt(DgmTileStore store, double x, double y, double z)
            => LayerPropsForClass(SampleLayerClassAt(store, x, y, z));

        /// <summary>
        /// Evaluates Hovland 3D, Simplified Janbu 3D (with the empirical f0 correction factor), and Simplified Bishop 3D limit equilibrium over an orthogonal 3D column grid.
        /// </summary>
        /// <summary>
        /// Janbu (1973) correction f0 = 1 + b1 (d/L - 1.4 (d/L)^2) of the simplified method (Abramson et al., Slope Stability and Stabilization Methods, 2nd ed.):
        /// b1 = 0.69 for a purely cohesive soil, 0.31 for c-phi soil, 0.15 for a purely frictional soil. L is the chord between the lowest-s and the highest-s
        /// base point in the slide plane (s along the slide azimuth, z up), d the largest distance of a base point from that chord. A slide without a chord
        /// (one column, or all base points at one s) has f0 = 1.
        /// </summary>
        internal static double JanbuF0(IReadOnlyList<(double s, double zb)> baseSZ, double cohesiveResistance, double frictionalResistance, out double dOverL)
        {
            dOverL = 0.0;
            if (baseSZ == null || baseSZ.Count < 2) return 1.0;
            var a = baseSZ[0]; var b = baseSZ[0];
            foreach (var p in baseSZ) { if (p.s < a.s) a = p; if (p.s > b.s) b = p; }
            double ex = b.s - a.s, ez = b.zb - a.zb, len = Math.Sqrt(ex * ex + ez * ez);
            if (!(len > 1e-9) || !(ex > 0.0)) return 1.0;
            double d = 0.0;
            foreach (var p in baseSZ)
                d = Math.Max(d, Math.Abs((p.s - a.s) * ez - (p.zb - a.zb) * ex) / len);
            dOverL = d / len;
            double tot = cohesiveResistance + frictionalResistance;
            double b1 = !(tot > 0.0) ? 0.31
                : frictionalResistance <= 1e-9 * tot ? 0.69
                : cohesiveResistance <= 1e-9 * tot ? 0.15
                : 0.31;
            return 1.0 + b1 * (dOverL - 1.4 * dOverL * dOverL);
        }

        public static SlopeColumnMethodResult EvaluateColumns3D(
            double x0, double y0, double x1, double y1, int nx, int ny,
            Func<double, double, double> zTopFn,
            Func<double, double, double> zBaseFn,
            double slideAzimuthRad,
            Func<double, double, double, (double gammaKNPerM3, double cohesionKPa, double phiDeg)> strengthFn,
            Func<double, double, double, double> porePressureKPaFn,
            DesignSituation situation)
        {
            var res = new SlopeColumnMethodResult {
                Geo3PartialFactor = PartialSafetyFactor(situation),
                SlideAzimuthRad = slideAzimuthRad
            };
            double dx = (x1 - x0) / Math.Max(1, nx), dy = (y1 - y0) / Math.Max(1, ny), dA = dx * dy;
            double minHeight = Math.Min(0.25, 1e-3 * Math.Max(dx, dy));
            double dirX = Math.Cos(slideAzimuthRad), dirY = Math.Sin(slideAzimuthRad);

            var cols = new List<(double W, double uA, double uS, double dA, double dS, double c, double tanPhi, double sinA, double cosA, double tanA, double s, double zb)>();
            double volTotal = 0.0, uSum = 0.0;
            double hEps = Math.Min(dx, dy) * 0.25;

            for (int j = 0; j < ny; ++j) {
                double y = y0 + (j + 0.5) * dy;
                for (int i = 0; i < nx; ++i) {
                    double x = x0 + (i + 0.5) * dx;
                    double zt = zTopFn(x, y), zb = zBaseFn(x, y);
                    double height = zt - zb;
                    if (!(height > minHeight)) continue;

                    double zxm = zBaseFn(x - hEps, y), zxp = zBaseFn(x + hEps, y);
                    double zym = zBaseFn(x, y - hEps), zyp = zBaseFn(x, y + hEps);
                    double gx = (zxp - zxm) / (2.0 * hEps), gy = (zyp - zym) / (2.0 * hEps);
                    double tanA = -(dirX * gx + dirY * gy);
                    // Include both driving scarp (tanA > 0) and resisting passive toe (tanA < 0) columns
                    double cosA = 1.0 / Math.Sqrt(1.0 + tanA * tanA);
                    double sinA = tanA * cosA;
                    double dS = dA * Math.Sqrt(1.0 + gx * gx + gy * gy);

                    var (gamma, coh, phiDeg) = strengthFn(x, y, zb);
                    double w = gamma * dA * height;
                    double u = Math.Max(0.0, porePressureKPaFn(x, y, zb));
                    double tanPhi = Math.Tan(phiDeg * Math.PI / 180.0);

                    cols.Add((w, u * dA, u * dS, dA, dS, coh, tanPhi, sinA, cosA, tanA, x * dirX + y * dirY, zb));
                    volTotal += dA * height;
                    uSum += u;
                }
            }

            res.ActiveColumns = cols.Count;
            res.SlidingVolumeM3 = volTotal;
            res.MeanPorePressureKPa = cols.Count > 0 ? uSum / cols.Count : 0.0;
            if (cols.Count == 0) return res;

            // Hovland 3D direct force/moment sum
            double hovNum = 0.0, hovDen = 0.0, janDen = 0.0, totalWeight = 0.0;
            foreach (var c in cols) {
                double nEffH = Math.Max(0.0, c.W * c.cosA - c.uS);
                hovNum += c.c * c.dS + nEffH * c.tanPhi;
                hovDen += c.W * c.sinA;
                janDen += c.W * c.tanA;
                totalWeight += c.W;
            }
            double drvTol = Math.Max(1e-9, totalWeight * 1e-6);
            if (hovDen <= drvTol) {
                res.ZeroDrivingForce = true;
                res.FsClamped = true;
                res.HovlandFs = 99.0; res.BishopFs = 99.0; res.JanbuFs = 99.0;
                return res;
            }
            double rawHov = hovNum / hovDen;
            if (rawHov < 0.05 || rawHov > 99.0) res.FsClamped = true;
            res.HovlandFs = Math.Clamp(rawHov, 0.05, 99.0);

            // Simplified Bishop 3D fixed-point iteration
            const int maxIter = 25;
            double fb = res.HovlandFs, rawB = res.HovlandFs;
            bool bishopConv = false;
            int bishopIter = 0;
            for (int it = 0; it < maxIter; ++it) {
                bishopIter = it + 1;
                double num = 0.0;
                foreach (var c in cols) {
                    double mAlpha = Math.Max(0.2, c.cosA + (c.sinA * c.tanPhi) / fb);
                    double effNormalNum = Math.Max(0.0, c.W - c.uA);
                    num += (c.c * c.dA + effNormalNum * c.tanPhi) / mAlpha;
                }
                rawB = num / hovDen;
                double next = Math.Clamp(rawB, 0.05, 99.0);
                if (Math.Abs(next - fb) < 1e-5) { fb = next; bishopConv = true; break; }
                fb = next;
            }
            if (rawB < 0.05 || rawB > 99.0) res.FsClamped = true;
            res.BishopFs = fb;
            res.BishopConverged = bishopConv;
            res.BishopIterations = bishopIter;

            // Simplified Janbu 3D fixed-point iteration (f0 applied after the iteration)
            double fj = res.HovlandFs, rawJ = res.HovlandFs;
            bool janbuConv = false;
            int janbuIter = 0;
            if (janDen <= drvTol) res.ZeroDrivingForce = true;
            double janDenSafe = Math.Max(drvTol, janDen);
            for (int it = 0; it < maxIter; ++it) {
                janbuIter = it + 1;
                double num = 0.0;
                foreach (var c in cols) {
                    double mAlpha = Math.Max(0.2, c.cosA * (c.cosA + (c.sinA * c.tanPhi) / fj));
                    double effNormalNum = Math.Max(0.0, c.W - c.uA);
                    num += (c.c * c.dA + effNormalNum * c.tanPhi) / mAlpha;
                }
                rawJ = num / janDenSafe;
                double next = Math.Clamp(rawJ, 0.05, 99.0);
                if (Math.Abs(next - fj) < 1e-5) { fj = next; janbuConv = true; break; }
                fj = next;
            }
            if (rawJ < 0.05 || rawJ > 99.0) res.FsClamped = true;
            res.JanbuFsUncorrected = fj;
            res.JanbuF0 = JanbuF0(cols.Select(c => (c.s, c.zb)).ToList(), cols.Sum(c => c.c * c.dA), cols.Sum(c => Math.Max(0.0, c.W - c.uA) * c.tanPhi), out double dOverL);
            res.JanbuDepthToLength = dOverL;
            double corrected = fj * res.JanbuF0;
            if (corrected < 0.05 || corrected > 99.0) res.FsClamped = true;
            fj = Math.Clamp(corrected, 0.05, 99.0);
            res.JanbuFs = fj;
            res.JanbuConverged = janbuConv;
            res.JanbuIterations = janbuIter;
            return res;
        }

        /// <summary>
        /// 3D P1 tetrahedral FEM strength reduction (Mohr-Coulomb secant modulus reduction with Darcy pore-pressure coupling)
        /// solved via g3.SparseCholesky (Boost-1.0).
        /// </summary>
        static void Eigen3Symmetric(double sxx, double syy, double szz, double sxy, double syz, double szx, double[] evals)
        {
            double[,] a = { { sxx, sxy, szx }, { sxy, syy, syz }, { szx, syz, szz } };
            for (int it = 0; it < 12; ++it) {
                int p = 0, q = 1;
                double maxOff = Math.Abs(a[0, 1]);
                if (Math.Abs(a[0, 2]) > maxOff) { maxOff = Math.Abs(a[0, 2]); p = 0; q = 2; }
                if (Math.Abs(a[1, 2]) > maxOff) { maxOff = Math.Abs(a[1, 2]); p = 1; q = 2; }
                if (maxOff < 1e-12) break;
                double tau = (a[q, q] - a[p, p]) / (2.0 * a[p, q]);
                double t = tau >= 0 ? 1.0 / (tau + Math.Sqrt(1.0 + tau * tau)) : -1.0 / (-tau + Math.Sqrt(1.0 + tau * tau));
                double c = 1.0 / Math.Sqrt(1.0 + t * t), s = t * c;
                double app = a[p, p], aqq = a[q, q], apq = a[p, q];
                a[p, p] = app - t * apq; a[q, q] = aqq + t * apq; a[p, q] = a[q, p] = 0.0;
                int r = 3 - p - q;
                double arp = a[r, p], arq = a[r, q];
                a[r, p] = a[p, r] = c * arp - s * arq;
                a[r, q] = a[q, r] = s * arp + c * arq;
            }
            evals[0] = a[0, 0]; evals[1] = a[1, 1]; evals[2] = a[2, 2];
            Array.Sort(evals);
        }

        public static FemSsrResult EvaluateFemSsr(
            TetMesh3 mesh,
            IReadOnlyList<GeotechLayerProps> tetProps,
            IReadOnlyList<double> nodalPorePressureKPa)
        {
            var res = new FemSsrResult { TotalTets = mesh?.Tets.Count ?? 0 };
            if (mesh == null || mesh.Vertices.Count == 0 || mesh.Tets.Count == 0) {
                res.Error = "Empty tet mesh.";
                return res;
            }

            var sw = Stopwatch.StartNew();
            int nv = mesh.Vertices.Count, ndof = nv * 3;
            double x0 = double.MaxValue, x1 = double.MinValue, y0 = double.MaxValue, y1 = double.MinValue, z0 = double.MaxValue;
            foreach (var v in mesh.Vertices) {
                if (v.x < x0) x0 = v.x; if (v.x > x1) x1 = v.x;
                if (v.y < y0) y0 = v.y; if (v.y > y1) y1 = v.y;
                if (v.z < z0) z0 = v.z;
            }
            double tolX = Math.Max(1e-9, (x1 - x0) * 0.02), tolY = Math.Max(1e-9, (y1 - y0) * 0.02);
            double maxZ = mesh.Vertices.Max(v => v.z);
            double spanZ = Math.Max(1e-9, maxZ - z0);
            double tolZ = Math.Max(1e-9, spanZ * 0.04);

            var fixedDof = new bool[ndof];
            for (int i = 0; i < nv; ++i) {
                Vector3d v = mesh.Vertices[i];
                if (v.z <= z0 + tolZ) { fixedDof[3 * i] = true; fixedDof[3 * i + 1] = true; fixedDof[3 * i + 2] = true; }
                if (v.x <= x0 + tolX || v.x >= x1 - tolX) fixedDof[3 * i] = true;
                if (v.y <= y0 + tolY || v.y >= y1 - tolY) fixedDof[3 * i + 1] = true;
            }
            int freeCount = 0;
            var freeMap = new int[ndof];
            for (int d = 0; d < ndof; ++d) freeMap[d] = fixedDof[d] ? -1 : freeCount++;
            if (freeCount == 0) {
                res.Error = "No free DOFs after boundary constraints.";
                return res;
            }

            double uMean = 0.0;
            if (nodalPorePressureKPa != null && nodalPorePressureKPa.Count > 0)
                uMean = nodalPorePressureKPa.Take(nv).Average();
            res.MeanPorePressureKPa = uMean;

            var opp = new (int i, int j, int k)[] { (1, 2, 3), (0, 2, 3), (0, 1, 3), (0, 1, 2) };
            var gradBuf = new Vector3d[4];
            var pts = new Vector3d[4];

            // Precompute element geometry, gradients, and unreduced load vector f
            int nt = mesh.Tets.Count;
            var tetVol = new double[nt];
            var tetGrad = new Vector3d[nt, 4];
            var rhsFull = new double[ndof];

            for (int c = 0; c < nt; ++c) {
                Index4i t = mesh.Tets[c];
                pts[0] = mesh.Vertices[t.a]; pts[1] = mesh.Vertices[t.b]; pts[2] = mesh.Vertices[t.c]; pts[3] = mesh.Vertices[t.d];
                double maxEdge = 0.0;
                for (int a = 0; a < 4; ++a)
                    for (int b = a + 1; b < 4; ++b)
                        maxEdge = Math.Max(maxEdge, pts[a].Distance(pts[b]));
                double edgeScale3 = maxEdge * maxEdge * maxEdge;
                double vol = Math.Abs((pts[1] - pts[0]).Cross(pts[2] - pts[0]).Dot(pts[3] - pts[0]) / 6.0);
                if (edgeScale3 <= 0.0 || vol <= 1e-12 * edgeScale3) {
                    res.DegenerateTetCount++;
                    continue;
                }
                bool ok = true;
                for (int a = 0; a < 4; ++a) {
                    var (i, j, k) = opp[a];
                    Vector3d cp = (pts[j] - pts[i]).Cross(pts[k] - pts[i]);
                    double den = cp.Dot(pts[a] - pts[i]);
                    if (Math.Abs(den) <= 1e-12 * edgeScale3) { ok = false; break; }
                    gradBuf[a] = cp / den;
                }
                if (!ok) {
                    res.DegenerateTetCount++;
                    continue;
                }

                tetVol[c] = vol;
                for (int a = 0; a < 4; ++a) tetGrad[c, a] = gradBuf[a];

                var props = c < tetProps.Count ? tetProps[c] : LayerPropsForClass(1);
                double uElem = 0.0;
                if (nodalPorePressureKPa != null)
                    uElem = 0.25 * (nodalPorePressureKPa[t.a] + nodalPorePressureKPa[t.b] + nodalPorePressureKPa[t.c] + nodalPorePressureKPa[t.d]);

                int[] nIds = { t.a, t.b, t.c, t.d };
                for (int a = 0; a < 4; ++a) {
                    int vid = nIds[a];
                    rhsFull[3 * vid + 2] -= 0.25 * props.UnitWeightKNPerM3 * vol;
                    // Seepage/pore-pressure divergence coupling integral B^T (m u): V * grad(N_a) * u_elem
                    rhsFull[3 * vid + 0] += vol * gradBuf[a].x * uElem;
                    rhsFull[3 * vid + 1] += vol * gradBuf[a].y * uElem;
                    rhsFull[3 * vid + 2] += vol * gradBuf[a].z * uElem;
                }
            }

            var rhsFree = new double[freeCount];
            for (int d = 0; d < ndof; ++d) if (freeMap[d] >= 0) rhsFree[freeMap[d]] = rhsFull[d];

            bool choleskyFailed = false;
            double[] SolveElasticDisplacements(double[] scaleE)
            {
                var chol = new SparseCholesky(freeCount);
                for (int c = 0; c < nt; ++c) {
                    double vol = tetVol[c];
                    if (vol <= 0.0) continue;
                    var props = c < tetProps.Count ? tetProps[c] : LayerPropsForClass(1);
                    double nu = Math.Clamp(props.PoissonRatio, 0.1, 0.45);
                    double e = props.YoungsKPa * scaleE[c];
                    double mu = e / (2.0 * (1.0 + nu));
                    double lam = e * nu / ((1.0 + nu) * (1.0 - 2.0 * nu));

                    Index4i t = mesh.Tets[c];
                    int[] nIds = { t.a, t.b, t.c, t.d };
                    for (int a = 0; a < 4; ++a) {
                        Vector3d ga = tetGrad[c, a];
                        for (int b = a; b < 4; ++b) {
                            Vector3d gb = tetGrad[c, b];
                            double dot = ga.Dot(gb);
                            for (int p = 0; p < 3; ++p) {
                                int qStart = (a == b) ? p : 0;
                                for (int q = qStart; q < 3; ++q) {
                                    int d1 = freeMap[3 * nIds[a] + p], d2 = freeMap[3 * nIds[b] + q];
                                    if (d1 < 0 || d2 < 0) continue;
                                    double ga_p = p == 0 ? ga.x : p == 1 ? ga.y : ga.z;
                                    double gb_q = q == 0 ? gb.x : q == 1 ? gb.y : gb.z;
                                    double ga_q = q == 0 ? ga.x : q == 1 ? ga.y : ga.z;
                                    double gb_p = p == 0 ? gb.x : p == 1 ? gb.y : gb.z;
                                    double val = vol * (lam * ga_p * gb_q + mu * (ga_q * gb_p + (p == q ? dot : 0.0)));
                                    chol.Add(d1, d2, val);
                                }
                            }
                        }
                    }
                }
                if (!chol.Factorize()) {
                    choleskyFailed = true;
                    return null;
                }
                var xFree = new double[freeCount];
                chol.Solve(rhsFree, xFree);
                var disp = new double[ndof];
                for (int d = 0; d < ndof; ++d) if (freeMap[d] >= 0) disp[d] = xFree[freeMap[d]];
                return disp;
            }

            (int yielded, double maxDisp) EvaluateTrial(double factor, out double[] nextScale)
            {
                nextScale = Enumerable.Repeat(1.0, nt).ToArray();
                double[] disp = SolveElasticDisplacements(nextScale);
                if (disp == null) return (nt, double.NaN);

                for (int sec = 0; sec < 2; ++sec) {
                    int yCount = 0;
                    for (int c = 0; c < nt; ++c) {
                        double vol = tetVol[c];
                        if (vol <= 0.0) continue;
                        Index4i t = mesh.Tets[c];
                        int[] nIds = { t.a, t.b, t.c, t.d };
                        double exx = 0, eyy = 0, ezz = 0, gxy = 0, gyz = 0, gzx = 0;
                        for (int a = 0; a < 4; ++a) {
                            Vector3d g = tetGrad[c, a];
                            double ux = disp[3 * nIds[a]], uy = disp[3 * nIds[a] + 1], uz = disp[3 * nIds[a] + 2];
                            exx += g.x * ux; eyy += g.y * uy; ezz += g.z * uz;
                            gxy += g.y * ux + g.x * uy; gyz += g.z * uy + g.y * uz; gzx += g.x * uz + g.z * ux;
                        }
                        var props = c < tetProps.Count ? tetProps[c] : LayerPropsForClass(1);
                        double nu = Math.Clamp(props.PoissonRatio, 0.1, 0.45);
                        double e = props.YoungsKPa * nextScale[c];
                        double mu = e / (2.0 * (1.0 + nu)), lam = e * nu / ((1.0 + nu) * (1.0 - 2.0 * nu));
                        double tr = exx + eyy + ezz;
                        double uElem = nodalPorePressureKPa != null
                            ? 0.25 * (nodalPorePressureKPa[t.a] + nodalPorePressureKPa[t.b] + nodalPorePressureKPa[t.c] + nodalPorePressureKPa[t.d])
                            : 0.0;

                        // Effective compression-positive stresses
                        double sxx = -(lam * tr + 2.0 * mu * exx);
                        double syy = -(lam * tr + 2.0 * mu * eyy);
                        double szz = -(lam * tr + 2.0 * mu * ezz);
                        double sxy = -mu * gxy, syz = -mu * gyz, szx = -mu * gzx;

                        double[] ev = new double[3];
                        Eigen3Symmetric(sxx, syy, szz, sxy, syz, szx, ev);
                        double s1 = ev[2] - uElem, s3 = ev[0] - uElem;
                        double tanPhiF = Math.Tan(props.FrictionDeg * Math.PI / 180.0) / Math.Max(0.1, factor);
                        double sinPhiF = tanPhiF / Math.Sqrt(1.0 + tanPhiF * tanPhiF);
                        double cosPhiF = 1.0 / Math.Sqrt(1.0 + tanPhiF * tanPhiF);
                        double cF = props.CohesionKPa / Math.Max(0.1, factor);

                        double fYield = 0.5 * (s1 - s3) - 0.5 * (s1 + s3) * sinPhiF - cF * cosPhiF;
                        if (fYield > 0.0) {
                            ++yCount;
                            double stressScale = Math.Max(1e-6, 1e-4 * props.YoungsKPa);
                            double overload = Math.Min(8.0, fYield / Math.Max(stressScale, 0.25 * (Math.Abs(s1) + Math.Abs(s3)) + cF));
                            nextScale[c] = Math.Max(0.05, 1.0 / (1.0 + 3.0 * overload));
                        }
                    }
                    if (sec == 0) {
                        disp = SolveElasticDisplacements(nextScale) ?? disp;
                        if (yCount == 0) break;
                    } else {
                        double maxD = 0.0;
                        for (int i = 0; i < nv; ++i) {
                            double d2 = disp[3 * i] * disp[3 * i] + disp[3 * i + 1] * disp[3 * i + 1] + disp[3 * i + 2] * disp[3 * i + 2];
                            if (d2 > maxD) maxD = d2;
                        }
                        return (yCount, Math.Sqrt(maxD));
                    }
                }
                double mD = 0.0;
                for (int i = 0; i < nv; ++i) {
                    double d2 = disp[3 * i] * disp[3 * i] + disp[3 * i + 1] * disp[3 * i + 1] + disp[3 * i + 2] * disp[3 * i + 2];
                    if (d2 > mD) mD = d2;
                }
                return (0, Math.Sqrt(mD));
            }

            var (_, refMaxD) = EvaluateTrial(0.1, out _);
            if (choleskyFailed || !double.IsFinite(refMaxD)) {
                sw.Stop();
                res.FactorizationFailed = true;
                res.Converged = false;
                res.Ok = false;
                res.StrengthReductionFactor = double.NaN;
                res.MaxDisplacementM = double.NaN;
                res.SolveMs = sw.Elapsed.TotalMilliseconds;
                res.Error = "FEM SSR Cholesky factorization failed (singular stiffness or degenerate elements).";
                return res;
            }
            double lo = 0.4, hi = 4.0;
            int failYieldThresh = Math.Max(2, (int)Math.Ceiling(nt * 0.22));
            int lastY = 0;
            double lastD = refMaxD;
            double dispLimit = Math.Max(0.0125 * spanZ, 2.5 * refMaxD);
            for (int iter = 0; iter < 10; ++iter) {
                double mid = 0.5 * (lo + hi);
                var (yCnt, md) = EvaluateTrial(mid, out _);
                if (choleskyFailed || !double.IsFinite(md)) {
                    sw.Stop();
                    res.FactorizationFailed = true;
                    res.Converged = false;
                    res.Ok = false;
                    res.StrengthReductionFactor = double.NaN;
                    res.MaxDisplacementM = double.NaN;
                    res.SolveMs = sw.Elapsed.TotalMilliseconds;
                    res.Error = $"FEM SSR Cholesky factorization failed at SSR trial {mid:F3}.";
                    return res;
                }
                bool unstable = yCnt >= failYieldThresh || md > dispLimit;
                if (unstable) hi = mid;
                else { lo = mid; lastY = yCnt; lastD = md; }
            }
            sw.Stop();
            res.StrengthReductionFactor = lo;
            res.YieldedTets = lastY;
            res.MaxDisplacementM = lastD;
            res.SolveMs = sw.Elapsed.TotalMilliseconds;
            res.Converged = true;
            res.Ok = true;
            return res;
        }


        /// <summary>
        /// Elasto-plastic strength reduction (Griffiths and Lane 1999): P1 tets, one elastic factorisation, initial-stress iteration with a return mapping,
        /// strength divided by the reduction factor F (c/F, tan phi/F), failure = no convergence of the stress iteration within <paramref name="maxIterations"/>,
        /// F by bisection. The yield surface is the Drucker-Prager cone matched to Mohr-Coulomb in plane strain with zero dilation (deviatoric flow); it is not a
        /// Mohr-Coulomb corner return and is exact for plane-strain-like slopes only. Boundary conditions as <see cref="EvaluateFemSsr"/>. NON-CERTIFIED.
        /// </summary>
        public static FemSsrResult EvaluateFemSsrElastoPlastic(
            TetMesh3 mesh, IReadOnlyList<GeotechLayerProps> tetProps, IReadOnlyList<double> nodalPorePressureKPa,
            int maxIterations = 1000, double residualTol = 1e-3, double fTol = 0.01, bool smoothVolumetricStrain = false)
        {
            var res = new FemSsrResult { TotalTets = mesh?.Tets.Count ?? 0, Method = "elasto-plastic" };
            if (mesh == null || mesh.Vertices.Count == 0 || mesh.Tets.Count == 0) { res.Error = "Empty tet mesh."; return res; }
            var sw = Stopwatch.StartNew();
            int nv = mesh.Vertices.Count, ndof = nv * 3, nt = mesh.Tets.Count;
            double x0 = double.MaxValue, x1 = double.MinValue, y0 = double.MaxValue, y1 = double.MinValue, z0 = double.MaxValue, zMax = double.MinValue;
            foreach (var v in mesh.Vertices) {
                if (v.x < x0) x0 = v.x; if (v.x > x1) x1 = v.x;
                if (v.y < y0) y0 = v.y; if (v.y > y1) y1 = v.y;
                if (v.z < z0) z0 = v.z; if (v.z > zMax) zMax = v.z;
            }
            double tolX = Math.Max(1e-9, (x1 - x0) * 0.02), tolY = Math.Max(1e-9, (y1 - y0) * 0.02), tolZ = Math.Max(1e-9, (zMax - z0) * 0.04);
            var freeMap = new int[ndof]; int freeCount = 0;
            for (int i = 0; i < nv; ++i) {
                Vector3d v = mesh.Vertices[i];
                bool fx = v.z <= z0 + tolZ || v.x <= x0 + tolX || v.x >= x1 - tolX;
                bool fy = v.z <= z0 + tolZ || v.y <= y0 + tolY || v.y >= y1 - tolY;
                bool fz = v.z <= z0 + tolZ;
                freeMap[3 * i] = fx ? -1 : freeCount++; freeMap[3 * i + 1] = fy ? -1 : freeCount++; freeMap[3 * i + 2] = fz ? -1 : freeCount++;
            }
            if (freeCount == 0) { res.Error = "No free DOFs after boundary constraints."; return res; }

            var opp = new (int i, int j, int k)[] { (1, 2, 3), (0, 2, 3), (0, 1, 3), (0, 1, 2) };
            var vol = new double[nt]; var grad = new Vector3d[nt, 4]; var rhsFull = new double[ndof];
            var lam = new double[nt]; var mu = new double[nt];
            var cohe = new double[nt]; var tanPhi = new double[nt];
            var pts = new Vector3d[4];
            for (int c = 0; c < nt; ++c) {
                Index4i t = mesh.Tets[c]; int[] ids = { t.a, t.b, t.c, t.d };
                for (int a = 0; a < 4; ++a) pts[a] = mesh.Vertices[ids[a]];
                double maxEdge = 0.0;
                for (int a = 0; a < 4; ++a) for (int b = a + 1; b < 4; ++b) maxEdge = Math.Max(maxEdge, pts[a].Distance(pts[b]));
                double e3 = maxEdge * maxEdge * maxEdge;
                double v6 = (pts[1] - pts[0]).Cross(pts[2] - pts[0]).Dot(pts[3] - pts[0]) / 6.0;
                if (e3 <= 0.0 || Math.Abs(v6) <= 1e-12 * e3) { res.DegenerateTetCount++; continue; }
                bool ok = true;
                for (int a = 0; a < 4; ++a) {
                    var (i, j, k) = opp[a];
                    Vector3d cp = (pts[j] - pts[i]).Cross(pts[k] - pts[i]);
                    double den = cp.Dot(pts[a] - pts[i]);
                    if (Math.Abs(den) <= 1e-12 * e3) { ok = false; break; }
                    grad[c, a] = cp / den;
                }
                if (!ok) { res.DegenerateTetCount++; continue; }
                vol[c] = Math.Abs(v6);
                var props = c < tetProps.Count ? tetProps[c] : LayerPropsForClass(1);
                double nu = Math.Clamp(props.PoissonRatio, 0.1, 0.45), e = props.YoungsKPa;
                mu[c] = e / (2.0 * (1.0 + nu)); lam[c] = e * nu / ((1.0 + nu) * (1.0 - 2.0 * nu));
                cohe[c] = props.CohesionKPa; tanPhi[c] = Math.Tan(props.FrictionDeg * Math.PI / 180.0);
                double uElem = 0.0;
                if (nodalPorePressureKPa != null) uElem = 0.25 * (nodalPorePressureKPa[t.a] + nodalPorePressureKPa[t.b] + nodalPorePressureKPa[t.c] + nodalPorePressureKPa[t.d]);
                for (int a = 0; a < 4; ++a) {
                    rhsFull[3 * ids[a] + 2] -= 0.25 * props.UnitWeightKNPerM3 * vol[c];
                    rhsFull[3 * ids[a]] += vol[c] * grad[c, a].x * uElem;
                    rhsFull[3 * ids[a] + 1] += vol[c] * grad[c, a].y * uElem;
                    rhsFull[3 * ids[a] + 2] += vol[c] * grad[c, a].z * uElem;
                }
            }
            double rhsNorm = 0.0;
            for (int d = 0; d < ndof; ++d) if (freeMap[d] >= 0) rhsNorm += rhsFull[d] * rhsFull[d];
            rhsNorm = Math.Sqrt(rhsNorm);

            var chol = new SparseCholesky(freeCount);
            for (int c = 0; c < nt; ++c) {
                if (vol[c] <= 0.0) continue;
                Index4i t = mesh.Tets[c]; int[] ids = { t.a, t.b, t.c, t.d };
                for (int a = 0; a < 4; ++a) {
                    Vector3d ga = grad[c, a];
                    for (int b = a; b < 4; ++b) {
                        Vector3d gb = grad[c, b]; double dot = ga.Dot(gb);
                        for (int p = 0; p < 3; ++p) for (int q = (a == b) ? p : 0; q < 3; ++q) {
                            int d1 = freeMap[3 * ids[a] + p], d2 = freeMap[3 * ids[b] + q];
                            if (d1 < 0 || d2 < 0) continue;
                            double gap = p == 0 ? ga.x : p == 1 ? ga.y : ga.z, gbq = q == 0 ? gb.x : q == 1 ? gb.y : gb.z;
                            double gaq = q == 0 ? ga.x : q == 1 ? ga.y : ga.z, gbp = p == 0 ? gb.x : p == 1 ? gb.y : gb.z;
                            chol.Add(d1, d2, vol[c] * (lam[c] * gap * gbq + mu[c] * (gaq * gbp + (p == q ? dot : 0.0))));
                        }
                    }
                }
            }
            if (!chol.Factorize()) { res.FactorizationFailed = true; res.Error = "FEM SSR Cholesky factorization failed (singular stiffness or degenerate elements)."; res.StrengthReductionFactor = double.NaN; return res; }

            var sig = new double[nt * 6]; var disp = new double[ndof]; var incr = new double[nt * 6]; var nodeTr = new double[nv]; var nodeVol = new double[nv];
            for (int c = 0; c < nt; ++c) { if (vol[c] <= 0.0) continue; Index4i t = mesh.Tets[c]; nodeVol[t.a] += vol[c]; nodeVol[t.b] += vol[c]; nodeVol[t.c] += vol[c]; nodeVol[t.d] += vol[c]; }
            var rFree = new double[freeCount]; var dFree = new double[freeCount]; var fInt = new double[ndof];
            bool Trial(double F, out int iters, out int yielded, out double maxDisp)
            {
                Array.Clear(sig, 0, sig.Length); Array.Clear(disp, 0, disp.Length);
                iters = 0; yielded = 0; maxDisp = 0.0;
                var alpha = new double[nt]; var kk = new double[nt];
                for (int c = 0; c < nt; ++c) {
                    double tp = tanPhi[c] / F, den = Math.Sqrt(9.0 + 12.0 * tp * tp);
                    alpha[c] = tp / den; kk[c] = 3.0 * (cohe[c] / F) / den;
                }
                for (int it = 1; it <= maxIterations; ++it) {
                    iters = it;
                    Array.Clear(fInt, 0, ndof);
                    for (int c = 0; c < nt; ++c) {
                        if (vol[c] <= 0.0) continue;
                        Index4i t = mesh.Tets[c]; int[] ids = { t.a, t.b, t.c, t.d }; int o = 6 * c;
                        for (int a = 0; a < 4; ++a) {
                            Vector3d g = grad[c, a]; double V = vol[c];
                            fInt[3 * ids[a]] += V * (sig[o] * g.x + sig[o + 3] * g.y + sig[o + 5] * g.z);
                            fInt[3 * ids[a] + 1] += V * (sig[o + 3] * g.x + sig[o + 1] * g.y + sig[o + 4] * g.z);
                            fInt[3 * ids[a] + 2] += V * (sig[o + 5] * g.x + sig[o + 4] * g.y + sig[o + 2] * g.z);
                        }
                    }
                    double rn = 0.0;
                    for (int d = 0; d < ndof; ++d) if (freeMap[d] >= 0) { double r = rhsFull[d] - fInt[d]; rFree[freeMap[d]] = r; rn += r * r; }
                    if (it > 1 && Math.Sqrt(rn) <= residualTol * Math.Max(rhsNorm, 1e-12)) {
                        double md = 0.0;
                        for (int i = 0; i < nv; ++i) md = Math.Max(md, disp[3 * i] * disp[3 * i] + disp[3 * i + 1] * disp[3 * i + 1] + disp[3 * i + 2] * disp[3 * i + 2]);
                        maxDisp = Math.Sqrt(md);
                        return true;
                    }
                    chol.Solve(rFree, dFree);
                    for (int d = 0; d < ndof; ++d) if (freeMap[d] >= 0) disp[d] += dFree[freeMap[d]];
                    yielded = 0;
                    // strain increments per tet; the volumetric part is replaced by the volume-weighted nodal average (counters P1 volumetric locking under isochoric plastic flow)
                    for (int c = 0; c < nt; ++c) {
                        if (vol[c] <= 0.0) continue;
                        Index4i t = mesh.Tets[c]; int[] ids = { t.a, t.b, t.c, t.d }; int o = 6 * c;
                        double exx = 0, eyy = 0, ezz = 0, gxy = 0, gyz = 0, gzx = 0;
                        for (int a = 0; a < 4; ++a) {
                            Vector3d g = grad[c, a];
                            int fx = freeMap[3 * ids[a]], fy = freeMap[3 * ids[a] + 1], fz = freeMap[3 * ids[a] + 2];
                            double ux = fx >= 0 ? dFree[fx] : 0.0, uy = fy >= 0 ? dFree[fy] : 0.0, uz = fz >= 0 ? dFree[fz] : 0.0;
                            exx += g.x * ux; eyy += g.y * uy; ezz += g.z * uz;
                            gxy += g.y * ux + g.x * uy; gyz += g.z * uy + g.y * uz; gzx += g.x * uz + g.z * ux;
                        }
                        incr[o] = exx; incr[o + 1] = eyy; incr[o + 2] = ezz; incr[o + 3] = gxy; incr[o + 4] = gyz; incr[o + 5] = gzx;
                    }
                    if (smoothVolumetricStrain) {
                        Array.Clear(nodeTr, 0, nv);
                        for (int c = 0; c < nt; ++c) {
                            if (vol[c] <= 0.0) continue;
                            Index4i t = mesh.Tets[c]; int o = 6 * c; double trc = incr[o] + incr[o + 1] + incr[o + 2];
                            nodeTr[t.a] += vol[c] * trc; nodeTr[t.b] += vol[c] * trc; nodeTr[t.c] += vol[c] * trc; nodeTr[t.d] += vol[c] * trc;
                        }
                        for (int i = 0; i < nv; ++i) nodeTr[i] = nodeVol[i] > 0.0 ? nodeTr[i] / nodeVol[i] : 0.0;
                        for (int c = 0; c < nt; ++c) {
                            if (vol[c] <= 0.0) continue;
                            Index4i t = mesh.Tets[c]; int o = 6 * c;
                            double trc = incr[o] + incr[o + 1] + incr[o + 2], trBar = 0.25 * (nodeTr[t.a] + nodeTr[t.b] + nodeTr[t.c] + nodeTr[t.d]);
                            double sh = (trBar - trc) / 3.0; incr[o] += sh; incr[o + 1] += sh; incr[o + 2] += sh;
                        }
                    }
                    for (int c = 0; c < nt; ++c) {
                        if (vol[c] <= 0.0) continue;
                        int o = 6 * c;
                        double exx = incr[o], eyy = incr[o + 1], ezz = incr[o + 2], gxy = incr[o + 3], gyz = incr[o + 4], gzx = incr[o + 5];
                        double tr = exx + eyy + ezz;
                        sig[o] += lam[c] * tr + 2.0 * mu[c] * exx; sig[o + 1] += lam[c] * tr + 2.0 * mu[c] * eyy; sig[o + 2] += lam[c] * tr + 2.0 * mu[c] * ezz;
                        sig[o + 3] += mu[c] * gxy; sig[o + 4] += mu[c] * gyz; sig[o + 5] += mu[c] * gzx;
                        // return mapping, tension positive: f = sqrt(J2) + 3 alpha p - k, flow deviatoric (psi = 0)
                        double p = (sig[o] + sig[o + 1] + sig[o + 2]) / 3.0;
                        double s0 = sig[o] - p, s1 = sig[o + 1] - p, s2 = sig[o + 2] - p, s3 = sig[o + 3], s4 = sig[o + 4], s5 = sig[o + 5];
                        double q = Math.Sqrt(Math.Max(0.0, 0.5 * (s0 * s0 + s1 * s1 + s2 * s2) + s3 * s3 + s4 * s4 + s5 * s5));
                        double target = kk[c] - 3.0 * alpha[c] * p;
                        if (q > target) {
                            ++yielded;
                            if (target < 0.0 && alpha[c] > 0.0) { p = kk[c] / (3.0 * alpha[c]); sig[o] = sig[o + 1] = sig[o + 2] = p; sig[o + 3] = sig[o + 4] = sig[o + 5] = 0.0; }
                            else {
                                double f = Math.Max(0.0, target) / q;
                                sig[o] = p + s0 * f; sig[o + 1] = p + s1 * f; sig[o + 2] = p + s2 * f; sig[o + 3] = s3 * f; sig[o + 4] = s4 * f; sig[o + 5] = s5 * f;
                            }
                        }
                    }
                }
                return false;
            }

            double lo = 0.2, hi = 8.0;
            if (!Trial(lo, out int itLo, out int yLo, out double dLo)) {
                res.Error = $"Does not converge even at F = {lo}"; res.StrengthReductionFactor = lo; res.Iterations = itLo; res.SolveMs = sw.Elapsed.TotalMilliseconds; return res;
            }
            int lastY = yLo; double lastD = dLo, lastIt = itLo;
            if (Trial(hi, out int itHi, out int yHi, out double dHi)) {   // the bracket must contain the failure: stable even at the upper bound
                sw.Stop(); res.StrengthReductionFactor = hi; res.YieldedTets = yHi; res.MaxDisplacementM = dHi; res.Iterations = itHi; res.SolveMs = sw.Elapsed.TotalMilliseconds;
                res.Converged = true; res.Ok = true; res.Error = $"stable at the upper bound F = {hi}; the factor is only a lower bound"; return res;
            }
            while (hi - lo > fTol) {
                double mid = 0.5 * (lo + hi);
                if (Trial(mid, out int it, out int y, out double md)) { lo = mid; lastY = y; lastD = md; lastIt = it; }
                else hi = mid;
            }
            sw.Stop();
            res.StrengthReductionFactor = lo; res.YieldedTets = lastY; res.MaxDisplacementM = lastD; res.Iterations = (int)lastIt;
            res.SolveMs = sw.Elapsed.TotalMilliseconds; res.Converged = true; res.Ok = true;
            return res;
        }


        static readonly (int a, int b)[] P2Edges = { (0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3) };

        /// <summary> Rankine tension cut-off (docs section 21, opt-in): the tensile principal stresses of the stress at <paramref name="o"/> (xx yy zz xy yz zx, tension positive) are set to zero, the compressive ones are kept. </summary>
        /// <summary> diagnostic only (docs section 21): do not clamp the mean stress at the Drucker-Prager apex (the deviatoric stress is still returned to zero); set by the probe, reset to false after it </summary>
        internal static bool ExperimentNoApexClamp;

        internal static void ClipTensionToZero(double[] sig, int o)
        {
            double pm = (sig[o] + sig[o + 1] + sig[o + 2]) / 3.0, s0 = sig[o] - pm, s1 = sig[o + 1] - pm, s2 = sig[o + 2] - pm;
            double j2 = 0.5 * (s0 * s0 + s1 * s1 + s2 * s2) + sig[o + 3] * sig[o + 3] + sig[o + 4] * sig[o + 4] + sig[o + 5] * sig[o + 5];
            if (pm + 1.1547005383792515 * Math.Sqrt(Math.Max(0.0, j2)) <= 0.0) return;   // no tensile principal stress possible
            var A = new double[3, 3] { { sig[o], sig[o + 3], sig[o + 5] }, { sig[o + 3], sig[o + 1], sig[o + 4] }, { sig[o + 5], sig[o + 4], sig[o + 2] } };
            var V = new double[3, 3] { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
            for (int sweep = 0; sweep < 20; sweep++)
            {
                double off = A[0, 1] * A[0, 1] + A[0, 2] * A[0, 2] + A[1, 2] * A[1, 2];
                if (off < 1e-24 * (1.0 + A[0, 0] * A[0, 0] + A[1, 1] * A[1, 1] + A[2, 2] * A[2, 2])) break;
                for (int pp = 0; pp < 2; pp++) for (int q = pp + 1; q < 3; q++)
                {
                    if (Math.Abs(A[pp, q]) < 1e-300) continue;
                    double th = (A[q, q] - A[pp, pp]) / (2.0 * A[pp, q]), t = Math.Sign(th == 0.0 ? 1.0 : th) / (Math.Abs(th) + Math.Sqrt(th * th + 1.0)), c = 1.0 / Math.Sqrt(t * t + 1.0), sn = t * c;
                    for (int r = 0; r < 3; r++) { double a1 = A[r, pp], a2 = A[r, q]; A[r, pp] = c * a1 - sn * a2; A[r, q] = sn * a1 + c * a2; }
                    for (int r = 0; r < 3; r++) { double a1 = A[pp, r], a2 = A[q, r]; A[pp, r] = c * a1 - sn * a2; A[q, r] = sn * a1 + c * a2; }
                    for (int r = 0; r < 3; r++) { double v1 = V[r, pp], v2 = V[r, q]; V[r, pp] = c * v1 - sn * v2; V[r, q] = sn * v1 + c * v2; }
                }
            }
            double[] lam = { Math.Min(A[0, 0], 0.0), Math.Min(A[1, 1], 0.0), Math.Min(A[2, 2], 0.0) };
            double Comp(int i, int j) { double sum = 0.0; for (int k = 0; k < 3; k++) sum += lam[k] * V[i, k] * V[j, k]; return sum; }
            sig[o] = Comp(0, 0); sig[o + 1] = Comp(1, 1); sig[o + 2] = Comp(2, 2); sig[o + 3] = Comp(0, 1); sig[o + 4] = Comp(1, 2); sig[o + 5] = Comp(0, 2);
        }

        /// <summary> the cap rules of the P2 solver: refused if a trial ended at the cap or the last converged trial used more than 90 % of its cap; limited (flagged) above 75 % </summary>
        public static (bool refused, bool limited) ClassifyCapUse(int lastConvergedIterations, int capOfThatTrial, bool anyCapFailure)
        {
            bool refused = anyCapFailure || lastConvergedIterations > 0.9 * capOfThatTrial;
            return (refused, refused || lastConvergedIterations > 0.75 * capOfThatTrial);
        }

        /// <summary> B-bar strain-displacement block (6 x 3, rows xx yy zz xy yz zx with engineering shear) of one node at one Gauss point: the standard block with its volumetric part replaced by the
        /// element average (<paramref name="mm"/> = mean of the node's shape-function gradient over the Gauss points). Tests: docs/internal/design/GEOTECH_ORACLES.md section 18. </summary>
        internal static void VolumetricAverageB(Vector3d d, Vector3d mm, double[] B, double theta = 1.0)
        {
            if (theta != 1.0) mm = d + (mm - d) * theta;   // blend: theta = 1 full average, theta = 0 the standard block
            double dx = (mm.x - d.x) / 3.0, dy = (mm.y - d.y) / 3.0, dz = (mm.z - d.z) / 3.0;
            B[0] = d.x + dx; B[1] = dy; B[2] = dz;
            B[3] = dx; B[4] = d.y + dy; B[5] = dz;
            B[6] = dx; B[7] = dy; B[8] = d.z + dz;
            B[9] = d.y; B[10] = d.x; B[11] = 0.0;
            B[12] = 0.0; B[13] = d.z; B[14] = d.y;
            B[15] = d.z; B[16] = 0.0; B[17] = d.x;
        }

        /// <summary>
        /// Same strength reduction as <see cref="EvaluateFemSsrElastoPlastic"/> with quadratic (10-node) tets and a 4-point Gauss rule, which are much less prone to the
        /// volumetric locking of P1 tets under isochoric plastic flow. The mid-edge nodes are added here; the input mesh stays P1. NON-CERTIFIED.
        /// Failure of a trial = no convergence (docs/internal/design/GEOTECH_ORACLES.md sections 6, 14, 15), decided by (a) criterion B when <paramref name="failureDisplacementFactor"/> &gt; 0
        /// (every 50 iterations: increments of the max displacement stop decaying, or its geometric extrapolation exceeds that factor times the elastic displacement), (b) the stall rule
        /// when <paramref name="stallRule"/>, (c) the iteration cap. A trial ended by the cap alone is retried once with <paramref name="capRaiseFactor"/> times the cap. The result is refused
        /// (<c>Ok = false</c>) if a trial still ended at the cap or the last converged trial needed more than 90 % of its cap, and flagged <c>IterationLimited</c> above 75 %: a cap must not
        /// lower the factor silently. <paramref name="volumetricAverage"/> (docs section 18, default off) replaces the volumetric strain of each element by its average over the 4 Gauss points in the stiffness, the strain and the internal force (B-bar, Hughes 1980); it is the locking test, not a default. <paramref name="nodalVolumetric"/> (docs section 26, default off) is the mixed u-p form with a continuous linear (vertex) pressure p (Taylor-Hood P2/P1): the mean-stress increment at the Gauss points is the interpolation of the vertex field p with (integral N_i N_j / K) p_j = integral N_i div du (stiffness-weighted L2 projection, consistent mass), the deviatoric part is standard; in the internal force the mean stress is replaced by the same weighted projection of the Gauss-point mean stress. The elastic matrix (dev part standard, volumetric part the lumped vertex energy with the harmonic-mean bulk modulus, times 3.125) is only the iteration matrix, the fixed point is defined by the strain and force operators. The behaviour before section 14 is <c>(..., stallRule: true, failureDisplacementFactor: 0, capRaiseFactor: 1)</c>, except that cap-ended trials are now refused.
        /// </summary>
        public static FemSsrResult EvaluateFemSsrElastoPlasticP2(
            TetMesh3 mesh, IReadOnlyList<GeotechLayerProps> tetProps, IReadOnlyList<double> nodalPorePressureKPa,
            int maxIterations = 1000, double residualTol = 1e-3, double fTol = 0.01, bool stallRule = false, double failureDisplacementFactor = 50.0, int capRaiseFactor = 4, double singleTrialFactor = 0.0, Action<string> trace = null, bool tensionCutoff = false, bool volumetricAverage = false, double volumetricWeight = 1.0, bool nodalVolumetric = false)
        {
            var res = new FemSsrResult { TotalTets = mesh?.Tets.Count ?? 0, Method = nodalVolumetric ? "elasto-plastic-p2-vol-nodal" : volumetricAverage ? "elasto-plastic-p2-vol-avg" : "elasto-plastic-p2" };
            if (nodalVolumetric && volumetricAverage) { res.Error = "nodalVolumetric and volumetricAverage exclude each other."; return res; }
            if (volumetricAverage && nodalPorePressureKPa != null) { res.Error = "volumetricAverage does not support pore pressure yet."; return res; }
            if (mesh == null || mesh.Vertices.Count == 0 || mesh.Tets.Count == 0) { res.Error = "Empty tet mesh."; return res; }
            var sw = Stopwatch.StartNew();
            int nt = mesh.Tets.Count;
            // P2 nodes: the vertices, then one node per edge
            var pos = new List<Vector3d>(mesh.Vertices);
            var edgeNode = new Dictionary<long, int>();
            var conn = new int[nt * 10];
            for (int c = 0; c < nt; ++c) {
                Index4i t = mesh.Tets[c]; int[] v = { t.a, t.b, t.c, t.d };
                for (int k = 0; k < 4; ++k) conn[10 * c + k] = v[k];
                for (int e = 0; e < 6; ++e) {
                    int i = v[P2Edges[e].a], j = v[P2Edges[e].b]; int eLo = Math.Min(i, j), eHi = Math.Max(i, j); long key = ((long)eLo << 32) | (uint)eHi;
                    if (!edgeNode.TryGetValue(key, out int id)) { id = pos.Count; edgeNode[key] = id; pos.Add(0.5 * (pos[eLo] + pos[eHi])); }
                    conn[10 * c + 4 + e] = id;
                }
            }
            int nn = pos.Count, ndof = nn * 3;
            double x0 = double.MaxValue, x1 = double.MinValue, y0 = double.MaxValue, y1 = double.MinValue, z0 = double.MaxValue, zMax = double.MinValue;
            foreach (var v in mesh.Vertices) {
                if (v.x < x0) x0 = v.x; if (v.x > x1) x1 = v.x;
                if (v.y < y0) y0 = v.y; if (v.y > y1) y1 = v.y;
                if (v.z < z0) z0 = v.z; if (v.z > zMax) zMax = v.z;
            }
            double tolX = Math.Max(1e-9, (x1 - x0) * 0.02), tolY = Math.Max(1e-9, (y1 - y0) * 0.02), tolZ = Math.Max(1e-9, (zMax - z0) * 0.04);
            var freeMap = new int[ndof]; int freeCount = 0;
            var hookPrescribed = SolverTestHooks.Prescribed; double[] prescVal = hookPrescribed != null ? new double[ndof] : null;
            int[] identityMap = null; if (prescVal != null) { identityMap = new int[ndof]; for (int d = 0; d < ndof; ++d) identityMap[d] = d; }
            for (int i = 0; i < nn; ++i) {
                Vector3d v = pos[i];
                bool fx = v.z <= z0 + tolZ || v.x <= x0 + tolX || v.x >= x1 - tolX;
                bool fy = v.z <= z0 + tolZ || v.y <= y0 + tolY || v.y >= y1 - tolY;
                bool fz = v.z <= z0 + tolZ;
                if (hookPrescribed != null) { var pv = hookPrescribed(v); fx = fy = fz = pv.HasValue; if (pv.HasValue) { prescVal[3 * i] = pv.Value.x; prescVal[3 * i + 1] = pv.Value.y; prescVal[3 * i + 2] = pv.Value.z; } }
                freeMap[3 * i] = fx ? -1 : freeCount++; freeMap[3 * i + 1] = fy ? -1 : freeCount++; freeMap[3 * i + 2] = fz ? -1 : freeCount++;
            }
            if (freeCount == 0) { res.Error = "No free DOFs after boundary constraints."; return res; }

            // 4-point rule: barycentric (a, b, b, b) and permutations, weight V/4 each
            const double ga = 0.5854101966249685, gb = 0.1381966011250105;
            var gl = new double[4, 4];
            for (int g = 0; g < 4; ++g) for (int k = 0; k < 4; ++k) gl[g, k] = g == k ? ga : gb;
            var shape = new double[4, 10];
            for (int g = 0; g < 4; ++g) {
                for (int k = 0; k < 4; ++k) shape[g, k] = gl[g, k] * (2.0 * gl[g, k] - 1.0);
                for (int e = 0; e < 6; ++e) shape[g, 4 + e] = 4.0 * gl[g, P2Edges[e].a] * gl[g, P2Edges[e].b];
            }
            var opp = new (int i, int j, int k)[] { (1, 2, 3), (0, 2, 3), (0, 1, 3), (0, 1, 2) };
            var vol = new double[nt]; var dN = new Vector3d[nt * 40];    // [c, g, node]
            var lam = new double[nt]; var mu = new double[nt]; var cohe = new double[nt]; var tanPhi = new double[nt];
            var rhsFull = new double[ndof]; var gradL = new Vector3d[4]; var pts = new Vector3d[4];
            for (int c = 0; c < nt; ++c) {
                for (int a = 0; a < 4; ++a) pts[a] = mesh.Vertices[conn[10 * c + a]];
                double maxEdge = 0.0;
                for (int a = 0; a < 4; ++a) for (int b = a + 1; b < 4; ++b) maxEdge = Math.Max(maxEdge, pts[a].Distance(pts[b]));
                double e3 = maxEdge * maxEdge * maxEdge;
                double v6 = (pts[1] - pts[0]).Cross(pts[2] - pts[0]).Dot(pts[3] - pts[0]) / 6.0;
                if (e3 <= 0.0 || Math.Abs(v6) <= 1e-12 * e3) { res.DegenerateTetCount++; continue; }
                bool ok = true;
                for (int a = 0; a < 4; ++a) {
                    var (i, j, k) = opp[a];
                    Vector3d cp = (pts[j] - pts[i]).Cross(pts[k] - pts[i]);
                    double den = cp.Dot(pts[a] - pts[i]);
                    if (Math.Abs(den) <= 1e-12 * e3) { ok = false; break; }
                    gradL[a] = cp / den;
                }
                if (!ok) { res.DegenerateTetCount++; continue; }
                vol[c] = Math.Abs(v6);
                var props = c < tetProps.Count ? tetProps[c] : LayerPropsForClass(1);
                double nu = Math.Clamp(props.PoissonRatio, 0.1, SolverTestHooks.PoissonMax), E = props.YoungsKPa;
                mu[c] = E / (2.0 * (1.0 + nu)); lam[c] = E * nu / ((1.0 + nu) * (1.0 - 2.0 * nu));
                cohe[c] = props.CohesionKPa; tanPhi[c] = Math.Tan(props.FrictionDeg * Math.PI / 180.0);
                for (int g = 0; g < 4; ++g) {
                    double wg = 0.25 * vol[c], uG = 0.0;
                    if (nodalPorePressureKPa != null) for (int k = 0; k < 4; ++k) uG += gl[g, k] * nodalPorePressureKPa[conn[10 * c + k]];
                    for (int k = 0; k < 4; ++k) dN[c * 40 + g * 10 + k] = (4.0 * gl[g, k] - 1.0) * gradL[k];
                    for (int e = 0; e < 6; ++e) { int i = P2Edges[e].a, j = P2Edges[e].b; dN[c * 40 + g * 10 + 4 + e] = 4.0 * (gl[g, i] * gradL[j] + gl[g, j] * gradL[i]); }
                    for (int a = 0; a < 10; ++a) {
                        int node = conn[10 * c + a]; Vector3d d = dN[c * 40 + g * 10 + a];
                        rhsFull[3 * node + 2] -= wg * props.UnitWeightKNPerM3 * shape[g, a];
                        rhsFull[3 * node] += wg * d.x * uG; rhsFull[3 * node + 1] += wg * d.y * uG; rhsFull[3 * node + 2] += wg * d.z * uG;
                    }
                }
            }
            var mAvg = volumetricAverage ? new Vector3d[nt * 10] : null;   // element-average gradient of every shape function (the volumetric part of B-bar)
            if (volumetricAverage)
                for (int c = 0; c < nt; ++c) { if (vol[c] <= 0.0) continue; for (int a = 0; a < 10; ++a) { Vector3d s = Vector3d.Zero; for (int g = 0; g < 4; ++g) s += dN[c * 40 + g * 10 + a]; mAvg[c * 10 + a] = s * 0.25; } }
            void BBar(Vector3d d, Vector3d mm, double[] B) => VolumetricAverageB(d, mm, B, volumetricWeight);
            double[] mV = null, kbV = null, qV = null, wV = null, wRaw = null, pSol = null, sbar = null, sigEff = null; SparseCholesky mChol = null;
            if (nodalVolumetric) {
                int nv = mesh.Vertices.Count; mV = new double[nv]; kbV = new double[nv]; qV = new double[nv]; wV = new double[nv]; wRaw = new double[nv]; pSol = new double[nv]; sbar = new double[nt * 4]; sigEff = new double[nt * 24];
                for (int c = 0; c < nt; ++c) { if (vol[c] <= 0.0) continue; for (int k = 0; k < 4; ++k) { int v = conn[10 * c + k]; mV[v] += 0.25 * vol[c]; kbV[v] += 0.25 * vol[c] / (lam[c] + 2.0 * mu[c] / 3.0); } }
                for (int v = 0; v < nv; ++v) if (mV[v] > 0.0) kbV[v] = mV[v] / kbV[v];   // harmonic mean of the bulk modulus over the patch
                // consistent P1 mass matrix of the vertex field (the L2 projection onto continuous P1 reproduces linear fields exactly, the lumped one does not)
                mChol = new SparseCholesky(nv);
                for (int c = 0; c < nt; ++c) { if (vol[c] <= 0.0) continue; for (int a2 = 0; a2 < 4; ++a2) for (int b2 = a2; b2 < 4; ++b2) mChol.Add(conn[10 * c + a2], conn[10 * c + b2], vol[c] / ((lam[c] + 2.0 * mu[c] / 3.0) * (a2 == b2 ? 10.0 : 20.0))); }
                if (!mChol.Factorize()) { res.FactorizationFailed = true; res.Error = "vertex mass matrix factorization failed"; return res; }
            }
            double rhsNorm = 0.0;
            for (int d = 0; d < ndof; ++d) if (freeMap[d] >= 0) rhsNorm += rhsFull[d] * rhsFull[d];
            rhsNorm = Math.Sqrt(rhsNorm);

            var chol = new SparseCholesky(freeCount);
            for (int c = 0; c < nt; ++c) {
                if (vol[c] <= 0.0) continue;
                for (int a = 0; a < 10; ++a)
                    for (int b = a; b < 10; ++b) {
                        double[] blk = new double[9];
                        for (int g = 0; g < 4; ++g) {
                            if (volumetricAverage) {
                                var Ba = new double[18]; var Bb = new double[18];
                                BBar(dN[c * 40 + g * 10 + a], mAvg[c * 10 + a], Ba); BBar(dN[c * 40 + g * 10 + b], mAvg[c * 10 + b], Bb);
                                double w2 = 0.25 * vol[c], l2 = lam[c], m2 = mu[c];
                                for (int p = 0; p < 3; ++p) for (int q = 0; q < 3; ++q) {
                                    double s = 0.0;
                                    // D: normal block lam + 2 mu on the diagonal, shear mu
                                    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) s += Ba[3 * i + p] * (l2 + (i == j ? 2.0 * m2 : 0.0)) * Bb[3 * j + q];
                                    for (int i = 3; i < 6; ++i) s += Ba[3 * i + p] * m2 * Bb[3 * i + q];
                                    blk[3 * p + q] += w2 * s;
                                }
                                continue;
                            }
                            Vector3d da = dN[c * 40 + g * 10 + a], db = dN[c * 40 + g * 10 + b]; double dot = da.Dot(db), wg = 0.25 * vol[c];
                            for (int p = 0; p < 3; ++p) for (int q = 0; q < 3; ++q) {
                                double gap = p == 0 ? da.x : p == 1 ? da.y : da.z, gbq = q == 0 ? db.x : q == 1 ? db.y : db.z;
                                double gaq = q == 0 ? da.x : q == 1 ? da.y : da.z, gbp = p == 0 ? db.x : p == 1 ? db.y : db.z;
                                blk[3 * p + q] += wg * ((nodalVolumetric ? -2.0 * mu[c] / 3.0 : lam[c]) * gap * gbq + mu[c] * (gaq * gbp + (p == q ? dot : 0.0)));
                            }
                        }
                        for (int p = 0; p < 3; ++p) for (int q = (a == b) ? p : 0; q < 3; ++q) {
                            int d1 = freeMap[3 * conn[10 * c + a] + p], d2 = freeMap[3 * conn[10 * c + b] + q];
                            if (d1 < 0 || d2 < 0) continue;
                            chol.Add(d1, d2, blk[3 * p + q]);
                        }
                    }
            }
            if (nodalVolumetric) {   // lumped vertex volumetric energy: sum_i kb_i m_i (G_i u)^2 / 2, G_i u = w_i
                int nv = mesh.Vertices.Count; var adj = new List<(int c, int k)>[nv];
                for (int c = 0; c < nt; ++c) { if (vol[c] <= 0.0) continue; for (int k = 0; k < 4; ++k) { int v = conn[10 * c + k]; (adj[v] ??= new List<(int, int)>()).Add((c, k)); } }
                var row = new Dictionary<int, double>();
                for (int v = 0; v < nv; ++v) {
                    if (adj[v] == null || mV[v] <= 0.0) continue;
                    row.Clear();
                    foreach (var (c, k) in adj[v])
                        for (int g = 0; g < 4; ++g) {
                            double wgk = 0.25 * vol[c] * gl[g, k] / mV[v];
                            for (int a2 = 0; a2 < 10; ++a2) {
                                Vector3d d = dN[c * 40 + g * 10 + a2]; int node = conn[10 * c + a2];
                                int f0 = freeMap[3 * node], f1 = freeMap[3 * node + 1], f2 = freeMap[3 * node + 2];
                                if (f0 >= 0) row[f0] = (row.TryGetValue(f0, out double r0) ? r0 : 0.0) + wgk * d.x;
                                if (f1 >= 0) row[f1] = (row.TryGetValue(f1, out double r1) ? r1 : 0.0) + wgk * d.y;
                                if (f2 >= 0) row[f2] = (row.TryGetValue(f2, out double r2) ? r2 : 0.0) + wgk * d.z;
                            }
                        }
                    var keys = row.Keys.ToArray(); double coef = 3.125 * kbV[v] * mV[v];   // iteration matrix only: the stiffness-weighted consistent projection lies between 1 and 5 times the lumped one (harmonic-mean bulk modulus), so the Richardson spectrum of the volumetric part is [0.32, 1.6] for any material contrast (docs 26.2)
                    for (int u1 = 0; u1 < keys.Length; ++u1) for (int u2 = u1; u2 < keys.Length; ++u2) chol.Add(keys[u1], keys[u2], coef * row[keys[u1]] * row[keys[u2]]);
                }
            }
            if (!chol.Factorize()) { res.FactorizationFailed = true; res.Error = "FEM SSR Cholesky factorization failed (singular stiffness or degenerate elements)."; res.StrengthReductionFactor = double.NaN; return res; }

            var sig = new double[nt * 24]; var disp = new double[ndof];
            var rFree = new double[freeCount]; var dFree = new double[freeCount]; var fInt = new double[ndof]; var elemF = new double[nt * 30];
            int capNow = maxIterations; bool capHit = false;
            int apexCount = 0;
            bool TrialOnce(double F, out int iters, out int yielded, out double maxDisp)
            {
                Array.Clear(sig, 0, sig.Length); Array.Clear(disp, 0, disp.Length);
                iters = 0; yielded = 0; maxDisp = 0.0; double rnMark = double.MaxValue;
                double sEl = 0.0; var sHist = new List<double>();   // criterion B (docs section 14), only used when failureDisplacementFactor > 0
                var alpha = new double[nt]; var kk = new double[nt];
                for (int c = 0; c < nt; ++c) { double tp = tanPhi[c] / F, den = Math.Sqrt(9.0 + 12.0 * tp * tp); alpha[c] = tp / den; kk[c] = 3.0 * (cohe[c] / F) / den; }
                int StressPass(int[] fm, double[] inc, int it) {
                    if (nodalVolumetric) {
                        Array.Clear(wRaw, 0, wRaw.Length);
                        for (int c = 0; c < nt; ++c) {
                            if (vol[c] <= 0.0) continue;
                            for (int g = 0; g < 4; ++g) {
                                double dv = 0.0;
                                for (int a2 = 0; a2 < 10; ++a2) {
                                    Vector3d d = dN[c * 40 + g * 10 + a2]; int node = conn[10 * c + a2];
                                    int f0 = fm[3 * node], f1 = fm[3 * node + 1], f2 = fm[3 * node + 2];
                                    dv += (f0 >= 0 ? d.x * inc[f0] : 0.0) + (f1 >= 0 ? d.y * inc[f1] : 0.0) + (f2 >= 0 ? d.z * inc[f2] : 0.0);
                                }
                                for (int k = 0; k < 4; ++k) wRaw[conn[10 * c + k]] += 0.25 * vol[c] * gl[g, k] * dv;
                            }
                        }
                        mChol.Solve(wRaw, wV);
                    }
                    int yieldedNow = 0;
                    System.Threading.Tasks.Parallel.For(0, nt, c => {
                        if (vol[c] <= 0.0) return;
                        int yLocal = 0;
                        for (int g = 0; g < 4; ++g) {
                            int o = (c * 4 + g) * 6;
                            double exx = 0, eyy = 0, ezz = 0, gxy = 0, gyz = 0, gzx = 0;
                            for (int a = 0; a < 10; ++a) {
                                Vector3d d = dN[c * 40 + g * 10 + a]; int node = conn[10 * c + a];
                                int fx = fm[3 * node], fy = fm[3 * node + 1], fz = fm[3 * node + 2];
                                double ux = fx >= 0 ? inc[fx] : 0.0, uy = fy >= 0 ? inc[fy] : 0.0, uz = fz >= 0 ? inc[fz] : 0.0;
                                if (volumetricAverage) {
                                    var Bs = new double[18]; BBar(d, mAvg[c * 10 + a], Bs);
                                    exx += Bs[0] * ux + Bs[1] * uy + Bs[2] * uz; eyy += Bs[3] * ux + Bs[4] * uy + Bs[5] * uz; ezz += Bs[6] * ux + Bs[7] * uy + Bs[8] * uz;
                                    gxy += Bs[9] * ux + Bs[10] * uy; gyz += Bs[13] * uy + Bs[14] * uz; gzx += Bs[15] * ux + Bs[17] * uz;
                                    continue;
                                }
                                exx += d.x * ux; eyy += d.y * uy; ezz += d.z * uz;
                                gxy += d.y * ux + d.x * uy; gyz += d.z * uy + d.y * uz; gzx += d.x * uz + d.z * ux;
                            }
                            double tr = exx + eyy + ezz;
                            if (nodalVolumetric) {
                                double trT = 0.0; for (int k = 0; k < 4; ++k) trT += gl[g, k] * wV[conn[10 * c + k]];
                                double tr3 = tr / 3.0;   // trT is the mean-stress increment itself (the stiffness-weighted projection of div du), not a strain
                                sig[o] += trT + 2.0 * mu[c] * (exx - tr3); sig[o + 1] += trT + 2.0 * mu[c] * (eyy - tr3); sig[o + 2] += trT + 2.0 * mu[c] * (ezz - tr3);
                            } else { sig[o] += lam[c] * tr + 2.0 * mu[c] * exx; sig[o + 1] += lam[c] * tr + 2.0 * mu[c] * eyy; sig[o + 2] += lam[c] * tr + 2.0 * mu[c] * ezz; }
                            sig[o + 3] += mu[c] * gxy; sig[o + 4] += mu[c] * gyz; sig[o + 5] += mu[c] * gzx;
                            if (tensionCutoff) ClipTensionToZero(sig, o);
                            double p = (sig[o] + sig[o + 1] + sig[o + 2]) / 3.0;
                            double s0 = sig[o] - p, s1 = sig[o + 1] - p, s2 = sig[o + 2] - p, s3 = sig[o + 3], s4 = sig[o + 4], s5 = sig[o + 5];
                            double q = Math.Sqrt(Math.Max(0.0, 0.5 * (s0 * s0 + s1 * s1 + s2 * s2) + s3 * s3 + s4 * s4 + s5 * s5));
                            double target = kk[c] - 3.0 * alpha[c] * p;
                            if (q > target) {
                                ++yLocal;
                                if (target < 0.0 && alpha[c] > 0.0 && trace != null) System.Threading.Interlocked.Increment(ref apexCount);
                                if (target < 0.0 && alpha[c] > 0.0 && !ExperimentNoApexClamp) { p = kk[c] / (3.0 * alpha[c]); sig[o] = sig[o + 1] = sig[o + 2] = p; sig[o + 3] = sig[o + 4] = sig[o + 5] = 0.0; }
                                else { double f = Math.Max(0.0, target) / q; sig[o] = p + s0 * f; sig[o + 1] = p + s1 * f; sig[o + 2] = p + s2 * f; sig[o + 3] = s3 * f; sig[o + 4] = s4 * f; sig[o + 5] = s5 * f; }
                            }
                        }
                        if (yLocal > 0 && trace != null && (it == 50 || it == 100)) { var p0 = mesh.Vertices[conn[10 * c]]; var p1 = mesh.Vertices[conn[10 * c + 1]]; var p2 = mesh.Vertices[conn[10 * c + 2]]; var p3 = mesh.Vertices[conn[10 * c + 3]]; trace($"yielded it {it} tet {c}: centroid ({(p0.x + p1.x + p2.x + p3.x) / 4:F2}, {(p0.y + p1.y + p2.y + p3.y) / 4:F2}, {(p0.z + p1.z + p2.z + p3.z) / 4:F2}) points {yLocal} vol {vol[c]:E2} apexReturnsSoFar {apexCount}"); }
                        if (yLocal > 0) System.Threading.Interlocked.Add(ref yieldedNow, yLocal);
                    });
                    return yieldedNow;
                }
                if (prescVal != null) {   // test hook (docs 26.3): the prescribed boundary displacement is applied first and its elastic stress is the initial stress
                    Array.Copy(prescVal, disp, ndof);
                    StressPass(identityMap, prescVal, 0);
                }
                double refNorm = rhsNorm;
                for (int it = 1; it <= capNow; ++it) {
                    iters = it;
                    Array.Clear(fInt, 0, ndof);
                    var sf = sig;
                    if (nodalVolumetric) {
                        Array.Clear(qV, 0, qV.Length);
                        for (int c = 0; c < nt; ++c) { if (vol[c] <= 0.0) continue; for (int g = 0; g < 4; ++g) { int o = (c * 4 + g) * 6; double sm0 = (sig[o] + sig[o + 1] + sig[o + 2]) / 3.0; for (int k = 0; k < 4; ++k) qV[conn[10 * c + k]] += 0.25 * vol[c] * gl[g, k] * sm0 / (lam[c] + 2.0 * mu[c] / 3.0); } }
                        mChol.Solve(qV, pSol);
                        for (int c = 0; c < nt; ++c) { if (vol[c] <= 0.0) continue; for (int g = 0; g < 4; ++g) { double sb = 0.0; for (int k = 0; k < 4; ++k) sb += gl[g, k] * pSol[conn[10 * c + k]]; sbar[c * 4 + g] = sb; } }
                        for (int c = 0; c < nt; ++c) { if (vol[c] <= 0.0) continue; for (int g = 0; g < 4; ++g) { int o = (c * 4 + g) * 6; double sm0 = (sig[o] + sig[o + 1] + sig[o + 2]) / 3.0, sb = sbar[c * 4 + g]; sigEff[o] = sig[o] - sm0 + sb; sigEff[o + 1] = sig[o + 1] - sm0 + sb; sigEff[o + 2] = sig[o + 2] - sm0 + sb; sigEff[o + 3] = sig[o + 3]; sigEff[o + 4] = sig[o + 4]; sigEff[o + 5] = sig[o + 5]; } }
                        sf = sigEff;
                    }
                    System.Threading.Tasks.Parallel.For(0, nt, c => {
                        if (vol[c] <= 0.0) return;
                        int eo = c * 30; Array.Clear(elemF, eo, 30);
                        for (int g = 0; g < 4; ++g) {
                            int o = (c * 4 + g) * 6; double wg = 0.25 * vol[c];
                            for (int a = 0; a < 10; ++a) {
                                Vector3d d = dN[c * 40 + g * 10 + a];
                                if (volumetricAverage) {
                                    var Bv = new double[18]; BBar(d, mAvg[c * 10 + a], Bv);
                                    for (int p = 0; p < 3; ++p) { double s = 0.0; for (int i = 0; i < 6; ++i) s += Bv[3 * i + p] * sig[o + i]; elemF[eo + 3 * a + p] += wg * s; }
                                    continue;
                                }
                                elemF[eo + 3 * a] += wg * (sf[o] * d.x + sf[o + 3] * d.y + sf[o + 5] * d.z);
                                elemF[eo + 3 * a + 1] += wg * (sf[o + 3] * d.x + sf[o + 1] * d.y + sf[o + 4] * d.z);
                                elemF[eo + 3 * a + 2] += wg * (sf[o + 5] * d.x + sf[o + 4] * d.y + sf[o + 2] * d.z);
                            }
                        }
                    });
                    for (int c = 0; c < nt; ++c) {
                        if (vol[c] <= 0.0) continue;
                        for (int a = 0; a < 10; ++a) { int node = conn[10 * c + a]; for (int p = 0; p < 3; ++p) fInt[3 * node + p] += elemF[c * 30 + 3 * a + p]; }
                    }
                    double rn = 0.0;
                    for (int d = 0; d < ndof; ++d) if (freeMap[d] >= 0) { double r = rhsFull[d] - fInt[d]; rFree[freeMap[d]] = r; rn += r * r; }
                    if (trace != null && (it <= 5 || it % 50 == 0)) { double smT = 0.0; for (int i3 = 0; i3 < nn; ++i3) smT = Math.Max(smT, disp[3 * i3] * disp[3 * i3] + disp[3 * i3 + 1] * disp[3 * i3 + 1] + disp[3 * i3 + 2] * disp[3 * i3 + 2]); trace($"F {F:F3} it {it} rn/rhs {Math.Sqrt(rn) / Math.Max(rhsNorm, 1e-12):E3} maxDisp {Math.Sqrt(smT):E3} yielded {yielded}"); }
                    if (stallRule && it > 200 && it % 100 == 0) { if (rn > 0.94 * rnMark) return false; }
                    if (stallRule && (it == 100 || (it > 200 && it % 100 == 0))) rnMark = rn;
                    if (it == 1 && prescVal != null && rhsNorm < 1e-12) refNorm = Math.Sqrt(rn);   // hook: no load, the residual of the prescribed field is the reference
                    if (it > 1 && Math.Sqrt(rn) <= residualTol * Math.Max(refNorm, 1e-12)) {
                        double md = 0.0;
                        for (int i = 0; i < nn; ++i) md = Math.Max(md, disp[3 * i] * disp[3 * i] + disp[3 * i + 1] * disp[3 * i + 1] + disp[3 * i + 2] * disp[3 * i + 2]);
                        maxDisp = Math.Sqrt(md);
                        return true;
                    }
                    chol.Solve(rFree, dFree);
                    for (int d = 0; d < ndof; ++d) if (freeMap[d] >= 0) disp[d] += dFree[freeMap[d]];
                    if (failureDisplacementFactor > 0.0) {
                        double sm2 = 0.0;
                        for (int i2 = 0; i2 < nn; ++i2) sm2 = Math.Max(sm2, disp[3 * i2] * disp[3 * i2] + disp[3 * i2 + 1] * disp[3 * i2 + 1] + disp[3 * i2 + 2] * disp[3 * i2 + 2]);
                        double sm = Math.Sqrt(sm2);
                        if (it == 1) sEl = sm;
                        if (it % 50 == 0) {
                            sHist.Add(sm); int n = sHist.Count;
                            if (n >= 3) {
                                double e1 = sHist[n - 1] - sHist[n - 2], e0 = sHist[n - 2] - sHist[n - 3];
                                if (e1 > 0.0 && e0 > 0.0) {
                                    double rho = e1 / e0;
                                    if (rho >= 1.0) return false;                                  // increments do not decay: plastic flow
                                    if (sm + e1 * rho / (1.0 - rho) > failureDisplacementFactor * sEl) return false;   // extrapolated displacement beyond X times the elastic one
                                }
                            }
                        }
                    }
                    yielded = StressPass(freeMap, dFree, it);
                }
                capHit = true;
                return false;
            }
            int lastCap = maxIterations; bool anyCapFailure = false;
            bool Trial(double F, out int iters, out int yielded, out double maxDisp)
            {
                capNow = maxIterations; capHit = false;
                bool ok = TrialOnce(F, out iters, out yielded, out maxDisp);
                if (!ok && capHit && capRaiseFactor > 1) {   // the cap ended the trial without B or the stall rule deciding: it must not lower the factor silently
                    capNow = maxIterations * capRaiseFactor; capHit = false;
                    ok = TrialOnce(F, out iters, out yielded, out maxDisp);
                }
                if (!ok && capHit) anyCapFailure = true;   // a trial ended at the (raised) cap: it may have converged with more iterations, so the bisection may have gone low
                lastCap = capNow;
                return ok;
            }

            if (singleTrialFactor > 0.0) {   // diagnostic (docs section 21): one trial at a given factor, nothing else
                bool okS = Trial(singleTrialFactor, out int itS, out int yS, out double dS);
                SolverTestHooks.DisplacementSink?.Invoke(pos, disp);
                res.StrengthReductionFactor = singleTrialFactor; res.Iterations = itS; res.YieldedTets = yS; res.MaxDisplacementM = dS; res.Converged = okS; res.Ok = okS; res.SolveMs = sw.Elapsed.TotalMilliseconds;
                if (!okS) res.Error = $"single trial at F = {singleTrialFactor} did not converge (iterations {itS}, cap-ended {capHit})";
                return res;
            }
            double lo = 0.2, hi = 8.0;
            if (!Trial(lo, out int itLo, out int yLo, out double dLo)) { res.Error = $"Does not converge even at F = {lo}"; res.StrengthReductionFactor = lo; res.Iterations = itLo; res.SolveMs = sw.Elapsed.TotalMilliseconds; return res; }
            int lastY = yLo; double lastD = dLo; int lastIt = itLo, lastItCap = lastCap;
            if (Trial(hi, out int itHi, out int yHi, out double dHi)) {   // the bracket must contain the failure: stable even at the upper bound
                sw.Stop(); res.StrengthReductionFactor = hi; res.YieldedTets = yHi; res.MaxDisplacementM = dHi; res.Iterations = itHi; res.SolveMs = sw.Elapsed.TotalMilliseconds;
                res.Converged = true; res.Ok = true; res.Error = $"stable at the upper bound F = {hi}; the factor is only a lower bound"; return res;
            }
            while (hi - lo > fTol) {
                double mid = 0.5 * (lo + hi);
                if (Trial(mid, out int it, out int y, out double md)) { lo = mid; lastY = y; lastD = md; lastIt = it; lastItCap = lastCap; } else hi = mid;
            }
            sw.Stop();
            res.StrengthReductionFactor = lo; res.YieldedTets = lastY; res.MaxDisplacementM = lastD; res.Iterations = lastIt;
            res.SolveMs = sw.Elapsed.TotalMilliseconds; res.Converged = true; res.Ok = true;
            var (refused, limited) = ClassifyCapUse(lastIt, lastItCap, anyCapFailure);
            if (refused) { res.Ok = false; res.IterationLimited = true; res.Error = anyCapFailure
                ? $"refused: a trial ended at the iteration cap ({lastCap}) without B or the stall rule deciding, the factor {lo:F3} may be low because of the cap"
                : $"refused: the last converged trial needed {lastIt} of {lastItCap} iterations, the factor {lo:F3} may be low because of the iteration cap"; }
            else if (limited) { res.IterationLimited = true; res.Error = $"iteration-limited: the last converged trial needed {lastIt} of {lastItCap} iterations, the factor may still be low"; }
            return res;
        }

        static TetMesh3 BuildFocusedSlopeTetMesh(double x0, double y0, double x1, double y1, Func<double, double, double> zTopFn, double zBot, out List<GeotechLayerProps> tetProps, Func<double, double, double, GeotechLayerProps> layerLookup)
        {
            const int nx = 5, ny = 4, nz = 3;
            var mesh = new TetMesh3();
            int Id(int i, int j, int k) => (k * (ny + 1) + j) * (nx + 1) + i;
            for (int k = 0; k <= nz; ++k)
                for (int j = 0; j <= ny; ++j) {
                    double y = y0 + (y1 - y0) * j / ny;
                    for (int i = 0; i <= nx; ++i) {
                        double x = x0 + (x1 - x0) * i / nx;
                        double zt = Math.Max(zBot + 5.0, zTopFn(x, y));
                        double z = zBot + (zt - zBot) * k / nz;
                        mesh.Vertices.Add(new Vector3d(x, y, z));
                    }
                }

            tetProps = new List<GeotechLayerProps>(nx * ny * nz * 6);
            int[,] perms = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 0, 2 }, { 1, 2, 0 }, { 2, 0, 1 }, { 2, 1, 0 } };
            for (int k = 0; k < nz; ++k)
                for (int j = 0; j < ny; ++j)
                    for (int i = 0; i < nx; ++i)
                        for (int p = 0; p < 6; ++p) {
                            int[] cur = { i, j, k };
                            int[] v = new int[4];
                            v[0] = Id(cur[0], cur[1], cur[2]);
                            for (int s = 0; s < 3; ++s) { cur[perms[p, s]] += 1; v[s + 1] = Id(cur[0], cur[1], cur[2]); }
                            Vector3d va = mesh.Vertices[v[0]], vb = mesh.Vertices[v[1]], vc = mesh.Vertices[v[2]], vd = mesh.Vertices[v[3]];
                            if ((vb - va).Cross(vc - va).Dot(vd - va) < 0) (v[2], v[3]) = (v[3], v[2]);
                            mesh.Tets.Add(new Index4i(v[0], v[1], v[2], v[3]));
                            Vector3d cent = 0.25 * (va + vb + vc + vd);
                            tetProps.Add(layerLookup(cent.x, cent.y, cent.z));
                        }
            return mesh;
        }

        static double SampleDarcyHeadXY(DarcyResult darcy, double x, double y, double fallbackHead)
        {
            if (darcy?.Mesh == null || darcy.HeadM == null || darcy.Mesh.Vertices.Count == 0) return fallbackHead;
            double wSum = 0.0, hSum = 0.0;
            for (int i = 0; i < darcy.Mesh.Vertices.Count; ++i) {
                Vector3d v = darcy.Mesh.Vertices[i];
                double dx = v.x - x, dy = v.y - y, d2 = dx * dx + dy * dy + 25.0;
                double w = 1.0 / d2;
                wSum += w;
                hSum += w * darcy.HeadM[i];
            }
            return wSum > 0.0 ? hSum / wSum : fallbackHead;
        }

        /// <summary>
        /// Searches the steepest open-pit slope in <paramref name="store"/>, evaluates a 3D ellipsoidal slip surface
        /// under pumped (Darcy) vs. unpumped (natural regional water table) pore pressures, builds the 3D slip surface mesh,
        /// and evaluates coupled 3D FEM strength reduction.
        /// </summary>
        public static SlopeStabilityReport EvaluateCriticalSlopeForTerrain(
            DgmTileStore store, PlanWater water, DarcyResult darcyOrNull, DesignSituation situation)
        {
            var report = new SlopeStabilityReport { Situation = situation };
            if (store == null || store.Tiles == null) {
                report.Diagnostics.Add("No terrain loaded.");
                return report;
            }
            water ??= new PlanWater();

            // Locate steepest saturated slope inside the primary connected pit basin (fallback to global grid if needed)
            double w = store.WidthMetres, h = store.HeightMetres;
            double natHeadZ = darcyOrNull != null && double.IsFinite(darcyOrNull.FarFieldHeadZ)
                ? darcyOrNull.FarFieldHeadZ
                : (store.ZRef - water.WaterTableDepthM);
            var pitMask = AutoMineCoordinator.BuildPrimaryPitMask(store);
            double bestScore = 0.0, bestX = pitMask.PitFloor.X, bestY = pitMask.PitFloor.Y, slideAz = 0.0;
            int stepN = 40;
            double probeStep = Math.Clamp(Math.Min(w, h) / 160.0, 12.0, 40.0);
            for (int pass = 0; pass < 2 && bestScore <= 0.0; ++pass) {
                bool restrictToPrimary = pass == 0 && pitMask.HasPit;
                for (int j = 2; j < stepN - 2; ++j) {
                    double y = h * j / stepN;
                    for (int i = 2; i < stepN - 2; ++i) {
                        double x = w * i / stepN;
                        if (restrictToPrimary && !pitMask.ContainsOrNearRim((float)x, (float)y)) continue;
                        double zc = store.SampleHeight(x, y);
                        double gx = (store.SampleHeight(Math.Min(w - 1, x + probeStep), y) - store.SampleHeight(Math.Max(0, x - probeStep), y)) / (2.0 * probeStep);
                        double gy = (store.SampleHeight(x, Math.Min(h - 1, y + probeStep)) - store.SampleHeight(x, Math.Max(0, y - probeStep))) / (2.0 * probeStep);
                        double g = Math.Sqrt(gx * gx + gy * gy);
                        double subWeight = zc < natHeadZ ? 2.5 : 1.0;
                        double score = g * subWeight;
                        if (score > bestScore) {
                            bestScore = score;
                            bestX = x; bestY = y;
                            slideAz = Math.Atan2(-gy, -gx); // downhill azimuth
                        }
                    }
                }
            }

            report = EvaluateSlopeCenteredAt(store, water, darcyOrNull, bestX, bestY, slideAz, situation);
            return report;
        }

        /// <summary>
        /// Evaluates 3D slope stability (columns LEM + focused 3D FEM SSR) centered at user-clicked coordinates
        /// (<paramref name="x"/>, <paramref name="y"/>) using the local steepest-descent azimuth. NON-CERTIFIED demo estimate only.
        /// </summary>
        public static SlopeStabilityReport EvaluateSlopeAtPoint(
            DgmTileStore store, PlanWater water, DarcyResult darcyOrNull,
            double x, double y, DesignSituation situation)
        {
            var report = new SlopeStabilityReport { Situation = situation };
            if (store == null || store.Tiles == null) {
                report.Diagnostics.Add("No terrain loaded.");
                return report;
            }
            water ??= new PlanWater();

            double w = store.WidthMetres, h = store.HeightMetres;
            double cx = Math.Clamp(x, 0.0, Math.Max(0.0, w - 1.0));
            double cy = Math.Clamp(y, 0.0, Math.Max(0.0, h - 1.0));
            double step = Math.Max(15.0, Math.Min(w, h) / 60.0);
            double zx1 = store.SampleHeight(Math.Min(w - 1.0, cx + step), cy);
            double zx0 = store.SampleHeight(Math.Max(0.0, cx - step), cy);
            double zy1 = store.SampleHeight(cx, Math.Min(h - 1.0, cy + step));
            double zy0 = store.SampleHeight(cx, Math.Max(0.0, cy - step));
            double spanX = Math.Max(1.0, Math.Min(w - 1.0, cx + step) - Math.Max(0.0, cx - step));
            double spanY = Math.Max(1.0, Math.Min(h - 1.0, cy + step) - Math.Max(0.0, cy - step));
            double gx = (zx1 - zx0) / spanX;
            double gy = (zy1 - zy0) / spanY;
            double grad = Math.Sqrt(gx * gx + gy * gy);
            double slideAz = grad > 1e-4 ? Math.Atan2(-gy, -gx) : 0.0;

            report = EvaluateSlopeCenteredAt(store, water, darcyOrNull, cx, cy, slideAz, situation);
            report.Diagnostics.Add($"Point inspection at ({cx:F1}, {cy:F1}) m: local slope {Math.Atan(grad) * 180.0 / Math.PI:F1} deg, azimuth {slideAz * 180.0 / Math.PI:F1} deg.");
            return report;
        }

        static SlopeStabilityReport EvaluateSlopeCenteredAt(
            DgmTileStore store, PlanWater water, DarcyResult darcyOrNull,
            double bestX, double bestY, double slideAz, DesignSituation situation)
        {
            double w = store.WidthMetres, h = store.HeightMetres;
            double probeD = Math.Clamp(Math.Min(w, h) / 160.0, 10.0, 30.0);
            double sgx = (store.SampleHeight(Math.Min(w - 1, bestX + probeD), bestY) - store.SampleHeight(Math.Max(0, bestX - probeD), bestY)) / Math.Max(1.0, Math.Min(w - 1, bestX + probeD) - Math.Max(0, bestX - probeD));
            double sgy = (store.SampleHeight(bestX, Math.Min(h - 1, bestY + probeD)) - store.SampleHeight(bestX, Math.Max(0, bestY - probeD))) / Math.Max(1.0, Math.Min(h - 1, bestY + probeD) - Math.Max(0, bestY - probeD));
            var report = new SlopeStabilityReport {
                Situation = situation,
                CenterX = bestX,
                CenterY = bestY,
                LocalSlopeDeg = Math.Atan(Math.Sqrt(sgx * sgx + sgy * sgy)) * 180.0 / Math.PI,
                DarcyCoupled = darcyOrNull != null
            };
            double natHeadZ = darcyOrNull != null && double.IsFinite(darcyOrNull.FarFieldHeadZ)
                ? darcyOrNull.FarFieldHeadZ
                : (store.ZRef - water.WaterTableDepthM);
            double zMidSlope = store.SampleHeight(bestX, bestY);
            double halfSpan = Math.Clamp(Math.Min(w, h) * 0.025, 75.0, 140.0);
            double rx = halfSpan, ry = halfSpan, rz = Math.Clamp(halfSpan * 0.45, 32.0, 65.0);
            double cx = bestX + Math.Cos(slideAz) * halfSpan * 0.15;
            double cy = bestY + Math.Sin(slideAz) * halfSpan * 0.15;
            double cz = zMidSlope + rz * 0.65;

            double x0 = Math.Max(0.0, cx - rx), x1 = Math.Min(w, cx + rx);
            double y0 = Math.Max(0.0, cy - ry), y1 = Math.Min(h, cy + ry);

            double SlipZ(double x, double y)
            {
                double nx = (x - cx) / rx, ny = (y - cy) / ry;
                double r2 = nx * nx + ny * ny;
                return r2 >= 1.0 ? zMidSlope + 500.0 : cz - rz * Math.Sqrt(Math.Max(0.0, 1.0 - r2));
            }
            double ZTop(double x, double y) => store.SampleHeight(Math.Clamp(x, 0, w - 1), Math.Clamp(y, 0, h - 1));
            int[] layerCounts = new int[5];
            (double, double, double) StrengthFn(double x, double y, double z)
            {
                int cls = SampleLayerClassAt(store, x, y, z);
                layerCounts[Math.Clamp(cls, 0, 4)]++;
                var p = LayerPropsForClass(cls);
                return (p.UnitWeightKNPerM3, p.CohesionKPa, p.FrictionDeg);
            }

            // Cap phreatic head at local terrain crest zTop so open-pit columns do not accumulate unphysical head in mid-air
            double PumpedU(double x, double y, double z)
            {
                double zt = ZTop(x, y);
                double fallback = natHeadZ - water.WaterTableDepthM * 0.4;
                double hSample = darcyOrNull?.CustomHeadSampler3D != null
                    ? darcyOrNull.CustomHeadSampler3D(x, y, z)
                    : SampleDarcyHeadXY(darcyOrNull, x, y, fallback);
                if (!double.IsFinite(hSample)) hSample = fallback;
                double hDarcy = Math.Min(zt - 2.0, hSample);
                return 9.81 * Math.Max(0.0, hDarcy - z);
            }
            double UnpumpedU(double x, double y, double z)
            {
                double zt = ZTop(x, y);
                return 9.81 * Math.Max(0.0, Math.Min(natHeadZ, zt) - z);
            }

            report.PumpedLem = EvaluateColumns3D(x0, y0, x1, y1, 14, 14, ZTop, SlipZ, slideAz, StrengthFn, PumpedU, situation);
            int domCls = 1, maxCnt = -1;
            for (int k = 0; k < layerCounts.Length; ++k) {
                if (layerCounts[k] > maxCnt) { maxCnt = layerCounts[k]; domCls = k; }
            }
            report.DominantLayerName = maxCnt > 0 ? LayerDisplayName(domCls) : LayerDisplayName(SampleLayerClassAt(store, bestX, bestY, zMidSlope));
            report.UnpumpedLem = EvaluateColumns3D(x0, y0, x1, y1, 14, 14, ZTop, SlipZ, slideAz, StrengthFn, UnpumpedU, situation);
            report.PumpedLem.SlipCenterX = cx; report.PumpedLem.SlipCenterY = cy; report.PumpedLem.SlipCenterZ = cz;
            report.PumpedLem.RadiusX = rx; report.PumpedLem.RadiusY = ry; report.PumpedLem.RadiusZ = rz;

            // Focused 3D slope FEM SSR (pumped vs unpumped pore pressures)
            double zBotFem = zMidSlope - rz * 1.1;
            var femMesh = BuildFocusedSlopeTetMesh(x0, y0, x1, y1, ZTop, zBotFem, out var femProps, (x, y, z) => SampleLayerAt(store, x, y, z));
            var uPumpedNodes = new double[femMesh.Vertices.Count];
            var uUnpumpedNodes = new double[femMesh.Vertices.Count];
            for (int i = 0; i < femMesh.Vertices.Count; ++i) {
                Vector3d v = femMesh.Vertices[i];
                uPumpedNodes[i] = PumpedU(v.x, v.y, v.z);
                uUnpumpedNodes[i] = UnpumpedU(v.x, v.y, v.z);
            }
            report.PumpedFemSsr = EvaluateFemSsr(femMesh, femProps, uPumpedNodes);
            report.UnpumpedFemSsr = EvaluateFemSsr(femMesh, femProps, uUnpumpedNodes);
            if (!report.PumpedLem.BishopConverged || !report.PumpedLem.JanbuConverged)
                report.Diagnostics.Add("LEM fixed-point iteration did not fully converge within 25 steps.");
            if (report.PumpedLem.FsClamped)
                report.Diagnostics.Add("LEM safety factor hit clamp bounds [0.05, 99].");
            if (report.PumpedLem.ZeroDrivingForce)
                report.Diagnostics.Add("LEM zero/negligible driving force detected.");
            if (!report.PumpedFemSsr.Ok || !report.UnpumpedFemSsr.Ok)
                report.Diagnostics.Add(report.PumpedFemSsr.Error ?? report.UnpumpedFemSsr.Error ?? "FEM SSR failed.");
            if (report.PumpedFemSsr.DegenerateTetCount > 0)
                report.Diagnostics.Add($"FEM SSR skipped {report.PumpedFemSsr.DegenerateTetCount} degenerate tet(s).");

            // Build 3D slip-surface overlay mesh strictly where SlipZ cuts below terrain, color-coded by Bishop Fs
            const int sn = 28;
            var pos = new System.Numerics.Vector3[(sn + 1) * (sn + 1)];
            var col = new System.Numerics.Vector3[pos.Length];
            var active = new bool[pos.Length];
            double fs = report.PumpedLem.BishopFs;
            var baseCol = fs >= 1.30
                ? new System.Numerics.Vector3(0.18f, 0.78f, 0.36f)
                : (fs >= 1.00
                    ? new System.Numerics.Vector3(0.95f, 0.74f, 0.14f)
                    : new System.Numerics.Vector3(0.92f, 0.22f, 0.18f));
            var highWaterTint = new System.Numerics.Vector3(0.96f, 0.18f, 0.45f);
            for (int j = 0; j <= sn; ++j) {
                double y = y0 + (y1 - y0) * j / sn;
                for (int i = 0; i <= sn; ++i) {
                    double x = x0 + (x1 - x0) * i / sn;
                    double zs = SlipZ(x, y), zt = ZTop(x, y);
                    int k = j * (sn + 1) + i;
                    active[k] = zs < zt - 0.1;
                    double zDraw = Math.Min(zs + 0.6, zt);
                    pos[k] = new System.Numerics.Vector3((float)x, (float)y, (float)zDraw);
                    float uFrac = (float)Math.Clamp(PumpedU(x, y, zs) / Math.Max(80.0, UnpumpedU(x, y, zs) + 1.0), 0f, 1f);
                    col[k] = System.Numerics.Vector3.Lerp(baseCol, highWaterTint, 0.30f * uFrac);
                }
            }
            var idx = new List<uint>();
            for (int j = 0; j < sn; ++j)
                for (int i = 0; i < sn; ++i) {
                    uint a = (uint)(j * (sn + 1) + i), b = a + 1, c = a + (uint)(sn + 1), d = c + 1;
                    if (active[a] && active[b] && active[d]) { idx.Add(a); idx.Add(b); idx.Add(d); }
                    if (active[a] && active[d] && active[c]) { idx.Add(a); idx.Add(d); idx.Add(c); }
                }
            report.SlipSurfaceMesh = new SubsurfaceMesh { Positions = pos, Colors = col, Indices = idx.ToArray() };
            return report;
        }
    }
    /// <summary> Non-circular limit-equilibrium reference (Spencer 1967: constant interslice angle, force and moment equilibrium) for a homogeneous undrained (phi = 0) slope,
    /// plane strain. Own implementation from the paper. Used as an independent second method in the oracle tests (docs/internal/design/GEOTECH_ORACLES.md section 16); not wired into the UI. </summary>
    internal static class LimitEquilibrium
    {
        /// <summary> Slope that descends toward +x: crest height h at x &lt;= 0, toe at x = h / tan(beta), flat beyond. </summary>
        internal sealed class Profile
        {
            public double H, Beta, Gamma, Cu, Floor;
            /// <summary> Effective friction angle in degrees and pore-pressure ratio u / (gamma h): used by <see cref="BishopCircle"/> only (the Spencer and moment routines are phi = 0). Cu then means the effective cohesion. </summary>
            public double PhiDeg, Ru;
            /// <summary> Optional pore pressure u(x, z) in kPa at a slice base point (docs section 20); when set it replaces Ru in <see cref="BishopCircle"/>. </summary>
            public Func<double, double, double> PoreKPa;
            public double Toe => H / Math.Tan(Beta);
            public double Ground(double x) => x <= 0 ? H : (x >= Toe ? 0 : H - x * Math.Tan(Beta));
        }

        /// <summary> Spencer factor of safety for the slip polyline (x increasing). NaN when the surface is not admissible (above the ground, no root in theta). </summary>
        internal static double Spencer(Profile p, IReadOnlyList<(double x, double z)> poly, int slices = 200, double maxBaseSlope = double.MaxValue, bool requireAdmissible = true)
        {
            double xa = poly[0].x, xb = poly[poly.Count - 1].x;
            if (!(xb > xa)) return double.NaN;
            double dx = (xb - xa) / slices;
            var Wt = new double[slices]; var L = new double[slices];
            var tx = new double[slices]; var tz = new double[slices]; var px = new double[slices]; var pz = new double[slices];
            int seg = 0;
            double SlipZ(double x)
            {
                while (seg < poly.Count - 2 && x > poly[seg + 1].x) seg++;
                while (seg > 0 && x < poly[seg].x) seg--;
                var a = poly[seg]; var b = poly[seg + 1];
                double u = b.x > a.x ? (x - a.x) / (b.x - a.x) : 0;
                return a.z + u * (b.z - a.z);
            }
            for (int i = 0; i < slices; i++)
            {
                double x0 = xa + i * dx, x1 = x0 + dx, z0 = SlipZ(x0), z1 = SlipZ(x1);
                double xm = 0.5 * (x0 + x1), zm = 0.5 * (z0 + z1);
                double h = p.Ground(xm) - zm;
                if (!(h > 0) || zm < p.Floor - 1e-9 || z0 < p.Floor - 1e-9 || z1 < p.Floor - 1e-9) return double.NaN;
                double len = Math.Sqrt(dx * dx + (z1 - z0) * (z1 - z0));
                Wt[i] = p.Gamma * h * dx; L[i] = len; tx[i] = dx / len; tz[i] = (z1 - z0) / len;
                if (Math.Abs(z1 - z0) > maxBaseSlope * dx) return double.NaN; px[i] = xm; pz[i] = zm;
            }
            double Fa(double th, out double Fm)
            {
                double ux = 1, uz = Math.Tan(th);
                double sf1 = 0, sf2 = 0, m0 = 0, m1 = 0, gmin = double.MaxValue;
                for (int i = 0; i < slices; i++)
                {
                    double g = tx[i] * ux + tz[i] * uz;           // t . u
                    gmin = Math.Min(gmin, g);
                    double nx = -tz[i], nz = tx[i];
                    double hh = nx * ux + nz * uz;                // n . u
                    double k = p.Cu * L[i];
                    sf1 += Wt[i] * tz[i] / g; sf2 += k / g;
                    double a = Wt[i] * nz - Wt[i] * tz[i] * hh / g, b = -k * hh / g;
                    // moment about the origin of weight and base force (R n - T t at the base midpoint), R = a + b s, T = k s, s = 1 / F
                    m0 += -Wt[i] * px[i] + px[i] * a * nz - pz[i] * a * nx;
                    m1 += px[i] * (b * nz - k * tz[i]) - pz[i] * (b * nx - k * tx[i]);
                }
                double Ff = -sf2 / sf1;                           // force equilibrium (sum of interslice normal forces = 0) gives F for this theta
                Fm = m0 + m1 / Ff;                                // moment residual at that F (zero at the Spencer solution)
                return gmin > 0.05 ? Ff : double.NaN;
            }
            // Admissibility of a Spencer solution: interslice normal forces compressive (E >= 0) and base normal forces positive (R >= 0). Without it a free polyline search finds
            // "mechanisms" below the rigorous lower bound (vertical cut: 0.33 against 0.728).
            bool Admissible(double th, double F)
            {
                double ux = 1, uz = Math.Tan(th), E = 0, eMax = 0, minE = 0, negR = 0, sumW = 0;
                for (int i = 0; i < slices; i++)
                {
                    double g = tx[i] * ux + tz[i] * uz, nx = -tz[i], nz = tx[i], hh = nx * ux + nz * uz;
                    double dE = (Wt[i] * tz[i] + p.Cu * L[i] / F) / g;       // E_i - E_(i+1)
                    double R = Wt[i] * nz - dE * hh;
                    sumW += Wt[i]; if (R < 0) negR -= R;   // thin end slices of a rigid-block-like surface have a little base tension: tolerated up to 5 % of the weight
                    E -= dE; eMax = Math.Max(eMax, Math.Abs(E)); minE = Math.Min(minE, E);
                }
                return negR <= 0.05 * sumW && minE >= -0.05 * Math.Max(eMax, 1e-9);
            }
            double lo = -0.7, hi = 0.7;
            double Diff(double th) { double ff = Fa(th, out double res); return double.IsNaN(ff) || ff <= 0 ? double.NaN : res; }
            const int Scan = 28;
            double prevT = lo, prevD = Diff(lo);
            for (int j = 1; j <= Scan; j++)
            {
                double t = lo + (hi - lo) * j / Scan, d = Diff(t);
                if (!double.IsNaN(d) && !double.IsNaN(prevD) && (d == 0 || (d < 0) != (prevD < 0)))
                {
                    double a = prevT, b = t, da = prevD;
                    for (int it = 0; it < 60; it++)
                    {
                        double m = 0.5 * (a + b), dm = Diff(m);
                        if ((dm < 0) == (da < 0)) { a = m; da = dm; } else b = m;
                    }
                    double thR = 0.5 * (a + b);
                    double F = Fa(thR, out _);
                    if (F > 0 && !double.IsNaN(F) && (!requireAdmissible || Admissible(thR, F))) return F;   // an inadmissible root (tension between slices, base in tension) is not a mechanism: look for the next root
                }
                prevT = t; prevD = d;
            }
            return double.NaN;
        }

        /// <summary> The slip arc of a circle: the contiguous run of the circle that lies below the ground and contains its lowest point, as angles (phi = 0 at the lowest point, x = cx + r sin phi,
        /// z = cz - r cos phi, phi may pass +-90 degrees when the centre is below the crest). False when the lowest point is not in the soil or the run closes on itself. </summary>
        internal static bool ArcRun(Profile p, double cx, double cz, double r, out double a0, out double a1)
        {
            a0 = a1 = 0;
            bool Inside(double ph) => cz - r * Math.Cos(ph) < p.Ground(cx + r * Math.Sin(ph));
            if (!Inside(0)) return false;
            const int M = 180; double step = Math.PI / M;   // 1 degree, edges refined by bisection
            double Edge(double inside, double outside)
            {
                for (int it = 0; it < 50; it++) { double mid = 0.5 * (inside + outside); if (Inside(mid)) inside = mid; else outside = mid; }
                return 0.5 * (inside + outside);
            }
            double lo = 0; bool foundLo = false, foundHi = false;
            for (int i = 1; i <= M; i++) { if (!Inside(-i * step)) { lo = Edge(-(i - 1) * step, -i * step); foundLo = true; break; } }
            double hi = 0;
            for (int i = 1; i <= M; i++) { if (!Inside(i * step)) { hi = Edge((i - 1) * step, i * step); foundHi = true; break; } }
            if (!foundLo || !foundHi) return false;
            a0 = lo; a1 = hi; return true;
        }

        /// <summary> Polyline of the slip arc (entry to exit). Null when the arc is not a graph over x (overhang) or does not cut the slope. </summary>
        internal static List<(double x, double z)> CirclePolyline(Profile p, double cx, double cz, double r, int n)
        {
            if (!ArcRun(p, cx, cz, r, out double a0, out double a1)) return null;
            var poly = new List<(double, double)>();
            for (int i = 0; i <= n; i++)
            {
                double ph = a0 + (a1 - a0) * i / n, x = cx + r * Math.Sin(ph);
                if (poly.Count > 0 && !(x > poly[poly.Count - 1].Item1)) return null;
                poly.Add((x, cz - r * Math.Cos(ph)));
            }
            return poly;
        }

        /// <summary> Ordinary moment (Fellenius = Bishop for phi = 0) factor of a circle: F = cu r^2 dphi / M, M = integral of gamma (cx - x) over the slipping mass, evaluated by Green's theorem on the
        /// boundary (arc plus ground), so steep and overhanging arcs are handled. NaN when the circle does not cut the slope or leaves the allowed depth. </summary>
        internal static double CircleMomentFactor(Profile p, double cx, double cz, double r, int n = 600)
        {
            if (cz - r < p.Floor) return double.NaN;
            if (!ArcRun(p, cx, cz, r, out double a0, out double a1)) return double.NaN;
            var pts = new List<(double x, double z)>();
            for (int i = 0; i <= n; i++) { double ph = a0 + (a1 - a0) * i / n; pts.Add((cx + r * Math.Sin(ph), cz - r * Math.Cos(ph))); }
            double xe = pts[pts.Count - 1].x, xs = pts[0].x;   // exit (last) and entry (first); ground chain from the exit back to the entry
            if (xe > xs) { foreach (double gx in new[] { p.Toe, 0.0 }) if (gx < xe && gx > xs) pts.Add((gx, p.Ground(gx))); }
            else { foreach (double gx in new[] { 0.0, p.Toe }) if (gx > xe && gx < xs) pts.Add((gx, p.Ground(gx))); }
            pts.Add((xs, p.Ground(xs)));   // closes at the ground point above the entry; the entry itself is on the ground
            double area2 = 0, q = 0;
            for (int i = 0; i < pts.Count; i++)
            {
                var u = pts[i]; var v = pts[(i + 1) % pts.Count];
                area2 += u.x * v.z - v.x * u.z;
                // integral of Q dz along the edge, Q = -(x - cx)^2 / 2, exact for a straight edge (Simpson on a quadratic)
                double xm = 0.5 * (u.x + v.x);
                double Qu = -(u.x - cx) * (u.x - cx) / 2, Qm = -(xm - cx) * (xm - cx) / 2, Qv = -(v.x - cx) * (v.x - cx) / 2;
                q += (Qu + 4 * Qm + Qv) / 6 * (v.z - u.z);
            }
            if (area2 < 0) q = -q;   // boundary must run counter-clockwise
            if (Math.Abs(area2) < 1e-9) return double.NaN;
            double moment = p.Gamma * q;
            return moment > 0 ? p.Cu * r * r * (a1 - a0) / moment : double.NaN;
        }

        /// <summary> Bishop simplified factor of a circle for an effective-stress soil (c = Cu, phi = PhiDeg, pore-pressure ratio Ru): F = sum[(c b + (W - u b) tan phi) / m_alpha] / sum[W sin alpha], m_alpha = cos alpha + sin alpha tan phi / F,
        /// vertical slices, u = Ru gamma h. NaN for an arc that is not a graph over x, or when the iteration does not converge. With PhiDeg = 0 it equals <see cref="CircleMomentFactor"/> up to the slicing. </summary>
        internal static double BishopCircle(Profile p, double cx, double cz, double r, int n = 300)
        {
            if (cz - r < p.Floor || !ArcRun(p, cx, cz, r, out double a0, out double a1)) return double.NaN;
            double xa = cx + r * Math.Sin(a0), xb = cx + r * Math.Sin(a1);
            if (!(xb > xa) || Math.Abs(a0) > Math.PI / 2 || Math.Abs(a1) > Math.PI / 2) return double.NaN;   // lower half circle only (graph over x)
            double b = (xb - xa) / n, tanPhi = Math.Tan(p.PhiDeg * Math.PI / 180.0);
            var W = new double[n]; var sa = new double[n]; var ca = new double[n]; var cb = new double[n];
            double drive = 0;
            for (int i = 0; i < n; i++)
            {
                double xm = xa + (i + 0.5) * b, dz = Math.Sqrt(Math.Max(0, r * r - (xm - cx) * (xm - cx))), z = cz - dz;
                double h = p.Ground(xm) - z;
                if (!(h > 0)) return double.NaN;
                W[i] = p.Gamma * h * b; sa[i] = (cx - xm) / r; ca[i] = dz / r;     // sliding toward +x: mass left of the centre drives
                double uBase = p.PoreKPa != null ? p.PoreKPa(xm, z) : p.Ru * p.Gamma * h;
                cb[i] = p.Cu * b + (W[i] - uBase * b) * tanPhi;
                drive += W[i] * sa[i];
            }
            if (!(drive > 0)) return double.NaN;
            double F = 1.5;
            for (int it = 0; it < 100; it++)
            {
                double res = 0;
                for (int i = 0; i < n; i++) res += cb[i] / (ca[i] + sa[i] * tanPhi / F);
                double Fn = res / drive;
                if (!(Fn > 0)) return double.NaN;
                if (Math.Abs(Fn - F) < 1e-9) return Fn;
                F = Fn;
            }
            return double.NaN;
        }

        /// <summary> Minimum moment factor over circles: coarse grid (centre and radius), then Nelder-Mead from the 12 best well-separated grid cells (the factor is not smooth where the arc changes its exit). Returns the polyline of the best circle whose arc is a graph over x (the start of the non-circular search). </summary>
        internal static double MinimiseCircular(Profile p, out List<(double x, double z)> best, Func<Profile, double, double, double, int, double> factor = null, int gridDivisor = 4, int slices = 120)
        {
            factor ??= CircleMomentFactor;
            best = null; double bestF = double.PositiveInfinity, bestMono = double.PositiveInfinity;
            double step = p.H / gridDivisor; double scale = gridDivisor / 4.0;
            var cells = new List<(double F, double cx, double cz, double r)>();
            for (int i = 0; i <= (int)Math.Round(100 * scale); i++)
                for (int j = 0; j <= (int)Math.Round(80 * scale); j++)
                    for (int k = 0; k <= (int)Math.Round(80 * scale); k++)
                    {
                        double cx = -2 * p.H + i * step, cz = 0.1 * p.H + j * step, r = 0.5 * p.H + k * step;
                        if (cz - r < p.Floor) continue;
                        double F = factor(p, cx, cz, r, slices);
                        if (!double.IsNaN(F)) cells.Add((F, cx, cz, r));
                    }
            cells.Sort((u, v) => u.F.CompareTo(v.F));
            var starts = new List<(double F, double cx, double cz, double r)>();
            foreach (var c in cells)
            {
                bool far = true;
                foreach (var s in starts) if (Math.Abs(c.cx - s.cx) + Math.Abs(c.cz - s.cz) + Math.Abs(c.r - s.r) < 2 * p.H) { far = false; break; }
                if (far) starts.Add(c);
                if (starts.Count == 12) break;
            }
            double Eval(double[] v)
            {
                if (v[2] <= 0) return 1e9;
                double F = factor(p, v[0], v[1], v[2], Math.Max(600, 5 * slices));
                return double.IsNaN(F) ? 1e9 : F;
            }
            foreach (var s in starts)
            {
                double f = NelderMead(Eval, new[] { s.cx, s.cz, s.r }, 0.05 * p.H, 300, out var vb);
                var poly = f < 1e8 ? CirclePolyline(p, vb[0], vb[1], vb[2], 60) : null;
                if (f < bestF) bestF = f;
                if (poly != null && (best == null || f < bestMono)) { best = poly; bestMono = f; }
            }
            return bestF;
        }
        /// <summary> Minimum over polylines with 6 free interior vertices (Nelder-Mead from the best circle and deterministic perturbations of it). An upper bound of the true minimum. </summary>
        internal static double MinimiseNonCircular(Profile p, List<(double x, double z)> start, int starts = 20, double maxBaseSlope = double.MaxValue)
        {
            int nv = 6, dim = 2 + nv;
            double[] Encode(List<(double x, double z)> poly)
            {
                var v = new double[dim]; v[0] = poly[0].x; v[1] = poly[poly.Count - 1].x;
                for (int k = 0; k < nv; k++)
                {
                    double x = v[0] + (v[1] - v[0]) * (k + 1) / (nv + 1);
                    v[2 + k] = Interp(poly, x);
                }
                return v;
            }
            double Eval(double[] v)
            {
                if (!(v[1] > v[0] + 1e-6)) return 1e9;
                var poly = new List<(double x, double z)>();
                poly.Add((v[0], p.Ground(v[0])));
                for (int k = 0; k < nv; k++)
                {
                    double x = v[0] + (v[1] - v[0]) * (k + 1) / (nv + 1);
                    poly.Add((x, Math.Min(v[2 + k], p.Ground(x) - 0.01)));
                }
                poly.Add((v[1], p.Ground(v[1])));
                double F = Spencer(p, poly, 200, maxBaseSlope);
                return double.IsNaN(F) ? 1e9 : F;
            }
            double best = Eval(Encode(start));
            uint seed = 12345;
            double Rnd() { seed = seed * 1664525u + 1013904223u; return (seed >> 8) / (double)(1 << 24) - 0.5; }
            for (int s = 0; s < starts; s++)
            {
                var v0 = Encode(start);
                if (s > 0) { double amp = 0.05 * p.H * (1 + s % 4); for (int d = 0; d < dim; d++) v0[d] += amp * 2 * Rnd(); }
                double f = NelderMead(Eval, v0, 0.1 * p.H, 700);
                if (f < best) best = f;
            }
            return best;
        }

        static double Interp(List<(double x, double z)> poly, double x)
        {
            for (int i = 0; i < poly.Count - 1; i++)
                if (x <= poly[i + 1].x) { double u = (x - poly[i].x) / (poly[i + 1].x - poly[i].x); return poly[i].z + u * (poly[i + 1].z - poly[i].z); }
            return poly[poly.Count - 1].z;
        }

        static double NelderMead(Func<double[], double> f, double[] x0, double step, int maxEval) => NelderMead(f, x0, step, maxEval, out _);

        static double NelderMead(Func<double[], double> f, double[] x0, double step, int maxEval, out double[] argmin)
        {
            int n = x0.Length;
            var sx = new double[n + 1][]; var sf = new double[n + 1];
            for (int i = 0; i <= n; i++) { sx[i] = (double[])x0.Clone(); if (i > 0) sx[i][i - 1] += step; sf[i] = f(sx[i]); }
            int evals = n + 1;
            while (evals < maxEval)
            {
                Array.Sort(sf, sx);
                var c = new double[n];
                for (int i = 0; i < n; i++) for (int d = 0; d < n; d++) c[d] += sx[i][d] / n;
                double[] Pt(double t) { var r = new double[n]; for (int d = 0; d < n; d++) r[d] = c[d] + t * (sx[n][d] - c[d]); return r; }
                var xr = Pt(-1); double fr = f(xr); evals++;
                if (fr < sf[0]) { var xe = Pt(-2); double fe = f(xe); evals++; if (fe < fr) { sx[n] = xe; sf[n] = fe; } else { sx[n] = xr; sf[n] = fr; } }
                else if (fr < sf[n - 1]) { sx[n] = xr; sf[n] = fr; }
                else
                {
                    var xc = Pt(fr < sf[n] ? -0.5 : 0.5); double fc = f(xc); evals++;
                    if (fc < Math.Min(fr, sf[n])) { sx[n] = xc; sf[n] = fc; }
                    else { for (int i = 1; i <= n; i++) { for (int d = 0; d < n; d++) sx[i][d] = sx[0][d] + 0.5 * (sx[i][d] - sx[0][d]); sf[i] = f(sx[i]); evals++; } }
                }
            }
            Array.Sort(sf, sx);
            argmin = sx[0];
            return sf[0];
        }
    }

    /// <summary>
    /// Reference heads from an external groundwater model, used as an oracle for <see cref="DarcyGroundwater"/>. The reference code (for example MODFLOW run by whoever has it)
    /// is a black box: this class only reads its result as text, one point per line "x,y,z,head" (metres, same frame as the terrain), '#' starts a comment.
    /// </summary>
    public sealed class HeadReference
    {
        public string Source = "";
        public List<(double x, double y, double z, double head)> Points = new List<(double, double, double, double)>();

        public static HeadReference Parse(string text, string source = "")
        {
            var r = new HeadReference { Source = source };
            foreach (var raw in (text ?? "").Split('\n')) {
                string line = raw.Trim();
                if (line.Length == 0 || line[0] == '#') continue;
                var f = line.Split(',');
                if (f.Length != 4) throw new FormatException("expected x,y,z,head: " + line);
                var v = new double[4];
                for (int i = 0; i < 4; ++i)
                    if (!double.TryParse(f[i].Trim(), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out v[i]) || double.IsNaN(v[i]) || double.IsInfinity(v[i]))
                        throw new FormatException("not a finite number: " + f[i]);
                r.Points.Add((v[0], v[1], v[2], v[3]));
            }
            return r;
        }

        /// <summary> Root mean square and largest absolute difference (m) between <paramref name="modelHead"/> and the reference at the reference points </summary>
        public (double rms, double max, int n) Compare(Func<double, double, double, double> modelHead)
        {
            double s2 = 0, mx = 0; int n = 0;
            foreach (var p in Points) {
                double d = modelHead(p.x, p.y, p.z) - p.head;
                if (double.IsNaN(d)) continue;
                s2 += d * d; mx = Math.Max(mx, Math.Abs(d)); ++n;
            }
            return (n > 0 ? Math.Sqrt(s2 / n) : double.NaN, mx, n);
        }
    }
}
