using System;
using System.Collections.Generic;

namespace LigniteDesktop
{
    // Water management of the lignite demo ("Suempfung"): well galleries lower the groundwater (Theis drawdown, superposed), the pit collects rain and the seepage that the
    // wells did not catch in one sump, pumps lift it out. Everything is a pure function of (original terrain, final terrain, water layout): fixed order of sums,
    // daily steps, no random numbers, no clock. Sources and the assumed values are in docs/design/MINE_WATER_MANAGEMENT.md.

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
        /// <summary> the drawdown that the permit line marks (RWE: the mining boundary is a 1 m drop) </summary>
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
}
