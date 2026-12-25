using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;

namespace LigniteDesktop
{
    /// <summary>
    /// Terrain-aware route planning for the crawler undercarriage: A* over an 8 m grid on the 1 m DGM with a hard limit on the gradient (sourced: 1:18, see <see cref="G3Demos.Demos.ExcavatorSpec.MaxTravelGradeDeg"/>), then line-of-sight shortening and corner rounding (the machine turns on a radius of 50 m and more).
    /// </summary>
    public static class TerrainPlanner
    {
        /// <summary>
        /// Horizontal run per metre of height of the batters of roads, stand planums and belt trenches (named parameter). Public figures: the general inclination of the existing
        /// operating edge slopes of the Hambach pit is 1:3, the planned filled slopes 1:5 (Hambach Vorhabenbeschreibung, Kap. 3.1; the 1:3 north slope is also given at
        /// peter-zenker.de, "Standsicher bis in alle Ewigkeit"); wave-zone slopes 1:20 to 1:30. No public figure exists for the local batter of a road cut or a planum; 1:3 is the
        /// steepest published general inclination of an operating slope and is used here for lack of a better one. Range of the sources: 1:3 to 1:5.
        /// </summary>
        public static double EarthworkBatterHperV { get; set; } = 3.0;
        public static double EarthworkTanBatter => 1.0 / Math.Max(0.5, EarthworkBatterHperV);
        /// <summary>
        /// Batters of the level planum under an excavator, the face next to the machine: cut 1:1.3 (the published working face of a bucket wheel excavator,
        /// 38 degrees, as the dig faces stand); fill 1:1.5 (34 degrees), ASSUMED for loose sandy fill. Not the 1:3 of <see cref="EarthworkBatterHperV"/>, which is the general
        /// inclination of a whole pit side and drew wide flat cones around every machine.
        /// </summary>
        public const double StandCutTanBatter = 1.0 / 1.3, StandFillTanBatter = 1.0 / 1.5;
        /// <summary>
        /// Batter of a belt trench or embankment (named parameter), ASSUMED 1:2: no public figure for it. It is kept steeper than <see cref="EarthworkBatterHperV"/> because the
        /// belt corridors of one network overlap, and a flat batter of a later belt cuts into the graded line of an earlier one (measured: 1:3 gave 21 degrees on a belt graded to 16).
        /// </summary>
        public static double BeltBatterHperV { get; set; } = 2.0;
        /// <summary>
        /// Most earthwork (m3, estimated before carving) one access road may move; a longer or higher road is refused and the station counts as unreachable. ASSUMED (no public figure):
        /// the demo builds a road instantly, so without a cap a relocation of kilometres would silently move tens of millions of m3 (measured: 135 million m3 of fill for 8 legs).
        /// </summary>
        public static double MaxRoadEarthworkM3 { get; set; } = 250_000.0;

        /// <summary> Steepest cross slope (degrees) of the ground across the machine's width (<paramref name="widthM"/>) along a path, sampled every 1.5 m. </summary>
        public static double MaxCrossSlopeDeg(DgmTileStore store, IReadOnlyList<Vector2> path, double widthM)
        {
            double worst = 0.0;
            for (int i = 1; i < path.Count; ++i) {
                Vector2 a = path[i - 1], b = path[i]; float len = Vector2.Distance(a, b);
                if (len < 1e-3f) continue;
                Vector2 d = (b - a) / len, n = new Vector2(-d.Y, d.X);
                for (float t = 0; t <= len; t += 1.5f) {
                    Vector2 p = a + d * t;
                    worst = Math.Max(worst, CrossSlopeDegAt(store, p, n, widthM));
                }
            }
            return worst;
        }

        public static double CrossSlopeDegAt(DgmTileStore store, Vector2 p, Vector2 unitNormal, double widthM)
        {
            float h = (float)(widthM * 0.5);
            double z1 = store.SampleHeight(p.X + unitNormal.X * h, p.Y + unitNormal.Y * h), z0 = store.SampleHeight(p.X - unitNormal.X * h, p.Y - unitNormal.Y * h);
            return Math.Atan(Math.Abs(z1 - z0) / Math.Max(1e-6, widthM)) * 180.0 / Math.PI;
        }

        /// <summary> Baseline (m) over which a route's gradient is measured: about the length of a crawler track, so 1 m DEM noise is not a gradient. </summary>
        public const double GradeBaselineM = 6.0;

        /// <summary>
        /// Largest gradient (degrees) of <paramref name="path"/> measured over <see cref="GradeBaselineM"/> of arc length, sampling the terrain every 1.5 m.
        /// This is the one number a route's contract ("max. grade") is judged by, in the planner, in the machines' travel and in the tests.
        /// </summary>
        public static double MaxGradeDeg(DgmTileStore s, IList<Vector2> path, double baselineM = GradeBaselineM)
        {
            if (s == null || path == null || path.Count < 2) return 0.0;
            var pts = new List<(double d, double z)>();
            double acc = 0.0, next = 0.0;
            pts.Add((0.0, s.SampleHeight(path[0].X, path[0].Y)));
            next = 1.5;
            for (int i = 1; i < path.Count; ++i) {
                Vector2 a = path[i - 1], b = path[i];
                double len = Vector2.Distance(a, b);
                while (len > 1e-6 && next <= acc + len + 1e-9) {
                    double t = (next - acc) / len;
                    var p = Vector2.Lerp(a, b, (float)t);
                    pts.Add((next, s.SampleHeight(p.X, p.Y)));
                    next += 1.5;
                }
                acc += len;
            }
            if (pts[pts.Count - 1].d < acc - 1e-6) pts.Add((acc, s.SampleHeight(path[path.Count - 1].X, path[path.Count - 1].Y)));
            double worst = 0.0;
            int j = 0;
            for (int i = 0; i < pts.Count; ++i) {
                while (j < i && pts[i].d - pts[j].d > baselineM + 1e-9) ++j;
                for (int k = j; k < i; ++k) {
                    double ds = pts[i].d - pts[k].d;
                    if (ds < baselineM * 0.5) break;   // a window shorter than half the baseline is noise, not a gradient
                    worst = Math.Max(worst, Math.Abs(pts[i].z - pts[k].z) / ds);
                }
            }
            return Math.Atan(worst) * 180.0 / Math.PI;
        }

        /// <summary> Tolerance (degrees) above the stated limit that the grade check accepts: the 1.5 m sampling of a bilinear DEM. </summary>
        public const double GradeToleranceDeg = 0.75;

        /// <summary> <see cref="Plan"/> returns the straight line when it keeps the grade contract, before the grid search (default on; off = the old search only, kept for the A/B canary). </summary>
        public static bool StraightLineFirst { get; set; } = true;
        /// <summary> the window (m) around the start-goal box that <see cref="Plan"/> searches (non-wide); the background planner watches the tiles of this window </summary>
        public const float SearchMarginM = 1500f;
        /// <summary>
        /// Plans a crawler route that keeps <paramref name="maxSlopeDeg"/>: A* on an 8 m grid, then shortening and corner rounding. The finished route is measured
        /// (<see cref="MaxGradeDeg"/>): if the smoothed route exceeds the limit the less smoothed routes are tried, and if none keeps it the result is null. A route that
        /// is returned always keeps the grade stated in its status; there is no fallback that ignores the terrain.
        /// </summary>
        public static List<Vector2> Plan(DgmTileStore s, Vector2 from, Vector2 to, float maxSlopeDeg, out string status, bool wide = true)
        {
            status = "";
            if (Vector2.Distance(from, to) < 3f) return new List<Vector2> { from, to };
            double limit = maxSlopeDeg + GradeToleranceDeg;
            if (StraightLineFirst) {
                // the straight line first, judged by the route contract itself (MaxGradeDeg): the grid search below snaps to 8 m nodes and drops a node
                // whose 16 m cell gradient sees a face beside it, so a crawler standing at a face toe found no route for a level 22 m station step and
                // waited a day for an access road (lignite 72 h runs, doc 9.13c)
                var straight = Resample(new List<Vector2> { from, to }, 6f);
                double gs = MaxGradeDeg(s, straight);
                if (gs <= limit) {
                    status = $"Route {PathLength(straight):F0} m, max. grade {gs:F1}° (limit {maxSlopeDeg:F0}°)";
                    return straight;
                }
            }
            float margin = SearchMarginM;
            for (int attempt = 0; attempt < 2; ++attempt) {
                // the search keeps a safety factor below the limit: the finer sampling of the contract can see steeper ground between the 8 m cells
                foreach (double factor in new[] { 0.9, 0.8, 0.7 }) {
                    double tanMax = Math.Tan(maxSlopeDeg * factor * Math.PI / 180.0);
                    var nodes = Search(s, from, to, tanMax, margin);
                    if (nodes == null) break;   // every test of a move only gets stricter with a smaller factor: no route here either
                    var path = FinishRoute(s, from, to, nodes, tanMax, limit, out double g);
                    if (path != null) {
                        status = $"Route {PathLength(path):F0} m, max. grade {g:F1}° (limit {maxSlopeDeg:F0}°)";
                        return path;
                    }
                }
                if (!wide) break;
                margin = 100000f;
            }
            status = $"No route within {maxSlopeDeg:F0}° (target behind a slope without a ramp).";
            return null;
        }

        /// <summary>
        /// Turns the grid nodes of a search into a route: shortening and corner rounding, the smoothest variant first; the first one that keeps
        /// <paramref name="limitDeg"/> (<see cref="MaxGradeDeg"/>) is returned, null if none does.
        /// </summary>
        internal static List<Vector2> FinishRoute(DgmTileStore s, Vector2 from, Vector2 to, List<Vector2> nodes, double tanMax, double limitDeg, out double gradeDeg)
        {
            var raw = new List<Vector2> { from };
            foreach (var n in nodes) raw.Add(n);
            raw.Add(to);
            var shortened = Shorten(s, raw, tanMax);
            var candidates = new Func<List<Vector2>>[] {
                () => Resample(Chaikin(shortened, 2), 6f),
                () => Resample(Chaikin(shortened, 1), 6f),
                () => Resample(shortened, 6f),
                () => Resample(Chaikin(raw, 1), 6f),
                () => Resample(raw, 6f),
            };
            foreach (var make in candidates) {
                var path = make();
                gradeDeg = MaxGradeDeg(s, path);
                if (gradeDeg <= limitDeg) return path;
            }
            gradeDeg = 0.0;
            return null;
        }

        /// <summary>
        /// Plans a crawler route between <paramref name="from"/> and <paramref name="to"/> that keeps <paramref name="maxSlopeDeg"/>, or returns null with the reason.
        /// <paramref name="usedRamp"/> is false and <paramref name="rampSegment"/> empty: the planner no longer invents a ramp over the terrain. A ramp is a designed,
        /// carved object (<see cref="DesignAccessRoad"/>); a route is only ever returned if it satisfies its stated grade on the terrain as it is.
        /// </summary>
        public static List<Vector2> PlanWithRamp(
            DgmTileStore s, Vector2 from, Vector2 to, float maxSlopeDeg,
            out bool usedRamp, out List<Vector2> rampSegment, out string status)
        {
            usedRamp = false;
            rampSegment = new List<Vector2>();
            if (s == null || s.Tiles == null) {
                status = "No terrain loaded.";
                return null;
            }
            return Plan(s, from, to, maxSlopeDeg, out status);
        }

        /// <summary> A graded access road: the route, its width and the earthworks that built it. </summary>
        public sealed class AccessRoad
        {
            public List<Vector2> Route { get; set; }
            public double TargetZ { get; set; }
            public double MaxGradeDeg { get; set; }
            public double CutM3 { get; set; }
            public double FillM3 { get; set; }
            public List<int> TouchedTiles { get; set; } = new List<int>();
        }

        /// <summary>
        /// Designs and builds (carves) a straight access road from <paramref name="from"/> (the ground it starts on keeps its height) to <paramref name="to"/>,
        /// with a constant gradient below <paramref name="maxGradeDeg"/>, and grades a level stand planum of radius <paramref name="standRadiusM"/> at its end.
        /// The end level is the median ground height around <paramref name="to"/>, moved no further than the grade allows. Returns null (nothing is carved)
        /// when the road would leave the terrain or the batters would not meet the ground within the batter limit; the caller treats that as "no route".
        /// The earthworks are booked in the store (<see cref="DgmTileStore.EarthworkCutM3"/>).
        /// </summary>
        public static AccessRoad DesignAccessRoad(DgmTileStore s, Vector2 from, Vector2 to, double maxGradeDeg, double standRadiusM, double roadHalfWidthM = 14.0, double? fromZ = null)
        {
            if (s == null || s.Tiles == null) return null;
            double len = Vector2.Distance(from, to);
            double w = s.WidthMetres, h = s.HeightMetres;
            double edge = standRadiusM + 20.0;
            if (to.X < edge || to.Y < edge || to.X > w - edge || to.Y > h - edge || from.X < roadHalfWidthM || from.Y < roadHalfWidthM || from.X > w - roadHalfWidthM || from.Y > h - roadHalfWidthM) return null;
            double z0 = fromZ ?? s.SampleHeight(from.X, from.Y);
            // median ground level of the stand footprint
            var zs = new List<double>();
            for (int i = 0; i < 16; ++i) {
                double a = i * Math.PI / 8.0;
                zs.Add(s.SampleHeight(to.X + Math.Cos(a) * standRadiusM * 0.5, to.Y + Math.Sin(a) * standRadiusM * 0.5));
                zs.Add(s.SampleHeight(to.X + Math.Cos(a) * standRadiusM, to.Y + Math.Sin(a) * standRadiusM));
            }
            zs.Add(s.SampleHeight(to.X, to.Y));
            zs.Sort();
            double zWish = zs[zs.Count / 2];
            double tanLimit = Math.Tan(maxGradeDeg * 0.8 * Math.PI / 180.0);   // the build keeps 20 % margin below the contract (batter intersections, quantisation)
            // the road climbs (or falls) on its way to the edge of the stand planum and is level on the planum, so the profile has no step at the planum edge
            double roadLen = Math.Max(1.0, len - standRadiusM);
            double maxDz = tanLimit * roadLen;
            double z1 = z0 + Math.Clamp(zWish - z0, -maxDz, maxDz);
            // the batters (1:2) must meet the ground within the batter limit of the grading (90 m): otherwise a cliff would be left at the edge
            if (Math.Abs(zWish - z1) > 40.0) return null;
            Vector2 dir = len > 1e-6 ? (to - from) / (float)len : Vector2.UnitX;
            Vector2 edge1 = len > standRadiusM + 1.0 ? to - dir * (float)standRadiusM : from;
            // estimate the earthwork before carving anything: a road that would move more than the cap is no option (it would be built instantly, so an unlimited road hides what a real relocation costs)
            double est = 0.0;
            for (double d = 5.0; d < len; d += 10.0) {
                Vector2 pt = from + dir * (float)d;
                double zr = d <= len - standRadiusM ? z0 + (z1 - z0) * Math.Min(1.0, d / roadLen) : z1;
                double dz = Math.Abs(s.SampleHeight(pt.X, pt.Y) - zr);
                est += dz * (2.0 * roadHalfWidthM + dz * EarthworkBatterHperV) * 10.0;
            }
            if (est > MaxRoadEarthworkM3) return null;
            var centre = new List<Vector2> { from, edge1, to };
            var zc = new List<double> { z0, z1, z1 };
            var touched = new HashSet<int>();
            double cut1 = 0, fill1 = 0;
            double tanBatter = EarthworkTanBatter;
            s.EarthworkTag = "road";
            var tt1 = s.GradeCorridor(centre, zc, roadHalfWidthM, tanBatter, tanBatter, out double c1, out double f1);
            foreach (int t in tt1) touched.Add(t);
            cut1 += c1; fill1 += f1;
            var tt2 = s.GradeCorridor(new List<Vector2> { to }, new List<double> { z1 }, standRadiusM, tanBatter, tanBatter, out double c2, out double f2);
            foreach (int t in tt2) touched.Add(t);
            cut1 += c2; fill1 += f2;
            var route = Resample(new List<Vector2> { from, to }, 6f);
            return new AccessRoad { Route = route, TargetZ = z1, MaxGradeDeg = MaxGradeDeg(s, route), CutM3 = cut1, FillM3 = fill1, TouchedTiles = new List<int>(touched) };
        }

        /// <summary>
        /// Most earthwork (m3, estimated before carving) one haul ramp may move (named parameter, ASSUMED: no public figure found). The estimate prices every metre of the road for what the
        /// design height differs from the ground; the search minimises length plus earthwork, so ramps follow existing slopes where they can.
        /// </summary>
        public static double MaxRampEarthworkM3 { get; set; } = 3_000_000.0;
        /// <summary> Earthwork rate (m3 per hour) of the dozer fleet that builds roads and ramps (named parameter, ASSUMED: no public figure found). A machine that needs a new road waits for its volume divided by this rate. </summary>
        public static double EarthworkRateM3PerHour { get; set; } = 2000.0;

        /// <summary>
        /// Designs and builds a graded haul ramp from <paramref name="from"/> to <paramref name="to"/> that changes level: a search over cells of 40 m, 8 headings (a turn of at most 45 degrees per
        /// 40 m move, so the radius stays above about 50 m, the turning radius of the big machines) and design heights in steps of 0.75 m, with at most 80 % of the grade limit between cells.
        /// Cost = length + 0.0015 per m3 of earthwork, so the road hugs existing slopes and gains length by bends (switchbacks) where the slope is too steep. Null when no ramp exists within
        /// <see cref="MaxRampEarthworkM3"/> or the search limit. The corridor (width 2 x <paramref name="halfWidthM"/>) is graded to the design profile and the stand planum at the end.
        /// </summary>
        public static AccessRoad DesignRamp(DgmTileStore s, Vector2 from, Vector2 to, double maxGradeDeg, double standRadiusM, double halfWidthM, double? fromZ = null)
        {
            if (s == null || s.Tiles == null) return null;
            const float cell = 40f; const double dzStep = 0.75; const double lambda = 0.0015; const int maxExpansions = 3_000_000;
            double w = s.WidthMetres, h = s.HeightMetres, margin = 100.0 + halfWidthM;
            if (to.X < margin || to.Y < margin || to.X > w - margin || to.Y > h - margin || from.X < margin * 0.5 || from.Y < margin * 0.5 || from.X > w - margin * 0.5 || from.Y > h - margin * 0.5) return null;
            double tanD = Math.Tan(maxGradeDeg * 0.8 * Math.PI / 180.0);
            double z0 = fromZ ?? s.SampleHeight(from.X, from.Y);
            double zWish = s.SampleHeight(to.X, to.Y);
            double bx0 = Math.Max(margin, Math.Min(from.X, to.X) - 1500), bx1 = Math.Min(w - margin, Math.Max(from.X, to.X) + 1500);
            double by0 = Math.Max(margin, Math.Min(from.Y, to.Y) - 1500), by1 = Math.Min(h - margin, Math.Max(from.Y, to.Y) + 1500);
            // the grid is anchored on the start point: the road leaves exactly where the machine stands (an offset start made a V turn at the start whose two legs overlapped)
            bx0 = from.X - Math.Floor((from.X - bx0) / cell) * cell; by0 = from.Y - Math.Floor((from.Y - by0) / cell) * cell;
            int nx = (int)((bx1 - bx0) / cell) + 1, ny = (int)((by1 - by0) / cell) + 1;
            if (nx < 3 || ny < 3 || nx > 1000 || ny > 1000) return null;
            int[] dxs = { 1, 1, 0, -1, -1, -1, 0, 1 }, dys = { 0, 1, 1, 1, 0, -1, -1, -1 };
            const int zOff = 1024;
            long Key(int ix, int iy, int hd, int lv) => (((long)ix * 1024 + iy) * 8 + hd) * 2048 + (lv + zOff);
            Vector2 CellPos(int ix, int iy) => new Vector2((float)(bx0 + ix * cell), (float)(by0 + iy * cell));
            int sx = (int)Math.Round((from.X - bx0) / cell), sy = (int)Math.Round((from.Y - by0) / cell);
            sx = Math.Clamp(sx, 0, nx - 1); sy = Math.Clamp(sy, 0, ny - 1);
            double Heur(int ix, int iy, int lv) { var p = CellPos(ix, iy); return Math.Max(Vector2.Distance(p, to), Math.Abs(z0 + lv * dzStep - zWish) / tanD); }
            var g = new Dictionary<long, double>(); var parent = new Dictionary<long, long>();
            var heap = new List<(double f, long key)>();
            void Push((double f, long key) e) { heap.Add(e); int i = heap.Count - 1; while (i > 0) { int p = (i - 1) / 2; if (heap[p].f <= heap[i].f) break; (heap[p], heap[i]) = (heap[i], heap[p]); i = p; } }
            (double f, long key) Pop() { var top = heap[0]; var last = heap[heap.Count - 1]; heap.RemoveAt(heap.Count - 1); if (heap.Count > 0) { heap[0] = last; int i = 0; while (true) { int l = 2 * i + 1, r = l + 1, m = i; if (l < heap.Count && heap[l].f < heap[m].f) m = l; if (r < heap.Count && heap[r].f < heap[m].f) m = r; if (m == i) break; (heap[m], heap[i]) = (heap[i], heap[m]); i = m; } } return top; }
            for (int hd = 0; hd < 8; ++hd) { long k = Key(sx, sy, hd, 0); g[k] = 0.0; Push((Heur(sx, sy, 0), k)); }
            long goal = -1; int expansions = 0;
            while (heap.Count > 0 && expansions++ < maxExpansions) {
                var (f, key) = Pop();
                int lv = (int)(key % 2048) - zOff; long rest = key / 2048; int hd0 = (int)(rest % 8); rest /= 8; int iy = (int)(rest % 1024), ix = (int)(rest / 1024);
                double gc = g[key];
                if (f - Heur(ix, iy, lv) > gc + 1e-6) continue;   // stale entry
                var pc = CellPos(ix, iy);
                if (Vector2.Distance(pc, to) <= cell * 1.2f && Math.Abs(z0 + lv * dzStep - zWish) <= 2.0) { goal = key; break; }
                for (int dh = -1; dh <= 1; ++dh) {
                    int hd = (hd0 + dh + 8) % 8, jx = ix + dxs[hd], jy = iy + dys[hd];
                    if (jx < 0 || jy < 0 || jx >= nx || jy >= ny) continue;
                    double d = (dxs[hd] != 0 && dys[hd] != 0) ? cell * 1.41421356 : cell;
                    int maxL = (int)Math.Floor(tanD * d / dzStep);
                    var pn = CellPos(jx, jy);
                    for (int dl = -maxL; dl <= maxL; ++dl) {
                        int lv2 = lv + dl; if (lv2 < -zOff + 1 || lv2 > zOff - 1) continue;
                        double zd = z0 + lv2 * dzStep, dev = Math.Abs(s.SampleHeight(pn.X, pn.Y) - zd);
                        if (dev > 60.0) continue;
                        double cost = d + lambda * dev * (2.0 * halfWidthM + dev * EarthworkBatterHperV) * d;
                        long k2 = Key(jx, jy, hd, lv2); double g2 = gc + cost;
                        if (g.TryGetValue(k2, out var gOld) && gOld <= g2) continue;
                        g[k2] = g2; parent[k2] = key; Push((g2 + Heur(jx, jy, lv2), k2));
                    }
                }
            }
            if (goal < 0) return null;
            var cells = new List<(Vector2 p, double z)>();
            for (long k = goal; ; ) {
                int lv = (int)(k % 2048) - zOff; long rest = k / 2048; rest /= 8; int iy = (int)(rest % 1024), ix = (int)(rest / 1024);
                cells.Add((CellPos(ix, iy), z0 + lv * dzStep));
                if (!parent.TryGetValue(k, out long pk)) break;
                k = pk;
            }
            cells.Reverse();
            double zGoal = cells[cells.Count - 1].z;
            var centre = new List<Vector2> { from }; var zc = new List<double> { z0 };
            foreach (var c in cells) { if (Vector2.Distance(c.p, centre[centre.Count - 1]) < 1f) continue; centre.Add(c.p); zc.Add(c.z); }
            centre.Add(to); zc.Add(zGoal);
            // earthwork estimate from the profile (the search priced it per cell); refuse before carving anything
            double est = 0.0;
            for (int i = 1; i < centre.Count; ++i) {
                float len = Vector2.Distance(centre[i - 1], centre[i]);
                for (float t = 5f; t < len; t += 10f) {
                    var p = Vector2.Lerp(centre[i - 1], centre[i], t / len); double zr = zc[i - 1] + (zc[i] - zc[i - 1]) * t / len;
                    double dz = Math.Abs(s.SampleHeight(p.X, p.Y) - zr);
                    est += dz * (2.0 * halfWidthM + dz * EarthworkBatterHperV) * 10.0;
                }
            }
            if (est > MaxRampEarthworkM3) return null;
            var touched = new HashSet<int>();
            double c1, f1, c2, f2;
            s.EarthworkTag = "ramp";
            foreach (int t in s.GradeCorridor(centre, zc, halfWidthM, EarthworkTanBatter, EarthworkTanBatter, out c1, out f1, maxBatterM: 90.0)) touched.Add(t);
            foreach (int t in s.GradeCorridor(new List<Vector2> { to }, new List<double> { zGoal }, standRadiusM, EarthworkTanBatter, EarthworkTanBatter, out c2, out f2)) touched.Add(t);
            var route = Resample(centre, 6f);
            return new AccessRoad { Route = route, TargetZ = zGoal, MaxGradeDeg = MaxGradeDeg(s, route), CutM3 = c1 + c2, FillM3 = f1 + f2, TouchedTiles = new List<int>(touched) };
        }

        /// <summary>
        /// Plans a chain of dead-straight conveyor belt flights (each flight runs straight from drive to transfer station,
        /// with transfer chutes at direction changes, max 14-18 deg ramp slope, preferring flat benches/Sohlen).
        /// </summary>
        public static List<Vector2> PlanConveyorRoute(DgmTileStore s, Vector2 from, Vector2 to, float maxSlopeDeg = 16f)
        {
            if (s == null || s.Tiles == null || Vector2.Distance(from, to) < 40f || !float.IsFinite(maxSlopeDeg) || maxSlopeDeg <= 0f)
                return new List<Vector2> { from, to };

            // Prefer real Hambach typical (~2 deg) and ramp-p75 (~5.5 deg) grades (#3146 Phase 2) before climbing to the 16 deg ceiling.
            var candidates = new List<float>(4);
            float typical = Math.Min((float)BeltTypicalGradeDeg, maxSlopeDeg);
            float prefRamp = Math.Min((float)BeltPreferredRampGradeDeg, maxSlopeDeg);
            if (typical > 0f) candidates.Add(typical);
            if (prefRamp > typical + 0.1f) candidates.Add(prefRamp);
            if (candidates.Count == 0 || maxSlopeDeg > candidates[candidates.Count - 1] + 0.1f) candidates.Add(maxSlopeDeg);
            float fallback = Math.Max(maxSlopeDeg, 22f);
            if (fallback > candidates[candidates.Count - 1] + 0.1f) candidates.Add(fallback);

            double directDist = Vector2.Distance(from, to);
            List<Vector2> bestFallback = null;
            foreach (float deg in candidates) {
                double tanMax = Math.Tan(deg * Math.PI / 180.0);
                var path = SearchCoarse(s, from, to, tanMax, 40f);
                if (path != null) {
                    path.Insert(0, from);
                    path.Add(to);
                    var route = SimplifyToStraightFlights(s, path, tanMax, 45f);
                    if (deg >= maxSlopeDeg - 0.1f || PolylineLength(route) <= directDist * BeltGentleDetourMaxRatio)
                        return route;
                    if (bestFallback == null) bestFallback = route;
                }
            }
            return bestFallback ?? new List<Vector2> { from, to };
        }

        static double PolylineLength(IReadOnlyList<Vector2> pts)
        {
            double len = 0.0;
            for (int i = 0; i + 1 < pts.Count; ++i) len += Vector2.Distance(pts[i], pts[i + 1]);
            return len;
        }

        /// <summary>
        /// Maximum detour ratio (route length / direct distance) allowed when preferring gentler belt tiers below <c>maxSlopeDeg</c>.
        /// Backed by #3146 Phase 2 real Hambach belts: full 2023+2025 chains (n = 18): median 1.164, p90 1.337, p95 1.435, max 1.473;
        /// 2-leg pairs (n = 54): p95 1.496, max 1.568. Set to 1.50 to cover 100 % of measured full chains while rejecting excessive detours (&gt; 1.50x).
        /// </summary>
        public const double BeltGentleDetourMaxRatio = 1.50;

        /// <summary> Typical grade (degrees) of real unchanged conveyor corridors (#3146 Phase 2 median: 1.91 deg overall, 2.04 deg ramp legs). </summary>
        public const double BeltTypicalGradeDeg = 2.0;

        /// <summary> Preferred ramp grade (degrees) before climbing toward the ceiling (#3146 Phase 2 unchanged ramp-leg p75: 5.71 deg). </summary>
        public const double BeltPreferredRampGradeDeg = 5.5;

        /// <summary> Steepest gradient (degrees) a belt may have: typical belts carry 16 to 18 degrees (assumed 16, ceiling unchanged per #3146 Phase 2). </summary>
        public const double BeltMaxGradeDeg = 16.0;

        static List<Vector2> Reversed(List<Vector2> l) { var r = new List<Vector2>(l); r.Reverse(); return r; }
        /// <summary> how many samples before the last one lie within <paramref name="arc"/> (path length) of the end </summary>
        internal static int SamplesInsidePad(List<Vector2> pts, double arc)
        {
            double acc = 0; int c = 0;
            for (int i = pts.Count - 1; i > 0; --i) { acc += Vector2.Distance(pts[i], pts[i - 1]); if (acc < arc && i - 1 > 0) ++c; else break; }
            return c;
        }
        /// <summary> the point at arc length <paramref name="arc"/> back from the last point of the polyline; false if the polyline is not longer than that </summary>
        internal static bool PointAtArcFromEnd(List<Vector2> pts, double arc, out Vector2 p)
        {
            p = default;
            double acc = 0;
            for (int i = pts.Count - 1; i > 0; --i) {
                double len = Vector2.Distance(pts[i], pts[i - 1]);
                if (acc + len >= arc && len > 1e-6) { p = Vector2.Lerp(pts[i], pts[i - 1], (float)((arc - acc) / len)); return acc + len > arc + 1.0 || i > 1; }
                acc += len;
            }
            return false;
        }

        /// <summary>
        /// Lays a belt line on a planum: a grade profile is fitted to the ground along <paramref name="line"/> (every 15 m, forward and backward clamped to 80 % of
        /// <paramref name="maxGradeDeg"/>) and the corridor of the belt (12 m wide, batters <see cref="BeltBatterHperV"/>) is graded to it. The earthworks are booked in the store.
        /// Returns the tile indices that changed (the caller reports them to the viewport).
        /// </summary>
        public static List<int> GradeBeltLine(DgmTileStore s, IReadOnlyList<Vector2> line, double maxGradeDeg = BeltMaxGradeDeg, bool usePlan = true)
        {
            if (s == null || s.Tiles == null || line == null || line.Count < 2) return new List<int>();
            s.EarthworkTag = "belt";
            var dense = Resample(new List<Vector2>(line), 15f);
            if (dense.Count < 2) return new List<int>();
            if (Vector2.Distance(dense[dense.Count - 1], line[line.Count - 1]) > 0.5f) dense.Add(line[line.Count - 1]);
            double tan = Math.Tan(maxGradeDeg * 0.8 * Math.PI / 180.0);
            int n = dense.Count;
            var z = new List<double>(n);
            var pinned = new List<bool>(n);
            for (int i = 0; i < n; ++i) { double zi = s.SampleHeight(dense[i].X, dense[i].Y); bool pi = false; if (s.StandLevelAt(dense[i].X, dense[i].Y, out double sz)) { zi = sz; pi = true; } z.Add(zi); pinned.Add(pi); }   // a belt crosses a level stand at its level (I6)
            if (usePlan && s.UseNetworkPlan && s.TryGetBeltPlan(line, out List<Vector2> stalePts, out _) && (Vector2.Distance(stalePts[0], line[0]) > 1.5f || Vector2.Distance(stalePts[stalePts.Count - 1], line[line.Count - 1]) > 1.5f))
            {   // the belt has moved or been extended with its machine since the plan was made: that plan is for another line, not an outgrown one (no fallback, no re-plan); the belt is graded from the ground like a belt without a plan
                s.NotePlanStale();
                return GradeBeltLine(s, line, maxGradeDeg, usePlan: false);
            }
            if (usePlan && s.UseNetworkPlan && s.TryGetBeltPlan(line, out List<Vector2> planPts, out List<double> planZ))   // the plan holds the whole chain (samples, joint pads, crossings) at its heights: the corridor is cut to it as it is
            {
                var planned = s.GradeCorridor(planPts, planZ, 6.0, 1.0 / BeltBatterHperV, 1.0 / BeltBatterHperV, out _, out _, maxBatterM: 40.0);
                if (MaxGradeDeg(s, new List<Vector2>(line)) <= maxGradeDeg + GradeToleranceDeg * 0.5) return planned;
                // the plan was made on older ground (a dig or a dump has changed it since): the line is graded from the ground as it is, like a belt without a plan
                s.NotePlanFallback(line);
                var rest = GradeBeltLine(s, line, maxGradeDeg, usePlan: false); rest.AddRange(planned); return rest;
            }
            // I2 at a joint (another belt starts or ends where this one does): both belts take the same height there (the ground at the node, which the belt graded first left as its pad) and run level through the 6 m pad that both corridors
            // share, so the two profiles join without a step; the pad ends 7 m from the joint, where the grade limit takes over
            const double JointPadM = 7.0;
            bool jStart = s.IsProtectedJoint(line, dense[0]), jEnd = s.IsProtectedJoint(line, dense[n - 1]);
            if (jEnd && n >= 2) { double zj = z[n - 1]; pinned[n - 1] = true; if (PointAtArcFromEnd(dense, JointPadM, out Vector2 pe)) { int cut = SamplesInsidePad(dense, JointPadM); dense.RemoveRange(dense.Count - 1 - cut, cut); z.RemoveRange(z.Count - 1 - cut, cut); pinned.RemoveRange(pinned.Count - 1 - cut, cut); dense.Insert(dense.Count - 1, pe); z.Insert(z.Count - 1, zj); pinned.Insert(pinned.Count - 1, true); } }   // samples inside the pad are replaced by the pad point (they would sit between it and the joint and make a step)
            if (jStart && dense.Count >= 2) { double zj = z[0]; pinned[0] = true; if (PointAtArcFromEnd(Reversed(dense), JointPadM, out Vector2 ps)) { int cut = SamplesInsidePad(Reversed(dense), JointPadM); dense.RemoveRange(1, cut); z.RemoveRange(1, cut); pinned.RemoveRange(1, cut); dense.Insert(1, ps); z.Insert(1, zj); pinned.Insert(1, true); } }
            n = dense.Count;
            for (int pass = 0; pass < 2; ++pass) {
                for (int i = 1; i < n; ++i) { double d = Vector2.Distance(dense[i], dense[i - 1]); if (!pinned[i]) z[i] = Math.Clamp(z[i], z[i - 1] - tan * d, z[i - 1] + tan * d); }
                for (int i = n - 2; i >= 0; --i) { double d = Vector2.Distance(dense[i], dense[i + 1]); if (!pinned[i]) z[i] = Math.Clamp(z[i], z[i + 1] - tan * d, z[i + 1] + tan * d); }
            }
            // two pinned heights (stand levels, joints) that are further apart than the clamp allows leave the clamp passes no solution: the sequential clamp then puts the whole drop into the one
            // step next to the first pin; the unpinned vertices between the pins take the uniform slope instead (the smallest maximum grade the pins allow)
            for (int a = 0; a < n; ) {
                if (!pinned[a]) { ++a; continue; }
                int b = a + 1; while (b < n && !pinned[b]) ++b;
                if (b < n && b > a + 1) {
                    double len = 0.0; var arc = new double[b - a + 1];
                    for (int i = a + 1; i <= b; ++i) { len += Vector2.Distance(dense[i], dense[i - 1]); arc[i - a] = len; }
                    if (len > 1e-6 && Math.Abs(z[b] - z[a]) > tan * len) for (int i = a + 1; i < b; ++i) z[i] = z[a] + (z[b] - z[a]) * arc[i - a] / len;
                }
                a = b;
            }
            return s.GradeCorridor(dense, z, 6.0, 1.0 / BeltBatterHperV, 1.0 / BeltBatterHperV, out _, out _, maxBatterM: 40.0);
        }

        /// <summary>
        /// Grades a corridor to a profile that follows the ground within a grade limit (every 15 m, forward and backward clamped to 80 % of <paramref name="maxGradeDeg"/>): the smallest earthwork
        /// that makes a track traversable, instead of levelling it to a fixed height. Booked under <paramref name="tag"/>; the volumes are returned.
        /// </summary>
        public static List<int> GradeProfileLine(DgmTileStore s, IReadOnlyList<Vector2> line, double maxGradeDeg, double halfWidthM, string tag, out double cutM3, out double fillM3)
            => GradeProfileLine(s, line, maxGradeDeg, halfWidthM, tag, double.NaN, out cutM3, out fillM3);

        /// <summary>
        /// As above; with a finite <paramref name="chordBandM"/> the profile also stays within that distance of the straight chord between its ends, so a
        /// track that must be smooth along its length (a spreader's moved belt line, judged by its roughness against the chord) is graded to that contract
        /// and not only to the grade limit (concept doc 9.14).
        /// </summary>
        public static List<int> GradeProfileLine(DgmTileStore s, IReadOnlyList<Vector2> line, double maxGradeDeg, double halfWidthM, string tag, double chordBandM, out double cutM3, out double fillM3)
        {
            cutM3 = 0.0; fillM3 = 0.0;
            if (s == null || s.Tiles == null || line == null || line.Count < 2) return new List<int>();
            var dense = Resample(new List<Vector2>(line), 15f);
            if (dense.Count < 2) return new List<int>();
            if (Vector2.Distance(dense[dense.Count - 1], line[line.Count - 1]) > 0.5f) dense.Add(line[line.Count - 1]);
            double tan = Math.Tan(maxGradeDeg * 0.8 * Math.PI / 180.0);
            int n = dense.Count; var z = new double[n];
            for (int i = 0; i < n; ++i) z[i] = s.SampleHeight(dense[i].X, dense[i].Y);
            bool band = chordBandM >= 0.0 && !double.IsInfinity(chordBandM);   // NaN or infinite: no band
            double z0 = z[0], zn = z[n - 1], total = 0.0;
            var along = new double[n];
            for (int i = 1; i < n; ++i) { total += Vector2.Distance(dense[i], dense[i - 1]); along[i] = total; }
            for (int pass = 0; pass < (band ? 6 : 2); ++pass) {
                if (band) for (int i = 0; i < n; ++i) { double c = z0 + (zn - z0) * (total > 0.0 ? along[i] / total : 0.0); z[i] = Math.Clamp(z[i], c - chordBandM, c + chordBandM); }
                for (int i = 1; i < n; ++i) { double d = Vector2.Distance(dense[i], dense[i - 1]); z[i] = Math.Clamp(z[i], z[i - 1] - tan * d, z[i - 1] + tan * d); }
                for (int i = n - 2; i >= 0; --i) { double d = Vector2.Distance(dense[i], dense[i + 1]); z[i] = Math.Clamp(z[i], z[i + 1] - tan * d, z[i + 1] + tan * d); }
            }
            s.EarthworkTag = tag;
            return s.GradeCorridor(dense, z, halfWidthM, EarthworkTanBatter, EarthworkTanBatter, out cutM3, out fillM3);
        }

        static List<Vector2> SimplifyToStraightFlights(DgmTileStore s, List<Vector2> pts, double tanMax, float tolM)
        {
            if (pts.Count <= 2) return pts;
            var res = new List<Vector2> { pts[0] };
            int i = 0;
            while (i < pts.Count - 1) {
                int far = pts.Count - 1;
                while (far > i + 1) {
                    if (FlightValid(s, pts, i, far, tanMax, tolM)) break;
                    far--;
                }
                res.Add(pts[far]);
                i = far;
            }
            return res;
        }

        static bool FlightValid(DgmTileStore s, List<Vector2> pts, int aIdx, int bIdx, double tanMax, float tolM)
        {
            Vector2 a = pts[aIdx], b = pts[bIdx];
            float len = Vector2.Distance(a, b);
            if (len < 1f) return true;
            Vector2 dir = (b - a) / len;
            for (int k = aIdx + 1; k < bIdx; ++k) {
                Vector2 v = pts[k] - a;
                float perp = MathF.Abs(v.X * dir.Y - v.Y * dir.X);
                if (perp > tolM) return false;
            }
            int steps = Math.Max(2, (int)(len / 35f));
            float prevZ = s.SampleHeight(a.X, a.Y);
            float stepLen = len / steps;
            for (int k = 1; k <= steps; ++k) {
                Vector2 p = Vector2.Lerp(a, b, (float)k / steps);
                float z = s.SampleHeight(p.X, p.Y);
                if (Math.Abs(z - prevZ) / stepLen > tanMax * 1.15) return false;
                prevZ = z;
            }
            return true;
        }

        static List<Vector2> SearchCoarse(DgmTileStore s, Vector2 a, Vector2 b, double tanMax, float cell)
        {
            float margin = 2500f;
            float minX = Math.Max(0f, Math.Min(a.X, b.X) - margin), maxX = Math.Min((float)s.WidthMetres - 1, Math.Max(a.X, b.X) + margin);
            float minY = Math.Max(0f, Math.Min(a.Y, b.Y) - margin), maxY = Math.Min((float)s.HeightMetres - 1, Math.Max(a.Y, b.Y) + margin);
            int nx = (int)((maxX - minX) / cell) + 1, ny = (int)((maxY - minY) / cell) + 1;
            var h = new float[nx * ny];
            System.Threading.Tasks.Parallel.For(0, ny, j => {
                for (int i = 0; i < nx; ++i) h[j * nx + i] = s.SampleHeight(minX + i * cell, minY + j * cell);
            });
            int Idx(int i, int j) => j * nx + i;
            int si = Math.Clamp((int)Math.Round((a.X - minX) / cell), 0, nx - 1), sj = Math.Clamp((int)Math.Round((a.Y - minY) / cell), 0, ny - 1);
            int gi = Math.Clamp((int)Math.Round((b.X - minX) / cell), 0, nx - 1), gj = Math.Clamp((int)Math.Round((b.Y - minY) / cell), 0, ny - 1);
            int start = Idx(si, sj), goal = Idx(gi, gj);

            var g = new float[nx * ny];
            Array.Fill(g, float.MaxValue);
            var parent = new int[nx * ny];
            Array.Fill(parent, -1);
            var closed = new bool[nx * ny];
            var open = new PriorityQueue<int, float>();
            g[start] = 0;
            open.Enqueue(start, 0);
            int[] di = { 1, -1, 0, 0, 1, 1, -1, -1 }, dj = { 0, 0, 1, -1, 1, -1, 1, -1 };
            while (open.Count > 0) {
                int cur = open.Dequeue();
                if (closed[cur]) continue;
                closed[cur] = true;
                if (cur == goal) {
                    var res = new List<Vector2>();
                    for (int n = cur; n >= 0; n = parent[n]) res.Add(new Vector2(minX + (n % nx) * cell, minY + (n / nx) * cell));
                    res.Reverse();
                    return res;
                }
                int ci = cur % nx, cj = cur / nx;
                for (int k = 0; k < 8; ++k) {
                    int ni = ci + di[k], nj = cj + dj[k];
                    if (ni < 0 || nj < 0 || ni >= nx || nj >= ny) continue;
                    int n = Idx(ni, nj);
                    if (closed[n]) continue;
                    float dist = cell * (k < 4 ? 1f : 1.4142f);
                    double slope = Math.Abs(h[n] - h[cur]) / dist;
                    if (slope > tanMax) continue;
                    // Strongly prefer flat benches (Sohlen) and gentle conveyor ramps over sloped faces
                    int i0 = Math.Max(0, ni - 1), i1 = Math.Min(nx - 1, ni + 1), j0 = Math.Max(0, nj - 1), j1 = Math.Min(ny - 1, nj + 1);
                    double gx = (h[Idx(i1, nj)] - h[Idx(i0, nj)]) / ((i1 - i0) * cell);
                    double gy = (h[Idx(ni, j1)] - h[Idx(ni, j0)]) / ((j1 - j0) * cell);
                    double localSlope = Math.Sqrt(gx * gx + gy * gy);
                    double penalty = 1.0 + 14.0 * Math.Pow(slope / tanMax, 2) + 8.0 * Math.Pow(Math.Min(1.5, localSlope / tanMax), 2);
                    float ng = g[cur] + (float)(dist * penalty);
                    if (ng < g[n]) {
                        g[n] = ng;
                        parent[n] = cur;
                        float rem = MathF.Sqrt((ni - gi) * (ni - gi) + (nj - gj) * (nj - gj)) * cell;
                        open.Enqueue(n, ng + rem * 1.15f);
                    }
                }
            }
            return null;
        }

        static List<Vector2> Search(DgmTileStore s, Vector2 a, Vector2 b, double tanMax, float margin)
        {
            const float cell = 8f;
            float minX = Math.Max(0f, Math.Min(a.X, b.X) - margin), maxX = Math.Min((float)s.WidthMetres - 1, Math.Max(a.X, b.X) + margin);
            float minY = Math.Max(0f, Math.Min(a.Y, b.Y) - margin), maxY = Math.Min((float)s.HeightMetres - 1, Math.Max(a.Y, b.Y) + margin);
            int nx = (int)((maxX - minX) / cell) + 1, ny = (int)((maxY - minY) / cell) + 1;
            var h = new float[nx * ny];
            System.Threading.Tasks.Parallel.For(0, ny, j => {
                for (int i = 0; i < nx; ++i) h[j * nx + i] = s.SampleHeight(minX + i * cell, minY + j * cell);
            });
            int Idx(int i, int j) => j * nx + i;
            int si = Math.Clamp((int)Math.Round((a.X - minX) / cell), 0, nx - 1), sj = Math.Clamp((int)Math.Round((a.Y - minY) / cell), 0, ny - 1);
            int gi = Math.Clamp((int)Math.Round((b.X - minX) / cell), 0, nx - 1), gj = Math.Clamp((int)Math.Round((b.Y - minY) / cell), 0, ny - 1);
            int start = Idx(si, sj), goal = Idx(gi, gj);

            double Grad(int i, int j)
            {
                int i0 = Math.Max(0, i - 1), i1 = Math.Min(nx - 1, i + 1), j0 = Math.Max(0, j - 1), j1 = Math.Min(ny - 1, j + 1);
                double gx = (h[Idx(i1, j)] - h[Idx(i0, j)]) / ((i1 - i0) * cell);
                double gy = (h[Idx(i, j1)] - h[Idx(i, j0)]) / ((j1 - j0) * cell);
                return Math.Sqrt(gx * gx + gy * gy);
            }

            var g = new float[nx * ny];
            Array.Fill(g, float.MaxValue);
            var parent = new int[nx * ny];
            Array.Fill(parent, -1);
            var closed = new bool[nx * ny];
            var open = new PriorityQueue<int, float>();
            g[start] = 0;
            open.Enqueue(start, 0);
            int[] di = { 1, -1, 0, 0, 1, 1, -1, -1 }, dj = { 0, 0, 1, -1, 1, -1, 1, -1 };
            while (open.Count > 0) {
                int cur = open.Dequeue();
                if (closed[cur]) continue;
                closed[cur] = true;
                if (cur == goal) {
                    var res = new List<Vector2>();
                    for (int n = cur; n >= 0; n = parent[n]) res.Add(new Vector2(minX + (n % nx) * cell, minY + (n / nx) * cell));
                    res.Reverse();
                    return res;
                }
                int ci = cur % nx, cj = cur / nx;
                for (int k = 0; k < 8; ++k) {
                    int ni = ci + di[k], nj = cj + dj[k];
                    if (ni < 0 || nj < 0 || ni >= nx || nj >= ny) continue;
                    int n = Idx(ni, nj);
                    if (closed[n]) continue;
                    float dist = cell * (k < 4 ? 1f : 1.4142f);
                    double slopeMove = Math.Abs(h[n] - h[cur]) / dist;
                    if (slopeMove > tanMax) continue;
                    double gr = Grad(ni, nj);
                    if (gr > tanMax * 1.5) continue;
                    if (!FineMoveOk(s, minX + ci * cell, minY + cj * cell, minX + ni * cell, minY + nj * cell, tanMax)) continue;
                    double rel = slopeMove / tanMax, relG = gr / (tanMax * 1.5);
                    float cost = (float)(dist * (1.0 + 3.0 * rel * rel + 2.0 * relG * relG));
                    float ng = g[cur] + cost;
                    if (ng < g[n]) {
                        g[n] = ng; parent[n] = cur;
                        float hx = (gi - ni) * cell, hy = (gj - nj) * cell;
                        open.Enqueue(n, ng + MathF.Sqrt(hx * hx + hy * hy));
                    }
                }
            }
            return null;
        }

        /// <summary> The finer check of one A* move: the 3 m gradient at 1.5 m sampling, so a small step between two cell centres is seen as the contract (<see cref="MaxGradeDeg"/>) sees it. </summary>
        static bool FineMoveOk(DgmTileStore s, float ax, float ay, float bx, float by, double tanMax)
        {
            float len = MathF.Sqrt((bx - ax) * (bx - ax) + (by - ay) * (by - ay));
            int n = Math.Max(2, (int)MathF.Ceiling(len / 1.5f));
            float z2 = s.SampleHeight(ax, ay), z1 = z2, z0 = z2;
            double lim = tanMax * 1.1;
            for (int k = 1; k <= n; ++k) {
                float t = (float)k / n;
                float z = s.SampleHeight(ax + (bx - ax) * t, ay + (by - ay) * t);
                if (k >= 2 && Math.Abs(z - z0) / (2.0 * len / n) > lim) return false;
                z0 = z1; z1 = z;
            }
            return true;
        }

        static bool Passable(DgmTileStore s, Vector2 a, Vector2 b, double tanMax)
        {
            float len = Vector2.Distance(a, b);
            int n = Math.Max(1, (int)Math.Ceiling(len / 4f));
            float prev = s.SampleHeight(a.X, a.Y);
            for (int k = 1; k <= n; ++k) {
                Vector2 p = Vector2.Lerp(a, b, (float)k / n);
                float z = s.SampleHeight(p.X, p.Y);
                if (Math.Abs(z - prev) / (len / n) > tanMax * 1.15) return false;
                if (s.Gradient(p.X, p.Y, 3.0) > tanMax * 1.6) return false;
                prev = z;
            }
            return true;
        }

        static List<Vector2> Shorten(DgmTileStore s, List<Vector2> p, double tanMax)
        {
            var res = new List<Vector2> { p[0] };
            int i = 0;
            while (i < p.Count - 1) {
                int j = FarthestPassable(s, p, i, tanMax);
                res.Add(p[j]);
                i = j;
            }
            return res;
        }

        /// <summary> The farthest point after <paramref name="i"/> that a straight line reaches, or i + 1. Long paths are tested in blocks on all cores, the far end first. </summary>
        static int FarthestPassable(DgmTileStore s, List<Vector2> p, int i, double tanMax)
        {
            int j = p.Count - 1;
            for (int serial = 0; serial < 8 && j > i + 1; ++serial, --j)
                if (Passable(s, p[i], p[j], tanMax)) return j;
            const int block = 64;
            var ok = new bool[block];
            while (j > i + 1) {
                int top = j, count = Math.Min(block, top - i - 1);
                System.Threading.Tasks.Parallel.For(0, count, k => ok[k] = Passable(s, p[i], p[top - k], tanMax));
                for (int k = 0; k < count; ++k)
                    if (ok[k]) return top - k;
                j = top - count;
            }
            return j;
        }

        public static List<Vector2> Chaikin(List<Vector2> p, int iterations)
        {
            for (int it = 0; it < iterations && p.Count > 2; ++it) {
                var q = new List<Vector2> { p[0] };
                for (int i = 0; i + 1 < p.Count; ++i) {
                    q.Add(p[i] * 0.75f + p[i + 1] * 0.25f);
                    q.Add(p[i] * 0.25f + p[i + 1] * 0.75f);
                }
                q.Add(p[p.Count - 1]);
                p = q;
            }
            return p;
        }

        public static float PathLength(IList<Vector2> p)
        {
            float l = 0;
            for (int i = 0; i + 1 < p.Count; ++i) l += Vector2.Distance(p[i], p[i + 1]);
            return l;
        }

        public static List<Vector2> Resample(IList<Vector2> p, float step)
        {
            var res = new List<Vector2>();
            if (p.Count == 0) return res;
            res.Add(p[0]);
            float carry = 0;
            for (int i = 0; i + 1 < p.Count; ++i) {
                Vector2 a = p[i], b = p[i + 1];
                float len = Vector2.Distance(a, b);
                if (len < 1e-4f) continue;
                float pos = step - carry;
                while (pos <= len) { res.Add(Vector2.Lerp(a, b, pos / len)); pos += step; }
                carry = len - (pos - step);
            }
            if (Vector2.Distance(res[res.Count - 1], p[p.Count - 1]) > 0.5f) res.Add(p[p.Count - 1]);
            return res;
        }
    }

    public sealed class CertifiedSlopeRequest
    {
        /// <summary> Optional closed toe polyline in XY (metres). When empty/null (&lt; 3 pts), a centered octagon is synthesized at the pit floor. </summary>
        public List<Vector2> ToePolygon { get; set; } = new List<Vector2>();
        /// <summary> True = open-pit cut design (upward cone envelope); False = spoil-dump fill design (downward cone envelope). </summary>
        public bool IsCut { get; set; } = true;
        /// <summary>
        /// Mixed design (TerrainSlopeDesign.Directions.Auto): the toe polygon at one level becomes a platform that is cut where the ground lies above it
        /// and filled where it lies below, with certified slopes on both sides. Single stage (no benches); overrides <see cref="IsCut"/>.
        /// The default toe level is the mean terrain height at the toe (offset 0).
        /// </summary>
        public bool Auto { get; set; } = false;
        /// <summary> Face slope angle in degrees (10..70 deg). Verified conservatively against SlopeSpec.Degrees. </summary>
        public double FaceSlopeDeg { get; set; } = 38.0;
        /// <summary> Absolute elevation (m NHN) for the base toe; NaN = relative offset from local mean terrain elevation. </summary>
        public double ToeElevationZ { get; set; } = double.NaN;
        /// <summary> Relative offset from mean terrain Z when ToeElevationZ is NaN (default -40 m for cut, +25 m for fill). </summary>
        public double ToeElevationOffsetM { get; set; } = double.NaN;
        /// <summary> Height per bench step (m) for multi-bench cut with berms; &lt;= 0 uses single continuous slope to daylight. </summary>
        public double BenchHeightM { get; set; } = 40.0;
        /// <summary> Horizontal safety berm width (m) inserted between benches in multi-bench cut mode; &lt;= 0 disables berms. </summary>
        public double BermWidthM { get; set; } = 35.0;
        /// <summary> Surface approximation error bound (m) passed to TerrainGridTin. </summary>
        public double TinEpsilonM { get; set; } = 0.5;
        /// <summary> Include an R1 haul/access ramp cut along the first toe segment (single-stage cut mode or first bench). </summary>
        public bool IncludeRamp { get; set; } = false;
        /// <summary> Ramp grade (%) when IncludeRamp is enabled. </summary>
        public double RampGradePct { get; set; } = 8.0;
        /// <summary> Ramp road width (m) when IncludeRamp is enabled. </summary>
        public double RampWidthM { get; set; } = 25.0;
        /// <summary> Horizontal crest safety setback distance (m) computed by TerrainSafetyLines; &lt;= 0 skips. </summary>
        public double SafetyDistanceM { get; set; } = 25.0;
    }

    public sealed class CertifiedSlopeReport
    {
        public bool Ok { get; set; }
        public bool Certified { get; set; }
        public bool IsComplete { get; set; }
        public bool IsCut { get; set; }
        /// <summary> the design cut and fills (Directions.Auto) </summary>
        public bool IsMixed { get; set; }
        public string Status { get; set; } = "";
        public string StatusKind { get; set; } = "";
        public string Message { get; set; } = "";
        public int TinTriangles { get; set; }
        public double TinSurfaceErrorM { get; set; }
        public int SlopeTriangles { get; set; }
        public double FaceSlopeDeg { get; set; }
        public int BenchCount { get; set; }
        public double InterRampAngleDeg { get; set; }
        public double MinBermWidthM { get; set; }
        public bool RampBuilt { get; set; }
        public double CutVolumeM3 { get; set; }
        public double FillVolumeM3 { get; set; }
        public double SlopeAreaM2 { get; set; }
        public double[] StratumCutM3 { get; set; } = new double[5];
        public double[] StratumFillM3 { get; set; } = new double[5];
        public double CoalCutTonnes { get; set; }
        public double OverburdenCutM3 { get; set; }
        public double StrippingRatio { get; set; }
        public int CatchLineCount { get; set; }
        public int SafetyLineCount { get; set; }
        public bool SafetyLineCertified { get; set; }
        public double MinSafetyDistanceM { get; set; }
        public double CoordinateRatio { get; set; }
        public bool LocalFrameUsed { get; set; }

        public SubsurfaceMesh SlopeMesh { get; set; } = new SubsurfaceMesh();
        public List<List<Vector2>> CatchLinePolylines { get; set; } = new List<List<Vector2>>();
        public List<List<Vector2>> SafetyLinePolylines { get; set; } = new List<List<Vector2>>();
        public List<List<Vector2>> BenchContourPolylines { get; set; } = new List<List<Vector2>>();
        public DMesh3 CompositeTin { get; set; }
        public DMesh3 ShellTin { get; set; }
        /// <summary> the TIN of the 1 m DEM the design was made on </summary>
        public DMesh3 BaseTin { get; set; }
        /// <summary> the toe polygon (counter-clockwise) and its level: the floor or platform inside it is not part of the slope design and is baked separately </summary>
        public List<Vector2> ToePolygon { get; set; } = new List<Vector2>();
        public double ToeZ { get; set; }
        /// <summary> the floor / platform inside the toe (already included in the cut, fill and stratum volumes) </summary>
        public double FloorCutM3 { get; set; }
        public double FloorFillM3 { get; set; }
        /// <summary> single-stage designs: only the replaced patch of <see cref="CompositeTin"/> (CompositeKinds.Replacement); null for multi-bench </summary>
        public DMesh3 PatchTin { get; set; }
    }

    /// <summary>
    /// Bridges LigniteDesktop's 1 m DGM tile store with <c>geometry3Sharp</c>'s certified terrain stack:
    /// <see cref="TerrainGridTin"/>, <see cref="TerrainSlopeDesign"/> (with R1 <see cref="SlopeRamp"/> and multi-bench berm offsets),
    /// <see cref="TerrainCellVolumes"/> (3D stratum elevation bands), and <see cref="TerrainSafetyLines"/>.
    /// </summary>
    public static class CertifiedTerrainDesigner
    {
        public static HeightGrid CropToHeightGrid(DgmTileStore store, double x0, double y0, double x1, double y1, double targetCellSizeM = 10.0)
        {
            if (store == null || store.Tiles == null) return null;
            double maxX = Math.Max(1.0, store.WidthMetres - 1.0);
            double maxY = Math.Max(1.0, store.HeightMetres - 1.0);
            double ax0 = Math.Clamp(Math.Min(x0, x1), 0.0, maxX - 10.0);
            double ax1 = Math.Clamp(Math.Max(x0, x1), ax0 + 10.0, maxX);
            double ay0 = Math.Clamp(Math.Min(y0, y1), 0.0, maxY - 10.0);
            double ay1 = Math.Clamp(Math.Max(y0, y1), ay0 + 10.0, maxY);

            double span = Math.Max(ax1 - ax0, ay1 - ay0);
            double cs = Math.Max(1.0, Math.Max(targetCellSizeM, span / 68.0));
            int nx = Math.Clamp((int)Math.Ceiling((ax1 - ax0) / cs) + 1, 4, 72);
            int ny = Math.Clamp((int)Math.Ceiling((ay1 - ay0) / cs) + 1, 4, 72);
            var z = new double[nx * ny];
            for (int j = 0; j < ny; ++j) {
                double y = Math.Min(maxY, ay0 + j * cs);
                for (int i = 0; i < nx; ++i) {
                    double x = Math.Min(maxX, ax0 + i * cs);
                    z[i + nx * j] = store.SampleHeight(x, y);
                }
            }
            return new HeightGrid(z, nx, ny, ax0, ay0, cs);
        }

        public static CertifiedSlopeReport Design(DgmTileStore store, CertifiedSlopeRequest req)
        {
            var rep = new CertifiedSlopeReport();
            if (store == null || store.Tiles == null) {
                rep.Status = "NoTerrain";
                rep.Message = "Load terrain before running certified terrain design.";
                return rep;
            }
            req ??= new CertifiedSlopeRequest();
            rep.IsCut = req.IsCut && !req.Auto;
            rep.IsMixed = req.Auto;
            double faceDeg = Math.Clamp(req.FaceSlopeDeg, 10.0, 70.0);
            rep.FaceSlopeDeg = faceDeg;

            double w = store.WidthMetres, h = store.HeightMetres;
            var rawToe = CleanPolygon(req.ToePolygon);
            if (rawToe.Count < 3) rawToe = BuildDefaultPitOctagon(store, w, h);
            EnsureCcw(rawToe);
            if (rawToe.Count < 3) {
                rep.Status = "InvalidInput";
                rep.Message = "Toe polygon requires at least 3 distinct vertices.";
                return rep;
            }

            double cx = rawToe.Average(p => p.X), cy = rawToe.Average(p => p.Y);
            double meanZ = rawToe.Average(p => (double)store.SampleHeight(p.X, p.Y));
            double defaultOffset = req.Auto ? 0.0 : (req.IsCut ? -40.0 : 25.0);
            double offset = (!double.IsNaN(req.ToeElevationOffsetM) && !double.IsInfinity(req.ToeElevationOffsetM))
                ? req.ToeElevationOffsetM : defaultOffset;
            double toeZ = (!double.IsNaN(req.ToeElevationZ) && !double.IsInfinity(req.ToeElevationZ))
                ? Math.Clamp(req.ToeElevationZ, store.ZMin + 5.0, store.ZMax - 5.0)
                : Math.Clamp(meanZ + offset, store.ZMin + 5.0, store.ZMax - 5.0);

            double tanFace = Math.Tan(faceDeg * Math.PI / 180.0);
            bool multiBench = !req.Auto && req.IsCut && req.BenchHeightM > 2.0 && req.BermWidthM > 1.0 && !req.IncludeRamp;
            double estRelief = Math.Max(40.0, Math.Abs(meanZ - toeZ) + 60.0);
            double bermAllow = multiBench ? Math.Max(1, (int)Math.Ceiling(estRelief / req.BenchHeightM)) * req.BermWidthM : 0.0;
            double reachPad = Math.Clamp(estRelief / Math.Max(0.2, tanFace) + bermAllow + Math.Max(0.0, req.SafetyDistanceM) + 120.0, 140.0, 1200.0);

            double bx0 = rawToe.Min(p => p.X) - reachPad;
            double bx1 = rawToe.Max(p => p.X) + reachPad;
            double by0 = rawToe.Min(p => p.Y) - reachPad;
            double by1 = rawToe.Max(p => p.Y) + reachPad;
            HeightGrid grid = CropToHeightGrid(store, bx0, by0, bx1, by1, Math.Max(4.0, reachPad / 25.0));
            var tinBuilder = new TerrainGridTin {
                Grid = grid,
                Epsilon = Math.Clamp(req.TinEpsilonM, 0.05, 5.0)
            };
            if (!tinBuilder.Compute() || tinBuilder.Result == null) {
                rep.Status = tinBuilder.Status.ToString();
                rep.Message = "TerrainGridTin failed: " + tinBuilder.Message;
                return rep;
            }
            DMesh3 baseTin = tinBuilder.Result;
            rep.TinTriangles = baseTin.TriangleCount;
            rep.TinSurfaceErrorM = tinBuilder.SurfaceError;

            double tol = Math.Max(0.25, Math.Clamp(req.TinEpsilonM, 0.05, 5.0));
            var shellPos = new List<Vector3>();
            var shellCol = new List<Vector3>();
            var shellIdx = new List<uint>();
            var shellMesh = new DMesh3();
            var cutCol = new Vector3(0.10f, 0.78f, 0.50f);
            var fillCol = new Vector3(0.88f, 0.62f, 0.18f);
            var roadCol = new Vector3(0.45f, 0.48f, 0.54f);
            var bermCol = new Vector3(0.92f, 0.78f, 0.22f);

            DMesh3 finalComposite = baseTin;
            List<CatchLine> finalCatchLines = new List<CatchLine>();
            var notes = new List<string>();
            double minBermMeasured = double.PositiveInfinity;
            double maxCrestReached = toeZ;
            double designCutVol = 0.0, designFillVol = 0.0;

            if (!multiBench) {
                var toe3 = rawToe.Select(p => new Vector3d(p.X, p.Y, toeZ)).ToList();
                var dir = req.Auto ? TerrainSlopeDesign.Directions.Auto : (req.IsCut ? TerrainSlopeDesign.Directions.Cut : TerrainSlopeDesign.Directions.Fill);
                var d = RunSingleDesign(baseTin, toe3, faceDeg, dir, double.NaN, null, tol, req.IncludeRamp, req.RampGradePct, req.RampWidthM, out bool rampUsed, out string note, replacement: true);
                if (!string.IsNullOrEmpty(note)) notes.Add(note);
                if (d == null || d.SlopeSurface == null) {
                    rep.Status = d?.Status.ToString() ?? "Failed";
                    rep.StatusKind = d?.StatusKind.ToString() ?? "Internal";
                    rep.Message = d?.Message ?? "TerrainSlopeDesign failed.";
                    return rep;
                }
                rep.Certified = d.Status == TerrainSlopeDesign.Statuses.Success || d.Status == TerrainSlopeDesign.Statuses.NoDaylight;
                rep.IsComplete = d.IsComplete;
                rep.Status = d.Status.ToString();
                rep.StatusKind = d.StatusKind.ToString();
                rep.BenchCount = 1;
                rep.RampBuilt = rampUsed;
                rep.InterRampAngleDeg = faceDeg;
                rep.CoordinateRatio = d.CoordinateRatio;
                rep.LocalFrameUsed = d.LocalFrame && !d.LocalFrameFallback;
                rep.SlopeAreaM2 = d.SlopeArea;
                designCutVol = d.CutVolume;
                designFillVol = d.FillVolume;

                DMesh3 vis = d.SlopeRegion ?? d.SlopeSurface;
                AppendDesignMesh(vis, d.Pieces, req.IsCut ? cutCol : fillCol, roadCol, shellPos, shellCol, shellIdx, shellMesh);
                foreach (var th in d.TargetHeightLines)
                    if (th.Points.Count >= 2)
                        rep.BenchContourPolylines.Add(ToPolyline2(th.Points, th.Closed));
                finalComposite = d.Composite ?? baseTin;
                if (d.Replacement != null) {
                    // the patch is what is baked into the DEM; the full composite (volumes, safety lines) is the patch joined to the TIN
                    rep.PatchTin = d.Replacement;
                    finalComposite = TerrainBake.ForceJoinFailure ? null : TerrainBake.JoinReplacement(baseTin, d.Replacement, d.ReplacedTerrainTriangles, d.TerrainCompositeVertices);
                    if (finalComposite == null) {
                        // not a manifold join: the volumes come from the full composite; the patch is still what is baked
                        // (the full composite is the 10 m TIN away from the design and must never be written into the 1 m DEM)
                        var full = RunSingleDesign(baseTin, toe3, faceDeg, dir, double.NaN, null, tol, req.IncludeRamp, req.RampGradePct, req.RampWidthM, out _, out _, replacement: false);
                        finalComposite = full?.Composite ?? baseTin;
                    }
                }
                finalCatchLines = d.CatchLines ?? new List<CatchLine>();
            } else {
                // Sequential multi-bench cut with exact conservative berm offsets via TerrainSlopeDesign against baseTin
                double tinMaxZ = grid.Z.Max();
                var curToe2 = new List<Vector2>(rawToe);
                double curZ = toeZ;
                int benchesBuilt = 0;

                for (int b = 0; b < 8; ++b) {
                    double crestZ = curZ + req.BenchHeightM;
                    if (curZ > tinMaxZ - 1.0) break;
                    var toe3 = curToe2.Select(p => new Vector3d(p.X, p.Y, curZ)).ToList();
                    var thList = new List<double> { crestZ };
                    var d = RunSingleDesign(baseTin, toe3, faceDeg, TerrainSlopeDesign.Directions.Cut, heightLimit: crestZ + 0.05, targetHeights: thList, tol: tol,
                        includeRamp: (b == 0 && req.IncludeRamp), rampGradePct: req.RampGradePct, rampWidthM: req.RampWidthM,
                        out bool rampUsed, out string note);
                    if (!string.IsNullOrEmpty(note)) notes.Add(note);
                    if (d == null || d.SlopeSurface == null) {
                        if (b == 0) {
                            rep.Status = d?.Status.ToString() ?? "Failed";
                            rep.StatusKind = d?.StatusKind.ToString() ?? "Internal";
                            rep.Message = d?.Message ?? "First bench failed.";
                            return rep;
                        }
                        break;
                    }
                    benchesBuilt++;
                    if (rampUsed) rep.RampBuilt = true;
                    rep.Certified = d.Status == TerrainSlopeDesign.Statuses.Success || d.Status == TerrainSlopeDesign.Statuses.NoDaylight;
                    rep.IsComplete = d.IsComplete;
                    rep.Status = d.Status.ToString();
                    rep.StatusKind = d.StatusKind.ToString();
                    rep.CoordinateRatio = d.CoordinateRatio;
                    rep.LocalFrameUsed |= (d.LocalFrame && !d.LocalFrameFallback);
                    rep.SlopeAreaM2 += d.SlopeArea;
                    designCutVol += d.CutVolume;
                    designFillVol += d.FillVolume;

                    DMesh3 vis = d.SlopeRegion ?? d.SlopeSurface;
                    AppendDesignMesh(vis, d.Pieces, cutCol, roadCol, shellPos, shellCol, shellIdx, shellMesh);
                    maxCrestReached = Math.Max(maxCrestReached, crestZ);
                    if (d.Composite != null && benchesBuilt == 1) finalComposite = d.Composite;
                    if (d.CatchLines != null && d.CatchLines.Count > 0) finalCatchLines.AddRange(d.CatchLines);

                    // Extract the longest closed level line at crestZ to construct the horizontal berm
                    TargetHeightLine crestLoop = d.TargetHeightLines?
                        .Where(l => l.Closed && l.Points.Count >= 3)
                        .OrderByDescending(l => PolylineLength(l.Points))
                        .FirstOrDefault();
                    if (crestLoop == null) break;

                    var crest2 = CleanPolygon(crestLoop.Points.Select(pt => new Vector2((float)pt.x, (float)pt.y)).ToList());
                    EnsureCcw(crest2);
                    if (crest2.Count < 3) break;
                    rep.BenchContourPolylines.Add(ToPolyline2(crestLoop.Points, true));

                    var bermToe3 = crest2.Select(p => new Vector3d(p.X, p.Y, crestZ)).ToList();
                    var bermDesign = new TerrainSlopeDesign {
                        Toes = new List<SlopeToe> { SlopeToe.Constant(bermToe3, closed: true, SlopeToe.Sides.Outside, SlopeSpec.Ratio(1.0)) },
                        Terrain = null,
                        BuildComposite = false,
                        LocalFrame = true,
                        Direction = TerrainSlopeDesign.Directions.Cut,
                        HeightLimit = crestZ + req.BermWidthM + 0.5,
                        TargetHeights = new List<double> { crestZ + req.BermWidthM },
                        Tolerance = 0.35,
                        MaxFanDirections = 192
                    };
                    if (!bermDesign.Compute() || bermDesign.SlopeSurface == null) break;
                    TranslateOutputsToWorld(bermDesign);

                    TargetHeightLine nextLoop = bermDesign.TargetHeightLines?
                        .Where(l => l.Closed && l.Points.Count >= 3)
                        .OrderByDescending(l => PolylineLength(l.Points))
                        .FirstOrDefault();
                    if (nextLoop == null) break;

                    var next2 = CleanPolygon(nextLoop.Points.Select(pt => new Vector2((float)pt.x, (float)pt.y)).ToList());
                    EnsureCcw(next2);
                    if (next2.Count < 3) break;

                    // Measure conservative minimum berm width & append flat gold berm surface at z = crestZ
                    double mb = MinVertexToPolygonDistance(crest2, next2);
                    if (mb < minBermMeasured) minBermMeasured = mb;
                    AppendBermTriangles(bermDesign.SlopeSurface, crestZ, crestZ + req.BermWidthM + bermDesign.UsedToeLowering + 0.08, bermCol, shellPos, shellCol, shellIdx, shellMesh);

                    curToe2 = next2;
                    curZ = crestZ;
                }

                rep.BenchCount = Math.Max(1, benchesBuilt);
                double totalRise = Math.Max(1.0, maxCrestReached - toeZ);
                double avgRun = totalRise / Math.Max(0.2, tanFace) + Math.Max(0, rep.BenchCount - 1) * req.BermWidthM;
                rep.InterRampAngleDeg = Math.Atan2(totalRise, avgRun) * 180.0 / Math.PI;
                if (!double.IsPositiveInfinity(minBermMeasured)) rep.MinBermWidthM = minBermMeasured;

                if (benchesBuilt >= 2)
                    finalComposite = BuildMultiBenchComposite(grid, shellMesh, rawToe, toeZ);
            }

            // Compute exact per-cell & 3D-stratum cut/fill volumes with gs.TerrainCellVolumes
            double zRefCenter = store.LocalHorizonZRef(cx, cy);
            int[] bandClass;
            var boundaries = store.Geology != null ? store.Geology.StratumBoundaries(cx, cy, out bandClass) : BuildStratumBoundaries(zRefCenter, out bandClass);
            int volN = 12;
            double vW = Math.Max(10.0, grid.X1 - grid.X0), vH = Math.Max(10.0, grid.Y1 - grid.Y0);
            var cellVols = new TerrainCellVolumes(baseTin, finalComposite, grid.X0, grid.Y0, vW / volN, vH / volN, volN, volN) {
                BandBoundaries = boundaries,
                RequireHeightField = true
            };
            bool volOk = cellVols.Compute();
            if (!volOk) {
                cellVols.RequireHeightField = false;
                volOk = cellVols.Compute();
            }
            if (volOk) {
                rep.CutVolumeM3 = cellVols.TotalCutVolume > 0.0 ? cellVols.TotalCutVolume : designCutVol;
                rep.FillVolumeM3 = cellVols.TotalFillVolume > 0.0 ? cellVols.TotalFillVolume : designFillVol;
                if (cellVols.BlockCutVolume != null && cellVols.BlockFillVolume != null) {
                    int nCells = volN * volN;
                    for (int b = 0; b < cellVols.BandCount; ++b) {
                        int cls = bandClass[b];
                        double cSum = 0.0, fSum = 0.0;
                        int ofs = b * nCells;
                        for (int c = 0; c < nCells; ++c) {
                            cSum += cellVols.BlockCutVolume[ofs + c];
                            fSum += cellVols.BlockFillVolume[ofs + c];
                        }
                        rep.StratumCutM3[cls] += cSum;
                        rep.StratumFillM3[cls] += fSum;
                    }
                    double ob = rep.StratumCutM3[0] + rep.StratumCutM3[1] + rep.StratumCutM3[2] + rep.StratumCutM3[4];
                    rep.OverburdenCutM3 = ob;
                    rep.CoalCutTonnes = rep.StratumCutM3[3] * DgmTileStore.ClassDensity[3];
                    rep.StrippingRatio = rep.StratumCutM3[3] > 1.0 ? ob / rep.StratumCutM3[3] : 0.0;
                }
            } else {
                rep.CutVolumeM3 = designCutVol;
                rep.FillVolumeM3 = designFillVol;
                notes.Add($"TerrainCellVolumes failed (rhf={cellVols.RequireHeightField}, bOvl={cellVols.BeforeOverlaps}, aOvl={cellVols.AfterOverlaps}); using TerrainSlopeDesign totals.");
            }

            // The region inside the toe is not part of the slope design: the floor (cut) or platform (fill) that TerrainBake bakes there is added,
            // by the 1 m cells of the DEM and the strata of DgmTileStore, so the design's volumes agree with what the bake books.
            if (rep.PatchTin != null && rawToe.Count >= 3) {
                var floorCut = new double[5];
                double floorFill = 0.0;
                int fx0 = Math.Max(0, (int)Math.Floor(rawToe.Min(p => p.X))), fx1 = Math.Min((int)w - 1, (int)Math.Ceiling(rawToe.Max(p => p.X)));
                int fy0 = Math.Max(0, (int)Math.Floor(rawToe.Min(p => p.Y))), fy1 = Math.Min((int)h - 1, (int)Math.Ceiling(rawToe.Max(p => p.Y)));
                bool wantCut = req.Auto || req.IsCut, wantFill = req.Auto || !req.IsCut;
                for (int fy = fy0; fy <= fy1; ++fy)
                    for (int fx = fx0; fx <= fx1; ++fx) {
                        double cxm = fx + 0.5, cym = fy + 0.5;
                        if (!PointInPolygon(rawToe, cxm, cym)) continue;
                        double z0 = store.SampleHeight(cxm, cym);
                        if (wantCut && toeZ < z0 - 0.02) store.AccumulateClasses(cxm, cym, z0, toeZ, floorCut);
                        else if (wantFill && toeZ > z0 + 0.02) floorFill += toeZ - z0;
                    }
                double floorCutSum = floorCut.Sum();
                rep.FloorCutM3 = floorCutSum;
                rep.FloorFillM3 = floorFill;
                rep.CutVolumeM3 += floorCutSum;
                rep.FillVolumeM3 += floorFill;
                for (int k = 0; k < 5; ++k) rep.StratumCutM3[k] += floorCut[k];
                rep.StratumFillM3[4] += floorFill;
                double ob2 = rep.StratumCutM3[0] + rep.StratumCutM3[1] + rep.StratumCutM3[2] + rep.StratumCutM3[4];
                rep.OverburdenCutM3 = ob2;
                rep.CoalCutTonnes = rep.StratumCutM3[3] * DgmTileStore.ClassDensity[3];
                rep.StrippingRatio = rep.StratumCutM3[3] > 1.0 ? ob2 / rep.StratumCutM3[3] : 0.0;
            }

            // Collect catch lines and compute certified crest safety setback via gs.TerrainSafetyLines
            var safetyPolylines = new List<List<Vector3d>>();
            var safetyVerts = new List<Vector3d>();
            foreach (var cl in finalCatchLines) {
                if (cl.Points == null || cl.Points.Count < 2) continue;
                rep.CatchLinePolylines.Add(ToPolyline2(cl.Points, cl.Closed));
                var poly3 = new List<Vector3d>(cl.Points);
                if (cl.Closed) poly3.Add(cl.Points[0]);
                safetyPolylines.Add(poly3);
                safetyVerts.AddRange(cl.Points);
            }
            rep.CatchLineCount = rep.CatchLinePolylines.Count;

            if (req.SafetyDistanceM > 0.5 && safetyPolylines.Count > 0) {
                var safety = new TerrainSafetyLines(finalComposite, safetyPolylines, req.SafetyDistanceM) {
                    Mode = TerrainSafetyLines.Modes.Horizontal,
                    Tolerance = Math.Max(0.25, req.SafetyDistanceM * 0.02)
                };
                if (safety.Compute() && safety.Lines != null) {
                    rep.SafetyLineCertified = safety.DistanceGuaranteed;
                    double minDist = double.PositiveInfinity;
                    foreach (var line in safety.Lines) {
                        if (line.Count < 2) continue;
                        rep.SafetyLinePolylines.Add(ToPolyline2(line, closed: false));
                        foreach (var lp in line) {
                            foreach (var sp in safetyVerts) {
                                double d = Math.Sqrt((lp.x - sp.x) * (lp.x - sp.x) + (lp.y - sp.y) * (lp.y - sp.y));
                                if (d < minDist) minDist = d;
                            }
                        }
                    }
                    rep.SafetyLineCount = rep.SafetyLinePolylines.Count;
                    if (!double.IsPositiveInfinity(minDist)) rep.MinSafetyDistanceM = minDist;
                }
            }

            rep.SlopeMesh = new SubsurfaceMesh {
                Positions = shellPos.ToArray(),
                Colors = shellCol.ToArray(),
                Indices = shellIdx.ToArray()
            };
            rep.CompositeTin = finalComposite;
            rep.BaseTin = baseTin;
            rep.ToePolygon = new List<Vector2>(rawToe);
            rep.ToeZ = toeZ;
            rep.ShellTin = shellMesh.TriangleCount > 0 ? shellMesh : null;
            rep.SlopeTriangles = shellMesh.TriangleCount;
            rep.Ok = rep.Certified && rep.SlopeTriangles > 0;
            rep.Message = notes.Count > 0
                ? string.Join(" | ", notes)
                : $"{rep.Status}: {rep.BenchCount} bench(es), cut {rep.CutVolumeM3:N0} m³, fill {rep.FillVolumeM3:N0} m³";
            return rep;
        }

        static bool PointInPolygon(IReadOnlyList<Vector2> poly, double px, double py)
        {
            bool inside = false;
            for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++) {
                Vector2 a = poly[i], b = poly[j];
                if ((a.Y > py) != (b.Y > py) && px < (b.X - a.X) * (py - a.Y) / (b.Y - a.Y) + a.X) inside = !inside;
            }
            return inside;
        }

        static TerrainSlopeDesign RunSingleDesign(
            DMesh3 terrain, List<Vector3d> toe3, double faceDeg, TerrainSlopeDesign.Directions direction,
            double heightLimit, List<double> targetHeights, double tol,
            bool includeRamp, double rampGradePct, double rampWidthM,
            out bool rampUsed, out string note, bool replacement = false)
        {
            bool isCut = direction == TerrainSlopeDesign.Directions.Cut;
            rampUsed = false;
            note = "";
            if (targetHeights == null) {
                var b = terrain.CachedBounds;
                double loZ = Math.Min(toe3[0].z, b.Min.z), hiZ = Math.Max(toe3[0].z, b.Max.z);
                targetHeights = new List<double>();
                for (double z = Math.Ceiling(loZ / 25.0) * 25.0; z < hiZ; z += 25.0)
                    if (z > loZ + 2.0 && z < hiZ - 2.0) targetHeights.Add(z);
            }

            SlopeRamp ramp = null;
            if (includeRamp && isCut && toe3.Count >= 2) {
                Vector2d p0 = toe3[0].xy, p1 = toe3[1].xy;
                Vector2d seg = p1 - p0;
                double segLen = seg.Length;
                if (segLen >= 20.0) {
                    Vector2d segDir = seg / segLen;
                    // For a CCW closed toe with Sides.Outside, Right = (+y, -x) points outward onto the cut wall
                    Vector2d outNorm = new Vector2d(segDir.y, -segDir.x);
                    double sWall = Math.Tan(faceDeg * Math.PI / 180.0);
                    double gPct = Math.Clamp(rampGradePct, 2.0, Math.Max(3.0, sWall * 75.0));
                    double g = gPct / 100.0;
                    double rampLen = Math.Min(segLen * 0.85, 160.0);
                    double outDist = Math.Max(2.0, rampLen * (g / Math.Max(0.2, sWall)) * 1.35 + 1.5);
                    Vector2d end = p0 + segDir * rampLen + outNorm * outDist;
                    ramp = new SlopeRamp {
                        Toe = 0,
                        Path = new List<Vector2d> { p0, end },
                        StartHeight = toe3[0].z,
                        Grade = SlopeSpec.Percent(gPct),
                        Width = Math.Clamp(rampWidthM, 8.0, 60.0),
                        Side = SlopeToe.Sides.Right
                    };
                }
            }

            for (int pass = 0; pass < 2; ++pass) {
                var d = new TerrainSlopeDesign {
                    Toes = new List<SlopeToe> { SlopeToe.Constant(toe3, closed: true, SlopeToe.Sides.Outside, SlopeSpec.Degrees(faceDeg)) },
                    Terrain = terrain,
                    BuildComposite = true,
                    CompositeKind = replacement ? TerrainSlopeDesign.CompositeKinds.Replacement : TerrainSlopeDesign.CompositeKinds.Full,
                    LocalFrame = true,
                    Direction = direction,
                    HeightLimit = heightLimit,
                    TargetHeights = targetHeights,
                    Tolerance = tol,
                    MaxFanDirections = 256
                };
                if (pass == 0 && ramp != null) d.Ramps.Add(ramp);
                bool ok = d.Compute();
                if (ok || d.Status == TerrainSlopeDesign.Statuses.NoDaylight) {
                    TranslateOutputsToWorld(d);
                    rampUsed = (pass == 0 && ramp != null);
                    return d;
                }
                if (pass == 0 && ramp != null && (d.Status == TerrainSlopeDesign.Statuses.RampNotOnWall || d.Status == TerrainSlopeDesign.Statuses.ToeSteeperThanSlope || d.Status == TerrainSlopeDesign.Statuses.SlopeViolation)) {
                    note = $"R1 ramp skipped ({d.Status}): built certified slope without ramp.";
                    continue;
                }
                return d;
            }
            return null;
        }

        static void TranslateOutputsToWorld(TerrainSlopeDesign d)
        {
            if (d == null || d.UsedOrigin == Vector2d.Zero) return;
            Vector2d o = d.UsedOrigin;
            static void ShiftMesh(DMesh3 m, Vector2d off)
            {
                if (m == null) return;
                foreach (int vid in m.VertexIndices()) {
                    Vector3d v = m.GetVertex(vid);
                    m.SetVertex(vid, new Vector3d(v.x + off.x, v.y + off.y, v.z));
                }
            }
            ShiftMesh(d.SlopeSurface, o);
            ShiftMesh(d.SlopeRegion, o);
            ShiftMesh(d.Composite, o);
            ShiftMesh(d.Replacement, o);
            if (d.CatchLines != null)
                foreach (var cl in d.CatchLines)
                    if (cl?.Points != null)
                        for (int i = 0; i < cl.Points.Count; ++i)
                            cl.Points[i] = new Vector3d(cl.Points[i].x + o.x, cl.Points[i].y + o.y, cl.Points[i].z);
            if (d.TargetHeightLines != null)
                foreach (var th in d.TargetHeightLines)
                    if (th?.Points != null)
                        for (int i = 0; i < th.Points.Count; ++i)
                            th.Points[i] = new Vector3d(th.Points[i].x + o.x, th.Points[i].y + o.y, th.Points[i].z);
        }

        static DMesh3 BuildMultiBenchComposite(HeightGrid grid, DMesh3 shell, List<Vector2> innerFloorPoly, double floorZ)
        {
            if (grid == null) return shell;
            var compGrid = new HeightGrid((double[])grid.Z.Clone(), grid.NX, grid.NY, grid.X0, grid.Y0, grid.CellSize);
            TriangleQuadtree2d qt = null;
            if (shell != null && shell.TriangleCount > 0) {
                var sTris = new Triangle3d[shell.TriangleCount];
                int si = 0;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                foreach (int tid in shell.TriangleIndices()) {
                    shell.GetTriVertices(tid, ref a, ref b, ref c);
                    sTris[si++] = new Triangle3d(a, b, c);
                }
                qt = TriangleQuadtree2d.Over(sTris, parallelBuild: false);
            }
            for (int j = 0; j < compGrid.NY; ++j) {
                double y = compGrid.Y(j);
                for (int i = 0; i < compGrid.NX; ++i) {
                    double x = compGrid.X(i);
                    double z = compGrid[i, j];
                    if (qt != null && qt.TryGetHeight(new Vector2d(x, y), out double sh, tolerance: 0.0))
                        z = Math.Min(z, sh);
                    if (PointInPoly(new Vector2((float)x, (float)y), innerFloorPoly))
                        z = Math.Min(z, floorZ);
                    compGrid[i, j] = z;
                }
            }
            return compGrid.BuildMesh();
        }

        static bool PointInPoly(Vector2 p, IReadOnlyList<Vector2> poly)
        {
            if (poly == null || poly.Count < 3) return false;
            bool inside = false;
            for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++) {
                var a = poly[i];
                var b = poly[j];
                if (((a.Y > p.Y) != (b.Y > p.Y)) &&
                    (p.X < (b.X - a.X) * (p.Y - a.Y) / ((b.Y - a.Y) + 1e-12f) + a.X))
                    inside = !inside;
            }
            return inside;
        }

        static void AppendDesignMesh(
            DMesh3 src, List<SlopePiece> pieces, Vector3 slopeCol, Vector3 roadCol,
            List<Vector3> pos, List<Vector3> col, List<uint> idx, DMesh3 dstMesh)
        {
            if (src == null || src.TriangleCount == 0) return;
            var vmap = new Dictionary<int, int>();
            foreach (int tid in src.TriangleIndices()) {
                int gid = src.GetTriangleGroup(tid);
                Vector3 c = (pieces != null && gid >= 0 && gid < pieces.Count && pieces[gid].Kind == SlopePiece.Kinds.Road) ? roadCol : slopeCol;
                Index3i tv = src.GetTriangle(tid);
                uint i0 = AddVert(src.GetVertex(tv.a), c, pos, col);
                uint i1 = AddVert(src.GetVertex(tv.b), c, pos, col);
                uint i2 = AddVert(src.GetVertex(tv.c), c, pos, col);
                idx.Add(i0); idx.Add(i1); idx.Add(i2);
                int m0 = GetOrAddMeshVert(dstMesh, vmap, tv.a, src.GetVertex(tv.a));
                int m1 = GetOrAddMeshVert(dstMesh, vmap, tv.b, src.GetVertex(tv.b));
                int m2 = GetOrAddMeshVert(dstMesh, vmap, tv.c, src.GetVertex(tv.c));
                dstMesh.AppendTriangle(m0, m1, m2);
            }
        }

        static void AppendBermTriangles(
            DMesh3 bermCone, double flatZ, double maxCutZ, Vector3 bermCol,
            List<Vector3> pos, List<Vector3> col, List<uint> idx, DMesh3 dstMesh)
        {
            if (bermCone == null) return;
            var vmap = new Dictionary<int, int>();
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int tid in bermCone.TriangleIndices()) {
                bermCone.GetTriVertices(tid, ref a, ref b, ref c);
                if (a.z > maxCutZ && b.z > maxCutZ && c.z > maxCutZ) continue;
                Index3i tv = bermCone.GetTriangle(tid);
                var fa = new Vector3d(a.x, a.y, flatZ);
                var fb = new Vector3d(b.x, b.y, flatZ);
                var fc = new Vector3d(c.x, c.y, flatZ);
                uint i0 = AddVert(fa, bermCol, pos, col);
                uint i1 = AddVert(fb, bermCol, pos, col);
                uint i2 = AddVert(fc, bermCol, pos, col);
                idx.Add(i0); idx.Add(i1); idx.Add(i2);
                int m0 = GetOrAddMeshVert(dstMesh, vmap, tv.a, fa);
                int m1 = GetOrAddMeshVert(dstMesh, vmap, tv.b, fb);
                int m2 = GetOrAddMeshVert(dstMesh, vmap, tv.c, fc);
                dstMesh.AppendTriangle(m0, m1, m2);
            }
        }

        static uint AddVert(Vector3d p, Vector3 c, List<Vector3> pos, List<Vector3> col)
        {
            uint id = (uint)pos.Count;
            pos.Add(new Vector3((float)p.x, (float)p.y, (float)(p.z + 0.35)));
            col.Add(c);
            return id;
        }

        static int GetOrAddMeshVert(DMesh3 mesh, Dictionary<int, int> map, int srcId, Vector3d p)
        {
            if (map.TryGetValue(srcId, out int dst)) return dst;
            dst = mesh.AppendVertex(p);
            map[srcId] = dst;
            return dst;
        }

        static double[] BuildStratumBoundaries(double zRef, out int[] bandClass)
        {
            // Order LayerTable from deepest (d1=1e9 -> -inf) to shallowest (d0=0 -> zRef) plus (+inf above zRef)
            var layers = DgmTileStore.LayerTable;
            int m = layers.Count;
            var bounds = new List<double> { double.NegativeInfinity };
            var classes = new List<int> { layers[m - 1].cls };
            for (int k = m - 1; k >= 1; --k) {
                bounds.Add(zRef - layers[k].d0);
                classes.Add(layers[k - 1].cls);
            }
            bounds.Add(zRef);
            classes.Add(4); // fill / overburden above reference horizon
            bounds.Add(double.PositiveInfinity);
            bandClass = classes.ToArray();
            return bounds.ToArray();
        }

        static List<Vector2> BuildDefaultPitOctagon(DgmTileStore store, double w, double h)
        {
            double bestX = w * 0.5, bestY = h * 0.5, bestZ = double.MaxValue;
            for (int j = 2; j <= 14; ++j) {
                double y = h * j / 16.0;
                for (int i = 2; i <= 14; ++i) {
                    double x = w * i / 16.0;
                    double z = store.SampleHeight(x, y);
                    if (z < bestZ) { bestZ = z; bestX = x; bestY = y; }
                }
            }
            double r = Math.Clamp(Math.Min(w, h) * 0.08, 70.0, 180.0);
            var pts = new List<Vector2>(8);
            for (int k = 0; k < 8; ++k) {
                double ang = 2.0 * Math.PI * k / 8.0;
                pts.Add(new Vector2((float)Math.Clamp(bestX + r * Math.Cos(ang), 40.0, w - 40.0),
                                    (float)Math.Clamp(bestY + r * Math.Sin(ang), 40.0, h - 40.0)));
            }
            return pts;
        }

        static List<Vector2> CleanPolygon(IReadOnlyList<Vector2> pts)
        {
            var res = new List<Vector2>();
            if (pts == null) return res;
            foreach (var p in pts) {
                if (float.IsNaN(p.X) || float.IsInfinity(p.X) || float.IsNaN(p.Y) || float.IsInfinity(p.Y)) continue;
                if (res.Count == 0 || Vector2.Distance(res[res.Count - 1], p) > 2.0f) res.Add(p);
            }
            if (res.Count >= 2 && Vector2.Distance(res[0], res[res.Count - 1]) <= 2.0f) res.RemoveAt(res.Count - 1);
            return res;
        }

        static void EnsureCcw(List<Vector2> pts)
        {
            if (pts.Count < 3) return;
            double area2 = 0.0;
            for (int i = 0; i < pts.Count; ++i) {
                var a = pts[i];
                var b = pts[(i + 1) % pts.Count];
                area2 += (double)a.X * b.Y - (double)b.X * a.Y;
            }
            if (area2 < 0.0) pts.Reverse();
        }

        static List<Vector2> ToPolyline2(IReadOnlyList<Vector3d> pts, bool closed)
        {
            var res = new List<Vector2>(pts.Count + 1);
            foreach (var p in pts) res.Add(new Vector2((float)p.x, (float)p.y));
            if (closed && res.Count >= 2) res.Add(res[0]);
            return res;
        }

        static double PolylineLength(IReadOnlyList<Vector3d> pts)
        {
            double l = 0.0;
            for (int i = 0; i + 1 < pts.Count; ++i) l += (pts[i + 1] - pts[i]).Length;
            return l;
        }

        static double MinVertexToPolygonDistance(IReadOnlyList<Vector2> inner, IReadOnlyList<Vector2> outer)
        {
            double best = double.PositiveInfinity;
            foreach (var p in inner) {
                double minSeg = double.PositiveInfinity;
                for (int i = 0; i < outer.Count; ++i) {
                    var a = outer[i];
                    var b = outer[(i + 1) % outer.Count];
                    double d = DistPointToSeg(p, a, b);
                    if (d < minSeg) minSeg = d;
                }
                if (minSeg < best) best = minSeg;
            }
            return best;
        }

        static double DistPointToSeg(Vector2 p, Vector2 a, Vector2 b)
        {
            double vx = b.X - a.X, vy = b.Y - a.Y;
            double len2 = vx * vx + vy * vy;
            double t = len2 > 1e-9 ? Math.Clamp(((p.X - a.X) * vx + (p.Y - a.Y) * vy) / len2, 0.0, 1.0) : 0.0;
            double dx = p.X - (a.X + t * vx), dy = p.Y - (a.Y + t * vy);
            return Math.Sqrt(dx * dx + dy * dy);
        }
    }

    /// <summary>
    /// The heights of a belt network as one problem (design note reports/lignite-network-solve, revision 2): vertices are belt samples, nodes, bridge ends and stand points, the constraints are
    /// differences <c>Lo &lt;= z[U] - z[V] &lt;= Hi</c> (belt grades, bridges, typed joints, stand ranges, pins against the root vertex 0 whose height is 0). The solution is the average of the least
    /// and the greatest feasible point around the ground (clamped into the feasible range), so it is feasible, leaves the ground alone where the ground is feasible, does not depend on the order of the
    /// constraints, and is unique. It is NOT the L1-closest point (that needs a min-cost-flow dual); an infeasible system returns the constraints of one negative cycle (the pins that cannot be joined).
    /// Pure function: no terrain, no parallelism, fixed iteration order.
    /// </summary>
    public static class NetworkHeights
    {
        public struct Constraint
        {
            public int U, V; public double Lo, Hi;
            public Constraint(int u, int v, double lo, double hi) { U = u; V = v; Lo = lo; Hi = hi; }
            /// <summary> |z[u] - z[v]| &lt;= slope * dist (a belt edge) </summary>
            public static Constraint Grade(int u, int v, double slope, double dist) => new Constraint(u, v, -slope * dist, slope * dist);
            /// <summary> z[u] fixed to <paramref name="z"/> (against the root vertex 0) </summary>
            public static Constraint Pin(int u, double z) => new Constraint(u, 0, z, z);
            /// <summary> one height: a node shared by two belts that continue into each other (typed joint "equal") </summary>
            public static Constraint Equal(int u, int v) => new Constraint(u, v, 0.0, 0.0);
            /// <summary> a head discharging onto a tail (typed joint "drop"): z[head] - z[tail] within [min, max] </summary>
            public static Constraint Drop(int head, int tail, double min, double max) => new Constraint(head, tail, min, max);
            /// <summary> a belt crossing over another (typed joint "clearance"): z[upper] - z[lower] at least <paramref name="clearance"/> </summary>
            public static Constraint Clearance(int upper, int lower, double clearance) => new Constraint(upper, lower, clearance, double.PositiveInfinity);
            /// <summary> a bridge end or a stand point against the machine level: z[u] - z[machine] within [lo, hi] (one-sided intervals allowed) </summary>
            public static Constraint Interval(int u, int machine, double lo, double hi) => new Constraint(u, machine, lo, hi);
            /// <summary> batter reach: the finished height differs from the ground by at most <paramref name="maxDev"/> (the batter has to meet the ground within its reach) </summary>
            public static Constraint Reach(int u, double ground, double maxDev) => new Constraint(u, 0, ground - maxDev, ground + maxDev);
            /// <summary> batter reach with different limits below (a cut) and above (a fill) the ground </summary>
            public static Constraint Reach(int u, double ground, double maxBelow, double maxAbove) => new Constraint(u, 0, ground - maxBelow, ground + maxAbove);
        }

        public sealed class Result
        {
            public bool Feasible;
            public double[] Z;
            /// <summary> indices into the constraint list that form a negative cycle (infeasible system), in cycle order </summary>
            public List<int> Cycle = new List<int>();
        }

        public static Result Solve(IReadOnlyList<double> ground, IReadOnlyList<Constraint> cons, double tol = 1e-9)
        {
            int n = ground.Count;
            var res = new Result { Z = new double[n] };
            // shortest-path graph: z[U] <= z[V] + Hi (edge V -> U, weight Hi) and z[V] <= z[U] - Lo (edge U -> V, weight -Lo)
            var eFrom = new List<int>(); var eTo = new List<int>(); var eW = new List<double>(); var eCon = new List<int>();
            for (int c = 0; c < cons.Count; ++c) {
                var k = cons[c];
                if (!double.IsPositiveInfinity(k.Hi)) { eFrom.Add(k.V); eTo.Add(k.U); eW.Add(k.Hi); eCon.Add(c); }
                if (!double.IsNegativeInfinity(k.Lo)) { eFrom.Add(k.U); eTo.Add(k.V); eW.Add(-k.Lo); eCon.Add(c); }
            }
            int m = eFrom.Count;
            // feasibility: Bellman-Ford from a virtual source (all distances 0): a relaxation in pass n is a negative cycle
            var d = new double[n]; var pred = new int[n]; for (int i = 0; i < n; ++i) pred[i] = -1;
            int last = -1;
            for (int pass = 0; pass < n + 1; ++pass) {
                last = -1;
                for (int e = 0; e < m; ++e) if (d[eFrom[e]] + eW[e] < d[eTo[e]] - tol) { d[eTo[e]] = d[eFrom[e]] + eW[e]; pred[eTo[e]] = e; last = eTo[e]; }
                if (last < 0) break;
            }
            if (last >= 0) {
                int v = last; for (int i = 0; i < n; ++i) v = eFrom[pred[v]];   // step back n times: v is on the cycle
                var cyc = new List<int>(); int u = v;
                do { int e = pred[u]; cyc.Add(eCon[e]); u = eFrom[e]; } while (u != v);
                cyc.Reverse();
                res.Cycle = cyc; res.Feasible = false;
                for (int i = 0; i < n; ++i) res.Z[i] = ground[i];
                return res;
            }
            res.Feasible = true;
            // feasible range of every vertex with the root at 0: hi = shortest distance from the root, lo = -(shortest distance to the root)
            var hi = Dist(n, eFrom, eTo, eW, 0, false, tol); var lo = Dist(n, eFrom, eTo, eW, 0, true, tol);
            var start = new double[n];
            for (int i = 0; i < n; ++i) {
                double g = i == 0 ? 0.0 : ground[i];
                double l = double.IsPositiveInfinity(lo[i]) ? double.NegativeInfinity : -lo[i], h = hi[i];
                start[i] = Math.Min(Math.Max(g, l), h);
            }
            start[0] = 0.0;
            var up = (double[])start.Clone(); var down = (double[])start.Clone();
            for (int pass = 0; pass < n + 2; ++pass) {   // least feasible point above start: raise z[U] to z[V] + Lo and z[V] to z[U] - Hi
                bool ch = false;
                for (int c = 0; c < cons.Count; ++c) {
                    var k = cons[c];
                    if (!double.IsNegativeInfinity(k.Lo) && up[k.U] < up[k.V] + k.Lo - tol) { up[k.U] = up[k.V] + k.Lo; ch = true; }
                    if (!double.IsPositiveInfinity(k.Hi) && up[k.V] < up[k.U] - k.Hi - tol) { up[k.V] = up[k.U] - k.Hi; ch = true; }
                }
                if (!ch) break;
            }
            for (int pass = 0; pass < n + 2; ++pass) {   // greatest feasible point below start
                bool ch = false;
                for (int c = 0; c < cons.Count; ++c) {
                    var k = cons[c];
                    if (!double.IsPositiveInfinity(k.Hi) && down[k.U] > down[k.V] + k.Hi + tol) { down[k.U] = down[k.V] + k.Hi; ch = true; }
                    if (!double.IsNegativeInfinity(k.Lo) && down[k.V] > down[k.U] - k.Lo + tol) { down[k.V] = down[k.U] - k.Lo; ch = true; }
                }
                if (!ch) break;
            }
            for (int i = 0; i < n; ++i) res.Z[i] = 0.5 * (up[i] + down[i]);
            res.Z[0] = 0.0;
            return res;
        }

        static double[] Dist(int n, List<int> from, List<int> to, List<double> w, int src, bool reverse, double tol)
        {
            var d = new double[n]; for (int i = 0; i < n; ++i) d[i] = double.PositiveInfinity; d[src] = 0.0;
            for (int pass = 0; pass < n; ++pass) {
                bool ch = false;
                for (int e = 0; e < from.Count; ++e) {
                    int a = reverse ? to[e] : from[e], b = reverse ? from[e] : to[e];
                    if (d[a] + w[e] < d[b] - tol) { d[b] = d[a] + w[e]; ch = true; }
                }
                if (!ch) break;
            }
            return d;
        }
    }

    /// <summary>
    /// The height plan of all ground belts as one <see cref="NetworkHeights"/> problem (design note, revision 2): one vertex per belt sample (every 15 m), belt ends within 1.5 m of each other are ONE vertex
    /// (one node height), samples inside a level stand are pinned to the stand level, belt edges are within the planned grade tan(limit)/1.5 (the cell raster adds up to 1.5x). Nothing is graded here:
    /// the plan says which heights every belt should have and, when the pins cannot be joined, which belts and stands form the cycle.
    /// </summary>
    public static class NetworkPlan
    {
        public sealed class Result
        {
            public bool Feasible;
            /// <summary> per belt line (by reference): its samples and planned heights </summary>
            public Dictionary<IReadOnlyList<Vector2>, (List<Vector2> pts, List<double> z)> Profiles = new Dictionary<IReadOnlyList<Vector2>, (List<Vector2>, List<double>)>();
            /// <summary> names of the constraints of the negative cycle (belt edges by belt name, stand pins by stand), empty if feasible </summary>
            public List<string> Cycle = new List<string>();
            public int Vertices, Constraints;
            /// <summary> steepest planned grade (deg) over all belt edges </summary>
            public double MaxPlannedGradeDeg;
        }

        public const double JoinM = 1.5;
        /// <summary> a belt runs level this far either side of a crossing with another belt </summary>
        public const double CrossPadM = 8.0;
        /// <summary> how far a belt end that belongs to one belt only (machine, dump, plant) may leave the ground </summary>
        public const double FreeEndDevM = 1.0;
        /// <summary> how far a node where belts meet may leave the ground (the sequential grading takes the ground at the node; the plan may move it a little to join stands and slopes) </summary>
        public const double JointDevM = 3.0;
        /// <summary> how far a joint may stand above the ground (a short fill or supports): a stand level on a bench edge above a steep wall needs the next joint to start high </summary>
        public const double JointRiseM = 10.0;
        /// <summary> belts closer than this are planned against each other: within the two corridors (12 m) one height, beyond it as far apart as the cut batter of the one allows at the planum of the other </summary>
        public const float ParallelM = 20f;
        public const double ParallelTolM = 0.3;
        public static double TypicalSlope => Math.Tan(TerrainPlanner.BeltTypicalGradeDeg * Math.PI / 180.0);

        public static double PlannedSlope => Math.Tan(TerrainPlanner.BeltMaxGradeDeg * Math.PI / 180.0) / 1.5;

        /// <summary> the steepest slope the grading itself can keep (80 % of the belt limit, the clamp of GradeBeltLine): the hard feasibility of a plan </summary>
        public static double HardSlope => Math.Tan(TerrainPlanner.BeltMaxGradeDeg * 0.8 * Math.PI / 180.0);

        /// <param name="slope">slope bound of every belt edge (default <see cref="PlannedSlope"/>, the planning margin)</param>
        /// <param name="extraStands">stands that are not registered in the store yet (centre, pin radius, level): a candidate stand is tested before the machine goes there</param>
        public static Result Plan(DgmTileStore s, IReadOnlyList<(string name, IReadOnlyList<Vector2> line)> belts, double? slope = null, IReadOnlyList<(Vector2 c, double r, double z)> extraStands = null)
        {
            double edgeSlope = slope ?? PlannedSlope;
            bool StandLevel(Vector2 p, out double z)
            {
                if (s.StandLevelAt(p.X, p.Y, out z)) return true;
                if (extraStands != null) foreach (var e in extraStands) if (Vector2.DistanceSquared(p, e.c) <= e.r * e.r) { z = e.z; return true; }
                z = 0.0; return false;
            }
            var res = new Result();
            // vertex ids: 0 = root; belt ends within JoinM share one vertex
            var gr = new List<double> { 0.0 };
            var cons = new List<NetworkHeights.Constraint>(); var names = new List<string>();
            var endVerts = new List<(Vector2 p, int v)>();
            int EndVertex(Vector2 p)
            {
                foreach (var e in endVerts) if (Vector2.DistanceSquared(e.p, p) <= JoinM * JoinM) return e.v;
                gr.Add(s.SampleHeight(p.X, p.Y)); int v = gr.Count - 1; endVerts.Add((p, v)); return v;
            }
            var pinnedV = new HashSet<int>();
            var lineVerts = new List<(IReadOnlyList<Vector2> line, List<Vector2> pts, List<int> v)>(); var lineNames = new List<string>();
            foreach (var (name, line) in belts) {
                if (line == null || line.Count < 2) continue;
                var pts = TerrainPlanner.Resample(new List<Vector2>(line), 15f);
                if (pts.Count < 2) continue;
                if (Vector2.Distance(pts[pts.Count - 1], line[line.Count - 1]) > 0.5f) pts.Add(line[line.Count - 1]);
                var vs = new List<int>();
                for (int i = 0; i < pts.Count; ++i) {
                    int v;
                    if (i == 0) v = EndVertex(line[0]); else if (i == pts.Count - 1) v = EndVertex(line[line.Count - 1]);
                    else { gr.Add(s.SampleHeight(pts[i].X, pts[i].Y)); v = gr.Count - 1; }
                    vs.Add(v);
                    if (StandLevel(pts[i], out double sz)) { pinnedV.Add(v); cons.Add(NetworkHeights.Constraint.Pin(v, sz)); names.Add($"stand level {sz:F1} m on belt {name} at ({pts[i].X:F0},{pts[i].Y:F0})"); }
                }
                lineVerts.Add((line, pts, vs)); lineNames.Add(name);
            }
            // a belt end shared by several belts is a joint: GradeBeltLine runs level over a 7 m pad there (a point 7 m from the end at the height of the end), so the plan has the same pad vertex
            var chainEdges = new List<(int u, int v, double d)>();
            var freeEndsDone = new HashSet<int>();
            var chains = new List<(List<Vector2> p, List<int> v, string name)>(); var crossingPts = new List<Vector2>();
            var uses = new Dictionary<int, int>();
            foreach (var (line, pts, vs) in lineVerts) { uses[vs[0]] = uses.GetValueOrDefault(vs[0]) + 1; uses[vs[vs.Count - 1]] = uses.GetValueOrDefault(vs[vs.Count - 1]) + 1; }
            // a belt end that no other belt shares is tied to a machine, a dump or the plant: it stays at the ground there (a fill or cut of metres under a machine is no plan, and the stand level is pinned on top)
            for (int li = 0; li < lineVerts.Count; ++li) {
                var (line, pts, vs) = lineVerts[li];
                foreach (int ev in new[] { vs[0], vs[vs.Count - 1] })
                    if (!vs.Any(pinnedV.Contains) && freeEndsDone.Add(ev)) { cons.Add(uses[ev] == 1 ? NetworkHeights.Constraint.Reach(ev, gr[ev], FreeEndDevM) : NetworkHeights.Constraint.Reach(ev, gr[ev], JointDevM, JointRiseM)); names.Add($"{(uses[ev] == 1 ? "free end" : "joint")} of belt {lineNames[li]} at the ground"); }
            }
            for (int li = 0; li < lineVerts.Count; ++li) {
                var (line, pts, vs) = lineVerts[li]; string nm = lineNames[li];
                var cp = new List<Vector2>(pts); var cv = new List<int>(vs);
                int n0 = cp.Count;
                if (uses[vs[n0 - 1]] > 1 && TerrainPlanner.PointAtArcFromEnd(cp, 7.0, out Vector2 pe)) {
                    gr.Add(s.SampleHeight(pe.X, pe.Y)); int pv = gr.Count - 1; int cut = TerrainPlanner.SamplesInsidePad(cp, 7.0); cp.RemoveRange(cp.Count - 1 - cut, cut); cv.RemoveRange(cv.Count - 1 - cut, cut); cp.Insert(cp.Count - 1, pe); cv.Insert(cv.Count - 1, pv);
                    cons.Add(NetworkHeights.Constraint.Equal(pv, vs[n0 - 1])); names.Add($"joint pad of belt {nm}");
                }
                if (uses[vs[0]] > 1) {
                    var rv = new List<Vector2>(cp); rv.Reverse();
                    if (TerrainPlanner.PointAtArcFromEnd(rv, 7.0, out Vector2 ps)) {
                        gr.Add(s.SampleHeight(ps.X, ps.Y)); int pv = gr.Count - 1; int cut = TerrainPlanner.SamplesInsidePad(rv, 7.0); cp.RemoveRange(1, cut); cv.RemoveRange(1, cut); cp.Insert(1, ps); cv.Insert(1, pv);
                        cons.Add(NetworkHeights.Constraint.Equal(pv, vs[0])); names.Add($"joint pad of belt {nm}");
                    }
                }
                chains.Add((cp, cv, nm));
            }
            // belts that cross in the middle share one vertex at the crossing (both corridors are cut there: one height), which both chains carry as a point
            var ins = new List<List<(int seg, float t, int v)>>(); for (int k = 0; k < chains.Count; ++k) ins.Add(new List<(int, float, int)>());
            for (int a = 0; a < chains.Count; ++a) for (int b = a + 1; b < chains.Count; ++b)
                for (int i = 1; i < chains[a].p.Count; ++i) for (int j = 1; j < chains[b].p.Count; ++j) {
                    Vector2 p1 = chains[a].p[i - 1], r = chains[a].p[i] - p1, q1 = chains[b].p[j - 1], t = chains[b].p[j] - q1;
                    float den = r.X * t.Y - r.Y * t.X; if (Math.Abs(den) < 1e-6f) continue;
                    Vector2 w = q1 - p1; float u = (w.X * t.Y - w.Y * t.X) / den, v = (w.X * r.Y - w.Y * r.X) / den;
                    if (u <= 0f || u >= 1f || v <= 0f || v >= 1f) continue;
                    Vector2 x = p1 + u * r;
                    bool nearEnd = false;
                    foreach (var k in new[] { a, b }) foreach (var e in new[] { chains[k].p[0], chains[k].p[chains[k].p.Count - 1] }) if (Vector2.Distance(x, e) < 8f) nearEnd = true;
                    if (nearEnd) continue;   // at a joint the pad already holds both belts level
                    gr.Add(s.SampleHeight(x.X, x.Y)); int xv = gr.Count - 1;
                    ins[a].Add((i, u, xv)); ins[b].Add((j, v, xv)); crossingPts.Add(x);
                }
            for (int k = 0; k < chains.Count; ++k) {
                var (cp, cv, nm) = chains[k];
                if (ins[k].Count > 0) {
                    var np = new List<Vector2>(); var nv = new List<int>(); np.Add(cp[0]); nv.Add(cv[0]);
                    for (int i = 1; i < cp.Count; ++i) {
                        foreach (var c in ins[k].Where(c => c.seg == i).OrderBy(c => c.t)) { np.Add(cp[i - 1] + c.t * (cp[i] - cp[i - 1])); nv.Add(c.v); }
                        np.Add(cp[i]); nv.Add(cv[i]);
                    }
                    cp = np; cv = nv; chains[k] = (cp, cv, nm);
                }
                if (ins[k].Count > 0) {
                    // the belt runs level over CrossPadM either side of a crossing: the other belt's corridor and batters cut across this one there, and a slope would meet the cross fall of the other
                    var xs = ins[k].Select(c => c.v).ToHashSet();
                    var arcs = new double[cp.Count]; for (int i = 1; i < cp.Count; ++i) arcs[i] = arcs[i - 1] + Vector2.Distance(cp[i - 1], cp[i]);
                    var zones = new List<(double lo, double hi, int xv)>();
                    for (int i = 0; i < cp.Count; ++i) if (xs.Contains(cv[i])) zones.Add((arcs[i] - CrossPadM, arcs[i] + CrossPadM, cv[i]));
                    bool InOtherZone(double a, int own) { foreach (var zn in zones) if (zn.xv != own && a > zn.lo && a < zn.hi) return true; return false; }
                    var items = new List<(double arc, Vector2 pt, int v)>();
                    for (int i = 0; i < cp.Count; ++i) {
                        bool inside = false; foreach (var zn in zones) if (arcs[i] > zn.lo && arcs[i] < zn.hi && cv[i] != zn.xv) inside = true;
                        if (!inside) items.Add((arcs[i], cp[i], cv[i]));
                    }
                    foreach (var zn in zones) foreach (double sa in new[] { zn.lo, zn.hi }) {
                        if (sa <= 1.0 || sa >= arcs[arcs.Length - 1] - 1.0 || InOtherZone(sa, zn.xv)) continue;
                        int seg = 1; while (seg < cp.Count - 1 && arcs[seg] < sa) ++seg;
                        Vector2 pp = Vector2.Lerp(cp[seg - 1], cp[seg], (float)((sa - arcs[seg - 1]) / Math.Max(arcs[seg] - arcs[seg - 1], 1e-9)));
                        gr.Add(s.SampleHeight(pp.X, pp.Y)); int pv = gr.Count - 1; cons.Add(NetworkHeights.Constraint.Equal(pv, zn.xv)); names.Add($"crossing pad of belt {nm}");
                        items.Add((sa, pp, pv));
                    }
                    items.Sort((x, y) => x.arc.CompareTo(y.arc));
                    cp = items.Select(x => x.pt).ToList(); cv = items.Select(x => x.v).ToList(); chains[k] = (cp, cv, nm);
                }
            }
            // belts that run side by side (their 6 m corridors overlap) cut the same cells: two heights there make the corridors fight and leave steps.
            // Every vertex of one belt puts a vertex at its foot on the other belt, and the two are planned at one height (a little apart in proportion to the distance)
            var coupled = new HashSet<(int, int)>();
            bool NearEnd(List<Vector2> c, Vector2 q) => Vector2.Distance(q, c[0]) < 8f || Vector2.Distance(q, c[c.Count - 1]) < 8f;
            for (int a = 0; a < chains.Count; ++a) for (int b = 0; b < chains.Count; ++b) {
                if (a == b) continue;
                var (pa, va, _) = chains[a]; var (pb, vb, nb) = chains[b];
                var ia = new List<(int seg, float t, int v)>(); var pairs = new List<(int au, Vector2 foot, double dist)>();
                for (int i = 0; i < pa.Count; ++i) {
                    if (NearEnd(pa, pa[i])) continue;
                    int bs = -1; float bt = 0f, bd = ParallelM;
                    for (int j = 1; j < pb.Count; ++j) { Vector2 ab = pb[j] - pb[j - 1]; float l2 = ab.LengthSquared(); if (l2 < 1e-9f) continue; float t = Math.Clamp(Vector2.Dot(pa[i] - pb[j - 1], ab) / l2, 0f, 1f); float d = Vector2.Distance(pa[i], pb[j - 1] + t * ab); if (d < bd) { bd = d; bs = j; bt = t; } }
                    if (bs < 0) continue;
                    Vector2 foot = pb[bs - 1] + bt * (pb[bs] - pb[bs - 1]);
                    if (NearEnd(pb, foot)) continue;
                    pairs.Add((i, foot, bd)); ia.Add((bs, bt, 0));
                }
                if (pairs.Count == 0) continue;
                var np = new List<Vector2>(); var nv = new List<int>(); np.Add(pb[0]); nv.Add(vb[0]);
                var foots = new Dictionary<int, int>();   // index into pairs -> vertex id of the foot (or the existing vertex it coincides with)
                for (int i = 1; i < pb.Count; ++i) {
                    foreach (int k in Enumerable.Range(0, pairs.Count).Where(k => ia[k].seg == i).OrderBy(k => ia[k].t)) {
                        Vector2 f = pairs[k].foot;
                        int existing = -1;
                        if (Vector2.Distance(f, pb[i - 1]) < 1.5f) existing = vb[i - 1]; else if (Vector2.Distance(f, pb[i]) < 1.5f) existing = vb[i]; else if (np.Count > 0 && Vector2.Distance(f, np[np.Count - 1]) < 1.5f) existing = nv[nv.Count - 1];
                        if (existing < 0) { gr.Add(s.SampleHeight(f.X, f.Y)); existing = gr.Count - 1; np.Add(f); nv.Add(existing); }
                        foots[k] = existing;
                    }
                    np.Add(pb[i]); nv.Add(vb[i]);
                }
                chains[b] = (np, nv, nb);
                for (int k = 0; k < pairs.Count; ++k) {
                    int u = va[pairs[k].au], v = foots[k];
                    if (u == v || !coupled.Add((Math.Min(u, v), Math.Max(u, v)))) continue;
                    double tol = ParallelTolM + Math.Max(0.0, pairs[k].dist - 12.0) / TerrainPlanner.BeltBatterHperV;
                    cons.Add(NetworkHeights.Constraint.Interval(u, v, -tol, tol)); names.Add($"belts {chains[a].name} and {nb} run side by side");
                }
            }
            for (int k = 0; k < chains.Count; ++k) {
                var (cp, cv, nm) = chains[k];
                for (int i = 1; i < cp.Count; ++i) { chainEdges.Add((cv[i - 1], cv[i], Vector2.Distance(cp[i - 1], cp[i]))); cons.Add(NetworkHeights.Constraint.Grade(cv[i - 1], cv[i], edgeSlope, Math.Max(Vector2.Distance(cp[i - 1], cp[i]), 0.5))); names.Add($"belt {nm}"); }
            }
            res.Vertices = gr.Count; res.Constraints = cons.Count;
            var sol = NetworkHeights.Solve(gr, cons);
            res.Feasible = sol.Feasible;
            foreach (int c in sol.Cycle) res.Cycle.Add(names[c]);
            for (int k = 0; k < chains.Count; ++k) {
                var cv = chains[k].v; var z = new List<double>(cv.Count);
                for (int i = 0; i < cv.Count; ++i) z.Add(sol.Z[cv[i]]);
                res.Profiles[lineVerts[k].line] = (chains[k].p, z);
            }
            foreach (var (u, v, d) in chainEdges) res.MaxPlannedGradeDeg = Math.Max(res.MaxPlannedGradeDeg, Math.Atan(Math.Abs(sol.Z[v] - sol.Z[u]) / Math.Max(d, 0.5)) * 180.0 / Math.PI);   // the same 0.5 m floor as the constraint (points that coincide at a crossing on a joint)
            return res;
        }
    }
}
