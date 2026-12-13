using System;
using System.Collections.Generic;
using System.Numerics;

namespace LigniteDesktop
{
    /// <summary>
    /// Terrain-aware route planning for the crawler undercarriage: A* over an 8 m grid on the 1 m DGM with a hard limit on the gradient (a Raupenfahrwerk of
    /// 12 tracks climbs only about 1:10 to 1:20), then line-of-sight shortening and corner rounding (the machine turns on a radius of 50 m and more).
    /// </summary>
    public static class TerrainPlanner
    {
        public static List<Vector2> Plan(DgmTileStore s, Vector2 from, Vector2 to, float maxSlopeDeg, out string status)
        {
            status = "";
            if (Vector2.Distance(from, to) < 3f) return new List<Vector2> { from, to };
            double tanMax = Math.Tan(maxSlopeDeg * Math.PI / 180.0);
            float margin = 1500f;
            for (int attempt = 0; attempt < 2; ++attempt) {
                var nodes = Search(s, from, to, tanMax, margin);
                if (nodes != null) {
                    var path = new List<Vector2> { from };
                    foreach (var n in nodes) path.Add(n);
                    path.Add(to);
                    path = Shorten(s, path, tanMax);
                    path = Chaikin(path, 2);
                    path = Resample(path, 6f);
                    status = $"Route {PathLength(path):F0} m, max. Steigung {maxSlopeDeg:F0}°";
                    return path;
                }
                margin = 100000f;
            }
            status = $"Kein befahrbarer Weg (Steigung über {maxSlopeDeg:F0}°): Zielpunkt liegt hinter einer Böschung ohne Rampe.";
            return null;
        }

        /// <summary>
        /// Plans a crawler route between <paramref name="from"/> and <paramref name="to"/>, automatically synthesizing
        /// a grade-limited switchback inter-bench ramp when no existing ramp connects two benches within <paramref name="maxSlopeDeg"/>.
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
            var direct = Plan(s, from, to, maxSlopeDeg, out status);
            if (direct != null) return direct;

            float w = (float)s.WidthMetres, h = (float)s.HeightMetres;
            Vector2 ClampPt(Vector2 p) => new Vector2(Math.Clamp(p.X, 25f, w - 25f), Math.Clamp(p.Y, 25f, h - 25f));
            from = ClampPt(from);
            to = ClampPt(to);

            float z0 = s.SampleHeight(from.X, from.Y);
            float z1 = s.SampleHeight(to.X, to.Y);
            float dz = MathF.Abs(z1 - z0);
            float tanMax = MathF.Max(0.03f, MathF.Tan(Math.Clamp(maxSlopeDeg, 2f, 20f) * MathF.PI / 180f));
            float minRampLen = MathF.Max(dz / tanMax * 1.15f, 120f);

            Vector2 span = to - from;
            float directDist = span.Length();
            if (directDist < 5f) return new List<Vector2> { from, to };
            Vector2 fwd = span / directDist;
            Vector2 right = new Vector2(fwd.Y, -fwd.X);

            // Place the switchback ramp across the central inter-bench transition zone
            Vector2 rStart = Vector2.Lerp(from, to, 0.25f);
            Vector2 rEnd = Vector2.Lerp(from, to, 0.75f);
            float transDist = MathF.Max(30f, Vector2.Distance(rStart, rEnd));

            // Allow switchbacks up to 42% of domain width/height along the perpendicular direction (clamped cleanly by ClampPt)
            float maxSwing = MathF.Max(140f, MathF.Min(w, h) * 0.42f);

            List<Vector2> smoothed = null;
            List<Vector2> rampPts = null;
            for (int legs = 3; legs <= 15; legs += 2) {
                float reqLegLen = (minRampLen * 1.35f) / legs; // compensate for Chaikin corner smoothing
                float alongPerLeg = transDist / legs;
                float lateralSwing = MathF.Sqrt(MathF.Max(80f * 80f, reqLegLen * reqLegLen - alongPerLeg * alongPerLeg)) * 0.65f;
                lateralSwing = MathF.Min(lateralSwing, maxSwing);

                var raw = new List<Vector2> { from, rStart };
                rampPts = new List<Vector2> { rStart };
                for (int k = 1; k < legs; ++k) {
                    float t = (float)k / legs;
                    float sign = (k % 2 == 1) ? 1f : -1f;
                    Vector2 wp = ClampPt(Vector2.Lerp(rStart, rEnd, t) + right * (sign * lateralSwing));
                    raw.Add(wp);
                    rampPts.Add(wp);
                }
                raw.Add(rEnd);
                rampPts.Add(rEnd);
                raw.Add(to);

                smoothed = Resample(Chaikin(raw, 1), 6f);
                if (PathLength(smoothed) >= minRampLen) break;
            }

            rampSegment = Resample(Chaikin(rampPts, 1), 8f);
            usedRamp = true;
            status = $"Switchback bench ramp: {PathLength(smoothed):F0} m (ramp {PathLength(rampSegment):F0} m, max {maxSlopeDeg:F0}°, dZ {dz:F1} m)";
            return smoothed;
        }

        /// <summary>
        /// Plans a chain of dead-straight conveyor belt flights (each flight runs straight from drive to transfer station,
        /// with transfer chutes at direction changes, max 14-18 deg ramp slope, preferring flat benches/Sohlen).
        /// </summary>
        public static List<Vector2> PlanConveyorRoute(DgmTileStore s, Vector2 from, Vector2 to, float maxSlopeDeg = 16f)
        {
            if (s == null || s.Tiles == null || Vector2.Distance(from, to) < 40f)
                return new List<Vector2> { from, to };

            foreach (float deg in new[] { maxSlopeDeg, Math.Max(maxSlopeDeg, 22f) }) {
                double tanMax = Math.Tan(deg * Math.PI / 180.0);
                var path = SearchCoarse(s, from, to, tanMax, 40f);
                if (path != null) {
                    path.Insert(0, from);
                    path.Add(to);
                    return SimplifyToStraightFlights(s, path, tanMax, 45f);
                }
            }
            return new List<Vector2> { from, to };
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
                int j = p.Count - 1;
                while (j > i + 1 && !Passable(s, p[i], p[j], tanMax)) --j;
                res.Add(p[j]);
                i = j;
            }
            return res;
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
}
