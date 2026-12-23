using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;
using System.Threading.Tasks;

namespace LigniteDesktop
{
    /// <summary> Result of one <see cref="TerrainRouteGrid.Plan"/>. </summary>
    public sealed class DriveRoute
    {
        /// <summary> the route to the target, null if there is none </summary>
        public List<Vector2> Route { get; set; }
        /// <summary> length (m) and largest gradient (degrees) of <see cref="Route"/>, or of <see cref="NearestRoute"/> if there is no route </summary>
        public double LengthM { get; set; }
        public double GradeDeg { get; set; }
        /// <summary> without a route to the target: a route to the reachable point closest to it, null if there is none worth driving </summary>
        public List<Vector2> NearestRoute { get; set; }
        /// <summary> without a route: distance (m) from the reachable point closest to the target to the target </summary>
        public double MissingM { get; set; }
        /// <summary> without a route: target height minus the height at the closest reachable point (m) </summary>
        public double MissingRiseM { get; set; }
        /// <summary> without a route: largest gradient (degrees) of the straight line from the closest reachable point to the target </summary>
        public double BlockingGradeDeg { get; set; }
    }

    /// <summary>
    /// The search grid of <see cref="TerrainPlanner.Plan"/> (8 m nodes, 8 neighbours, the same move tests and costs), but over the whole terrain and kept
    /// between calls: the fine gradient test of a move is computed once and again only where a tile changed. So a far target costs one A* over stored values,
    /// and an unreachable one is one flood that also gives the closest reachable point.
    /// </summary>
    public sealed class TerrainRouteGrid
    {
        const float Cell = 8f;
        static readonly int[] Di = { 1, -1, 0, 0, 1, 1, -1, -1 }, Dj = { 0, 0, 1, -1, 1, -1, 1, -1 };
        // a move and its reverse share one stored test: for direction k the offset to the node that stores it and the slot there (E, N, NE, NW)
        static readonly int[] Slot = { 0, 0, 1, 1, 2, 3, 3, 2 };
        static readonly bool[] AtTarget = { false, true, false, true, false, true, false, true };

        readonly object _sync = new object();
        int _nx, _ny, _tilesX, _tilesY;
        double _zMin, _zMax;
        ushort[][] _tiles;          // the tile arrays the values were computed from (a store replaces the array of a tile it writes to after a clone)
        float[] _h, _grad, _fine;   // node height, node gradient, per node four moves: the largest 3 m gradient along the move

        /// <summary> nodes whose values the last <see cref="Plan"/> computed (all on the first call, none on unchanged terrain) </summary>
        public int LastUpdatedNodes { get; private set; }

        /// <summary>
        /// Plans a route from <paramref name="from"/> to <paramref name="to"/> that keeps <paramref name="maxSlopeDeg"/> (the contract of
        /// <see cref="TerrainPlanner.MaxGradeDeg"/>). <paramref name="s"/> must not be written to during the call: pass a <see cref="DgmTileStore.Clone"/>.
        /// </summary>
        public DriveRoute Plan(DgmTileStore s, Vector2 from, Vector2 to, float maxSlopeDeg, CancellationToken ct = default)
        {
            var result = new DriveRoute();
            double limit = maxSlopeDeg + TerrainPlanner.GradeToleranceDeg;
            var straight = TerrainPlanner.Resample(new List<Vector2> { from, to }, 6f);
            double gs = Vector2.Distance(from, to) < 3f ? 0.0 : TerrainPlanner.MaxGradeDeg(s, straight);
            if (gs <= limit) { Set(result, straight, gs); return result; }

            // only the grid is under the lock: an abandoned search gives it up at its next cancellation check
            int start, goal;
            List<Vector2> toNear90 = null, found = null;
            double foundGrade = 0.0;
            bool anyPath = false;
            var end = from;
            double Tan(double factor) => Math.Tan(maxSlopeDeg * factor * Math.PI / 180.0);
            lock (_sync) {
                Update(s, ct);
                start = NodeAt(from); goal = NodeAt(to);

                int near90 = start;
                bool anyPathAt90 = true;
                // the factors of TerrainPlanner.Plan, then the limit itself before saying no (every finished route is measured against the limit)
                foreach (double factor in new[] { 0.9, 0.8, 0.7, 1.0 }) {
                    if (found != null) break;
                    if (factor < 0.9 && !anyPathAt90) continue;   // a smaller factor only removes moves
                    var banned = new HashSet<long>();             // moves around which a finished route broke the limit
                    for (int round = 0; round < MaxRepairs; ++round) {
                        var nodes = Search(start, goal, Tan(factor), banned, ct, out int near, out var toNear);
                        if (factor == 0.9 && round == 0) { near90 = near; toNear90 = nodes ?? toNear; anyPathAt90 = nodes != null; }
                        if (nodes == null) {
                            if (round == 0 && factor < 0.9) anyPathAt90 = false;   // no path even before a ban: a smaller factor has none either
                            break;
                        }
                        anyPath = true;
                        var path = TerrainPlanner.FinishRoute(s, from, to, nodes, Tan(factor), limit, out double g);
                        if (path != null) { found = path; foundGrade = g; break; }
                        ct.ThrowIfCancellationRequested();
                        if (BanSteepMoves(s, nodes, limit, banned) == 0) break;
                    }
                }

                end = Position(near90);
            }

            // The 8 m nodes of this grid lie elsewhere than those of TerrainPlanner.Plan's window, and now and then only one of the two hits a narrow
            // passage. Ask the planner too where that can matter: after a long detour, or when paths existed but no finished route kept the limit.
            // (Not without any path: that keeps "no route" quick.)
            ct.ThrowIfCancellationRequested();
            if (found != null ? TerrainPlanner.PathLength(found) > DetourRatio * Vector2.Distance(from, to) : anyPath) {
                var other = TerrainPlanner.Plan(s, from, to, maxSlopeDeg, out _, wide: false);
                if (other != null && (found == null || TerrainPlanner.PathLength(other) < TerrainPlanner.PathLength(found))) {
                    found = other;
                    foundGrade = TerrainPlanner.MaxGradeDeg(s, other);
                }
                ct.ThrowIfCancellationRequested();
            }
            if (found != null) { Set(result, found, foundGrade); return result; }

            // offer the closest point only if driving there brings the machine noticeably nearer and the route there keeps the limit
            if (toNear90 != null && Vector2.Distance(end, to) < Vector2.Distance(from, to) - 3 * Cell) {
                var path = TerrainPlanner.FinishRoute(s, from, end, toNear90, Tan(0.9), limit, out _);
                if (path != null) {
                    result.NearestRoute = path;
                    result.LengthM = TerrainPlanner.PathLength(path);
                    result.GradeDeg = TerrainPlanner.MaxGradeDeg(s, path);
                }
            }
            if (result.NearestRoute == null) end = from;   // never claim a point the machine cannot be taken to
            result.MissingM = Vector2.Distance(end, to);
            result.MissingRiseM = s.SampleHeight(to.X, to.Y) - s.SampleHeight(end.X, end.Y);
            result.BlockingGradeDeg = TerrainPlanner.MaxGradeDeg(s, TerrainPlanner.Resample(new List<Vector2> { end, to }, 6f));
            return result;
        }

        const int MaxRepairs = 6;
        const float DetourRatio = 1.5f;

        long Move(int a, int b) => (long)Math.Min(a, b) * _h.Length + Math.Max(a, b);

        /// <summary>
        /// The move tests look at one move, the contract over 6 m of the finished route: bans the moves of a found path around which the route breaks the
        /// limit, so that the next search goes elsewhere. Returns how many moves are new.
        /// </summary>
        int BanSteepMoves(DgmTileStore s, List<Vector2> nodes, double limitDeg, HashSet<long> banned)
        {
            int added = 0;
            for (int i = 0; i + 1 < nodes.Count; ++i) {
                int lo = Math.Max(0, i - 1), hi = Math.Min(nodes.Count - 1, i + 2);
                if (TerrainPlanner.MaxGradeDeg(s, TerrainPlanner.Resample(nodes.GetRange(lo, hi - lo + 1), 6f)) <= limitDeg) continue;
                if (banned.Add(Move(NodeAt(nodes[i]), NodeAt(nodes[i + 1])))) ++added;
            }
            return added;
        }

        static void Set(DriveRoute r, List<Vector2> path, double grade)
        {
            r.Route = path;
            r.LengthM = TerrainPlanner.PathLength(path);
            r.GradeDeg = grade;
        }

        int NodeAt(Vector2 p)
            => Math.Clamp((int)Math.Round(p.Y / Cell), 0, _ny - 1) * _nx + Math.Clamp((int)Math.Round(p.X / Cell), 0, _nx - 1);

        Vector2 Position(int n) => new Vector2((n % _nx) * Cell, (n / _nx) * Cell);

        /// <summary> Brings the stored values up to date with <paramref name="s"/>: everything on the first call or another terrain, else around changed tiles. </summary>
        void Update(DgmTileStore s, CancellationToken ct)
        {
            bool all = _tiles == null || _tilesX != s.TilesX || _tilesY != s.TilesY || _zMin != s.ZMin || _zMax != s.ZMax;
            var changed = new List<(int i0, int i1, int j0, int j1)>();
            if (all) {
                _tilesX = s.TilesX; _tilesY = s.TilesY; _zMin = s.ZMin; _zMax = s.ZMax;
                _nx = (int)((s.WidthMetres - 1) / Cell) + 1; _ny = (int)((s.HeightMetres - 1) / Cell) + 1;
                _h = new float[_nx * _ny]; _grad = new float[_nx * _ny]; _fine = new float[4 * _nx * _ny];
                changed.Add((0, _nx - 1, 0, _ny - 1));
            } else {
                for (int t = 0; t < _tiles.Length; ++t) {
                    if (ReferenceEquals(_tiles[t], s.Tiles[t])) continue;
                    int tx = t % _tilesX, ty = t / _tilesX;
                    const int pad = 3;   // moves and gradients of nodes this far outside the tile read its samples
                    changed.Add((Math.Max(0, (int)(tx * DgmTileStore.TileSize / Cell) - pad), Math.Min(_nx - 1, (int)((tx + 1) * DgmTileStore.TileSize / Cell) + pad),
                                 Math.Max(0, (int)(ty * DgmTileStore.TileSize / Cell) - pad), Math.Min(_ny - 1, (int)((ty + 1) * DgmTileStore.TileSize / Cell) + pad)));
                }
            }
            LastUpdatedNodes = 0;
            if (changed.Count == 0) return;
            _tiles = null;   // a cancelled update must not look complete
            var options = new ParallelOptions { CancellationToken = ct };
            foreach (var (i0, i1, j0, j1) in changed) {
                Parallel.For(j0, j1 + 1, options, j => {
                    for (int i = i0; i <= i1; ++i) _h[j * _nx + i] = s.SampleHeight(i * Cell, j * Cell);
                });
                LastUpdatedNodes += (i1 - i0 + 1) * (j1 - j0 + 1);
            }
            foreach (var (i0, i1, j0, j1) in changed)
                Parallel.For(j0, j1 + 1, options, j => {
                    for (int i = i0; i <= i1; ++i) {
                        int n = j * _nx + i;
                        int a = Math.Max(0, i - 1), b = Math.Min(_nx - 1, i + 1), c = Math.Max(0, j - 1), d = Math.Min(_ny - 1, j + 1);
                        double gx = (_h[j * _nx + b] - _h[j * _nx + a]) / ((b - a) * Cell);
                        double gy = (_h[d * _nx + i] - _h[c * _nx + i]) / ((d - c) * Cell);
                        _grad[n] = (float)Math.Sqrt(gx * gx + gy * gy);
                        float x = i * Cell, y = j * Cell;
                        _fine[4 * n] = i + 1 < _nx ? FineGrade(s, x, y, x + Cell, y) : float.MaxValue;
                        _fine[4 * n + 1] = j + 1 < _ny ? FineGrade(s, x, y, x, y + Cell) : float.MaxValue;
                        _fine[4 * n + 2] = i + 1 < _nx && j + 1 < _ny ? FineGrade(s, x, y, x + Cell, y + Cell) : float.MaxValue;
                        _fine[4 * n + 3] = i > 0 && j + 1 < _ny ? FineGrade(s, x, y, x - Cell, y + Cell) : float.MaxValue;
                    }
                });
            _tiles = (ushort[][])s.Tiles.Clone();
        }

        /// <summary> The largest 3 m gradient (1.5 m sampling) along one move, the quantity the planner's fine move test bounds. </summary>
        static float FineGrade(DgmTileStore s, float ax, float ay, float bx, float by)
        {
            float len = MathF.Sqrt((bx - ax) * (bx - ax) + (by - ay) * (by - ay));
            int n = Math.Max(2, (int)MathF.Ceiling(len / 1.5f));
            float z2 = s.SampleHeight(ax, ay), z1 = z2, z0 = z2, worst = 0f;
            for (int k = 1; k <= n; ++k) {
                float t = (float)k / n;
                float z = s.SampleHeight(ax + (bx - ax) * t, ay + (by - ay) * t);
                if (k >= 2) worst = MathF.Max(worst, Math.Abs(z - z0) / (2f * len / n));
                z0 = z1; z1 = z;
            }
            return worst;
        }

        /// <summary>
        /// A* over the stored moves; null if the goal cannot be reached, and then <paramref name="toNearest"/> is the path to <paramref name="nearest"/>,
        /// the reached node closest to the goal.
        /// </summary>
        List<Vector2> Search(int start, int goal, double tanMax, HashSet<long> banned, CancellationToken ct, out int nearest, out List<Vector2> toNearest)
        {
            int nx = _nx, ny = _ny, gi = goal % nx, gj = goal / nx;
            var g = new float[nx * ny];
            Array.Fill(g, float.MaxValue);
            var parent = new int[nx * ny];
            Array.Fill(parent, -1);
            var closed = new bool[nx * ny];
            var open = new PriorityQueue<int, float>();
            g[start] = 0;
            open.Enqueue(start, 0);
            nearest = start;
            toNearest = null;
            List<Vector2> PathTo(int end)
            {
                var res = new List<Vector2>();
                for (int n = end; n >= 0; n = parent[n]) res.Add(Position(n));
                res.Reverse();
                return res;
            }
            long nearestD2 = long.MaxValue;
            int popped = 0;
            while (open.Count > 0) {
                int cur = open.Dequeue();
                if (closed[cur]) continue;
                closed[cur] = true;
                if ((++popped & 4095) == 0) ct.ThrowIfCancellationRequested();
                int ci = cur % nx, cj = cur / nx;
                long d2 = (long)(ci - gi) * (ci - gi) + (long)(cj - gj) * (cj - gj);
                if (d2 < nearestD2) { nearestD2 = d2; nearest = cur; }
                if (cur == goal) return PathTo(cur);
                for (int k = 0; k < 8; ++k) {
                    int ni = ci + Di[k], nj = cj + Dj[k];
                    if (ni < 0 || nj < 0 || ni >= nx || nj >= ny) continue;
                    int n = nj * nx + ni;
                    if (closed[n]) continue;
                    float dist = Cell * (k < 4 ? 1f : 1.4142f);
                    double slope = Math.Abs(_h[n] - _h[cur]) / dist;
                    if (slope > tanMax) continue;
                    double gr = _grad[n];
                    if (gr > tanMax * 1.5) continue;
                    if (_fine[4 * (AtTarget[k] ? n : cur) + Slot[k]] > tanMax * 1.1) continue;
                    if (banned.Count > 0 && banned.Contains(Move(cur, n))) continue;
                    double rel = slope / tanMax, relG = gr / (tanMax * 1.5);
                    float ng = g[cur] + (float)(dist * (1.0 + 3.0 * rel * rel + 2.0 * relG * relG));
                    if (ng < g[n]) {
                        g[n] = ng; parent[n] = cur;
                        float hx = (gi - ni) * Cell, hy = (gj - nj) * Cell;
                        open.Enqueue(n, ng + MathF.Sqrt(hx * hx + hy * hy));
                    }
                }
            }
            toNearest = PathTo(nearest);
            return null;
        }
    }
}
