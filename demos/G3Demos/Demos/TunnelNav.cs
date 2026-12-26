using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace G3Demos.Demos
{
    /// <summary> the way a minecart takes: the centroids of the floor triangles it crosses, then resampled by arc length </summary>
    public sealed class NavPath
    {
        public bool Found;
        public string Status = "";
        public List<Vector3d> Points = new List<Vector3d>();
        public double Length;
        public int Triangles;                                   // floor triangles crossed
    }

    /// <summary>
    /// The walkable floor of a dug world (docs/internal/design/TUNNEL_DIGGER_GAME.md section 4d, roadmap item 4), taken from the cut surface: the drawn surface of all chunks
    /// (<see cref="Stability.Surface"/>: seam faces and slivers left out) minus the world's outer faces, keeping the faces that look up with a slope of at most
    /// the limit (default 30 degrees: the z component of the unit normal at least cos 30) and a clearance above them (the next face above at least <c>Clearance</c> away).
    /// Triangles that share a (welded) vertex are neighbours; a path is A* over the triangle centroids, deterministic (ties by triangle index). Only + - * / and square roots.
    /// Design note: the plan was a 2D floor polygon through <c>ConstrainedDelaunayMesh2</c>; the cut surface is already a triangle mesh with the true heights (tunnels over each other,
    /// ramps), so the floor is used as it is.
    /// </summary>
    public sealed class NavMesh
    {
        public const double Cos30 = 0.8660254037844386;
        public readonly List<(Vector3d a, Vector3d b, Vector3d c)> Floor = new List<(Vector3d, Vector3d, Vector3d)>();
        public readonly List<int>[] Neighbours;
        public double Area;
        public readonly double SlopeCos, Clearance;

        NavMesh(double slopeCos, double clearance, int n) { SlopeCos = slopeCos; Clearance = clearance; Neighbours = new List<int>[n]; }

        public static Vector3d Centroid((Vector3d a, Vector3d b, Vector3d c) t) => (t.a + t.b + t.c) / 3;

        public static NavMesh Build(ChunkedWorld w, double slopeCos = Cos30, double clearance = 1.0)
        {
            List<Stability.Tri> surf = Stability.Surface(w);
            double sx = w.Nx * w.Cx, sy = w.Ny * w.Cy, sz = w.Nz * w.Cz;
            double span = Math.Max(sx, Math.Max(sy, sz));
            double tol = 1e-5 * span / 16, eps = 1e-9 * span / 16, minArea = 4e-7 * span * span;
            bool Outer(Vector3d a, Vector3d b, Vector3d c)
            {
                bool On(Func<Vector3d, double> f, double plane) => Math.Abs(f(a) - plane) <= tol && Math.Abs(f(b) - plane) <= tol && Math.Abs(f(c) - plane) <= tol;
                return On(v => v.x, 0) || On(v => v.x, sx) || On(v => v.y, 0) || On(v => v.y, sy) || On(v => v.z, 0) || On(v => v.z, sz);
            }
            var walk = new List<(Vector3d, Vector3d, Vector3d)>();
            foreach (Stability.Tri t in surf) {
                if (t.Nz <= 0 || Outer(t.A, t.B, t.C)) continue;
                double area = Stability.Area(t.A, t.B, t.C);
                if (area < minArea || t.Nz / area < slopeCos) continue;
                Vector3d cen = (t.A + t.B + t.C) / 3;
                bool blocked = false;
                foreach (Stability.Tri o in surf) {
                    if (o.Nz == 0) continue;
                    double z = Stability.ZAt(o, cen.x, cen.y);
                    if (double.IsNaN(z) || z <= cen.z + eps) continue;
                    if (z - cen.z < clearance) { blocked = true; break; }
                }
                if (!blocked) walk.Add((t.A, t.B, t.C));
            }
            return FromTriangles(walk, slopeCos, clearance, tol);
        }

        /// <summary> The nav mesh of a given set of walkable triangles: neighbours are triangles that share a (welded) vertex. Used by <see cref="Build"/> and by the lignite mine's surface path planning </summary>
        public static NavMesh FromTriangles(IList<(Vector3d, Vector3d, Vector3d)> walk, double slopeCos = Cos30, double clearance = 0, double weld = 1e-6)
        {
            double tol = weld;
            var nav = new NavMesh(slopeCos, clearance, walk.Count);
            nav.Floor.AddRange(walk);
            for (int i = 0; i < walk.Count; ++i) nav.Neighbours[i] = new List<int>();
            var byVertex = new Dictionary<(long, long, long), List<int>>();
            long K(double v) => (long)Math.Round(v / tol);
            for (int i = 0; i < walk.Count; ++i) {
                nav.Area += Stability.Area(walk[i].Item1, walk[i].Item2, walk[i].Item3) / 2;
                foreach (Vector3d v in new[] { walk[i].Item1, walk[i].Item2, walk[i].Item3 }) {
                    var key = (K(v.x), K(v.y), K(v.z));
                    if (!byVertex.TryGetValue(key, out var l)) byVertex[key] = l = new List<int>();
                    if (!l.Contains(i)) l.Add(i);
                }
            }
            foreach (List<int> l in byVertex.Values)
                foreach (int i in l)
                    foreach (int j in l)
                        if (i != j && !nav.Neighbours[i].Contains(j)) nav.Neighbours[i].Add(j);
            foreach (List<int> l in nav.Neighbours) l.Sort();
            return nav;
        }

        public int Nearest(Vector3d p)
        {
            int best = -1; double bd = double.MaxValue;
            for (int i = 0; i < Floor.Count; ++i) {
                Vector3d d = Centroid(Floor[i]) - p;
                double dd = d.x * d.x + d.y * d.y + d.z * d.z;
                if (dd < bd) { bd = dd; best = i; }
            }
            return best;
        }

        /// <summary> the floor triangles of the connected component of triangle <paramref name="start"/> </summary>
        public HashSet<int> Component(int start)
        {
            var seen = new HashSet<int> { start };
            var stack = new Stack<int>(); stack.Push(start);
            while (stack.Count > 0) foreach (int j in Neighbours[stack.Pop()]) if (seen.Add(j)) stack.Push(j);
            return seen;
        }

        /// <summary> A* from the floor triangle nearest to <paramref name="from"/> to the one nearest to <paramref name="to"/>; the path is resampled every <paramref name="step"/> (0: the centroids as they are) </summary>
        public NavPath FindPath(Vector3d from, Vector3d to, double step = 0)
        {
            var r = new NavPath();
            if (Floor.Count == 0) { r.Status = "no walkable floor"; return r; }
            int s = Nearest(from), g = Nearest(to);
            Vector3d goal = Centroid(Floor[g]);
            double H(int i) => TunnelSpline.Len(Centroid(Floor[i]) - goal);
            var dist = new double[Floor.Count]; var prev = new int[Floor.Count];
            for (int i = 0; i < dist.Length; ++i) { dist[i] = double.MaxValue; prev[i] = -1; }
            var open = new SortedSet<(double f, int i)>();
            dist[s] = 0; open.Add((H(s), s));
            bool found = false;
            while (open.Count > 0) {
                var (f, cur) = open.Min; open.Remove(open.Min);
                if (cur == g) { found = true; break; }
                if (f > dist[cur] + H(cur) + 1e-12) continue;
                foreach (int nb in Neighbours[cur]) {
                    double nd = dist[cur] + TunnelSpline.Len(Centroid(Floor[nb]) - Centroid(Floor[cur]));
                    if (nd < dist[nb]) { dist[nb] = nd; prev[nb] = cur; open.Add((nd + H(nb), nb)); }
                }
            }
            if (!found) { r.Status = "the floor is not connected"; return r; }
            var chain = new List<int>();
            for (int c = g; c != -1; c = prev[c]) chain.Add(c);
            chain.Reverse();
            r.Triangles = chain.Count;
            List<Vector3d> pts = chain.Select(i => Centroid(Floor[i])).ToList();
            if (step > 0 && pts.Count > 1) { var rs = TunnelSpline.Resample(pts, step); rs.Add(pts[pts.Count - 1]); pts = rs; }
            r.Points = pts; r.Found = true; r.Status = "ok";
            for (int i = 1; i < pts.Count; ++i) r.Length += TunnelSpline.Len(pts[i] - pts[i - 1]);
            return r;
        }

        public RenderMesh Render()
        {
            var pos = new List<float>(); var ind = new List<int>();
            foreach (var t in Floor)
                foreach (Vector3d v in new[] { t.a, t.b, t.c }) { ind.Add(pos.Count / 3); pos.Add((float)v.x); pos.Add((float)v.y); pos.Add((float)(v.z + 0.01)); }
            return new RenderMesh { positions = pos.ToArray(), indices = ind.ToArray(), colors = new float[pos.Count] };
        }
    }

    /// <summary> a minecart on a path: moves at a constant speed along the arc length and turns round at the ends (ping-pong) </summary>
    public sealed class Minecart
    {
        public readonly List<Vector3d> Path;
        readonly double[] cum;
        public readonly double Length;
        public double S;                                        // arc length from the start of the path
        public double Speed = 2.0;                              // units per second
        bool forward = true;

        public Minecart(List<Vector3d> path)
        {
            Path = path;
            cum = new double[path.Count];
            for (int i = 1; i < path.Count; ++i) cum[i] = cum[i - 1] + TunnelSpline.Len(path[i] - path[i - 1]);
            Length = path.Count > 0 ? cum[path.Count - 1] : 0;
        }

        int Segment(double s)
        {
            int lo = 0, hi = cum.Length - 2;
            while (lo < hi) { int mid = (lo + hi + 1) / 2; if (cum[mid] <= s) lo = mid; else hi = mid - 1; }
            return lo;
        }

        public Vector3d PositionAt(double s)
        {
            if (Path.Count == 0) return Vector3d.Zero;
            if (Path.Count == 1 || s <= 0) return Path[0];
            if (s >= Length) return Path[Path.Count - 1];
            int k = Segment(s);
            double seg = cum[k + 1] - cum[k];
            return seg == 0 ? Path[k] : Path[k] + (Path[k + 1] - Path[k]) * ((s - cum[k]) / seg);
        }

        /// <summary> the unit direction of travel at arc length s (reversed on the way back) </summary>
        public Vector3d HeadingAt(double s, bool forwards = true)
        {
            if (Path.Count < 2) return Vector3d.AxisX;
            int k = Segment(Math.Max(0, Math.Min(s, Length)));
            Vector3d d = TunnelSpline.Unit(Path[k + 1] - Path[k]);
            return forwards ? d : -d;
        }

        public Vector3d Position => PositionAt(S);
        public Vector3d Heading => HeadingAt(S, forward);

        public void Advance(double dt)
        {
            if (Length <= 0) return;
            double d = Speed * dt;
            while (d > 0) {
                double room = forward ? Length - S : S;
                if (d < room) { S += forward ? d : -d; d = 0; }
                else { S = forward ? Length : 0; d -= room; forward = !forward; if (room == 0 && d == 0) break; }
            }
        }
    }

    /// <summary> a scripted run: bore a path, take the floor and ride a cart from the first to the last ring (Probe case "nav") </summary>
    public static class NavScript
    {
        public sealed class Params { public int Rings = 8; public double Slope = NavMesh.Cos30; public double Clearance = 1.0; public double Step = 0.5; }

        public static string Run(string json) => CultureScope.Invariant(() => RunCore(json));

        static string RunCore(string json)
        {
            var p = System.Text.Json.JsonSerializer.Deserialize<Params>(json, new System.Text.Json.JsonSerializerOptions { IncludeFields = true, PropertyNameCaseInsensitive = true }) ?? new Params();
            if (p.Rings < 1 || !(p.Step > 0)) return "nav invalid parameters: Rings >= 1, Step > 0";
            var g = new GameWorld(16, 16, 8, 4);
            var bore = new TunnelBore(g, TunnelBoreScript.DefaultPath, TunnelProfile.Regular(12, 0.75), 0.125);
            int bad = 0;
            for (int i = 0; i < p.Rings && bore.Advanced < bore.Rings; ++i) { RingOutcome o = bore.Advance(); if (!o.Ok || !o.ChunksSound) ++bad; }
            NavMesh nav = NavMesh.Build(g.World, p.Slope, p.Clearance);
            Vector3d first = bore.Frames.P[Math.Max(1, 0)], last = bore.Frames.P[bore.Advanced * bore.SubSegments];
            first = new Vector3d(first.x, first.y, first.z - 0.7); last = new Vector3d(last.x, last.y, last.z - 0.7);
            NavPath path = nav.FindPath(first, last, p.Step);
            var cart = new Minecart(path.Points);
            cart.Advance(3.0);
            Vector3d at = cart.Position;
            string hash = path.Points.Count == 0 ? "-" : Shapes.Hash(PointsMesh(path.Points));
            return $"nav rings={bore.Advanced} bad={bad} floorTris={nav.Floor.Count} area={nav.Area:G12} found={path.Found} nodes={path.Triangles} points={path.Points.Count} length={path.Length:G12} cart=({at.x:G10},{at.y:G10},{at.z:G10}) pathHash={hash} out={g.WorldHash()}";
        }

        static DMesh3 PointsMesh(List<Vector3d> pts) { var m = new DMesh3(); foreach (Vector3d v in pts) m.AppendVertex(v); return m; }
    }
}
