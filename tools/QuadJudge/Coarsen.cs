// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace QuadJudging
{
    /// <summary>
    /// Measurement prototype (#2535), not library code: coarsens a quad mesh by diagonal collapses with doublet removal (after Bozzo et al. 2010 and Daniels et al. 2009, read as summaries).
    /// Every collapse is refused if a face folds or turns, if the topology would change, or if the new faces and the samples of the input they stand for are farther apart than MaxDistance edges.
    /// </summary>
    sealed class QuadCoarsen
    {
        static double E(string n, double d) => double.TryParse(Environment.GetEnvironmentVariable(n), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out double x) ? x : d;
        public double Tol = E("TOL", 0.2), Weak = E("WEAK", 1), Valence = E("VAL", 0.15), Polish = E("POLISH", 15), MaxDistance = 0.7, MinFacing = 0.3, MinFold = -0.3, MinWarp = E("WARP", 0);
        public int Collapses, RefusedTopology, RefusedShape, RefusedDistance, RefusedTurn, RefusedFold, Rotations, RingsGone, AfterRings; public static bool Verbose;

        /// <summary> places (with a radius) where the fine mesh stays, because a face folded there in an earlier attempt </summary>
        public List<(Vector3d P, double R)> Kept = new List<(Vector3d P, double R)>();

        /// <summary> coarsens to target faces; where the check finds a folded face, the next attempt starts again and keeps the fine mesh around it. The last mesh is returned, folded or not </summary>
        public static QuadCoarsen Checked(DMesh3 input, DPolyMesh fine, double edge, int target, int attempts, out int used)
        {
            var kept = new List<(Vector3d P, double R)>();
            for (used = 1; ; ++used) {
                var c = new QuadCoarsen(input, fine, edge) { Kept = kept };
                c.Run(target);
                DPolyMesh m = c.Result();
                var check = new PolyRemeshCheck(input, m, edge) { ComputeDistance = false };
                check.Compute();
                var bad = check.CrossedFaces.Union(check.OpposedFaces).Union(check.LayeredFaces).Union(check.DegenerateFaces).ToList();
                if (Verbose) {
                    Console.WriteLine("  attempt " + used + ": after rings " + c.AfterRings + ", " + m.FaceCount + " faces, " + c.RingsGone + " rings, crossed " + check.CrossedFaces.Count + " against " + check.OpposedFaces.Count + " layered " + check.LayeredFaces.Count + " degenerate " + check.DegenerateFaces.Count + " kept " + kept.Count + " refused " + c.RefusedTopology + " " + c.RefusedShape + " " + c.RefusedDistance + " " + c.RefusedTurn + " " + c.RefusedFold);
                    foreach (int f in bad.Take(3)) Console.WriteLine("    " + string.Join(" ", m.GetFace(f).Select(v => { var x = m.GetVertex(v) / edge; return "(" + x.x.ToString("0.00") + " " + x.y.ToString("0.00") + " " + x.z.ToString("0.00") + ")"; })));
                    foreach (string d in check.LayeredDetails.Take(3)) Console.WriteLine("    " + d);
                }
                if (bad.Count == 0 || used >= attempts) return c;
                foreach (int f in bad) {
                    Vector3d p = Vector3d.Zero; int[] g = m.GetFace(f);
                    foreach (int v in g) p += m.GetVertex(v) / g.Length;
                    kept.Add((p, (0.5 + 0.25 * used) * edge));
                }
            }
        }

        readonly double[] thickness; readonly DMesh3 input; readonly double edge; readonly DMeshAABBTree3 tree;
        readonly List<Vector3d> pos = new List<Vector3d>();
        readonly List<HashSet<int>> vf = new List<HashSet<int>>();
        readonly List<int[]> face = new List<int[]>();
        readonly List<List<(Vector3d P, Vector3d N)>> samples = new List<List<(Vector3d P, Vector3d N)>>();   // the points of the input a face stands for
        readonly List<Quadric> quadric = new List<Quadric>();
        readonly List<int> stamp = new List<int>();
        int alive;

        struct Quadric
        {
            public double xx, xy, xz, yy, yz, zz, x, y, z, c, w;
            public void Add(Vector3d n, double d, double a) { xx += a * n.x * n.x; xy += a * n.x * n.y; xz += a * n.x * n.z; yy += a * n.y * n.y; yz += a * n.y * n.z; zz += a * n.z * n.z; x += a * d * n.x; y += a * d * n.y; z += a * d * n.z; c += a * d * d; w += a; }
            public void Add(in Quadric q) { xx += q.xx; xy += q.xy; xz += q.xz; yy += q.yy; yz += q.yz; zz += q.zz; x += q.x; y += q.y; z += q.z; c += q.c; w += q.w; }
            /// <summary> the point nearest to the planes (on a sharp edge: on it), pulled a little to near </summary>
            public Vector3d Best(Vector3d near)
            {
                double l = 0.01 * w, a = xx + l, b = yy + l, d = zz + l;
                double p = l * near.x - x, q = l * near.y - y, r = l * near.z - z;
                double c0 = b * d - yz * yz, c1 = xz * yz - xy * d, c2 = xy * yz - xz * b, det = a * c0 + xy * c1 + xz * c2;
                if (!(Math.Abs(det) > 0)) return near;
                double c3 = a * d - xz * xz, c4 = xy * xz - a * yz, c5 = a * b - xy * xy;
                return new Vector3d((c0 * p + c1 * q + c2 * r) / det, (c1 * p + c3 * q + c4 * r) / det, (c2 * p + c4 * q + c5 * r) / det);
            }
            public double At(Vector3d p) => Math.Max(0, xx * p.x * p.x + yy * p.y * p.y + zz * p.z * p.z + 2 * (xy * p.x * p.y + xz * p.x * p.z + yz * p.y * p.z + x * p.x + y * p.y + z * p.z) + c) / Math.Max(w, 1e-300);
        }

        public QuadCoarsen(DMesh3 input, DPolyMesh fine, double edge)
        {
            this.input = input; this.edge = edge;
            tree = new DMeshAABBTree3(input, true);
            var wt = new MeshWallThickness(input) { Method = MeshWallThickness.Methods.InscribedSphere, ComputeVertices = false };
            if (wt.Compute()) thickness = wt.TriangleThickness;
            bool split = false;
            for (int f = 0; f < fine.FaceCount; ++f) split |= fine.GetFace(f).Length != 4;
            for (int v = 0; v < fine.VertexCount; ++v) AddVertex(fine.GetVertex(v));
            var mid = new Dictionary<(int, int), int>();
            for (int f = 0; f < fine.FaceCount; ++f) {
                int[] g = fine.GetFace(f);
                if (!split) { AddFace((int[])g.Clone()); continue; }
                Vector3d c = Vector3d.Zero;
                foreach (int v in g) c += pos[v];
                int cv = AddVertex(c / g.Length);
                int n = g.Length;
                int Mid(int a, int b) { var k = (Math.Min(a, b), Math.Max(a, b)); if (!mid.TryGetValue(k, out int m)) mid[k] = m = AddVertex(0.5 * (pos[a] + pos[b])); return m; }
                for (int i = 0; i < n; ++i) AddFace(new[] { g[i], Mid(g[i], g[(i + 1) % n]), cv, Mid(g[(i + n - 1) % n], g[i]) });
            }
            for (int f = 0; f < face.Count; ++f) {
                Vector3d n = Normal(face[f], Still, out double area);
                foreach (int v in face[f]) { Quadric q = quadric[v]; q.Add(n, -n.Dot(pos[v]), area); quadric[v] = q; }
            }
            Sample();
        }

        public int FaceCount => alive;
        Vector3d OnInput(Vector3d p) => p.IsFinite ? MeshQueries.TriangleDistance(input, tree.FindNearestTriangle(p), p).TriangleClosest : p;
        int AddVertex(Vector3d p) { pos.Add(p); vf.Add(new HashSet<int>()); quadric.Add(default); stamp.Add(0); return pos.Count - 1; }
        void AddFace(int[] g) { face.Add(g); samples.Add(new List<(Vector3d P, Vector3d N)>()); foreach (int v in g) vf[v].Add(face.Count - 1); alive++; }

        // points of the input, a quarter edge apart, each given to the nearest face that looks its way
        void Sample()
        {
            var m = new DMesh3(); var of = new List<int>();
            foreach (Vector3d p in pos) m.AppendVertex(p);
            for (int f = 0; f < face.Count; ++f) { int[] g = face[f]; m.AppendTriangle(g[0], g[1], g[2]); of.Add(f); m.AppendTriangle(g[0], g[2], g[3]); of.Add(f); }
            var t = new DMeshAABBTree3(m, true);
            double step = 0.25 * edge;
            foreach (int id in input.TriangleIndices()) {
                Vector3d a = input.GetTriVertex(id, 0), b = input.GetTriVertex(id, 1), c = input.GetTriVertex(id, 2), n = input.GetTriNormal(id);
                int k = Math.Max(1, (int)Math.Ceiling(Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a))) / step));
                for (int i = 0; i <= k; ++i) for (int j = 0; i + j <= k; ++j) {
                    Vector3d p = a + (b - a) * ((double)i / k) + (c - a) * ((double)j / k);
                    t.TriangleFilterF = x => m.GetTriNormal(x).Dot(n) > 0.3;
                    int near = t.FindNearestTriangle(p, edge);
                    if (near < 0) { t.TriangleFilterF = null; near = t.FindNearestTriangle(p); }
                    samples[of[near]].Add((p, n));
                }
            }
        }

        static readonly Dictionary<int, Vector3d> Still = new Dictionary<int, Vector3d>();
        Vector3d At(int v, Dictionary<int, Vector3d> moved) => moved.Count > 0 && moved.TryGetValue(v, out Vector3d p) ? p : pos[v];

        /// <summary> whether the faces around every vertex of now make one closed fan of at least three once old is replaced by now </summary>
        bool Fans(HashSet<int> old, List<int[]> now)
        {
            var around = new Dictionary<int, List<int[]>>();
            foreach (int[] g in now) foreach (int v in g) { if (!around.TryGetValue(v, out var l)) around[v] = l = vf[v].Where(x => !old.Contains(x)).Select(x => face[x]).ToList(); l.Add(g); }
            foreach (var x in around) {
                if (x.Value.Count < 3) return false;
                var next = new Dictionary<int, int>();
                foreach (int[] g in x.Value) { int i = Array.IndexOf(g, x.Key); if (!next.TryAdd(g[(i + 1) % 4], g[(i + 3) % 4])) return false; }
                int start = next.Keys.First(), at = start, n = 0;
                do { if (!next.TryGetValue(at, out at)) return false; n++; } while (at != start && n <= next.Count);
                if (n != next.Count) return false;
            }
            return true;
        }
        Vector3d Normal(int[] g, Dictionary<int, Vector3d> moved, out double area)
        {
            Vector3d n = (At(g[2], moved) - At(g[0], moved)).Cross(At(g[3], moved) - At(g[1], moved));
            double len = n.Length; area = 0.5 * len;
            return len > 0 ? n / len : Vector3d.Zero;
        }

        // every corner turns the way of the face, none is nearly straight back, and no side is very short
        bool Good(int[] g, Dictionary<int, Vector3d> moved, out Vector3d n)
        {
            n = Normal(g, moved, out double area);
            if (!(area > 0)) return false;
            int weak = 0;
            for (int i = 0; i < 4; ++i) {
                Vector3d p = At(g[i], moved), u = At(g[(i + 1) % 4], moved) - p, w = At(g[(i + 3) % 4], moved) - p;
                double s = u.Cross(w).Dot(n) / Math.Max(1e-300, u.Length * w.Length);
                if (s < 0.05) return false;
                if (s < 0.2) weak++;
            }
            Vector3d N(int i, int j, int k) => (At(g[j], moved) - At(g[i], moved)).Cross(At(g[k], moved) - At(g[i], moved)).Normalized;
            return weak <= Weak && N(0, 1, 2).Dot(N(0, 2, 3)) > MinWarp && N(1, 2, 3).Dot(N(1, 3, 0)) > MinWarp;
        }

        static double Distance(Vector3d p, Vector3d a, Vector3d b, Vector3d c) { var t = new Triangle3d(a, b, c); return DistPoint3Triangle3.DistanceSqr(ref p, ref t, out _, out _); }

        /// <summary> replaces the faces old by faces now (vertices merged, one vertex moved) if that keeps shape and distance </summary>
        bool Replace(HashSet<int> old, List<int[]> now, Dictionary<int, Vector3d> moved, bool nearby = false)
        {
            var normals = new List<Vector3d>();
            foreach (int[] g in now) {
                if (g.Distinct().Count() != 4 || !Good(g, moved, out Vector3d n)) { RefusedShape++; return false; }
                normals.Add(n);
            }
            // no edge sharper than a corner may appear (a pleat has two of them), unless one was there
            double worst = MinFold;
            foreach (int f in old) {
                Vector3d n = Normal(face[f], Still, out _);
                for (int i = 0; i < 4; ++i) { int o = Across(f, i); if (o >= 0) worst = Math.Min(worst, n.Dot(Normal(face[o], Still, out _))); }
            }
            var side = new Dictionary<(int, int), int>();
            for (int i = 0; i < now.Count; ++i) for (int j = 0; j < 4; ++j) side[(now[i][j], now[i][(j + 1) % 4])] = i;
            for (int i = 0; i < now.Count; ++i) for (int j = 0; j < 4; ++j) {
                int a = now[i][j], b = now[i][(j + 1) % 4]; Vector3d n;
                if (side.TryGetValue((b, a), out int k)) n = normals[k];
                else {
                    int o = vf[a].FirstOrDefault(x => !old.Contains(x) && vf[b].Contains(x), -1);
                    if (o < 0) continue;
                    n = Normal(face[o], moved, out _);
                }
                if (normals[i].Dot(n) < worst - 1e-9) { RefusedFold++; return false; }
            }
            double limit = MaxDistance * MaxDistance * edge * edge;
            var given = new List<(Vector3d P, Vector3d N)>[now.Count]; var facing = new int[now.Count];
            for (int i = 0; i < now.Count; ++i) given[i] = new List<(Vector3d P, Vector3d N)>();
            Dictionary<int, List<int>> byVertex = null;
            if (nearby) { byVertex = new Dictionary<int, List<int>>(); for (int i = 0; i < now.Count; ++i) foreach (int v in now[i]) { if (!byVertex.TryGetValue(v, out var l)) byVertex[v] = l = new List<int>(); l.Add(i); } }
            var every = Enumerable.Range(0, now.Count).ToList();
            foreach (int f in old) {
                List<int> look = every;
                if (nearby) look = face[f].Concat(vf[face[f][0]].Concat(vf[face[f][2]]).SelectMany(x => face[x])).Distinct().Where(byVertex.ContainsKey).SelectMany(v => byVertex[v]).Distinct().ToList();
                foreach (var (p, was) in samples[f]) {
                    double best = double.MaxValue, any = double.MaxValue; int at = -1, atAny = -1;
                    foreach (int i in look) {
                        int[] g = now[i];
                        Vector3d a = At(g[0], moved), b = At(g[1], moved), c = At(g[2], moved), d = At(g[3], moved);
                        double e = Math.Min(Distance(p, a, b, c), Distance(p, a, c, d));
                        if (e < any) { any = e; atAny = i; }
                        if (normals[i].Dot(was) > MinFacing && e < best) { best = e; at = i; }
                    }
                    if (any > limit) { RefusedDistance++; return false; }
                    if (at >= 0 && best <= limit) facing[at]++; else at = atAny;   // (a side narrower than an edge may go: its points lie near a face that looks elsewhere)
                    given[at].Add((p, was));
                }
            }
            for (int i = 0; i < now.Count; ++i) {
                int[] g = now[i];
                if (given[i].Count > 0 && 2 * facing[i] < given[i].Count) { RefusedTurn++; return false; }
                Vector3d c = 0.25 * (At(g[0], moved) + At(g[1], moved) + At(g[2], moved) + At(g[3], moved));
                foreach (Vector3d p in new[] { c, 0.5 * (At(g[0], moved) + At(g[2], moved)), 0.5 * (At(g[1], moved) + At(g[3], moved)) })
                    if (tree.FindNearestTriangle(p, MaxDistance * edge) < 0) { RefusedDistance++; return false; }
            }
            if (Kept.Count > 0)
                foreach (int[] g in now) {
                    Vector3d c = 0.25 * (At(g[0], moved) + At(g[1], moved) + At(g[2], moved) + At(g[3], moved));
                    foreach (var k in Kept) if (c.DistanceSquared(k.P) < k.R * k.R) return false;
                }
            foreach (var x in moved) pos[x.Key] = x.Value;
            foreach (int f in old) { foreach (int v in face[f]) vf[v].Remove(f); face[f] = null; samples[f] = null; alive--; }
            for (int i = 0; i < now.Count; ++i) { AddFace(now[i]); samples[face.Count - 1] = given[i]; }
            foreach (int[] g in now) foreach (int v in g) stamp[v]++;
            return true;
        }

        bool Collapse(int f, int corner, out List<int> touched)
        {
            touched = null;
            int[] q = face[f];
            int a = q[corner], b = q[corner + 1], c = q[(corner + 2) % 4], d = q[(corner + 3) % 4];
            // a and c may share only b and d as edge neighbours, and only this face
            if (vf[a].Overlaps(vf[c]) && vf[a].Count(x => vf[c].Contains(x)) != 1) { RefusedTopology++; return false; }
            var na = Neighbours(a); var nc = Neighbours(c);
            if (na.Contains(c) || na.Count(nc.Contains) != 2) { RefusedTopology++; return false; }
            Quadric sum = quadric[a]; sum.Add(quadric[c]);
            Vector3d mid = 0.5 * (pos[a] + pos[c]), best = mid; double least = double.MaxValue;
            int near = tree.FindNearestTriangle(mid);
            foreach (Vector3d p in new[] { OnInput(sum.Best(mid)), MeshQueries.TriangleDistance(input, near, mid).TriangleClosest, pos[a], pos[c] }) { double e = sum.At(p) + (p == pos[a] || p == pos[c] ? 1e-4 * edge * edge : 0); if (e < least) { least = e; best = p; } }

            if (least > Tolerance(best)) { RefusedShape++; return false; }
            var old = new HashSet<int>(vf[a]); old.UnionWith(vf[c]);
            var now = new List<int[]>();
            foreach (int x in old) if (x != f) now.Add(face[x].Select(v => v == c ? a : v).ToArray());
            // b or d left with two faces: a doublet, its two faces become one
            foreach (int w in new[] { b, d }) {
                if (vf[w].Count != 3) { if (vf[w].Count < 3) { RefusedTopology++; return false; } continue; }
                var two = now.Where(g => g.Contains(w)).ToList();
                if (two.Count != 2) { RefusedTopology++; return false; }
                int[] g0 = two[0], g1 = two[1];
                int i0 = Array.IndexOf(g0, w), i1 = Array.IndexOf(g1, w);
                int far0 = g0[(i0 + 2) % 4], far1 = g1[(i1 + 2) % 4];
                if (far0 == far1 || g0.Contains(far1)) { RefusedTopology++; return false; }
                var merged = (int[])g0.Clone(); merged[i0] = far1;
                now.Remove(g0); now.Remove(g1); now.Add(merged);
            }
            // the merged faces must not leave a vertex with fewer than three faces
            var count = new Dictionary<int, int>();
            foreach (int x in old) foreach (int v in face[x]) if (v != c && !count.ContainsKey(v)) count[v] = vf[v].Count(y => !old.Contains(y));
            foreach (int[] g in now) foreach (int v in g) count[v] = count.TryGetValue(v, out int k) ? k + 1 : 1;
            foreach (var x in count) if (x.Value != 0 && x.Value < 3 || x.Value == 0 && x.Key != b && x.Key != d) { RefusedTopology++; return false; }
            if (!Fans(old, now)) { RefusedTopology++; return false; }
            if (!Replace(old, now, new Dictionary<int, Vector3d> { [a] = best })) return false;
            quadric[a] = sum;
            Collapses++;
            touched = now.SelectMany(g => g).Distinct().ToList();
            return true;
        }

        // how far (squared) a merged vertex may leave the planes it stands for: a fifth of the wall, so that the two sides of a thin wall are never merged
        double Tolerance(Vector3d p)
        {
            double t = thickness == null ? double.PositiveInfinity : thickness[tree.FindNearestTriangle(p)];
            double d = Math.Min(0.2 * edge, t > 0 ? Tol * t : double.PositiveInfinity);
            return d * d;
        }

        /// <summary> removes whole rings of quads (Daniels et al. 2008), the narrowest first: the only way to thin out a strip that is one quad wide </summary>
        void Rings(int target)
        {
            for (bool again = true; again && alive > target;) {
                again = false;
                var rings = new List<(double Cost, List<int> Faces, List<(int, int)> Pairs)>();
                var seen = new HashSet<(int, int)>();   // (face, which pair of sides)
                for (int f0 = 0; f0 < face.Count; ++f0) for (int s0 = 0; s0 < 2 && face[f0] != null; ++s0) {
                    if (seen.Contains((f0, s0))) continue;
                    var faces = new List<int>(); var pairs = new List<(int, int)>(); double longest = 0;
                    int f = f0, i = s0; bool closed = false;
                    while (true) {
                        if (!seen.Add((f, i % 2))) { closed = f == f0 && i % 2 == s0; break; }
                        int[] g = face[f]; int a = g[i], b = g[(i + 1) % 4], c = g[(i + 2) % 4], d = g[(i + 3) % 4];   // in through ab, out through cd
                        faces.Add(f); pairs.Add((a, b)); longest = Math.Max(longest, pos[a].Distance(pos[b]));
                        int o = vf[c].First(x => x != f && vf[d].Contains(x));
                        int[] h = face[o]; int j = Array.IndexOf(h, d);
                        if (h[(j + 1) % 4] != c) break;
                        f = o; i = j;
                    }
                    if (closed && longest < edge) rings.Add((longest, faces, pairs));
                }
                foreach (var ring in rings.OrderBy(x => x.Cost)) {
                    if (alive <= target) break;
                    if (ring.Faces.Any(f => face[f] == null)) continue;
                    if (Ring(ring.Faces, ring.Pairs)) { RingsGone++; again = true; }
                }
            }
        }

        bool Ring(List<int> faces, List<(int, int)> pairs)
        {
            var gone = new HashSet<int>(faces); var to = new Dictionary<int, int>(); var moved = new Dictionary<int, Vector3d>(); var sums = new Dictionary<int, Quadric>();
            if (gone.Count != faces.Count) return false;   // (crosses itself)
            var all = new HashSet<int>();
            foreach (var (a, b) in pairs) {
                if (!all.Add(a) || !all.Add(b)) return false;   // (touches itself)
                Quadric q = quadric[a]; q.Add(quadric[b]);
                Vector3d mid = 0.5 * (pos[a] + pos[b]), best = pos[a]; double least = double.MaxValue;
                Vector3d near = MeshQueries.TriangleDistance(input, tree.FindNearestTriangle(mid), mid).TriangleClosest;
                foreach (Vector3d p in new[] { OnInput(q.Best(mid)), near, pos[a], pos[b] }) { double e = q.At(p) + (p == pos[a] || p == pos[b] ? 1e-4 * edge * edge : 0); if (e < least) { least = e; best = p; } }
                if (least > Tolerance(best)) return false;
                to[b] = a; moved[a] = best; sums[a] = q;
            }
            var old = new HashSet<int>(gone);
            foreach (int v in all) old.UnionWith(vf[v]);
            var now = old.Where(x => !gone.Contains(x)).Select(x => face[x].Select(v => to.TryGetValue(v, out int w) ? w : v).ToArray()).ToList();
            if (now.Any(g => g.Distinct().Count() != 4) || !Fans(old, now)) { RefusedTopology++; return false; }
            if (!Replace(old, now, moved, nearby: true)) return false;
            foreach (var x in sums) quadric[x.Key] = x.Value;
            return true;
        }

        int Across(int f, int i) { int a = face[f][i], b = face[f][(i + 1) % 4]; return vf[a].FirstOrDefault(x => x != f && vf[b].Contains(x), -1); }

        HashSet<int> Neighbours(int v)
        {
            var s = new HashSet<int>();
            foreach (int f in vf[v]) { int[] g = face[f]; int i = Array.IndexOf(g, v); s.Add(g[(i + 1) % 4]); s.Add(g[(i + 3) % 4]); }
            return s;
        }

        // turns the edge between two faces if the valences come nearer to four
        void Rotate(int f)
        {
            if (face[f] == null) return;
            for (int i = 0; i < 4; ++i) {
                int[] g = face[f]; int a = g[i], b = g[(i + 1) % 4];
                int o = vf[a].FirstOrDefault(x => x != f && vf[b].Contains(x), -1);
                if (o < 0 || vf[a].Count(x => vf[b].Contains(x)) != 2) continue;
                int[] h = face[o]; int j = Array.IndexOf(h, b);
                if (h[(j + 1) % 4] != a) continue;
                int c = g[(i + 2) % 4], d = g[(i + 3) % 4], e = h[(j + 2) % 4], k = h[(j + 3) % 4];   // hexagon a e k b c d
                if (new[] { a, b, c, d, e, k }.Distinct().Count() != 6) continue;
                int V(int v, int add) { int t = vf[v].Count + add - 4; return t * t; }
                int before = V(a, 0) + V(b, 0) + V(c, 0) + V(d, 0) + V(e, 0) + V(k, 0);
                int one = V(a, -1) + V(b, -1) + V(e, 1) + V(c, 1) + V(d, 0) + V(k, 0), two = V(a, -1) + V(b, -1) + V(d, 1) + V(k, 1) + V(c, 0) + V(e, 0);
                if (Math.Min(one, two) >= before || vf[a].Count < 4 || vf[b].Count < 4) continue;
                var now = one <= two ? new List<int[]> { new[] { e, k, b, c }, new[] { e, c, d, a } } : new List<int[]> { new[] { d, k, b, c }, new[] { d, a, e, k } };
                if (one <= two ? Neighbours(e).Contains(c) : Neighbours(d).Contains(k)) continue;
                var pair = new HashSet<int> { f, o };
                if (Fans(pair, now) && Replace(pair, now, Still)) { Rotations++; return; }
            }
        }

        // moves a vertex towards the middle of its neighbours where the surface is not left by it
        void Smooth(int v)
        {
            if (vf[v].Count == 0) return;
            Vector3d c = Vector3d.Zero; var nb = Neighbours(v);
            foreach (int x in nb) c += pos[x];
            c /= nb.Count;
            int near = tree.FindNearestTriangle(c);
            Vector3d p = MeshQueries.TriangleDistance(input, near, c).TriangleClosest;
            if (quadric[v].At(p) > quadric[v].At(pos[v]) + 1e-3 * edge * edge) return;
            var old = new HashSet<int>(vf[v]);
            Replace(old, old.Select(f => (int[])face[f].Clone()).ToList(), new Dictionary<int, Vector3d> { [v] = p });
        }

        double Crooked(int[] g, Dictionary<int, Vector3d> moved)
        {
            double sum = 0;
            for (int i = 0; i < 4; ++i) {
                Vector3d p = At(g[i], moved), u = (At(g[(i + 1) % 4], moved) - p).Normalized, w = (At(g[(i + 3) % 4], moved) - p).Normalized;
                double c = u.Dot(w); sum += c * c / Math.Max(0.02, 1 - c * c);
            }
            return sum;
        }

        // moves a vertex on the input to where the corners around it are nearest to right angles, not away from the edges and planes it stands for
        bool Better(int v)
        {
            var old = new HashSet<int>(vf[v]);
            double now = old.Sum(f => Crooked(face[f], Still)), least = now * 0.98; Vector3d best = pos[v];
            double reach = 0; foreach (int x in Neighbours(v)) reach = Math.Max(reach, pos[x].Distance(pos[v]));
            Vector3d mean = Vector3d.Zero; int k = 0; foreach (int x in Neighbours(v)) { mean += pos[x]; k++; }
            var tries = new List<Vector3d> { quadric[v].Best(mean / k), mean / k, 0.5 * (mean / k + pos[v]) };
            foreach (double s in new[] { 0.25, 0.08 }) for (int a = 0; a < 3; ++a) foreach (int sign in new[] { 1, -1 }) { Vector3d d = Vector3d.Zero; d[a] = sign * s * reach; tries.Add(pos[v] + d); }
            foreach (int x in Neighbours(v)) tries.Add(pos[v] + 0.2 * (pos[x] - pos[v]));
            double keep = Math.Max(quadric[v].At(pos[v]), 1e-4 * edge * edge), bound = Math.Min(Tolerance(pos[v]), 4 * keep + 1e-3 * edge * edge);
            foreach (Vector3d t in tries) {
                Vector3d p = MeshQueries.TriangleDistance(input, tree.FindNearestTriangle(t), t).TriangleClosest;
                if (quadric[v].At(p) > bound) continue;
                var m = new Dictionary<int, Vector3d> { [v] = p };
                double e = old.Sum(f => Crooked(face[f], m));
                if (e < least) { least = e; best = p; }
            }
            if (best == pos[v]) return false;
            return Replace(old, old.Select(f => (int[])face[f].Clone()).ToList(), new Dictionary<int, Vector3d> { [v] = best });
        }

        public void Run(int target)
        {
            Rings(target); AfterRings = alive;
            for (int round = 0; round < 6 && alive > target; ++round) {
                int start = alive;
                var heap = new PriorityQueue<(int F, int C, int S), double>();
                void Push(int f)
                {
                    if (face[f] == null) return;
                    int[] g = face[f];
                    for (int c = 0; c < 2; ++c) {
                        Quadric s = quadric[g[c]]; s.Add(quadric[g[c + 2]]);
                        Vector3d m = 0.5 * (pos[g[c]] + pos[g[c + 2]]);
                        double err = Math.Min(s.At(m), Math.Min(s.At(pos[g[c]]), s.At(pos[g[c + 2]])));
                        int va = vf[g[c]].Count, vc = vf[g[c + 2]].Count, vb = vf[g[c + 1]].Count, vd = vf[g[(c + 3) % 4]].Count;
                        double Sq(int v) => (v - 4.0) * (v - 4);
                        double worse = Sq(va + vc - 2) + Sq(vb - 1) + Sq(vd - 1) - Sq(va) - Sq(vc) - Sq(vb) - Sq(vd);
                        heap.Enqueue((f, c, stamp[g[c]] + stamp[g[c + 2]]), (pos[g[c]].DistanceSquared(pos[g[c + 2]]) + 20 * err) * Math.Exp(Valence * worse));
                    }
                }
                for (int f = 0; f < face.Count; ++f) Push(f);
                while (alive > target && heap.TryDequeue(out var top, out _)) {
                    if (face[top.F] == null || stamp[face[top.F][top.C]] + stamp[face[top.F][top.C + 2]] != top.S) continue;
                    if (!Collapse(top.F, top.C, out List<int> touched)) continue;
                    foreach (int f in touched.SelectMany(v => vf[v]).Distinct().ToList()) Rotate(f);
                    foreach (int v in touched) Smooth(v);
                    foreach (int f in touched.SelectMany(v => vf[v]).Distinct().ToList()) Push(f);
                }
                if (start - alive < 0.01 * start) break;
            }
            for (int i = 0; i < Polish; ++i) {
                for (int f = 0, n = face.Count; f < n; ++f) Rotate(f);
                int moved = 0;
                for (int v = 0; v < pos.Count; ++v) if (vf[v].Count > 0 && Better(v)) moved++;
                if (moved < 0.005 * alive) break;
            }
        }

        public DPolyMesh Result()
        {
            var m = new DPolyMesh(); var map = new Dictionary<int, int>();
            foreach (int[] g in face) if (g != null) m.AppendFace(g.Select(v => map.TryGetValue(v, out int k) ? k : map[v] = m.AppendVertex(pos[v])).ToArray(), 0);
            return m;
        }
    }
}
