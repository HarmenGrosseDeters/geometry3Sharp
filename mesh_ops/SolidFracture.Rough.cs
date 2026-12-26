using System;
using System.Collections.Generic;
using System.Linq;
using gs;

namespace g3
{
    // Rough break faces. The pieces are cut with flat faces first, so the cut and the solid's surface are the same as for
    // flat pieces; then the break faces are split and moved. Everything is decided by positions, so the two pieces at a
    // face, which have the same positions there, stay alike.
    public sealed partial class SolidFracture
    {
        const int MaxRoughTriangles = 1000000;

        // a triangle of a piece: the piece, its own vertices (S) and the same vertices by position (P)
        struct RoughTri
        {
            public int Soup, Group;
            public Index3i S, P;
            public bool Inner;
        }

        bool roughen(DMesh3 solid, AxisAlignedBox3d solidBox, List<Soup> soups)
        {
            double diagonal = solidBox.DiagonalLength;
            double amplitude = Roughness * diagonal, size = RoughnessSize * diagonal, step = size / 6;

            var points = new List<Vector3d>();
            var ids = new Dictionary<Vector3d, int>();
            var tris = new List<RoughTri>();
            var faces = new Dictionary<(int, int, int), int>();   // turned so that the smallest corner is first
            for (int s = 0; s < soups.Count; ++s) {
                Soup soup = soups[s];
                for (int t = 0; t < soup.T.Count; ++t) {
                    Index3i f = soup.T[t];
                    var p = new Index3i(id_of(soup.V[f.a]), id_of(soup.V[f.b]), id_of(soup.V[f.c]));
                    tris.Add(new RoughTri { Soup = s, Group = soup.G[t], S = f, P = p });
                    faces[turned(p.a, p.b, p.c)] = s;
                }
            }
            int id_of(Vector3d v)
            {
                if (!ids.TryGetValue(v, out int k)) {
                    ids[v] = k = points.Count;
                    points.Add(v);
                }
                return k;
            }
            // a break face is one that another piece has turned over
            for (int t = 0; t < tris.Count; ++t) {
                RoughTri tri = tris[t];
                tri.Inner = faces.TryGetValue(turned(tri.P.a, tri.P.c, tri.P.b), out int other) && other != tri.Soup;
                tris[t] = tri;
            }

            if (!split_long_edges(soups, points, tris, step * step))
                return false;
            move_vertices(solid, solidBox, soups, points, tris, amplitude, size);
            foreach (Soup soup in soups)
                soup.Volume = signed_volume(soup);
            return !Cancellation.IsCancellationRequested || fail(SolidFractureStatus.Cancelled, "cancelled");
        }

        static (int, int, int) turned(int a, int b, int c)
        {
            if (a < b && a < c)
                return (a, b, c);
            return b < c ? (b, c, a) : (c, a, b);
        }

        // splits the longest edges of the break faces until none is longer than the step, each in every triangle that has it
        // (also those on the solid's surface), so the pieces stay closed and alike
        bool split_long_edges(List<Soup> soups, List<Vector3d> points, List<RoughTri> tris, double step2)
        {
            var edgeTris = new Dictionary<(int, int), List<int>>();
            var open = new SortedSet<(double, int, int)>();   // (minus squared length, ends): the longest first
            var inSoup = new Dictionary<(int, int, int), int>();   // the new vertex of a piece's edge
            void link(int a, int b, int t)
            {
                var key = a < b ? (a, b) : (b, a);
                if (!edgeTris.TryGetValue(key, out List<int> list))
                    edgeTris[key] = list = new List<int>(4);
                list.Add(t);
                double length2 = points[a].DistanceSquared(points[b]);
                if (tris[t].Inner && length2 > step2)
                    open.Add((-length2, key.Item1, key.Item2));
            }
            void link_all(int t)
            {
                Index3i p = tris[t].P;
                link(p.a, p.b, t);
                link(p.b, p.c, t);
                link(p.c, p.a, t);
            }
            for (int t = 0; t < tris.Count; ++t)
                link_all(t);

            var split = new List<int>();
            while (open.Count > 0) {
                var longest = open.Min;
                open.Remove(longest);
                int a = longest.Item2, b = longest.Item3;
                if (!edgeTris.TryGetValue((a, b), out List<int> incident))
                    continue;
                if (tris.Count > MaxRoughTriangles)
                    return fail(SolidFractureStatus.InvalidInput, "rough faces need too many triangles; raise RoughnessSize");
                if ((tris.Count & 1023) == 0 && Cancellation.IsCancellationRequested)
                    return fail(SolidFractureStatus.Cancelled, "cancelled");
                int m = points.Count;
                Vector3d middle = 0.5 * (points[a] + points[b]);
                points.Add(middle);
                split.Clear();
                split.AddRange(incident);
                edgeTris.Remove((a, b));
                foreach (int t in split) {
                    RoughTri tri = tris[t];
                    // turn the triangle so that the edge is its first one, in either direction
                    int k = 0;
                    while ((tri.P[k] != a && tri.P[k] != b) || (tri.P[(k + 1) % 3] != a && tri.P[(k + 1) % 3] != b))
                        ++k;
                    int u = tri.P[k], v = tri.P[(k + 1) % 3], w = tri.P[(k + 2) % 3];
                    int su = tri.S[k], sv = tri.S[(k + 1) % 3], sw = tri.S[(k + 2) % 3];
                    var own = (tri.Soup, Math.Min(su, sv), Math.Max(su, sv));
                    if (!inSoup.TryGetValue(own, out int sm)) {
                        inSoup[own] = sm = soups[tri.Soup].V.Count;
                        soups[tri.Soup].V.Add(middle);
                    }
                    edgeTris[v < w ? (v, w) : (w, v)].Remove(t);
                    edgeTris[w < u ? (w, u) : (u, w)].Remove(t);
                    RoughTri first = tri, second = tri;
                    first.P = new Index3i(u, m, w);
                    first.S = new Index3i(su, sm, sw);
                    second.P = new Index3i(m, v, w);
                    second.S = new Index3i(sm, sv, sw);
                    tris[t] = first;
                    tris.Add(second);
                    link_all(t);
                    link_all(tris.Count - 1);
                }
            }
            for (int s = 0; s < soups.Count; ++s) {
                soups[s].T.Clear();
                soups[s].G.Clear();
            }
            foreach (RoughTri tri in tris) {
                soups[tri.Soup].T.Add(tri.S);
                soups[tri.Soup].G.Add(tri.Group);
            }
            return true;
        }

        void move_vertices(DMesh3 solid, AxisAlignedBox3d solidBox, List<Soup> soups, List<Vector3d> points, List<RoughTri> tris,
            double amplitude, double size)
        {
            // for every vertex of a break face: its move. One that also has triangles of the solid's surface moves only if
            // those lie in one plane and have one group (else the border of the groups would move), within that plane
            var inner = new bool[points.Count];
            var normal = new Vector3d[points.Count];
            var onSurface = new bool[points.Count];
            var crease = new bool[points.Count];
            var group = new int[points.Count];
            var shortest = Enumerable.Repeat(double.MaxValue, points.Count).ToArray();
            foreach (RoughTri tri in tris) {
                // (Normalize has a fixed limit, so edges of size 1 to 2; a power of two changes no other bit)
                Vector3d e1 = points[tri.P.b] - points[tri.P.a], e2 = points[tri.P.c] - points[tri.P.a];
                double longest = Math.Max(e1.MaxAbs, e2.MaxAbs);
                double unit = longest > 0 ? ExactPoint3.ScaleB(1, -MathUtil.FloorLog2(longest)) : 1;
                Vector3d n = (unit * e1).Cross(unit * e2);
                bool flat = n.Normalize() > 0;
                for (int k = 0; k < 3; ++k) {
                    int v = tri.P[k], w = tri.P[(k + 1) % 3];
                    double edge = points[v].Distance(points[w]);
                    shortest[v] = Math.Min(shortest[v], edge);
                    shortest[w] = Math.Min(shortest[w], edge);
                    if (tri.Inner) {
                        inner[v] = true;
                    } else if (!onSurface[v]) {
                        onSurface[v] = true;
                        normal[v] = n;
                        group[v] = tri.Group;
                        crease[v] |= !flat;
                    } else if (n.Dot(normal[v]) < 1 - 1e-12 || tri.Group != group[v]) {
                        crease[v] = true;
                    }
                }
            }

            var tree = new DMeshAABBTree3(solid, true);
            var move = new Vector3d[points.Count];
            Vector3d centre = solidBox.Center;
            for (int v = 0; v < points.Count; ++v) {
                if (!inner[v] || (onSurface[v] && crease[v]))
                    continue;
                if ((v & 1023) == 0 && Cancellation.IsCancellationRequested)
                    return;
                Vector3d p = points[v];
                Vector3d m = 2 * amplitude * noise(2 * (p - centre) / size);
                double most;
                if (onSurface[v]) {
                    m -= m.Dot(normal[v]) * normal[v];
                    most = 0.3 * shortest[v];
                } else {
                    most = 0.5 * Math.Sqrt(MeshQueries.TriDistanceSqr(solid, tree.FindNearestTriangle(p), p));
                }
                double length = m.Length;
                move[v] = length > most ? m * (most / length) : m;
            }

            // where faces of a piece cross, a triangle of the surface turns over or a face jumps over a hollow, their vertices stay
            // where they were (flat pieces are clean, so this ends with clean pieces)
            var positions = new Vector3d[soups.Count][];
            var soupIds = new int[soups.Count][];
            for (int s = 0; s < soups.Count; ++s) {
                positions[s] = soups[s].V.ToArray();
                soupIds[s] = Enumerable.Repeat(-1, positions[s].Length).ToArray();
            }
            var trisOf = new List<int>[soups.Count];
            for (int s = 0; s < soups.Count; ++s)
                trisOf[s] = new List<int>();
            for (int t = 0; t < tris.Count; ++t) {
                trisOf[tris[t].Soup].Add(t);
                for (int k = 0; k < 3; ++k)
                    soupIds[tris[t].Soup][tris[t].S[k]] = tris[t].P[k];
            }
            // (a hollow is a part of its own, and a face that passes it whole crosses nothing: the middle of a triangle
            // may go farther than half its distance from a hollow smaller than the triangle)
            var hollows = new List<int>[soups.Count];
            var shells = new List<int>[soups.Count];
            for (int s = 0; s < soups.Count; ++s)
                find_hollows(positions[s], tris, trisOf[s], out hollows[s], out shells[s]);
            double near = size / 6 + 4 * amplitude;
            var pending = Enumerable.Range(0, soups.Count).ToList();
            while (pending.Count > 0 && !Cancellation.IsCancellationRequested) {
                foreach (int s in pending) {
                    for (int k = 0; k < positions[s].Length; ++k) {
                        if (soupIds[s][k] >= 0)
                            soups[s].V[k] = positions[s][k] + move[soupIds[s][k]];
                    }
                }
                var back = new HashSet<int>();
                void take_back(RoughTri tri)
                {
                    for (int k = 0; k < 3; ++k) {
                        if (move[tri.P[k]] != Vector3d.Zero)
                            back.Add(tri.P[k]);
                    }
                }
                foreach (int s in pending) {
                    foreach (int t in trisOf[s]) {
                        RoughTri tri = tris[t];
                        if (tri.Inner)
                            continue;
                        Vector3d a = soups[s].V[tri.S.a], b = soups[s].V[tri.S.b], c = soups[s].V[tri.S.c];
                        Vector3d a0 = positions[s][tri.S.a], b0 = positions[s][tri.S.b], c0 = positions[s][tri.S.c];
                        if ((b - a).Cross(c - a).Dot((b0 - a0).Cross(c0 - a0)) <= 0)
                            take_back(tri);
                    }
                    if (hollows[s].Count > 0) {
                        var outside = new DMeshAABBTree3(mesh_of(soups[s].V, tris, shells[s]), true);
                        foreach (int k in hollows[s]) {
                            Vector3d q = soups[s].V[k];
                            if (outside.WindingNumber(q) > 0.5)
                                continue;
                            int before = back.Count;
                            foreach (int t in trisOf[s]) {
                                if (tris[t].Inner && soups[s].V[tris[t].S.a].Distance(q) <= near)
                                    take_back(tris[t]);
                            }
                            if (back.Count == before) {
                                foreach (int t in trisOf[s])
                                    take_back(tris[t]);
                            }
                        }
                    }
                    // (to_mesh keeps the order of the triangles)
                    foreach (Index2i pair in MeshRepairMetrics.SelfIntersectionPairs(to_mesh(soups[s]))) {
                        take_back(tris[trisOf[s][pair.a]]);
                        take_back(tris[trisOf[s][pair.b]]);
                    }
                }
                foreach (int v in back)
                    move[v] = Vector3d.Zero;
                pending = Enumerable.Range(0, soups.Count).Where(s => trisOf[s].Any(t => back.Contains(tris[t].P.a) || back.Contains(tris[t].P.b) || back.Contains(tris[t].P.c))).ToList();
            }
        }

        // the parts of a piece that enclose a negative volume, one vertex of each (those that lie inside the rest), and
        // the triangles of the rest
        static void find_hollows(Vector3d[] positions, List<RoughTri> tris, List<int> own, out List<int> hollows, out List<int> shells)
        {
            var parent = Enumerable.Range(0, positions.Length).ToArray();
            foreach (int t in own) {
                join(parent, tris[t].S.a, tris[t].S.b);
                join(parent, tris[t].S.a, tris[t].S.c);
            }
            var volume = new Dictionary<int, double>();
            foreach (int t in own) {
                Index3i f = tris[t].S;
                int part = find(parent, f.a);
                Vector3d origin = positions[part];
                volume.TryGetValue(part, out double v);
                volume[part] = v + (positions[f.a] - origin).Dot((positions[f.b] - origin).Cross(positions[f.c] - origin));
            }
            var rest = own.Where(t => volume[find(parent, tris[t].S.a)] >= 0).ToList();
            shells = rest;
            hollows = new List<int>();
            if (rest.Count == own.Count)
                return;
            var tree = new DMeshAABBTree3(mesh_of(positions, tris, rest), true);
            foreach (var part in volume) {
                // (a hollow that touches the rest at that vertex is left to the search for crossings)
                if (part.Value < 0 && tree.WindingNumber(positions[part.Key]) > 0.5)
                    hollows.Add(part.Key);
            }
        }

        static DMesh3 mesh_of(IReadOnlyList<Vector3d> positions, List<RoughTri> tris, List<int> which)
        {
            var mesh = new DMesh3(false, false, false, false);
            foreach (int t in which) {
                Index3i f = tris[t].S;
                mesh.AppendTriangle(mesh.AppendVertex(positions[f.a]), mesh.AppendVertex(positions[f.b]), mesh.AppendVertex(positions[f.c]));
            }
            return mesh;
        }

        // value noise on the integer lattice, two octaves, each component in [-1, 1]; only + - * and floor, so the same on
        // every platform
        Vector3d noise(Vector3d p)
        {
            Vector3d sum = Vector3d.Zero;
            double weight = 2.0 / 3;
            for (int octave = 0; octave < 2; ++octave) {
                long x = (long)Math.Floor(p.x), y = (long)Math.Floor(p.y), z = (long)Math.Floor(p.z);
                double fx = p.x - x, fy = p.y - y, fz = p.z - z;
                fx = fx * fx * (3 - 2 * fx);
                fy = fy * fy * (3 - 2 * fy);
                fz = fz * fz * (3 - 2 * fz);
                for (int corner = 0; corner < 8; ++corner) {
                    int cx = corner & 1, cy = (corner >> 1) & 1, cz = corner >> 2;
                    double w = weight * (cx == 1 ? fx : 1 - fx) * (cy == 1 ? fy : 1 - fy) * (cz == 1 ? fz : 1 - fz);
                    ulong key = unchecked((ulong)(x + cx) * 0x8DA6B343UL ^ (ulong)(y + cy) * 0xD8163841D8163841UL
                        ^ (ulong)(z + cz) * 0xCB1AB31FCB1AB31FUL ^ (ulong)(RoughnessSeed * 8L + octave) * 0x9E3779B97F4A7C15UL);
                    var rng = new SplitMix(key);
                    sum.x += w * (2 * rng.NextDouble() - 1);
                    sum.y += w * (2 * rng.NextDouble() - 1);
                    sum.z += w * (2 * rng.NextDouble() - 1);
                }
                weight /= 2;
                p = 2 * p;
            }
            return sum;
        }
    }
}
