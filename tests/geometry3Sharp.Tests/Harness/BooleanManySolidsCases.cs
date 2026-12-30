using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Generated sets of two to five solids for the exact Boolean that sit on its ties with several solids at once (Make), and
    /// solids for random chains (Lattice, Nudged). A family and a seed give the same solids on every platform but for the last
    /// bit of the rotations; the checks do not depend on it.
    ///   touch:  grid solids (box, tetrahedron, wedge, L): common edges in part, vertices in faces, faces in part, all at once
    ///   pencil: three to five solids whose edges, faces or insides lie on one line
    ///   near:   the same with coordinates moved by 1 to a million units in the last place
    ///   size:   solids 2^-3 to 2^-40 of the size of others, at a vertex, on an edge or on a face of them; thin ones
    ///   hollow: grid solids of which one or more have a cavity, some with an island in it, cut and touched by the others
    ///   thin:   one hollow solid squashed to 2^-20 to 2^-35 along an axis, with one or two grid solids (#3609). Not in Families:
    ///           its walls are thinner than the rounding's bound, so only the check of a clean result fits it
    /// </summary>
    public static class BooleanManySolidsCases
    {
        public static readonly string[] Families = { "touch", "pencil", "near", "size", "hollow" };

        static T Pick<T>(Random r, params T[] options) => options[r.Next(options.Length)];
        static DMesh3 Map(DMesh3 m, Func<Vector3d, Vector3d> f) => BooleanFuzzShapes.Map(m, f);
        static Vector3d GridPoint(Random r, int k) => new Vector3d(r.Next(k + 1), r.Next(k + 1), r.Next(k + 1));

        public static DMesh3[] Make(string family, int seed, out string note)
        {
            int h = 17;
            foreach (char c in family) h = unchecked(h * 31 + c);
            var r = new Random(unchecked(seed * 7919 + h));
            DMesh3[] solids;
            switch (family) {
                case "touch": solids = Lattices(r, r.Next(2, 6)); note = solids.Length + " grid solids"; return r.Next(3) == 0 ? Sheared(r, solids) : solids;
                case "pencil": solids = Pencil(r, r.Next(3, 6)); note = solids.Length + " solids on a line"; return r.Next(2) == 0 ? Sheared(r, solids) : solids;
                case "near": {
                    int n = r.Next(2, 5), reach = Pick(r, 1, 2, 4, 1000, 1000000);
                    solids = r.Next(2) == 0 ? Pencil(r, n) : Lattices(r, n);
                    if (r.Next(3) == 0) solids = Moved(r, solids);
                    note = $"{n} solids moved by up to {reach} units in the last place";
                    return solids.Select(m => r.Next(3) == 0 ? m : Nudged(r, m, reach)).ToArray();
                }
                case "size": return Sizes(r, out note);
                case "hollow": {
                    solids = Lattices(r, r.Next(2, 5));
                    int hollows = r.Next(1, solids.Length + 1);
                    for (int i = 0; i < hollows; ++i) solids[i] = Hollow(r);
                    note = $"{solids.Length} grid solids, {hollows} hollow";
                    if (r.Next(3) == 0) solids = Sheared(r, solids);
                    return r.Next(4) == 0 ? Moved(r, solids) : solids;
                }
                case "thin": {
                    DMesh3 hollow = Hollow(r);
                    int axis = r.Next(3);
                    double squash = Math.Pow(2, -r.Next(20, 36));
                    var list = new List<DMesh3> { Map(hollow, v => { v[axis] *= squash; return v; }) };
                    for (int i = r.Next(1, 3); i > 0; --i) list.Add(Lattice(r, 3));
                    note = $"hollow squashed by {squash:G3} along axis {axis}, {list.Count - 1} grid solids";
                    return list.ToArray();
                }
            }
            throw new ArgumentException(family);
        }

        static DMesh3[] Lattices(Random r, int n) => Enumerable.Range(0, n).Select(_ => Lattice(r, 3)).ToArray();

        /// <summary> a box, tetrahedron, wedge or L with corners on the integer grid 0..k </summary>
        public static DMesh3 Lattice(Random r, int k)
        {
            while (true)
                switch (r.Next(6)) {
                    case 0: case 1: {
                        Vector3d a = GridPoint(r, k - 1);
                        return BooleanFuzzShapes.Box(a, a + new Vector3d(r.Next(1, k), r.Next(1, k), r.Next(1, k)));
                    }
                    case 2: case 3: {
                        DMesh3 t = BooleanFuzzShapes.Tet(GridPoint(r, k), GridPoint(r, k), GridPoint(r, k), GridPoint(r, k));
                        if (t != null) return t;
                        break;
                    }
                    case 4: {
                        int z = r.Next(k);
                        DMesh3 p = Prism(new[] { Corner(r, k), Corner(r, k), Corner(r, k) }, z, z + r.Next(1, k));
                        if (p != null) return Turned(p, r.Next(3));
                        break;
                    }
                    default: {
                        int x = r.Next(k - 1), y = r.Next(k - 1), z = r.Next(k);
                        // (the first corner is the reflex one: Prism triangulates from it)
                        var l = new[] { new Vector2d(x + 1, y + 1), new Vector2d(x + 1, y + 2), new Vector2d(x, y + 2), new Vector2d(x, y), new Vector2d(x + 2, y), new Vector2d(x + 2, y + 1) };
                        return Turned(Prism(l, z, z + r.Next(1, k)), r.Next(3));
                    }
                }
        }

        static Vector2d Corner(Random r, int k) => new Vector2d(r.Next(k + 1), r.Next(k + 1));

        /// <summary> a box with a cavity (a reversed box or tetrahedron strictly inside), sometimes with a solid island in it </summary>
        public static DMesh3 Hollow(Random r)
        {
            DMesh3 outer = BooleanFuzzShapes.Box(0, 0, 0, 4, 4, 4);
            DMesh3 cavity = r.Next(3) == 0 ? BooleanFuzzShapes.Tet(new Vector3d(1, 1, 1), new Vector3d(3, 1, 1), new Vector3d(1, 3, 1), new Vector3d(1, 1, 3)) : BooleanFuzzShapes.Box(1, 1, 1, 3, r.Next(2, 4), 3);
            DMesh3 m = BooleanFuzzShapes.Join(outer, BooleanFuzzShapes.Reversed(cavity));
            if (r.Next(3) == 0) m = BooleanFuzzShapes.Join(m, BooleanFuzzShapes.Box(1.25, 1.25, 1.25, 1.5, 1.5, 1.5));
            Vector3d at = new Vector3d(r.Next(-2, 2), r.Next(-2, 2), r.Next(-2, 2));
            return Map(m, p => p + at);
        }

        /// <summary> the prism over a polygon that is star-shaped from its first corner; null if the polygon has no area </summary>
        static DMesh3 Prism(Vector2d[] q, double z0, double z1)
        {
            int n = q.Length;
            double area = 0;
            for (int i = 0; i < n; ++i) area += q[i].x * q[(i + 1) % n].y - q[(i + 1) % n].x * q[i].y;
            if (area == 0) return null;
            if (area < 0) q = new[] { q[0] }.Concat(q.Skip(1).Reverse()).ToArray();
            var m = new DMesh3();
            foreach (double z in new[] { z0, z1 })
                foreach (Vector2d p in q) m.AppendVertex(new Vector3d(p.x, p.y, z));
            for (int i = 1; i + 1 < n; ++i) { m.AppendTriangle(0, i + 1, i); m.AppendTriangle(n, n + i, n + i + 1); }
            for (int i = 0; i < n; ++i) { int j = (i + 1) % n; m.AppendTriangle(i, j, n + j); m.AppendTriangle(i, n + j, n + i); }
            return m;
        }

        static DMesh3 Turned(DMesh3 m, int k) => k == 0 ? m : k == 1 ? Map(m, p => new Vector3d(p.y, p.z, p.x)) : Map(m, p => new Vector3d(p.z, p.x, p.y));

        static readonly int[][] Directions = {
            new[] { 1, 0 }, new[] { 2, 1 }, new[] { 1, 1 }, new[] { 1, 2 }, new[] { 0, 1 }, new[] { -1, 2 }, new[] { -1, 1 }, new[] { -2, 1 },
            new[] { -1, 0 }, new[] { -2, -1 }, new[] { -1, -1 }, new[] { -1, -2 }, new[] { 0, -1 }, new[] { 1, -2 }, new[] { 1, -1 }, new[] { 2, -1 } };

        static Vector2d Along(int direction, double length) => new Vector2d(length * Directions[direction][0], length * Directions[direction][1]);

        // the z axis is an edge of a solid, lies in a face of it or runs through it
        static DMesh3[] Pencil(Random r, int n)
        {
            var solids = new List<DMesh3>();
            while (solids.Count < n) {
                int z0 = r.Next(0, 3), z1 = z0 + r.Next(1, 4), i = r.Next(16), j = (i + r.Next(1, 8)) % 16;
                DMesh3 m;
                switch (r.Next(5)) {
                    case 0: case 1: m = Prism(new[] { Vector2d.Zero, Along(i, r.Next(1, 3)), Along(j, r.Next(1, 3)) }, z0, z1); break;
                    case 2: m = Prism(new[] { Along(i, r.Next(1, 3)), Along(j, r.Next(1, 3)), Along(i, -r.Next(1, 3)) }, z0, z1); break;
                    case 3: m = BooleanFuzzShapes.Tet(new Vector3d(0, 0, z0), new Vector3d(0, 0, z1), new Vector3d(Directions[i][0], Directions[i][1], r.Next(4)), new Vector3d(Directions[j][0], Directions[j][1], r.Next(4))); break;
                    default: m = BooleanFuzzShapes.Box(-r.Next(1, 3), -r.Next(1, 3), z0, r.Next(1, 3), r.Next(1, 3), z1); break;
                }
                if (m != null) solids.Add(m);
            }
            return solids.ToArray();
        }

        static DMesh3[] Sizes(Random r, out string note)
        {
            int n = r.Next(2, 5), k = r.Next(3, 41);
            double s = 1.0 / (1L << k);
            var solids = new List<DMesh3> { Lattice(r, 3) };
            if (n > 2 && r.Next(2) == 0) solids.Add(Lattice(r, 3));
            int large = solids.Count;
            Vector3d Spot()
            {
                DMesh3 m = solids[r.Next(large)];
                Index3i t = m.GetTriangle(r.Next(m.TriangleCount));
                Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
                return Pick(r, a, (a + b) / 2, (a + b + 2 * c) / 4);
            }
            Vector3d at = Spot();
            while (solids.Count < n) {
                DMesh3 m = Lattice(r, 3);
                Vector3d centre = GridPoint(r, 3), scale = r.Next(3) == 0 ? Vector3d.One : new Vector3d(s, s, s);
                if (r.Next(4) == 0) at = Spot();
                if (r.Next(3) == 0) scale[r.Next(3)] = Pick(r, 1, s, s * 1024);
                Vector3d to = at;
                solids.Add(Map(m, p => (p - centre) * scale + to));
            }
            note = $"{n} solids, sizes 1 and 2^-{k}";
            return r.Next(3) == 0 ? Moved(r, solids) : solids.ToArray();
        }

        static DMesh3[] Sheared(Random r, IEnumerable<DMesh3> solids)
        {
            double a = r.Next(-1, 2), b = r.Next(-1, 2), c = Pick(r, 0, 0.5, -0.25);
            return solids.Select(m => Map(m, p => { double x = p.x + a * p.y; return new Vector3d(x, p.y + b * p.z, p.z + c * x); })).ToArray();
        }

        /// <summary> all solids turned by one random rotation, some of them moved to UTM coordinates </summary>
        public static DMesh3[] Moved(Random r, IEnumerable<DMesh3> solids)
        {
            var axis = new Vector3d(r.NextDouble() * 2 - 1, r.NextDouble() * 2 - 1, r.NextDouble() * 2 - 1);
            Matrix3d m = PortableMath.AxisAngleMatrixD(axis.Normalized, 360 * r.NextDouble());      // (the same scene on every platform)
            Vector3d shift = Pick(r, Vector3d.Zero, new Vector3d(0.1, -0.3, 0.7), new Vector3d(632117.25, 5712043.5, 113.75));
            return solids.Select(x => Map(x, p => m * p + shift)).ToArray();
        }

        /// <summary> the solid with every coordinate, one axis or one coordinate moved by up to reach units in the last place </summary>
        public static DMesh3 Nudged(Random r, DMesh3 mesh, int reach)
        {
            var m = new DMesh3(mesh);
            int mode = r.Next(3), one = r.Next(m.VertexCount), axis = r.Next(3), sign = 2 * r.Next(2) - 1;
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                for (int k = 0; k < 3; ++k) {
                    if (mode == 0) { if (r.Next(2) == 0) p[k] = BooleanFuzzShapes.Ulps(p[k], r.Next(-reach, reach + 1)); }
                    else if (k == axis && (mode == 1 || v == one)) p[k] = BooleanFuzzShapes.Ulps(p[k], sign * reach);
                }
                m.SetVertex(v, p);
            }
            return m;
        }
    }
}
