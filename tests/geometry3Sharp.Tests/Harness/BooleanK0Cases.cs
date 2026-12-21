using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// K0 differential harness, cases (root-cause plan class K0: a near-degenerate configuration meets a skip or a threshold; #3165, #3166).
    /// Operand A is 1-3 boxes that touch each other by a face, an edge or a corner and are joined UNWELDED (separate vertices at equal
    /// positions, as the hand-built and leaf meshes of the real-data defects are); operand B is one box that is coplanar with A's faces in
    /// part and crosses its edges. Every box face is a grid of the box's split lines with a random diagonal per cell, optionally one
    /// face as a centre fan. All coordinates are multiples of 1/2 in [0, 4], so the expected volume of every operation is known exactly
    /// from a cell count (an oracle that does not run the library).
    /// </summary>
    public sealed class BooleanK0Case
    {
        public int Seed;
        public DMesh3 A, B;
        public List<double[]> BoxesA = new List<double[]>();
        public List<List<double>[]> LinesA = new List<List<double>[]>();   // x0,y0,z0,x1,y1,z1
        public double[] BoxB;
        /// <summary> A has an extra prism part that may overlap the boxes: no volume oracle then, only success and cleanliness </summary>
        public bool HasPrism;
        public override string ToString() => "k0#" + Seed;

        /// <summary> the exact volume of the operation (0 union, 1 intersection, 2 difference A - B), by counting half-unit cells </summary>
        public double ExpectedVolume(int op)
        {
            double v = 0;
            for (int i = 0; i < 8; i++) for (int j = 0; j < 8; j++) for (int k = 0; k < 8; k++) {
                var c = new Vector3d(i * 0.5 + 0.25, j * 0.5 + 0.25, k * 0.5 + 0.25);
                bool a = BoxesA.Any(b => In(b, c)), bb = In(BoxB, c);
                bool inside = op == 0 ? (a || bb) : op == 1 ? (a && bb) : (a && !bb);
                if (inside) v += 0.125;
            }
            return v;
        }
        bool Inside(int op, int i, int j, int k)
        {
            if (i < 0 || j < 0 || k < 0 || i > 7 || j > 7 || k > 7) return false;
            var c = new Vector3d(i * 0.5 + 0.25, j * 0.5 + 0.25, k * 0.5 + 0.25);
            bool a = BoxesA.Any(b => In(b, c)), bb = In(BoxB, c);
            return op == 0 ? (a || bb) : op == 1 ? (a && bb) : (a && !bb);
        }

        /// <summary>
        /// True when the expected solid touches itself along an edge or at a corner only (at some lattice vertex the occupied cells of the 2x2x2 block
        /// or the empty ones are not face-connected): the exact result is then legitimately not a manifold, and the cleanliness check is not applied.
        /// </summary>
        public bool ExpectedNonManifold(int op)
        {
            for (int i = 0; i <= 8; i++) for (int j = 0; j <= 8; j++) for (int k = 0; k <= 8; k++) {
                var occ = new bool[8]; int n = 0;
                for (int m = 0; m < 8; m++) { occ[m] = Inside(op, i - 1 + (m & 1), j - 1 + ((m >> 1) & 1), k - 1 + ((m >> 2) & 1)); if (occ[m]) n++; }
                if (n == 0 || n == 8) continue;
                // the occupied cells, and the empty ones, must each be face-connected within the block (a pinch of either is a non-manifold vertex or edge)
                if (!Connected(occ, true) || !Connected(occ, false)) return true;
            }
            return false;
        }

        static bool Connected(bool[] occ, bool value)
        {
            int total = 0, first = -1;
            for (int m = 0; m < 8; m++) if (occ[m] == value) { total++; if (first < 0) first = m; }
            if (total <= 1) return true;
            int seen = 1 << first, reached = 1;
            var stack = new Stack<int>(); stack.Push(first);
            while (stack.Count > 0) {
                int m = stack.Pop();
                for (int bit = 0; bit < 3; bit++) { int o = m ^ (1 << bit); if (occ[o] == value && (seen & (1 << o)) == 0) { seen |= 1 << o; reached++; stack.Push(o); } }
            }
            return reached == total;
        }

        static bool In(double[] b, Vector3d c) => c.x > b[0] && c.x < b[3] && c.y > b[1] && c.y < b[4] && c.z > b[2] && c.z < b[5];
    }

    public static class BooleanK0Cases
    {
        public static BooleanK0Case Make(int seed)
        {
            var r = new Random(unchecked(seed * 104729 + 17));
            var c = new BooleanK0Case { Seed = seed };
            int count = r.Next(1, 4);
            double[] prev = null;
            var parts = new List<DMesh3>();
            for (int n = 0; n < count; n++) {
                double[] box = null;
                for (int attempt = 0; attempt < 50 && box == null; attempt++) {
                    double[] cand = n == 0 || prev == null ? RandomBox(r) : TouchingBox(r, c.BoxesA[r.Next(c.BoxesA.Count)]);
                    if (cand != null && c.BoxesA.All(o => !Overlap(o, cand))) box = cand;
                }
                if (box == null) break;
                c.BoxesA.Add(box); prev = box;
                parts.Add(Subdivided(r, box, out var ln)); c.LinesA.Add(ln);
            }
            if (c.BoxesA.Count > 0 && r.Next(2) == 0) { { int bi = r.Next(c.BoxesA.Count); parts.Add(Prism(r, c.BoxesA[bi], c.LinesA[bi])); } c.HasPrism = true; }
            c.A = BooleanFuzzShapes.Join(parts.ToArray());
            c.BoxB = RandomBox(r);
            c.B = Subdivided(r, c.BoxB, out _);
            return c;
        }

        /// <summary>
        /// a triangular prism (a closed solid, random diagonal per side quad) whose extruded vertex lies on the box's boundary in one lattice
        /// position, as the wedge of #3165 touches the top face of its box along a split line
        /// </summary>
        static DMesh3 Prism(Random r, double[] box, List<double>[] lines)
        {
            // the extruded vertex lies on a face of the box, on one of the face's split lines (or its border), and the prism spans the box along the axis
            // or between two of its split lines: the box's face edges and the prism's edge then coincide in position (and, joined unwelded, in point id)
            int a = r.Next(3), n = (a + 1 + r.Next(2)) % 3, w = 3 - a - n;
            int i0 = r.Next(lines[a].Count), i1 = r.Next(lines[a].Count);
            if (i0 == i1) { i0 = 0; i1 = lines[a].Count - 1; }
            double l = lines[a][Math.Min(i0, i1)], h = lines[a][Math.Max(i0, i1)];
            double pn = r.Next(2) == 0 ? box[n] : box[n + 3], pw = lines[w][r.Next(lines[w].Count)];
            int u = (a + 1) % 3, v = (a + 2) % 3;
            double pu = n == u ? pn : pw, pv = n == u ? pw : pn;
            var cs = new[] { new[] { pu, pv }, new[] { r.Next(0, 9) / 2.0, r.Next(0, 9) / 2.0 }, new[] { r.Next(0, 9) / 2.0, r.Next(0, 9) / 2.0 } };
            double area2 = (cs[1][0] - cs[0][0]) * (cs[2][1] - cs[0][1]) - (cs[1][1] - cs[0][1]) * (cs[2][0] - cs[0][0]);
            if (area2 == 0) cs[2] = new[] { cs[0][0] + 0.5, cs[0][1] + 1.5 };
            area2 = (cs[1][0] - cs[0][0]) * (cs[2][1] - cs[0][1]) - (cs[1][1] - cs[0][1]) * (cs[2][0] - cs[0][0]);
            if (area2 == 0) cs[1] = new[] { cs[0][0] + 1.0, cs[0][1] + 0.5 };
            if (area2 < 0) { var t = cs[1]; cs[1] = cs[2]; cs[2] = t; }       // counterclockwise in (u, v): the normal is +axis
            var m = new DMesh3();
            var lo = new int[3]; var hi = new int[3];
            for (int i = 0; i < 3; i++) {
                var p = new double[3]; p[a] = l; p[u] = cs[i][0]; p[v] = cs[i][1]; lo[i] = m.AppendVertex(new Vector3d(p[0], p[1], p[2]));
                p[a] = h; hi[i] = m.AppendVertex(new Vector3d(p[0], p[1], p[2]));
            }
            m.AppendTriangle(lo[0], lo[2], lo[1]);                           // the low cap faces -axis
            m.AppendTriangle(hi[0], hi[1], hi[2]);
            for (int i = 0; i < 3; i++) {
                int j = (i + 1) % 3;
                if (r.Next(2) == 0) { m.AppendTriangle(lo[i], lo[j], hi[j]); m.AppendTriangle(lo[i], hi[j], hi[i]); }
                else { m.AppendTriangle(lo[i], lo[j], hi[i]); m.AppendTriangle(lo[j], hi[j], hi[i]); }
            }
            return m;
        }

        static double[] RandomBox(Random r)
        {
            var lo = new int[3]; var hi = new int[3];
            for (int a = 0; a < 3; a++) { lo[a] = r.Next(0, 7); hi[a] = lo[a] + r.Next(1, 4); if (hi[a] > 8) hi[a] = 8; if (hi[a] <= lo[a]) lo[a] = hi[a] - 1; }
            return new[] { lo[0] / 2.0, lo[1] / 2.0, lo[2] / 2.0, hi[0] / 2.0, hi[1] / 2.0, hi[2] / 2.0 };
        }

        /// <summary> a box that touches o on one axis by a face (and so on the other two by a face, an edge, a corner or not at all) </summary>
        static double[] TouchingBox(Random r, double[] o)
        {
            double[] b = RandomBox(r);
            int axis = r.Next(3), side = r.Next(2);
            double w = b[axis + 3] - b[axis];
            if (side == 0) { b[axis] = o[axis + 3]; b[axis + 3] = b[axis] + w; } else { b[axis + 3] = o[axis]; b[axis] = b[axis + 3] - w; }
            if (b[axis] < 0 || b[axis + 3] > 4) return null;
            return b;
        }

        static bool Overlap(double[] a, double[] b)
        {
            for (int k = 0; k < 3; k++) if (a[k + 3] <= b[k] || b[k + 3] <= a[k]) return false;
            return true;
        }

        /// <summary> the box with the faces cut by random subsets of the half-unit lines inside its range and a random diagonal per cell (or one centre fan) </summary>
        static DMesh3 Subdivided(Random r, double[] box, out List<double>[] lines)
        {
            lines = new List<double>[3];
            for (int a = 0; a < 3; a++) {
                lines[a] = new List<double> { box[a] };
                for (double x = box[a] + 0.5; x < box[a + 3] - 1e-12; x += 0.5) if (r.Next(3) == 0) lines[a].Add(x);
                lines[a].Add(box[a + 3]);
            }
            var ln = lines;
            var m = new DMesh3();
            var ids = new Dictionary<(int, int, int), int>();
            int V(int i, int j, int k)
            {
                if (!ids.TryGetValue((i, j, k), out int id)) { id = m.AppendVertex(new Vector3d(ln[0][i], ln[1][j], ln[2][k])); ids[(i, j, k)] = id; }
                return id;
            }
            int fanFace = r.Next(4) == 0 ? r.Next(6) : -1;
            for (int a = 0; a < 3; a++)
                for (int side = 0; side < 2; side++) {
                    int u = (a + 1) % 3, v = (a + 2) % 3, fixedIdx = side == 0 ? 0 : ln[a].Count - 1;
                    int nu = ln[u].Count - 1, nv = ln[v].Count - 1;
                    for (int i = 0; i < nu; i++) for (int j = 0; j < nv; j++) {
                        int[] q = new int[4];
                        int[][] uv = { new[] { i, j }, new[] { i + 1, j }, new[] { i + 1, j + 1 }, new[] { i, j + 1 } };
                        for (int t = 0; t < 4; t++) { var idx = new int[3]; idx[a] = fixedIdx; idx[u] = uv[t][0]; idx[v] = uv[t][1]; q[t] = V(idx[0], idx[1], idx[2]); }
                        if (side == 0) { Array.Reverse(q); }
                        if (fanFace == a * 2 + side) {
                            var p = new Vector3d(); for (int t = 0; t < 4; t++) p += m.GetVertex(q[t]) * 0.25;
                            int cc = m.AppendVertex(p);
                            for (int t = 0; t < 4; t++) m.AppendTriangle(cc, q[t], q[(t + 1) % 4]);
                        } else if (r.Next(2) == 0) { m.AppendTriangle(q[0], q[1], q[2]); m.AppendTriangle(q[0], q[2], q[3]); }
                        else { m.AppendTriangle(q[0], q[1], q[3]); m.AppendTriangle(q[1], q[2], q[3]); }
                    }
                }
            return m;
        }
    }
}
