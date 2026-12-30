using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// The chambers between walls that meet in edges of any number of triangles (#3729): each wall is a surface with two sides, and two sides that face each other across an edge
    /// belong to the same chamber. A closed chamber has a positive volume; the space around has a negative one or none. An open edge joins the two sides of its wall, so
    /// a chamber with an opening is a part of the space around. Used by DoubledParts, which knows no direction of the walls: both sides of them are in the file.
    /// </summary>
    internal sealed class DoubledPartChambers
    {
        /// <summary> a triangle at an edge a-b: its wall, its third corner (or a point that shows where the wall goes from the edge), and whether the front of the wall sees it run from a to b </summary>
        public struct Wall { public int Patch; public Vector3d Third; public bool Along; }

        // side 2 * k is the front of wall k, 2 * k + 1 its back
        readonly int[] root;
        readonly double[] volume, area;
        int[] chamber;
        int count;

        public DoubledPartChambers(int walls)
        {
            root = new int[2 * walls];
            for (int i = 0; i < root.Length; ++i)
                root[i] = i;
            volume = new double[walls];
            area = new double[walls];
        }

        /// <summary> the volume that the front of a wall sees as its outside (the wall as it is oriented, over a point that is the same for all of them), and its area </summary>
        public void Add(int wall, double volumeBehind, double wallArea)
        {
            volume[wall] = volumeBehind;
            area[wall] = wallArea;
        }

        /// <summary> the walls around the edge a-b; false if two of them leave it in the same direction, or one has its third corner on the line of the edge, so that their order is not clear </summary>
        public bool Join(Vector3d a, Vector3d b, List<Wall> around)
        {
            if (around.Count == 1) {
                Join(2 * around[0].Patch, 2 * around[0].Patch + 1);
                return true;
            }
            int[] order = Around(a, b, around);
            if (order == null)
                return false;
            for (int i = 0; i < order.Length; ++i) {
                Wall p = around[order[i]], q = around[order[(i + 1) % order.Length]];
                // (turning around the axis from p one meets its front if the front sees it run along the axis, and the other side of q)
                Join(2 * p.Patch + (p.Along ? 0 : 1), 2 * q.Patch + (q.Along ? 1 : 0));
            }
            return true;
        }
        /// <summary> the walls around the edge a-b in the order in which one meets them turning around the axis from a to b, or null (see Join) </summary>
        public static int[] Around(Vector3d a, Vector3d b, List<Wall> around)
        {
            Vector3d axis = MeshAnalysisNormals.Unit(b - a), x = Across(around[0].Third - a, axis), y = axis.Cross(x);
            foreach (Wall w in around)
                if (OffLine(w.Third, a, b, OnTheLine) == false)
                    return null;
            var angle = new double[around.Count];
            var order = new int[around.Count];
            for (int i = 0; i < around.Count; ++i) {
                Vector3d d = Across(around[i].Third - a, axis);
                double u = d.Dot(x), v = d.Dot(y), t = u / (Math.Abs(u) + Math.Abs(v));
                // (grows with the angle, from 0 to 4; no function of the platform's math library)
                angle[i] = i == 0 ? 0 : v >= 0 ? 1 - t : 3 + t;
                if (MathUtil.IsFinite(angle[i]) == false)
                    return null;
                order[i] = i;
            }
            Array.Sort(angle, order);
            for (int i = 0; i < order.Length; ++i) {
                double next = i + 1 < order.Length ? angle[i + 1] : 4;
                if (!(next - angle[i] > SameDirection))
                    return null;
            }
            return order;
        }

        /// <summary> a wall without area (its triangles lie on edges) that lies in the chamber which wall w sees when one turns on from it: it separates nothing </summary>
        public void Attach(int wall, Wall w)
        {
            Join(2 * wall, 2 * wall + 1);
            Join(2 * wall, 2 * w.Patch + (w.Along ? 0 : 1));
        }

        const double SameDirection = 1e-7;

        const double OnTheLine = 1e-12;

        /// <summary> is p farther from the line a-b than this share of the longer of a-b and a-p, and than the rounding of the coordinates? Else its direction from the line says nothing </summary>
        public static bool OffLine(Vector3d p, Vector3d a, Vector3d b, double share)
        {
            const double Rounding = 2e-15;
            Vector3d e = b - a, d = p - a;
            double longest = Math.Max(e.Length, d.Length), at = Math.Max(a.MaxAbs, Math.Max(b.MaxAbs, p.MaxAbs));
            return MeshAnalysisNormals.Unit(e).Cross(d).Length > share * longest + Rounding * at;
        }

        static Vector3d Across(Vector3d d, Vector3d axis) { return MeshAnalysisNormals.Unit(d - d.Dot(axis) * axis); }

        int Root(int i)
        {
            while (root[i] != i)
                i = root[i] = root[root[i]];
            return i;
        }

        void Join(int i, int j) { root[Root(i)] = Root(j); }

        void Finish()
        {
            if (chamber != null)
                return;
            chamber = new int[root.Length];
            var number = new Dictionary<int, int>();
            for (int i = 0; i < root.Length; ++i) {
                if (number.TryGetValue(Root(i), out int c) == false)
                    number[Root(i)] = c = count++;
                chamber[i] = c;
            }
            Volume = new double[count];
            Area = new double[count];
            InFront = new int[volume.Length];
            Behind = new int[volume.Length];
            for (int k = 0; k < volume.Length; ++k) {
                InFront[k] = chamber[2 * k];
                Behind[k] = chamber[2 * k + 1];
                if (InFront[k] == Behind[k])
                    continue;
                Volume[Behind[k]] += volume[k];
                Volume[InFront[k]] -= volume[k];
                Area[Behind[k]] += area[k];
                Area[InFront[k]] += area[k];
            }
        }

        /// <summary> after all edges are joined and all walls added: the number of chambers, the space around included </summary>
        public int Count { get { Finish(); return count; } }
        /// <summary> per chamber: what it holds, and the area of the walls around it </summary>
        public double[] Volume { get; private set; }
        public double[] Area { get; private set; }
        /// <summary> per wall: the chamber in front of it and the one behind it </summary>
        public int[] InFront { get; private set; }
        public int[] Behind { get; private set; }

        /// <summary> is chamber c closed, with more in it than the share flat of its area^1.5? </summary>
        public bool IsSolid(int c, double flat) { return Volume[c] > flat * Area[c] * Math.Sqrt(Area[c]); }
    }
}
