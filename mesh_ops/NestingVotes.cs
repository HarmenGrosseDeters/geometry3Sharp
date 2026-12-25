using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// How many of a few points per component lie inside another closed component. One pass over the triangles of that component counts, for all points at
    /// once, the signed crossings of the ray from each point in +x: exact, and without a tree, whose construction for a large body costs far more than the
    /// few questions asked of it. (A component without open edges whose triangles disagree in direction has no whole winding number: the crossings would
    /// depend on the direction of the ray. It gets no count.)
    /// </summary>
    internal sealed class NestingVotes
    {
        /// <summary> no count: ask the winding number </summary>
        public const int Unknown = -1;

        const int Block = 16384;
        const int TestsPerTriangle = 64;     // (beyond it, for many points and triangles that are long in z, a tree is faster)

        readonly DMesh3 mesh;
        readonly List<int[]> closed;
        readonly List<AxisAlignedBox3d> boxes;
        readonly Func<int, List<Vector3d>> samplesOf;
        readonly List<int>[] inside;                   // per component, those whose boxes lie in its box (ascending)
        readonly int[][] votes;

        /// <param name="containers"> per component, the components whose boxes contain its box </param>
        /// <param name="samplesOf"> the points of a component; the same list for each call </param>
        public NestingVotes(DMesh3 mesh, List<int[]> closed, List<AxisAlignedBox3d> boxes, List<int>[] containers, Func<int, List<Vector3d>> samplesOf)
        {
            this.mesh = mesh;
            this.closed = closed;
            this.boxes = boxes;
            this.samplesOf = samplesOf;
            inside = new List<int>[closed.Count];
            votes = new int[closed.Count][];
            for (int i = 0; i < closed.Count; ++i)
                foreach (int j in containers[i])
                    (inside[j] ?? (inside[j] = new List<int>())).Add(i);
        }

        /// <summary>
        /// The number of points of component i around which the winding number of component j is not 0. Unknown if a point lies on j, neighbouring
        /// triangles of j disagree in direction, a number is not finite or a tree is the faster way. The box of j must contain that of i.
        /// </summary>
        public int Of(int i, int j)
        {
            if (votes[j] == null)
                votes[j] = count(j);
            return votes[j][inside[j].BinarySearch(i)];
        }

        int[] count(int j)
        {
            List<int> parts = inside[j];
            var result = new int[parts.Count];
            var points = new List<(Vector3d p, int part)>();
            for (int n = 0; n < parts.Count; ++n)
                foreach (Vector3d p in samplesOf(parts[n])) {
                    if (is_finite(p))
                        points.Add((p, n));
                    else
                        result[n] = Unknown;
                }
            if (is_finite(boxes[j].Min) == false || is_finite(boxes[j].Max) == false)
                return all_unknown(result);
            // by z, so that a triangle finds the points at its height by bisection
            points.Sort((a, b) => a.p.z != b.p.z ? a.p.z.CompareTo(b.p.z) : a.part.CompareTo(b.part));
            var z = new double[points.Count];
            for (int k = 0; k < z.Length; ++k)
                z[k] = points[k].p.z;

            int[] tris = closed[j];
            int blocks = (tris.Length + Block - 1) / Block;
            var windings = new int[blocks][];
            var touched = new bool[blocks][];
            gParallel.ForRange(blocks, (b) => {
                int start = b * Block, end = Math.Min(tris.Length, start + Block);
                int[] winding = new int[z.Length];
                bool[] on = new bool[z.Length];
                long tests = (long)TestsPerTriangle * (end - start);
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                for (int t = start; t < end; ++t) {
                    if (agrees_with_neighbours(tris[t]) == false)
                        return;                        // (its entry stays null)
                    mesh.GetTriVertices(tris[t], ref v0, ref v1, ref v2);
                    double top = Math.Max(v0.z, Math.Max(v1.z, v2.z));
                    int k = first_at_least(z, Math.Min(v0.z, Math.Min(v1.z, v2.z)));
                    for (; k < z.Length && z[k] <= top; ++k) {
                        if (--tests < 0)
                            return;                    // (too many tests)
                        Vector3d p = points[k].p;
                        if (p.y < v0.y && p.y < v1.y && p.y < v2.y || p.y > v0.y && p.y > v1.y && p.y > v2.y || p.x > v0.x && p.x > v1.x && p.x > v2.x)
                            continue;
                        winding[k] += ShellNesting.RayCrossing(ref v0, ref v1, ref v2, ref p);
                        on[k] |= ShellNesting.IsOnTriangle(ref v0, ref v1, ref v2, ref p);
                    }
                }
                touched[b] = on;
                windings[b] = winding;
            });
            foreach (int[] w in windings)
                if (w == null)
                    return all_unknown(result);
            for (int k = 0; k < z.Length; ++k) {
                int sum = 0;
                bool on = false;
                for (int b = 0; b < blocks; ++b) {
                    sum += windings[b][k];
                    on |= touched[b][k];
                }
                int n = points[k].part;
                if (on)
                    result[n] = Unknown;
                else if (sum != 0 && result[n] != Unknown)
                    result[n]++;
            }
            return result;
        }

        // (asked once per pair of triangles, at the one with the smaller id)
        bool agrees_with_neighbours(int tid)
        {
            Index3i near = mesh.GetTriNeighbourTris(tid);
            if (near.a <= tid && near.b <= tid && near.c <= tid)
                return true;
            Index3i tv = mesh.GetTriangle(tid);
            for (int k = 0; k < 3; ++k) {
                if (near[k] <= tid)
                    continue;
                int u = tv[k], v = tv[(k + 1) % 3];
                Index3i nv = mesh.GetTriangle(near[k]);
                if (nv.a == u && nv.b == v || nv.b == u && nv.c == v || nv.c == u && nv.a == v)
                    return false;
            }
            return true;
        }

        static int[] all_unknown(int[] result)
        {
            for (int n = 0; n < result.Length; ++n)
                result[n] = Unknown;
            return result;
        }

        static int first_at_least(double[] sorted, double value)
        {
            int lo = 0, hi = sorted.Length;
            while (lo < hi) {
                int mid = (lo + hi) / 2;
                if (sorted[mid] < value) lo = mid + 1; else hi = mid;
            }
            return lo;
        }

        static bool is_finite(Vector3d v)
        {
            return Math.Abs(v.x) <= double.MaxValue && Math.Abs(v.y) <= double.MaxValue && Math.Abs(v.z) <= double.MaxValue;
        }
    }
}
