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
        readonly Func<int, List<Vector3d>> samplesOf;
        readonly Func<bool> cancelF;
        readonly List<int>[] inside;                   // per component, those whose boxes lie in its box (ascending)
        readonly int[][] votes;

        /// <summary> tests: how many container components fell back from the 1D z-scan to the AABB ray-crossing tree </summary>
        internal int TreeFallbacks { get; private set; }

        /// <param name="mesh"> the mesh </param>
        /// <param name="closed"> closed components of mesh </param>
        /// <param name="containers"> per component, the components whose boxes contain its box </param>
        /// <param name="samplesOf"> the points of a component; the same list for each call </param>
        /// <param name="cancelF"> optional cancellation check </param>
        public NestingVotes(DMesh3 mesh, List<int[]> closed, List<int>[] containers, Func<int, List<Vector3d>> samplesOf, Func<bool> cancelF = null)
        {
            this.mesh = mesh;
            this.closed = closed;
            this.samplesOf = samplesOf;
            this.cancelF = cancelF;
            inside = new List<int>[closed.Count];
            votes = new int[closed.Count][];
            for (int i = 0; i < closed.Count; ++i)
                foreach (int j in containers[i])
                    (inside[j] ?? (inside[j] = new List<int>())).Add(i);
        }

        /// <summary>
        /// The number of points of component i around which the winding number of component j is not 0. Unknown if a point lies on j, neighbouring
        /// triangles of j disagree in direction, a number is not finite, or the call is cancelled. The box of j must contain that of i.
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
            if (cancelF != null && cancelF())
                return all_unknown(result);
            var points = new List<(Vector3d p, int part)>();
            for (int n = 0; n < parts.Count; ++n)
                foreach (Vector3d p in samplesOf(parts[n])) {
                    if (is_finite(p))
                        points.Add((p, n));
                    else
                        result[n] = Unknown;
                }
            // by z, so that a triangle finds the points at its height by bisection
            points.Sort((a, b) => a.p.z != b.p.z ? a.p.z.CompareTo(b.p.z) : a.part.CompareTo(b.part));
            var z = new double[points.Count];
            for (int k = 0; k < z.Length; ++k)
                z[k] = points[k].p.z;

            int[] tris = closed[j];
            int blocks = (tris.Length + Block - 1) / Block;
            var windings = new int[blocks][];
            var touched = new bool[blocks][];
            int invalid = 0, hitCap = 0, cancelled = 0;
            gParallel.ForRange(blocks, (b) => {
                if (System.Threading.Volatile.Read(ref invalid) != 0 || System.Threading.Volatile.Read(ref cancelled) != 0)
                    return;
                int start = b * Block, end = Math.Min(tris.Length, start + Block);
                int[] winding = new int[z.Length];
                bool[] on = new bool[z.Length];
                long tests = (long)TestsPerTriangle * (end - start);
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                for (int t = start; t < end; ++t) {
                    if ((t & 63) == 0 && (System.Threading.Volatile.Read(ref invalid) != 0 || System.Threading.Volatile.Read(ref cancelled) != 0))
                        return;
                    if ((t & 63) == 0 && cancelF != null && cancelF()) {
                        System.Threading.Volatile.Write(ref cancelled, 1);
                        return;
                    }
                    if (agrees_with_neighbours(tris[t]) == false) {
                        System.Threading.Volatile.Write(ref invalid, 1);
                        return;                        // (its entry stays null)
                    }
                    mesh.GetTriVertices(tris[t], ref v0, ref v1, ref v2);
                    if (is_finite(v0) == false || is_finite(v1) == false || is_finite(v2) == false) {
                        System.Threading.Volatile.Write(ref invalid, 1);
                        return;                        // (the box of the part does not show every NaN)
                    }
                    double top = Math.Max(v0.z, Math.Max(v1.z, v2.z));
                    int k = first_at_least(z, Math.Min(v0.z, Math.Min(v1.z, v2.z)));
                    for (; k < z.Length && z[k] <= top; ++k) {
                        if (--tests < 0) {
                            System.Threading.Volatile.Write(ref hitCap, 1);
                            return;                    // (too many tests: switch to the AABB ray tree)
                        }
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
            if (invalid != 0 || cancelled != 0)
                return all_unknown(result);
            if (hitCap != 0)
                return count_via_tree(tris, points, result);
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

        struct RayVisitor : DMeshAABBTree3.ITreeVisitor
        {
            public DMesh3 Sub;
            public Vector3d P;
            public int Winding;
            public bool On;

            public bool NextBox(ref AxisAlignedBox3d box, int depth)
            {
                return box.Max.x >= P.x && P.y >= box.Min.y && P.y <= box.Max.y && P.z >= box.Min.z && P.z <= box.Max.z;
            }

            public void NextTriangle(int tb)
            {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                Sub.GetTriVertices(tb, ref a, ref b, ref c);
                if (P.y < a.y && P.y < b.y && P.y < c.y || P.y > a.y && P.y > b.y && P.y > c.y || P.x > a.x && P.x > b.x && P.x > c.x)
                    return;
                Winding += ShellNesting.RayCrossing(ref a, ref b, ref c, ref P);
                On |= ShellNesting.IsOnTriangle(ref a, ref b, ref c, ref P);
            }
        }

        // Exact +x ray-crossing count via an AABB tree of the container component when the 1D z-scan exceeds TestsPerTriangle.
        int[] count_via_tree(int[] tris, List<(Vector3d p, int part)> points, int[] result)
        {
            ++TreeFallbacks;
            // Re-check exact same preconditions as the 1D scan across all triangles (blocks that hit the test cap stopped early).
            var sub = DMesh3.WithoutNormals();
            var vmap = new Dictionary<int, int>(tris.Length);
            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
            for (int i = 0; i < tris.Length; ++i) {
                if ((i & 63) == 0 && cancelF != null && cancelF())
                    return all_unknown(result);
                int tid = tris[i];
                if (agrees_with_neighbours(tid) == false)
                    return all_unknown(result);
                mesh.GetTriVertices(tid, ref v0, ref v1, ref v2);
                if (is_finite(v0) == false || is_finite(v1) == false || is_finite(v2) == false)
                    return all_unknown(result);
                Index3i tv = mesh.GetTriangle(tid);
                if (!vmap.TryGetValue(tv.a, out int a)) vmap[tv.a] = a = sub.AppendVertex(v0);
                if (!vmap.TryGetValue(tv.b, out int b)) vmap[tv.b] = b = sub.AppendVertex(v1);
                if (!vmap.TryGetValue(tv.c, out int c)) vmap[tv.c] = c = sub.AppendVertex(v2);
                sub.AppendTriangle(a, b, c);
            }
            if (cancelF != null && cancelF())
                return all_unknown(result);
            var tree = new DMeshAABBTree3(sub, true);
            AxisAlignedBox3d bounds = tree.Bounds;
            if (is_finite(bounds.Min) == false || is_finite(bounds.Max) == false)
                return all_unknown(result);
            int m = points.Count;
            var sums = new int[m];
            var ons = new bool[m];
            int cancelled = 0;
            gParallel.ForRange(m, (k) => {
                if (System.Threading.Volatile.Read(ref cancelled) != 0)
                    return;
                if ((k & 31) == 0 && cancelF != null && cancelF()) {
                    System.Threading.Volatile.Write(ref cancelled, 1);
                    return;
                }
                var visitor = new RayVisitor { Sub = sub, P = points[k].p };
                tree.DoTraversal(ref visitor);
                sums[k] = visitor.Winding;
                ons[k] = visitor.On;
            });
            if (cancelled != 0)
                return all_unknown(result);
            for (int k = 0; k < m; ++k) {
                int n = points[k].part;
                if (ons[k])
                    result[n] = Unknown;
                else if (sums[k] != 0 && result[n] != Unknown)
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
