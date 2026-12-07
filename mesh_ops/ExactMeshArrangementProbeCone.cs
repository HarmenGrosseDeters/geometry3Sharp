// PROBE (never merged; issue #2311): the share of the self-join's box pairs that a normal-cone patch certificate could remove,
// with and without the contour condition, against lever P1 (pairs that share a corner). Floating point, measurement only.
using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace g3
{
    internal partial class ExactMeshArrangement
    {
        // the counters, summed over the meshes of the self-join (Interlocked)
        internal long ProbeBoxPairs, ProbeShared, ProbeSharedInPatch, ProbeNonShared, ProbeNonSharedInPatch, ProbeNonSharedInCone,
            ProbeOut, ProbeOutInPatch, ProbeOutInCone, ProbeTris, ProbeCertifiedTris, ProbeConeTris, ProbePatches, ProbeCertifiedPatches,
            ProbePatchMs, ProbeSelfJoinMs;
        // the self-join's pair loop timed again in the same process (warm): 0 as it is, 1 skips the pairs in one certified patch, 2 the pairs that share a
        // corner (P1, optimistic: as if they cost nothing), 3 both, 4 every pair (the traversal alone)
        internal long[] ProbeModeMs = new long[5];
        // the default path only: leaf pairs that E1 (same certified plane) already skips
        internal long ProbeDefE1;
        // the cone: every normal within this cosine of the seed's normal (about 70 degrees)
        internal static double ProbeConeCos = 0.35;
        // the largest patch grown (bounds the probe's time; the pairs across patch borders are lost to the certificate)
        internal static int ProbeMaxPatch = 16384;

        Vector3d probe_normal(int ti)
        {
            InputTriangle T = Triangles[ti];
            Vector3d n = (T.V1 - T.V0).Cross(T.V2 - T.V0);
            double l = n.Length;
            return l > 0 && double.IsNaN(l) == false && double.IsInfinity(l) == false ? n / l : Vector3d.Zero;
        }

        // per triangle of tris (by its index k in tris): the patch id of the certified partition (-1: no certified patch), and of
        // the cone-only partition
        void probe_patches(List<int> tris, out int[] certified, out int[] cone)
        {
            int n = tris.Count;
            var normals = new Vector3d[n];
            for (int k = 0; k < n; ++k)
                normals[k] = probe_normal(tris[k]);
            // edge -> triangles (by k); only edges of exactly two triangles connect
            var edgeA = new Dictionary<long, int>(3 * n, EdgeKeyComparer.Instance);
            var edgeB = new Dictionary<long, int>(3 * n, EdgeKeyComparer.Instance);
            var edgeN = new Dictionary<long, int>(3 * n, EdgeKeyComparer.Instance);
            for (int k = 0; k < n; ++k) {
                Index3i c = Triangles[tris[k]].Corners;
                for (int j = 0; j < 3; ++j) {
                    long e = EdgeKey(c[j], c[(j + 1) % 3]);
                    int cnt = edgeN.TryGetValue(e, out int x) ? x : 0;
                    if (cnt == 0) edgeA[e] = k; else if (cnt == 1) edgeB[e] = k;
                    edgeN[e] = cnt + 1;
                }
            }
            var nbr = new int[3 * n];
            for (int k = 0; k < n; ++k) {
                Index3i c = Triangles[tris[k]].Corners;
                for (int j = 0; j < 3; ++j) {
                    long e = EdgeKey(c[j], c[(j + 1) % 3]);
                    nbr[3 * k + j] = edgeN[e] != 2 ? -1 : (edgeA[e] == k ? edgeB[e] : edgeA[e]);
                }
            }
            cone = new int[n];
            certified = new int[n];
            for (int k = 0; k < n; ++k) { cone[k] = -1; certified[k] = -1; }
            var queue = new List<int>();
            int patch = 0;
            // the cone-only partition
            for (int s = 0; s < n; ++s) {
                if (cone[s] >= 0 || normals[s] == Vector3d.Zero)
                    continue;
                Vector3d axis = normals[s];
                queue.Clear(); queue.Add(s); cone[s] = patch;
                for (int q = 0; q < queue.Count; ++q)
                    for (int j = 0; j < 3; ++j) {
                        int o = nbr[3 * queue[q] + j];
                        if (o >= 0 && cone[o] < 0 && normals[o].Dot(axis) > ProbeConeCos) {
                            cone[o] = patch;
                            queue.Add(o);
                        }
                    }
                patch++;
                if (queue.Count >= 2)
                    ProbeConeTrisAdd(queue.Count);
            }
            // the certified partition: the same growth; a patch that fails the disk or contour test is split (its BFS prefix of half
            // the size is tried, the rest goes back to the seeds)
            var state = new int[n];       // 0 free, 1 taken
            int cpatch = 0;
            for (int s = 0; s < n; ++s) {
                if (state[s] != 0 || normals[s] == Vector3d.Zero)
                    continue;
                Vector3d axis = normals[s];
                queue.Clear(); queue.Add(s); state[s] = 2;
                for (int q = 0; q < queue.Count; ++q)
                    for (int j = 0; j < 3; ++j) {
                        int o = nbr[3 * queue[q] + j];
                        if (o >= 0 && state[o] == 0 && queue.Count < ProbeMaxPatch && normals[o].Dot(axis) > ProbeConeCos) {
                            state[o] = 2;
                            queue.Add(o);
                        }
                    }
                int size = queue.Count;
                bool ok = false;
                while (size >= 2) {
                    ProbePatches++;
                    if (probe_certify(tris, queue, size, axis)) { ok = true; break; }
                    size /= 2;
                }
                if (ok) {
                    for (int i = 0; i < size; ++i) { certified[queue[i]] = cpatch; state[queue[i]] = 1; }
                    ProbeCertifiedPatches++;
                    ProbeCertifiedTris += size;
                    cpatch++;
                } else {
                    size = 1;
                    state[queue[0]] = 1;
                }
                for (int i = size; i < queue.Count; ++i)
                    state[queue[i]] = 0;
            }
        }

        void ProbeConeTrisAdd(int c) { ProbeConeTris += c; }

        // the first size triangles of the BFS order: a disk (V - E + F = 1, one boundary loop, every edge in one or two of them),
        // and the boundary loop projected along axis a simple polygon (floating point: no two non-adjacent segments meet)
        bool probe_certify(List<int> tris, List<int> order, int size, Vector3d axis)
        {
            var edges = new Dictionary<long, int>(3 * size, EdgeKeyComparer.Instance);
            var directed = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            var verts = new HashSet<int>();
            for (int i = 0; i < size; ++i) {
                Index3i c = Triangles[tris[order[i]]].Corners;
                for (int j = 0; j < 3; ++j) {
                    verts.Add(c[j]);
                    long e = EdgeKey(c[j], c[(j + 1) % 3]);
                    edges[e] = edges.TryGetValue(e, out int cnt) ? cnt + 1 : 1;
                }
            }
            int boundary = 0;
            foreach (var kv in edges) {
                if (kv.Value > 2)
                    return false;
                if (kv.Value == 1)
                    boundary++;
            }
            if (verts.Count - edges.Count + size != 1)
                return false;
            // the boundary loop, directed as its triangles wind it
            var next = new Dictionary<int, int>();
            for (int i = 0; i < size; ++i) {
                Index3i c = Triangles[tris[order[i]]].Corners;
                for (int j = 0; j < 3; ++j) {
                    int a = c[j], b = c[(j + 1) % 3];
                    if (edges[EdgeKey(a, b)] == 1) {
                        if (next.ContainsKey(a))
                            return false;
                        next[a] = b;
                    }
                }
            }
            if (next.Count != boundary)
                return false;
            var loop = new List<int>(boundary);
            int start = -1;
            foreach (int v in next.Keys) { start = v; break; }
            int cur = start;
            do {
                loop.Add(cur);
                if (next.TryGetValue(cur, out int nx) == false)
                    return false;
                cur = nx;
            } while (cur != start && loop.Count <= boundary);
            if (loop.Count != boundary)
                return false;
            // the projection: two axes orthogonal to axis
            Vector3d u = Math.Abs(axis.x) < 0.9 ? Vector3d.AxisX : Vector3d.AxisY;
            u = (u - axis * axis.Dot(u)).Normalized;
            Vector3d w = axis.Cross(u);
            int m = loop.Count;
            var px = new double[m];
            var py = new double[m];
            double xmin = double.MaxValue, xmax = double.MinValue, ymin = double.MaxValue, ymax = double.MinValue;
            for (int i = 0; i < m; ++i) {
                Vector3d p = inputCoords[loop[i]];
                px[i] = p.Dot(u); py[i] = p.Dot(w);
                xmin = Math.Min(xmin, px[i]); xmax = Math.Max(xmax, px[i]); ymin = Math.Min(ymin, py[i]); ymax = Math.Max(ymax, py[i]);
            }
            // every triangle projects with a positive orientation (a normal in the cone does; checked for the slivers)
            for (int i = 0; i < size; ++i) {
                InputTriangle T = Triangles[tris[order[i]]];
                if ((T.V1 - T.V0).Cross(T.V2 - T.V0).Dot(axis) <= 0)
                    return false;
            }
            // segments into a uniform grid of about m cells; test pairs that share a cell
            int g = Math.Max(1, (int)Math.Sqrt(m));
            double sx = (xmax - xmin) / g, sy = (ymax - ymin) / g;
            if (!(sx > 0) || !(sy > 0))
                return false;
            var cells = new Dictionary<int, List<int>>();
            for (int i = 0; i < m; ++i) {
                int j = (i + 1) % m;
                int x0 = cell(Math.Min(px[i], px[j]), xmin, sx, g), x1 = cell(Math.Max(px[i], px[j]), xmin, sx, g);
                int y0 = cell(Math.Min(py[i], py[j]), ymin, sy, g), y1 = cell(Math.Max(py[i], py[j]), ymin, sy, g);
                for (int cx = x0; cx <= x1; ++cx)
                    for (int cy = y0; cy <= y1; ++cy) {
                        int key = cx * (g + 1) + cy;
                        if (cells.TryGetValue(key, out List<int> list) == false)
                            cells[key] = list = new List<int>();
                        foreach (int k in list) {
                            if (k == i || (k + 1) % m == i || (i + 1) % m == k)
                                continue;
                            if (segments_meet(px[i], py[i], px[j], py[j], px[k], py[k], px[(k + 1) % m], py[(k + 1) % m]))
                                return false;
                        }
                        list.Add(i);
                    }
            }
            return true;
        }

        static int cell(double v, double lo, double s, int g) { return Math.Max(0, Math.Min(g, (int)((v - lo) / s))); }

        static bool segments_meet(double ax, double ay, double bx, double by, double cx, double cy, double dx, double dy)
        {
            double d1 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax), d2 = (bx - ax) * (dy - ay) - (by - ay) * (dx - ax);
            double d3 = (dx - cx) * (ay - cy) - (dy - cy) * (ax - cx), d4 = (dx - cx) * (by - cy) - (dy - cy) * (bx - cx);
            if (d1 == 0 && d2 == 0) {
                // collinear: they meet only if their extents overlap (a touch counts: conservative)
                return Math.Max(Math.Min(ax, bx), Math.Min(cx, dx)) <= Math.Min(Math.Max(ax, bx), Math.Max(cx, dx))
                    && Math.Max(Math.Min(ay, by), Math.Min(cy, dy)) <= Math.Min(Math.Max(ay, by), Math.Max(cy, dy));
            }
            // (a touch counts as a meeting: conservative for a certificate)
            return d1 * d2 <= 0 && d3 * d4 <= 0;
        }
    }
}
