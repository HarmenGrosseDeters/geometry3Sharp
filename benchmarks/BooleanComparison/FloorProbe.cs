// Floor model probe (#2751, pre-registration comment 7892798319). Tool-only probe, never merged: it measures, per case, the
// unavoidable work of an exact boolean under the contract "both inputs certified clean" (no self-join), one term per phase, each the
// median of 5 single-threaded repetitions on the case's own data. Read only: the boolean's result is not changed.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;

static class FloorProbe
{
    const int Reps = 5;
    const int Leaf = 4;
    static bool canaryDone;

    // a float LBVH: leaf buckets of 4 triangles in Morton order, levels of boxes merged pairwise
    sealed class Lbvh
    {
        public int[] Order;              // triangle ids in Morton order
        public List<float[]> Levels;     // Levels[0]: leaf bucket boxes; each level halves; 6 floats per box
        public int Count;
        public float[] BoxByPos;         // triangle boxes in the order of the ids the tree was built from
    }

    static float[] tri_boxes(double[] pos, int[] tris, int[] ids)
    {
        var b = new float[6 * ids.Length];
        for (int k = 0; k < ids.Length; ++k) {
            int t = ids[k];
            for (int c = 0; c < 3; ++c) {
                double lo = double.MaxValue, hi = double.MinValue;
                for (int j = 0; j < 3; ++j) {
                    double x = pos[3 * tris[3 * t + j] + c];
                    if (x < lo) lo = x;
                    if (x > hi) hi = x;
                }
                // round outward so that the float box contains the double box
                float flo = (float)lo, fhi = (float)hi;
                if (flo > lo) flo = MathF.BitDecrement(flo);
                if (fhi < hi) fhi = MathF.BitIncrement(fhi);
                b[6 * k + c] = flo; b[6 * k + 3 + c] = fhi;
            }
        }
        return b;
    }

    static uint spread(uint x)
    {
        x &= 0x3ff;
        x = (x | (x << 16)) & 0x030000FF;
        x = (x | (x << 8)) & 0x0300F00F;
        x = (x | (x << 4)) & 0x030C30C3;
        x = (x | (x << 2)) & 0x09249249;
        return x;
    }

    static Lbvh build(double[] pos, int[] tris, int[] ids)
    {
        int n = ids.Length;
        var tree = new Lbvh { Count = n, Levels = new List<float[]>() };
        if (n == 0) { tree.Order = new int[0]; return tree; }
        float[] box = tri_boxes(pos, tris, ids);
        float[] lo = { float.MaxValue, float.MaxValue, float.MaxValue }, hi = { float.MinValue, float.MinValue, float.MinValue };
        for (int k = 0; k < n; ++k)
            for (int c = 0; c < 3; ++c) {
                lo[c] = Math.Min(lo[c], box[6 * k + c]); hi[c] = Math.Max(hi[c], box[6 * k + 3 + c]);
            }
        // Morton key in the high 32 bits, the position in the low 32 bits; LSD radix sort on the 30 key bits (3 passes of 10 bits)
        var kv = new ulong[n];
        for (int k = 0; k < n; ++k) {
            uint code = 0;
            for (int c = 0; c < 3; ++c) {
                float ext = hi[c] - lo[c];
                float m = 0.5f * (box[6 * k + c] + box[6 * k + 3 + c]);
                uint q = ext > 0 ? (uint)Math.Min(1023f, (m - lo[c]) / ext * 1023f) : 0;
                code |= spread(q) << (2 - c);
            }
            kv[k] = ((ulong)code << 32) | (uint)k;
        }
        var tmp = new ulong[n];
        var cnt = new int[1024];
        for (int shift = 32; shift < 62; shift += 10) {
            Array.Clear(cnt, 0, 1024);
            for (int k = 0; k < n; ++k) cnt[(int)(kv[k] >> shift) & 1023]++;
            for (int i = 0, sum = 0; i < 1024; ++i) { int c = cnt[i]; cnt[i] = sum; sum += c; }
            for (int k = 0; k < n; ++k) tmp[cnt[(int)(kv[k] >> shift) & 1023]++] = kv[k];
            var sw = kv; kv = tmp; tmp = sw;
        }
        var order = new int[n];
        for (int k = 0; k < n; ++k) order[k] = (int)(uint)kv[k];
        int buckets = (n + Leaf - 1) / Leaf;
        var leaf = new float[6 * buckets];
        for (int i = 0; i < buckets; ++i) {
            for (int c = 0; c < 3; ++c) { leaf[6 * i + c] = float.MaxValue; leaf[6 * i + 3 + c] = float.MinValue; }
            for (int k = i * Leaf; k < Math.Min(n, (i + 1) * Leaf); ++k) {
                int s = order[k];
                for (int c = 0; c < 3; ++c) {
                    leaf[6 * i + c] = Math.Min(leaf[6 * i + c], box[6 * s + c]);
                    leaf[6 * i + 3 + c] = Math.Max(leaf[6 * i + 3 + c], box[6 * s + 3 + c]);
                }
            }
        }
        tree.Levels.Add(leaf);
        // keep the per-triangle boxes in Morton order, after the levels, for the leaf tests
        var sortedBox = new float[6 * n];
        for (int k = 0; k < n; ++k) {
            int o = 6 * order[k];
            for (int c = 0; c < 6; ++c) sortedBox[6 * k + c] = box[o + c];
        }
        while (tree.Levels[tree.Levels.Count - 1].Length > 6) {
            float[] prev = tree.Levels[tree.Levels.Count - 1];
            int m = prev.Length / 6, up = (m + 1) / 2;
            var next = new float[6 * up];
            for (int i = 0; i < up; ++i)
                for (int c = 0; c < 3; ++c) {
                    float l = prev[6 * (2 * i) + c], h = prev[6 * (2 * i) + 3 + c];
                    if (2 * i + 1 < m) { l = Math.Min(l, prev[6 * (2 * i + 1) + c]); h = Math.Max(h, prev[6 * (2 * i + 1) + 3 + c]); }
                    next[6 * i + c] = l; next[6 * i + 3 + c] = h;
                }
            tree.Levels.Add(next);
        }
        tree.Order = new int[n];
        for (int k = 0; k < n; ++k)
            tree.Order[k] = ids[order[k]];
        tree.Levels.Insert(0, sortedBox);
        tree.BoxByPos = box;   // Levels[0] = triangle boxes, Levels[1] = buckets, ...
        return tree;
    }

    static float[] slice(float[] b, int i, float[] q)
    {
        Array.Copy(b, 6 * i, q, 0, 6);
        return q;
    }

    static bool overlap(float[] a, int i, float[] q)
    {
        return a[6 * i] <= q[3] && q[0] <= a[6 * i + 3] && a[6 * i + 1] <= q[4] && q[1] <= a[6 * i + 4]
            && a[6 * i + 2] <= q[5] && q[2] <= a[6 * i + 5];
    }

    static void query(Lbvh tree, float[] q, List<int> hit, int[] stack)
    {
        hit.Clear();
        if (tree.Count == 0) return;
        int top = tree.Levels.Count - 1;
        int sp = 0;
        // stack holds (level, index) pairs
        stack[sp++] = top; stack[sp++] = 0;
        while (sp > 0) {
            int i = stack[--sp], lvl = stack[--sp];
            float[] b = tree.Levels[lvl];
            if (i * 6 >= b.Length || !overlap(b, i, q)) continue;
            if (lvl == 0) { hit.Add(tree.Order[i]); continue; }
            if (lvl == 1) {
                for (int k = i * Leaf; k < Math.Min(tree.Count, (i + 1) * Leaf); ++k) { stack[sp++] = 0; stack[sp++] = k; }
            } else {
                stack[sp++] = lvl - 1; stack[sp++] = 2 * i;
                stack[sp++] = lvl - 1; stack[sp++] = 2 * i + 1;
            }
        }
    }

    static int side(double[] pa, int[] ta, int t, double[] pb, int v)
    {
        int a = 3 * ta[3 * t], b = 3 * ta[3 * t + 1], c = 3 * ta[3 * t + 2];
        // the pipeline's filtered orient3d (ExactPredicates; AdaptivePredicates.Orient3d has no stage-A filter, ~8x slower)
        return ExactPredicates.Orient3d(new Vector3d(pa[a], pa[a + 1], pa[a + 2]), new Vector3d(pa[b], pa[b + 1], pa[b + 2]),
            new Vector3d(pa[c], pa[c + 1], pa[c + 2]), new Vector3d(pb[3 * v], pb[3 * v + 1], pb[3 * v + 2]));
    }

    // the plane-side test of a tri-tri pair: 3 orient3d each way; true when neither triangle lies strictly on one side of the other
    static bool straddle(double[] pa, int[] ta, int a, double[] pb, int[] tb, int b)
    {
        int s0 = side(pa, ta, a, pb, tb[3 * b]), s1 = side(pa, ta, a, pb, tb[3 * b + 1]), s2 = side(pa, ta, a, pb, tb[3 * b + 2]);
        if ((s0 > 0 && s1 > 0 && s2 > 0) || (s0 < 0 && s1 < 0 && s2 < 0)) return false;
        int r0 = side(pb, tb, b, pa, ta[3 * a]), r1 = side(pb, tb, b, pa, ta[3 * a + 1]), r2 = side(pb, tb, b, pa, ta[3 * a + 2]);
        return !((r0 > 0 && r1 > 0 && r2 > 0) || (r0 < 0 && r1 < 0 && r2 < 0));
    }

    static void flat(DMesh3 m, out double[] pos, out int[] tris, out int[] vmap)
    {
        vmap = new int[m.MaxVertexID];
        var p = new List<double>(3 * m.VertexCount);
        int nv = 0;
        foreach (int v in m.VertexIndices()) {
            Vector3d x = m.GetVertex(v);
            p.Add(x.x); p.Add(x.y); p.Add(x.z);
            vmap[v] = nv++;
        }
        var t = new List<int>(3 * m.TriangleCount);
        foreach (int ti in m.TriangleIndices()) {
            Index3i tr = m.GetTriangle(ti);
            t.Add(vmap[tr.a]); t.Add(vmap[tr.b]); t.Add(vmap[tr.c]);
        }
        pos = p.ToArray(); tris = t.ToArray();
    }

    static double median_ms(Action a)
    {
        a();   // one discarded warm-up run (JIT tiers), then the 5 timed repetitions
        var t = new double[Reps];
        for (int r = 0; r < Reps; ++r) {
            var sw = Stopwatch.StartNew();
            a();
            t[r] = sw.Elapsed.TotalMilliseconds;
        }
        Array.Sort(t);
        return Math.Round(t[Reps / 2], 3);
    }

    struct Key : IEquatable<Key>
    {
        public int A, B, C;
        public Key(int a, int b, int c)
        {
            if (a > b) { int s = a; a = b; b = s; }
            if (b > c) { int s = b; b = c; c = s; }
            if (a > b) { int s = a; a = b; b = s; }
            A = a; B = b; C = c;
        }
        public bool Equals(Key o) => A == o.A && B == o.B && C == o.C;
        public override int GetHashCode() => (A * 73856093) ^ (B * 19349663) ^ (C * 83492791);
    }

    public static Dictionary<string, object> Measure(DMesh3 a, DMesh3 b, DMesh3 result, long intersectingPairs)
    {
        var f = new Dictionary<string, object>();
        if (!canaryDone) {
            canaryDone = true;
            f["canary_disjoint"] = canary();
            f["runner_ceiling"] = ceiling();
        }
        flat(a, out double[] pa, out int[] ta, out _);
        flat(b, out double[] pb, out int[] tb, out _);
        flat(result, out double[] pr, out int[] tr, out _);
        int na = ta.Length / 3, nb = tb.Length / 3, nr = tr.Length / 3;

        // F_in, F_out: one read of every vertex and triangle into flat arrays
        f["in_ms"] = median_ms(() => { flat(a, out _, out _, out _); flat(b, out _, out _, out _); });
        f["out_ms"] = median_ms(() => flat(result, out _, out _, out _));
        // the output as the API returns it: a DMesh3 built from the output arrays (vertices, triangles, edges)
        flat(result, out double[] po, out int[] to, out _);
        f["out_dmesh_ms"] = median_ms(() => {
            var m = new DMesh3(MeshComponents.None);
            for (int v = 0; v < po.Length / 3; ++v) m.AppendVertex(new Vector3d(po[3 * v], po[3 * v + 1], po[3 * v + 2]));
            for (int t = 0; t < to.Length / 3; ++t) m.AppendTriangle(to[3 * t], to[3 * t + 1], to[3 * t + 2]);
        });

        // F_bvh: an LBVH per input, every B triangle queried against A's tree
        int[] idsA = Enumerable.Range(0, na).ToArray(), idsB = Enumerable.Range(0, nb).ToArray();
        Lbvh treeA = null, treeB = null;
        var cand = new List<long>();
        int[] stack = new int[4096];
        var hitBuf = new List<int>();
        var q2 = new float[6];
        f["bvh_ms"] = median_ms(() => {
            treeA = build(pa, ta, idsA);
            treeB = build(pb, tb, idsB);
            cand.Clear();
            // B's leaf buckets (4 triangles) against A's tree, then the triangle boxes of the bucket against the hits
            float[] buckets = treeB.Levels.Count > 1 ? treeB.Levels[1] : new float[0], q = new float[6];
            float[] rootA = treeA.Levels[treeA.Levels.Count - 1];
            for (int i = 0; 6 * i < buckets.Length; ++i) {
                Array.Copy(buckets, 6 * i, q, 0, 6);
                if (!overlap(rootA, 0, q)) continue;
                query(treeA, q, hitBuf, stack);
                if (hitBuf.Count == 0) continue;
                for (int k = i * Leaf; k < Math.Min(nb, (i + 1) * Leaf); ++k) {
                    int j = treeB.Order[k];
                    for (int h = 0; h < hitBuf.Count; ++h) {
                        int ia = hitBuf[h];
                        if (overlap(treeA.BoxByPos, ia, slice(treeB.BoxByPos, j, q2)))
                            cand.Add(((long)ia << 32) | (uint)j);
                    }
                }
            }
        });
        f["n_cand"] = cand.Count;
        // F_self: the minimal exact self-check of each input (#2751, 2026-12-20): its own LBVH (built above, not counted again),
        // each leaf bucket queried against it, every box-overlapping pair i < j given the plane-side test
        long selfPairs = 0, selfShared = 0, selfStraddle = 0, selfStraddleDisjoint = 0, selfIsect = 0;
        int[] pidA = position_ids(pa), pidB = position_ids(pb);   // corners by position (an input may repeat positions)
        f["self_ms"] = median_ms(() => {
            selfPairs = selfShared = selfStraddle = selfStraddleDisjoint = selfIsect = 0;
            self_check(treeA, pa, ta, pidA, hitBuf, stack, q2, ref selfPairs, ref selfShared, ref selfStraddle, ref selfStraddleDisjoint, ref selfIsect);
            self_check(treeB, pb, tb, pidB, hitBuf, stack, q2, ref selfPairs, ref selfShared, ref selfStraddle, ref selfStraddleDisjoint, ref selfIsect);
        });
        // lower bound of the same: pairs with a shared corner cost nothing past the box test (as if a topology rule removed them for free)
        long lbPairs = 0, lbShared = 0, lbStraddle = 0, lbDisjoint = 0, lbIsect = 0;
        f["self_lb_ms"] = median_ms(() => {
            lbPairs = lbShared = lbStraddle = lbDisjoint = lbIsect = 0;
            self_check(treeA, pa, ta, pidA, hitBuf, stack, q2, ref lbPairs, ref lbShared, ref lbStraddle, ref lbDisjoint, ref lbIsect, true);
            self_check(treeB, pb, tb, pidB, hitBuf, stack, q2, ref lbPairs, ref lbShared, ref lbStraddle, ref lbDisjoint, ref lbIsect, true);
        });
        f["self_pairs"] = selfPairs;
        f["self_shared_vertex_pairs"] = selfShared;
        f["self_straddle"] = selfStraddle;
        f["self_straddle_vertex_disjoint"] = selfStraddleDisjoint;
        f["self_intersecting"] = selfIsect;
        f["bvh_build_ms"] = median_ms(() => { build(pa, ta, idsA); build(pb, tb, idsB); });   // part of bvh_ms, shown for the split

        // F_tt: the plane-side test on every candidate pair
        var straddling = new List<long>();
        f["tt_ms"] = median_ms(() => {
            straddling.Clear();
            foreach (long p in cand)
                if (straddle(pa, ta, (int)(p >> 32), pb, tb, (int)(p & 0xffffffff)))
                    straddling.Add(p);
        });
        f["n_straddle"] = straddling.Count;
        // the runner's parallel ceiling: the same plane-side tests on the candidate pairs, serial and on all cores (Parallel.For over
        // 64 chunks), and a memory-bound pass (sum of the input coordinates), serial and on all cores
        long[] candArr = cand.ToArray();
        Func<int, int, int> ttRange = (lo, hi) => { int c = 0; for (int i = lo; i < hi; ++i) { long p = candArr[i]; if (straddle(pa, ta, (int)(p >> 32), pb, tb, (int)(p & 0xffffffff))) ++c; } return c; };
        f["par_tt_serial_ms"] = median_ms(() => ttRange(0, candArr.Length));
        f["par_tt_all_ms"] = median_ms(() => System.Threading.Tasks.Parallel.For(0, 64, k => ttRange(k * candArr.Length / 64, (k + 1) * candArr.Length / 64)));
        Func<int, int, double> sumRange = (lo, hi) => { double x = 0; for (int r = 0; r < 20; ++r) for (int i = lo; i < hi; ++i) x += pa[i]; return x; };
        f["par_mem_serial_ms"] = median_ms(() => sumRange(0, pa.Length));
        f["par_mem_all_ms"] = median_ms(() => System.Threading.Tasks.Parallel.For(0, 64, k => sumRange(k * pa.Length / 64, (k + 1) * pa.Length / 64)));
        f["n_isect_boolean"] = intersectingPairs;

        // touched output triangles and new vertices, by position
        var vid = new Dictionary<Vector3d, int>();
        int[] ida = new int[pa.Length / 3], idb = new int[pb.Length / 3], idr = new int[pr.Length / 3];
        for (int v = 0; v < ida.Length; ++v) ida[v] = id_of(vid, pa, v);
        for (int v = 0; v < idb.Length; ++v) idb[v] = id_of(vid, pb, v);
        int inputIds = vid.Count, newV = 0;
        for (int v = 0; v < idr.Length; ++v) { idr[v] = id_of(vid, pr, v); if (idr[v] >= inputIds) ++newV; }
        var inputTri = new Dictionary<Key, int>();   // key -> input triangle (A: t, B: na + t)
        for (int t = 0; t < na; ++t) inputTri[new Key(ida[ta[3 * t]], ida[ta[3 * t + 1]], ida[ta[3 * t + 2]])] = t;
        for (int t = 0; t < nb; ++t) inputTri[new Key(idb[tb[3 * t]], idb[tb[3 * t + 1]], idb[tb[3 * t + 2]])] = na + t;
        var survives = new bool[na + nb];
        var touched = new List<int>();
        for (int t = 0; t < nr; ++t) {
            if (inputTri.TryGetValue(new Key(idr[tr[3 * t]], idr[tr[3 * t + 1]], idr[tr[3 * t + 2]]), out int it)) survives[it] = true;
            else touched.Add(t);
        }
        f["n_touched"] = touched.Count;
        f["n_new_vertices"] = newV;
        f["n_out"] = nr;

        // F_cut: a double segment per straddling pair, plus the write of the touched (re-triangulated) triangles
        double[] seg = new double[6];
        int[] touchedArr = touched.ToArray();
        f["cut_ms"] = median_ms(() => {
            foreach (long p in straddling)
                segment(pa, ta, (int)(p >> 32), pb, tb, (int)(p & 0xffffffff), seg);
            var w = new int[3 * touchedArr.Length];
            for (int k = 0; k < touchedArr.Length; ++k) { int t = touchedArr[k]; w[3 * k] = tr[3 * t]; w[3 * k + 1] = tr[3 * t + 1]; w[3 * k + 2] = tr[3 * t + 2]; }
        });

        // F_class: union-find over the edges of both inputs (patch labels), one inside query per patch not counted
        int patches = 0;
        f["class_ms"] = median_ms(() => { patches = union_find(a) + union_find(b); });
        f["patches"] = patches;

        // F_round: the touched triangles against each other and against the surviving input triangles near them
        long hits = 0, tests = 0;
        f["round_ms"] = median_ms(() => {
            hits = 0; tests = 0;
            Lbvh treeT = build(pr, tr, touchedArr);
            float[] boxT = tri_boxes(pr, tr, touchedArr), q = new float[6];
            for (int k = 0; k < touchedArr.Length; ++k) {
                Array.Copy(boxT, 6 * k, q, 0, 6);
                int t = touchedArr[k];
                query(treeT, q, hitBuf, stack);
                foreach (int o in hitBuf) {
                    if (o <= t) continue;
                    ++hits;
                    if (shares_vertex(tr, t, tr, o)) continue;
                    ++tests; straddle(pr, tr, t, pr, tr, o);
                }
                query(treeA, q, hitBuf, stack);
                foreach (int o in hitBuf) {
                    if (!survives[o]) continue;
                    ++hits; ++tests; straddle(pr, tr, t, pa, ta, o);
                }
                query(treeB, q, hitBuf, stack);
                foreach (int o in hitBuf) {
                    if (!survives[na + o]) continue;
                    ++hits; ++tests; straddle(pr, tr, t, pb, tb, o);
                }
            }
        });
        f["round_hits"] = hits;
        f["round_tests"] = tests;
        double sum = 0;
        foreach (string k in new[] { "in_ms", "bvh_ms", "tt_ms", "cut_ms", "class_ms", "round_ms", "out_ms" }) sum += (double)f[k];
        f["total_ms"] = Math.Round(sum, 3);
        return f;
    }

    // two triangles of one mesh share a corner position (an unwelded input repeats positions under other indices)
    static bool shares_position(double[] p, int[] t, int a, int b)
    {
        for (int i = 0; i < 3; ++i) {
            int u = 3 * t[3 * a + i];
            for (int j = 0; j < 3; ++j) {
                int v = 3 * t[3 * b + j];
                if (u == v || (p[u] == p[v] && p[u + 1] == p[v + 1] && p[u + 2] == p[v + 2])) return true;
            }
        }
        return false;
    }

    static bool shares_vertex(int[] t1, int a, int[] t2, int b)
    {
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                if (t1[3 * a + i] == t2[3 * b + j]) return true;
        return false;
    }

    static int id_of(Dictionary<Vector3d, int> vid, double[] p, int v)
    {
        var x = new Vector3d(p[3 * v], p[3 * v + 1], p[3 * v + 2]);
        if (!vid.TryGetValue(x, out int id)) { id = vid.Count; vid[x] = id; }
        return id;
    }

    static void segment(double[] pa, int[] ta, int a, double[] pb, int[] tb, int b, double[] seg)
    {
        // the points where A's edges cross B's plane (double): enough for the floor of the construction
        int i0 = 3 * tb[3 * b], i1 = 3 * tb[3 * b + 1], i2 = 3 * tb[3 * b + 2];
        var p0 = new Vector3d(pb[i0], pb[i0 + 1], pb[i0 + 2]);
        var n = (new Vector3d(pb[i1], pb[i1 + 1], pb[i1 + 2]) - p0).Cross(new Vector3d(pb[i2], pb[i2 + 1], pb[i2 + 2]) - p0);
        int found = 0;
        for (int e = 0; e < 3 && found < 2; ++e) {
            int u = 3 * ta[3 * a + e], w = 3 * ta[3 * a + (e + 1) % 3];
            var x = new Vector3d(pa[u], pa[u + 1], pa[u + 2]); var y = new Vector3d(pa[w], pa[w + 1], pa[w + 2]);
            double dx = n.Dot(x - p0), dy = n.Dot(y - p0);
            if ((dx > 0) == (dy > 0) || dx == dy) continue;
            var z = x + (y - x) * (dx / (dx - dy));
            seg[3 * found] = z.x; seg[3 * found + 1] = z.y; seg[3 * found + 2] = z.z;
            ++found;
        }
    }

    static int union_find(DMesh3 m)
    {
        var parent = new int[m.MaxTriangleID];
        for (int i = 0; i < parent.Length; ++i) parent[i] = i;
        int find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
        foreach (int e in m.EdgeIndices()) {
            Index2i t = m.GetEdgeT(e);
            if (t.b < 0) continue;
            int r0 = find(t.a), r1 = find(t.b);
            if (r0 != r1) parent[r0] = r1;
        }
        int roots = 0;
        foreach (int t in m.TriangleIndices()) if (find(t) == t) ++roots;
        return roots;
    }

    // the corners of b that are not corners of a lie strictly on one side of a's plane: b meets that plane only in the shared corners,
    // so the pair meets nowhere beyond them (the plane-side test of a pair with shared corners)
    static bool apart_beyond_shared(double[] p, int[] t, int a, int b, Index3i ia, Index3i ib)
    {
        int s = 0;
        for (int j = 0; j < 3; ++j) {
            int id = ib[j];
            if (id == ia.a || id == ia.b || id == ia.c) continue;
            int o = side(p, t, a, p, t[3 * b + j]);
            if (o == 0 || (s != 0 && o != s)) return false;
            s = o;
        }
        return s != 0;
    }

    static Triangle3d tri(double[] p, int[] t, int a)
    {
        int u = 3 * t[3 * a], v = 3 * t[3 * a + 1], w = 3 * t[3 * a + 2];
        return new Triangle3d(new Vector3d(p[u], p[u + 1], p[u + 2]), new Vector3d(p[v], p[v + 1], p[v + 2]), new Vector3d(p[w], p[w + 1], p[w + 2]));
    }

    static int[] position_ids(double[] p)
    {
        var d = new Dictionary<Vector3d, int>();
        var id = new int[p.Length / 3];
        for (int v = 0; v < id.Length; ++v) id[v] = id_of(d, p, v);
        return id;
    }

    // the plane-side test on every box pair, and the full exact test (ExactTriangleIntersection, beyond the shared corners) on the
    // pairs that pass it
    static void self_check(Lbvh tree, double[] p, int[] t, int[] pid, List<int> hitBuf, int[] stack, float[] q, ref long pairs, ref long shared,
                           ref long straddling, ref long straddlingDisjoint, ref long intersecting, bool sharedFree = false)
    {
        if (tree.Levels.Count < 2) return;
        float[] buckets = tree.Levels[1];
        var qb = new float[6];
        for (int i = 0; 6 * i < buckets.Length; ++i) {
            Array.Copy(buckets, 6 * i, qb, 0, 6);
            query(tree, qb, hitBuf, stack);
            for (int k = i * Leaf; k < Math.Min(tree.Count, (i + 1) * Leaf); ++k) {
                int a = tree.Order[k];
                slice(tree.BoxByPos, a, q);
                for (int h = 0; h < hitBuf.Count; ++h) {
                    int b = hitBuf[h];
                    if (b <= a || !overlap(tree.BoxByPos, b, q)) continue;
                    ++pairs;
                    var ia = new Index3i(pid[t[3 * a]], pid[t[3 * a + 1]], pid[t[3 * a + 2]]);
                    var ib = new Index3i(pid[t[3 * b]], pid[t[3 * b + 1]], pid[t[3 * b + 2]]);
                    bool sh = ia.a == ib.a || ia.a == ib.b || ia.a == ib.c || ia.b == ib.a || ia.b == ib.b || ia.b == ib.c
                           || ia.c == ib.a || ia.c == ib.b || ia.c == ib.c;
                    if (sh) { ++shared; if (sharedFree) continue; }
                    if (sh ? apart_beyond_shared(p, t, a, b, ia, ib) || apart_beyond_shared(p, t, b, a, ib, ia) : !straddle(p, t, a, p, t, b)) continue;
                    ++straddling;
                    if (!sh) ++straddlingDisjoint;
                    var A = tri(p, t, a); var B = tri(p, t, b);
                    if (sh ? ExactTriangleIntersection.IntersectsBeyondShared(ia, ref A, ib, ref B) : ExactTriangleIntersection.Intersects(ref A, ref B))
                        ++intersecting;
                }
            }
        }
    }

    // the runner's parallel ceiling, once per process: 4M filtered orient3d on random points (compute bound) and 20 passes over a
    // 64 MB array (memory bound), each serial and over 64 chunks on all cores
    static Dictionary<string, object> ceiling()
    {
        var rnd = new Random(1);
        int n = 1 << 22;
        var pts = new double[3 * 4096];
        for (int i = 0; i < pts.Length; ++i) pts[i] = rnd.NextDouble();
        Func<int, int, int> orient = (lo, hi) => {
            int c = 0;
            for (int i = lo; i < hi; ++i) {
                int a = 3 * (i & 4095), b = 3 * ((i * 7 + 1) & 4095), d = 3 * ((i * 13 + 2) & 4095), e = 3 * ((i * 31 + 3) & 4095);
                c += ExactPredicates.Orient3d(new Vector3d(pts[a], pts[a + 1], pts[a + 2]), new Vector3d(pts[b], pts[b + 1], pts[b + 2]),
                    new Vector3d(pts[d], pts[d + 1], pts[d + 2]), new Vector3d(pts[e], pts[e + 1], pts[e + 2]));
            }
            return c;
        };
        var big = new double[1 << 23];
        for (int i = 0; i < big.Length; ++i) big[i] = i;
        Func<int, int, double> sum = (lo, hi) => {
            double x0 = 0, x1 = 0, x2 = 0, x3 = 0;   // four independent chains: bandwidth bound, not latency bound
            for (int i = lo; i + 3 < hi; i += 4) { x0 += big[i]; x1 += big[i + 1]; x2 += big[i + 2]; x3 += big[i + 3]; }
            return x0 + x1 + x2 + x3;
        };
        double cs = median_ms(() => orient(0, n)), cp = median_ms(() => System.Threading.Tasks.Parallel.For(0, 64, k => orient(k * n / 64, (k + 1) * n / 64)));
        // 20 passes over the whole array, each pass split over the cores (no chunk stays in cache between passes)
        double ms = median_ms(() => { for (int r = 0; r < 20; ++r) sum(0, big.Length); });
        double mp = median_ms(() => { for (int r = 0; r < 20; ++r) System.Threading.Tasks.Parallel.For(0, 64, k => sum(k * big.Length / 64, (k + 1) * big.Length / 64)); });
        return new Dictionary<string, object> {
            ["compute_serial_ms"] = cs, ["compute_all_ms"] = cp, ["compute_speedup"] = Math.Round(cs / cp, 2),
            ["memory_serial_ms"] = ms, ["memory_all_ms"] = mp, ["memory_speedup"] = Math.Round(ms / mp, 2),
        };
    }

    static Dictionary<string, object> canary()
    {
        DMesh3 s1 = new Sphere3Generator_NormalizedCube() { EdgeVertices = 20 }.Generate().MakeDMesh();
        DMesh3 s2 = new Sphere3Generator_NormalizedCube() { EdgeVertices = 20 }.Generate().MakeDMesh();
        MeshTransforms.Translate(s2, new Vector3d(10, 0, 0));
        var both = new DMesh3(s1);
        new MeshEditor(both).AppendMesh(s2);
        canaryDone = true;
        var f = Measure(s1, s2, both, 0);
        // self-check canaries: a clean convex sphere has no vertex-disjoint straddling pair; two overlapping spheres in one mesh have some
        DMesh3 s3 = new Sphere3Generator_NormalizedCube() { EdgeVertices = 20 }.Generate().MakeDMesh();
        MeshTransforms.Translate(s3, new Vector3d(0.5, 0.1, 0.05));
        var overlapping = new DMesh3(s1);
        new MeshEditor(overlapping).AppendMesh(s3);
        var g = Measure(overlapping, s1, overlapping, 0);
        long clean = (long)f["self_intersecting"], crossing = (long)g["self_intersecting"];
        return new Dictionary<string, object> {
            ["n_cand"] = f["n_cand"], ["n_touched"] = f["n_touched"], ["n_new_vertices"] = f["n_new_vertices"],
            ["self_clean_straddle"] = clean, ["self_overlap_straddle"] = crossing,
            ["ok"] = (int)f["n_cand"] == 0 && (int)f["n_touched"] == 0 && (int)f["n_new_vertices"] == 0 && clean == 0 && crossing > 0,
        };
    }
}
