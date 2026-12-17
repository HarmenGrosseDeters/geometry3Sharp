// #1047 census of the stuck clusters (numbers only, read only; pre-registration on #1047, comment 7785711476 and the amendment 7799356394):
// for each connected group of the intersecting pairs the rounding repair left, the exact predicates of the arrangement (from
// ResultExactVertices, taken before the repair) against the signs of the rounded and of the repaired positions.
//   census_pair   one line per stuck pair
//   census_group  one line per group: the class by the majority of its flipped predicates
// Classes: A  the corner lies exactly in the other triangle's plane (exact sign 0) and the plain rounding already left it
//          Ap the plain rounding keeps the exact sign 0 but the repair moved the corner off the plane (A')
//          Br the exact sign is not 0 and the plain rounding already flipped it (two different points rounded together or crossed)
//          Bp the exact sign is not 0, the plain rounding keeps it, the repair flipped it
//          C  no exact entry for one of the four vertices (a vertex the repair created)
//          D  (per pair) the exact configuration of the pair has a proper edge-triangle crossing: not solvable by rounding
// No coordinates are printed.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;

static class Census
{
    static BigInteger P2(int k) { return BigInteger.One << k; }

    // a double point as an exact homogeneous point (common denominator a power of two)
    static ExactPoint3 Exact(Vector3d v)
    {
        BigInteger[] m = new BigInteger[3]; int[] e = new int[3]; int emin = 0;
        for (int c = 0; c < 3; ++c) { ExactPoint3.Decompose(v[c], out m[c], out e[c]); if (m[c] != 0) emin = Math.Min(emin, e[c]); }
        BigInteger[] n = new BigInteger[3];
        for (int c = 0; c < 3; ++c) n[c] = m[c] == 0 ? BigInteger.Zero : m[c] * P2(e[c] - emin);
        return ExactPoint3.CreateUnreduced(n[0], n[1], n[2], P2(-emin));
    }

    // sign of the orientation of (a, b, c, d); consistent for every use (W > 0)
    static int Orient(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c, ExactPoint3 d)
    {
        BigInteger det =
            -a.W * ExactPoint3.Det3(b.X, b.Y, b.Z, c.X, c.Y, c.Z, d.X, d.Y, d.Z)
            + b.W * ExactPoint3.Det3(a.X, a.Y, a.Z, c.X, c.Y, c.Z, d.X, d.Y, d.Z)
            - c.W * ExactPoint3.Det3(a.X, a.Y, a.Z, b.X, b.Y, b.Z, d.X, d.Y, d.Z)
            + d.W * ExactPoint3.Det3(a.X, a.Y, a.Z, b.X, b.Y, b.Z, c.X, c.Y, c.Z);
        return det.Sign;
    }

    // the edge pq passes through the interior or the boundary crossing of triangle (a, b, c) properly: p and q strictly on opposite sides of the plane, and the three edge tests agree
    static bool ProperCrossing(ExactPoint3 p, ExactPoint3 q, ExactPoint3 a, ExactPoint3 b, ExactPoint3 c)
    {
        int sp = Orient(a, b, c, p), sq = Orient(a, b, c, q);
        if (sp == 0 || sq == 0 || sp == sq) return false;
        int s1 = Orient(p, q, a, b), s2 = Orient(p, q, b, c), s3 = Orient(p, q, c, a);
        return s1 != 0 && s1 == s2 && s2 == s3;
    }

    // the number of distinct input planes through the exact point (an exact test on the candidates that pass a double filter)
    static int PlanesThrough(ExactPoint3 p, DMesh3[] inputs, double filter)
    {
        Vector3d ap = p.ApproxVector3d();
        var seen = new HashSet<string>();
        foreach (DMesh3 m in inputs) {
            foreach (int t in m.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                m.GetTriVertices(t, ref a, ref b, ref c);
                Vector3d n = (b - a).Cross(c - a);
                double len = n.Length;
                if (!(len > 0)) continue;
                if (Math.Abs((ap - a).Dot(n)) / len > filter) continue;
                ExactPoint3 ea = Exact(a), eb = Exact(b), ec = Exact(c);
                if (Orient(ea, eb, ec, p) != 0) continue;
                // plane key: the plane's normal direction and offset, rounded coarsely (identity of coplanar input triangles; coarse on purpose)
                Vector3d u = n / len; if (u.x < 0 || (u.x == 0 && (u.y < 0 || (u.y == 0 && u.z < 0)))) u = -u;
                seen.Add(Math.Round(u.x, 9) + "," + Math.Round(u.y, 9) + "," + Math.Round(u.z, 9) + "," + Math.Round(u.Dot(a), 6));
            }
        }
        return seen.Count;
    }

    // the flipped predicates of one pair: exact entries ev, current positions pos(v); returns A, Ap, Br, Bp, C, flipped, predicates, crossing
    internal static int[] ClassifyPair(ExactPoint3[] ev, Func<int, Vector3d> pos, int[] va, int[] vb)
    {
        Func<int, bool> has = v => v >= 0 && v < ev.Length && !ev[v].W.IsZero;
        int cA = 0, cAp = 0, cBr = 0, cBp = 0, cC = 0, cFlip = 0, cPred = 0;
        bool allExact = va.All(has) && vb.All(has);
        bool crossing = false;
        Func<int, ExactPoint3> now = v => Exact(pos(v));
        Func<int, ExactPoint3> rounded = v => Exact(ev[v].ToVector3d());
        if (allExact) {
            for (int side = 0; side < 2; ++side) {
                int[] w = side == 0 ? va : vb, o = side == 0 ? vb : va;
                for (int i = 0; i < 3; ++i) {
                    if (o.Contains(w[i])) continue;   // a shared corner
                    ++cPred;
                    int s0 = Orient(ev[o[0]], ev[o[1]], ev[o[2]], ev[w[i]]);
                    int sr = Orient(rounded(o[0]), rounded(o[1]), rounded(o[2]), rounded(w[i]));
                    int sn = Orient(now(o[0]), now(o[1]), now(o[2]), now(w[i]));
                    if (sn == s0) continue;
                    ++cFlip;
                    if (s0 == 0) { if (sr != 0) ++cA; else ++cAp; }
                    else { if (sr != s0) ++cBr; else ++cBp; }
                }
                // exact proper crossings of the edges of this side with the other triangle
                for (int i = 0; i < 3; ++i) {
                    int p = w[i], q = w[(i + 1) % 3];
                    if (o.Contains(p) || o.Contains(q)) continue;
                    if (ProperCrossing(ev[p], ev[q], ev[o[0]], ev[o[1]], ev[o[2]])) crossing = true;
                }
            }
        } else cC = 1;
        return new[] { cA, cAp, cBr, cBp, cC, cFlip, cPred, crossing ? 1 : 0 };
    }

    public static void Print(string c, string op, ExactMeshBoolean boolean, params DMesh3[] inputs)
    {
        MeshRoundingRepair rr = boolean.Rounding;
        DMesh3 m = rr?.Mesh;
        RepairDiagnostics d = rr?.Diagnostics;
        ExactPoint3[] ev = boolean.ResultExactVertices;
        string head = "census case=" + System.IO.Path.GetFileName(c) + " op=" + op;
        if (m == null || d == null || ev == null) { Console.WriteLine(head + " none"); return; }
        var pairs = d.Remaining.Where(e => e.Kind == RepairDiagnostics.DefectKind.Intersection && e.T1 >= 0 && m.IsTriangle(e.T0) && m.IsTriangle(e.T1)).ToList();
        AxisAlignedBox3d box = m.GetBounds();
        double diag = box.Diagonal.Length;
        // union-find over pairs and shared vertices, as diag_groups
        var parent = new Dictionary<int, int>();
        Func<int, int> find = null;
        find = x => { if (!parent.ContainsKey(x)) parent[x] = x; return parent[x] == x ? x : (parent[x] = find(parent[x])); };
        var byVertex = new Dictionary<int, int>();
        foreach (var e in pairs) {
            parent[find(e.T0)] = find(e.T1);
            foreach (int t in new[] { e.T0, e.T1 }) {
                Index3i tv = m.GetTriangle(t);
                foreach (int v in new[] { tv.a, tv.b, tv.c }) { int o; if (byVertex.TryGetValue(v, out o)) parent[find(t)] = find(o); else byVertex[v] = t; }
            }
        }
        var groups = new Dictionary<int, int[]>();   // root -> counts A, Ap, Br, Bp, C, D-pairs, pairs
        int pairNo = 0;
        foreach (var e in pairs) {
            Index3i ta = m.GetTriangle(e.T0), tb = m.GetTriangle(e.T1);
            int[] va = { ta.a, ta.b, ta.c }, vb = { tb.a, tb.b, tb.c };
            int[] r = ClassifyPair(ev, v => m.GetVertex(v), va, vb);
            int cA = r[0], cAp = r[1], cBr = r[2], cBp = r[3], cC = r[4], cFlip = r[5], cPred = r[6];
            bool crossing = r[7] != 0, allExact = r[4] == 0;
            int root = find(e.T0);
            int[] g; if (!groups.TryGetValue(root, out g)) groups[root] = g = new int[8];
            g[0] += cA; g[1] += cAp; g[2] += cBr; g[3] += cBp; g[4] += cC; g[5] += crossing ? 1 : 0; g[6] += 1; g[7] += cFlip;
            int planes = allExact && pairNo < 40 ? PlanesThrough(ev[va[0]], inputs, 1e-6 * diag) : -1;   // (the first 40 pairs only: a scan over every input triangle)
            if (pairNo++ < 200) Console.WriteLine(head + " pair=" + (pairNo - 1) + " exact_entries=" + (allExact ? "all" : "missing") + " predicates=" + cPred + " flipped=" + cFlip + " A=" + cA + " Ap=" + cAp + " Br=" + cBr + " Bp=" + cBp + " exact_crossing=" + crossing + " planes_through_first_corner=" + planes);
        }
        int gi = 0;
        foreach (var kv in groups) {
            int[] g = kv.Value;
            string cls;
            if (g[4] > 0 && g[4] * 2 >= g[6]) cls = "C";
            else if (g[5] > 0 && g[5] * 2 >= g[6]) cls = "D";
            else {
                int best = Math.Max(Math.Max(g[0], g[1]), Math.Max(g[2], g[3]));
                if (best == 0) cls = "none";
                else {
                    var top = new List<string>();
                    if (g[0] == best) top.Add("A"); if (g[1] == best) top.Add("Ap"); if (g[2] == best) top.Add("Br"); if (g[3] == best) top.Add("Bp");
                    cls = top.Count == 1 ? top[0] : "mixed";
                }
            }
            Console.WriteLine(head + " group=" + gi++ + " class=" + cls + " pairs=" + g[6] + " A=" + g[0] + " Ap=" + g[1] + " Br=" + g[2] + " Bp=" + g[3] + " C_pairs=" + g[4] + " D_pairs=" + g[5]);
        }
        Console.WriteLine(head + " summary stuck_pairs=" + pairs.Count + " groups=" + groups.Count);
        Console.WriteLine(head + " signpot checks=" + rr.SignChecks + " vetoes=" + rr.SignVetoes + " s_old=" + rr.SignOldTotal + " s_new=" + rr.SignNewTotal + " remaining_deg=" + rr.RemainingDegenerate + " remaining_int=" + rr.RemainingIntersections + " clean=" + rr.IsClean);
    }
}

// known-cause cases of the classification (validity check of the census): run with `profile --census-selftest`
static class CensusSelfTest
{
    static ExactPoint3 Q(long x, long y, long z, long w) { return ExactPoint3.Create(x, y, z, w); }

    public static int Run()
    {
        double third = 1.0 / 3.0;
        // triangle t2 in the plane x + y + z = 1; w a corner of t1
        ExactPoint3[] ev = new ExactPoint3[4];
        ev[0] = Q(1, 0, 0, 1); ev[1] = Q(0, 1, 0, 1); ev[2] = Q(0, 0, 1, 1);
        int fail = 0;
        // A: w = (1/3, 1/3, 1/3) lies exactly in the plane; the double rounding leaves it
        ev[3] = Q(1, 1, 1, 3);
        fail += Check("A (corner exactly in the plane, rounded off it)", Census.ClassifyPair(ev, v => v == 3 ? new Vector3d(third, third, third) : ev[v].ToVector3d(), new[] { 0, 1, 2 }, new[] { 3, 3, 3 }), 0);
        // A': the same corner, but the position given is exactly in plane with a plain rounding of the exact point equal to the plane
        // (the point (1/2, 1/2, 0), representable) and moved by the repair off it
        ev[3] = Q(1, 1, 0, 2);
        fail += Check("A' (rounding keeps the plane, the repair moves off it)", Census.ClassifyPair(ev, v => v == 3 ? new Vector3d(0.5, 0.5, 1e-9) : ev[v].ToVector3d(), new[] { 0, 1, 2 }, new[] { 3, 3, 3 }), 1);
        // Br: the exact point lies strictly above the plane (by 9e-20), the rounded one below it
        System.Numerics.BigInteger e20 = System.Numerics.BigInteger.Pow(10, 20);
        ev[3] = ExactPoint3.Create(e20, e20, e20 + 3, 3 * e20);
        fail += Check("Br (strict exact sign, flipped by the rounding)", Census.ClassifyPair(ev, v => ev[v].ToVector3d(), new[] { 0, 1, 2 }, new[] { 3, 3, 3 }), 2);
        // Bp: strict exact sign kept by the rounding (the point far from the plane), flipped by the repair
        ev[3] = Q(1, 1, 0, 1);
        fail += Check("Bp (strict exact sign kept by the rounding, flipped by the repair)", Census.ClassifyPair(ev, v => v == 3 ? new Vector3d(-1, -1, 0) : ev[v].ToVector3d(), new[] { 0, 1, 2 }, new[] { 3, 3, 3 }), 3);
        // C: a vertex without an exact entry
        ev[3] = default(ExactPoint3);
        fail += Check("C (no exact entry)", Census.ClassifyPair(ev, v => v == 3 ? new Vector3d(third, third, third) : ev[v].ToVector3d(), new[] { 0, 1, 2 }, new[] { 3, 3, 3 }), 4);
        Console.WriteLine(fail == 0 ? "census_selftest ok" : "census_selftest FAILED " + fail);
        return fail;
    }

    static int Check(string name, int[] r, int idx)
    {
        bool ok = r[idx] > 0 && Enumerable.Range(0, 5).All(k => k == idx || r[k] == 0);
        Console.WriteLine("census_selftest " + name + ": A=" + r[0] + " Ap=" + r[1] + " Br=" + r[2] + " Bp=" + r[3] + " C=" + r[4] + " -> " + (ok ? "ok" : "WRONG"));
        return ok ? 0 : 1;
    }
}
