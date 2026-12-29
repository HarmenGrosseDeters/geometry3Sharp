using System;
using System.Collections.Generic;
using System.Globalization;
using System.Numerics;
using g3;

namespace PcHarness
{
    public struct RawTri
    {
        public Vector3d A, B, C, N;
        public double Area;
        public Vector3d Min, Max, Cent;
    }

    public class RawMesh
    {
        public Vector3d[] Verts;
        public Index3i[] Tris;
        public RawTri[] TriData;
        public Vector3d Min, Max;
        public double Diag, TotalArea, SignedVolume;
        public int[] BvhNodes; // flat: [left, rightOrStart, count, parent]
        public Vector3d[] NodeMin, NodeMax;
        public int[] TriOrder;

        struct Node { public Vector3d Min, Max; public int Left, Right, Start, Count; }
        Node[] nodes;

        public static RawMesh FromDMesh(DMesh3 m)
        {
            var r = new RawMesh();
            var vmap = new Dictionary<int, int>(m.VertexCount);
            var verts = new List<Vector3d>(m.VertexCount);
            Vector3d bmin = new Vector3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
            Vector3d bmax = new Vector3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity);
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                vmap[vid] = verts.Count;
                verts.Add(p);
                if (p.x < bmin.x) bmin.x = p.x; if (p.y < bmin.y) bmin.y = p.y; if (p.z < bmin.z) bmin.z = p.z;
                if (p.x > bmax.x) bmax.x = p.x; if (p.y > bmax.y) bmax.y = p.y; if (p.z > bmax.z) bmax.z = p.z;
            }
            var tris = new List<Index3i>(m.TriangleCount);
            var tdata = new List<RawTri>(m.TriangleCount);
            double areaSum = 0, vol6 = 0;
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                int ia = vmap[t.a], ib = vmap[t.b], ic = vmap[t.c];
                Vector3d a = verts[ia], b = verts[ib], c = verts[ic];
                Vector3d cr = (b - a).Cross(c - a);
                double len = cr.Length;
                Vector3d n = len > 1e-30 ? cr / len : Vector3d.Zero;
                double area = 0.5 * len;
                areaSum += area;
                vol6 += a.Dot(b.Cross(c));
                tris.Add(new Index3i(ia, ib, ic));
                tdata.Add(new RawTri {
                    A = a, B = b, C = c, N = n, Area = area,
                    Min = new Vector3d(Math.Min(a.x, Math.Min(b.x, c.x)), Math.Min(a.y, Math.Min(b.y, c.y)), Math.Min(a.z, Math.Min(b.z, c.z))),
                    Max = new Vector3d(Math.Max(a.x, Math.Max(b.x, c.x)), Math.Max(a.y, Math.Max(b.y, c.y)), Math.Max(a.z, Math.Max(b.z, c.z))),
                    Cent = (a + b + c) * (1.0 / 3.0)
                });
            }
            r.Verts = verts.ToArray();
            r.Tris = tris.ToArray();
            r.TriData = tdata.ToArray();
            r.Min = bmin; r.Max = bmax;
            r.Diag = verts.Count > 0 ? (bmax - bmin).Length : 0;
            r.TotalArea = areaSum;
            r.SignedVolume = vol6 / 6.0;
            r.BuildBvh();
            return r;
        }

        void BuildBvh()
        {
            int n = TriData.Length;
            TriOrder = new int[n];
            for (int i = 0; i < n; i++) TriOrder[i] = i;
            if (n == 0) { nodes = Array.Empty<Node>(); return; }
            var list = new List<Node>(2 * n);
            int Build(int start, int count)
            {
                int id = list.Count;
                list.Add(default);
                Vector3d mn = new Vector3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
                Vector3d mx = new Vector3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity);
                Vector3d cmn = mn, cmx = mx;
                for (int i = start; i < start + count; i++) {
                    var td = TriData[TriOrder[i]];
                    if (td.Min.x < mn.x) mn.x = td.Min.x; if (td.Min.y < mn.y) mn.y = td.Min.y; if (td.Min.z < mn.z) mn.z = td.Min.z;
                    if (td.Max.x > mx.x) mx.x = td.Max.x; if (td.Max.y > mx.y) mx.y = td.Max.y; if (td.Max.z > mx.z) mx.z = td.Max.z;
                    if (td.Cent.x < cmn.x) cmn.x = td.Cent.x; if (td.Cent.y < cmn.y) cmn.y = td.Cent.y; if (td.Cent.z < cmn.z) cmn.z = td.Cent.z;
                    if (td.Cent.x > cmx.x) cmx.x = td.Cent.x; if (td.Cent.y > cmx.y) cmx.y = td.Cent.y; if (td.Cent.z > cmx.z) cmx.z = td.Cent.z;
                }
                if (count <= 8) {
                    list[id] = new Node { Min = mn, Max = mx, Left = -1, Right = -1, Start = start, Count = count };
                    return id;
                }
                Vector3d ext = cmx - cmn;
                int axis = ext.x >= ext.y && ext.x >= ext.z ? 0 : (ext.y >= ext.z ? 1 : 2);
                double mid = 0.5 * (cmn[axis] + cmx[axis]);
                int i0 = start, i1 = start + count - 1;
                while (i0 <= i1) {
                    if (TriData[TriOrder[i0]].Cent[axis] < mid) i0++;
                    else { int tmp = TriOrder[i0]; TriOrder[i0] = TriOrder[i1]; TriOrder[i1] = tmp; i1--; }
                }
                int lc = i0 - start;
                if (lc == 0 || lc == count) lc = count / 2;
                int l = Build(start, lc);
                int ri = Build(start + lc, count - lc);
                list[id] = new Node { Min = mn, Max = mx, Left = l, Right = ri, Start = -1, Count = 0 };
                return id;
            }
            Build(0, n);
            nodes = list.ToArray();
        }

        public bool CheckTopology(out string defect, out int compCount, out int openEdges)
        {
            defect = "";
            compCount = 0;
            openEdges = 0;
            if (Verts.Length == 0 || Tris.Length == 0) { defect = "empty"; return false; }
            for (int i = 0; i < Verts.Length; i++) {
                Vector3d v = Verts[i];
                if (!double.IsFinite(v.x) || !double.IsFinite(v.y) || !double.IsFinite(v.z)) { defect = "non-finite"; return false; }
            }
            var edgeCount = new Dictionary<long, int>(Tris.Length * 2);
            var dirEdges = new Dictionary<long, int>(Tris.Length * 3);
            var vTris = new List<int>[Verts.Length];
            var edgeTris = new Dictionary<long, List<int>>(Tris.Length * 2);
            long n = Verts.Length;
            long UKey(int a, int b) => a < b ? a * n + b : b * n + a;
            long DKey(int a, int b) => a * n + b;
            for (int i = 0; i < Tris.Length; i++) {
                Index3i t = Tris[i];
                if (t.a == t.b || t.b == t.c || t.c == t.a) { defect = "degenerate-index"; return false; }
                int[] vs = { t.a, t.b, t.c };
                int[] e1 = { t.b, t.c, t.a };
                for (int k = 0; k < 3; k++) {
                    if (vTris[vs[k]] == null) vTris[vs[k]] = new List<int>(6);
                    vTris[vs[k]].Add(i);
                    long uk = UKey(vs[k], e1[k]);
                    edgeCount[uk] = edgeCount.TryGetValue(uk, out int c) ? c + 1 : 1;
                    if (!edgeTris.TryGetValue(uk, out var et)) { et = new List<int>(2); edgeTris[uk] = et; }
                    et.Add(i);
                    long dk = DKey(vs[k], e1[k]);
                    dirEdges[dk] = dirEdges.TryGetValue(dk, out int dc) ? dc + 1 : 1;
                }
            }
            int nonManifold = 0;
            foreach (var kv in edgeCount) {
                if (kv.Value == 1) openEdges++;
                else if (kv.Value > 2) nonManifold++;
            }
            if (openEdges > 0) { defect = "open-boundary"; return false; }
            if (nonManifold > 0) { defect = "non-manifold-edge"; return false; }
            foreach (var kv in dirEdges) {
                if (kv.Value != 1) { defect = "inconsistent-orientation"; return false; }
            }
            // Bowtie check: each used vertex's incident triangles must form a single fan across edges touching v.
            for (int v = 0; v < Verts.Length; v++) {
                var inc = vTris[v];
                if (inc == null || inc.Count <= 2) continue;
                var localSet = new HashSet<int>(inc);
                var seenLocal = new HashSet<int>();
                var q = new Queue<int>();
                q.Enqueue(inc[0]);
                seenLocal.Add(inc[0]);
                while (q.Count > 0) {
                    int ti = q.Dequeue();
                    Index3i t = Tris[ti];
                    int[] other = t.a == v ? new[] { t.b, t.c } : (t.b == v ? new[] { t.a, t.c } : new[] { t.a, t.b });
                    for (int k = 0; k < 2; k++) {
                        long uk = UKey(v, other[k]);
                        foreach (int nb in edgeTris[uk]) {
                            if (localSet.Contains(nb) && seenLocal.Add(nb)) q.Enqueue(nb);
                        }
                    }
                }
                if (seenLocal.Count != inc.Count) { defect = "bowtie-vertex"; return false; }
            }
            // Connected components (PointCloudSurface Success guarantees a single clean component).
            var visited = new bool[Tris.Length];
            var stack = new Stack<int>();
            for (int seed = 0; seed < Tris.Length; seed++) {
                if (visited[seed]) continue;
                compCount++;
                visited[seed] = true;
                stack.Push(seed);
                while (stack.Count > 0) {
                    int ti = stack.Pop();
                    Index3i t = Tris[ti];
                    int[] e0 = { t.a, t.b, t.c };
                    int[] e1 = { t.b, t.c, t.a };
                    for (int k = 0; k < 3; k++) {
                        foreach (int nb in edgeTris[UKey(e0[k], e1[k])]) {
                            if (!visited[nb]) { visited[nb] = true; stack.Push(nb); }
                        }
                    }
                }
            }
            if (compCount > 1) { defect = "multi-component:" + compCount; return false; }
            if (SignedVolume <= 0) { defect = "non-positive-volume"; return false; }
            return true;
        }

        static bool BoxesOverlap(Vector3d minA, Vector3d maxA, Vector3d minB, Vector3d maxB) =>
            minA.x <= maxB.x && maxA.x >= minB.x &&
            minA.y <= maxB.y && maxA.y >= minB.y &&
            minA.z <= maxB.z && maxA.z >= minB.z;

        public void QuerySelfOverlaps(Action<int, int> onPair, Func<bool> stop)
        {
            if (nodes.Length == 0) return;
            var stack = new Stack<(int a, int b)>(256);
            stack.Push((0, 0));
            while (stack.Count > 0 && !stop()) {
                var (a, b) = stack.Pop();
                ref Node na = ref nodes[a];
                ref Node nb = ref nodes[b];
                if (a != b && !BoxesOverlap(na.Min, na.Max, nb.Min, nb.Max)) continue;
                if (na.Count > 0 && nb.Count > 0) {
                    if (a == b) {
                        for (int i = na.Start; i < na.Start + na.Count; i++) {
                            int ti = TriOrder[i];
                            Vector3d mnI = TriData[ti].Min, mxI = TriData[ti].Max;
                            for (int j = i + 1; j < na.Start + na.Count; j++) {
                                int tj = TriOrder[j];
                                if (BoxesOverlap(mnI, mxI, TriData[tj].Min, TriData[tj].Max)) {
                                    if (ti < tj) onPair(ti, tj); else onPair(tj, ti);
                                    if (stop()) return;
                                }
                            }
                        }
                    } else {
                        for (int i = na.Start; i < na.Start + na.Count; i++) {
                            int ti = TriOrder[i];
                            Vector3d mnI = TriData[ti].Min, mxI = TriData[ti].Max;
                            for (int j = nb.Start; j < nb.Start + nb.Count; j++) {
                                int tj = TriOrder[j];
                                if (BoxesOverlap(mnI, mxI, TriData[tj].Min, TriData[tj].Max)) {
                                    if (ti < tj) onPair(ti, tj); else onPair(tj, ti);
                                    if (stop()) return;
                                }
                            }
                        }
                    }
                } else if (a == b) {
                    int l = na.Left, r = na.Right;
                    stack.Push((l, l));
                    stack.Push((r, r));
                    stack.Push((l, r));
                } else if (na.Count > 0) {
                    stack.Push((a, nb.Left));
                    stack.Push((a, nb.Right));
                } else if (nb.Count > 0) {
                    stack.Push((na.Left, b));
                    stack.Push((na.Right, b));
                } else {
                    stack.Push((na.Left, nb.Left));
                    stack.Push((na.Left, nb.Right));
                    stack.Push((na.Right, nb.Left));
                    stack.Push((na.Right, nb.Right));
                }
            }
        }

        public double DistanceToPoint(Vector3d p, out int hitTri)
        {
            hitTri = -1;
            if (nodes.Length == 0) return double.PositiveInfinity;
            double bestSq = double.PositiveInfinity;
            int bestT = -1;
            var stack = new Stack<int>(64);
            stack.Push(0);
            while (stack.Count > 0) {
                int id = stack.Pop();
                ref Node nd = ref nodes[id];
                double dBox = BoxDistSq(p, nd.Min, nd.Max);
                if (dBox >= bestSq) continue;
                if (nd.Count > 0) {
                    for (int i = nd.Start; i < nd.Start + nd.Count; i++) {
                        int ti = TriOrder[i];
                        double d2 = PointTriDistSq(p, TriData[ti].A, TriData[ti].B, TriData[ti].C);
                        if (d2 < bestSq) { bestSq = d2; bestT = ti; }
                    }
                } else {
                    double dl = BoxDistSq(p, nodes[nd.Left].Min, nodes[nd.Left].Max);
                    double dr = BoxDistSq(p, nodes[nd.Right].Min, nodes[nd.Right].Max);
                    if (dl < dr) {
                        if (dr < bestSq) stack.Push(nd.Right);
                        if (dl < bestSq) stack.Push(nd.Left);
                    } else {
                        if (dl < bestSq) stack.Push(nd.Left);
                        if (dr < bestSq) stack.Push(nd.Right);
                    }
                }
            }
            hitTri = bestT;
            return Math.Sqrt(Math.Max(0, bestSq));
        }

        public bool RayCast(Vector3d o, Vector3d dir, double tMin, out double tHit, out int hitTri)
        {
            tHit = double.PositiveInfinity;
            hitTri = -1;
            if (nodes.Length == 0) return false;
            Vector3d inv = new Vector3d(
                Math.Abs(dir.x) > 1e-30 ? 1.0 / dir.x : (dir.x >= 0 ? 1e30 : -1e30),
                Math.Abs(dir.y) > 1e-30 ? 1.0 / dir.y : (dir.y >= 0 ? 1e30 : -1e30),
                Math.Abs(dir.z) > 1e-30 ? 1.0 / dir.z : (dir.z >= 0 ? 1e30 : -1e30));
            double bestT = double.PositiveInfinity;
            int bestTri = -1;
            var stack = new Stack<int>(64);
            stack.Push(0);
            while (stack.Count > 0) {
                int id = stack.Pop();
                ref Node nd = ref nodes[id];
                if (!RayBox(o, inv, nd.Min, nd.Max, tMin, bestT)) continue;
                if (nd.Count > 0) {
                    for (int i = nd.Start; i < nd.Start + nd.Count; i++) {
                        int ti = TriOrder[i];
                        if (RayTri(o, dir, TriData[ti].A, TriData[ti].B, TriData[ti].C, out double t) && t >= tMin && t < bestT) {
                            bestT = t;
                            bestTri = ti;
                        }
                    }
                } else {
                    stack.Push(nd.Left);
                    stack.Push(nd.Right);
                }
            }
            if (bestTri >= 0) { tHit = bestT; hitTri = bestTri; return true; }
            return false;
        }

        static double BoxDistSq(Vector3d p, Vector3d mn, Vector3d mx)
        {
            double dx = p.x < mn.x ? mn.x - p.x : (p.x > mx.x ? p.x - mx.x : 0);
            double dy = p.y < mn.y ? mn.y - p.y : (p.y > mx.y ? p.y - mx.y : 0);
            double dz = p.z < mn.z ? mn.z - p.z : (p.z > mx.z ? p.z - mx.z : 0);
            return dx * dx + dy * dy + dz * dz;
        }

        static bool RayBox(Vector3d o, Vector3d inv, Vector3d mn, Vector3d mx, double tMin, double tMax)
        {
            double t0 = tMin, t1 = tMax;
            for (int a = 0; a < 3; a++) {
                double ta = (mn[a] - o[a]) * inv[a];
                double tb = (mx[a] - o[a]) * inv[a];
                if (ta > tb) { double tmp = ta; ta = tb; tb = tmp; }
                if (ta > t0) t0 = ta;
                if (tb < t1) t1 = tb;
                if (t0 > t1) return false;
            }
            return true;
        }

        static bool RayTri(Vector3d o, Vector3d d, Vector3d a, Vector3d b, Vector3d c, out double t)
        {
            t = 0;
            Vector3d e1 = b - a, e2 = c - a;
            Vector3d p = d.Cross(e2);
            double det = e1.Dot(p);
            if (Math.Abs(det) < 1e-18) return false;
            double inv = 1.0 / det;
            Vector3d tv = o - a;
            double u = tv.Dot(p) * inv;
            if (u < -1e-9 || u > 1.0 + 1e-9) return false;
            Vector3d q = tv.Cross(e1);
            double v = d.Dot(q) * inv;
            if (v < -1e-9 || u + v > 1.0 + 1e-9) return false;
            t = e2.Dot(q) * inv;
            return t > 0;
        }

        // Ericson Real-Time Collision Detection closest point on triangle
        static double PointTriDistSq(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            Vector3d ab = b - a, ac = c - a, ap = p - a;
            double d1 = ab.Dot(ap), d2 = ac.Dot(ap);
            if (d1 <= 0 && d2 <= 0) return (p - a).LengthSquared;
            Vector3d bp = p - b;
            double d3 = ab.Dot(bp), d4 = ac.Dot(bp);
            if (d3 >= 0 && d4 <= d3) return (p - b).LengthSquared;
            double vc = d1 * d4 - d3 * d2;
            if (vc <= 0 && d1 >= 0 && d3 <= 0) {
                double v = d1 / (d1 - d3);
                return (p - (a + v * ab)).LengthSquared;
            }
            Vector3d cp = p - c;
            double d5 = ab.Dot(cp), d6 = ac.Dot(cp);
            if (d6 >= 0 && d5 <= d6) return (p - c).LengthSquared;
            double vb = d5 * d2 - d1 * d6;
            if (vb <= 0 && d2 >= 0 && d6 <= 0) {
                double w = d2 / (d2 - d6);
                return (p - (a + w * ac)).LengthSquared;
            }
            double va = d3 * d6 - d5 * d4;
            if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
                double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                return (p - (b + w * (c - b))).LengthSquared;
            }
            double denom = 1.0 / (va + vb + vc);
            double v2 = vb * denom, w2 = vc * denom;
            return (p - (a + ab * v2 + ac * w2)).LengthSquared;
        }
    }

    public class NormalVerdict
    {
        public bool Pass;
        public string Reason = "";
        public double WrongSignFrac;
        public double ThickWrongSignFrac;
        public double MeanAbsDot;
        public double MinWallOverSpacing;
        public double P05WallOverSpacing;
        public double ThickFrac;
    }

    public class SurfaceVerdict
    {
        public bool Pass;
        public string Reason = "";
        public double P50DistOutToInOverSpacing;
        public double P95DistOutToInOverSpacing;
        public double MaxDistOutToInOverSpacing;
        public double P50DistInToOutOverSpacing;
        public double P95DistInToOutOverSpacing;
        public double MaxDistInToOutOverSpacing;
        public double VolRelErr;
        public int CompCount;
        public int OpenEdges;
        public int CrossingPairs;
        public int CoplanarPairs;
        public string TopoDefect = "";
    }

    public static class IndependentJudge
    {
        public static NormalVerdict JudgeNormals(Vector3d[] estNormals, Vector3d[] trueNormals, double[] wallThickness, double spacing, double maxWrongFrac = 0.02, double minMeanAbsDot = 0.7)
        {
            var v = new NormalVerdict();
            if (estNormals == null || estNormals.Length != trueNormals.Length) {
                v.Reason = "missing-normals";
                return v;
            }
            int wrong = 0, thick = 0, thickWrong = 0;
            double sumAbsDot = 0, minW = double.PositiveInfinity;
            var walls = new double[trueNormals.Length];
            for (int i = 0; i < trueNormals.Length; i++) {
                double wo = spacing > 0 ? wallThickness[i] / spacing : double.PositiveInfinity;
                walls[i] = wo;
                if (wo < minW) minW = wo;
                bool isThick = wo > 3.0;
                if (isThick) thick++;

                Vector3d e = estNormals[i];
                if (!double.IsFinite(e.x) || !double.IsFinite(e.y) || !double.IsFinite(e.z) || e.LengthSquared < 1e-20) {
                    wrong++;
                    if (isThick) thickWrong++;
                    continue;
                }
                e.Normalize();
                double dot = e.Dot(trueNormals[i]);
                if (dot < 0) {
                    wrong++;
                    if (isThick) thickWrong++;
                }
                sumAbsDot += Math.Abs(dot);
            }
            Array.Sort(walls);
            v.WrongSignFrac = (double)wrong / trueNormals.Length;
            v.ThickWrongSignFrac = thick > 0 ? (double)thickWrong / thick : 0.0;
            v.MeanAbsDot = sumAbsDot / trueNormals.Length;
            v.MinWallOverSpacing = minW;
            v.P05WallOverSpacing = Percentile(walls, 0.05);
            v.ThickFrac = (double)thick / trueNormals.Length;
            if (v.WrongSignFrac > maxWrongFrac) {
                v.Reason = string.Format(CultureInfo.InvariantCulture, "wrong-signs:{0:F4}", v.WrongSignFrac);
                return v;
            }
            if (v.MeanAbsDot < minMeanAbsDot) {
                v.Reason = string.Format(CultureInfo.InvariantCulture, "bad-axis:{0:F4}", v.MeanAbsDot);
                return v;
            }
            v.Pass = true;
            return v;
        }

        public static SurfaceVerdict JudgeSurface(DMesh3 result, RawMesh truth, double spacing, double usedCube, double noiseSigma, bool allowMissingPatch = false)
        {
            var v = new SurfaceVerdict();
            if (result == null || result.TriangleCount == 0) {
                v.Reason = "empty-result";
                v.OpenEdges = -1;
                return v;
            }
            var rm = RawMesh.FromDMesh(result);
            if (!rm.CheckTopology(out string defect, out int compCount, out int openEdges)) {
                v.CompCount = compCount;
                v.OpenEdges = openEdges;
                v.TopoDefect = defect;
                v.Reason = "topo:" + defect;
                return v;
            }
            v.CompCount = compCount;
            v.OpenEdges = openEdges;

            // Exact triangle-triangle self-intersection check (standalone BigInteger, zero g3 exact calls).
            const int maxPairs = 50;
            int crossCnt = 0, copCnt = 0;
            rm.QuerySelfOverlaps((ti, tj) => {
                var a = rm.TriData[ti];
                var b = rm.TriData[tj];
                int r = CheckTriPair(a.A, a.B, a.C, b.A, b.B, b.C);
                if (r == 1) crossCnt++;
                else if (r == 2) copCnt++;
            }, () => crossCnt + copCnt >= maxPairs);
            v.CrossingPairs = crossCnt;
            v.CoplanarPairs = copCnt;

            double tol = Math.Max(Math.Max(2.0 * usedCube, 3.0 * spacing), 4.0 * noiseSigma + 2.0 * usedCube);
            var dOut = SampleDistances(rm, truth, 500, 1337);
            var dIn = SampleDistances(truth, rm, 500, 7331);
            v.P50DistOutToInOverSpacing = spacing > 0 ? Percentile(dOut, 0.50) / spacing : 0;
            v.P95DistOutToInOverSpacing = spacing > 0 ? Percentile(dOut, 0.95) / spacing : 0;
            v.MaxDistOutToInOverSpacing = spacing > 0 ? dOut[dOut.Length - 1] / spacing : 0;
            v.P50DistInToOutOverSpacing = spacing > 0 ? Percentile(dIn, 0.50) / spacing : 0;
            v.P95DistInToOutOverSpacing = spacing > 0 ? Percentile(dIn, 0.95) / spacing : 0;
            v.MaxDistInToOutOverSpacing = spacing > 0 ? dIn[dIn.Length - 1] / spacing : 0;
            v.VolRelErr = Math.Abs(truth.SignedVolume) > 1e-20 ? (rm.SignedVolume - truth.SignedVolume) / Math.Abs(truth.SignedVolume) : 0;

            if (crossCnt > 0) {
                v.Reason = string.Format(CultureInfo.InvariantCulture, "self-intersection-crossing:{0}", crossCnt);
                return v;
            }
            if (copCnt > 0) {
                v.Reason = string.Format(CultureInfo.InvariantCulture, "self-intersection-coplanar:{0}", copCnt);
                return v;
            }

            double p95Out = Percentile(dOut, 0.95);
            double p95In = Percentile(dIn, 0.95);
            if (p95Out > tol) {
                v.Reason = string.Format(CultureInfo.InvariantCulture, "out-to-in-p95:{0:F3}>{1:F3}", p95Out, tol);
                return v;
            }
            if (!allowMissingPatch && p95In > tol) {
                v.Reason = string.Format(CultureInfo.InvariantCulture, "in-to-out-p95:{0:F3}>{1:F3}", p95In, tol);
                return v;
            }
            if (!allowMissingPatch && dIn[dIn.Length - 1] > Math.Max(4.0 * tol, 8.0 * spacing)) {
                v.Reason = string.Format(CultureInfo.InvariantCulture, "dropped-region-max:{0:F3}", dIn[dIn.Length - 1]);
                return v;
            }
            if (v.VolRelErr < -0.25) {
                v.Reason = string.Format(CultureInfo.InvariantCulture, "hollow-volume-loss:{0:F3}", v.VolRelErr);
                return v;
            }
            v.Pass = true;
            return v;
        }

        // Exact IEEE-754 double to BigInteger mantissa * 2^exp.
        readonly struct ExactFloat
        {
            public readonly BigInteger M;
            public readonly int E;
            public ExactFloat(BigInteger m, int e) { M = m; E = e; }
            public static ExactFloat FromDouble(double x)
            {
                if (x == 0.0) return new ExactFloat(BigInteger.Zero, 0);
                long bits = BitConverter.DoubleToInt64Bits(x);
                bool neg = bits < 0;
                int expBits = (int)((bits >> 52) & 0x7FF);
                long frac = bits & ((1L << 52) - 1);
                BigInteger m;
                int e;
                if (expBits == 0) { m = frac; e = -1074; }
                else { m = frac | (1L << 52); e = expBits - 1075; }
                if (neg) m = -m;
                return new ExactFloat(m, e);
            }
        }

        struct ExactPt
        {
            public BigInteger X, Y, Z;
            public ExactPt(BigInteger x, BigInteger y, BigInteger z) { X = x; Y = y; Z = z; }
        }

        static ExactPt[] ToExactScaled(params Vector3d[] pts)
        {
            var fx = new ExactFloat[pts.Length];
            var fy = new ExactFloat[pts.Length];
            var fz = new ExactFloat[pts.Length];
            int minE = int.MaxValue;
            for (int i = 0; i < pts.Length; i++) {
                fx[i] = ExactFloat.FromDouble(pts[i].x);
                fy[i] = ExactFloat.FromDouble(pts[i].y);
                fz[i] = ExactFloat.FromDouble(pts[i].z);
                if (!fx[i].M.IsZero && fx[i].E < minE) minE = fx[i].E;
                if (!fy[i].M.IsZero && fy[i].E < minE) minE = fy[i].E;
                if (!fz[i].M.IsZero && fz[i].E < minE) minE = fz[i].E;
            }
            if (minE == int.MaxValue) minE = 0;
            var res = new ExactPt[pts.Length];
            for (int i = 0; i < pts.Length; i++) {
                BigInteger x = fx[i].M.IsZero ? BigInteger.Zero : (fx[i].M << (fx[i].E - minE));
                BigInteger y = fy[i].M.IsZero ? BigInteger.Zero : (fy[i].M << (fy[i].E - minE));
                BigInteger z = fz[i].M.IsZero ? BigInteger.Zero : (fz[i].M << (fz[i].E - minE));
                res[i] = new ExactPt(x, y, z);
            }
            return res;
        }

        static ExactPt Sub(ExactPt a, ExactPt b) => new ExactPt(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        static ExactPt CrossExact(ExactPt a, ExactPt b) => new ExactPt(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
        static BigInteger DotExact(ExactPt a, ExactPt b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
        static BigInteger Orient2dExact(BigInteger ax, BigInteger ay, BigInteger bx, BigInteger by, BigInteger cx, BigInteger cy)
            => (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
        static bool SamePos(Vector3d a, Vector3d b) => a.x == b.x && a.y == b.y && a.z == b.z;

        static int Orient3dSign(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            double adx = a.x - d.x, ady = a.y - d.y, adz = a.z - d.z;
            double bdx = b.x - d.x, bdy = b.y - d.y, bdz = b.z - d.z;
            double cdx = c.x - d.x, cdy = c.y - d.y, cdz = c.z - d.z;
            double bdxcdy = bdx * cdy, cdxbdy = cdx * bdy;
            double cdxady = cdx * ady, adxcdy = adx * cdy;
            double adxbdy = adx * bdy, bdxady = bdx * ady;
            double det = adz * (bdxcdy - cdxbdy) + bdz * (cdxady - adxcdy) + cdz * (adxbdy - bdxady);
            double permanent =
                (Math.Abs(bdxcdy) + Math.Abs(cdxbdy)) * Math.Abs(adz) +
                (Math.Abs(cdxady) + Math.Abs(adxcdy)) * Math.Abs(bdz) +
                (Math.Abs(adxbdy) + Math.Abs(bdxady)) * Math.Abs(cdz);
            double errBound = 1.0e-12 * permanent;
            if (double.IsFinite(det) && double.IsFinite(errBound) && errBound > 0 && Math.Abs(det) > errBound)
                return det > 0 ? 1 : -1;

            ExactPt[] ep = ToExactScaled(a, b, c, d);
            ExactPt ea = Sub(ep[0], ep[3]), eb = Sub(ep[1], ep[3]), ec = Sub(ep[2], ep[3]);
            return DotExact(ea, CrossExact(eb, ec)).Sign;
        }

        static int CompareFrac(BigInteger n1, BigInteger d1, BigInteger n2, BigInteger d2)
        {
            if (d1.Sign < 0) { n1 = -n1; d1 = -d1; }
            if (d2.Sign < 0) { n2 = -n2; d2 = -d2; }
            return (n1 * d2).CompareTo(n2 * d1);
        }

        static (BigInteger minN, BigInteger minD, BigInteger maxN, BigInteger maxD) IntersectTriPlaneInterval(
            BigInteger c0, BigInteger c1, BigInteger c2, BigInteger d0, BigInteger d1, BigInteger d2)
        {
            var pts = new List<(BigInteger n, BigInteger d)>(4);
            if (d0.IsZero) pts.Add((c0, BigInteger.One));
            if (d1.IsZero) pts.Add((c1, BigInteger.One));
            if (d2.IsZero) pts.Add((c2, BigInteger.One));
            void Edge(BigInteger ca, BigInteger cb, BigInteger da, BigInteger db)
            {
                if (da.Sign * db.Sign < 0) {
                    BigInteger denom = da - db;
                    BigInteger num = ca * denom - (ca - cb) * da;
                    pts.Add((num, denom));
                }
            }
            Edge(c0, c1, d0, d1);
            Edge(c1, c2, d1, d2);
            Edge(c2, c0, d2, d0);
            var min = pts[0];
            var max = pts[0];
            for (int i = 1; i < pts.Count; i++) {
                if (CompareFrac(pts[i].n, pts[i].d, min.n, min.d) < 0) min = pts[i];
                if (CompareFrac(pts[i].n, pts[i].d, max.n, max.d) > 0) max = pts[i];
            }
            return (min.n, min.d, max.n, max.d);
        }

        static bool CheckCoplanarOverlapExact(Vector3d p0, Vector3d p1, Vector3d p2, Vector3d q0, Vector3d q1, Vector3d q2)
        {
            ExactPt[] ep = ToExactScaled(p0, p1, p2, q0, q1, q2);
            var np = CrossExact(Sub(ep[1], ep[0]), Sub(ep[2], ep[0]));
            BigInteger ax = BigInteger.Abs(np.X), ay = BigInteger.Abs(np.Y), az = BigInteger.Abs(np.Z);
            if (ax.IsZero && ay.IsZero && az.IsZero) return false;
            int drop = ax >= ay && ax >= az ? 0 : (ay >= az ? 1 : 2);
            (BigInteger x, BigInteger y) Proj(ExactPt p) => drop == 0 ? (p.Y, p.Z) : (drop == 1 ? (p.X, p.Z) : (p.X, p.Y));

            var a = new[] { Proj(ep[0]), Proj(ep[1]), Proj(ep[2]) };
            var b = new[] { Proj(ep[3]), Proj(ep[4]), Proj(ep[5]) };
            if (Orient2dExact(a[0].x, a[0].y, a[1].x, a[1].y, a[2].x, a[2].y).Sign < 0) (a[1], a[2]) = (a[2], a[1]);
            if (Orient2dExact(b[0].x, b[0].y, b[1].x, b[1].y, b[2].x, b[2].y).Sign < 0) (b[1], b[2]) = (b[2], b[1]);
            if (Orient2dExact(a[0].x, a[0].y, a[1].x, a[1].y, a[2].x, a[2].y).IsZero ||
                Orient2dExact(b[0].x, b[0].y, b[1].x, b[1].y, b[2].x, b[2].y).IsZero)
                return false;

            bool Separates((BigInteger x, BigInteger y)[] tri, (BigInteger x, BigInteger y)[] other)
            {
                for (int i = 0; i < 3; i++) {
                    var u = tri[i];
                    var v = tri[(i + 1) % 3];
                    bool allLe = true;
                    for (int j = 0; j < 3; j++) {
                        if (Orient2dExact(u.x, u.y, v.x, v.y, other[j].x, other[j].y).Sign > 0) {
                            allLe = false;
                            break;
                        }
                    }
                    if (allLe) return true;
                }
                return false;
            }
            return !Separates(a, b) && !Separates(b, a);
        }

        // Returns 0 = none/contact-only, 1 = strict crossing, 2 = coplanar positive-area overlap.
        static int CheckTriPair(Vector3d p0, Vector3d p1, Vector3d p2, Vector3d q0, Vector3d q1, Vector3d q2)
        {
            int sq0 = Orient3dSign(p0, p1, p2, q0);
            int sq1 = Orient3dSign(p0, p1, p2, q1);
            int sq2 = Orient3dSign(p0, p1, p2, q2);
            if (sq0 > 0 && sq1 > 0 && sq2 > 0) return 0;
            if (sq0 < 0 && sq1 < 0 && sq2 < 0) return 0;
            if (sq0 == 0 && sq1 == 0 && sq2 == 0)
                return CheckCoplanarOverlapExact(p0, p1, p2, q0, q1, q2) ? 2 : 0;

            int sp0 = Orient3dSign(q0, q1, q2, p0);
            int sp1 = Orient3dSign(q0, q1, q2, p1);
            int sp2 = Orient3dSign(q0, q1, q2, p2);
            if (sp0 > 0 && sp1 > 0 && sp2 > 0) return 0;
            if (sp0 < 0 && sp1 < 0 && sp2 < 0) return 0;

            bool q0Shared = SamePos(q0, p0) || SamePos(q0, p1) || SamePos(q0, p2);
            bool q1Shared = SamePos(q1, p0) || SamePos(q1, p1) || SamePos(q1, p2);
            bool q2Shared = SamePos(q2, p0) || SamePos(q2, p1) || SamePos(q2, p2);
            int shared = (q0Shared ? 1 : 0) + (q1Shared ? 1 : 0) + (q2Shared ? 1 : 0);
            if (shared >= 2) return 0;

            ExactPt[] ep = ToExactScaled(p0, p1, p2, q0, q1, q2);
            ExactPt A0 = ep[0], A1 = ep[1], A2 = ep[2], B0 = ep[3], B1 = ep[4], B2 = ep[5];
            var np = CrossExact(Sub(A1, A0), Sub(A2, A0));
            var nq = CrossExact(Sub(B1, B0), Sub(B2, B0));
            var dir = CrossExact(np, nq);
            if (dir.X.IsZero && dir.Y.IsZero && dir.Z.IsZero) return 0;

            BigInteger ax = BigInteger.Abs(dir.X), ay = BigInteger.Abs(dir.Y), az = BigInteger.Abs(dir.Z);
            int axis = ax >= ay && ax >= az ? 0 : (ay >= az ? 1 : 2);
            BigInteger Coord(ExactPt p) => axis == 0 ? p.X : (axis == 1 ? p.Y : p.Z);

            BigInteger dp0 = DotExact(Sub(A0, B0), nq), dp1 = DotExact(Sub(A1, B0), nq), dp2 = DotExact(Sub(A2, B0), nq);
            BigInteger dq0 = DotExact(Sub(B0, A0), np), dq1 = DotExact(Sub(B1, A0), np), dq2 = DotExact(Sub(B2, A0), np);

            var (pMinN, pMinD, pMaxN, pMaxD) = IntersectTriPlaneInterval(Coord(A0), Coord(A1), Coord(A2), dp0, dp1, dp2);
            var (qMinN, qMinD, qMaxN, qMaxD) = IntersectTriPlaneInterval(Coord(B0), Coord(B1), Coord(B2), dq0, dq1, dq2);

            bool pMinGtQMin = CompareFrac(pMinN, pMinD, qMinN, qMinD) > 0;
            BigInteger loN = pMinGtQMin ? pMinN : qMinN, loD = pMinGtQMin ? pMinD : qMinD;
            bool pMaxLtQMax = CompareFrac(pMaxN, pMaxD, qMaxN, qMaxD) < 0;
            BigInteger hiN = pMaxLtQMax ? pMaxN : qMaxN, hiD = pMaxLtQMax ? pMaxD : qMaxD;
            int cmp = CompareFrac(loN, loD, hiN, hiD);
            if (cmp < 0) return 1;
            if (cmp == 0 && shared == 0) {
                bool pStraddles = (dp0.Sign > 0 || dp1.Sign > 0 || dp2.Sign > 0) && (dp0.Sign < 0 || dp1.Sign < 0 || dp2.Sign < 0);
                bool qStraddles = (dq0.Sign > 0 || dq1.Sign > 0 || dq2.Sign > 0) && (dq0.Sign < 0 || dq1.Sign < 0 || dq2.Sign < 0);
                if (pStraddles && qStraddles) return 1;
            }
            return 0;
        }

        static double[] SampleDistances(RawMesh src, RawMesh dst, int count, int seed)
        {
            var rng = new Random(seed);
            var cdf = new double[src.TriData.Length];
            double acc = 0;
            for (int i = 0; i < src.TriData.Length; i++) { acc += src.TriData[i].Area; cdf[i] = acc; }
            var dists = new double[count];
            for (int s = 0; s < count; s++) {
                double u = rng.NextDouble() * acc;
                int ti = Array.BinarySearch(cdf, u);
                if (ti < 0) ti = ~ti;
                if (ti >= cdf.Length) ti = cdf.Length - 1;
                double r1 = Math.Sqrt(rng.NextDouble());
                double r2 = rng.NextDouble();
                var td = src.TriData[ti];
                Vector3d p = (1 - r1) * td.A + r1 * (1 - r2) * td.B + r1 * r2 * td.C;
                dists[s] = dst.DistanceToPoint(p, out _);
            }
            Array.Sort(dists);
            return dists;
        }

        static double Percentile(double[] sorted, double p)
        {
            if (sorted.Length == 0) return 0;
            int i = (int)Math.Min(sorted.Length - 1, Math.Max(0, Math.Round(p * (sorted.Length - 1))));
            return sorted[i];
        }
    }
}
