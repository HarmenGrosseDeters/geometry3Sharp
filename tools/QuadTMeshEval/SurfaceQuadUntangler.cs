// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Probe for issue #2535 (evaluator code only, no library change): surface-only untangle + slide post-pass for a quad mesh whose vertices lie on an
// input surface. Technique family: barrier untangling with a regularised area (Garanzha et al. 2021, "Foldover-free maps in 50 lines of code"),
// vertex-wise minimisation, each move in the tangent plane followed by projection to the input surface (sliding). Topology never changes.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;

static class SurfaceQuadUntangler
{
    public class Result
    {
        public int FoldsBefore, FoldsAfter, Sweeps, SweepsAfterClean, Pinned;
        public double Seconds, MinAreaBefore, MinAreaAfter;
        public string Stop = "";
    }

    [ThreadStatic] static Vector3d[] NV0;
    internal static bool PinDigons = true;
    const double Eps0 = 1e-14; // in units of h^2

    public static Result Run(DPolyMesh m, DMesh3 input, DMeshAABBTree3 tree, double h, double timeLimitS, int maxSweeps = 600)
    {
        var res = new Result();
        var sw = Stopwatch.StartNew();
        int nq = m.FaceCount, nv = m.VertexCount;
        var quads = new int[nq][];
        var star = new List<int>[nv]; // incident quads
        for (int v = 0; v < nv; ++v) star[v] = new List<int>();
        for (int f = 0; f < nq; ++f) {
            quads[f] = m.GetFace(f);
            if (quads[f].Length != 4) { res.Stop = "not_quad"; return res; }
            for (int k = 0; k < 4; ++k) star[quads[f][k]].Add(f);
        }
        double inv = 1.0 / h;
        var pos = new Vector3d[nv];
        for (int v = 0; v < nv; ++v) pos[v] = m.GetVertex(v) * inv;
        var nQuad = new Vector3d[nq];
        NV0 = new Vector3d[nv];
        for (int v = 0; v < nv; ++v) NV0[v] = SurfaceNormalAt(pos[v], input, tree, h);

        res.FoldsBefore = Program.CountDiagFolds(input, m, h);
        res.MinAreaBefore = MinCornerArea(quads, pos, nQuad, input, tree, h, nQuad);
        if (res.FoldsBefore == 0) { res.FoldsAfter = 0; res.MinAreaAfter = res.MinAreaBefore; res.Stop = "no_folds"; res.Seconds = sw.Elapsed.TotalSeconds; return res; }

        // vertices on input creases stay pinned (the layout aligns features with patch boundaries); only vertices near a bad quad move,
        // the ring grows when progress stalls. This keeps the untouched part of the mesh (and the Hausdorff distance) as it was.
        var cdir = new Vector3d[nv];
        var vmode = ClassifyVertices(pos, input, tree, h, cdir);
        res.Pinned = 0; foreach (int b in vmode) if (b == 2) res.Pinned++;
        // valence-2 vertices (two quads sharing both edges) make the quad fold test knife-edge: both quads can only be positive inside a thin lens
        // of the two neighbours. They and their quad neighbours stay where the layout put them (a fold touching them cannot be repaired here).
        if (PinDigons) {
            for (int v = 0; v < nv; ++v) if (star[v].Count == 2) {
                vmode[v] = 2;
                foreach (int f in star[v]) foreach (int w in quads[f]) vmode[w] = 2;
            }
            res.Pinned = 0; foreach (int b in vmode) if (b == 2) res.Pinned++;
        }
        var active = new bool[nv];
        int ring = 1, ringStall = 0;
        ActivateBad(quads, pos, nQuad, active, ring, star);
        int bestFolds = res.FoldsBefore, sinceBest = 0, clean = -1;
        double minArea = res.MinAreaBefore;
        for (int sweep = 0; sweep < maxSweeps; ++sweep) {
            if (sw.Elapsed.TotalSeconds > timeLimitS) { res.Stop = "time_limit"; break; }
            // reference normals of the quads from the surface normals at their vertices (recomputed each sweep)
            minArea = MinCornerArea(quads, pos, nQuad, input, tree, h, nQuad);
            double eps = minArea < 0 ? Math.Sqrt(Eps0 * Eps0 + 0.04 * minArea * minArea) : Eps0;
            for (int v = 0; v < nv; ++v) {
                if (star[v].Count == 0 || vmode[v] == 2 || !active[v]) continue;
                for (int it = 0; it < 2; ++it) MoveVertex(v, star, quads, pos, nQuad, tree, input, h, eps, vmode[v], cdir[v]);
            }
            res.Sweeps = sweep + 1;
            // fold count in the real strict evaluator on the current positions
            for (int v = 0; v < nv; ++v) m.SetVertex(v, pos[v] * h);
            int folds = Program.CountDiagFolds(input, m, h);
            if (Environment.GetEnvironmentVariable("SLIDE_DEBUG") == "2") Console.WriteLine($"  sweep {sweep} folds={folds} minArea={minArea:F4} eps={eps:F4} ring={ring}");
            if (folds < bestFolds) { bestFolds = folds; sinceBest = 0; } else sinceBest++;
            if (folds == 0) {
                if (clean < 0) clean = 0; else clean++;
                // a few more sweeps for margin, then stop
                if (clean >= 5) { res.Stop = "converged"; break; }
            } else if (sinceBest >= 25) {
                if (ring >= 5) { res.Stop = "stuck"; break; }
                ring++; sinceBest = 0;
                ActivateBad(quads, pos, nQuad, active, ring, star);
            }
        }
        if (res.Stop == "") res.Stop = "max_sweeps";
        for (int v = 0; v < nv; ++v) m.SetVertex(v, pos[v] * h);
        res.FoldsAfter = Program.CountDiagFolds(input, m, h);
        if (Environment.GetEnvironmentVariable("SLIDE_DEBUG") == "3") {
            MinCornerArea(quads, pos, nQuad, input, tree, h, nQuad);
            for (int f = 0; f < nq; ++f) {
                var q = quads[f];
                double[] ar = new double[4];
                ar[0] = CornerArea(pos[q[0]], pos[q[1]], pos[q[2]], nQuad[f]); ar[1] = CornerArea(pos[q[0]], pos[q[2]], pos[q[3]], nQuad[f]); ar[2] = ar[3] = 1;
                if (ar.Min() <= 1e-9) {
                    Console.WriteLine($"  quad {f} corner areas {ar[0]:E2} {ar[1]:E2} {ar[2]:E2} {ar[3]:E2} verts {q[0]},{q[1]},{q[2]},{q[3]} modes {vmode[q[0]]}{vmode[q[1]]}{vmode[q[2]]}{vmode[q[3]]} active {active[q[0]]}{active[q[1]]}{active[q[2]]}{active[q[3]]}");
                    var rnd = new Random(1);
                    foreach (int v in q) {
                        double eps2 = Eps0; double e0 = StarEnergy(v, pos[v], star, quads, pos, nQuad, eps2), best = e0; 
                        for (int tr = 0; tr < 4000; ++tr) {
                            double ang = rnd.NextDouble() * 6.2832, len = 0.5 * Math.Pow(rnd.NextDouble(), 3);
                            Vector3d nn = nQuad[star[v][0]];
                            Vector3d t1 = nn.UnitCross(Math.Abs(nn.x) < 0.9 ? Vector3d.AxisX : Vector3d.AxisY); Vector3d t2 = nn.UnitCross(t1);
                            Vector3d c = Project(pos[v] + len * (Math.Cos(ang) * t1 + Math.Sin(ang) * t2), input, tree, h);
                            double e1 = StarEnergy(v, c, star, quads, pos, nQuad, eps2); if (e1 < best) best = e1;
                        }
                        Console.WriteLine($"    vertex {v}: E={e0:G5} bestRandom={best:G5} deg={star[v].Count}");
                    }
                }
            }
        }
        res.SweepsAfterClean = Math.Max(0, clean);
        res.MinAreaAfter = MinCornerArea(quads, pos, nQuad, input, tree, h, nQuad);
        res.Seconds = sw.Elapsed.TotalSeconds;
        return res;
    }

    // marks the vertices of quads with a non-positive corner area and `ring` rings of vertices around them
    static void ActivateBad(int[][] quads, Vector3d[] pos, Vector3d[] nQuad, bool[] active, int ring, List<int>[] star)
    {
        var cur = new HashSet<int>();
        for (int f = 0; f < quads.Length; ++f) {
            bool bad = CornerArea(pos[quads[f][0]], pos[quads[f][1]], pos[quads[f][2]], nQuad[f]) <= 1e-9
                    || CornerArea(pos[quads[f][0]], pos[quads[f][2]], pos[quads[f][3]], nQuad[f]) <= 1e-9;
            if (bad) foreach (int v in quads[f]) cur.Add(v);
        }
        for (int r = 0; r < ring; ++r) {
            var next = new HashSet<int>(cur);
            foreach (int v in cur) foreach (int f in star[v]) foreach (int w in quads[f]) next.Add(w);
            cur = next;
        }
        foreach (int v in cur) active[v] = true;
    }

    // classifies vertices: 0 = free on a smooth surface, 1 = on a straight crease between two faces (slides along it; dir filled), 2 = pinned (corner, 3+ faces)
    internal static int[] ClassifyVertices(Vector3d[] pos, DMesh3 input, DMeshAABBTree3 tree, double h, Vector3d[] dir)
    {
        var mode = new int[pos.Length];
        double tol = 1e-6 * h;
        double cosLim = Math.Cos(25.0 * Math.PI / 180.0);
        for (int v = 0; v < pos.Length; ++v) {
            Vector3d p = pos[v] * h;
            int tid = tree.FindNearestTriangle(p);
            if (tid < 0) continue;
            var cand = new HashSet<int>();
            Index3i tv = input.GetTriangle(tid);
            for (int k = 0; k < 3; ++k) foreach (int t2 in input.VtxTrianglesItr(tv[k])) cand.Add(t2);
            var normals = new List<Vector3d>();
            foreach (int t2 in cand) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                input.GetTriVertices(t2, ref a, ref b, ref c);
                var d = new DistPoint3Triangle3(p, new Triangle3d(a, b, c)); d.Compute();
                if (d.GetSquared() > tol * tol) continue;
                Vector3d n = input.GetTriNormal(t2);
                bool known = false;
                foreach (var m in normals) if (m.Dot(n) >= cosLim) { known = true; break; }
                if (!known) normals.Add(n);
            }
            if (normals.Count <= 1) continue;
            if (normals.Count == 2) {
                Vector3d cr = normals[0].Cross(normals[1]);
                if (cr.Length > 1e-6) { dir[v] = cr / cr.Length; mode[v] = 1; continue; }
            }
            mode[v] = 2;
        }
        return mode;
    }

    internal static double DistToSurface(Vector3d pScaled, DMeshAABBTree3 tree, double h)
    {
        tree.FindNearestTriangle(pScaled * h, out double d2);
        return Math.Sqrt(d2) / h;
    }

    static Vector3d SurfaceNormalAt(Vector3d pScaled, DMesh3 input, DMeshAABBTree3 tree, double h)
    {
        int tid = tree.FindNearestTriangle(pScaled * h);
        if (tid < 0) return Vector3d.AxisZ;
        return input.GetTriNormal(tid);
    }

    // returns the min signed corner area (units h^2) over all quads; fills the quad reference normals
    static double MinCornerArea(int[][] quads, Vector3d[] pos, Vector3d[] nq, DMesh3 input, DMeshAABBTree3 tree, double h, Vector3d[] outN)
    {
        double mn = double.MaxValue;
        for (int f = 0; f < quads.Length; ++f) {
            Vector3d s = Vector3d.Zero;
            for (int k = 0; k < 4; ++k) s += NV0[quads[f][k]]; // normals fixed at the start (the vertices start on their own sheet; keeps thin walls apart)
            double l = s.Length;
            Vector3d sref = l > 1e-12 ? s / l : Vector3d.AxisZ;
            // the evaluator orients each quad by its own normal (sum of the two diagonal triangles); use it when it agrees with the surface
            // (needed at valence-2 vertices, where the two quads of the vertex cannot both be positive against one common normal)
            Vector3d p0 = pos[quads[f][0]], p1 = pos[quads[f][1]], p2 = pos[quads[f][2]], p3 = pos[quads[f][3]];
            Vector3d own = (p1 - p0).Cross(p2 - p0) + (p2 - p0).Cross(p3 - p0);
            double ol = own.Length;
            outN[f] = (ol > 1e-12 && own.Dot(sref) > 0.5 * ol) ? own / ol : sref;
            // the evaluator's fold criterion splits each quad along the diagonal 0-2: both triangles must have the quad's orientation
            double a1 = CornerArea(pos[quads[f][0]], pos[quads[f][1]], pos[quads[f][2]], outN[f]);
            double a2 = CornerArea(pos[quads[f][0]], pos[quads[f][2]], pos[quads[f][3]], outN[f]);
            mn = Math.Min(mn, Math.Min(a1, a2));
        }
        return mn;
    }

    static double CornerArea(Vector3d a, Vector3d b, Vector3d c, Vector3d n) => 0.5 * n.Dot((b - a).Cross(c - a));

    static double CornerEnergy(Vector3d a, Vector3d b, Vector3d c, Vector3d n, double eps)
    {
        Vector3d u = b - a, w = c - a;
        double A = 0.5 * n.Dot(u.Cross(w));
        double Areg = 0.5 * (A + Math.Sqrt(A * A + eps * eps));
        return (u.LengthSquared + w.LengthSquared) / (2.0 * Areg);
    }

    // symmetric triangle distortion (sum of squared edge lengths over regularised area), minimum for an equilateral triangle
    static double TriEnergy(Vector3d a, Vector3d b, Vector3d c, Vector3d n, double eps)
    {
        double A = 0.5 * n.Dot((b - a).Cross(c - a));
        double Areg = 0.5 * (A + Math.Sqrt(A * A + eps * eps));
        return ((b - a).LengthSquared + (c - b).LengthSquared + (a - c).LengthSquared) / (4.0 * Math.Sqrt(3.0) * Areg);
    }

    static double StarEnergy(int v, Vector3d x, List<int>[] star, int[][] quads, Vector3d[] pos, Vector3d[] nQuad, double eps)
    {
        double e = 0;
        foreach (int f in star[v]) {
            int[] q = quads[f];
            Vector3d p0 = q[0] == v ? x : pos[q[0]], p1 = q[1] == v ? x : pos[q[1]], p2 = q[2] == v ? x : pos[q[2]], p3 = q[3] == v ? x : pos[q[3]];
            Vector3d n = nQuad[f];
            e += TriEnergy(p0, p1, p2, n, eps) + TriEnergy(p0, p2, p3, n, eps);
        }
        return e;
    }

    static Vector3d Project(Vector3d pScaled, DMesh3 input, DMeshAABBTree3 tree, double h)
    {
        Vector3d p = pScaled * h;
        int tid = tree.FindNearestTriangle(p);
        if (tid < 0) return pScaled;
        Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
        input.GetTriVertices(tid, ref a, ref b, ref c);
        var dist = new DistPoint3Triangle3(p, new Triangle3d(a, b, c));
        dist.Compute();
        return dist.TriangleClosest / h;
    }

    static void MoveVertex(int v, List<int>[] star, int[][] quads, Vector3d[] pos, Vector3d[] nQuad, DMeshAABBTree3 tree, DMesh3 input, double h, double eps, int mode, Vector3d cdir)
    {
        Vector3d x = pos[v];
        double e0 = StarEnergy(v, x, star, quads, pos, nQuad, eps);
        const double d = 1e-6;
        Vector3d dir;
        if (mode == 1) {
            double g = (StarEnergy(v, x + d * cdir, star, quads, pos, nQuad, eps) - StarEnergy(v, x - d * cdir, star, quads, pos, nQuad, eps)) / (2 * d);
            if (!(Math.Abs(g) > 1e-12) || double.IsNaN(g)) return;
            dir = g > 0 ? -cdir : cdir;
        } else {
            Vector3d nv = Vector3d.Zero;
            foreach (int f in star[v]) nv += nQuad[f];
            if (nv.Length < 1e-12) return;
            nv.Normalize();
            Vector3d t1 = nv.UnitCross(Math.Abs(nv.x) < 0.9 ? Vector3d.AxisX : Vector3d.AxisY);
            Vector3d t2 = nv.UnitCross(t1);
            double g1 = (StarEnergy(v, x + d * t1, star, quads, pos, nQuad, eps) - StarEnergy(v, x - d * t1, star, quads, pos, nQuad, eps)) / (2 * d);
            double g2 = (StarEnergy(v, x + d * t2, star, quads, pos, nQuad, eps) - StarEnergy(v, x - d * t2, star, quads, pos, nQuad, eps)) / (2 * d);
            double gl = Math.Sqrt(g1 * g1 + g2 * g2);
            if (!(gl > 1e-12) || double.IsNaN(gl)) return;
            dir = -(g1 * t1 + g2 * t2) / gl;
        }
        Vector3d nx = SurfaceNormalAt(x, input, tree, h);
        double L = 0.25; // units of h
        for (int ls = 0; ls < 28; ++ls, L *= 0.5) {
            Vector3d cand;
            if (mode == 1) {
                cand = x + L * dir;
                if (DistToSurface(cand, tree, h) > 1e-7) continue; // left the crease line (end of the crease): reject
            } else {
                cand = Project(x + L * dir, input, tree, h);
                // never cross a crease: the surface normal at the new place must stay close to the old one
                if (SurfaceNormalAt(cand, input, tree, h).Dot(nx) < 0.9) continue;
            }
            double e1 = StarEnergy(v, cand, star, quads, pos, nQuad, eps);
            if (e1 < e0 && !double.IsNaN(e1)) { pos[v] = cand; return; }
        }
        // gradient line search found nothing (barrier curvature, non-convex star): deterministic random-direction fallback
        var rnd = new Random(v * 7919 + 13);
        Vector3d bestC = x; double bestE = e0;
        for (int tr = 0; tr < 24; ++tr) {
            double ang = rnd.NextDouble() * 2.0 * Math.PI, len = 0.45 * Math.Pow(rnd.NextDouble(), 2.0);
            Vector3d dd;
            if (mode == 1) dd = (rnd.NextDouble() < 0.5 ? -1.0 : 1.0) * cdir;
            else {
                Vector3d nv = Vector3d.Zero;
                foreach (int f in star[v]) nv += nQuad[f];
                if (nv.Length < 1e-12) return;
                nv.Normalize();
                Vector3d t1 = nv.UnitCross(Math.Abs(nv.x) < 0.9 ? Vector3d.AxisX : Vector3d.AxisY);
                dd = Math.Cos(ang) * t1 + Math.Sin(ang) * nv.UnitCross(t1);
            }
            Vector3d cand;
            if (mode == 1) { cand = x + len * dd; if (DistToSurface(cand, tree, h) > 1e-7) continue; }
            else { cand = Project(x + len * dd, input, tree, h); if (SurfaceNormalAt(cand, input, tree, h).Dot(nx) < 0.9) continue; }
            double e1 = StarEnergy(v, cand, star, quads, pos, nQuad, eps);
            if (e1 < bestE && !double.IsNaN(e1)) { bestE = e1; bestC = cand; }
        }
        pos[v] = bestC;
    }
}
