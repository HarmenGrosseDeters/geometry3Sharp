using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

// Spike (research track 4): a vertex clearance bound as a guard for ARAP drags, against "solve, then MeshSweepCollision per frame".
//   usage: ArapClearanceGuardProbe sound
//          ArapClearanceGuardProbe run [case=far_bars|far_small|slide_gap|far_bars_coarse] [frames=60] [hops=0] [gamma=0.45] [capFactor=2]
class Bar { public double X, Length = 4, Radius = 0.35; public int Rings = 49, Around = 24; public int First, Count, BottomCap, TopCap; }

static class Gen
{
    public static DMesh3 Bars(List<Bar> bars)
    {
        var m = new DMesh3(MeshComponents.None);
        foreach (var b in bars) {
            b.First = m.MaxVertexID;
            for (int k = 0; k < b.Rings; ++k)
                for (int i = 0; i < b.Around; ++i) {
                    double t = 2 * Math.PI * i / b.Around;
                    m.AppendVertex(new Vector3d(b.X + b.Radius * Math.Cos(t), b.Radius * Math.Sin(t), b.Length * k / (b.Rings - 1)));
                }
            b.BottomCap = m.AppendVertex(new Vector3d(b.X, 0, 0)); b.TopCap = m.AppendVertex(new Vector3d(b.X, 0, b.Length));
            int f = b.First;
            for (int k = 0; k + 1 < b.Rings; ++k)
                for (int i = 0; i < b.Around; ++i) {
                    int i2 = (i + 1) % b.Around, p = f + k * b.Around + i, q = f + k * b.Around + i2, u = f + (k + 1) * b.Around + i, v = f + (k + 1) * b.Around + i2;
                    m.AppendTriangle(p, q, v); m.AppendTriangle(p, v, u);
                }
            for (int i = 0; i < b.Around; ++i) {
                int i2 = (i + 1) % b.Around, top = f + (b.Rings - 1) * b.Around;
                m.AppendTriangle(b.BottomCap, f + i2, f + i); m.AppendTriangle(b.TopCap, top + i, top + i2);
            }
            b.Count = m.MaxVertexID - b.First;
        }
        return m;
    }
    public static int[] Tris(DMesh3 m) { var l = new List<int>(); foreach (var t in m.TriangleIndices()) { var tr = m.GetTriangle(t); l.Add(tr.a); l.Add(tr.b); l.Add(tr.c); } return l.ToArray(); }
    public static Vector3d[] Positions(DMesh3 m) { var p = new Vector3d[m.MaxVertexID]; for (int i = 0; i < p.Length; ++i) p[i] = m.GetVertex(i); return p; }
}

class Case
{
    public DMesh3 Mesh; public Func<double, Dictionary<int, Vector3d>> Handles; public double MaxHandleStep; // per frame, for the cap
}

static class Cases
{
    static IEnumerable<int> EndRings(Bar b, bool bottom, bool top, int rings = 4)
    {
        for (int k = 0; k < rings; ++k)
            for (int i = 0; i < b.Around; ++i) {
                if (bottom) yield return b.First + k * b.Around + i;
                if (top) yield return b.First + (b.Rings - 1 - k) * b.Around + i;
            }
        if (bottom) yield return b.BottomCap; if (top) yield return b.TopCap;
    }

    public static Case Make(string name, int frames)
    {
        var c = new Case();
        if (name == "far_bars" || name == "far_small" || name == "far_bars_coarse") {
            bool coarse = name == "far_bars_coarse";
            var b1 = new Bar { X = 0 }; var b2 = new Bar { X = 20 };
            if (coarse) { b1.Rings = b2.Rings = 13; b1.Around = b2.Around = 8; }
            var mesh = Gen.Bars(new List<Bar> { b1, b2 }); c.Mesh = mesh;
            double theta = name == "far_small" ? 1.0 : 120.0;   // degrees of bending at the top end of bar 1
            var fixedIds = EndRings(b1, true, false).Concat(EndRings(b2, true, true)).ToList();
            var topIds = EndRings(b1, false, true).ToList();
            var centre = new Vector3d(b1.X, 0, b1.Length);
            c.Handles = t => {
                var rot = Matrix3d.AxisAngleD(Vector3d.AxisY, theta * t); var h = new Dictionary<int, Vector3d>();
                foreach (int v in fixedIds) h[v] = mesh.GetVertex(v);
                foreach (int v in topIds) h[v] = centre + rot * (mesh.GetVertex(v) - centre);
                return h;
            };
            c.MaxHandleStep = 1.0 * Math.Sin(theta * Math.PI / 180) * b1.Radius * 2 / frames + 4.0 * theta * Math.PI / 180 / frames;
        } else if (name == "slide_gap") {
            var b1 = new Bar { X = 0 }; var b2 = new Bar { X = 0.72 };   // diameter 0.70, gap 0.02
            var mesh = Gen.Bars(new List<Bar> { b1, b2 }); c.Mesh = mesh;
            var fixedIds = EndRings(b1, true, true).ToList(); var moving = EndRings(b2, true, true).ToList();
            c.Handles = t => {
                var h = new Dictionary<int, Vector3d>();
                foreach (int v in fixedIds) h[v] = mesh.GetVertex(v);
                foreach (int v in moving) h[v] = mesh.GetVertex(v) + new Vector3d(0, 0, 1.0 * t);
                return h;
            };
            c.MaxHandleStep = 1.0 / frames;
        } else if (name == "sphere_dent") {
            var gen = new Sphere3Generator_NormalizedCube { EdgeVertices = 18 }; gen.Generate();
            var mesh = gen.MakeDMesh(); c.Mesh = mesh; double depth = 1.7;
            var fixedIds = new List<int>(); var cap = new List<int>();
            foreach (int v in mesh.VertexIndices()) { var p = mesh.GetVertex(v); if (p.z < -0.85) fixedIds.Add(v); else if (p.z > 0.85) cap.Add(v); }
            c.Handles = t => { var h = new Dictionary<int, Vector3d>(); foreach (int v in fixedIds) h[v] = mesh.GetVertex(v); foreach (int v in cap) h[v] = mesh.GetVertex(v) + new Vector3d(0, 0, -depth * t); return h; };
        } else if (name == "torus_irregular") {
            int nu = 60, nv = 30; var rng = new Random(5); var mesh = new DMesh3(MeshComponents.None);
            for (int i = 0; i < nu; ++i) for (int j = 0; j < nv; ++j) {
                double u = 2 * Math.PI * (i + 0.6 * (rng.NextDouble() - 0.5)) / nu, v = 2 * Math.PI * (j + 0.6 * (rng.NextDouble() - 0.5)) / nv;
                double rad = 0.5 * (1 + 0.15 * (rng.NextDouble() - 0.5));
                mesh.AppendVertex(new Vector3d((1.5 + rad * Math.Cos(v)) * Math.Cos(u), (1.5 + rad * Math.Cos(v)) * Math.Sin(u), rad * Math.Sin(v)));
            }
            for (int i = 0; i < nu; ++i) for (int j = 0; j < nv; ++j) {
                int a = i * nv + j, b = ((i + 1) % nu) * nv + j, cc = ((i + 1) % nu) * nv + (j + 1) % nv, d = i * nv + (j + 1) % nv;
                if (rng.Next(2) == 0) { mesh.AppendTriangle(a, b, cc); mesh.AppendTriangle(a, cc, d); } else { mesh.AppendTriangle(a, b, d); mesh.AppendTriangle(b, cc, d); }
            }
            c.Mesh = mesh; var fixedIds = new List<int>(); var lift = new List<int>();
            for (int i = 0; i < nu; ++i) for (int j = 0; j < nv; ++j) { if (i < 4 || i >= nu - 3) fixedIds.Add(i * nv + j); else if (i >= nu / 2 - 2 && i <= nu / 2 + 2) lift.Add(i * nv + j); }
            c.Handles = t => { var h = new Dictionary<int, Vector3d>(); foreach (int v in fixedIds) h[v] = mesh.GetVertex(v); foreach (int v in lift) h[v] = mesh.GetVertex(v) + new Vector3d(0, 0, 2.2 * t); return h; };
        } else throw new ArgumentException(name);
        return c;
    }
}

static class Sound
{
    // Random bounded moves and adversarial moves against the exact pairwise oracle (pairs without a shared vertex).
    public static int Run()
    {
        int failures = 0;
        foreach (double gamma in new[] { 0.45, 0.55 }) {
            int trials = 0, bad = 0, badAdv = 0, advTrials = 0;
            var rng = new Random(12345);
            for (int cfg = 0; cfg < 6000; ++cfg) {
                // soup of 5 triangles with private vertices, placed so that they do not intersect at the start
                var pos = new Vector3d[15]; var tri = new int[15];
                for (int i = 0; i < 15; ++i) { pos[i] = new Vector3d(rng.NextDouble(), rng.NextDouble(), rng.NextDouble()); tri[i] = i; }
                if (AnyIntersect(pos, tri)) continue;
                HashSet<int>[] near = null;
                var bd = Clearance.Compute(pos, tri, near, gamma, 1e9);
                for (int s = 0; s < 200; ++s) {
                    var x = (Vector3d[])pos.Clone();
                    for (int i = 0; i < 15; ++i) { Vector3d d; do d = new Vector3d(rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1); while (d.LengthSquared > 1 || d.LengthSquared == 0); x[i] += d.Normalized * bd.B[i] * (1 - 1e-6); }
                    ++trials; if (AnyIntersect(x, tri)) ++bad;
                }
                // adversarial: the closest vertex-triangle stencil, all four vertices move towards each other by their bounds
                double best = double.MaxValue; int by = -1, bt = -1; Vector3d bq = default;
                for (int t = 0; t < 5; ++t) for (int y = 0; y < 15; ++y) {
                    if (y / 3 == t) continue; var p = pos[y]; var tr = new Triangle3d(pos[3 * t], pos[3 * t + 1], pos[3 * t + 2]); Vector3d q, bc;
                    double d = DistPoint3Triangle3.DistanceSqr(ref p, ref tr, out q, out bc); if (d < best) { best = d; by = y; bt = t; bq = q; }
                }
                if (by >= 0 && best > 0) {
                    var x = (Vector3d[])pos.Clone(); var dir = (bq - pos[by]).Normalized;
                    x[by] += dir * bd.B[by] * (1 - 1e-6);
                    for (int k = 0; k < 3; ++k) x[3 * bt + k] -= dir * bd.B[3 * bt + k] * (1 - 1e-6);
                    ++advTrials; if (AnyIntersect(x, tri)) ++badAdv;
                }
            }
            Console.WriteLine($"soup gamma={gamma}: random {bad}/{trials} intersecting, adversarial {badAdv}/{advTrials}");
            if (gamma < 0.5) failures += bad + badAdv; else if (badAdv == 0) { Console.WriteLine("MUTANT SURVIVED: gamma=0.55 not caught"); ++failures; }
        }
        // connected meshes: two coarse bars close together, oracle over pairs without a shared vertex, random moves
        foreach (var hops in new[] { 0 }) {
            var b1 = new Bar { X = 0, Rings = 13, Around = 8 }; var b2 = new Bar { X = 0.8, Rings = 13, Around = 8 };
            var mesh = Gen.Bars(new List<Bar> { b1, b2 }); var tri = Gen.Tris(mesh); var pos = Gen.Positions(mesh);
            var near = hops == 0 ? null : Clearance.NearSets(pos.Length, tri, hops); var rng = new Random(7); int bad = 0, trials = 0;
            var bd = Clearance.Compute(pos, tri, near, 0.45, 1e9);
            Console.WriteLine($"bars: n={pos.Length} start intersecting (no shared vertex)={AnyIntersect(pos, tri)} minB={bd.B.Min():G3} maxB={bd.B.Max():G3}");
            for (int s = 0; s < 300; ++s) {
                var x = (Vector3d[])pos.Clone();
                for (int i = 0; i < x.Length; ++i) { Vector3d d; do d = new Vector3d(rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1); while (d.LengthSquared > 1 || d.LengthSquared == 0); x[i] += d.Normalized * bd.B[i] * (1 - 1e-6); }
                ++trials; if (AnyIntersect(x, tri)) ++bad;
            }
            Console.WriteLine($"bars hops={hops}: random {bad}/{trials} intersecting");
            failures += bad;
        }
        Console.WriteLine(failures == 0 ? "SOUND: 0 failures, mutant caught" : $"FAILURES: {failures}");
        return failures == 0 ? 0 : 1;
    }

    // exact oracle: any two triangles without a shared vertex that intersect (closed)
    public static bool AnyIntersect(Vector3d[] pos, int[] tri)
    {
        int nt = tri.Length / 3;
        for (int i = 0; i < nt; ++i)
            for (int j = i + 1; j < nt; ++j) {
                bool shared = false;
                for (int a = 0; a < 3 && !shared; ++a) for (int b = 0; b < 3; ++b) if (tri[3 * i + a] == tri[3 * j + b]) { shared = true; break; }
                if (shared) continue;
                var A = new Triangle3d(pos[tri[3 * i]], pos[tri[3 * i + 1]], pos[tri[3 * i + 2]]);
                var B = new Triangle3d(pos[tri[3 * j]], pos[tri[3 * j + 1]], pos[tri[3 * j + 2]]);
                if (ExactTriangleIntersection.Intersects(ref A, ref B)) return true;
            }
        return false;
    }
}

class Program
{
    static double[] Prof = new double[3];
    static double Fld(object o, string n) { var f = o.GetType().GetField(n, System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance); return f == null ? double.NaN : (double)f.GetValue(o); }
    static MeshSweepStatus Sweep(DMesh3 cur, Vector3d[] start, Vector3d[] end, out long pairs)
    {
        for (int i = 0; i < start.Length; ++i) cur.SetVertex(i, start[i]);
        var sw = new MeshSweepCollision(cur, end) { Parallel = false };
        var st = sw.Compute(); pairs = sw.CandidatePairCount;
        Prof[0] += Fld(sw, "PrepareSeconds"); Prof[1] += Fld(sw, "CandidateSeconds"); Prof[2] += Fld(sw, "PairsSeconds");
        return st;
    }

    static int Main(string[] args)
    {
        if (args.Length > 0 && args[0] == "sound") return Sound.Run();
        string name = "far_bars"; int frames = 60, hops = 0; double gamma = 0.45, radiusEdges = 1, density = 0;
        foreach (var a in args.Skip(1)) {
            var kv = a.Split('=');
            if (kv[0] == "case") name = kv[1]; else if (kv[0] == "frames") frames = int.Parse(kv[1]); else if (kv[0] == "hops") hops = int.Parse(kv[1]);
            else if (kv[0] == "gamma") gamma = double.Parse(kv[1]); else if (kv[0] == "density") density = double.Parse(kv[1]); else if (kv[0] == "radius") radiusEdges = double.Parse(kv[1]);
        }
        var cs = Cases.Make(name, frames); var mesh = cs.Mesh; int n = mesh.MaxVertexID; var tri = Gen.Tris(mesh);
        Console.WriteLine($"case={name} n={n} triangles={tri.Length / 3} frames={frames} hops={hops} gamma={gamma} radiusEdges={radiusEdges}");
        if (MeshRepairMetrics.HasSelfIntersections(mesh)) { Console.WriteLine("start mesh intersects"); return 2; }
        // ARAP path (identical for both methods); with density=<edges> the frame count is doubled until the median over frames of the
        // largest vertex displacement of the frame is at most that many mean edge lengths
        double meanEdge = 0; { int ec = 0; foreach (int e in mesh.EdgeIndices()) { var ev = mesh.GetEdgeV(e); meanEdge += (mesh.GetVertex(ev.a) - mesh.GetVertex(ev.b)).Length; ++ec; } meanEdge /= ec; }
        List<Vector3d[]> states; double arapSec, maxStep, medStep;
        while (true) {
            var solver = new ArapMeshDeformer(mesh) { Options = { MaxIterations = 200 } };
            var prep = solver.Prepare(cs.Handles(1).Keys);
            states = new List<Vector3d[]> { Gen.Positions(mesh) }; Dictionary<int, Vector3d> prev = null; var arap = Stopwatch.StartNew();
            for (int k = 1; k <= frames; ++k) {
                var res = solver.Solve(prep, cs.Handles((double)k / frames), prev);
                if (res.Mesh == null) { Console.WriteLine($"arap failed {res.Status} at frame {k}"); return 3; }
                prev = new Dictionary<int, Vector3d>(); var st = new Vector3d[n];
                foreach (int v in res.Mesh.VertexIndices()) { st[v] = res.Mesh.GetVertex(v); prev[v] = st[v]; }
                states.Add(st);
            }
            arapSec = arap.Elapsed.TotalSeconds;
            var per = new List<double>(); maxStep = 0;
            for (int k = 1; k <= frames; ++k) { double m = 0; for (int i = 0; i < n; ++i) m = Math.Max(m, (states[k][i] - states[k - 1][i]).Length); per.Add(m); maxStep = Math.Max(maxStep, m); }
            per.Sort(); medStep = per[per.Count / 2];
            if (density <= 0 || medStep <= density * meanEdge) break;
            int next = frames * 2; if (medStep > 4 * density * meanEdge) next = (int)Math.Ceiling(frames * medStep / (density * meanEdge) / 2) * 2; frames = next;
            Console.WriteLine($"median step {medStep:G3} = {medStep / meanEdge:F2} mean edges > {density}: frames -> {frames}");
        }
        Console.WriteLine($"frames={frames} arap {arapSec:F2}s, median per-frame largest displacement {medStep:G3} ({medStep / meanEdge:F2} mean edges), maximum {maxStep:G3} ({maxStep / meanEdge:F2})");
        var cur = new DMesh3(mesh);
        // baseline
        double bestBase = double.MaxValue; int stopBase = frames; long basePairs = 0;
        for (int rep = 0; rep < 3; ++rep) {
            var sw = Stopwatch.StartNew(); int stop = frames; basePairs = 0; Prof[0] = Prof[1] = Prof[2] = 0;
            for (int k = 1; k <= frames; ++k) { long p; var st = Sweep(cur, states[k - 1], states[k], out p); basePairs += p; if (st != MeshSweepStatus.NoCollision) { stop = k - 1; break; } }
            bestBase = Math.Min(bestBase, sw.Elapsed.TotalSeconds); stopBase = stop;
        }
        var profBase = (double[])Prof.Clone();
        { var near0 = hops == 0 ? null : Clearance.NearSets(n, tri, hops); var b0 = Clearance.Compute(states[0], tri, near0, gamma, radiusEdges); var q = b0.B.Select(x => x / meanEdge).OrderBy(x => x).ToArray();
          Console.WriteLine($"initial bound / mean edge: min {q[0]:G2}, 1% {q[q.Length / 100]:G2}, 10% {q[q.Length / 10]:G2}, median {q[q.Length / 2]:G2}, max {q[q.Length - 1]:G2}"); }
        // guard
        var near = hops == 0 ? null : Clearance.NearSets(n, tri, hops);
        double bestGuard = double.MaxValue; int stopG = 0, cert = 0, fallback = 0, refresh = 0; double tBounds = 0, tCheck = 0, tSweep = 0, tVf = 0, tEe = 0; long vf = 0, ee = 0; var certified = new List<int>();
        for (int rep = 0; rep < 3; ++rep) {
            var total = Stopwatch.StartNew(); Bounds bd = null; int stop = frames; cert = fallback = refresh = 0; tBounds = tCheck = tSweep = tVf = tEe = 0; vf = ee = 0; certified.Clear();
            for (int k = 1; k <= frames; ++k) {
                var A = states[k - 1]; var X = states[k]; int ex; bool ok = false;
                var sc = Stopwatch.StartNew();
                if (bd != null) ok = Clearance.Within(X, bd, out ex);
                tCheck += sc.Elapsed.TotalSeconds;
                if (!ok) {
                    if (bd == null || !ReferenceEquals(bd.Ref, A)) { bd = Clearance.Compute(A, tri, near, gamma, radiusEdges); ++refresh; tBounds += bd.Seconds; tVf += bd.VfSeconds; tEe += bd.EeSeconds; vf += bd.VfPairs; ee += bd.EePairs; }
                    sc.Restart(); ok = Clearance.Within(X, bd, out ex); tCheck += sc.Elapsed.TotalSeconds;
                }
                if (ok) { ++cert; certified.Add(k); continue; }
                ++fallback; sc.Restart(); long p; var st = Sweep(cur, A, X, out p); tSweep += sc.Elapsed.TotalSeconds;
                if (st != MeshSweepStatus.NoCollision) { stop = k - 1; break; }
            }
            bestGuard = Math.Min(bestGuard, total.Elapsed.TotalSeconds); stopG = stop;
        }
        // validations (outside the timing)
        int disagree = 0; long dummy;
        foreach (int k in certified) if (k <= stopBase && Sweep(cur, states[k - 1], states[k], out dummy) != MeshSweepStatus.NoCollision) ++disagree;
        var fin = new DMesh3(mesh); for (int i = 0; i < n; ++i) fin.SetVertex(i, states[stopG][i]);
        bool finalClean = !MeshRepairMetrics.HasSelfIntersections(fin);
        Console.WriteLine($"baseline: {bestBase * 1000:F1} ms (stop frame {stopBase}, {basePairs} candidate pairs); sweep profile of the last repetition: prepare {profBase[0] * 1000:F0} ms, candidate collection {profBase[1] * 1000:F0} ms, pairs total (incl. collection) {profBase[2] * 1000:F0} ms");
        Console.WriteLine($"guard   : {bestGuard * 1000:F1} ms (stop frame {stopG}); certified {cert}, sweeps {fallback}, bound refreshes {refresh}; bounds {tBounds * 1000:F1} ms [VF {tVf * 1000:F1}, EE {tEe * 1000:F1}] ({vf} VF + {ee} EE pairs), checks {tCheck * 1000:F1} ms, sweeps {tSweep * 1000:F1} ms");
        Console.WriteLine($"saving  : {100 * (1 - bestGuard / bestBase):F1} %   same stop frame: {stopBase == stopG}   certified frames disagreeing with the sweep: {disagree}   final state clean (exact): {finalClean}");
        return stopBase == stopG && disagree == 0 && finalClean ? 0 : 4;
    }
}
