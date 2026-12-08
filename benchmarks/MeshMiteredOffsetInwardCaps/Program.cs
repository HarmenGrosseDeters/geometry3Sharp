using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Reflection;
using g3;
using gs;

class Program
{
    static DMesh3 FlangedNeedleCone(int slices, float topRadius = 0.01f, float baseRadius = 1.0f, float height = 3.0f)
    {
        var cone = new CappedCylinderGenerator {
            BaseRadius = baseRadius, TopRadius = topRadius, Height = height, Slices = slices
        }.Generate().MakeDMesh();
        var slab = new TrivialBox3Generator {
            Box = new Box3d(new Vector3d(0, -0.15, 0), new Vector3d(1.4, 0.35, 1.4))
        }.Generate().MakeDMesh();
        var eb = new ExactMeshBoolean(cone, slab, ExactMeshBoolean.Operations.Union);
        if (!eb.Compute() || eb.Status != ExactMeshBoolean.BooleanStatus.Success)
            throw new InvalidOperationException("union failed: " + eb.Error);
        return eb.Result;
    }

    static DMesh3 TwoNeedlesOnBox(int slices)
    {
        var box = new TrivialBox3Generator {
            Box = new Box3d(new Vector3d(0, -0.25, 0), new Vector3d(2.2, 0.45, 1.0))
        }.Generate().MakeDMesh();
        var c1 = new CappedCylinderGenerator { BaseRadius = 0.65f, TopRadius = 0.01f, Height = 2.6f, Slices = slices }.Generate().MakeDMesh();
        MeshTransforms.Translate(c1, new Vector3d(-1.0, 0.0, 0));
        var c2 = new CappedCylinderGenerator { BaseRadius = 0.65f, TopRadius = 0.01f, Height = 2.6f, Slices = slices }.Generate().MakeDMesh();
        MeshTransforms.Translate(c2, new Vector3d(1.0, 0.0, 0));
        var u1 = new ExactMeshBoolean(box, c1, ExactMeshBoolean.Operations.Union);
        if (!u1.Compute() || u1.Status != ExactMeshBoolean.BooleanStatus.Success)
            throw new InvalidOperationException("two-needles union1 failed: " + u1.Error);
        var u2 = new ExactMeshBoolean(u1.Result, c2, ExactMeshBoolean.Operations.Union);
        if (!u2.Compute() || u2.Status != ExactMeshBoolean.BooleanStatus.Success)
            throw new InvalidOperationException("two-needles union2 failed: " + u2.Error);
        return u2.Result;
    }

    static DMesh3 SphereWithNeedle(int slices)
    {
        var sph = new Sphere3Generator_NormalizedCube { Radius = 1.2, EdgeVertices = 4 }.Generate().MakeDMesh();
        var cone = new CappedCylinderGenerator { BaseRadius = 0.6f, TopRadius = 0.01f, Height = 2.8f, Slices = slices }.Generate().MakeDMesh();
        MeshTransforms.Translate(cone, new Vector3d(0, 0.8, 0));
        var eb = new ExactMeshBoolean(sph, cone, ExactMeshBoolean.Operations.Union);
        if (!eb.Compute() || eb.Status != ExactMeshBoolean.BooleanStatus.Success)
            throw new InvalidOperationException("sphere+needle union failed: " + eb.Error);
        return eb.Result;
    }

    static double SignedVol(DMesh3 m)
    {
        if (m == null) return 0;
        double v = 0;
        foreach (int tid in m.TriangleIndices()) {
            Index3i t = m.GetTriangle(tid);
            v += m.GetVertex(t.a).Dot(m.GetVertex(t.b).Cross(m.GetVertex(t.c)));
        }
        return v / 6.0;
    }

    static bool HasFieldOrProp(Type t, string name) =>
        t.GetField(name, BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public) != null
        || t.GetProperty(name, BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public) != null;

    static void SetInternal(object obj, string name, object val)
    {
        var t = obj.GetType();
        var f = t.GetField(name, BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public);
        if (f != null) { f.SetValue(obj, val); return; }
        t.GetProperty(name, BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public)?.SetValue(obj, val);
    }

    static T GetInternal<T>(object obj, string name, T fallback = default)
    {
        var t = obj.GetType();
        var f = t.GetField(name, BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public);
        if (f != null) return (T)f.GetValue(obj);
        var p = t.GetProperty(name, BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public);
        return p != null ? (T)p.GetValue(obj) : fallback;
    }

    struct RunResult
    {
        public bool Ok;
        public long Pieces;
        public int Patches;
        public int Caps;
        public double Ms;
        public int OutTris;
        public double Vol;
        public string Clean;
    }

    static RunResult Measure(DMesh3 mesh, double d, bool? enableCaps)
    {
        var op = new MeshMiteredOffset {
            Mesh = mesh,
            Mode = MeshMiteredOffset.OffsetModes.Inward,
            Distance = d
        };
        if (enableCaps.HasValue && HasFieldOrProp(typeof(MeshMiteredOffset), "InwardCapsEnabled"))
            SetInternal(op, "InwardCapsEnabled", enableCaps.Value);
        var sw = Stopwatch.StartNew();
        bool ok = op.Compute();
        sw.Stop();
        return new RunResult {
            Ok = ok,
            Pieces = GetInternal<long>(op, "BooleanPieces", 0L),
            Patches = GetInternal<int>(op, "BooleanPatches", 0),
            Caps = GetInternal<int>(op, "InwardCapCount", 0),
            Ms = sw.Elapsed.TotalMilliseconds,
            OutTris = op.Result != null ? op.Result.TriangleCount : 0,
            Vol = SignedVol(op.Result),
            Clean = op.Result != null ? MeshRobustRepair.NotCleanReason(op.Result, true) : "null"
        };
    }

    static int Main(string[] args)
    {
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        bool defaultOnly = false;
        int repeats = 3;
        string filter = null;
        for (int i = 0; i < args.Length; ++i) {
            if (args[i] == "--default-only") defaultOnly = true;
            else if (args[i] == "--repeats" && i + 1 < args.Length) repeats = int.Parse(args[++i]);
            else if (args[i] == "--filter" && i + 1 < args.Length) filter = args[++i];
        }

        // Warmup JIT
        Measure(FlangedNeedleCone(12), 0.05, null);

        var cases = new List<(string name, DMesh3 mesh, double d, bool runBaseline)> {
            ("flanged_16", FlangedNeedleCone(16), 0.05, true),
            ("flanged_24", FlangedNeedleCone(24), 0.05, true),
            ("flanged_32", FlangedNeedleCone(32), 0.05, true),
            ("flanged_48", FlangedNeedleCone(48), 0.05, false),
            ("flanged_64", FlangedNeedleCone(64), 0.05, false),
            ("two_needles_24", TwoNeedlesOnBox(24), 0.05, true),
            ("sphere_needle_24", SphereWithNeedle(24), 0.05, true),
            ("blunt_control_32", FlangedNeedleCone(32, topRadius: 0.20f), 0.05, true),
        };

        if (defaultOnly) {
            Console.WriteLine($"{"case",-20} | {"caps",4} | {"pieces",9} | {"patches",8} | {"median_ms",10} | {"vol",10} | clean");
            foreach (var (name, mesh, d, _) in cases) {
                if (filter != null && !name.Contains(filter, StringComparison.OrdinalIgnoreCase)) continue;
                var times = new List<double>();
                RunResult last = default;
                for (int r = 0; r < repeats; ++r) {
                    last = Measure(mesh, d, null);
                    times.Add(last.Ms);
                }
                times.Sort();
                double med = times[times.Count / 2];
                Console.WriteLine($"{name,-20} | {last.Caps,4} | {last.Pieces,9} | {last.Patches,8} | {med,10:F1} | {last.Vol,10:F6} | '{last.Clean}'");
                if (!last.Ok || last.Clean != "") return 1;
            }
            return 0;
        }

        Console.WriteLine($"Interleaved A/B (repeats={repeats}, Inward, d=0.05):");
        Console.WriteLine($"{"case",-18} | {"OFF pcs",9} | {"ON pcs",8} | {"pcs_x",6} | {"OFF ms",8} | {"ON ms",8} | {"spd_x",6} | {"vol_rel",9} | clean");
        foreach (var (name, mesh, d, runBase) in cases) {
            if (filter != null && !name.Contains(filter, StringComparison.OrdinalIgnoreCase)) continue;
            var onTimes = new List<double>();
            var offTimes = new List<double>();
            RunResult rOn = default, rOff = default;
            for (int r = 0; r < repeats; ++r) {
                if (runBase && (r % 2 == 0)) { rOff = Measure(mesh, d, false); offTimes.Add(rOff.Ms); }
                rOn = Measure(mesh, d, true); onTimes.Add(rOn.Ms);
                if (runBase && (r % 2 == 1)) { rOff = Measure(mesh, d, false); offTimes.Add(rOff.Ms); }
            }
            onTimes.Sort();
            double medOn = onTimes[onTimes.Count / 2];
            if (runBase) {
                offTimes.Sort();
                double medOff = offTimes[offTimes.Count / 2];
                double relVol = Math.Abs(rOn.Vol - rOff.Vol) / Math.Max(1e-12, Math.Abs(rOff.Vol));
                Console.WriteLine($"{name,-18} | {rOff.Pieces,9} | {rOn.Pieces,8} | {(double)rOff.Pieces / Math.Max(1, rOn.Pieces),5:F2}x | {medOff,8:F1} | {medOn,8:F1} | {medOff / Math.Max(0.1, medOn),5:F2}x | {relVol,9:E2} | '{rOn.Clean}'");
                if (!rOn.Ok || rOn.Clean != "" || !rOff.Ok || rOff.Clean != "" || !(relVol < 1e-5)) return 1;
            } else {
                Console.WriteLine($"{name,-18} | {"(O(n^3))",9} | {rOn.Pieces,8} | {"-",6} | {"-",8} | {medOn,8:F1} | {"-",6} | {"-",9} | '{rOn.Clean}'");
                if (!rOn.Ok || rOn.Clean != "") return 1;
            }
        }
        return 0;
    }
}
