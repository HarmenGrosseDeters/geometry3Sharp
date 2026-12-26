using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using g3;
using gs;
using geometry3Sharp.Tests;
using Ops = g3.ExactMeshBoolean.Operations;

namespace RoundingLeftoversG8
{
    public sealed class CaseSpec
    {
        public string Id;
        public string Source;        // "generator" or "real"
        public string Family;        // terrain_block, handle_neck, dense_cluster, utm_cluster, crossed_contact, mitered_offset, thingi_rot, thingi_self
        public string Params;        // reproducible parameter string (or model id + op for real models)
        public bool IsCanary;
        public string CanaryRole;    // "section95" or "handle_neck_912" or ""
    }

    public sealed class RunOutcome
    {
        public CaseSpec Spec;
        public ExactMeshBoolean BoolOp;
        public MeshRoundingRepair Repair;
        public DMesh3 RawBeforeRepair;  // SafeRounding = false result (exact rounded mesh S0)
        public bool IsClean;
        public bool HasGeometricDefect; // intersections, degenerate, false contacts, crossed contacts
        public int Intersections, Degenerate, FalseContacts, CrossedContacts, RemovedResolvable, ScaleDisparity;
        public bool EvalLimitReached;
        public double MaxLength, MaxDrift, SmallestRejectedDrift;
        public int FullTriangles, FullVertices;
        public double BooleanWithRepairMs, BooleanNoRepairMs, EstimatedRepairMs;
        public string Note;
    }

    public static class Generators
    {
        static readonly CultureInfo CI = CultureInfo.InvariantCulture;

        /// <summary>Diagnostics only: change the options of the boolean before it runs (one limit lifted at a time).</summary>
        public static Action<ExactMeshBoolean> BeforeCompute;
        public static double RealTimeoutSeconds = 45;
        /// <summary>The trial of #3913 (comment 8085977709): the triangles of a stack pushed apart together, in the order of the exact result.</summary>
        public static void Spread(ExactMeshBoolean b)
        {
            MeshRoundingRepair.SpreadOnThisProcess = true;
            b.RoundingLeftoverCure = true; b.ComputeExactVertices = true;
            var ids = typeof(ExactMeshBoolean).GetField("resultPointId", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic);
            MeshRoundingRepair.SpreadExactSource = () => { MeshRoundingRepair.SpreadExactSource = null; MeshRoundingRepair.SpreadExact(b.ResultExactVertices, (int[])ids.GetValue(b)); };
        }
        /// <summary>Tests only: the loaded models times this (a power of two must give the same result bit for bit).</summary>
        public static double InputScale = 1;

        // ---- 1. Terrain block (MeshRoundingRepairTestsJointSample) ----

        static DMesh3 Block(Func<int, int, double> height, int n, double bottom)
        {
            var m = new DMesh3();
            for (int layer = 0; layer < 2; ++layer)
                for (int y = 0; y <= n; ++y)
                    for (int x = 0; x <= n; ++x)
                        m.AppendVertex(new Vector3d(x, y, layer == 0 ? height(x, y) : bottom));
            int low = (n + 1) * (n + 1);
            Func<int, int, int> id = (x, y) => y * (n + 1) + x;
            for (int y = 0; y < n; ++y)
                for (int x = 0; x < n; ++x) {
                    int a = id(x, y), b = id(x + 1, y), c = id(x + 1, y + 1), d = id(x, y + 1);
                    m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d);
                    m.AppendTriangle(low + a, low + c, low + b); m.AppendTriangle(low + a, low + d, low + c);
                }
            Action<int, int> wall = (a, b) => { m.AppendTriangle(a, low + a, low + b); m.AppendTriangle(a, low + b, b); };
            for (int i = 0; i < n; ++i) {
                wall(id(i, 0), id(i + 1, 0)); wall(id(n, i), id(n, i + 1));
                wall(id(n - i, n), id(n - i - 1, n)); wall(id(0, n - i), id(0, n - i - 1));
            }
            return m;
        }

        static DMesh3 Turned(DMesh3 m, double t, Vector3d shift)
        {
            double c = (1 - t * t) / (1 + t * t), s = 2 * t / (1 + t * t);
            var r = new DMesh3(m);
            foreach (int v in r.VertexIndices()) {
                Vector3d p = r.GetVertex(v);
                r.SetVertex(v, new Vector3d(c * p.x - s * p.y, s * p.x + c * p.y, p.z) + shift);
            }
            return r;
        }

        public static DMesh3[] BuildTerrainBlock(int seed)
        {
            var r = new Random(seed);
            int n = 4 + r.Next(5);
            var z = new double[n + 1, n + 1];
            double amp = 0.3 * r.NextDouble(), sx = r.NextDouble() - .5, sy = r.NextDouble() - .5;
            for (int y = 0; y <= n; ++y)
                for (int x = 0; x <= n; ++x)
                    z[x, y] = Math.Round(100 + sx * x + sy * y + amp * r.NextDouble(), 2);
            DMesh3 ground = Block((x, y) => z[x, y], n, 80);
            double turn = 4 * r.NextDouble() - 2;
            var shift = new Vector3d(r.NextDouble() * 5000, r.NextDouble() * 5000, 0);
            ground = Turned(ground, turn, shift);
            DMesh3 dug = ground;
            int cuts = 3 + r.Next(6);
            for (int k = 0; k < cuts; ++k) {
                double cx = r.NextDouble() * n, cy = r.NextDouble() * n, w = 1 + r.NextDouble() * 4;
                double floor = 99.5 + sx * cx + sy * cy + r.NextDouble() * 0.7, slope = (r.NextDouble() - .5) * .6;
                DMesh3 c = Block((x, y) => 110, 1, 0);
                foreach (int v in c.VertexIndices()) {
                    Vector3d p = c.GetVertex(v);
                    c.SetVertex(v, new Vector3d((p.x - .5) * w, (p.y - .5) * w, p.z > 50 ? 120 : floor + slope * p.x));
                }
                c = Turned(Turned(c, 4 * r.NextDouble() - 2, new Vector3d(cx, cy, 0)), turn, shift);
                var op = new ExactMeshBoolean(dug, c, Ops.Difference);
                if (op.Compute())
                    dug = op.Result;
            }
            return r.Next(2) == 0 ? new[] { ground, dug } : new[] { dug, ground };
        }

        // ---- 2. Wave plates / Handle neck (MeshRoundingRepairTestsHandleNeck / BooleanInputOrder) ----

        static readonly MethodInfo CoreSinM = typeof(ExactMeshBoolean).Assembly.GetType("g3.CoreMathPort.CoreMath").GetMethod("Sin", BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Static);
        static readonly MethodInfo CoreCosM = typeof(ExactMeshBoolean).Assembly.GetType("g3.CoreMathPort.CoreMath").GetMethod("Cos", BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Static);
        static readonly FieldInfo CellGraphMinPatchesF = typeof(ExactMeshBoolean).GetField("CellGraphMinPatches", BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance);
        static double Sn(double x) => (double)CoreSinM.Invoke(null, new object[] { x });
        static double Cs(double x) => (double)CoreCosM.Invoke(null, new object[] { x });
        static void SetCellGraph(ExactMeshBoolean op, int val) => CellGraphMinPatchesF.SetValue(op, val);
        static double Wave(double x, double y) => 0.05 * Sn(3 * x + 1) * Cs(2 * y);
        static double Dome(double x, double y) => 0.05 * ((x - 0.5) * (x - 0.5) + (y - 0.5) * (y - 0.5));
        static readonly Vector3d PlateCenter = new Vector3d(0.5, 0.5, 0);

        static DMesh3 Plate(int n, double t, Func<double, double, double> h, Func<Vector3d, Vector3d> map)
        {
            var m = new DMesh3();
            int N = n + 1;
            var top = new int[N, N];
            var bot = new int[N, N];
            for (int i = 0; i < N; ++i)
                for (int j = 0; j < N; ++j) {
                    double x = (double)i / n, y = (double)j / n, z = h(x, y);
                    Vector3d a = new Vector3d(x, y, z + t / 2), b = new Vector3d(x, y, z - t / 2);
                    top[i, j] = m.AppendVertex(map != null ? map(a) : a);
                    bot[i, j] = m.AppendVertex(map != null ? map(b) : b);
                }
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    m.AppendTriangle(top[i, j], top[i + 1, j], top[i + 1, j + 1]);
                    m.AppendTriangle(top[i, j], top[i + 1, j + 1], top[i, j + 1]);
                    m.AppendTriangle(bot[i, j], bot[i + 1, j + 1], bot[i + 1, j]);
                    m.AppendTriangle(bot[i, j], bot[i, j + 1], bot[i + 1, j + 1]);
                }
            Action<int, int, int, int> wall = (a0, a1, b0, b1) => { m.AppendTriangle(a0, b0, b1); m.AppendTriangle(a0, b1, a1); };
            for (int i = 0; i < n; ++i) {
                wall(top[i, 0], top[i + 1, 0], bot[i, 0], bot[i + 1, 0]);
                wall(top[i + 1, n], top[i, n], bot[i + 1, n], bot[i, n]);
                wall(top[0, i + 1], top[0, i], bot[0, i + 1], bot[0, i]);
                wall(top[n, i], top[n, i + 1], bot[n, i], bot[n, i + 1]);
            }
            return m;
        }

        static Vector3d RotPlate(Vector3d p, double ax, double ay)
        {
            Vector3d q = p - PlateCenter;
            double co = Cs(ax), si = Sn(ax);
            q = new Vector3d(q.x, co * q.y - si * q.z, si * q.y + co * q.z);
            co = Cs(ay); si = Sn(ay);
            q = new Vector3d(co * q.x + si * q.z, q.y, -si * q.x + co * q.z);
            return PlateCenter + q;
        }

        public static DMesh3[] BuildWavePlate(string spec)
        {
            // format: surf,n,dn,t,e,ratio,shift,D|R
            string[] f = spec.Split(',');
            Func<double, double, double> h = f[0] == "dome" ? (Func<double, double, double>)Dome : Wave;
            int n = int.Parse(f[1], CI), dn = int.Parse(f[2], CI);
            double t = double.Parse(f[3], CI), e = double.Parse(f[4], CI);
            double ratio = double.Parse(f[5], CI), shift = double.Parse(f[6], CI);
            bool diff = f[7] == "D";
            Func<Vector3d, Vector3d> sh = p => p + new Vector3d(shift, shift * 0.5, -shift * 0.25);
            DMesh3 coarse = Plate(n, t, h, sh);
            DMesh3 fine = Plate(n + dn, t, h, p => sh(RotPlate(p, e, ratio * e)));
            return diff ? new[] { coarse, fine } : new[] { fine, coarse };
        }

        // ---- 3. Crossed contacts chains (ExactBooleanManySolidsTests.RunChain) ----

        public static (DMesh3 A, DMesh3 B, Ops Op)? BuildChainStep(int seed, int targetStep, int most = 10)
        {
            var r = new Random(unchecked(seed * 7919 + 99));
            int steps = r.Next(3, most + 1), reach = r.Next(3) == 0 ? r.Next(1, 5) : 0;
            var tools = Enumerable.Range(0, steps + 1).Select(_ => BooleanManySolidsCases.Lattice(r, 4)).ToArray();
            if (r.Next(3) == 0) tools = BooleanManySolidsCases.Moved(r, tools);
            if (reach > 0) tools = tools.Select(m => r.Next(2) == 0 ? BooleanManySolidsCases.Nudged(r, m, reach) : m).ToArray();
            int cellGraphFrom = seed % 2 == 0 ? 64 : 1;
            DMesh3 x = tools[0];
            for (int k = 1; k <= steps; ++k) {
                Ops op = new[] { Ops.Union, Ops.Union, Ops.Union, Ops.Difference, Ops.Difference, Ops.Intersection }[r.Next(6)];
                if (r.Next(6) == 0) tools[k] = tools[r.Next(k)];
                if (k == targetStep)
                    return (new DMesh3(x), new DMesh3(tools[k]), op);
                var b = new ExactMeshBoolean(new[] { new DMesh3(x), new DMesh3(tools[k]) }, op);
                SetCellGraph(b, cellGraphFrom);
                if (!b.Compute() || !b.RoundingClean || b.Result.TriangleCount == 0 || ContactEdgeOrder.WrongEdges(b.Result) > 0)
                    return null;
                x = b.Result;
            }
            return null;
        }

        public static (DMesh3 A, DMesh3 B, Ops Op, int Step)? FindChainUncleanStep(int seed, int most = 10)
        {
            var r = new Random(unchecked(seed * 7919 + 99));
            int steps = r.Next(3, most + 1), reach = r.Next(3) == 0 ? r.Next(1, 5) : 0;
            var tools = Enumerable.Range(0, steps + 1).Select(_ => BooleanManySolidsCases.Lattice(r, 4)).ToArray();
            if (r.Next(3) == 0) tools = BooleanManySolidsCases.Moved(r, tools);
            if (reach > 0) tools = tools.Select(m => r.Next(2) == 0 ? BooleanManySolidsCases.Nudged(r, m, reach) : m).ToArray();
            int cellGraphFrom = seed % 2 == 0 ? 64 : 1;
            DMesh3 x = tools[0];
            for (int k = 1; k <= steps; ++k) {
                Ops op = new[] { Ops.Union, Ops.Union, Ops.Union, Ops.Difference, Ops.Difference, Ops.Intersection }[r.Next(6)];
                if (r.Next(6) == 0) tools[k] = tools[r.Next(k)];
                var b = new ExactMeshBoolean(new[] { new DMesh3(x), new DMesh3(tools[k]) }, op) { RoundingConflictSearch = true };
                SetCellGraph(b, cellGraphFrom);
                if (!b.Compute()) return null;
                if (!b.RoundingClean && b.Rounding != null && (b.Rounding.RemainingCrossedContacts > 0 || b.Rounding.RemainingIntersections > 0 || b.Rounding.RemainingDegenerate > 0))
                    return (new DMesh3(x), new DMesh3(tools[k]), op, k);
                if (!b.RoundingClean || b.Result.TriangleCount == 0)
                    return null;
                x = b.Result;
            }
            return null;
        }

        // ---- 4. Mitered offset block (MeshMiteredOffsetDegenerateLeftTests.Block) ----

        public static DMesh3 BuildWavedBlock(int seed)
        {
            var r = new Random(seed * 7919 + 1);
            double U(double a, double b) => a + (b - a) * r.NextDouble();
            int n = r.Next(8, 20), N = n + 1, low = N * N;
            double height = Math.Pow(10, U(-3, -1)), k1 = U(1, 7), k2 = U(1, 7), phase = U(0, 6);
            var m = new DMesh3();
            for (int i = 0; i < low; i++) {
                double x = (double)(i / N) / n, y = (double)(i % N) / n;
                m.AppendVertex(new Vector3d(x, y, .3 + height * (Math.Sin(k1 * x + phase) + Math.Cos(k2 * y))));
            }
            for (int i = 0; i < low; i++)
                m.AppendVertex(new Vector3d((double)(i / N) / n, (double)(i % N) / n, 0));
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++) {
                    int a = i * N + j, b = a + N, c = b + 1, d = a + 1;
                    m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d);
                    m.AppendTriangle(low + a, low + c, low + b); m.AppendTriangle(low + a, low + d, low + c);
                }
            for (int k = 0; k < n; k++)
                foreach (var (a, b) in new[] { (k * N, (k + 1) * N), ((k + 1) * N + n, k * N + n), (k + 1, k), (n * N + k, n * N + k + 1) }) {
                    m.AppendTriangle(low + a, low + b, b); m.AppendTriangle(low + a, b, a);
                }
            var turn = new Quaterniond(new Vector3d(U(-1, 1), U(-1, 1), U(-1, 1)).Normalized, U(0, 360));
            MeshTransforms.Rotate(m, Vector3d.Zero, turn);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, new Vector3d((float)p.x, (float)p.y, (float)p.z));
            }
            return m;
        }

        // ---- 5. Load real mesh (OBJ / STL / OFF) ----

        public static DMesh3 LoadMesh(string path)
        {
            DMesh3 m = ReadMesh(path);
            if (m != null && InputScale != 1) foreach (int v in m.VertexIndices()) m.SetVertex(v, InputScale * m.GetVertex(v));
            return m;
        }

        static DMesh3 ReadMesh(string path)
        {
            var builder = new DMesh3Builder();
            var opts = ReadOptions.Defaults;
            IOReadResult res = StandardMeshReader.ReadFile(path, opts, builder);
            if (res.code != IOCode.Ok || builder.Meshes.Count == 0)
                return null;
            DMesh3 m = builder.Meshes[0];
            for (int i = 1; i < builder.Meshes.Count; ++i)
                MeshEditor.Append(m, builder.Meshes[i]);
            return m;
        }

        public static (DMesh3 A, DMesh3 B) MakeRotatedPair(DMesh3 a)
        {
            DMesh3 b = new DMesh3(a);
            AxisAlignedBox3d bounds = a.CachedBounds;
            MeshTransforms.Rotate(b, bounds.Center, Quaterniond.AxisAngleD(new Vector3d(1, 1, 0).Normalized, 20));
            MeshTransforms.Translate(b, 0.25 * new Vector3d(bounds.Width, bounds.Height, bounds.Depth));
            return (new DMesh3(a), b);
        }

        /// <summary>Two different models: the second scaled to the diagonal of the first, its center moved by a quarter of the first one's box.</summary>
        public static (DMesh3 A, DMesh3 B) MakeModelPair(DMesh3 a, DMesh3 other)
        {
            DMesh3 b = new DMesh3(other);
            AxisAlignedBox3d ba = a.CachedBounds, bb = b.CachedBounds;
            MeshTransforms.Translate(b, -bb.Center);
            MeshTransforms.Scale(b, ba.DiagonalLength / bb.DiagonalLength);
            MeshTransforms.Translate(b, ba.Center + 0.25 * new Vector3d(ba.Width, ba.Height, ba.Depth));
            return (new DMesh3(a), b);
        }

        // ---- Execute any CaseSpec to get its ExactMeshBoolean + MeshRoundingRepair + pre-repair S0 ----

        public static RunOutcome Execute(CaseSpec spec, string thingiDir = null, bool computeRaw = false, bool disableJointSample = false)
        {
            FieldInfo noJsField = typeof(MeshRoundingRepair).GetField("NoJointSampleOnThisThread", BindingFlags.NonPublic | BindingFlags.Static);
            if (disableJointSample) noJsField.SetValue(null, true);
            try {
                ExactMeshBoolean op = null;
                ExactMeshBoolean raw = null;
                System.Threading.CancellationTokenSource cts = null;
                switch (spec.Family) {
                    case "terrain_block": {
                        int seed = int.Parse(spec.Params, CI);
                        DMesh3[] ab = BuildTerrainBlock(seed);
                        op = new ExactMeshBoolean(new DMesh3(ab[0]), new DMesh3(ab[1]), Ops.Difference) {
                            StrictRounding = true, RoundingMaxDisplacement = 1e-6, RoundingConflictSearch = true
                        };
                        if (computeRaw)
                            raw = new ExactMeshBoolean(new DMesh3(ab[0]), new DMesh3(ab[1]), Ops.Difference) { SafeRounding = false };
                        break;
                    }
                    case "handle_neck":
                    case "wave_plate": {
                        DMesh3[] ab = BuildWavePlate(spec.Params);
                        op = new ExactMeshBoolean(new DMesh3(ab[0]), new DMesh3(ab[1]), Ops.Difference) {
                            StrictRounding = true, RoundingConflictSearch = true
                        };
                        if (computeRaw)
                            raw = new ExactMeshBoolean(new DMesh3(ab[0]), new DMesh3(ab[1]), Ops.Difference) { SafeRounding = false };
                        break;
                    }
                    case "dense_cluster": {
                        // params: Family:k:count:seed[:strict]
                        string[] p = spec.Params.Split(':');
                        var fam = (DegenerateFamilies.Family)Enum.Parse(typeof(DegenerateFamilies.Family), p[0]);
                        int k = int.Parse(p[1], CI), count = int.Parse(p[2], CI), seed = int.Parse(p[3], CI);
                        DMesh3 m = DegenerateFamilies.Make(fam, k, seed, count);
                        op = new ExactMeshBoolean(new DMesh3(m), new DMesh3(), Ops.Union) {
                            StrictRounding = true, RoundingConflictSearch = true
                        };
                        if (computeRaw)
                            raw = new ExactMeshBoolean(new DMesh3(m), new DMesh3(), Ops.Union) { SafeRounding = false };
                        break;
                    }
                    case "utm_cluster": {
                        // params: Family:k:count:seed:ulp (ulp=256 or 0)
                        string[] p = spec.Params.Split(':');
                        var fam = (DegenerateFamilies.Family)Enum.Parse(typeof(DegenerateFamilies.Family), p[0]);
                        int k = int.Parse(p[1], CI), count = int.Parse(p[2], CI), seed = int.Parse(p[3], CI);
                        int ulp = p.Length > 4 ? int.Parse(p[4], CI) : 256;
                        Similarity sim = Similarity.ByName("rotated, scale 1e-3, utm");
                        DMesh3 m = Invariance.Transformed(DegenerateFamilies.Make(fam, k, seed, count), sim);
                        op = new ExactMeshBoolean(new DMesh3(m), new DMesh3(), Ops.Union) {
                            StrictRounding = ulp == 0, RoundingUlpFactor = ulp, RoundingConflictSearch = true
                        };
                        if (computeRaw)
                            raw = new ExactMeshBoolean(new DMesh3(m), new DMesh3(), Ops.Union) { SafeRounding = false };
                        break;
                    }
                    case "crossed_contact": {
                        // params: seed:step
                        string[] p = spec.Params.Split(':');
                        int seed = int.Parse(p[0], CI), step = int.Parse(p[1], CI);
                        var built = BuildChainStep(seed, step);
                        if (built == null)
                            return new RunOutcome { Spec = spec, Note = "chain step not reached" };
                        int cellGraphFrom = seed % 2 == 0 ? 64 : 1;
                        op = new ExactMeshBoolean(new[] { new DMesh3(built.Value.A), new DMesh3(built.Value.B) }, built.Value.Op) {
                            RoundingConflictSearch = true
                        };
                        SetCellGraph(op, cellGraphFrom);
                        if (computeRaw) {
                            raw = new ExactMeshBoolean(new[] { new DMesh3(built.Value.A), new DMesh3(built.Value.B) }, built.Value.Op) {
                                SafeRounding = false
                            };
                            SetCellGraph(raw, cellGraphFrom);
                        }
                        break;
                    }
                    case "mitered_offset": {
                        // params: seed:mode:share (e.g. 22300:Inward:0.005)
                        string[] p = spec.Params.Split(':');
                        int seed = int.Parse(p[0], CI);
                        var mode = (MeshMiteredOffset.OffsetModes)Enum.Parse(typeof(MeshMiteredOffset.OffsetModes), p[1]);
                        double share = double.Parse(p[2], CI);
                        DMesh3 m = BuildWavedBlock(seed);
                        var mo = new MeshMiteredOffset { Mesh = m, Mode = mode, Distance = share * m.CachedBounds.DiagonalLength };
                        mo.Compute();
                        if (mo.Status == MeshMiteredOffset.OffsetStatus.Success)
                            return new RunOutcome { Spec = spec, IsClean = true, Note = "offset success" };
                        // Extract internal failing rounding from MeshMiteredOffset if available via reflection
                        var moLast = typeof(MeshMiteredOffset).GetField("lastBoolean", BindingFlags.NonPublic | BindingFlags.Instance);
                        ExactMeshBoolean innerOp = moLast != null ? moLast.GetValue(mo) as ExactMeshBoolean : null;
                        if (innerOp != null && innerOp.Rounding != null) {
                            op = innerOp;
                            // already computed
                            MeshRoundingRepair rr = op.Rounding;
                            int cr = rr.RemainingCrossedContacts - (int)typeof(MeshRoundingRepair).GetField("CrossedAtOpenParts", BindingFlags.NonPublic | BindingFlags.Instance).GetValue(rr);
                            bool hg = rr.RemainingIntersections > 0 || rr.RemainingDegenerate > 0 || rr.RemainingFalseContacts > 0 || cr > 0;
                            return new RunOutcome {
                                Spec = spec, BoolOp = op, Repair = rr, IsClean = rr.IsClean, HasGeometricDefect = hg,
                                Intersections = rr.RemainingIntersections, Degenerate = rr.RemainingDegenerate,
                                FalseContacts = rr.RemainingFalseContacts, CrossedContacts = cr,
                                RemovedResolvable = rr.RemovedResolvable, ScaleDisparity = rr.ScaleDisparity,
                                EvalLimitReached = rr.EvaluationLimitReached, MaxLength = rr.MaxLength, MaxDrift = rr.MaxDrift,
                                SmallestRejectedDrift = rr.SmallestRejectedDrift,
                                FullTriangles = rr.Mesh.TriangleCount, FullVertices = rr.Mesh.VertexCount,
                                Note = mo.Status + " " + mo.Error
                            };
                        }
                        return new RunOutcome { Spec = spec, IsClean = false, Note = mo.Status + " " + mo.Error };
                    }
                    case "thingi_rot":
                    case "thingi_pair":
                    case "thingi_self": {
                        // params: id:Op (e.g. 838003:Difference or 357788:Union), for thingi_pair id,id:Op; a third part is RoundingMaxDisplacement
                        string[] p = spec.Params.Split(':');
                        string[] ids = p[0].Split(',');
                        string id = ids[0];
                        Ops bOp = (Ops)Enum.Parse(typeof(Ops), p[1]);
                        if (string.IsNullOrEmpty(thingiDir))
                            return new RunOutcome { Spec = spec, Note = "no thingiDir" };
                        string file = Directory.GetFiles(thingiDir, id + ".*").FirstOrDefault();
                        if (file == null)
                            return new RunOutcome { Spec = spec, Note = "model file not found: " + id };
                        DMesh3 a = LoadMesh(file), other = null;
                        if (spec.Family == "thingi_pair") {
                            string second = Directory.GetFiles(thingiDir, ids[1] + ".*").FirstOrDefault();
                            other = second == null ? null : LoadMesh(second);
                            if (other == null)
                                return new RunOutcome { Spec = spec, Note = "second model missing: " + ids[1] };
                        }
                        if (a == null)
                            return new RunOutcome { Spec = spec, Note = "load failed: " + id };
                        cts = new System.Threading.CancellationTokenSource(TimeSpan.FromSeconds(RealTimeoutSeconds));
                        if (spec.Family != "thingi_self") {
                            var (ma, mb) = other != null ? MakeModelPair(a, other) : MakeRotatedPair(a);
                            op = new ExactMeshBoolean(ma, mb, bOp) {
                                RoundingConflictSearch = true, AllowOpenMeshes = true,
                                Orientation = ExactMeshBoolean.OrientationModes.AreaMajority,
                                Cancellation = cts.Token
                            };
                            if (computeRaw) {
                                var (ra, rb) = other != null ? MakeModelPair(a, other) : MakeRotatedPair(a);
                                raw = new ExactMeshBoolean(ra, rb, bOp) { SafeRounding = false, AllowOpenMeshes = true, Orientation = ExactMeshBoolean.OrientationModes.AreaMajority };
                            }
                        } else {
                            op = new ExactMeshBoolean(new DMesh3(a), new DMesh3(), Ops.Union) {
                                RoundingConflictSearch = true, AllowOpenMeshes = true,
                                Orientation = ExactMeshBoolean.OrientationModes.AreaMajority,
                                Cancellation = cts.Token
                            };
                            if (computeRaw)
                                raw = new ExactMeshBoolean(new DMesh3(a), new DMesh3(), Ops.Union) { SafeRounding = false, AllowOpenMeshes = true, Orientation = ExactMeshBoolean.OrientationModes.AreaMajority };
                        }
                        break;
                    }
                    default:
                        throw new ArgumentException("Unknown family: " + spec.Family);
                }

                if (spec.Family.StartsWith("thingi_") && spec.Params.Split(':').Length > 2)
                    op.RoundingMaxDisplacement = double.Parse(spec.Params.Split(':')[2], CI);
                BeforeCompute?.Invoke(op);
                var swOp = System.Diagnostics.Stopwatch.StartNew();
                op.Compute();
                swOp.Stop();
                cts?.Dispose();
                double rawMs = 0;
                if (raw != null) {
                    var swRaw = System.Diagnostics.Stopwatch.StartNew();
                    raw.Compute();
                    swRaw.Stop();
                    rawMs = swRaw.Elapsed.TotalMilliseconds;
                }
                double opMs = swOp.Elapsed.TotalMilliseconds;
                MeshRoundingRepair r = op.Rounding;
                if (r == null)
                    return new RunOutcome { Spec = spec, BoolOp = op, BooleanWithRepairMs = opMs, BooleanNoRepairMs = rawMs, Note = "no rounding: " + op.Status + " " + op.Error };
                int crossed = r.RemainingCrossedContacts - (int)typeof(MeshRoundingRepair).GetField("CrossedAtOpenParts", BindingFlags.NonPublic | BindingFlags.Instance).GetValue(r);
                bool hasGeom = r.RemainingIntersections > 0 || r.RemainingDegenerate > 0 || r.RemainingFalseContacts > 0 || crossed > 0;
                return new RunOutcome {
                    Spec = spec,
                    BoolOp = op,
                    Repair = r,
                    RawBeforeRepair = raw?.Result,
                    IsClean = r.IsClean,
                    HasGeometricDefect = hasGeom,
                    Intersections = r.RemainingIntersections,
                    Degenerate = r.RemainingDegenerate,
                    FalseContacts = r.RemainingFalseContacts,
                    CrossedContacts = crossed,
                    RemovedResolvable = r.RemovedResolvable,
                    ScaleDisparity = r.ScaleDisparity,
                    EvalLimitReached = r.EvaluationLimitReached,
                    MaxLength = r.MaxLength,
                    MaxDrift = r.MaxDrift,
                    SmallestRejectedDrift = r.SmallestRejectedDrift,
                    FullTriangles = r.Mesh.TriangleCount,
                    FullVertices = r.Mesh.VertexCount,
                    BooleanWithRepairMs = opMs,
                    BooleanNoRepairMs = rawMs,
                    EstimatedRepairMs = raw != null ? Math.Max(0.0, opMs - rawMs) : -1.0,
                    Note = op.Status + (string.IsNullOrEmpty(op.Error) ? "" : " " + op.Error)
                };
            } finally {
                if (disableJointSample) noJsField.SetValue(null, false);
            }
        }
    }
}
