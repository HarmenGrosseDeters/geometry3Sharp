using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Reflection;
using g3;
using geometry3Sharp.Tests;
using gs;

namespace MeshMiteredOffsetBisectorCaps
{
    static class Program
    {
        static DMesh3 MakeSingleSphere(int ev, double radius = 0.6)
        {
            return new Sphere3Generator_NormalizedCube {
                Radius = radius,
                EdgeVertices = ev
            }.Generate().MakeDMesh();
        }

        static DMesh3 MakeOpenWaveSheet(int nx, int ny)
        {
            var m = new DMesh3();
            var v = new int[nx + 1, ny + 1];
            for (int i = 0; i <= nx; ++i) {
                double x = -1.0 + 2.0 * i / nx;
                for (int j = 0; j <= ny; ++j) {
                    double y = -1.0 + 2.0 * j / ny;
                    double z = 0.25 * Math.Sin(Math.PI * x) * Math.Cos(Math.PI * y);
                    v[i, j] = m.AppendVertex(new Vector3d(x, y, z));
                }
            }
            for (int i = 0; i < nx; ++i) {
                for (int j = 0; j < ny; ++j) {
                    m.AppendTriangle(v[i, j], v[i + 1, j], v[i + 1, j + 1]);
                    m.AppendTriangle(v[i, j], v[i + 1, j + 1], v[i, j + 1]);
                }
            }
            return m;
        }

        static DMesh3 MakeTwoSpheres(int ev)
        {
            DMesh3 s1 = MakeSingleSphere(ev, 0.6);
            DMesh3 s2 = MakeSingleSphere(ev, 0.5);
            MeshTransforms.Translate(s2, new Vector3d(0.7, 0.2, 0.1));
            var eb = new ExactMeshBoolean(s1, s2, ExactMeshBoolean.Operations.Union);
            if (!eb.Compute() || eb.Status != ExactMeshBoolean.BooleanStatus.Success)
                throw new InvalidOperationException("union failed: " + eb.Error);
            return eb.Result;
        }

        static DMesh3 MakeIcosphere(int subdivisions, double radius = 0.6)
        {
            double phi = (1.0 + Math.Sqrt(5.0)) * 0.5;
            Vector3d[] raw = {
                new Vector3d(-1,  phi, 0), new Vector3d( 1,  phi, 0), new Vector3d(-1, -phi, 0), new Vector3d( 1, -phi, 0),
                new Vector3d( 0, -1,  phi), new Vector3d( 0,  1,  phi), new Vector3d( 0, -1, -phi), new Vector3d( 0,  1, -phi),
                new Vector3d( phi, 0, -1), new Vector3d( phi, 0,  1), new Vector3d(-phi, 0, -1), new Vector3d(-phi, 0,  1)
            };
            int[,] faces = {
                {0,11,5},{0,5,1},{0,1,7},{0,7,10},{0,10,11},
                {1,5,9},{5,11,4},{11,10,2},{10,7,6},{7,1,8},
                {3,9,4},{3,4,2},{3,2,6},{3,6,8},{3,8,9},
                {4,9,5},{2,4,11},{6,2,10},{8,6,7},{9,8,1}
            };
            var verts = new List<Vector3d>(raw.Length);
            for (int i = 0; i < raw.Length; ++i) verts.Add(raw[i].Normalized * radius);
            var tris = new List<Index3i>(20);
            for (int i = 0; i < 20; ++i) tris.Add(new Index3i(faces[i, 0], faces[i, 1], faces[i, 2]));
            for (int s = 0; s < subdivisions; ++s) {
                var midCache = new Dictionary<(int, int), int>();
                int Mid(int a, int b)
                {
                    var k = a < b ? (a, b) : (b, a);
                    if (midCache.TryGetValue(k, out int id)) return id;
                    id = verts.Count;
                    verts.Add((verts[a] + verts[b]).Normalized * radius);
                    midCache[k] = id;
                    return id;
                }
                var next = new List<Index3i>(tris.Count * 4);
                for (int i = 0; i < tris.Count; ++i) {
                    Index3i f = tris[i];
                    int ab = Mid(f.a, f.b), bc = Mid(f.b, f.c), ca = Mid(f.c, f.a);
                    next.Add(new Index3i(f.a, ab, ca)); next.Add(new Index3i(f.b, bc, ab));
                    next.Add(new Index3i(f.c, ca, bc)); next.Add(new Index3i(ab, bc, ca));
                }
                tris = next;
            }
            var mesh = new DMesh3();
            for (int i = 0; i < verts.Count; ++i) mesh.AppendVertex(verts[i]);
            for (int i = 0; i < tris.Count; ++i) mesh.AppendTriangle(tris[i]);
            return mesh;
        }

        static DMesh3 MakeTorus(int majorSegs, int minorSegs, double majorR = 1.0, double minorR = 0.35)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < majorSegs; ++i) {
                double u = 2.0 * Math.PI * i / majorSegs;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < minorSegs; ++j) {
                    double v = 2.0 * Math.PI * j / minorSegs;
                    double r = majorR + minorR * Math.Cos(v);
                    mesh.AppendVertex(new Vector3d(r * cu, r * su, minorR * Math.Sin(v)));
                }
            }
            for (int i = 0; i < majorSegs; ++i) {
                int i1 = (i + 1) % majorSegs;
                for (int j = 0; j < minorSegs; ++j) {
                    int j1 = (j + 1) % minorSegs;
                    int a = i * minorSegs + j, b = i1 * minorSegs + j, c = i1 * minorSegs + j1, d = i * minorSegs + j1;
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            }
            return mesh;
        }

        static double SignedVolume(DMesh3 m)
        {
            double v = 0.0;
            foreach (int tid in m.TriangleIndices()) {
                Index3i f = m.GetTriangle(tid);
                v += m.GetVertex(f.a).Dot(m.GetVertex(f.b).Cross(m.GetVertex(f.c)));
            }
            return v / 6.0;
        }

        static readonly FieldInfo fEnabled = typeof(MeshMiteredOffset).GetField("BisectorCapsEnabled", BindingFlags.Instance | BindingFlags.NonPublic);
        static readonly FieldInfo fPieces = typeof(MeshMiteredOffset).GetField("BooleanPieces", BindingFlags.Instance | BindingFlags.NonPublic);
        static readonly FieldInfo fPatches = typeof(MeshMiteredOffset).GetField("BooleanPatches", BindingFlags.Instance | BindingFlags.NonPublic);
        static readonly FieldInfo fCapVerts = typeof(MeshMiteredOffset).GetField("BisectorCapVertexCount", BindingFlags.Instance | BindingFlags.NonPublic);

        struct RunStats
        {
            public double Ms;
            public long Pieces;
            public long Patches;
            public int CapVerts;
            public int OutTris;
            public double Vol;
            public string Clean;
            public bool OraclePassed;
            public string OracleSummary;
            public DMesh3 Result;
        }

        static RunStats RunOnce(DMesh3 input, double d, bool? enableCaps, bool checkOracle)
        {
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(input),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = d,
                SafeRounding = true
            };
            if (enableCaps.HasValue) {
                if (fEnabled == null)
                    throw new MissingFieldException(typeof(MeshMiteredOffset).FullName, "BisectorCapsEnabled");
                fEnabled.SetValue(op, enableCaps.Value);
            }
            var sw = Stopwatch.StartNew();
            bool ok = op.Compute();
            sw.Stop();
            if (!ok || op.Status != MeshMiteredOffset.OffsetStatus.Success)
                throw new InvalidOperationException($"offset failed: {op.Status} {op.Error}");
            bool oraclePassed = true;
            string oracleSummary = "";
            if (checkOracle) {
                var rep = MiteredOffsetOracle.CheckSampledContainment(
                    input, op.Result, MeshMiteredOffset.OffsetModes.DoubleSided, d, op.MiterLimit);
                oraclePassed = rep.Passed;
                oracleSummary = rep.FailureSummary;
            }
            return new RunStats {
                Ms = sw.Elapsed.TotalMilliseconds,
                Pieces = fPieces != null ? Convert.ToInt64(fPieces.GetValue(op)) : -1,
                Patches = fPatches != null ? Convert.ToInt64(fPatches.GetValue(op)) : -1,
                CapVerts = fCapVerts != null ? Convert.ToInt32(fCapVerts.GetValue(op)) : -1,
                OutTris = op.Result.TriangleCount,
                Vol = SignedVolume(op.Result),
                Clean = MeshRobustRepair.NotCleanReason(op.Result, true),
                OraclePassed = oraclePassed,
                OracleSummary = oracleSummary,
                Result = op.Result
            };
        }

        static double Median(List<double> xs)
        {
            xs.Sort();
            int n = xs.Count;
            return (n & 1) == 1 ? xs[n / 2] : 0.5 * (xs[n / 2 - 1] + xs[n / 2]);
        }

        static int Main(string[] args)
        {
            int reps = 3;
            bool defaultOnly = false;
            string filter = null;
            for (int i = 0; i < args.Length; ++i) {
                if (args[i] == "--default-only") defaultOnly = true;
                else if (args[i] == "--filter" && i + 1 < args.Length) filter = args[++i];
                else if (int.TryParse(args[i], out int r) && r >= 1) reps = r;
            }

            // JIT warm-up
            DMesh3 warm = MakeTwoSpheres(4);
            RunOnce(warm, 0.02, defaultOnly ? (bool?)null : false, checkOracle: false);
            if (!defaultOnly) RunOnce(warm, 0.02, true, checkOracle: false);

            var cases = new (string name, DMesh3 mesh, double d, int caseReps)[] {
                // No-regression check (#2464 Option C): open sheets stay bit-identical to master
                ("WaveSheet 8x8 d0.05", MakeOpenWaveSheet(8, 8), 0.05, reps),
                ("WaveSheet 16x16 d0.05", MakeOpenWaveSheet(16, 16), 0.05, 1),
                ("WaveSheet 24x24 d0.05", MakeOpenWaveSheet(24, 24), 0.05, 1),
                // Closed smooth gain (#2464 Option C): CubeSphere 8/12/16 DS
                ("CubeSphere ev=8 d0.02", MakeSingleSphere(8, 1.0), 0.02, reps),
                ("CubeSphere ev=12 d0.02", MakeSingleSphere(12, 1.0), 0.02, 1),
                ("CubeSphere ev=16 d0.02", MakeSingleSphere(16, 1.0), 0.02, 1),
                // #2299 two intersecting spheres (ev=4 low-yield gated out; ev=6..12 gain) + smooth manifolds
                ("spheres ev=4 d0.02", MakeTwoSpheres(4), 0.02, reps),
                ("spheres ev=6 d0.02", MakeTwoSpheres(6), 0.02, reps),
                ("spheres ev=8 d0.02", MakeTwoSpheres(8), 0.02, Math.Max(1, reps - 1)),
                ("spheres ev=10 d0.02", MakeTwoSpheres(10), 0.02, 1),
                ("spheres ev=12 d0.02", MakeTwoSpheres(12), 0.02, 1),
                ("icosphere s3 d0.02", MakeIcosphere(3), 0.02, 1),
                ("torus 12x10 d0.02", MakeTorus(12, 10), 0.02, reps),
            };

            if (defaultOnly) {
                Console.WriteLine("| case | input tris | capV | pieces | patches | out tris | ms | vol | clean | oracle |");
                Console.WriteLine("|---|---:|---:|---:|---:|---:|---:|---:|---|---|");
                bool defaultAllOk = true;
                foreach (var c in cases) {
                    if (filter != null && c.name.IndexOf(filter, StringComparison.OrdinalIgnoreCase) < 0) continue;
                    var times = new List<double>();
                    RunStats last = default;
                    for (int r = 0; r < c.caseReps; ++r) {
                        last = RunOnce(c.mesh, c.d, null, checkOracle: r == c.caseReps - 1);
                        times.Add(last.Ms);
                    }
                    if (last.Clean != "" || !last.OraclePassed) defaultAllOk = false;
                    Console.WriteLine($"| {c.name} | {c.mesh.TriangleCount} | {last.CapVerts} | {last.Pieces} | {last.Patches} | {last.OutTris} | {Median(times):F1} | {last.Vol:F8} | {(last.Clean == "" ? "clean" : last.Clean)} | {(last.OraclePassed ? "PASS" : "FAIL: " + last.OracleSummary)} |");
                }
                return defaultAllOk ? 0 : 1;
            }

            Console.WriteLine("| case | input tris | capV | off pieces | on pieces | off patches | on patches | off ms | on ms | speedup | vol relDiff | bit-eq | clean | oracle |");
            Console.WriteLine("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|---|");
            bool allOk = true;
            foreach (var c in cases) {
                if (filter != null && c.name.IndexOf(filter, StringComparison.OrdinalIgnoreCase) < 0) continue;
                var offTimes = new List<double>();
                var onTimes = new List<double>();
                RunStats offLast = default, onLast = default;
                for (int r = 0; r < c.caseReps; ++r) {
                    bool checkO = (r == c.caseReps - 1);
                    if ((r & 1) == 0) {
                        offLast = RunOnce(c.mesh, c.d, false, checkOracle: checkO);
                        onLast = RunOnce(c.mesh, c.d, true, checkOracle: checkO);
                    } else {
                        onLast = RunOnce(c.mesh, c.d, true, checkOracle: checkO);
                        offLast = RunOnce(c.mesh, c.d, false, checkOracle: checkO);
                    }
                    offTimes.Add(offLast.Ms);
                    onTimes.Add(onLast.Ms);
                }
                double offMed = Median(offTimes);
                double onMed = Median(onTimes);
                double relDiff = Math.Abs(onLast.Vol - offLast.Vol) / Math.Abs(offLast.Vol);
                bool bitEq = Invariance.Difference(offLast.Result, onLast.Result) == "";
                bool clean = offLast.Clean == "" && onLast.Clean == "";
                bool oracle = offLast.OraclePassed && onLast.OraclePassed;
                if (!clean || !oracle) allOk = false;
                Console.WriteLine($"| {c.name} | {c.mesh.TriangleCount} | {onLast.CapVerts} | {offLast.Pieces} | {onLast.Pieces} | {offLast.Patches} | {onLast.Patches} | {offMed:F1} | {onMed:F1} | {offMed / Math.Max(1.0, onMed):F2}x | {relDiff:E2} | {(bitEq ? "yes" : "no")} | {(clean ? "clean" : "FAIL")} | {(oracle ? "PASS" : "FAIL")} |");
            }
            return allOk ? 0 : 1;
        }
    }
}
