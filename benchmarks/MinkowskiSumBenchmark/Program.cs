using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Threading;
using g3;
using gs;

namespace MinkowskiSumBenchmark
{
    static class Program
    {
        sealed class Options
        {
            public string Dir;
            public string Tool = "cube";
            public double Scale = 0.02;
            public string Mode = "ab"; // single | tree2 | tree8 | ab
            public int MaxTris = 2500;
            public int TimeoutSec = 60;
            public int Limit = 0;
            public bool RepairOpen = false;
            public int Pow2Checks = 3;
            public bool CanariesOnly = false;
            public bool UseDefaults = false;
            public int? MaxPatchHulls = null;
            public long? MaxArrangementPieces = null;
        }

        sealed class RunResult
        {
            public string Status;
            public long Ms;
            public long PartitionMs;
            public long HullsMs;
            public long UnionMs;
            public long Patches;
            public long RawTris;
            public long OutTris;
            public long UnionCalls;
            public long ArrPieces;
            public double ExactVol;
            public double RoundedVol;
            public double RelDiff;
            public double MaxDrift;
            public double MaxSupErr;
            public int MemMismatch;
            public int MemChecked;
            public string Clean;
            public bool ExactInputs;
            public bool SingleExact;
            public string PathName;
            public string Error = "";
        }

        static int Main(string[] args)
        {
            CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
            Options opt = ParseArgs(args);

            var probeDefaults = new ExactMeshMinkowskiSum(null, null);
            int effPatchCap = opt.MaxPatchHulls ?? (opt.UseDefaults ? probeDefaults.MaxPatchHulls : 20000);
            long effPieceCap = opt.MaxArrangementPieces ?? (opt.UseDefaults ? probeDefaults.MaxArrangementPieces : 0);
            Console.WriteLine($"# MinkowskiSumBenchmark (tool={opt.Tool}, scale={opt.Scale}, mode={opt.Mode}, maxTris={opt.MaxTris}, timeoutSec={opt.TimeoutSec}, repairOpen={opt.RepairOpen}, useDefaults={opt.UseDefaults}, maxPatchHulls={effPatchCap}, maxPieces={effPieceCap})");
            Console.WriteLine();

            if (!RunProceduralCanaries(opt.TimeoutSec)) {
                Console.Error.WriteLine("CANARY FAILED — benchmark run invalid.");
                return 2;
            }

            if (opt.CanariesOnly || string.IsNullOrEmpty(opt.Dir))
                return 0;

            if (!Directory.Exists(opt.Dir)) {
                Console.Error.WriteLine($"Input directory not found: {opt.Dir}");
                return 1;
            }

            var files = Directory.GetFiles(opt.Dir, "*.stl")
                .Concat(Directory.GetFiles(opt.Dir, "*.off"))
                .Concat(Directory.GetFiles(opt.Dir, "*.obj"))
                .ToList();

            var loaded = new List<(string name, int tris, DMesh3 mesh)>();
            foreach (string path in files) {
                DMesh3 m = StandardMeshReader.ReadMergedMesh(path);
                if (m == null || m.TriangleCount == 0) {
                    Console.Error.WriteLine($"skipped {Path.GetFileName(path)}: unreadable or empty");
                    continue;
                }
                if (m.TriangleCount <= opt.MaxTris)
                    loaded.Add((Path.GetFileName(path), m.TriangleCount, m));
            }
            loaded.Sort((a, b) => a.tris != b.tris ? a.tris.CompareTo(b.tris) : string.CompareOrdinal(a.name, b.name));
            if (opt.Limit > 0 && loaded.Count > opt.Limit)
                loaded = loaded.Take(opt.Limit).ToList();

            Console.WriteLine();
            Console.WriteLine($"## Real-data run ({loaded.Count} models <= {opt.MaxTris} triangles)");
            Console.WriteLine();
            Console.WriteLine("| Model | Tris | Patches | ArrPieces | Tool | Mode | Status | ms (part/hull/union) | OutTris | Clean | RelDiff | VsSingle | SupErr | Mem | ExactIn | SingleEx | Note |");
            Console.WriteLine("|---|---:|---:|---:|---|---|---|---:|---:|---|---:|---:|---:|---|---|---|---|");

            var singleMs = new List<long>();
            var tree2Ms = new List<long>();
            var tree8Ms = new List<long>();
            var tree2Speedups = new List<double>();
            var tree8Speedups = new List<double>();
            var tree2VolDiffs = new List<double>();
            var tree8VolDiffs = new List<double>();
            int closedTested = 0, openSkipped = 0, inconsistentSkipped = 0, pow2Done = 0;

            foreach (var item in loaded) {
                DMesh3 part = item.mesh;
                if (opt.RepairOpen && (!ExactMeshBoolean.IsWindingClosed(part) || MeshMeasurements.VolumeArea(part, part.TriangleIndices(), part.GetVertex).x < 0)) {
                    var rep = new MeshRobustRepair(new DMesh3(part)) { WrapInput = MeshRobustRepair.InputWraps.None };
                    if (rep.Apply() && rep.Mesh != null && MeshRobustRepair.NotCleanReason(rep.Mesh, true).Length == 0)
                        part = rep.Mesh;
                }

                // Quick pre-classification so open/inconsistent meshes are counted cleanly without tool cost.
                DMesh3 tool = BuildTool(part, opt.Tool, opt.Scale);
                string[] modes = opt.Mode == "ab"
                    ? new[] { "single", "tree2", "tree8" }
                    : new[] { opt.Mode };

                RunResult singleRes = null;
                bool skipRest = false;
                foreach (string mode in modes) {
                    if (skipRest) break;
                    RunResult r = RunOne(part, tool, mode, opt.TimeoutSec, verifyOracles: true, maxPatchHulls: effPatchCap, maxPieces: effPieceCap);
                    string vsSingleStr = "-";
                    if (mode != "single" && singleRes != null && singleRes.Status == "Success" && r.Status == "Success" && singleRes.RoundedVol > 0) {
                        double vd = Math.Abs(r.RoundedVol - singleRes.RoundedVol) / singleRes.RoundedVol;
                        vsSingleStr = $"{vd:E2}";
                        if (mode == "tree2") tree2VolDiffs.Add(vd);
                        else if (mode == "tree8") tree8VolDiffs.Add(vd);
                    }
                    string note = string.IsNullOrEmpty(r.Error) ? "" : r.Error.Replace("|", "/").Replace("\n", " ");
                    Console.WriteLine($"| {item.name} | {item.tris} | {r.Patches} | {r.ArrPieces} | {opt.Tool} | {mode} | {r.Status} | {r.Ms} ({r.PartitionMs}/{r.HullsMs}/{r.UnionMs}) | {r.OutTris} | {r.Clean} | {r.RelDiff:E2} | {vsSingleStr} | {r.MaxSupErr:E2} | {r.MemMismatch}/{r.MemChecked} | {r.ExactInputs} | {r.SingleExact} | {note} |");
                    Console.Out.Flush();

                    if (r.Status == "OpenInput") { openSkipped++; skipRest = true; continue; }
                    if (r.Status == "InconsistentOrientation") { inconsistentSkipped++; skipRest = true; continue; }

                    if (mode == "single") {
                        singleRes = r;
                        if (r.Status == "Success") singleMs.Add(r.Ms);
                    } else if (mode == "tree2" && r.Status == "Success") {
                        tree2Ms.Add(r.Ms);
                        if (singleRes != null && singleRes.Status == "Success" && r.Ms > 0)
                            tree2Speedups.Add((double)singleRes.Ms / r.Ms);
                    } else if (mode == "tree8" && r.Status == "Success") {
                        tree8Ms.Add(r.Ms);
                        if (singleRes != null && singleRes.Status == "Success" && r.Ms > 0)
                            tree8Speedups.Add((double)singleRes.Ms / r.Ms);
                    }
                }

                if (!skipRest) {
                    closedTested++;
                    if (pow2Done < opt.Pow2Checks && singleRes != null && singleRes.Status == "Success") {
                        pow2Done++;
                        bool p2Ok = CheckPow2BitIdentity(part, tool, "single", opt.TimeoutSec);
                        Console.WriteLine($"  pow2 bit-identity ({item.name}): {(p2Ok ? "PASS" : "FAIL")}");
                    }
                }
            }

            Console.WriteLine();
            Console.WriteLine("## Summary");
            Console.WriteLine();
            Console.WriteLine($"- Eligible closed tested: {closedTested}; OpenInput: {openSkipped}; InconsistentOrientation: {inconsistentSkipped}");
            if (singleMs.Count > 0)
                Console.WriteLine($"- SingleArrangement ({singleMs.Count} ok): median {Median(singleMs):F1} ms, max {singleMs.Max()} ms, >20 s: {singleMs.Count(t => t > 20000)}");
            if (tree2Ms.Count > 0)
                Console.WriteLine($"- HierarchicalTree(g=2) ({tree2Ms.Count} ok): median {Median(tree2Ms):F1} ms, max {tree2Ms.Max()} ms, >20 s: {tree2Ms.Count(t => t > 20000)}" +
                    (tree2Speedups.Count > 0 ? $", median speedup vs single: {Median(tree2Speedups):F2}x" : "") +
                    (tree2VolDiffs.Count > 0 ? $", max |V_tree - V_single|/V_single: {tree2VolDiffs.Max():E2}" : ""));
            if (tree8Ms.Count > 0)
                Console.WriteLine($"- HierarchicalTree(g=8) ({tree8Ms.Count} ok): median {Median(tree8Ms):F1} ms, max {tree8Ms.Max()} ms, >20 s: {tree8Ms.Count(t => t > 20000)}" +
                    (tree8Speedups.Count > 0 ? $", median speedup vs single: {Median(tree8Speedups):F2}x" : "") +
                    (tree8VolDiffs.Count > 0 ? $", max |V_tree - V_single|/V_single: {tree8VolDiffs.Max():E2}" : ""));
            return 0;
        }

        static bool RunProceduralCanaries(int timeoutSec)
        {
            Console.WriteLine("## Procedural Canaries");
            Console.WriteLine();
            Console.WriteLine("| Canary | TrisA | Patches | Path | Status | ms | OutTris | Clean | ExactVol == Expected | RelDiff | SupErr | Mem |");
            Console.WriteLine("|---|---:|---:|---|---|---:|---:|---|---|---:|---:|---|");

            // 1. cube ⊕ cube = 8
            DMesh3 c1 = MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1));
            var r1 = RunOne(c1, c1, "single", timeoutSec, verifyOracles: true, expectedNum: new BigInteger(8), expectedDen: BigInteger.One, out bool ex1);
            Console.WriteLine($"| cube+cube | {c1.TriangleCount} | {r1.Patches} | {r1.PathName} | {r1.Status} | {r1.Ms} | {r1.OutTris} | {r1.Clean} | {ex1} | {r1.RelDiff:E2} | {r1.MaxSupErr:E2} | {r1.MemMismatch}/{r1.MemChecked} |");
            if (r1.Status != "Success" || !ex1 || r1.Clean != "clean" || r1.MemMismatch > 0) return false;

            // 2. L-shape ⊕ [0, 0.25]^3 = 325/64
            DMesh3 l1 = MakeLShape();
            DMesh3 smallCube = MakeBox(Vector3d.Zero, new Vector3d(0.25, 0.25, 0.25));
            var r2 = RunOne(l1, smallCube, "single", timeoutSec, verifyOracles: true, expectedNum: new BigInteger(325), expectedDen: new BigInteger(64), out bool ex2);
            Console.WriteLine($"| lshape+cube | {l1.TriangleCount} | {r2.Patches} | {r2.PathName} | {r2.Status} | {r2.Ms} | {r2.OutTris} | {r2.Clean} | {ex2} | {r2.RelDiff:E2} | {r2.MaxSupErr:E2} | {r2.MemMismatch}/{r2.MemChecked} |");
            if (r2.Status != "Success" || !ex2 || r2.Clean != "clean" || r2.MemMismatch > 0) return false;

            // 3. Strictly convex icosphere (320 tris) ⊕ cube (Path 1 fast path)
            DMesh3 icosph = MakeConvexIcosphere(5.0, 2);
            DMesh3 icoCb = BuildTool(icosph, "cube", 0.05);
            var r3i = RunOne(icosph, icoCb, "single", timeoutSec, verifyOracles: true);
            Console.WriteLine($"| icosphere320+cube (5%) | {icosph.TriangleCount} | {r3i.Patches} | {r3i.PathName} | {r3i.Status} | {r3i.Ms} | {r3i.OutTris} | {r3i.Clean} | n/a | {r3i.RelDiff:E2} | {r3i.MaxSupErr:E2} | {r3i.MemMismatch}/{r3i.MemChecked} |");
            if (r3i.Status != "Success" || r3i.PathName != "ConvexConvex" || r3i.Clean != "clean" || r3i.MemMismatch > 0) return false;

            // 4. MESH_OFFSET.md §5.1 comparison: Sphere3Generator_NormalizedCube (300 tris; CubeMapping quads bend ~1 ulp -> BoundaryPatchSweep) ⊕ ico12 at 5% diag
            DMesh3 sph = new Sphere3Generator_NormalizedCube { Radius = 5, EdgeVertices = 6 }.Generate().MakeDMesh();
            if (MeshMeasurements.VolumeArea(sph, sph.TriangleIndices(), sph.GetVertex).x < 0) sph.ReverseOrientation();
            DMesh3 ico = BuildTool(sph, "ico", 0.05);
            var r3 = RunOne(sph, ico, "single", timeoutSec, verifyOracles: true);
            Console.WriteLine($"| sphere300+ico12 (5%, CubeMapping) | {sph.TriangleCount} | {r3.Patches} | {r3.PathName} | {r3.Status} | {r3.Ms} | {r3.OutTris} | {r3.Clean} | n/a | {r3.RelDiff:E2} | {r3.MaxSupErr:E2} | {r3.MemMismatch}/{r3.MemChecked} |");
            if (r3.Status != "Success" || r3.Clean != "clean" || r3.MemMismatch > 0) return false;

            // 5. sphere(300 tris, CubeMapping) ⊕ cube at 5% diag
            DMesh3 cb5 = BuildTool(sph, "cube", 0.05);
            var r4 = RunOne(sph, cb5, "single", timeoutSec, verifyOracles: true);
            Console.WriteLine($"| sphere300+cube (5%, CubeMapping) | {sph.TriangleCount} | {r4.Patches} | {r4.PathName} | {r4.Status} | {r4.Ms} | {r4.OutTris} | {r4.Clean} | n/a | {r4.RelDiff:E2} | {r4.MaxSupErr:E2} | {r4.MemMismatch}/{r4.MemChecked} |");
            return r4.Status == "Success" && r4.Clean == "clean" && r4.MemMismatch == 0;
        }

        static RunResult RunOne(
            DMesh3 a, DMesh3 b, string mode, int timeoutSec, bool verifyOracles,
            int maxPatchHulls = 20000, long maxPieces = 0)
        {
            return RunOne(a, b, mode, timeoutSec, verifyOracles, BigInteger.Zero, BigInteger.One, out _, maxPatchHulls, maxPieces);
        }

        static RunResult RunOne(
            DMesh3 a, DMesh3 b, string mode, int timeoutSec, bool verifyOracles,
            BigInteger expectedNum, BigInteger expectedDen, out bool exactMatches,
            int maxPatchHulls = 20000, long maxPieces = 0)
        {
            exactMatches = false;
            using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(timeoutSec));
            var op = new ExactMeshMinkowskiSum(a, b) {
                Cancellation = cts.Token,
                MaxPatchHulls = maxPatchHulls,
                MaxArrangementPieces = maxPieces
            };
            if (mode == "auto") {
                op.UnionMode = ExactMeshMinkowskiSum.UnionModes.Auto;
            } else if (mode == "single") {
                op.UnionMode = ExactMeshMinkowskiSum.UnionModes.SingleArrangement;
            } else if (mode == "tree2") {
                op.UnionMode = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree;
                op.TreeGroupSize = 2;
            } else {
                op.UnionMode = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree;
                op.TreeGroupSize = 8;
            }

            var sw = Stopwatch.StartNew();
            bool ok = op.Compute();
            sw.Stop();

            long partMs = op.PhaseMilliseconds.TryGetValue("partition", out long p) ? p : 0;
            long hullMs = op.PhaseMilliseconds.TryGetValue("patch_hulls", out long h) ? h : (op.PhaseMilliseconds.TryGetValue("hull", out long h2) ? h2 : 0);
            long unionMs = op.PhaseMilliseconds.TryGetValue("union", out long u) ? u : 0;
            long patches = op.Counts.TryGetValue("patch_count", out long pc) ? pc : 0;
            long rawTris = op.Counts.TryGetValue("raw_triangles_g", out long rt) ? rt : a.TriangleCount;
            long unionCalls = op.Counts.TryGetValue("union_calls", out long uc) ? uc : 0;
            long arrPieces = op.Counts.TryGetValue("arrangement_pieces", out long ap) ? ap : 0;

            var rr = new RunResult {
                Status = ok ? "Success" : op.Status.ToString(),
                Ms = sw.ElapsedMilliseconds,
                PartitionMs = partMs,
                HullsMs = hullMs,
                UnionMs = unionMs,
                Patches = patches,
                RawTris = rawTris,
                UnionCalls = unionCalls,
                ArrPieces = arrPieces,
                PathName = op.ExecutionPath.ToString(),
                ExactInputs = op.ExactInputsToUnion,
                SingleExact = op.HasSingleExactVolume,
                Clean = "-",
                Error = ok ? "" : (op.Error ?? "")
            };

            if (!ok || op.Result == null)
                return rr;

            rr.OutTris = op.Result.TriangleCount;
            rr.ExactVol = op.ExactVolume;
            rr.RoundedVol = op.RoundedVolume;
            rr.RelDiff = op.RoundingVolumeRelativeDifference;
            rr.MaxDrift = op.MaxRoundingDrift;
            if (!expectedNum.IsZero)
                exactMatches = op.ExactVolumeNumerator == expectedNum && op.ExactVolumeDenominator == expectedDen;

            string notClean = MeshRobustRepair.NotCleanReason(op.Result, true);
            rr.Clean = notClean.Length == 0 ? "clean" : notClean;

            if (verifyOracles && notClean.Length == 0) {
                rr.MaxSupErr = ComputeMaxSupportError(a, b, op.Result);
                double diag = op.Result.GetBounds().Diagonal.Length;
                double skip = Math.Max(op.MaxRoundingDrift * 4.0, diag * 2e-4);
                VerifyMembership(a, b, op.Result, skip, 1337, 60, out rr.MemChecked, out rr.MemMismatch);
            }
            return rr;
        }

        static bool CheckPow2BitIdentity(DMesh3 a, DMesh3 b, string mode, int timeoutSec)
        {
            var r0 = RunRaw(a, b, mode, timeoutSec);
            if (r0 == null) return false;
            foreach (int k in new[] { -10, 10 }) {
                double s = ExactPoint3.ScaleB(1.0, k);
                double inv = ExactPoint3.ScaleB(1.0, -k);
                DMesh3 aS = ScaleMesh(a, s);
                DMesh3 bS = ScaleMesh(b, s);
                var rS = RunRaw(aS, bS, mode, timeoutSec);
                if (rS == null || rS.VertexCount != r0.VertexCount || rS.TriangleCount != r0.TriangleCount)
                    return false;
                foreach (int vid in r0.VertexIndices()) {
                    Vector3d u = r0.GetVertex(vid);
                    Vector3d v = rS.GetVertex(vid) * inv;
                    if (BitConverter.DoubleToInt64Bits(u.x) != BitConverter.DoubleToInt64Bits(v.x) ||
                        BitConverter.DoubleToInt64Bits(u.y) != BitConverter.DoubleToInt64Bits(v.y) ||
                        BitConverter.DoubleToInt64Bits(u.z) != BitConverter.DoubleToInt64Bits(v.z))
                        return false;
                }
            }
            return true;
        }

        static DMesh3 RunRaw(DMesh3 a, DMesh3 b, string mode, int timeoutSec)
        {
            using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(timeoutSec));
            var op = new ExactMeshMinkowskiSum(a, b) {
                Cancellation = cts.Token,
                MaxPatchHulls = 20000,
                MaxArrangementPieces = 0,
                UnionMode = mode == "single"
                    ? ExactMeshMinkowskiSum.UnionModes.SingleArrangement
                    : ExactMeshMinkowskiSum.UnionModes.HierarchicalTree
            };
            return op.Compute() ? op.Result : null;
        }

        static DMesh3 ScaleMesh(DMesh3 src, double s)
        {
            var dst = new DMesh3(src, false, MeshComponents.None);
            foreach (int vid in dst.VertexIndices())
                dst.SetVertex(vid, dst.GetVertex(vid) * s);
            return dst;
        }

        static double ComputeMaxSupportError(DMesh3 a, DMesh3 b, DMesh3 res)
        {
            double maxErr = 0.0;
            double goldenAngle = Math.PI * (3.0 - Math.Sqrt(5.0));
            for (int i = 0; i < 64; ++i) {
                double y = 1.0 - (2.0 * i + 1.0) / 64.0;
                double r = Math.Sqrt(Math.Max(0.0, 1.0 - y * y));
                double theta = goldenAngle * i;
                var u = new Vector3d(Math.Cos(theta) * r, y, Math.Sin(theta) * r).Normalized;
                double ha = MaxDot(a, u), hb = MaxDot(b, u), hr = MaxDot(res, u);
                double err = Math.Abs(hr - (ha + hb));
                if (err > maxErr) maxErr = err;
            }
            return maxErr;
        }

        static double MaxDot(DMesh3 m, Vector3d u)
        {
            double best = double.NegativeInfinity;
            foreach (int vid in m.VertexIndices()) {
                double d = u.Dot(m.GetVertex(vid));
                if (d > best) best = d;
            }
            return best;
        }

        static void VerifyMembership(
            DMesh3 solid, DMesh3 tool, DMesh3 res, double skipBand, int seed, int count,
            out int checkedCount, out int mismatches)
        {
            checkedCount = 0;
            mismatches = 0;
            var solidTree = new DMeshAABBTree3(solid, true);
            var toolTree = new DMeshAABBTree3(tool, true);
            var resTree = new DMeshAABBTree3(res, true);

            var comps = new MeshConnectedComponents(solid);
            comps.FindConnectedT();
            var compVerts = new List<Vector3d>();
            foreach (var c in comps.Components)
                compVerts.Add(solid.GetVertex(solid.GetTriangle(c.Indices[0]).a));
            Vector3d toolV = Vector3d.Zero;
            foreach (int vid in tool.VertexIndices()) { toolV = tool.GetVertex(vid); break; }

            AxisAlignedBox3d rb = res.GetBounds();
            Vector3d pad = 0.1 * rb.Diagonal;
            var rng = new Random(seed);
            for (int i = 0; i < count; ++i) {
                var x = new Vector3d(
                    rb.Min.x - pad.x + rng.NextDouble() * (rb.Width + 2 * pad.x),
                    rb.Min.y - pad.y + rng.NextDouble() * (rb.Height + 2 * pad.y),
                    rb.Min.z - pad.z + rng.NextDouble() * (rb.Depth + 2 * pad.z));
                resTree.FindNearestTriangle(x, out double d2);
                if (Math.Sqrt(d2) <= skipBand) continue;
                checkedCount++;

                bool inRes = resTree.IsInside(x);
                bool hit = solidTree.TestIntersection(toolTree, v => x - v);
                if (!hit) {
                    if (solidTree.IsInside(x - toolV)) hit = true;
                    else {
                        for (int ci = 0; ci < compVerts.Count; ++ci) {
                            if (toolTree.IsInside(x - compVerts[ci])) { hit = true; break; }
                        }
                    }
                }
                if (inRes != hit) mismatches++;
            }
        }

        static DMesh3 BuildTool(DMesh3 part, string kind, double relScale)
        {
            double diag = part.GetBounds().Diagonal.Length;
            double r = 0.5 * relScale * diag;
            if (kind == "cube")
                return MakeBox(new Vector3d(-r, -r, -r), new Vector3d(r, r, r));
            if (kind == "tet") {
                var m = new DMesh3();
                int i0 = m.AppendVertex(new Vector3d(r, r, r));
                int i1 = m.AppendVertex(new Vector3d(r, -r, -r));
                int i2 = m.AppendVertex(new Vector3d(-r, r, -r));
                int i3 = m.AppendVertex(new Vector3d(-r, -r, r));
                Vector3d a = m.GetVertex(i0), b = m.GetVertex(i1), c = m.GetVertex(i2), d = m.GetVertex(i3);
                if (ExactPredicates.Orient3d(a, b, c, d) > 0) { int t = i1; i1 = i2; i2 = t; }
                m.AppendTriangle(i0, i1, i2);
                m.AppendTriangle(i0, i3, i1);
                m.AppendTriangle(i1, i3, i2);
                m.AppendTriangle(i2, i3, i0);
                return m;
            }
            // Icosahedron (12 verts, 20 tris)
            double phi = (1.0 + Math.Sqrt(5.0)) * 0.5;
            double norm = r / Math.Sqrt(1.0 + phi * phi);
            var ico = new DMesh3();
            double[,] raw = {
                {-1, phi, 0}, {1, phi, 0}, {-1, -phi, 0}, {1, -phi, 0},
                {0, -1, phi}, {0, 1, phi}, {0, -1, -phi}, {0, 1, -phi},
                {phi, 0, -1}, {phi, 0, 1}, {-phi, 0, -1}, {-phi, 0, 1}
            };
            for (int i = 0; i < 12; ++i)
                ico.AppendVertex(new Vector3d(raw[i, 0] * norm, raw[i, 1] * norm, raw[i, 2] * norm));
            int[,] faces = {
                {0,11,5},{0,5,1},{0,1,7},{0,7,10},{0,10,11},
                {1,5,9},{5,11,4},{11,10,2},{10,7,6},{7,1,8},
                {3,9,4},{3,4,2},{3,2,6},{3,6,8},{3,8,9},
                {4,9,5},{2,4,11},{6,2,10},{8,6,7},{9,8,1}
            };
            for (int i = 0; i < 20; ++i)
                ico.AppendTriangle(faces[i, 0], faces[i, 1], faces[i, 2]);
            if (MeshMeasurements.VolumeArea(ico, ico.TriangleIndices(), ico.GetVertex).x < 0)
                ico.ReverseOrientation();
            return ico;
        }

        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(min.x, min.y, min.z));
            int v1 = m.AppendVertex(new Vector3d(max.x, min.y, min.z));
            int v2 = m.AppendVertex(new Vector3d(max.x, max.y, min.z));
            int v3 = m.AppendVertex(new Vector3d(min.x, max.y, min.z));
            int v4 = m.AppendVertex(new Vector3d(min.x, min.y, max.z));
            int v5 = m.AppendVertex(new Vector3d(max.x, min.y, max.z));
            int v6 = m.AppendVertex(new Vector3d(max.x, max.y, max.z));
            int v7 = m.AppendVertex(new Vector3d(min.x, max.y, max.z));
            m.AppendTriangle(v0, v2, v1); m.AppendTriangle(v0, v3, v2);
            m.AppendTriangle(v4, v5, v6); m.AppendTriangle(v4, v6, v7);
            m.AppendTriangle(v0, v1, v5); m.AppendTriangle(v0, v5, v4);
            m.AppendTriangle(v2, v3, v7); m.AppendTriangle(v2, v7, v6);
            m.AppendTriangle(v0, v4, v7); m.AppendTriangle(v0, v7, v3);
            m.AppendTriangle(v1, v2, v6); m.AppendTriangle(v1, v6, v5);
            return m;
        }

        static DMesh3 MakeLShape()
        {
            var op = new ExactMeshBoolean(
                MakeBox(Vector3d.Zero, new Vector3d(2, 1, 1)),
                MakeBox(new Vector3d(0, 1, 0), new Vector3d(1, 2, 1)),
                ExactMeshBoolean.Operations.Union) { StrictRounding = true };
            op.Compute();
            return op.Result;
        }

        static DMesh3 MakeConvexIcosphere(double radius, int subdivisions)
        {
            double phi = (1.0 + Math.Sqrt(5.0)) * 0.5;
            double scale = radius / Math.Sqrt(1.0 + phi * phi);
            var verts = new List<Vector3d> {
                new Vector3d(-1, phi, 0) * scale,  new Vector3d(1, phi, 0) * scale,
                new Vector3d(-1, -phi, 0) * scale, new Vector3d(1, -phi, 0) * scale,
                new Vector3d(0, -1, phi) * scale,  new Vector3d(0, 1, phi) * scale,
                new Vector3d(0, -1, -phi) * scale, new Vector3d(0, 1, -phi) * scale,
                new Vector3d(phi, 0, -1) * scale,  new Vector3d(phi, 0, 1) * scale,
                new Vector3d(-phi, 0, -1) * scale, new Vector3d(-phi, 0, 1) * scale
            };
            var tris = new List<Index3i> {
                new Index3i(0,11,5), new Index3i(0,5,1),  new Index3i(0,1,7),  new Index3i(0,7,10), new Index3i(0,10,11),
                new Index3i(1,5,9),  new Index3i(5,11,4), new Index3i(11,10,2),new Index3i(10,7,6), new Index3i(7,1,8),
                new Index3i(3,9,4),  new Index3i(3,4,2),  new Index3i(3,2,6),  new Index3i(3,6,8),  new Index3i(3,8,9),
                new Index3i(4,9,5),  new Index3i(2,4,11), new Index3i(6,2,10), new Index3i(8,6,7),  new Index3i(9,8,1)
            };
            for (int s = 0; s < subdivisions; ++s) {
                var midCache = new Dictionary<(int, int), int>();
                int Midpoint(int a, int b)
                {
                    var key = a < b ? (a, b) : (b, a);
                    if (midCache.TryGetValue(key, out int idx)) return idx;
                    Vector3d mid = ((verts[a] + verts[b]) * 0.5).Normalized * radius;
                    idx = verts.Count;
                    verts.Add(mid);
                    midCache[key] = idx;
                    return idx;
                }
                var nextTris = new List<Index3i>(tris.Count * 4);
                foreach (var f in tris) {
                    int ab = Midpoint(f.a, f.b);
                    int bc = Midpoint(f.b, f.c);
                    int ca = Midpoint(f.c, f.a);
                    nextTris.Add(new Index3i(f.a, ab, ca));
                    nextTris.Add(new Index3i(f.b, bc, ab));
                    nextTris.Add(new Index3i(f.c, ca, bc));
                    nextTris.Add(new Index3i(ab, bc, ca));
                }
                tris = nextTris;
            }
            var m = new DMesh3();
            for (int i = 0; i < verts.Count; ++i) m.AppendVertex(verts[i]);
            for (int i = 0; i < tris.Count; ++i) m.AppendTriangle(tris[i].a, tris[i].b, tris[i].c);
            if (MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x < 0) m.ReverseOrientation();
            return m;
        }

        static double Median(List<long> vals)
        {
            var s = vals.OrderBy(x => x).ToList();
            int n = s.Count;
            return (n & 1) == 1 ? s[n / 2] : 0.5 * (s[n / 2 - 1] + s[n / 2]);
        }

        static double Median(List<double> vals)
        {
            var s = vals.OrderBy(x => x).ToList();
            int n = s.Count;
            return (n & 1) == 1 ? s[n / 2] : 0.5 * (s[n / 2 - 1] + s[n / 2]);
        }

        static Options ParseArgs(string[] args)
        {
            var opt = new Options();
            for (int i = 0; i < args.Length; ++i) {
                string a = args[i];
                if (a == "--dir" && i + 1 < args.Length) opt.Dir = args[++i];
                else if (a == "--tool" && i + 1 < args.Length) opt.Tool = args[++i];
                else if (a == "--scale" && i + 1 < args.Length) opt.Scale = double.Parse(args[++i], CultureInfo.InvariantCulture);
                else if (a == "--mode" && i + 1 < args.Length) opt.Mode = args[++i];
                else if (a == "--max-tris" && i + 1 < args.Length) opt.MaxTris = int.Parse(args[++i], CultureInfo.InvariantCulture);
                else if (a == "--timeout-sec" && i + 1 < args.Length) opt.TimeoutSec = int.Parse(args[++i], CultureInfo.InvariantCulture);
                else if (a == "--limit" && i + 1 < args.Length) opt.Limit = int.Parse(args[++i], CultureInfo.InvariantCulture);
                else if (a == "--pow2-checks" && i + 1 < args.Length) opt.Pow2Checks = int.Parse(args[++i], CultureInfo.InvariantCulture);
                else if (a == "--repair-open") opt.RepairOpen = true;
                else if (a == "--canaries-only") opt.CanariesOnly = true;
                else if (a == "--use-defaults") opt.UseDefaults = true;
                else if (a == "--max-patch-hulls" && i + 1 < args.Length) opt.MaxPatchHulls = int.Parse(args[++i], CultureInfo.InvariantCulture);
                else if (a == "--max-pieces" && i + 1 < args.Length) opt.MaxArrangementPieces = long.Parse(args[++i], CultureInfo.InvariantCulture);
            }
            return opt;
        }
    }
}
