// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using g3;
using gs;

namespace SweptVolumeBenchmark
{
    class Program
    {
        sealed class BenchCase
        {
            public string Name;
            public DMesh3 Tool;
            public List<Vector3d> Path;
            public int BatchSize;
        }

        static DMesh3 MakeBox(double minX, double minY, double minZ, double maxX, double maxY, double maxZ)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(minX, minY, minZ));
            int v1 = m.AppendVertex(new Vector3d(maxX, minY, minZ));
            int v2 = m.AppendVertex(new Vector3d(maxX, maxY, minZ));
            int v3 = m.AppendVertex(new Vector3d(minX, maxY, minZ));
            int v4 = m.AppendVertex(new Vector3d(minX, minY, maxZ));
            int v5 = m.AppendVertex(new Vector3d(maxX, minY, maxZ));
            int v6 = m.AppendVertex(new Vector3d(maxX, maxY, maxZ));
            int v7 = m.AppendVertex(new Vector3d(minX, maxY, maxZ));
            m.AppendTriangle(v0, v2, v1); m.AppendTriangle(v0, v3, v2);
            m.AppendTriangle(v4, v5, v6); m.AppendTriangle(v4, v6, v7);
            m.AppendTriangle(v0, v1, v5); m.AppendTriangle(v0, v5, v4);
            m.AppendTriangle(v2, v3, v7); m.AppendTriangle(v2, v7, v6);
            m.AppendTriangle(v3, v0, v4); m.AppendTriangle(v3, v4, v7);
            m.AppendTriangle(v1, v2, v6); m.AppendTriangle(v1, v6, v5);
            return m;
        }

        static DMesh3 MakeCylinder(int slices, double radius, double height)
        {
            var m = new DMesh3();
            var bot = new int[slices];
            var top = new int[slices];
            for (int i = 0; i < slices; ++i) {
                double ang = 2.0 * Math.PI * i / slices;
                double x = radius * Math.Cos(ang);
                double y = radius * Math.Sin(ang);
                bot[i] = m.AppendVertex(new Vector3d(x, y, 0.0));
                top[i] = m.AppendVertex(new Vector3d(x, y, height));
            }
            int cBot = m.AppendVertex(new Vector3d(0, 0, 0));
            int cTop = m.AppendVertex(new Vector3d(0, 0, height));
            for (int i = 0; i < slices; ++i) {
                int j = (i + 1) % slices;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
                m.AppendTriangle(cBot, bot[j], bot[i]);
                m.AppendTriangle(cTop, top[i], top[j]);
            }
            return m;
        }

        static DMesh3 MakeLBracket()
        {
            Vector2d[] poly = {
                new Vector2d(0, 0), new Vector2d(1.0, 0), new Vector2d(1.0, 0.5),
                new Vector2d(0.5, 0.5), new Vector2d(0.5, 1.0), new Vector2d(0, 1.0)
            };
            int n = poly.Length;
            var m = new DMesh3();
            var bot = new int[n];
            var top = new int[n];
            for (int i = 0; i < n; ++i) {
                bot[i] = m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, 0.0));
                top[i] = m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, 1.0));
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            // Concave L ear-clipping caps: split at reflex vertex (0.5, 0.5) [idx 3]
            // (0,1,2,3) and (0,3,4,5)
            m.AppendTriangle(top[0], top[1], top[2]);
            m.AppendTriangle(top[0], top[2], top[3]);
            m.AppendTriangle(top[0], top[3], top[4]);
            m.AppendTriangle(top[0], top[4], top[5]);

            m.AppendTriangle(bot[0], bot[2], bot[1]);
            m.AppendTriangle(bot[0], bot[3], bot[2]);
            m.AppendTriangle(bot[0], bot[4], bot[3]);
            m.AppendTriangle(bot[0], bot[5], bot[4]);
            return m;
        }

        static List<Vector3d> MakeZigzag(int segments, double lenX, double stepY)
        {
            var path = new List<Vector3d>(segments + 1) { Vector3d.Zero };
            double x = 0, y = 0;
            for (int s = 0; s < segments; ++s) {
                if ((s & 1) == 0)
                    x = (x == 0) ? lenX : 0;
                else
                    y += stepY;
                path.Add(new Vector3d(x, y, 0));
            }
            return path;
        }

        static List<Vector3d> MakeSlotWithReversals(int segments)
        {
            var path = new List<Vector3d>(segments + 1) { Vector3d.Zero };
            double x = 0, y = 0;
            for (int s = 0; s < segments; ++s) {
                int m = s % 4;
                if (m == 0) x += 2.0;
                else if (m == 1) x -= 1.0;
                else if (m == 2) y += 0.4;
                else x += 1.5;
                path.Add(new Vector3d(x, y, 0));
            }
            return path;
        }

        static List<Vector3d> MakeLoop16()
        {
            var path = new List<Vector3d>(17);
            for (int i = 0; i <= 4; ++i) path.Add(new Vector3d(i * 1.5, 0, 0));
            for (int i = 1; i <= 4; ++i) path.Add(new Vector3d(6.0, i * 1.5, 0));
            for (int i = 1; i <= 4; ++i) path.Add(new Vector3d(6.0 - i * 1.5, 6.0, 0));
            for (int i = 1; i <= 4; ++i) path.Add(new Vector3d(0, 6.0 - i * 1.5, 0));
            return path;
        }

        static double VolumeOf(DMesh3 m)
        {
            return MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
        }

        static bool IsCleanOrPureContacts(DMesh3 m, bool roundingClean, out string reason)
        {
            reason = MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: true);
            if (reason == "") return true;
            if (reason == "self-intersections" && roundingClean && ExactMeshBoolean.IsWindingClosed(m))
                return true;
            return false;
        }

        static DMesh3 RunNaiveSequential(DMesh3 tool, List<Vector3d> path, out bool roundingClean)
        {
            DMesh3 acc = null;
            roundingClean = true;
            for (int i = 0; i + 1 < path.Count; ++i) {
                var seg = new ExactMeshSweptVolume(tool, new[] { path[i], path[i + 1] }) {
                    BatchSegments = 0,
                    SafeRounding = true,
                    SimplifyFlatRegions = true
                };
                if (!seg.Compute())
                    throw new InvalidOperationException($"naive segment {i} failed: {seg.Status} {seg.Error}");
                if (acc == null) {
                    acc = seg.Result;
                    roundingClean = seg.RoundingClean;
                } else {
                    var u = new ExactMeshBoolean(acc, seg.Result, ExactMeshBoolean.Operations.Union) {
                        SafeRounding = true,
                        StrictRounding = true,
                        SimplifyFlatRegions = true
                    };
                    if (!u.Compute())
                        throw new InvalidOperationException($"naive union {i} failed: {u.Status} {u.Error}");
                    acc = u.Result;
                    roundingClean = roundingClean && u.RoundingClean;
                }
            }
            return acc;
        }

        static DMesh3 RunSwept(DMesh3 tool, List<Vector3d> path, int batchSegments, out int cancelledPairs, out bool roundingClean)
        {
            var op = new ExactMeshSweptVolume(tool, path) {
                BatchSegments = batchSegments,
                SafeRounding = true,
                SimplifyFlatRegions = true
            };
            if (!op.Compute())
                throw new InvalidOperationException($"sweep (batch={batchSegments}) failed: {op.Status} {op.Error}");
            cancelledPairs = op.CancelledTrianglePairs;
            roundingClean = op.RoundingClean;
            return op.Result;
        }

        static double Median(List<double> values)
        {
            values.Sort();
            int n = values.Count;
            return (n & 1) == 1 ? values[n / 2] : 0.5 * (values[n / 2 - 1] + values[n / 2]);
        }

        static string F(double v, string fmt = "F1") => v.ToString(fmt, CultureInfo.InvariantCulture);

        static int Main(string[] args)
        {
            int rounds = 3;
            if (args.Length >= 1 && int.TryParse(args[0], out int r) && r >= 1)
                rounds = r;

            var cases = new List<BenchCase> {
                new BenchCase { Name = "Box 8-seg zigzag", Tool = MakeBox(0, 0, 0, 1, 1, 1), Path = MakeZigzag(8, 4.0, 0.5), BatchSize = 4 },
                new BenchCase { Name = "Box 32-seg raster", Tool = MakeBox(0, 0, 0, 1, 1, 1), Path = MakeZigzag(32, 6.0, 0.5), BatchSize = 16 },
                new BenchCase { Name = "Cylinder24 12-seg slot+rev", Tool = MakeCylinder(24, 0.5, 1.0), Path = MakeSlotWithReversals(12), BatchSize = 4 },
                new BenchCase { Name = "Cylinder24 32-seg raster", Tool = MakeCylinder(24, 0.5, 1.0), Path = MakeZigzag(32, 6.0, 0.5), BatchSize = 16 },
                new BenchCase { Name = "L-Bracket 16-seg loop", Tool = MakeLBracket(), Path = MakeLoop16(), BatchSize = 4 },
            };

            bool allOk = true;
            Console.WriteLine($"SweptVolumeBenchmark (net10.0, rounds={rounds}, interleaved)");
            Console.WriteLine("| case | tris | segs | batch | naive ms | single ms | batched ms | single/naive | batch/naive | cancel | vol relDiff | clean |");
            Console.WriteLine("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|");

            foreach (BenchCase bc in cases) {
                // Warm-up (JIT)
                _ = RunNaiveSequential(bc.Tool, bc.Path, out _);
                _ = RunSwept(bc.Tool, bc.Path, 0, out _, out _);
                _ = RunSwept(bc.Tool, bc.Path, bc.BatchSize, out _, out _);

                var naiveMs = new List<double>();
                var singleMs = new List<double>();
                var batchMs = new List<double>();
                DMesh3 naiveRes = null, singleRes = null, batchRes = null;
                bool cleanN = false, cleanS = false, cleanB = false;
                int cancelled = 0;

                for (int i = 0; i < rounds; ++i) {
                    var sw = Stopwatch.StartNew();
                    naiveRes = RunNaiveSequential(bc.Tool, bc.Path, out cleanN);
                    sw.Stop();
                    naiveMs.Add(sw.Elapsed.TotalMilliseconds);

                    sw.Restart();
                    singleRes = RunSwept(bc.Tool, bc.Path, 0, out cancelled, out cleanS);
                    sw.Stop();
                    singleMs.Add(sw.Elapsed.TotalMilliseconds);

                    sw.Restart();
                    batchRes = RunSwept(bc.Tool, bc.Path, bc.BatchSize, out _, out cleanB);
                    sw.Stop();
                    batchMs.Add(sw.Elapsed.TotalMilliseconds);
                }

                double vn = VolumeOf(naiveRes), vs = VolumeOf(singleRes), vb = VolumeOf(batchRes);
                double relS = Math.Abs(vs - vn) / Math.Max(1.0, Math.Abs(vn));
                double relB = Math.Abs(vb - vn) / Math.Max(1.0, Math.Abs(vn));
                double maxRel = Math.Max(relS, relB);

                bool cN = IsCleanOrPureContacts(naiveRes, cleanN, out string rN);
                bool cS = IsCleanOrPureContacts(singleRes, cleanS, out string rS);
                bool cB = IsCleanOrPureContacts(batchRes, cleanB, out string rB);
                bool ok = cN && cS && cB && maxRel <= 1e-9;
                if (!ok) allOk = false;

                double mn = Median(naiveMs), ms = Median(singleMs), mb = Median(batchMs);
                string cleanStr = ok ? "PASS" : $"FAIL({rN}|{rS}|{rB})";
                Console.WriteLine(
                    $"| {bc.Name} | {bc.Tool.TriangleCount} | {bc.Path.Count - 1} | {bc.BatchSize} " +
                    $"| {F(mn)} | {F(ms)} | {F(mb)} | {F(mn / ms, "F2")}x | {F(mn / mb, "F2")}x " +
                    $"| {cancelled} | {maxRel.ToString("E2", CultureInfo.InvariantCulture)} | {cleanStr} |");
            }

            // Parity check 6: Direct unrounded subtraction vs two-stage sweep-then-subtract
            Console.WriteLine();
            Console.WriteLine("Direct unrounded subtraction vs two-stage (Stock - Cylinder24 12-seg zigzag):");
            DMesh3 cyl = MakeCylinder(24, 0.5, 1.0);
            List<Vector3d> zig12 = MakeZigzag(12, 4.0, 0.5);
            DMesh3 stock = MakeBox(-1.0, -1.0, -0.5, 5.5, 4.5, 1.5);

            DMesh3 runDirect(out bool rc)
            {
                var swOp = new ExactMeshSweptVolume(cyl, zig12) { BatchSegments = 0, SafeRounding = true, SimplifyFlatRegions = true };
                ExactMesh exactSweep = swOp.ToExactMesh(out SweepStatus st, out string err);
                if (exactSweep == null) throw new InvalidOperationException($"ToExactMesh failed: {st} {err}");
                ExactMeshBoolean diff = ExactMesh.FromDMesh(stock).Difference(exactSweep).ToBoolean();
                diff.SafeRounding = true;
                diff.StrictRounding = true;
                diff.SimplifyFlatRegions = true;
                if (!diff.Compute()) throw new InvalidOperationException($"direct subtract failed: {diff.Status} {diff.Error}");
                rc = diff.RoundingClean;
                return diff.Result;
            }

            DMesh3 runTwoStage(out bool rc)
            {
                var swOp = new ExactMeshSweptVolume(cyl, zig12) { BatchSegments = 0, SafeRounding = true, SimplifyFlatRegions = true };
                if (!swOp.Compute()) throw new InvalidOperationException($"stage 1 sweep failed: {swOp.Status} {swOp.Error}");
                var diff = new ExactMeshBoolean(stock, swOp.Result, ExactMeshBoolean.Operations.Difference) {
                    SafeRounding = true,
                    StrictRounding = true,
                    SimplifyFlatRegions = true
                };
                if (!diff.Compute()) throw new InvalidOperationException($"stage 2 subtract failed: {diff.Status} {diff.Error}");
                rc = swOp.RoundingClean && diff.RoundingClean;
                return diff.Result;
            }

            _ = runDirect(out _);
            _ = runTwoStage(out _);
            var directMs = new List<double>();
            var twoStageMs = new List<double>();
            DMesh3 dRes = null, tRes = null;
            bool dClean = false, tClean = false;
            for (int i = 0; i < rounds; ++i) {
                var sw = Stopwatch.StartNew();
                dRes = runDirect(out dClean);
                sw.Stop();
                directMs.Add(sw.Elapsed.TotalMilliseconds);

                sw.Restart();
                tRes = runTwoStage(out tClean);
                sw.Stop();
                twoStageMs.Add(sw.Elapsed.TotalMilliseconds);
            }

            double vd = VolumeOf(dRes), vt = VolumeOf(tRes);
            double relSub = Math.Abs(vd - vt) / Math.Max(1.0, Math.Abs(vt));
            bool cd = IsCleanOrPureContacts(dRes, dClean, out string rd);
            bool ct = IsCleanOrPureContacts(tRes, tClean, out string rt);
            bool subOk = cd && ct && relSub <= 1e-9;
            if (!subOk) allOk = false;

            Console.WriteLine("| mode | median ms | tris | volume | relDiff | clean |");
            Console.WriteLine("|---|---:|---:|---:|---:|---|");
            Console.WriteLine($"| Two-stage sweep-then-subtract | {F(Median(twoStageMs))} | {tRes.TriangleCount} | {F(vt, "F6")} | 0.00E+00 | {(ct ? "PASS" : $"FAIL({rt})")} |");
            Console.WriteLine($"| Direct unrounded ToExactMesh | {F(Median(directMs))} | {dRes.TriangleCount} | {F(vd, "F6")} | {relSub.ToString("E2", CultureInfo.InvariantCulture)} | {(cd ? "PASS" : $"FAIL({rd})")} |");

            return allOk ? 0 : 1;
        }
    }
}
