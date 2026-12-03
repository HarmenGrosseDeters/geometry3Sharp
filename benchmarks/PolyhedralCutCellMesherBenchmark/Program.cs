using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using g3;

namespace PolyhedralCutCellMesherBenchmark
{
    internal static class Program
    {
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
            m.AppendTriangle(v0, v3, v2); m.AppendTriangle(v0, v2, v1);
            m.AppendTriangle(v4, v5, v6); m.AppendTriangle(v4, v6, v7);
            m.AppendTriangle(v0, v1, v5); m.AppendTriangle(v0, v5, v4);
            m.AppendTriangle(v3, v7, v6); m.AppendTriangle(v3, v6, v2);
            m.AppendTriangle(v0, v4, v7); m.AppendTriangle(v0, v7, v3);
            m.AppendTriangle(v1, v2, v6); m.AppendTriangle(v1, v6, v5);
            return m;
        }

        static DMesh3 MakeTriangularPrism(Vector2d p0, Vector2d p1, Vector2d p2, double z0, double z1)
        {
            if ((p1.x - p0.x) * (p2.y - p0.y) - (p1.y - p0.y) * (p2.x - p0.x) < 0) {
                Vector2d tmp = p1; p1 = p2; p2 = tmp;
            }
            var m = new DMesh3();
            int b0 = m.AppendVertex(new Vector3d(p0.x, p0.y, z0));
            int b1 = m.AppendVertex(new Vector3d(p1.x, p1.y, z0));
            int b2 = m.AppendVertex(new Vector3d(p2.x, p2.y, z0));
            int t0 = m.AppendVertex(new Vector3d(p0.x, p0.y, z1));
            int t1 = m.AppendVertex(new Vector3d(p1.x, p1.y, z1));
            int t2 = m.AppendVertex(new Vector3d(p2.x, p2.y, z1));
            m.AppendTriangle(b0, b2, b1);
            m.AppendTriangle(t0, t1, t2);
            m.AppendTriangle(b0, b1, t1); m.AppendTriangle(b0, t1, t0);
            m.AppendTriangle(b1, b2, t2); m.AppendTriangle(b1, t2, t1);
            m.AppendTriangle(b2, b0, t0); m.AppendTriangle(b2, t0, t2);
            return m;
        }

        static int GetMid(List<Vector3d> verts, Dictionary<long, int> cache, int a, int b)
        {
            int lo = Math.Min(a, b), hi = Math.Max(a, b);
            long key = (((long)lo) << 32) | (uint)hi;
            if (cache.TryGetValue(key, out int id)) return id;
            id = verts.Count;
            verts.Add((verts[a] + verts[b]).Normalized);
            cache[key] = id;
            return id;
        }

        static DMesh3 MakeIcosphere(Vector3d center, double radius, int subdivisions)
        {
            double t = (1.0 + Math.Sqrt(5.0)) * 0.5;
            var verts = new List<Vector3d> {
                new Vector3d(-1,  t,  0), new Vector3d( 1,  t,  0), new Vector3d(-1, -t,  0), new Vector3d( 1, -t,  0),
                new Vector3d( 0, -1,  t), new Vector3d( 0,  1,  t), new Vector3d( 0, -1, -t), new Vector3d( 0,  1, -t),
                new Vector3d( t,  0, -1), new Vector3d( t,  0,  1), new Vector3d(-t,  0, -1), new Vector3d(-t,  0,  1)
            };
            for (int i = 0; i < verts.Count; ++i)
                verts[i] = verts[i].Normalized;

            var tris = new List<Index3i> {
                new Index3i(0,11,5), new Index3i(0,5,1), new Index3i(0,1,7), new Index3i(0,7,10), new Index3i(0,10,11),
                new Index3i(1,5,9), new Index3i(5,11,4), new Index3i(11,10,2), new Index3i(10,7,6), new Index3i(7,1,8),
                new Index3i(3,9,4), new Index3i(3,4,2), new Index3i(3,2,6), new Index3i(3,6,8), new Index3i(3,8,9),
                new Index3i(4,9,5), new Index3i(2,4,11), new Index3i(6,2,10), new Index3i(8,6,7), new Index3i(9,8,1)
            };

            for (int s = 0; s < subdivisions; ++s) {
                var midCache = new Dictionary<long, int>();
                var next = new List<Index3i>(tris.Count * 4);
                foreach (Index3i tri in tris) {
                    int ab = GetMid(verts, midCache, tri.a, tri.b);
                    int bc = GetMid(verts, midCache, tri.b, tri.c);
                    int ca = GetMid(verts, midCache, tri.c, tri.a);
                    next.Add(new Index3i(tri.a, ab, ca));
                    next.Add(new Index3i(tri.b, bc, ab));
                    next.Add(new Index3i(tri.c, ca, bc));
                    next.Add(new Index3i(ab, bc, ca));
                }
                tris = next;
            }

            var mesh = new DMesh3();
            foreach (Vector3d v in verts)
                mesh.AppendVertex(center + radius * v);
            foreach (Index3i tri in tris)
                mesh.AppendTriangle(tri.a, tri.b, tri.c);
            double vol = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tr = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(tr.a), b = mesh.GetVertex(tr.b), c = mesh.GetVertex(tr.c);
                vol += a.Dot(b.Cross(c));
            }
            if (vol < 0) mesh.ReverseOrientation();
            return mesh;
        }

        static ExactMeshPartition BuildPartition(DMesh3[] inputs, PartitionMaterialRule rule = PartitionMaterialRule.LowestIndexWins, Func<int[], int> matOf = null)
        {
            var part = new ExactMeshPartition(inputs) {
                Rule = rule,
                MaterialOf = matOf,
                SafeRounding = true,
                StrictRounding = true
            };
            if (!part.Compute() || !part.RoundingClean)
                throw new InvalidOperationException("Partition failed: " + part.Status + " " + part.Error);
            return part;
        }

        static int RunCase(string fixture, string modeLabel, ExactMeshPartition part, PolyhedralCutMode mode, Index3i grid, int octMin, int octMax)
        {
            var sw = Stopwatch.StartNew();
            var mesher = new PolyhedralCutCellMesher(part) {
                CutMode = mode,
                GridResolution = grid,
                OctreeMinDepth = octMin,
                OctreeMaxDepth = octMax
            };
            bool ok = mesher.Compute();
            sw.Stop();
            if (!ok || mesher.Metrics == null || !mesher.Metrics.IsFullyConformal) {
                Console.Error.WriteLine($"FAIL {fixture} {modeLabel}: status={mesher.Status} error={mesher.Error}");
                return 1;
            }
            PolyhedralMeshMetrics m = mesher.Metrics;
            double maxRelErr = 0.0;
            double totalVolErr = 0.0;
            foreach (var kv in part.ExactMaterialVolumes) {
                double refVol = kv.Value.Mid;
                double cellVol = m.MaterialVolumes.TryGetValue(kv.Key, out double cv) ? cv : 0.0;
                double diff = Math.Abs(cellVol - refVol);
                totalVolErr += diff;
                if (refVol > 0.0) maxRelErr = Math.Max(maxRelErr, diff / refVol);
            }
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "| `{0}` | `{1}` | {2} ({3}/{4}) | {5} | {6:F4} | {7:E2} | {8:E2} | {9:E2} | {10:E2} | {11:E2} | {12}/{13} | {14}/{15} | {16} | {17:F1} |",
                fixture, modeLabel,
                m.CellCount, m.PureHexCellCount, m.CellCount - m.PureHexCellCount,
                m.FaceCount, m.InterfaceConformityFraction,
                totalVolErr, maxRelErr,
                m.MinCutCellVolumeRatio, m.MinGridCellVolumeRatio, m.MaxFacePlanarityError,
                m.ConvexCellCount, m.StarShapedCellCount,
                m.HangingNodeCount, m.CollinearFaceVertexCount,
                m.CollidingDoubleVertexCount,
                sw.Elapsed.TotalMilliseconds));
            return 0;
        }

        static int Main()
        {
            // Warmup JIT
            var warmPart = BuildPartition(new[] { MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1)) });
            var warm = new PolyhedralCutCellMesher(warmPart) { CutMode = PolyhedralCutMode.UniformGrid, GridResolution = new Index3i(2, 2, 2) };
            warm.Compute();

            Console.WriteLine("| Fixture | Mode | Cells (Hex/Cut) | Faces | Conf | TotalVolErr | MaxRelVolErr | MinVol/Med | MinVol/Grid | MaxPlanarErr | Convex/Star | Hang/Collin | DoubleCol | WallMs |");
            Console.WriteLine("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|");

            int failures = 0;

            // 1. SingleBox
            var pBox = BuildPartition(new[] { MakeBox(Vector3d.Zero, new Vector3d(2, 2, 2)) });
            failures += RunCase("SingleBox", "DirectBRep", pBox, PolyhedralCutMode.DirectBRep, new Index3i(1, 1, 1), 0, 0);
            failures += RunCase("SingleBox", "4x4x4", pBox, PolyhedralCutMode.UniformGrid, new Index3i(4, 4, 4), 0, 0);

            // 2. MultiMatSandwich
            var pSand = BuildPartition(new[] {
                MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 1)),
                MakeBox(new Vector3d(0, 0, 1), new Vector3d(2, 2, 2)),
                MakeBox(new Vector3d(0, 0, 2), new Vector3d(2, 2, 3))
            });
            failures += RunCase("MultiMatSandwich", "DirectBRep", pSand, PolyhedralCutMode.DirectBRep, new Index3i(1, 1, 1), 0, 0);
            failures += RunCase("MultiMatSandwich", "4x4x4", pSand, PolyhedralCutMode.UniformGrid, new Index3i(4, 4, 4), 0, 0);

            // 3. TwoBoxOverlap
            var pTwo = BuildPartition(new[] {
                MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2)),
                MakeBox(new Vector3d(1, 1, 1), new Vector3d(3, 3, 3))
            });
            failures += RunCase("TwoBoxOverlap", "DirectBRep", pTwo, PolyhedralCutMode.DirectBRep, new Index3i(1, 1, 1), 0, 0);
            failures += RunCase("TwoBoxOverlap", "4x4x4", pTwo, PolyhedralCutMode.UniformGrid, new Index3i(4, 4, 4), 0, 0);

            // 4. AcuteWedge1Deg
            double halfY = (2.0 - 0.2) * Math.Tan(0.5 * Math.PI / 180.0);
            var pWedge = BuildPartition(new[] {
                MakeTriangularPrism(new Vector2d(0.2, 0.0), new Vector2d(2.0, -halfY), new Vector2d(2.0, +halfY), 0.0, 2.0),
                MakeBox(new Vector3d(1.1, 0.0, 0.0), new Vector3d(2.0, 1.0, 2.0)),
                MakeBox(new Vector3d(0.0, -1.0, 0.0), new Vector3d(2.0, 1.0, 2.0))
            });
            failures += RunCase("AcuteWedge1Deg", "DirectBRep", pWedge, PolyhedralCutMode.DirectBRep, new Index3i(1, 1, 1), 0, 0);
            failures += RunCase("AcuteWedge1Deg", "3x3x3", pWedge, PolyhedralCutMode.UniformGrid, new Index3i(3, 3, 3), 0, 0);
            failures += RunCase("AcuteWedge1Deg", "4x4x4", pWedge, PolyhedralCutMode.UniformGrid, new Index3i(4, 4, 4), 0, 0);
            failures += RunCase("AcuteWedge1Deg", "6x6x6", pWedge, PolyhedralCutMode.UniformGrid, new Index3i(6, 6, 6), 0, 0);
            failures += RunCase("AcuteWedge1Deg", "Octree1..2", pWedge, PolyhedralCutMode.AdaptiveOctree, new Index3i(1, 1, 1), 1, 2);

            // 5. NestedHollowShell
            var pCav = BuildPartition(new[] {
                MakeIcosphere(Vector3d.Zero, 0.8, 2),
                MakeIcosphere(Vector3d.Zero, 1.4, 2),
                MakeIcosphere(Vector3d.Zero, 2.0, 2)
            }, PartitionMaterialRule.Custom, w => w[0] > 0 ? 0 : (w[1] > 0 ? 1 : (w[2] > 0 ? 2 : 0)));
            failures += RunCase("NestedHollowShell", "DirectBRep", pCav, PolyhedralCutMode.DirectBRep, new Index3i(1, 1, 1), 0, 0);
            failures += RunCase("NestedHollowShell", "4x4x4", pCav, PolyhedralCutMode.UniformGrid, new Index3i(4, 4, 4), 0, 0);

            // 6. ThreeMatJunction
            var pThree = BuildPartition(new[] {
                MakeBox(new Vector3d(0.0, 0.0, 0.0), new Vector3d(2.0, 2.0, 2.0)),
                MakeBox(new Vector3d(1.0, 0.5, 0.0), new Vector3d(3.0, 2.5, 2.0)),
                MakeBox(new Vector3d(0.5, 1.0, 0.5), new Vector3d(2.5, 3.0, 2.5))
            });
            failures += RunCase("ThreeMatJunction", "DirectBRep", pThree, PolyhedralCutMode.DirectBRep, new Index3i(1, 1, 1), 0, 0);
            failures += RunCase("ThreeMatJunction", "4x4x4", pThree, PolyhedralCutMode.UniformGrid, new Index3i(4, 4, 4), 0, 0);
            failures += RunCase("ThreeMatJunction", "6x6x6", pThree, PolyhedralCutMode.UniformGrid, new Index3i(6, 6, 6), 0, 0);
            failures += RunCase("ThreeMatJunction", "Octree1..2", pThree, PolyhedralCutMode.AdaptiveOctree, new Index3i(1, 1, 1), 1, 2);

            // 7. Scaling & work-bound stress cases (from PR #2139 review Blocker 1)
            var pUnit = BuildPartition(new[] { MakeBox(Vector3d.Zero, new Vector3d(1, 1, 1)) });
            failures += RunCase("UnitBox", "32x32x32", pUnit, PolyhedralCutMode.UniformGrid, new Index3i(32, 32, 32), 0, 0);
            failures += RunCase("UnitBox", "Octree5..5", pUnit, PolyhedralCutMode.AdaptiveOctree, new Index3i(1, 1, 1), 5, 5);

            var pIco = BuildPartition(new[] { MakeIcosphere(Vector3d.Zero, 1.0, 1) });
            failures += RunCase("Icosphere1", "Octree0..4", pIco, PolyhedralCutMode.AdaptiveOctree, new Index3i(1, 1, 1), 0, 4);
            failures += RunCase("Icosphere1", "Octree0..5", pIco, PolyhedralCutMode.AdaptiveOctree, new Index3i(1, 1, 1), 0, 5);

            var pIco3 = BuildPartition(new[] { MakeIcosphere(Vector3d.Zero, 1.0, 3) });
            failures += RunCase("Icosphere3", "24x24x24", pIco3, PolyhedralCutMode.UniformGrid, new Index3i(24, 24, 24), 0, 0);

            var pIco4 = BuildPartition(new[] { MakeIcosphere(Vector3d.Zero, 1.0, 4) });
            failures += RunCase("Icosphere4", "24x24x24", pIco4, PolyhedralCutMode.UniformGrid, new Index3i(24, 24, 24), 0, 0);

            // BudgetExceeded guard under default MaxCells (50,000) on 1024x976x1 UniformGrid
            var swBudget = Stopwatch.StartNew();
            var mBudget = new PolyhedralCutCellMesher(pUnit) {
                CutMode = PolyhedralCutMode.UniformGrid,
                GridResolution = new Index3i(1024, 976, 1)
            };
            bool okBudget = mBudget.Compute();
            swBudget.Stop();
            if (okBudget || mBudget.Status != PolyhedralMesherStatus.BudgetExceeded) {
                Console.Error.WriteLine($"FAIL UnitBox 1024x976x1 budget: ok={okBudget} status={mBudget.Status}");
                failures++;
            } else {
                Console.WriteLine();
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "BudgetExceeded guard: `UnitBox` `1024x976x1` (default `MaxCells={0}`) -> `{1}` in {2:F1} ms",
                    mBudget.MaxCells, mBudget.Status, swBudget.Elapsed.TotalMilliseconds));
            }

            Console.WriteLine();
            Console.WriteLine($"Total failures: {failures}");
            return failures == 0 ? 0 : 1;
        }
    }
}
