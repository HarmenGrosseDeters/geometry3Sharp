using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace TerrainTilesBenchmark
{
    public static class Diagnose
    {
        public static void Run(string dataDir)
        {
            Console.WriteLine("=== DIAG 1: Adversarial E2 trial=0 mode=0 ===");
            {
                var rng = new Random(20261229);
                int n = 9, ts = 4;
                var g = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
                for (int j = 0; j < n; ++j)
                    for (int i = 0; i < n; ++i)
                        g[i, j] = rng.NextDouble() < 0.25 ? (rng.Next(2) == 0 ? 1.0 : -1.0) : 0.0;

                Console.WriteLine("Grid (j=8 top .. j=0 bottom):");
                for (int j = n - 1; j >= 0; --j)
                    Console.WriteLine($"  j={j}: " + string.Join(" ", Enumerable.Range(0, n).Select(i => $"{g[i, j],4:F1}")));

                var res = TiledTinPrototype.Build(g, ts, new[] { 0.2, 0.6 }, EdgeRule.E2, maxThreads: 1, lockInnerStripLine: false);
                var resL = TiledTinPrototype.Build(g, ts, new[] { 0.2, 0.6 }, EdgeRule.E2, maxThreads: 1, lockInnerStripLine: true);
                for (int ty = 0; ty < 2; ++ty)
                    for (int tx = 0; tx < 2; ++tx)
                    {
                        var t = res.Tiles[tx, ty, 1];
                        var tl = resL.Tiles[tx, ty, 1];
                        Console.WriteLine($"  tile({tx},{ty}) L1(0.6): plain surf={t.CheckedSurfaceError:F4} ({t.Status}), locked surf={tl.CheckedSurfaceError:F4} ({tl.Status})");
                    }
                Console.WriteLine("  Seams at L1 (0.6):");
                for (int sx = 0; sx <= 2; ++sx)
                    for (int ty = 0; ty < 2; ++ty)
                        Console.WriteLine($"    V({sx},{ty}): [{string.Join(",", res.VSeams[1][sx, ty])}]");
                for (int tx = 0; tx < 2; ++tx)
                    for (int sy = 0; sy <= 2; ++sy)
                        Console.WriteLine($"    H({tx},{sy}): [{string.Join(",", res.HSeams[1][tx, sy])}]");

                // Inspect tile (1,0) mesh and worst cell/point on tile (1,0)
                var t10 = res.Tiles[1, 0, 1];
                var sub10 = TiledTinPrototype.CopySubGrid(g, 4, 0, 8, 4);
                Console.WriteLine($"  tile(1,0) L1 verts={t10.Mesh.VertexCount}, tris={t10.Mesh.TriangleCount}");
                foreach (int tid in t10.Mesh.TriangleIndices())
                {
                    var tr = t10.Mesh.GetTriangle(tid);
                    var a = t10.Mesh.GetVertex(tr.a); var b = t10.Mesh.GetVertex(tr.b); var c = t10.Mesh.GetVertex(tr.c);
                    var tmp = new DMesh3(MeshComponents.None);
                    tmp.AppendTriangle(tmp.AppendVertex(a), tmp.AppendVertex(b), tmp.AppendVertex(c));
                    TerrainGridTin.ErrorOfTin(sub10, tmp, out double ne, out double se);
                    if (se > 0.6)
                        Console.WriteLine($"    BAD TRI {tid}: ({a.x},{a.y},{a.z}) ({b.x},{b.y},{b.z}) ({c.x},{c.y},{c.z}) node={ne:F4} surf={se:F4}");
                }
                // Also run E2 strip on V(1,0) alone and check its ErrorOfTin!
                var sV10 = TiledTinPrototype.CopySubGrid(g, 3, 0, 5, 4);
                var tinS = new TerrainGridTin { Grid = sV10, Epsilon = 0.6, Breaklines = { new TerrainBreakline(new[] { new Vector2d(4, 0), new Vector2d(4, 4) }) } };
                tinS.Compute();
                Console.WriteLine($"  E2 strip V(1,0) [3..5]x[0..4] at 0.6: status={tinS.Status}, surf={tinS.SurfaceError:F4}, v={tinS.Result.VertexCount}");
                var sH10 = TiledTinPrototype.CopySubGrid(g, 4, 0, 8, 1);
                var tinSH = new TerrainGridTin { Grid = sH10, Epsilon = 0.6 };
                tinSH.Compute();
                Console.WriteLine($"  E2 strip H(1,0) [4..8]x[0..1] at 0.6: status={tinSH.Status}, surf={tinSH.SurfaceError:F4}, v={tinSH.Result.VertexCount}");
                Console.WriteLine($"  H(1,0) seam verts on y=0: [{string.Join(",", tinSH.Result.Vertices().Where(v => v.y == 0).Select(v => v.x).OrderBy(x => x))}]");
                Console.WriteLine($"  V(1,0) seam verts on x=4: [{string.Join(",", tinS.Result.Vertices().Where(v => v.x == 4).Select(v => v.y).OrderBy(y => y))}]");
            }

            Console.WriteLine("\n=== DIAG 2: flat E2 L0 violating tile ===");
            {
                var g = UsgsFetcher.LoadGrid(dataDir, "flat");
                var res = TiledTinPrototype.Build(g, 128, new[] { 0.1, 0.2, 0.4, 0.8 }, EdgeRule.E2, maxThreads: 4);
                for (int ty = 0; ty < res.TilesY; ++ty)
                    for (int tx = 0; tx < res.TilesX; ++tx)
                    {
                        var t = res.Tiles[tx, ty, 0];
                        if (t.CheckedSurfaceError > 0.1)
                        {
                            Console.WriteLine($"  flat tile({tx},{ty}) L0: status={t.Status}, surf={t.CheckedSurfaceError:F6}, node={t.CheckedNodeError:F6}");
                            var sub = TiledTinPrototype.CopySubGrid(g, t.CellX0, t.CellY0, t.CellX1, t.CellY1);
                            foreach (int tid in t.Mesh.TriangleIndices())
                            {
                                var tr = t.Mesh.GetTriangle(tid);
                                var tmp = new DMesh3(MeshComponents.None);
                                var a = t.Mesh.GetVertex(tr.a); var b = t.Mesh.GetVertex(tr.b); var c = t.Mesh.GetVertex(tr.c);
                                tmp.AppendTriangle(tmp.AppendVertex(a), tmp.AppendVertex(b), tmp.AppendVertex(c));
                                TerrainGridTin.ErrorOfTin(sub, tmp, out double ne, out double se);
                                if (se > 0.1)
                                    Console.WriteLine($"    BAD TRI: ({a.x - g.X0},{a.y - g.Y0},{a.z:F3}) ({b.x - g.X0},{b.y - g.Y0},{b.z:F3}) ({c.x - g.X0},{c.y - g.Y0},{c.z:F3}) node={ne:F5} surf={se:F5}");
                            }
                            break;
                        }
                    }
            }

            Console.WriteLine("\n=== DIAG 3: Joining strip (a) mismatch ===");
            {
                var g = UsgsFetcher.LoadGrid(dataDir, "flat");
                var res = TiledTinPrototype.Build(g, 128, new[] { 0.1, 0.2, 0.4, 0.8 }, EdgeRule.E2, maxThreads: 4);
                double ySeam = g.Y0 + 3 * 128;
                double x0 = g.X0 + 128, x1 = g.X0 + 256;
                var segA = CrackChecker.ExtractSeamBoundarySegments(res.Tiles[1, 2, 0].Mesh, false, ySeam, x0, x1);
                var segB = CrackChecker.ExtractSeamBoundarySegments(res.Tiles[1, 3, 1].Mesh, false, ySeam, x0, x1);
                Console.WriteLine($"  H(1,2)L0 count={segA.Count}, H(1,3)L1 count={segB.Count}");
                Console.WriteLine("  Fine segA: " + string.Join(", ", segA.Select(s => $"[{s.A.x - g.X0}->{s.B.x - g.X0}]")));
                Console.WriteLine("  Coarse segB: " + string.Join(", ", segB.Select(s => $"[{s.A.x - g.X0}->{s.B.x - g.X0}]")));
                var strip = CrackClosure.BuildJoiningStrip(segA, segB, false);
                Console.WriteLine($"  Strip tris={strip.TriangleCount}");
                CrackChecker.CheckJoiningStripClosed(strip, segA, segB, out string err);
                Console.WriteLine($"  Check: {err}");
            }

            Console.WriteLine("\n=== DIAG 4: Coast sameLevelFails ===");
            {
                var g = UsgsFetcher.LoadGrid(dataDir, "coast");
                var res = TiledTinPrototype.Build(g, 128, new[] { 0.1, 0.2, 0.4, 0.8 }, EdgeRule.E2, maxThreads: 4);
                double ySeam = g.Y0 + 2 * 128;
                double x0 = g.X0 + 128, x1 = g.X0 + 256;
                var segA = CrackChecker.ExtractSeamBoundarySegments(res.Tiles[1, 1, 0].Mesh, false, ySeam, x0, x1);
                var segB = CrackChecker.ExtractSeamBoundarySegments(res.Tiles[1, 2, 0].Mesh, false, ySeam, x0, x1);
                Console.WriteLine($"  H(1,1)L0 count={segA.Count}, H(1,2)L0 count={segB.Count}");
                foreach (var s in segA)
                {
                    int ix0 = (int)Math.Round((s.A.x - g.X0) / g.CellSize);
                    int ix1 = (int)Math.Round((s.B.x - g.X0) / g.CellSize);
                    int lo = Math.Min(ix0, ix1), hi = Math.Max(ix0, ix1);
                    bool anyNorth = false;
                    for (int i = lo; i < hi; ++i)
                        if (HeightGrid.IsData(g[i, 256]) && HeightGrid.IsData(g[i + 1, 256]) && HeightGrid.IsData(g[i, 257]) && HeightGrid.IsData(g[i + 1, 257]))
                            anyNorth = true;
                    if (!anyNorth)
                        Console.WriteLine($"  ocean-backed edge on tile(1,1): [{lo}..{hi}] (no valid cell in tile(1,2)!)");
                }
            }
        }
    }
}
