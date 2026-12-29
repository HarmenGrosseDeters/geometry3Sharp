using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshRegionBoundaryLoopsTests
    {
        static DMesh3 Grid(int cells)
        {
            return new GriddedRectGenerator() { Width = cells, Height = cells, EdgeVertices = cells + 1 }.Generate().MakeDMesh();
        }

        static DMesh3 InterleavedBowties()
        {
            var mesh = new DMesh3();
            Func<double, double, double, int> add = (x, y, z) => mesh.AppendVertex(new Vector3d(x, y, z));
            int A = add(2, -2, 2), B = add(-1, 2, 3), p = add(0, 2, 1), q = add(-3, 3, 2), r = add(3, -3, 0), s = add(0, -2, 3);
            int c1 = add(1, -1, 0), c2 = add(1, 1, 0);
            foreach (Index3i t in new[] {
                new Index3i(c1, p, B), new Index3i(c1, B, q), new Index3i(c1, q, A), new Index3i(c1, A, p),
                new Index3i(c2, r, B), new Index3i(c2, B, s), new Index3i(c2, s, A), new Index3i(c2, A, r)
            })
                Assert.True(mesh.AppendTriangle(t) >= 0);
            return mesh;
        }

        static DMesh3 Fans(int count)
        {
            var mesh = new DMesh3();
            int center = mesh.AppendVertex(Vector3d.Zero);
            for (int i = 0; i < count; ++i) {
                double angle = 2 * Math.PI * i / count;
                Func<double, Vector3d> point = t => new Vector3d(2 * Math.Cos(t), 0, 2 * Math.Sin(t));
                int va = mesh.AppendVertex(point(angle));
                int vb = mesh.AppendVertex(point(angle + 0.3));
                int vc = mesh.AppendVertex(point(angle + 0.6));
                Assert.True(mesh.AppendTriangle(center, va, vb) >= 0);
                Assert.True(mesh.AppendTriangle(center, vb, vc) >= 0);
            }
            return mesh;
        }

        static HashSet<int> ExpectedRegionBoundaryEdges(DMesh3 mesh, IEnumerable<int> regionTris)
        {
            var triSet = new HashSet<int>(regionTris.Where(mesh.IsTriangle));
            var bdry = new HashSet<int>();
            foreach (int tid in triSet) {
                Index3i te = mesh.GetTriEdges(tid);
                for (int j = 0; j < 3; ++j) {
                    int eid = te[j];
                    Index2i et = mesh.GetEdgeT(eid);
                    if (et.b == DMesh3.InvalidID || triSet.Contains(et.a) != triSet.Contains(et.b))
                        bdry.Add(eid);
                }
            }
            return bdry;
        }

        static bool IsRegionLoopOriented(DMesh3 mesh, HashSet<int> triSet, EdgeLoop loop)
        {
            int n = loop.Vertices.Length;
            for (int i = 0; i < n; ++i) {
                Index2i et = mesh.GetEdgeT(loop.Edges[i]);
                int tid = (et.b == DMesh3.InvalidID || triSet.Contains(et.a)) ? et.a : et.b;
                Index2i ev = mesh.GetEdgeV(loop.Edges[i]);
                Index3i tri = mesh.GetTriangle(tid);
                int ai = IndexUtil.find_edge_index_in_tri(ev.a, ev.b, ref tri);
                if (tri[ai] != loop.Vertices[i])
                    return false;
            }
            return true;
        }

        static void Validate(DMesh3 mesh, int[] regionTris, MeshRegionBoundaryLoops loops, bool expectOriented)
        {
            var triSet = new HashSet<int>(regionTris.Where(mesh.IsTriangle));
            HashSet<int> expectedEdges = ExpectedRegionBoundaryEdges(mesh, regionTris);
            var seen = new HashSet<int>();
            foreach (EdgeLoop loop in loops) {
                int n = loop.Vertices.Length;
                Assert.True(n >= 3, $"loop with {n} vertices");
                Assert.Equal(n, loop.Edges.Length);
                Assert.Equal(n, loop.Vertices.Distinct().Count());
                Assert.True(loop.CheckValidity(FailMode.ReturnOnly));
                if (expectOriented)
                    Assert.True(IsRegionLoopOriented(mesh, triSet, loop));
                for (int i = 0; i < n; ++i) {
                    int eid = loop.Edges[i];
                    Assert.Contains(eid, expectedEdges);
                    Assert.True(seen.Add(eid), $"edge {eid} in more than one loop");
                    Index2i ev = mesh.GetEdgeV(eid);
                    int a = loop.Vertices[i], b = loop.Vertices[(i + 1) % n];
                    Assert.True((ev.a == a && ev.b == b) || (ev.a == b && ev.b == a));
                }
            }
            Assert.Equal(expectedEdges.Count, seen.Count);
        }

        static string[] EdgePartitionKeys(MeshRegionBoundaryLoops loops) => loops.Loops
            .Select(l => string.Join(",", l.Edges.OrderBy(e => e)))
            .OrderBy(k => k, StringComparer.Ordinal).ToArray();

        [Fact]
        public void InternalRegion_SimpleAndAnnularPatches_ExtractOrientedLoops()
        {
            DMesh3 mesh = Grid(6);

            // Inner 2x2 square.
            int[] square = mesh.TriangleIndices().Where(t => {
                Vector3d c = mesh.GetTriCentroid(t);
                return Math.Abs(c.x) < 1.0 && Math.Abs(c.z) < 1.0;
            }).ToArray();
            var sqLoops = new MeshRegionBoundaryLoops(mesh, square);
            Assert.Equal(1, sqLoops.Count);
            Assert.Equal(8, sqLoops[0].VertexCount);
            Validate(mesh, square, sqLoops, true);

            // Annulus: outer 4x4 minus inner 2x2 hole.
            int[] ring = mesh.TriangleIndices().Where(t => {
                Vector3d c = mesh.GetTriCentroid(t);
                bool inOuter = Math.Abs(c.x) < 2.0 && Math.Abs(c.z) < 2.0;
                bool inInner = Math.Abs(c.x) < 1.0 && Math.Abs(c.z) < 1.0;
                return inOuter && !inInner;
            }).ToArray();
            var ringLoops = new MeshRegionBoundaryLoops(mesh, ring);
            Assert.Equal(2, ringLoops.Count);
            Validate(mesh, ring, ringLoops, true);
        }

        [Fact]
        public void InternalBowtie_TouchingHoles_DecomposeCleanlyAndPopulateBowtieVertices()
        {
            DMesh3 mesh = Grid(6);
            int center = mesh.VertexIndices().First(v => mesh.GetVertex(v).Length < 1e-9);

            // Two unselected diagonal cells touching at the center vertex inside the selected mesh.
            int[] withBowtieHoles = mesh.TriangleIndices().Where(t => {
                Vector3d c = mesh.GetTriCentroid(t);
                bool holeA = c.x > -1 && c.x < 0 && c.z > -1 && c.z < 0;
                bool holeB = c.x > 0 && c.x < 1 && c.z > 0 && c.z < 1;
                return !(holeA || holeB);
            }).ToArray();
            var holeLoops = new MeshRegionBoundaryLoops(mesh, withBowtieHoles);
            Assert.Equal(3, holeLoops.Count);
            Validate(mesh, withBowtieHoles, holeLoops, true);
            Assert.Equal(new[] { 4, 4, 24 }, holeLoops.Loops.Select(l => l.VertexCount).OrderBy(x => x).ToArray());

            foreach (EdgeLoop loop in holeLoops) {
                if (loop.VertexCount == 4) {
                    Assert.NotNull(loop.BowtieVertices);
                    Assert.Contains(center, loop.BowtieVertices);
                } else {
                    Assert.Null(loop.BowtieVertices);
                }
            }

            // Corrupt the shared internal bowtie vertex to NaN: must still decompose into 3 valid loops without throwing.
            DMesh3 badGeom = new DMesh3(mesh);
            badGeom.SetVertex(center, new Vector3d(double.NaN, 0, 0));
            var badHoleLoops = new MeshRegionBoundaryLoops(badGeom, withBowtieHoles);
            Assert.Equal(3, badHoleLoops.Count);
            Validate(badGeom, withBowtieHoles, badHoleLoops, true);
        }

        [Fact]
        public void InconsistentOrientation_DoesNotHangAndExtractsAllBoundaryEdges()
        {
            DMesh3 mesh = Grid(4);
            int[] region = mesh.TriangleIndices().Where(t => {
                Vector3d c = mesh.GetTriCentroid(t);
                return Math.Abs(c.x) < 1.0 && Math.Abs(c.z) < 1.0;
            }).ToArray();

            // Flip a boundary triangle inside the region (historically caused infinite loop -> OOM).
            HashSet<int> bdry = ExpectedRegionBoundaryEdges(mesh, region);
            var regionSet = new HashSet<int>(region);
            int flippedTri = bdry.Select(e => {
                Index2i et = mesh.GetEdgeT(e);
                return regionSet.Contains(et.a) ? et.a : et.b;
            }).Distinct().Skip(1).First();
            mesh.ReverseTriOrientation(flippedTri);

            var loops = new MeshRegionBoundaryLoops(mesh, region);
            Assert.Equal(1, loops.Count);
            Assert.Equal(8, loops[0].VertexCount);
            Validate(mesh, region, loops, false);

            // Reversing back and recomputing on the same instance yields a consistently oriented loop.
            mesh.ReverseTriOrientation(flippedTri);
            Assert.True(loops.Compute());
            Validate(mesh, region, loops, true);
        }

        [Fact]
        public void InterleavedAndHighValenceBowties_DecomposeIntoSimpleLoops()
        {
            DMesh3 interleaved = InterleavedBowties();
            int[] allInterleaved = interleaved.TriangleIndices().ToArray();
            var interLoops = new MeshRegionBoundaryLoops(interleaved, allInterleaved);
            Assert.Equal(2, interLoops.Count);
            Validate(interleaved, allInterleaved, interLoops, true);

            // 9 fans -> 18 region boundary edges at center (exceeds initial 16-entry buffer).
            DMesh3 fans = Fans(9);
            int[] allFans = fans.TriangleIndices().ToArray();
            var fanLoops = new MeshRegionBoundaryLoops(fans, allFans);
            Assert.Equal(9, fanLoops.Count);
            Validate(fans, allFans, fanLoops, true);
        }

        [Theory]
        [InlineData(1e-310)]
        [InlineData(1e-160)]
        [InlineData(1e160)]
        [InlineData(1e300)]
        public void ExtremeScales_DoNotThrowAndProduceValidLoops(double scale)
        {
            DMesh3 mesh = InterleavedBowties();
            foreach (int vid in mesh.VertexIndices())
                mesh.SetVertex(vid, mesh.GetVertex(vid) * scale);
            int[] tris = mesh.TriangleIndices().ToArray();
            var loops = new MeshRegionBoundaryLoops(mesh, tris);
            Assert.Equal(2, loops.Count);
            Validate(mesh, tris, loops, true);
        }

        [Fact]
        public void NonFiniteVerticesAtBoundaryBowtie_DoNotThrow()
        {
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity }) {
                DMesh3 mesh = InterleavedBowties();
                int bowtie = mesh.VertexIndices().First(v => mesh.IsBowtieVertex(v));
                mesh.SetVertex(bowtie, new Vector3d(bad, 0, 0));
                int[] tris = mesh.TriangleIndices().ToArray();
                var loops = new MeshRegionBoundaryLoops(mesh, tris);
                Assert.Equal(2, loops.Count);
                Validate(mesh, tris, loops, true);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilarities_PreserveDiscreteEdgePartition(string name)
        {
            Similarity s = Similarity.ByName(name);

            DMesh3 grid = Grid(6);
            int[] holeRegion = grid.TriangleIndices().Where(t => {
                Vector3d c = grid.GetTriCentroid(t);
                bool holeA = c.x > -1 && c.x < 0 && c.z > -1 && c.z < 0;
                bool holeB = c.x > 0 && c.x < 1 && c.z > 0 && c.z < 1;
                return !(holeA || holeB);
            }).ToArray();

            foreach (var pair in new[] {
                (grid, holeRegion),
                (InterleavedBowties(), InterleavedBowties().TriangleIndices().ToArray())
            }) {
                var baseline = new MeshRegionBoundaryLoops(pair.Item1, pair.Item2);
                DMesh3 transformed = Invariance.Transformed(pair.Item1, s);
                var loops = new MeshRegionBoundaryLoops(transformed, pair.Item2);
                Validate(transformed, pair.Item2, loops, true);
                Assert.Equal(EdgePartitionKeys(baseline), EdgePartitionKeys(loops));
            }
        }

        [Fact]
        public void Reuse_EmptyAndDuplicateRegionTris_AreClean_AndInvalidIdsThrow()
        {
            var emptyMeshLoops = new MeshRegionBoundaryLoops(new DMesh3(), Array.Empty<int>());
            Assert.Equal(0, emptyMeshLoops.Count);
            Assert.True(emptyMeshLoops.Compute());
            Assert.Equal(0, emptyMeshLoops.Count);

            DMesh3 mesh = Grid(3);
            var empty = new MeshRegionBoundaryLoops(mesh, Array.Empty<int>());
            Assert.Equal(0, empty.Count);
            Assert.True(empty.Compute());
            Assert.Equal(0, empty.Count);

            // Delete one triangle so its id becomes invalid; upstream throws on negative, out-of-range, or deleted ids.
            int deleted = mesh.TriangleIndices().First();
            mesh.RemoveTriangle(deleted, true, false);
            int[] live = mesh.TriangleIndices().Take(4).ToArray();
            int[] duplicates = live.Concat(live).ToArray();
            var before = new DMesh3(mesh);
            int stamp = mesh.Timestamp, shape = mesh.ShapeTimestamp;

            var loops = new MeshRegionBoundaryLoops(mesh, duplicates);
            Validate(mesh, live, loops, true);
            Assert.Equal("", Invariance.Difference(before, mesh));
            Assert.Equal(stamp, mesh.Timestamp);
            Assert.Equal(shape, mesh.ShapeTimestamp);

            string[] firstKeys = EdgePartitionKeys(loops);
            Assert.True(loops.Compute());
            Validate(mesh, live, loops, true);
            Assert.Equal(firstKeys, EdgePartitionKeys(loops));

            Assert.Throws<ArgumentOutOfRangeException>(() => new MeshRegionBoundaryLoops(mesh, new[] { -1 }));
            Assert.Throws<ArgumentOutOfRangeException>(() => new MeshRegionBoundaryLoops(mesh, new[] { mesh.MaxTriangleID + 5 }));
            Assert.Throws<MeshBoundaryLoopsException>(() => new MeshRegionBoundaryLoops(mesh, new[] { deleted }));
        }

        [Fact]
        public void BoundaryTouchingBowtieAndOpposingNormals_FallBackCleanly()
        {
            // Two selected cells touching at a bowtie vertex adjacent to an open mesh boundary hole.
            DMesh3 grid = Grid(3);
            foreach (int tid in grid.TriangleIndices().ToArray()) {
                Vector3d c = grid.GetTriCentroid(tid);
                if (c.x > -0.5 && c.x < 0.5 && c.z > 0.5 && c.z < 1.5)
                    grid.RemoveTriangle(tid, true, false);
            }
            int[] edgePair = grid.TriangleIndices().Where(t => {
                Vector3d c = grid.GetTriCentroid(t);
                bool leftCell = c.x > -1.5 && c.x < -0.5 && c.z > 0.5 && c.z < 1.5;
                bool rightCell = c.x > 0.5 && c.x < 1.5 && c.z > 0.5 && c.z < 1.5;
                bool midBack = c.x > -0.5 && c.x < 0.5 && c.z > -0.5 && c.z < 0.5;
                return leftCell || rightCell || midBack;
            }).ToArray();
            var borderBowtie = new MeshRegionBoundaryLoops(grid, edgePair);
            Assert.Equal(3, borderBowtie.Count);
            Validate(grid, edgePair, borderBowtie, true);

            // Opposing-normal triangles meeting at a bowtie vertex (summed region normal cancels to zero).
            var opposing = new DMesh3();
            int c0 = opposing.AppendVertex(Vector3d.Zero);
            int a1 = opposing.AppendVertex(new Vector3d(1, 0, 0)), b1 = opposing.AppendVertex(new Vector3d(0, 1, 0));
            int a2 = opposing.AppendVertex(new Vector3d(-1, 0, 0)), b2 = opposing.AppendVertex(new Vector3d(0, -1, 0));
            opposing.AppendTriangle(c0, a1, b1);
            opposing.AppendTriangle(c0, b2, a2);
            int[] all = opposing.TriangleIndices().ToArray();
            var oppLoops = new MeshRegionBoundaryLoops(opposing, all);
            Assert.Equal(2, oppLoops.Count);
            Validate(opposing, all, oppLoops, true);
        }

        [Fact]
        public void OpposingNormalsAtSharedVertices_FallbackSeparatesSheets()
        {
            // Two coplanar 4-triangle diamond sheets with opposite normals (+Z vs -Z) sharing bowtie vertices A and B.
            // Summed region normals cancel to zero at A and B; falling back to the incoming edge's region triangle
            // normal must separate Sheet 1 {p, A, q, B} from Sheet 2 {s, B, r, A}.
            var mesh = new DMesh3();
            int A = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int B = mesh.AppendVertex(new Vector3d(0, 2, 0));
            int c1 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int p = mesh.AppendVertex(new Vector3d(-2, 1, 0));
            int q = mesh.AppendVertex(new Vector3d(2, 1, 0));
            int c2 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int s = mesh.AppendVertex(new Vector3d(-0.3, 1, 0));
            int r = mesh.AppendVertex(new Vector3d(0.3, 1, 0));

            Assert.True(mesh.AppendTriangle(c1, p, A) >= 0);   // +Z
            Assert.True(mesh.AppendTriangle(c2, A, s) >= 0);   // -Z
            Assert.True(mesh.AppendTriangle(c1, A, q) >= 0);   // +Z
            Assert.True(mesh.AppendTriangle(c1, B, p) >= 0);   // +Z
            Assert.True(mesh.AppendTriangle(c1, q, B) >= 0);   // +Z
            Assert.True(mesh.AppendTriangle(c2, s, B) >= 0);   // -Z
            Assert.True(mesh.AppendTriangle(c2, B, r) >= 0);   // -Z
            Assert.True(mesh.AppendTriangle(c2, r, A) >= 0);   // -Z

            int[] all = mesh.TriangleIndices().ToArray();
            var loops = new MeshRegionBoundaryLoops(mesh, all);
            Assert.Equal(2, loops.Count);
            Validate(mesh, all, loops, true);
            var loopSets = loops.Loops.Select(l => new HashSet<int>(l.Vertices)).ToList();
            Assert.Contains(loopSets, set => set.SetEquals(new[] { p, A, q, B }));
            Assert.Contains(loopSets, set => set.SetEquals(new[] { s, B, r, A }));
            Assert.All(loops.Loops, l => {
                Assert.NotNull(l.BowtieVertices);
                Assert.Contains(A, l.BowtieVertices);
                Assert.Contains(B, l.BowtieVertices);
            });
        }

        [Fact]
        public void ConsistentBowtieRegions_PreserveUpstreamLoopOrderStartVerticesAndBowtieVertices()
        {
            // Two corner-touching 2x2 blocks inside a 6x6 grid sharing one internal bowtie vertex.
            DMesh3 grid = Grid(6);
            int center = grid.VertexIndices().First(v => grid.GetVertex(v).Length < 1e-9);
            int[] touchingBlocks = grid.TriangleIndices().Where(t => {
                Vector3d c = grid.GetTriCentroid(t);
                bool b1 = c.x > -2 && c.x < 0 && c.z > -2 && c.z < 0;
                bool b2 = c.x > 0 && c.x < 2 && c.z > 0 && c.z < 2;
                return b1 || b2;
            }).ToArray();

            var blockLoops = new MeshRegionBoundaryLoops(grid, touchingBlocks);
            Assert.Equal(2, blockLoops.Count);
            Validate(grid, touchingBlocks, blockLoops, true);
            Assert.All(blockLoops.Loops, l => {
                Assert.NotNull(l.BowtieVertices);
                Assert.Equal(new[] { center }, l.BowtieVertices);
            });

            // Checkerboard region on a 4x4 grid: multiple bowties in a single walk.
            // Upstream fast path preserves exact walk order, start vertices, and full walk BowtieVertices.
            DMesh3 checker = Grid(4);
            int[] checkerRegion = checker.TriangleIndices().Where(t => {
                Vector3d c = checker.GetTriCentroid(t);
                int ix = (int)Math.Floor(c.x + 2.0);
                int iz = (int)Math.Floor(c.z + 2.0);
                return ((ix + iz) & 1) == 0;
            }).ToArray();

            var checkerLoops = new MeshRegionBoundaryLoops(checker, checkerRegion);
            Assert.Equal(5, checkerLoops.Count);
            Validate(checker, checkerRegion, checkerLoops, true);
            Assert.Equal(new[] { 6, 1, 0, 5 }, checkerLoops[0].Vertices);
            Assert.Equal(new[] { 6 }, checkerLoops[0].BowtieVertices);
            Assert.Equal(new[] { 18, 23, 24, 19 }, checkerLoops[1].Vertices);
            Assert.Equal(new[] { 7, 6, 11, 16 }, checkerLoops[1].BowtieVertices.Take(4).ToArray());
            Assert.All(checkerLoops.Loops, l => {
                Assert.NotNull(l.BowtieVertices);
                Assert.NotEmpty(l.BowtieVertices);
            });
            // Deterministic on reuse.
            var checkerLoops2 = new MeshRegionBoundaryLoops(checker, checkerRegion);
            for (int i = 0; i < checkerLoops.Count; ++i) {
                Assert.Equal(checkerLoops[i].Vertices, checkerLoops2[i].Vertices);
                Assert.Equal(checkerLoops[i].Edges, checkerLoops2[i].Edges);
                Assert.Equal(checkerLoops[i].BowtieVertices, checkerLoops2[i].BowtieVertices);
            }
        }

        // walks that pass vertices two or three times: the loops, their order and their first vertices, which MeshBoundaryLoops and
        // MeshRegionBoundaryLoops both take from here (#4018)
        [Theory]
        // the first part of 0 holds both passes of 1, so the search must go on to its next parts, and those are shorter than the part of 1
        [InlineData("0 1 2 3 9 1 4 0 5 6 0 7 8", "1 0", "0 5 6|0 7 8|1 2 3 9|0 1 4")]
        // only the third part of 0 is free, and it is the shortest of all
        [InlineData("0 1 2 3 4 1 12 0 5 6 7 8 5 13 0 9 10", "1 5 0", "0 9 10|1 2 3 4|0 1 12|5 6 7 8|0 5 13")]
        // once the part of 1 is cut out, what is left of the first part of 0 is shorter than the part of 5
        [InlineData("0 1 2 3 1 4 0 5 6 7 8 5 9", "1 5 0", "1 2 3|0 1 4|5 6 7 8|0 5 9")]
        public void Subloops_VerticesPassedSeveralTimes_ShortestFirst(string passed, string bowties, string expected)
        {
            List<int> walk = passed.Split(' ').Select(int.Parse).ToList(), twice = bowties.Split(' ').Select(int.Parse).ToList();
            var mesh = new DMesh3();
            for (int i = 0; i < 14; ++i) mesh.AppendVertex(new Vector3d(i, i * i, 0));
            var edges = new List<int>();
            for (int i = 0; i < walk.Count; ++i) {
                int a = walk[i], b = walk[(i + 1) % walk.Count];
                mesh.AppendTriangle(a, b, mesh.AppendVertex(new Vector3d(i, 0, 1)));
                edges.Add(mesh.FindEdge(a, b));
            }
            List<EdgeLoop> loops = BoundarySubloops.Extract(mesh, walk, edges, twice);
            Assert.Equal(expected.Split('|'), loops.Select(l => string.Join(" ", l.Vertices)));
            foreach (EdgeLoop l in loops) {
                Assert.Equal(twice, l.BowtieVertices);
                for (int i = 0; i < l.Vertices.Length; ++i)
                    Assert.Equal(mesh.FindEdge(l.Vertices[i], l.Vertices[(i + 1) % l.Vertices.Length]), l.Edges[i]);
            }
        }
    }
}
