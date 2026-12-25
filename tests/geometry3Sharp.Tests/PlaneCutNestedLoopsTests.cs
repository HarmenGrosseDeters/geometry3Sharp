using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3245: FillHoles fanned each loop of a ring-shaped section on its own, two overlapping disks, and returned true
    public class PlaneCutNestedLoopsTests
    {
        static DMesh3 Torus(Vector3d center, double r0, double r1, int n = 36, int m = 18)
        {
            var mesh = new DMesh3();
            mesh.EnableTriangleGroups();
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n;
                for (int j = 0; j < m; ++j) {
                    double b = 2 * Math.PI * (j + 0.5) / m;
                    double r = r0 + r1 * Math.Cos(b);
                    mesh.AppendVertex(center + new Vector3d(r * Math.Cos(a), r * Math.Sin(a), r1 * Math.Sin(b)));
                }
            }
            for (int i = 0; i < n; ++i) {
                for (int j = 0; j < m; ++j) {
                    int a = i * m + j, b = (i + 1) % n * m + j, c = (i + 1) % n * m + (j + 1) % m, d = i * m + (j + 1) % m;
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            }
            return mesh;
        }

        static MeshPlaneCut CutAt(DMesh3 mesh, Vector3d origin, Vector3d normal)
        {
            var cut = new MeshPlaneCut(mesh, origin, normal);
            Assert.True(cut.Cut());
            return cut;
        }

        // a block 4 wide and 1 high with a boss 2 wide and 1 high in its middle, 3 long: the mean of the corners of a section lies in line with the top of the block
        static DMesh3 BlockWithBoss(double height = 1)
        {
            var mesh = new DMesh3();
            var profile = new[] { (-2.0, -1.0), (2, -1), (2, 0), (1, 0), (1, height), (-1, height), (-1, 0), (-2, 0) };
            foreach (double x in new[] { 0.0, 3.0 })
                foreach (var (y, z) in profile)
                    mesh.AppendVertex(new Vector3d(x, y, z));
            foreach (var (a, b, c) in new[] { (0, 1, 2), (0, 2, 3), (0, 3, 6), (0, 6, 7), (3, 4, 5), (3, 5, 6) }) {
                mesh.AppendTriangle(a, c, b);
                mesh.AppendTriangle(a + 8, b + 8, c + 8);
            }
            for (int i = 0; i < 8; ++i) {
                int j = (i + 1) % 8;
                mesh.AppendTriangle(i, j, j + 8);
                mesh.AppendTriangle(i, j + 8, i + 8);
            }
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
            return mesh;
        }

        // the fan to that mean has two triangles without area, so FillHoles refused the cap and SolidPlaneCut took the exact way
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void LoopWithItsMeanInLineWithAnEdge_GetsACleanCap(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (double side in new[] { 1.0, -1.0 }) {
                DMesh3 mesh = Invariance.Transformed(BlockWithBoss(), s);
                Vector3d origin = s.Apply(new Vector3d(1.3, 0.1, 0.2)), normal = s.ApplyDirection(new Vector3d(side, 0, 0));
                MeshPlaneCut cut = CutAt(mesh, origin, normal);
                Assert.Single(cut.CutLoops);
                Assert.True(cut.FillHoles(7));
                Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
                int[] cap = cut.LoopFillTriangles.Single();
                Assert.Equal(cut.CutLoops[0].VertexCount - 2, cap.Length);      // (no vertex in the middle)
                Assert.Equal(6 * s.Scale * s.Scale, cap.Sum(mesh.GetTriArea), 6e-5 * s.Scale * s.Scale);
                if (frame == Similarity.RotatedUtmMillimetre.Name)      // (its coordinates are too coarse for the plain cut)
                    continue;
                var solid = new SolidPlaneCut(Invariance.Transformed(BlockWithBoss(), s), origin, normal);
                Assert.True(solid.Compute(), solid.Error);
                Assert.False(solid.IsExact);
            }
        }

        // a boss a little lower, so that the flat triangles of the fan are just large enough for the check of the cap: still a fan
        [Fact]
        public void LoopWithItsMeanNearlyInLineWithAnEdge_KeepsItsFan()
        {
            foreach (var (below, fan) in new[] { (1e-9, true), (4.01e-10, true), (4.002e-10, false), (1e-10, false) }) {
                DMesh3 mesh = BlockWithBoss(1 - below);
                mesh.AppendVertex(new Vector3d(-5, 1e9, 3));      // (in no triangle: does not count for the size)
                MeshPlaneCut cut = CutAt(mesh, new Vector3d(1.3, 0, 0), Vector3d.AxisX);
                Assert.True(cut.FillHoles());
                int n = cut.CutLoops[0].VertexCount;
                Assert.Equal(fan ? n : n - 2, cut.LoopFillTriangles[0].Length);
            }
        }

        // at large coordinates the mean is off the line by its rounding, more or less than the limit: no cap is refused, and both kinds come up
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void LoopWithItsMeanInLineWithAnEdge_LargeCoordinates(bool across)
        {
            int fans = 0, planar = 0;
            for (int i = 0; i < 40; ++i) {
                foreach (double below in new[] { 0, 1e-9 }) {
                    var move = across ? new Vector3d((i % 2 == 0 ? 632000 : 5712000) + 0.1 * i, 100.1, 100.1) : new Vector3d(100, 632000 + 0.1 * i, 5712000 + 0.1 * i);
                    DMesh3 mesh = BlockWithBoss(1 - below);
                    MeshTransforms.Translate(mesh, move);
                    MeshPlaneCut cut = CutAt(mesh, move + new Vector3d(1.3, 0, 0), Vector3d.AxisX);
                    var fanned = new DMesh3(mesh);
                    var filler = new SimpleHoleFiller(fanned, cut.CutLoops[0]);
                    Assert.True(filler.Fill());
                    Vector3d middle = fanned.GetVertex(filler.NewVertex);
                    middle.x = cut.PlaneOrigin.x;      // (as FillHoles)
                    fanned.SetVertex(filler.NewVertex, middle);
                    double smallest = filler.NewTriangles.Min(fanned.GetTriArea) * 2 / 21.69;      // (the squared diagonal of the kept part)
                    Assert.True(cut.FillHoles());
                    bool fan = cut.LoopFillTriangles[0].Length == cut.CutLoops[0].VertexCount;
                    // (a fan can touch a wall within the rounding: CutDefects says so)
                    if (!fan || cut.CutDefects == MeshRobustRepair.Defects.None)
                        Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
                    Assert.True(!fan || smallest > 2e-12 * (1 - 1e-3));
                    fans += fan ? 1 : 0;
                    planar += fan ? 0 : 1;
                }
            }
            Assert.True(fans > 0 && planar > 0);
        }

        // one edge in line with the mean, at each place of the loop: a strip of six triangles, the plane goes through the middles of their edges
        [Fact]
        public void LoopWithItsMeanInLineWithOneEdge_AtEachPlaceOfTheLoop()
        {
            var section = new[] { (-1.0, -1.0), (2, -1), (2, 0), (1, 0), (1, 1), (-1, 1) };
            for (int first = 0; first < 6; ++first) {
                foreach (double side in new[] { 1.0, -1.0 }) {
                    // corners at x = -1 and 1 in turn, so that each middle of two neighbours is a point of the section
                    var corners = new Vector3d[6];
                    corners[0] = new Vector3d(-1, 0.1, 0.2);
                    for (int i = 0; i < 5; ++i) {
                        var (y, z) = section[(first + i) % 6];
                        corners[i + 1] = new Vector3d(-corners[i].x, 2 * y - corners[i].y, 2 * z - corners[i].z);
                    }
                    var mesh = new DMesh3();
                    foreach (Vector3d c in corners)
                        mesh.AppendVertex(c);
                    var (yl, zl) = section[(first + 5) % 6];
                    // (the strip closes: the last middle belongs to the last and the first corner)
                    Assert.Equal(0, (0.5 * (corners[5] + corners[0]) - new Vector3d(0, yl, zl)).Length, 12);
                    for (int i = 0; i < 6; ++i)
                        mesh.AppendTriangle(i % 2 == 0 ? new Index3i(i, (i + 1) % 6, (i + 2) % 6) : new Index3i((i + 1) % 6, i, (i + 2) % 6));
                    MeshPlaneCut cut = CutAt(mesh, Vector3d.Zero, side * Vector3d.AxisX);
                    Assert.Equal(6, cut.CutLoops.Single().VertexCount);
                    Assert.True(cut.FillHoles());
                    Assert.Equal(4, cut.LoopFillTriangles[0].Length);
                }
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void RingSection_GetsACleanCap(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (double up in new[] { 1.0, -1.0 }) {
                DMesh3 mesh = Invariance.Transformed(Torus(Vector3d.Zero, 1, 0.35), s);
                Vector3d origin = s.Apply(new Vector3d(0, 0, 0.11));
                Vector3d normal = (s.Apply(new Vector3d(0, 0, 0.11 + up)) - origin).Normalized;
                MeshPlaneCut cut = CutAt(mesh, origin, normal);
                Assert.Equal(2, cut.CutLoops.Count);
                Assert.True(cut.FillHoles(7));
                Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
                Assert.True(mesh.IsClosed());
                // one fill in the outer loop's entry, none in the hole's
                Assert.Equal(1, cut.LoopFillTriangles.Count(t => t.Length == 0));
                int[] cap = cut.LoopFillTriangles.Single(t => t.Length > 0);
                Assert.Equal(cut.CutLoops.Sum(l => l.VertexCount), cap.Length);
                Assert.All(cap, t => Assert.Equal(7, mesh.GetTriangleGroup(t)));
            }
        }

        // two rings, one in the other: two caps; and a ring beside a ball keeps the ball's fan
        [Fact]
        public void TwoRingsAndADisk_AreAllFilled()
        {
            DMesh3 mesh = Torus(Vector3d.Zero, 3, 0.35, 72, 18);
            MeshEditor.Append(mesh, Torus(Vector3d.Zero, 1, 0.35));
            MeshEditor.Append(mesh, new Sphere3Generator_NormalizedCube { Radius = 0.3 }.Generate().MakeDMesh());
            MeshEditor.Append(mesh, Torus(new Vector3d(9, 0, 0), 1, 0.35));
            MeshPlaneCut cut = CutAt(mesh, new Vector3d(0, 0, 0.11), Vector3d.AxisZ);
            Assert.Equal(7, cut.CutLoops.Count);
            Assert.True(cut.FillHoles());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
            Assert.Equal(3, cut.LoopFillTriangles.Count(t => t.Length == 0));
        }

        // loops side by side are fanned as ever
        [Fact]
        public void SeparateLoops_AreStillFans()
        {
            DMesh3 mesh = Torus(Vector3d.Zero, 1, 0.35);
            MeshPlaneCut cut = CutAt(mesh, new Vector3d(0.05, 0, 0), Vector3d.AxisX);
            Assert.Equal(2, cut.CutLoops.Count);
            var fanned = new DMesh3(mesh);
            foreach (EdgeLoop loop in cut.CutLoops) {
                var filler = new SimpleHoleFiller(fanned, loop);
                Assert.True(filler.Fill(fanned.AllocateTriangleGroup()));
                // (the mean of equal coordinates is rounded; FillHoles puts the middle into a plane across an axis, #3922)
                Vector3d middle = fanned.GetVertex(filler.NewVertex);
                Assert.Equal(0.05, middle.x, 15);
                fanned.SetVertex(filler.NewVertex, new Vector3d(0.05, middle.y, middle.z));
            }
            Assert.True(cut.FillHoles());
            Assert.Equal(fanned.VertexIndices().Select(fanned.GetVertex), mesh.VertexIndices().Select(mesh.GetVertex));
            Assert.Equal(fanned.TriangleIndices().Select(fanned.GetTriangle), mesh.TriangleIndices().Select(mesh.GetTriangle));
        }

        // a U-shaped prism: its section is not star-shaped from the centroid, and a fan would cross itself
        static DMesh3 UPrism()
        {
            var outline = new[] { new Vector2d(0, 0), new Vector2d(5, 0), new Vector2d(5, 4), new Vector2d(4, 4), new Vector2d(4, 1),
                new Vector2d(1, 1), new Vector2d(1, 4), new Vector2d(0, 4) };
            var caps = new[] { new[] { 0, 1, 4 }, new[] { 0, 4, 5 }, new[] { 1, 2, 3 }, new[] { 1, 3, 4 }, new[] { 0, 5, 7 }, new[] { 5, 6, 7 } };
            var mesh = new DMesh3();
            for (int z = 0; z < 2; ++z) {
                foreach (Vector2d p in outline)
                    mesh.AppendVertex(new Vector3d(p.x, p.y, z));
            }
            foreach (var t in caps) {
                mesh.AppendTriangle(t[0], t[2], t[1]);
                mesh.AppendTriangle(t[0] + 8, t[1] + 8, t[2] + 8);
            }
            for (int i = 0; i < 8; ++i) {
                int j = (i + 1) % 8;
                mesh.AppendTriangle(i, j, j + 8);
                mesh.AppendTriangle(i, j + 8, i + 8);
            }
            return mesh;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void NotStarShapedSection_GetsACleanCap(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 mesh = Invariance.Transformed(UPrism(), s);
            Vector3d origin = s.Apply(new Vector3d(0, 0, 0.5));
            MeshPlaneCut cut = CutAt(mesh, origin, (s.Apply(new Vector3d(0, 0, 1.5)) - origin).Normalized);
            Assert.Single(cut.CutLoops);
            Assert.True(cut.FillHoles());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
            Assert.Equal(cut.CutLoops[0].VertexCount - 2, cut.LoopFillTriangles[0].Length);
        }

        // a ring of thousands of vertices is filled in no time
        [Fact]
        public void LargeRing_IsFilled()
        {
            DMesh3 mesh = Torus(Vector3d.Zero, 1, 0.35, 8000, 6);
            MeshPlaneCut cut = CutAt(mesh, new Vector3d(0, 0, 0.11), Vector3d.AxisZ);
            Assert.True(cut.FillHoles());
            Assert.True(mesh.IsClosed());
            Assert.Equal(cut.CutLoops.Sum(l => l.VertexCount), cut.LoopFillTriangles.Sum(t => t.Length));
        }

        // an inward oriented ring (the loops the other way round) gets a cap that goes with it
        [Fact]
        public void InwardRing_GetsAConsistentCap()
        {
            DMesh3 mesh = Torus(Vector3d.Zero, 1, 0.35);
            mesh.ReverseOrientation();
            MeshPlaneCut cut = CutAt(mesh, new Vector3d(0, 0, 0.11), Vector3d.AxisZ);
            Assert.True(cut.FillHoles());
            Assert.True(mesh.IsClosed());
            Assert.Equal(0, MeshRepairMetrics.InconsistentlyOrientedEdges(mesh));
            Assert.Contains(cut.LoopFillTriangles, t => t.Length == 0);
        }

        // the loops before the first planar fill are fanned as ever, ids and groups included
        [Fact]
        public void FanBeforeAPlanarFill_IsUnchanged()
        {
            DMesh3 mesh = new TrivialBox3Generator { Box = new Box3d(new Vector3d(-9, 0, 0.5), new Vector3d(1, 1, 0.5)) }.Generate().MakeDMesh();
            mesh.EnableTriangleGroups();
            MeshEditor.Append(mesh, UPrism());
            MeshPlaneCut cut = CutAt(mesh, new Vector3d(0, 0, 0.4), Vector3d.AxisZ);
            Assert.Equal(2, cut.CutLoops.Count);
            var fanned = new DMesh3(mesh);
            int first = cut.CutLoops[0].Vertices.Any(v => mesh.GetVertex(v).x < -5) ? 0 : 1;
            Assert.Equal(0, first);
            var fan = new SimpleHoleFiller(fanned, cut.CutLoops[0]);
            int gid = fanned.AllocateTriangleGroup();
            Assert.True(fan.Fill(gid));
            Assert.True(cut.FillHoles());
            Assert.Equal(fan.NewTriangles, cut.LoopFillTriangles[0]);
            Assert.All(fan.NewTriangles, t => Assert.Equal(fanned.GetTriangle(t), mesh.GetTriangle(t)));
            Assert.All(fan.NewTriangles, t => Assert.Equal(gid, mesh.GetTriangleGroup(t)));
        }

        // where the triangulation cannot be added (one of its edges already has two triangles), the loop is fanned as before and
        // nothing of the attempt stays
        [Fact]
        public void PlanarFillThatCannotBeAdded_LeavesTheFan()
        {
            DMesh3 mesh = UPrism();
            MeshPlaneCut cut = CutAt(mesh, new Vector3d(0, 0, 0.5), Vector3d.AxisZ);
            var copy = new DMesh3(mesh);
            var probe = new MeshPlaneCut(copy, cut.PlaneOrigin, cut.PlaneNormal) { CutLoops = cut.CutLoops };
            Assert.True(probe.FillHoles());
            var loop = cut.CutLoops[0].Vertices;
            // a diagonal of the cap
            Index2i diagonal = probe.LoopFillTriangles[0].SelectMany(t => new[] { 0, 1, 2 }.Select(j => new Index2i(copy.GetTriangle(t)[j], copy.GetTriangle(t)[(j + 1) % 3])))
                .Last(e => mesh.FindEdge(e.a, e.b) == DMesh3.InvalidID      // (not of the first triangle, so that some are added first)
                    && !(Has(copy.GetTriangle(probe.LoopFillTriangles[0][0]), e.a) && Has(copy.GetTriangle(probe.LoopFillTriangles[0][0]), e.b)));
            int apex0 = mesh.AppendVertex(new Vector3d(2, 2, -3)), apex1 = mesh.AppendVertex(new Vector3d(2, 2, -4));
            Assert.True(mesh.AppendTriangle(diagonal.a, diagonal.b, apex0) >= 0);
            Assert.True(mesh.AppendTriangle(diagonal.b, diagonal.a, apex1) >= 0);
            var fanned = new DMesh3(mesh);
            var fan = new SimpleHoleFiller(fanned, cut.CutLoops[0]);
            Assert.True(fan.Fill(fanned.AllocateTriangleGroup()));
            // (the fan of this loop is folded, so it is reported, #3366)
            Assert.False(cut.FillHoles());
            Assert.True(cut.CapNotClean);
            Assert.Equal(fanned.TriangleCount, mesh.TriangleCount);
            Assert.Equal(fanned.VertexCount, mesh.VertexCount);
            Assert.Equal(loop.Length, cut.LoopFillTriangles[0].Length);
        }

        // the hole may come before its outer loop in CutLoops
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Cavity_IsFilled_WhateverTheLoopOrder(bool cavityFirst)
        {
            DMesh3 outer = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(2, 2, 2)) }.Generate().MakeDMesh();
            DMesh3 cavity = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            cavity.ReverseOrientation();
            DMesh3 mesh = cavityFirst ? cavity : outer;
            MeshEditor.Append(mesh, cavityFirst ? outer : cavity);
            MeshPlaneCut cut = CutAt(mesh, new Vector3d(0, 0, 0.3), Vector3d.AxisZ);
            Assert.Equal(2, cut.CutLoops.Count);
            Assert.True(cut.FillHoles());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
        }

        static bool Has(Index3i t, int v) => t.a == v || t.b == v || t.c == v;

        // many loops side by side are not compared pair by pair
        [Fact]
        public void ManyLoops_AreFilled()
        {
            var mesh = new DMesh3();
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.25, 0.25, 0.5)) }.Generate().MakeDMesh();
            for (int i = 0; i < 40; ++i) {
                for (int j = 0; j < 40; ++j) {
                    DMesh3 b = new DMesh3(box);
                    MeshTransforms.Translate(b, new Vector3d(i, j, 0));
                    MeshEditor.Append(mesh, b);
                }
            }
            MeshPlaneCut cut = CutAt(mesh, new Vector3d(0, 0, 0.1), Vector3d.AxisZ);
            Assert.Equal(1600, cut.CutLoops.Count);
            Assert.True(cut.FillHoles());
            Assert.True(mesh.IsClosed());
        }

        // sizes beyond the triangulation's coordinate limit are scaled into it
        [Theory]
        [InlineData(-400)]
        [InlineData(400)]
        public void ExtremeSizes_GetTheSamePlanarCap(int k)
        {
            double f = Math.Pow(2, k);
            int[] Cap(double scale)
            {
                DMesh3 mesh = UPrism();
                MeshTransforms.Scale(mesh, scale);
                MeshPlaneCut cut = CutAt(mesh, new Vector3d(0, 0, 0.5 * scale), Vector3d.AxisZ);
                Assert.True(cut.FillHoles());
                return new[] { cut.LoopFillTriangles[0].Length, cut.CutLoops[0].VertexCount };
            }
            Assert.Equal(Cap(1), Cap(f));
        }

        // loops of equal orientation (a shell inside a shell, not a cavity) are fanned as before
        [Fact]
        public void EquallyOrientedNestedLoops_AreStillFans()
        {
            DMesh3 mesh = new Sphere3Generator_NormalizedCube { Radius = 2 }.Generate().MakeDMesh();
            MeshEditor.Append(mesh, new Sphere3Generator_NormalizedCube { Radius = 1 }.Generate().MakeDMesh());
            MeshPlaneCut cut = CutAt(mesh, new Vector3d(0, 0, 0.3), Vector3d.AxisZ);
            Assert.False(cut.FillHoles());      // (one cap lies on the other, #3366)
            Assert.True(cut.CapNotClean);
            Assert.All(cut.LoopFillTriangles, t => Assert.NotEmpty(t));
        }
    }
}
