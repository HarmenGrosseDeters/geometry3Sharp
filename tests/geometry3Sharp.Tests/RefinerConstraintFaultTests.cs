using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Faults of Reducer, PartitionedReducer and RegionRemesher found in bug hunt wave T3 (#3930). </summary>
    public class RefinerConstraintFaultTests
    {
        static DMesh3 Box(int edgeVertices = 8)
        {
            var gen = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(2, 2, 2)), EdgeVertices = edgeVertices, NoSharedVertices = false };
            gen.Generate();
            return gen.MakeDMesh();
        }

        static int BoundaryEdges(DMesh3 m) => m.EdgeIndices().Count(e => m.IsBoundaryEdge(e));

        // the helpers constrained the submesh again and took the fixed border with it: BackPropropagate() tore the mesh open
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void RegionRemesherKeepsItsBorderAfterTheConstraintHelpers(bool loopsOnly)
        {
            DMesh3 box = Box();
            int[] region = box.TriangleIndices().Where(t => box.GetTriNormal(t).z > 0.5 || box.GetTriNormal(t).y < -0.5).ToArray();
            var remesher = new RegionRemesher(box, region);
            if (loopsOnly)
                MeshConstraintUtil.PreserveBoundaryLoops(remesher);
            else
                MeshConstraintUtil.PreserveBoundaryAndFeatures(remesher, 30);
            remesher.SetTargetEdgeLength(0.2);
            remesher.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(box)));
            for (int i = 0; i < 3; ++i)
                remesher.BasicRemeshPass();
            Assert.True(remesher.BackPropropagate());
            Assert.Equal(0, BoundaryEdges(box));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(box, true));
        }

        // an open flat sheet of two groups, the border between them fully constrained, its vertices free
        static (DMesh3, MeshConstraints, List<int>) TwoGroupSheet(Func<Vector3d, Vector3d> place, bool otherWay)
        {
            const int nx = 6, ny = 4;
            var sheet = new DMesh3(false, false, false, true);
            for (int x = 0; x <= nx; ++x)
                for (int y = 0; y <= ny; ++y)
                    sheet.AppendVertex(place(new Vector3d(x, y, 0)));
            for (int x = 0; x < nx; ++x) {
                for (int y = 0; y < ny; ++y) {
                    int a = x * (ny + 1) + y, b = a + ny + 1, group = x < nx / 2 ? 1 : 2;
                    // (the other way the edges at the border have their triangles on the other side)
                    sheet.AppendTriangle(a, otherWay ? b + 1 : b, otherWay ? b : b + 1, group);
                    sheet.AppendTriangle(a, otherWay ? a + 1 : b + 1, otherWay ? b + 1 : a + 1, group);
                }
            }
            var constraints = new MeshConstraints();
            MeshConstraintUtil.FixAllGroupBoundaryEdges(constraints, sheet, false);
            return (sheet, constraints, sheet.EdgeIndices().Where(sheet.IsGroupBoundaryEdge).ToList());
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ReducerKeepsConstrainedEdgesThatEndOnAnOpenBorder(string name)
        {
            Similarity sim = Similarity.ByName(name);
            foreach (bool otherWay in new[] { false, true }) {
                var (sheet, constraints, border) = TwoGroupSheet(sim.Apply, otherWay);
                var reducer = new Reducer(sheet) { PreserveBoundaryShape = true };
                reducer.SetExternalConstraints(constraints);
                reducer.ReduceToTriangleCount(12);
                Assert.Equal(4, border.Count);
                Assert.All(border, e => Assert.True(sheet.IsEdge(e) && !constraints.GetEdgeConstraint(e).IsUnconstrained));
                Assert.True(sheet.TriangleCount < 48);
            }
        }

        // PairCoincidentVertices worked below MinTriangles and threw from the parts above it
        [Fact]
        public void PartitionedReducerRunsPairCoincidentVerticesSerially()
        {
            var gen = new Sphere3Generator_NormalizedCube { EdgeVertices = 6 };
            gen.Generate();
            DMesh3 sphere = gen.MakeDMesh();
            var partitioned = new PartitionedReducer { MinTriangles = 50, MaxThreads = 2, Configure = r => r.PairCoincidentVertices = true };
            DMesh3 result = partitioned.Reduce(sphere, 1e-3);
            Assert.False(partitioned.UsedPartition);
            var serial = new PartitionedReducer { MinTriangles = int.MaxValue, Configure = r => r.PairCoincidentVertices = true };
            Assert.Equal("", Invariance.Difference(serial.Reduce(sphere, 1e-3), result));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result, true));
        }

        // a ring whose two walls are 0.04 apart and wave together: the nearest point of the input is often on the other wall
        static DMesh3 ThinRing()
        {
            const int nu = 24, nv = 6;
            var m = new DMesh3();
            for (int i = 0; i < nu; ++i) {
                double u = 2 * Math.PI * i / nu, r = 2 + 0.1 * Math.Sin(5 * u);
                for (int j = 0; j < nv; ++j) {
                    double v = 2 * Math.PI * j / nv;
                    m.AppendVertex(new Vector3d((r + 0.5 * Math.Cos(v)) * Math.Cos(u), (r + 0.5 * Math.Cos(v)) * Math.Sin(u), 0.02 * Math.Sin(v) + 0.1 * Math.Cos(5 * u)));
                }
            }
            for (int i = 0; i < nu; ++i) {
                for (int j = 0; j < nv; ++j) {
                    int a = i * nv + j, b = (i + 1) % nu * nv + j, c = (i + 1) % nu * nv + (j + 1) % nv, d = i * nv + (j + 1) % nv;
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            }
            return m;
        }

        static DMesh3 ReduceWithProjection(DMesh3 input)
        {
            var mesh = new DMesh3(input);
            var reducer = new Reducer(mesh) { PreventSelfIntersections = true };
            reducer.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(input)));
            reducer.ReduceToTriangleCount(input.TriangleCount / 3);
            return mesh;
        }

        // the projection after the reduction moved vertices through the other wall
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ReducerProjectionAddsNoSelfIntersections(string name)
        {
            Similarity sim = Similarity.ByName(name);
            DMesh3 ring = ThinRing();
            DMesh3 input = Invariance.Transformed(ring, sim);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(input));
            DMesh3 result = ReduceWithProjection(input);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(result));
            Assert.Equal("", Invariance.Difference(result, ReduceWithProjection(input)));
            if (sim.IsExact)
                Assert.Equal("", Invariance.Difference(ReduceWithProjection(ring), Invariance.MappedBack(result, sim)));
        }

        // both walls of a thin plate are projected onto the same points: they must not end up lying on each other
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ReducerProjectionDoesNotLayTwoWallsOnEachOther(string name)
        {
            Similarity sim = Similarity.ByName(name);
            // (n = 2: only the two middle vertices meet, n = 8: whole triangles)
            foreach (int n in new[] { 2, 8 }) {
                DMesh3 plate = ThinPlate(n, 0.02), result = Project(plate, sim);
                Assert.True(result.IsClosed());
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(result));
                Assert.Equal(result.VertexCount, result.Vertices().Distinct().Count());
                if (sim.IsExact)
                    Assert.Equal("", Invariance.Difference(Project(plate, Similarity.Identity), Invariance.MappedBack(result, sim)));
            }
        }

        // the triangles of an upright sheet all collapse to lines on the target, which crosses nothing
        [Fact]
        public void ReducerProjectionLeavesNoCollapsedTriangle()
        {
            var sheet = new DMesh3();
            for (int x = 0; x < 5; ++x)
                for (int y = 0; y < 5; ++y)
                    sheet.AppendVertex(new Vector3d(x / 4.0, 0, 0.1 + y / 4.0));
            for (int x = 0; x < 4; ++x) {
                for (int y = 0; y < 4; ++y) {
                    int a = 5 * x + y;
                    sheet.AppendTriangle(a, a + 5, a + 6);
                    sheet.AppendTriangle(a, a + 6, a + 1);
                }
            }
            DMesh3 result = Project(sheet, Similarity.Identity);
            Assert.All(result.TriangleIndices(), t => Assert.True(result.GetTriArea(t) > 1e-3));
        }

        // a small box just inside a sphere, projected onto a sphere without it: the box or the faces over it moved to the other side,
        // with no crossing (#4200)
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ReducerProjectionKeepsASmallPartOnItsSide(string name)
        {
            Similarity sim = Similarity.ByName(name);
            var sphere = new Sphere3Generator_NormalizedCube { EdgeVertices = 4, Radius = 1 };
            sphere.Generate();
            DMesh3 m = sphere.MakeDMesh();
            var box = new TrivialBox3Generator { Box = new Box3d(0.9 * new Vector3d(1, 0.3, 0.2).Normalized, new Vector3d(0.01, 0.01, 0.01)) };
            box.Generate();
            new MeshEditor(m).AppendMesh(box.MakeDMesh());
            var fine = new Sphere3Generator_NormalizedCube { EdgeVertices = 20, Radius = 1 };
            fine.Generate();
            DMesh3 Run(Similarity s)
            {
                DMesh3 result = Invariance.Transformed(m, s);
                var reducer = new Reducer(result) { PreventSelfIntersections = true };
                reducer.SetProjectionTarget(MeshProjectionTarget.Auto(Invariance.Transformed(fine.MakeDMesh(), s)));
                reducer.ReduceToTriangleCount(m.TriangleCount / 3);
                return result;
            }
            DMesh3 r = Run(sim);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(r));
            var parts = new MeshConnectedComponents(r);
            parts.FindConnectedT();
            Assert.Equal(2, parts.Count);
            var meshes = parts.Components.Select(c => new DSubmesh3(r, c.Indices).SubMesh).OrderByDescending(x => x.TriangleCount).ToArray();
            var tree = new DMeshAABBTree3(meshes[0], true);
            Assert.All(meshes[1].Vertices(), v => Assert.True(Math.Abs(tree.WindingNumber(v)) > 0.5));
            if (sim.IsExact)
                Assert.Equal("", Invariance.Difference(Run(Similarity.Identity), Invariance.MappedBack(r, sim)));
        }

        // the surface moves far past a box that stays: at the end no triangle of it is near the box
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ReducerProjectionKeepsAFixedPartOutsideOfAFarMove(string name)
        {
            Similarity sim = Similarity.ByName(name);
            DMesh3 Ball(double radius)
            {
                var gen = new Sphere3Generator_NormalizedCube { EdgeVertices = 12, Radius = radius };
                gen.Generate();
                return new DMesh3(gen.MakeDMesh(), true, false, false);
            }
            DMesh3 m = Ball(1);
            int first = m.MaxVertexID;
            var box = new TrivialBox3Generator { Box = new Box3d(1.2 * new Vector3d(1, 0.3, 0.2).Normalized, new Vector3d(0.01, 0.01, 0.01)), NoSharedVertices = false };
            box.Generate();
            new MeshEditor(m).AppendMesh(box.MakeDMesh());
            DMesh3 result = Invariance.Transformed(m, sim);
            var constraints = new MeshConstraints();
            for (int v = first; v < result.MaxVertexID; ++v)
                constraints.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
            var reducer = new Reducer(result) { PreventSelfIntersections = true };
            reducer.SetExternalConstraints(constraints);
            reducer.SetProjectionTarget(MeshProjectionTarget.Auto(Invariance.Transformed(Ball(3), sim)));
            reducer.ReduceToTriangleCount(result.TriangleCount - 4);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(result));
            var parts = new MeshConnectedComponents(result);
            parts.FindConnectedT();
            Assert.Equal(2, parts.Count);
            var meshes = parts.Components.Select(c => new DSubmesh3(result, c.Indices).SubMesh).OrderByDescending(x => x.TriangleCount).ToArray();
            var tree = new DMeshAABBTree3(meshes[0], true);
            Assert.All(meshes[1].Vertices(), v => Assert.True(Math.Abs(tree.WindingNumber(v)) < 0.5));
            Assert.True(meshes[0].CachedBounds.MaxDim > 5 * sim.Scale);      // (the rest did move)
        }

        // the projection onto the plane z = 0, without a collapse
        static DMesh3 Project(DMesh3 mesh, Similarity sim)
        {
            DMesh3 m = Invariance.Transformed(mesh, sim);
            var r = new Reducer(m) { PreventSelfIntersections = true };
            r.SetProjectionTarget(MeshProjectionTarget.Auto(Invariance.Transformed(MiddlePlane(), sim)));
            r.ReduceToTriangleCount(mesh.TriangleCount);
            return m;
        }

        // two n x n grids above each other with the same diagonals, closed by a rim
        static DMesh3 ThinPlate(int n, double thickness)
        {
            var m = new DMesh3();
            for (int side = 0; side < 2; ++side)
                for (int x = 0; x <= n; ++x)
                    for (int y = 0; y <= n; ++y)
                        m.AppendVertex(new Vector3d(x / (double)n, y / (double)n, side == 0 ? thickness / 2 : -thickness / 2));
            int low = (n + 1) * (n + 1);
            for (int x = 0; x < n; ++x) {
                for (int y = 0; y < n; ++y) {
                    int a = x * (n + 1) + y, b = a + n + 1;
                    m.AppendTriangle(a, b, b + 1); m.AppendTriangle(a, b + 1, a + 1);
                    m.AppendTriangle(low + a, low + b + 1, low + b); m.AppendTriangle(low + a, low + a + 1, low + b + 1);
                }
            }
            foreach (int e in m.BoundaryEdgeIndices().Where(e => m.GetEdgeV(e).a < low && m.GetEdgeV(e).b < low).ToArray()) {
                Index2i v = m.GetOrientedBoundaryEdgeV(e);
                m.AppendTriangle(v.b, v.a, low + v.a); m.AppendTriangle(v.b, low + v.a, low + v.b);
            }
            return m;
        }

        static DMesh3 MiddlePlane()
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(-2, -2, 0)); m.AppendVertex(new Vector3d(2, -2, 0));
            m.AppendVertex(new Vector3d(2, 2, 0)); m.AppendVertex(new Vector3d(-2, 2, 0));
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 2, 3);
            return m;
        }
    }
}
