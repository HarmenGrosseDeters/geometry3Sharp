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
        static (DMesh3, MeshConstraints, List<int>) TwoGroupSheet(Func<Vector3d, Vector3d> place)
        {
            const int nx = 6, ny = 4;
            var sheet = new DMesh3(false, false, false, true);
            for (int x = 0; x <= nx; ++x)
                for (int y = 0; y <= ny; ++y)
                    sheet.AppendVertex(place(new Vector3d(x, y, 0)));
            for (int x = 0; x < nx; ++x) {
                for (int y = 0; y < ny; ++y) {
                    int a = x * (ny + 1) + y, b = a + ny + 1, group = x < nx / 2 ? 1 : 2;
                    sheet.AppendTriangle(a, b, b + 1, group);
                    sheet.AppendTriangle(a, b + 1, a + 1, group);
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
            var (sheet, constraints, border) = TwoGroupSheet(sim.Apply);
            var reducer = new Reducer(sheet) { PreserveBoundaryShape = true };
            reducer.SetExternalConstraints(constraints);
            reducer.ReduceToTriangleCount(12);
            Assert.Equal(4, border.Count);
            Assert.All(border, e => Assert.True(sheet.IsEdge(e) && !constraints.GetEdgeConstraint(e).IsUnconstrained));
            Assert.True(sheet.TriangleCount < 48);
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
    }
}
