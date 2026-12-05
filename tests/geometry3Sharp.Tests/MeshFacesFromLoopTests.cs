using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshFacesFromLoopTests
    {
        static DMesh3 Grid(int cells)
        {
            return new GriddedRectGenerator() { Width = cells, Height = cells, EdgeVertices = cells + 1 }.Generate().MakeDMesh();
        }

        static DCurve3 CircleCurveXZ(double radius, int segments, double cx = 0, double cz = 0)
        {
            var c = new DCurve3() { Closed = true };
            for (int i = 0; i < segments; ++i) {
                double a = 2.0 * Math.PI * i / segments;
                c.AppendVertex(new Vector3d(cx + radius * Math.Cos(a), 0, cz + radius * Math.Sin(a)));
            }
            return c;
        }

        [Fact]
        public void DisconnectedComponents_ThrowsDocumentedPathException_NotArgumentOutOfRange()
        {
            DMesh3 m = Grid(2);
            DMesh3 m2 = Grid(2);
            MeshTransforms.Translate(m2, new Vector3d(10, 0, 0));
            MeshEditor.Append(m, m2);
            var spatial = new DMeshAABBTree3(m, true);

            var curve = new DCurve3() { Closed = true };
            curve.AppendVertex(new Vector3d(0, 0, 0));
            curve.AppendVertex(new Vector3d(10, 0, 0));

            Exception ex = Assert.Throws<Exception>(() => new MeshFacesFromLoop(m, curve, spatial));
            Assert.IsNotType<ArgumentOutOfRangeException>(ex);
            Assert.Contains("could not find path", ex.Message);
        }

        [Fact]
        public void EmptyCurveAndEmptyMesh_ProduceEmptySelectionWithoutCrashing()
        {
            DMesh3 grid = Grid(4);
            var spatial = new DMeshAABBTree3(grid, true);
            var emptyCurve = new DCurve3() { Closed = true };
            var res = new MeshFacesFromLoop(grid, emptyCurve, spatial);
            Assert.Empty(res.PathTriangles);
            Assert.Empty(res.InteriorTriangles);
            Assert.Empty(res.ToArray());

            var emptyMesh = new DMesh3();
            var emptySpatial = new DMeshAABBTree3(emptyMesh, true);
            var resEmpty = new MeshFacesFromLoop(emptyMesh, CircleCurveXZ(1.0, 8), emptySpatial);
            Assert.Empty(resEmpty.PathTriangles);
            Assert.Empty(resEmpty.InteriorTriangles);
        }

        [Fact]
        public void OpenMeshLoopAndInvalidSeed_NeverLeakInvalidTriangleIds()
        {
            DMesh3 grid = Grid(10);
            var spatial = new DMeshAABBTree3(grid, true);
            DCurve3 curve = CircleCurveXZ(2.0, 24);
            var res = new MeshFacesFromLoop(grid, curve, spatial);
            Assert.NotEmpty(res.PathTriangles);
            Assert.NotEmpty(res.InteriorTriangles);
            Assert.All(res.PathTriangles, tid => Assert.True(grid.IsTriangle(tid)));
            Assert.All(res.InteriorTriangles, tid => Assert.True(grid.IsTriangle(tid)));
            Assert.True(res.InteriorTriangles.Count < grid.TriangleCount / 2);

            // Seeded with invalid id must not leak InvalidID into InteriorTriangles.
            var badSeed = new MeshFacesFromLoop(grid, curve, spatial, DMesh3.InvalidID);
            Assert.All(badSeed.InteriorTriangles, tid => Assert.True(grid.IsTriangle(tid)));
        }

        [Fact]
        public void FragmentedOutsideBorderStrip_StillSelectsTrueInteriorNotOutside()
        {
            // Loop on a 10x10 grid that touches the top boundary (z = +5) at a narrow point, splitting
            // the 1-ring outside strip along the curve into two separate boundary strips whose combined
            // flood-fill is one outside region, while the smaller enclosed interior is a distinct region.
            DMesh3 grid = Grid(10);
            // Remove one outer-edge triangle on the top border so the curve's outside 1-ring splits in two.
            foreach (int tid in grid.TriangleIndices().ToArray()) {
                Vector3d c = grid.GetTriCentroid(tid);
                if (c.z > 4.0 && Math.Abs(c.x) < 1.0)
                    grid.RemoveTriangle(tid, true, false);
            }
            var spatial = new DMeshAABBTree3(grid, true);
            // Small square loop centered at (0, 2.5) with radius 1.5 touching the removed notch at z = 4.
            var curve = new DCurve3() { Closed = true };
            curve.AppendVertex(new Vector3d(-1.5, 0, 1.0));
            curve.AppendVertex(new Vector3d(1.5, 0, 1.0));
            curve.AppendVertex(new Vector3d(1.5, 0, 3.8));
            curve.AppendVertex(new Vector3d(-1.5, 0, 3.8));

            var res = new MeshFacesFromLoop(grid, curve, spatial);
            Assert.NotEmpty(res.InteriorTriangles);
            Assert.All(res.InteriorTriangles, tid => Assert.True(grid.IsTriangle(tid)));
            // Every interior triangle centroid must lie inside the loop (not the huge outside region).
            Assert.True(res.InteriorTriangles.Count < grid.TriangleCount / 3,
                $"expected interior (< {grid.TriangleCount / 3}), got {res.InteriorTriangles.Count}");
            Assert.All(res.InteriorTriangles, tid => {
                Vector3d c = grid.GetTriCentroid(tid);
                Assert.True(Math.Abs(c.x) < 2.0 && c.z > 0.5 && c.z < 4.5, $"leaked outside tri at {c}");
            });
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilarities_PreserveEnclosedTriangles(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 orig = Grid(8);
            DCurve3 origCurve = CircleCurveXZ(1.8, 24);
            var baseline = new MeshFacesFromLoop(orig, origCurve, new DMeshAABBTree3(orig, true));

            DMesh3 transformed = Invariance.Transformed(orig, s);
            var tCurve = new DCurve3() { Closed = true };
            for (int i = 0; i < origCurve.VertexCount; ++i)
                tCurve.AppendVertex(s.Apply(origCurve[i]));

            var result = new MeshFacesFromLoop(transformed, tCurve, new DMeshAABBTree3(transformed, true));
            Assert.Equal(baseline.InteriorTriangles.OrderBy(t => t).ToArray(),
                result.InteriorTriangles.OrderBy(t => t).ToArray());
        }
    }
}
