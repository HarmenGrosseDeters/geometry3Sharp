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
        public void EmptyCurveEmptyMeshNullAndNanPoint_ThrowLikeUpstream()
        {
            DMesh3 grid = Grid(4);
            var spatial = new DMeshAABBTree3(grid, true);
            Assert.Throws<ArgumentNullException>(() => new MeshFacesFromLoop(grid, null, spatial));

            var emptyCurve = new DCurve3() { Closed = true };
            Assert.Throws<IndexOutOfRangeException>(() => new MeshFacesFromLoop(grid, emptyCurve, spatial));

            var emptyMesh = new DMesh3();
            var emptySpatial = new DMeshAABBTree3(emptyMesh, true);
            Assert.Throws<ArgumentOutOfRangeException>(() => new MeshFacesFromLoop(emptyMesh, CircleCurveXZ(1.0, 8), emptySpatial));

            // One NaN curve point maps to InvalidID (-1); must throw instead of silently dropping the point.
            DCurve3 nanCurve = CircleCurveXZ(1.0, 8);
            nanCurve[3] = new Vector3d(double.NaN, 0, 0);
            Assert.Throws<ArgumentOutOfRangeException>(() => new MeshFacesFromLoop(grid, nanCurve, spatial));
        }

        [Fact]
        public void OpenMeshLoopAndInvalidSeed_ValidatesSelectionAndReturnsPathOnInvalidSeed()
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

            // Seeded with invalid id must not throw (matching master) and must return only the valid path triangles
            // rather than leaking the invalid seed id into InteriorTriangles.
            foreach (int badSeed in new[] { DMesh3.InvalidID, grid.MaxTriangleID + 10 }) {
                var badRes = new MeshFacesFromLoop(grid, curve, spatial, badSeed);
                Assert.All(badRes.InteriorTriangles, tid => Assert.True(grid.IsTriangle(tid)));
                Assert.DoesNotContain(badSeed, badRes.InteriorTriangles);
                Assert.Equal(
                    badRes.PathTriangles.Distinct().OrderBy(t => t).ToArray(),
                    badRes.InteriorTriangles.OrderBy(t => t).ToArray());
            }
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
