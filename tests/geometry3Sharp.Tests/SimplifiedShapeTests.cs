using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> The hint of SolidOps.Simplify and MeshOps.Simplify that a target, also a reached one, cost the shape (#4686), with KeepShape = false (else it doesn't: ReducerKeepShapeTests) </summary>
    public class SimplifiedShapeTests
    {
        static DMesh3 Ball(int n = 12) { return new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = n }.Generate().MakeDMesh(); }

        static string Lost(GeometryResult<DMesh3> r)
        {
            Assert.True(r.IsSuccess, r.Error);
            return r.Warnings.SingleOrDefault(w => w.Contains("lost their shape"));
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Frames))]
        public void ReachedCountThatCostsTheShape_IsSaid(string frame)
        {
            Similarity s = Similarity.All().Single(x => x.Name == frame);
            DMesh3 ball = Ball();
            foreach (int v in ball.VertexIndices())
                ball.SetVertex(v, s.Apply(ball.GetVertex(v)));
            GeometryResult<DMesh3> few = SolidOps.Simplify(ball, new SolidSimplifyFacadeOptions { TargetTriangleCount = 8, KeepShape = false }), many = SolidOps.Simplify(ball, new SolidSimplifyFacadeOptions { TargetTriangleCount = 400, KeepShape = false });
            Assert.Equal(8, few.Value.TriangleCount);
            Assert.NotNull(Lost(few));
            Assert.Equal(GeometryStatus.SuccessWithWarnings, few.Status);
            Assert.Null(Lost(many));
            Assert.Equal(GeometryStatus.Success, many.Status);
        }

        [Fact]
        public void OpenMeshAndEdgeLength_AreSaidToo_AnAllowedDeviationIsNot()
        {
            DMesh3 ball = Ball(), bowl = Ball();
            foreach (int t in bowl.TriangleIndices().Where(t => bowl.GetTriCentroid(t).z > 0.5).ToArray())
                bowl.RemoveTriangle(t);
            Assert.NotNull(Lost(MeshOps.Simplify(bowl, new SolidSimplifyFacadeOptions { TargetTriangleCount = 12, KeepShape = false })));
            Assert.Null(Lost(MeshOps.Simplify(bowl, new SolidSimplifyFacadeOptions { TargetTriangleCount = 400, KeepShape = false })));
            Assert.NotNull(Lost(SolidOps.Simplify(ball, new SolidSimplifyFacadeOptions { TargetEdgeLength = 1.2 })));
            GeometryResult<DMesh3> allowed = SolidOps.Simplify(ball, new SolidSimplifyFacadeOptions { TargetTriangleCount = 8, MaxDeviation = 0.5, KeepShape = false });
            Assert.Null(Lost(allowed));
            Assert.True(SimplifiedShape.DistanceFound(ball, allowed.Value) > 0.02 * ball.GetBounds().DiagonalLength);
        }

        // the hint also comes with a target that is missed, and with a failure
        [Fact]
        public void MissedCount_BothWarnings()
        {
            DMesh3 ball = Ball();
            GeometryResult<DMesh3> r = SolidOps.Simplify(ball, new SolidSimplifyFacadeOptions { TargetTriangleCount = 2, KeepShape = false });
            Assert.NotNull(Lost(r));
            Assert.Contains(r.Warnings, w => w.Contains("was not reached"));
        }

        // never more than the true distance (so no false alarm), and most of it
        [Fact]
        public void DistanceFound_IsNeverMoreThanTheTrueOne()
        {
            var shares = new List<double>();
            foreach (DMesh3 start in new[] { Ball(), ReducerFarVertexTests.Leaves(20, 4, 2, 0.6), new CappedCylinderGenerator { BaseRadius = 1, TopRadius = 0.2f, Height = 5, Slices = 40 }.Generate().MakeDMesh() })
                foreach (int part in new[] { 2, 4, 8, 16, 32 }) {
                    var m = new DMesh3(start);
                    new Reducer(m) { CheckSelfIntersections = false, KeepShape = false }.ReduceToTriangleCount(start.TriangleCount / part);
                    double size = start.GetBounds().DiagonalLength;
                    var h = new MeshHausdorffDistance(start, m) { Tolerance = 1e-4 * size };
                    h.Compute();
                    double found = SimplifiedShape.DistanceFound(start, m);
                    Assert.True(found <= h.UpperBound * (1 + 1e-9) + 1e-12 * size, $"{found}, true at most {h.UpperBound}");
                    if (h.UpperBound > 0.02 * size) {
                        shares.Add(found / h.UpperBound);
                        Assert.True(found > 0.5 * h.UpperBound, $"{found}, true {h.UpperBound}");
                    }
                }
            Assert.True(shares.Count >= 4, $"{shares.Count}");
        }

        static DMesh3 Triangles(params Vector3d[] p)
        {
            var m = new DMesh3(false);
            for (int i = 0; i < p.Length; i += 3)
                m.AppendTriangle(m.AppendVertex(p[i]), m.AppendVertex(p[i + 1]), m.AppendVertex(p[i + 2]));
            return m;
        }

        // Each kind of point, in both directions: only a vertex, only the middle of an edge or only the centre of a triangle is far from the other mesh
        [Fact]
        public void EachKindOfPoint_IsMeasured()
        {
            Vector3d a = new Vector3d(0, 0, 0), b = new Vector3d(6, 0, 0), c = new Vector3d(0, 6, 0), centre = (a + b + c) / 3;
            DMesh3 flat = Triangles(a, b, c);
            DMesh3 Spot(params Vector3d[] at) => Triangles(at.SelectMany(p => new[] { p, p + new Vector3d(1e-6, 0, 0), p + new Vector3d(0, 1e-6, 0) }).ToArray());
            void Check(DMesh3 x, DMesh3 y, double expected)
            {
                Assert.Equal(expected, SimplifiedShape.DistanceFound(x, y), 5);
                Assert.Equal(expected, SimplifiedShape.DistanceFound(y, x), 5);
            }
            Vector3d ab = (a + b) / 2, bc = (b + c) / 2, ca = (c + a) / 2;
            Check(flat, Spot(b, c, ab, bc, ca, centre), a.Distance(centre));
            Check(flat, Spot(a, b, c, ab, ca, centre), bc.Distance(centre));
            Check(flat, Spot(a, b, c, ab, bc, ca), new[] { ab, bc, ca }.Min(p => p.Distance(centre)));
        }

        // up to 2,000 of a kind: more are taken evenly, the last ones too
        [Fact]
        public void ManyVertices_AreTakenEvenly()
        {
            DMesh3 grid = new GriddedRectGenerator { Width = 10, Height = 10, EdgeVertices = 90, Normal = Vector3f.AxisZ }.Generate().MakeDMesh();
            Assert.True(grid.VertexCount > 3 * SimplifiedShape.MostPoints);
            Assert.Equal(0, SimplifiedShape.DistanceFound(grid, grid), 9);
            int n = grid.MaxVertexID;
            foreach (int first in new[] { 0, n / 2, n - 200 }) {
                var bent = new DMesh3(grid);
                for (int v = first; v < first + 200; ++v)
                    bent.SetVertex(v, bent.GetVertex(v) + 3 * grid.GetTriNormal(0));
                Assert.InRange(SimplifiedShape.DistanceFound(bent, grid), 2.5, 3.0001);
            }
            Assert.Equal(0, SimplifiedShape.DistanceFound(grid, new DMesh3()));
        }

        // Equal parts of which each lost the same corner (only in the second half): every n-th vertex would be the same corner of each part, and see none or all of them
        [Theory]
        [InlineData(800)]
        [InlineData(3000)]
        public void EqualParts_NoCornerIsLeftOut(int parts)
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, 0.5 * Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh(), all = new DMesh3(false);
            Assert.Equal(8, box.VertexCount);
            var editor = new MeshEditor(all);
            for (int k = 0; k < parts; ++k) {
                var b = new DMesh3(box);
                MeshTransforms.Translate(b, new Vector3d(4 * (k % 50), 4 * (k / 50), 0));
                editor.AppendMesh(b);
            }
            for (int corner = 0; corner < 8; ++corner) {
                var pulled = new DMesh3(all);
                for (int k = parts / 2; k < parts; ++k)
                    pulled.SetVertex(8 * k + corner, pulled.GetVertex(8 * k + corner) + box.GetVertex(corner) * 2);
                Assert.Equal(Math.Sqrt(3), SimplifiedShape.DistanceFound(all, pulled), 9);
            }
        }

        // a vertex that no triangle uses may lie anywhere: it neither hides the hint nor raises one
        [Fact]
        public void UnusedVertexFarAway_ChangesNothing()
        {
            foreach (int count in new[] { 8, 400 }) {
                DMesh3 ball = Ball(), more = Ball();
                more.AppendVertex(new Vector3d(1000, 0, 0));
                var options = new SolidSimplifyFacadeOptions { TargetTriangleCount = count, KeepShape = false };
                Assert.Equal(count == 8, Lost(MeshOps.Simplify(more, options)) != null);
                Assert.Equal(Lost(MeshOps.Simplify(ball, options)), SimplifiedShape.Warning(more, MeshOps.Simplify(ball, options).Value));
            }
        }

        // distances that grow slowly from one point to the next: the search goes on to the largest
        [Fact]
        public void LargestDistance_IsFoundAmongSimilarOnes()
        {
            DMesh3 grid = new GriddedRectGenerator { Width = 10, Height = 10, EdgeVertices = 20, Normal = Vector3f.AxisZ }.Generate().MakeDMesh(), raised = new DMesh3(grid);
            int n = grid.MaxVertexID;
            for (int v = 0; v < n; ++v)
                raised.SetVertex(v, raised.GetVertex(v) + (1 + 0.9 * v / (n - 1)) * grid.GetTriNormal(0));
            Assert.Equal(1.9, SimplifiedShape.DistanceFound(raised, grid), 6);
        }

        [Fact]
        public void Limit_IsTwoPercentOfTheDiagonal()
        {
            DMesh3 grid = new GriddedRectGenerator { Width = 10, Height = 10, EdgeVertices = 5, Normal = Vector3f.AxisZ }.Generate().MakeDMesh();
            string At(double share)
            {
                var moved = new DMesh3(grid);
                MeshTransforms.Translate(moved, share * grid.GetBounds().DiagonalLength * grid.GetTriNormal(0));
                return SimplifiedShape.Warning(grid, moved);
            }
            Assert.Null(At(0.0199));
            Assert.Contains("at least 2.1 %", At(0.021));
        }

        [Fact]
        public void PowersOfTwo_GiveTheSameHint()
        {
            string first = null;
            foreach (int k in new[] { 0, 0, 10, -10, 100, -100 }) {
                DMesh3 ball = Ball();
                MeshTransforms.Scale(ball, Math.Pow(2, k));
                string w = Lost(SolidOps.Simplify(ball, new SolidSimplifyFacadeOptions { TargetTriangleCount = 20, KeepShape = false }));
                Assert.NotNull(w);
                Assert.Equal(first ??= w, w);
            }
        }
    }
}
