using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The step of MeshRoundingRepair that removes a thin part on the wrong side of the surface where nothing else is to be repaired (#3463,
    /// docs/internal/design/SAFE_ROUNDING.md section 9.6). Planted parts of a few units in the last place in a block whose coordinates are near 2^30.
    /// RoundingMisplacedPartResultTests: the results of Booleans.
    /// </summary>
    public class RoundingMisplacedPartTests
    {
        const double Unit = 1.0 / (1 << 22), Far = 1 << 30;     // the unit in the last place of a coordinate from 2^30 to 2^31

        // a block with 4 x 3 cells of size 1 at the top; its height in units at each point of the grid
        static DMesh3 Block(Func<int, int, double> height)
        {
            const int nx = 5, ny = 4;
            var m = new DMesh3();
            for (int l = 0; l < 2; ++l)
                for (int y = 0; y < ny; ++y)
                    for (int x = 0; x < nx; ++x)
                        m.AppendVertex(new Vector3d(Far + x, Far + y, l == 0 ? Far + height(x, y) * Unit : Far - 3 - 1));
            int low = nx * ny;
            for (int y = 0; y + 1 < ny; ++y)
                for (int x = 0; x + 1 < nx; ++x) {
                    int a = y * nx + x, b = a + 1, c = b + nx, d = a + nx;
                    m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d);
                    m.AppendTriangle(low + a, low + c, low + b); m.AppendTriangle(low + a, low + d, low + c);
                }
            foreach (int e in m.BoundaryEdgeIndices().ToArray()) {
                Index2i v = m.GetOrientedBoundaryEdgeV(e);
                if (v.a < low && v.b < low) {
                    m.AppendTriangle(v.b, v.a, low + v.a);
                    m.AppendTriangle(v.b, low + v.a, low + v.b);
                }
            }
            Assert.True(m.IsClosed());
            return m;
        }

        // a tetrahedron with corners at (x, y) and heights in units, a solid part or a hollow space
        static DMesh3 With(DMesh3 block, bool solid, params (double x, double y, double units)[] corners)
        {
            var m = new DMesh3(block);
            int[] v = corners.Select(c => m.AppendVertex(new Vector3d(Far + c.x, Far + c.y, Far + c.units * Unit))).ToArray();
            Vector3d o = m.GetVertex(v[0]);
            bool positive = (m.GetVertex(v[1]) - o).Dot((m.GetVertex(v[2]) - o).Cross(m.GetVertex(v[3]) - o)) < 0;
            (int, int, int)[] faces = { (0, 1, 2), (0, 3, 1), (1, 3, 2), (2, 3, 0) };
            foreach (var (a, b, c) in faces)
                if (positive == solid) m.AppendTriangle(v[a], v[b], v[c]); else m.AppendTriangle(v[a], v[c], v[b]);
            Assert.True(m.IsClosed());
            return m;
        }

        static (double, double, double)[] Tetrahedron(double from, double to) => new[] { (1.2, 1.2, from), (2.6, 1.3, from), (1.9, 2.7, from), (1.9, 1.7, to) };

        static MeshRoundingRepair Apply(DMesh3 m, bool on = true)
        {
            var r = new MeshRoundingRepair(m) { SharedPositionsTouch = true, RemoveMisplacedParts = on };
            Assert.True(r.Apply());
            Assert.Equal(0, r.InitialIntersections + r.InitialDegenerate);
            return r;
        }

        static void Check(DMesh3 m, bool goes)
        {
            int triangles = m.TriangleCount;
            Assert.Equal(goes, ExactPlaces.Wrong(m) != "");
            // (without the step, and the scales by 2^k: the same)
            var kept = new DMesh3(m);
            Apply(kept, false);
            Assert.Equal(triangles, kept.TriangleCount);
            foreach (double scale in new[] { 1, Math.Pow(2, -60), Math.Pow(2, 41) }) {
                var s = new DMesh3(m);
                foreach (int v in s.VertexIndices())
                    s.SetVertex(v, scale * s.GetVertex(v));
                MeshRoundingRepair r = Apply(s);
                Assert.Equal(goes ? triangles - 4 : triangles, s.TriangleCount);
                Assert.Equal(goes ? 1 : 0, r.RemovedComponents);
                Assert.Equal(goes ? 4 : 0, r.RemovedTriangles);
                Assert.Equal("", ExactPlaces.Wrong(s));
                Assert.True(s.IsClosed());
                if (goes) {
                    MeshRoundingRepair.RemovedComponentInfo info = Assert.Single(r.RemovedComponentInfos);
                    Assert.Equal(MeshRoundingRepair.RemovalReasons.WrongSide, info.Reason);
                    Assert.False(info.Resolvable);
                    Assert.True(info.ThicknessUlps < 4);
                    Assert.Equal(0, r.RemovedResolvable);
                    // (again on the same instance: nothing is left to do)
                    Assert.True(r.Apply());
                    Assert.Equal(0, r.RemovedComponents);
                }
            }
        }

        [Theory]
        [InlineData(-3, -1, true, true)] [InlineData(-1, -3, true, true)]           // a solid part inside
        [InlineData(1, 3, true, false)] [InlineData(3, 1, true, false)]             // outside
        [InlineData(-3, -1, false, false)] [InlineData(-1, -3, false, false)]       // a hollow space inside
        [InlineData(1, 3, false, true)] [InlineData(3, 1, false, true)]             // outside, or a solid part turned over
        // (11 units high: 3.7 units thick by its volume and area; 13 units: 4.3, a part that the coordinates resolve, which rounding cannot have moved there)
        [InlineData(-12, -1, true, true)] [InlineData(-14, -1, true, null)]
        public void AThinPart_GoesWhereItIsOnTheWrongSide(double from, double to, bool solid, bool? goes)
        {
            DMesh3 m = With(Block((x, y) => 0), solid, Tetrahedron(from, to));
            if (goes == null) {
                Assert.NotEqual("", ExactPlaces.Wrong(m));
                Assert.Equal(0, Apply(m).RemovedComponents);
            } else
                Check(m, goes.Value);
        }

        // a corner on the surface tells nothing, the others do
        [Theory]
        [InlineData(-2, true, true)] [InlineData(2, true, false)] [InlineData(-2, false, false)] [InlineData(2, false, true)]
        public void ACornerOnTheSurface_TellsNothing(double units, bool solid, bool goes)
        {
            Check(With(Block((x, y) => 0), solid, (1, 1, 0), (2.6, 1.3, units), (1.9, 2.7, units), (1.9, 1.7, 2 * units)), goes);
        }

        // all four corners at vertices of the surface, over a furrow (or in a ridge): the middles of the triangles tell
        [Theory]
        [InlineData(-8, true, false)] [InlineData(8, true, true)] [InlineData(-8, false, true)] [InlineData(8, false, false)]
        public void AllCornersOnTheSurface_TheMiddlesDecide(double furrow, bool solid, bool goes)
        {
            Func<int, int, double> height = (x, y) => (y == 1 || y == 2) && x == 2 ? furrow : x == 1 && y == 2 ? 2 : 0;
            Check(With(Block(height), solid, (1, 1, 0), (1, 2, 2), (3, 1, 0), (3, 2, 0)), goes);
        }

        // two parts, one of them on the wrong side: only that one goes; both there: both
        [Fact]
        public void EachPartIsJudgedAlone()
        {
            var other = new[] { (0.2, 0.2, 2.0), (0.8, 0.3, 2.0), (0.5, 0.8, 2.0), (0.5, 0.4, 4.0) };
            foreach (bool both in new[] { false, true }) {
                DMesh3 m = With(With(Block((x, y) => 0), true, Tetrahedron(-3, -1)), both == false, other);
                int triangles = m.TriangleCount;
                MeshRoundingRepair r = Apply(m);
                Assert.Equal(both ? 2 : 1, r.RemovedComponents);
                Assert.Equal(triangles - 4 * r.RemovedComponents, m.TriangleCount);
                Assert.Equal("", ExactPlaces.Wrong(m));
            }
        }

        // a mesh of such parts only is never emptied, and an open mesh has no sides
        [Fact]
        public void WhereNoSideIsKnown_NothingGoes()
        {
            DMesh3 block = Block((x, y) => 0);
            DMesh3 two = With(With(new DMesh3(), false, Tetrahedron(1, 3)), false, (3.2, 0.2, 2.0), (3.8, 0.3, 2.0), (3.5, 0.8, 2.0), (3.5, 0.4, 4.0));
            Assert.Equal(0, Apply(two).RemovedComponents);
            Assert.Equal(8, two.TriangleCount);

            DMesh3 open = With(block, true, Tetrahedron(-3, -1));
            open.RemoveTriangle(0);
            Assert.Equal(0, Apply(open).RemovedComponents);
        }

        // the middle of a triangle of a part far thinner than a unit is rounded to one side by chance: the corners decide where they can (seed 12057852: the
        // part is outside, and all of its rounded middles are inside)
        [Fact]
        public void TheRoundedMiddles_DoNotOverruleTheCorners()
        {
            DMesh3[] solids = ThinPartCases.Make(12057852);
            var b = new ExactMeshBoolean(solids[0], solids[1], ExactMeshBoolean.Operations.Union);
            Assert.True(b.Compute(), b.Error);
            Assert.True(b.RoundingClean);
            Assert.Equal(0, b.Rounding.RemovedComponents);
            Assert.True(b.Result.TriangleCount > solids[0].TriangleCount);
            Assert.Equal("", ExactPlaces.Wrong(b.Result));
        }

        // the other way: close below a slope of one unit per cell, all corners inside, and the middle of the upper triangle is rounded to the outside
        [Theory]
        [InlineData(true)] [InlineData(false)]
        public void ARoundedMiddleOutside_DoesNotSaveAPartInside(bool solid)
        {
            DMesh3 m = With(Block((x, y) => x + 1), solid, (3.05, 1.2, 4), (3.1, 2.7, 4), (2.05, 1.9, 3), (2.7, 1.9, 2));
            Check(m, solid);
        }

        // where triangles still meet, the result is not clean and nothing goes; a removed part leaves no defects behind
        [Fact]
        public void WithDefectsLeft()
        {
            DMesh3 crossing = With(With(Block((x, y) => 0), true, Tetrahedron(-3, -1)), true, (0.2, 0.2, -4000), (0.8, 0.3, -4000), (0.5, 0.8, -4000), (0.5, 0.4, 4000));
            var r = new MeshRoundingRepair(crossing) { SharedPositionsTouch = true, RemoveMisplacedParts = true, RemoveTinyComponents = false, MaxPasses = 0 };
            Assert.False(r.Apply());
            Assert.True(r.RemainingIntersections > 0);
            Assert.Equal(0, r.RemovedComponents);

            // (four triangles of an area below the degenerate one)
            const double w = 4e-6;
            DMesh3 tiny = With(Block((x, y) => 0), true, (1.3, 1.2, -3), (1.3 + w, 1.2, -3), (1.3, 1.2 + w, -3), (1.3 + w / 4, 1.2 + w / 4, -1));
            r = new MeshRoundingRepair(tiny) { SharedPositionsTouch = true, RemoveMisplacedParts = true, RemoveTinyComponents = false, MaxPasses = 0 };
            Assert.True(r.Apply());
            Assert.True(r.InitialDegenerate > 0);
            Assert.Equal(1, r.RemovedComponents);
            Assert.Equal(0, r.RemainingDegenerate);
        }

        // the repeated repairs of a Boolean (RoundingRetryOrders) take the step, too
        [Fact]
        public void TheRetry_TakesTheStepOver()
        {
            foreach (bool on in new[] { false, true })
                Assert.Equal(on, ExactMeshBoolean.retry_repair(new DMesh3(), new MeshRoundingRepair(new DMesh3()) { RemoveMisplacedParts = on }, 1, false).RemoveMisplacedParts);
        }

        /// <summary> a thin part on the wrong side with a right one inside it: only the outer one goes (the inner one sees winding number 2 or -1) </summary>
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Nested_OnlyTheOuterOneGoes(bool solidOuter)
        {
            const double U = 1.0 / (1 << 22), F = 1 << 30;
            var m = new DMesh3();
            void Tet(double z, double r, double h, bool solid)
            {
                int a = m.AppendVertex(new Vector3d(F - r, F - r, z)), b = m.AppendVertex(new Vector3d(F + r, F - r, z));
                int c = m.AppendVertex(new Vector3d(F, F + r, z)), d = m.AppendVertex(new Vector3d(F, F - r / 4, z + h));
                foreach (var (i, j, k) in new[] { (a, c, b), (a, b, d), (b, c, d), (c, a, d) })
                    if (solid) m.AppendTriangle(i, j, k); else m.AppendTriangle(i, k, j);
            }
            double z0 = solidOuter ? F : F + 8;
            Tet(F - 2, 8, 6, true);
            Tet(z0, 0.5, 11 * U, solidOuter);
            Tet(z0 + 3 * U, 0.0625, 2 * U, !solidOuter);
            var r = new MeshRoundingRepair(new DMesh3(m)) { SharedPositionsTouch = true, RemoveMisplacedParts = true, MaxPasses = 0, RemoveTinyComponents = false };
            r.Apply();
            Assert.Equal(0, r.InitialIntersections);
            Assert.Equal(1, r.RemovedComponents);
            Assert.Equal(8, r.Mesh.TriangleCount);
            Assert.Equal("", ExactPlaces.Wrong(r.Mesh));
        }
    }
}
