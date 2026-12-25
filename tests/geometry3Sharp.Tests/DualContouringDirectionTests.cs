// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The triangles of DualContouring face away from the inside of the field ("inside is where the field is greater than IsoValue"), also where the
    /// volume of the result is negative: a cavity, an open surface (#3930). The judge asks the field on both sides of each triangle, not the volume.
    /// </summary>
    public class DualContouringDirectionTests
    {
        class Fn : ImplicitFunction3d
        {
            readonly Func<Vector3d, double> f;
            public Fn(Func<Vector3d, double> f) { this.f = f; }
            public double Value(ref Vector3d p) { return f(p); }
        }

        static double Ball(Vector3d p, double x, double r) { return p.Distance(new Vector3d(x, 0.013, 0.017)) - r; }
        static double Gyroid(Vector3d p, double shift)
        {
            double k = 3, x = k * p.x + shift, y = k * p.y, z = k * p.z;
            return (Math.Sin(x) * Math.Cos(y) + Math.Sin(y) * Math.Cos(z) + Math.Sin(z) * Math.Cos(x)) / k;
        }

        static double Sheet(Vector3d p) { return 0.8 * (p.z + 0.1 - 0.2 * Math.Sin(2 * p.x) * Math.Cos(2 * p.y)); }

        // distance fields: inside is below 0
        static Func<Vector3d, double> Shape(string name)
        {
            switch (name) {
                case "ball": return p => Ball(p, 0.1, 0.7);
                case "cavity": return p => -Ball(p, 0.1, 0.7);
                case "cavity with a ball in it": return p => Math.Min(-Ball(p, 0, 0.8), Ball(p, 0.1, 0.4));
                case "hollow ball": return p => Math.Max(Ball(p, 0, 0.8), -Ball(p, 0.1, 0.4));
                case "box cavity": return p => 0.63 - Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y - 0.02), Math.Abs(p.z)));
                case "sheet": return Sheet;
                case "sheet from above": return p => -Sheet(p);
                case "gyroid": return p => Gyroid(p, 0.4);
                case "gyroid 2": return p => Gyroid(p, 2.1);
                case "gyroid 3": return p => -Gyroid(p, 0.4);
                default: throw new ArgumentException(name);
            }
        }
        public static readonly string[] Shapes = { "ball", "cavity", "cavity with a ball in it", "hollow ball", "box cavity", "sheet", "sheet from above", "gyroid", "gyroid 2", "gyroid 3" };
        public static IEnumerable<object[]> AllShapes() { return Shapes.Select(s => new object[] { s }); }

        static readonly AxisAlignedBox3d Box = new AxisAlignedBox3d(new Vector3d(-1.03, -1.01, -1.02), new Vector3d(1.05, 1.04, 1.03));
        const double Cell = 0.11;

        static DualContouring Make(Func<Vector3d, double> f, bool insideIsLess, bool simplify)
        {
            return new DualContouring() { Implicit = new Fn(insideIsLess ? f : (p => -f(p))), InsideIsLess = insideIsLess, CellSize = Cell, Bounds = Box, Simplify = simplify };
        }

        // the share of the area whose triangles have the inside behind them and the outside in front, a quarter of a cell away
        static void AssertFacesOutward(DMesh3 m, Func<Vector3d, double> f, double cell, string context)
        {
            Assert.True(m.TriangleCount > 0, context);
            double right = 0, wrong = 0;
            foreach (int t in m.TriangleIndices()) {
                Vector3d c = m.GetTriCentroid(t), n = m.GetTriNormal(t);
                double front = f(c + 0.25 * cell * n), back = f(c - 0.25 * cell * n);
                if (front > 0 && back < 0) right += m.GetTriArea(t);
                else if (front < 0 && back > 0) wrong += m.GetTriArea(t);
            }
            // (single needles on a curved surface can lean over: far below a thousandth of the area)
            double all = m.TriangleIndices().Sum(t => m.GetTriArea(t));
            Assert.True(wrong < 0.001 * all && right > 0.95 * all, context + ": area right " + right + ", turned over " + wrong);
            Assert.Equal(0, MeshRepairMetrics.InconsistentlyOrientedEdges(m));
        }

        [Theory]
        [MemberData(nameof(AllShapes))]
        public void TrianglesFaceAwayFromTheInside(string shape)
        {
            Func<Vector3d, double> f = Shape(shape);
            foreach (bool less in new[] { true, false })
                foreach (bool simplify in new[] { true, false })
                    foreach (bool exact in new[] { true, false }) {
                        DualContouring dc = Make(f, less, simplify);
                        dc.ExactHermite = exact;
                        dc.Generate();
                        AssertFacesOutward(dc.Mesh, f, Cell, shape + ", InsideIsLess " + less + ", Simplify " + simplify + ", ExactHermite " + exact);
                    }
        }

        [Fact]
        public void Cavity_HasTheVolumeOfTheHole_WithTheSignOfMarchingCubes()
        {
            double ball = 4 * Math.PI / 3 * Math.Pow(0.7, 3);
            foreach (bool simplify in new[] { true, false }) {
                DualContouring dc = Make(Shape("cavity"), true, simplify);
                dc.Generate();
                Assert.True(dc.Mesh.IsClosed() && dc.SelfIntersectionFree);
                Assert.InRange(Invariance.Volume(dc.Mesh), -1.05 * ball, -0.95 * ball);
            }
            var mc = new MarchingCubes() { Implicit = new Fn(Shape("cavity")), IsoValue = 0, Bounds = Box, CubeSize = Cell, RootMode = MarchingCubes.RootfindingModes.Bisection };
            mc.Generate();
            Assert.InRange(Invariance.Volume(mc.Mesh), -1.05 * ball, -0.95 * ball);
        }

        // the cavity is the ball's surface seen from the other side: the same vertices, each triangle turned over
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void TheNegatedField_TurnsTheSurfaceOver(bool simplify)
        {
            DualContouring solid = Make(Shape("ball"), true, simplify), cavity = Make(Shape("cavity"), true, simplify);
            solid.Generate();
            cavity.Generate();
            AssertFacesOutward(solid.Mesh, Shape("ball"), Cell, "ball");
            Assert.True(Invariance.Volume(solid.Mesh) > 0);
            Assert.Equal(solid.Mesh.TriangleCount, cavity.Mesh.TriangleCount);
            Assert.InRange(Invariance.Volume(solid.Mesh) + Invariance.Volume(cavity.Mesh), -1e-9, 1e-9);
        }

        // a cavity of sparse cells, plain and refined around one place
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SparseCells_KeepTheDirectionOfTheField(bool refine)
        {
            Func<Vector3d, double> f = Shape("cavity");
            Func<Vector3i, double, Vector3d> node = (c, h) => Box.Min + h * new Vector3d(c.x, c.y, c.z);
            var cells = new List<Vector3i>();
            Func<Vector3i, double, bool> crossed = (c, h) => {
                bool any = false, all = true;
                for (int k = 0; k < 8; ++k) { bool s = f(node(new Vector3i(c.x + (k & 1), c.y + (k >> 1 & 1), c.z + (k >> 2)), h)) < 0; any |= s; all &= s; }
                return any && !all;
            };
            for (int x = 0; x < 18; ++x) for (int y = 0; y < 18; ++y) for (int z = 0; z < 18; ++z)
                if (crossed(new Vector3i(x, y, z), Cell)) cells.Add(new Vector3i(x, y, z));
            DualContouring dc = Make(f, true, false);
            dc.CandidateCells = cells;
            dc.NodeValueF = c => f(node(c, Cell));
            if (refine) {
                var coarse = cells.Where(c => c.x < 9).ToList();
                var fine = new List<Vector3i>();
                foreach (Vector3i c in coarse) for (int k = 0; k < 8; ++k) {
                    var s = new Vector3i(2 * c.x + (k & 1), 2 * c.y + (k >> 1 & 1), 2 * c.z + (k >> 2));
                    if (crossed(s, 0.5 * Cell)) fine.Add(s);
                }
                dc.SetRefinement(2, coarse, fine, c => f(node(c, 0.5 * Cell)));
            }
            dc.Generate();
            Assert.True(dc.Mesh.IsClosed());
            AssertFacesOutward(dc.Mesh, f, Cell, "refine " + refine);
        }

        [Theory]
        [InlineData("cavity")]
        [InlineData("gyroid")]
        [InlineData("gyroid 3")]
        public void SameDirectionInEveryFrame(string shape)
        {
            foreach (bool simplify in new[] { true, false }) {
                DMesh3 plain = null;
                foreach (Similarity s in Similarity.All()) {
                    Func<Vector3d, double> f = p => s.Scale * Shape(shape)(s.Inverse(p));
                    var box = new AxisAlignedBox3d(s.Apply(Box.Corner(0)));
                    for (int c = 1; c < 8; ++c) box.Contain(s.Apply(Box.Corner(c)));
                    var dc = new DualContouring() { Implicit = new Fn(f), InsideIsLess = true, CellSize = s.Scale * Cell, Bounds = box, Simplify = simplify };
                    dc.Generate();
                    // (a turned box cuts another piece out of the gyroid: only the direction is compared there)
                    AssertFacesOutward(dc.Mesh, f, s.Scale * Cell, shape + ", " + s.Name);
                    if (plain == null) plain = dc.Mesh;
                    else if (s.IsExact) Assert.Equal("", Invariance.GeometricDifference(plain, Invariance.MappedBack(dc.Mesh, s)));
                }
            }
        }

        [Fact]
        public void ParallelEqualsSerial_AndASecondRunIsTheSame()
        {
            foreach (bool simplify in new[] { true, false }) {
                DualContouring dc = Make(Shape("gyroid 3"), true, simplify), serial = Make(Shape("gyroid 3"), true, simplify);
                serial.ParallelCompute = false;
                dc.Generate();
                serial.Generate();
                DMesh3 first = dc.Mesh;
                Assert.Equal("", Invariance.Difference(first, serial.Mesh));
                dc.Generate();
                Assert.Equal("", Invariance.Difference(first, dc.Mesh));
            }
        }
    }
}
