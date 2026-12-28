using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // MeshRobustRepairPartSamples: how much of each part's solid a result keeps, by points in the middle of its thickness
    public class MeshRobustRepairPartSamplesTests
    {
        static DMesh3 Box(Vector3d center, Vector3d half, int edgeVertices = 4)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(center, half), EdgeVertices = edgeVertices, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            return m;
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }

        static DMesh3 Soup(DMesh3 mesh, double crack = 0)
        {
            var rnd = new Random(1);
            var m = new DMesh3();
            foreach (int t in mesh.TriangleIndices()) {
                int V(int j) => m.AppendVertex(mesh.GetTriVertex(t, j) + crack * new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble()));
                m.AppendTriangle(V(0), V(1), V(2));
            }
            return m;
        }

        static int FirstWorse(MeshRobustRepairPartSamples s, DMesh3 a, DMesh3 b) { return s.FirstWorse(s.Kept(a), s.Kept(b)); }

        // of a thin plate a few points lie in its middle, between its narrow sides, and the others between its large ones: all count
        [Fact]
        public void AllKept_AsksForTheThinPointsOfAThinPart()
        {
            const double half = 0.01;
            var plate = MeshRobustRepairPartSamples.Take(Box(Vector3d.Zero, new Vector3d(1, 1, half)));
            DMesh3 whole = Box(Vector3d.Zero, new Vector3d(1, 1, half)), cross = Join(Box(Vector3d.Zero, new Vector3d(0.05, 1, half)), Box(Vector3d.Zero, new Vector3d(1, 0.05, half)));
            Assert.True(plate.AllKept(whole, 0.97, 0.02));
            Assert.False(plate.AllKept(cross, 0.97, 0.02));
            Assert.False(plate.AllKept(whole, 0.97, 0.02, () => true));
        }

        [Theory]
        [InlineData(1e-2)]
        [InlineData(1e-4)]
        [InlineData(1e-6)]
        public void AThinPlate_CountsByItsArea_AtAnyThickness(double half)
        {
            DMesh3 box = Box(new Vector3d(0, 0, 0.6), new Vector3d(1, 1, 0.5)), plate = Box(new Vector3d(0, 0, 0.1 - 3 * half), new Vector3d(1, 1, half));
            DMesh3 input = Join(box, plate);
            var s = MeshRobustRepairPartSamples.Take(input);
            Assert.Equal(new int[] { 128, 128 }, s.Count);
            Assert.Equal(s.Count, s.Kept(input));
            Assert.Equal(new int[] { 128, 0 }, s.Kept(box));
            Assert.Equal(1, FirstWorse(s, box, input));
            Assert.Equal(-1, FirstWorse(s, input, box));
            // moved by less than half of the thickness: kept (but for a few points at the rim). A third of it cut off: about a third gone
            DMesh3 moved = Join(box, Box(new Vector3d(0, 0, 0.1 - 2.2 * half), new Vector3d(1, 1, half)));
            Assert.Equal(-1, FirstWorse(s, moved, input));
            DMesh3 cut = Join(box, Box(new Vector3d(-1.0 / 3, 0, 0.1 - 3 * half), new Vector3d(2.0 / 3, 1, half)));
            Assert.InRange(s.Kept(cut)[1], 75, 96);
            Assert.Equal(1, FirstWorse(s, cut, input));
        }

        [Fact]
        public void ALossWithinTheMargin_IsNotWorse()
        {
            DMesh3 input = Box(Vector3d.Zero, Vector3d.One);
            var s = MeshRobustRepairPartSamples.Take(input);
            Assert.Equal(-1, s.FirstWorse(new int[] { 122 }, new int[] { 128 }));
            Assert.Equal(0, s.FirstWorse(new int[] { 121 }, new int[] { 128 }));
            Assert.Equal(-1, s.FirstWorse(new int[] { 10 }, new int[] { 10 }));
        }

        // a part that faces inward has points too, and a result counts by the size of its winding number
        [Fact]
        public void AReversedPart_HasItsPoints()
        {
            DMesh3 reversed = Box(new Vector3d(5, 0, 0), Vector3d.One), box = Box(Vector3d.Zero, Vector3d.One);
            reversed.ReverseOrientation();
            var s = MeshRobustRepairPartSamples.Take(Join(box, reversed));
            Assert.Equal(new int[] { 128, 128 }, s.Count);
            Assert.Equal(s.Count, s.Kept(Join(box, Box(new Vector3d(5, 0, 0), Vector3d.One))));
            Assert.Equal(s.Count, s.Kept(Join(box, reversed)));
            Assert.Equal(new int[] { 128, 0 }, s.Kept(box));
        }

        // the wall of a hollow box: the points of both shells lie in the wall, so a filled hollow keeps all and a lost box none
        [Fact]
        public void AHollow_IsNoSolid()
        {
            DMesh3 inner = Box(Vector3d.Zero, 0.8 * Vector3d.One), outer = Box(Vector3d.Zero, Vector3d.One);
            inner.ReverseOrientation();
            DMesh3 input = Join(outer, inner);
            var s = MeshRobustRepairPartSamples.Take(input);
            Assert.Equal(new int[] { 128, 128 }, s.Count);
            Assert.Equal(s.Count, s.Kept(input));
            Assert.Equal(s.Count, s.Kept(outer));
            Assert.Equal(new int[] { 0, 0 }, s.Kept(Box(Vector3d.Zero, 0.75 * Vector3d.One)));
        }

        // a cracked thin pin that sticks out of a cracked ball: its boxes meet those of the ball, but it has points of its own, so its loss is seen
        [Theory]
        [InlineData(0, 1)]
        [InlineData(1e-8, 1)]
        [InlineData(1e-6, 1)]
        [InlineData(1e-5, 1)]
        [InlineData(1e-5, 1048576)]
        [InlineData(1e-5, 7.62939453125e-6)]
        public void ACrackedThinPin_BesideACrackedBall_IsAPartOfItsOwn(double crack, double scale)
        {
            var sphere = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 8, NoSharedVertices = false };
            DMesh3 ball = sphere.Generate().MakeDMesh(), pin = Box(new Vector3d(0.9, 0.1, 0.2), new Vector3d(1, 4e-4, 4e-4));
            if (Invariance.Volume(ball) < 0)
                ball.ReverseOrientation();
            DMesh3 input = Join(Soup(ball, crack), Soup(pin, crack)), both = Join(ball, pin);
            foreach (DMesh3 m in new DMesh3[] { input, both, ball })
                MeshTransforms.Scale(m, scale);
            var s = MeshRobustRepairPartSamples.Take(input);
            Assert.Equal(2, s.Count.Count(c => c > 0));
            Assert.True(FirstWorse(s, ball, input) >= 0);
            Assert.Equal(-1, FirstWorse(s, both, input));
        }

        // the shorter reach of the two corners counts: a small part close to the corner of a large one is not joined to it by the large one's reach
        [Fact]
        public void ASmallCrackedPart_NearTheCornerOfALargeOne_StaysAPart()
        {
            DMesh3 large = Box(Vector3d.Zero, 0.5 * Vector3d.One), small = Box(0.52 * Vector3d.One, 0.01 * Vector3d.One);
            foreach (bool first in new bool[] { false, true }) {
                int parts;
                MeshRobustRepairPartSamples.parts_by_position(first ? Join(Soup(small, 1e-6), Soup(large, 1e-6)) : Join(Soup(large, 1e-6), Soup(small, 1e-6)), out parts);
                Assert.Equal(2, parts);
            }
            // and at one corner that both have, the shorter of its triangles
            var m = new DMesh3();
            foreach (double size in new double[] { 0.01, 1 }) {
                int a = m.AppendVertex(Vector3d.Zero), b = m.AppendVertex(new Vector3d(size, 0, 0)), c = m.AppendVertex(new Vector3d(0, size, 0));
                m.AppendTriangle(a, b, c);
            }
            m.AppendTriangle(m.AppendVertex(new Vector3d(-0.1, 0, 0)), m.AppendVertex(new Vector3d(-1.1, 0, 0)), m.AppendVertex(new Vector3d(-0.1, -1, 0)));
            int n;
            MeshRobustRepairPartSamples.parts_by_position(m, out n);
            Assert.Equal(2, n);
        }

        // needles so thin that they have an area but no normal: no points, and no exception
        [Fact]
        public void NeedlesWithoutANormal_HaveNoPoints()
        {
            var m = new DMesh3();
            int a = m.AppendVertex(Vector3d.Zero), b = m.AppendVertex(new Vector3d(1, 0, 0)), c = m.AppendVertex(new Vector3d(2, 1e-17, 0)), d = m.AppendVertex(new Vector3d(3, 0, 1e-17));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(b, a, d);
            m.AppendTriangle(c, b, d);
            m.AppendTriangle(a, c, d);
            Assert.True(m.TriangleIndices().All(t => m.GetTriArea(t) > 0 && m.GetTriNormal(t) == Vector3d.Zero));
            Assert.Equal(new int[] { 0 }, MeshRobustRepairPartSamples.Take(m).Count);
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+MeshRobustRepairPartSamplesTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class MeshRobustRepairPartSamplesTests
            {
                // very many corners in one place, all of them loose: the time stays about linear, and they are one part
                [Fact]
                public void ManyLooseTriangles_AtOnePole_AreJoined_InShortTime()
                {
                    const int n = 20000;
                    var rnd = new Random(3);
                    var m = new DMesh3();
                    for (int i = 0; i < n; ++i) {
                        double a = 2 * Math.PI * i / n;
                        Vector3d d = new Vector3d(Math.Cos(a), Math.Sin(a), 0), e = new Vector3d(-d.y, d.x, 0);
                        Vector3d near = 1e-3 * new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
                        m.AppendTriangle(m.AppendVertex(near), m.AppendVertex(d - 0.3 * e), m.AppendVertex(d + 0.3 * e + new Vector3d(0, 0, 1)));
                    }
                    var watch = System.Diagnostics.Stopwatch.StartNew();
                    int parts;
                    MeshRobustRepairPartSamples.parts_by_position(m, out parts);
                    double ms = watch.Elapsed.TotalMilliseconds;
                    Assert.Equal(1, parts);
                    Assert.True(ms < 3000, ms + " ms");
                }
            }
        }

        // loose triangles that fit are one part, beside cracks those whose boxes meet. An open sheet has no solid
        [Fact]
        public void LooseTriangles_AreJoinedByPosition_AndBesideCracksByTheirBoxes()
        {
            DMesh3 plate = Box(Vector3d.Zero, new Vector3d(1, 1, 0.001)), box = Box(new Vector3d(3, 0, 0), Vector3d.One);
            Assert.Equal(new int[] { 128, 128 }, MeshRobustRepairPartSamples.Take(Soup(Join(plate, box))).Count);

            // beside cracks: loose triangles whose boxes meet are one part, apart from another such group; three triangles alone are none
            DMesh3 cracked = Join(Soup(plate, 1e-6), box, Soup(Box(new Vector3d(9, 0, 0), Vector3d.One), 1e-6));
            var s = MeshRobustRepairPartSamples.Take(cracked);
            Assert.Equal(2 * 128 + 128, s.Count.Sum());
            Assert.Equal(3, s.Count.Count(c => c > 0));
            Assert.Equal(0, FirstWorse(s, box, cracked));
            Assert.Equal(128, s.Kept(box).Sum());
            var few = new DMesh3(Soup(plate), false);
            foreach (int t in few.TriangleIndices().Skip(3).ToArray())
                few.RemoveTriangle(t);
            Assert.Equal(0, MeshRobustRepairPartSamples.Take(new DMesh3(few, true)).Count.Sum());
            // (also where they enclose space: the sides of a pyramid without its base)
            var sides = new DMesh3();
            Vector3d[] corner = { new Vector3d(0, 0, 9), new Vector3d(1, 0, 0), new Vector3d(-0.5, 0.8, 0), new Vector3d(-0.5, -0.8, 0) };
            foreach (Vector3d p in corner)
                sides.AppendVertex(p);
            for (int j = 0; j < 3; ++j)
                sides.AppendTriangle(0, 1 + j, 1 + (j + 1) % 3);
            Assert.Equal(new int[] { 0 }, MeshRobustRepairPartSamples.Take(sides).Count);
            var sheet = new DMesh3(plate);
            foreach (int t in sheet.TriangleIndices().Where(t => sheet.GetTriNormal(t).z < 0.5).ToArray())
                sheet.RemoveTriangle(t);
            Assert.Equal(new int[] { 0 }, MeshRobustRepairPartSamples.Take(new DMesh3(sheet, true)).Count);
        }

        [Fact]
        public void EmptyInputsAndResults()
        {
            var s = MeshRobustRepairPartSamples.Take(new DMesh3());
            Assert.Empty(s.Count);
            Assert.Empty(s.Kept(Box(Vector3d.Zero, Vector3d.One)));
            var one = MeshRobustRepairPartSamples.Take(Box(Vector3d.Zero, Vector3d.One));
            Assert.Equal(new int[] { 0 }, one.Kept(new DMesh3()));
        }

        [Fact]
        public void Cancel_GivesNull()
        {
            DMesh3 m = Box(Vector3d.Zero, Vector3d.One);
            Assert.Null(MeshRobustRepairPartSamples.Take(m, () => true));
            Assert.Null(MeshRobustRepairPartSamples.Take(m).Kept(m, () => true));
        }

        // the loops write by index: the same counts for a parallel run, a serial one and one backwards, and for 2^k scaled inputs
        [Fact]
        public void SameCounts_ParallelSerialRepeatedAndScaled()
        {
            DMesh3 plate = Box(new Vector3d(0.3, 0.1, 1.2), new Vector3d(1, 1, 1e-4), 5), box = Box(Vector3d.Zero, Vector3d.One, 5);
            MeshTransforms.Rotate(plate, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 33));
            DMesh3 input = Soup(Join(box, plate)), result = Join(box, Box(new Vector3d(0.3, 0.1, 1.2), new Vector3d(0.5, 1, 0.2)));
            int[] Counts(double scale) {
                DMesh3 a = new DMesh3(input), b = new DMesh3(result);
                foreach (DMesh3 m in new DMesh3[] { a, b })
                    foreach (int v in m.VertexIndices())
                        m.SetVertex(v, scale * m.GetVertex(v));
                var s = MeshRobustRepairPartSamples.Take(a);
                return s.Count.Concat(s.Kept(b)).ToArray();
            }
            int[] first = Counts(1);
            Assert.InRange(first[3], 1, first[1] - 1);
            Assert.Equal(first, Counts(1));
            foreach (int k in new int[] { -31, 20 })
                Assert.Equal(first, Counts(Math.Pow(2, k)));
            try {
                gParallel.SerialOnThisThread = true;
                Assert.Equal(first, Counts(1));
                gParallel.SerialOrderOnThisThread = -1;
                Assert.Equal(first, Counts(1));
            } finally {
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.SerialOnThisThread = false;
            }
        }
    }
}
