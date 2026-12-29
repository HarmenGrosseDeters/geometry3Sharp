using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // Closed parts that MeshAutoRepair left inside out, collapsed or filled without a word: far from each other or tiny beside the whole (#4675, #4676), flat hollow spaces (#4677), closed slivers (#4678)
    public class MeshAutoRepairClosedPartsTests
    {
        static DMesh3 Box(Vector3d min, Vector3d size, bool inward = false)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(min + 0.5 * size, 0.5 * size), NoSharedVertices = false }.Generate().MakeDMesh();
            m = new DMesh3(m, false, MeshComponents.None);
            if (inward) m.ReverseOrientation();
            return m;
        }

        static DMesh3 Box(double x, double size, bool inward = false) => Box(new Vector3d(x, 0, 0), size * Vector3d.One, inward);

        static DMesh3 Together(params DMesh3[] parts)
        {
            var all = new DMesh3();
            foreach (DMesh3 part in parts) MeshEditor.Append(all, part);
            return all;
        }

        static DMesh3 Turned(DMesh3 m, bool turned)
        {
            var r = new Quaterniond(new Vector3d(0.3, -0.9, 0.6).Normalized, 71.3).ToRotationMatrix();
            foreach (int v in turned ? m.VertexIndices().ToArray() : new int[0]) m.SetVertex(v, r * m.GetVertex(v));
            return m;
        }

        // touches: parts so flat that rounding lets their sides cross, which the result reports
        static MeshAutoRepair Repaired(DMesh3 m, bool touches = false)
        {
            var r = new MeshAutoRepair(m);
            Assert.True(r.Apply());
            Assert.True(r.Mesh.IsClosed());
            Assert.True(touches || r.ResultSelfIntersects == false);
            return r;
        }

        static double[] Volumes(DMesh3 m)
        {
            var parts = new MeshConnectedComponents(m);
            parts.FindConnectedT();
            return parts.Components.Select(c => {
                Vector3d o = m.GetTriVertex(c.Indices[0], 0);
                return c.Indices.Sum(t => (m.GetTriVertex(t, 0) - o).Dot((m.GetTriVertex(t, 1) - o).Cross(m.GetTriVertex(t, 2) - o))) / 6;
            }).OrderByDescending(v => v).ToArray();
        }

        static void AssertSolid(DMesh3 m) => Assert.Equal(MeshRobustRepair.Defects.None, MeshRobustRepair.FindDefects(m, true) & MeshRobustRepair.Defects.InsideOutComponents);

        [Fact]
        public void InsideOutPartsFarApart_AreTurned()
        {
            var r = Repaired(Together(Box(0, 1, true), Box(100000, 1, true)));
            Assert.Equal(new[] { 1.0, 1.0 }, Volumes(r.Mesh));
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ATinyPartBesideALargeOne_IsTurned(bool inward)
        {
            var r = Repaired(Together(Box(0, 1000), Box(1100, 0.02, inward)));
            Assert.Equal(0, r.KeptHollowSpaces);
            double[] volumes = Volumes(r.Mesh);
            Assert.Equal(1e9, volumes[0], 3);
            Assert.InRange(volumes[1], 7.99e-6, 8.01e-6);
        }

        // (an open one has no volume: the rays are asked again at its own size)
        [Fact]
        public void ATinyOpenPartBesideALargeOne_IsTurned()
        {
            foreach (bool inward in new[] { false, true }) {
                DMesh3 cup = Box(1100, 0.02, inward);
                cup.RemoveTriangle(cup.TriangleIndices().First(t => Math.Abs(cup.GetTriNormal(t).z) > 0.9), true, false);
                DMesh3 m = Together(Box(0, 1000), cup);
                var orientation = new MeshRepairOrientation(m);
                orientation.OrientComponents();
                orientation.SolveGlobalOrientation();
                int up = m.TriangleIndices().Last(t => Math.Abs(m.GetTriNormal(t).x) > 0.9);
                Vector3d c = m.GetTriCentroid(up);
                Assert.True(m.GetTriNormal(up).x * (c.x - 1100.01) > 0);
            }
        }

        [Fact]
        public void ATinyHollowSpace_StaysHollow()
        {
            var r = Repaired(Together(Box(0, 1000), Box(new Vector3d(500, 500, 500), 0.02 * Vector3d.One, true)));
            Assert.Equal(1, r.KeptHollowSpaces);
            Assert.InRange(Volumes(r.Mesh)[1], -8.01e-6, -7.99e-6);
        }

        [Theory]
        [InlineData(0.0005)]
        [InlineData(0.001)]
        [InlineData(0.0015)]
        public void ATinyClosedPart_KeepsItsVolume(double size)
        {
            foreach (bool inward in new[] { false, true }) {
                var r = Repaired(Together(Box(0, 1000), Box(1100, size, inward)));
                AssertSolid(r.Mesh);
                Assert.InRange(Volumes(r.Mesh)[1] / (size * size * size), 1 - 1.1e-4, 1 + 1.1e-4);
            }
        }

        // a plate of height + 0.0006 around a hollow space without its lid: half of the wall of the space is made by the repair, so the file does not say what it is
        [Theory]
        [InlineData(0.0002)]
        [InlineData(0.0004)]
        [InlineData(0.001)]
        public void AFlatHollowSpaceThatIsFilled_IsReported(double height)
        {
            DMesh3 space = Box(new Vector3d(0.1, 0.1, 0.0003), new Vector3d(10, 10, height), true);
            foreach (int t in space.TriangleIndices().Where(t => Math.Abs(space.GetTriCentroid(t).z - 0.0003 - height) < 1e-7).ToList())
                space.RemoveTriangle(t, true, false);
            var r = Repaired(Together(Box(Vector3d.Zero, new Vector3d(10.2, 10.2, height + 0.0006)), space));
            Assert.Equal(1, r.KeptHollowSpaces + r.UnclearHollowSpaces);
        }

        // (the same space in a thicker body holds less than 1e-4 of its volume, as the slivers that the repair makes of loose triangles: no mark)
        [Theory]
        [InlineData(0.1, 1)]
        [InlineData(5, 0)]
        public void AFlatHollowSpace_IsReportedByItsShareOfTheVolume(double height, int reported)
        {
            DMesh3 space = Box(new Vector3d(0.5, 0.5, 0.5 * height), new Vector3d(4, 4, 0.0001), true);
            foreach (int t in space.TriangleIndices().Where(t => Math.Abs(space.GetTriCentroid(t).z - 0.5 * height - 0.0001) < 1e-7).ToList())
                space.RemoveTriangle(t, true, false);
            var r = Repaired(Together(Box(Vector3d.Zero, new Vector3d(5, 5, height)), space));
            Assert.Equal(0, r.KeptHollowSpaces);
            Assert.Equal(reported, r.UnclearHollowSpaces);
        }

        [Theory]
        [InlineData(1e-7)]
        [InlineData(1e-6)]
        [InlineData(1e-4)]
        public void ALooseLidClosedToASliver_IsNotInsideOut(double gap)
        {
            foreach (bool turned in new[] { false, true }) {
                DMesh3 m = Box(0, 10);
                double z = 10 + gap * Math.Sqrt(300);
                int a = m.AppendVertex(new Vector3d(0, 0, z)), b = m.AppendVertex(new Vector3d(10, 0, z)), c = m.AppendVertex(new Vector3d(10, 10, z)), d = m.AppendVertex(new Vector3d(0, 10, z));
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
                AssertSolid(Repaired(Turned(m, turned), true).Mesh);
            }
        }

        [Theory]
        [InlineData(1e-15)]
        [InlineData(1e-14)]
        [InlineData(1e-13)]
        [InlineData(1e-9)]
        public void AThinPlateInsideOut_IsTurned(double thickness)
        {
            foreach (bool turned in new[] { false, true })
                AssertSolid(Repaired(Turned(Box(Vector3d.Zero, new Vector3d(10, 10, thickness), true), turned), true).Mesh);
        }

        // small and flat beside a large part: its rounding goes by its own box. By that of the whole it would count as too flat to tell
        [Theory]
        [InlineData(4.4e-5, 2e-15)]
        [InlineData(1e-3, 2e-15)]
        [InlineData(4.4e-5, 7.5e-15)]
        public void ASmallThinPlateInsideOut_BesideALargePart_IsTurned(double width, double thickness)
        {
            foreach (bool turned in new[] { false, true }) {
                DMesh3 m = Together(Box(20, 10), Turned(Box(Vector3d.Zero, new Vector3d(width, width, thickness), true), turned));
                AssertSolid(Repaired(m, true).Mesh);
            }
        }

        // a tiny part inside out, one of the size of the shortest edges, a tiny hollow space and a flat plate inside out
        [Fact]
        public void EveryFrame_GivesTheSameParts_AndARepeatTheSameMesh()
        {
            DMesh3 m = Together(Box(0, 1000), Box(1100, 0.02, true), Box(1200, 0.001), Box(new Vector3d(500, 500, 500), 0.02 * Vector3d.One, true), Box(new Vector3d(1300, 0, 0), new Vector3d(10, 10, 1e-3), true));
            MeshAutoRepair plain = Repaired(m);
            Assert.Equal("", Invariance.Difference(plain.Mesh, Repaired(m).Mesh));
            Assert.Equal(new[] { 1e9, 0.1, 8e-6, 1e-9, -8e-6 }, Volumes(plain.Mesh).Select(v => double.Parse(v.ToString("G2", System.Globalization.CultureInfo.InvariantCulture), System.Globalization.CultureInfo.InvariantCulture)));
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(m);
                foreach (int v in moved.VertexIndices())
                    moved.SetVertex(v, s.Apply(m.GetVertex(v)));
                MeshAutoRepair repair = Repaired(moved);
                Assert.Equal(1, repair.KeptHollowSpaces);
                Assert.Equal(new[] { 1, 1, 1, 1, -1 }, Volumes(repair.Mesh).Select(Math.Sign));
                if (s.IsExact) {
                    var scaled = new DMesh3(plain.Mesh);
                    MeshTransforms.Scale(scaled, s.Scale);
                    Assert.Equal("", Invariance.Difference(scaled, repair.Mesh));
                }
            }
        }

        // An open sheet without thickness has no volume that says anything: its corners are only rounded onto the plane. It is seen equally from both sides and stays as it is
        [Fact]
        public void ATiltedOpenSheet_StaysAsItIs()
        {
            for (int k = 0; k < 20; ++k) {
                var sheet = new DMesh3();
                Quaterniond turn = Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 7 + 11 * k);
                for (int i = 0; i < 9; ++i) sheet.AppendVertex(turn * new Vector3d(i % 3, i / 3 + 0.1 * (i % 3), 0));
                for (int i = 0; i < 4; ++i) {
                    int v = i % 2 + 3 * (i / 2);
                    sheet.AppendTriangle(v, v + 1, v + 4);
                    sheet.AppendTriangle(v, v + 4, v + 3);
                }
                var before = new DMesh3(sheet);
                var orientation = new MeshRepairOrientation(sheet);
                orientation.OrientComponents();
                orientation.SolveGlobalOrientation();
                Assert.Equal("", Invariance.Difference(before, sheet));
            }
        }

        // A closed part that runs through itself: a cube with two inner walls that lie nearly on each other, each joined to it by a funnel. Its volume is negative, and it faces outward where it can be seen
        [Fact]
        public void AClosedPartOfNegativeVolume_GoesByWhatIsSeen()
        {
            DMesh3 m = Together(Box(0, 2), Box(0.1 * Vector3d.One, 1.8 * Vector3d.One, true), Box(0.11 * Vector3d.One, 1.78 * Vector3d.One, true));
            Index3i[] all = m.TriangleIndices().Select(m.GetTriangle).ToArray();
            Join(0, 12);
            Join(11, 35);
            Assert.True(m.IsClosed());
            Assert.InRange(MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x, -5, -1);
            var before = new DMesh3(m);
            var orientation = new MeshRepairOrientation(m);
            orientation.OrientComponents();
            orientation.SolveGlobalOrientation();
            Assert.Equal("", Invariance.Difference(before, m));

            // triangle t of the cube and i of a wall, which runs the other way, become a funnel between their edges
            void Join(int t, int i)
            {
                Index3i o = all[t], w = all[i];
                m.RemoveTriangle(t, false);
                m.RemoveTriangle(i, false);
                int[] c = { o.a, o.b, o.c }, d = c.Select(v => w.array.OrderBy(x => m.GetVertex(x).Distance(m.GetVertex(v))).First()).ToArray();
                for (int j = 0; j < 3; ++j) {
                    int n = (j + 1) % 3;
                    m.AppendTriangle(c[j], c[n], d[n]);
                    m.AppendTriangle(c[j], d[n], d[j]);
                }
            }
        }

        // a second run on the turned mesh changes nothing
        [Fact]
        public void Orientation_ASecondRunChangesNothing()
        {
            DMesh3 m = Together(Box(0, 1000), Box(1100, 0.02, true));
            var orientation = new MeshRepairOrientation(m);
            orientation.OrientComponents();
            orientation.SolveGlobalOrientation();
            Assert.InRange(Volumes(m)[1], 7.99e-6, 8.01e-6);
            var once = new DMesh3(m);
            orientation.SolveGlobalOrientation();
            Assert.Equal("", Invariance.Difference(once, m));
        }
    }
}
