using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2609 follow-up of #2628 (owner decision 2026-12-12): the opt-in MeshRobustRepair.CheckInsideOut reverses an input that is inside out as a whole before any
    /// other stage, so that the repair is the repair of its mirror. Default off: an outward cavity that touches the wall of an inside-out body is reversed with
    /// the body (a documented limit of the nonzero rule); with the option it stays a cavity, as in the mirror.
    /// </summary>
    public class CheckInsideOutTests
    {
        static DMesh3 Box(Vector3d c, double h)
        {
            var g = new TrivialBox3Generator { Box = new Box3d(c, new Vector3d(h, h, h)), NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        // the body of half size 5 with an inward cube of half size 1 at (x, 0, 0): touches the wall at x = 4, dents it at 4.6
        static DMesh3 HollowBody(double x)
        {
            DMesh3 m = Box(Vector3d.Zero, 5.0);
            DMesh3 c = Box(new Vector3d(x, 0, 0), 1.0);
            c.ReverseOrientation(false);
            MeshEditor.Append(m, c);
            return m;
        }

        static DMesh3 Mirror(DMesh3 m)
        {
            var r = new DMesh3(m);
            r.ReverseOrientation(false);
            return r;
        }

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        static MeshRobustRepair Repaired(DMesh3 m, bool check)
        {
            var r = new MeshRobustRepair(new DMesh3(m)) { CheckInsideOut = check };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            return r;
        }

        [Fact]
        public void DefaultIsOff() => Assert.False(new MeshRobustRepair(new DMesh3()).CheckInsideOut);

        [Theory]
        [InlineData(4.0, 992.0)]
        [InlineData(4.6, 994.4)]
        public void AnInsideOutHollowBody_WithTheOption_IsRepairedLikeItsMirror(double x, double volume)
        {
            DMesh3 inside = Mirror(HollowBody(x));
            var mirror = Repaired(HollowBody(x), false);
            var on = Repaired(inside, true);
            Assert.True(on.InputReversedAsAWhole);
            Assert.False(mirror.InputReversedAsAWhole);
            Assert.Equal(Volume(mirror.Mesh), Volume(on.Mesh), 6);
            Assert.Equal(volume, Volume(on.Mesh), 6);
            Assert.Equal(mirror.ComponentsFlippedByNesting, on.ComponentsFlippedByNesting);
            // (the option is the repair of the mirror; without it a cavity that dents the wall is lost, the limit of the default; one that only touches it is cut out again)
            var off = Repaired(inside, false);
            Assert.False(off.InputReversedAsAWhole);
            Assert.Equal(x == 4.0 ? 992.0 : 1002.4, Volume(off.Mesh), 6);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TheOption_GivesTheMirrorsRepair_InEveryFrame(string name)
        {
            // (dented through the wall, not touching: the points of a wall that is only touched are decided by rounding in a rotated frame)
            Similarity sim = Similarity.ByName(name);
            DMesh3 reference = Repaired(HollowBody(4.6), false).Mesh;
            var r = new MeshRobustRepair(Invariance.Transformed(Mirror(HollowBody(4.6)), sim)) { CheckInsideOut = true };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.InputReversedAsAWhole);
            DMesh3 back = Invariance.MappedBack(r.Mesh, sim);
            // (a rotated frame rounds the result to its grid, a volume change of about 1e-5 of the diagonal, as for every repair)
            Assert.Equal(Volume(reference), Volume(back), 3);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
        }

        [Fact]
        public void PowersOfTwoScales_GiveTheSameResultBitForBit()
        {
            DMesh3 first = null;
            foreach (Similarity sim in new[] { Similarity.Identity, Similarity.Pow2Small, Similarity.Pow2Large }) {
                var r = new MeshRobustRepair(Invariance.Transformed(Mirror(HollowBody(4.6)), sim)) { CheckInsideOut = true };
                Assert.True(r.Apply(), r.ResultReason);
                DMesh3 back = Invariance.MappedBack(r.Mesh, sim);
                if (first == null) { first = back; continue; }
                Assert.Equal(first.TriangleCount, back.TriangleCount);
                Assert.Equal(first.VertexCount, back.VertexCount);
                foreach (int v in first.VertexIndices())
                    Assert.Equal(first.GetVertex(v), back.GetVertex(v));
            }
        }

        [Fact]
        public void AnOutwardInput_IsNotChanged_ByTheOption_BitForBit()
        {
            foreach (double x in new[] { 4.0, 4.6, 2.0 }) {
                var off = Repaired(HollowBody(x), false);
                var on = Repaired(HollowBody(x), true);
                Assert.False(on.InputReversedAsAWhole);
                Assert.Equal(off.Mesh.TriangleCount, on.Mesh.TriangleCount);
                foreach (int v in off.Mesh.VertexIndices())
                    Assert.Equal(off.Mesh.GetVertex(v), on.Mesh.GetVertex(v));
                foreach (int t in off.Mesh.TriangleIndices())
                    Assert.Equal(off.Mesh.GetTriangle(t), on.Mesh.GetTriangle(t));
            }
        }

        [Fact]
        public void AnInsideOutSolid_WithTheOption_IsRepairedOutward()
        {
            DMesh3 inside = Mirror(Box(Vector3d.Zero, 5.0));
            var on = Repaired(inside, true);
            Assert.True(on.InputReversedAsAWhole);
            Assert.Equal(1000.0, Volume(on.Mesh), 6);
        }

        [Fact]
        public void ANestedPairInsideOut_WithTheOption_IsTheMirrorsUnion()
        {
            // an outward cube in an outward cube, everything reversed: the mirror merges, so does the option
            DMesh3 pair = Box(Vector3d.Zero, 5.0);
            MeshEditor.Append(pair, Box(new Vector3d(1, 0, 0), 1.0));
            var mirror = Repaired(pair, false);
            var on = Repaired(Mirror(pair), true);
            Assert.True(on.InputReversedAsAWhole);
            Assert.Equal(Volume(mirror.Mesh), Volume(on.Mesh), 6);
        }

        [Fact]
        public void AFlatSheet_IsATie_AndIsNotReversed()
        {
            var sheet = new DMesh3();
            sheet.AppendVertex(new Vector3d(0, 0, 0)); sheet.AppendVertex(new Vector3d(4, 0, 0)); sheet.AppendVertex(new Vector3d(4, 4, 0)); sheet.AppendVertex(new Vector3d(0, 4, 0));
            sheet.AppendTriangle(0, 2, 1); sheet.AppendTriangle(0, 3, 2);
            DMesh3 before = new DMesh3(sheet);
            var r = new MeshRobustRepair(sheet) { CheckInsideOut = true };
            r.Apply();
            Assert.False(r.InputReversedAsAWhole);
            Assert.True(WindingContouring.InsideOutAsAWhole(before) == false);
        }

        [Fact]
        public void AFailedApply_LeavesTheInputAsGiven()
        {
            // coordinates far beyond the supported range: Apply() is false with OutsideRange and Mesh is not replaced; the reversal the option made is undone
            DMesh3 m = Mirror(Box(Vector3d.Zero, 1e200));
            DMesh3 given = new DMesh3(m);
            Assert.True(WindingContouring.InsideOutAsAWhole(given));
            var r = new MeshRobustRepair(m) { CheckInsideOut = true };
            Assert.False(r.Apply());
            Assert.False(r.InputReversedAsAWhole);
            Assert.Same(m, r.Mesh);
            Assert.Equal(given.TriangleCount, m.TriangleCount);
            foreach (int t in given.TriangleIndices())
                Assert.Equal(given.GetTriangle(t), m.GetTriangle(t));
        }

        [Fact]
        public void ReusingTheInstance_GivesTheSameResult()
        {
            var r = new MeshRobustRepair(Mirror(HollowBody(4.0))) { CheckInsideOut = true };
            Assert.True(r.Apply(), r.ResultReason);
            double first = Volume(r.Mesh);
            // a second Apply on the repaired (outward) mesh: nothing to reverse
            Assert.True(r.Apply(), r.ResultReason);
            Assert.False(r.InputReversedAsAWhole);
            Assert.Equal(first, Volume(r.Mesh), 6);
            // a fresh inside-out input on the same instance: reversed again
            r.Mesh = Mirror(HollowBody(4.0));
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.InputReversedAsAWhole);
            Assert.Equal(first, Volume(r.Mesh), 6);
        }
    }
}
