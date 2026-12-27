using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshAutoRepair turned every component outward: a clean body with a hollow space came back with a second solid in it, and a boolean then counted the space as filled.
    /// </summary>
    public class MeshAutoRepairHollowSpacesTests
    {
        static DMesh3 Box(double a, double b, bool inward = false, double x = 0)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(a + x, a, a), new Vector3d(b + x, b, b))), NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0 != inward)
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

        static DMesh3 Without(DMesh3 m, params int[] triangles)
        {
            foreach (int t in triangles)
                m.RemoveTriangle(t);
            return m;
        }

        static MeshAutoRepair Repaired(DMesh3 m, bool keep = true)
        {
            var repair = new MeshAutoRepair(new DMesh3(m)) { KeepHollowSpaces = keep };
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            return repair;
        }

        static void AssertVolume(double expected, DMesh3 m) => Assert.Equal(1, Invariance.Volume(m) / expected, 9);

        [Theory]
        [InlineData(-1, -1)]        // nothing to repair
        [InlineData(3, -1)]         // a hole in the outer wall
        [InlineData(-1, 3)]         // a hole in the wall of the hollow space
        [InlineData(3, 3)]
        public void AHollowSpace_StaysOne(int outerHole, int innerHole)
        {
            DMesh3 outer = Box(0, 10), inner = Box(3, 6, true);
            DMesh3 m = Join(outerHole < 0 ? outer : Without(outer, outerHole), innerHole < 0 ? inner : Without(inner, innerHole));
            MeshAutoRepair repair = Repaired(m);
            AssertVolume(1000 - 27, repair.Mesh);
            Assert.Equal(1, repair.KeptHollowSpaces);
            Assert.Equal(0, repair.UnclearHollowSpaces);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));

            // (the normals are those of the turned wall)
            foreach (int v in repair.Mesh.VertexIndices())
                if (repair.Mesh.GetVertex(v).x > 1 && repair.Mesh.GetVertex(v).x < 9)
                    Assert.True(((Vector3d)repair.Mesh.GetVertexNormal(v)).Dot(new Vector3d(4.5, 4.5, 4.5) - repair.Mesh.GetVertex(v)) > 0);

            // (the last cleanup removes and turns parts that are inside out: not this one)
            var cleaned = new MeshAutoRepair(new DMesh3(m)) { PostRepairCleanup = true };
            Assert.True(cleaned.Apply());
            AssertVolume(1000 - 27, cleaned.Mesh);

            // a cut through the space opens it
            var cut = new ExactMeshBoolean(repair.Mesh, Box(5, 20), ExactMeshBoolean.Operations.Difference);
            Assert.True(cut.Compute(), cut.Error);
            AssertVolume(1000 - 27 - (125 - 1), cut.Result);

            repair = Repaired(m, false);
            AssertVolume(1000 + 27, repair.Mesh);
            Assert.Equal(0, repair.KeptHollowSpaces);
        }

        [Fact]
        public void OtherComponents_AreTurnedAsBefore()
        {
            // a second solid in the first one
            MeshAutoRepair repair = Repaired(Join(Box(0, 10), Box(3, 6)));
            AssertVolume(1000 + 27, repair.Mesh);
            Assert.Equal(0, repair.KeptHollowSpaces);
            // a body beside the other one that is inside out
            repair = Repaired(Join(Box(0, 10), Box(3, 6, true, 20)));
            AssertVolume(1000 + 27, repair.Mesh);
            Assert.Equal(0, repair.KeptHollowSpaces);
            // a whole file that is inside out
            repair = Repaired(Join(Box(0, 10, true), Box(3, 6)));
            AssertVolume(1000 - 27, repair.Mesh);
            // a body in the hollow space, and a hollow space in that one
            repair = Repaired(Join(Box(0, 10), Box(1, 9, true), Box(2, 8), Box(3, 7, true)));
            AssertVolume(1000 - 512 + 216 - 64, repair.Mesh);
            Assert.Equal(2, repair.KeptHollowSpaces);
        }

        // a wall inside another part is the same triangles as a solid there that is only turned wrong. Another part, in no other one, that is turned wrong says that the file has such parts
        [Fact]
        public void AFileWithAFreePartTurnedWrong_MarksItsHollowSpaces()
        {
            MeshAutoRepair repair = Repaired(Join(Box(0, 10), Box(3, 6, true), Box(1, 2, true, 20)));
            AssertVolume(1000 - 27 + 1, repair.Mesh);
            Assert.Equal(1, repair.KeptHollowSpaces);
            Assert.Equal(1, repair.DoubtfulHollowSpaces);
            // (all parts the right way, in both readings of the file)
            foreach (bool turned in new[] { false, true }) {
                repair = Repaired(Join(Box(0, 10, turned), Box(3, 6, !turned), Box(1, 2, turned, 20)));
                AssertVolume(1000 - 27 + 1, repair.Mesh);
                Assert.Equal(1, repair.KeptHollowSpaces);
                Assert.Equal(0, repair.DoubtfulHollowSpaces);
            }
            // (a body in the hollow space is not free)
            repair = Repaired(Join(Box(0, 10), Box(3, 6, true), Box(4, 5)));
            Assert.Equal(1, repair.KeptHollowSpaces);
            Assert.Equal(0, repair.DoubtfulHollowSpaces);
            // (nothing kept, nothing in doubt)
            Assert.Equal(0, Repaired(Join(Box(0, 10), Box(1, 2, true, 20))).DoubtfulHollowSpaces);
        }

        [Fact]
        public void AWallOfWhichTooLittleIsLeft_IsFilled_AndCounted()
        {
            // (two of the four faces of a tetrahedron)
            var wall = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(4, 4, 4), new Vector3d(6, 6, 4), new Vector3d(6, 4, 6), new Vector3d(4, 6, 6) })
                wall.AppendVertex(v);
            wall.AppendTriangle(0, 2, 1);
            wall.AppendTriangle(0, 1, 3);
            MeshAutoRepair repair = Repaired(Join(Box(0, 10), wall));
            Assert.Equal(0, repair.KeptHollowSpaces);
            Assert.Equal(1, repair.UnclearHollowSpaces);
            Assert.True(Invariance.Volume(repair.Mesh) > 1000);
            // (the same instance again: the counts are those of the last run)
            repair.Apply();
            Assert.Equal(0, repair.UnclearHollowSpaces);
        }

        [Fact]
        public void ATriangleThatIsNotFinite_DoesNotFillTheHollowSpace()
        {
            DMesh3 m = Join(Box(0, 10), Box(3, 6, true));
            int a = m.AppendVertex(new Vector3d(double.NaN, 0, 0)), b = m.AppendVertex(new Vector3d(20, 0, 0)), c = m.AppendVertex(new Vector3d(20, 1, 0));
            m.AppendTriangle(a, b, c);
            var repair = new MeshAutoRepair(m);
            repair.Apply();
            if (repair.Mesh.Vertices().All(v => v.IsFinite))
                Assert.Equal(1, repair.KeptHollowSpaces);
        }

        [Fact]
        public void EveryFrame_KeepsTheHollowSpace_AndARepeatGivesTheSame()
        {
            DMesh3 m = Join(Without(Box(0, 10), 3), Without(Box(3, 6, true), 5));
            MeshAutoRepair plain = Repaired(m);
            Assert.Equal("", Invariance.Difference(plain.Mesh, Repaired(m).Mesh));
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(m);
                foreach (int v in moved.VertexIndices())
                    moved.SetVertex(v, s.Apply(m.GetVertex(v)));
                MeshAutoRepair repair = Repaired(moved);
                Assert.Equal(1, repair.KeptHollowSpaces);
                Assert.Equal(1, Invariance.Volume(repair.Mesh) / (973 * Math.Pow(s.Scale, 3)), 5);
                if (s.IsExact) {
                    var scaled = new DMesh3(plain.Mesh);
                    MeshTransforms.Scale(scaled, s.Scale);
                    Assert.Equal("", Invariance.Difference(scaled, repair.Mesh));
                }
            }
        }

        // found by the nightly pipeline fuzzer (seed 1053576), shrunk
        [Fact]
        public void PipelineChain1053576_Passes()
        {
            var chain = PipelineChain.Parse("cylinder 3 73 | NearDegenerateSolidBoolean 580153 | ExactBoolean 85774 | AutoRepair 709716 | NearDegenerateSolidBoolean 617249");
            PipelineFailure f = PipelineFuzzer.Run(chain, new PipelineOptions { InvarianceRate = 0 });
            Assert.True(f == null, f?.ToString());
        }
    }
}
