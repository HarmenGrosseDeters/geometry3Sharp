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
        public void TheCounts_AreThoseOfTheLastRun()
        {
            var repair = new MeshAutoRepair(Join(Box(0, 10), Box(3, 6, true), Box(1, 2, true, 20)));
            Assert.True(repair.Apply());
            Assert.Equal((1, 1), (repair.KeptHollowSpaces, repair.DoubtfulHollowSpaces));
            repair.KeepHollowSpaces = false;
            Assert.True(repair.Apply());
            Assert.Equal((0, 0, 0), (repair.KeptHollowSpaces, repair.DoubtfulHollowSpaces, repair.UnclearHollowSpaces));
        }

        sealed class Look : PipelineStep
        {
            public DMesh3 Seen;
            public override string Name => "Look";
            public override FuzzStepResult Run(DMesh3 m, Random rng) { Seen = new DMesh3(m); return new FuzzStepResult(); }
        }

        // #4341: a chain of the nightly fuzzer, shortened. The repair filled the hollow space that the boolean before it had made, and the test spoke of the boolean after it
        [Fact]
        public void AHollowSpaceThatABooleanMade_StaysOne()
        {
            const string made = "cylinder 3 73 | NearDegenerateSolidBoolean 580153 | ExactBoolean 85774";
            DMesh3 After(string chain)
            {
                var look = new Look();
                PipelineFailure f = PipelineFuzzer.Run(PipelineChain.Parse(chain + " | Look 1"), new PipelineOptions { Steps = PipelineFuzzer.AllSteps.Concat(new[] { look }).ToList(), InvarianceRate = 0 });
                Assert.True(f == null, f?.ToString());
                return look.Seen;
            }
            DMesh3 before = After(made), repaired = After(made + " | AutoRepair 709716");
            Assert.Equal(0.11679, Invariance.Volume(before), 5);
            AssertVolume(Invariance.Volume(before), repaired);
            AssertVolume(Invariance.Volume(before), Repaired(before).Mesh);
        }

        static DMesh3 Brick(double x0, double x1, double y0, double y1, double z0, double z1, bool inward)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))), NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0 != inward)
                m.ReverseOrientation();
            return m;
        }

        // a part that runs inward and sticks out of the body: a hole that was modelled as a part of its own, or a solid that is turned wrong. It is cut out, as in the booleans, and marked
        [Fact]
        public void AKeptWallThatReachesOut_IsDoubtful()
        {
            foreach (Similarity s in Similarity.All())
                foreach (double top in new[] { 9, 10, 10.1, 12 }) {     // in the body, on its skin, out of it a little, out of it by a third
                    DMesh3 m = Join(Box(0, 10), Box(1, 2, true), Brick(4, 6, 4, 6, 6, top, true));
                    MeshAutoRepair repair = Repaired(Invariance.Transformed(m, s));
                    Assert.Equal(s.Name + top + ": 2", s.Name + top + ": " + repair.KeptHollowSpaces);
                    Assert.Equal(s.Name + top + (top > 10 ? ": 1" : ": 0"), s.Name + top + ": " + repair.DoubtfulHollowSpaces);
                }
            // (a flat one, thinner than the points are moved in; and one that a solid fills in part)
            Assert.Equal(0, Repaired(Join(Box(0, 10), Brick(1, 9, 1, 9, 5, 5.0002, true))).DoubtfulHollowSpaces);
            Assert.Equal(0, Repaired(Join(Box(0, 10), Brick(1, 9, 1, 9, 9.9998, 10, true))).DoubtfulHollowSpaces);
            Assert.Equal(0, Repaired(Join(Box(0, 10), Box(3, 6, true), Brick(3, 6, 3, 6, 3, 4, false))).DoubtfulHollowSpaces);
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
