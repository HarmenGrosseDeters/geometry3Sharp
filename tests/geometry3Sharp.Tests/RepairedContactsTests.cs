using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // The repair moves solids that touch apart, a ten-thousandth of their size. In a copy for an exact boolean that is a wrong volume without a mark, so the copy gets its contacts back
    public class RepairedContactsTests
    {
        static DMesh3 Box(Vector3d min, Vector3d max) =>
            new DMesh3(new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(min, max)), NoSharedVertices = false }.Generate().MakeDMesh(), true, MeshComponents.None);

        // two boxes of volume 8 and 4 that touch along an edge (corner: at a corner); one triangle is missing, so the boolean has to repair the file
        static DMesh3 Touching(bool corner, double degrees, Similarity s, bool hole = true)
        {
            DMesh3 m = Box(Vector3d.Zero, new Vector3d(2, 2, 2));
            MeshEditor.Append(m, Box(new Vector3d(2, 2, corner ? 2 : 0), new Vector3d(3, 4, corner ? 4 : 2)));
            if (hole)
                m.RemoveTriangle(m.TriangleIndices().First());
            return Moved(new DMesh3(m, true, MeshComponents.None), degrees, s);
        }

        static DMesh3 Moved(DMesh3 m, double degrees, Similarity s)
        {
            Matrix3d turn = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, degrees);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, s.Apply(turn * m.GetVertex(v)));
            return m;
        }

        static double Volume(DMesh3 m)
        {
            Vector3d at = m.CachedBounds.Center;
            return MeshMeasurements.VolumeArea(m, m.TriangleIndices(), v => m.GetVertex(v) - at).x;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TouchingSolids_KeepTheirVolume(bool corner)
        {
            double[] first = null;
            foreach (Similarity s in Similarity.All())
                foreach (double degrees in new[] { 0, 20, 71.9 }) {
                    DMesh3 far = Moved(Box(-20 * Vector3d.One, -19 * Vector3d.One), 0, s);
                    var op = new SolidBooleanPipeline(Touching(corner, degrees, s), far, ExactMeshBoolean.Operations.Union);
                    Assert.True(op.Compute(), s.Name + ": " + op.Error);
                    Assert.Single(op.Report.RepairedInputs);
                    // (1e-4 and more off with the gap. Far from the origin the corners themselves are rounded)
                    double volume = Volume(op.Result) / Math.Pow(s.Scale, 3), rounding = s.Apply(5 * Vector3d.One).MaxAbs / s.Scale * 1e-14;
                    Assert.True(Math.Abs(volume - 13) < rounding, s.Name + " " + degrees + ": " + volume);
                    Assert.True(op.Report.Clean || op.Report.OnlyContacts);
                    if (degrees == 0)
                        Assert.True(op.Report.OnlyContacts, s.Name);       // (the result says that it touches itself, as for the same solid without the hole)
                    if (s.Name.Contains("2^") || s.Name == "identity") {
                        double[] at = op.Result.Vertices().SelectMany(p => new[] { p.x / s.Scale, p.y / s.Scale, p.z / s.Scale }).ToArray();
                        if (degrees == 20 && first == null) first = at;
                        else if (degrees == 20) Assert.Equal(first, at);
                    }
                }
        }

        // InputRepair = AutoRepairThenRobust takes a copy of MeshRobustRepair too, where MeshAutoRepair can't close a file (left out here, since it closes this one)
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TouchingSolids_KeepTheirVolume_WithInputRepair(bool corner)
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 far = Moved(Box(-20 * Vector3d.One, -19 * Vector3d.One), 0, s);
                var op = new SolidBooleanPipeline(Touching(corner, 20, s), far, ExactMeshBoolean.Operations.Union) { InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust, SkipAutoRepairForTests = true };
                for (int run = 0; run < 2; ++run) {
                    Assert.True(op.Compute(), s.Name + ": " + op.Error);
                    Assert.Equal("MeshRobustRepair", Assert.Single(op.Report.RepairedInputs).Method);
                    double volume = Volume(op.Result) / Math.Pow(s.Scale, 3), rounding = s.Apply(5 * Vector3d.One).MaxAbs / s.Scale * 1e-14;
                    Assert.True(Math.Abs(volume - 13) < rounding, s.Name + ": " + volume);
                    Assert.True(op.Report.Clean || op.Report.OnlyContacts);
                }
            }
        }

        [Fact]
        public void TheRepairAlone_KeepsItsGap()
        {
            var repair = new MeshRobustRepair(Touching(false, 20, Similarity.Identity));
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            Assert.InRange(12 - Volume(repair.Mesh), 1e-4, 1e-2);
        }

        [Fact]
        public void CloseContacts_InTheUnitsOfTheCaller_AndOfTheLastRunOnly()
        {
            var big = new Similarity("scale 1024", 1024, Matrix3d.Identity, Vector3d.Zero);
            var repair = new MeshRobustRepair(Touching(false, 20, big));
            Assert.True(repair.Apply());
            Assert.NotEqual(1, repair.LastFrameScale);
            DMesh3 gap = new DMesh3(repair.Mesh);
            Assert.Equal(4, repair.CloseContacts());        // (two corners of each box)
            Assert.Equal(gap.VertexCount - 2, repair.Mesh.Vertices().Distinct().Count());
            Assert.Equal(12, Volume(repair.Mesh) / Math.Pow(1024, 3), 9);
            Assert.Equal(0, repair.CloseContacts());
            // the same instance again with a solid that has the moved places of the first run, but no contact of its own
            repair.Mesh = gap;
            Assert.True(repair.Apply());
            Assert.Equal(0, repair.CloseContacts());
            Assert.InRange(12 - Volume(repair.Mesh) / Math.Pow(1024, 3), 1e-4, 1e-2);
        }

        // (the step that completes a refused repair resolves again, and moves apart what touches then)
        [Fact]
        public void TheContactsOfTheCompletion_AreClosedToo()
        {
            var repair = new MeshRobustRepair(Box(Vector3d.Zero, Vector3d.One));
            repair.Mesh = repair.resolved(Touching(false, 20, Similarity.Identity, false));
            Assert.InRange(12 - Volume(repair.Mesh), 1e-4, 1e-2);
            Assert.Equal(4, repair.CloseContacts());
            Assert.Equal(12, Volume(repair.Mesh), 9);
            // moved again by a later round: still back to the first place
            Vector3d at = repair.Mesh.GetVertex(0), second = at + 0.125 * Vector3d.One, third = at + 0.25 * Vector3d.One;
            repair.remember_contact(at, second);
            repair.remember_contact(second, third);
            repair.Mesh.SetVertex(0, third);
            Assert.True(repair.CloseContacts() > 0);
            Assert.Equal(at, repair.Mesh.GetVertex(0));
        }

        [Fact]
        public void ARepeatedBoolean_GivesTheSame()
        {
            DMesh3 a = Touching(false, 20, Similarity.Identity), b = Box(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1));
            foreach (var kind in new[] { ExactMeshBoolean.Operations.Union, ExactMeshBoolean.Operations.Intersection, ExactMeshBoolean.Operations.Difference }) {
                var op = new SolidBooleanPipeline(a, b, kind);
                Assert.True(op.Compute(), op.Error);
                Vector3d[] first = op.Result.Vertices().ToArray();
                Assert.True(op.Compute());
                Assert.Equal(first, op.Result.Vertices().ToArray());
                // (the same solid without the hole, which is not repaired)
                var whole = new SolidBooleanPipeline(Touching(false, 20, Similarity.Identity, false), b, kind);
                Assert.True(whole.Compute(), whole.Error);
                Assert.Empty(whole.Report.RepairedInputs);
                Assert.Equal(Volume(whole.Result), Volume(op.Result), 9);
            }
        }
    }
}
