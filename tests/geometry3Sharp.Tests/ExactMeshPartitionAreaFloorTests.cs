using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3219: RoundingClean of a partition (and of ToleranceBandBoolean) must not accept a triangle that
    /// MeshRobustRepair.NotCleanReason calls degenerate in an extracted mesh. The floor of that check is relative to the diagonal of
    /// the whole mesh, which is larger than any single component's when a mesh has several parts.
    /// </summary>
    public class ExactMeshPartitionAreaFloorTests
    {
        // a unit box with its (1,1,1) corner cut off at distance e: one triangle of area 0.87 e^2
        static DMesh3 Chamfered(double e, Vector3d offset)
        {
            var m = new DMesh3();
            double[][] p = {
                new[] { 0.0, 0, 0 }, new[] { 1.0, 0, 0 }, new[] { 1.0, 1, 0 }, new[] { 0.0, 1, 0 },
                new[] { 0.0, 0, 1 }, new[] { 1.0, 0, 1 }, new[] { 0.0, 1, 1 },
                new[] { 1.0, 1, 1 - e }, new[] { 1.0, 1 - e, 1 }, new[] { 1 - e, 1, 1 } };
            foreach (var q in p)
                m.AppendVertex(new Vector3d(q[0], q[1], q[2]) + offset);
            void Face(params int[] v) { for (int i = 1; i + 1 < v.Length; ++i) m.AppendTriangle(v[0], v[i], v[i + 1]); }
            Face(0, 3, 2, 1); Face(0, 1, 5, 4); Face(0, 4, 6, 3);
            Face(1, 2, 7, 8, 5); Face(2, 3, 6, 9, 7); Face(4, 5, 8, 9, 6); Face(7, 9, 8);
            return m;
        }

        // the chamfer triangle (area about 2e-11) is above the floor of its own box (3e-12) and below the floor of a mesh of both
        // boxes (about 2.6e-10 at a distance of 15)
        const double Chamfer = 5e-6;

        // escalation = false: the coupled escalation would mend what the first rounding pass (Policy R2) misses, so the tests of that
        // pass turn it off
        static ExactMeshPartition Partition(DMesh3 a, DMesh3 b, bool oneMaterial, bool escalation = false)
        {
            return new ExactMeshPartition(new[] { a, b }) {
                Rule = PartitionMaterialRule.Custom,
                EnableCoupledEscalation = escalation,
                AreaUnionMaterials = new[] { 1 },
                MaterialOf = w => w[0] != 0 ? 1 : (w[1] != 0 ? (oneMaterial ? 1 : 2) : 0)
            };
        }

        static DMesh3 Extract(Similarity s, double distance)
        {
            var part = Partition(Invariance.Transformed(Chamfered(Chamfer, Vector3d.Zero), s),
                Invariance.Transformed(Chamfered(0.1, new Vector3d(distance, 0, 0)), s), oneMaterial: true);
            Assert.True(part.Compute(), part.Error);
            Assert.True(part.RoundingClean, part.Error);
            return part.ExtractMaterial(1);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SliverBelowTheWholeMeshFloor_IsRemovedBeforeReportingClean(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 result = Extract(s, 15);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result));
            if (s.IsExact) {
                DMesh3 expected = Extract(Similarity.Identity, 15);
                Assert.Equal(expected.VertexCount, result.VertexCount);
                foreach (int v in expected.VertexIndices())
                    Assert.Equal(s.Apply(expected.GetVertex(v)), result.GetVertex(v));
            }
        }

        // a unit box with the midpoint of one edge notched in by h, closed by a cap triangle of area 0.7 h whose edges are all
        // long: no edge is short enough to collapse, only a vertex move removes it
        static DMesh3 Notched(double h)
        {
            var m = new DMesh3();
            double[][] p = {
                new[] { 0.0, 0, 0 }, new[] { 1.0, 0, 0 }, new[] { 1.0, 1, 0 }, new[] { 0.0, 1, 0 },
                new[] { 0.0, 0, 1 }, new[] { 1.0, 0, 1 }, new[] { 1.0, 1, 1 }, new[] { 0.0, 1, 1 }, new[] { 0.5, h, 1 - h } };
            foreach (var q in p)
                m.AppendVertex(new Vector3d(q[0], q[1], q[2]));
            void Face(params int[] v) { for (int i = 1; i + 1 < v.Length; ++i) m.AppendTriangle(v[0], v[i], v[i + 1]); }
            Face(0, 3, 2, 1); Face(0, 1, 5, 4); Face(3, 0, 4, 7); Face(1, 2, 6, 5); Face(2, 3, 7, 6);
            Face(8, 5, 6, 7, 4); Face(4, 5, 8);
            return m;
        }

        [Fact]
        public void CapBelowTheWholeMeshFloor_IsRemovedByAVertexMove()
        {
            var part = Partition(Notched(1.5e-11), Chamfered(0.1, new Vector3d(15, 0, 0)), oneMaterial: true);
            Assert.True(part.Compute(), part.Error);
            Assert.True(part.RoundingClean, part.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(part.ExtractMaterial(1)));
        }

        // a scene whose first rounding pass is not clean, so the coupled escalation rebuilds the whole complex from the exact one,
        // and the cap with it: the escalation needs the same floor
        [Theory]
        [InlineData(4)]
        [InlineData(41)]
        public void CoupledEscalation_UsesTheSameFloor(int seed)
        {
            DMesh3[] scene = MetamorphicNewOpsTests.MakePartitionScene(seed, out _, out PartitionMaterialRule rule, out bool absorb);
            DMesh3 extra = Notched(1.5e-11);
            MeshTransforms.Translate(extra, new Vector3d(20, 0, 0));
            MeshEditor.Append(extra, Chamfered(0.1, new Vector3d(35, 0, 0)));
            var inputs = new List<DMesh3>(scene) { extra };
            var part = new ExactMeshPartition(inputs.ToArray()) {
                Rule = rule, AbsorbThinCells = absorb, AreaUnionMaterials = new[] { inputs.Count }
            };
            Assert.True(part.Compute(), part.Error);
            Assert.True(part.Counts.ContainsKey("partition_coupled_escalations"));
            Assert.True(part.RoundingClean, part.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(part.ExtractMaterial(inputs.Count)));
        }

        // a solid only one operand's exact core covers, and far from it a thin plate that is uncertain all through: neither material
        // spans both, only their union, the PossibleMesh
        [Fact]
        public void ToleranceBandBoolean_PossibleMeshIsCleanByTheContract()
        {
            DMesh3 plate = new TrivialBox3Generator { Box = new Box3d(new Vector3d(15, 0, 0), new Vector3d(0.5, 0.5, 0.01)) }.Generate().MakeDMesh();
            var op = new ToleranceBandBoolean(ToleranceSolid.ExactDatum(Chamfered(Chamfer, Vector3d.Zero)),
                ToleranceSolid.FromNominal(plate, 0.05), ExactMeshBoolean.Operations.Union);
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.RoundingClean, op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.PossibleMesh));
        }

        // the two boxes are different materials, so each extracted mesh is one box: only a caller that extracts their union
        // (ToleranceBandBoolean's PossibleMesh) needs the floor of both
        // without the request (the default) the floor stays each component's own, so a distant part changes nothing (#2079)
        [Fact]
        public void PlainPartition_KeepsTheComponentFloor()
        {
            var part = Partition(Chamfered(Chamfer, Vector3d.Zero), Chamfered(0.1, new Vector3d(15, 0, 0)), oneMaterial: true);
            part.AreaUnionMaterials = null;
            Assert.True(part.Compute(), part.Error);
            Assert.Equal(32, part.ExtractMaterial(1).TriangleCount);
        }

        // a chamfer too large to collapse within the displacement bound but below the floor of a mesh with a part 90 away: not
        // clean by the contract, and said so (StrictRounding keeps succeeding, as before)
        [Theory]
        [InlineData(false, false)]
        [InlineData(true, true)]
        public void FloorTheRepairCannotMeet_IsReported(bool strict, bool clean)
        {
            var part = Partition(Chamfered(8e-5, Vector3d.Zero), Chamfered(0.1, new Vector3d(90, 0, 0)), oneMaterial: true);
            part.StrictRounding = strict;
            Assert.True(part.Compute(), part.Error);
            Assert.Equal("degenerate triangles", MeshRobustRepair.NotCleanReason(part.ExtractMaterial(1)));
            Assert.Equal(clean, part.RoundingClean);
        }

        [Theory]
        [InlineData(false, 32)]
        [InlineData(true, 30)]
        public void UnionOfMaterials_RaisesTheFloorOnlyWhenTheUnionIsExtracted(bool union, int triangles)
        {
            var part = Partition(Chamfered(Chamfer, Vector3d.Zero), Chamfered(0.1, new Vector3d(15, 0, 0)), oneMaterial: false);
            part.AreaUnionMaterials = union ? new[] { 1, 2 } : new[] { 1 };
            Assert.True(part.Compute(), part.Error);
            Assert.True(part.RoundingClean, part.Error);
            Assert.Equal(triangles, part.ExtractMaterial(1).TriangleCount + part.ExtractMaterial(2).TriangleCount);
        }

        // parts far apart (above 100 times the largest component), as in MeshRoundingRepair: the floor stays the component's, so a
        // far part does not erode the others
        [Fact]
        public void FarApartParts_KeepTheComponentFloor()
        {
            Assert.Equal(32, Extract(Similarity.Identity, 1000).TriangleCount);
        }

        // the two seeds of the nightly run of 2026-12-21 that reported RoundingClean with a degenerate triangle
        [Theory]
        [InlineData(1040466)]
        [InlineData(1036215)]
        public void ToleranceBandBoolean_NightlySeeds_AreCleanByTheContract(int seed)
        {
            string r = MetamorphicNewOpsTests.CheckToleranceScene(seed, out bool ran, farAndScaled: (seed - 200) % 4 == 3);
            Assert.True(ran);
            Assert.Equal("", r);
        }
    }
}
