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
        // clean by the contract, and said so, also under StrictRounding, which does not turn it into a refusal
        [Theory]
        [InlineData(false, false)]
        [InlineData(true, false)]
        [InlineData(false, true)]
        [InlineData(true, true)]
        public void FloorTheRepairCannotMeet_IsReported(bool strict, bool escalation)
        {
            var part = Partition(Chamfered(8e-5, Vector3d.Zero), Chamfered(0.1, new Vector3d(90, 0, 0)), oneMaterial: true, escalation);
            part.StrictRounding = strict;
            Assert.True(part.Compute(), part.Error);
            Assert.Equal("degenerate triangles", MeshRobustRepair.NotCleanReason(part.ExtractMaterial(1)));
            Assert.False(part.RoundingClean);
        }

        // without SafeRounding nothing is repaired, and the flag still follows the contract
        [Fact]
        public void WithoutSafeRounding_TheViolationIsReported()
        {
            var part = Partition(Chamfered(Chamfer, Vector3d.Zero), Chamfered(0.1, new Vector3d(15, 0, 0)), oneMaterial: true);
            part.SafeRounding = false;
            Assert.True(part.Compute(), part.Error);
            Assert.False(part.RoundingClean);
        }

        // two materials whose interface is not part of their union: a triangle of the interface is judged by the two materials'
        // floors, not by the union's (it is in no union mesh)
        [Fact]
        public void InterfaceTriangles_AreNotJudgedByTheUnionFloor()
        {
            DMesh3 a = Chamfered(2e-4, Vector3d.Zero);
            MeshEditor.Append(a, Chamfered(0.1, new Vector3d(-45, 0, 0)));
            DMesh3 b = Chamfered(0.1, new Vector3d(0.5, 0.5, 0.5));
            MeshEditor.Append(b, Chamfered(0.1, new Vector3d(45, 0, 0)));
            var part = Partition(a, b, oneMaterial: false);
            part.AreaUnionMaterials = new[] { 1, 2 };
            Assert.True(part.Compute(), part.Error);
            Assert.True(part.RoundingClean, part.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(part.ExtractMaterial(1)));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(part.ExtractMaterial(2)));
        }

        // a flat tet whose slivers the retry collapses into an inside-out shell (only the orientation audit sees it): the retry is
        // dropped, so StrictRounding does not refuse what it accepted before
        [Fact]
        public void RetryThatInvertsAShell_IsDropped()
        {
            var tet = new DMesh3();
            tet.AppendVertex(new Vector3d(0.19553035017826148, -0.1393495270234298, -0.47728052687704586));
            tet.AppendVertex(new Vector3d(-0.011774648219242068, -0.4155533364580727, -0.2948023713169631));
            tet.AppendVertex(new Vector3d(0.16433588594743068, -0.1809116216715421, -0.44982191060872384));
            tet.AppendVertex(new Vector3d(0.48083064843939183, -0.32433309211597455, 0.3959423270523279));
            tet.AppendTriangle(0, 2, 1); tet.AppendTriangle(0, 1, 3); tet.AppendTriangle(1, 2, 3); tet.AppendTriangle(2, 0, 3);
            var part = Partition(tet, Chamfered(0.1, new Vector3d(66.30732592023318, 0, 0)), oneMaterial: true);
            part.StrictRounding = true;
            Assert.True(part.Compute(), part.Error);
            Assert.False(part.RoundingClean);
        }

        // a scene that needs the coupled escalation, and a chamfer it cannot collapse: the escalated result says that it is not clean
        [Fact]
        public void CoupledEscalation_ReportsAnUnmetFloor()
        {
            DMesh3[] scene = MetamorphicNewOpsTests.MakePartitionScene(4, out _, out PartitionMaterialRule rule, out bool absorb);
            DMesh3 extra = Chamfered(8e-5, new Vector3d(20, 0, 0));
            MeshEditor.Append(extra, Chamfered(0.1, new Vector3d(110, 0, 0)));
            var inputs = new List<DMesh3>(scene) { extra };
            var part = new ExactMeshPartition(inputs.ToArray()) {
                Rule = rule, AbsorbThinCells = absorb, AreaUnionMaterials = new[] { inputs.Count }
            };
            Assert.True(part.Compute(), part.Error);
            Assert.True(part.Counts.ContainsKey("partition_coupled_escalations"));
            Assert.Equal("degenerate triangles", MeshRobustRepair.NotCleanReason(part.ExtractMaterial(inputs.Count)));
            Assert.False(part.RoundingClean);
        }

        // an interface triangle between its materials' floor and the union's is no defect and must not block the repair of another
        // sheet's sliver
        [Fact]
        public void LegitimateInterfaceTriangle_DoesNotBlockTheRepair()
        {
            DMesh3 a = Chamfered(2e-4, Vector3d.Zero);
            MeshEditor.Append(a, Chamfered(0.1, new Vector3d(-45, 0, 0)));
            DMesh3 b = Chamfered(5e-6, new Vector3d(0.5, 0.5, 0.5));
            MeshEditor.Append(b, Chamfered(0.1, new Vector3d(45, 0, 0)));
            var part = new ExactMeshPartition(new[] { a, b }) {
                Rule = PartitionMaterialRule.LowestIndexWins, EnableCoupledEscalation = false, AreaUnionMaterials = new[] { 1, 2 }
            };
            Assert.True(part.Compute(), part.Error);
            Assert.True(part.RoundingClean, part.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(part.ExtractMaterial(1)));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(part.ExtractMaterial(2)));
        }

        // the absorption of a touching cavity is given up: the violation of the result from before it is reported
        [Fact]
        public void TouchingAbsorptionFallback_KeepsTheViolation()
        {
            var inputs = new List<DMesh3>(ExactMeshPartitionCavityGateTests.GrazingTetScene(1001382));
            Vector3d c = inputs[0].GetBounds().Center;
            DMesh3 extra = Chamfered(8e-5, c + new Vector3d(6, 0, 0));
            MeshEditor.Append(extra, Chamfered(0.1, c + new Vector3d(96, 0, 0)));
            inputs.Add(extra);
            var part = new ExactMeshPartition(inputs.ToArray()) {
                Rule = PartitionMaterialRule.HighestIndexWins, AbsorbThinCells = true, StrictRounding = true,
                ForceNotCleanAfterTouchingAbsorptionForTest = true, AreaUnionMaterials = new[] { inputs.Count }
            };
            Assert.True(part.Compute(), part.Error);
            Assert.Equal(1, part.Counts["partition_touching_absorption_fallbacks"]);
            Assert.False(part.RoundingClean);
        }

        // the violation alone, present before the absorption too, does not give the absorption up
        [Fact]
        public void TouchingAbsorption_IsKeptWhenTheViolationWasThereBefore()
        {
            var inputs = new List<DMesh3>(ExactMeshPartitionCavityGateTests.GrazingTetScene(1001382));
            Vector3d c = inputs[0].GetBounds().Center;
            DMesh3 extra = Chamfered(8e-5, c + new Vector3d(6, 0, 0));
            MeshEditor.Append(extra, Chamfered(0.1, c + new Vector3d(96, 0, 0)));
            inputs.Add(extra);
            var part = new ExactMeshPartition(inputs.ToArray()) {
                Rule = PartitionMaterialRule.HighestIndexWins, AbsorbThinCells = true, StrictRounding = true,
                AreaUnionMaterials = new[] { inputs.Count }
            };
            Assert.True(part.Compute(), part.Error);
            Assert.False(part.Counts.ContainsKey("partition_touching_absorption_fallbacks"));
            Assert.NotEmpty(part.AbsorbedCells);
            Assert.False(part.RoundingClean);
        }

        // a violation that only the absorption brings gives the absorption up, and the result from before it is clean again
        [Fact]
        public void TouchingAbsorption_IsGivenUpForANewViolation()
        {
            var part = new ExactMeshPartition(ExactMeshPartitionCavityGateTests.GrazingTetScene(1001382)) {
                Rule = PartitionMaterialRule.HighestIndexWins, AbsorbThinCells = true, StrictRounding = true,
                ForceViolationAfterTouchingAbsorptionForTest = true
            };
            Assert.True(part.Compute(), part.Error);
            Assert.Equal(1, part.Counts["partition_touching_absorption_fallbacks"]);
            Assert.True(part.RoundingClean);
        }

        [Fact]
        public void SecondRun_ForgetsTheViolation()
        {
            DMesh3 input = Chamfered(8e-5, Vector3d.Zero);
            MeshEditor.Append(input, Chamfered(0.1, new Vector3d(90, 0, 0)));
            var part = new ExactMeshPartition(new[] { input }) { Rule = PartitionMaterialRule.HighestIndexWins, AreaUnionMaterials = new[] { 1 } };
            Assert.True(part.Compute(), part.Error);
            Assert.False(part.RoundingClean);
            part.AreaUnionMaterials = null;
            Assert.True(part.Compute(), part.Error);
            Assert.True(part.RoundingClean);
        }

        // the retry replaces the triangles, so their provenance must go with them; and a second run of one instance starts anew
        [Fact]
        public void Retry_KeepsProvenanceAndReuse()
        {
            var part = Partition(Chamfered(Chamfer, Vector3d.Zero), Chamfered(0.1, new Vector3d(15, 0, 0)), oneMaterial: true);
            part.TrackFaceProvenance = true;
            Assert.True(part.Compute(), part.Error);
            Assert.True(part.RoundingClean, part.Error);
            Assert.Equal(part.Complex.TriangleCount, part.ResultProvenance.Length);
            DMesh3[] sources = { Chamfered(Chamfer, Vector3d.Zero), Chamfered(0.1, new Vector3d(15, 0, 0)) };
            foreach (int t in part.Complex.TriangleIndices()) {
                TriangleProvenance from = part.ResultProvenance[t];
                Triangle3d source = default;
                sources[from.MeshIndex].GetTriVertices(from.SourceTriangle, ref source.V0, ref source.V1, ref source.V2);
                Index3i tri = part.Complex.GetTriangle(t);
                Vector3d centroid = (part.Complex.GetVertex(tri.a) + part.Complex.GetVertex(tri.b) + part.Complex.GetVertex(tri.c)) / 3;
                var query = new DistPoint3Triangle3(centroid, source);
                Assert.True(query.GetSquared() < 1e-8, $"triangle {t} is not on its source triangle");
            }
            DMesh3 first = part.ExtractMaterial(1);
            Assert.True(part.Compute(), part.Error);
            DMesh3 second = part.ExtractMaterial(1);
            Assert.Equal(first.VertexCount, second.VertexCount);
            foreach (int v in first.VertexIndices())
                Assert.Equal(first.GetVertex(v), second.GetVertex(v));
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
