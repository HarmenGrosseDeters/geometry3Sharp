using System;
using g3;
using gs;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class GeologyPartitionTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var m = new DMesh3();
            int v000 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int v100 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int v110 = m.AppendVertex(new Vector3d(x1, y1, z0));
            int v010 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int v001 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int v101 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int v111 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int v011 = m.AppendVertex(new Vector3d(x0, y1, z1));
            // Outward CCW faces
            m.AppendTriangle(v000, v010, v110); m.AppendTriangle(v000, v110, v100); // bottom (-z)
            m.AppendTriangle(v001, v101, v111); m.AppendTriangle(v001, v111, v011); // top (+z)
            m.AppendTriangle(v000, v100, v101); m.AppendTriangle(v000, v101, v001); // -y
            m.AppendTriangle(v100, v110, v111); m.AppendTriangle(v100, v111, v101); // +x
            m.AppendTriangle(v110, v010, v011); m.AppendTriangle(v110, v011, v111); // +y
            m.AppendTriangle(v010, v000, v001); m.AppendTriangle(v010, v001, v011); // -x
            return m;
        }

        [Fact]
        public void OverlappingGeologyAndDump_ConservesExactVolume_AndExtractsClosedSolids()
        {
            // Overburden [0..10, 0..10, 0..10] (vol 1000), intersecting seam [5..15, 0..10, 2..6] (overlap 5*10*4 = 200),
            // LowestIndexWins: material 0 gets 1000, material 1 gets 400 - 200 = 200, union = 1200!
            var ob = MakeBox(0, 0, 0, 10, 10, 10);
            var seam = MakeBox(5, 0, 2, 15, 10, 6);
            var r1 = GeologyPartition.Compute(new[] { ob, seam }, new[] { "Overburden", "Seam" });
            var r2 = GeologyPartition.Compute(new[] { ob, seam }, new[] { "Overburden", "Seam" });

            Assert.True(r1.Ok, $"partition failed: {r1.Status} clean={r1.RoundingClean} err={r1.Error}");
            // LowestIndexWins uses 1-based material IDs (0 = void)
            Assert.Equal(1000.0, r1.ExactVolumes[1].Mid, 6);
            Assert.Equal(200.0, r1.ExactVolumes[2].Mid, 6);
            Assert.Equal(r1.ExactVolumes[1].Mid, r2.ExactVolumes[1].Mid, 12);
            Assert.Equal(r1.ExactVolumes[2].Mid, r2.ExactVolumes[2].Mid, 12);

            foreach (var kv in r1.MaterialMeshes) {
                Assert.True(kv.Value.IsClosed(), $"material {kv.Key} mesh not closed");
                Assert.Equal("", MeshRobustRepair.NotCleanReason(kv.Value, checkSelfIntersections: true));
                Assert.True(kv.Value.TriangleCount > 0);
                double vol = 0.0;
                foreach (int tid in kv.Value.TriangleIndices()) {
                    var tr = kv.Value.GetTriangle(tid);
                    vol += kv.Value.GetVertex(tr.a).Cross(kv.Value.GetVertex(tr.b)).Dot(kv.Value.GetVertex(tr.c)) / 6.0;
                }
                Assert.Equal(r1.ExactVolumes[kv.Key].Mid, vol, 5);
            }

            // Similarity.All() invariance: non-coplanar overlap must succeed cleanly under ALL transforms (including rotated/UTM);
            // coplanar overlap (y=0, y=10) must succeed cleanly on exact transforms and never lie if rounding creates a shared=3 face.
            var interiorSeam = MakeBox(5, 1, 2, 15, 9, 6); // overlap 5*8*4 = 160, no shared boundary plane with ob
            foreach (var s in Similarity.All()) {
                var a = new DMesh3(ob);
                var b = new DMesh3(interiorSeam);
                foreach (int vid in a.VertexIndices()) a.SetVertex(vid, s.Apply(a.GetVertex(vid)));
                foreach (int vid in b.VertexIndices()) b.SetVertex(vid, s.Apply(b.GetVertex(vid)));
                var rs = GeologyPartition.Compute(new[] { a, b }, new[] { "Overburden", "Seam" });
                Assert.True(rs.Ok, $"interior partition failed under {s.Name}: {rs.Status} clean={rs.RoundingClean} err={rs.Error}");
                double vScale = s.Scale * s.Scale * s.Scale;
                double relTol = s.IsExact ? 1e-12 : 1e-6;
                Assert.InRange(rs.ExactVolumes[1].Mid / (1000.0 * vScale), 1.0 - relTol, 1.0 + relTol);
                Assert.InRange(rs.ExactVolumes[2].Mid / ((320.0 - 160.0) * vScale), 1.0 - relTol, 1.0 + relTol);
                foreach (var kv in rs.MaterialMeshes)
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(kv.Value, checkSelfIntersections: true));

                if (s.IsExact) {
                    var ca = new DMesh3(ob);
                    var cb = new DMesh3(seam);
                    foreach (int vid in ca.VertexIndices()) ca.SetVertex(vid, s.Apply(ca.GetVertex(vid)));
                    foreach (int vid in cb.VertexIndices()) cb.SetVertex(vid, s.Apply(cb.GetVertex(vid)));
                    var cr = GeologyPartition.Compute(new[] { ca, cb }, new[] { "Overburden", "Seam" });
                    Assert.True(cr.Ok, $"coplanar partition failed under exact {s.Name}: {cr.Status} err={cr.Error}");
                    Assert.InRange(cr.ExactVolumes[1].Mid / (1000.0 * vScale), 1.0 - 1e-12, 1.0 + 1e-12);
                    Assert.InRange(cr.ExactVolumes[2].Mid / (200.0 * vScale), 1.0 - 1e-12, 1.0 + 1e-12);
                }
            }
        }

        [Fact]
        public void ComputeFromModel_PartitionsStackedLayers_AndRefusesOpenAndBudget()
        {
            var g0 = new GeoGrid(0, 0, 10, 3, 3); Array.Fill(g0.Z, 20.0f);
            var g1 = new GeoGrid(0, 0, 10, 3, 3); Array.Fill(g1.Z, 10.0f);
            var g2 = new GeoGrid(0, 0, 10, 3, 3); Array.Fill(g2.Z, 0.0f);
            var model = new GeologyModel();
            model.Layers.Add(new GeoLayer { Name = "OB", Cls = 1, Top = g0, Base = g1 });
            model.Layers.Add(new GeoLayer { Name = "Seam", Cls = 3, Top = g1, Base = g2 });

            var res = GeologyPartition.ComputeFromModel(model);
            Assert.True(res.Ok, $"model partition failed: {res.Status} clean={res.RoundingClean} err={res.Error}");
            Assert.Equal(4000.0, res.ExactVolumes[1].Mid, 6);
            Assert.Equal(4000.0, res.ExactVolumes[2].Mid, 6);
            foreach (var kv in res.MaterialMeshes)
                Assert.Equal("", MeshRobustRepair.NotCleanReason(kv.Value, checkSelfIntersections: true));

            // Null layer.Top guard
            var badModel = new GeologyModel();
            badModel.Layers.Add(new GeoLayer { Name = "Broken", Cls = 1, Top = null, Base = g1 });
            Assert.Throws<ArgumentException>(() => GeologyPartition.ComputeFromModel(badModel));

            // BudgetExceeded via maxPieces
            var budgetRes = GeologyPartition.ComputeFromModel(model, maxPieces: 1);
            Assert.False(budgetRes.Ok);
            Assert.Equal(PartitionStatus.BudgetExceeded, budgetRes.Status);

            // Open input must be reported honestly as OpenInput (never silent Success)
            var open = MakeBox(0, 0, 0, 10, 10, 10);
            open.RemoveTriangle(0);
            var openRes = GeologyPartition.Compute(new[] { open });
            Assert.False(openRes.Ok);
            Assert.Equal(PartitionStatus.OpenInput, openRes.Status);

            Assert.Throws<ArgumentException>(() => GeologyPartition.Compute(Array.Empty<DMesh3>()));
            Assert.Throws<ArgumentNullException>(() => GeologyPartition.ComputeFromModel(null));
            Assert.Throws<ArgumentOutOfRangeException>(() => GeologyPartition.ComputeFromModel(model, layerIndices: new[] { 99 }));
        }

        [Fact]
        public void CustomRule_AndStrictVsLenientRounding_AreHonored()
        {
            var ob = MakeBox(0, 0, 0, 10, 10, 10);
            var seam = MakeBox(5, 0, 2, 15, 10, 6);

            // Missing callback under Custom returns InvalidInput
            var missingCb = GeologyPartition.Compute(new[] { ob, seam }, rule: PartitionMaterialRule.Custom);
            Assert.False(missingCb.Ok);
            Assert.Equal(PartitionStatus.InvalidInput, missingCb.Status);

            // Valid Custom callback: prefer seam (index 1) over overburden (index 0)
            var custom = GeologyPartition.Compute(new[] { ob, seam }, rule: PartitionMaterialRule.Custom,
                materialOf: w => w[1] > 0 ? 2 : w[0] > 0 ? 1 : 0);
            Assert.True(custom.Ok, $"custom rule failed: {custom.Status} {custom.Error}");
            Assert.Equal(800.0, custom.ExactVolumes[1].Mid, 6);
            Assert.Equal(400.0, custom.ExactVolumes[2].Mid, 6);

            // Grazing sub-ulp void: StrictRounding=true returns RoundingNotClean; StrictRounding=false returns Success with RoundingClean=false
            DMesh3[] grazing = ExactMeshPartitionCavityGateTests.GrazingTetScene(1001886);
            var strict = GeologyPartition.Compute(grazing, rule: PartitionMaterialRule.HighestIndexWins, strictRounding: true, absorbThinCells: false);
            Assert.False(strict.Ok);
            Assert.Equal(PartitionStatus.RoundingNotClean, strict.Status);

            var lenient = GeologyPartition.Compute(grazing, rule: PartitionMaterialRule.HighestIndexWins, strictRounding: false, absorbThinCells: false);
            Assert.Equal(PartitionStatus.Success, lenient.Status);
            Assert.False(lenient.RoundingClean);
            Assert.False(lenient.Ok);
        }
    }
}
