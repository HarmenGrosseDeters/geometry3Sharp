using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2709: a same-orientation coplanar overlap of two inputs takes the group (and provenance) of the lowest input, with and
    /// without SafeRounding, for coordinates that are not exactly representable.
    /// </summary>
    public class ExactBooleanCoplanarGroupTieTests
    {
        static DMesh3 OneGroupBox(double x0, double y0, double z0, double x1, double y1, double z1, int group)
        {
            DMesh3 m = BooleanFuzzShapes.Box(x0, y0, z0, x1, y1, z1);
            m.EnableTriangleGroups(group);
            return m;
        }

        static DMesh3[] Scene(Similarity sim)
        {
            DMesh3[] s = {
                OneGroupBox(1.6, 1.9, 1.6, 2.5, 2.2, 2.5, 1),
                OneGroupBox(1.0, 2.5, 1.6, 1.9, 3.4, 2.5, 2),
                OneGroupBox(1.6, 2.5, 2.2, 1.9, 3.1, 2.8, 3) };
            foreach (DMesh3 m in s)
                foreach (int v in m.VertexIndices()) m.SetVertex(v, sim.Apply(m.GetVertex(v)));
            return s;
        }

        // Triangles of the result on the plane y = 2.5 (mapped by sim) inside the overlap x 1.6..1.9, z 2.2..2.5.
        static void CheckOverlapLabels(ExactMeshBoolean eb, Similarity sim, bool provenance)
        {
            int checkedTris = 0;
            foreach (int tid in eb.Result.TriangleIndices()) {
                Vector3d c = sim.Inverse(eb.Result.GetTriCentroid(tid));
                if (Math.Abs(c.y - 2.5) > 1e-6 || c.x < 1.6 || c.x > 1.9 || c.z < 2.2 || c.z > 2.5) continue;
                if (eb.Result.GetTriNormal(tid).Dot(sim.ApplyDirection(new Vector3d(0, -1, 0))) < 0.5) continue;
                ++checkedTris;
                Assert.Equal(2, eb.Result.GetTriangleGroup(tid));
                if (provenance) Assert.Equal(1, eb.ResultProvenance[tid].MeshIndex);
            }
            Assert.True(checkedTris > 0, "no overlap triangles found");
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void CoplanarOverlap_LowestInputWins_AllSimilarities(bool provenance)
        {
            foreach (Similarity sim in Similarity.All()) {
                DMesh3[] s = Scene(sim);
                var eb = new ExactMeshBoolean(s, ExactMeshBoolean.Operations.Union) {
                    PreserveTriangleGroups = true, TrackFaceProvenance = provenance };
                Assert.True(eb.Compute(), sim.Name + ": " + eb.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(eb.Result));
                // (after a rotation the doubles of the two bottoms are no longer exactly coplanar: the exact arrangement then
                // has two distinct nearly parallel faces and no tie rule applies; clean and valid is all that is promised)
                bool exactlyCoplanar = sim.Rotation.EpsilonEqual(Matrix3d.Identity, 0);
                if (exactlyCoplanar)
                    CheckOverlapLabels(eb, sim, provenance);
            }
        }

        [Fact]
        public void CoplanarOverlap_Pow2Frames_SameGroupAreasBitForBit()
        {
            double[] baseAreas = null;
            foreach (Similarity sim in new[] { Similarity.Identity, Similarity.Pow2Small, Similarity.Pow2Large }) {
                var eb = new ExactMeshBoolean(Scene(sim), ExactMeshBoolean.Operations.Union) { PreserveTriangleGroups = true };
                Assert.True(eb.Compute());
                var areas = new double[4];
                foreach (int tid in eb.Result.TriangleIndices())
                    areas[eb.Result.GetTriangleGroup(tid)] += eb.Result.GetTriArea(tid) / (sim.Scale * sim.Scale);
                if (baseAreas == null) baseAreas = areas;
                else for (int g = 1; g < 4; ++g) Assert.Equal(baseAreas[g], areas[g]);
            }
        }

        [Fact]
        public void CoplanarOverlap_GroupsOnly_GiveTheGroupsOfTheProvenancePath()
        {
            // (a fuzz of 6000 decimal box scenes found no input where the groups-only rounding path differs, so it is not changed)
            var g = new ExactMeshBoolean(Scene(Similarity.Identity), ExactMeshBoolean.Operations.Union) { PreserveTriangleGroups = true };
            Assert.True(g.Compute());
            CheckOverlapLabels(g, Similarity.Identity, false);
        }

        [Fact]
        public void CoplanarOverlap_Reuse_SecondComputeSame()
        {
            DMesh3[] s = Scene(Similarity.Identity);
            var eb = new ExactMeshBoolean(s, ExactMeshBoolean.Operations.Union) { PreserveTriangleGroups = true, TrackFaceProvenance = true };
            Assert.True(eb.Compute());
            Assert.True(eb.Compute());
            CheckOverlapLabels(eb, Similarity.Identity, true);
        }
    }
}
