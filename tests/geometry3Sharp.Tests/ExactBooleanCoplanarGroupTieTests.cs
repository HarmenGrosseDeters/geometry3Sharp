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

        static DMesh3 OneTriangle(double z)
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0, 0, z)); m.AppendVertex(new Vector3d(1, 0, z)); m.AppendVertex(new Vector3d(0, 1, z));
            m.AppendTriangle(0, 1, 2);
            return m;
        }

        // The edited triangle lies on source 1 (distance 0) and 1e-11 from source 0: both contain its centroid within the rounding drift
        // 1e-9, so the lowest input wins. Kills: orientTol = 0 (only the 2^-40 scale term is left, 9e-13 < 1e-11).
        [Fact]
        public void RederiveProvenance_CandidateWithinTheRoundingDrift_LowestInputWins()
        {
            DMesh3[] src = { OneTriangle(0), OneTriangle(1e-11) };
            var res = new DMesh3();
            res.AppendVertex(new Vector3d(0, 0, 1e-11)); res.AppendVertex(new Vector3d(1, 0, 1e-11)); res.AppendVertex(new Vector3d(0, 1, 1e-11));
            res.AppendVertex(new Vector3d(5, 5, 5));
            res.AppendTriangle(0, 1, 2);
            res.EnableTriangleGroups(0);
            var p0 = new TriangleProvenance { MeshIndex = 0, SourceTriangle = 0, Reversed = false };
            var p1 = new TriangleProvenance { MeshIndex = 1, SourceTriangle = 0, Reversed = false };
            // (the stored before-triangle differs from the result's, so the triangle is re-derived; its vertices 0..2 reach both candidates)
            Index3i[] beforeTris = { new Index3i(1, 2, 3), new Index3i(0, 1, 3) };
            TriangleProvenance[] prov = ExactMeshBoolean.RederiveProvenance(res, src, beforeTris, new[] { p1, p0 }, 1e-9);
            Assert.Equal(p0, prov[0]);
            // outside the drift (1e-13 tolerance) the nearest one wins as before
            prov = ExactMeshBoolean.RederiveProvenance(res, src, beforeTris, new[] { p1, p0 }, 0.0);
            Assert.Equal(p1, prov[0]);
        }

        // Two source triangles of one input at distance 0 (the centroid on their shared edge): the lower source triangle wins whatever the
        // order of the candidates. Kills: the equal-distance tie-break (compare_prov) removed.
        [Fact]
        public void RederiveProvenance_EqualDistanceInOneInput_LowerSourceTriangleWins()
        {
            var src0 = new DMesh3();
            src0.AppendVertex(new Vector3d(0, 0, 0)); src0.AppendVertex(new Vector3d(1, 0, 0)); src0.AppendVertex(new Vector3d(0, 1, 0)); src0.AppendVertex(new Vector3d(1, 1, 0));
            src0.AppendTriangle(0, 1, 2); src0.AppendTriangle(1, 3, 2);
            var res = new DMesh3();
            res.AppendVertex(new Vector3d(1, 1, 0)); res.AppendVertex(new Vector3d(0.5, 0, 0)); res.AppendVertex(new Vector3d(0, 0.5, 0));
            res.AppendVertex(new Vector3d(5, 5, 5));
            res.AppendTriangle(0, 2, 1);   // centroid (0.5, 0.5, 0): on the shared edge x + y = 1
            res.EnableTriangleGroups(0);
            var t0 = new TriangleProvenance { MeshIndex = 0, SourceTriangle = 0, Reversed = false };
            var t1 = new TriangleProvenance { MeshIndex = 0, SourceTriangle = 1, Reversed = false };
            Index3i[] beforeTris = { new Index3i(1, 2, 3), new Index3i(0, 1, 3) };
            Assert.Equal(t0, ExactMeshBoolean.RederiveProvenance(res, new[] { src0 }, beforeTris, new[] { t1, t0 }, 1e-9)[0]);
            Assert.Equal(t0, ExactMeshBoolean.RederiveProvenance(res, new[] { src0 }, beforeTris, new[] { t0, t1 }, 1e-9)[0]);
        }

        // ExactMeshPartition re-derives its sheet provenance with the same function: the overlap of the #2709 scene belongs to input 1
        // (the lowest input with a face there) in the plain and the UTM frame.
        [Fact]
        public void Partition_CoplanarOverlap_ProvenanceIsTheLowestInput_InTwoFrames()
        {
            foreach (Vector3d shift in new[] { Vector3d.Zero, new Vector3d(632117.25, 5712043.5, 113.75) }) {
                var inputs = new List<DMesh3>();
                foreach (double[] b in new[] { new[] { 1.6, 1.9, 1.6, 2.5, 2.2, 2.5 }, new[] { 1.0, 2.5, 1.6, 1.9, 3.4, 2.5 }, new[] { 1.6, 2.5, 2.2, 1.9, 3.1, 2.8 } })
                    inputs.Add(BooleanFuzzShapes.Box(b[0] + shift.x, b[1] + shift.y, b[2] + shift.z, b[3] + shift.x, b[4] + shift.y, b[5] + shift.z));
                var part = new ExactMeshPartition(inputs) { TrackFaceProvenance = true };
                Assert.True(part.Compute(), part.Error);
                int seen = 0;
                for (int t = 0; t < part.Complex.MaxTriangleID; ++t) {
                    if (!part.Complex.IsTriangle(t)) continue;
                    Index3i tv = part.Complex.GetTriangle(t);
                    Vector3d c = (part.Complex.GetVertex(tv.a) + part.Complex.GetVertex(tv.b) + part.Complex.GetVertex(tv.c)) / 3.0 - shift;
                    if (Math.Abs(c.y - 2.5) > 1e-6 || c.x < 1.6 || c.x > 1.9 || c.z < 2.2 || c.z > 2.5) continue;
                    ++seen;
                    Assert.Equal(1, part.ResultProvenance[t].MeshIndex);
                }
                Assert.True(seen > 0);
            }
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
