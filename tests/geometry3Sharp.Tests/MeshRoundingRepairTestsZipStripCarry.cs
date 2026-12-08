// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression tests for MeshRoundingRepair.zip_strip stamping the strip's editDrift onto unsplit
    /// outer triangles (|rank[r] - rank[p]| == 1), poisoning their drift budget from a far strip vertex
    /// (seed 1013233, #2355).
    /// </summary>
    public class MeshRoundingRepairTestsZipStripCarry
    {
        sealed class StripCarryCase
        {
            public DMesh3 Mesh;
            public int P0, P3, Q, QTop, NearTriId, TopUnsplitTriId;
        }

        /// <summary>
        /// Builds a clean, closed, intersection-free 19-vertex / 34-triangle box [0,1]^3 whose top face (z = 1)
        /// contains:
        ///   - a far-end double-cap along y = 0.5 with |p4 - p3| = 1.69e-5 (97.6% of MaxLength = 1.732e-5),
        ///     so collapsing p4 -> p3 consumes 97.6% of the drift budget on the strip's far end;
        ///   - a 4-triangle near-collinear strip (w = 1e-13) between p0 = (0.2, 0.5, 1) and p4 = (0.8, 0.5, 1)
        ///     whose bottom chain starts with an unsplit edge (p0, p1) of length 2e-6 (step == +1) and whose
        ///     top chain includes an unsplit edge (a1, a0) (step == -1);
        ///   - unsplit outer triangles T_near = (p0, q, p1) (step == +1, apex q) and T_top = (a0, a1, qTop)
        ///     (step == -1, apex qTop) whose apices q and qTop are not incident to any split triangle.
        /// When <paramref name="nearDegenerate"/> is true, T_near has area ~1.56e-12 (&lt; 3e-12) and edges ~1.85e-6;
        /// poisoning its refCarry with 1.69e-5 leaves only ~4.2e-7 of room and strands T_near as RemainingDegenerate = 1.
        /// </summary>
        static StripCarryCase BuildBoxWithCollinearStrip(bool nearDegenerate)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(1, 1, 0));
            int v3 = m.AppendVertex(new Vector3d(0, 1, 0));
            int v4 = m.AppendVertex(new Vector3d(0, 0, 1));
            int v5 = m.AppendVertex(new Vector3d(1, 0, 1));
            int v6 = m.AppendVertex(new Vector3d(1, 1, 1));
            int v7 = m.AppendVertex(new Vector3d(0, 1, 1));

            int p0   = m.AppendVertex(new Vector3d(0.2, 0.5, 1.0));
            int p1   = m.AppendVertex(new Vector3d(0.2 + 2.0e-6, 0.5 - 1e-13, 1.0));
            int p2   = m.AppendVertex(new Vector3d(0.5, 0.5 - 2e-13, 1.0));
            int p4   = m.AppendVertex(new Vector3d(0.8, 0.5, 1.0));
            int p3   = m.AppendVertex(new Vector3d(0.8 + 1.69e-5, 0.5 - 1e-13, 1.0));
            int pFar = m.AppendVertex(new Vector3d(0.9, 0.5, 1.0));
            int a0   = m.AppendVertex(new Vector3d(0.5, 0.5 + 1e-13, 1.0));
            int a1   = m.AppendVertex(new Vector3d(0.65, 0.5 + 1e-13, 1.0));
            int aFar = m.AppendVertex(new Vector3d(0.85, 0.5 + 1e-13, 1.0));
            int q    = nearDegenerate
                ? m.AppendVertex(new Vector3d(0.2 + 1.0e-6, 0.5 - 1.0e-6, 1.0 - 1.2e-6))
                : m.AppendVertex(new Vector3d(0.2 + 1.0e-6, 0.4, 1.0));
            int qTop = m.AppendVertex(new Vector3d(0.575, 0.75, 1.0));

            // Bottom and 4 vertical sides (10 tris, outward)
            m.AppendTriangle(v0, v3, v2); m.AppendTriangle(v0, v2, v1);
            m.AppendTriangle(v0, v1, v5); m.AppendTriangle(v0, v5, v4);
            m.AppendTriangle(v1, v2, v6); m.AppendTriangle(v1, v6, v5);
            m.AppendTriangle(v2, v3, v7); m.AppendTriangle(v2, v7, v6);
            m.AppendTriangle(v3, v0, v4); m.AppendTriangle(v3, v4, v7);

            // Far-end double-cap (visited first so p4 collapses into fixed p3 by 1.69e-5)
            m.AppendTriangle(p4, p3, pFar);
            m.AppendTriangle(p4, pFar, aFar);

            // Main 4-triangle near-collinear strip between p0 and p4 (triggers zip_strip)
            m.AppendTriangle(p0, p2, a1);
            m.AppendTriangle(p0, a1, a0);
            m.AppendTriangle(p0, p1, p2);
            m.AppendTriangle(p2, p4, a1);

            // Top side of strip (y > 0.5): qTop is incident only to untouched/unsplit triangles
            m.AppendTriangle(p0, a0, v7);
            m.AppendTriangle(a0, qTop, v7);
            int topUnsplitTriId = m.AppendTriangle(a0, a1, qTop);
            m.AppendTriangle(a1, v6, qTop);
            m.AppendTriangle(qTop, v6, v7);
            m.AppendTriangle(a1, p4, v6);
            m.AppendTriangle(p4, aFar, v6);
            m.AppendTriangle(aFar, pFar, v6);
            m.AppendTriangle(v4, p0, v7);
            m.AppendTriangle(pFar, v5, v6);

            // Bottom side of strip (y < 0.5): q is incident only to untouched/unsplit triangles
            m.AppendTriangle(v4, q, p0);
            m.AppendTriangle(v4, v5, q);
            m.AppendTriangle(q, v5, p1);
            m.AppendTriangle(p1, v5, p2);
            m.AppendTriangle(p2, v5, p4);
            m.AppendTriangle(p4, v5, p3);
            m.AppendTriangle(p3, v5, pFar);
            int nearTriId = m.AppendTriangle(p0, q, p1);

            Assert.True(m.IsClosed());
            Assert.Empty(MeshRepairMetrics.SelfIntersectionPairs(m));
            return new StripCarryCase {
                Mesh = m, P0 = p0, P3 = p3, Q = q, QTop = qTop,
                NearTriId = nearTriId, TopUnsplitTriId = topUnsplitTriId
            };
        }

        [Fact]
        public void ZipStrip_UnsplitOuterTriangle_DoesNotInheritFarStripCarry()
        {
            StripCarryCase c = BuildBoxWithCollinearStrip(nearDegenerate: true);
            DMesh3 m = new DMesh3(c.Mesh);
            double volBefore = Invariance.Volume(m);

            bool prevCheck = MeshRoundingRepair.CheckOnThisThread;
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                var rr = new MeshRoundingRepair(m) {
                    MaxDisplacement = 1e-5,
                    DegenerateArea = 1e-12,
                    FixedVertexF = v => v == c.P3 || v == c.P0
                };
                bool clean = rr.Apply();
                Assert.True(clean, $"Expected clean repair, got remI={rr.RemainingIntersections}, remD={rr.RemainingDegenerate}, smallestRej={rr.SmallestRejectedDrift:E4}");
                Assert.True(rr.StripZips >= 1, "test must exercise zip_strip");
                Assert.Equal(0, rr.RemainingIntersections);
                Assert.Equal(0, rr.RemainingDegenerate);
                Assert.True(rr.MaxDrift <= rr.MaxLength);
            } finally {
                MeshRoundingRepair.CheckOnThisThread = prevCheck;
            }

            Assert.True(m.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: true));
            foreach (int vid in m.VertexIndices())
                Assert.True(m.GetVertex(vid).IsFinite);
            Assert.InRange(Invariance.Volume(m), volBefore - 1e-4, volBefore + 1e-4);
        }

        [Fact]
        public void ZipStrip_UnsplitOuterTriangle_KeepsIdAndDoesNotPoisonRoom()
        {
            StripCarryCase c = BuildBoxWithCollinearStrip(nearDegenerate: false);
            DMesh3 m = new DMesh3(c.Mesh);
            Index3i origNear = m.GetTriangle(c.NearTriId);
            Index3i origTop = m.GetTriangle(c.TopUnsplitTriId);

            bool prevCheck = MeshRoundingRepair.CheckOnThisThread;
            MeshRoundingRepair.CheckOnThisThread = true;
            try {
                var rr = new MeshRoundingRepair(m) {
                    MaxDisplacement = 1e-5,
                    DegenerateArea = 1e-12,
                    FixedVertexF = v => v == c.P3 || v == c.P0
                };
                Assert.True(rr.Apply());
                Assert.True(rr.StripZips >= 1, "test must exercise zip_strip");
                Assert.True(rr.MaxDrift >= 1.6e-5, $"far-end collapse must inject carry before zip_strip, got MaxDrift={rr.MaxDrift:E4}");
                // Unsplit outer triangles on both chains (step == +1 and step == -1) must keep their IDs and zero refCarry.
                Assert.True(m.IsTriangle(c.NearTriId), "unsplit outer triangle on step == +1 chain should keep its ID");
                Assert.Equal(origNear, m.GetTriangle(c.NearTriId));
                Assert.True(m.IsTriangle(c.TopUnsplitTriId), "unsplit outer triangle on step == -1 chain should keep its ID");
                Assert.Equal(origTop, m.GetTriangle(c.TopUnsplitTriId));
                Assert.Equal(rr.MaxLength, rr.room_at(c.Q));
                Assert.Equal(rr.MaxLength, rr.room_at(c.QTop));
            } finally {
                MeshRoundingRepair.CheckOnThisThread = prevCheck;
            }

            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: true));
        }

        [Fact]
        public void ZipStrip_UnsplitOuterTriangle_SimilarityAndPowerOfTwoInvariance()
        {
            StripCarryCase c = BuildBoxWithCollinearStrip(nearDegenerate: true);
            DMesh3 baseRes = new DMesh3(c.Mesh);
            var baseRr = new MeshRoundingRepair(baseRes) {
                MaxDisplacement = 1e-5,
                DegenerateArea = 1e-12,
                FixedVertexF = v => v == c.P3 || v == c.P0
            };
            Assert.True(baseRr.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(baseRes, checkSelfIntersections: true));

            foreach (Similarity s in Similarity.All()) {
                DMesh3 moved = Invariance.Transformed(c.Mesh, s);
                var rr = new MeshRoundingRepair(moved) {
                    MaxDisplacement = 1e-5,
                    DegenerateArea = 1e-12,
                    FixedVertexF = v => v == c.P3 || v == c.P0
                };
                bool clean = rr.Apply();
                Assert.True(clean, $"Frame {s.Name} not clean: remI={rr.RemainingIntersections}, remD={rr.RemainingDegenerate}");
                Assert.Equal("", MeshRobustRepair.NotCleanReason(moved, checkSelfIntersections: true));
                if (s.IsExact) {
                    DMesh3 back = Invariance.MappedBack(moved, s);
                    Assert.Equal("", Invariance.Difference(baseRes, back));
                }
            }
        }

        [Fact]
        public void ZipStrip_UnsplitOuterTriangle_DeterminismAndSerialEquality()
        {
            StripCarryCase c = BuildBoxWithCollinearStrip(nearDegenerate: true);
            DMesh3 RunOnce()
            {
                DMesh3 m = new DMesh3(c.Mesh);
                var rr = new MeshRoundingRepair(m) {
                    MaxDisplacement = 1e-5,
                    DegenerateArea = 1e-12,
                    FixedVertexF = v => v == c.P3 || v == c.P0
                };
                Assert.True(rr.Apply());
                return m;
            }

            DMesh3 r1 = RunOnce();
            DMesh3 r2 = RunOnce();
            DMesh3 rSerial = ScenarioParts.Serial(RunOnce);
            Assert.Equal("", Invariance.Difference(r1, r2));
            Assert.Equal("", Invariance.Difference(r1, rSerial));

            // Reusing one MeshRoundingRepair instance across two meshes matches a fresh instance bit for bit.
            DMesh3 reusedA = new DMesh3(c.Mesh);
            DMesh3 reusedB = new DMesh3(c.Mesh);
            var reusedRr = new MeshRoundingRepair(reusedA) {
                MaxDisplacement = 1e-5,
                DegenerateArea = 1e-12,
                FixedVertexF = v => v == c.P3 || v == c.P0
            };
            Assert.True(reusedRr.Apply());
            reusedRr.Mesh = reusedB;
            Assert.True(reusedRr.Apply());
            Assert.Equal("", Invariance.Difference(r1, reusedB));
        }
    }
}
