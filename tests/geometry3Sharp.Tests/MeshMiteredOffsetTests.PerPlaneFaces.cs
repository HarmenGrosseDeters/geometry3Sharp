// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The per-plane face rule of MeshMiteredOffset (#2363, nightly seeds 1017179 and 1017371): prism caps, wedge face points and corner planes of one offset plane
    /// read one shifted plane, so the exact boolean sees no gap between them where the input vertices disagree on the plane by the rounding of the input.
    /// </summary>
    public class MeshMiteredOffsetTests_PerPlaneFaces
    {
        const double Ulp = 2.220446049250313e-16;

        // Slow: the two nightly seeds of #2363 as fuzzer chains (sphere, remesh, alpha wrap, mitered offset): 7 and 8 s alone; the seeds are the reproducers, a smaller
        // input would not be the failing case (#1928)
        [Trait("Category", "Slow")]
        [Theory]
        [InlineData("sphere 5 87 | RemeshQuality 844367 | AlphaWrap 604754 | MiteredOffset 946663")]
        [InlineData("patch 3 67 | Remesh 55988 | MiteredOffset 281348")]
        public void NightlySeeds_1017371_And_1017179_RunCleanly(string chain)
        {
            // fails on master with RoundingNotClean: 0 intersecting pairs, 1 degenerate triangle, the smallest rejected edit 0.06 % above the bound
            var failure = PipelineFuzzer.Run(PipelineChain.Parse(chain), new PipelineOptions { InvarianceRate = 0 });
            Assert.Null(failure);
        }

        /// <summary> a strip of four triangles in the plane z = 0 (normal +z for all of them), the vertex heights z disagree by the given amounts </summary>
        static void MakeStrip(double[] z, out Vector3d[] verts, out List<Index3i> tris, out bool[] valid, out Vector3d[] normals, out int[] patch, out List<int>[] vertTris)
        {
            verts = new Vector3d[6];
            for (int i = 0; i < 3; ++i) { verts[i] = new Vector3d(i, 0, z[i]); verts[3 + i] = new Vector3d(i, 1, z[3 + i]); }
            tris = new List<Index3i> { new Index3i(0, 1, 4), new Index3i(0, 4, 3), new Index3i(1, 2, 5), new Index3i(1, 5, 4) };
            valid = new[] { true, true, true, true };
            normals = new[] { Vector3d.AxisZ, Vector3d.AxisZ, Vector3d.AxisZ, Vector3d.AxisZ };
            patch = new[] { 0, 0, 0, 0 };
            vertTris = new List<int>[6];
            for (int i = 0; i < 6; ++i) vertTris[i] = new List<int>();
            for (int t = 0; t < tris.Count; ++t) { vertTris[tris[t].a].Add(t); vertTris[tris[t].b].Add(t); vertTris[tris[t].c].Add(t); }
        }

        static MeshMiteredOffset.PatchPlanes Planes(double[] z, double d, bool enabled = true)
        {
            MakeStrip(z, out var verts, out var tris, out var valid, out var normals, out var patch, out var vertTris);
            return new MeshMiteredOffset.PatchPlanes(tris.Count, verts, tris, valid, normals, patch, vertTris, d, enabled);
        }

        [Fact]
        public void PatchPlanes_VerticesThatDisagreeByRounding_ShareOnePlane_AndOtherPatchesKeepTheirOffsets()
        {
            double d = 0.1;
            double[] noisy = { 0, 1e-15, 0, 3e-15, 0, 2e-15 };
            var pp = Planes(noisy, d);
            Assert.True(pp.Has(0));
            Assert.Equal(3e-15 + d, pp.C(0, 1, d));
            Assert.Equal(0.0 - d, pp.C(0, -1, d));
            // every shifted point lies on the plane z = c to the rounding of one addition, whatever its own height
            for (int i = 0; i < 6; ++i) {
                var p = new Vector3d(i % 3, i / 3, noisy[i]);
                foreach (double side in new[] { 1.0, -1.0 }) {
                    Vector3d s = pp.Shift(p, Vector3d.AxisZ, 0, side, d);
                    Assert.True(Math.Abs(s.z - pp.C(0, side, d)) <= 2 * Ulp * d, $"vertex {i}, side {side}: {s.z - pp.C(0, side, d):E3}");
                    Assert.Equal(p.x, s.x);
                    Assert.Equal(p.y, s.y);
                }
            }
            Assert.Equal(1.0, pp.CornerRhs(new Vector3d(0, 0, 0), Vector3d.AxisZ, 0, 1, d), 12);
            // exactly flat: nothing changes, a vertex plus d times the normal stays as it was
            Assert.False(Planes(new double[6], d).Has(0));
            // a bulged patch (the vertices disagree by more than 1e-3 d) keeps the offsets it always had
            Assert.False(Planes(new[] { 0, 2e-4, 0, 0, 0, 0 }, d).Has(0));
            Assert.True(Planes(new[] { 0, 0.9e-4, 0, 0, 0, 0 }, d).Has(0));
            // switched off
            Assert.False(Planes(noisy, d, enabled: false).Has(0));
        }

        [Fact]
        public void PatchPlanes_TwoPatchesWithBitEqualNormalsThatMeetInAVertex_ShareTheirConstant()
        {
            // two triangles with the same normal, different patches, one common vertex: one plane (is_same_offset_plane treats them as one), so one c
            var verts = new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 1e-15), new Vector3d(0, 1, 0), new Vector3d(-1, 0, 4e-15), new Vector3d(0, -1, 0) };
            var tris = new List<Index3i> { new Index3i(0, 1, 2), new Index3i(0, 3, 4) };
            var valid = new[] { true, true };
            var normals = new[] { Vector3d.AxisZ, Vector3d.AxisZ };
            var vertTris = new List<int>[5];
            for (int i = 0; i < 5; ++i) vertTris[i] = new List<int>();
            for (int t = 0; t < 2; ++t) { vertTris[tris[t].a].Add(t); vertTris[tris[t].b].Add(t); vertTris[tris[t].c].Add(t); }
            double d = 0.1;
            var joined = new MeshMiteredOffset.PatchPlanes(2, verts, tris, valid, normals, new[] { 0, 1 }, vertTris, d, true);
            Assert.Equal(joined.C(0, 1, d), joined.C(1, 1, d));
            Assert.Equal(4e-15 + d, joined.C(1, 1, d));
            // no common vertex: separate planes, each its own c
            var apart = new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 1e-15), new Vector3d(0, 1, 0), new Vector3d(-5, 0, 4e-15), new Vector3d(-5, -1, 0), new Vector3d(-6, -1, 0) };
            var tris2 = new List<Index3i> { new Index3i(0, 1, 2), new Index3i(3, 4, 5) };
            var vt2 = new List<int>[6];
            for (int i = 0; i < 6; ++i) vt2[i] = new List<int>();
            for (int t = 0; t < 2; ++t) { vt2[tris2[t].a].Add(t); vt2[tris2[t].b].Add(t); vt2[tris2[t].c].Add(t); }
            var separate = new MeshMiteredOffset.PatchPlanes(2, apart, tris2, valid, normals, new[] { 0, 1 }, vt2, d, true);
            Assert.Equal(1e-15 + d, separate.C(0, 1, d));
            Assert.Equal(4e-15 + d, separate.C(1, 1, d));
        }

        /// <summary> a convex edge (x = 0, z = 0, along y) between the top patch (z = 0, x &lt; 0) and the side patch (x = 0, z &lt; 0), both with vertices off their plane by rounding </summary>
        static void MakeEdge(out Vector3d[] verts, out List<Index3i> tris, out Vector3d[] normals, out int[] patch, out MeshMiteredOffset.PatchPlanes pp, double d)
        {
            verts = new[] {
                new Vector3d(0, 0, 0), new Vector3d(0, 1, 0),                                  // the edge
                new Vector3d(-1, 0, 2e-14), new Vector3d(-1, 1, 5e-14),                       // top patch, off z = 0
                new Vector3d(3e-14, 0, -1), new Vector3d(7e-14, 1, -1) };                     // side patch, off x = 0
            tris = new List<Index3i> { new Index3i(2, 0, 1), new Index3i(2, 1, 3), new Index3i(0, 4, 5), new Index3i(0, 5, 1) };
            normals = new[] { Vector3d.AxisZ, Vector3d.AxisZ, Vector3d.AxisX, Vector3d.AxisX };
            patch = new[] { 0, 0, 1, 1 };
            var valid = new[] { true, true, true, true };
            var vertTris = new List<int>[6];
            for (int i = 0; i < 6; ++i) vertTris[i] = new List<int>();
            for (int t = 0; t < tris.Count; ++t) { vertTris[tris[t].a].Add(t); vertTris[tris[t].b].Add(t); vertTris[tris[t].c].Add(t); }
            pp = new MeshMiteredOffset.PatchPlanes(tris.Count, verts, tris, valid, normals, patch, vertTris, d, true);
        }

        [Fact]
        public void EdgeWedge_FacePointsAreThePrismCapPoints_AndTheMiterApexLiesOnBothShiftedPlanes()
        {
            double d = 0.5;
            MakeEdge(out var verts, out var tris, out var normals, out var patch, out var pp, d);
            Assert.True(pp.Has(0) && pp.Has(1));
            Vector3d pa = verts[0], pb = verts[1];
            var ends = new MeshMiteredOffset.WedgeEnds();
            bool nonPositive = false;
            var dst = new DMesh3();
            bool ok = MeshMiteredOffset.emit_edge_wedge(dst, pa, pb, 0, 1, verts[2], Vector3d.AxisZ, Vector3d.AxisX, d, 4.0, false, 0, 2,
                new List<List<int>>[6], new Dictionary<long, int>(), normals, out _, out _, out bool clipped, ref nonPositive, patch, pp, ends);
            Assert.True(ok);
            Assert.False(clipped);
            Assert.False(nonPositive);
            Assert.Equal(4, ends.AtA.Length);
            Assert.True(ends.IdA == 0 || ends.IdA == 1);
            // the points at pa and pb that lie on the plane of the top patch (index 1) and of the side patch (index 3) are bit for bit the points the prism caps use
            Vector3d qa = ends.IdA == 0 ? pa : pb, qb = ends.IdA == 0 ? pb : pa;
            Assert.Equal(pp.Shift(qa, Vector3d.AxisZ, 0, 1, d), ends.AtA[1]);
            Assert.Equal(pp.Shift(qb, Vector3d.AxisZ, 0, 1, d), ends.AtB[1]);
            Assert.Equal(pp.Shift(qa, Vector3d.AxisX, 1, 1, d), ends.AtA[3]);
            Assert.Equal(pp.Shift(qb, Vector3d.AxisX, 1, 1, d), ends.AtB[3]);
            // the apex is on both shifted planes (to rounding), where the unshifted apex is off them by the noise of the patches
            double cTop = pp.C(0, 1, d), cSide = pp.C(1, 1, d);
            foreach (var apex in new[] { ends.AtA[2], ends.AtB[2] }) {
                Assert.True(Math.Abs(apex.z - cTop) <= 4 * Ulp, $"apex z {apex.z - cTop:E3}");
                Assert.True(Math.Abs(apex.x - cSide) <= 4 * Ulp, $"apex x {apex.x - cSide:E3}");
            }
            // without the rule the points are the plain offsets, off the shifted plane by the noise (kills a rule that is not applied)
            var dst2 = new DMesh3();
            var plain = new MeshMiteredOffset.WedgeEnds();
            Assert.True(MeshMiteredOffset.emit_edge_wedge(dst2, pa, pb, 0, 1, verts[2], Vector3d.AxisZ, Vector3d.AxisX, d, 4.0, false, 0, 2,
                new List<List<int>>[6], new Dictionary<long, int>(), normals, out _, out _, out _, ref nonPositive, patch, null, plain));
            Assert.Null(plain.AtA);
        }

        [Fact]
        public void ClippedEdgeWedge_IsClippedAtTheShiftedPlaneOfTheCappingPatch()
        {
            // the convex edge of MakeEdge (top patch z = 0, side patch x = 0) with a third patch at pa, a capping plane (normal n3, leaning against the edge direction) that the miter protrudes through:
            // the wedge is clipped there, and the clip plane is the shifted plane of that patch, its vertices on n3 . x = c to the rounding, not on n3 . pa + d
            double d = 0.5;
            Vector3d n3 = new Vector3d(0.6, -0.5, 0.62).Normalized;
            Vector3d u1 = n3.Cross(Vector3d.AxisZ).Normalized, u2 = n3.Cross(Vector3d.AxisX).Normalized;
            var verts = new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(0, 1, 0), new Vector3d(-1, 0, 2e-14), new Vector3d(-1, 1, 5e-14), new Vector3d(3e-14, 0, -1), new Vector3d(7e-14, 1, -1),
                u1 + 3e-14 * n3, u2 - 2e-14 * n3, -u1 + 5e-14 * n3 };
            var tris = new List<Index3i> { new Index3i(2, 0, 1), new Index3i(2, 1, 3), new Index3i(0, 4, 5), new Index3i(0, 5, 1), new Index3i(0, 6, 7), new Index3i(0, 7, 8) };
            var normals = new[] { Vector3d.AxisZ, Vector3d.AxisZ, Vector3d.AxisX, Vector3d.AxisX, n3, n3 };
            var patch = new[] { 0, 0, 1, 1, 2, 2 };
            var vertTris = new List<int>[verts.Count];
            for (int i = 0; i < verts.Count; ++i) vertTris[i] = new List<int>();
            for (int t = 0; t < tris.Count; ++t) { vertTris[tris[t].a].Add(t); vertTris[tris[t].b].Add(t); vertTris[tris[t].c].Add(t); }
            var pp = new MeshMiteredOffset.PatchPlanes(tris.Count, verts.ToArray(), tris, new[] { true, true, true, true, true, true }, normals, patch, vertTris, d, true);
            Assert.True(pp.Has(2));

            var vertUmbrellas = new List<List<int>>[verts.Count];
            vertUmbrellas[0] = new List<List<int>> { new List<int> { 0, 2, 4 } };
            long key(int v, int t) => (((long)v) << 32) | (uint)t;
            var vertTriToUmb = new Dictionary<long, int> { [key(0, 0)] = 0, [key(0, 2)] = 0, [key(0, 4)] = 0 };
            var dst = new DMesh3();
            bool nonPositive = false;
            bool ok = MeshMiteredOffset.emit_edge_wedge(dst, verts[0], verts[1], 0, 1, verts[2], Vector3d.AxisZ, Vector3d.AxisX, d, 4.0, false, 0, 2,
                vertUmbrellas, vertTriToUmb, normals, out _, out _, out bool clipped, ref nonPositive, patch, pp);
            Assert.True(ok);
            Assert.True(clipped, "the capping plane is violated by the miter, the wedge is clipped");
            double c = pp.C(2, 1, d);
            int onPlane = 0;
            foreach (int v in dst.VertexIndices()) {
                double h = n3.Dot(dst.GetVertex(v));
                if (Math.Abs(h - c) < 1e-6) { ++onPlane; Assert.True(Math.Abs(h - c) <= 5e-15, $"vertex on the clip plane is {h - c:E3} off the shifted plane"); }
            }
            Assert.True(onPlane >= 3, $"{onPlane} vertices on the clip plane");
        }

        /// <summary>
        /// An L-shaped prism whose top face is one patch of four nearly coplanar triangles (the heights disagree by up to 3e-14) and whose inner vertical edge is reflex:
        /// the inner corner vertex has convex edges (under the top face) and a reflex one, a mixed vertex where wedges, prisms and a corner polyhedron meet.
        /// </summary>
        static DMesh3 NoisyPlateBox()
        {
            var m = new DMesh3();
            double[][] xy = { new[] { 0.0, 0 }, new[] { 2.0, 0 }, new[] { 2.0, 1 }, new[] { 1.0, 1 }, new[] { 1.0, 2 }, new[] { 0.0, 2 } };
            double[] noise = { 0, 1e-14, -2e-14, 3e-14, -1e-14, 2e-14 };
            var bot = new int[6]; var top = new int[6];
            for (int i = 0; i < 6; ++i) {
                bot[i] = m.AppendVertex(new Vector3d(xy[i][0], xy[i][1], 0));
                top[i] = m.AppendVertex(new Vector3d(xy[i][0], xy[i][1], 1 + noise[i]));
            }
            for (int k = 1; k < 5; ++k) {
                m.AppendTriangle(top[0], top[k], top[k + 1]);
                m.AppendTriangle(bot[0], bot[k + 1], bot[k]);
            }
            for (int i = 0; i < 6; ++i) {
                int j = (i + 1) % 6;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            return m;
        }

        /// <summary> an open sheet: a noisy top plate (z about 1) folded down along x = 2 into a noisy wall (x about 2): one convex fold, no reflex edge, every vertex on the rim </summary>
        static DMesh3 FoldedSheet()
        {
            var m = new DMesh3();
            double[] nz = { 0, 1e-14, -2e-14, 3e-14, -1e-14, 2e-14 };
            int a0 = m.AppendVertex(new Vector3d(0, 0, 1 + nz[0])), a1 = m.AppendVertex(new Vector3d(1, 0, 1 + nz[1])), a2 = m.AppendVertex(new Vector3d(2, 0, 1));
            int b0 = m.AppendVertex(new Vector3d(0, 1, 1 + nz[3])), b1 = m.AppendVertex(new Vector3d(1, 1, 1 + nz[4])), b2 = m.AppendVertex(new Vector3d(2, 1, 1));
            int w0 = m.AppendVertex(new Vector3d(2 + 3e-14, 0, 0)), w1 = m.AppendVertex(new Vector3d(2 - 2e-14, 1, 0)), wm = m.AppendVertex(new Vector3d(2 + 1e-14, 0.5, 0.4));
            m.AppendTriangle(a0, a1, b1); m.AppendTriangle(a0, b1, b0); m.AppendTriangle(a1, a2, b2); m.AppendTriangle(a1, b2, b1);
            m.AppendTriangle(a2, w0, wm); m.AppendTriangle(a2, wm, b2); m.AppendTriangle(b2, wm, w1); m.AppendTriangle(w0, w1, wm);
            return m;
        }

        [Fact]
        public void OpenFoldedSheet_TheRuleReachesPatchesThatTouchOnlyRimVerticesOfAFold()
        {
            // the mixed vertices of this sheet are all boundary vertices (no reflex edge): the rule applies through the boundary-edge branch of the mixed-vertex check
            var on = Run(FoldedSheet(), MeshMiteredOffset.OffsetModes.DoubleSided, 0.1, true);
            var off = Run(FoldedSheet(), MeshMiteredOffset.OffsetModes.DoubleSided, 0.1, false);
            Assert.NotEqual(Hash(off.Result), Hash(on.Result));
        }

        static string Hash(DMesh3 m)
        {
            var sb = new System.Text.StringBuilder();
            foreach (int v in m.VertexIndices()) { var p = m.GetVertex(v); sb.Append(p.x.ToString("R")).Append(',').Append(p.y.ToString("R")).Append(',').Append(p.z.ToString("R")).Append(';'); }
            foreach (int t in m.TriangleIndices()) { var f = m.GetTriangle(t); sb.Append(f.a).Append(',').Append(f.b).Append(',').Append(f.c).Append(';'); }
            using (var sha = SHA256.Create())
                return BitConverter.ToString(sha.ComputeHash(System.Text.Encoding.UTF8.GetBytes(sb.ToString()))).Replace("-", "").Substring(0, 16);
        }

        static MeshMiteredOffset Run(DMesh3 mesh, MeshMiteredOffset.OffsetModes mode, double d, bool rule)
        {
            var op = new MeshMiteredOffset { Mesh = new DMesh3(mesh), Mode = mode, Distance = d, MiterLimit = 4.0, PerPlaneFacesEnabled = rule };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.True(op.RoundingClean, "RoundingClean");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            return op;
        }

        [Theory]
        [InlineData(MeshMiteredOffset.OffsetModes.Outward)]
        [InlineData(MeshMiteredOffset.OffsetModes.Inward)]
        [InlineData(MeshMiteredOffset.OffsetModes.DoubleSided)]
        public void NoisyPlateBox_WithAndWithoutTheRule_IsClean_AndTheRuleChangesTheOutput(MeshMiteredOffset.OffsetModes mode)
        {
            DMesh3 box = NoisyPlateBox();
            var on = Run(box, mode, 0.1, true);
            var off = Run(box, mode, 0.1, false);
            // the solid is kept: same volume to the noise, and the offset surface stays within the noise of the old one
            Assert.Equal(Invariance.Volume(off.Result), Invariance.Volume(on.Result), 6);
            Assert.True(Invariance.VertexDistance(off.Result, on.Result) < 1e-9);
            Assert.NotEqual(Hash(off.Result), Hash(on.Result));
        }

        [Fact]
        public void NoisyPlateBox_SimilarityAll_PowerOfTwoFramesBitIdentical_AndOracleHolds()
        {
            DMesh3 box = NoisyPlateBox();
            const double d = 0.1;
            var baseOp = Run(box, MeshMiteredOffset.OffsetModes.Outward, d, true);
            foreach (Similarity frame in Similarity.All()) {
                var op = new MeshMiteredOffset {
                    Mesh = Invariance.Transformed(box, frame), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = frame.ApplyLength(d), MiterLimit = 4.0
                };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{frame.Name}: {op.Status} {op.Error}");
                Assert.True(op.RoundingClean, frame.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
                DMesh3 back = Invariance.MappedBack(op.Result, frame);
                var cont = MiteredOffsetOracle.CheckSampledContainment(box, back, MeshMiteredOffset.OffsetModes.Outward, d, 4.0, isConvexInput: false, volumeSamples: 400);
                Assert.True(cont.Passed, $"{frame.Name}: {cont.FailureSummary}");
                if (frame.IsExact)
                    Assert.Equal("", Invariance.Difference(baseOp.Result, back));
            }
        }

        [Fact]
        public void NoisyPlateBox_ComputeTwiceOnOneInstance_GivesTheSameResult()
        {
            var op = new MeshMiteredOffset { Mesh = NoisyPlateBox(), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.1, MiterLimit = 4.0 };
            Assert.True(op.Compute(), op.Error);
            string first = Hash(op.Result);
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(first, Hash(op.Result));
        }
    }
}
