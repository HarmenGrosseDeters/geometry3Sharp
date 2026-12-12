using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #2607 (Thingi10K model 76712, Outward): Success whose result has self-intersections (a pinched sheet of inverted triangles). The 46-triangle solid is the procedural
    // reproducer of lane G4: two convex patches meet at 0.1 degrees along a ridge and their per-plane shifts (PatchPlanes) differ by more than d (1 - cos 0.1 degrees), so
    // the miter apex that emit_edge_wedge moves onto both shifted planes lies far beyond the two face points and the wedge section is a bowtie
    public class MeshMiteredOffsetTests_Issue2607Repro
    {
        static void AddTri(DMesh3 m, int a, int b, int c)
        {
            int tid = m.AppendTriangle(a, b, c);
            Assert.True(tid >= 0, $"AppendTriangle({a},{b},{c}) failed: {tid}");
        }

        static void AddQuad(DMesh3 m, int a, int b, int c, int d)
        {
            AddTri(m, a, b, c);
            AddTri(m, a, c, d);
        }

        internal static DMesh3 BuildShallowEdgeBowtieSolid(
            double L = 1.0,
            double w = 0.5,
            double h = 0.6,
            double thetaDeg = 0.10,
            double sideSlopeDeg = 8.0,
            double epsA = 2e-5 * 0.1,
            double epsB = 1e-8 * 0.1,
            double stepH = 0.3,
            double stepSpan = 0.4)
        {
            double tanTheta = Math.Tan(thetaDeg * Math.PI / 180.0);
            double tanSide = Math.Tan(sideSlopeDeg * Math.PI / 180.0);
            double slopeDrop = 0.4 * w * tanSide;

            var m = new DMesh3();
            int vA = m.AppendVertex(new Vector3d(0, 0, -epsA));
            int vB = m.AppendVertex(new Vector3d(0, L, 0));

            int vCL = m.AppendVertex(new Vector3d(-0.6 * w, 0.1 * L, 0));
            int vDL = m.AppendVertex(new Vector3d(-w, L, 0));

            int vFL = m.AppendVertex(new Vector3d(-w, 0.0, -slopeDrop));
            int vF0 = m.AppendVertex(new Vector3d(0, -0.4 * w, -epsA - 0.4 * w * tanSide));

            double zCR = -epsA + 0.2 * epsA - w * tanTheta;
            double zDR = -w * tanTheta - epsB;
            int vCR = m.AppendVertex(new Vector3d(w, 0.2 * L, zCR));
            int vDR = m.AppendVertex(new Vector3d(w, L, zDR));
            int vFR = m.AppendVertex(new Vector3d(w, 0.0, -slopeDrop - w * tanTheta));

            int vDL_top = m.AppendVertex(new Vector3d(-w, L, stepH));
            int vB_top  = m.AppendVertex(new Vector3d(0, L, stepH));
            int vDR_top = m.AppendVertex(new Vector3d(w, L, stepH));

            int vDL_bk = m.AppendVertex(new Vector3d(-w, L + stepSpan, stepH));
            int vB_bk  = m.AppendVertex(new Vector3d(0, L + stepSpan, stepH));
            int vDR_bk = m.AppendVertex(new Vector3d(w, L + stepSpan, stepH));

            int bF0   = m.AppendVertex(new Vector3d(0, -0.4 * w, -h));
            int bFL   = m.AppendVertex(new Vector3d(-w, 0.0, -h));
            int bDL   = m.AppendVertex(new Vector3d(-w, L, -h));
            int bDLbk = m.AppendVertex(new Vector3d(-w, L + stepSpan, -h));
            int bBbk  = m.AppendVertex(new Vector3d(0, L + stepSpan, -h));
            int bDRbk = m.AppendVertex(new Vector3d(w, L + stepSpan, -h));
            int bDR   = m.AppendVertex(new Vector3d(w, L, -h));
            int bCR   = m.AppendVertex(new Vector3d(w, 0.2 * L, -h));
            int bFR   = m.AppendVertex(new Vector3d(w, 0.0, -h));
            int bCtr  = m.AppendVertex(new Vector3d(0, 0.5 * L, -h));

            AddTri(m, vA, vB, vCL);
            AddTri(m, vB, vDL, vCL);
            AddTri(m, vA, vCR, vB);
            AddTri(m, vB, vCR, vDR);

            AddTri(m, vA, vCL, vFL);
            AddTri(m, vA, vFL, vF0);
            AddTri(m, vA, vF0, vFR);
            AddTri(m, vA, vFR, vCR);
            AddTri(m, vCL, vDL, vFL);

            int[] ringTop = { vDL, vFL, vF0, vFR, vCR, vDR };
            int[] ringBot = { bDL, bFL, bF0, bFR, bCR, bDR };
            for (int i = 0; i < ringTop.Length - 1; ++i)
                AddQuad(m, ringTop[i], ringBot[i], ringBot[i + 1], ringTop[i + 1]);

            AddQuad(m, vDL, vB, vB_top, vDL_top);
            AddQuad(m, vB, vDR, vDR_top, vB_top);

            AddQuad(m, vDL_top, vB_top, vB_bk, vDL_bk);
            AddQuad(m, vB_top, vDR_top, vDR_bk, vB_bk);

            AddTri(m, vDL, vDL_top, vDL_bk);
            AddTri(m, vDL, vDL_bk, bDLbk);
            AddTri(m, vDL, bDLbk, bDL);

            AddTri(m, vDR, vDR_bk, vDR_top);
            AddTri(m, vDR, bDRbk, vDR_bk);
            AddTri(m, vDR, bDR, bDRbk);

            AddQuad(m, vDL_bk, vB_bk, bBbk, bDLbk);
            AddQuad(m, vB_bk, vDR_bk, bDRbk, bBbk);

            int[] botLoop = { bDL, bDLbk, bBbk, bDRbk, bDR, bCR, bFR, bF0, bFL };
            for (int i = 0; i < botLoop.Length; ++i)
                AddTri(m, bCtr, botLoop[i], botLoop[(i + 1) % botLoop.Length]);

            return m;
        }

        // scale by (1, 1, -1) with every triangle's winding flipped (the scale has one -1): the inversion of the wedge section then lies at the other end of the edge
        static DMesh3 MirrorZ(DMesh3 src)
        {
            var r = new DMesh3();
            foreach (int vid in src.VertexIndices()) { Vector3d v = src.GetVertex(vid); r.AppendVertex(new Vector3d(v.x, v.y, -v.z)); }
            foreach (int tid in src.TriangleIndices()) { Index3i t = src.GetTriangle(tid); r.AppendTriangle(t.a, t.c, t.b); }
            return r;
        }

        // (epsA, epsB) = (2e-5 d, 1e-8 d): the section is inverted at the A end, first fan triangle; swapped (1e-8 d, 2e-5 d): the bulge is at the far vertex and the
        // second fan triangle is inverted; mirrored in z: the B end. Each of the four variants fails on master (checked per end and per fan triangle by hand mutants)
        [Theory]
        [InlineData(false, false)]
        [InlineData(true, false)]
        [InlineData(false, true)]
        [InlineData(true, true)]
        public void PerPlaneShallowEdgeBowtie_Outward_IsCleanAndContactFree(bool swapEps, bool mirrorZ)
        {
            double d = 0.1;
            DMesh3 input = swapEps ? BuildShallowEdgeBowtieSolid(epsA: 1e-8 * d, epsB: 2e-5 * d) : BuildShallowEdgeBowtieSolid(epsA: 2e-5 * d, epsB: 1e-8 * d);
            if (mirrorZ) input = MirrorZ(input);
            Assert.True(input.TriangleCount <= 1500);
            Assert.True(input.IsClosed());
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(input, checkSelfIntersections: true));

            var op = new MeshMiteredOffset {
                Mesh = input,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = 4.0,
                SafeRounding = true,
                SimplifyFlatRegions = true
            };
            Assert.True(op.Compute(), $"Offset failed: status={op.Status}");
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            Assert.True(op.RoundingClean);

            DMesh3 res = op.Result;
            Assert.NotNull(res);
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true));
            Assert.Equal(0, op.Contacts);
            Assert.False(op.NonPositivePolyhedronFallback);

            var oracle = MiteredOffsetOracle.CheckSampledContainment(
                input, res, MeshMiteredOffset.OffsetModes.Outward, d, 4.0,
                isConvexInput: false, volumeSamples: 400);
            Assert.True(oracle.Passed, oracle.FailureSummary);
        }

        // invariance over Similarity.All(): the 2^k frames succeed with a clean solid and give the scaled result bit for bit. The input has features of 1e-8 d, so
        // a frame that is not exact (a rotation, 1e-3, UTM) may be refused (`Failed`, measured: the rounding of the frame moves the 1e-8 d patch spread); what it must never
        // do is return a Success that is not clean or has a contact
        [Fact]
        public void PerPlaneShallowEdgeBowtie_Outward_EveryFrame_NeverAnUncleanSuccess_Pow2FramesBitForBit()
        {
            double d = 0.1;
            DMesh3 input = BuildShallowEdgeBowtieSolid(epsA: 2e-5 * d, epsB: 1e-8 * d);
            MeshMiteredOffset Run(DMesh3 m, double dist)
            {
                var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = dist, MiterLimit = 4.0, SafeRounding = true, SimplifyFlatRegions = true };
                op.Compute();
                return op;
            }
            var reference = Run(input, d);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, reference.Status);
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(reference.Result, checkSelfIntersections: true));
            int exactFrames = 0;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 framed = Invariance.Transformed(input, s);
                var op = Run(framed, s.ApplyLength(d));
                bool pow2 = s.IsExact && s.Scale != 1 && !s.IsRotated && s.Translation == Vector3d.Zero;
                if (op.Status == MeshMiteredOffset.OffsetStatus.Success) {
                    Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
                    Assert.Equal(0, op.Contacts);
                } else
                    Assert.False(pow2, $"{s.Name}: {op.Status} {op.Error}");
                if (pow2) {
                    ++exactFrames;
                    Assert.Equal(string.Empty, Invariance.Difference(reference.Result, Invariance.MappedBack(op.Result, s)));
                }
            }
            Assert.True(exactFrames > 0);
        }
    }
}
