using System;
using System.Collections.Generic;
using System.Linq;
using BoolCmp;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    using Ops = ExactMeshBoolean.Operations;
    using Reasons = MeshRoundingRepair.RemovalReasons;

    /// <summary>
    /// Internal-hook cross-checks and guard/mutant tests for #2478 lever 1 (variant 1A).
    /// Separated from MeshRoundingRepairEarlyDoomedTests so the latter compiles and runs cleanly against origin/master
    /// in new_tests_on_base.py.
    /// </summary>
    public class MeshRoundingRepairEarlyDoomedInternalTests
    {
        static string MeshHash(DMesh3 m)
        {
            var sb = new System.Text.StringBuilder();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                sb.Append(v).Append(':').Append(BitConverter.DoubleToInt64Bits(p.x)).Append(',')
                  .Append(BitConverter.DoubleToInt64Bits(p.y)).Append(',').Append(BitConverter.DoubleToInt64Bits(p.z)).Append(';');
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i q = m.GetTriangle(t);
                sb.Append(t).Append(':').Append(q.a).Append(',').Append(q.b).Append(',').Append(q.c).Append(';');
            }
            using (var sha = System.Security.Cryptography.SHA256.Create())
                return BitConverter.ToString(sha.ComputeHash(System.Text.Encoding.UTF8.GetBytes(sb.ToString()))).Replace("-", "");
        }

        static (ExactMeshBoolean op, MeshRoundingRepair r) RunBool(DMesh3 a, DMesh3 b, Ops kind, bool disableEarly, bool check = false, bool eager = false)
        {
            bool prevEarly = MeshRoundingRepair.NoEarlyDoomedExitOnThisThread;
            bool prevCheck = MeshRoundingRepair.CheckOnThisThread;
            bool prevEager = MeshRoundingRepair.EagerSetupOnThisThread;
            MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = disableEarly;
            MeshRoundingRepair.CheckOnThisThread = check;
            MeshRoundingRepair.EagerSetupOnThisThread = eager;
            try {
                var op = new ExactMeshBoolean(a, b, kind);
                Assert.True(op.Compute(), op.Error);
                return (op, op.Rounding);
            } finally {
                MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = prevEarly;
                MeshRoundingRepair.CheckOnThisThread = prevCheck;
                MeshRoundingRepair.EagerSetupOnThisThread = prevEager;
            }
        }

        static (DMesh3 mesh, MeshRoundingRepair r, bool clean) RunRepair(DMesh3 input, bool disableEarly, Action<MeshRoundingRepair> configure = null, bool check = false, bool eager = false)
        {
            bool prevEarly = MeshRoundingRepair.NoEarlyDoomedExitOnThisThread;
            bool prevCheck = MeshRoundingRepair.CheckOnThisThread;
            bool prevEager = MeshRoundingRepair.EagerSetupOnThisThread;
            MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = disableEarly;
            MeshRoundingRepair.CheckOnThisThread = check;
            MeshRoundingRepair.EagerSetupOnThisThread = eager;
            try {
                var m = new DMesh3(input);
                var r = new MeshRoundingRepair(m);
                configure?.Invoke(r);
                bool clean = r.Apply();
                return (m, r, clean);
            } finally {
                MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = prevEarly;
                MeshRoundingRepair.CheckOnThisThread = prevCheck;
                MeshRoundingRepair.EagerSetupOnThisThread = prevEager;
            }
        }

        static void AssertSameDoomedRemoval(MeshRoundingRepair reference, MeshRoundingRepair fast)
        {
            Assert.False(reference.EarlyRemovedAllDoomed);
            Assert.True(fast.EarlyRemovedAllDoomed);
            Assert.Equal(0, fast.PairTests);
            Assert.Equal(0, fast.ExactPairTests);
            Assert.Equal(0, fast.EnumeratedNeighbours);
            Assert.Equal(0, fast.Evaluations);
            Assert.Equal(0, fast.Collapses + fast.Flips + fast.Moves + fast.Zips);
            Assert.Equal(reference.IsClean, fast.IsClean);
            Assert.Equal(reference.InitialIntersections, fast.InitialIntersections);
            Assert.Equal(reference.InitialDegenerate, fast.InitialDegenerate);
            Assert.Equal(reference.InitialFalseContacts, fast.InitialFalseContacts);
            Assert.Equal(reference.RemainingIntersections, fast.RemainingIntersections);
            Assert.Equal(reference.RemainingDegenerate, fast.RemainingDegenerate);
            Assert.Equal(reference.RemainingFalseContacts, fast.RemainingFalseContacts);
            Assert.Equal(reference.RemovedComponents, fast.RemovedComponents);
            Assert.Equal(reference.RemovedResolvable, fast.RemovedResolvable);
            Assert.Equal(reference.ScaleDisparity, fast.ScaleDisparity);
            Assert.Equal(reference.KeptWhenEmptied, fast.KeptWhenEmptied);
            Assert.Equal(reference.MeasuredBefore, fast.MeasuredBefore);
            Assert.Equal(reference.ClearlyKeptSkipped, fast.ClearlyKeptSkipped);
            Assert.Equal(reference.RemainingDefectLocated, fast.RemainingDefectLocated);
            Assert.Equal(reference.RemovedComponentInfos.Count, fast.RemovedComponentInfos.Count);
            for (int i = 0; i < reference.RemovedComponentInfos.Count; ++i) {
                var ri = reference.RemovedComponentInfos[i];
                var fi = fast.RemovedComponentInfos[i];
                Assert.Equal(ri.Reason, fi.Reason);
                Assert.Equal(ri.Resolvable, fi.Resolvable);
                Assert.Equal(BitConverter.DoubleToInt64Bits(ri.Area), BitConverter.DoubleToInt64Bits(fi.Area));
                Assert.Equal(BitConverter.DoubleToInt64Bits(ri.Volume), BitConverter.DoubleToInt64Bits(fi.Volume));
                Assert.Equal(BitConverter.DoubleToInt64Bits(ri.Thickness), BitConverter.DoubleToInt64Bits(fi.Thickness));
                Assert.Equal(BitConverter.DoubleToInt64Bits(ri.ThicknessUlps), BitConverter.DoubleToInt64Bits(fi.ThicknessUlps));
            }
        }

        static void AssertBitIdenticalNonDoomed(DMesh3 refMesh, MeshRoundingRepair refR, bool refClean, DMesh3 fastMesh, MeshRoundingRepair fastR, bool fastClean)
        {
            Assert.False(fastR.EarlyRemovedAllDoomed);
            Assert.Equal(refClean, fastClean);
            Assert.Equal(MeshHash(refMesh), MeshHash(fastMesh));
            Assert.Equal(refR.Evaluations, fastR.Evaluations);
            Assert.Equal(refR.PairTests, fastR.PairTests);
            Assert.Equal(refR.Collapses, fastR.Collapses);
            Assert.Equal(refR.Flips, fastR.Flips);
            Assert.Equal(refR.Moves, fastR.Moves);
            Assert.Equal(refR.Zips, fastR.Zips);
            Assert.Equal(refR.RemovedComponents, fastR.RemovedComponents);
            Assert.Equal(refR.RemovedTriangles, fastR.RemovedTriangles);
            Assert.Equal(refR.RemovedResolvable, fastR.RemovedResolvable);
            Assert.Equal(refR.ScaleDisparity, fastR.ScaleDisparity);
            Assert.Equal(refR.KeptWhenEmptied, fastR.KeptWhenEmptied);
            Assert.Equal(refR.MeasuredBefore, fastR.MeasuredBefore);
            Assert.Equal(refR.ClearlyKeptSkipped, fastR.ClearlyKeptSkipped);
            Assert.Equal(refR.ClearlyKeptTested, fastR.ClearlyKeptTested);
            Assert.Equal(refR.RemovedComponentInfos.Count, fastR.RemovedComponentInfos.Count);
            for (int i = 0; i < refR.RemovedComponentInfos.Count; ++i) {
                var ri = refR.RemovedComponentInfos[i];
                var fi = fastR.RemovedComponentInfos[i];
                Assert.Equal(ri.Reason, fi.Reason);
                Assert.Equal(ri.Resolvable, fi.Resolvable);
                Assert.Equal(ri.Triangles, fi.Triangles);
                Assert.Equal(BitConverter.DoubleToInt64Bits(ri.Area), BitConverter.DoubleToInt64Bits(fi.Area));
                Assert.Equal(BitConverter.DoubleToInt64Bits(ri.Volume), BitConverter.DoubleToInt64Bits(fi.Volume));
            }
        }

        /// <summary>
        /// Identity against the reference path (NoEarlyDoomedExitOnThisThread = true) on FanCylZ Difference,
        /// CorrSph 1-ulp &amp; 4-ulp Difference, and CheckOnThisThread / EagerSetupOnThisThread.
        /// </summary>
        [Fact]
        public void DoomedCases_MatchReferencePath_IncludingCheckAndEagerModes()
        {
            DMesh3 cyl = MeshRoundingRepairEarlyDoomedTests.MakeFanCylinderZ(512);
            ContactResult crCyl = ContactTransforms.Build(cyl, cyl, ContactVariant.UlpShift, 2, 1, 0);
            var (refCylOp, refCylR) = RunBool(crCyl.A, crCyl.B, Ops.Difference, disableEarly: true);
            var (fastCylOp, fastCylR) = RunBool(crCyl.A, crCyl.B, Ops.Difference, disableEarly: false);
            Assert.Equal(0, refCylOp.Result.TriangleCount);
            Assert.Equal(0, fastCylOp.Result.TriangleCount);
            Assert.Equal(2048, fastCylR.RemovedTriangles);
            Assert.Equal(2048, Assert.Single(fastCylR.RemovedComponentInfos).Triangles);
            AssertSameDoomedRemoval(refCylR, fastCylR);

            // CheckOnThisThread and EagerSetupOnThisThread on a small doomed mesh
            var (chkOp, chkR) = RunBool(crCyl.A, crCyl.B, Ops.Difference, disableEarly: false, check: true);
            Assert.Equal(0, chkOp.Result.TriangleCount);
            AssertSameDoomedRemoval(refCylR, chkR);

            var (eagerOp, eagerR) = RunBool(crCyl.A, crCyl.B, Ops.Difference, disableEarly: false, eager: true);
            Assert.Equal(0, eagerOp.Result.TriangleCount);
            AssertSameDoomedRemoval(refCylR, eagerR);

            // Multi-component CorrSph (1-ulp and 4-ulp)
            DMesh3 sph = MeshRoundingRepairEarlyDoomedTests.MakeCorrugatedSphere(10);
            foreach (var (variant, param) in new[] { (ContactVariant.UlpShift, 0), (ContactVariant.UlpShiftFew, 2) }) {
                ContactResult cr = ContactTransforms.Build(sph, sph, variant, 2, 1, param);
                var (refOp, refR) = RunBool(cr.A, cr.B, Ops.Difference, disableEarly: true);
                var (fastOp, fastR) = RunBool(cr.A, cr.B, Ops.Difference, disableEarly: false);
                Assert.Equal(0, refOp.Result.TriangleCount);
                Assert.Equal(0, fastOp.Result.TriangleCount);
                AssertSameDoomedRemoval(refR, fastR);
            }
        }

        /// <summary>
        /// Mixed cases (a kept thick solid, an open sheet, or a &gt;= 4 ulp resolvable thin slab beside a doomed
        /// &lt; 4 ulp shell) MUST NOT take the early exit and must stay bit-identical to the reference path.
        /// </summary>
        [Theory]
        [InlineData(10)]
        [InlineData(int.MaxValue)]
        public void MixedThickSolidAndDoomedSlab_DoesNotTakeEarlyExit_AndIsBitIdentical(int clearlyKeptFrom)
        {
            double ulp = ContactTransforms.NextUp(4.0) - 4.0;
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = 6, Radius = 1 }.Generate().MakeDMesh();
            MeshEditor.Append(m, MeshRoundingRepairEarlyDoomedTests.ThinSlabWithNeedle(new Vector3d(3, 0, 0), 0.5, 0.5, 2 * ulp));

            var (refM, refR, refClean) = RunRepair(m, disableEarly: true, r => r.ClearlyKeptFrom = clearlyKeptFrom);
            var (fastM, fastR, fastClean) = RunRepair(m, disableEarly: false, r => r.ClearlyKeptFrom = clearlyKeptFrom);
            Assert.True(fastClean);
            Assert.True(fastM.TriangleCount > 0);
            Assert.Equal(1, fastR.RemovedComponents);
            AssertBitIdenticalNonDoomed(refM, refR, refClean, fastM, fastR, fastClean);
        }

        /// <summary>
        /// FanCylZ Union (thick solid cylinder) must not take the early exit and stays bit-identical.
        /// </summary>
        [Fact]
        public void FanCylZUnion_DoesNotTakeEarlyExit_AndIsBitIdentical()
        {
            DMesh3 cyl = MeshRoundingRepairEarlyDoomedTests.MakeFanCylinderZ(256);
            ContactResult cr = ContactTransforms.Build(cyl, cyl, ContactVariant.UlpShift, 2, 1, 0);
            var (refOp, refR) = RunBool(cr.A, cr.B, Ops.Union, disableEarly: true);
            var (fastOp, fastR) = RunBool(cr.A, cr.B, Ops.Union, disableEarly: false);
            AssertBitIdenticalNonDoomed(refOp.Result, refR, refOp.RoundingClean, fastOp.Result, fastR, fastOp.RoundingClean);
        }

        /// <summary>
        /// Open sheet or resolvable (&gt;= 4 ulps) thin slab alongside a doomed &lt; 4 ulp slab must not take the early exit.
        /// </summary>
        [Fact]
        public void OpenSheetOrAboveResolutionSlab_DoesNotTakeEarlyExit()
        {
            double ulp = ContactTransforms.NextUp(4.0) - 4.0;

            // 1) Open sheet formed by removing one triangle from a closed doomed slab (adjacent triangles have a boundary
            //    on only one of te.a / te.b / te.c, killing mutants dropping any individual IsBoundaryEdge check)
            DMesh3 openMixed = MeshRoundingRepairEarlyDoomedTests.ThinSlabWithNeedle(new Vector3d(3, 0, 0), 0.5, 0.5, 2 * ulp);
            int dropTri = openMixed.TriangleIndices().First(t => {
                Index3i tv = openMixed.GetTriangle(t);
                return openMixed.GetVertex(tv.a).z == 0 && openMixed.GetVertex(tv.b).z == 0 && openMixed.GetVertex(tv.c).z == 0;
            });
            openMixed.RemoveTriangle(dropTri, false, false);
            Assert.False(openMixed.IsClosed());
            var (refO, refOR, refOClean) = RunRepair(openMixed, disableEarly: true);
            var (fastO, fastOR, fastOClean) = RunRepair(openMixed, disableEarly: false);
            Assert.True(fastO.TriangleCount > 0);
            AssertBitIdenticalNonDoomed(refO, refOR, refOClean, fastO, fastOR, fastOClean);

            // 2) Resolvable 5-ulp slab (just above ResolutionUlps = 4, far from origin so side walls exceed areaEps)
            //    + doomed 2-ulp slab: must NOT take early exit (kills mutants widening ResolutionUlps)
            double farX = 1e6;
            double farUlp = ContactTransforms.NextUp(farX + 1.0) - (farX + 1.0);
            DMesh3 resMixed = MeshRoundingRepairEarlyDoomedTests.ThinSlabWithNeedle(new Vector3d(farX + 3, 0, 0), 0.5, 0.5, 2 * farUlp);
            MeshEditor.Append(resMixed, MeshRoundingRepairEarlyDoomedTests.ThinSlabWithNeedle(new Vector3d(farX, 0, 0), 0.5, 0.5, 5 * farUlp));
            var (refS, refSR, refSClean) = RunRepair(resMixed, disableEarly: true);
            var (fastS, fastSR, fastSClean) = RunRepair(resMixed, disableEarly: false);
            Assert.True(fastS.TriangleCount > 0);
            Assert.Equal(1, fastSR.RemovedComponents);
            AssertBitIdenticalNonDoomed(refS, refSR, refSClean, fastS, fastSR, fastSClean);

            // 3) Thin, non-zero-volume untouched tetrahedron (hasBad == false, zeroVolume == false, 8*ulp(4) height)
            //    beside a doomed 2-ulp slab: must NOT take early exit (kills Mutant H dropping zeroVolume == false ||).
            DMesh3 thinUntouched = MeshRoundingRepairEarlyDoomedTests.ThinSlabWithNeedle(new Vector3d(3, 0, 0), 0.5, 0.5, 2 * ulp);
            MeshRoundingRepairEarlyDoomedTests.AppendZeroVolumeTet(thinUntouched, new Vector3d(-3.5, 0, 0), 0.5, 8 * ulp);
            var (refT, refTR, refTClean) = RunRepair(thinUntouched, disableEarly: true);
            var (fastT, fastTR, fastTClean) = RunRepair(thinUntouched, disableEarly: false);
            Assert.False(fastTR.EarlyRemovedAllDoomed);
            Assert.Equal(4, fastT.TriangleCount);
            Assert.Equal(1, fastTR.RemovedComponents);
            Assert.Equal(refTR.Collapses, fastTR.Collapses);
            Assert.Equal(refTR.RemovedTriangles, fastTR.RemovedTriangles);
            AssertBitIdenticalNonDoomed(refT, refTR, refTClean, fastT, fastTR, fastTClean);

            // 4) Probe for the reachable resT < MinNormal branch: a closed 4-triangle collinear all-zero-area
            //    tetrahedron (every face has zero area so sum == 0 -> resT == 0 < MinNormal, with initial degenerates)
            //    conservatively falls back to the normal repair passes (EarlyRemovedAllDoomed == false, bit-identical).
            var zeroAreaClosed = new DMesh3();
            int zv0 = zeroAreaClosed.AppendVertex(new Vector3d(1, 0, 0));
            int zv1 = zeroAreaClosed.AppendVertex(new Vector3d(2, 0, 0));
            int zv2 = zeroAreaClosed.AppendVertex(new Vector3d(3, 0, 0));
            int zv3 = zeroAreaClosed.AppendVertex(new Vector3d(4, 0, 0));
            zeroAreaClosed.AppendTriangle(zv0, zv1, zv2);
            zeroAreaClosed.AppendTriangle(zv0, zv3, zv1);
            zeroAreaClosed.AppendTriangle(zv1, zv3, zv2);
            zeroAreaClosed.AppendTriangle(zv2, zv3, zv0);
            Assert.True(zeroAreaClosed.IsClosed());
            var (refZ, refZR, refZClean) = RunRepair(zeroAreaClosed, disableEarly: true);
            var (fastZ, fastZR, fastZClean) = RunRepair(zeroAreaClosed, disableEarly: false);
            Assert.False(fastZR.EarlyRemovedAllDoomed);
            AssertBitIdenticalNonDoomed(refZ, refZR, refZClean, fastZ, fastZR, fastZClean);
        }

        /// <summary>
        /// All configuration and safety guards must disable the early exit and match the reference path bit-for-bit:
        /// KeepWhenEmptied, FixedHard, RemoveTinyComponents=false, bad.Count==0, MeasureWindow=0, SearchWithoutPasses,
        /// and ScaleDisparity (thin by bound but real volume for its area).
        /// </summary>
        [Fact]
        public void AllGuards_DisableEarlyExit_AndStayBitIdentical()
        {
            double ulp = ContactTransforms.NextUp(1.5) - 1.5;
            DMesh3 doomed = MeshRoundingRepairEarlyDoomedTests.ThinSlabWithNeedle(new Vector3d(1, 0, 0), 0.5, 0.5, 2 * ulp);

            // KeepWhenEmptied = true
            {
                var (rm, rr, rc) = RunRepair(doomed, true, r => r.KeepWhenEmptied = true);
                var (fm, fr, fc) = RunRepair(doomed, false, r => r.KeepWhenEmptied = true);
                Assert.True(fr.KeptWhenEmptied > 0);
                AssertBitIdenticalNonDoomed(rm, rr, rc, fm, fr, fc);
            }
            // FixedHard = true
            {
                var (rm, rr, rc) = RunRepair(doomed, true, r => { r.FixedHard = true; r.FixedVertexF = _ => true; });
                var (fm, fr, fc) = RunRepair(doomed, false, r => { r.FixedHard = true; r.FixedVertexF = _ => true; });
                AssertBitIdenticalNonDoomed(rm, rr, rc, fm, fr, fc);
            }
            // RemoveTinyComponents = false
            {
                var (rm, rr, rc) = RunRepair(doomed, true, r => r.RemoveTinyComponents = false);
                var (fm, fr, fc) = RunRepair(doomed, false, r => r.RemoveTinyComponents = false);
                AssertBitIdenticalNonDoomed(rm, rr, rc, fm, fr, fc);
            }
            // MeasureWindow = 0 (forces NotMeasured -> RemovedResolvable = 1, IsClean = false)
            {
                var (rm, rr, rc) = RunRepair(doomed, true, r => r.MeasureWindow = 0);
                var (fm, fr, fc) = RunRepair(doomed, false, r => r.MeasureWindow = 0);
                Assert.False(fc);
                Assert.Equal(1, fr.RemovedResolvable);
                AssertBitIdenticalNonDoomed(rm, rr, rc, fm, fr, fc);
            }
            // SearchWithoutPasses = true
            {
                var (rm, rr, rc) = RunRepair(doomed, true, r => r.SearchWithoutPasses = true);
                var (fm, fr, fc) = RunRepair(doomed, false, r => r.SearchWithoutPasses = true);
                AssertBitIdenticalNonDoomed(rm, rr, rc, fm, fr, fc);
            }
            // MaxPasses = 0 (contract: no passes run anyway, contact steps still run)
            {
                var (rm, rr, rc) = RunRepair(doomed, true, r => r.MaxPasses = 0);
                var (fm, fr, fc) = RunRepair(doomed, false, r => r.MaxPasses = 0);
                AssertBitIdenticalNonDoomed(rm, rr, rc, fm, fr, fc);
            }
            // bad.Count == 0 with an untouched zero-volume tetrahedron (must NOT remove anything!)
            {
                var zv = new DMesh3();
                MeshRoundingRepairEarlyDoomedTests.AppendZeroVolumeTet(zv, new Vector3d(3, 0, 0), 0.5, Math.Pow(2.0, -55));
                var (rm, rr, rc) = RunRepair(zv, true);
                var (fm, fr, fc) = RunRepair(zv, false);
                Assert.Equal(4, fm.TriangleCount);
                Assert.Equal(0, fr.RemovedComponents);
                AssertBitIdenticalNonDoomed(rm, rr, rc, fm, fr, fc);
            }
            // ScaleDisparity: a small cube far from the origin (side s = 4*ulp(1e11) at x = 1e11) has thickness
            // 2|V|/A = s/3 = (4/3)*ulp(1e11) < 4*ulp(1e11) (passes BelowResolution!) and tiny == false, yet real volume
            // |V| >= 1e-3 * A^1.5 -> kept and counted in ScaleDisparity (kills mutants dropping ScaleDisparity in all_components_doomed).
            {
                double farUlp = ContactTransforms.NextUp(1e11) - 1e11;
                double s = 4.0 * farUlp;
                DMesh3 cube = MeshRoundingRepairEarlyDoomedTests.ThinSlabWithNeedle(new Vector3d(1e11, 0, 0), s, s, s, needleFraction: 1e-13);
                var (rm, rr, rc) = RunRepair(cube, true, r => r.AbsoluteTolerance = 1.0);
                var (fm, fr, fc) = RunRepair(cube, false, r => r.AbsoluteTolerance = 1.0);
                Assert.True(fr.InitialDegenerate > 0);
                Assert.Equal(1, fr.ScaleDisparity);
                AssertBitIdenticalNonDoomed(rm, rr, rc, fm, fr, fc);
            }
            // Reuse: EarlyRemovedAllDoomed must reset to false on a subsequent non-doomed Apply() on the same instance
            {
                var r = new MeshRoundingRepair(new DMesh3(doomed));
                Assert.True(r.Apply());
                Assert.True(r.EarlyRemovedAllDoomed);
                DMesh3 solid = new TrivialBox3Generator {
                    Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1)))
                }.Generate().MakeDMesh();
                r.Mesh = solid;
                Assert.True(r.Apply());
                Assert.False(r.EarlyRemovedAllDoomed);
            }
            // ZeroVolume component with an intersecting pair (inPair -> mayEdit): must NOT take early exit
            {
                DMesh3 m = new DMesh3(doomed);
                int a = m.AppendVertex(new Vector3d(1.25, 0.25, -0.25));
                int b = m.AppendVertex(new Vector3d(1.25, 0.25, 0.25));
                int c = m.AppendVertex(new Vector3d(1.25, 0.75, 0.0));
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, b);
                var (rm, rr, rc) = RunRepair(m, true);
                var (fm, fr, fc) = RunRepair(m, false);
                Assert.True(fr.InitialIntersections > 0);
                AssertBitIdenticalNonDoomed(rm, rr, rc, fm, fr, fc);
            }
            // ZeroVolume component sharing a bowtie vertex with the doomed slab (vtxComp < 0 -> mayEdit, 0 intersections):
            // must NOT take early exit (kills mutants dropping vtxComp).
            {
                DMesh3 m = new DMesh3(doomed);
                int v0 = m.VertexIndices().First();
                Vector3d p0 = m.GetVertex(v0);
                int b = m.AppendVertex(p0 + new Vector3d(-0.5, 0.0, 0.0));
                int c = m.AppendVertex(p0 + new Vector3d(0.0, -0.5, 0.0));
                int d = m.AppendVertex(p0 + new Vector3d(-0.125, -0.125, Math.Pow(2.0, -55)));
                m.AppendTriangle(v0, b, c);
                m.AppendTriangle(v0, c, d);
                m.AppendTriangle(c, b, d);
                m.AppendTriangle(b, v0, d);
                var (rm, rr, rc) = RunRepair(m, true);
                var (fm, fr, fc) = RunRepair(m, false);
                Assert.Equal(0, fr.InitialIntersections);
                AssertBitIdenticalNonDoomed(rm, rr, rc, fm, fr, fc);
            }
            // ZeroVolume component sharing a vertex POSITION (different vertex id, SharedPositionsTouch = true, 0 intersections):
            // must NOT take early exit (kills mutants dropping inSharedPos).
            {
                DMesh3 m = new DMesh3(doomed);
                int v0 = m.VertexIndices().First();
                Vector3d p0 = m.GetVertex(v0);
                int a2 = m.AppendVertex(p0);
                int b2 = m.AppendVertex(p0 + new Vector3d(-0.5, 0.0, 0.0));
                int c2 = m.AppendVertex(p0 + new Vector3d(0.0, -0.5, 0.0));
                int d2 = m.AppendVertex(p0 + new Vector3d(-0.125, -0.125, Math.Pow(2.0, -55)));
                m.AppendTriangle(a2, b2, c2);
                m.AppendTriangle(a2, c2, d2);
                m.AppendTriangle(c2, b2, d2);
                m.AppendTriangle(b2, a2, d2);
                var (rm, rr, rc) = RunRepair(m, true, r => r.SharedPositionsTouch = true);
                var (fm, fr, fc) = RunRepair(m, false, r => r.SharedPositionsTouch = true);
                Assert.Equal(0, fr.InitialIntersections);
                AssertBitIdenticalNonDoomed(rm, rr, rc, fm, fr, fc);
            }
        }

        static long EdgeKey(int u, int v) => ((long)Math.Min(u, v) << 32) | (uint)Math.Max(u, v);

        // Builds a closed 2-ulp flat square drum (20 triangles) whose 4 top midpoints (z = 2h) and 4 bottom midpoints
        // (z = 0) sit on the 4 equator edges (z = h). With those 20 rim edges locked against flip/zip, master's
        // fix_degenerate moves all 4 top midpoints +s0 and all 4 bottom midpoints -s0, thickening the drum beyond
        // maxLength (variant 1b) so master keeps all 20 triangles cleanly; variant 1A decides doom on the exact mesh
        // before repair edits and removes both components cleanly.
        static (DMesh3 mesh, HashSet<long> locked) MakeVariant1bBoxAndDrum()
        {
            double ulp6 = ContactTransforms.NextUp(6.0) - 6.0;
            double x0 = 600.0, L = 0.012;
            double ulpx = ContactTransforms.NextUp(x0 + 1.0) - (x0 + 1.0);
            DMesh3 m = new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(6, 6, 2 * ulp6)))
            }.Generate().MakeDMesh();
            int[] e = {
                m.AppendVertex(new Vector3d(x0 - L, -L, ulpx)),
                m.AppendVertex(new Vector3d(x0 + L, -L, ulpx)),
                m.AppendVertex(new Vector3d(x0 + L,  L, ulpx)),
                m.AppendVertex(new Vector3d(x0 - L,  L, ulpx))
            };
            int[] t = new int[4];
            int[] b = new int[4];
            for (int i = 0; i < 4; ++i) {
                Vector3d p0 = m.GetVertex(e[i]), p1 = m.GetVertex(e[(i + 1) % 4]);
                Vector3d mid = 0.5 * (p0 + p1);
                t[i] = m.AppendVertex(new Vector3d(mid.x, mid.y, 2 * ulpx));
                b[i] = m.AppendVertex(new Vector3d(mid.x, mid.y, 0.0));
            }
            m.AppendTriangle(t[0], t[1], t[2]);
            m.AppendTriangle(t[0], t[2], t[3]);
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                m.AppendTriangle(e[i], e[j], t[i]);
                m.AppendTriangle(e[j], t[j], t[i]);
            }
            m.AppendTriangle(b[0], b[2], b[1]);
            m.AppendTriangle(b[0], b[3], b[2]);
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                m.AppendTriangle(e[j], e[i], b[i]);
                m.AppendTriangle(b[j], e[j], b[i]);
            }
            Assert.True(m.IsClosed());
            var locked = new HashSet<long>();
            for (int i = 0; i < 4; ++i) {
                int ei = e[i], ej = e[(i + 1) % 4];
                locked.Add(EdgeKey(ei, ej));
                locked.Add(EdgeKey(ei, t[i]));
                locked.Add(EdgeKey(ej, t[i]));
                locked.Add(EdgeKey(ei, b[i]));
                locked.Add(EdgeKey(ej, b[i]));
            }
            return (m, locked);
        }

        /// <summary>
        /// Pins both owner-approved option A semantic changes (#2478) directly against the pre-1A reference path:
        /// 1) C1 + C2: reference inflates the 2-ulp tetrahedron into non-clean ScaleDisparity (4 tris, clean=false);
        ///    1A removes both pre-edit sub-resolution components cleanly (0 tris, clean=true).
        /// 2) Variant 1b: reference thickens the 2-ulp flat drum beyond maxLength (20 tris, clean=true, sd=0);
        ///    1A removes both pre-edit sub-resolution components cleanly (0 tris, clean=true).
        /// </summary>
        [Fact]
        public void OwnerOptionA_PreEditSubResolutionC1C2AndVariant1b_PinnedAgainstReferencePath()
        {
            // 1) C1 + C2 (ScaleDisparity inflation on reference vs empty & clean on 1A)
            {
                DMesh3 input = MeshRoundingRepairEarlyDoomedTests.MakeSubResolutionBoxAndTetC1C2();
                var (refM, refR, refClean) = RunRepair(input, disableEarly: true);
                var (fastM, fastR, fastClean) = RunRepair(input, disableEarly: false);

                Assert.False(refR.EarlyRemovedAllDoomed);
                Assert.False(refClean);
                Assert.Equal(4, refM.TriangleCount);
                Assert.Equal(1, refR.ScaleDisparity);
                Assert.Equal(1, refR.RemovedComponents);
                Assert.True(refR.Moves > 0);

                Assert.True(fastR.EarlyRemovedAllDoomed);
                Assert.True(fastClean);
                Assert.Equal(0, fastM.TriangleCount);
                Assert.Equal(0, fastR.ScaleDisparity);
                Assert.Equal(2, fastR.RemovedComponents);
                Assert.Equal(16, fastR.RemovedTriangles);
                Assert.Equal(12, fastR.RemovedComponentInfos[0].Triangles);
                Assert.Equal(4, fastR.RemovedComponentInfos[1].Triangles);
                Assert.Equal(0, fastR.RemovedResolvable);
                Assert.Equal(0, fastR.PairTests);
                Assert.Equal(0, fastR.Moves);
            }

            // 2) Variant 1b (thickened beyond maxLength on reference vs empty & clean on 1A)
            {
                var (input, locked) = MakeVariant1bBoxAndDrum();
                var (refM, refR, refClean) = RunRepair(input, disableEarly: true, r => r.RuleLockedEdges = new HashSet<long>(locked));
                var (fastM, fastR, fastClean) = RunRepair(input, disableEarly: false, r => r.RuleLockedEdges = new HashSet<long>(locked));

                Assert.False(refR.EarlyRemovedAllDoomed);
                Assert.True(refClean);
                Assert.Equal(20, refM.TriangleCount);
                Assert.Equal(0, refR.ScaleDisparity);
                Assert.Equal(1, refR.RemovedComponents);
                Assert.Equal(8, refR.Moves);

                Assert.True(fastR.EarlyRemovedAllDoomed);
                Assert.True(fastClean);
                Assert.Equal(0, fastM.TriangleCount);
                Assert.Equal(0, fastR.ScaleDisparity);
                Assert.Equal(2, fastR.RemovedComponents);
                Assert.Equal(32, fastR.RemovedTriangles);
                Assert.Equal(12, fastR.RemovedComponentInfos[0].Triangles);
                Assert.Equal(20, fastR.RemovedComponentInfos[1].Triangles);
                Assert.Equal(0, fastR.RemovedResolvable);
                Assert.Equal(0, fastR.PairTests);
                Assert.Equal(0, fastR.Moves);
            }
        }

        /// <summary>
        /// Pins the ulp #147 sliver intersection (a ∩ b from ExactBooleanFuzzTests) with default SafeRounding as an
        /// owner-approved option A case (#2500 / #2478): the pre-edit rounded intersection is a single closed 4-triangle
        /// zero-volume sliver with an initial degenerate triangle. Default option A removes it cleanly (empty,
        /// RoundingClean == true, Reason == BelowResolution, Resolvable == false); with NoEarlyDoomedExitOnThisThread
        /// it reproduces master's repair artefact (Moves == 1, ScaleDisparity == 1, non-clean 4-triangle solid).
        /// </summary>
        [Fact]
        public void OwnerOptionA_ZeroVolumeSliverIntersection_PinnedAgainstReferencePath()
        {
            DMesh3 a = BooleanFuzzShapes.Tet(new Vector3d(3, 4, 0), new Vector3d(4, 4, 0), new Vector3d(0, 4, 4), new Vector3d(3, 3, 3));
            double e = 3 * MathUtil.Epsilon;
            DMesh3 b = BooleanFuzzShapes.Tet(
                new Vector3d(3.5, 4, e),
                new Vector3d(3, 1, BooleanFuzzShapes.Ulps(2, 3)),
                new Vector3d(3, 1, BooleanFuzzShapes.Ulps(4, 3)),
                new Vector3d(3, 2, BooleanFuzzShapes.Ulps(3, 3)));

            ExactMeshBoolean RunCase(bool disableEarly)
            {
                bool prev = MeshRoundingRepair.NoEarlyDoomedExitOnThisThread;
                MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = disableEarly;
                try {
                    var op = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), Ops.Intersection);
                    Assert.True(op.Compute(), op.Error);
                    return op;
                } finally {
                    MeshRoundingRepair.NoEarlyDoomedExitOnThisThread = prev;
                }
            }

            ExactMeshBoolean refOp = RunCase(disableEarly: true);
            Assert.False(refOp.Rounding.EarlyRemovedAllDoomed);
            Assert.Equal(4, refOp.Result.TriangleCount);
            Assert.False(refOp.RoundingClean);
            Assert.Equal(1, refOp.Rounding.Moves);
            Assert.Equal(1, refOp.Rounding.ScaleDisparity);
            Assert.Equal(0, refOp.Rounding.RemovedComponents);

            ExactMeshBoolean fastOp = RunCase(disableEarly: false);
            Assert.True(fastOp.Rounding.EarlyRemovedAllDoomed);
            Assert.Equal(0, fastOp.Result.TriangleCount);
            Assert.True(fastOp.RoundingClean);
            Assert.Equal(0, fastOp.Rounding.Moves);
            Assert.Equal(0, fastOp.Rounding.PairTests);
            Assert.Equal(0, fastOp.Rounding.ScaleDisparity);
            Assert.Equal(1, fastOp.Rounding.RemovedComponents);
            Assert.Equal(4, fastOp.Rounding.RemovedTriangles);
            Assert.Single(fastOp.Rounding.RemovedComponentInfos);
            Assert.Equal(Reasons.BelowResolution, fastOp.Rounding.RemovedComponentInfos[0].Reason);
            Assert.False(fastOp.Rounding.RemovedComponentInfos[0].Resolvable);
        }
    }
}
