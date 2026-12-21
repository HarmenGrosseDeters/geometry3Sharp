using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2889: degenerate-triangle flips in MeshPostRepairCleanup (try_flip with bOldDegenerate = true) must obey
    /// both MaxCollapseDisplacement (new diagonal midpoint within MaxCollapseDisplacement * diag of the old pair)
    /// and the #2001 per-component volume budget (sum of |dV| at or below L A / 2, shared with interior needle
    /// collapses). Without these guards, curved needle strips whose short-edge collapse was already refused by
    /// MaxCollapseDisplacement chained flips across passes and spanned chords far from the input surface.
    /// Uses only public/base-library members so New tests on base builds and fails on base.
    /// </summary>
    public class MeshPostRepairCleanupFlipGuardTests
    {
        // Closed faceted cylinder along z with alternating axial stagger so even vertical edges are the longest
        // edges of adjacent curved needle strips (aspect > 1000, short edge > MaxCollapseDisplacement * diag).
        static DMesh3 CurvedStripCylinder(double radius, double length, int nSeg, double stagger)
        {
            var m = new DMesh3();
            int[] bot = new int[nSeg];
            int[] top = new int[nSeg];
            for (int i = 0; i < nSeg; ++i) {
                double theta = 2.0 * Math.PI * i / nSeg;
                double x = radius * Math.Cos(theta);
                double y = radius * Math.Sin(theta);
                double z0 = (i % 2 == 0) ? 0.0 : stagger;
                double z1 = (i % 2 == 0) ? length : length - stagger;
                bot[i] = m.AppendVertex(new Vector3d(x, y, z0));
                top[i] = m.AppendVertex(new Vector3d(x, y, z1));
            }
            for (int i = 0; i < nSeg; ++i) {
                int j = (i + 1) % nSeg;
                // Diagonal (bot[j], top[i]) ensures both triangles touching even vertical edge (bot[k], top[k])
                // have that vertical edge as their longest edge:
                //   quad k-1 (odd):  (bot[k], top[k], top[k-1])
                //   quad k   (even): (bot[k], bot[k+1], top[k])
                m.AppendTriangle(bot[i], bot[j], top[i]);
                m.AppendTriangle(bot[j], top[j], top[i]);
            }
            int cBot = m.AppendVertex(new Vector3d(0, 0, 0));
            int cTop = m.AppendVertex(new Vector3d(0, 0, length));
            for (int i = 0; i < nSeg; ++i) {
                int j = (i + 1) % nSeg;
                m.AppendTriangle(cBot, bot[j], bot[i]);
                m.AppendTriangle(cTop, top[i], top[j]);
            }
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation(false);
            return m;
        }

        // Exact dyadic [0, 8]^3 closed box with a narrow cap strip along the 90-degree crease edge (8, 8, 0)-(8, 8, 8)
        // on both meeting faces (width w = 1/128, apex at z = 4):
        //   - aspect ratio = 8 / (1/128) = 1024 > MaxAspectRatio (1000), cap (short edge ~4 >= 0.1 * 8) -> goes directly to try_flip
        //   - single flip across the 90-degree crease has 6 |dV| = 1/2048 (~3 % of the box's volume budget 0.016),
        //     so the volume guard alone would allow it, while midDist / diag = 2.82e-4 > 1e-4 refuses it.
        static DMesh3 BoxWithCreaseCap(out int creaseA, out int creaseB, out int oppX, out int oppY)
        {
            const double S = 8.0;
            const double w = 1.0 / 128.0;
            var m = new DMesh3();

            // 8 box corners
            int v000 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v100 = m.AppendVertex(new Vector3d(S, 0, 0));
            int v110 = m.AppendVertex(new Vector3d(S, S, 0));
            int v010 = m.AppendVertex(new Vector3d(0, S, 0));
            int v001 = m.AppendVertex(new Vector3d(0, 0, S));
            int v101 = m.AppendVertex(new Vector3d(S, 0, S));
            int v111 = m.AppendVertex(new Vector3d(S, S, S));
            int v011 = m.AppendVertex(new Vector3d(0, S, S));
            creaseA = v110;
            creaseB = v111;

            // Cap apices near the midpoint of crease (S, S, 0)-(S, S, S) on x=S and y=S faces
            int xMid = m.AppendVertex(new Vector3d(S, S - w, S * 0.5));
            int yMid = m.AppendVertex(new Vector3d(S - w, S, S * 0.5));
            oppX = xMid;
            oppY = yMid;

            // -x face (x = 0)
            m.AppendTriangle(v000, v011, v010);
            m.AppendTriangle(v000, v001, v011);
            // -y face (y = 0)
            m.AppendTriangle(v000, v100, v101);
            m.AppendTriangle(v000, v101, v001);
            // -z face (z = 0)
            m.AppendTriangle(v000, v010, v110);
            m.AppendTriangle(v000, v110, v100);
            // +z face (z = S)
            m.AppendTriangle(v001, v101, v111);
            m.AppendTriangle(v001, v111, v011);

            // +x face (x = S) poked at xMid: cap (v110, v111, xMid) touches the 90-degree crease
            m.AppendTriangle(v100, v110, xMid);
            m.AppendTriangle(v110, v111, xMid);
            m.AppendTriangle(v111, v101, xMid);
            m.AppendTriangle(v101, v100, xMid);

            // +y face (y = S) poked at yMid: cap (v110, yMid, v111) touches the 90-degree crease
            m.AppendTriangle(v010, yMid, v110);
            m.AppendTriangle(v110, yMid, v111);
            m.AppendTriangle(v111, yMid, v011);
            m.AppendTriangle(v011, yMid, v010);

            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation(false);
            return m;
        }

        static double MaxCentroidDistanceNormalized(DMesh3 result, DMesh3 reference)
        {
            double diag = MeshRepairMetrics.TriangleBounds(reference).DiagonalLength;
            var tree = new DMeshAABBTree3(reference, true);
            double maxDist = 0;
            foreach (int tid in result.TriangleIndices()) {
                Vector3d c = result.GetTriCentroid(tid);
                tree.FindNearestTriangle(c, out double d2);
                double d = Math.Sqrt(Math.Max(0, d2));
                if (d > maxDist)
                    maxDist = d;
            }
            return maxDist / diag;
        }

        [Fact]
        public void CurvedStripCylinder_CleanupAndRepair_KeepSurfaceAndVolumeBudget()
        {
            // Mirrors Thingi10K 36371 / 36088 / 112530: curved axial needle strips whose short-edge collapse is
            // refused by MaxCollapseDisplacement. On master, try_flip chains across passes, creating far triangles
            // (> 1e-3 * diag) and losing far more than the #2001 volume budget. Also kills mutants that remove
            // VolumeGuardRefuses or componentSpent accumulation on degenerate flips.
            DMesh3 input = CurvedStripCylinder(0.016, 1.0, 128, 0.002);
            Assert.True(input.IsClosed());
            Assert.True(input.CheckValidity(false, FailMode.ReturnOnly));

            double origVol = Invariance.Volume(input);
            double origArea = Invariance.Area(input);
            double diag = MeshRepairMetrics.TriangleBounds(input).DiagonalLength;
            double volBudget = 0.5 * Math.Sqrt(1e-12) * diag * origArea;

            // Direct cleanup check
            DMesh3 cleaned = new DMesh3(input);
            var cleanup = new MeshPostRepairCleanup(cleaned);
            cleanup.Apply();

            Assert.True(cleanup.FixedDegenerate > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(cleaned));
            Assert.True(cleaned.IsClosed());
            Assert.True(cleaned.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(cleaned));
            double maxCentDist = MaxCentroidDistanceNormalized(cleaned, input);
            Assert.True(maxCentDist < 1e-4, $"cleanup centroid drift {maxCentDist:E3} exceeded 1e-4 * diag");
            double volLoss = Math.Abs(origVol - Invariance.Volume(cleaned));
            Assert.True(volLoss <= 1.05 * volBudget,
                $"cleanup volume loss {volLoss:E3} exceeded #2001 budget {volBudget:E3}");

            // End-to-end MeshRobustRepair check: invert orientation so Stage 0 PassThrough cannot short-circuit
            // and Stage 2 MeshAutoRepair / MeshPostRepairCleanup genuinely executes.
            DMesh3 inverted = new DMesh3(input);
            inverted.ReverseOrientation(false);
            var repair = new MeshRobustRepair(inverted);
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.NotEqual(MeshRobustRepair.ResultPaths.PassThrough, repair.ResultPath);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            Assert.True(repair.Mesh.IsClosed());
            Assert.True(Invariance.AllFinite(repair.Mesh));
            double repairDist = MaxCentroidDistanceNormalized(repair.Mesh, input);
            Assert.True(repairDist < 1e-4, $"repair centroid drift {repairDist:E3} exceeded 1e-4 * diag");
            double repairVolLoss = Math.Abs(origVol - Invariance.Volume(repair.Mesh));
            Assert.True(repairVolLoss <= 1.05 * volBudget,
                $"repair volume loss {repairVolLoss:E3} exceeded #2001 budget {volBudget:E3}");
        }

        [Fact]
        public void MultiComponent_CurvedStripCylinder_UsesOwnComponentBudget()
        {
            // Component 0 is a large clean box (area 600); component 1 is the curved strip cylinder (area ~0.1).
            // With ReferenceDiagonal = 1.0, component 1 must be budgeted against its own area, not component 0's
            // (kills mutant that hardcodes flipComp = 0 instead of componentOfTriangle[et.a]).
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(15, 15, 15), new Vector3d(5, 5, 5)) }.Generate().MakeDMesh();
            DMesh3 cyl = CurvedStripCylinder(0.016, 1.0, 128, 0.002);
            double boxVol = Invariance.Volume(box);
            double cylVol = Invariance.Volume(cyl);
            double cylArea = Invariance.Area(cyl);
            double cylBudget = 0.5 * Math.Sqrt(1e-12) * 1.0 * cylArea;

            DMesh3 combined = new DMesh3(box);
            MeshEditor.Append(combined, cyl);
            var cleanup = new MeshPostRepairCleanup(combined) { ReferenceDiagonal = 1.0 };
            cleanup.Apply();

            Assert.True(combined.IsClosed());
            Assert.True(combined.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(combined));
            double volLoss = Math.Abs((boxVol + cylVol) - Invariance.Volume(combined));
            Assert.True(volLoss <= 1.05 * cylBudget,
                $"multi-component volume loss {volLoss:E3} exceeded cylinder's own budget {cylBudget:E3}");
        }

        [Fact]
        public void SharedComponentBudget_FlipSpendRestrictsSubsequentCollapses()
        {
            // Inject two tiny outward needle bumps on CurvedStripCylinder (each collapse alone uses ~40 % of the
            // component's #2001 volume budget L A / 2, so both would collapse if flips used a separate budget).
            // Because earlier degenerate flips charge the shared componentSpent, the subsequent bump collapses are
            // refused by the volume guard and total volume loss stays within L A / 2 (kills a mutant that gives
            // degenerate flips a separate budget from collapses).
            DMesh3 cyl = CurvedStripCylinder(0.016, 1.0, 128, 0.002);
            int origVerts = cyl.VertexCount;
            // Split two opposite even vertical edges (bot[k], top[k]) near bot[k] at t = 5e-5 and push radially
            // outward by 4e-5 (edge length 6.4e-5 <= 1e-4 * diag, so try_collapse reaches the volume guard).
            foreach (int k in new[] { 0, 64 }) {
                int vBot = 2 * k;
                int vTop = 2 * k + 1;
                int eid = cyl.FindEdge(vBot, vTop);
                Assert.NotEqual(DMesh3.InvalidID, eid);
                Vector3d pBot = cyl.GetVertex(vBot), pTop = cyl.GetVertex(vTop);
                Assert.Equal(MeshResult.Ok, cyl.SplitEdge(eid, out DMesh3.EdgeSplitInfo split));
                Vector3d radial = new Vector3d(pBot.x, pBot.y, 0).Normalized;
                cyl.SetVertex(split.vNew, Vector3d.Lerp(pBot, pTop, 5e-5) + 4e-5 * radial);
            }
            Assert.Equal(origVerts + 2, cyl.VertexCount);

            double beforeVol = Invariance.Volume(cyl);
            double beforeArea = Invariance.Area(cyl);
            double diag = MeshRepairMetrics.TriangleBounds(cyl).DiagonalLength;
            double volBudget = 0.5 * Math.Sqrt(1e-12) * diag * beforeArea;

            var cleanup = new MeshPostRepairCleanup(cyl);
            cleanup.Apply();

            Assert.True(cleanup.FixedDegenerate > 0);
            Assert.True(cleanup.RefusedVolumeCollapses > 0, "flip spend should exhaust shared budget before bump collapses");
            Assert.True(cyl.IsClosed());
            Assert.True(cyl.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(cyl));
            double totalVolLoss = Math.Abs(beforeVol - Invariance.Volume(cyl));
            Assert.True(totalVolLoss <= 1.05 * volBudget,
                $"combined collapse+flip volume loss {totalVolLoss:E3} exceeded shared #2001 budget {volBudget:E3}");
        }

        [Fact]
        public void BoxWithCreaseCap_MidpointGuardRefusesFlip_AndZeroBoundOrLargerRefDiagAllowsIt()
        {
            // Dyadic [0, 8]^3 box with a narrow cap along a 90-degree crease. The flip uses only ~3 % of
            // the box's volume budget, so this test kills a mutant that removes the MaxCollapseDisplacement midpoint
            // guard while keeping the volume guard. Setting MaxCollapseDisplacement = 0 or a large ReferenceDiagonal
            // allows the flip (killing mutants that ignore <= 0 or ignore ReferenceDiagonal).
            DMesh3 input = BoxWithCreaseCap(out int creaseA, out int creaseB, out int oppX, out int oppY);
            Assert.True(input.IsClosed());
            Assert.True(input.CheckValidity(false, FailMode.ReturnOnly));
            double origVol = Invariance.Volume(input);

            // Default bound (1e-4 * 13.86 = 1.39e-3 < midDist 3.91e-3): crease flip is refused bit-for-bit.
            DMesh3 guarded = new DMesh3(input);
            var cGuarded = new MeshPostRepairCleanup(guarded);
            cGuarded.Apply();
            Assert.True(guarded.IsClosed());
            Assert.True(guarded.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(guarded));
            Assert.NotEqual(DMesh3.InvalidID, guarded.FindEdge(creaseA, creaseB));
            Assert.Equal(0, cGuarded.FixedDegenerate);
            Assert.Equal(origVol, Invariance.Volume(guarded), 12);
            Assert.Equal("", Invariance.GeometricDifference(input, guarded));

            // Bound disabled (MaxCollapseDisplacement = 0): the crease flip runs (volume change is within budget),
            // preserving vertex count and creating the flipped edge oppX-oppY.
            DMesh3 unguarded = new DMesh3(input);
            var cUnguarded = new MeshPostRepairCleanup(unguarded) { MaxCollapseDisplacement = 0 };
            cUnguarded.Apply();
            Assert.Equal(input.VertexCount, unguarded.VertexCount);
            Assert.Equal(DMesh3.InvalidID, unguarded.FindEdge(creaseA, creaseB));
            Assert.NotEqual(DMesh3.InvalidID, unguarded.FindEdge(oppX, oppY));
            Assert.True(Math.Abs(origVol - Invariance.Volume(unguarded)) > 1e-5);

            // Explicit ReferenceDiagonal = 100 (1e-4 * 100 = 0.01 > midDist 3.91e-3): the crease flip runs
            // (kills mutant that uses TriangleBounds instead of refDiag).
            DMesh3 wideRef = new DMesh3(input);
            var cWideRef = new MeshPostRepairCleanup(wideRef) { ReferenceDiagonal = 100.0 };
            cWideRef.Apply();
            Assert.Equal(input.VertexCount, wideRef.VertexCount);
            Assert.Equal(DMesh3.InvalidID, wideRef.FindEdge(creaseA, creaseB));
            Assert.NotEqual(DMesh3.InvalidID, wideRef.FindEdge(oppX, oppY));
        }

        [Fact]
        public void FlatCapOnBoxFace_StillFlipsCleanly_BothSidesOfSharedEdge()
        {
            // A coplanar cap triangle on a flat box face has sixFlipDeltaV = 0 and midDist = 0, so both guards
            // must let it flip cleanly. Poking BOTH triangles sharing the top-face interior diagonal (one per copy)
            // exercises both t0 (et.a) and t1 (et.b) roles in Math.Min(d0, d1), killing Math.Max and single-triangle
            // mutants.
            DMesh3 baseBox = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            int[] topTris = baseBox.TriangleIndices().Where(t => baseBox.GetTriNormal(t).z > 0.9).ToArray();
            Assert.Equal(2, topTris.Length);
            int sharedDiag = baseBox.GetTriEdges(topTris[0]).array.First(e => baseBox.GetTriEdges(topTris[1]).array.Contains(e));
            Index2i diagV = baseBox.GetEdgeV(sharedDiag);

            foreach (int pokeTri in topTris) {
                DMesh3 box = new DMesh3(baseBox);
                double origVol = Invariance.Volume(box);
                Index3i tv = box.GetTriangle(pokeTri);
                // Place poke vertex 1e-13 inside the triangle next to the midpoint of sharedDiag so sharedDiag is
                // the cap's longest edge and its opposing triangle is the other top triangle.
                Vector3d bary = new Vector3d(
                    (tv.a == diagV.a || tv.a == diagV.b) ? 0.5 - 0.5e-13 : 1e-13,
                    (tv.b == diagV.a || tv.b == diagV.b) ? 0.5 - 0.5e-13 : 1e-13,
                    (tv.c == diagV.a || tv.c == diagV.b) ? 0.5 - 0.5e-13 : 1e-13);
                Assert.Equal(MeshResult.Ok, box.PokeTriangle(pokeTri, bary, out _));
                double diag = MeshRepairMetrics.TriangleBounds(box).DiagonalLength;
                Assert.True(box.TriangleIndices().Any(t => box.GetTriArea(t) < 1e-12 * diag * diag));

                var cleanup = new MeshPostRepairCleanup(box);
                cleanup.Apply();

                Assert.True(cleanup.FixedDegenerate > 0);
                Assert.False(box.TriangleIndices().Any(t => box.GetTriArea(t) < 1e-12 * diag * diag));
                Assert.Equal(origVol, Invariance.Volume(box), 12);
                ResultChecks.AssertClean(box);
            }
        }

        [Fact]
        public void FoldFlip_IsNotBlockedByDegenerateFlipGuard()
        {
            // fix_folds calls try_flip(eid, bOldDegenerate: false). A real fold (> 175 deg) whose flip reduces
            // folds and has midDist >> 1e-4 * diag must still be flipped (kills mutants that apply the guard
            // unconditionally to non-degenerate fold flips).
            var m = new DMesh3();
            int c0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int c1 = m.AppendVertex(new Vector3d(2, 0, 0));
            int c2 = m.AppendVertex(new Vector3d(2, 2, 0));
            int c3 = m.AppendVertex(new Vector3d(0, 2, 0));
            int u0 = m.AppendVertex(new Vector3d(0, 0, 1));
            int u1 = m.AppendVertex(new Vector3d(2, 0, 1));
            int u2 = m.AppendVertex(new Vector3d(2, 2, 1));
            int u3 = m.AppendVertex(new Vector3d(0, 2, 1));
            int va = m.AppendVertex(new Vector3d(1.0, 0.5, 1.0));
            int vb = m.AppendVertex(new Vector3d(1.0, 1.5, 1.001));
            int vc = m.AppendVertex(new Vector3d(0.4, 1.0, 1.0));
            int vd = m.AppendVertex(new Vector3d(0.85, 1.0, 1.002));
            // Bottom & sides
            m.AppendTriangle(c0, c2, c1); m.AppendTriangle(c0, c3, c2);
            m.AppendTriangle(c0, c1, u1); m.AppendTriangle(c0, u1, u0);
            m.AppendTriangle(c1, c2, u2); m.AppendTriangle(c1, u2, u1);
            m.AppendTriangle(c2, c3, u3); m.AppendTriangle(c2, u3, u2);
            m.AppendTriangle(c3, c0, u0); m.AppendTriangle(c3, u0, u3);
            // Outer top ring around reflex quad (va, vd, vb, vc)
            m.AppendTriangle(u0, u1, va);
            m.AppendTriangle(u1, u2, vd);
            m.AppendTriangle(u1, vd, va);
            m.AppendTriangle(u2, vb, vd);
            m.AppendTriangle(u2, u3, vb);
            m.AppendTriangle(u3, vc, vb);
            m.AppendTriangle(u3, u0, vc);
            m.AppendTriangle(u0, va, vc);
            // Inner quad split by the folded diagonal (va, vb): (vb, va, vd) folds > 175 deg over (va, vb, vc)
            // and mid(vc, vd) lies > 5e-4 * diag from the old triangle pair.
            m.AppendTriangle(va, vb, vc);
            m.AppendTriangle(vb, va, vd);

            Assert.True(m.IsClosed());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            int eid = m.FindEdge(va, vb);
            Assert.NotEqual(DMesh3.InvalidID, eid);
            Index2i et = m.GetEdgeT(eid);
            Assert.True(m.GetTriNormal(et.a).Dot(m.GetTriNormal(et.b)) < Math.Cos(175.0 * MathUtil.Deg2Rad));

            var cleanup = new MeshPostRepairCleanup(m);
            cleanup.Apply();

            Assert.True(cleanup.FixedFolds > 0, "expected fold edge to be flipped");
            Assert.Equal(DMesh3.InvalidID, m.FindEdge(va, vb));
            Assert.NotEqual(DMesh3.InvalidID, m.FindEdge(vc, vd));
            Assert.True(m.IsClosed());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(m));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void BoxWithCreaseCap_InvariantOverSimilarityAll(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 input = BoxWithCreaseCap(out int creaseA, out int creaseB, out _, out _);
            DMesh3 transformedInput = Invariance.Transformed(input, s);
            DMesh3 roundTripped = Invariance.MappedBack(transformedInput, s);
            double roundTrippedVol = Invariance.Volume(roundTripped);

            DMesh3 m = new DMesh3(transformedInput);
            var cleanup = new MeshPostRepairCleanup(m);
            cleanup.Apply();

            Assert.True(m.IsClosed());
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(m));
            Assert.NotEqual(DMesh3.InvalidID, m.FindEdge(creaseA, creaseB));
            Assert.Equal(0, cleanup.FixedDegenerate);
            DMesh3 back = Invariance.MappedBack(m, s);
            Assert.True(Math.Abs(Invariance.Volume(back) - roundTrippedVol) < 1e-10 * roundTrippedVol,
                $"{s.Name}: volume {Invariance.Volume(back)} vs {roundTrippedVol}");
            Assert.True(MaxCentroidDistanceNormalized(back, roundTripped) < 1e-8, $"{s.Name}: surface drift");
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void CurvedStripCylinder_InvariantOverSimilarityAll(string name)
        {
            // Exercises the active volume-budgeted flip path across all Similarity.All() frames (UTM, mm, km, rotated, 2^k).
            Similarity s = Similarity.ByName(name);
            DMesh3 input = CurvedStripCylinder(0.016, 1.0, 128, 0.002);
            DMesh3 transformedInput = Invariance.Transformed(input, s);
            DMesh3 roundTripped = Invariance.MappedBack(transformedInput, s);
            double roundTrippedVol = Invariance.Volume(roundTripped);
            double roundTrippedArea = Invariance.Area(roundTripped);
            double diag = MeshRepairMetrics.TriangleBounds(roundTripped).DiagonalLength;
            double volBudget = 0.5 * Math.Sqrt(1e-12) * diag * roundTrippedArea;

            DMesh3 m = new DMesh3(transformedInput);
            var cleanup = new MeshPostRepairCleanup(m);
            cleanup.Apply();

            Assert.True(cleanup.FixedDegenerate > 0, $"{s.Name}: expected active budget-bounded flips");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.True(m.IsClosed());
            Assert.True(Invariance.AllFinite(m));
            DMesh3 back = Invariance.MappedBack(m, s);
            double maxCentDist = MaxCentroidDistanceNormalized(back, roundTripped);
            Assert.True(maxCentDist < 1e-4, $"{s.Name}: centroid drift {maxCentDist:E3}");
            double volLoss = Math.Abs(roundTrippedVol - Invariance.Volume(back));
            Assert.True(volLoss <= 1.1 * volBudget, $"{s.Name}: volume loss {volLoss:E3} > budget {volBudget:E3}");
        }

        [Fact]
        public void FlipGuards_2kScaling_IsBitIdentical_AndDeterministic()
        {
            // Both the curved strip cylinder (volume-guarded) and the box crease cap (midpoint-guarded) must be
            // bit-identical under 2^k scaling and across repeated runs.
            foreach (DMesh3 proto in new[] { CurvedStripCylinder(0.016, 1.0, 128, 0.002), BoxWithCreaseCap(out _, out _, out _, out _) }) {
                DMesh3 r0 = new DMesh3(proto);
                new MeshPostRepairCleanup(r0).Apply();
                DMesh3 r1 = new DMesh3(proto);
                new MeshPostRepairCleanup(r1).Apply();
                Assert.Equal("", Invariance.GeometricDifference(r0, r1));

                foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                    DMesh3 scaled = Invariance.Transformed(proto, s);
                    new MeshPostRepairCleanup(scaled).Apply();
                    Assert.Equal("", Invariance.GeometricDifference(r0, Invariance.MappedBack(scaled, s)));
                }
            }
        }

        [Fact]
        public void Reuse_OneInstanceAfterFlipBudgetSpent_MatchesFreshInstance()
        {
            // Run once on a curved strip cylinder (which spends componentSpent via degenerate flips), then reuse
            // the same instance on a fresh copy and on a box-crease mesh: both must match fresh instances bit-for-bit.
            DMesh3 cyl1 = CurvedStripCylinder(0.016, 1.0, 128, 0.002);
            var c = new MeshPostRepairCleanup(cyl1);
            c.Apply();

            DMesh3 cyl2 = CurvedStripCylinder(0.016, 1.0, 128, 0.002);
            c.Mesh = cyl2;
            c.Apply();
            DMesh3 cylFresh = CurvedStripCylinder(0.016, 1.0, 128, 0.002);
            new MeshPostRepairCleanup(cylFresh).Apply();
            Assert.Equal("", Invariance.GeometricDifference(cylFresh, cyl2));

            DMesh3 box = BoxWithCreaseCap(out _, out _, out _, out _);
            c.Mesh = box;
            c.Apply();
            DMesh3 boxFresh = BoxWithCreaseCap(out _, out _, out _, out _);
            new MeshPostRepairCleanup(boxFresh).Apply();
            Assert.Equal("", Invariance.GeometricDifference(boxFresh, box));
        }
    }
}
