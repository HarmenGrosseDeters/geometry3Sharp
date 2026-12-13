using System;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2642: AcceptThinRemovedThickness (0 = off, the default) accepts a strict rounding whose only blemish is removed components that their coordinates
    /// resolve, were measured before the edits (positive area) and are no thicker than it and than the bound of the rounding's drift
    /// (RemovedComponentInfo.MeasuredThickness &lt;= Rounding.MaxLength). The
    /// fixture is the audit's case of RoundingNotCleanMessageTests: a box [0,1024]^3 and a cube beside it that the repair removes as VolumeChanged.
    /// </summary>
    public class ExactMeshBooleanAcceptThinRemovedTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var m = new DMesh3();
            var x = new[] { x0, x1 }; var y = new[] { y0, y1 }; var z = new[] { z0, z1 };
            for (int i = 0; i < 8; i++) m.AppendVertex(new Vector3d(x[i & 1], y[(i >> 1) & 1], z[(i >> 2) & 1]));
            int[] f = { 0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4, 2, 6, 7, 2, 7, 3, 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5 };
            for (int i = 0; i < f.Length; i += 3) m.AppendTriangle(f[i], f[i + 1], f[i + 2]);
            return m;
        }

        static DMesh3 Big() => Box(0, 0, 0, 1024, 1024, 1024);
        static DMesh3 Cube(double edge) => Box(1100, 0, 0, 1100 + edge, edge, edge);

        static ExactMeshBoolean Run(double edge, double accept, Similarity sim = null, double maxDisp = 1e-5)
        {
            DMesh3 a = Big(), b = Cube(edge);
            if (sim != null) { a = Invariance.Transformed(a, sim); b = Invariance.Transformed(b, sim); }
            var op = new ExactMeshBoolean(a, b, Ops.Union) { StrictRounding = true, AcceptThinRemovedThickness = accept, RoundingMaxDisplacement = maxDisp };
            op.Compute();
            return op;
        }

        // the cube of edge 2^-10 has the thickness 3.3e-4; the bound of the rounding's drift is 1e-5 of the diagonal (0.0177) by default, so the
        // cube is thin by it, and with a bound of 1e-9 of the diagonal (1.8e-6) it is not
        static readonly double Thin = Math.Pow(2, -10);
        // (owner 2026-12-12: MeshMiteredOffset accepts 1e-5 of its distance in its last run; here the thickness 3.3e-4 is accepted by 1e-3 and refused by 1e-4)
        const double OkBound = 1e-3, TightBound = 1e-4;

        // the predicate that decides whether MeshMiteredOffset runs its last run (#2642): a RoundingNotClean refusal by removed solids alone that the bound would accept
        [Fact]
        public void RefusedBySlivers_ThinCube_IsTrueForABoundAbove_AndFalseBelow()
        {
            ExactMeshBoolean op = Run(Thin, 0);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, op.Status);
            Assert.True(MeshMiteredOffset.RefusedBySlivers(op, OkBound));
            Assert.False(MeshMiteredOffset.RefusedBySlivers(op, TightBound));
        }

        [Fact]
        public void RefusedBySlivers_ThickerThanTheRoundingBound_IsFalse()
        {
            ExactMeshBoolean op = Run(Thin, 0, null, 1e-9);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, op.Status);
            Assert.False(MeshMiteredOffset.RefusedBySlivers(op, 1.0));
        }

        [Fact]
        public void RefusedBySlivers_OtherDefects_AndOtherStatuses_AreFalse()
        {
            DMesh3 cube = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(3, 0, 0), 0.5e-3 * Vector3d.One) }.Generate().MakeDMesh();
            int eid = cube.EdgeIndices().First();
            Index2i ev = cube.GetEdgeV(eid);
            Vector3d p = cube.GetVertex(ev.a), q = cube.GetVertex(ev.b);
            Assert.Equal(MeshResult.Ok, cube.SplitEdge(eid, out DMesh3.EdgeSplitInfo split));
            cube.SetVertex(split.vNew, p + 1e-12 * (q - p).Normalized);
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 10 }.Generate().MakeDMesh();
            var op = new ExactMeshBoolean(sphere, cube, Ops.Union) { StrictRounding = true, RoundingMaxDisplacement = 0.01 };
            Assert.False(op.Compute());
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, op.Status);
            Assert.False(MeshMiteredOffset.RefusedBySlivers(op, 1.0));
            // a success is not a refusal
            ExactMeshBoolean ok = Run(Thin, OkBound);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, ok.Status);
            Assert.False(MeshMiteredOffset.RefusedBySlivers(ok, 1.0));
        }

        [Fact]
        public void AcceptedComponents_AreCounted()
        {
            ExactMeshBoolean op = Run(Thin, OkBound);
            Assert.Equal(1L, op.Counts["rounding_accepted_removed"]);
        }

        [Fact]
        public void Default_StillRefuses_TheThinCube()
        {
            ExactMeshBoolean op = Run(Thin, 0);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, op.Status);
            var info = op.Rounding.RemovedComponentInfos.Single(i => i.Resolvable);
            Assert.True(info.Thickness <= op.Rounding.MaxLength, info.Thickness + " vs " + op.Rounding.MaxLength);
            Assert.Equal(0, op.AcceptedRemovedVolume);
        }

        [Fact]
        public void Accepted_ThinCube_IsCleanSuccess_WithTheVolumeBound()
        {
            ExactMeshBoolean op = Run(Thin, OkBound);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, op.Status);
            Assert.True(op.RoundingClean);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            var info = op.Rounding.RemovedComponentInfos.Single(i => i.Resolvable);
            Assert.Equal(1, op.Counts["rounding_accepted_removed"]);
            Assert.True(op.AcceptedRemovedVolume > 0);
            // the bound on the volume lost: the thickness bound times half the area of what was removed
            Assert.True(op.AcceptedRemovedVolume <= OkBound * info.Area / 2 * (1 + 1e-12));
            // the result is the box alone
            Assert.Equal(12, op.Result.TriangleCount);
        }

        [Fact]
        public void Accepted_ThickCube_StillRefuses()
        {
            ExactMeshBoolean op = Run(Thin, TightBound);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, op.Status);
            var info = op.Rounding.RemovedComponentInfos.Single(i => i.Resolvable);
            Assert.True(info.Thickness > TightBound && info.Thickness <= op.Rounding.MaxLength);   // (refused by the given bound, not by MaxLength)
            Assert.False(op.RoundingClean);
            // (the text lists the removed solids that count, for the diagnosis of a refusal; only where the acceptance is on)
            Assert.Contains("; removed solids that count: (VolumeChanged, measured, ", op.Error);
            Assert.DoesNotContain("removed solids that count", Run(Thin, 0).Error);
        }

        [Fact]
        public void ACancelledRunOfAReusedInstance_LeavesNothingAccepted()
        {
            var op = new ExactMeshBoolean(Big(), Cube(Thin), Ops.Union) { StrictRounding = true, AcceptThinRemovedThickness = OkBound };
            Assert.True(op.Compute());
            Assert.True(op.AcceptedRemovedVolume > 0 && op.RoundingClean);
            var cts = new System.Threading.CancellationTokenSource();
            cts.Cancel();
            op.Cancellation = cts.Token;
            Assert.False(op.Compute());
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, op.Status);
            Assert.Equal(0, op.AcceptedRemovedVolume);
            Assert.False(op.RoundingClean);
        }

        [Fact]
        public void WithoutStrictRounding_NothingIsAccepted()
        {
            var op = new ExactMeshBoolean(Big(), Cube(Thin), Ops.Union) { StrictRounding = false, AcceptThinRemovedThickness = OkBound };
            Assert.True(op.Compute());
            Assert.Equal(0, op.AcceptedRemovedVolume);
            Assert.False(op.RoundingClean);
        }

        [Fact]
        public void Accepted_ButThickerThanTheRoundingBound_StillRefuses()
        {
            // the given thickness (1.0) would take it; MaxLength of a rounding with 1e-9 of the diagonal (1.8e-6) does not
            ExactMeshBoolean op = Run(Thin, 1.0, null, 1e-9);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, op.Status);
            Assert.True(op.Rounding.RemovedComponentInfos.Single(i => i.Resolvable).Thickness > op.Rounding.MaxLength);
        }

        [Fact]
        public void OtherDefects_StillRefuse_EvenWithAThinCubeRemoved()
        {
            // a sphere and a needle cube: ScaleDisparity blocks, not a removed component (RoundingNotCleanMessageTests)
            DMesh3 cube = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(3, 0, 0), 0.5e-3 * Vector3d.One) }.Generate().MakeDMesh();
            int eid = cube.EdgeIndices().First();
            Index2i ev = cube.GetEdgeV(eid);
            Vector3d p = cube.GetVertex(ev.a), q = cube.GetVertex(ev.b);
            Assert.Equal(MeshResult.Ok, cube.SplitEdge(eid, out DMesh3.EdgeSplitInfo split));
            cube.SetVertex(split.vNew, p + 1e-12 * (q - p).Normalized);
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 10 }.Generate().MakeDMesh();
            var op = new ExactMeshBoolean(sphere, cube, Ops.Union) { StrictRounding = true, RoundingMaxDisplacement = 0.01, AcceptThinRemovedThickness = OkBound };
            Assert.False(op.Compute());
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, op.Status);
        }

        static MeshRoundingRepair.RemovedComponentInfo Info(bool resolvable, double thickness, double volume) => new MeshRoundingRepair.RemovedComponentInfo {
            Triangles = 4, Reason = MeshRoundingRepair.RemovalReasons.VolumeChanged, Thickness = thickness, Volume = volume, Resolvable = resolvable,
            MeasuredArea = 1, MeasuredVolume = volume, MeasuredThickness = thickness, MeasuredBefore = true };

        /// <summary>
        /// the rule alone: accepted only where a removed component that is resolvable is the only blocker and each is within MaxLength; each other term
        /// of the guard alone, set, refuses; a component that is not resolvable is not judged; the volumes are summed
        /// </summary>
        [Fact]
        public void OnlyThinRemovedBlocks_Rule()
        {
            Func<MeshRoundingRepair> make = () => {
                var r = new MeshRoundingRepair(new DMesh3()) { RemovedResolvable = 2 };
                r.RemovedComponentInfos.Add(Info(true, 0, -2e-12));
                r.RemovedComponentInfos.Add(Info(false, 1.0, 5.0));
                r.RemovedComponentInfos.Add(Info(true, 0, 3e-12));
                return r;
            };
            MeshRoundingRepair ok = make();
            Assert.True(ok.OnlyThinRemovedBlocks(1e-3, out double v));
            Assert.True(Math.Abs(v - 5e-12) < 1e-24);
            var blockers = new System.Collections.Generic.List<Action<MeshRoundingRepair>> {
                r => r.RemainingIntersections = 1, r => r.RemainingDegenerate = 1, r => r.RemainingFalseContacts = 1, r => r.ScaleDisparity = 1,
                r => r.ScaleNotFinite = true, r => r.OutsideRange = true, r => r.RemovedResolvable = 0 };
            for (int k = 0; k < blockers.Count; k++) {
                MeshRoundingRepair r = make();
                blockers[k](r);
                Assert.False(r.OnlyThinRemovedBlocks(1e-3, out _), "blocker " + k);
            }
            // a thickness of exactly the bound is accepted; no area (or NaN), or a component not measured before the edits, is not
            foreach (Action<MeshRoundingRepair.RemovedComponentInfo> bad in new Action<MeshRoundingRepair.RemovedComponentInfo>[] {
                i => i.MeasuredArea = 0, i => i.MeasuredArea = double.NaN, i => i.MeasuredThickness = double.NaN, i => i.MeasuredBefore = false }) {
                MeshRoundingRepair r = make();
                bad(r.RemovedComponentInfos[2]);
                Assert.False(r.OnlyThinRemovedBlocks(1e-3, out _));
            }
            Assert.True(make().OnlyThinRemovedBlocks(0, out _));    // (thickness 0 and a bound of 0: within it)
            // one resolvable component thicker than the bound (MaxLength of a repair that has not run is 0)
            MeshRoundingRepair thick = make();
            thick.RemovedComponentInfos.Add(Info(true, 1e-9, 1e-12));
            Assert.False(thick.OnlyThinRemovedBlocks(1e-3, out _));
        }

        [Fact]
        public void EveryFrame_AcceptsTheSame_AndPowersOfTwoGiveTheSameResultBitForBit()
        {
            ExactMeshBoolean op0 = Run(Thin, OkBound);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, op0.Status);
            int exact = 0;
            foreach (Similarity sim in Similarity.All()) {
                ExactMeshBoolean op = Run(Thin, OkBound * sim.Scale, sim);
                Assert.True(op.Status == ExactMeshBoolean.BooleanStatus.Success, sim.Name + ": " + op.Error);
                Assert.True(op.RoundingClean, sim.Name);
                Assert.Equal(op0.Result.TriangleCount, op.Result.TriangleCount);
                if (sim.IsExact) {
                    exact++;
                    Assert.Equal(sim.Scale * op0.AcceptedRemovedVolume * sim.Scale * sim.Scale, op.AcceptedRemovedVolume);
                    Assert.Equal("", Invariance.Difference(op0.Result, Invariance.MappedBack(op.Result, sim)));
                }
            }
            Assert.True(exact >= 3);
        }

        [Fact]
        public void ReusedInstance_GivesTheSame_AndOffAgainRefuses()
        {
            DMesh3 a = Big(), b = Cube(Thin);
            var op = new ExactMeshBoolean(a, b, Ops.Union) { StrictRounding = true, AcceptThinRemovedThickness = OkBound };
            Assert.True(op.Compute());
            double v = op.AcceptedRemovedVolume;
            Assert.True(op.Compute());
            Assert.Equal(v, op.AcceptedRemovedVolume);
            op.AcceptThinRemovedThickness = 0;
            Assert.False(op.Compute());
            Assert.Equal(0, op.AcceptedRemovedVolume);
            Assert.False(op.RoundingClean);
        }
    }
}
