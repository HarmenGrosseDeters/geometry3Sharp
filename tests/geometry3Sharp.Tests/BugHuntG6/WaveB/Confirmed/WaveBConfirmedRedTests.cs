using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using static geometry3Sharp.Tests.BugHuntG6.WaveB.WaveBIndependentChecker;

namespace geometry3Sharp.Tests.BugHuntG6.WaveB.Confirmed
{
    /// <summary>
    /// Confirmed RED tests for Wave B (early stop on cancellation, public limits, and instance reuse
    /// across booleans, repair, offset, remesher, reducer, hole filling, tets, geodesics,
    /// convex decomposition, and alpha wrap).
    /// Every test asserts the documented / expected contract and FAILS (RED) on current origin/master.
    /// Ordered from most likely on everyday user inputs to least likely.
    /// </summary>
    [Trait("Category", "BugHuntG6_WaveB_ConfirmedRed")]
    public class WaveBConfirmedRedTests
    {
        /// <summary>
        /// F01: SmoothedHoleFill and MinimalHoleFill retain stale FillTriangles / FillVertices from run 1
        /// when a second Apply() on the same instance fails early (closed mesh / already-filled loop),
        /// diverging from a fresh instance (which leaves FillTriangles/FillVertices null).
        /// </summary>
        [Fact]
        public void F01_HoleFillers_ReuseAfterSuccess_RetainsStaleFillOutputsOnEarlyFailure()
        {
            // SmoothedHoleFill: textbook `while (f.Apply())` loop fails on the final call when mesh closes
            var m1 = MakeBoxWithHole(2.0, 3);
            var shf = new SmoothedHoleFill(m1);
            Assert.True(shf.Apply());
            Assert.NotNull(shf.FillTriangles);
            Assert.NotEmpty(shf.FillTriangles);

            bool secondOk = shf.Apply(); // mesh is now closed -> early return false at SmoothedHoleFill.cs:218
            Assert.False(secondOk);

            var shfFresh = new SmoothedHoleFill(m1);
            Assert.False(shfFresh.Apply());

            string errShf = CompareReuseVsFresh(
                new RunSignature { Ok = secondOk, ExtraHash = (ulong)(shf.FillTriangles?.Length ?? -1) },
                new RunSignature { Ok = false, ExtraHash = (ulong)(shfFresh.FillTriangles?.Length ?? -1) });
            Assert.True(string.IsNullOrEmpty(errShf),
                $"SmoothedHoleFill reuse diverged from fresh instance: {errShf} (reused FillTriangles={shf.FillTriangles?.Length}, fresh={shfFresh.FillTriangles?.Length})");

            // MinimalHoleFill: reusing on an already-filled loop fails early at MinimalHoleFill.cs:94-97
            var m2 = MakeBoxWithHole(2.0, 3);
            var loop2 = new MeshBoundaryLoops(m2)[0];
            var mhf = new MinimalHoleFill(m2, loop2);
            Assert.True(mhf.Apply());
            Assert.NotNull(mhf.FillTriangles);
            Assert.NotEmpty(mhf.FillTriangles);

            bool mSecondOk = mhf.Apply();
            Assert.False(mSecondOk);

            var mhfFresh = new MinimalHoleFill(m2, loop2);
            Assert.False(mhfFresh.Apply());

            string errMhf = CompareReuseVsFresh(
                new RunSignature { Ok = mSecondOk, ExtraHash = (ulong)(mhf.FillTriangles?.Length ?? -1) },
                new RunSignature { Ok = false, ExtraHash = (ulong)(mhfFresh.FillTriangles?.Length ?? -1) });
            Assert.True(string.IsNullOrEmpty(errMhf),
                $"MinimalHoleFill reuse diverged from fresh instance: {errMhf} (reused FillTriangles={mhf.FillTriangles?.Length}, fresh={mhfFresh.FillTriangles?.Length})");
        }

        /// <summary>
        /// F02: MeshAutoRepair.Apply() with an already-cancelled Progress executes DropMistakes(Mesh)
        /// (under default settings) and do_remove_inside() BEFORE the first Cancelled() check at line 303,
        /// permanently mutating and deleting triangles from the caller's input mesh on a pre-cancelled call.
        /// </summary>
        [Fact]
        public void F02_MeshAutoRepair_PreCancelled_MutatesInputBeforeFirstCancelCheck()
        {
            // Default settings + a duplicate triangle -> DropMistakes(Mesh) deletes it before Cancelled() is checked
            var m = MakeBox(0, 0, 0, 2, 2, 2, 3);
            int firstTri = m.TriangleIndices().First();
            Index3i t0 = m.GetTriangle(firstTri);
            int dv0 = m.AppendVertex(m.GetVertex(t0.a));
            int dv1 = m.AppendVertex(m.GetVertex(t0.b));
            int dv2 = m.AppendVertex(m.GetVertex(t0.c));
            m.AppendTriangle(dv0, dv1, dv2);

            var before = Capture(m);
            var ar = new MeshAutoRepair(m) { Progress = new ProgressCancel(() => true) };
            bool ok = ar.Apply();
            Assert.False(ok);

            string err = CompareExactInputUnchanged(before, m, "pre-cancelled MeshAutoRepair input");
            Assert.True(string.IsNullOrEmpty(err), err);
        }

        /// <summary>
        /// F03: Cancelling RemesherPro.RemeshIteration() mid-pass leaves modified_edges truncated instead of
        /// calling ResetQueue(), so a subsequent uncancelled RemeshIteration() on the same instance permanently
        /// skips ~98% of the mesh's edges and diverges sharply from a fresh RemesherPro on the exact same mesh.
        /// </summary>
        [Fact]
        public void F03_RemesherPro_CancelMidPass_SecondRunDivergesFromFreshInstance()
        {
            var meshA = MakeBox(0, 0, 0, 2, 2, 2, 8); // 768 tris
            int polls = 0;
            var rpA = new RemesherPro(meshA);
            rpA.SetTargetEdgeLength(0.15);
            rpA.Progress = new ProgressCancel(() => ++polls >= 5);
            rpA.RemeshIteration(); // cancelled mid-pass

            // Snapshot exact post-cancel mesh so both runs start from identical inputs
            var meshB = new DMesh3(meshA);
            Assert.Equal(Capture(meshA).ExactHash, Capture(meshB).ExactHash);

            // Second uncancelled run on reused instance vs fresh instance on identical mesh
            rpA.Progress = null;
            rpA.RemeshIteration();

            var rpB = new RemesherPro(meshB);
            rpB.SetTargetEdgeLength(0.15);
            rpB.RemeshIteration();

            string err = CompareReuseVsFresh(
                new RunSignature { Ok = true, OutputSnap = Capture(meshA) },
                new RunSignature { Ok = true, OutputSnap = Capture(meshB) });
            Assert.True(string.IsNullOrEmpty(err),
                $"Reused RemesherPro diverged after cancel: {err}");
        }

        /// <summary>
        /// F04: MeshRobustRepair.Apply() cancelled during post-stage checks (hollows / bodies / nesting /
        /// lost_area) returns false with ResultPath set and ResultReason == "" (empty string), leaving
        /// callers with no reason for the false return.
        /// </summary>
        [Fact]
        public void F04_MeshRobustRepair_PostStageCancel_ReturnsFalseWithEmptyResultReason()
        {
            // Everyday hollow box with a small hole on the outer wall -> repair succeeds, then hollows check runs
            var hollow = MakeBox(0, 0, 0, 4, 4, 4, 4);
            var cavity = MakeBox(1, 1, 1, 3, 3, 3, 3);
            cavity.ReverseOrientation(false);
            new MeshEditor(hollow).AppendMesh(cavity);
            int removed = 0;
            foreach (int tid in hollow.TriangleIndices().ToList())
            {
                Index3i t = hollow.GetTriangle(tid);
                Vector3d c = (hollow.GetVertex(t.a) + hollow.GetVertex(t.b) + hollow.GetVertex(t.c)) / 3.0;
                if (c.z > 3.99 && c.x > 1.0 && c.x < 2.0 && c.y > 1.0 && c.y < 2.0 && removed < 2)
                {
                    hollow.RemoveTriangle(tid, false, false);
                    removed++;
                }
            }
            Assert.Equal(2, removed);

            // Poll #0 is after repair stage (return false so repair succeeds); poll #1 is inside/after hollows stage (return true!)
            int poll = 0;
            var repair = new MeshRobustRepair(hollow) { CancelF = () => poll++ >= 1 };
            bool ok = repair.Apply();
            Assert.False(ok);
            Assert.True(poll >= 2, "Expected CancelF to be polled in post-stage check");

            string err = CheckCancelOutcome(ok, true, 0.0, repair.ResultReason ?? "");
            Assert.True(string.IsNullOrEmpty(err),
                $"MeshRobustRepair post-stage cancel omitted ResultReason (path={repair.ResultPath}, reason='{repair.ResultReason}'): {err}");
        }

        /// <summary>
        /// F05: MeshGeodesicDistance caches its Laplacian using only Mesh.ShapeTimestamp (omitting a
        /// ReferenceEquals check on Mesh). Reusing the instance by assigning a different mesh with the
        /// same ShapeTimestamp silently returns the first mesh's distances (10x wrong on a 10x larger box).
        /// </summary>
        [Fact]
        public void F05_MeshGeodesicDistance_ReuseDifferentMeshSameTimestamp_ReturnsFirstMeshDistances()
        {
            var smallBox = MakeBox(0, 0, 0, 1, 1, 1, 2);
            var largeBox = MakeBox(0, 0, 0, 10, 10, 10, 2);
            Assert.Equal(smallBox.ShapeTimestamp, largeBox.ShapeTimestamp);

            var gd = new MeshGeodesicDistance(smallBox);
            Assert.True(gd.Compute(new[] { 0 }));

            // Reuse on a different mesh with identical ShapeTimestamp
            gd.Mesh = largeBox;
            Assert.True(gd.Compute(new[] { 0 }));

            var gdFresh = new MeshGeodesicDistance(largeBox);
            Assert.True(gdFresh.Compute(new[] { 0 }));

            string err = CompareReuseVsFresh(
                new RunSignature { Ok = true, ScalarMetric = gd.Distance.Max() },
                new RunSignature { Ok = true, ScalarMetric = gdFresh.Distance.Max() });
            Assert.True(string.IsNullOrEmpty(err),
                $"MeshGeodesicDistance returned stale distances from first mesh: {err}");
        }

        /// <summary>
        /// F06: MeshOffset cancelled during RefineUncertified sets RefineRejectReason to the false topology
        /// error "not closed or non-manifold" (even under default CheckMissingSurface = true), and with
        /// CheckMissingSurface = false misses the post-loop CancelF check and returns true (Status.Success)
        /// on the cancelled, uncertified run.
        /// </summary>
        [Fact]
        public void F06_MeshOffset_CancelDuringRefineUncertified_ReportsSuccessAndFalseTopologyReason()
        {
            var tilted = MakeBox(-1, -1, -1, 1, 1, 1, 2);
            var rot = Quaterniond.AxisAngleD(new Vector3d(1, 0.7, 0.3).Normalized, 33.0);
            foreach (int vid in tilted.VertexIndices())
                tilted.SetVertex(vid, rot * tilted.GetVertex(vid));

            double d = 0.25;
            // Count baseline polls up through RefineUncertified
            int baselinePolls = 0;
            var baseline = new MeshOffset(tilted, d)
            {
                RefineMissingSurface = false,
                CheckMissingSurface = false,
                RefineUncertified = true,
                UseParallel = false,
                BandTolerance = 0.02 * d,
                CancelF = () => { baselinePolls++; return false; }
            };
            Assert.True(baseline.Compute());
            Assert.True(baseline.RefineRounds >= 1, "Tilted box must trigger RefineUncertified");

            // Cancel inside refine_uncertified (just before the end of refinement)
            int cut = baselinePolls - 10;
            int p = 0;
            bool fired = false;
            var off = new MeshOffset(tilted, d)
            {
                RefineMissingSurface = false,
                CheckMissingSurface = false,
                RefineUncertified = true,
                UseParallel = false,
                BandTolerance = 0.02 * d,
                CancelF = () => { if (p++ >= cut) { fired = true; return true; } return false; }
            };
            bool ok = off.Compute();
            Assert.True(fired, "CancelF must have fired during RefineUncertified");

            string err = CheckCancelOutcome(ok, true, 0.0, $"{off.ResultStatus}:{off.RefineRejectReason}");
            Assert.True(string.IsNullOrEmpty(err),
                $"MeshOffset cancelled in RefineUncertified returned ok={ok} Status={off.ResultStatus} RefineRejectReason='{off.RefineRejectReason}': {err}");
            Assert.NotEqual("not closed or non-manifold", off.RefineRejectReason);
        }

        /// <summary>
        /// F07: GuardedRemesh.Run with maxRerunWork = 0 preserves caller's ProgressCancel on the guarded rerun;
        /// when cancelled during attempt 0 of Remesher.CheckedPasses (which temporarily sets
        /// PreventSelfIntersections = false), checked_pass() returns without calling restore() or checking
        /// crossings, and GuardedRemesh copies the self-intersecting partial mesh into mesh and returns
        /// GuardedRemeshStatus.GuardedRerun.
        /// </summary>
        [Fact]
        public void F07_GuardedRemesh_CancelDuringCheckedPassAttempt0_ReturnsSelfIntersectingGuardedRerun()
        {
            var tube = MakeThinTube(16, 4.0, 1.0, 0.05, 6);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(tube));

            Func<DMesh3, Remesher> makeBase = m =>
            {
                var r = new Remesher(m)
                {
                    EnableFlips = true,
                    EnableCollapses = true,
                    EnableSplits = true,
                    EnableSmoothing = true,
                    SmoothSpeedT = 0.5,
                    MinTriangleQuality = 0.2
                };
                r.SetTargetEdgeLength(0.8);
                return r;
            };
            Action<Remesher> passes = r => { for (int i = 0; i < 15; ++i) r.BasicRemeshPass(); };

            var mesh = new DMesh3(tube);
            int makeCalls = 0;
            bool cancelFiredOnRerun = false;
            int rerunPolls = 0;

            var status = GuardedRemesh.Run(mesh,
                x =>
                {
                    int call = ++makeCalls;
                    var r = makeBase(x);
                    if (call >= 2)
                    {
                        // Fire cancel as soon as attempt 0 (which runs unguarded) creates a self-intersection
                        r.Progress = new ProgressCancel(() =>
                        {
                            if (cancelFiredOnRerun) return true;
                            if ((++rerunPolls & 63) == 0 && MeshRepairMetrics.HasSelfIntersections(x))
                            {
                                cancelFiredOnRerun = true;
                                return true;
                            }
                            return false;
                        });
                    }
                    return r;
                },
                passes,
                maxRerunTriangles: 0,
                maxRerunWork: 0,
                out _);

            Assert.True(cancelFiredOnRerun, "Expected rerun to cancel once attempt 0 produced a self-intersection");
            // Either GuardedRemesh must NOT report GuardedRerun on a cancelled pass, OR the mesh it copies back
            // under GuardedRerun must be free of self-intersections!
            bool hasSelfIntersections = MeshRepairMetrics.HasSelfIntersections(mesh);
            Assert.False(status == GuardedRemeshStatus.GuardedRerun && hasSelfIntersections,
                $"GuardedRemesh returned {status} on a cancelled rerun while leaving self-intersections in the output mesh (T={mesh.TriangleCount})");
        }

        /// <summary>
        /// F08: MeshAlphaWrap reused on an empty or invalid mesh after a valid run retains stale UsedAlpha
        /// and UsedOffset values from the first run, differing from a fresh instance (which reports 0).
        /// </summary>
        [Fact]
        public void F08_MeshAlphaWrap_ReuseOnEmptyInput_RetainsStaleUsedAlphaAndOffset()
        {
            var box = MakeBox(0, 0, 0, 2, 2, 2, 3);
            var aw = new MeshAlphaWrap(box) { RelativeAlpha = 10, RelativeOffset = 100 };
            Assert.True(aw.Compute());
            Assert.True(aw.UsedAlpha > 0 && aw.UsedOffset > 0);

            // Second run on empty mesh fails early with EmptyInput without resetting UsedAlpha / UsedOffset
            aw.Mesh = new DMesh3();
            bool okReused = aw.Compute();
            Assert.False(okReused);
            Assert.Equal(MeshAlphaWrap.WrapStatus.EmptyInput, aw.Status);

            var awFresh = new MeshAlphaWrap(new DMesh3()) { RelativeAlpha = 10, RelativeOffset = 100 };
            bool okFresh = awFresh.Compute();
            Assert.False(okFresh);

            string errAlpha = CompareReuseVsFresh(
                new RunSignature { Ok = okReused, Status = aw.Status.ToString(), ScalarMetric = aw.UsedAlpha },
                new RunSignature { Ok = okFresh, Status = awFresh.Status.ToString(), ScalarMetric = awFresh.UsedAlpha });
            string errOffset = CompareReuseVsFresh(
                new RunSignature { Ok = okReused, Status = aw.Status.ToString(), ScalarMetric = aw.UsedOffset },
                new RunSignature { Ok = okFresh, Status = awFresh.Status.ToString(), ScalarMetric = awFresh.UsedOffset });
            Assert.True(string.IsNullOrEmpty(errAlpha) && string.IsNullOrEmpty(errOffset),
                $"MeshAlphaWrap kept stale parameters on reuse: alpha=({errAlpha}), offset=({errOffset})");
        }

        static DMesh3 MakeThinTube(int slices, double height, double outerR, double wall, int rings)
        {
            double innerR = outerR - wall;
            var m = new DMesh3();
            int[,] outV = new int[rings + 1, slices];
            int[,] inV = new int[rings + 1, slices];
            for (int r = 0; r <= rings; ++r)
            {
                double z = height * r / rings;
                for (int s = 0; s < slices; ++s)
                {
                    double a = 2.0 * Math.PI * s / slices;
                    double c = Math.Cos(a), sn = Math.Sin(a);
                    outV[r, s] = m.AppendVertex(new Vector3d(outerR * c, outerR * sn, z));
                    inV[r, s] = m.AppendVertex(new Vector3d(innerR * c, innerR * sn, z));
                }
            }
            for (int r = 0; r < rings; ++r)
            {
                for (int s = 0; s < slices; ++s)
                {
                    int s1 = (s + 1) % slices;
                    m.AppendTriangle(outV[r, s], outV[r, s1], outV[r + 1, s1]);
                    m.AppendTriangle(outV[r, s], outV[r + 1, s1], outV[r + 1, s]);
                    m.AppendTriangle(inV[r, s], inV[r + 1, s1], inV[r, s1]);
                    m.AppendTriangle(inV[r, s], inV[r + 1, s], inV[r + 1, s1]);
                }
            }
            for (int s = 0; s < slices; ++s)
            {
                int s1 = (s + 1) % slices;
                m.AppendTriangle(outV[0, s], inV[0, s1], outV[0, s1]);
                m.AppendTriangle(outV[0, s], inV[0, s], inV[0, s1]);
                m.AppendTriangle(outV[rings, s], outV[rings, s1], inV[rings, s1]);
                m.AppendTriangle(outV[rings, s], inV[rings, s1], inV[rings, s]);
            }
            return m;
        }
    }
}
