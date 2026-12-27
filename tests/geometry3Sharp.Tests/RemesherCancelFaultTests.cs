// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Reflection;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression tests for cancellation defects in Remesher.CheckedPasses / GuardedRemesh
    /// and RemesherPro (#3930 Wave B: F07, F03).
    /// </summary>
    public class RemesherCancelFaultTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, int divs = 2)
        {
            var g = new GridBox3Generator {
                Box = new Box3d(
                    new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)),
                    new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0))),
                EdgeVertices = divs + 1,
                NoSharedVertices = false,
            };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 MakeThinTube(int slices, double height, double outerR, double wall, int rings)
        {
            double innerR = outerR - wall;
            var m = new DMesh3();
            int[,] outV = new int[rings + 1, slices];
            int[,] inV = new int[rings + 1, slices];
            for (int r = 0; r <= rings; ++r) {
                double z = height * r / rings;
                for (int s = 0; s < slices; ++s) {
                    double a = 2.0 * Math.PI * s / slices;
                    double c = Math.Cos(a), sn = Math.Sin(a);
                    outV[r, s] = m.AppendVertex(new Vector3d(outerR * c, outerR * sn, z));
                    inV[r, s] = m.AppendVertex(new Vector3d(innerR * c, innerR * sn, z));
                }
            }
            for (int r = 0; r < rings; ++r) {
                for (int s = 0; s < slices; ++s) {
                    int s1 = (s + 1) % slices;
                    m.AppendTriangle(outV[r, s], outV[r, s1], outV[r + 1, s1]);
                    m.AppendTriangle(outV[r, s], outV[r + 1, s1], outV[r + 1, s]);
                    m.AppendTriangle(inV[r, s], inV[r + 1, s1], inV[r, s1]);
                    m.AppendTriangle(inV[r, s], inV[r + 1, s], inV[r + 1, s1]);
                }
            }
            for (int s = 0; s < slices; ++s) {
                int s1 = (s + 1) % slices;
                m.AppendTriangle(outV[0, s], inV[0, s1], outV[0, s1]);
                m.AppendTriangle(outV[0, s], inV[0, s], inV[0, s1]);
                m.AppendTriangle(outV[rings, s], outV[rings, s1], inV[rings, s1]);
                m.AppendTriangle(outV[rings, s], inV[rings, s1], inV[rings, s]);
            }
            return m;
        }

        sealed class TrackingCheckedRemesher : Remesher
        {
            public int Rollbacks;
            public TrackingCheckedRemesher(DMesh3 m) : base(m) { }
            protected override void OnPassRolledBack() { Rollbacks++; }
        }

        sealed class TrackingRemesherPro : RemesherPro
        {
            public int PassOpenCount, OpsOpenCount, SmoothEndCount;
            public Action OnOpsEnd, OnSmoothEnd;
            public TrackingRemesherPro(DMesh3 m) : base(m) { }
            protected override void begin_pass() { PassOpenCount++; base.begin_pass(); }
            protected override void end_pass() { PassOpenCount--; base.end_pass(); }
            protected override void begin_ops() { OpsOpenCount++; base.begin_ops(); }
            protected override void end_ops() { OpsOpenCount--; base.end_ops(); OnOpsEnd?.Invoke(); }
            protected override void end_smooth() { SmoothEndCount++; base.end_smooth(); OnSmoothEnd?.Invoke(); }
        }

        [Fact]
        public void GuardedRemesh_CancelDuringCheckedPassAttempt0_RollsBackWithoutSelfIntersections()
        {
            DMesh3 tube = MakeThinTube(16, 4.0, 1.0, 0.05, 6);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(tube));

            Func<DMesh3, Remesher> makeBase = m => {
                var r = new Remesher(m) {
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
            bool cancelFired = false;
            int rerunPolls = 0;

            GuardedRemeshStatus status = GuardedRemesh.Run(mesh,
                x => {
                    int call = ++makeCalls;
                    var r = makeBase(x);
                    if (call >= 2) {
                        r.Progress = new ProgressCancel(() => {
                            if (cancelFired) return true;
                            if ((++rerunPolls & 63) == 0 && MeshRepairMetrics.HasSelfIntersections(x)) {
                                cancelFired = true;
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

            Assert.True(cancelFired, "Expected rerun to cancel once unguarded attempt 0 produced a self-intersection");
            Assert.Equal(GuardedRemeshStatus.GuardedRerun, status);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(mesh),
                "GuardedRemesh returned GuardedRerun with self-intersections left from cancelled attempt 0");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));

            // Direct CheckedPasses rollback check: ModifiedEdgesLastPass == 0 and OnPassRolledBack invoked.
            var directMesh = new DMesh3(tube);
            var beforeDirect = new DMesh3(directMesh);
            bool directCancelled = false;
            int directPolls = 0;
            var tr = new TrackingCheckedRemesher(directMesh) {
                CheckedPasses = true,
                PreventSelfIntersections = true,
                EnableFlips = true,
                EnableCollapses = true,
                EnableSplits = true,
                EnableSmoothing = true,
                SmoothSpeedT = 0.5,
                MinTriangleQuality = 0.2,
                Progress = new ProgressCancel(() => {
                    if (directCancelled) return true;
                    if (++directPolls >= 20) { directCancelled = true; return true; }
                    return false;
                })
            };
            tr.SetTargetEdgeLength(0.8);
            tr.BasicRemeshPass();
            Assert.True(directCancelled);
            Assert.Equal(0, tr.ModifiedEdgesLastPass);
            Assert.True(tr.Rollbacks >= 1);
            Assert.Equal("", Invariance.Difference(beforeDirect, directMesh));
        }

        [Fact]
        public void RemesherPro_CancelMidPass_SecondRunMatchesFreshInstance()
        {
            // 1. RemeshIteration cancel mid-edge-loop: queue reset + balanced begin/end pass & ops.
            DMesh3 meshA = MakeBox(0, 0, 0, 2, 2, 2, 8);
            int polls = 0;
            var rpA = new TrackingRemesherPro(meshA);
            rpA.SetTargetEdgeLength(0.15);
            rpA.Progress = new ProgressCancel(() => ++polls >= 5);
            rpA.RemeshIteration();
            Assert.Equal(0, rpA.PassOpenCount);
            Assert.Equal(0, rpA.OpsOpenCount);

            DMesh3 meshB = new DMesh3(meshA);
            Assert.Equal("", Invariance.Difference(meshA, meshB));

            rpA.Progress = null;
            rpA.RemeshIteration();
            Assert.Equal(0, rpA.PassOpenCount);
            Assert.Equal(0, rpA.OpsOpenCount);

            var rpB = new RemesherPro(meshB);
            rpB.SetTargetEdgeLength(0.15);
            rpB.RemeshIteration();

            Assert.Equal("", Invariance.Difference(meshA, meshB));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(meshA, checkSelfIntersections: false));

            // 2. Post-ops cancel and post-smooth cancel (including beforeSmoothing cleanup).
            DMesh3 target = MakeBox(0, 0, 0, 2, 2, 2, 4);
            var projTarget = new MeshProjectionTarget(target, new DMeshAABBTree3(target, true));
            foreach (bool cancelAfterSmooth in new[] { false, true }) {
                DMesh3 m1 = MakeBox(0, 0, 0, 2, 2, 2, 4);
                bool trig = false;
                var rp1 = new TrackingRemesherPro(m1) {
                    ProjectionMode = Remesher.TargetProjectionMode.AfterRefinement,
                    PreventSelfIntersections = true,
                    Progress = new ProgressCancel(() => trig),
                };
                rp1.SetProjectionTarget(projTarget);
                rp1.SetTargetEdgeLength(0.25);
                if (cancelAfterSmooth)
                    rp1.OnSmoothEnd = () => { trig = true; };
                else
                    rp1.OnOpsEnd = () => { trig = true; };
                rp1.RemeshIteration();
                Assert.True(trig);
                Assert.Equal(0, rp1.PassOpenCount);
                Assert.Equal(0, rp1.OpsOpenCount);

                DMesh3 m2 = new DMesh3(m1);
                rp1.OnOpsEnd = null;
                rp1.OnSmoothEnd = null;
                rp1.Progress = null;
                rp1.RemeshIteration();

                var rp2 = new RemesherPro(m2) {
                    ProjectionMode = Remesher.TargetProjectionMode.AfterRefinement,
                    PreventSelfIntersections = true,
                };
                rp2.SetProjectionTarget(projTarget);
                rp2.SetTargetEdgeLength(0.25);
                rp2.RemeshIteration();
                Assert.Equal("", Invariance.Difference(m1, m2));
            }

            // 3. FastSplitIteration cancel mid-pass.
            DMesh3 splitA = MakeBox(0, 0, 0, 2, 2, 2, 4);
            int splitPolls = 0;
            var spA = new TrackingRemesherPro(splitA);
            spA.SetTargetEdgeLength(0.15);
            spA.Progress = new ProgressCancel(() => ++splitPolls >= 5);
            spA.FastSplitIteration();
            Assert.Equal(0, spA.PassOpenCount);
            Assert.Equal(0, spA.OpsOpenCount);

            DMesh3 splitB = new DMesh3(splitA);
            spA.Progress = null;
            spA.FastSplitIteration();

            var spB = new RemesherPro(splitB);
            spB.SetTargetEdgeLength(0.15);
            spB.FastSplitIteration();
            Assert.Equal("", Invariance.Difference(splitA, splitB));

            // 4. FastestRemesh cancelled right after FastSplitIteration completes -> queue must reset.
            DMesh3 fastA = MakeBox(0, 0, 0, 2, 2, 2, 4);
            bool fastTrig = false;
            var fpA = new TrackingRemesherPro(fastA) {
                Progress = new ProgressCancel(() => fastTrig),
                OnOpsEnd = () => { fastTrig = true; }
            };
            fpA.SetTargetEdgeLength(10.0); // 0 splits so FastSplitIteration finishes cleanly, then Cancelled() fires at FastestRemesh loop exit
            fpA.FastestRemesh(nMaxIterations: 3, bDoFastSplits: true);
            Assert.True(fastTrig);

            DMesh3 fastB = new DMesh3(fastA);
            fpA.OnOpsEnd = null;
            fpA.Progress = null;
            fpA.SetTargetEdgeLength(0.25);
            fpA.RemeshIteration();

            var fpB = new RemesherPro(fastB);
            fpB.SetTargetEdgeLength(0.25);
            fpB.RemeshIteration();
            Assert.Equal("", Invariance.Difference(fastA, fastB));
        }

        // a ball at x = 20 and a box: while turn(r) is true the smoothing turns the ball inside out, so it is held (InvertingPartsHeld)
        static (DMesh3, Remesher) HeldBall(Func<Remesher, bool> turn, Action onSmooth)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 6 }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, new Vector3d(20, 0, 0));
            new MeshEditor(m).AppendMesh(new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(2, 2, 2)), EdgeVertices = 4, NoSharedVertices = false }.Generate().MakeDMesh());
            return (m, CheckedBall(m, 0.5, turn, onSmooth));
        }

        static Remesher CheckedBall(DMesh3 m, double edge, Func<Remesher, bool> turn, Action onSmooth)
        {
            var r = new Remesher(m) { SmoothSpeedT = 0.5, MinTriangleQuality = 0, PreventNormalFlips = false, EnableParallelSmooth = false,
                EnableParallelProjection = false, PreventSelfIntersections = true, CheckedPasses = true };
            r.CustomSmoothF = (mesh, v, t) => {
                onSmooth?.Invoke();
                Vector3d p = mesh.GetVertex(v);
                return p.x > 15 && turn(r) ? new Vector3d(p.x, p.y, -p.z) : MeshUtil.UniformSmooth(mesh, v, t);
            };
            r.SetTargetEdgeLength(edge);
            return r;
        }

        // new edge lengths release a held part, also when the first (unguarded) attempt of the pass is rejected and repeated
        [Fact]
        public void CheckedPass_RepeatedAttemptKeepsTheReleaseOfHeldParts()
        {
            int phase = 1;
            var (m, r) = HeldBall(x => phase == 1 || !x.PreventSelfIntersections, null);
            r.BasicRemeshPass();
            Assert.Equal(1, r.InvertingPartsHeld);
            phase = 2;
            r.SetTargetEdgeLength(0.3);
            r.BasicRemeshPass();
            Assert.Equal(0, r.InvertingPartsHeld);
        }

        // a cancelled pass with new edge lengths does not keep the held part under them: the next pass is that of a new object
        [Fact]
        public void CheckedPass_AfterCancel_HeldPartIsAsForANewObject()
        {
            bool turns = true, cancelInPass = false, cancel = false;
            var (m, r) = HeldBall(x => turns, () => cancel |= cancelInPass);
            r.BasicRemeshPass();
            Assert.Equal(1, r.InvertingPartsHeld);
            turns = false;
            r.SetTargetEdgeLength(0.3);
            r.Progress = new ProgressCancel(() => cancel);
            cancelInPass = true;
            r.BasicRemeshPass();
            cancelInPass = false;
            r.Progress = null;     // (ProgressCancel stays cancelled)
            var other = new DMesh3(m);
            Remesher fresh = CheckedBall(other, 0.3, x => false, null);
            r.BasicRemeshPass();
            fresh.BasicRemeshPass();
            Assert.Equal(0, r.InvertingPartsHeld);
            Assert.Equal(other.TriangleCount, m.TriangleCount);
            Assert.Equal(other.VertexCount, m.VertexCount);
        }

        // a cancel during the repeat that holds a part leaves the count of repeats above 0: the next pass starts again at 0, as a new object
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void PassAfterACancelledRepeat_HoldsThePartAsANewObject(bool pro)
        {
            var (m, _) = HeldBall(x => true, null);
            Remesher r = pro ? new RemesherPro(m) : new Remesher(m);
            r.SmoothSpeedT = 0.5; r.MinTriangleQuality = 0; r.PreventNormalFlips = false; r.EnableParallelSmooth = r.EnableParallelProjection = false;
            r.CustomSmoothF = (mesh, v, t) => { Vector3d p = mesh.GetVertex(v); return p.x > 15 ? new Vector3d(p.x, p.y, -p.z) : MeshUtil.UniformSmooth(mesh, v, t); };
            r.SetTargetEdgeLength(0.5);
            // (what a cancel in the fifth repeat leaves)
            typeof(Remesher).GetField("holdAttempts", BindingFlags.NonPublic | BindingFlags.Instance).SetValue(r, 5);
            if (r is RemesherPro p2) p2.RemeshIteration(); else r.BasicRemeshPass();
            Assert.Equal(1, r.InvertingPartsHeld);
            Assert.Equal(0, r.InvertingPassesRejected);
        }
    }
}
