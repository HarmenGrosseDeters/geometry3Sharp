using System;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for experimental <see cref="MeshSweepCollision"/> ergonomics:
    /// straight-line rigid-translation overload (<see cref="MeshSweepCollision(DMesh3, Vector3d, DMesh3)"/> /
    /// <see cref="MeshSweepCollision.SetTranslation"/>), descriptive <see cref="MeshSweepCollision.Error"/> text,
    /// and <see cref="MeshSweepCollision.CancelF"/> / <see cref="MeshSweepStatus.Cancelled"/>.
    /// Verifies bit-for-bit identity with existing per-vertex array calls, Similarity.All() invariance,
    /// mid-compute cancellation, reuse, and determinism.
    /// </summary>
    public class MeshSweepCollisionErgonomicsTests
    {
        static DMesh3 Box(Vector3d center, double size)
            => new TrivialBox3Generator { Box = new Box3d(center, size * 0.5 * Vector3d.One) }.Generate().MakeDMesh();

        static DMesh3 Sphere(Vector3d center, double radius, int edgeVertices)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        static Vector3d[] TranslateArray(DMesh3 m, Vector3d delta)
        {
            var end = new Vector3d[m.MaxVertexID];
            foreach (int vid in m.VertexIndices())
                end[vid] = m.GetVertex(vid) + delta;
            return end;
        }

        static DMesh3 TransformMesh(DMesh3 m, Similarity sim)
        {
            var copy = new DMesh3(m);
            foreach (int vid in copy.VertexIndices())
                copy.SetVertex(vid, sim.Apply(copy.GetVertex(vid)));
            return copy;
        }

        static void AssertBitIdentical(MeshSweepCollision expected, MeshSweepCollision actual, string context)
        {
            Assert.Equal(expected.Status, actual.Status);
            Assert.Equal(expected.EarliestTimeOfImpact, actual.EarliestTimeOfImpact);
            Assert.Equal(expected.EarliestNearContactTime, actual.EarliestNearContactTime);
            Assert.Equal(expected.ExactEarliestTimeOfImpact, actual.ExactEarliestTimeOfImpact);
            Assert.Equal(expected.CandidatePairCount, actual.CandidatePairCount);
            Assert.Equal(expected.Contacts.Count, actual.Contacts.Count);
            for (int i = 0; i < expected.Contacts.Count; ++i) {
                Assert.True(expected.Contacts[i].Equals(actual.Contacts[i]),
                    $"{context}: contact[{i}] differs");
            }
            Assert.Equal("", actual.Error);
        }

        [Fact]
        public void RigidTranslationOverload_MatchesPerVertexArrayCalls_BitForBit()
        {
            DMesh3 moving = Sphere(new Vector3d(-1.25, 0.125, -0.0625), 0.5, 4);
            DMesh3 stationary = Sphere(new Vector3d(0.5, 0.0, 0.0), 0.5, 4);

            // Create a non-compact copy (with holes in vertex IDs) to ensure MaxVertexID != VertexCount is handled
            DMesh3 nonCompact = new DMesh3(moving);
            int extraA = nonCompact.AppendVertex(new Vector3d(99, 99, 99));
            nonCompact.RemoveVertex(extraA, false, false);

            Vector3d[] translations = new[] {
                new Vector3d(1.5, 0.0, 0.0),   // clear collision
                new Vector3d(0.25, 0.0, 0.0),  // clear miss
                new Vector3d(0.0, 0.0, 0.0),   // zero motion (stationary miss)
                new Vector3d(1.5, 2.0, -0.5),  // oblique miss
            };

            foreach (Vector3d delta in translations) {
                foreach (bool collectAll in new[] { false, true }) {
                    foreach (bool exactCert in new[] { false, true }) {
                        foreach (bool parallel in new[] { false, true }) {
                            var refSweep = new MeshSweepCollision(
                                nonCompact, TranslateArray(nonCompact, delta),
                                stationary, TranslateArray(stationary, Vector3d.Zero)) {
                                CollectAll = collectAll,
                                ExactCertification = exactCert,
                                Parallel = parallel
                            };
                            refSweep.Compute();

                            var rigidSweep = new MeshSweepCollision(nonCompact, delta, stationary) {
                                CollectAll = collectAll,
                                ExactCertification = exactCert,
                                Parallel = parallel
                            };
                            rigidSweep.Compute();

                            AssertBitIdentical(refSweep, rigidSweep,
                                $"delta={delta} collectAll={collectAll} exact={exactCert} parallel={parallel}");
                        }
                    }
                }
            }
        }

        [Fact]
        public void RigidTranslationOverload_HandlesStartOverlapAndSolidPartsIdentically()
        {
            // 1. Overlapping start (EdgeTriangle at t = 0)
            DMesh3 a = Box(new Vector3d(0, 0, 0), 1.0);
            DMesh3 b = Box(new Vector3d(0.5, 0.25, 0.125), 1.0);
            Vector3d delta = new Vector3d(0.5, 0, 0);

            var refOverlap = new MeshSweepCollision(a, TranslateArray(a, delta), b, TranslateArray(b, Vector3d.Zero));
            var rigidOverlap = new MeshSweepCollision(a, delta, b);
            refOverlap.Compute();
            rigidOverlap.Compute();
            AssertBitIdentical(refOverlap, rigidOverlap, "start_overlap");
            Assert.Equal(MeshSweepStatus.Collision, rigidOverlap.Status);
            Assert.Equal(0.0, rigidOverlap.EarliestTimeOfImpact);

            // 2. Small solid wholly inside larger solid (SolidParts = true -> VertexInSolid at t = 0)
            DMesh3 small = Box(new Vector3d(0, 0, 0), 0.25);
            DMesh3 big = Box(new Vector3d(0, 0, 0), 2.0);
            var refInside = new MeshSweepCollision(small, TranslateArray(small, new Vector3d(0.1, 0, 0)), big, TranslateArray(big, Vector3d.Zero)) { SolidParts = true };
            var rigidInside = new MeshSweepCollision(small, new Vector3d(0.1, 0, 0), big) { SolidParts = true };
            refInside.Compute();
            rigidInside.Compute();
            AssertBitIdentical(refInside, rigidInside, "solid_parts_inside");
            Assert.Equal(MeshSweepStatus.Collision, rigidInside.Status);
            Assert.Contains(rigidInside.Contacts, c => c.Kind == SweepContactKind.VertexInSolid);
        }

        [Fact]
        public void RigidTranslationOverload_SimilarityInvarianceAndExactPowerOfTwoScaling()
        {
            DMesh3 baseA = Box(new Vector3d(-0.5, 0, 0), 1.0);
            DMesh3 baseB = Box(new Vector3d(0.75, 0.25, 0.125), 1.0);
            Vector3d baseDelta = new Vector3d(0.5, 0, 0);

            var refBase = new MeshSweepCollision(baseA, baseDelta, baseB) { ExactCertification = true };
            Assert.Equal(MeshSweepStatus.Collision, refBase.Compute());

            foreach (Similarity sim in Similarity.All()) {
                DMesh3 a = TransformMesh(baseA, sim);
                DMesh3 b = TransformMesh(baseB, sim);
                Vector3d delta = sim.Scale * sim.ApplyDirection(baseDelta);

                var rigid = new MeshSweepCollision(a, delta, b) { ExactCertification = true };
                var array = new MeshSweepCollision(a, TranslateArray(a, delta), b, TranslateArray(b, Vector3d.Zero)) { ExactCertification = true };
                rigid.Compute();
                array.Compute();

                AssertBitIdentical(array, rigid, sim.Name);
                Assert.Equal(MeshSweepStatus.Collision, rigid.Status);
                if (sim.IsExact) {
                    Assert.Equal(refBase.EarliestTimeOfImpact, rigid.EarliestTimeOfImpact);
                    Assert.Equal(refBase.ExactEarliestTimeOfImpact, rigid.ExactEarliestTimeOfImpact);
                } else {
                    Assert.InRange(rigid.EarliestTimeOfImpact, 0.5 - 1e-4, 0.5 + 1e-4);
                }
            }
        }

        [Fact]
        public void ErrorText_DescribesEveryInvalidInputAndClearsOnValidRun()
        {
            DMesh3 a = Box(new Vector3d(-1, 0, 0), 1.0);
            DMesh3 b = Box(new Vector3d(1, 0, 0), 1.0);
            Vector3d[] endA = TranslateArray(a, new Vector3d(0.5, 0, 0));
            Vector3d[] endB = TranslateArray(b, Vector3d.Zero);

            // 1. Null mesh
            var sNull = new MeshSweepCollision(null, Vector3d.AxisX, b);
            Assert.Equal("", sNull.Error);
            Assert.Equal(MeshSweepStatus.InvalidInput, sNull.Compute());
            Assert.False(string.IsNullOrWhiteSpace(sNull.Error));

            // 2. Non-finite translation (including empty mesh where vertex bounds check would not run)
            var sInf = new MeshSweepCollision(a, new Vector3d(double.NaN, 0, 0), b);
            Assert.Equal(MeshSweepStatus.InvalidInput, sInf.Compute());
            Assert.Contains("translation", sInf.Error, StringComparison.OrdinalIgnoreCase);

            var sEmptyInf = new MeshSweepCollision(new DMesh3(), new Vector3d(double.PositiveInfinity, 0, 0), b);
            Assert.Equal(MeshSweepStatus.InvalidInput, sEmptyInf.Compute());
            Assert.Contains("translation", sEmptyInf.Error, StringComparison.OrdinalIgnoreCase);

            // 3. Short end array
            var sShort = new MeshSweepCollision(a, new Vector3d[1], b, endB);
            Assert.Equal(MeshSweepStatus.InvalidInput, sShort.Compute());
            Assert.False(string.IsNullOrWhiteSpace(sShort.Error));

            // 4. ExactCertification with MinSeparation > 0
            var sExactSep = new MeshSweepCollision(a, new Vector3d(0.5, 0, 0), b) {
                ExactCertification = true,
                Options = new CcdOptions { MinSeparation = 0.01 }
            };
            Assert.Equal(MeshSweepStatus.InvalidInput, sExactSep.Compute());
            Assert.False(string.IsNullOrWhiteSpace(sExactSep.Error));
            Assert.Contains("MinSeparation", sExactSep.Error);

            // 5. Invalid Options
            var sBadOpt = new MeshSweepCollision(a, new Vector3d(0.5, 0, 0), b) {
                Options = new CcdOptions { MinSeparation = -1.0 }
            };
            Assert.Equal(MeshSweepStatus.InvalidInput, sBadOpt.Compute());
            Assert.False(string.IsNullOrWhiteSpace(sBadOpt.Error));

            // 6. SolidParts on self sweep
            var sSelfSolid = new MeshSweepCollision(a, endA) { SolidParts = true };
            Assert.Equal(MeshSweepStatus.InvalidInput, sSelfSolid.Compute());
            Assert.False(string.IsNullOrWhiteSpace(sSelfSolid.Error));

            // 7. SolidParts on open mesh
            DMesh3 open = new DMesh3(a);
            open.RemoveTriangle(0);
            var sOpenSolid = new MeshSweepCollision(open, Vector3d.AxisX, b) { SolidParts = true };
            Assert.Equal(MeshSweepStatus.InvalidInput, sOpenSolid.Compute());
            Assert.False(string.IsNullOrWhiteSpace(sOpenSolid.Error));

            // 8. Non-finite vertex coordinate
            DMesh3 badMesh = new DMesh3(a);
            badMesh.SetVertex(0, new Vector3d(double.PositiveInfinity, 0, 0));
            var sBadVert = new MeshSweepCollision(badMesh, Vector3d.AxisX, b);
            Assert.Equal(MeshSweepStatus.InvalidInput, sBadVert.Compute());
            Assert.False(string.IsNullOrWhiteSpace(sBadVert.Error));

            // 9. Error clears when reused on a valid configuration
            sExactSep.Options = new CcdOptions { MinSeparation = 0.0 };
            Assert.Equal(MeshSweepStatus.NoCollision, sExactSep.Compute());
            Assert.Equal("", sExactSep.Error);
        }

        [Fact]
        public void CancelF_ImmediateAndMidComputeCancellation_ReturnsCancelledAndAllowsReuse()
        {
            // Dense spheres approaching each other so both CollectAll=false and CollectAll=true run many iterations
            DMesh3 a = Sphere(new Vector3d(-1.1, 0, 0), 0.5, 10);
            DMesh3 b = Sphere(new Vector3d(1.1, 0, 0), 0.5, 10);
            Vector3d delta = new Vector3d(1.5, 0, 0);

            foreach (bool collectAll in new[] { false, true }) {
                foreach (bool parallel in new[] { false, true }) {
                    // 1. Immediate cancellation before work starts
                    var immediate = new MeshSweepCollision(a, delta, b) {
                        CollectAll = collectAll,
                        Parallel = parallel,
                        CancelF = () => true
                    };
                    Assert.Equal(MeshSweepStatus.Cancelled, immediate.Compute());
                    Assert.False(string.IsNullOrWhiteSpace(immediate.Error));
                    Assert.Empty(immediate.Contacts);
                    Assert.True(double.IsPositiveInfinity(immediate.EarliestTimeOfImpact));
                    Assert.True(double.IsPositiveInfinity(immediate.EarliestNearContactTime));

                    // 2. Measure total CancelF polls on a full run (CancelF returning false must match CancelF == null bit-for-bit)
                    int falsePolls = 0;
                    var neverCancel = new MeshSweepCollision(a, delta, b) {
                        CollectAll = collectAll,
                        Parallel = parallel,
                        BlockSize = 8,
                        CancelF = () => { Interlocked.Increment(ref falsePolls); return false; }
                    };
                    Assert.Equal(MeshSweepStatus.Collision, neverCancel.Compute());
                    Assert.True(falsePolls >= 10, $"Expected >= 10 CancelF polls across search, got {falsePolls} (collectAll={collectAll}, parallel={parallel})");

                    // 3. Mid-search cancellation (strictly past step_bounds/prep, inside search/narrow phase loops)
                    int cancelAt = Math.Max(8, (falsePolls * 3) / 4);
                    int polls = 0;
                    var mid = new MeshSweepCollision(a, delta, b) {
                        CollectAll = collectAll,
                        Parallel = parallel,
                        BlockSize = 8,
                        CancelF = () => Interlocked.Increment(ref polls) >= cancelAt
                    };
                    Assert.Equal(MeshSweepStatus.Cancelled, mid.Compute());
                    Assert.True(polls >= cancelAt, $"Expected >= {cancelAt} CancelF polls, got {polls}");
                    Assert.False(string.IsNullOrWhiteSpace(mid.Error));
                    Assert.Empty(mid.Contacts);
                    Assert.True(double.IsPositiveInfinity(mid.EarliestTimeOfImpact));

                    // 4. Reusing the same instance after cancellation with CancelF cleared gives full normal Collision
                    mid.CancelF = null;
                    Assert.Equal(MeshSweepStatus.Collision, mid.Compute());
                    Assert.Equal("", mid.Error);
                    Assert.NotEmpty(mid.Contacts);
                    AssertBitIdentical(mid, neverCancel, $"never_cancel collectAll={collectAll} parallel={parallel}");
                }
            }
        }

        [Fact]
        public void SetTranslation_ReuseAndDeterminism_MatchesFreshInstances()
        {
            DMesh3 a = Box(new Vector3d(-0.5, 0, 0), 1.0);
            DMesh3 b = Box(new Vector3d(0.75, 0.25, 0.125), 1.0);

            var sweep = new MeshSweepCollision(a, new Vector3d(0.5, 0, 0), b);
            Assert.Equal(MeshSweepStatus.Collision, sweep.Compute());
            Assert.InRange(sweep.EarliestTimeOfImpact, 0.5 - 1e-5, 0.5 + 1e-5);

            // Update translation to a miss
            sweep.SetTranslation(new Vector3d(0.1, 0, 0));
            Assert.Equal(MeshSweepStatus.NoCollision, sweep.Compute());
            Assert.Equal("", sweep.Error);
            Assert.Empty(sweep.Contacts);

            // Update translation to an invalid non-finite vector, then back to a valid hit
            sweep.SetTranslation(new Vector3d(double.PositiveInfinity, 0, 0));
            Assert.Equal(MeshSweepStatus.InvalidInput, sweep.Compute());
            Assert.False(string.IsNullOrWhiteSpace(sweep.Error));

            Vector3d hitDelta = new Vector3d(1.0, 0, 0);
            sweep.SetTranslation(hitDelta);
            Assert.Equal(MeshSweepStatus.Collision, sweep.Compute());
            var fresh = new MeshSweepCollision(a, hitDelta, b);
            fresh.Compute();
            AssertBitIdentical(fresh, sweep, "reuse_after_invalid");

            // Serial vs parallel determinism on rigid translation
            var serial = new MeshSweepCollision(a, hitDelta, b) { Parallel = false };
            var par = new MeshSweepCollision(a, hitDelta, b) { Parallel = true };
            serial.Compute();
            par.Compute();
            AssertBitIdentical(serial, par, "serial_vs_parallel");
        }

        [Fact]
        public void SetEndPositions_AfterRigidTranslationOverload_LeavesShiftMode()
        {
            DMesh3 a = Box(new Vector3d(-0.5, 0, 0), 1.0);
            DMesh3 b = Box(new Vector3d(0.75, 0.25, 0.125), 1.0);

            // Start in rigid-translation mode with a non-colliding shift
            var sweep = new MeshSweepCollision(a, new Vector3d(0.1, 0, 0), b);
            Assert.Equal(MeshSweepStatus.NoCollision, sweep.Compute());

            // Switch to explicit per-vertex end positions that collide (must leave shift mode)
            Vector3d[] hitEndA = TranslateArray(a, new Vector3d(0.5, 0, 0));
            Vector3d[] stayEndB = TranslateArray(b, Vector3d.Zero);
            sweep.SetEndPositions(hitEndA, stayEndB);
            Assert.Equal(MeshSweepStatus.Collision, sweep.Compute());

            var refArray = new MeshSweepCollision(a, hitEndA, b, stayEndB);
            refArray.Compute();
            AssertBitIdentical(refArray, sweep, "after_set_end_positions");

            // Short array after switching out of shift mode must be validated and refused
            sweep.SetEndPositions(new Vector3d[1], stayEndB);
            Assert.Equal(MeshSweepStatus.InvalidInput, sweep.Compute());
            Assert.False(string.IsNullOrWhiteSpace(sweep.Error));
        }

        [Fact]
        public void CancelInsidePartsInSolid_ReturnsCancelledAndClearsPriorContactsAndTimes()
        {
            // Case 1: Disjoint closed boxes with SolidParts = true (would otherwise return NoCollision).
            // Cancelling on the polls inside parts_in_solid must return Cancelled, not NoCollision.
            DMesh3 farA = Box(new Vector3d(-3, 0, 0), 1.0);
            DMesh3 farB = Box(new Vector3d(3, 0, 0), 1.0);

            int noSolidPolls = 0;
            var probeNoSolid = new MeshSweepCollision(farA, new Vector3d(0.1, 0, 0), farB) {
                Parallel = false,
                SolidParts = false,
                CancelF = () => { noSolidPolls++; return false; }
            };
            Assert.Equal(MeshSweepStatus.NoCollision, probeNoSolid.Compute());

            int withSolidPolls = 0;
            var probeWithSolid = new MeshSweepCollision(farA, new Vector3d(0.1, 0, 0), farB) {
                Parallel = false,
                SolidParts = true,
                CancelF = () => { withSolidPolls++; return false; }
            };
            Assert.Equal(MeshSweepStatus.NoCollision, probeWithSolid.Compute());
            Assert.True(withSolidPolls > noSolidPolls,
                $"Expected parts_in_solid to poll CancelF ({withSolidPolls} vs {noSolidPolls})");

            for (int cancelAt = noSolidPolls + 1; cancelAt <= withSolidPolls; ++cancelAt) {
                int p = 0;
                var cancelledDisjoint = new MeshSweepCollision(farA, new Vector3d(0.1, 0, 0), farB) {
                    Parallel = false,
                    SolidParts = true,
                    CancelF = () => ++p >= cancelAt
                };
                Assert.Equal(MeshSweepStatus.Cancelled, cancelledDisjoint.Compute());
                Assert.False(string.IsNullOrWhiteSpace(cancelledDisjoint.Error));
                Assert.Empty(cancelledDisjoint.Contacts);
                Assert.True(double.IsPositiveInfinity(cancelledDisjoint.EarliestTimeOfImpact));
                Assert.True(double.IsPositiveInfinity(cancelledDisjoint.EarliestNearContactTime));
                Assert.Equal(ExactCcdTime.NoContact, cancelledDisjoint.ExactEarliestTimeOfImpact);
            }

            // Case 2: Colliding closed boxes at t = 0.5 > 0 with ExactCertification = true and SolidParts = true.
            // By the time parts_in_solid runs, Contacts and EarliestTimeOfImpact / EarliestNearContactTime /
            // ExactEarliestTimeOfImpact have already been populated by the sweep, so finish_cancelled() must clear them all.
            DMesh3 hitA = Box(new Vector3d(-0.5, 0, 0), 1.0);
            DMesh3 hitB = Box(new Vector3d(0.75, 0.25, 0.125), 1.0);
            Vector3d hitDelta = new Vector3d(0.5, 0, 0);

            int hitNoSolidPolls = 0;
            var hitProbeNoSolid = new MeshSweepCollision(hitA, hitDelta, hitB) {
                Parallel = false,
                ExactCertification = true,
                SolidParts = false,
                CancelF = () => { hitNoSolidPolls++; return false; }
            };
            Assert.Equal(MeshSweepStatus.Collision, hitProbeNoSolid.Compute());
            Assert.True(hitProbeNoSolid.EarliestTimeOfImpact > 0.0);
            Assert.NotEmpty(hitProbeNoSolid.Contacts);
            Assert.True(hitProbeNoSolid.ExactEarliestTimeOfImpact.HasValue);

            int hitWithSolidPolls = 0;
            var hitProbeWithSolid = new MeshSweepCollision(hitA, hitDelta, hitB) {
                Parallel = false,
                ExactCertification = true,
                SolidParts = true,
                CancelF = () => { hitWithSolidPolls++; return false; }
            };
            Assert.Equal(MeshSweepStatus.Collision, hitProbeWithSolid.Compute());
            Assert.True(hitWithSolidPolls > hitNoSolidPolls,
                $"Expected parts_in_solid to poll CancelF on t > 0 collision ({hitWithSolidPolls} vs {hitNoSolidPolls})");

            int cancelInside = hitNoSolidPolls + 1;
            int hitP = 0;
            var cancelledAfterContacts = new MeshSweepCollision(hitA, hitDelta, hitB) {
                Parallel = false,
                ExactCertification = true,
                SolidParts = true,
                CancelF = () => ++hitP >= cancelInside
            };
            Assert.Equal(MeshSweepStatus.Cancelled, cancelledAfterContacts.Compute());
            Assert.False(string.IsNullOrWhiteSpace(cancelledAfterContacts.Error));
            Assert.Empty(cancelledAfterContacts.Contacts);
            Assert.True(double.IsPositiveInfinity(cancelledAfterContacts.EarliestTimeOfImpact));
            Assert.True(double.IsPositiveInfinity(cancelledAfterContacts.EarliestNearContactTime));
            Assert.Equal(ExactCcdTime.NoContact, cancelledAfterContacts.ExactEarliestTimeOfImpact);
        }

        [Fact]
        public void SetEndPositions_OneArrayAfterAShift_KeepsBStandingStill()
        {
            DMesh3 a = Box(new Vector3d(-0.5, 0, 0), 1.0);
            DMesh3 b = Box(new Vector3d(0.75, 0.25, 0.125), 1.0);
            Vector3d[] hitEndA = TranslateArray(a, new Vector3d(0.5, 0, 0));
            var reference = new MeshSweepCollision(a, hitEndA, b, TranslateArray(b, Vector3d.Zero));
            Assert.Equal(MeshSweepStatus.Collision, reference.Compute());

            // from the shift constructor, and from SetTranslation on a sweep that had arrays
            var shifted = new MeshSweepCollision(a, new Vector3d(0.1, 0, 0), b);
            var switched = new MeshSweepCollision(a, hitEndA, b, TranslateArray(b, new Vector3d(5, 0, 0)));
            switched.SetTranslation(new Vector3d(0.1, 0, 0));
            foreach (MeshSweepCollision sweep in new[] { shifted, switched }) {
                Assert.Equal(MeshSweepStatus.NoCollision, sweep.Compute());
                sweep.SetEndPositions(hitEndA);
                Assert.Equal(MeshSweepStatus.Collision, sweep.Compute());
                AssertBitIdentical(reference, sweep, "one_array_after_shift");
            }
        }

        // the boxes and trees of both meshes are built with polls between them, so that a cancel does not wait for all of it (review of PR 3940);
        // 11 is what a run of two meshes that stay apart polls, the polls between the parts of the preparation among them
        [Fact]
        public void CancelF_IsPolledWhileBothMeshesArePrepared()
        {
            DMesh3 small = Box(new Vector3d(-3, 0, 0), 1.0);
            DMesh3 large = new Sphere3Generator_NormalizedCube { Radius = 0.5, EdgeVertices = 6 }.Generate().MakeDMesh();
            MeshTransforms.Translate(large, new Vector3d(3, 0, 0));
            foreach (var (a, b, leaveOutFar) in new[] { (small, large, true), (large, small, true), (small, large, false) }) {
                int polls = 0;
                var sweep = new MeshSweepCollision(a, new Vector3d(0.1, 0, 0), b) { Parallel = false, LeaveOutFar = leaveOutFar, CancelF = () => { ++polls; return false; } };
                Assert.Equal(MeshSweepStatus.NoCollision, sweep.Compute());
                Assert.True(polls >= 11, leaveOutFar + " " + a.TriangleCount + " " + polls);
                // and a cancel at any of them ends the run
                for (int at = 1; at <= polls; ++at) {
                    int n = 0;
                    var cancelled = new MeshSweepCollision(a, new Vector3d(0.1, 0, 0), b) { Parallel = false, LeaveOutFar = leaveOutFar, CancelF = () => ++n >= at };
                    Assert.Equal(MeshSweepStatus.Cancelled, cancelled.Compute());
                }
            }
        }
    }
}
