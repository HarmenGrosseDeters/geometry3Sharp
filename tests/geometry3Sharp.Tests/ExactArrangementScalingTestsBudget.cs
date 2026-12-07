using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;
using Status = g3.ExactMeshBoolean.BooleanStatus;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #1775 tests for the sound early piece-budget lower bound L_rc under RegionClipping (both legacy
    /// and Stage 5): coplanar_flush_10x10 counterexample across every cap in [1296, 1343], Similarity.All()
    /// invariance, serial/parallel determinism, reuse, and targeted killers for hand mutants.
    /// Class name matches the stryker-mesh-arrangement-1..4 filter (FullyQualifiedName~ExactArrangementScalingTests).
    /// </summary>
    public class ExactArrangementScalingTestsBudget
    {
        static DMesh3 FineBox(double x0, double y0, double z0, double x1, double y1, double z1, int n)
        {
            return new GridBox3Generator() {
                Box = new Box3d(
                    new Vector3d((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2),
                    new Vector3d((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2)),
                EdgeVertices = n + 1
            }.Generate().MakeDMesh();
        }

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var box = new Box3d(
                new Vector3d((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2),
                new Vector3d((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2));
            DMesh3 mesh = new TrivialBox3Generator() { Box = box }.Generate().MakeDMesh();
            foreach (int vid in mesh.VertexIndices().ToArray()) {
                Vector3d v = mesh.GetVertex(vid);
                mesh.SetVertex(vid, new Vector3d(
                    v.x < box.Center.x ? x0 : x1,
                    v.y < box.Center.y ? y0 : y1,
                    v.z < box.Center.z ? z0 : z1));
            }
            return mesh;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void CoplanarFlush10x10_UnderRegionClipping_SoundAcrossAllCapsInUnsoundWindow(bool linear)
        {
            // Counterexample from #1775: A's 10x10 top face sits flush on z = 0 against B's coarse 2-triangle bottom face.
            // Under RegionClipping = true, LinearCoplanarPairs = false, A emits flat-edge ghost segments into B so naive
            // L_all exceeds exact PredictedPieces, whereas sound L_rc excludes ghosts via shared is_ghost_segment.
            // Kills: counting ghost endpoints (L_all), kk >= 0 -> kk > 0, >= instead of > in refusal.
            DMesh3 boxA = FineBox(0.1, 0.1, -1.0, 0.9, 0.9, 0.0, 10);
            DMesh3 boxB = Box(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);

            // (linear: the proxy path for every plane with a large component, ArrangementLinearProxyCostRatio = 0; the path choice of #2300
            // leaves this small flush plane to the legacy path, and the test is about the Stage 5 bound)
            var baseline = new ExactMeshBoolean(boxA, boxB, Ops.Union) {
                RegionClipping = true,
                ArrangementLinearCoplanarPairs = linear,
                ArrangementLinearProxyCostRatio = 0,
                EnableEarlyPieceBudgetCheck = false
            };
            Assert.True(baseline.Compute(), $"baseline linear={linear}: {baseline.Error}");
            ResultChecks.AssertClean(baseline.Result);
            long exact = baseline.Counts["predicted_pieces"];
            Assert.Equal(1296, exact);
            if (linear)
                Assert.True(baseline.Arrangement.UsedLinearCoplanarPairs);

            // Binary-search exact L_rc (the smallest cap not refused early; cap == L_rc - 1 refuses with PieceLowerBound == L_rc).
            long lo = 1, hi = exact;
            while (lo < hi) {
                long mid = (lo + hi) / 2;
                var probe = new ExactMeshArrangement(new List<DMesh3> { boxA, boxB }) {
                    SelfIntersections = true,
                    RegionClipping = true,
                    LinearCoplanarPairs = linear,
                    LinearProxyCostRatio = 0,
                    EnableEarlyPieceBudgetCheck = true,
                    MaxPieces = mid
                };
                probe.Compute();
                if (probe.PieceLowerBound > 0)
                    lo = mid + 1;
                else
                    hi = mid;
            }
            long lRc = lo;
            Assert.Equal(1258, lRc);
            Assert.True(lRc <= exact, $"L_rc={lRc} must be <= exact={exact}");

            // Every cap in [exact, exact + 47] = [1296, 1343] (covering the full [exact, L_all - 1] unsound window of naive L_all)
            // must NOT refuse, and must match baseline bit-for-bit.
            for (long cap = exact; cap <= exact + 47; ++cap) {
                var arr = new ExactMeshArrangement(new List<DMesh3> { boxA, boxB }) {
                    SelfIntersections = true,
                    RegionClipping = true,
                    LinearCoplanarPairs = linear,
                    LinearProxyCostRatio = 0,
                    EnableEarlyPieceBudgetCheck = true,
                    MaxPieces = cap
                };
                arr.Compute();
                Assert.Equal(ExactMeshArrangement.StopReason.None, arr.Stopped);
                Assert.Equal(0, arr.PieceLowerBound);
                Assert.True(arr.HasPiecePrediction);
                Assert.Equal(exact, arr.PredictedPieces);
                Assert.Equal(exact, arr.Output.Count);
            }

            // End-to-end ExactMeshBoolean check across [1296, 1343] boundaries (exact result equality + cleanliness).
            foreach (long cap in new[] { exact, exact + 24, exact + 47 }) {
                var op = new ExactMeshBoolean(boxA, boxB, Ops.Union) {
                    RegionClipping = true,
                    ArrangementLinearCoplanarPairs = linear,
                    ArrangementLinearProxyCostRatio = 0,
                    EnableEarlyPieceBudgetCheck = true,
                    MaxPieces = cap
                };
                Assert.True(op.Compute(), $"linear={linear} cap={cap}: {op.Error}");
                Assert.Equal(Status.Success, op.Status);
                Assert.Equal(exact, op.Counts["predicted_pieces"]);
                Assert.False(op.Counts.ContainsKey("piece_lower_bound"));
                ResultChecks.AssertClean(op.Result);
                Assert.Equal("", Invariance.Difference(baseline.Result, op.Result));
            }

            // Cap == L_rc: strict '>' must NOT refuse early; falls through to exact prediction and refuses there.
            var atBound = new ExactMeshBoolean(boxA, boxB, Ops.Union) {
                RegionClipping = true,
                ArrangementLinearCoplanarPairs = linear,
                ArrangementLinearProxyCostRatio = 0,
                EnableEarlyPieceBudgetCheck = true,
                MaxPieces = lRc
            };
            Assert.False(atBound.Compute());
            Assert.Equal(Status.BudgetExceeded, atBound.Status);
            Assert.Null(atBound.Result);
            Assert.False(atBound.Counts.ContainsKey("piece_lower_bound"));
            Assert.Equal(exact, atBound.Counts["predicted_pieces"]);
            Assert.True(atBound.PhaseMilliseconds.ContainsKey("merge.crossings"));

            // Cap == L_rc - 1: MUST refuse early with PieceLowerBound == L_rc (kills skipping early check).
            var belowBound = new ExactMeshBoolean(boxA, boxB, Ops.Union) {
                RegionClipping = true,
                ArrangementLinearCoplanarPairs = linear,
                ArrangementLinearProxyCostRatio = 0,
                EnableEarlyPieceBudgetCheck = true,
                MaxPieces = lRc - 1
            };
            Assert.False(belowBound.Compute());
            Assert.Equal(Status.BudgetExceeded, belowBound.Status);
            Assert.Null(belowBound.Result);
            Assert.Equal(lRc, belowBound.Counts["piece_lower_bound"]);
            Assert.False(belowBound.Counts.ContainsKey("predicted_pieces"));
            Assert.True(belowBound.PhaseMilliseconds.ContainsKey("merge.endpoint_budget"));
            Assert.False(belowBound.PhaseMilliseconds.ContainsKey("merge.crossings"));

            // Reuse after early refusal: raising MaxPieces to exact succeeds bit-identically and clears piece_lower_bound.
            belowBound.MaxPieces = exact;
            Assert.True(belowBound.Compute(), belowBound.Error);
            Assert.Equal(Status.Success, belowBound.Status);
            Assert.Equal(exact, belowBound.Counts["predicted_pieces"]);
            Assert.False(belowBound.Counts.ContainsKey("piece_lower_bound"));
            ResultChecks.AssertClean(belowBound.Result);
            Assert.Equal("", Invariance.Difference(baseline.Result, belowBound.Result));
        }

        [Fact]
        public void RegionClipping_EarlyBudget_SerialEqualsParallel()
        {
            DMesh3 boxA = FineBox(0.1, 0.1, -1.0, 0.9, 0.9, 0.0, 4);
            DMesh3 boxB = Box(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            DMesh3 pin = Box(0.25, 0.25, -0.5, 0.75, 0.75, 0.5);
            var baseInputs = new List<DMesh3> { boxA, boxB, pin };

            foreach (bool linear in new[] { false, true }) {
                var baseFree = new ExactMeshBoolean(baseInputs, Ops.Union) {
                    RegionClipping = true,
                    ArrangementLinearCoplanarPairs = linear,
                    ArrangementLinearProxyCostRatio = 0,
                    EnableEarlyPieceBudgetCheck = false
                };
                Assert.True(baseFree.Compute(), baseFree.Error);
                ResultChecks.AssertClean(baseFree.Result);
                long baseExact = baseFree.Counts["predicted_pieces"];

                long refuseCap = baseExact / 2;
                var baseRefuse = new ExactMeshBoolean(baseInputs, Ops.Union) {
                    RegionClipping = true,
                    ArrangementLinearCoplanarPairs = linear,
                    ArrangementLinearProxyCostRatio = 0,
                    EnableEarlyPieceBudgetCheck = true,
                    MaxPieces = refuseCap
                };
                Assert.False(baseRefuse.Compute());
                Assert.Equal(Status.BudgetExceeded, baseRefuse.Status);
                long baseBound = baseRefuse.Counts["piece_lower_bound"];
                Assert.InRange(baseBound, refuseCap + 1, baseExact);
                Assert.False(baseRefuse.PhaseMilliseconds.ContainsKey("merge.crossings"));

                bool prevSerial = gParallel.SerialOnThisThread;
                int prevOrder = gParallel.SerialOrderOnThisThread;
                try {
                    foreach (int order in new[] { 0, -1 }) {
                        gParallel.SerialOnThisThread = true;
                        gParallel.SerialOrderOnThisThread = order;
                        var serRefuse = new ExactMeshBoolean(baseInputs, Ops.Union) {
                            RegionClipping = true,
                            ArrangementLinearCoplanarPairs = linear,
                            ArrangementLinearProxyCostRatio = 0,
                            EnableEarlyPieceBudgetCheck = true,
                            MaxPieces = refuseCap
                        };
                        Assert.False(serRefuse.Compute());
                        Assert.Equal(Status.BudgetExceeded, serRefuse.Status);
                        Assert.Equal(baseBound, serRefuse.Counts["piece_lower_bound"]);

                        var serAccept = new ExactMeshBoolean(baseInputs, Ops.Union) {
                            RegionClipping = true,
                            ArrangementLinearCoplanarPairs = linear,
                            ArrangementLinearProxyCostRatio = 0,
                            EnableEarlyPieceBudgetCheck = true,
                            MaxPieces = baseExact
                        };
                        Assert.True(serAccept.Compute(), serAccept.Error);
                        Assert.Equal("", Invariance.Difference(baseFree.Result, serAccept.Result));
                    }
                } finally {
                    gParallel.SerialOrderOnThisThread = prevOrder;
                    gParallel.SerialOnThisThread = prevSerial;
                }
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void RegionClipping_EarlyBudget_SimilarityAllInvariance(string name)
        {
            Similarity sim = Similarity.ByName(name);
            DMesh3 boxA = FineBox(0.1, 0.1, -1.0, 0.9, 0.9, 0.0, 4);
            DMesh3 boxB = Box(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            DMesh3 pin = Box(0.25, 0.25, -0.5, 0.75, 0.75, 0.5);
            var baseInputs = new List<DMesh3> { boxA, boxB, pin };
            var xInputs = baseInputs.Select(m => Invariance.Transformed(m, sim)).ToList();

            foreach (bool linear in new[] { false, true }) {
                var xFree = new ExactMeshBoolean(xInputs, Ops.Union) {
                    RegionClipping = true,
                    ArrangementLinearCoplanarPairs = linear,
                    ArrangementLinearProxyCostRatio = 0,
                    EnableEarlyPieceBudgetCheck = false
                };
                Assert.True(xFree.Compute(), $"{sim.Name} linear={linear}: {xFree.Error}");
                long xExact = xFree.Counts["predicted_pieces"];

                long refuseCap = xExact / 2;
                var xRefuse = new ExactMeshBoolean(xInputs, Ops.Union) {
                    RegionClipping = true,
                    ArrangementLinearCoplanarPairs = linear,
                    ArrangementLinearProxyCostRatio = 0,
                    EnableEarlyPieceBudgetCheck = true,
                    MaxPieces = refuseCap
                };
                Assert.False(xRefuse.Compute());
                Assert.Equal(Status.BudgetExceeded, xRefuse.Status);
                Assert.True(xRefuse.Counts.TryGetValue("piece_lower_bound", out long xBound),
                    $"{sim.Name} linear={linear}: expected early refusal at cap {refuseCap}");
                Assert.InRange(xBound, refuseCap + 1, xExact);
                Assert.False(xRefuse.PhaseMilliseconds.ContainsKey("merge.crossings"));

                var xAccept = new ExactMeshBoolean(xInputs, Ops.Union) {
                    RegionClipping = true,
                    ArrangementLinearCoplanarPairs = linear,
                    ArrangementLinearProxyCostRatio = 0,
                    EnableEarlyPieceBudgetCheck = true,
                    MaxPieces = xExact
                };
                Assert.True(xAccept.Compute(), $"{sim.Name} linear={linear}: {xAccept.Error}");
                ResultChecks.AssertClean(xAccept.Result);
                Assert.False(xAccept.Counts.ContainsKey("piece_lower_bound"));
                Assert.Equal("", Invariance.Difference(xFree.Result, xAccept.Result));

                if (sim.IsExact) {
                    var baseFree = new ExactMeshBoolean(baseInputs, Ops.Union) {
                        RegionClipping = true,
                        ArrangementLinearCoplanarPairs = linear,
                        ArrangementLinearProxyCostRatio = 0,
                        EnableEarlyPieceBudgetCheck = false
                    };
                    Assert.True(baseFree.Compute(), baseFree.Error);
                    long baseExact = baseFree.Counts["predicted_pieces"];
                    var baseRefuse = new ExactMeshBoolean(baseInputs, Ops.Union) {
                        RegionClipping = true,
                        ArrangementLinearCoplanarPairs = linear,
                        ArrangementLinearProxyCostRatio = 0,
                        EnableEarlyPieceBudgetCheck = true,
                        MaxPieces = baseExact / 2
                    };
                    Assert.False(baseRefuse.Compute());
                    Assert.Equal(baseExact, xExact);
                    Assert.Equal(baseRefuse.Counts["piece_lower_bound"], xBound);
                    Assert.Equal("", Invariance.Difference(baseFree.Result, Invariance.MappedBack(xAccept.Result, sim)));
                }
            }
        }

        [Fact]
        public void RegionClipping_EarlyBudget_KillsNonCoplanarGhostMisclass_CornerRemoval_AndUnDeduplicatedCounts()
        {
            // (1) Non-coplanar segments emitted by flat-masked faces (Line = 4 * ui, kk = -1):
            //     A subdivided box (flatMask[ui] != 0 on every face) cuts transversely through a slab.
            //     Must NOT classify non-coplanar segments as ghosts (kills mutating (s.Line & 3) - 1 -> s.Line & 3).
            DMesh3 cutter = FineBox(0.25, 0.25, -0.3, 1.75, 1.75, 1.3, 4); // every face is 4x4 grid (flatMask != 0); z=0,1 cut across vertical faces
            DMesh3 slab = Box(0.0, 0.0, 0.0, 2.0, 2.0, 1.0);
            var ncInputs = new List<DMesh3> { slab, cutter };
            var ncBase = new ExactMeshBoolean(ncInputs, Ops.Union) {
                RegionClipping = true,
                ArrangementLinearCoplanarPairs = false,
                EnableEarlyPieceBudgetCheck = false
            };
            Assert.True(ncBase.Compute(), ncBase.Error);
            ResultChecks.AssertClean(ncBase.Result);
            long ncExact = ncBase.Counts["predicted_pieces"];

            // slab has 12 tris, cutter has 192 tris -> 204 source tris; transverse cut adds distinct non-coplanar endpoints on both meshes.
            long ncCap = 240; // strictly above source count (204), strictly below L_rc
            var ncEarly = new ExactMeshBoolean(ncInputs, Ops.Union) {
                RegionClipping = true,
                ArrangementLinearCoplanarPairs = false,
                EnableEarlyPieceBudgetCheck = true,
                MaxPieces = ncCap
            };
            Assert.False(ncEarly.Compute());
            Assert.Equal(Status.BudgetExceeded, ncEarly.Status);
            Assert.True(ncEarly.Counts.TryGetValue("piece_lower_bound", out long ncBound),
                "expected non-coplanar endpoints from flat-masked faces to certify early refusal");
            Assert.InRange(ncBound, ncCap + 1, ncExact);
            Assert.False(ncEarly.PhaseMilliseconds.ContainsKey("merge.crossings"));

            // (2) Corner removal (kills omitting known.Remove(Canonical(t.Corners[k]))):
            //     Two overlapping boxes sharing corners (0,0,0), (0,0,1), (0.5,0,0), etc., where intersection segments
            //     end directly on triangles' own corners. At MaxPieces == exact, omitting corner removal pushes L_rc > exact!
            DMesh3 cornerA = Box(0, 0, 0, 1, 1, 1);
            DMesh3 cornerB = Box(0, 0, 0, 0.5, 0.5, 1.5);

            var cornerBase = new ExactMeshBoolean(cornerA, cornerB, Ops.Union) { RegionClipping = true };
            Assert.True(cornerBase.Compute(), cornerBase.Error);
            ResultChecks.AssertClean(cornerBase.Result);
            long cornerExact = cornerBase.Counts["predicted_pieces"];

            var cornerAtExact = new ExactMeshBoolean(cornerA, cornerB, Ops.Union) {
                RegionClipping = true,
                EnableEarlyPieceBudgetCheck = true,
                MaxPieces = cornerExact
            };
            Assert.True(cornerAtExact.Compute(), $"must accept at exact cap {cornerExact}: {cornerAtExact.Error}");
            Assert.Equal(cornerExact, cornerAtExact.Counts["predicted_pieces"]);
            Assert.False(cornerAtExact.Counts.ContainsKey("piece_lower_bound"));
            ResultChecks.AssertClean(cornerAtExact.Result);
            Assert.Equal("", Invariance.Difference(cornerBase.Result, cornerAtExact.Result));

            // (3) Deduplicated canonical set (kills counting |Points| + |Segments| instead of HashSet deduplication):
            //     Two overlapping boxes share coplanar faces and non-coplanar cuts where multiple segments share vertices,
            //     so 1 + |Points| + |RealSegments| > exact on touched faces while the deduplicated L_rc <= exact.
            DMesh3 b1 = Box(0, 0, 0, 2, 2, 1);
            DMesh3 b2 = Box(0.5, 0.5, 0, 1.5, 1.5, 2);
            var dupBase = new ExactMeshBoolean(b1, b2, Ops.Union) {
                RegionClipping = true,
                ArrangementLinearCoplanarPairs = false
            };
            Assert.True(dupBase.Compute(), dupBase.Error);
            ResultChecks.AssertClean(dupBase.Result);
            long dupExact = dupBase.Counts["predicted_pieces"];

            var dupAtExact = new ExactMeshBoolean(b1, b2, Ops.Union) {
                RegionClipping = true,
                ArrangementLinearCoplanarPairs = false,
                EnableEarlyPieceBudgetCheck = true,
                MaxPieces = dupExact
            };
            Assert.True(dupAtExact.Compute(), $"must accept at exact cap {dupExact}: {dupAtExact.Error}");
            Assert.Equal(dupExact, dupAtExact.Counts["predicted_pieces"]);
            Assert.False(dupAtExact.Counts.ContainsKey("piece_lower_bound"));
            Assert.Equal("", Invariance.Difference(dupBase.Result, dupAtExact.Result));

            // (4) Pure t.Points (vertex-on-face touch with zero segments on the touched face):
            //     Box corner (1, 1, 1) lies strictly inside the tetrahedron face x + y + z = 3 (12 + 4 = 16 source tris,
            //     1 interior point in t.Points, 0 segments -> L_rc == 17). Kills mutating `if (t.Points.Count > 0)` to false.
            var tet = new DMesh3();
            int p0 = tet.AppendVertex(new Vector3d(3, 0, 0));
            int p1 = tet.AppendVertex(new Vector3d(0, 3, 0));
            int p2 = tet.AppendVertex(new Vector3d(0, 0, 3));
            int p3 = tet.AppendVertex(new Vector3d(3, 3, 3));
            tet.AppendTriangle(p0, p2, p1);
            tet.AppendTriangle(p0, p1, p3);
            tet.AppendTriangle(p1, p2, p3);
            tet.AppendTriangle(p2, p0, p3);
            var ptTouchArr = new ExactMeshArrangement(new List<DMesh3> { Box(0, 0, 0, 1, 1, 1), tet }) {
                SelfIntersections = true,
                RegionClipping = true,
                EnableEarlyPieceBudgetCheck = true,
                MaxPieces = 16
            };
            ptTouchArr.Compute();
            Assert.Equal(ExactMeshArrangement.StopReason.Budget, ptTouchArr.Stopped);
            Assert.Equal(17, ptTouchArr.PieceLowerBound);
            Assert.False(ptTouchArr.HasPiecePrediction);
            Assert.DoesNotContain("merge.crossings", ptTouchArr.PhaseMilliseconds.Keys);

            // (5) Non-embedded region (regionClipped[RegionOf[ui]] == false, flatMask[ui] != 0):
            //     Two overlapping subdivided boxes in mesh 0 on z = 0 make the flat-masked z = 0 regions non-embedded.
            //     Mesh 1 is a single tetrahedron whose base on z = 0 is one triangle (no flat edges on mesh 1),
            //     so every flat-edge clip onto mesh 1's base comes from a non-embedded region and MUST NOT be
            //     treated as a ghost. Comparing RegionClipping=true against RegionClipping=false at the tight
            //     lower-bound threshold kills dropping `&& regionClipped[RegionOf[ui]]` in is_ghost_segment.
            DMesh3 sheetA = FineBox(0.1, 0.1, -1.0, 0.9, 0.9, 0.0, 4);
            MeshEditor.Append(sheetA, FineBox(0.3, 0.3, -1.0, 0.7, 0.7, 0.0, 2)); // overlaps sheetA on z = 0 -> non-embedded!
            var sheetB = new DMesh3();
            int sb0 = sheetB.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int sb1 = sheetB.AppendVertex(new Vector3d(3.0, 0.0, 0.0));
            int sb2 = sheetB.AppendVertex(new Vector3d(0.0, 3.0, 0.0));
            int sb3 = sheetB.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            sheetB.AppendTriangle(sb0, sb2, sb1); // single base triangle on z = 0 containing [0.1, 0.9]^2
            sheetB.AppendTriangle(sb0, sb1, sb3);
            sheetB.AppendTriangle(sb1, sb2, sb3);
            sheetB.AppendTriangle(sb2, sb0, sb3);
            var nonEmbInputs = new List<DMesh3> { sheetA, sheetB };
            var neNoRc = new ExactMeshArrangement(nonEmbInputs) {
                SelfIntersections = true,
                RegionClipping = false,
                LinearCoplanarPairs = false,
                EnableEarlyPieceBudgetCheck = false
            };
            neNoRc.Compute();
            var neBase = new ExactMeshArrangement(nonEmbInputs) {
                SelfIntersections = true,
                RegionClipping = true,
                LinearCoplanarPairs = false,
                EnableEarlyPieceBudgetCheck = false
            };
            neBase.Compute();
            long neExact = neBase.PredictedPieces;
            Assert.Equal(neNoRc.PredictedPieces, neExact);
            Assert.Equal(neNoRc.Output.Count, neBase.Output.Count);

            var neAtExact = new ExactMeshArrangement(nonEmbInputs) {
                SelfIntersections = true,
                RegionClipping = true,
                LinearCoplanarPairs = false,
                EnableEarlyPieceBudgetCheck = true,
                MaxPieces = neExact
            };
            neAtExact.Compute();
            Assert.Equal(ExactMeshArrangement.StopReason.None, neAtExact.Stopped);
            Assert.Equal(neExact, neAtExact.PredictedPieces);
            Assert.Equal(neBase.Output.Count, neAtExact.Output.Count);

            // Binary-search L_noRc (all segments counted) on RegionClipping=false, then verify RegionClipping=true
            // produces the exact same early refusal at MaxPieces = lNoRc - 1 (non-embedded flat edges are NOT ghosts).
            long loNe = neNoRc.Triangles.Count, hiNe = neExact;
            while (loNe < hiNe) {
                long mid = loNe + (hiNe - loNe) / 2;
                var probe = new ExactMeshArrangement(nonEmbInputs) {
                    SelfIntersections = true,
                    RegionClipping = false,
                    LinearCoplanarPairs = false,
                    EnableEarlyPieceBudgetCheck = true,
                    MaxPieces = mid
                };
                probe.Compute();
                bool early = probe.Stopped == ExactMeshArrangement.StopReason.Budget
                    && !probe.HasPiecePrediction
                    && !probe.PhaseMilliseconds.ContainsKey("merge.crossings");
                if (early)
                    loNe = mid + 1;
                else
                    hiNe = mid;
            }
            long lNoRc = loNe;
            Assert.True(lNoRc > neNoRc.Triangles.Count + 20, $"expected interior flat-edge vertices in L_noRc={lNoRc}");

            var neEarly = new ExactMeshArrangement(nonEmbInputs) {
                SelfIntersections = true,
                RegionClipping = true,
                LinearCoplanarPairs = false,
                EnableEarlyPieceBudgetCheck = true,
                MaxPieces = lNoRc - 1
            };
            neEarly.Compute();
            Assert.Equal(ExactMeshArrangement.StopReason.Budget, neEarly.Stopped);
            Assert.Equal(lNoRc, neEarly.PieceLowerBound);
            Assert.False(neEarly.HasPiecePrediction);
            Assert.DoesNotContain("merge.crossings", neEarly.PhaseMilliseconds.Keys);
        }
    }
}
