using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

// Coupled rounding of ExactMeshPartition: this file holds the settings, the pipeline and the coupled phase. Further parts:
//   ExactMeshPartitionCoupledRounding.State.cs: the state of the coupled complex
//   ExactMeshPartitionCoupledRounding.Defects.cs: unrounded shells, local defects, swept tunnels and the nesting audit
//   ExactMeshPartitionCoupledRounding.Moves.cs: collapses and vertex moves of the coupled phase
namespace g3
{
    public sealed partial class ExactMeshPartition
    {
        /// <summary>
        /// Enables complex-aware coupled multi-sheet rounding escalation (default <c>true</c>).
        /// Escalation starts only when the baseline Policy R2 pass (plus optional thin-cell absorption) is not
        /// <see cref="RoundingClean"/>, and replaces the baseline output only when the escalated result passes all
        /// exact certification gates (global audit, rounded orientations, unrounded shell volume sign, exact
        /// cross-material nesting, swept-tetrahedron anti-tunneling, and vertex drift bounds). Setting this property
        /// to <c>false</c> disables escalation and restores the previous baseline-only behavior bit-for-bit.
        /// On escalation success, <see cref="SharedThreeWitnesses"/> is empty (and <c>partition_shared3_witnesses</c>
        /// is not recorded) while internal <c>MaxRoundingBound</c> retains the baseline Policy R2 bound (escalation
        /// enforces the same per-vertex drift bound). When escalation runs and fails to certify a clean complex, the
        /// baseline outputs, witnesses, status, and error are preserved unchanged while diagnostic
        /// <c>partition_coupled_*</c> counts and the <c>coupled_escalation</c> phase timer record the attempt.
        /// </summary>
        public bool EnableCoupledEscalation { get; set; } = true;

        internal bool ForceEscalationBuildFailureForTest { get; set; }

        RoundingSheetSnapshot lastEscSnap;

        sealed class RoundingSheetSnapshot
        {
            public List<Index2i> SheetKeys;
            public List<Index3i>[] SheetExactTris;
            public List<Index3i>[] SheetGlobalTris;
            public List<int>[] SheetSources;
            public List<bool>[] SheetFlipped;
            public Vector3d[] OrigPos;
            public int[] VertComp;
            public double[] CompMaxAbs;
            public double[] CompDiag;
            public double[] AreaDiag;
            public double[] SheetFloor;
        }

        // ==================== Exact Dyadic Det3 & Incremental Shell Volume (uses g3.ExactDyadic) ====================

        static void track_min_exp(double v, ref int minExp, ref bool any)
        {
            if (v == 0.0) return;
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            if (!m.IsZero) {
                if (!any || e < minExp) minExp = e;
                any = true;
            }
        }

        static BigInteger to_int_at_exp(double v, int minExp)
        {
            if (v == 0.0) return BigInteger.Zero;
            ExactPoint3.Decompose(v, out BigInteger m, out int e);
            if (m.IsZero) return BigInteger.Zero;
            return m << (e - minExp);
        }

        // Exact det(a - o, b - o, c - o) = (c - o) . ((a - o) x (b - o)) as g3.ExactDyadic, matching ExactPredicates.VolumeSign.
        internal static ExactDyadic det3_exact_dyadic(Vector3d a, Vector3d b, Vector3d c, Vector3d o)
        {
            if ((a.x == b.x && a.y == b.y && a.z == b.z) ||
                (b.x == c.x && b.y == c.y && b.z == c.z) ||
                (c.x == a.x && c.y == a.y && c.z == a.z))
                return ExactDyadic.Zero;

            int minExp = 0;
            bool any = false;
            track_min_exp(a.x, ref minExp, ref any); track_min_exp(a.y, ref minExp, ref any); track_min_exp(a.z, ref minExp, ref any);
            track_min_exp(b.x, ref minExp, ref any); track_min_exp(b.y, ref minExp, ref any); track_min_exp(b.z, ref minExp, ref any);
            track_min_exp(c.x, ref minExp, ref any); track_min_exp(c.y, ref minExp, ref any); track_min_exp(c.z, ref minExp, ref any);
            track_min_exp(o.x, ref minExp, ref any); track_min_exp(o.y, ref minExp, ref any); track_min_exp(o.z, ref minExp, ref any);
            if (!any) return ExactDyadic.Zero;

            BigInteger ox = to_int_at_exp(o.x, minExp), oy = to_int_at_exp(o.y, minExp), oz = to_int_at_exp(o.z, minExp);
            BigInteger ux = to_int_at_exp(a.x, minExp) - ox, uy = to_int_at_exp(a.y, minExp) - oy, uz = to_int_at_exp(a.z, minExp) - oz;
            BigInteger vx = to_int_at_exp(b.x, minExp) - ox, vy = to_int_at_exp(b.y, minExp) - oy, vz = to_int_at_exp(b.z, minExp) - oz;
            BigInteger wx = to_int_at_exp(c.x, minExp) - ox, wy = to_int_at_exp(c.y, minExp) - oy, wz = to_int_at_exp(c.z, minExp) - oz;

            BigInteger det = wx * (uy * vz - uz * vy) + wy * (uz * vx - ux * vz) + wz * (ux * vy - uy * vx);
            return det.IsZero ? ExactDyadic.Zero : new ExactDyadic(det, 3 * minExp);
        }

        [MethodImpl(JitHints.Optimize)]
        static ExactInterval tri_vol6_interval(Vector3d a, Vector3d b, Vector3d c, Vector3d o)
        {
            if ((a.x == b.x && a.y == b.y && a.z == b.z) ||
                (b.x == c.x && b.y == c.y && b.z == c.z) ||
                (c.x == a.x && c.y == a.y && c.z == a.z))
                return new ExactInterval(0.0, 0.0);
            ExactInterval ux = ExactInterval.Of(a.x) - ExactInterval.Of(o.x);
            ExactInterval uy = ExactInterval.Of(a.y) - ExactInterval.Of(o.y);
            ExactInterval uz = ExactInterval.Of(a.z) - ExactInterval.Of(o.z);
            ExactInterval vx = ExactInterval.Of(b.x) - ExactInterval.Of(o.x);
            ExactInterval vy = ExactInterval.Of(b.y) - ExactInterval.Of(o.y);
            ExactInterval vz = ExactInterval.Of(b.z) - ExactInterval.Of(o.z);
            ExactInterval wx = ExactInterval.Of(c.x) - ExactInterval.Of(o.x);
            ExactInterval wy = ExactInterval.Of(c.y) - ExactInterval.Of(o.y);
            ExactInterval wz = ExactInterval.Of(c.z) - ExactInterval.Of(o.z);
            return wx * (uy * vz - uz * vy) + wy * (uz * vx - ux * vz) + wz * (ux * vy - uy * vx);
        }

        // ==================== Lexicographic Defect Tuple & Shell Data Model ====================

        internal struct DefectTuple
        {
            public int InvShells;
            public int Shared3;
            public int Crossings;
            public int Degen;

            public bool IsZero { get { return InvShells == 0 && Shared3 == 0 && Crossings == 0 && Degen == 0; } }

            public bool IsStrictlyBetterThan(DefectTuple other)
            {
                if (InvShells != other.InvShells) return InvShells < other.InvShells;
                if (Shared3 != other.Shared3) return Shared3 < other.Shared3;
                if (Crossings != other.Crossings) return Crossings < other.Crossings;
                return Degen < other.Degen;
            }
        }

        internal sealed class CoupledShell
        {
            public int MaterialId;
            public int ExpectedSign;    // Ground truth from exact unrounded arrangement (+1 outer, -1 cavity)
            public List<int> FlatTris;  // Active complex triangle indices belonging to this shell
            public List<int> SortedVerts;
            public int LiveTriCount;
            public Vector3d Origin;     // Fixed translation origin for interval & exact incremental 6*V
            public Dictionary<int, List<int>> VertToTris; // O(deg) star lookup per vertex in this shell
            public ExactInterval VolInterval;
            public ExactDyadic ExactVol6;
            public bool HasExactVol6;
        }

        // ==================== Entry Point for Internal Coupled Rounding Escalation ====================

        [MethodImpl(JitHints.Optimize)]
        bool run_coupled_rounding_pipeline(
            ExactMeshArrangement arr,
            List<Index2i> sheetKeys,
            List<Index3i>[] sheetExactTris,
            List<Index3i>[] sheetGlobalTris,
            List<int>[] sheetSources,
            List<bool>[] sheetFlipped,
            Vector3d[] origPos,
            int[] vertComp,
            double[] compMaxAbs,
            double[] compDiag,
            double[] areaDiag,
            out Vector3d[] outPos,
            out Index3i[] outTris,
            out int[] outSheets,
            out TriangleProvenance[] outProv,
            out bool isClean,
            out List<SharedThreeHit> sharedThreeHits)
        {
            outPos = origPos;
            outTris = new Index3i[0];
            outSheets = new int[0];
            outProv = null;
            isClean = false;
            sharedThreeHits = new List<SharedThreeHit>();

            if (is_coupled_cancelled()) return cancelled();

            int numSheets = sheetKeys.Count;
            var allTris = new List<Index3i>();
            var allExactTris = new List<Index3i>();
            var allSheets = new List<int>();
            var allProv = TrackFaceProvenance ? new List<TriangleProvenance>() : null;
            for (int s = 0; s < numSheets; ++s) {
                var gTris = sheetGlobalTris[s];
                var eTris = sheetExactTris[s];
                for (int i = 0; i < gTris.Count; ++i) {
                    allTris.Add(gTris[i]);
                    allExactTris.Add(eTris[i]);
                    allSheets.Add(s);
                    if (TrackFaceProvenance)
                        allProv.Add(provenance_of(arr, sheetSources[s][i], sheetFlipped[s][i]));
                }
            }

            // (#2205: the arrangement point of each global vertex id, for the exact fans of the certification)
            var globalToExact = new int[origPos.Length];
            for (int i = 0; i < allTris.Count; ++i) {
                globalToExact[allTris[i].a] = allExactTris[i].a;
                globalToExact[allTris[i].b] = allExactTris[i].b;
                globalToExact[allTris[i].c] = allExactTris[i].c;
            }

            int[] shellBack, shellFront;
            List<CoupledShell> shells = build_unrounded_ground_truth_shells(
                arr, allExactTris, allTris, allSheets, sheetKeys, out shellBack, out shellFront);

            // Propagate enclosing outer-shell compDiag onto nested cavity shells of the same material for the
            // 1e-12 * diag^2 area floor (matching MeshRobustRepair.NotCleanReason) while keeping CompDiag immutable.
            double[] effCompDiag = (double[])areaDiag.Clone();
            propagate_enclosing_cavity_diags(shells, allTris, origPos, vertComp, compDiag, effCompDiag);

            var state = new CoupledComplexState {
                Owner = this,
                Pos = (Vector3d[])origPos.Clone(),
                OrigPos = (Vector3d[])origPos.Clone(),
                VComp = (int[])vertComp.Clone(),
                CompMaxAbs = (double[])compMaxAbs.Clone(),
                CompDiag = (double[])compDiag.Clone(),
                AreaDiag = effCompDiag,
                MergedVerts = new List<int>[origPos.Length],
                ExactFans = new ExactComplexFans(arr, globalToExact, allTris.ToArray(), allSheets.ToArray(), sheetKeys),
                Tris = allTris.ToArray(),
                Sheets = allSheets.ToArray(),
                Prov = allProv != null ? allProv.ToArray() : null,
                SheetKeys = sheetKeys,
                ShellBack = shellBack,
                ShellFront = shellFront,
                Shells = shells
            };
            state.ExactFans.Merged = state.MergedVerts;
            state.RebuildAdjacencyAndTree();

            List<int> degenTris;
            List<Index2i> crossingPairs;
            audit_global(state.Pos, state.Tris, state.Sheets, sheetKeys, state.VComp, state.AreaDiag, crossingMemory,
                out degenTris, out crossingPairs, out sharedThreeHits);
            List<int> invShells = find_inverted_shells(state);

            // Phase A: Resolve genuinely exact defects first (inverted shells, crossings, exact collinearities).
            if (invShells.Count > 0 || crossingPairs.Count > 0 || has_any_exact_degen(state, degenTris)) {
                run_coupled_phase(state, includeAreaFloor: false, maxPasses: 4);
                if (is_coupled_cancelled()) return cancelled();
            }

            // Phase B: Complex-aware edge collapses on area-floor slivers (refuses shared=3, crossings, inversion, tunneling).
            drain_complex_aware_collapses(state);
            if (is_coupled_cancelled()) return cancelled();

            // Phase C: Full-audit residual resolution (1V/2V discrete coupled moves followed by collapse drain).
            // Across all 952 DevSet276 + BlindSet200 runs, 0/139 escalated solves required a second outer iteration.
            audit_global(state.Pos, state.Tris, state.Sheets, sheetKeys, state.VComp, state.AreaDiag, crossingMemory,
                out degenTris, out crossingPairs, out sharedThreeHits);
            invShells = find_inverted_shells(state);
            if (degenTris.Count > 0 || crossingPairs.Count > 0 || sharedThreeHits.Count > 0 || invShells.Count > 0) {
                run_coupled_phase(state, includeAreaFloor: true, maxPasses: 3);
                if (is_coupled_cancelled()) return cancelled();
                drain_complex_aware_collapses(state);
                if (is_coupled_cancelled()) return cancelled();
            }
            if (is_coupled_cancelled()) return cancelled();

            inc_count("partition_coupled_joint_evals", state.TotalJointEvals);
            inc_count("partition_coupled_joint_probes", state.TotalJointProbes);
            inc_count("partition_coupled_collapses", state.TotalCollapses);
            inc_count("partition_coupled_collapse_attempts", state.TotalCollapseAttempts);
            inc_count("partition_coupled_1v_moves", state.TotalSingleMoves);
            inc_count("partition_coupled_2v_moves", state.TotalPairMoves);
            inc_count("partition_coupled_antitunnel_rejects", state.AntiTunnelRejects);
            inc_count("partition_coupled_shell_vol_tris", state.TotalShellVolTriEvals);

            outPos = state.Pos;
            outTris = state.Tris;
            outSheets = state.Sheets;
            outProv = state.Prov;
            isClean = certify_final_coupled_state(state, sheetKeys, out sharedThreeHits);
            return true;
        }

        // Final independent exact certification gate (global audit, Layer 2 rounded orientations, fresh unrounded
        // shell volume signs ignoring the incremental cache, cross-material nesting, and hard-cap vertex drift bounds).
        internal bool TestCertifyFinalCoupledState(
            CoupledComplexState state, List<Index2i> sheetKeys, out int sharedThreeCount)
        {
            bool ok = certify_final_coupled_state(state, sheetKeys, out List<SharedThreeHit> hits);
            sharedThreeCount = hits != null ? hits.Count : 0;
            return ok;
        }

        bool certify_final_coupled_state(
            CoupledComplexState state, List<Index2i> sheetKeys, out List<SharedThreeHit> sharedThreeHits)
        {
            List<int> degenTris;
            List<Index2i> crossingPairs;
            audit_global(state.Pos, state.Tris, state.Sheets, sheetKeys, state.VComp, state.AreaDiag, crossingMemory,
                out degenTris, out crossingPairs, out sharedThreeHits);
            audit_rounded_orientations(state.Pos, state.Tris, state.Sheets, sheetKeys, state.ExactFans,
                out lastInvertedMaterials, out lastInvertedShellBoxes, out _, out _, out lastPinchBoxes);
            List<int> finalInvShells = find_inverted_shells_fresh(state);

            bool crossNestOk = true;
            if (degenTris.Count == 0 && crossingPairs.Count == 0 && sharedThreeHits.Count == 0
                && lastInvertedMaterials.Count == 0 && finalInvShells.Count == 0) {
                crossNestOk = audit_cross_material_nesting(state.Pos, state.Tris, state.Sheets, sheetKeys);
                if (!crossNestOk)
                    inc_count("partition_coupled_nesting_violations");
            }

            // Hard-cap displacement audit over all active vertices (Reference Rule over MergedVerts).
            bool boundsOk = true;
            var usedVerts = new bool[state.Pos.Length];
            for (int ti = 0; ti < state.Tris.Length; ++ti) {
                Index3i t = state.Tris[ti];
                usedVerts[t.a] = true; usedVerts[t.b] = true; usedVerts[t.c] = true;
            }
            for (int gv = 0; gv < state.Pos.Length; ++gv) {
                if (usedVerts[gv] && !state.WithinBounds(gv, state.Pos[gv])) { boundsOk = false; break; }
            }

            return degenTris.Count == 0 && crossingPairs.Count == 0 && sharedThreeHits.Count == 0
                && lastInvertedMaterials.Count == 0 && finalInvShells.Count == 0 && crossNestOk && boundsOk;
        }

        static List<int> collect_sorted_materials(List<Index2i> sheetKeys)
        {
            var matList = new List<int>();
            for (int s = 0; s < sheetKeys.Count; ++s) {
                if (sheetKeys[s].a > 0) add_sorted_unique(matList, sheetKeys[s].a);
                if (sheetKeys[s].b > 0) add_sorted_unique(matList, sheetKeys[s].b);
            }
            return matList;
        }

        static void propagate_enclosing_cavity_diags(
            List<CoupledShell> shells, List<Index3i> allTris, Vector3d[] origPos, int[] vertComp,
            double[] compDiag, double[] effCompDiag)
        {
            int nS = shells.Count;
            if (nS <= 1) return;
            var shBoxes = new AxisAlignedBox3d[nS];
            var shComp = new int[nS];
            for (int s = 0; s < nS; ++s) {
                var sh = shells[s];
                shBoxes[s] = AxisAlignedBox3d.Empty;
                shComp[s] = -1;
                for (int k = 0; k < sh.FlatTris.Count; ++k) {
                    Index3i t = allTris[sh.FlatTris[k]];
                    if (shComp[s] < 0) shComp[s] = vertComp[t.a];
                    shBoxes[s].Contain(origPos[t.a]);
                    shBoxes[s].Contain(origPos[t.b]);
                    shBoxes[s].Contain(origPos[t.c]);
                }
            }
            for (int c = 0; c < nS; ++c) {
                if (shells[c].ExpectedSign >= 0 || shComp[c] < 0) continue;
                int mat = shells[c].MaterialId, cc = shComp[c];
                for (int o = 0; o < nS; ++o) {
                    if (o == c || shells[o].ExpectedSign <= 0 || shells[o].MaterialId != mat || shComp[o] < 0) continue;
                    double outerDiag = compDiag[shComp[o]];
                    if (boxes_intersect(shBoxes[o], shBoxes[c]) && outerDiag > effCompDiag[cc])
                        effCompDiag[cc] = outerDiag;
                }
            }
        }

        bool is_coupled_cancelled() { return Cancellation.IsCancellationRequested; }

        // ==================== Phase Driver (1V + Coupled 2V Discrete Joint Stage) ====================

        bool run_coupled_phase(CoupledComplexState state, bool includeAreaFloor, int maxPasses)
        {
            bool anyChangedOverall = false;
            var blockerVerts = new List<int>();
            var blockerPairs = new List<Index2i>();
            int coupledRoundsUsed = 0;

            for (int pass = 0; pass < maxPasses; ++pass) {
                if (is_coupled_cancelled()) return anyChangedOverall;

                List<int> degenTris; List<Index2i> crossingPairs; List<SharedThreeHit> s3Hits;
                audit_global(state.Pos, state.Tris, state.Sheets, state.SheetKeys, state.VComp, state.AreaDiag, crossingMemory,
                    out degenTris, out crossingPairs, out s3Hits);
                List<int> invShells = find_inverted_shells(state);

                var activeDegens = new List<int>();
                for (int i = 0; i < degenTris.Count; ++i)
                    if (is_tri_degen_mode(state, degenTris[i], includeAreaFloor))
                        activeDegens.Add(degenTris[i]);

                if (invShells.Count == 0 && crossingPairs.Count == 0 && activeDegens.Count == 0)
                    break;

                var activeVerts = new List<int>();
                var defectVertSet = new HashSet<int>();
                void AddDefectVert(int vid) { if (defectVertSet.Add(vid)) activeVerts.Add(vid); }

                for (int i = 0; i < invShells.Count; ++i) {
                    var sv = state.Shells[invShells[i]].SortedVerts;
                    for (int k = 0; k < sv.Count; ++k) AddDefectVert(sv[k]);
                }
                for (int i = 0; i < activeDegens.Count; ++i) {
                    Index3i t = state.Tris[activeDegens[i]];
                    AddDefectVert(t.a); AddDefectVert(t.b); AddDefectVert(t.c);
                }
                for (int i = 0; i < crossingPairs.Count; ++i) {
                    Index3i ta = state.Tris[crossingPairs[i].a], tb = state.Tris[crossingPairs[i].b];
                    AddDefectVert(ta.a); AddDefectVert(ta.b); AddDefectVert(ta.c);
                    AddDefectVert(tb.a); AddDefectVert(tb.b); AddDefectVert(tb.c);
                }
                if (pass > 0)
                    for (int i = 0; i < blockerVerts.Count; ++i) AddDefectVert(blockerVerts[i]);

                // Strict total order on distinct vertex IDs by (VertShells[v].Count, v).
                activeVerts.Sort((a, b) => {
                    int c = state.VertShells[a].Count.CompareTo(state.VertShells[b].Count);
                    return c != 0 ? c : a.CompareTo(b);
                });

                blockerPairs.Clear();
                bool anyMovedThisPass = false;
                for (int vi = 0; vi < activeVerts.Count; ++vi) {
                    if (is_coupled_cancelled()) return anyChangedOverall;
                    if (state.TotalSingleEvals >= CoupledComplexState.MaxTotalSingleEvals) break;
                    if (try_move_single_vertex_discrete(state, activeVerts[vi], includeAreaFloor, blockerVerts, blockerPairs)) {
                        anyMovedThisPass = true;
                        anyChangedOverall = true;
                        state.TotalSingleMoves++;
                    }
                }

                // Coupled 2-vertex 26x26 discrete joint_stage (multi-material analogue of #1465).
                if ((!anyMovedThisPass || pass >= 1) && coupledRoundsUsed < 3
                    && state.TotalJointEvals < CoupledComplexState.MaxTotalJointEvals
                    && state.TotalJointProbes < CoupledComplexState.MaxTotalJointProbes) {
                    audit_global(state.Pos, state.Tris, state.Sheets, state.SheetKeys, state.VComp, state.AreaDiag, crossingMemory,
                        out degenTris, out crossingPairs, out s3Hits);
                    invShells = find_inverted_shells(state);
                    activeDegens.Clear();
                    for (int i = 0; i < degenTris.Count; ++i)
                        if (is_tri_degen_mode(state, degenTris[i], includeAreaFloor))
                            activeDegens.Add(degenTris[i]);

                    if (invShells.Count > 0 || crossingPairs.Count > 0 || activeDegens.Count > 0) {
                        coupledRoundsUsed++;
                        var candPairs = collect_coupled_pairs(state, invShells, crossingPairs, activeDegens, blockerPairs);
                        for (int pi = 0; pi < candPairs.Count; ++pi) {
                            if (is_coupled_cancelled()) return anyChangedOverall;
                            if (state.TotalJointEvals >= CoupledComplexState.MaxTotalJointEvals
                                || state.TotalJointProbes >= CoupledComplexState.MaxTotalJointProbes) break;
                            if (try_move_pair_discrete(state, candPairs[pi].a, candPairs[pi].b, includeAreaFloor)) {
                                anyMovedThisPass = true;
                                anyChangedOverall = true;
                                state.TotalPairMoves++;
                            }
                        }
                    }
                }
                if (!anyMovedThisPass) break;
            }
            return anyChangedOverall;
        }
    }
}
