// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Globalization;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;

// MeshRobustRepair: the cluster-by-cluster run and the retries with a coarser wrap
namespace gs
{
    public partial class MeshRobustRepair
    {
        // each cluster repaired as Apply() would repair it alone (apply_reported, in this working frame); true with the union in Mesh if every one is
        bool apply_clusters(List<DMesh3> clusters, DMesh3 input)
        {
            ClusterStop = ClusterStops.None;
            // the predicted work, deterministic: the clusters' surface cells at SolidifyResolution (see MaxClusterWork)
            ClusterWork = MeshRobustRepairClusters.PredictedWork(clusters, SolidifyResolution);
            if (!(ClusterWork <= MaxClusterWork)) {
                ClusterStop = ClusterStops.WorkCap;
                return false;
            }
            AxisAlignedBox3d scene = MeshRepairMetrics.TriangleBounds(input);
            var inputBoxes = new List<AxisAlignedBox3d>(clusters.Count);
            foreach (DMesh3 cluster in clusters)
                inputBoxes.Add(MeshRepairMetrics.TriangleBounds(cluster));
            var reports = new List<ClusterReport>(clusters.Count);
            var results = new List<MeshRobustRepair>(clusters.Count);
            var resultBoxes = new List<AxisAlignedBox3d>();
            double stageTerm = 0, stageBefore = 0;
            for (int i = 0; i < clusters.Count; ++i) {
                int tris = clusters[i].TriangleCount;
                MeshRobustRepair c = cluster_instance(clusters[i]);
                c.wrapWorkBudget = MaxClusterCountedWorkForTests - ClusterCountedWork;
                c.plainReadingOnly = FullReading == false;
                c.wholeScene = scene;
                if (TwoAnswers)
                    c.closedByRepair = new List<DMesh3>();
                bool ok = c.apply_reported();
                ClusterInstanceTestHook?.Invoke(c);
                reports.Add(new ClusterReport() { Repaired = ok, ResultPath = c.ResultPath, ResultReason = c.ResultReason, SolidifyReason = c.SolidifyReason,
                    WrapReason = c.WrapReason, InputTriangles = tris, ResultTriangles = c.Mesh.TriangleCount });
                Clusters = reports;
                // a cluster that is not repaired, a result that reaches another cluster (its input or result: the union would overlap, which no
                // check of the union sees with CheckSelfIntersections off), or one with triangles degenerate by the scene's diagonal (the union
                // would not be clean by NotCleanReason): the outcome of the whole stays, at the cost of the clusters so far
                ClusterStops stop = CancelF() ? ClusterStops.Cancelled : c.wrapWorkStopped ? ClusterStops.WorkCap : ok == false ? ClusterStops.ClusterNotRepaired : ClusterStops.None;
                // the counted work (deterministic integer counts, in cluster order): above the cap, the attempt stops after this cluster
                // (a cluster whose wrap stopped at the cap counts its input's triangles: its result was not made)
                ClusterCountedWork += c.counted_work();
                if (stop == ClusterStops.None && ClusterCountedWork > MaxClusterCountedWorkForTests)
                    stop = ClusterStops.WorkCap;
                if (stop == ClusterStops.None) {
                    var others = new List<AxisAlignedBox3d>(resultBoxes);
                    for (int j = 0; j < inputBoxes.Count; ++j)
                        if (j != i) others.Add(inputBoxes[j]);
                    if (MeshRobustRepairPassThrough.MeetsAny(c.Mesh, others))
                        stop = ClusterStops.Overlap;
                    else if (has_degenerate_triangles(c.Mesh, scene))
                        stop = ClusterStops.DegenerateInScene;
                }
                if (stop != ClusterStops.None) {
                    ClusterStop = stop;
                    return false;       // (the outcome of the whole stays: Mesh, reasons, flags)
                }
                int[] componentOf;
                resultBoxes.AddRange(MeshRepairMetrics.ComponentBoxes(c.Mesh, out componentOf));
                stageTerm = Math.Max(stageTerm, c.stage_term());
                stageBefore = Math.Max(stageBefore, c.replacedResult == null ? c.stage_term() : c.replacedStage);
                results.Add(c);
            }
            var union = DMesh3.WithoutNormals();
            foreach (MeshRobustRepair c in results)
                MeshEditor.AppendKeepingNormals(union, c.Mesh);
            // the union is judged as a whole (eg the degenerate area of NotCleanReason, relative to all triangles); not clean: the outcome of the whole
            if (NotCleanReason(union, CheckSelfIntersections) != "") {
                ClusterStop = ClusterStops.UnionNotClean;
                return false;
            }
            Mesh = union;
            ClusterCount = clusters.Count;
            clusterStageTerm = stageTerm;
            replacedResult = null;
            if (results.Exists(c => c.replacedResult != null)) {
                replacedResult = DMesh3.WithoutNormals();
                foreach (MeshRobustRepair c in results)
                    MeshEditor.AppendKeepingNormals(replacedResult, c.replacedResult ?? c.Mesh);
                replacedStage = stageBefore;
            }
            UsedExactResolve = UsedSolidify = UsedAlphaWrap = UsedInput = AcceptedAsGiven = ExactKeptOnLoss = filledOpenSpace = ResolvedOpenInput = false;
            // (the fills of all clusters; not known for one: not known for the whole. The lids of this instance are counted beside them)
            stageFillCount = 0;
            stageFillArea = 0;
            fillsInResult = true;
            foreach (MeshRobustRepair c in results) {
                bool known = c.fill_numbers(out int count, out double area);
                stageFillCount += count;
                stageFillArea = known ? Math.Max(stageFillArea, area) : double.NaN;
            }
            double worstShare = double.NaN;       // (of the clusters alone: the attempt as a whole is replaced)
            foreach (MeshRobustRepair c in results) {
                UsedExactResolve |= c.UsedExactResolve;
                UsedSolidify |= c.UsedSolidify;
                UsedAlphaWrap |= c.UsedAlphaWrap;
                UsedInput |= c.UsedInput;
                AcceptedAsGiven |= c.AcceptedAsGiven;
                ExactKeptOnLoss |= c.ExactKeptOnLoss;
                filledOpenSpace |= c.filledOpenSpace;
                ResolvedOpenInput |= c.ResolvedOpenInput;
                BodiesPutBack += c.BodiesPutBack;
                if (c.WrapMissingVolumeShare > worstShare || double.IsNaN(worstShare))
                    worstShare = c.WrapMissingVolumeShare;
            }
            WrapMissingVolumeShare = worstShare;
            ResultReason = "";
            return true;
        }

        bool apply_checked_whole_once()
        {
            bool ok;
            sceneLimits = false;
            raisedResult = null;
            lostPartCheckedInput = null;
            lostPartCheckedMesh = null;
            lostPartCheckedStamp = 0;
            try {
                ok = keep_exact_on_loss(apply_core());
                if (TwoAnswers && ok == false && stoppedBeforeNewSurface)
                    ok = keep_refused_exact(coreInput);
                if (ok && AfterApplyCoreTestHook != null)
                    AfterApplyCoreTestHook(Mesh);
                // components far apart compared to their size: a closed part of the input that is not in the result is not repaired
                // (never a silent loss with true: the owner's rule for far parts, #425). The result stays in Mesh.
                // Skips repeating the check when apply_core already verified lost_part on this exact (lostPartInput, Mesh, ShapeTimestamp).
                if (ok && lostPartInput != null) {
                    if (applyCache != null && ReferenceEquals(lostPartCheckedInput, lostPartInput)
                        && ReferenceEquals(lostPartCheckedMesh, Mesh) && lostPartCheckedStamp == Mesh.ShapeTimestamp) {
                        ApplyCacheSkippedSecondLostPart++;
                    } else if (final_lost_part(lostPartInput, Mesh)) {
                        ResultReason = LostFarPart;
                        ok = false;
                        if (WrapLostPartRetry && UsedAlphaWrap && retry_wrap_coarser())
                            ok = true;
                    }
                }
                else if (ok == false && UsedAlphaWrap && ResultReason == WrapMissingVolume && retry_wrap_coarser())
                    ok = true;
            } finally {
                asGivenCandidates.Clear();
                lostPartInput = null;
                raisedResult = null;
                lostPartCheckedInput = null;
                lostPartCheckedMesh = null;
                lostPartCheckedStamp = 0;
                wrapGuardInput = null;
                wrapEntry = null;
            }
            return ok;
        }

        // WrapLostPartRetry: the wrap stage again (the stages before it are carried over, #3104) with alpha and offset x2, then x4, after the final lost-part check refused an alpha wrap. True with
        // the first retry whose result passes the check (ResultReason empty, WrapAlphaEscalation the factor), taken over by adopt_retry; otherwise false and
        // this instance is untouched (the retries ran on copies)
        // (tests: ForceLostPartForTests(UsedAlpha of the wrap, 0 for another result) true makes the final check refuse that result, whatever its solid)
        internal Func<double, bool> ForceLostPartForTests;
        bool final_lost_part(DMesh3 input, DMesh3 res)
        {
            bool lost = lost_part(input, res);
            if (ForceLostPartForTests != null && ForceLostPartForTests(AlphaWrap != null && UsedAlphaWrap ? AlphaWrap.UsedAlpha : 0))
                lost = true;
            return lost;
        }

        // a copy of this instance for one retry (the settings, the given reference and the working frame of this one; fresh outputs, lists, timer and
        // cached state): the retries run on copies, so that a retry that does not pass, or is cancelled, leaves this instance exactly as the final
        // check refused it (the outcome without the option)
        MeshRobustRepair retry_instance(DMesh3 original, bool wasGiven, int factor)
        {
            var c = (MeshRobustRepair)MemberwiseClone();
            c.Mesh = new DMesh3(original);
            c.applyCache = applyCache == null ? null : new RepairApplyCache();
            c.applyCache?.CopyMeshEntries(original, c.Mesh);
            if (wasGiven) {
                c.givenFor = c.Mesh;
                c.givenStamp = c.Mesh.ShapeTimestamp;
            }
            c.LostTriangleIds = new List<int>();
            c.ExactResolveSelfIntersections = new List<int>();
            c.ExactRoundingEdits = new List<Index2i>();
            c.PhaseMilliseconds = new Dictionary<string, long>();
            c.VolumeCheckStats = new List<MeshRepairMetrics.VolumeCheckStats>();
            c.asGivenCandidates = new List<AsGivenCandidate>();
            c.phase_timer = new Stopwatch();
            c.inputSolid = null;
            c.inputSolidOf = null;
            c.coreReference = null;
            c.lostFarRejected = false;
            c.lostPartInput = null;
            c.raisedResult = null;
            c.lostPartCheckedInput = null;
            c.lostPartCheckedMesh = null;
            c.lostPartCheckedStamp = 0;
            c.rawReferenceMesh = c.rawReferenceFor = null;
            c.LostPartCallsRun = 0;
            c.RetryCountedWork = 0;
            c.retryPriorWork = retryPriorWork + counted_work() - ClusterCountedWork;
            c.reset_outputs();
            c.wrapAlphaScale = factor;
            return c;
        }

        /// <summary> (tests) a retry of WrapLostPartRetry runs all stages again, as before the carry-over of #3104 (the oracle of the carry-over's tests) </summary>
        internal bool RetryRerunStagesForTests;

        // a copy of this instance for one retry that runs the wrap stage alone: the outputs of the stages before it (repair, exact resolve, solidify and
        // their checks, which do not depend on alpha) are those of the first attempt, which a rerun reproduces (deterministic); the outputs of the wrap
        // stage and of the checks after it are fresh. Isolation as retry_instance: the copy has its own mesh, lists, timer and phases
        MeshRobustRepair carried_instance(DMesh3 original, bool wasGiven, int factor)
        {
            var c = (MeshRobustRepair)MemberwiseClone();
            c.Mesh = new DMesh3(original);
            c.applyCache = applyCache == null ? null : new RepairApplyCache();
            c.applyCache?.CopyMeshEntries(original, c.Mesh);
            if (wasGiven) {
                c.givenFor = c.Mesh;
                c.givenStamp = c.Mesh.ShapeTimestamp;
            }
            c.LostTriangleIds = new List<int>(LostTriangleIds);
            c.ExactResolveSelfIntersections = new List<int>(ExactResolveSelfIntersections);
            c.ExactRoundingEdits = new List<Index2i>(ExactRoundingEdits);
            c.VolumeCheckStats = new List<MeshRepairMetrics.VolumeCheckStats>(VolumeCheckStats);
            c.asGivenCandidates = new List<AsGivenCandidate>();
            c.PhaseMilliseconds = new Dictionary<string, long>();
            c.phase_timer = Stopwatch.StartNew();      // (the wrap stage's first end_phase reads it)
            c.lostPartInput = wrapEntry.LostPartInput;
            c.lostPartCheckedInput = null;
            c.lostPartCheckedMesh = null;
            c.lostPartCheckedStamp = 0;
            c.LostPartCallsRun = 0;
            c.RetryCountedWork = 0;
            // (the first attempt's solidify nodes are in counted_work() and in the Solidify the copy holds, which the cap subtracts again: counted once, as the solidify ran once)
            c.retryPriorWork = retryPriorWork + counted_work() - ClusterCountedWork - (Solidify != null ? Solidify.WindingNodes : 0);
            c.UsedAlphaWrap = false;
            c.WrapFilledLoops = c.WrapFillCandidateLoops = 0;
            c.AlphaWrapTriangles = 0;
            c.AlphaWrapCoarsening = 1;
            c.AlphaWrapSimplified = false;
            c.AlphaWrapTarget = c.AlphaWrapTargetReached = 0;
            c.AlphaWrapTargetLimit = "";
            c.AlphaWrapSharpFeaturesApplied = false;
            c.AlphaWrapQualityImproved = false;
            c.AlphaWrapMinAngleDegrees = c.AlphaWrapMaxAngleDegrees = c.AlphaWrapShareAbove170 = double.NaN;
            c.AlphaWrap = null;
            c.WrapReason = "";
            c.wrapWorkStopped = false;
            c.WrapAlphaEscalation = 1;
            c.WrapMissingVolumeShare = double.NaN;
            c.ResultReason = "not repaired";
            c.wrapAlphaScale = factor;
            return c;
        }

        // this instance takes the outputs and state of a retry that passed (every field of the copy but the ones that belong to the run as a whole)
        // phasePrefix: before the names of the retry's phases
        void adopt_retry(MeshRobustRepair c, string phasePrefix)
        {
            var phases = PhaseMilliseconds;
            var timer = phase_timer;
            var cache = applyCache;
            var givenF = givenFor;
            var givenS = givenStamp;
            var givenW = givenWelded;
            var givenH = givenHollows;
            int calls = LostPartCallsRun + c.LostPartCallsRun;
            long work = RetryCountedWork;
            long prior = retryPriorWork;
            foreach (var kv in c.PhaseMilliseconds)
                add_phase(phasePrefix + kv.Key, kv.Value);
            c.PhaseMilliseconds = phases;
            c.phase_timer = timer;
            c.applyCache = cache;
            c.givenFor = givenF;
            c.givenStamp = givenS;
            c.givenWelded = givenW;
            c.givenHollows = givenH;
            c.LostPartCallsRun = calls;
            c.RetryCountedWork = work;
            c.retryPriorWork = prior;
            c.wrapAlphaScale = 1;
            copy_fields(c);
        }

        // this instance takes the outputs and state of c, a copy that ran on its own (apply_reported); the phases are those of both
        void take_over(MeshRobustRepair c)
        {
            var phases = PhaseMilliseconds;
            var timer = phase_timer;
            c.PhaseMilliseconds = phases;
            c.phase_timer = timer;
            copy_fields(c);
        }

        void copy_fields(MeshRobustRepair c)
        {
            foreach (System.Reflection.FieldInfo f in typeof(MeshRobustRepair).GetFields(System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public))
                f.SetValue(this, f.GetValue(c));
        }

        /// <summary> (tests) called with each retry's instance before it runs </summary>
        internal Action<MeshRobustRepair> RetryInstanceTestHook;

        // the work the retries counted (counted_work of each run, kept or not: the cluster budget pays for them)
        internal long RetryCountedWork { get; private set; }

        bool retry_wrap_coarser()
        {
            bool wasGiven = coreInputWasGiven;
            DMesh3 original = coreInput;       // (apply_core's copy of its input: every attempt starts from it, as the first one did)
            if (original == null)
                return false;
            foreach (int factor in new[] { 2, 4 }) {
                if (CancelF())
                    return false;
                // (the alpha-independent stages are carried over: only the wrap stage runs again; RetryRerunStagesForTests runs all of them, as before #3104)
                bool carry = wrapEntry != null && RetryRerunStagesForTests == false;
                MeshRobustRepair c = carry ? carried_instance(original, wasGiven, factor) : retry_instance(original, wasGiven, factor);
                RetryInstanceTestHook?.Invoke(c);
                bool again = carry ? c.wrap_stage(wrapEntry.Input, wrapEntry.SolidifyFrom, wrapEntry.Reference, wrapEntry.SolidifyParts) == true : c.apply_core();
                bool passed = again && c.UsedAlphaWrap && c.CancelF() == false && (c.lostPartInput == null || c.final_lost_part(c.lostPartInput, c.Mesh) == false);
                if (passed) {
                    c.WrapAlphaEscalation = factor;
                    c.ResultReason = "";
                    adopt_retry(c, "retry" + factor + "_");
                    return true;
                }
                // (a retry that is kept counts as the result; a carried one did not run the solidify again: its nodes are counted once, with the first attempt)
                RetryCountedWork += c.counted_work() - ClusterCountedWork - (carry && c.Solidify != null ? c.Solidify.WindingNodes : 0);
            }
            return false;
        }

        // the outputs for the stages to run again on the whole input: the phases of the attempt before are kept as "attempt1_" + name (#2427), the
        // time since their last phase (the check that decided the fallback) as "attempt1_fallback_check"; the pre_ steps before the split stay
        void reset_outputs_keeping_attempt()
        {
            end_phase("fallback_check");
            var before = new Dictionary<string, long>(PhaseMilliseconds);
            reset_outputs();
            foreach (var kv in before) {
                // (the steps before the pass-through run once: they keep their names)
                bool once = kv.Key == "pre_input" || kv.Key == "pre_cap_sheets" || kv.Key == "pre_parts" || kv.Key == "pre_reference"
                    || kv.Key == "pre_nesting_refs" || kv.Key == "pre_pass_through";
                add_phase(once ? kv.Key : "attempt1_" + kv.Key, kv.Value);
            }
        }

        void reset_outputs()
        {
            WrapAlphaEscalation = 1;
            UsedSolidify = SolidifyResolved = stoppedBeforeNewSurface = false;
            LostPartsPutBack = 0;
            WrapMissingVolumeShare = double.NaN;
            ResultReason = "not repaired";
            UsedInput = false;
            AcceptedAsGiven = false;
            ExactKeptOnLoss = filledOpenSpace = false;
            replacedResult = null;
            replacedStage = 0;
            ResolvedOpenInput = false;
            UsedAlphaWrap = false;
            WrapFilledLoops = WrapFillCandidateLoops = 0;
            AlphaWrapTriangles = 0;
            AlphaWrapCoarsening = 1;
            AlphaWrapSimplified = false;
            AlphaWrapTarget = AlphaWrapTargetReached = 0;
            AlphaWrapTargetLimit = "";
            AlphaWrapSharpFeaturesApplied = false;
            AlphaWrapQualityImproved = false;
            AlphaWrapMinAngleDegrees = AlphaWrapMaxAngleDegrees = AlphaWrapShareAbove170 = double.NaN;
            SolidifyReason = "";
            Solidify = null;
            AlphaWrap = null;
            WrapReason = "";
            UsedExactResolve = false;
            wrapWorkStopped = false;
            ExactResolveReason = "";
            scaleOnly = null;
            MaxScaleErosionShare = 0;
            ScaleRetry = false;
            notClosedFrom = null;
            TopologyChanged = false;
            GenusBefore = GenusAfter = double.NaN;
            ExactResolveRoundsUsed = 0;
            ExactResolvePrecomputedSelfPairsUsed = 0;
            ThinComponentsRemoved = 0;
            ThinComponentsArea = 0;
            provenance = null;
            provenanceOf = null;
            ExactResolveSelfIntersections.Clear();
            ExactRoundingEdits.Clear();
            ExactResolveRounding = SeparatedRounding = null;
            FallbackReason = "";
            RepairVolumeIoU = double.NaN;
            VolumeChecksRun = 0;
            VolumeCheckStats = new List<MeshRepairMetrics.VolumeCheckStats>();
            PhaseMilliseconds.Clear();
        }
    }
}
