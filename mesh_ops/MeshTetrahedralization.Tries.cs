// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Threading;
using g3;
using g3.CoreMathPort;

// Tetrahedralization: the tries of one computation and their judgement
namespace gs
{
    public partial class MeshTetrahedralization
    {
        /// <summary>
        /// Runs the pipeline. With a local alpha (MaxSurfaceDeviation, or BoundaryFollowsSize when its wrap was refined), if the result misses the dihedral target (Targets.MinDihedralMet is false: the size jumps of
        /// the local alpha can cost the floor on a few meshes), (and Improve is on: the target is about the improved mesh) it runs once more with half the gradation slope (0.125, a smoother field) and keeps
        /// the result that meets the target, else the one with the larger smallest dihedral angle (Counts["local_alpha_retry"] = 1, and "local_alpha_retry_kept" = 1 if the
        /// second was kept); the target is checked on the output as ever, so a miss is reported in Targets, never silent.
        /// </summary>
        public bool Compute()
        {
            shared = new TetInputStructures { Keep = KeepInputStructures };
            try {
                bool ok = ComputeWithFallback() && ReportOnResult();
                if (Status == TetStatus.Cancelled)
                    Error = "cancelled";
                return ok;
            }
            finally { InputStructuresBuilt = shared.Built; shared = null; }
        }

        // what is only reported, once for the result: the parts and holes of an input whose faces cross (RequireSameSolid has compared every try) and the distance of the whole surfaces.
        // false: cancelled (the Result of the wrap stays as in a finer try, that of KeepInputSurface or SurfaceTolerance does not)
        bool ReportOnResult()
        {
            if (!LimitsOnTheInput || Fidelity == null || Result == null) return true;
            if ((!CheckCrossingInput || RequireSameSolid || CompareSolid()) && (!MeasureDistance || LimitOn(MaxWholeDistance) || MeasureWholeDistance())) return true;
            if (KeepInputSurface || Counts.ContainsKey("surface_tolerance") || Counts.ContainsKey("envelope")) { Result = null; Targets = null; SmallPartsKept = null; }
            Status = TetStatus.Cancelled; Error = "cancelled"; return false;
        }
        bool CompareSolid()
        {
            DMesh3 solid = SolidToFollow(); if (!ReferenceEquals(solid, Mesh)) Fidelity.InputCrosses = null;
            return Fidelity.CompareSolid(Result, solid, FillEnclosedCavities && !KeepInputSurface, ReferenceEquals(solid, Mesh) ? shared : new TetInputStructures(), cancel_or_null());
        }

        const double DistanceInQuestion = 0.02;        // (of the diagonal: from here on the surfaces are too far apart, by the judge of #2964 and in g3cli)
        bool MeasureWholeDistance()
        {
            DMesh3 solid = SolidToFollow(); bool given = ReferenceEquals(solid, Mesh); if (!given) Fidelity.InputCrosses = null;
            return Fidelity.MeasureWholeDistance(Result, solid, FillEnclosedCavities && !KeepInputSurface, given ? shared : new TetInputStructures(), cancel_or_null(), LimitOn(MaxWholeDistance) ? MaxWholeDistance : DistanceInQuestion);
        }

        bool ComputeWithFallback()
        {
            bool ok = ComputeEitherWay();
            if (!ok) TellWhy();
            return ok;
        }

        // after a false Compute(), Error alone says the whole reason; EnvelopeRefusal, SurfaceToleranceRefusal and WrapStatus stay as the details
        void TellWhy()
        {
            if (Status == TetStatus.Cancelled) Error = "cancelled";
            else if (string.IsNullOrEmpty(Error)) {
                if (Status == TetStatus.WrapFailed)
                    Error = "the alpha wrap failed (" + WrapStatus + ")" + (string.IsNullOrEmpty(Wrap?.Error) ? "" : ": " + Wrap.Error);
                else if (Status == TetStatus.PointLimitReached)
                    Error = "MaxSteinerPoints or the work bound was reached: Result is valid but not fully refined";
                else
                    Error = "the tetrahedralization failed (" + Status + ")";
            }
            if (Status == TetStatus.Cancelled) return;
            if (EnvelopeRefusal != null && !Error.Contains(EnvelopeRefusal)) Error += ". Without a wrap: " + EnvelopeRefusal;
            if (SurfaceToleranceRefusal != null && !Error.Contains(SurfaceToleranceRefusal)) Error += ". Within SurfaceTolerance: " + SurfaceToleranceRefusal;
        }

        bool ComputeEitherWay()
        {
            SurfaceToleranceRefusal = null; EnvelopeRefusal = null; SmallPartsKept = null;
            if (KeepInputSurface) return ComputeJudged();
            if (!LimitOn(SurfaceTolerance)) {
                Status = TetStatus.Success; if (ComputeWithoutWrap(out bool ran)) return true;
                if (Status == TetStatus.Cancelled || Status == TetStatus.InputNotSupported) return false;
                bool wrapped = ComputeJudged(); if (!ran) return wrapped;
                Counts["envelope_fallback"] = 1;
                return wrapped;
            }
            if (ComputeWithinTolerance()) return true;
            if (Status == TetStatus.Cancelled || Status == TetStatus.InputNotSupported) return false;
            bool ok = ComputeJudged();
            Counts["surface_tolerance_fallback"] = 1;
            return ok;
        }
        bool ComputeJudged()
        {
            far = SkipFarTries ? FarTries.Of(this) : null; FarTriesSkipped = FarTriesSampled = FarTriesMadeUp = 0;
            try {
                bool ok = ComputeFollowing();
                if (far != null) { FarTriesSkipped = far.Skipped; FarTriesSampled = far.Sampled; }
                if (far == null || far.Skipped == 0) return ok;
                if (ok || far.LastIsBest(this)) return ok;
                // another try could be the one that is returned: the skipped ones are made up for, from their wraps, and the choice is made among all
                FarTriesMadeUp = far.Skipped; far.MakeUp = true;
                return ComputeFollowing();
            }
            finally { far = null; }
        }
        bool ComputeFollowing()
        {
            Fidelity = null; triesMissed = 0;
            bool ok = ComputeTry(0);
            if (far != null && far.Has(0) && !far.MakeUp) return FollowInput() && ImproveFinalAngle();
            if (Result != null && Mesh != null)
                Fidelity = TetMeshFidelity.Measure(Result, Mesh, shared);
            if (Fidelity == null || Mesh.TriangleCount == 0) return ok;
            if (!LimitsOnTheInput) return ok && ImproveFinalAngle();
            // (Result stays, as in a finer try; that of KeepInputSurface does not, as in its other stages)
            if (!Judge()) { if (KeepInputSurface) { Result = null; Targets = null; } Status = TetStatus.Cancelled; return false; }
            return ok && FollowInput() && ImproveFinalAngle();        // (PointLimitReached keeps its status; Fidelity has the numbers)
        }
        // ComputeCanonical for the given try (0 = the first); a try that is certainly too far off (FarTries) gives false and no Result
        bool ComputeTry(int number)
        {
            if (far == null) return ComputeCanonical();
            far.Number = number;
            return ComputeCanonical();
        }
        sealed class FarTries
        {
            const double Loss = 0.1, MostError = 10, MostLimit = 0.2;
            readonly MeshAlphaWrap[] wraps = new MeshAlphaWrap[2]; readonly double largest, above; readonly int tries; double least = double.PositiveInfinity, doubt = double.PositiveInfinity; DMesh3 solid;
            public int Number, Skipped, Sampled; public bool MakeUp; public bool? Crosses; public readonly Attempt[] Finished = new Attempt[4];
            FarTries(double largest, double limit, int tries) { this.largest = largest; above = limit + Math.Max(0.01, limit / 5); this.tries = tries; }

            // null: no try is skipped. With a cancel function none is, as a cancelled run keeps the best try before; nor with options that change the wrap or the size after it
            public static FarTries Of(MeshTetrahedralization m)
            {
                bool on(double x) { return x > 0 && !double.IsInfinity(x); }
                if (m.CancelF != NeverCancel || m.KeepInputSurface || m.TargetTetCount > 0 || m.FidelityRetries <= 0 || !LimitOn(m.MaxVolumeError) || m.Mesh == null || m.Mesh.TriangleCount == 0) return null;
                if (on(m.CreaseAngleDegrees) || on(m.MaxSurfaceDeviation) || on(m.MaxCircumradius) || on(m.TargetEdgeLength) || on(m.CurvatureSizingFactor) || m.SizeFunction != null) return null;
                // (the margin is measured for usual limits and sizes)
                if (m.MaxVolumeError > MostLimit || !(m.RelativeAlpha >= m.FarTriesFromAlpha && m.RelativeOffset >= m.FarTriesFromOffset)) return null;
                double largest = TetMeshFidelity.LargestVolume(m.Mesh);
                return largest > 0 && !double.IsInfinity(largest) ? new FarTries(largest, m.MaxVolumeError, m.FidelityRetries) : null;
            }
            public bool Has(int number) { return number < wraps.Length && wraps[number] != null; }
            public MeshAlphaWrap Ready { get { return Has(Number) ? wraps[Number] : null; } }
            public bool Skip(MeshAlphaWrap wrap, MeshTetrahedralization m)
            {
                DMesh3 input = m.Mesh;
                if (MakeUp || Number >= Math.Min(wraps.Length, tries)) return false;
                double error = Math.Abs(TetMeshFidelity.SignedVolume(wrap.Result)) / largest - 1;
                // (far above every limit it is a sheet, which gets no finer try)
                if (!(error > above && error < MostError)) return false;
                bool certain() { return (1 + error) / (1 + doubt) - 1 > above; }
                if (Crosses == null && input.IsClosed()) { Crosses = MeshRepairMetrics.HasSelfIntersections(input); if (Crosses == false) doubt = 0; }       // (asked by the last check too)
                if (!certain()) {
                    (double excess, double scatter) = TetMeshFidelity.SampledExcess(wrap.ExtractTetMesh(), solid = solid ?? m.SolidToFollow(), ReferenceEquals(solid, input) ? m.shared : new TetInputStructures()); ++Sampled;
                    doubt = Math.Min(doubt, LargerThan(error, excess, scatter));
                    if (!certain()) return false;
                }
                wraps[Number] = wrap; ++Skipped; least = Math.Min(least, error);
                return true;
            }
            // a refused result that misses one limit only (each skipped try misses one at least) and has a smaller error than every skipped try is the best of all
            public bool LastIsBest(MeshTetrahedralization m) { return m.Result != null && m.Fidelity != null && m.triesMissed == 1 && m.Fidelity.VolumeError < (1 - Loss) * least; }
        }

        // the input, or a copy without the cavities that are to be filled
        DMesh3 SolidToFollow()
        {
            List<(int[] Cavity, int[] Encloser)> cavities = FillEnclosedCavities && !KeepInputSurface ? MeshPostRepairCleanup.FindEnclosedCavities(Mesh) : null;
            if (cavities == null || cavities.Count == 0) return Mesh;
            var filled = new HashSet<int>(); foreach (var c in cavities) filled.UnionWith(c.Cavity);
            return new DSubmesh3(Mesh, Mesh.TriangleIndices().Where(t => !filled.Contains(t)).ToArray()).SubMesh;
        }
        // (cavities that are to be filled are no error; KeepInputSurface never fills them)
        // false: cancelled during the exact volumes (Fidelity then has the numbers of the samples)
        bool Judge(bool volumesToo = true)
        {
            DMesh3 solid = SolidToFollow();
            if (ReferenceEquals(solid, Mesh)) Fidelity.Judge(Result, Mesh, shared); else Fidelity.JudgeAgainst(Result, solid);
            if (RequireSameSolid && !CompareSolid() || LimitOn(MaxWholeDistance) && !MeasureWholeDistance()) return false;
            return !volumesToo || JudgeVolumes(solid);
        }
        bool JudgeVolumes(DMesh3 solid)
        {
            // samples scatter (0.4 % at 5 %) and are wrong near triangles that are turned over, so they alone do not refuse a result: a closed input is measured exactly first.
            // Near the limit more samples come first, as an exact boolean can take longer than the tets; it decides on a closed input that is still in doubt
            bool over() { return !(Fidelity.VolumeError <= MaxVolumeError); }
            if (!LimitOn(MaxVolumeError) || !Fidelity.VolumeBySamples || !(over() || Fidelity.VolumeInDoubt(MaxVolumeError))) return true;
            bool closed = OpenEdges(solid, turned: true) == 0;
            if (!closed || !over()) {
                TetInputStructures structures = ReferenceEquals(solid, Mesh) ? shared : new TetInputStructures();
                for (int times = 4; times <= TetMeshFidelity.MostSampleTimes && Fidelity.VolumeInDoubt(MaxVolumeError); times *= 4) {
                    if (CancelF()) return false;
                    Fidelity.SampleVolume(Result, solid, structures, times);
                }
            }
            if (closed && (over() || Fidelity.VolumeInDoubt(MaxVolumeError))) {
                var exact = new TetMeshFidelity();
                if (!exact.MeasureVolumesExactly(Result, solid, cancel_or_null())) return false;
                if (!double.IsNaN(exact.VolumeError)) Fidelity.TakeVolumes(exact);
            }
            return true;
        }
        // the same checks for tets of another method (MeshEnvelopeTetrahedralization): Fidelity, and what they miss of the limits, distance among them. false: cancelled
        // sideBySide: the exact volumes, which take longest, are measured on another thread beside the rest
        internal bool JudgeOther(TetMesh3 tets, TetInputStructures structures, bool sideBySide, out List<string> misses, out bool distance)
        {
            misses = null; distance = false; shared = structures; Func<bool> cancel = cancel_or_null(); SideWork<bool> beside = null;
            try {
                Result = tets;
                // (tets that can lie inside the input as well as outside of it: the drift would let one cancel the other)
                var volumes = new TetMeshFidelity();
                if (LimitOn(MaxVolumeError)) {
                    DMesh3[] sides = shared.Sides(Mesh, cancel); if (sides == null) return false;
                    if (sideBySide) beside = new SideWork<bool>(stopped => volumes.MeasureVolumesExactly(tets, Mesh, stopped, sides));
                    else if (!volumes.MeasureVolumesExactly(tets, Mesh, cancel, sides)) return false;
                }
                Fidelity = TetMeshFidelity.Measure(tets, Mesh, shared); if (!Judge(volumesToo: false)) return false;
                if (beside != null && !beside.Wait(cancel, out _)) return false;
                if (!double.IsNaN(volumes.VolumeError)) Fidelity.TakeVolumes(volumes); else if (!JudgeVolumes(SolidToFollow())) return false;
                misses = Misses(Fidelity, smallOnesCount: false); distance = LimitOn(MaxWholeDistance) && !(Fidelity.WholeSurfaceDistance <= MaxWholeDistance * Mesh.GetBounds().DiagonalLength);
                return true;
            }
            finally { beside?.Stop(); Result = null; shared = null; }
        }
        bool LimitsOnTheInput { get { return LimitOn(MaxVolumeError) || LimitOn(MaxRelativeDistance) || LimitOn(MaxWholeDistance) || RequireSameTopology || RequireSameSolid; } }
        internal static bool LimitOn(double limit) { return limit > 0 && !double.IsInfinity(limit); }

        static bool same_counts(TetMeshFidelity f) { return f.SolidTopology == TetMeshFidelity.TopologyResult.Same && f.InputShape.HasValue && f.InputShape.Value.ToString() == f.ResultShape.ToString(); }
        // what the result misses of the limits, in words (whole: false: without RequireSameSolid and MaxWholeDistance; smallOnesCount: false: RequireSameTopology goes by the parts, holes and hollow spaces of SolidTopology
        // where those are the same, one by one (SolidTopology is Same too with one part fewer for each two that nearly touch, whichever part is gone): Topology knows no smallest size, so it refused two bubbles of which one was lost, and accepted it if both were)
        List<string> Misses(TetMeshFidelity f, bool whole = true, bool smallOnesCount = true)
        {
            string percent(double x) { return (100 * x).ToString("0.##", System.Globalization.CultureInfo.InvariantCulture) + " %"; }
            var misses = new List<string>(); double diagonal = Mesh.GetBounds().DiagonalLength;
            if (LimitOn(MaxVolumeError) && !(f.VolumeError <= MaxVolumeError)) misses.Add((double.IsNaN(f.VolumeError) ? "the volume error cannot be measured" : "the volume is off by " + percent(f.VolumeError)) + " (MaxVolumeError = " + percent(MaxVolumeError) + ")");
            if (LimitOn(MaxRelativeDistance) && !(f.SurfaceDistance <= MaxRelativeDistance * diagonal))
                misses.Add("the surfaces are up to " + percent(f.SurfaceDistance / diagonal) + " of the diagonal apart (MaxRelativeDistance = " + percent(MaxRelativeDistance) + ")");
            if (whole && LimitOn(MaxWholeDistance) && !(f.WholeSurfaceDistance <= MaxWholeDistance * diagonal))
                misses.Add((double.IsNaN(f.WholeSurfaceDistance) ? "the distance of the surfaces cannot be measured" : "the surfaces are up to " + percent(f.WholeSurfaceDistance / diagonal) + " of the diagonal apart") + " (MaxWholeDistance = " + percent(MaxWholeDistance) + ")");
            if (RequireSameTopology && f.Topology == TetMeshFidelity.TopologyResult.Different && (smallOnesCount || !same_counts(f))) misses.Add("a hole of the input is filled, parts are joined or a narrow gap is bridged in places (RequireSameTopology)");
            else if (whole && RequireSameSolid && f.SolidTopology == TetMeshFidelity.TopologyResult.Different) misses.Add("the tets have " + f.ShapeNote + " (RequireSameSolid)");
            return misses;
        }

        // a finer wrap that is not worth meshing (null = it is): what stops it, in words. Both are known before the tets, which cost up to ten times the wrap
        Func<DMesh3, string> stopFinerTry; string finerTryStopped; double firstAlpha;
        internal string StopFinerTry(DMesh3 wrapped, double solid)
        {
            // it encloses too little for the limit: it went through an opening of the input and is a thin shell along the surface (a guard for the time, Judge decides)
            if (StopAtOpenings && Math.Abs(TetMeshFidelity.SignedVolume(wrapped)) < (1 - (LimitOn(MaxVolumeError) ? Math.Min(MaxVolumeError, 0.5) : 0.05)) * solid) return "a finer wrap goes through an opening of the input and follows its surface from both sides (close the opening first, eg with MeshRobustRepair)";
            return wrapped.TriangleCount > MaxFinerWrapTriangles ? "a finer wrap was not tried, it has " + wrapped.TriangleCount + " triangles" : null;
        }

        // the limits on a result with Success: finer tries, the status
        bool FollowInput()
        {
            double alpha = RelativeAlpha, offset = RelativeOffset;
            // (an input that encloses nothing, eg a sheet, has no volume a finer wrap could match; KeepInputSurface has no wrap, it would only repeat the run)
            int tries = KeepInputSurface || TargetTetCount > 0 || (Fidelity != null && Fidelity.ExcessVolume > 50) ? 0 : Math.Min(3, FidelityRetries), ran = 0;
            // (null: the tries so far were skipped, FarTries)
            Attempt best = Fidelity == null ? null : new Attempt(this); List<string> misses = Fidelity == null ? null : Misses(Fidelity);
            double solid = Fidelity == null ? double.NaN : Fidelity.SampledInputVolume;             // (NaN for a closed input: no wrap enters it)
            // the third try is there for the volume: whether and from where it is made is asked without RequireSameSolid and MaxWholeDistance, so whatever passes without these is tried with them too
            Attempt volume = best; int volumeMisses = Fidelity == null ? 0 : Misses(Fidelity, whole: false).Count;
            finerTryStopped = null; firstAlpha = UsedAlpha;
            try {
                while ((best == null || misses.Count > 0) && ran < tries) {
                    if (ran == 2 && best == null) break;
                    double finer = ran == 2 ? FinerOffset(volume, volumeMisses) : 1;
                    if (!(finer >= 1)) break;                           // (a finer offset does not help)
                    ++ran;
                    RelativeAlpha = alpha * (ran == 1 ? 2.5 : 5); RelativeOffset = offset * (ran == 1 ? 4 : 25.0 / 3) * finer;
                    if (far != null && far.Finished[ran] != null) far.Finished[ran].Restore(this);       // (made up for: this one was meshed before)
                    else {
                        Fidelity = null;
                        // (asked in the first run of the try only: ComputeWithLocalRetry may run it again with a smoother alpha, and stopped there the first run would be lost)
                        bool asked = false; stopFinerTry = w => { if (asked) return null; asked = true; return StopFinerTry(w, solid); };
                        bool ok = ComputeTry(ran);
                        bool cancelled() { best.Restore(this); Status = TetStatus.Cancelled; Counts["fidelity_retries"] = ran; return false; }
                        if (Status == TetStatus.Cancelled) return cancelled();
                        if (finerTryStopped != null) break;
                        if (!ok || Result == null) continue;                // (the finer wrap or refinement did not finish: the results before count)
                        Fidelity = TetMeshFidelity.Measure(Result, Mesh, shared); Fidelity.InputCrosses = best == null ? far?.Crosses : best.Fidelity.InputCrosses;
                        if (!Judge()) return cancelled();
                        if (far != null) far.Finished[ran] = new Attempt(this);
                    }
                    List<string> now = Misses(Fidelity);
                    // the best try misses the fewest limits, then has the smallest volume error; the first of equals (fewer tets)
                    // (the third try is there for the volume alone: one that misses another limit instead, eg by a false handle, does not take the place of the second)
                    if (best == null || !(now.Count >= misses.Count && MissesAnother(ran, now.Count, Fidelity.VolumeError, MaxVolumeError)) && Better(now.Count, Fidelity.VolumeError, misses.Count, best.Fidelity.VolumeError)) { best = new Attempt(this) { Ran = ran }; misses = now; }
                    int left = Misses(Fidelity, whole: false).Count;
                    if (volume == null || Better(left, Fidelity.VolumeError, volumeMisses, volume.Fidelity.VolumeError)) { volume = new Attempt(this) { Ran = ran }; volumeMisses = left; }
                }
            }
            finally { RelativeAlpha = alpha; RelativeOffset = offset; stopFinerTry = null; firstAlpha = 0; }
            if (best == null) { Result = null; return false; }          // (ComputeJudged makes up for the skipped tries)
            best.Restore(this); triesMissed = misses.Count;
            if (ran > 0) Counts["fidelity_retries"] = ran;
            if (misses.Count == 0) return true;
            Status = TetStatus.InputNotFollowed;
            Error = "the tets do not follow the input: " + string.Join("; ", misses) + "; " + (KeepInputSurface ? "KeepInputSurface has no wrap that could be made finer; without it the surface is wrapped" : FollowAdvice(finerTryStopped));
            return false;
        }

        // what to do about tets that do not follow the input: an open input is to be closed first, a finer wrap does not make it a solid
        string FollowAdvice(string finerTryStopped)
        {
            var m = new DMesh3(Mesh, true);
            new MergeCoincidentEdges(m) { MergeDistance = 0 }.Apply();
            if (m.IsClosed()) return finerTryStopped ?? "a finer wrap (RelativeAlpha, RelativeOffset) follows it more closely";
            return "the surface is open, so what is inside is a guess there: close it first, eg with MeshRobustRepair" + (finerTryStopped == null ? "" : "; " + finerTryStopped);
        }

        // how much finer the offset must be for a volume within the limit, with the alpha of the second try; NaN if that cannot help. The wrap lies the offset outside the surface, which
        // adds offset * area / volume to the error; the rest comes from alpha (filled corners and gaps) and stays. (Measured on #2964: at one alpha the error is linear in the offset)
        double FinerOffset(Attempt second, int misses)
        {
            if (misses != 1 || !LimitOn(MaxVolumeError) || second.Fidelity.VolumeError <= MaxVolumeError || second.Ran != 2) return double.NaN;
            DMesh3 boundary = second.Result.ToSurfaceMesh(); Vector2d va = MeshMeasurements.VolumeArea(boundary, boundary.TriangleIndices(), boundary.GetVertex);
            return FinerOffset(second.Fidelity.VolumeError, second.Offset * va.y / (Math.Abs(va.x) / (1 + second.Fidelity.VolumeError)), MaxVolumeError);
        }
        // error: of the try, byOffset: its part that comes from the offset. Aims at 90 % of the limit, for the scatter of both numbers; at most 20 times finer
        internal static double FinerOffset(double error, double byOffset, double limit)
        {
            double left = Math.Max(0, error - byOffset), finer = byOffset / (0.9 * limit - left);
            return left <= 0.8 * limit && finer <= 20 ? finer : double.NaN;
        }

        internal static bool MissesAnother(int ran, int misses, double error, double limit) { return ran == 3 && misses > 0 && error <= limit; }
        internal static bool Better(int misses, double error, int bestMisses, double bestError) { return misses < bestMisses || (misses == bestMisses && error < bestError); }

        // everything a finished run leaves, to keep the best of several
        sealed class Attempt
        {
            public readonly TetMeshFidelity Fidelity; public TetTargetReport Targets { get { return targets; } }
            public int Ran; public TetMesh3 Result { get { return result; } } public double Offset { get { return offset; } }
            readonly TetMesh3 result; readonly TetTargetReport targets; readonly MeshAlphaWrap wrap; readonly MeshAlphaWrap.WrapStatus wrapStatus; readonly TetStatus status;
            readonly Dictionary<string, long> counts; readonly double alpha, offset, floor; readonly string error; readonly long invalidSizes; readonly List<string> diagnostics;
            public Attempt(MeshTetrahedralization m)
            {
                Fidelity = m.Fidelity; result = m.Result; targets = m.Targets; wrap = m.Wrap; wrapStatus = m.WrapStatus; status = m.Status; counts = m.Counts; error = m.Error;
                alpha = m.UsedAlpha; offset = m.UsedOffset; floor = m.UsedFloor;
                invalidSizes = m.InvalidSizeSamples; diagnostics = m.DiagnosticLines;
            }
            public void Restore(MeshTetrahedralization m)
            {
                m.Fidelity = Fidelity; m.Result = result; m.Targets = targets; m.Wrap = wrap; m.WrapStatus = wrapStatus; m.Status = status; m.Counts = counts; m.Error = error;
                m.UsedAlpha = alpha; m.UsedOffset = offset; m.UsedFloor = floor;
                m.InvalidSizeSamples = invalidSizes; m.DiagnosticLines = diagnostics;
            }
        }
    }
}
