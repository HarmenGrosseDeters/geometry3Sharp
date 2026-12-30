// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using g3;

namespace gs
{
    // The default for a closed input (#4466): the tets of MeshEnvelopeTetrahedralization, and those of an alpha wrap where it refuses
    public partial class MeshTetrahedralization
    {
        public enum TetMethod
        {
            /// <summary>
            /// a closed input is meshed without a wrap (MeshEnvelopeTetrahedralization with its defaults), and with the alpha wrap if that refuses (EnvelopeRefusal says why, Counts["envelope_fallback"] is 1, except for an input that is open, encloses nothing, or has an ambiguous closed-shell orientation, which stays InputNotSupported). The wrap is used at once
            /// for an open input, if none of the limits on the shape is on, and if an option is set that only the wrap has: any that is not named at Method
            /// </summary>
            Automatic = 0,
            /// <summary> the alpha wrap at once: its tets enclose the input and get smaller towards it. KeepInputSurface and SurfaceTolerance, if set, go first as with Automatic </summary>
            AlphaWrap = 1
        }
        /// <summary>
        /// how the tets are made. Automatic (default) uses the mesher without a wrap where it can. Options that both ways have: MaxVolumeError, RequireSameTopology, RequireSameSolid, MaxWholeDistance, CheckCrossingInput, MeasureDistance,
        /// MaxThreads and CancelF. Every other option that differs from its default selects the wrap, eg a size (one set to its default value does not); KeepInputSurface and SurfaceTolerance select ways of their own. Without the wrap there are about a tenth of the tets with larger angles, on both sides of the input's surface within 0.1 % of
        /// the bounding box diagonal, and hollow spaces stay empty; it takes longer, 1.4 times at the median, on single models minutes instead of seconds. A CancelF that ends it leaves no tets (Cancelled), also where the wrap would have been done in time: with a time limit use AlphaWrap. Counts["envelope"] is 1 for tets made without the wrap, Wrap is null and UsedAlpha, UsedOffset and UsedFloor are 0
        /// </summary>
        public TetMethod Method = TetMethod.Automatic;
        /// <summary> why the last Compute() did not use the mesher without a wrap although Method and the options allowed it; null if it did, or was not asked </summary>
        public string EnvelopeRefusal { get; private set; }
        /// <summary>
        /// whether Result has as many tiny parts and hollow spaces as the input, those that no limit asks about (below 1 % of the bounding box diagonal): MeshEnvelopeTetrahedralization.SmallPartsKept. null: not compared, as always for tets of the
        /// wrap, which often lose them too
        /// </summary>
        public bool? SmallPartsKept { get; private set; }
        /// <summary> true if <see cref="Result"/> was built on an alpha wrap of the input: the tets then fill a surface around the input and enclose it (see <see cref="Method"/>), also where <see cref="SurfaceTolerance"/> or the way without a wrap fell back to it, and whatever <see cref="Status"/> is. false for tets made without a wrap, for <see cref="KeepInputSurface"/> or within <see cref="SurfaceTolerance"/>, and if <see cref="Result"/> is null </summary>
        public bool UsedWrap { get { return Result != null && Wrap != null; } }

        internal Action<MeshEnvelopeTetrahedralization> EnvelopeForTest;

        // (never run: its options are the defaults)
        static readonly MeshTetrahedralization defaults = new MeshTetrahedralization(null);
        // whether every option that only the wrap has is at its default. SurfaceTolerance and KeepInputSurface, with options of their own, are asked before
        bool only_options_of_both()
        {
            MeshTetrahedralization d = defaults;
            return RelativeAlpha == d.RelativeAlpha && RelativeOffset == d.RelativeOffset && WrapGuardNarrowPassages == d.WrapGuardNarrowPassages && MaxSurfaceDeviation == d.MaxSurfaceDeviation && LocalAlphaPasses == d.LocalAlphaPasses
                && CreaseAngleDegrees == d.CreaseAngleDegrees && MaxRadiusEdgeRatio == d.MaxRadiusEdgeRatio && MaxCircumradius == d.MaxCircumradius && TargetEdgeLength == d.TargetEdgeLength && SizeFunction == null
                && GradingFactor == d.GradingFactor && CurvatureSizingFactor == d.CurvatureSizingFactor && TargetTetCount == d.TargetTetCount && BoundaryFollowsSize == d.BoundaryFollowsSize && MinSizeFactor == d.MinSizeFactor
                && SliverDihedralDegrees == d.SliverDihedralDegrees && SurfaceMinAngleDegrees == d.SurfaceMinAngleDegrees && PeelBoundarySlivers == d.PeelBoundarySlivers && Improve == d.Improve && SplitEdges == d.SplitEdges
                && ContractEdges == d.ContractEdges && MaxDihedralDegrees == d.MaxDihedralDegrees && ImprovePasses == d.ImprovePasses && RescuePasses == d.RescuePasses && RescueCompoundPasses == d.RescueCompoundPasses
                && RescueCompoundMaxBadTets == d.RescueCompoundMaxBadTets && StallStopPasses == d.StallStopPasses && MaxImproveVisitsPerVertex == d.MaxImproveVisitsPerVertex && BoundarySlideFactor == d.BoundarySlideFactor
                && MinFeatureFactor == d.MinFeatureFactor && MaxSteinerPoints == d.MaxSteinerPoints && MaxTrialInsertionsPerWrapVertex == d.MaxTrialInsertionsPerWrapVertex
                && MaxRelativeDistance == d.MaxRelativeDistance && FidelityRetries == d.FidelityRetries && FillEnclosedCavities == d.FillEnclosedCavities && FinalDihedralDegrees == d.FinalDihedralDegrees;
        }

        // true: Result has its tets. false: Status is Cancelled, or EnvelopeRefusal is set, or null if it is not to be asked. ran: it has tried, so its time is spent
        bool ComputeWithoutWrap(out bool ran)
        {
            ran = false;
            if (Method != TetMethod.Automatic || Mesh == null || !LimitsOnTheInput || !only_options_of_both()) return false;
            var e = new MeshEnvelopeTetrahedralization(Mesh) { MaxVolumeError = MaxVolumeError, RequireSameTopology = RequireSameTopology, RequireSameSolid = RequireSameSolid, MaxWholeDistance = MaxWholeDistance, MaxThreads = MaxThreads };
            if (CancelF != NeverCancel) e.CancelF = CancelF;
            EnvelopeForTest?.Invoke(e);
            bool ok = e.Compute();
            if (e.Status == TetStatus.Cancelled) { ResetNotStarted(); Error = null; Fidelity = null; Status = TetStatus.Cancelled; return false; }
            if (!ok && e.NestedShellOrientationRefused) { ResetNotStarted(); Error = e.Error; Fidelity = null; Status = TetStatus.InputNotSupported; EnvelopeRefusal = e.Error; return false; }
            if (!ok) { ran = e.Status != TetStatus.InputNotSupported; EnvelopeRefusal = e.Error; return false; }
            ResetNotStarted(); Error = null; Status = TetStatus.Success; Result = e.Result; Fidelity = e.Fidelity; Counts = e.Counts; Counts["envelope"] = 1; SmallPartsKept = e.SmallPartsKept;
            Targets = TetMeshQuality.CheckTargets(Result, SliverDihedralDegrees, MaxRadiusEdgeRatio);
            return true;
        }
    }
}
