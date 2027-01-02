// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // WrapInput, by default (#3248): where the repair would end refused, the wrap of the file as given takes the place of the refusal, with a warning. A result that the repair gives never comes here
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// The warning for the user where the result is a wrap of the file as given (InputWrapReason), "" otherwise: that it is a rough shell and no repair, and what is known to be wrong with it: hollow space that
        /// became solid (HollowSpaceFilled in ResultLosses), an inner shell that may be the wall of a hollow space (UnclearHollowSpace), or a solid that may be an empty skin (EnclosedSpace; both asked only after a refusal, or of the wraps of SurfaceFilesAndFailures)
        /// </summary>
        public string InputWrapWarning
        {
            get {
                if (InputWrapReason == "")
                    return "";
                return "the result is a rough shell around the surfaces of the file, with some thickness and its narrow gaps closed, and not its repair: " + InputWrapReason
                    + ((ResultLosses & Losses.HollowSpaceFilled) != 0 ? ". Hollow space of the file may be solid in it" : "")
                    + ((ResultLosses & Losses.UnclearHollowSpace) != 0 ? ". An inner shell of the file may be the wall of a hollow space, and its inside may be solid in it" : "")
                    + ((ResultLosses & Losses.EnclosedSpace) != 0 ? ". A solid of the file may be only an empty skin in it" : "");
            }
        }

        /// <summary>
        /// The share (0 to 1; sampled) of the result's solid that is empty in the file, where the result is a wrap of the file as given (InputWrapReason): hollow spaces, and the gaps that the wrap closes because they are narrower than
        /// about 0.7 % of the diagonal. The thickness that the wrap adds to every surface does not count. A share of the whole solid: a small part that melts in a large file hardly changes it. NaN where it was not asked (no such wrap, or one made before any repair)
        /// </summary>
        public double InputWrapFilledShare { get; private set; } = double.NaN;

        // a filled share of the wrap's solid above which the space is named as filled; a smaller one is often a tiny body stored inside out, eg a screw in a beam, and is named as unclear
        internal const double FilledByWrapMarkShare = 0.001;

        // what a wrap of the file fills and leaves out
        struct WrapFaults { public Losses Losses; public int Filled, Unclear; public double Missing, FilledShare; }

        // the caller allows the wrap in place of a refusal. (SurfaceFilesAndFailures has made it already; with RefuseOpenSurfaces the caller wants the refusal of open surfaces, which the wrap makes plates of)
        bool wraps_refused { get { return (WrapInput == InputWraps.GridFilledSpaces || WrapInput == InputWraps.SurfaceFiles) && AlphaWrapFallback && NewSurfaceFallback && RefuseOpenSurfaces == false; } }

        // after a refusal: true with the wrap in Mesh, else nothing has changed but the reason, where the file itself is unclear
        bool wrap_refused_input(DMesh3 given)
        {
            if (wraps_refused == false || given == null || given.TriangleCount == 0 || InputWrapReason != "" || wrapOfFileFailed || CancelF())
                return false;
            resultTree = null;          // (the wrap needs the memory)
            phase_timer.Restart();
            // (the file does not say whether its inner shell is a second body or the wall of a hollow space: the wrap would decide that, and see the outer shell only. The exact stages ask it of a result of theirs, so the
            // reason names it only where they had one: it is asked of the file)
            if (ResultReason.Contains(NestingAmbiguous))
                return false;
            DMesh3 reading = welded_reading(given, CancelF, false, out _) ?? given;
            bool unclear = nesting_unclear(reading);
            end_phase("surface.nesting");
            if (unclear && CancelF() == false)
                ResultReason = ResultReason == "" ? NestingAmbiguous : NestingAmbiguous + "; " + ResultReason;
            if (unclear || CancelF())
                return false;
            MeshRobustRepair wrap = wrap_as_given(given);
            if (wrap == null)
                return false;
            WrapFaults faults = faults_of_wrap(given, reading, wrap.Mesh);
            if (CancelF() || (RefuseWrapMissingVolume && (faults.Losses & Losses.EnclosedSpace) != 0))
                return false;
            take_input_wrap(wrap, given, ResultReason);
            name_faults(faults);
            // (what was measured of the refused result)
            GoneSurfaceShare = AddedSurfaceShare = FilledSpaceShare = ThickenedSurfaceShare = DividedSpaceShare = CoveredSurfaceShare = double.NaN;
            LostPieceLength = FilledPieceLength = LostSolidLength = LostSolidDepth = double.NaN;
            return true;
        }

        // the question of apply_reported to a result (#1566), asked of the file
        bool nesting_unclear(DMesh3 reading)
        {
            if (!(MinVolumeIoU > 0))
                return false;
            MeshPostRepairCleanup.NestingReadingsOutwardCached(reading, out DMesh3 nestedReading, out DMesh3 nestedUnion, out _, out int outward, null);
            return outward > 0 && CancelF() == false && MeshRepairMetrics.VolumeIoUAtLeast(solid_of(nestedReading), unoriented_solid(nestedUnion), MeshRepairMetrics.NestingBound(MinVolumeIoU), out _,
                useCells: SampleCellsInVolumeCheck, childBudget: SampleCellsChildBudget) == false;
        }

        // (nothing is refused for them: on real files most such wraps are right or usable, #3248)
        WrapFaults faults_of_wrap(DMesh3 given, DMesh3 reading, DMesh3 wrap)
        {
            var faults = new WrapFaults();
            // The walls of hollow spaces, by the shells of the file, of its bodies alone (an open sheet through a hollow space hides its wall from the count), and of the refused result, which has the space between several bodies as one
            DMesh3 bodies = without_sheets(reading), refused = Mesh.TriangleCount > 0 && ResultPath != ResultPaths.None ? Mesh : null;
            double solid = Math.Abs(MeshMeasurements.VolumeArea(wrap, wrap.TriangleIndices(), wrap.GetVertex).x), filled = 0;
            foreach (DMesh3 m in new[] { reading, bodies, refused }) {
                if (m == null || CancelF())
                    continue;
                double volume = MeshRobustRepairHollows.FilledVolume(m, m == reading ? given : m, wrap, out int count, out int unclear, CancelF);
                faults.Filled = Math.Max(faults.Filled, count);
                faults.Unclear = Math.Max(faults.Unclear, unclear);
                if (volume != 0 || double.IsNaN(volume))
                    filled = Math.Max(filled, volume / solid);
            }
            end_phase("surface.hollows");
            if (CancelF())
                return faults;
            // (and by places: a space between bodies, or behind a wall that is torn or stored twice, has no wall of its own)
            filled = Math.Max(filled, MeshRobustRepairWrapVolume.FilledByWrap(given, bodies, wrap, 2 * SurfaceWrapOffset, out faults.FilledShare, cancelF: CancelF));
            end_phase("surface.filled");
            if (filled > FilledByWrapMarkShare)
                faults.Losses |= Losses.HollowSpaceFilled;
            // (an inner shell that runs outward too, also a torn one: a body in a body, or a double wall whose inner side runs the wrong way. Solid in the wrap in both cases, and no place shows it: the winding number is 2 there)
            if (faults.Unclear > 0 || (faults.Filled > 0 && filled <= FilledByWrapMarkShare))
                faults.Losses |= Losses.UnclearHollowSpace;
            if (CancelF())
                return faults;
            DMesh3 oriented = OrientedReference(given) ?? given;
            faults.Missing = MeshRobustRepairWrapVolume.MissingShare(given, oriented, wrap);
            // (the second reading sees a body beside sheets that hide it from the first)
            if (faults.Missing > MeshRobustRepairWrapVolume.MaxMissingShare || (CancelF() == false && emptied_by(wrap, given, oriented, large_parts(reading)) > MaxSolidLostByWrap))
                faults.Losses |= Losses.EnclosedSpace;
            end_phase("surface.emptied");
            return faults;
        }
        void name_faults(WrapFaults faults)
        {
            ResultLosses |= faults.Losses;
            HollowSpacesFilled = faults.Filled;
            WrapMissingVolumeShare = faults.Missing;
            InputWrapFilledShare = faults.FilledShare;
        }

        // the parts of m that are no sheets (closed but for some holes); null if that is all of it or nothing
        static DMesh3 without_sheets(DMesh3 m)
        {
            var components = new MeshConnectedComponents(m);
            components.FindConnectedT();
            var bodies = new List<int>();
            foreach (MeshConnectedComponents.Component c in components) {
                bool closed = Array.TrueForAll(c.Indices, t => { Index3i e = m.GetTriEdges(t); return m.IsBoundaryEdge(e.a) == false && m.IsBoundaryEdge(e.b) == false && m.IsBoundaryEdge(e.c) == false; });
                if (closed || (c.Indices.Length > 3 && SolidBooleanPipeline.OpenShare(new DSubmesh3(m, c.Indices).SubMesh) <= CompletionMaxOpenShare))
                    bodies.AddRange(c.Indices);
            }
            return bodies.Count == 0 || bodies.Count == m.TriangleCount ? null : new DSubmesh3(m, bodies).SubMesh;
        }
    }
}
