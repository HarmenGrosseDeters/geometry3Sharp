// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class MeshRobustRepair
    {
        // (internal and off, #3248) The repair gives one of two answers: the exact solid of the file, in one of its two readings, or one wrap of the file as given, always marked.
        // No grid step, no wrap of the repaired copy
        internal bool TwoAnswers;
        /// <summary> (tests) the share of the solid of the file that the wrap leaves out; and return such a wrap all the same, to look at it </summary>
        internal double SecondAnswerEmptied = double.NaN;
        internal bool KeepEmptiedForTests;
        /// <summary> (tests) of the last try to close the openings before the wrap: the lids, the share of the solid that the wrap with them leaves out, and of the surface whose front they hide </summary>
        internal int SecondAnswerLids, SecondAnswerWraps;       // (the second: all wraps of the last Apply(), those over lids included)
        internal double SecondAnswerEmptiedWithLids = double.NaN, SecondAnswerHidden = double.NaN;

        /// <summary> ResultReason (TwoAnswers): the exact stages gave no solid, and the wrap of the file leaves out a part of its solid </summary>
        internal const string SecondAnswerEmpties = "no exact solid, and a wrap of the file would leave out a part of its solid";
        internal const string SecondAnswerTooCoarse = "no exact solid, and a wrap of the file would be too coarse for its parts, which are small against the whole", SecondAnswerFails = "no exact solid, and no wrap of the file",
            SecondAnswerFills = "a wrap of the file would fill a hollow space in it";
        /// <summary> how ResultReason and InputWrapReason start (TwoAnswers) where the exact stages gave no solid; their reason follows </summary>
        internal const string NoExactSolid = "the exact repair gives no clean solid";

        // the wrap of a mesh as it is, made once: both readings compare their refused exact results with it (shared by the copies of an instance; the readings with and without repeated triangles, and a cluster of
        // far parts, have one each). Emptied: the share of the mesh's solid that the wrap leaves out. Closed: the wrap is that of the mesh with the lids of the repair stage
        sealed class FileWrap { public DMesh3 Of; public MeshRobustRepair Wrap; public double Emptied, EmptiedWithLids = double.NaN, Hidden = double.NaN; public bool Closed; public int Lids;
            public bool Whole; public readonly List<DMesh3> Tried = new List<DMesh3>(); }     // (Whole: of the file, not of a cluster. Tried: the closed meshes whose lids were tried)
        List<FileWrap> fileWraps;
        sealed class Counter { public int Count; }
        Counter wrapsMade;
        // the meshes that the repair stage closed, of the refused exact results and the last one, in the order they were made (a cluster of far parts has its own: the lids of another one lie
        // far from it, and would all count as its lids)
        List<DMesh3> closedByRepair;
        FileWrap shared_wrap(DMesh3 of)
        {
            FileWrap w = fileWraps.Find(f => same_mesh(f.Of, of));
            if (w != null)
                return w;
            w = new FileWrap { Wrap = wrap_as_given(of), Emptied = double.NaN, Whole = wholeScene == null };
            ++wrapsMade.Count;
            if (CancelF())
                return w;
            if (w.Wrap != null)
                w.Emptied = emptied_by_wrap(of, w.Wrap.Mesh);
            w.Of = new DMesh3(of);
            fileWraps.Add(w);
            return w;
        }
        double emptied_by_wrap(DMesh3 given, DMesh3 wrap)
        {
            DMesh3 reading = welded_reading(given, CancelF, false, out _) ?? given, oriented = OrientedReference(given) ?? given;
            double emptied = emptied_by(wrap, given, oriented, large_parts(reading));
            end_phase("wrap_empties");
            return emptied;
        }

        // The wrap went in through an opening of a solid body and coats its inside: the wrap of the file together with the lids by which the repair stage closed it (no other rule finds them). The lids are what
        // of the closed mesh lies farther than LidDistance alphas from the file: one over an opening that a ball of the wrap passes (wider than 2 alpha) does, in the middle of its triangles
        // (any value below 1 leaves out only lids that such a ball does not pass)
        const double LidDistance = 0.02;
        void close_shared_wrap(FileWrap fileWrap, DMesh3 input)
        {
            if (fileWrap.Wrap == null || fileWrap.Closed || !(fileWrap.Emptied > MaxSolidLostByWrap) || KeepEmptiedForTests)
                return;
            var tree = new DMeshAABBTree3(input, true);
            double near = LidDistance * SurfaceWrapAlpha * MeshRepairMetrics.TriangleBounds(input).DiagonalLength;
            foreach (DMesh3 from in closedByRepair) {
                if (CancelF())
                    return;
                if (from.TriangleCount == 0 || fileWrap.Tried.Exists(m => same_mesh(m, from)))
                    continue;
                fileWrap.Tried.Add(from);       // (once per file: the second reading asks for the same)
                var withLids = new DMesh3(input, true, false, false, false);
                int lids = 0;
                foreach (int t in from.TriangleIndices()) {
                    Index3i v = from.GetTriangle(t);
                    Vector3d center = from.GetTriCentroid(t);
                    if (tree.FindNearestTriangle(center, near) != DMesh3.InvalidID && tree.FindNearestTriangle((center + from.GetVertex(v.a)) / 2, near) != DMesh3.InvalidID
                        && tree.FindNearestTriangle((center + from.GetVertex(v.b)) / 2, near) != DMesh3.InvalidID && tree.FindNearestTriangle((center + from.GetVertex(v.c)) / 2, near) != DMesh3.InvalidID)
                        continue;
                    withLids.AppendTriangle(withLids.AppendVertex(from.GetVertex(v.a)), withLids.AppendVertex(from.GetVertex(v.b)), withLids.AppendVertex(from.GetVertex(v.c)));
                    ++lids;
                }
                end_phase("lids");
                if (lids == 0)
                    continue;
                fileWrap.Lids = lids;
                MeshRobustRepair wrap = wrap_as_given(withLids);
                ++wrapsMade.Count;
                if (wrap == null || CancelF())
                    continue;
                double emptied = emptied_by_wrap(input, wrap.Mesh), hidden = front_hidden_by(input, fileWrap.Wrap.Mesh, wrap.Mesh);
                end_phase("lids_hide");
                (fileWrap.EmptiedWithLids, fileWrap.Hidden) = (emptied, hidden);
                // (the share left out is asked again of the answer: here it gives the next closed mesh its turn)
                if (emptied > MaxSolidLostByWrap || hidden > MaxFrontHidden)
                    continue;
                (fileWrap.Wrap, fileWrap.Emptied, fileWrap.Closed) = (wrap, emptied, true);
                return;
            }
        }

        // A lid may hide the back of a skin, eg the inside of a skull that is open below. Where it hides the front of a surface, it closed something that is no hole of a solid, eg the rim of a plate over the food on it
        // (each part gets its own lid), or the mouth of a barrel with an inner wall. The share of the area whose front, two alphas away, is free with the wrap of the file and solid with the lids. The sides are those of the
        // oriented input: a skin that it leaves inside out counts as hidden, and so does surface inside another body that was open; such a file is refused as without lids
        internal const double MaxFrontHidden = 0.01;
        const int FrontSamples = 5000;
        double front_hidden_by(DMesh3 input, DMesh3 open, DMesh3 closed)
        {
            DMesh3 m = OrientedReference(input) ?? input;
            double all = MeshMeasurements.AreaT(m, m.TriangleIndices()), step = all / FrontSamples, next = step / 2, sum = 0, away = 2 * SurfaceWrapAlpha * MeshRepairMetrics.TriangleBounds(input).DiagonalLength;
            if (!(all > 0))
                return 0;
            Func<Vector3d, bool> inOpen = MeshRepairMetrics.SolidInside(open), inClosed = MeshRepairMetrics.SolidInside(closed);
            int k = 0, hidden = 0;
            foreach (int t in m.TriangleIndices()) {
                m.GetTriInfo(t, out Vector3d n, out double area, out Vector3d _);
                sum += area;
                Index3i v = m.GetTriangle(t);
                for (; next < sum; next += step) {
                    // (places in the triangle by a sequence without gaps: the same points in every run)
                    double a = (0.5 + 0.7548776662466927 * k) % 1, b = (0.5 + 0.5698402909980532 * k) % 1;
                    ++k;
                    if (a + b > 1)
                        (a, b) = (1 - a, 1 - b);
                    Vector3d p = (1 - a - b) * m.GetVertex(v.a) + a * m.GetVertex(v.b) + b * m.GetVertex(v.c) + away * n;
                    if (inOpen(p) == false && inClosed(p))
                        ++hidden;
                }
            }
            return k == 0 ? 0 : hidden / (double)k;
        }

        // apply_core has no exact result that passed the checks: does one that only the volume check refused lack less than the wrap (the questions of KeepExactOnLoss)?
        bool keep_refused_exact(DMesh3 input)
        {
            if (CancelF())
                return false;
            foreach (AsGivenCandidate c in asGivenCandidates)
                closedByRepair.Add(c.From ?? c.Result);
            if (repairedMesh != null)
                closedByRepair.Add(repairedMesh);
            if (worse_than_the_file_wrap(input))
                return false;
            FileWrap fileWrap = shared_wrap(input);
            close_shared_wrap(fileWrap, input);
            MeshRobustRepair wrap = fileWrap.Wrap;
            if (wrap == null || asGivenCandidates.Count == 0 || CancelF())
                return false;
            double tol = lost_area_tolerance(input, wrap.stage_term(ResultPaths.AlphaWrap));
            Func<Vector3d, bool> nested = MeshRobustRepairLoss.HasToBeSolid(true, wrap.Mesh);
            AsGivenCandidate best = best_refused(input, wrap.Mesh, nested, far_surface(input, wrap.Mesh, tol), Math.Max(MeshRobustRepairLoss.MaxShare, far_surface(wrap.Mesh, input, tol)), tol);
            if (best != null) {
                filledOpenSpace = MeshRobustRepairLoss.OpenSpace(input, best.Result, wrap.Mesh, tol, out _) > OpenSpaceMarkShare;
                put_refused(best);
                stoppedBeforeNewSurface = false;
            }
            end_phase("keep_exact");
            return best != null && CancelF() == false;
        }

        // A cluster of far parts: its own wrap is only made to compare with, the answer is the wrap of the whole file. If that one leaves out no solid, a refused exact result that lacks more surface than MaxShare is
        // worse than the answer, and no wrap of the cluster is needed to say so (one for each cluster took most of the time of small files with many parts)
        bool worse_than_the_file_wrap(DMesh3 input)
        {
            if (wholeScene == null)
                return false;
            if (asGivenCandidates.Count == 0)
                return true;
            if (fileWraps.Exists(f => f.Whole && f.Wrap != null && f.Emptied <= MaxSolidLostByWrap) == false)
                return false;
            double tol = lost_area_tolerance(input, 0), layer = near_layer(input);
            return asGivenCandidates.TrueForAll(c => MeshRobustRepairLoss.Surface(input, c.Result, tol, CancelF, true, layer) > MeshRobustRepairLoss.MaxShare);
        }

        // no exact result stands: true with the wrap of the file in Mesh
        bool take_second_answer(DMesh3 given)
        {
            if (given.TriangleCount == 0 || NewSurfaceFallback == false)
                return false;
            string reason = ResultReason;
            // (a hollow space between several bodies, eg a room of walls, is no shell of the file, but one of an exact result that was refused, eg for the open sheet it lacks)
            var exact = asGivenCandidates.ConvertAll(c => c.Result);
            if (Mesh.TriangleCount > 0 && ResultPath != ResultPaths.None)
                exact.Add(new DMesh3(Mesh));
            resultTree = null;
            // (the file does not say whether its inner shell is a second body or the wall of a hollow space. A wrap sees the outer shell only and would fill the space. The exact stages ask that of a result of theirs,
            // so it is asked of the file where they gave none)
            DMesh3 reading = welded_reading(given, CancelF, false, out _) ?? given;
            bool unclear = reason.StartsWith(NestingAmbiguous, StringComparison.Ordinal) || nesting_unclear(reading);
            end_phase("nesting");
            if (unclear || CancelF()) {
                ResultReason = unclear && reason.StartsWith(NestingAmbiguous, StringComparison.Ordinal) == false ? NestingAmbiguous + "; " + reason : reason;
                return false;
            }
            FileWrap fileWrap = shared_wrap(given);
            // (the exact stages saw only a part of the file, eg without the bodies that are clean and pass through)
            if (fileWrap.Lids == 0)
                close_shared_wrap(fileWrap, given);
            MeshRobustRepair wrap = fileWrap.Wrap;
            if (CancelF())
                return false;
            if (wrap == null) {
                ResultReason = wrap_fits(given, MeshRepairMetrics.TriangleBounds(given).DiagonalLength) ? SecondAnswerFails : SecondAnswerTooCoarse;
                return false;
            }
            double emptied = fileWrap.Emptied;
            SecondAnswerEmptied = emptied;
            if (emptied > MaxSolidLostByWrap && KeepEmptiedForTests == false) {
                ResultReason = SecondAnswerEmpties;
                return false;
            }
            double hollows = hollows_filled_by(wrap.Mesh, reading, given, out int filled);
            foreach (DMesh3 m in exact) {
                if (hollows > MaxSpaceFilledByWrap || CancelF())
                    break;
                hollows = Math.Max(hollows, hollows_filled_by(wrap.Mesh, m, m, out int count));
                filled = Math.Max(filled, count);
            }
            end_phase("hollows_check");
            if (CancelF())
                return false;
            if (hollows > MaxSpaceFilledByWrap) {
                ResultReason = SecondAnswerFills + (reason == "" ? "" : "; " + reason);
                return false;
            }
            take_input_wrap(wrap, given, reason == "" ? InputWrapLostSurface : reason);
            WrapMissingVolumeShare = emptied;
            HollowSpacesFilled = filled;
            if (filled > 0)
                ResultLosses |= Losses.UnclearHollowSpace;
            if (fileWrap.Closed)
                ResultLosses |= Losses.OpenSpaceFilled;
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

        // What a wrap cannot reach is solid in it: the share of its solid that is hollow in the file. Files of many bodies often have a tiny one that is stored inside out in another, eg a screw in a beam: such a share is
        // named, not refused. An open sheet that goes through a hollow space hides it from the count, as the wall is then no longer one inside a closed body: so the closed parts are asked alone, too
        double hollows_filled_by(DMesh3 wrap, DMesh3 reading, DMesh3 given, out int filled)
        {
            filled = 0;
            double share = 0, solid = Math.Abs(MeshMeasurements.VolumeArea(wrap, wrap.TriangleIndices(), wrap.GetVertex).x);
            foreach (DMesh3 m in new[] { reading, closed_parts(reading) }) {
                if (m == null || MeshRobustRepairHollows.HasInnerShell(m) == false)
                    continue;
                double volume = MeshRobustRepairHollows.FilledVolume(m, m == reading ? given : m, wrap, out int count, CancelF);
                if (CancelF())
                    break;
                filled = Math.Max(filled, count);
                share = Math.Max(share, volume / solid);
                if (share > MaxSpaceFilledByWrap)
                    break;
            }
            return share;
        }
        // the parts of m without an open edge, null if that is all of it or nothing
        static DMesh3 closed_parts(DMesh3 m)
        {
            var components = new MeshConnectedComponents(m);
            components.FindConnectedT();
            var closed = new List<int>();
            foreach (MeshConnectedComponents.Component c in components)
                if (Array.TrueForAll(c.Indices, t => { Index3i e = m.GetTriEdges(t); return m.IsBoundaryEdge(e.a) == false && m.IsBoundaryEdge(e.b) == false && m.IsBoundaryEdge(e.c) == false; }))
                    closed.AddRange(c.Indices);
            return closed.Count == 0 || closed.Count == m.TriangleCount ? null : new DSubmesh3(m, closed).SubMesh;
        }

        // (a kept instance holds no copy of the input)
        void let_go_of_wraps()
        {
            FileWrap last = fileWraps == null || fileWraps.Count == 0 ? null : fileWraps[fileWraps.Count - 1];
            (SecondAnswerLids, SecondAnswerEmptiedWithLids, SecondAnswerHidden) = last == null ? (0, double.NaN, double.NaN) : (last.Lids, last.EmptiedWithLids, last.Hidden);
            SecondAnswerWraps = wrapsMade == null ? 0 : wrapsMade.Count;
            fileWraps = null;
            closedByRepair = null;
            wrapsMade = null;
        }
    }
}
