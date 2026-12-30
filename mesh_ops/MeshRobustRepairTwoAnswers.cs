// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class MeshRobustRepair
    {
        // (test branch, registered on #3248) The repair gives one of two answers: the exact solid of the file, in one of its two readings, or one wrap of the file as given, always marked.
        // No grid step, no wrap of the repaired copy
        internal bool TwoAnswers;
        /// <summary> (tests) the share of the solid of the file that the wrap leaves out; and return such a wrap all the same, to look at it </summary>
        internal double SecondAnswerEmptied = double.NaN;
        internal bool KeepEmptiedForTests;

        /// <summary> ResultReason (TwoAnswers): the exact stages gave no solid, and the wrap of the file leaves out a part of its solid </summary>
        internal const string SecondAnswerEmpties = "no exact solid, and a wrap of the file would leave out a part of its solid";

        // the wrap of a mesh as it is, made once: both readings compare their refused exact results with it (shared by the copies of an instance)
        sealed class FileWrap { public DMesh3 Of; public MeshRobustRepair Wrap; }
        FileWrap fileWrap;
        MeshRobustRepair shared_wrap(DMesh3 of)
        {
            if (fileWrap.Of == null || same_mesh(fileWrap.Of, of) == false) {
                fileWrap.Wrap = wrap_as_given(of);
                fileWrap.Of = new DMesh3(of);
            }
            return fileWrap.Wrap;
        }

        // apply_core has no exact result that passed the checks: does one that only the volume check refused lack less than the wrap (the questions of KeepExactOnLoss)?
        bool keep_refused_exact(DMesh3 input)
        {
            if (asGivenCandidates.Count == 0 || CancelF())
                return false;
            MeshRobustRepair wrap = shared_wrap(input);
            if (wrap == null || CancelF())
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

        // no exact result stands: true with the wrap of the file in Mesh
        bool take_second_answer(DMesh3 given)
        {
            if (given.TriangleCount == 0)
                return false;
            string reason = ResultReason;
            resultTree = null;
            MeshRobustRepair wrap = shared_wrap(given);
            if (wrap == null || CancelF())
                return false;
            DMesh3 reading = welded_reading(given, CancelF, false, out _) ?? given, oriented = OrientedReference(given) ?? given;
            double emptied = emptied_by(wrap.Mesh, given, oriented, large_parts(reading));
            end_phase("wrap_empties");
            if (CancelF())
                return false;
            SecondAnswerEmptied = emptied;
            if (emptied > MaxSolidLostByWrap && KeepEmptiedForTests == false) {
                ResultReason = SecondAnswerEmpties;
                return false;
            }
            take_input_wrap(wrap, given, reason == "" ? InputWrapLostSurface : reason);
            return true;
        }
    }
}
