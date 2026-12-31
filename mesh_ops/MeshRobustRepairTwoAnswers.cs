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
        internal int SecondAnswerLids { get { return fileWraps == null || fileWraps.Count == 0 ? 0 : fileWraps[fileWraps.Count - 1].Lids; } }
        internal double SecondAnswerEmptiedWithLids { get { return fileWraps == null || fileWraps.Count == 0 ? double.NaN : fileWraps[fileWraps.Count - 1].EmptiedWithLids; } }
        internal double SecondAnswerHidden { get { return fileWraps == null || fileWraps.Count == 0 ? double.NaN : fileWraps[fileWraps.Count - 1].Hidden; } }

        /// <summary> ResultReason (TwoAnswers): the exact stages gave no solid, and the wrap of the file leaves out a part of its solid </summary>
        internal const string SecondAnswerEmpties = "no exact solid, and a wrap of the file would leave out a part of its solid";

        // the wrap of a mesh as it is, made once: both readings compare their refused exact results with it (shared by the copies of an instance; the readings with and without repeated triangles, and a cluster of
        // far parts, have one each). Emptied: the share of the mesh's solid that the wrap leaves out. Closed: the wrap is that of the mesh with the lids of the repair stage
        sealed class FileWrap { public DMesh3 Of; public MeshRobustRepair Wrap; public double Emptied, EmptiedWithLids = double.NaN, Hidden = double.NaN; public bool Closed; public int Lids; }
        List<FileWrap> fileWraps;
        // the meshes that the repair stage closed, of the refused exact results and the last one, in the order they were made (shared like the wraps)
        List<DMesh3> closedByRepair;
        FileWrap shared_wrap(DMesh3 of)
        {
            FileWrap w = fileWraps.Find(f => same_mesh(f.Of, of));
            if (w != null)
                return w;
            w = new FileWrap { Wrap = wrap_as_given(of), Emptied = double.NaN };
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
        const double LidDistance = 0.02;
        void close_shared_wrap(FileWrap fileWrap, DMesh3 input)
        {
            if (fileWrap.Wrap == null || fileWrap.Closed || !(fileWrap.Emptied > MaxSolidLostByWrap) || KeepEmptiedForTests)
                return;
            var tree = new DMeshAABBTree3(input, true);
            double near = LidDistance * SurfaceWrapAlpha * MeshRepairMetrics.TriangleBounds(input).DiagonalLength;
            var tried = new List<DMesh3>();
            foreach (DMesh3 from in closedByRepair) {
                if (CancelF())
                    return;
                if (from.TriangleCount == 0 || tried.Exists(m => same_mesh(m, from)))
                    continue;
                tried.Add(from);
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
                if (wrap == null || CancelF())
                    continue;
                double emptied = emptied_by_wrap(input, wrap.Mesh), hidden = front_hidden_by(input, fileWrap.Wrap.Mesh, wrap.Mesh);
                end_phase("lids_hide");
                (fileWrap.EmptiedWithLids, fileWrap.Hidden) = (emptied, hidden);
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

        // no exact result stands: true with the wrap of the file in Mesh
        bool take_second_answer(DMesh3 given)
        {
            if (given.TriangleCount == 0)
                return false;
            // (the exact stages did not fail: the file does not say whether its inner shell is a second body or the wall of a hollow space. A wrap sees the outer shell only and would fill the space)
            if (ResultReason.StartsWith(NestingAmbiguous, StringComparison.Ordinal))
                return false;
            string reason = ResultReason;
            resultTree = null;
            FileWrap fileWrap = shared_wrap(given);
            // (the exact stages saw only a part of the file, eg without the bodies that are clean and pass through)
            if (fileWrap.Lids == 0)
                close_shared_wrap(fileWrap, given);
            MeshRobustRepair wrap = fileWrap.Wrap;
            if (wrap == null || CancelF())
                return false;
            double emptied = fileWrap.Emptied;
            SecondAnswerEmptied = emptied;
            if (emptied > MaxSolidLostByWrap && KeepEmptiedForTests == false) {
                ResultReason = SecondAnswerEmpties;
                return false;
            }
            take_input_wrap(wrap, given, reason == "" ? InputWrapLostSurface : reason);
            if (fileWrap.Closed)
                ResultLosses |= Losses.OpenSpaceFilled;
            return true;
        }
    }
}
