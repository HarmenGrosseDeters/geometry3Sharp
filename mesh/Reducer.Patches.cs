// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using gs;

namespace g3
{
    /// <summary> When Reducer reduces a mesh in patches, on all cores (see Reducer.PatchMode) </summary>
    public enum ReducerPatchMode
    {
        /// <summary> never: one queue over the whole mesh, on one core </summary>
        Off,
        /// <summary> for meshes of at least Reducer.AutoPatchTriangles triangles. The number of cores plays no part: a mesh gives the same result on every machine </summary>
        Automatic,
        /// <summary> for every mesh that is large enough to be cut </summary>
        On
    }

    /// <summary> What became of Reducer.PatchMode in the last reduction </summary>
    public enum ReducerPatchStatus
    {
        /// <summary> not asked for (Off), or nothing was reduced </summary>
        NotUsed,
        /// <summary> reduced in patches </summary>
        Used,
        /// <summary> on one core: the mesh is too small </summary>
        TooSmall,
        /// <summary> on one core: the patches can't keep to a setting (Reducer.PatchesNotUsedBecause) </summary>
        NotSupported,
        /// <summary> with PreventSelfIntersections, two patches crossed each other: the input was reduced again on one core </summary>
        PatchesCrossed
    }

    public partial class Reducer
    {
        // The mesh is cut into patches; a patch reduces a copy of its triangles with its border vertices held, and records its collapses. These are then
        // applied to the caller's mesh one patch after the other, so ids, attributes, constraints and the sums of the quadrics are kept as in the reduction
        // on one core. The next round cuts elsewhere, so that the borders are reduced too. All patches share one limit on the
        // quadric error, raised step by step, as the common queue would do it. Cuts, limits and the order of the patches depend on the mesh only, never
        // on the threads.

        /// <summary>
        /// Automatic (default), Off or On: reduce in patches on all cores. For ReduceToTriangleCount and ReduceToMaxQuadricError. The collapses come in another order than
        /// on one core, so the result is another one, of the same quality in the mean; it is the same, bit for bit, on every machine and with
        /// any number of cores. The triangle count is met as on one core; vertex and triangle ids, attributes and constraints are kept as on one core. A
        /// projection target and constraint targets are asked from several threads at the same time (as in Remesher).
        /// The reduction runs on one core as before, and PatchStatus says so, for a small mesh and for: a subclass, ReduceToVertexCount, ReduceToEdgeLength,
        /// FastCollapsePass, MaxDeviation, PairCoincidentVertices, PreventSelfIntersections on a mesh of several parts, and with Automatic a
        /// projection target that a collapse asks.
        /// With PreventSelfIntersections the result is checked as a whole; if two patches crossed each other, the input is reduced again on one core.
        /// </summary>
        public ReducerPatchMode PatchMode = ReducerPatchMode.Automatic;

        /// <summary> the smallest mesh that PatchMode Automatic reduces in patches, in triangles </summary>
        public const int AutoPatchTriangles = 500000;

        /// <summary> were patches used in the last reduction, and if not, why </summary>
        public ReducerPatchStatus PatchStatus { get; private set; }

        /// <summary> PatchStatus NotSupported: the setting that needs one core, else "" </summary>
        public string PatchesNotUsedBecause { get; private set; } = "";

        // (tests and benchmarks may set these; a different value is a different result)
        internal int PatchTriangles = 16000;
        internal double PatchFirstRoundShare = 0.75;
        internal double PatchCheapShare = 0.25;
        /// <summary> (tests) sees the mesh after the patches, before the check </summary>
        internal Action<DMesh3> AfterPatches;
        /// <summary> (tests) how many patches the last round had </summary>
        internal int PatchCount;
        /// <summary> (tests) the fewest triangles for each held vertex that a patch of a whole round was reduced to </summary>
        internal double FewestPerBorderVertex;
        /// <summary> (tests) the vertices on the borders of the last round's patches </summary>
        internal List<int> PatchBorder;
        /// <summary> (tests) if set: where the borders of all rounds were </summary>
        internal List<Vector3d> BorderPositions;

        /// <summary> (tests) after a reduction: the error of a vertex at its place, as ReduceToMaxQuadricError limits it </summary>
        internal double VertexErrorForTests(int v) { return evaluate(ref vertQuadrics[v], mesh.GetVertex(v)) / frame_error_limit(1); }

        /// <summary> (tests) after a reduction: the largest error_estimate of a vertex at its place </summary>
        internal double LargestVertexErrorForTests()
        {
            double largest = 0;
            foreach (int v in mesh.VertexIndices()) {
                double e = error_estimate(ref vertQuadrics[v], mesh.GetVertex(v));
                if (e > largest) largest = e;       // (not for a NaN, see note_error)
            }
            return largest;
        }

        // a patch: the first seamVertices vertices are its border. No collapse moves or removes them, and none makes an edge between two of them, as the
        // whole mesh may have that edge in another patch
        int seamVertices = 0;
        bool collapse_touches_seam(int a, int b)
        {
            bool sa = a < seamVertices, sb = b < seamVertices;
            if (sa && sb)
                return true;
            if (sa == sb)
                return false;
            int keep = sa ? a : b, gone = sa ? b : a;
            if (mesh.VerticesRefCounts.refCount(keep) > 256)
                return true;            // (the count of a vertex is a short, and the other patches add to it too)
            foreach (int v in mesh.VtxVerticesFast(gone))
                if (v < seamVertices && v != keep && mesh.FindEdge(v, keep) == DMesh3.InvalidID)
                    return true;
            return false;
        }

        // DMesh3.CollapseEdge refuses two kinds of collapse by triangles that may be in another patch: one that leaves a triangle with all three corners on
        // the border (the whole mesh may have that triangle, eg in a tetrahedron), and one of an inner edge between two vertices of open borders.
        // (whether the border vertex is on an open border can change: where two closed fans in two patches meet at it, each patch could pull an open border into it)
        bool collapse_fails_in_whole_mesh(int a, int b, int c, int d)
        {
            if (d == DMesh3.InvalidID || (a >= seamVertices && b >= seamVertices))
                return false;
            int keep = a < seamVertices ? a : b, gone = a < seamVertices ? b : a;
            if (mesh.IsBoundaryVertex(gone))
                return true;
            if (c >= seamVertices || d >= seamVertices)
                return false;
            int ecd = mesh.FindEdge(c, d);
            if (ecd != DMesh3.InvalidID)
                foreach (int v in mesh.GetEdgeOpposingV(ecd).array)
                    if (v == gone) return true;
            return false;
        }

        // a patch: the most error that a border vertex may take here. All patches around it add to the same vertex, which stays in place, and none sees what the
        // others add. So each may use an equal part of what the vertex has left below the limit: the errors at one place add up, and the sum keeps to the limit
        int[] seamParts;
        double[] seamError;
        double seam_error_limit(int v, double limit)
        {
            double left = limit - seamError[v];
            return left > 0 ? seamError[v] + left / seamParts[v] : limit;
        }

        // a patch: the ids of its vertices in the whole mesh (a constraint target is asked with them); else null
        int[] vertexOf;

        // A patch: the largest error (error_estimate) of a collapse, else infinite. The collapses above it are left to the common queue. Where many small parts keep most of the
        // triangles, few are left for a large one, and which ones decides its shape: patches would take dear collapses inside while cheap ones wait at their borders. And if the
        // count can't be reached, the common queue can go back (Reducer.StepBack.cs), the patches can't
        double patchErrorLimit = double.PositiveInfinity;
        /// <summary> the largest error in a patch, as a share of the one that a run which misses its count goes back to (StepBackError); infinite: any (tests) </summary>
        internal double PatchErrorShare = 1.0 / 64;

        // the error limit is already in the frame of the quadrics
        bool limitInFrame;

        // a Reducer for a step inside another operation: on one core, whatever the size, and count first. Those run several reductions at once themselves, and their results were judged with this one
        internal static Reducer OnOneCore(DMesh3 mesh) { return new Reducer(mesh) { PatchMode = ReducerPatchMode.Off, KeepShape = false }; }

        // why the patches can't be used with these settings, or null
        string patches_not_supported()
        {
            if (GetType() != typeof(Reducer)) return "subclass";
            if (ReduceMode == TargetModes.VertexCount) return "ReduceToVertexCount";
            if (ReduceMode == TargetModes.MinEdgeLength) return "ReduceToEdgeLength";
            // (each patch would count the volume for itself)
            if (volumeLimit < double.PositiveInfinity) return "KeepShape";
            if (MaxDeviation > 0) return repeatsForShape ? "KeepShape" : "MaxDeviation";       // (MaxDeviationTwoSided does nothing without it)
            if (SampleDeviation > 0) return "SampleDeviation";
            if (PairCoincidentVertices) return "PairCoincidentVertices";
            if (KeepClearOf != null) return "KeepClearOf";
            if (ReplayLog != null || LocalizedSelfIntersectionVertices != null || LocalizedDeviationVertices != null) return "localized replay";
            if (PreventSelfIntersections && PreventPartJumps && PartSides.Of(mesh) != null) return "PreventSelfIntersections on several parts";
            foreach (int v in mesh.VertexIndices())
                if (mesh.VerticesRefCounts.refCount(v) > 16000) return "a vertex with more than 16,000 triangles";      // (a patch can't see the limit of the count)
            if (!all_finite(mesh)) return "a coordinate that is not finite";
            return null;
        }

        // (a target is the caller's code and may keep a state: only who sets On has it asked from several threads)
        bool collapses_ask_a_target()
        {
            if (target != null && EnableInlineProjection)
                return true;
            if (constraints != null)
                foreach (KeyValuePair<int, VertexConstraint> v in constraints.VertexConstraintsItr())
                    if (v.Value.Target != null) return true;
            return false;
        }

        // nothing of an earlier reduction is left standing
        void reset_patch_status()
        {
            PatchStatus = ReducerPatchStatus.NotUsed;
            PatchesNotUsedBecause = "";
            PatchCount = 0;
            FewestPerBorderVertex = double.MaxValue;
            PatchBorder = null;
        }

        // (called once per reduction, after the check that anything is to be done)
        bool use_patches()
        {
            reset_patch_status();
            if (PatchMode == ReducerPatchMode.Off || (ReduceMode == TargetModes.TriangleCount && mesh.TriangleCount <= TargetCount))
                return false;
            if (mesh.TriangleCount <= 2 * PatchTriangles || (PatchMode == ReducerPatchMode.Automatic && mesh.TriangleCount < AutoPatchTriangles)) {
                PatchStatus = ReducerPatchStatus.TooSmall;
                return false;
            }
            string why = patches_not_supported();
            if (why == null && PatchMode == ReducerPatchMode.Automatic && collapses_ask_a_target())
                why = "a projection target";
            if (why != null) {
                PatchStatus = ReducerPatchStatus.NotSupported;
                PatchesNotUsedBecause = why;
                return false;
            }
            return true;
        }

        // The caller's cancel function may keep a state, so only the thread that started the reduction asks it; the others see what it was told. (It works on patches
        // too, and looks again between two steps)
        int patchCaller;                // the id of that thread in a reduction with patches, else 0
        volatile bool patchCancelled;
        /// <summary> (as in the base class; in a reduction with patches the caller's function is asked on the caller's thread only) </summary>
        protected override bool Cancelled()
        {
            if (patchCaller == 0)
                return base.Cancelled();
            if (Environment.CurrentManagedThreadId == patchCaller && patchCancelled == false && base.Cancelled())
                patchCancelled = true;
            return patchCancelled;
        }

        // every setting that a collapse asks for (the test ReducerPatchTests.EverySettingReachesThePatches holds the list complete)
        internal void CopySettingsTo(Reducer r)
        {
            r.AllowCollapseFixedVertsWithSameSetID = AllowCollapseFixedVertsWithSameSetID;
            r.EdgeFlipTolerance = EdgeFlipTolerance;
            r.MinCollapseTriangleQuality = MinCollapseTriangleQuality;
            r.CollapseQualityAgainstWorst = CollapseQualityAgainstWorst;
            r.MinimizeQuadricPositionError = MinimizeQuadricPositionError;
            r.AreaWeightedQuadrics = AreaWeightedQuadrics;
            r.BoundaryQuadricWeight = BoundaryQuadricWeight;
            r.FeatureAngle = FeatureAngle;
            r.FeatureQuadricWeight = FeatureQuadricWeight;
            r.QuadricRegularization = QuadricRegularization;
            r.PreventSelfIntersections = PreventSelfIntersections;
            r.PreventPartJumps = PreventPartJumps;
            r.PreventFoldOver = PreventFoldOver;
            r.MinCollapseTriangleAreaRelative = MinCollapseTriangleAreaRelative;
            r.BoundaryTriangleMinNormalDot = BoundaryTriangleMinNormalDot;
            r.ReferenceNormalMinLength = ReferenceNormalMinLength;
            r.LimitOptimalPoint = LimitOptimalPoint;
            r.CostConstrainedPoint = CostConstrainedPoint;
            r.ProjectionMode = ProjectionMode;
            r.Progress = Progress;
        }

        sealed class PatchReducer : Reducer
        {
            readonly Reducer of;
            protected override bool Cancelled() { return of.Cancelled(); }

            HashSet<int> refused;           // edges whose collapse went over the limit of a step: tried again at the next

            public PatchReducer(Reducer whole, int[] all, Index2i range, int[] seam, int[] localOf) : base(DMesh3.WithoutNormals())
            {
                of = whole;
                whole.CopySettingsTo(this);
                target = whole.target;
                DMesh3 m = whole.mesh;
                // (localOf: shared by the patches; a vertex that is not on a border is of one patch only. The entry is checked against back, so it need not be cleared)
                int count = range.b - range.a;
                var ofSeam = new Dictionary<int, int>();
                var back = new List<int>(count / 2 + 64);
                for (int i = range.a; i < range.b; ++i) {
                    Index3i tv = m.GetTriangle(all[i]);
                    for (int j = 0; j < 3; ++j)
                        if (seam[tv[j]] > 0 && !ofSeam.ContainsKey(tv[j])) {
                            ofSeam[tv[j]] = mesh.AppendVertex(m.GetVertex(tv[j]));
                            back.Add(tv[j]);
                        }
                }
                seamVertices = back.Count;
                int local(int v)
                {
                    if (seam[v] > 0)
                        return ofSeam[v];
                    int s = localOf[v];
                    if (s < back.Count && back[s] == v)
                        return s;
                    localOf[v] = s = mesh.AppendVertex(m.GetVertex(v));
                    back.Add(v);
                    return s;
                }
                for (int i = range.a; i < range.b; ++i) {
                    Index3i tv = m.GetTriangle(all[i]);
                    int s = mesh.AppendTriangle(local(tv.a), local(tv.b), local(tv.c));
                    if (s < 0)
                        throw new InvalidOperationException("Reducer: a patch is not manifold (internal error)");
                    if (whole.is_flat_triangle(all[i]))
                        (flatTriangles = flatTriangles ?? new HashSet<int>()).Add(s);
                }
                vertexOf = back.ToArray();
                if (whole.constraints != null)
                    copy_constraints(whole);

                // the state that belongs to the whole mesh: frame, quadrics, reference normals, area limit
                quadricOrigin = whole.quadricOrigin; quadricScale = whole.quadricScale; reachBox = whole.reachBox;
                MinCollapseTriangleArea = whole.MinCollapseTriangleArea;
                int n = vertexOf.Length;
                vertQuadrics = new QuadricError[n];
                if (whole.refNormals != null) { refNormals = new Vector3d[n]; refLengths = new double[n]; }
                // a border vertex is held like one of the mesh's boundary with PreserveBoundaryShape: it stays in place, and the collapses onto it are priced there
                IsBoundaryVtxCache = new bool[n];
                bool keepsBoundary = whole.PreserveBoundaryShape && whole.HaveBoundary;
                for (int v = 0; v < n; ++v) {
                    vertQuadrics[v] = whole.vertQuadrics[vertexOf[v]];
                    if (refNormals != null) { refNormals[v] = whole.refNormals[vertexOf[v]]; refLengths[v] = whole.refLengths[vertexOf[v]]; }
                    IsBoundaryVtxCache[v] = v < seamVertices || (keepsBoundary && whole.IsBoundaryV(vertexOf[v]));
                }
                HaveBoundary = true;
                PreserveBoundaryShape = true;
                patchErrorLimit = whole.stepBackLimit * whole.PatchErrorShare;
                seamParts = new int[seamVertices];
                seamError = new double[seamVertices];
                for (int v = 0; v < seamVertices; ++v) {
                    seamParts[v] = seam[vertexOf[v]];
                    seamError[v] = evaluate(ref vertQuadrics[v], mesh.GetVertex(v));
                }

                ReduceMode = TargetModes.MaxQuadricError;
                limitInFrame = true;
                MinEdgeLength = double.MaxValue;
                collapseLog = new List<Index2i>(); collapsePositions = new List<Vector3d>();
                ensure_triangle_grid();
                ensure_parts();
                InitializeQueue();
                bowtieState = new sbyte[mesh.MaxVertexID];
                bowtieStamp = mesh.ShapeTimestamp;
                refused = new HashSet<int>();
            }

            void copy_constraints(Reducer whole)
            {
                constraints = new MeshConstraints();
                for (int v = 0; v < vertexOf.Length; ++v) {
                    VertexConstraint vc = VertexConstraint.Unconstrained;
                    if (!whole.constraints.GetVertexConstraint(vertexOf[v], ref vc))
                        continue;
                    constraints.SetOrUpdateVertexConstraint(v, vc);
                }
                foreach (int e in mesh.EdgeIndices()) {
                    Index2i ev = mesh.GetEdgeV(e);
                    int of = whole.mesh.FindEdge(vertexOf[ev.a], vertexOf[ev.b]);
                    if (whole.constraints.HasEdgeConstraint(of))
                        constraints.SetOrUpdateEdgeConstraint(e, whole.constraints.GetEdgeConstraint(of));
                }
            }

            public int Triangles { get { return mesh.TriangleCount; } }

            // errors at even shares of the sorted queue
            public void AddErrors(List<double> to)
            {
                var errors = new List<double>();
                foreach (int e in mesh.EdgeIndices())
                    if (EdgeQueue.Contains(e))
                        errors.Add(evaluate(ref EdgeQuadrics[e].q, EdgeQuadrics[e].collapse_pt));
                errors.Sort();
                for (int i = 0; i < 64 && errors.Count > 0; ++i)
                    to.Add(errors[(int)((long)(errors.Count - 1) * i / 63)]);
            }

            /// <summary>
            /// how many edges have an error up to the limit: cheap, those that the patch may take, and left, those above patchErrorLimit, which wait for the common queue
            /// </summary>
            public void CountBelow(double limit, out int cheap, out int left)
            {
                cheap = left = 0;
                foreach (int e in mesh.EdgeIndices()) {
                    Vector3d at = EdgeQuadrics[e].collapse_pt;
                    if (!(evaluate(ref EdgeQuadrics[e].q, at) <= limit))
                        continue;
                    if (patchErrorLimit < double.PositiveInfinity && error_estimate(ref EdgeQuadrics[e].q, at) > patchErrorLimit)
                        ++left;
                    else if (EdgeQueue.Contains(e))
                        ++cheap;
                }
            }

            /// <summary>
            /// collapses in the order of the error, up to the limit (of the frame), while the patch has more triangles than atLeast. true: stopped by atLeast, with
            /// edges below the limit left
            /// </summary>
            public bool Continue(double limit, int atLeast)
            {
                MaxQuadricError = limit;
                if (refused.Count > 0) {
                    var again = new List<int>(refused);
                    again.Sort();
                    refused.Clear();
                    foreach (int e in again)
                        if (mesh.IsEdge(e) && !EdgeQueue.Contains(e))
                            EdgeQueue.Insert(e, queue_priority(e, evaluate(ref EdgeQuadrics[e].q, EdgeQuadrics[e].collapse_pt)));
                }
                float last = priority(limit);
                int steps = 0;
                while (EdgeQueue.Count > 0 && mesh.TriangleCount > atLeast && !(EdgeQueue.FirstPriority > last)) {
                    if ((++steps & 255) == 0 && Cancelled())
                        return false;
                    int eid = EdgeQueue.Dequeue();
                    if (!mesh.IsEdge(eid))
                        continue;
                    int kept;
                    enforceQuadricBudget = true;
                    ProcessResult result = CollapseEdge(eid, EdgeQuadrics[eid].collapse_pt, out kept);
                    enforceQuadricBudget = false;
                    if (result == ProcessResult.Ok_Collapsed) {
                        vertQuadrics[kept] = EdgeQuadrics[eid].q;
                        UpdateNeighbours(kept);
                    } else if (result == ProcessResult.Ignored_TooFarOutside)
                        queue_with_point_on_edge(eid);
                    else if (result == ProcessResult.Ignored_ExceedsQuadricError)
                        refused.Add(eid);
                }
                return mesh.TriangleCount <= atLeast && EdgeQueue.Count > 0 && !(EdgeQueue.FirstPriority > last);
            }

            /// <summary> the same collapses on the whole mesh </summary>
            public void ApplyTo(Reducer whole)
            {
                for (int i = 0; i < collapseLog.Count; ++i)
                    whole.apply_collapse(vertexOf[collapseLog[i].a], vertexOf[collapseLog[i].b], collapsePositions[i]);
            }
        }

        // a collapse that a patch has tested: the edit and the sums of CollapseEdge, without its tests
        void apply_collapse(int keep, int remove, Vector3d position)
        {
            int eid = mesh.FindEdge(keep, remove);
            DMesh3.EdgeCollapseInfo info;
            MeshResult result = MeshResult.Failed_NotAnEdge;
            info = new DMesh3.EdgeCollapseInfo();
            if (eid == DMesh3.InvalidID || (result = mesh.CollapseEdge(keep, remove, out info)) != MeshResult.Ok)
                throw new InvalidOperationException("Reducer: a collapse of a patch does not fit the whole mesh (internal error): " + result);
            mesh.SetVertex(keep, position);
            vertQuadrics[keep] = new QuadricError(ref vertQuadrics[keep], ref vertQuadrics[remove]);
            note_error(keep);
            if (refNormals != null) {
                refNormals[keep] += refNormals[remove];
                refLengths[keep] += refLengths[remove];
            }
            if (collapseLog != null) {
                collapseLog.Add(new Index2i(keep, remove));
                collapsePositions.Add(position);
            }
            if (constraints != null) {
                constraints.ClearEdgeConstraint(eid);
                constraints.ClearEdgeConstraint(info.eRemoved0);
                if (info.eRemoved1 != DMesh3.InvalidID)
                    constraints.ClearEdgeConstraint(info.eRemoved1);
                constraints.ClearVertexConstraint(remove);
            }
        }

        // the setup of the whole mesh, its three independent parts at the same time (the bounds, which two of them read, first)
        void setup_in_parallel()
        {
            AxisAlignedBox3d bounds = mesh.CachedBounds;
            gParallel.ForRange(3, i => {
                if (i == 0) InitializeVertexQuadrics();
                else if (i == 1) ensure_reference_normals();
                else Precompute();
            });
        }

        // reduce_in_patches, and with PreventSelfIntersections the check that no two patches crossed; if they did, the input again, whose quadrics are then
        // set up for the queue on one core. false: cancelled (with the option the mesh is then the input: it has not been checked)
        bool reduce_in_patches_checked()
        {
            DMesh3 before = PreventSelfIntersections ? new DMesh3(mesh) : null;
            MeshConstraints constraintsBefore = before == null || constraints == null ? null : constraints.Copy();
            bool finished = reduce_in_patches();
            AfterPatches?.Invoke(mesh);
            if (finished && PatchCount == 0) {      // (the mesh could not be cut: all triangles at one place)
                PatchStatus = ReducerPatchStatus.TooSmall;
                return true;
            }
            if (finished && (before == null || !crosses(mesh) || crossing_pairs(mesh) <= crossing_pairs(before))) {
                PatchStatus = ReducerPatchStatus.Used;
                if (ReduceMode == TargetModes.MaxQuadricError)
                    queue_at(PatchBorder);
                return true;
            }
            if (before == null)
                return false;
            mesh.Copy(before);
            if (constraints != null)
                constraints.CopyFrom(constraintsBefore);
            if (collapseLog != null) { collapseLog.Clear(); collapsePositions.Clear(); }
            if (finished == false || Cancelled())
                return false;
            PatchStatus = ReducerPatchStatus.PatchesCrossed;
            largestError = 0;
            setup_in_parallel();
            return !Cancelled();
        }

        // the queue starts with the edges at these vertices and their neighbours only: the patches are done with all others
        void queue_at(List<int> vertices)
        {
            if (vertices == null)
                return;
            replayRest = new bool[mesh.MaxVertexID];
            foreach (int v in vertices) {
                if (!mesh.IsVertex(v))
                    continue;
                replayRest[v] = true;
                foreach (int nb in mesh.VtxVerticesFast(v))
                    replayRest[nb] = true;
            }
        }

        // The reduction in patches, up to a few collapses that are left at the last borders. Needs the quadrics and reference normals of the whole mesh.
        // false: cancelled
        bool reduce_in_patches()
        {
            // the last round, near the borders: how many steps from them it goes, and how much of the surplus at a border it is counted on to take
            const int BorderSteps = 3;
            const double BorderShare = 0.8;
            // no patch round goes below this many triangles for each held vertex, neither the whole mesh nor a patch
            const int TrianglesPerBorderVertex = 4;
            const double StallFactor = 1 << 12;
            // a patch of n triangles has about 4 sqrt(n / 2) vertices on its border: they stay below about a third of the patch
            double mostPerRound = Math.Max(2, Math.Sqrt(PatchTriangles / 2.0) / 11);
            double[] CutAt = { 0.5, 0.37, 0.44, 0.6 };
            bool toCount = ReduceMode == TargetModes.TriangleCount;
            double maxError = frame_error_limit(MaxQuadricError);
            StageProgressReporter rep = activeProgress;
            int start = mesh.TriangleCount, units = toCount ? start - TargetCount : 0;
            if (rep != null) {
                rep.BeginStage("collapse in patches", units);
                if (Cancelled())
                    return false;
            }
            double error = 0;
            int[] localOf = null, seam = null;
            // Rounds over the whole mesh, each with other cuts. One that has less than a factor of 4 to go does it inside the patches, and the round after it, the
            // last, works only near its borders. One that has more goes a share of the way. A mesh that has become small is left to the common queue
            bool nearBorders = false, last = false;
            for (int round = 0; !last; ++round) {
                last = nearBorders;
                if (round > 0 && toCount) {
                    reduce_what_every_cut_holds(seam, localOf, error);
                    if (Cancelled())
                        return false;
                }
                if (!last && round > 0 && toCount && mesh.TriangleCount <= 2 * PatchTriangles)
                    break;
                int before = mesh.TriangleCount;
                bool wholeWay = !toCount || mesh.TriangleCount < 4L * TargetCount, stalled = false;
                int[] all;
                if (nearBorders)
                    all = PatchCuts.Near(mesh, PatchBorder, BorderSteps);
                else {
                    all = new int[mesh.TriangleCount];
                    int n = 0;
                    foreach (int t in mesh.TriangleIndices()) all[n++] = t;
                }
                int[] owner;
                List<Index2i> parts = PatchCuts.Cut(mesh, all, nearBorders ? PatchTriangles / 4 : PatchTriangles, CutAt[round % CutAt.Length], out owner);
                int K = parts.Count;
                if (round == 0 && K < 2)
                    break;
                seam = PatchCuts.Seam(mesh, owner);
                PatchCount = K;
                PatchBorder = new List<int>();
                for (int v = 0; v < seam.Length; ++v) if (seam[v] > 0) { PatchBorder.Add(v); BorderPositions?.Add(mesh.GetVertex(v)); }
                if (localOf == null) localOf = new int[mesh.MaxVertexID];
                var patches = new PatchReducer[K];
                for_each_patch(K, k => { patches[k] = new PatchReducer(this, all, parts[k], seam, localOf); });
                if (Cancelled())
                    return false;

                if (toCount) {
                    if (round == 0)
                        error = first_error(patches, 0.4 * (1 - TargetCount / (double)start));
                    // (the triangles of the patches; the others stay)
                    int total = all.Length, others = mesh.TriangleCount - total;
                    int goal = TargetCount - others;
                    if (nearBorders)
                        goal += total / 200;                                                // (the rest: finish_in_patches)
                    else if (wholeWay)
                        goal = (int)Math.Min(total, goal + 2 * BorderShare * PatchBorder.Count * (1 - goal / (double)total));     // (what the last round will take at the borders)
                    else                                                                    // a share of the way, in the logarithm of the count, and no more than the borders allow
                        goal = Math.Max(goal, (int)(total / Math.Min(mostPerRound, exp2_about(PatchFirstRoundShare * log2_about(total / (double)goal)))));
                    // (long borders, eg of thin or folded parts: what the held vertices leave can't be reached without ruining the rest)
                    if (goal < TrianglesPerBorderVertex * PatchBorder.Count) {
                        goal = TrianglesPerBorderVertex * PatchBorder.Count;
                        wholeWay = false;
                    }
                    goal = Math.Max(1, goal);
                    double factor = 4, levelError = error;
                    int beforeLimit = total, level = total;
                    var cheap = new int[K]; var left = new int[K]; var held = new bool[K]; var full = new bool[K];
                    for (int step = 0; step < 200 && total > goal; ++step) {
                        double limit = error;
                        // each patch may take a part of what is left to do that goes by its number of edges below the limit, so the sum never passes the goal
                        for_each_patch(K, k => { patches[k].CountBelow(limit, out cheap[k], out left[k]); });
                        // A patch that has reached its own lowest count (a dense part of which the whole mesh would keep few triangles) waits for the next round, with
                        // other cuts. What it would still give up to this limit counts as done, else the others would have to give it.
                        // So do the collapses left to the common queue: else the limit rises until dear ones, which one core would not do at this count, take their place
                        long sum = 0, waiting = 0;
                        for (int k = 0; k < K; ++k) {
                            full[k] = !nearBorders && patches[k].Triangles <= TrianglesPerBorderVertex * patches[k].seamVertices;
                            if (full[k]) waiting += 2L * cheap[k] / 3;      // (a collapse takes 2 triangles and 3 edges)
                            else sum += cheap[k];
                            waiting += 2L * left[k] / 3;
                        }
                        if (waiting > 0) {
                            wholeWay = false;
                            if (total - waiting <= 1.01 * goal)
                                break;
                        }
                        double each = sum == 0 ? 0 : (total - waiting - goal) / (double)sum;
                        for_each_patch(K, k => {
                            int n = patches[k].Triangles;
                            held[k] = !full[k] && patches[k].Continue(limit, Math.Max(n - (int)(each * cheap[k]), nearBorders ? 0 : TrianglesPerBorderVertex * patches[k].seamVertices));
                        });
                        int beforeStep = total;
                        total = 0;
                        bool anyHeld = false;
                        for (int k = 0; k < K; ++k) { total += patches[k].Triangles; anyHeld |= held[k]; }
                        if (Cancelled())
                            return false;
                        if (rep != null)
                            rep.ReportUnits("collapse in patches", Math.Min(units, start - total - others), units);
                        double need = (total - waiting) / (double)goal;
                        if (need <= 1.01)
                            break;
                        if (anyHeld && beforeStep - total > (total - waiting - goal) / 8)
                            continue;           // (others had less to do than their part: the same limit again)
                        // the next limit, from how far the last one went
                        double went = log2_about(beforeLimit / (double)total);
                        beforeLimit = total;
                        factor = went > 1e-4 ? Math.Min(8, Math.Max(1.05, exp2_about(log2_about(factor) * 0.7 * log2_about(need) / went))) : 8;
                        error *= factor;
                        // a limit that rises by far for almost nothing: the collapses that one core would make next are held by the borders. The common queue goes on
                        if (total < 0.98 * level) {
                            level = total;
                            levelError = error;
                        } else if (levelError > 0 && error > StallFactor * levelError) {
                            error = levelError;
                            stalled = true;
                            break;
                        }
                        if (!(error <= double.MaxValue))
                            break;
                    }
                    if (nearBorders && !stalled)
                        finish_in_patches(patches, total, TargetCount - others, 2 * error);
                } else
                    for_each_patch(K, k => { patches[k].Continue(maxError, 0); });
                if (Cancelled())
                    return false;
                for (int k = 0; k < K; ++k) {
                    if (!nearBorders && toCount && patches[k].collapseLog.Count > 0)
                        FewestPerBorderVertex = Math.Min(FewestPerBorderVertex, patches[k].Triangles / (double)patches[k].seamVertices);
                    patches[k].ApplyTo(this);
                    patches[k] = null;
                }
                if (stalled)
                    break;
                nearBorders = wholeWay;
                if (!wholeWay && mesh.TriangleCount > 0.9 * before)
                    break;              // (what is left is held by constraints or tests)
            }
            if (rep != null && toCount)
                rep.CompleteStage("collapse in patches", units);
            return true;
        }

        // Triangles that run across the whole mesh (eg the flat bottom of a relief: two rows of vertices far apart) have their ends in different patches wherever the
        // cut is, so all their vertices are held in every round. Between two rounds, where many edges at the last borders are far cheaper than the limit reached
        // (one core would have taken them long ago), the surroundings of all borders become one patch without a cut, and it takes the collapses
        // well below that limit. (The strict sign keeps ordinary meshes out, which would only lose time. Taking only edges as cheap as the sign left needles on a bottom that is
        // uneven by a thousandth of an edge.)
        void reduce_what_every_cut_holds(int[] seam, int[] localOf, double limit)
        {
            const int Steps = 3;
            const int Few = 100;            // (a handful of cheap edges is no loss, and small meshes go to the common queue)
            const double Cheap = 1.0 / 1024;
            int edges = 0;
            foreach (int a in PatchBorder) {
                if (!mesh.IsVertex(a))
                    continue;
                foreach (int b in mesh.VtxVerticesFast(a)) {
                    if (b < a || seam[b] == 0)
                        continue;
                    QuadricError q = edge_quadric(a, b);
                    if (Math.Min(evaluate(ref q, mesh.GetVertex(a)), evaluate(ref q, mesh.GetVertex(b))) <= Cheap * limit)
                        ++edges;
                }
            }
            if (2 * edges / 3 <= Math.Max(Few, TargetCount / 2000))      // (a collapse takes 2 triangles and 3 edges)
                return;
            int[] near = PatchCuts.Near(mesh, PatchBorder, Steps);
            var owner = new int[mesh.MaxTriangleID];
            for (int t = 0; t < owner.Length; ++t) owner[t] = -1;
            foreach (int t in near) owner[t] = 0;
            var patch = new PatchReducer(this, near, new Index2i(0, near.Length), PatchCuts.Seam(mesh, owner), localOf);
            patch.Continue(PatchCheapShare * limit, Math.Max(1, TargetCount - (mesh.TriangleCount - near.Length)));
            TakenWithoutCut += near.Length - patch.Triangles;
            patch.ApplyTo(this);
        }
        /// <summary> (tests) how many triangles reduce_what_every_cut_holds took </summary>
        internal int TakenWithoutCut;

        // body(k) for every patch, in parallel, one at a time (ForIndex takes a patch as soon as a thread is free); the exception of a single patch as it is
        static void for_each_patch(int count, Action<int> body)
        {
            try {
                gParallel.ForIndex(count, body);
            } catch (AggregateException e) when (e.InnerExceptions.Count == 1) {
                System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture(e.InnerExceptions[0]).Throw();
            }
        }

        // The last collapses to the exact count: every patch does its share (largest remainders first, ties by the number of the patch), then what is
        // left one patch after the other
        void finish_in_patches(PatchReducer[] patches, int total, int goal, double limit)
        {
            int rest = total - goal, K = patches.Length, given = 0;
            if (rest <= 0 || rest > TargetCount / 10)
                return;
            var share = new int[K]; var remainder = new double[K]; var order = new int[K];
            for (int k = 0; k < K; ++k) {
                double s = (double)rest * patches[k].Triangles / total;
                share[k] = (int)s; remainder[k] = s - share[k]; given += share[k]; order[k] = k;
            }
            Array.Sort(order, (a, b) => remainder[a] != remainder[b] ? remainder[b].CompareTo(remainder[a]) : a.CompareTo(b));
            for (int i = 0; i < rest - given && i < K; ++i) share[order[i]]++;
            // (a collapse takes up to 2 triangles: stopped one above, the share is never passed)
            for_each_patch(K, k => { patches[k].Continue(limit, patches[k].Triangles - share[k] + 1); });
            total = 0;
            for (int k = 0; k < K; ++k) total += patches[k].Triangles;
            for (int k = 0; k < K && total > goal; ++k) {
                int before = patches[k].Triangles;
                patches[k].Continue(limit, before - 1);
                total += patches[k].Triangles - before;
            }
        }

        // an error that this share of the edges stay below (the first positive one if that is 0)
        static double first_error(PatchReducer[] patches, double share)
        {
            var errors = new List<double>();
            foreach (PatchReducer p in patches)
                p.AddErrors(errors);
            errors.Sort();
            foreach (double e in errors)
                if (e > 0)
                    return Math.Max(e, errors[(int)(share * (errors.Count - 1))]);
            return 0;
        }

        // the logarithm to base 2 and its inverse, linear between the powers of two: only for the size of the steps, and without the functions of the
        // platform's math library, whose last bit differs between systems
        static double log2_about(double x)
        {
            int e = exponent_of(x);
            return e + (x * pow2(-e) - 1);
        }
        static double exp2_about(double y)
        {
            double e = Math.Floor(y);
            return (1 + (y - e)) * pow2((int)e);
        }
    }

    /// <summary> cuts of a mesh into patches of nearby triangles (Reducer.PatchMode) </summary>
    static class PatchCuts
    {
        /// <summary>
        /// Cuts groups of more than size triangles across the longest axis of their centers, at the given share of them, until none is larger. tid: the triangles,
        /// sorted into the patches (ranges [a, b) in the result). owner: the patch of each triangle, -1 for a triangle that is not in tid. The same for every number
        /// of threads and at every 2^k scale
        /// </summary>
        public static List<Index2i> Cut(DMesh3 m, int[] tid, int size, double share, out int[] owner)
        {
            var center = new Vector3d[m.MaxTriangleID];
            int n = tid.Length, blocks = 1 + n / 4096;
            gParallel.ForRange(blocks, k => {
                for (int i = (int)((long)n * k / blocks), end = (int)((long)n * (k + 1) / blocks); i < end; ++i)
                    center[tid[i]] = m.GetTriCentroid(tid[i]);
            });
            var level = new List<Index2i>(); var done = new List<Index2i>();
            (n > size ? level : done).Add(new Index2i(0, n));
            while (level.Count > 0) {
                var mid = new int[level.Count];
                List<Index2i> now = level;
                gParallel.ForRange(now.Count, k => { mid[k] = split(tid, center, now[k].a, now[k].b, share); });
                level = new List<Index2i>();
                for (int k = 0; k < now.Count; ++k) {
                    if (mid[k] == now[k].a || mid[k] == now[k].b) {
                        done.Add(now[k]);           // (all centers at one place)
                        continue;
                    }
                    foreach (Index2i part in new[] { new Index2i(now[k].a, mid[k]), new Index2i(mid[k], now[k].b) })
                        (part.b - part.a > size ? level : done).Add(part);
                }
            }
            var own = new int[m.MaxTriangleID];
            if (n < m.TriangleCount)
                for (int t = 0; t < own.Length; ++t) own[t] = -1;
            gParallel.ForRange(done.Count, k => {
                Array.Sort(tid, done[k].a, done[k].b - done[k].a);
                for (int i = done[k].a; i < done[k].b; ++i) own[tid[i]] = k;
            });
            owner = own;
            return done;
        }

        static int split(int[] tid, Vector3d[] center, int a, int b, double share)
        {
            Vector3d lo = center[tid[a]], hi = lo;
            for (int i = a + 1; i < b; ++i) {
                Vector3d p = center[tid[i]];
                for (int d = 0; d < 3; ++d) {
                    if (p[d] < lo[d]) lo[d] = p[d];
                    if (p[d] > hi[d]) hi[d] = p[d];
                }
            }
            // (more than the share of the centers may lie at its lower end, eg a flat end with many triangles: then these are one side, and the next cut takes another axis)
            int axis = 0;
            for (int d = 1; d < 3; ++d)
                if (hi[d] - lo[d] > hi[axis] - lo[axis]) axis = d;
            if (!(hi[axis] > lo[axis]))
                return a;
            int step = Math.Max(1, (b - a) / 512);
            var sample = new List<double>();
            for (int i = a; i < b; i += step) sample.Add(center[tid[i]][axis]);
            sample.Sort();
            double at = sample[(int)(share * (sample.Count - 1))];
            bool with = !(at > lo[axis]);
            int l = a, h = b - 1;
            while (l <= h) {
                double x = center[tid[l]][axis];
                if (x < at || (with && x == at)) { ++l; continue; }
                int t = tid[l]; tid[l] = tid[h]; tid[h] = t;
                --h;
            }
            return l;
        }

        /// <summary> the triangles within the given number of steps from these vertices, in the order of their ids </summary>
        public static int[] Near(DMesh3 m, List<int> vertices, int steps)
        {
            var near = new bool[m.MaxVertexID];
            var front = new List<int>();
            foreach (int v in vertices)
                if (m.IsVertex(v) && !near[v]) { near[v] = true; front.Add(v); }
            var found = new List<int>();
            var taken = new bool[m.MaxTriangleID];
            for (int step = 0; step < steps; ++step) {
                var next = new List<int>();
                foreach (int v in front) {
                    foreach (int nb in m.VtxVerticesFast(v))
                        if (!near[nb]) { near[nb] = true; next.Add(nb); }
                    foreach (int t in m.VtxTrianglesFast(v))
                        if (!taken[t]) { taken[t] = true; found.Add(t); }
                }
                front = next;
            }
            found.Sort();
            return found.ToArray();
        }

        /// <summary> for each vertex with triangles of more than one patch, or of a patch and of none: the number of patches there; else 0 </summary>
        public static int[] Seam(DMesh3 m, int[] owner)
        {
            var seam = new int[m.MaxVertexID];
            int blocks = 1 + m.MaxVertexID / 4096;
            gParallel.ForRange(blocks, k => {
                var there = new List<int>();
                for (int v = (int)((long)m.MaxVertexID * k / blocks), end = (int)((long)m.MaxVertexID * (k + 1) / blocks); v < end; ++v) {
                    if (!m.IsVertex(v))
                        continue;
                    there.Clear();
                    foreach (int t in m.VtxTrianglesFast(v))
                        if (!there.Contains(owner[t])) there.Add(owner[t]);
                    if (there.Count > 1)
                        seam[v] = there.Contains(-1) ? there.Count - 1 : there.Count;
                }
            });
            return seam;
        }
    }
}
