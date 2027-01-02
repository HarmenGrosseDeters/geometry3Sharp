// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using g3;

namespace gs
{
    /// <summary>
    /// This fills a hole in a mesh by doing a trivial fill, optionally offsetting along a fixed vector,
    /// then doing a remesh, then a laplacian smooth, then a second remesh.
    ///
    /// Gives a smooth, evenly tessellated patch with new interior vertices (prefer MinimalHoleFill for flat
    /// or CAD-like holes). The mesh is modified in place. TargetEdgeLength is absolute (model units); at its
    /// default of 0 the fill gets the mean edge length of the hole's boundary, so it fits the model at any size. The surface
    /// around the hole is not changed (KeepSurroundings, on by default) unless no fill that stays inside the hole is possible
    /// (SurroundingsRemeshed) or OffsetDistance is set: then two rings of triangles around the hole are remeshed too, but another opening of the mesh in
    /// them keeps its rim (the vertices with their ids, the edges with new ids), and a fill that would leave the mesh with a new or a changed opening is not taken (#4178). Apply() returns
    /// false if no loop was found or the initial fan fill failed.
    ///
    /// Inside the hole (KeepSurroundings or ConstrainToHoleInterior, and OffsetDistance = 0) the fill is checked: no fill triangle lies back over
    /// its neighbour across the seam (normals more than 170 degrees apart) or intersects another triangle of the mesh
    /// (exactly; intersections the input has are not counted). If it does not hold, the hole is reopened and filled again
    /// with TargetEdgeLength 0.75, 1 and 0.5 times the mean boundary edge length (an edge length well above the boundary's
    /// folds the coarse fan fill over the seam, #1507). If none of these is sound (a hole across an edge or a corner of a part, say, where the
    /// fan itself folds), the same edge lengths are tried from the triangulation of LiepaHoleFill, and at last that triangulation is taken as it is: a sound fill without
    /// new vertices, so not a smooth one (FillVertices is empty). If no attempt is sound, Apply() returns false and the hole is open
    /// again: the vertices and triangles of the input keep their ids, coordinates and (if the mesh has them) vertex normals; MaxVertexID and
    /// MaxTriangleID may be larger; FillTriangles and FillVertices are empty. A seam counts as a fold above 170 degrees, or above the
    /// sharpest dihedral of the input at the seam plus 3 degrees (a thin wedge with the hole along its edge). The check scans the
    /// whole mesh once per attempt, of which there are up to nine (about 60 ms each on 265k triangles, 9 ms even for a tiny fill: noticeable only when many holes are filled).
    /// Where TargetEdgeLength is clearly shorter than the boundary's edges (less than 1 / 1.2 of their mean) a fill of that length is rarely sound. It is tried only
    /// where it is small (about 1,000 triangles); then the fill is made with the lengths above and remeshed to TargetEdgeLength in place, on its own surface, with
    /// edges that grow towards rim edges far longer than it. If that is not sound, the coarse fill stays; FillEdgeLength tells the length reached. (Not with a ConfigureRemesherF, without RemeshAfterSmooth, or in the mode that remeshes the surroundings.)
    /// </summary>
    public class SmoothedHoleFill
    {
        public DMesh3 Mesh;

        // after initial coarse hole fill, (optionally) offset fill patch in this direction/distance. The steps after it undo most of the offset: on a flat
        // face, distances of 0.05 and 0.5 times the hole's side end at about the same height, near 0 (#4191). To keep the offset, set
        // EnableLaplacianSmooth = false and SmoothAlpha = 0, and a TargetEdgeLength of at most about a quarter of the hole's width: with longer edges
        // a part of the offset is still lost, or all of it, and Apply() returns true
        // (no effect on a hole of three vertices, which gets its one triangle: remeshing and moving so small a fill takes volume from the solid around it)
        public Vector3d OffsetDirection = Vector3d.Zero;
        public double OffsetDistance = 0.0;

        // remeshing parameters
        /// <summary>
        /// Target edge length (absolute, model units) of the remeshed fill. 0 (default): the mean edge length of the boundary of the filled hole, computed by each
        /// Apply() (the field stays 0; <see cref="FillEdgeLength"/> tells the length reached). Apply() is false where that mean is 0 or not finite
        /// </summary>
        public double TargetEdgeLength = 0;
        public double SmoothAlpha = 1.0;
        public int InitialRemeshPasses = 20;
        public bool RemeshBeforeSmooth = true;
        public bool RemeshAfterSmooth = true;

        // optionally allows extended customization of internal remesher
        // bool argument is true before smooth, false after
        // (the remesher comes with constraints that fix the border of its region and the rims of other openings: without them the fill is refused where they change)
        public Action<Remesher, bool> ConfigureRemesherF = null;

        /// <summary>
        /// Smooth the fill, so that it continues the surface around the hole (default). Set it to false for a hole in a flat face or a missing flat lid: the
        /// smoothing can bend the fill out of the plane of the rim (#3930)
        /// </summary>
        public bool EnableLaplacianSmooth = true;

        // higher iterations == smoother result, but more expensive
        // [TODO] currently only has effect if ConstrainToHoleInterior==true  (otherwise ROI expands each iteration...)
        public int SmoothSolveIterations = 1;

        /// <summary>
        /// If this is true, we don't modify any triangles outside hole, and Apply() returns false where no such fill is possible. With false, KeepSurroundings decides
        /// </summary>
        public bool ConstrainToHoleInterior = false;

        /// <summary>
        /// Try the fill that stays inside the hole first (as with ConstrainToHoleInterior), and remesh the triangles around the hole only where that fill is not possible
        /// (<see cref="SurroundingsRemeshed"/>). Default true: remeshing them cuts off corners and edges next to the hole. On 17 holes of real models that surface moved by
        /// up to 13 percent of the hole's diameter, and the fill inside the hole was closer to the removed surface on all of them (#2749). false: the triangles around
        /// the hole are remeshed first, limited by a volume guard (0.03), but not for a fine fill beside far larger triangles (more than 10,000 triangles, an edge more than 8 times
        /// TargetEdgeLength): that one is made as with true (<see cref="ConstrainedFallbackUsed"/>). Not used with an offset, whose fill is meant to change the surface.
        /// </summary>
        public bool KeepSurroundings = true;

        /// <summary> output: the last successful Apply() remeshed triangles around the hole, so the surface there can have moved (the rims of other openings have not) </summary>
        public bool SurroundingsRemeshed { get; private set; }

        /// <summary>
        /// Volume guard of the unconstrained fill (KeepSurroundings = false; #2749, default on, 0 switches it off). The remeshing of the triangles around the hole can
        /// remove volume (the median loss was 2 to 10 percent of the cube of the hole's diameter on a third of the holes of real models, up to 70 percent). The change of
        /// the enclosed volume between the first fill of the hole and the final fill (the triangles of the remeshed region and 6 rings around it)
        /// is measured; when it is below -0.03 times the cube of the diameter of the hole's bounding box, the fill is undone and the hole is
        /// filled with ConstrainToHoleInterior = true (<see cref="VolumeGuardRetried"/>). If that fill is not possible (it declines some holes) the
        /// unconstrained fill is kept as it was. With KeepSurroundings (default) that fill was tried and declined before. The unconstrained one is then kept too, but not
        /// if it lost a large piece of the part: more than a quarter of its volume (its other openings closed by fans), or more than 0.03 and a quarter of the cube
        /// of the diameter. The hole is then put back and Apply() is false, because no fill is right (eg an open box that touches a second body at its hole, which
        /// shrank to almost nothing). Not used with an offset, with ConstrainToHoleInterior, or for holes of three vertices (one triangle, which moves nothing around it).
        /// </summary>
        internal double VolumeGuard = 0.03;

        /// <summary>
        /// When no attempt of the unconstrained fill passes the fold and intersection checks, the hole is filled with ConstrainToHoleInterior = true
        /// instead of returning false (#3208). Default true; false gives the old failure (with KeepSurroundings = false: otherwise that fill was tried first). <see cref="ConstrainedFallbackUsed"/> tells which fill was made.
        /// A fill with an offset falls back as well, with the same offset settings.
        /// </summary>
        public bool FallBackToConstrained = true;

        /// <summary>
        /// true if the last Apply() made the constrained fill because the unconstrained one failed or is not tried (see <see cref="KeepSurroundings"/>), or because a triangle it added or moved is flat or intersects the
        /// mesh, or its remeshed region vanished (where the constrained fill is not possible either, the unconstrained one is kept as it was in these cases,
        /// but not if it makes the mesh cross itself: then the hole is put back, Apply() is false and <see cref="FillCrossedMesh"/> true)
        /// </summary>
        public bool ConstrainedFallbackUsed { get; private set; }

        /// <summary>
        /// With ConstrainToHoleInterior (and OffsetDistance = 0): where the remeshed fill is sound, replace it by the triangulation of LiepaHoleFill, refined to the edge
        /// length of the loop and faired to a surface that continues the mesh around the hole tangentially (#2749). On holes of real models it was closer to the removed
        /// surface than the remeshed fill on 39 of 57 and farther on 9; the median distance was about 40 percent smaller. If it cannot be made without a fold, a flat
        /// triangle or an intersection, or needs no new vertices, the remeshed fill is kept. Its triangles follow the edge length of the loop: TargetEdgeLength,
        /// SmoothAlpha and ConfigureRemesherF act on the remeshed fill only. Also used for the constrained fill that replaces an unconstrained one (see
        /// the volume guard, FallBackToConstrained). Default false. <see cref="RefinedAndFaired"/> tells which fill was made.
        /// </summary>
        public bool RefineAndFair = false;

        /// <summary> output: the fill of the last Apply() is the refined and faired one (see <see cref="RefineAndFair"/>). With the default settings
        /// (TargetEdgeLength 0, no offset, no ConfigureRemesherF, the smoothing and remeshing options unchanged) it also replaces a smooth fill that
        /// stuck out of the hole as a horn, if the faired fill stays within 0.25 of the hole's size beyond the rim: one rising more than 0.25
        /// (<see cref="FillRise"/>) where the surface at the rim runs nearly flat into the hole, or more than 1 where it does not lean into the hole </summary>
        public bool RefinedAndFaired { get; private set; }

        /// <summary> output: the fill of the last Apply() is a mesh of the hole in the plane of its rim, not smoothed or remeshed. With the default settings
        /// (as for <see cref="RefinedAndFaired"/>) a hole of 400 or more rim edges inside a flat face gets it: the rim flat to a tenth of its mean edge,
        /// the triangles beside it within 2.5 degrees of its plane, no vertex colours or texture coordinates, up to 2 million fill triangles.
        /// Remeshing such a hole takes tens of seconds </summary>
        public bool FilledInPlane { get; private set; }

        /// <summary>
        /// output: the fill of the last successful Apply() went without its Laplacian smoothing (<see cref="EnableLaplacianSmooth"/>), at least once, because the solve
        /// failed (see <see cref="LaplacianMeshSmoother.TryRegionSmooth"/>). The fill passed the same checks as any other, but it can be less smooth. false after a failed Apply()
        /// </summary>
        public bool SmoothingFailed { get; private set; }

        /// <summary>
        /// output: the mean length of the edges inside the fill of the last Apply(), without those of the rim. Well above <see cref="TargetEdgeLength"/> (at its default 0: above the mean edge of the rim): no fill
        /// with edges that short passed the checks, and a coarser one was made. NaN after a failed Apply(), and for a fill without such edges (one triangle)
        /// </summary>
        public double FillEdgeLength { get; private set; } = double.NaN;

        /// <summary>
        /// output: how far the fill of the last Apply() rises beyond its rim, relative to the size of the hole. The heights are taken across the hole (along the
        /// area vector of its rim): 0 if the fill stays between the lowest and the highest vertex of the rim, 0.5 if it rises by half of the hole's size above the highest
        /// or below the lowest one. The size is twice the largest distance of a rim vertex from their mean. Above about 0.25 it is mostly a bulge,
        /// but it can be a part that really stuck out: the fill can't know, so look at it. NaN after a failed Apply(), with <see cref="SurroundingsRemeshed"/>, and for a rim without an area vector
        /// </summary>
        public double FillRise { get; private set; } = double.NaN;

        /// <summary> output: the volume guard replaced the unconstrained fill by the constrained one </summary>
        public bool VolumeGuardRetried { get; private set; }

        /// <summary>
        /// The only fill that was possible moved the mesh around the hole so that it crosses itself there (#4376). If Apply() was false, that is the reason: the fill made
        /// a new crossing, and the hole was put back as it was. If Apply() was true, the mesh crossed itself there before, too, and it is not sure whether the fill
        /// added a crossing (#4383): crossings from before are no reason to refuse a fill, so look at the result.
        /// </summary>
        public bool FillCrossedMesh { get; private set; }

        /// <summary> output: the measured change of volume of the last unconstrained fill in units of the cube of the diameter of the hole (0 when not measured) </summary>
        public double VolumeChange { get; private set; }


        /*
         *  ways to specify the hole we will fill
         *   (you really should use FillLoop unless you have a good reason not to)
         */

        // Option 1: fill this loop specifically
        public EdgeLoop FillLoop = null;

        // Option 2: identify right loop using these tris on the border of hole
        public List<int> BorderHintTris = null;


        /*
         *  Outputs
         */

        /// <summary> Final fill triangles. May include triangles outside initial fill loop, if SurroundingsRemeshed </summary>
        public int[] FillTriangles;

        /// <summary> Final fill vertices </summary>
        public int[] FillVertices;


        /// <summary>
        /// Triangles of the fill that are flat: the altitude is less than a millionth of the longest edge. The constrained fill removes the ones that lie on a straight
        /// stretch of the loop, so this is 0 except in rare cases: the triangle has only vertices of the input, or the fill is folded next to it. 0 after a failed Apply().
        /// </summary>
        public int FlatTriangleCount { get; private set; }

        /// <summary>Why the last Apply() returned false, where the filler can name the reason; else empty. It does so for a fill with OffsetDistance whose
        /// remeshing grew beyond 200,000 triangles and ten times what the hole needs.</summary>
        public string FailureReason { get; private set; } = "";

        /// <summary> fillLoop: the boundary loop to fill; if null, chosen in Apply() (see BorderHintTris) </summary>
        public SmoothedHoleFill(DMesh3 mesh, EdgeLoop fillLoop = null)
        {
            this.Mesh = mesh;
            this.FillLoop = fillLoop;
        }


        /// <summary>
        /// Fill the hole: FillLoop if set, otherwise the loop with the most edges in BorderHintTris, otherwise
        /// the loop with the most vertices. Sets FillTriangles and FillVertices.
        /// </summary>
        /// <returns>false if the mesh has no boundary loop, the initial fill (or offset extrusion) failed, or no attempt gave a fill without a fold or intersection (the mesh is then unchanged, in either mode, #1830: the unconstrained fill keeps the input triangles and vertices it works on and restores them; a <see cref="ConfigureRemesherF"/> that changes the mesh beyond the region it is given is not covered); true otherwise</returns>
        public bool Apply()
        {
            FillEdgeLength = FillRise = double.NaN;
            rim = null;
            fineBesideLarge = false;
            FailureReason = "";
            grewTooLarge = false;
            PeakTriangles = 0;
            EndedRemeshings = 0;
            double asked = TargetEdgeLength;
            // the caller has set nothing that shapes the fill (a copy keeps what constrained_copy gave it)
            if (asked == 0) defaultRun = EnableLaplacianSmooth && !RefineAndFair && ConfigureRemesherF == null && !(OffsetDistance > 0) && SmoothAlpha == 1.0
                && InitialRemeshPasses == 20 && RemeshBeforeSmooth && RemeshAfterSmooth && SmoothSolveIterations == 1;
            else if (!isCopy) defaultRun = false;
            bool ok;
            try {
                ok = apply();
                // (the hole is as it was: now as with KeepSurroundings = true)
                if (!ok && fineBesideLarge && !RestoreIncomplete) ok = apply();
            } finally {
                TargetEdgeLength = asked;      // (apply() replaces a 0 by the length of the rim)
            }
            if (ok) {
                FillEdgeLength = mean_inner_edge(FillTriangles);
                if (!SurroundingsRemeshed) FillRise = rise_beyond(rim, FillTriangles);
            }
            rim = null;
            if (!ok && grewTooLarge)
                FailureReason = $"the fill with OffsetDistance grew beyond {OffsetLimit.ToString("N0", System.Globalization.CultureInfo.InvariantCulture)} triangles: "
                    + "set a longer TargetEdgeLength, or fill without an offset (OffsetDistance = 0)";
            return ok;
        }

        bool apply()
        {
            FillTriangles = new int[0];
            FillVertices = new int[0];
            SurroundingsRemeshed = false;
            FlatTriangleCount = 0;
            RefinedAndFaired = false;
            FilledInPlane = false;
            SmoothingFailed = false;
            AttemptCount = 0;
            MostTriangles = 0;
            RemeshWork = 0;
            RestoreIncomplete = false;
            VolumeGuardRetried = false;
            FillCrossedMesh = false;
            ConstrainedFallbackUsed = false;
            VolumeChange = 0;
            EdgeLoop useLoop = null;

            if (FillLoop == null) {
                MeshBoundaryLoops loops = new MeshBoundaryLoops(Mesh, true);
                if (loops.Count == 0)
                    return false;

                if (BorderHintTris != null)
                    useLoop = select_loop_tris_hint(loops);
                if (useLoop == null && loops.MaxVerticesLoopIndex >= 0)
                    useLoop = loops[loops.MaxVerticesLoopIndex];
            } else {
                useLoop = FillLoop;
            }
            if (useLoop == null)
                return false;
            rim = Array.ConvertAll(useLoop.Vertices, v => Mesh.IsVertex(v) ? Mesh.GetVertex(v) : new Vector3d(double.NaN, double.NaN, double.NaN));
            if (TargetEdgeLength == 0) {
                // (NaN for a loop with a vertex that the mesh no longer has, which no fill can use)
                double sum = 0;
                for (int i = 0; i < rim.Length; ++i)
                    sum += rim[i].Distance(rim[(i + 1) % rim.Length]);
                TargetEdgeLength = sum / rim.Length;
                if (!(TargetEdgeLength > 0 && TargetEdgeLength < double.MaxValue))
                    return false;
            }
            OffsetLimit = offset_limit();
            if (defaultRun) lean = rim_lean(useLoop);      // (before the fill changes the triangles beside the rim)
            if (defaultRun && !isCopy && rim.Length >= LargeFlatRim && lean >= LeanInFace && !Mesh.HasVertexColors && !Mesh.HasVertexUVs && flat_at_once(useLoop))
                return true;

            // The interior-constrained fill is checked against its surroundings and retried from the original hole with
            // shorter edges if it folds back over the seam or intersects the mesh (#1507)
            bool guarded = ConstrainToHoleInterior && OffsetDistance <= 0 && useLoop.Vertices.Length > 3;
            // the fill that leaves the surroundings alone first; it leaves the mesh as it found it where it is declined
            insideDeclined = insideStruck = struck = false;
            bool notTaken = false;      // the last fill made a new crossing: no fill is right
            if ((KeepSurroundings || fineBesideLarge) && !ConstrainToHoleInterior && !(OffsetDistance > 0) && useLoop.Vertices.Length > 3) {
                SmoothedHoleFill inside = constrained_copy(useLoop);
                if (!DeclineConstrainedForTests && inside.Apply()) {
                    take_outputs(inside);
                    ConstrainedFallbackUsed = fineBesideLarge;
                    return true;
                }
                AttemptCount = inside.AttemptCount;
                MostTriangles = inside.MostTriangles;
                RemeshWork = inside.RemeshWork;
                insideDeclined = true;
                insideStruck = inside.struck;
                // no triangulation of the loop without a degenerate triangle (#3789): remeshing the surroundings is no way to fill
                // such a hole, and with an edge length far below the triangles around it can take millions of triangles
                if (inside.noCleanTriangulation)
                    return false;
            }
            Dictionary<int, Vector3f> savedNormals = Mesh.HasVertexNormals ? save_normals_near(useLoop, guarded ? 5 : 8) : null;
            // the unconstrained fill remeshes triangles of the input around the hole, which undo_fill cannot bring back (#1830):
            // keep the triangles and vertices around the hole for a failed Apply: only the region the remeshing reaches, not the mesh
            RegionSnapshot snapshot = guarded ? null : new RegionSnapshot(Mesh);
            activeSnapshot = snapshot;
            newFillVertices = new HashSet<int>();
            List<double> lengths = new List<double>();
            double boundary = guarded ? mean_boundary_edge(useLoop) : 0;
            // (edges far shorter than those of the rim: a coarse fill, then refined; before it the asked length itself where that costs little: it gave a sound
            // fill on 38 % of 1,141 real holes at half of the rim's length, nearly all small, and follows a curved surface better than a refined coarse one)
            refine = guarded && RemeshAfterSmooth && ConfigureRemesherF == null && TargetEdgeLength > 0 && ClearlyCoarser * TargetEdgeLength < boundary && boundary < double.MaxValue;
            if (!refine || triangles_in_a_circle(boundary * useLoop.Edges.Length) < SmallFill) lengths.Add(TargetEdgeLength);
            if (guarded) {
                foreach (double k in RetryBoundaryFactors) {
                    double retry = k * boundary;
                    if (retry > 0 && lengths.TrueForAll(l => Math.Abs(l - retry) > 0.01 * retry))
                        lengths.Add(retry);
                }
            }
            // the same lengths again from the triangulation of LiepaHoleFill, then that triangulation as it is (#2749)
            int attempts = !guarded ? 1 : startFromLiepa ? 2 * lengths.Count + 1 : lengths.Count;
            bool longLoop = useLoop.Vertices.Length > LongLoopVertices;
            liepaTriangles = null;
            noCleanTriangulation = false;
            // the bare triangulation, and the one without degenerate triangles that follows it only where it has one (#3789)
            int bareAttempt = 2 * lengths.Count, cleanAttempt = bareAttempt + 1;
            var order = new List<int>(attempts);
            for (int k = 0; k < attempts; ++k)
                if (!(longLoop && startFromLiepa && k >= lengths.Count && k < bareAttempt)) order.Add(k);     // (a long loop has the bare one only)
            // the bare triangulation first where a coarse fill shows that the smooth one will not be sound; the others follow only if it isn't either
            struck |= guarded && startFromLiepa && coarse_fill_cuts(useLoop, lengths[0]);
            if (guarded && struck) {
                order.Remove(bareAttempt);
                order.Insert(0, bareAttempt);
            }
            bool flatDeclined = false, endedEarly = false;
            for (int next = 0; next < order.Count; ++next) {
                int attempt = order[next];
                // the flat triangulation was no way out, and the fill with TargetEdgeLength was ended early: one with shorter edges has the same shape and is still
                // larger. (Not after one that was declined at its end, as for a sliver at a very short edge of the rim: there shorter edges can give a sound fill)
                if (flatDeclined && endedEarly && attempt < bareAttempt && lengths[attempt % lengths.Count] < 0.99 * lengths[0]) continue;
                ++AttemptCount;
                SmoothingFailed = false;
                blownUp = torn = largeAndCuts = false;
                FillTriangles = new int[0];
                FillVertices = new int[0];
                newFillVertices = new HashSet<int>();
                bool fromLiepa = attempt >= lengths.Count;
                int fill_result;
                if (attempt >= bareAttempt)
                    fill_result = fill_liepa(useLoop, attempt == cleanAttempt) ? 1 : 0;
                else
                    fill_result = fill_once(useLoop, lengths[attempt % lengths.Count], fromLiepa);
                if (fill_result == 0 && fromLiepa) {
                    // (no such triangulation, for no length: the hole is open again; the bare one taken early may only have
                    // found none without a degenerate triangle, so the other lengths still run)
                    if (attempt >= bareAttempt && next + 1 < order.Count)
                        continue;
                    break;
                }
                if (fill_result == 0) {
                    if (snapshot != null)
                        RestoreIncomplete = !snapshot.Restore(useLoop, FillTriangles);
                    restore_normals(savedNormals);
                    FillTriangles = new int[0];
                    FillVertices = new int[0];
                    return false;
                }
                if (fill_result < 0) {
                    // a 3-vertex loop: the one triangle, which no attempt can change; judged as the others are, in either mode (it stays inside the hole in both)
                    if (fill_cuts_mesh(FillTriangles) || (judge_degenerate && HoleFillDegenerate.Spoils(Mesh, FillTriangles))) {
                        foreach (int tid in FillTriangles)
                            if (Mesh.IsTriangle(tid))
                                Mesh.RemoveTriangle(tid, true, false);
                        FillTriangles = new int[0];
                        FillVertices = new int[0];
                        return false;
                    }
                    FlatTriangleCount = CountSlivers(Mesh, FillTriangles);
                    return true;
                }
                MostTriangles = Math.Max(MostTriangles, FillTriangles.Length);
                bool is_sound() => (guarded && mendSlivers) ? mend_and_check(FillTriangles) : FillIsSound(Mesh, FillTriangles);
                bool sound = !blownUp && !torn && is_sound();
                // a fill that is not sound for a fold is mended only if no other one follows: the next one is often closer to the shape (the fill inside the hole next to a flat hole,
                // and after remeshed surroundings, which had rounded off the edge of a wedge and lost 6 to 12 % of it)
                if (!sound && snapshot != null && (insideDeclined || !FallBackToConstrained) && !blownUp && !torn && unfold_declined_fill()) sound = is_sound();
                // the fill inside the hole has no triangle below the degenerate area of NotCleanReason (#3789)
                bool degenerate = guarded && judge_degenerate && sound && HoleFillDegenerate.Spoils(Mesh, FillTriangles);
                bool slivers = sound && declineSlivers && HasSliver(Mesh, FillTriangles);
                if (attempt == bareAttempt && judge_degenerate && ConstrainToHoleInterior && HoleFillDegenerate.Spoils(Mesh, FillTriangles))
                    order.Insert(next + 1, cleanAttempt);       // (also where it is declined: the clean one may pass)
                else if (!sound && (!blownUp || largeAndCuts) && FillTriangles.Length >= LargeFill) {
                    // a large fill that is not sound, but did not blow up: the clearly coarser lengths next, which cost little and can still give a smooth fill
                    // (where TargetEdgeLength is far below the edges of the rim), then the bare triangulation. Shorter edges helped after 3 of 251 of those on 173 real models, and took most of the time
                    double coarser = ClearlyCoarser * lengths[attempt % lengths.Count];
                    List<int> rest = order.GetRange(next + 1, order.Count - next - 1);
                    order.RemoveRange(next + 1, rest.Count);
                    order.AddRange(rest.OrderBy(k => k >= bareAttempt ? 1 : lengths[k % lengths.Count] > coarser ? 0 : 2));     // (stable)
                }
                else if (blownUp || (degenerate && !slivers)) {
                    // this fill would be taken but for the degenerate triangle: the bare triangulation without one next. The other
                    // lengths change little about it, and on a narrow hole their remeshing can make hundreds of thousands of
                    // triangles. (Where an attempt is declined anyway, the order stays, so other fills are what they were.)
                    // The same after a fill that the smoothing blew up: that comes mostly from the triangles around the hole, not from the length
                    int bare = order.IndexOf(bareAttempt, next + 1);
                    if (bare > next + 1) { order.RemoveAt(bare); order.Insert(next + 1, bareAttempt); }
                }
                if (sound && !degenerate && !slivers) {
                    if (snapshot != null) {
                        double change = guard_change();
                        if (!double.IsNaN(change)) VolumeChange = change;
                        if (judge_degenerate && shrunk_to_nothing()) break;     // (a flat part has no volume to lose)
                        bool loss = !double.IsNaN(change) && change < -VolumeGuard;
                        if (insideDeclined) {
                            // the fill inside the hole was not possible, and this one takes a large piece of the part away: none is right
                            if (guardTris != null && loses_the_part(change) && snapshot.Covers(FillTriangles)) break;
                        }
                        else if (loss && snapshot.Covers(FillTriangles))
                            VolumeGuardRetried = guard_refill(useLoop, snapshot);
                        else if (FallBackToConstrained && snapshot.Covers(FillTriangles) && !whole_fill_is_sound(snapshot))
                            ConstrainedFallbackUsed = guard_refill(useLoop, snapshot);
                        // no other fill was possible, and what this one moved around the hole cuts the mesh now: none is right
                        if (!VolumeGuardRetried && !ConstrainedFallbackUsed && moved_mesh_crosses(useLoop, snapshot)) { notTaken = true; break; }
                        SurroundingsRemeshed = !VolumeGuardRetried && !ConstrainedFallbackUsed;
                    }
                    if (guarded && RefineAndFair && FillVertices.Length > 0)
                        RefinedAndFaired = refine_and_fair(useLoop, savedNormals);
                    else if (guarded && defaultRun && FillVertices.Length > 0)
                        RefinedAndFaired = replace_horn(useLoop, savedNormals);
                    if (RefinedAndFaired) SmoothingFailed = false;     // (another surface)
                    else if (refine) refine_to_length(useLoop);
                    unfold_taken_fill();       // (not before the refinement, which would start from another fill then)
                    finalize_fill_normals(guarded || VolumeGuardRetried || ConstrainedFallbackUsed, savedNormals, snapshot);
                    FlatTriangleCount = CountSlivers(Mesh, FillTriangles);
                    return true;
                }
                if (snapshot != null) break;
                if (attempt >= bareAttempt) flatDeclined = true;
                else if (attempt % lengths.Count == 0 && blownUp) endedEarly = true;
                undo_fill();
            }
            if (snapshot != null)
                RestoreIncomplete = !snapshot.Restore(useLoop, FillTriangles);
            if (fineBesideLarge && !insideDeclined) {
                restore_normals(savedNormals);
                return false;       // (Apply() goes on)
            }
            // no unconstrained attempt passed the checks (#3208): the constrained fill, which stays inside the hole, may still fill it (with notTaken it was tried)
            if (FallBackToConstrained && !insideDeclined && !notTaken && snapshot != null && !RestoreIncomplete && useLoop.Vertices.Length > 3) {
                restore_normals(savedNormals);
                SmoothedHoleFill c = constrained_copy(useLoop);
                if (c.Apply()) {
                    take_outputs(c);
                    ConstrainedFallbackUsed = true;
                    return true;
                }
                AttemptCount += c.AttemptCount;
                grewTooLarge |= c.grewTooLarge;
                PeakTriangles = Math.Max(PeakTriangles, c.PeakTriangles);
                EndedRemeshings += c.EndedRemeshings;
            }
            restore_normals(savedNormals);
            FillTriangles = new int[0];
            SmoothingFailed = false;
            FillVertices = new int[0];
            return false;
        }

        // Apply() runs with the default settings (see replace_horn); isCopy: this filler was made by constrained_copy
        bool defaultRun, isCopy;
        // how far the surface beside the rim runs on into the hole (see rim_lean), read before the fill
        double lean;

        // The smoothing continues the slope of the two rings around the hole and can draw a horn out of it (rise 2.8 on an open tube, 0.71 on a real
        // part whose missing face was flat, next to a rounded edge). Such a fill is replaced by the refined and faired one, which continues the surface
        // at the rim only, if that one stays within HornRise, and if the surface at the rim gives no reason for the height:
        // - it runs into the hole nearly in the plane of the rim (lean s of LeanFlat or more): no ball-shaped cap continuing it rises above HornRise
        //   (such a cap rises sqrt((1 - s) / (1 + s)) / 2 of the hole's size, 0.25 at s = 0.6), and the fill does;
        // - it does not lean into the hole (LeanOpen or less: the sides of a tube, they never close) and the fill rises above OpenHornRise, twice a
        //   half ball. Below that a missing half of a ball or of an egg looks the same at the rim, so the fill stays.
        const double HornRise = 0.25, OpenHornRise = 1.0, LeanOpen = 0.02, LeanFlat = 0.6;
        internal bool KeepSmoothForTests;       // (the faired fill is taken as too high)
        bool replace_horn(EdgeLoop useLoop, Dictionary<int, Vector3f> savedNormals)
        {
            double limit = lean >= LeanFlat ? HornRise : lean <= LeanOpen ? OpenHornRise : double.MaxValue;
            if (!(rise_beyond(rim, FillTriangles) > limit)) return false;
            int[] smooth = FillTriangles, smoothVertices = FillVertices;
            RegionSnapshot before = new RegionSnapshot(Mesh);
            before.Ensure(smooth, 0);
            if (!refine_and_fair(useLoop, savedNormals)) return false;
            if (!KeepSmoothForTests && rise_beyond(rim, FillTriangles) <= HornRise) return true;
            if (!before.Restore(useLoop, FillTriangles)) RestoreIncomplete = true;
            FillTriangles = smooth; FillVertices = smoothVertices;
            return false;
        }

        // A flat rim of LargeFlatRim edges or more inside a flat face (lean of LeanInFace or more, sides within 2.5 degrees of the plane of the rim):
        // there the missing part is flat, and remeshing it to the rim's edge length takes tens of seconds (34 s for 1,000 edges, 150,000 triangles),
        // at 2,000 a minute without a new vertex. So it is meshed in its plane at once, with triangles of TargetEdgeLength, up to MaxFlatTriangles.
        // false (and the hole open as before): the rim is not flat, the mesh has vertex colours or texture coordinates (the new vertices would need
        // their own), or that fill is not sound
        const int LargeFlatRim = 400, MaxFlatTriangles = 2000000;
        const double LeanInFace = 0.999;
        internal bool DeclineFlatForTests;
        internal bool flat_at_once(EdgeLoop useLoop)
        {
            int n = useLoop.Vertices.Length;
            List<Index3i> triangles = PlanarLoopTriangulation.Mesh(Mesh, useLoop.Vertices, TargetEdgeLength, MaxFlatTriangles, out List<Vector3d> points);
            if (triangles == null || points.Count == 0) return false;
            Dictionary<int, Vector3f> savedNormals = Mesh.HasVertexNormals ? save_normals_near(useLoop) : null;
            int group = Mesh.AllocateTriangleGroup();
            var ids = new int[n + points.Count];
            useLoop.Vertices.CopyTo(ids, 0);
            FillVertices = new int[points.Count];
            for (int i = 0; i < points.Count; ++i)
                ids[n + i] = FillVertices[i] = Mesh.AppendVertex(points[i]);
            var added = new List<int>(triangles.Count);
            bool ok = true;
            foreach (Index3i t in triangles) {
                int tid = Mesh.AppendTriangle(ids[t.a], ids[t.b], ids[t.c], group);
                if (tid < 0) { ok = false; break; }         // (an edge that the mesh has already, beside the hole)
                added.Add(tid);
            }
            FillTriangles = added.ToArray();
            if (!ok || DeclineFlatForTests || !FillIsSound(Mesh, FillTriangles) || HoleFillDegenerate.Spoils(Mesh, FillTriangles)) {
                undo_fill();
                foreach (int v in FillVertices)
                    if (Mesh.IsVertex(v) && Mesh.GetVtxEdgeCount(v) == 0) Mesh.RemoveVertex(v, true, false);
                FillTriangles = new int[0];
                FillVertices = new int[0];
                restore_normals(savedNormals);
                return false;
            }
            if (savedNormals != null) {
                restore_normals(savedNormals);
                HoleFillNormals.SetNewVertexNormals(Mesh, FillVertices, FillTriangles);
            }
            FilledInPlane = true;
            AttemptCount = 1;
            MostTriangles = FillTriangles.Length;
            return true;
        }

        HashSet<int> newFillVertices;

        void finalize_fill_normals(bool innerOnly, Dictionary<int, Vector3f> savedNormals, RegionSnapshot snapshot)
        {
            if (!Mesh.HasVertexNormals)
                return;
            HashSet<int> newlyAdded = innerOnly
                ? new HashSet<int>(FillVertices)
                : (newFillVertices != null ? new HashSet<int>(newFillVertices) : new HashSet<int>(FillVertices));
            if (snapshot != null)
                snapshot.RestoreOldNormals(newlyAdded);
            if (savedNormals != null) {
                foreach (KeyValuePair<int, Vector3f> kv in savedNormals)
                    if (Mesh.IsVertex(kv.Key) && !newlyAdded.Contains(kv.Key))
                        Mesh.SetVertexNormal(kv.Key, kv.Value);
            }
            HoleFillNormals.SetNewVertexNormals(Mesh, newlyAdded, FillTriangles);
        }

        void restore_normals(Dictionary<int, Vector3f> savedNormals)
        {
            if (savedNormals == null) return;
            foreach (KeyValuePair<int, Vector3f> kv in savedNormals)
                if (Mesh.IsVertex(kv.Key))
                    Mesh.SetVertexNormal(kv.Key, kv.Value);
        }

        // The mean over the rim's length of: the direction in which the triangle beside a rim edge runs on beyond the edge (square to the edge), times
        // the direction into the hole in the plane of the rim. 1 for a flat face around the hole, 0 for the sides of a tube, negative where they open out
        internal double rim_lean(EdgeLoop loop)
        {
            int n = loop.Vertices.Length;
            Vector3d origin = Mesh.GetVertex(loop.Vertices[0]), normal = Vector3d.Zero;
            for (int i = 0; i < n; ++i)
                normal += (Mesh.GetVertex(loop.Vertices[i]) - origin).Cross(Mesh.GetVertex(loop.Vertices[(i + 1) % n]) - origin);
            normal.Normalize(0);
            var run = new Vector3d[n];              // (its length is the length of the edge)
            for (int i = 0; i < n; ++i) {
                int a = loop.Vertices[i], b = loop.Vertices[(i + 1) % n];
                int e = Mesh.FindEdge(a, b);
                if (e == DMesh3.InvalidID) return double.NaN;
                Index3i t = Mesh.GetTriangle(Mesh.GetEdgeT(e).a);
                int q = t.a != a && t.a != b ? t.a : (t.b != a && t.b != b ? t.b : t.c);
                Vector3d va = Mesh.GetVertex(a), vb = Mesh.GetVertex(b), edge = vb - va;
                double length = edge.Length;
                edge.Normalize(0);
                Vector3d on = (va + vb) * 0.5 - Mesh.GetVertex(q);
                on -= on.Dot(edge) * edge;
                on.Normalize(0);
                run[i] = length * on;
            }
            // Both directions are taken over a stretch of the rim, not at one edge: the flanks of a jagged rim's teeth run up a steep side, there the
            // triangles run on along the rim, and edge by edge a side at 0.2 to 0.4 read as 0.6 to 0.8
            int w = n < 8 ? 0 : Math.Max(1, n / 16);
            double total = 0, sum = 0;
            for (int i = 0; i < n; ++i) {
                Vector3d on = Vector3d.Zero;
                for (int k = -w; k <= w; ++k) on += run[(i + k + n) % n];
                on.Normalize(0);
                Vector3d along = Mesh.GetVertex(loop.Vertices[(i + w + 1) % n]) - Mesh.GetVertex(loop.Vertices[(i - w + n) % n]);
                Vector3d inward = normal.Cross(along);
                inward.Normalize(0);
                double length = run[i].Length;
                total += length;
                sum += length * on.Dot(inward);
            }
            return sum / total;
        }

        // Apply() with ConstrainToHoleInterior: every triangulation of the loop has a triangle below the degenerate area
        bool noCleanTriangulation;

        // the fill inside the hole was tried first and is not possible: no second try from the guard or the fallback
        bool insideDeclined;

        void take_outputs(SmoothedHoleFill c)
        {
            MostTriangles = Math.Max(MostTriangles, c.MostTriangles);
            RemeshWork += c.RemeshWork;
            PeakTriangles = Math.Max(PeakTriangles, c.PeakTriangles);
            EndedRemeshings += c.EndedRemeshings;
            AttemptCount += c.AttemptCount;
            FillTriangles = c.FillTriangles; FillVertices = c.FillVertices;
            FlatTriangleCount = c.FlatTriangleCount;
            SmoothingFailed = c.SmoothingFailed;
            RefinedAndFaired = c.RefinedAndFaired;
        }

        // FillTriangles are the triangles of the last remeshing. The region is trimmed before it (LocalOptimize), so on a thin part it can miss triangles that the first
        // remeshing made, or be empty, and the check of FillTriangles says nothing about those (#2749: 59 of 1,060 procedural fills had no FillTriangles, 38 of them
        // crossed themselves or were inside out). Judged here: everything the fill added or moved
        bool whole_fill_is_sound(RegionSnapshot snapshot)
        {
            if (FillTriangles.Length == 0) return false;
            List<int> changed = snapshot.Changed();
            if (CountSlivers(Mesh, changed.ToArray()) > 0) return false;
            HashSet<int> judged = new HashSet<int>(FillTriangles);
            return changed.TrueForAll(judged.Contains) || !FillIntersectsMesh(Mesh, changed);
        }

        // Does what the fill added or moved around the hole cross the mesh? FillIsSound looks at FillTriangles only: around the sharp edge of a thin wedge that region
        // can vanish, while the edge beside it is pulled through the other side. FillCrossedMesh is true then. True is returned only if the fill made a crossing of
        // its own (#4383): where the mesh crossed itself there before and it is not sure that this one is new, the fill is kept
        bool moved_mesh_crosses(EdgeLoop useLoop, RegionSnapshot snapshot)
        {
            if (!snapshot.Covers(FillTriangles)) return false;
            List<int> changed = snapshot.Changed();
            HashSet<int> judged = new HashSet<int>(FillTriangles);
            List<Index2i> now = new List<Index2i>();
            if (changed.TrueForAll(judged.Contains) || !FillIntersectsMesh(Mesh, changed, now)) return false;
            FillCrossedMesh = true;
            List<int> recorded = new List<int>(snapshot.Recorded());
            AxisAlignedBox3d box = box_of(changed);
            RegionSnapshot filled = snapshot.OfTheFill(FillTriangles);
            bool isNew = !snapshot.Restore(useLoop, FillTriangles);
            if (!isNew) {
                box.Contain(box_of(recorded));
                isNew = made_a_crossing(recorded, box, now, new HashSet<int>(changed));
            }
            if (!filled.Restore(useLoop, null)) RestoreIncomplete = true;
            return isNew;
        }

        // Called on the mesh before the fill, with the crossings after it. If the triangles around the hole crossed nothing, every crossing is new. If they crossed
        // another body, one with a body is not sure: it may be the same one, at another triangle or at another piece of a body that is stored in pieces. But one of the
        // surface with itself is new, as long as the surface did not cross itself before. The surface: the triangles that are connected to those around the hole in the
        // box, at corners in the same place. (No list of crossings: a corner is not finite)
        bool made_a_crossing(List<int> recorded, AxisAlignedBox3d box, List<Index2i> now, HashSet<int> changed)
        {
            List<Index2i> before = new List<Index2i>();
            if (now.Count == 0 || !FillIntersectsMesh(Mesh, recorded, before)) return true;
            HashSet<int> ours = new HashSet<int>(recorded);
            Dictionary<Vector3d, List<int>> at = new Dictionary<Vector3d, List<int>>();
            foreach (int tid in FillAndSurroundings(Mesh, recorded, ours, box))
                for (int j = 0; j < 3; ++j) {
                    Vector3d v = corner(tid, j);
                    if (!at.TryGetValue(v, out List<int> tris)) at.Add(v, tris = new List<int>());
                    tris.Add(tid);
                }
            Queue<int> next = new Queue<int>(recorded);
            while (next.Count > 0) {
                int tid = next.Dequeue();
                for (int j = 0; j < 3; ++j)
                    if (at.TryGetValue(corner(tid, j), out List<int> tris)) {
                        at.Remove(corner(tid, j));
                        foreach (int nbr in tris) if (ours.Add(nbr)) next.Enqueue(nbr);
                    }
            }
            return !before.Exists(p => ours.Contains(p.b)) && now.Exists(p => changed.Contains(p.b) || ours.Contains(p.b));
        }

        // (-0 and 0 are the same place)
        Vector3d corner(int tid, int j)
        {
            Vector3d v = Mesh.GetVertex(Mesh.GetTriangle(tid)[j]);
            return new Vector3d(v.x + 0.0, v.y + 0.0, v.z + 0.0);
        }

        AxisAlignedBox3d box_of(List<int> tris)
        {
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (int tid in tris)
                for (int j = 0; j < 3; ++j) box.Contain(Mesh.GetVertex(Mesh.GetTriangle(tid)[j]));
            return box;
        }

        // The unconstrained fill lost volume: undo it and try the constrained fill. If that one is declined, the unconstrained fill is put back from a record of it,
        // the same triangles and positions under the same ids (a second fill would differ: the restored mesh has other free ids), so the guard never turns a fill
        // into a failure or into another fill. True if the constrained fill was made
        internal bool DeclineConstrainedForTests;

        bool guard_refill(EdgeLoop useLoop, RegionSnapshot snapshot)
        {
            RegionSnapshot filled = snapshot.OfTheFill(FillTriangles);
            if (!snapshot.Restore(useLoop, FillTriangles)) { RestoreIncomplete = true; }
            SmoothedHoleFill c = constrained_copy(useLoop);
            bool ok = !DeclineConstrainedForTests && c.Apply();
            AttemptCount += c.AttemptCount;
            grewTooLarge |= c.grewTooLarge;
            PeakTriangles = Math.Max(PeakTriangles, c.PeakTriangles);
            EndedRemeshings += c.EndedRemeshings;
            if (ok) {
                FillTriangles = c.FillTriangles; FillVertices = c.FillVertices;
                RefinedAndFaired = c.RefinedAndFaired;
                SmoothingFailed = c.SmoothingFailed;
                return true;
            }
            // (a declined constrained fill leaves the mesh and its normals as it found them)
            if (!filled.Restore(useLoop, null)) { RestoreIncomplete = true; }
            return false;
        }

        // Replace the remeshed fill by the refined and faired triangulation; if that one is not possible the remeshed fill is put back, the same triangles and
        // positions under the same ids. True if it was replaced
        bool refine_and_fair(EdgeLoop useLoop, Dictionary<int, Vector3f> savedNormals)
        {
            int[] remeshed = FillTriangles, remeshedVertices = FillVertices;
            RegionSnapshot before = new RegionSnapshot(Mesh);
            before.Ensure(remeshed, 0);
            undo_fill();
            bool ok = useLoop.Vertices.Length <= LongLoopVertices && fill_liepa(useLoop);
            if (ok) {
                HoleFillFairing fairing = new HoleFillFairing();
                ok = fairing.Apply(Mesh, useLoop.Vertices, FillTriangles);
                FillTriangles = fairing.FillTriangles; FillVertices = fairing.FillVertices;
            }
            if (!ok) {
                if (!before.Restore(useLoop, FillTriangles)) RestoreIncomplete = true;
                FillTriangles = remeshed; FillVertices = remeshedVertices;
                return false;
            }
            if (savedNormals != null) {
                restore_normals(savedNormals);
                HoleFillNormals.SetNewVertexNormals(Mesh, FillVertices, FillTriangles);
            }
            return true;
        }

        // Remeshing the hole to edges far shorter than those of the rim rarely gives a sound fill (6 % of 1,918 holes of real models at a quarter of the rim's length):
        // the triangles tangle beside the long edges of the rim, which are fixed, or the smoothing runs into the mesh. So a fill with edges about as long as
        // those of the rim is made first, and remeshed here in place, on its own surface. Where that is not sound the coarse fill is put back, the
        // same triangles and positions under the same ids (#4081)
        void refine_to_length(EdgeLoop useLoop)
        {
            double coarseEdge = mean_inner_edge(FillTriangles);
            if (!(coarseEdge > ClearlyCoarser * TargetEdgeLength))
                return;
            int[] coarse = FillTriangles, coarseVertices = FillVertices;
            var surface = new DMesh3(new DSubmesh3(Mesh, coarse).SubMesh);
            var target = new MeshProjectionTarget(surface, new DMeshAABBTree3(surface, true));
            // The first way lets the edges grow towards the long edges of the rim: without that each pass flattens more triangles there, up to 60 % of the
            // fill. In a slot, or a hole with few edges, it leaves the triangles far too long; then the other three are tried, and if none gives a sound
            // fill of the asked length, that of the first way is made again and taken. (KeepNarrowGaps stays closest to the coarse fill, but keeps more
            // long edges; the way without safeguards splits also the few triangles of a small hole.) On a small fill the first way moves the surface now and then,
            // either way, so there the others come first, and are taken if they leave no flat triangle
            double area = 0;
            foreach (int tid in coarse) area += Mesh.GetTriArea(tid);
            bool small = area < OthersFirst * MathUtil.SqrtThree / 4 * TargetEdgeLength * TargetEdgeLength;
            // Where the smoothing gave no sound coarse fill, that is the bare triangulation of the rim, with edges up to hundreds of times too long. Split down to
            // the asked length at once, a large one stays a bundle of needles: 1.5 million triangles where 150,000 are enough. So there the first way is
            // made in steps first, with longer edges before the asked ones. (Also for a smooth coarse fill, where the asked length is that short)
            bool needles = coarseEdge > FirstStep * TargetEdgeLength && area > NeedleTriangles * triangle_area(TargetEdgeLength);
            int[] ways = small ? new[] { 1, 2, 3, 0, 1, 2, 3, 0 } : needles ? new[] { InSteps, 0, 1, 2, 3, 0 } : new[] { 0, 1, 2, 3, 0 };
            bool finer = false;
            for (int k = 0; k + 1 < ways.Length || (k + 1 == ways.Length && finer); ++k) {
                bool steps = ways[k] == InSteps;
                int way = steps ? 0 : ways[k];
                RegionSnapshot before = new RegionSnapshot(Mesh);
                before.Ensure(coarse, 0);
                var remesh = new RegionRemesher(Mesh, coarse) { SeparateSweeps = way < 3, KeepNarrowGaps = way < 2, GradeFromFixedEdges = way == 0, EnableSmoothing = SmoothAlpha > 0, SmoothSpeedT = 0.5 };
                if (way == 3) remesh.MinTriangleQuality = 0;
                remesh.SetProjectionTarget(target);
                bool ok = true;
                for (int step = steps ? FirstStep : 1; step >= 1; step /= 2) {
                    remesh.SetTargetEdgeLength(step * TargetEdgeLength);
                    for (int pass = 0; pass < (steps ? StepPasses : RefinePasses) && ok; ++pass) {
                        remesh.BasicRemeshPass();
                        RemeshWork += remesh.Mesh.TriangleCount;
                        ok = !runs_away(remesh.Mesh, TargetEdgeLength, needles ? OvershootTriangles : BlownUpTriangles, needles ? OvershootArea : BlownUpArea);
                    }
                }
                if (!ok) continue;      // (the mesh is as it was)
                bool placed = remesh.BackPropropagate();
                FillTriangles = remesh.CurrentBaseTriangles;
                MostTriangles = Math.Max(MostTriangles, FillTriangles.Length);
                bool fine = false;
                bool is_good()
                {
                    double edge = mean_inner_edge(FillTriangles);
                    fine = edge <= ClearlyCoarser * TargetEdgeLength;
                    return !DeclineRefinedForTests && (fine || (way == 0 && !steps && edge < coarseEdge)) && mend_and_check(FillTriangles) && (without_tiny(FillTriangles) || flip_tiny(FillTriangles));
                }
                bool good = placed && (is_good() || (unfold_declined_fill() && is_good()));
                finer |= good && !fine;
                if (small && k < 3) good = good && !has_flat(FillTriangles);
                if (good && (fine || k + 1 == ways.Length)) {
                    MeshVertexSelection inner = new MeshVertexSelection(Mesh);
                    MeshFaceSelection tris = new MeshFaceSelection(Mesh);
                    tris.Select(FillTriangles);
                    inner.SelectInteriorVertices(tris);
                    FillVertices = inner.ToArray();
                    return;
                }
                if (!before.Restore(useLoop, FillTriangles)) RestoreIncomplete = true;
                FillTriangles = coarse; FillVertices = coarseVertices;
            }
        }

        // true if one of the triangles is flat: 1 is the quality of an equilateral triangle, 0 that of one without an area
        bool has_flat(int[] tris)
        {
            foreach (int tid in tris) {
                Index3i t = Mesh.GetTriangle(tid);
                Vector3d a = Mesh.GetVertex(t.a), b = Mesh.GetVertex(t.b), c = Mesh.GetVertex(t.c);
                double squares = a.DistanceSquared(b) + b.DistanceSquared(c) + c.DistanceSquared(a);
                if (!(2 * MathUtil.SqrtThree * (b - a).Cross(c - a).Length >= FlatQuality * squares)) return true;
            }
            return false;
        }

        // A large smooth fill that swells and is then declined shows that early (#4081): made with edges TrialEdges times as long, on a copy of the mesh, it
        // swells and cuts the mesh too. That takes a small part of the time: one triangle for 16, and only up to the smoothing. True if the hole has room for
        // TrialTriangles, and its coarse fill gets at least TrialGrowth times the area it had before the smoothing and cuts the mesh. (A lower limit saves more, but
        // a good fill of 109,000 triangles grew 1.4 times and cut the mesh before its remeshing.) Also true without a cut, where it gets FarSwollen times the area
        // and the fill would need more than FarSwollenTriangles: the fine fill swells still more than the coarse one (180 and 39 times where that got 18 and 6) and
        // was never sound, but took up to 60 s. The good fill that swelled most without a cut got 4.2 times the area as a coarse one, and had 87,000 triangles
        bool coarse_fill_cuts(EdgeLoop useLoop, double length)
        {
            if (!(RemeshBeforeSmooth && RemeshAfterSmooth && EnableLaplacianSmooth && ends_early && SmoothSolveIterations > 0 && length > 0)) return false;
            double around = mean_boundary_edge(useLoop) * useLoop.Edges.Length;
            if (!(around * around / (4 * Math.PI) >= TrialTriangles * triangle_area(length))) return false;
            return trial_strikes(useLoop, length, null);
        }

        // the trial inside the hole, or, where the mesh has a first fill already, with the surroundings and without that fill
        bool trial_strikes(EdgeLoop useLoop, double length, int[] first)
        {
            var copy = new DMesh3(Mesh, false, MeshComponents.None);
            if (first != null)
                foreach (int tid in first) copy.RemoveTriangle(tid, true, false);
            EdgeLoop loop = EdgeLoop.FromVertices(copy, useLoop.Vertices);
            var trial = new SmoothedHoleFill(copy, loop) {
                TargetEdgeLength = TrialEdges * length, SmoothAlpha = SmoothAlpha, InitialRemeshPasses = InitialRemeshPasses,
                ConstrainToHoleInterior = first == null, isTrial = true, FarSwollenTriangles = FarSwollenTriangles, OvershootTriangles = OvershootTriangles
            };
            bool filled = trial.fill_once(loop, TrialEdges * length) == 1;
            if (first == null) TrialSize = trial.TrialSize; else SurroundingsTrialSize = trial.TrialSize;
            return filled && trial.trialCuts;
        }
        const double TrialEdges = 4, TrialGrowth = 2, FarSwollen = 5;
        internal double FarSwollenTriangles = BlownUpTriangles;   // (a field for the tests)
        internal double TrialTriangles = 2000;      // (a field for the tests)
        internal double StruckTriangles = 100000;   // (a field for the tests)
        bool isTrial, trialCuts;
        bool struck, insideStruck;                  // the trial of this Apply(), of its fill inside the hole, cut the mesh or swelled far
        internal int TrialSize { get; private set; }                // triangles of the trial fill (for the tests)
        internal int SurroundingsTrialSize { get; private set; }    // and of the one with the surroundings

        // a coarse fill is made and refined to TargetEdgeLength
        bool refine;

        // about as many triangles of TargetEdgeLength as fit in a circle with this circumference
        double triangles_in_a_circle(double around) => around * around / (4 * Math.PI) / triangle_area(TargetEdgeLength);

        internal double SmallFill = 1000;       // triangles (a field for the tests)
        internal double OthersFirst = 1000;     // triangles (a field for the tests)
        const double ClearlyCoarser = 1.2;
        const int RefinePasses = 15;
        const int InSteps = 4, FirstStep = 8, StepPasses = 5;   // (steps of 8, 4, 2 and 1 times the asked length)
        internal double NeedleTriangles = BlownUpTriangles;     // (a field for the tests)
        const double FlatQuality = 0.01;
        internal bool DeclineRefinedForTests;

        // the mean length of the edges between two triangles of the fill, NaN if there are none
        double mean_inner_edge(int[] tris)
        {
            var fill = new HashSet<int>(tris);
            double sum = 0;
            int count = 0;
            foreach (int tid in tris) {
                if (!Mesh.IsTriangle(tid)) continue;
                Index3i edges = Mesh.GetTriEdges(tid);
                for (int j = 0; j < 3; ++j) {
                    Index2i et = Mesh.GetEdgeT(edges[j]);
                    if (et.a != tid || !fill.Contains(et.b)) continue;      // (each edge once)
                    Index2i ev = Mesh.GetEdgeV(edges[j]);
                    sum += Mesh.GetVertex(ev.a).Distance(Mesh.GetVertex(ev.b));
                    count++;
                }
            }
            return count > 0 ? sum / count : double.NaN;
        }

        Vector3d[] rim;     // of the hole of this Apply(), as it was

        double rise_beyond(Vector3d[] rim, int[] tris)
        {
            Vector3d mean = Vector3d.Zero;
            foreach (Vector3d p in rim) mean += (p - rim[0]) / rim.Length;
            mean += rim[0];
            double radius = 0;
            foreach (Vector3d p in rim) radius = Math.Max(radius, p.Distance(mean));
            Vector3d up = Vector3d.Zero;
            for (int k = 0; k < rim.Length; ++k)
                up += ((rim[k] - mean) / radius).Cross((rim[(k + 1) % rim.Length] - mean) / radius);
            double length = up.Length;
            if (!(length > 0)) return double.NaN;       // (also where a coordinate is not finite)
            up /= length;
            double lowest = double.MaxValue, highest = -double.MaxValue, rise = 0;
            foreach (Vector3d p in rim) {
                double h = up.Dot((p - mean) / radius);
                lowest = Math.Min(lowest, h); highest = Math.Max(highest, h);
            }
            foreach (int tid in tris) {
                if (!Mesh.IsTriangle(tid)) continue;
                Index3i t = Mesh.GetTriangle(tid);
                for (int j = 0; j < 3; ++j) {
                    double h = up.Dot((Mesh.GetVertex(t[j]) - mean) / radius);
                    rise = Math.Max(rise, Math.Max(h - highest, lowest - h));
                }
            }
            return rise / 2;
        }

        // set for the constrained fill of the guard and of the fallback: an attempt with a sliver is retried with shorter edges, or declined, like a fold. (The guard
        // replaces a fill that has none: on one of 28 real holes the replacement had a triangle of area 0, #2749)
        internal bool declineSlivers;

        /// <summary> is there a triangle whose altitude is less than a millionth of its longest edge (three points of a straight stretch of the loop, say)? </summary>
        internal static bool HasSliver(DMesh3 mesh, int[] tris) { return CountSlivers(mesh, tris) > 0; }

        internal static int CountSlivers(DMesh3 mesh, int[] tris)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            int n = 0;
            foreach (int tid in tris) {
                if (mesh.IsTriangle(tid) == false) continue;
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                if (!(flatness(a, b, c, out _) >= FlatLimit)) n++;
            }
            return n;
        }

        // a sliver: the altitude is less than a millionth of the longest edge (flatness() is the square of their ratio)
        const double FlatLimit = 1e-6 * 1e-6;

        // squared altitude over squared longest edge of a triangle (scaled by its largest coordinate, so the same bits at every power-of-two scale); 0 for a point
        static double flatness(Vector3d a, Vector3d b, Vector3d c, out int longest)
        {
            Vector3d ab = b - a, bc = c - b, ca = a - c;
            longest = 0;
            double m = Math.Max(ab.MaxAbs, Math.Max(bc.MaxAbs, ca.MaxAbs));
            if (!(m > 0)) return 0;
            ab /= m; bc /= m; ca /= m;
            double l0 = ab.LengthSquared, l1 = bc.LengthSquared, l2 = ca.LengthSquared, l = l0;
            if (l1 > l) { l = l1; longest = 1; }
            if (l2 > l) { l = l2; longest = 2; }
            double n = ab.Cross(bc).Length / l;
            return n * n;
        }

        // a vector along the normal (as flatness(): scaled, so that no scale makes it zero for a triangle with an area)
        static Vector3d facing(Vector3d a, Vector3d b, Vector3d c)
        {
            Vector3d u = b - a, v = c - a;
            double m = Math.Max(u.MaxAbs, v.MaxAbs);
            return (m > 0) ? (u / m).Cross(v / m) : Vector3d.Zero;
        }

        /// <summary>
        /// Remove the slivers (HasSliver) of the fill whose three points lie on a line: flip the longest edge (a,c) of (a,b,c), where b lies on that edge up to a
        /// millionth of its length. The two triangles (a,c,d) and (a,b,c) become (a,b,d) and (b,c,d), which cover (a,c,d) again: the surface moves by at most the altitude
        /// of the sliver. Not possible, and left as it is: the longest edge belongs to the input too, the edge (b,d) exists, or the flip would leave a sliver or a fold.
        /// Every flip takes away a sliver and makes none, so the loop ends. Triangle ids are kept.
        /// </summary>
        /// <returns> the number of slivers left </returns>
        internal static int RemoveFlatCaps(DMesh3 mesh, int[] tris)
        {
            HashSet<int> fill = null;
            List<int> work = null;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int tid in tris) {
                if (mesh.IsTriangle(tid) == false) continue;
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                if (!(flatness(a, b, c, out _) >= FlatLimit)) (work = work ?? new List<int>()).Add(tid);
            }
            if (work == null) return 0;
            fill = new HashSet<int>(tris);
            work.Sort();
            // (a flip can make its neighbour possible, as in a chain of points on one line: passes until nothing changes)
            for (int before = work.Count + 1; work.Count > 0 && work.Count < before; ) {
                before = work.Count;
                work.RemoveAll(tid => try_flip_cap(mesh, tid, fill));
            }
            return work.Count;
        }

        /// <summary>
        /// The slivers that RemoveFlatCaps() leaves because their longest edge (a,c) belongs to the input: a vertex b that the fill added lies on that edge. Move b into
        /// the fill, by firstStep of the way to the mean of its other neighbours, or half of that, ...: the first step after which b has fewer slivers, no other triangle
        /// became one and none faces away from the others at b. Where several added vertices lie on one edge their slivers are stacked, and only the last one
        /// can move at first: passes until nothing changes. Every move takes away a sliver and makes none, so they end.
        /// </summary>
        /// <returns> the moves (vertex, old position) in their order, null if there are none </returns>
        internal static List<KeyValuePair<int, Vector3d>> MoveVerticesOffSeam(DMesh3 mesh, int[] tris, double firstStep = 0.5)
        {
            List<KeyValuePair<int, Vector3d>> moves = null;
            HashSet<int> fill = new HashSet<int>(tris);
            List<int> work = new List<int>();
            foreach (int tid in tris) if (mesh.IsTriangle(tid) && CountSlivers(mesh, new[] { tid }) > 0) work.Add(tid);
            work.Sort();
            for (bool changed = true; changed; ) {
                changed = false;
                foreach (int tid in work) {
                    Index3i t = mesh.GetTriangle(tid);
                    if (flatness(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c), out int j) >= FlatLimit) continue;     // (gone with another one)
                    int vb = t[(j + 2) % 3];
                    Vector3d old = mesh.GetVertex(vb);
                    if (try_move_off_edge(mesh, vb, t[j], t[(j + 1) % 3], fill, firstStep) == false) continue;
                    (moves = moves ?? new List<KeyValuePair<int, Vector3d>>()).Add(new KeyValuePair<int, Vector3d>(vb, old));
                    changed = true;
                }
            }
            return moves;
        }

        // (backwards: a vertex can be moved twice)
        internal static void UndoMoves(DMesh3 mesh, List<KeyValuePair<int, Vector3d>> moves)
        {
            for (int i = moves.Count - 1; i >= 0; --i) mesh.SetVertex(moves[i].Key, moves[i].Value);
        }

        static bool try_move_off_edge(DMesh3 mesh, int vb, int va, int vc, HashSet<int> fill, double firstStep)
        {
            if (mesh.IsBoundaryVertex(vb)) return false;
            List<int> around = new List<int>(), nbrs = new List<int>();
            foreach (int nt in mesh.VtxTrianglesItr(vb)) { if (fill.Contains(nt) == false) return false; around.Add(nt); }
            foreach (int v in mesh.VtxVerticesItr(vb)) if (v != va && v != vc) nbrs.Add(v);
            if (nbrs.Count == 0) return false;
            around.Sort(); nbrs.Sort();
            Vector3d p = mesh.GetVertex(vb), d = Vector3d.Zero, a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int v in nbrs) d += (mesh.GetVertex(v) - p) / nbrs.Count;
            // where each triangle has to face: as before, or for a sliver, which faces nowhere, as the others together
            Vector3d[] normals = new Vector3d[around.Count];
            Vector3d sum = Vector3d.Zero;
            int slivers = 0;
            for (int i = 0; i < around.Count; ++i) {
                mesh.GetTriVertices(around[i], ref a, ref b, ref c);
                if (flatness(a, b, c, out _) >= FlatLimit) { normals[i] = facing(a, b, c); normals[i] /= normals[i].Length; sum += normals[i]; }
                else { normals[i] = Vector3d.Zero; ++slivers; }
            }
            for (double s = firstStep; s > firstStep / 64; s *= 0.5) {
                mesh.SetVertex(vb, p + s * d);
                bool ok = true;
                int left = 0;
                for (int i = 0; i < around.Count && ok; ++i) {
                    mesh.GetTriVertices(around[i], ref a, ref b, ref c);
                    bool sliver = !(flatness(a, b, c, out _) >= FlatLimit);
                    if (normals[i] != Vector3d.Zero) ok = !sliver && facing(a, b, c).Dot(normals[i]) > 0;
                    else if (sliver) ++left;
                    else ok = facing(a, b, c).Dot(sum) > 0;
                }
                if (ok && left < slivers) return true;
            }
            mesh.SetVertex(vb, p);
            return false;
        }

        // off only in tests, which need the slivers
        internal bool mendSlivers = true;
        // MeshAutoRepair: fill regardless of degenerate triangles, it cleans up later
        internal bool AllowDegenerate;
        bool judge_degenerate { get { return mendSlivers && !AllowDegenerate; } }

        // remove the slivers of the fill where that is possible, and judge the fill. A vertex is not moved if the fill is sound only without that
        internal bool mend_and_check(int[] tris)
        {
            if (RemoveFlatCaps(Mesh, tris) == 0) return FillIsSound(Mesh, tris);
            // (a long step makes the better triangles; a short one stays closer to the surface, which may be needed next to other parts of the mesh or between folds)
            bool sound = false;
            foreach (double step in new[] { 0.5, 1.0 / 16, 1.0 / 128 }) {
                List<KeyValuePair<int, Vector3d>> moves = MoveVerticesOffSeam(Mesh, tris, step);
                if (moves == null) continue;
                if (FillIsSound(Mesh, tris) == false) { UndoMoves(Mesh, moves); continue; }
                sound = true;
                if (CountSlivers(Mesh, tris) == 0) break;
            }
            return sound || FillIsSound(Mesh, tris);
        }

        // The remeshing can leave a triangle folded over its neighbours inside the fill. The crossing test sees that only where the last digits of the corners
        // let the two cross, so such a fill was returned or refused by chance (#4329). A flip of the folded edge puts the triangle back where the corner opposite
        // to the edge lies in the other triangle. Where no flip does, a corner inside the fill lies beyond its neighbours, so it goes to their average.
        // Either is kept only if the changed triangles have an area and fewer folds then. (Guards in the remeshing itself leave 4 of 10 folds and take a quarter longer.)
        // Only edges that bend by more than the given angle are put right. Returns how to undo the changes, the last one first
        internal static Stack<Action> Unfold(DMesh3 mesh, int[] tris, double from = MaxSeamAngleDeg)
        {
            var fill = new HashSet<int>(tris);
            var work = new SortedSet<int>();
            foreach (int tid in tris)
                if (mesh.IsTriangle(tid)) add_folds(mesh, tid, fill, work, from);
            var undo = new Stack<Action>();
            while (work.Count > 0) {
                int before = undo.Count;
                foreach (int eid in work.ToArray())
                    if (bend(mesh, eid) > from) try_unfold_by_flip(mesh, eid, fill, work, undo, from);
                if (undo.Count == before)
                    foreach (int eid in work.ToArray())
                        if (bend(mesh, eid) > from) try_unfold_by_move(mesh, eid, fill, work, undo, from);
                if (undo.Count == before) break;
                work.RemoveWhere(eid => !(bend(mesh, eid) > from));
            }
            return undo;
        }

        static bool try_unfold_by_flip(DMesh3 mesh, int eid, HashSet<int> fill, SortedSet<int> work, Stack<Action> undo, double from)
        {
            Index2i et = mesh.GetEdgeT(eid);
            int[] changed = { et.a, et.b };
            int before = count_folds(mesh, changed);
            if (mesh.FlipEdge(eid, out _) != MeshResult.Ok) return false;
            if (count_folds(mesh, changed) < before) {
                foreach (int tid in changed) add_folds(mesh, tid, fill, work, from);
                undo.Push(() => mesh.FlipEdge(eid, out _));
                return true;
            }
            mesh.FlipEdge(eid, out _);
            return false;
        }

        static bool try_unfold_by_move(DMesh3 mesh, int eid, HashSet<int> fill, SortedSet<int> work, Stack<Action> undo, double from)
        {
            Index2i ends = mesh.GetEdgeV(eid), opposite = mesh.GetEdgeOpposingV(eid);
            foreach (int vid in new[] { ends.a, ends.b, opposite.a, opposite.b }) {
                int[] around = mesh.VtxTrianglesItr(vid).ToArray();
                if (mesh.IsBoundaryVertex(vid) || !around.All(fill.Contains)) continue;
                int before = count_folds(mesh, around), nbrs = 0;
                Vector3d old = mesh.GetVertex(vid), sum = Vector3d.Zero;
                foreach (int nbr in mesh.VtxVerticesItr(vid)) { sum += mesh.GetVertex(nbr) - old; ++nbrs; }
                mesh.SetVertex(vid, old + sum / nbrs);
                if (count_folds(mesh, around) < before) {
                    foreach (int tid in around) add_folds(mesh, tid, fill, work, from);
                    undo.Push(() => mesh.SetVertex(vid, old));
                    return true;
                }
                mesh.SetVertex(vid, old);
            }
            return false;
        }

        // a fill that is not taken as it is: true if folds are put right, none folded flat is left, and no triangle of the fill is degenerate
        internal bool unfold_declined_fill()
        {
            if (Unfold(Mesh, FillTriangles).Count == 0) return false;
            var fill = new HashSet<int>(FillTriangles);
            var folds = new SortedSet<int>();
            foreach (int tid in FillTriangles) add_folds(Mesh, tid, fill, folds, FlatFoldDeg);
            return folds.Count == 0 && !(judge_degenerate && HoleFillDegenerate.Spoils(Mesh, FillTriangles));
        }

        // the sharp edge of a thin wedge bends by less, unless its two sides are closer than 1 degree
        internal const double FlatFoldDeg = 179;

        // in a fill that is taken: folds are put right, or left where that would spoil it. (After the judgement, so that none is lost for it.) Only those
        // folded flat: the sharp edge of a thin wedge of 2 to 8 degrees was taken for a fold at MaxSeamAngleDeg, and the wedge lost a part of its tip
        internal void unfold_taken_fill()
        {
            Stack<Action> undo = Unfold(Mesh, FillTriangles, FlatFoldDeg);
            if (undo.Count == 0 || (FillIsSound(Mesh, FillTriangles) && !(judge_degenerate && HoleFillDegenerate.Spoils(Mesh, FillTriangles)))) return;
            foreach (Action step in undo) step();
        }

        static void add_folds(DMesh3 mesh, int tid, HashSet<int> fill, SortedSet<int> folds, double from)
        {
            Index3i edges = mesh.GetTriEdges(tid);
            for (int j = 0; j < 3; ++j) {
                Index2i et = mesh.GetEdgeT(edges[j]);
                if (fill.Contains(et.a) && fill.Contains(et.b) && bend(mesh, edges[j]) > from) folds.Add(edges[j]);
            }
        }

        // the folded edges of the triangles; more than any other number if one of them has no area
        static int count_folds(DMesh3 mesh, int[] tris)
        {
            var folds = new HashSet<int>();
            foreach (int tid in tris) {
                Index3i t = mesh.GetTriangle(tid), edges = mesh.GetTriEdges(tid);
                if (!(flatness(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c), out _) >= FlatLimit)) return int.MaxValue;
                for (int j = 0; j < 3; ++j)
                    if (bend(mesh, edges[j]) > MaxSeamAngleDeg) folds.Add(edges[j]);
            }
            return folds.Count;
        }

        // by how many degrees the surface bends at the edge (0 at a border)
        static double bend(DMesh3 mesh, int eid)
        {
            Index2i et = mesh.GetEdgeT(eid);
            return et.b == DMesh3.InvalidID ? 0 : LiepaHoleFill.NormalAngleR(LiepaHoleFill.UnitTriNormal(mesh, et.a), LiepaHoleFill.UnitTriNormal(mesh, et.b)) * MathUtil.Rad2Deg;
        }

        bool without_tiny(int[] tris) { return !HasSliver(Mesh, tris) && !HoleFillDegenerate.Spoils(Mesh, tris); }

        // A sound fine fill of up to 472,000 triangles was thrown away for one or a few triangles without a real area, and made again for nothing (#4081): tiny ones where
        // edges of the rim are far shorter than the others, and slivers that can be flipped only since mend_and_check() has moved a vertex next to
        // them. So flip the longest edges of those too. True if the fill has none any more and is still sound. (A fill that is declined is put back by the caller)
        internal bool flip_tiny(int[] tris)
        {
            HoleFillDegenerate least = HoleFillDegenerate.Of(Mesh);
            var fill = new HashSet<int>(tris);
            var work = new List<int>();
            foreach (int tid in tris) if (Mesh.IsTriangle(tid) && is_tiny(Mesh, tid, least)) work.Add(tid);
            work.Sort();
            // (as RemoveFlatCaps: a flip can make its neighbour possible, and none makes a new one)
            for (int before = work.Count + 1; work.Count > 0 && work.Count < before; ) {
                before = work.Count;
                work.RemoveAll(tid => try_flip_cap(Mesh, tid, fill, least));
            }
            return without_tiny(tris) && FillIsSound(Mesh, tris);
        }

        static bool is_tiny(DMesh3 mesh, int tid, HoleFillDegenerate least)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            mesh.GetTriVertices(tid, ref a, ref b, ref c);
            return !(flatness(a, b, c, out _) >= FlatLimit) || least.Below(a, b, c);
        }

        // least: neither of the two new triangles may be below this area (else the flips among several tiny ones can end with some left)
        static bool try_flip_cap(DMesh3 mesh, int tid, HashSet<int> fill, HoleFillDegenerate? least = null)
        {
            Index3i t = mesh.GetTriangle(tid);
            flatness(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c), out int j);
            int eid = mesh.GetTriEdge(tid, j);
            Index2i et = mesh.GetEdgeT(eid);
            int other = (et.a == tid) ? et.b : et.a;
            if (other == DMesh3.InvalidID || fill.Contains(other) == false) return false;
            int va = t[j], vc = t[(j + 1) % 3], vb = t[(j + 2) % 3];
            Index3i o = mesh.GetTriangle(other);
            int vd = (o.a != va && o.a != vc) ? o.a : (o.b != va && o.b != vc) ? o.b : o.c;
            Vector3d a = mesh.GetVertex(va), b = mesh.GetVertex(vb), c = mesh.GetVertex(vc), d = mesh.GetVertex(vd);
            // both new triangles have an area, and face as the neighbour does (a neighbour that is a sliver itself has to go first)
            if (!(flatness(c, a, d, out _) >= FlatLimit) || !(flatness(a, d, b, out _) >= FlatLimit) || !(flatness(d, c, b, out _) >= FlatLimit)) return false;
            if (least is HoleFillDegenerate l && (l.Below(a, d, b) || l.Below(d, c, b))) return false;
            Vector3d n = facing(c, a, d);
            if (!(facing(a, d, b).Dot(n) > 0) || !(facing(d, c, b).Dot(n) > 0)) return false;
            return mesh.FlipEdge(eid, out _) == MeshResult.Ok;
        }

        // the exact tests throw beyond their range of coordinates: the fill is not judged to cut then
        bool fill_cuts_mesh(int[] tris)
        {
            try { return FillIntersectsMesh(Mesh, tris); }
            catch (ArgumentException) { return false; }
        }

        // The snapshot is taken step by step, before each step that changes the mesh, from the triangles that step works on
        // (the reach is not assumed): Ensure() records every input triangle of the step's selection and of SnapshotRings
        // vertex rings around it, with their vertices. Bounds of the steps (rings = vertex rings around the loop): the
        // expansion adds 2 rings, LocalOptimize only adds triangles that share an edge or a vertex with the selection, the
        // region smoothing changes the vertices of the selection and 2 rings more, the remeshing the vertices of its
        // selection and the normals around; 2 rings (and the vertices of the triangles there, one more) cover each step from its own selection. A step after a remesh starts
        // from the triangles of that remesh, so a growth over several steps is covered as well. A ConfigureRemesherF that changes
        // the mesh beyond its region is not covered. Restore() checks that the fill stayed inside what was recorded.
        const int SnapshotRings = 2;

        RegionSnapshot activeSnapshot;

        /// <summary> set when the last failed Apply() could not restore everything (the fill reached input that was not recorded); stays false otherwise </summary>
        internal bool RestoreIncomplete;

        /// <summary>
        /// The input triangles (ids, corners, groups) and vertices (ids, positions, normals, colours, uvs) the unconstrained fill can
        /// change. Restore() brings them back: ids, positions and attributes as before, the triangles and vertices the fill added
        /// removed. (Edge ids and the free-id order may differ; the edges of the loop are updated.)
        /// </summary>
        sealed class RegionSnapshot
        {
            readonly DMesh3 mesh;
            readonly Dictionary<int, NewVertexInfo> vertices = new Dictionary<int, NewVertexInfo>();
            readonly Dictionary<int, Index3i> triangles = new Dictionary<int, Index3i>();
            readonly Dictionary<int, int> groups = new Dictionary<int, int>();
            readonly HashSet<int> ours = new HashSet<int>();        // triangles of the fill (new ones and the remeshed region)

            public RegionSnapshot(DMesh3 mesh) { this.mesh = mesh; }

            public void AddOurs(IEnumerable<int> tids) { foreach (int tid in tids) ours.Add(tid); }

            /// <summary> record the input triangles within rings vertex rings of the triangles; call before the step changes them </summary>
            public void Ensure(IEnumerable<int> baseTris, int rings)
            {
                HashSet<int> seen = new HashSet<int>();
                List<int> ring = new List<int>();
                foreach (int tid in baseTris) {
                    if (mesh.IsTriangle(tid) == false) continue;
                    Index3i t = mesh.GetTriangle(tid);
                    for (int j = 0; j < 3; ++j) if (seen.Add(t[j])) ring.Add(t[j]);
                }
                List<int> all = new List<int>(ring);
                for (int k = 0; k < rings && ring.Count > 0; ++k) {
                    List<int> next = new List<int>();
                    foreach (int v in ring)
                        foreach (int nbr in mesh.VtxVerticesItr(v))
                            if (seen.Add(nbr)) { next.Add(nbr); all.Add(nbr); }
                    ring = next;
                }
                foreach (int v in all)
                    foreach (int tid in mesh.VtxTrianglesItr(v)) {
                        if (ours.Contains(tid) || triangles.ContainsKey(tid)) continue;
                        Index3i t = mesh.GetTriangle(tid);
                        triangles[tid] = t;
                        groups[tid] = mesh.HasTriangleGroups ? mesh.GetTriangleGroup(tid) : -1;
                        for (int j = 0; j < 3; ++j)
                            if (vertices.ContainsKey(t[j]) == false) vertices[t[j]] = mesh.GetVertexAll(t[j]);
                    }
            }

            /// <summary> a snapshot of the mesh as the fill left it: Restore() of it brings the fill back after Restore() of this one </summary>
            public RegionSnapshot OfTheFill(int[] fillTriangles)
            {
                RegionSnapshot filled = new RegionSnapshot(mesh);
                List<int> now = new List<int>(fillTriangles);
                now.AddRange(ours);
                now.AddRange(triangles.Keys);
                filled.Ensure(now, 0);
                // (these are the triangles that have to go again)
                filled.AddOurs(triangles.Keys);
                return filled;
            }

            /// <summary> the triangles that the fill added, and the recorded ones with a vertex that it moved (ascending) </summary>
            public List<int> Changed()
            {
                HashSet<int> changed = new HashSet<int>();
                foreach (int tid in ours) if (mesh.IsTriangle(tid)) changed.Add(tid);
                foreach (KeyValuePair<int, NewVertexInfo> kv in vertices)
                    if (mesh.IsVertex(kv.Key) && mesh.GetVertex(kv.Key) != kv.Value.v)
                        foreach (int tid in mesh.VtxTrianglesItr(kv.Key)) changed.Add(tid);
                List<int> sorted = new List<int>(changed);
                sorted.Sort();
                return sorted;
            }

            /// <summary> the triangles of the input that were recorded </summary>
            public IEnumerable<int> Recorded() => triangles.Keys;

            /// <summary> true if Restore() would find everything the fill changed recorded (nothing is changed) </summary>
            public bool Covers(int[] fillTriangles)
            {
                HashSet<int> fill = new HashSet<int>(ours);
                if (fillTriangles != null)
                    foreach (int tid in fillTriangles) if (mesh.IsTriangle(tid)) fill.Add(tid);
                foreach (int tid in fill) {
                    if (mesh.IsTriangle(tid) == false) continue;
                    Index3i t = mesh.GetTriangle(tid);
                    for (int j = 0; j < 3; ++j)
                        foreach (int nt in mesh.VtxTrianglesItr(t[j]))
                            if (fill.Contains(nt) == false && (triangles.ContainsKey(nt) == false || vertices.ContainsKey(t[j]) == false)) return false;
                }
                return true;
            }

            /// <returns> false if the fill reached input that was not recorded (the mesh is restored as far as it was recorded) </returns>
            public bool Restore(EdgeLoop loop, int[] fillTriangles)
            {
                // the fill stayed inside what was recorded: a vertex of a fill triangle that also belongs to a triangle outside the fill is
                // an input vertex and must be recorded, and so must that triangle
                bool complete = true;
                HashSet<int> fill = new HashSet<int>(ours);
                if (fillTriangles != null)
                    foreach (int tid in fillTriangles) if (mesh.IsTriangle(tid)) fill.Add(tid);
                foreach (int tid in fill) {
                    if (mesh.IsTriangle(tid) == false) continue;
                    Index3i t = mesh.GetTriangle(tid);
                    for (int j = 0; j < 3 && complete; ++j)
                        foreach (int nt in mesh.VtxTrianglesItr(t[j]))
                            if (fill.Contains(nt) == false && (triangles.ContainsKey(nt) == false || vertices.ContainsKey(t[j]) == false)) { complete = false; break; }
                }
                // every triangle the fill can have changed or added: the fill triangles and the ones at the recorded vertices
                HashSet<int> current = new HashSet<int>();
                foreach (int tid in fill) if (mesh.IsTriangle(tid)) current.Add(tid);
                foreach (int v in vertices.Keys)
                    if (mesh.IsVertex(v))
                        foreach (int tid in mesh.VtxTrianglesItr(v)) current.Add(tid);
                HashSet<int> touched = new HashSet<int>();
                foreach (int tid in current.OrderBy(t => t)) {
                    if (triangles.TryGetValue(tid, out Index3i t0)) {
                        if (mesh.GetTriangle(tid) == t0) {
                            // (a later fill can make the same triangle under the same id, in a group of its own)
                            if (mesh.HasTriangleGroups) mesh.SetTriangleGroup(tid, groups[tid]);
                            continue;
                        }
                    } else if (fill.Contains(tid) == false)
                        continue;           // an input triangle next to the recorded ones, not touched
                    Index3i t = mesh.GetTriangle(tid);
                    for (int j = 0; j < 3; ++j) touched.Add(t[j]);
                    mesh.RemoveTriangle(tid, false, false);
                }
                foreach (KeyValuePair<int, NewVertexInfo> kv in vertices.OrderBy(k => k.Key)) {
                    NewVertexInfo info = kv.Value;
                    if (mesh.IsVertex(kv.Key) == false) mesh.InsertVertex(kv.Key, ref info);
                    else {
                        mesh.SetVertex(kv.Key, info.v);
                        if (info.bHaveN && mesh.HasVertexNormals) mesh.SetVertexNormal(kv.Key, info.n);
                        if (info.bHaveC && mesh.HasVertexColors) mesh.SetVertexColor(kv.Key, info.c);
                        if (info.bHaveUV && mesh.HasVertexUVs) mesh.SetVertexUV(kv.Key, info.uv);
                    }
                }
                foreach (KeyValuePair<int, Index3i> kv in triangles.OrderBy(k => k.Key))
                    if (mesh.IsTriangle(kv.Key) == false)
                        mesh.InsertTriangle(kv.Key, kv.Value, groups[kv.Key]);
                // vertices the fill added
                foreach (int v in touched.OrderBy(x => x))
                    if (vertices.ContainsKey(v) == false && mesh.IsVertex(v) && mesh.GetVtxEdgeCount(v) == 0)
                        mesh.RemoveVertex(v, false, false);
                // the loop's edges are the ones of the restored mesh
                if (loop.Edges != null && loop.Vertices != null) {
                    int n = loop.Vertices.Length;
                    int[] edges = new int[loop.Edges.Length];
                    bool ok = edges.Length == n;
                    for (int i = 0; ok && i < n; ++i) {
                        int va = loop.Vertices[i], vb = loop.Vertices[(i + 1) % n];
                        if (mesh.IsVertex(va) == false || mesh.IsVertex(vb) == false) { ok = false; break; }
                        edges[i] = mesh.FindEdge(va, vb);
                        ok = edges[i] != DMesh3.InvalidID;
                    }
                    if (ok) loop.Edges = edges;
                }
                return complete;
            }

            public void RestoreOldNormals(HashSet<int> exclude)
            {
                if (!mesh.HasVertexNormals)
                    return;
                foreach (KeyValuePair<int, NewVertexInfo> kv in vertices) {
                    if (exclude != null && exclude.Contains(kv.Key))
                        continue;
                    if (kv.Value.bHaveN && mesh.IsVertex(kv.Key))
                        mesh.SetVertexNormal(kv.Key, kv.Value.n);
                }
            }
        }

        // the smoothing recomputes the vertex normals around the hole (a few rings outside it): keep them for both failed and successful fills
        static Dictionary<int, Vector3f> save_normals_near(EdgeLoop loop, int rings = 5)
        {
            DMesh3 mesh = loop.Mesh;
            Dictionary<int, Vector3f> saved = new Dictionary<int, Vector3f>();
            List<int> ring = new List<int>(loop.Vertices.Length);
            foreach (int v in loop.Vertices) {
                if (mesh.IsVertex(v) == false) continue;
                saved[v] = mesh.GetVertexNormal(v);
                ring.Add(v);
            }
            for (int k = 0; k < rings; ++k) {
                List<int> next = new List<int>();
                foreach (int v in ring)
                    foreach (int nbr in mesh.VtxVerticesItr(v))
                        if (saved.ContainsKey(nbr) == false) { saved[nbr] = mesh.GetVertexNormal(nbr); next.Add(nbr); }
                ring = next;
            }
            return saved;
        }


        // The fan of the first attempts joins every edge of the loop with the mean of its vertices: on a hole across an edge or a corner of the part that point can lie
        // off the surface, and the fan crosses itself or the mesh (#2749). The triangulation of LiepaHoleFill has the smallest largest dihedral angle and avoids the mesh.
        // It is tried when no attempt from the fan is sound; when no remeshed fill is sound at all, that triangulation itself is the last attempt
        internal bool startFromLiepa = true;
        internal const int LargeFill = 5000;        // triangles
        internal static readonly int LongLoopVertices = new LiepaHoleFill(null, null).MaxLoopVertices;
        List<Index3i> liepaTriangles;       // (of the hole of this Apply(): made once, it is the same for every attempt)

        // fill the hole with the triangulation of LiepaHoleFill; it is not checked here but after the attempt, like every other fill
        // A loop above LongLoopVertices, too long for LiepaHoleFill, gets the triangulation in its plane if it is flat (#4081)
        bool fill_liepa(EdgeLoop useLoop, bool avoidDegenerate = false)
        {
            if (avoidDegenerate) {      // the best triangulation without a degenerate triangle (#3789): its own, not the cached one
                LiepaHoleFill clean = new LiepaHoleFill(Mesh, useLoop) { CheckFill = false, AvoidDegenerate = true };
                if (clean.Apply() == false) {
                    noCleanTriangulation |= clean.FailureReason == LiepaHoleFill.NoCleanTriangulation;
                    FillTriangles = new int[0];
                    return false;
                }
                FillTriangles = clean.FillTriangles;
                return true;
            }
            if (liepaTriangles == null && useLoop.Vertices.Length > LongLoopVertices) {
                liepaTriangles = PlanarLoopTriangulation.Triangulate(Mesh, useLoop.Vertices);
                if (liepaTriangles == null) return false;
            }
            if (liepaTriangles == null) {
                LiepaHoleFill liepa = new LiepaHoleFill(Mesh, useLoop) { CheckFill = false };
                if (liepa.Apply() == false)
                    return false;
                FillTriangles = liepa.FillTriangles;
                liepaTriangles = new List<Index3i>(FillTriangles.Length);
                foreach (int tid in FillTriangles) liepaTriangles.Add(Mesh.GetTriangle(tid));
            } else {
                int gid = Mesh.AllocateTriangleGroup();
                FillTriangles = new int[liepaTriangles.Count];
                for (int i = 0; i < FillTriangles.Length; ++i)
                    FillTriangles[i] = Mesh.AppendTriangle(liepaTriangles[i], gid);     // (the hole is as it was when the first call added them)
            }
            return true;
        }


        // 1: filled, 0: the initial fill failed, -1: filled with the one triangle of a hole of three vertices
        int fill_once(EdgeLoop useLoop, double targetEdgeLength, bool fromLiepa = false)
        {
            for (int i = 0; i < useLoop.Vertices.Length; ++i)
                if (Mesh.IsVertex(useLoop.Vertices[i]) == false)
                    return 0;

            // step 1: do stupid hole fill
            int[] first;
            if (fromLiepa) {
                if (fill_liepa(useLoop) == false)
                    return 0;
                first = FillTriangles;
            } else {
                SimpleHoleFiller filler = new SimpleHoleFiller(Mesh, useLoop);
                if (filler.Fill() == false)
                    return 0;
                first = filler.NewTriangles;
                if (filler.NewVertex != DMesh3.InvalidID && newFillVertices != null)
                    newFillVertices.Add(filler.NewVertex);
            }

            if (useLoop.Vertices.Length <= 3) {
                FillTriangles = first;
                FillVertices = new int[0];
                return -1;
            }

            guard_begin(useLoop, first);
            MeshFaceSelection tris = new MeshFaceSelection(Mesh);
            tris.Select(first);
            if (activeSnapshot != null) { activeSnapshot.AddOurs(first); activeSnapshot.Ensure(first, SnapshotRings); }

            // extrude initial fill surface (this is used in socketgen for example)
            if (OffsetDistance > 0) {
                MeshExtrudeFaces extrude = new MeshExtrudeFaces(Mesh, tris);
                extrude.ExtrudedPositionF = (v, n, vid) => {
                    return v + OffsetDistance * OffsetDirection;
                };
                bool extruded = extrude.Extrude();
                if (activeSnapshot != null && extrude.JoinTriangles != null)
                    activeSnapshot.AddOurs(extrude.JoinTriangles);
                if (!extruded)
                    return 0;
                if (extrude.ExtrudeVertices != null && newFillVertices != null)
                    newFillVertices.UnionWith(extrude.ExtrudeVertices);
                tris.Select(extrude.JoinTriangles);
            }

            // if we aren't trying to stay inside hole, expand out a bit,
            // which allows us to clean up ugly edges
            if (ConstrainToHoleInterior == false) {
                tris.ExpandToOneRingNeighbours(2);
                tris.LocalOptimize(true, true);
                if (activeSnapshot != null) activeSnapshot.Ensure(tris, SnapshotRings);
            }

            if (ConstrainToHoleInterior == false && insideDeclined && needs_too_many(useLoop, first, tris, targetEdgeLength)) {
                blownUp = true;
                FillTriangles = tris.ToArray();
                return 1;
            }
            if (ConstrainToHoleInterior == false && !insideDeclined && fine_beside_large(tris, targetEdgeLength)) {
                fineBesideLarge = blownUp = true;
                FillTriangles = tris.ToArray();
                return 1;
            }

            // remesh the initial coarse fill region
            if (RemeshBeforeSmooth) {
                RegionRemesher remesh = new RegionRemesher(Mesh, tris) { MinTriangleQuality = 0, SeparateSweeps = false, KeepNarrowGaps = false };
                keep_other_openings(remesh);
                remesh.SetTargetEdgeLength(targetEdgeLength);
                remesh.EnableSmoothing = (SmoothAlpha > 0);
                remesh.SmoothSpeedT = SmoothAlpha;
                if (ConfigureRemesherF != null)
                    ConfigureRemesherF(remesh, true);
                for (int k = 0; k < InitialRemeshPasses; ++k) {
                    remesh.BasicRemeshPass();
                    if (too_large(remesh)) {
                        FillTriangles = tris.ToArray();
                        return 1;
                    }
                    // (not the trial inside the hole, which has to get to its end to tell anything: without it the fill itself made 8 million triangles)
                    if (!(isTrial && ConstrainToHoleInterior) && ends_early && runs_away(remesh.Mesh, targetEdgeLength, ConstrainToHoleInterior ? OvershootTriangles : BlownUpTriangles, ConstrainToHoleInterior ? OvershootArea : BlownUpArea)) {
                        blownUp = true;
                        FillTriangles = tris.ToArray();         // (the mesh has the triangles from before the remeshing)
                        return 1;
                    }
                }
                torn |= !put_back(remesh);

                tris = new MeshFaceSelection(Mesh);
                tris.Select(remesh.CurrentBaseTriangles);
                if (activeSnapshot != null) activeSnapshot.AddOurs(remesh.CurrentBaseTriangles);
                if (ConstrainToHoleInterior == false) {
                    tris.LocalOptimize(true, true);
                    if (activeSnapshot != null) activeSnapshot.Ensure(tris, SnapshotRings);
                }
                if (torn) {
                    FillTriangles = remesh.CurrentBaseTriangles;
                    return 1;
                }
            }

            if (ConstrainToHoleInterior) {
                if (SmoothSolveIterations <= 0)
                    FillTriangles = tris.ToArray();
                for (int k = 0; k < SmoothSolveIterations && !blownUp && !torn; ++k ) {
                    smooth_and_remesh_preserve(tris, k == SmoothSolveIterations-1, targetEdgeLength);
                    tris = new MeshFaceSelection(Mesh); tris.Select(FillTriangles);
                }
            } else {
                smooth_and_remesh(tris, targetEdgeLength);
                tris = new MeshFaceSelection(Mesh); tris.Select(FillTriangles);
            }

            MeshVertexSelection fill_verts = new MeshVertexSelection(Mesh);
            fill_verts.SelectInteriorVertices(tris);
            FillVertices = fill_verts.ToArray();

            return 1;
        }




        /// <summary>
        /// ConstrainToHoleInterior (no offset): when the fill with TargetEdgeLength is not sound (see Apply), the
        /// attempts that follow, each from the original hole, use these multiples of the mean boundary edge length
        /// as target edge length, in this order. The remeshing of the coarse fan fill folds it back over the seam
        /// when the edge length is well above the boundary edge length, and runs into the surrounding mesh when it is
        /// far below (#1507); about the boundary edge length followed the seam in every case measured.
        /// </summary>
        /// <summary> number of fill attempts of the last Apply() (1 unless the first fill was not sound) </summary>
        internal int AttemptCount;

        // volume guard: the triangles around the first fill (6 rings), their volume about the centre of the hole, and the diameter of the hole
        HashSet<int> guardTris;
        double guardV0, guardDiameter;
        Vector3d guardOrigin;

        static double det_volume(DMesh3 mesh, int tid, Vector3d o)
        {
            Index3i t = mesh.GetTriangle(tid);
            Vector3d a = mesh.GetVertex(t.a) - o, b = mesh.GetVertex(t.b) - o, c = mesh.GetVertex(t.c) - o;
            return a.Dot(b.Cross(c)) / 6.0;
        }

        void guard_begin(EdgeLoop loop, int[] fanTriangles)
        {
            guardTris = null;
            if (!(VolumeGuard > 0) || ConstrainToHoleInterior || OffsetDistance > 0) return;
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (int v in loop.Vertices) box.Contain(Mesh.GetVertex(v));
            double d = box.DiagonalLength;
            if (!(d > 0) || !(d < double.MaxValue)) return;
            MeshFaceSelection sel = new MeshFaceSelection(Mesh);
            sel.Select(fanTriangles);
            sel.ExpandToOneRingNeighbours(6);
            guardTris = new HashSet<int>(sel);
            guardOrigin = box.Center; guardDiameter = d;
            guardV0 = 0;
            foreach (int tid in guardTris) guardV0 += det_volume(Mesh, tid, guardOrigin);
            measure_part(fanTriangles);
        }

        // the change of volume of the fill in units of the cube of the diameter, NaN if it was not measured
        double guard_change()
        {
            if (guardTris == null) return double.NaN;
            HashSet<int> after = new HashSet<int>();
            foreach (int tid in guardTris) if (Mesh.IsTriangle(tid)) after.Add(tid);
            foreach (int tid in FillTriangles) if (Mesh.IsTriangle(tid)) after.Add(tid);
            double v1 = 0;
            foreach (int tid in after) v1 += det_volume(Mesh, tid, guardOrigin);
            double c = (v1 - guardV0) / (guardDiameter * guardDiameter * guardDiameter);
            return double.IsNaN(c) || double.IsInfinity(c) ? double.NaN : c;
        }

        const double LostShare = 0.25;
        // the part at the hole before the remeshing, with its first fill, where the fill inside the hole was declined: its triangles, and its volume (0: none to compare)
        HashSet<int> partTris;
        double partV0;

        void measure_part(int[] first)
        {
            partTris = null; partV0 = 0;
            if (!insideDeclined) return;
            double area; bool open;
            partV0 = part_volume(first, out partTris, out area, out open);
            // no volume, but rounding: a flat part, eg a sheet with both of its sides. Of a part with other openings only a volume counts that is one: a
            // surface that is nearly flat has none (a cube has 0.07 times the area to the power of 1.5, a plate of 1 x 1 x 0.03 has 0.01)
            if (!(Math.Abs(partV0) > (open ? 0.01 * area * Math.Sqrt(area) : 1e-9 * guardDiameter * guardDiameter * guardDiameter)))
                partV0 = 0;
        }

        // The fill took a large piece of the part away and not only a corner along the hole: more than LostShare of the volume of the part, or of
        // the cube of the hole's diameter (and more than VolumeGuard). The triangles of the part may face either way, as those of a hollow do
        bool loses_the_part(double change)
        {
            if (partTris == null) return false;
            if ((partV0 < 0 ? -change : change) < -Math.Max(VolumeGuard, LostShare)) return true;
            if (partV0 == 0) return false;
            // (the triangles around the hole too: the remeshing can leave no triangle of the fill)
            var seeds = new List<int>(FillTriangles);
            foreach (int tid in guardTris) if (partTris.Contains(tid)) seeds.Add(tid);
            return part_volume(seeds, out _, out _, out _) / partV0 < 1 - LostShare;
        }

        // The surroundings had no vertex to hold on to, and the smoothing drew the whole part into a point or a short line: a flat sheet of two triangles, whose
        // rim is all it has. A fill of the rim as it was has at least the area of its area vector. (That is 0 for a slit, and no area is below it)
        bool shrunk_to_nothing()
        {
            if (FillTriangles.Length == 0) return false;        // (the remeshing can leave no triangle of the fill)
            Vector3d around = Vector3d.Zero;
            for (int i = 1; i + 1 < rim.Length; ++i) around += (rim[i] - rim[0]).Cross(rim[i + 1] - rim[0]);
            double area = 0;
            foreach (int tid in FillTriangles) area += Mesh.GetTriArea(tid);
            return area < 1e-6 * (0.5 * around.Length);
        }

        // the volume of the parts connected to these triangles over edges. Each other opening is closed by a fan around the mean of its corners
        double part_volume(IEnumerable<int> seeds, out HashSet<int> part, out double area, out bool open)
        {
            part = new HashSet<int>();
            var stack = new Stack<int>();
            foreach (int tid in seeds) if (Mesh.IsTriangle(tid) && part.Add(tid)) stack.Push(tid);
            double volume = 0;
            area = 0;
            var rim = new Dictionary<int, List<Index2i>>();     // the boundary edges at each corner, as their triangle runs
            while (stack.Count > 0) {
                int tid = stack.Pop();
                volume += det_volume(Mesh, tid, guardOrigin);
                area += Mesh.GetTriArea(tid);
                Index3i nbrs = Mesh.GetTriNeighbourTris(tid), t = Mesh.GetTriangle(tid);
                for (int j = 0; j < 3; ++j) {
                    if (nbrs[j] == DMesh3.InvalidID) {
                        var e = new Index2i(t[j], t[(j + 1) % 3]);
                        for (int k = 0; k < 2; ++k) {
                            if (!rim.TryGetValue(e[k], out List<Index2i> at)) rim.Add(e[k], at = new List<Index2i>());
                            at.Add(e);
                        }
                    } else if (part.Add(nbrs[j]))
                        stack.Push(nbrs[j]);
                }
            }
            open = rim.Count > 0;
            var seen = new HashSet<int>();
            var corners = new List<int>();
            foreach (int start in rim.Keys) {
                if (!seen.Add(start)) continue;
                corners.Clear(); corners.Add(start);
                Vector3d mean = Vector3d.Zero;
                for (int i = 0; i < corners.Count; ++i) {
                    mean += Mesh.GetVertex(corners[i]) - guardOrigin;
                    foreach (Index2i e in rim[corners[i]])
                        for (int k = 0; k < 2; ++k)
                            if (seen.Add(e[k])) corners.Add(e[k]);
                }
                mean /= corners.Count;
                foreach (int v in corners)
                    foreach (Index2i e in rim[v])
                        if (e.a == v)
                            volume += (Mesh.GetVertex(e.b) - guardOrigin).Dot((Mesh.GetVertex(e.a) - guardOrigin).Cross(mean)) / 6.0;
            }
            return volume;
        }

        // the guard's fill with the constrained mode: same settings, the loop given
        internal SmoothedHoleFill constrained_copy(EdgeLoop loop)
        {
            return new SmoothedHoleFill(Mesh, loop) {
                OffsetDirection = OffsetDirection, OffsetDistance = OffsetDistance, TargetEdgeLength = TargetEdgeLength, SmoothAlpha = SmoothAlpha,
                InitialRemeshPasses = InitialRemeshPasses, RemeshBeforeSmooth = RemeshBeforeSmooth, RemeshAfterSmooth = RemeshAfterSmooth,
                ConfigureRemesherF = ConfigureRemesherF, EnableLaplacianSmooth = EnableLaplacianSmooth, SmoothSolveIterations = SmoothSolveIterations,
                ConstrainToHoleInterior = true, VolumeGuard = 0, FallBackToConstrained = false, defaultRun = defaultRun, declineSlivers = true, mendSlivers = mendSlivers, AllowDegenerate = AllowDegenerate,
                startFromLiepa = startFromLiepa, isCopy = true, RefineAndFair = RefineAndFair, DeclineRefinedForTests = DeclineRefinedForTests, KeepSmoothForTests = KeepSmoothForTests, SmallFill = SmallFill, OthersFirst = OthersFirst, NeedleTriangles = NeedleTriangles, TrialTriangles = TrialTriangles, FarSwollenTriangles = FarSwollenTriangles, OvershootTriangles = OvershootTriangles, StruckTriangles = StruckTriangles, OffsetMaxTriangles = OffsetMaxTriangles, OffsetHoleShares = OffsetHoleShares
            };
        }


        static readonly double[] RetryBoundaryFactors = { 0.75, 1.0, 0.5 };

        static double mean_boundary_edge(EdgeLoop loop)
        {
            DMesh3 mesh = loop.Mesh;
            double sum = 0;
            int count = 0;
            // (from the vertices: a fill of another hole that remeshed its surroundings leaves this loop its vertices, but gives its edges new ids)
            for (int i = 0; i < loop.Vertices.Length; ++i) {
                int va = loop.Vertices[i], vb = loop.Vertices[(i + 1) % loop.Vertices.Length];
                if (mesh.IsVertex(va) == false || mesh.IsVertex(vb) == false) continue;
                sum += mesh.GetVertex(va).Distance(mesh.GetVertex(vb));
                ++count;
            }
            return count == 0 ? 0 : sum / count;
        }

        /// <summary>
        /// seam triangle pairs with normals more than this many degrees apart are a fold (180: lying back over each other),
        /// unless the input is that sharp itself: the limit is at least the sharpest dihedral of the input triangles at the seam
        /// plus SeamMarginDeg (a thin wedge with the hole along its edge), and below 180 - SeamMarginDeg / 2
        /// </summary>
        const double MaxSeamAngleDeg = 170;
        const double SeamMarginDeg = 3;

        // the fill has no fold over its seam and no triangle that intersects another one of the mesh (exact test of
        // MeshRepairMetrics, only pairs with a fill triangle: intersections of the input are not ours). Ids that are no
        // triangle are skipped.
        internal static bool FillIsSound(DMesh3 mesh, int[] fillTriangles)
        {
            List<int> fillList = new List<int>(fillTriangles.Length);
            foreach (int tid in fillTriangles)
                if (mesh.IsTriangle(tid))
                    fillList.Add(tid);
            HashSet<int> fill = new HashSet<int>(fillList);
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            List<Index2i> seam = new List<Index2i>();       // (fill triangle, input triangle)
            foreach (int tid in fillList) {
                Index3i t = mesh.GetTriangle(tid);
                for (int j = 0; j < 3; ++j) {
                    Vector3d v = mesh.GetVertex(t[j]);
                    if (is_finite(v.x) == false || is_finite(v.y) == false || is_finite(v.z) == false)
                        return false;
                    box.Contain(v);
                }
                Index3i te = mesh.GetTriEdges(tid);
                for (int j = 0; j < 3; ++j) {
                    Index2i et = mesh.GetEdgeT(te[j]);
                    int other = (et.a == tid) ? et.b : et.a;
                    if (other == DMesh3.InvalidID || fill.Contains(other))
                        continue;
                    seam.Add(new Index2i(tid, other));
                }
            }

            // the sharpest dihedral of the input at the seam (between its triangles next to the seam and their neighbours)
            double inputSharpest = 0;
            HashSet<int> seen = new HashSet<int>();
            foreach (Index2i pair in seam) {
                if (seen.Add(pair.b) == false)
                    continue;
                Index3i oe = mesh.GetTriEdges(pair.b);
                for (int j = 0; j < 3; ++j) {
                    Index2i et = mesh.GetEdgeT(oe[j]);
                    if (et.b == DMesh3.InvalidID || fill.Contains(et.a) || fill.Contains(et.b))
                        continue;
                    double ang = LiepaHoleFill.NormalAngleR(LiepaHoleFill.UnitTriNormal(mesh, et.a), LiepaHoleFill.UnitTriNormal(mesh, et.b)) * MathUtil.Rad2Deg;
                    if (ang > inputSharpest) inputSharpest = ang;
                }
            }
            double limit = Math.Min(Math.Max(MaxSeamAngleDeg, inputSharpest + SeamMarginDeg), 180 - SeamMarginDeg / 2);
            foreach (Index2i pair in seam)
                if (LiepaHoleFill.NormalAngleR(LiepaHoleFill.UnitTriNormal(mesh, pair.a), LiepaHoleFill.UnitTriNormal(mesh, pair.b)) * MathUtil.Rad2Deg > limit)
                    return false;

            return !FillIntersectsMesh(mesh, fillList);
        }

        // true if a triangle of fillTriangles intersects another triangle of the mesh or one another (exact test of
        // MeshRepairMetrics; only pairs with a fill triangle count: intersections of the input are not ours). Ids that are no
        // triangle are skipped. crossings (if given) gets all these pairs, the fill triangle first
        internal static bool FillIntersectsMesh(DMesh3 mesh, IEnumerable<int> fillTriangles, List<Index2i> crossings = null)
        {
            List<int> fillList = new List<int>();
            foreach (int tid in fillTriangles)
                if (mesh.IsTriangle(tid))
                    fillList.Add(tid);
            HashSet<int> fill = new HashSet<int>(fillList);
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (int tid in fillList) {
                Index3i t = mesh.GetTriangle(tid);
                for (int j = 0; j < 3; ++j) {
                    Vector3d v = mesh.GetVertex(t[j]);
                    if (is_finite(v.x) == false || is_finite(v.y) == false || is_finite(v.z) == false)
                        return true;
                    box.Contain(v);
                }
            }
            DSubmesh3 sub = new DSubmesh3(mesh) { ComputeTriMaps = true };
            sub.Compute(FillAndSurroundings(mesh, fillList, fill, box));
            if (crossings == null)
                return MeshRepairMetrics.HasIntersectionWith(sub.SubMesh, st => fill.Contains(sub.MapTriangleToBaseMesh(st)));
            foreach (Index2i p in MeshRepairMetrics.IntersectionPairsWith(sub.SubMesh, st => fill.Contains(sub.MapTriangleToBaseMesh(st)))) {
                int a = sub.MapTriangleToBaseMesh(p.a), b = sub.MapTriangleToBaseMesh(p.b);
                crossings.Add(fill.Contains(a) ? new Index2i(a, b) : new Index2i(b, a));
            }
            return crossings.Count > 0;
        }


        // the triangles of the fill, then the other triangles that may touch the box, ascending
        internal static List<int> FillAndSurroundings(DMesh3 mesh, IEnumerable<int> fillList, HashSet<int> fill, AxisAlignedBox3d box)
        {
            List<int> near = new List<int>(fillList);
            Vector3d bmin = box.Min, bmax = box.Max;
            // the scan of all triangles, in chunks of ids (in parallel for a large mesh; the chunks are joined in id order, so the result does not depend on the threads)
            int maxTid = mesh.MaxTriangleID;
            const int Chunk = 16384;
            int chunks = (maxTid + Chunk - 1) / Chunk;
            var found = new List<int>[chunks];
            Action<int> scan = (c) => {
                List<int> local = null;
                int end = Math.Min(maxTid, (c + 1) * Chunk);
                for (int tid = c * Chunk; tid < end; ++tid) {
                    if (!mesh.IsTriangle(tid))
                        continue;
                    Index3i t = mesh.GetTriangle(tid);
                    Vector3d p = mesh.GetVertex(t.a), q = mesh.GetVertex(t.b), r = mesh.GetVertex(t.c);
                    // the cheap rejections first, on the coordinates of the three corners (no box objects): a triangle whose three corners all lie beyond
                    // one face of the fill's box cannot touch it (a NaN corner compares false and goes on to the exact test, which rejects it)
                    if (p.x < bmin.x && q.x < bmin.x && r.x < bmin.x) continue;
                    if (p.x > bmax.x && q.x > bmax.x && r.x > bmax.x) continue;
                    if (p.y < bmin.y && q.y < bmin.y && r.y < bmin.y) continue;
                    if (p.y > bmax.y && q.y > bmax.y && r.y > bmax.y) continue;
                    if (p.z < bmin.z && q.z < bmin.z && r.z < bmin.z) continue;
                    if (p.z > bmax.z && q.z > bmax.z && r.z > bmax.z) continue;
                    // (an input triangle with a non-finite vertex cannot be judged; the exact test rejects it)
                    if (!is_finite(p.x + p.y + p.z + q.x + q.y + q.z + r.x + r.y + r.z))
                        continue;
                    if (fill.Contains(tid))      // (the fill triangles are in near already; the hash lookup only for the few that pass the box)
                        continue;
                    (local ?? (local = new List<int>())).Add(tid);
                }
                found[c] = local;
            };
            if (chunks > 4)
                gParallel.ForRange(chunks, scan);
            else
                for (int c = 0; c < chunks; ++c) scan(c);
            for (int c = 0; c < chunks; ++c)
                if (found[c] != null) near.AddRange(found[c]);
            return near;
        }

        // boxes that overlap or touch (AxisAlignedBox3d.Intersects is open: flat triangles of one plane, as in axis-aligned CAD models, have
        // boxes of zero thickness that it never meets, and triangles that touch at a box face would be missed: #2657)
        internal static bool BoxesTouch(AxisAlignedBox3d a, AxisAlignedBox3d b)
        {
            return !(b.Max.x < a.Min.x || b.Min.x > a.Max.x || b.Max.y < a.Min.y || b.Min.y > a.Max.y || b.Max.z < a.Min.z || b.Min.z > a.Max.z);
        }

        static bool is_finite(double x) { return double.IsNaN(x) == false && double.IsInfinity(x) == false; }

        // reopen the hole: the seam edges are constrained in the remeshing, so the boundary loop is as before the fill
        void undo_fill()
        {
            foreach (int tid in FillTriangles)
                if (Mesh.IsTriangle(tid))
                    Mesh.RemoveTriangle(tid, true, false);
        }

        // the most triangles that a fill checked by the last Apply() had (for tests of the cost)
        internal int MostTriangles;
        internal long RemeshWork;           // (and the sum of the triangles of all passes of its refinements)
        // the smoothing of this attempt blew the fill up, or its remeshing ran away or would need far too many triangles: declined at once
        bool blownUp;
        // it was declined only because it has LargeFill triangles and cuts the mesh: a fill of fewer triangles can still be sound
        bool largeAndCuts;

        // not with an offset, whose fill is meant to leave the surface, and not where the caller sets up the remeshing, eg with other edge lengths
        bool ends_early => OffsetDistance <= 0 && ConfigureRemesherF == null;

        const double BlownUpArea = 10;
        const double BlownUpAreaAnyway = 50;
        const double BlownUpTriangles = 10000;

        // The smoothing continues the slope of the two rings of triangles around the hole into the fill. Where those are steep and jagged, eg at
        // a hole cut through a detailed model, the fill can swell to hundreds of times its area, far through the rest of the mesh, and the
        // remeshing then makes up to millions of triangles of a fill that the check declines (#4081). True if the fill would get more than
        // BlownUpTriangles triangles, and grew more than BlownUpArea times and cuts the mesh as it is, or grew more than BlownUpAreaAnyway times.
        bool blows_up(MeshFaceSelection tris, double areaBefore, double targetEdgeLength)
        {
            double area = area_of(tris);
            if (isTrial) {
                TrialSize = tris.Count;
                trialCuts = (area >= FarSwollen * areaBefore && area > FarSwollenTriangles * triangle_area(targetEdgeLength / TrialEdges))
                    || (area >= TrialGrowth * areaBefore && fill_cuts_mesh(tris.ToArray()));
                return true;
            }
            // the coarse trial struck, the flat triangulation was no way out, and this very large fill swells as far: its remeshing took up to 2.4 million
            // triangles for nothing. (Smaller ones are made: a balloon of 52,000 triangles in an open horn was sound.
            // Only what this remeshing makes counts: a coarse fill is refined to the asked length after the check, so there is nothing to save.)
            if (struck && area >= FarSwollen * areaBefore && area > StruckTriangles * triangle_area(targetEdgeLength))
                return true;
            // a large smoothed fill that cuts the mesh was never sound after the remeshing either (0 of 334 on real models), which can make five times the triangles
            // (a coarse fill that is refined afterwards gets the triangles of the asked length)
            if (!(area > BlownUpArea * areaBefore && area > BlownUpTriangles * triangle_area(refine ? Math.Min(targetEdgeLength, TargetEdgeLength) : targetEdgeLength)))
                return largeAndCuts = tris.Count >= LargeFill && fill_cuts_mesh(tris.ToArray());
            return area > BlownUpAreaAnyway * areaBefore || fill_cuts_mesh(tris.ToArray());
        }

        // With an offset nearly all early ends are off, as a fill that cuts the mesh before its remeshing can be sound after it. A large lifted region was remeshed
        // through up to 4 million triangles and then mostly declined, after up to 11 minutes (#4081). So its remeshing ends where the mesh grows beyond
        // OffsetMaxTriangles (the number of the remeshed surroundings) and beyond OffsetHoleShares times what the hole needs: a fixed number alone refused
        // right fills of holes with many rim edges
        internal int OffsetMaxTriangles = 200000;       // (a field for the tests)
        internal double OffsetHoleShares = 10;          // and this many times the triangles of the hole and of a wall of OffsetDistance on its rim (for the tests)
        internal double OffsetLimit { get; private set; }   // of this Apply(), set with the rim
        internal int EndedRemeshings;                   // remeshings of the last Apply() that the limit ended (for the tests)
        internal int PeakTriangles;         // the most triangles a remeshing of the last Apply() with an offset had (for tests)
        bool grewTooLarge;
        // OffsetMaxTriangles, or more for a hole that needs more: a hole of many rim edges is filled by more than that
        double offset_limit()
        {
            double around = 0;
            for (int i = 0; i < rim.Length; ++i)
                around += rim[i].Distance(rim[(i + 1) % rim.Length]);
            double ofTheHole = OffsetHoleShares * (triangles_in_a_circle(around) + around * Math.Abs(OffsetDistance) / triangle_area(TargetEdgeLength));
            return ofTheHole > OffsetMaxTriangles ? ofTheHole : OffsetMaxTriangles;     // (not Math.Max: NaN)
        }
        bool too_large(RegionRemesher remesh)
        {
            if (!(OffsetDistance > 0) || ConfigureRemesherF != null) return false;
            PeakTriangles = Math.Max(PeakTriangles, remesh.Mesh.TriangleCount);
            if (remesh.Mesh.TriangleCount <= OffsetLimit) return false;
            grewTooLarge = blownUp = true;
            ++EndedRemeshings;
            return true;
        }

        const double OvershootArea = 5;
        internal double OvershootTriangles = 50000;         // (a field for the tests)
        internal double SurroundingsTriangles = 200000, StruckSurroundings = 50000;     // (fields for the tests)
        const double SurroundingsShare = 100;

        // The last way of KeepSurroundings remeshes two rings of triangles around the hole to the edge length of the hole. Next to a tiny hole
        // between large triangles that can be billions of triangles (#4081). True if it needs more than SurroundingsTriangles, more than
        // SurroundingsShare times those of the hole itself. Also for more than StruckSurroundings where the trial inside the hole struck, and the same trial with
        // the surroundings strikes too (804,000 triangles were made for one such fill)
        bool needs_too_many(EdgeLoop useLoop, int[] first, MeshFaceSelection tris, double targetEdgeLength)
        {
            if (!(RemeshBeforeSmooth || RemeshAfterSmooth) || !ends_early)
                return false;
            double area = area_of(tris), hole = 0;
            foreach (int tid in first)
                if (Mesh.IsTriangle(tid)) hole += Mesh.GetTriArea(tid);
            if (area > SurroundingsTriangles * triangle_area(targetEdgeLength) && area > SurroundingsShare * hole)
                return true;
            return insideStruck && area > StruckSurroundings * triangle_area(targetEdgeLength) && trial_strikes(useLoop, targetEdgeLength, first);
        }

        // KeepSurroundings = false: a fine fill, with triangles around the hole that are far larger than its own. The smoothing gives those up too, which makes the gap
        // several times wider: the fill of a coarse ball lay twice as far from the lost surface as the one inside the hole (0.29 and 0.15 of the radius). On real models
        // it was sound for 1 of 386 holes, after up to minutes of remeshing (#4081). So the fill inside the hole comes first here, as with KeepSurroundings = true.
        // (Not without FallBackToConstrained, which forbids that fill, and only where all steps are made.)
        bool fineBesideLarge;
        internal double LargeAroundTriangles = BlownUpTriangles;    // (a field for the tests)
        const double LargeAroundEdges = 8;
        bool fine_beside_large(MeshFaceSelection tris, double targetEdgeLength)
        {
            if (isTrial || !(FallBackToConstrained && RemeshBeforeSmooth && RemeshAfterSmooth && EnableLaplacianSmooth && InitialRemeshPasses > 0 && ends_early)) return false;
            if (!(area_of(tris) > LargeAroundTriangles * triangle_area(targetEdgeLength))) return false;
            foreach (int tid in tris) {
                Index3i t = Mesh.GetTriangle(tid);
                for (int j = 0; j < 3; ++j)
                    if (Mesh.GetVertex(t[j]).Distance(Mesh.GetVertex(t[(j + 1) % 3])) > LargeAroundEdges * targetEdgeLength) return true;
            }
            return false;
        }

        // The remeshing of the hole with its surroundings can fall into needles that it splits on and on, eg around a small hole in a long thin
        // cylinder, which its smoothing pulls together (448,000 triangles where the area needs 6,000, #4081). True for more than
        // BlownUpTriangles triangles, and more than BlownUpArea times those that the area needs. (77 of 77 such fills were declined at the end.)
        // The hole alone does it too, where its rim has edges of very different lengths: 962,000 triangles on the way to 47,000. There for OvershootArea times and
        // more than OvershootTriangles, as the flat triangulation comes next then: for small fills another length may still be sound. (Sound fills made
        // up to 3.9 times the needed triangles above that number, up to 5.5 times below it.)
        static bool runs_away(DMesh3 part, double targetEdgeLength, double most, double times)
        {
            if (part.TriangleCount <= most)
                return false;
            double area = 0;
            foreach (int tid in part.TriangleIndices()) area += part.GetTriArea(tid);
            return part.TriangleCount * triangle_area(targetEdgeLength) > times * area;
        }

        // the equilateral triangle
        static double triangle_area(double edgeLength) => 0.25 * Math.Sqrt(3) * edgeLength * edgeLength;

        // a remeshing lost a part of the rim of its region, so that the mesh has an opening there: no attempt with it is taken
        bool torn;

        // RegionRemesher fixes the edges between its region and the rest of the mesh, but not those at an opening of the mesh in the region (one
        // next to the hole that is filled). With free edges there the passes wear the surface away from that opening on: 3 edges became 39 (#4178)
        static void keep_other_openings(RegionRemesher remesh)
        {
            remesh.KeepOpeningVertices = true;
            foreach (int eid in remesh.Region.BaseBoundaryE) {
                Index2i ev = remesh.Region.MapVerticesToSubmesh(remesh.BaseMesh.GetEdgeV(eid));
                remesh.Constraints.SetOrUpdateEdgeConstraint(remesh.Mesh.FindEdge(ev.a, ev.b), EdgeConstraint.FullyConstrained);
                remesh.Constraints.SetOrUpdateVertexConstraint(ev.a, VertexConstraint.Pinned);
                remesh.Constraints.SetOrUpdateVertexConstraint(ev.b, VertexConstraint.Pinned);
            }
        }

        // The remeshed region in place of its old triangles. False: a triangle of it did not fit, or it has an open edge that the mesh did not have
        // before: the region came apart from the rest, or another opening changed (a ConfigureRemesherF can take the constraints away)
        bool put_back(RegionRemesher remesh)
        {
            HashSet<int> preserved = null;
            if (newFillVertices != null) {
                preserved = new HashSet<int>(remesh.Region.BaseBorderV);
                if (remesh.KeepOpeningVertices) {
                    foreach (int tid in remesh.CurrentBaseTriangles) {
                        if (!Mesh.IsTriangle(tid)) continue;
                        Index3i edges = Mesh.GetTriEdges(tid);
                        for (int j = 0; j < 3; ++j) {
                            if (!Mesh.IsBoundaryEdge(edges[j])) continue;
                            Index2i ev = Mesh.GetEdgeV(edges[j]);
                            preserved.Add(ev.a); preserved.Add(ev.b);
                        }
                    }
                }
            }
            var open = new HashSet<(Vector3d, Vector3d)>();
            foreach (int eid in remesh.Region.BaseBoundaryE) {
                Index2i ev = Mesh.GetOrientedBoundaryEdgeV(eid);
                open.Add((Mesh.GetVertex(ev.a), Mesh.GetVertex(ev.b)));
            }
            bool ok = remesh.BackPropropagate();
            if (ok == false) {
                // (the new vertices of the triangles that did not fit: they belong to no triangle, so Restore() would not find them)
                foreach (int vid in remesh.Region.SubMesh.VertexIndices()) {
                    int base_vid = remesh.ReinsertSubToBaseMapV[vid];
                    if (Mesh.IsVertex(base_vid) && Mesh.GetVtxEdgeCount(base_vid) == 0)
                        Mesh.RemoveVertex(base_vid);
                }
            } else if (newFillVertices != null && remesh.ReinsertSubToBaseMapV != null) {
                foreach (int vid in remesh.Region.SubMesh.VertexIndices()) {
                    if (!remesh.ReinsertSubToBaseMapV.Contains(vid)) continue;
                    int base_vid = remesh.ReinsertSubToBaseMapV[vid];
                    if (Mesh.IsVertex(base_vid) && !preserved.Contains(base_vid))
                        newFillVertices.Add(base_vid);
                }
            }
            foreach (int tid in remesh.CurrentBaseTriangles) {
                Index3i tri = Mesh.GetTriangle(tid), nbrs = Mesh.GetTriNeighbourTris(tid);
                for (int j = 0; j < 3; ++j)
                    ok = ok && (nbrs[j] != DMesh3.InvalidID || open.Contains((Mesh.GetVertex(tri[j]), Mesh.GetVertex(tri[(j + 1) % 3]))));
            }
            return ok;
        }

        // false: the smoothing blew the fill up, which ends this attempt
        bool smooth(MeshFaceSelection tris, bool preserveSurroundings, double targetEdgeLength)
        {
            if (EnableLaplacianSmooth == false)
                return true;
            double before = area_of(tris);
            if (LaplacianMeshSmoother.TryRegionSmooth(Mesh, tris, 2, 2, preserveSurroundings, 10.0, 0.0, !preserveSurroundings) == false) SmoothingFailed = true;
            if (RemeshAfterSmooth && ends_early && blows_up(tris, before, targetEdgeLength)) {
                blownUp = true;
                FillTriangles = tris.ToArray();
                return false;
            }
            return true;
        }

        double area_of(IEnumerable<int> tris)
        {
            double sum = 0;
            foreach (int tid in tris) sum += Mesh.GetTriArea(tid);
            return sum;
        }

        void smooth_and_remesh_preserve(MeshFaceSelection tris, bool bFinal, double targetEdgeLength)
        {
            if (smooth(tris, true, targetEdgeLength) == false)
                return;

            if (RemeshAfterSmooth) {
                MeshProjectionTarget target = (bFinal) ? MeshProjectionTarget.Auto(Mesh, tris, 5) : null;

                RegionRemesher remesh2 = new RegionRemesher(Mesh, tris) { MinTriangleQuality = 0, SeparateSweeps = false, KeepNarrowGaps = false };
                remesh2.SetTargetEdgeLength(targetEdgeLength);
                remesh2.SmoothSpeedT = 1.0;
                remesh2.SetProjectionTarget(target);
                if (ConfigureRemesherF != null)
                    ConfigureRemesherF(remesh2, false);
                for (int k = 0; k < 10; ++k) {
                    remesh2.BasicRemeshPass();
                    if (too_large(remesh2)) {
                        FillTriangles = tris.ToArray();
                        return;
                    }
                }
                torn |= !put_back(remesh2);

                FillTriangles = remesh2.CurrentBaseTriangles;
            } else {
                FillTriangles = tris.ToArray();
            }
        }



        void smooth_and_remesh(MeshFaceSelection tris, double targetEdgeLength)
        {
            if (smooth(tris, false, targetEdgeLength) == false)
                return;

            if (RemeshAfterSmooth) {
                tris.ExpandToOneRingNeighbours(2);
                tris.LocalOptimize(true, true);
                if (activeSnapshot != null) activeSnapshot.Ensure(tris, SnapshotRings);
                MeshProjectionTarget target = MeshProjectionTarget.Auto(Mesh, tris, 5);

                RegionRemesher remesh2 = new RegionRemesher(Mesh, tris) { MinTriangleQuality = 0, SeparateSweeps = false, KeepNarrowGaps = false };
                keep_other_openings(remesh2);
                remesh2.SetTargetEdgeLength(targetEdgeLength);
                remesh2.SmoothSpeedT = 1.0;
                remesh2.SetProjectionTarget(target);
                if (ConfigureRemesherF != null)
                    ConfigureRemesherF(remesh2, false);
                for (int k = 0; k < 10; ++k) {
                    remesh2.BasicRemeshPass();
                    if (too_large(remesh2)) {
                        FillTriangles = tris.ToArray();
                        return;
                    }
                }
                torn |= !put_back(remesh2);

                FillTriangles = remesh2.CurrentBaseTriangles;
                if (activeSnapshot != null) activeSnapshot.AddOurs(FillTriangles);
            } else {
                FillTriangles = tris.ToArray();
            }
        }









        EdgeLoop select_loop_tris_hint(MeshBoundaryLoops loops)
        {
            HashSet<int> hint_edges = new HashSet<int>();
            foreach ( int tid in BorderHintTris ) {
                if (Mesh.IsTriangle(tid) == false)
                    continue;
                Index3i et = Mesh.GetTriEdges(tid);
                for (int j = 0; j < 3; ++j) {
                    if (Mesh.IsBoundaryEdge(et[j]))
                        hint_edges.Add(et[j]);
                }
            }


            int N = loops.Count;
            int best_loop = -1;
            int max_votes = 0;
            for ( int li = 0; li < N; ++li ) {
                int votes = 0;
                EdgeLoop l = loops[li];
                foreach (int eid in l.Edges) {
                    if (hint_edges.Contains(eid))
                        votes++;
                }
                if ( votes > max_votes ) {
                    best_loop = li;
                    max_votes = votes;
                }
            }

            if (best_loop == -1)
                return null;
            return loops[best_loop];

        }


    }
}
