using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// Cuts a solid with a plane into two closed solids, or says why it cannot. Compute() returns true only for checked halves: each is empty, or closed,
    /// manifold, without degenerate triangles and crossings (MeshRobustRepair.NotCleanReason is ""), or it only touches itself where the exact half does
    /// (HalfKind.SolidWithContacts). The input mesh is not changed.
    ///
    /// Each half is first cut with <see cref="MeshPlaneCut"/> and checked, also its volume against the volume of the input on that side of the plane.
    /// Where a check fails (a plane nearly in a face, through the corners of holes, crossing or nested shells) both are computed again with
    /// <see cref="SolidBooleanPipeline"/> against a box with one face in the plane. So hollow spaces stay hollow, and shells that cross or lie inside each other
    /// facing the same way become one solid (nonzero rule) only then (IsExact); the halves add up to the volume of that solid, else to the signed volume of the input.
    ///
    /// Triangle groups are kept (see CutGroupID). Vertex normals, colors and UVs are kept only while IsExact is false.
    ///
    /// Parts thinner than about 1e-6 of the diagonal of the bounds beside larger ones may be dropped or deformed (the plane beside a face); a layer
    /// of less than 1e-10 may count as empty: it does where its walls, the parts of the input triangles there, are partly degenerate, and the other half
    /// is then computed again only if its own checks fail. Refused are an
    /// input that is not closed, inconsistently oriented or has an inside-out component (also a hollow that breaks through the surface may count as one; repair it first, <see cref="MeshRobustRepair"/>,
    /// or use MeshPlaneCut, which cuts surfaces and checks only its caps), a solid with a mean thickness (twice the volume over the area) below 1e-8 of the diagonal or
    /// a thousand roundings of its coordinates, and a PlaneOrigin so far away that its rounding leaves the plane open. The exact way needs coordinates
    /// between about 2^-200 and 2^200.
    /// </summary>
    public partial class SolidPlaneCut
    {
        /// <summary> the outcome of Compute() </summary>
        public enum CutStatus
        {
            /// <summary> Compute() has not run </summary>
            NotComputed = 0,
            /// <summary> Kept (and Removed, with ComputeRemoved) are set and checked </summary>
            Success = 1,
            /// <summary> no mesh, a coordinate that is not finite, a normal without a direction, or a plane origin too far away </summary>
            InvalidInput = 2,
            /// <summary> the mesh has boundary edges or no triangles: it bounds no solid </summary>
            OpenInput = 3,
            /// <summary> the triangles of the mesh are not consistently oriented, or a component is inside-out </summary>
            InconsistentOrientation = 4,
            /// <summary> neither way gave a right half, or the solid is too thin (see Error) </summary>
            Failed = 5
        }

        /// <summary> what a half is, after Success </summary>
        public enum HalfKind
        {
            /// <summary> not computed </summary>
            None = 0,
            /// <summary> nothing of the solid is on this side </summary>
            Empty = 1,
            /// <summary> a clean solid </summary>
            Solid = 2,
            /// <summary> a solid that touches itself at points or along edges in the plane, with a vertex per part there </summary>
            SolidWithContacts = 3
        }

        // Inputs
        /// <summary> the solid to cut (not changed) </summary>
        public DMesh3 Mesh;
        /// <summary> a point on the plane </summary>
        public Vector3d PlaneOrigin;
        /// <summary> plane normal, of any length: Removed is on the side it points to </summary>
        public Vector3d PlaneNormal;
        /// <summary> also compute Removed (default true). If one half fails, both are null. false: crossing shells on the removed side alone are not noticed, and corners of Kept at the plane can differ by a rounding </summary>
        public bool ComputeRemoved = true;
        /// <summary>
        /// solid parts that Mesh stores with both sides of every triangle (files made for renderers have them, #3729) cancel to nothing in the winding number. true (default): the cut uses a copy
        /// with the side that faces out of each such part, as SolidBooleanPipeline.DoubledPartsMode does. false: Mesh as given
        /// </summary>
        public bool ReadOneSide = true;
        /// <summary> if Mesh has no triangle groups, give them to the halves: 1 (CutGroupID) on the cut faces, 0 elsewhere (default false: the halves have none either). No effect on a mesh with groups </summary>
        public bool TagCutFaces = false;

        // Outputs
        /// <summary> the half on the side the normal points away from (compact, may be empty), or null </summary>
        public DMesh3 Kept { get; private set; }
        /// <summary> the half on the side the normal points to (compact, may be empty), or null </summary>
        public DMesh3 Removed { get; private set; }
        /// <summary> what Kept is </summary>
        public HalfKind KeptKind { get; private set; }
        /// <summary> what Removed is </summary>
        public HalfKind RemovedKind { get; private set; }
        /// <summary> the halves come from the exact boolean (both, so that they add up also where it merged shells; false where one is empty and the other did not need it, nor a shell inside another that faces the same way) </summary>
        public bool IsExact { get; private set; }
        /// <summary>
        /// the cut faces of Kept and Removed are the same triangles, reversed, with the same corners bit for bit (or there is no cut face), so that the halves
        /// leave no gap and their exact union is the solid again. false with ComputeRemoved = false, where a thin layer counts as empty, where IsExact is true, and
        /// in rare cases near the rounding of the coordinates also where it is false: then the faces can differ by a rounding. Where IsExact is true both halves come from the same exact
        /// points (#4407), so most triangles of the cut faces are the same, but some can have other diagonals or be missing on one side
        /// </summary>
        public bool CutFacesMatch { get; private set; }
        /// <summary>
        /// how far a corner of the halves can have moved, beyond the rounding of its coordinates: 0 in nearly all cuts. Where a corner of Mesh lies within about 1e-6 of the diagonal of the
        /// bounds beside the plane, a half can have triangles too narrow for a clean solid. The points of the cut that are that close to each other then become one, also a corner of an earlier
        /// cut face, whose other side no longer fits exactly. A plane through the corner, or farther beside it, avoids that. The largest distance of these points, also of those inside a flat
        /// face, where the solid stays the same. NaN where it is not known: IsExact is true (its coordinates are rounded once more), or Compute() returned false
        /// </summary>
        public double LargestMove { get; private set; } = double.NaN;
        /// <summary> the triangle group of the cut faces in both halves, if Mesh has triangle groups or TagCutFaces is set (else -1, and the cut faces are not marked): one that Mesh does not use. The other triangles keep theirs </summary>
        public int CutGroupID { get; private set; }
        /// <summary> the parts of Mesh that are stored with both sides, or null if there are none. With UnclearSides look at the halves: a solid may be missing in them; with NestedParts a hollow space may be filled </summary>
        public SolidBooleanDoubledInput DoubledInput { get; private set; }
        /// <summary> the outcome </summary>
        public CutStatus Status { get; private set; }
        /// <summary> why it failed, or "" </summary>
        public string Error { get; private set; }

        /// <summary> cut mesh with the plane through origin; Removed is the side normal points to </summary>
        public SolidPlaneCut(DMesh3 mesh, Vector3d origin, Vector3d normal)
        {
            Mesh = mesh;
            PlaneOrigin = origin;
            PlaneNormal = normal;
            reset();
        }

        /// <summary>
        /// Cut mesh with many planes, each cut on its own from the whole mesh: result i is that of
        /// new SolidPlaneCut(mesh, origins[i], normals[i]).Compute(), bit for bit, with its own Status. With at least as many planes as cores the cuts run in
        /// parallel, each on one thread, else one after the other with their own parallel loops. All halves are in memory at the end;
        /// computeRemoved = false leaves out the second ones. The mesh must not change meanwhile.
        /// </summary>
        /// <exception cref="ArgumentNullException">origins or normals is null</exception>
        /// <exception cref="ArgumentException">origins and normals have different lengths</exception>
        /// <exception cref="Exception">an exception thrown by a cut is rethrown after all cuts ran, the one of the lowest index</exception>
        public static SolidPlaneCut[] CutEach(DMesh3 mesh, IReadOnlyList<Vector3d> origins, IReadOnlyList<Vector3d> normals, bool computeRemoved = true)
        {
            if (origins == null)
                throw new ArgumentNullException(nameof(origins));
            if (normals == null)
                throw new ArgumentNullException(nameof(normals));
            if (origins.Count != normals.Count)
                throw new ArgumentException("origins and normals must have the same length", nameof(normals));
            var cuts = new SolidPlaneCut[origins.Count];
            var errors = new Exception[cuts.Length];
            // (what the mesh stores with both sides is the same for every plane)
            var read = new Lazy<DoubledPartsReading>(() => new DoubledPartsReading(mesh, true));
            Action<int> one = (i) => {
                try {
                    cuts[i] = new SolidPlaneCut(mesh, origins[i], normals[i]) { ComputeRemoved = computeRemoved, reading = read };
                    cuts[i].Compute();
                    cuts[i].reading = null;
                    cuts[i].merged = null;      // (kept by a failed cut: not once per plane)
                } catch (Exception e) {
                    errors[i] = e;
                }
            };
            if (cuts.Length >= Environment.ProcessorCount && cuts.Length > 1)
                gParallel.ForRange(cuts.Length, (i) => {
                    // (no parallel loops inside a parallel loop, as in ExactMeshBoolean.IntersectEach)
                    bool serial = gParallel.SerialOnThisThread;
                    gParallel.SerialOnThisThread = true;
                    try {
                        one(i);
                    } finally {
                        gParallel.SerialOnThisThread = serial;
                    }
                });
            else
                for (int i = 0; i < cuts.Length; ++i)
                    one(i);
            foreach (Exception e in errors)
                if (e != null)
                    System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture(e).Throw();
            return cuts;
        }

        void reset()
        {
            Kept = Removed = null;
            KeptSources = RemovedSources = null;
            KeptKind = RemovedKind = HalfKind.None;
            IsExact = false;
            CutFacesMatch = false;
            LargestMove = double.NaN;
            CutGroupID = -1;
            Status = CutStatus.NotComputed;
            Error = "";
            DoubledInput = null;
            MergedProblem = "";
            origin = PlaneOrigin;
            merged = null;
            UsedVanishing = false;
        }

        Lazy<DoubledPartsReading> reading;      // (CutEach: one for all planes)

        /// <summary> compute the halves; true for Status Success </summary>
        public bool Compute()
        {
            reset();
            DMesh3 given = Mesh;
            DoubledPartsReading read = reading != null ? reading.Value : new DoubledPartsReading(given, ReadOneSide);
            DoubledInput = read.Doubled;
            Mesh = without_loose_vertices(read.Mesh);
            if (TrackSources) {
                cutFaces = new Dictionary<DMesh3, List<int>>();
                exactSources = new Dictionary<DMesh3, SourceMap>();
            }
            try {
                bool done = compute();
                if (!done || IsExact)
                    LargestMove = double.NaN;
                if (done && TrackSources) {
                    // (about the mesh as given: reading one side keeps the positions)
                    var tracker = new SourceTracker(given);
                    KeptSources = sources_of(Kept, tracker);
                    if (Removed != null)
                        RemovedSources = sources_of(Removed, tracker);
                }
                return done;
            } finally {
                Mesh = given;
                cutFaces = null;
                exactSources = null;
            }
        }

        // (vertices without triangles are no part of the solid, and may not be finite. The other ids stay)
        static DMesh3 without_loose_vertices(DMesh3 mesh)
        {
            if (mesh == null || !mesh.VertexIndices().Any(vid => mesh.GetVtxEdgeCount(vid) == 0))
                return mesh;
            var used = new DMesh3(mesh);
            MeshEditor.RemoveUnusedVertices(used);
            return used;
        }

        bool compute()
        {
            if (Mesh == null)
                return fail(CutStatus.InvalidInput, "no mesh");
            if (!PlaneOrigin.IsFinite || !PlaneNormal.IsFinite)
                return fail(CutStatus.InvalidInput, "the plane is not finite");
            double m = PlaneNormal.MaxAbs;
            if (m == 0)
                return fail(CutStatus.InvalidInput, "the plane normal is zero");
            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            foreach (int vid in Mesh.VertexIndices()) {
                if (Mesh.GetVtxEdgeCount(vid) == 0)
                    continue;
                Vector3d v = Mesh.GetVertex(vid);
                if (!v.IsFinite)
                    return fail(CutStatus.InvalidInput, "vertex " + vid + " is not finite");
                bounds.Contain(v);
            }
            if (Mesh.TriangleCount == 0 || !Mesh.IsClosed())
                return fail(CutStatus.OpenInput, "the mesh is not closed: weld and repair it first (MeshRobustRepair), or cut the open surface with MeshPlaneCut");
            if (MeshRepairMetrics.InconsistentlyOrientedEdges(Mesh) > 0)
                return fail(CutStatus.InconsistentOrientation, "the triangles are not consistently oriented");

            // (a unit normal stays as it is, so that the fast path is the cut MeshPlaneCut makes)
            Vector3d n = PlaneNormal;
            if (!(Math.Abs(n.LengthSquared - 1) < 1e-12)) {
                n = new Vector3d(n.x / m, n.y / m, n.z / m);
                n /= n.Length;
            }
            if (Mesh.HasTriangleGroups)
                CutGroupID = unused_group();
            else if (TagCutFaces)
                CutGroupID = 1;

            if (!set_origin(n, bounds))
                return fail(CutStatus.InvalidInput, "the plane origin is too far from the mesh to place the plane: give a point of the plane near the mesh");
            double rounding = coordinate_rounding(bounds), thickness = mean_thickness(bounds);
            // a component that faces the wrong way for its nesting: only the exact way decides then. It sees the whole mesh, also for one half, and refuses
            // it if it is inside-out
            bool misoriented = MeshPostRepairCleanup.OrientationFlips(Mesh, null).Count > 0;
            if (!(thickness >= MinThickness * bounds.DiagonalLength && rounding <= 1e-3 * thickness)) {
                // (the volumes of an inside-out mesh may cancel: then that is the reason)
                HalfKind kind;
                if (misoriented && exact_half(n, bounds, false, out kind) == null && Status == CutStatus.InconsistentOrientation)
                    return false;
                if (-thickness >= MinThickness * bounds.DiagonalLength && rounding <= -1e-3 * thickness)
                    return fail(CutStatus.InconsistentOrientation, "the signed volume of the mesh is negative: a component is inside-out");
                return fail(CutStatus.Failed, "the solid is too thin for its size, or for its distance from the origin of the coordinates");
            }

            DMesh3 kept = null, removed = null;
            bool keptVanishes = false;
            // (MeshPlaneCut takes every vertex within 16 roundings as on the plane)
            if (!SkipFastPath && 16 * rounding <= MaxFastMove * bounds.DiagonalLength && !misoriented) {
                fast_halves(n, bounds, out kept, out removed);
                if (kept != null && removed == null && ComputeRemoved) {
                    // (nothing is left of the other half, so the fast one is not combined with one of the exact way)
                    if (vanishes(-n, bounds) && !has_nested_shell())
                        removed = empty_half();
                } else if (kept == null && (keptVanishes = vanishes(n, bounds)) && !has_nested_shell() && (removed = fast_other_half(n, bounds)) != null) {
                    kept = empty_half();
                    if (!ComputeRemoved) {
                        removed = null;
                        LargestMove = 0;
                    }
                }
            }
            if (kept != null && (removed != null || !ComputeRemoved)) {
                KeptKind = kind_of(kept);
                if (ComputeRemoved)
                    RemovedKind = kind_of(removed);
            } else {
                HalfKind keptKind = HalfKind.Empty, removedKind = HalfKind.None;
                keptVanishes = keptVanishes || vanishes(n, bounds);
                // (the other half is computed, also where it is not asked for: the exact way refuses a mesh that is inside-out)
                if (keptVanishes && !ComputeRemoved && exact_half(n, bounds, true, out _) == null)
                    return false;
                kept = keptVanishes ? empty_half() : exact_half(n, bounds, false, out keptKind);
                if (kept == null)
                    return false;
                if (ComputeRemoved && !keptVanishes && vanishes(-n, bounds)) {
                    removed = empty_half();
                    removedKind = HalfKind.Empty;
                } else if (ComputeRemoved && (removed = exact_half(n, bounds, true, out removedKind)) == null)
                    return false;
                KeptKind = keptKind;
                RemovedKind = removedKind;
                IsExact = true;
            }
            merged = null;
            Kept = kept;
            Removed = removed;
            Status = CutStatus.Success;
            return true;
        }

        static HalfKind kind_of(DMesh3 clean)
        {
            return clean.TriangleCount == 0 ? HalfKind.Empty : HalfKind.Solid;
        }

        bool fail(CutStatus status, string error)
        {
            Status = status;
            Error = error;
            return false;
        }

        // (tests) take the exact path always
        internal bool SkipFastPath;

        // the point of the plane that is used: PlaneOrigin, or the one next to the mesh if that is far away
        Vector3d origin;

        // in diagonals of the bounds: the thinnest solid that is cut (mean_thickness)
        const double MinThickness = 1e-8;
        // in diagonals of the bounds: MeshPlaneCut collapses edges on the cut up to this length (RelativeDegenerateEdgeTol)
        const double MaxFastMove = 1e-6;
        // in diagonals of the bounds: the rounding of the exact boolean moves the surface by at most this (ExactMeshBoolean.RoundingMaxDisplacement)
        const double MaxExactMove = 1e-5;

        static double coordinate_rounding(AxisAlignedBox3d bounds)
        {
            return MathUtil.Epsilon * Math.Max(bounds.Min.MaxAbs, bounds.Max.MaxAbs);
        }

        // sets origin; false if the rounding of the distance to a far PlaneOrigin leaves open where the plane meets the mesh
        bool set_origin(Vector3d n, AxisAlignedBox3d bounds)
        {
            origin = PlaneOrigin;
            double d = bounds.DiagonalLength;
            int axis = axis_of(n);
            Vector3d center = bounds.Center, delta = center - PlaneOrigin;
            if (delta.MaxAbs <= 4 * d)
                return true;
            double height = delta.Dot(n);
            double error = 4 * MathUtil.Epsilon * (Math.Abs(delta.x * n.x) + Math.Abs(delta.y * n.y) + Math.Abs(delta.z * n.z));
            if (!(error <= 1e-6 * d || Math.Abs(height) - error > d))
                return false;
            // (a plane that misses the bounds: any on its side does, and one near the mesh keeps its resolution)
            origin = center - Math.Max(-2 * d, Math.Min(2 * d, height)) * n;
            if (axis >= 0 && Math.Abs(height) < 2 * d)
                origin[axis] = PlaneOrigin[axis];
            return true;
        }

        // the axis that n is parallel to (0, 1, 2), or -1
        static int axis_of(Vector3d n)
        {
            return n.y == 0 && n.z == 0 ? 0 : n.x == 0 && n.z == 0 ? 1 : n.x == 0 && n.y == 0 ? 2 : -1;
        }

        // the first triangle group above all of the mesh, or, if there is none, an unused one
        int unused_group()
        {
            int max = -1;
            foreach (int tid in Mesh.TriangleIndices())
                max = Math.Max(max, Mesh.GetTriangleGroup(tid));
            if (max < int.MaxValue)
                return max + 1;
            var used = new HashSet<int>();
            foreach (int tid in Mesh.TriangleIndices())
                used.Add(Mesh.GetTriangleGroup(tid));
            int g = 0;
            while (used.Contains(g))
                ++g;
            return g;
        }

        // twice the volume over the area: the thickness of a plate
        double mean_thickness(AxisAlignedBox3d bounds)
        {
            Vector3d c = bounds.Center;
            double d = bounds.DiagonalLength, volume = 0, area = 0;
            foreach (int tid in Mesh.TriangleIndices())
                add_triangle(Mesh, tid, c, d, ref volume, ref area);
            return d * (2.0 / 3.0) * volume / area;
        }

        // adds six times the signed volume seen from c and twice the area, in units of d
        static void add_triangle(DMesh3 mesh, int tid, Vector3d c, double d, ref double volume, ref double area)
        {
            Index3i t = mesh.GetTriangle(tid);
            Vector3d p = (mesh.GetVertex(t.a) - c) / d, q = (mesh.GetVertex(t.b) - c) / d, r = (mesh.GetVertex(t.c) - c) / d;
            volume += p.Dot(q.Cross(r));
            area += (q - p).Cross(r - p).Length;
        }

        // both halves from MeshPlaneCut (fast_try), or null where a half is not right or not asked for. First with every corner where it is. Where a half is then
        // not clean, again without the short edges of the cut: MeshPlaneCut collapses them, which moves corners, also those of an earlier cut (#3922, LargestMove)
        void fast_halves(Vector3d n, AxisAlignedBox3d bounds, out DMesh3 kept, out DMesh3 removed)
        {
            kept = removed = null;
            foreach (bool collapse in new[] { false, true }) {
                bool moved = fast_try(n, bounds, true, collapse, out DMesh3 a, out DMesh3 b, out bool shortEdges, out double move);
                // (a corner that is moved onto the plane can fold a triangle that is nearly in it: again with the corners where they are)
                if (moved && (a == null || (b == null && ComputeRemoved))) {
                    fast_try(n, bounds, false, collapse, out DMesh3 aAgain, out DMesh3 bAgain, out _, out double moveAgain);
                    if (a == null || bAgain != null) {
                        a = aAgain;
                        b = bAgain;
                        move = moveAgain;
                    }
                }
                if (kept == null || b != null) {
                    kept = a;
                    removed = b;
                    LargestMove = move;
                }
                if (!shortEdges || (kept != null && (removed != null || !ComputeRemoved)))
                    break;
            }
        }

        // the half on the side n points to alone, beside a layer that vanishes: there the plane is so near a face that short edges are always joined
        DMesh3 fast_other_half(Vector3d n, AxisAlignedBox3d bounds)
        {
            DMesh3 half = fast_half(-n, bounds, null, true, true, out MeshPlaneCut cut) ?? fast_half(-n, bounds, null, false, true, out cut);
            LargestMove = cut.LargestCollapseMove;
            return half;
        }

        // both halves from MeshPlaneCut, with one cut face (CutFacesMatch), or with one each where that does not fit; null where a half is not right or not
        // asked for. True if a corner of Mesh was moved onto the plane (snap). shortEdges: collapse makes a difference. move: the largest one it made
        bool fast_try(Vector3d n, AxisAlignedBox3d bounds, bool snap, bool collapse, out DMesh3 kept, out DMesh3 removed, out bool shortEdges, out double move)
        {
            removed = null;
            kept = fast_half(n, bounds, null, snap, collapse, out MeshPlaneCut cut);
            shortEdges = cut.HasShortCutEdges;
            move = cut.LargestCollapseMove;
            if (kept != null && ComputeRemoved) {
                removed = fast_half(-n, bounds, cut, snap, collapse, out MeshPlaneCut other);
                CutFacesMatch = removed != null;
                if (removed == null)
                    removed = fast_half(-n, bounds, null, snap, collapse, out other);
                shortEdges |= other.HasShortCutEdges;
                move = Math.Max(move, other.LargestCollapseMove);
            }
            return cut.SnappedVertices;
        }

        // the checked result of MeshPlaneCut, or null
        // (other: the cut of the other half, whose cut face this half gets too, or null. snap: MeshPlaneCut.SnapVerticesOnPlane, collapse: CollapseDegenerateEdgesOnCut)
        DMesh3 fast_half(Vector3d n, AxisAlignedBox3d bounds, MeshPlaneCut other, bool snap, bool collapse, out MeshPlaneCut cut)
        {
            var mesh = new DMesh3(Mesh);
            cut = new MeshPlaneCut(mesh, origin, n) { SnapVerticesOnPlane = snap, CollapseDegenerateEdgesOnCut = collapse };
            try {
                cut.Cut();
                if (CutGroupID >= 0)
                    mesh.EnableTriangleGroups(0);
            } catch (Exception) {      // (an edge that cannot be split)
                return null;
            }
            if (cut.CutLoopsFailed || cut.FoundOpenSpans || !(other == null ? cut.FillHoles(Math.Max(CutGroupID, 0)) : cut.FillHolesLike(other, Math.Max(CutGroupID, 0))))
                return null;
            if (mesh.TriangleCount > 0 && MeshRobustRepair.NotCleanReason(mesh) != "")
                return null;
            if (!has_volume_of_side(mesh, n, bounds))
                return null;
            var half = new DMesh3(mesh, true);
            if (TrackSources)
                cutFaces[half] = cut_face_ids(mesh, cut);
            return half;
        }

        // in diagonals of the bounds: a part that reaches less far over the plane can vanish (vanishes); in squared diagonals, the area of a wall of it along an edge as long as the diagonal
        const double MaxVanishingDepth = 1e-10;
        // in squared diagonals: the area below which a triangle is degenerate (NotCleanReason, ExactMeshBoolean.RoundingDegenerateArea)
        const double DegenerateArea = 1e-12;

        // (tests) no shortcut for a part that vanishes; whether the last Compute() took it
        internal bool SkipVanishing, UsedVanishing;

        DMesh3 empty_half()
        {
            var empty = DMesh3.WithoutNormals();
            if (CutGroupID >= 0)
                empty.EnableTriangleGroups();
            return empty;
        }

        // True if the part of the solid on the side n points away from is a layer without a meaning at this size: it reaches at most MaxVanishingDepth over
        // the plane, and each of its pieces is joined to the plane by parts of input triangles that are degenerate (beside them only by parts as narrow as
        // the layer: along a long edge these are a little above the limit). The fast way refuses it for these walls. The exact
        // boolean took it apart edge by edge, for most of the time of the cut, and left nothing, a flat remainder that is clean but has another shape than
        // the layer, or a refusal (#3366). So it counts as empty at once. A flat roof that leaves the plane without such walls is not this case: it can be a solid, in both ways
        bool vanishes(Vector3d n, AxisAlignedBox3d bounds)
        {
            double d = bounds.DiagonalLength;
            if (SkipVanishing || !(d > 0))
                return false;
            var height = new double[Mesh.MaxVertexID];
            foreach (int vid in Mesh.VertexIndices()) {
                if (Mesh.GetVtxEdgeCount(vid) == 0)
                    continue;
                height[vid] = (Mesh.GetVertex(vid) - origin).Dot(n) / d;
                if (!(height[vid] >= -MaxVanishingDepth))
                    return false;
            }
            var layer = new HashSet<int>();         // the triangles over the plane, not yet reached from a degenerate wall
            var reached = new Stack<int>();
            foreach (int tid in Mesh.TriangleIndices()) {
                Index3i t = Mesh.GetTriangle(tid);
                double a = height[t.a], b = height[t.b], c = height[t.c];
                if (Math.Min(a, Math.Min(b, c)) >= 0)
                    continue;
                if (Math.Max(a, Math.Max(b, c)) < 0) {
                    layer.Add(tid);
                    continue;
                }
                double area = area_below(tid, a, b, c, d);
                if (!(area < MaxVanishingDepth))
                    return false;
                if (area < DegenerateArea)
                    reached.Push(tid);
                else
                    layer.Add(tid);
            }
            if (reached.Count == 0)
                return false;
            while (reached.Count > 0) {
                Index3i next = Mesh.GetTriNeighbourTris(reached.Pop());
                for (int j = 0; j < 3; ++j)
                    if (layer.Remove(next[j]))
                        reached.Push(next[j]);
            }
            return UsedVanishing = layer.Count == 0 && has_volume_of_side(empty_half(), n, bounds, MaxExactMove, 1e-2);
        }

        // a shell lies inside another that faces the same way: the exact way merges them. (the mesh is not misoriented by the nonzero rule here, so what
        // the parity rule would turn over is such a shell)
        bool has_nested_shell()
        {
            return MeshPostRepairCleanup.FindInvertedComponents(Mesh).Count > 0;
        }

        // the area of the part of a triangle with negative heights a, b, c of its corners, in squared diagonals
        double area_below(int tid, double a, double b, double c, double d)
        {
            Index3i t = Mesh.GetTriangle(tid);
            Vector3d p = Mesh.GetVertex(t.a), u = (Mesh.GetVertex(t.b) - p) / d, v = (Mesh.GetVertex(t.c) - p) / d;
            double area = 0.5 * u.Cross(v).Length;
            int below = (a < 0 ? 1 : 0) + (b < 0 ? 1 : 0) + (c < 0 ? 1 : 0);
            if (below == 2 && Math.Max(a, Math.Max(b, c)) == 0)
                return area;
            // (the corner alone on its side cuts off the share of its two edges)
            double alone = below == 1 ? Math.Min(a, Math.Min(b, c)) : Math.Max(a, Math.Max(b, c)), share = 1;
            bool skipped = false;
            for (int j = 0; j < 3; ++j) {
                double h = j == 0 ? a : j == 1 ? b : c;
                if (h == alone && !skipped)
                    skipped = true;
                else
                    share *= alone / (alone - h);
            }
            return area * (below == 1 ? share : 1 - share);
        }

        // the part of the solid on the side n points away from, or the other one, or null (Status and Error are set). Both are cut with the same box: a second box would have
        // corners rounded for itself, so that the cut faces of the halves would nearly coincide (#4407)
        DMesh3 exact_half(Vector3d n, AxisAlignedBox3d bounds, bool other, out HalfKind kind)
        {
            kind = HalfKind.None;
            DMesh3 box = half_space_box(n, bounds);
            if (box == null) {
                fail(CutStatus.Failed, "the size of the mesh is zero or too large for the exact cut");
                return null;
            }
            // (compute() has read Mesh already, and the checks below compare with it)
            var op = new SolidBooleanPipeline(Mesh, box, other ? ExactMeshBoolean.Operations.Difference : ExactMeshBoolean.Operations.Intersection) { DoubledPartsMode = SolidBooleanPipeline.DoubledPartsModes.Report, RepairOnRefusal = false };
            if (CutGroupID >= 0) {
                op.PreserveTriangleGroups = true;
                op.GroupOffsets = new int[] { 0, CutGroupID };
            }
            op.TrackSources = TrackSources;
            if (!op.Compute()) {
                CutStatus status = CutStatus.Failed;
                if (op.Status == SolidBooleanPipeline.PipelineStatus.OpenInput)
                    status = CutStatus.OpenInput;
                else if (op.Status == SolidBooleanPipeline.PipelineStatus.InsideOutInput || op.Status == SolidBooleanPipeline.PipelineStatus.InconsistentOrientation)
                    status = CutStatus.InconsistentOrientation;
                fail(status, op.Status + ": " + op.Error);
                return null;
            }
            if (op.Result.TriangleCount == 0)
                kind = HalfKind.Empty;
            else if (op.Report.Clean)
                kind = HalfKind.Solid;
            else if (op.Report.OnlyContacts)
                kind = HalfKind.SolidWithContacts;
            else {
                fail(CutStatus.Failed, "the result is not clean: " + op.Report.NotCleanReason);
                return null;
            }
            if (other)
                n = -n;
            if (!is_in_bounds(op.Result, n, bounds)
                    || !(has_volume_of_side(op.Result, n, bounds, MaxExactMove, 1e-2) || has_volume_of_merged(op.Result, n, bounds))) {
                kind = HalfKind.None;
                fail(CutStatus.Failed, "the rounding of the result changed its shape" + MergedProblem);
                return null;
            }
            if (TrackSources)
                exactSources[op.Result] = op.Sources;
            return op.Result;
        }

        // the mesh with crossing shells and shells inside others merged, computed where the signed volume of Mesh is not the volume of the solid
        DMesh3 merged;

        // why the last has_volume_of_merged had no mesh to compare with, else ""
        internal string MergedProblem = "";

        internal bool has_volume_of_merged(DMesh3 half, Vector3d n, AxisAlignedBox3d bounds)
        {
            MergedProblem = "";
            if (merged == null) {
                string why;
                try {
                    merged = ExactMeshBoolean.Resolve(Mesh, out ExactMeshBoolean run);
                    why = run.Error;
                } catch (Exception e) {
                    why = e.Message;
                }
                if (merged == null) {
                    MergedProblem = "; the merged solid to compare the volume with could not be computed: " + why;
                    return false;
                }
            }
            return volumes_agree(merged, half, n, bounds, MaxExactMove, 1e-2);
        }

        // no vertex of an exact half lies out of the bounds or over the plane by more than the rounding may move it, or by much of the thickness
        internal bool is_in_bounds(DMesh3 half, Vector3d n, AxisAlignedBox3d bounds)
        {
            double move = Math.Min(MaxExactMove * bounds.DiagonalLength, 1e-2 * mean_thickness(bounds)) + 4 * coordinate_rounding(bounds);
            AxisAlignedBox3d around = bounds;
            around.Expand(move);
            foreach (int vid in half.VertexIndices()) {
                Vector3d v = half.GetVertex(vid);
                if (!around.Contains(v) || (v - origin).Dot(n) > move)
                    return false;
            }
            return true;
        }

        // a box around the part of the bounds on the kept side, one face in the plane; null if it leaves the range of double
        DMesh3 half_space_box(Vector3d n, AxisAlignedBox3d bounds)
        {
            double d = bounds.DiagonalLength;
            if (!(d > 0))
                return null;
            Vector3d center = bounds.Center;
            double height = (center - origin).Dot(n);
            height = Math.Max(-2 * d, Math.Min(2 * d, height));
            Vector3d c = center - height * n, x = Vector3d.Zero, y = Vector3d.Zero;
            Vector3d.ComputeOrthogonalComplement(1, n, ref x, ref y);
            double half = 2 * d, depth = 4 * d;
            int axis = axis_of(n);
            var box = DMesh3.WithoutNormals();
            if (CutGroupID >= 0)
                box.EnableTriangleGroups();
            for (int k = 0; k < 2; ++k) {
                for (int i = 0; i < 4; ++i) {
                    Vector3d p = c + (i == 0 || i == 3 ? -half : half) * x + (i < 2 ? -half : half) * y - (k == 0 ? depth : 0) * n;
                    // (the coordinate of a plane across an axis without a rounding, so that the cut face lies in the plane; origin is at most 4 d from the center)
                    if (k == 1 && axis >= 0)
                        p[axis] = origin[axis];
                    if (!p.IsFinite)
                        return null;
                    box.AppendVertex(p);
                }
            }
            box.AppendTriangle(4, 5, 6, 0);
            box.AppendTriangle(4, 6, 7, 0);
            box.AppendTriangle(0, 2, 1, 0);
            box.AppendTriangle(0, 3, 2, 0);
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                box.AppendTriangle(i, j, j + 4, 0);
                box.AppendTriangle(i, j + 4, i + 4, 0);
            }
            if (x.Cross(y).Dot(n) < 0)
                box.ReverseOrientation();
            return box;
        }

        // The volumes are sums over the triangles of the signed volumes seen from the point of the plane next to the center of the bounds: the cut face lies
        // in the plane and adds nothing, so the input side needs only its own triangles, clipped at the plane. A result vertex moves by at most
        // move (in diagonals) and the rounding of its coordinates, so the volume by at most that times the area. On a thin solid that is much of the
        // volume, so the part for move is also at most 3 share of the volume of the solid.
        internal bool has_volume_of_side(DMesh3 result, Vector3d n, AxisAlignedBox3d bounds, double move = MaxFastMove, double share = 1e-6)
        {
            return volumes_agree(Mesh, result, n, bounds, move, share);
        }

        bool volumes_agree(DMesh3 solid, DMesh3 result, Vector3d n, AxisAlignedBox3d bounds, double move, double share)
        {
            double d = bounds.DiagonalLength;
            Vector3d center = bounds.Center;
            Vector3d o = center - (center - origin).Dot(n) * n;
            if (!(d > 0) || !o.IsFinite)
                return false;
            double want = 0, whole = 0, area = 0, got = 0, unused = 0;
            var q = new Vector3d[4];
            foreach (int tid in solid.TriangleIndices()) {
                add_triangle(solid, tid, o, d, ref whole, ref area);
                Index3i t = solid.GetTriangle(tid);
                Vector3d a = (solid.GetVertex(t.a) - o) / d, b = (solid.GetVertex(t.b) - o) / d, c = (solid.GetVertex(t.c) - o) / d;
                int k = 0;
                clip_edge(a, b, n, q, ref k);
                clip_edge(b, c, n, q, ref k);
                clip_edge(c, a, n, q, ref k);
                for (int j = 2; j < k; ++j)
                    want += q[0].Dot(q[j - 1].Cross(q[j]));
            }
            foreach (int tid in result.TriangleIndices())
                add_triangle(result, tid, o, d, ref got, ref unused);
            // (six times the volume, twice the area)
            double rounding = 16 * coordinate_rounding(bounds) / d;
            return Math.Abs(got - want) <= 3 * (Math.Min(move * area, share * Math.Abs(whole)) + rounding * area);
        }

        // appends a, if it is on the kept side, and the crossing of the edge ab with the plane through the origin
        static void clip_edge(Vector3d a, Vector3d b, Vector3d n, Vector3d[] q, ref int k)
        {
            double fa = a.Dot(n), fb = b.Dot(n);
            if (fa <= 0)
                q[k++] = a;
            if ((fa < 0 && fb > 0) || (fa > 0 && fb < 0)) {
                double t = fa / (fa - fb);
                q[k++] = (1 - t) * a + t * b;
            }
        }
    }
}
