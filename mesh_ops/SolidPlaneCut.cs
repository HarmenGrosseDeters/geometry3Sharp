using System;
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
    /// facing the same way become one solid (nonzero rule) then; the halves add up to the volume of that solid, else to the signed volume of the input.
    ///
    /// Triangle groups are kept (see CutGroupID). Vertex normals, colors and UVs are kept only while IsExact is false.
    ///
    /// Parts thinner than about 1e-6 of the diagonal of the bounds may be dropped (the plane beside a face). An input that is not closed, inconsistently
    /// oriented or inside-out is refused: repair it first (<see cref="MeshRobustRepair"/>), or use MeshPlaneCut, which cuts surfaces without a check.
    /// </summary>
    public class SolidPlaneCut
    {
        /// <summary> the outcome of Compute() </summary>
        public enum CutStatus
        {
            /// <summary> Compute() has not run </summary>
            NotComputed = 0,
            /// <summary> Kept (and Removed, with ComputeRemoved) are set and checked </summary>
            Success = 1,
            /// <summary> no mesh, a coordinate that is not finite, or a normal without a direction </summary>
            InvalidInput = 2,
            /// <summary> the mesh has boundary edges or no triangles: it bounds no solid </summary>
            OpenInput = 3,
            /// <summary> the triangles of the mesh are not consistently oriented, or it is inside-out </summary>
            InconsistentOrientation = 4,
            /// <summary> neither way gave a clean half (see Error) </summary>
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
        /// <summary> also compute Removed (default true). If one half fails, both are null </summary>
        public bool ComputeRemoved = true;

        // Outputs
        /// <summary> the half on the side the normal points away from (compact, may be empty), or null </summary>
        public DMesh3 Kept { get; private set; }
        /// <summary> the half on the side the normal points to (compact, may be empty), or null </summary>
        public DMesh3 Removed { get; private set; }
        /// <summary> what Kept is </summary>
        public HalfKind KeptKind { get; private set; }
        /// <summary> what Removed is </summary>
        public HalfKind RemovedKind { get; private set; }
        /// <summary> the halves come from the exact boolean (always both, so that they add up also where it merged shells) </summary>
        public bool IsExact { get; private set; }
        /// <summary> the triangle group of the cut faces in both halves, if Mesh has triangle groups (else -1). The other triangles keep theirs </summary>
        public int CutGroupID { get; private set; }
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

        void reset()
        {
            Kept = Removed = null;
            KeptKind = RemovedKind = HalfKind.None;
            IsExact = false;
            CutGroupID = -1;
            Status = CutStatus.NotComputed;
            Error = "";
        }

        /// <summary> compute the halves; true for Status Success </summary>
        public bool Compute()
        {
            reset();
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
                return fail(CutStatus.OpenInput, "the mesh is not closed");
            if (MeshRepairMetrics.InconsistentlyOrientedEdges(Mesh) > 0)
                return fail(CutStatus.InconsistentOrientation, "the triangles are not consistently oriented");

            // (a unit normal stays as it is, so that the fast path is the cut MeshPlaneCut makes)
            Vector3d n = PlaneNormal;
            if (!(Math.Abs(n.LengthSquared - 1) < 1e-12)) {
                n = new Vector3d(n.x / m, n.y / m, n.z / m);
                n /= n.Length;
            }
            if (Mesh.HasTriangleGroups)
                CutGroupID = Mesh.MaxGroupID;

            DMesh3 kept = null, removed = null;
            if (!SkipFastPath) {
                kept = fast_half(n, bounds);
                if (kept != null && ComputeRemoved)
                    removed = fast_half(-n, bounds);
            }
            if (kept != null && (removed != null || !ComputeRemoved)) {
                KeptKind = kind_of(kept);
                if (ComputeRemoved)
                    RemovedKind = kind_of(removed);
            } else {
                HalfKind keptKind, removedKind = HalfKind.None;
                kept = exact_half(n, bounds, out keptKind);
                if (kept == null)
                    return false;
                if (ComputeRemoved && (removed = exact_half(-n, bounds, out removedKind)) == null)
                    return false;
                KeptKind = keptKind;
                RemovedKind = removedKind;
                IsExact = true;
            }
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

        // the checked result of MeshPlaneCut, or null
        DMesh3 fast_half(Vector3d n, AxisAlignedBox3d bounds)
        {
            var mesh = new DMesh3(Mesh);
            var cut = new MeshPlaneCut(mesh, PlaneOrigin, n);
            try {
                cut.Cut();
            } catch (Exception) {      // (an edge that cannot be split)
                return null;
            }
            if (cut.CutLoopsFailed || cut.FoundOpenSpans || !cut.FillHoles(Math.Max(CutGroupID, 0)))
                return null;
            if (mesh.TriangleCount > 0 && MeshRobustRepair.NotCleanReason(mesh) != "")
                return null;
            return has_volume_of_side(mesh, n, bounds) ? new DMesh3(mesh, true) : null;
        }

        // the part of the solid on the side n points away from, or null (Status and Error are set)
        DMesh3 exact_half(Vector3d n, AxisAlignedBox3d bounds, out HalfKind kind)
        {
            kind = HalfKind.None;
            DMesh3 box = half_space_box(n, bounds);
            if (box == null) {
                fail(CutStatus.Failed, "the size of the mesh is zero or too large for the exact cut");
                return null;
            }
            var op = new SolidBooleanPipeline(Mesh, box, ExactMeshBoolean.Operations.Intersection);
            if (CutGroupID >= 0) {
                op.PreserveTriangleGroups = true;
                op.GroupOffsets = new int[] { 0, CutGroupID };
            }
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
            return op.Result;
        }

        // a box around the part of the bounds on the kept side, one face in the plane; null if it leaves the range of double
        DMesh3 half_space_box(Vector3d n, AxisAlignedBox3d bounds)
        {
            double d = bounds.DiagonalLength;
            if (!(d > 0))
                return null;
            Vector3d center = bounds.Center;
            double height = (center - PlaneOrigin).Dot(n);
            // (a plane that misses the bounds: any face on its side does, and one near the solid keeps its resolution)
            height = Math.Max(-2 * d, Math.Min(2 * d, height));
            Vector3d c = center - height * n, x = Vector3d.Zero, y = Vector3d.Zero;
            Vector3d.ComputeOrthogonalComplement(1, n, ref x, ref y);
            double half = 2 * d, depth = 4 * d;
            var box = new DMesh3();
            if (CutGroupID >= 0)
                box.EnableTriangleGroups();
            for (int k = 0; k < 2; ++k) {
                for (int i = 0; i < 4; ++i) {
                    Vector3d p = c + (i == 0 || i == 3 ? -half : half) * x + (i < 2 ? -half : half) * y - (k == 0 ? depth : 0) * n;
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
        // in the plane and adds nothing, so the input side needs only its own triangles, clipped at the plane. A result vertex moves by at most the
        // collapse length of MeshPlaneCut (1e-6 diagonals) and the rounding of its coordinates, so the volume by at most that times the area.
        internal bool has_volume_of_side(DMesh3 result, Vector3d n, AxisAlignedBox3d bounds)
        {
            double d = bounds.DiagonalLength;
            Vector3d center = bounds.Center;
            double height = (center - PlaneOrigin).Dot(n);
            Vector3d o = center - height * n;
            if (!(d > 0) || !o.IsFinite)
                return false;
            double want = 0, area = 0, got = 0;
            var q = new Vector3d[4];
            foreach (int tid in Mesh.TriangleIndices()) {
                Index3i t = Mesh.GetTriangle(tid);
                Vector3d a = (Mesh.GetVertex(t.a) - o) / d, b = (Mesh.GetVertex(t.b) - o) / d, c = (Mesh.GetVertex(t.c) - o) / d;
                area += (b - a).Cross(c - a).Length;
                int k = 0;
                clip_edge(a, b, n, q, ref k);
                clip_edge(b, c, n, q, ref k);
                clip_edge(c, a, n, q, ref k);
                for (int j = 2; j < k; ++j)
                    want += q[0].Dot(q[j - 1].Cross(q[j]));
            }
            foreach (int tid in result.TriangleIndices()) {
                Index3i t = result.GetTriangle(tid);
                Vector3d a = (result.GetVertex(t.a) - o) / d, b = (result.GetVertex(t.b) - o) / d, c = (result.GetVertex(t.c) - o) / d;
                got += a.Dot(b.Cross(c));
            }
            double move = 1e-6 + 16 * MathUtil.Epsilon * Math.Max(PlaneOrigin.MaxAbs, Math.Max(bounds.Min.MaxAbs, bounds.Max.MaxAbs)) / d;
            // (six times the volume, twice the area)
            return Math.Abs(got - want) <= 3 * move * area;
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
