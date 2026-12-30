using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    /// <summary>
    /// Base class of the edge-collapse based mesh refiners (<see cref="Remesher"/>, <see cref="Reducer"/> and
    /// their subclasses). Holds the mesh, which is modified in place, the optional <see cref="MeshConstraints"/>,
    /// cancellation (Progress) and the shared validity tests for collapses and flips.
    /// </summary>
    public class MeshRefinerBase
    {
        protected DMesh3 mesh;
        protected MeshConstraints constraints = null;


        /// <summary>
        /// If true, then when two Fixed vertices have the same valid (non-negative) FixedSetID,
        /// we treat them as not fixed and allow collapse (to the midpoint). Default true.
        /// </summary>
        public bool AllowCollapseFixedVertsWithSameSetID = true;


        /// <summary>
        /// If the dot product of a triangle normal before and after a collapse or flip is less than or equal
        /// to this, we consider it a normal flip and reject the operation. If nonzero, the normals are normalized
        /// first. Clamped to [-1,1]. default = 0
        /// </summary>
        public double EdgeFlipTolerance {
            get { return edge_flip_tol; }
            set { edge_flip_tol = MathUtil.Clamp(value, -1.0, 1.0); }
        }
        protected double edge_flip_tol = 0.0f;

        /// <summary>
        /// If > 0, reject edge collapses that would create a triangle with quality below this value
        /// (unless it was already worse before). Quality is 4*sqrt(3)*area / sum of squared edge lengths:
        /// 1 for equilateral, 0 for degenerate. Without this, collapses can create near-zero-area
        /// triangles, which only pass the normal flip test because they do not flip.
        /// </summary>
        public double MinCollapseTriangleQuality = 0;

        /// <summary>
        /// (internal; set by Reducer from MinCollapseTriangleAreaRelative) If > 0, reject edge collapses that would create a
        /// triangle with an area below this (absolute) value unless it is not smaller than the triangle it replaces.
        /// </summary>
        internal double MinCollapseTriangleArea = 0;

        /// <summary>
        /// (internal; Reducer only) MinCollapseTriangleQuality with an exception for collapses that remove the worst
        /// triangle around the collapsed edge (both one-rings): if one of the two triangles the collapse removes is that
        /// worst triangle, a new triangle below the threshold and worse than its own predecessor (refused without this)
        /// is allowed as long as it is better than the removed one. So a collapse can remove a sliver of the input
        /// although its new triangles stay below the threshold; elsewhere the rule is the one without the option. The
        /// worst quality around the edge never drops below min(threshold, worst before).
        /// </summary>
        internal bool CollapseQualityAgainstWorst = false;

        // per collapse (Reducer.CollapseEdge, begin_quality_check): the edge, its two triangles, and the bound of the
        // exception: the worst old quality if one of the two removed triangles has it, else infinity (no exception); NaN
        // until needed
        int collapseA = -1, collapseB = -1, collapseT0 = -1, collapseT1 = -1;
        double collapseExceptionBound = double.NaN;

        protected void begin_quality_check(int a, int b, int t0, int t1)
        {
            collapseA = a; collapseB = b; collapseT0 = t0; collapseT1 = t1;
            collapseExceptionBound = double.NaN;
        }

        // MinCollapseTriangleQuality: does the new triangle (quality qNew) of the old triangle (va, vb, vc) refuse the collapse?
        protected bool collapse_quality_rejects(double qNew, ref Vector3d va, ref Vector3d vb, ref Vector3d vc)
        {
            if (!(qNew < MinCollapseTriangleQuality))
                return false;
            if (!(qNew < TriangleQuality(ref va, ref vb, ref vc)))
                return false;
            if (CollapseQualityAgainstWorst == false || collapseA < 0)
                return true;
            if (double.IsNaN(collapseExceptionBound))
                collapseExceptionBound = exception_bound();
            return !(qNew > collapseExceptionBound);
        }

        // the absolute area bound rel * (bounds diagonal)^2 of the triangles' vertices now (0 if rel is not positive, the mesh is empty or the bound is not finite)
        protected double min_area_from_bounds(double rel)
        {
            if (!(rel > 0))
                return 0;
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                box.Contain(mesh.GetVertex(t.a)); box.Contain(mesh.GetVertex(t.b)); box.Contain(mesh.GetVertex(t.c));
            }
            if (!(box.Max.x >= box.Min.x))
                return 0;
            double d2 = (box.Max - box.Min).LengthSquared;
            return (d2 > 0 && !double.IsInfinity(d2)) ? rel * d2 : 0;
        }

        // MinCollapseTriangleArea: does the new triangle (na, nb, nc) of the old triangle (va, vb, vc) refuse the collapse?
        // (areas compared as twice the area; a NaN or infinite area, beyond about 1e154, does not refuse)
        protected bool collapse_area_rejects(ref Vector3d na, ref Vector3d nb, ref Vector3d nc, ref Vector3d va, ref Vector3d vb, ref Vector3d vc)
        {
            double areaNew = 0.5 * (nb - na).Cross(nc - na).Length;
            if (!(areaNew < MinCollapseTriangleArea))
                return false;
            double areaOld = 0.5 * (vb - va).Cross(vc - va).Length;
            return areaNew < areaOld;
        }

        // the worst quality in the one-rings of the collapsed edge if one of its two triangles has it, else infinity (a NaN
        // quality, of a triangle beyond about 1e154, is skipped)
        double exception_bound()
        {
            double worst = double.PositiveInfinity, removed = double.PositiveInfinity;
            Vector3d va = Vector3d.Zero, vb = Vector3d.Zero, vc = Vector3d.Zero;
            for (int k = 0; k < 2; ++k)
                foreach (int tid in mesh.VtxTrianglesFast(k == 0 ? collapseA : collapseB)) {
                    mesh.GetTriVertices(tid, ref va, ref vb, ref vc);
                    double q = TriangleQuality(ref va, ref vb, ref vc);
                    if (q < worst) worst = q;
                    if ((tid == collapseT0 || tid == collapseT1) && q < removed) removed = q;
                }
            return removed <= worst ? removed : double.PositiveInfinity;
        }

        /// <summary> 4*sqrt(3)*area / sum of squared edge lengths: 1 for equilateral, 0 for degenerate </summary>
        public static double TriangleQuality(ref Vector3d a, ref Vector3d b, ref Vector3d c)
        {
            double l2 = a.DistanceSquared(b) + b.DistanceSquared(c) + c.DistanceSquared(a);
            // (the quality has no units: only a triangle without extent is degenerate, whatever the scale)
            if (!(l2 > 0))
                return 0;
            return 4 * Math.Sqrt(3) * 0.5 * (b - a).Cross(c - a).Length / l2;
        }


        public MeshRefinerBase(DMesh3 mesh) {
            this.mesh = mesh;
        }

        protected MeshRefinerBase() {
        }


        /// <summary> the mesh being refined (modified in place) </summary>
        public DMesh3 Mesh {
            get { return mesh; }
        }


        /// <summary> the constraints set with SetExternalConstraints(), or null </summary>
        public MeshConstraints Constraints {
            get { return constraints; }
        }
        
        /// <summary>
        /// Set the vertex and edge constraints (fixed or projected vertices, edges that cannot be flipped,
        /// split or collapsed), for example from <see cref="MeshConstraintUtil"/>. Pass null to clear.
        /// The object is used directly and will be modified (constraints are updated as edges are split and
        /// collapsed), so it must refer to this mesh.
        /// </summary>
        public void SetExternalConstraints(MeshConstraints cons)
        {
            constraints = cons;
        }


        /// <summary>
        /// Set this to cancel a running remesher/reducer or receive per-stage progress via <see cref="ProgressCancel.Progress"/>;
        /// on cancellation the pass stops early and the mesh stays valid, but partially processed.
        /// When <see cref="ProgressCancel.Progress"/> is set, <see cref="ProgressCancel.CancelF"/> may also be called from worker
        /// threads during parallel stages.
        /// </summary>
        public ProgressCancel Progress = null;

        internal StageProgressReporter CreateProgressReporter()
        {
            ProgressCancel p = Progress;
            return (p != null) ? StageProgressReporter.Create(p.Progress) : null;
        }

        internal bool run_vertex_stage(StageProgressReporter rep, string stage, IEnumerable<int> verts, bool parallel, Action<int> body, out int total)
        {
            if (rep == null) {
                total = 0;
                if (parallel)
                    gParallel.ForEachSmall<int>(verts, body);
                else
                    foreach (int vID in verts)
                        body(vID);
                return true;
            }
            int count = (verts is ICollection<int> col) ? col.Count : mesh.VertexCount;
            total = count;
            rep.BeginStage(stage, count);
            if (Cancelled())
                return false;
            int done = 0;
            if (parallel) {
                gParallel.ForEachSmall<int>(verts, (vID) => {
                    if (Cancelled())
                        return;
                    body(vID);
                    rep.ReportParallelStep(stage, ref done, count);
                });
            } else {
                foreach (int vID in verts) {
                    if (Cancelled())
                        return false;
                    body(vID);
                    rep.ReportUnits(stage, ++done, count);
                }
            }
            return !Cancelled();
        }

        /// <summary>
        /// if this returns true, abort computation. 
        /// </summary>
        protected virtual bool Cancelled() {
            return (Progress == null) ? false : Progress.Cancelled();
        }


        // The metric of two unnormalized face normals (cross products, of the size of an edge length squared): for edge lengths in
        // [1e-72, 1e72] the old arithmetic, bit for bit. Beyond, the dot product of two of them (or the squares of the components in Length)
        // underflows to 0 (every collapse was refused as a flip below an edge length of about 2^-269) or overflows (inf - inf is NaN, and
        // a NaN accepted every flip), so the normals are divided by their largest component first (the same bits for a 2^k scaling).
        protected double edge_flip_metric(ref Vector3d n0, ref Vector3d n1)
        {
            double m0 = Math.Max(Math.Abs(n0.x), Math.Max(Math.Abs(n0.y), Math.Abs(n0.z)));
            double m1 = Math.Max(Math.Abs(n1.x), Math.Max(Math.Abs(n1.y), Math.Abs(n1.z)));
            if (m0 < 1e-145 || m0 > 1e145 || m1 < 1e-145 || m1 > 1e145) {
                if (!(m0 > 0) || !(m1 > 0) || double.IsInfinity(m0) || double.IsInfinity(m1))
                    return 0;
                Vector3d u0 = n0 / m0, u1 = n1 / m1;
                if (edge_flip_tol == 0)
                    return u0.Dot(u1);
                return u0.Dot(u1) / (u0.Length * u1.Length);
            }
            if (edge_flip_tol == 0) {
                return n0.Dot(n1);
            } else {
                // cosine of the angle; n0, n1 are unnormalized (squared lengths), so no absolute threshold:
                // Normalized treats lengths below MathUtil.Epsilon as zero, which depends on the mesh scale
                double l0 = n0.Length, l1 = n1.Length;
                return (l0 > 0 && l1 > 0) ? n0.Dot(n1) / (l0 * l1) : 0;
            }
        }


        // 1 for a triangle whose longest edge component is in [1e-70, 1e70] (and for a degenerate or non-finite one: the old arithmetic), else
        // the reciprocal of it, so that the cross products of its edges neither underflow nor overflow
        protected static double flip_edge_scale(ref Vector3d a, ref Vector3d b, ref Vector3d c)
        {
            Vector3d e1 = b - a, e2 = c - a;
            double m = Math.Max(Math.Max(Math.Abs(e1.x), Math.Max(Math.Abs(e1.y), Math.Abs(e1.z))),
                                Math.Max(Math.Abs(e2.x), Math.Max(Math.Abs(e2.y), Math.Abs(e2.z))));
            if (m >= 1e-70 && m <= 1e70)
                return 1.0;
            if (!(m > 0) || double.IsInfinity(m))
                return 1.0;
            // (the floor keeps the factor finite for subnormal edges: 1/m would be infinite there and 0 * infinity is NaN)
            return 1.0 / Math.Max(m, 9.33e-302);
        }

        /// <summary>
        /// check if edge collapse will create a face-normal flip. 
        /// Also checks if collapse would violate link condition, since
        /// we are iterating over one-ring anyway.
        /// 
        /// This only checks one-ring of vid, so you have to call it twice,
        /// with vid and vother reversed, to check both one-rings
        /// </summary>
        protected bool collapse_creates_flip_or_invalid(int vid, int vother, ref Vector3d newv, int tc, int td)
        {
            Vector3d va = Vector3d.Zero, vb = Vector3d.Zero, vc = Vector3d.Zero;
            foreach (int tid in mesh.VtxTrianglesFast(vid)) {
                if (tid == tc || tid == td)
                    continue;
                Index3i curt = mesh.GetTriangle(tid);
                if (curt.a == vother || curt.b == vother || curt.c == vother)
                    return true;		// invalid nbrhood for collapse
                mesh.GetTriVertices(tid, ref va, ref vb, ref vc);
                // (the edges are scaled by one factor for the old and the new normal, 1 for ordinary sizes: above an edge length of
                // 1e154 the cross products overflow, an infinite normal refuses the collapse but inf - inf is NaN, and a NaN metric accepted
                // a flip blindly; the factor is a reciprocal of the longest edge component, so a 2^k scaled mesh gives the same normals)
                double f = flip_edge_scale(ref va, ref vb, ref vc);
                Vector3d ncur = ((vb - va) * f).Cross((vc - va) * f);
                double sign = 0;
                if (curt.a == vid) {
                    Vector3d nnew = ((vb - newv) * f).Cross((vc - newv) * f);
                    sign = edge_flip_metric(ref ncur, ref nnew);
                } else if (curt.b == vid) {
                    Vector3d nnew = ((newv - va) * f).Cross((vc - va) * f);
                    sign = edge_flip_metric(ref ncur, ref nnew);
                } else if (curt.c == vid) {
                    Vector3d nnew = ((vb - va) * f).Cross((newv - va) * f);
                    sign = edge_flip_metric(ref ncur, ref nnew);
                } else
                    throw new Exception("should never be here!");
                if (sign <= edge_flip_tol)
                    return true;
                if (MinCollapseTriangleQuality > 0 || MinCollapseTriangleArea > 0) {
                    Vector3d na = (curt.a == vid) ? newv : va, nb = (curt.b == vid) ? newv : vb, nc = (curt.c == vid) ? newv : vc;
                    if (MinCollapseTriangleQuality > 0 && collapse_quality_rejects(TriangleQuality(ref na, ref nb, ref nc), ref va, ref vb, ref vc))
                        return true;
                    if (MinCollapseTriangleArea > 0 && collapse_area_rejects(ref na, ref nb, ref nc, ref va, ref vb, ref vc))
                        return true;
                }
            }
            return false;
        }



        /// <summary>
        /// Check if edge flip might reverse normal direction. 
        /// 
        /// Not entirely clear on how to implement this test. 
        /// Currently checking if any normal-pairs are reversed.
        /// </summary>
        protected bool flip_inverts_normals(int a, int b, int c, int d, int t0)
        {
            Vector3d vC = mesh.GetVertex(c), vD = mesh.GetVertex(d);
            Index3i tri_v = mesh.GetTriangle(t0);
            int oa = a, ob = b;
            IndexUtil.orient_tri_edge(ref oa, ref ob, ref tri_v);
            Vector3d vOA = mesh.GetVertex(oa), vOB = mesh.GetVertex(ob);
            Vector3d n0 = MathUtil.FastNormalDirection(ref vOA, ref vOB, ref vC);
            Vector3d n1 = MathUtil.FastNormalDirection(ref vOB, ref vOA, ref vD);
            Vector3d f0 = MathUtil.FastNormalDirection(ref vC, ref vD, ref vOB);
            if ( edge_flip_metric(ref n0, ref f0) <= edge_flip_tol || edge_flip_metric(ref n1, ref f0) <= edge_flip_tol)
                return true;
            Vector3d f1 = MathUtil.FastNormalDirection(ref vD, ref vC, ref vOA);
            if (edge_flip_metric(ref n0, ref f1) <= edge_flip_tol || edge_flip_metric(ref n1, ref f1) <= edge_flip_tol)
                return true;

            // this only checks if output faces are pointing towards eachother, which seems 
            // to still result in normal-flips in some cases
            //if (f0.Dot(f1) < 0)
            //    return true;

            return false;
        }






        // Figure out if we can collapse edge eid=[a,b] under current constraint set.
        // First we resolve vertex constraints using can_collapse_vtx(). However this
        // does not catch some topological cases at the edge-constraint level, which 
        // which we will only be able to detect once we know if we are losing a or b.
        // See comments on can_collapse_vtx() for what collapse_to is for.
        protected bool can_collapse_constraints(int eid, int a, int b, int c, int d, int tc, int td, out int collapse_to)
        {
            collapse_to = -1;
            if (constraints == null)
                return true;
            bool bVtx = can_collapse_vtx(eid, a, b, out collapse_to);
            if (bVtx == false)
                return false;

            // when we lose a vtx in a collapse, we also lose two edges [iCollapse,c] and [iCollapse,d].
            // If either of those edges is constrained, we would lose that constraint.
            // This would be bad.
            int iCollapse = (collapse_to == a) ? b : a;
            if (c != DMesh3.InvalidID) {
                int ec = mesh.FindEdgeFromTri(iCollapse, c, tc);
                if (constraints.GetEdgeConstraint(ec).IsUnconstrained == false)
                    return false;
            }
            if (d != DMesh3.InvalidID) {
                int ed = mesh.FindEdgeFromTri(iCollapse, d, td);
                if (constraints.GetEdgeConstraint(ed).IsUnconstrained == false)
                    return false;
            }

            return true;
        }






        // resolve vertex constraints for collapsing edge eid=[a,b]. Generally we would
        // collapse a to b, and set the new position as 0.5*(v_a+v_b). However if a *or* b
        // are constrained, then we want to keep that vertex and collapse to its position.
        // This vertex (a or b) will be returned in collapse_to, which is -1 otherwise.
        // If a *and* b are constrained, then things are complicated (and documented below).
        protected bool can_collapse_vtx(int eid, int a, int b, out int collapse_to)
        {
            collapse_to = -1;
            if (constraints == null)
                return true;
            VertexConstraint ca = constraints.GetVertexConstraint(a);
            VertexConstraint cb = constraints.GetVertexConstraint(b);

            // no constraint at all
            if (ca.Fixed == false && cb.Fixed == false && ca.Target == null && cb.Target == null)
                return true;

            // handle a or b fixed
            if (ca.Fixed == true && cb.Fixed == false) {
                // if b is fixed to a target, and it is different than a's target, we can't collapse
                if (cb.Target != null && cb.Target != ca.Target)
                    return false;
                collapse_to = a;
                return true;
            }
            if (cb.Fixed == true && ca.Fixed == false) {
                if (ca.Target != null && ca.Target != cb.Target)
                    return false;
                collapse_to = b;
                return true;
            }
            // if both fixed, and options allow, treat this edge as unconstrained (eg collapse to midpoint)
            // [RMS] tried picking a or b here, but something weird happens, where
            //   eg cylinder cap will entirely erode away. Somehow edge lengths stay below threshold??
            if (AllowCollapseFixedVertsWithSameSetID
                    && ca.Fixed && cb.Fixed
                    && ca.FixedSetID >= 0
                    && ca.FixedSetID == cb.FixedSetID) {
                return true;
            }

            // handle a or b w/ target
            if (ca.Target != null && cb.Target == null) {
                collapse_to = a;
                return true;
            }
            if (cb.Target != null && ca.Target == null) {
                collapse_to = b;
                return true;
            }
            // if both vertices are on the same target, and the edge is on that target,
            // then we can collapse to either and use the midpoint (which will be projected
            // to the target). *However*, if the edge is not on the same target, then we 
            // cannot collapse because we would be changing the constraint topology!
            if (cb.Target != null && ca.Target != null && ca.Target == cb.Target) {
                if (constraints.GetEdgeConstraint(eid).Target == ca.Target)
                    return true;
            }

            return false;
        }




        // Remesher.RejectInvertingPasses: vertices (by id) of closed parts that stay as they are, as if each had a Fixed constraint. Null: none
        private protected bool[] heldVertices;
        private protected bool vertex_is_held(int vid) => heldVertices != null && vid < heldVertices.Length && heldVertices[vid];

        protected bool vertex_is_fixed(int vid)
        {
            if (vertex_is_held(vid))
                return true;
            if (constraints != null && constraints.GetVertexConstraint(vid).Fixed)
                return true;
            return false;
        }
        protected bool vertex_is_constrained(int vid)
        {
            if (vertex_is_held(vid))
                return true;
            if (constraints != null) {
                VertexConstraint vc = constraints.GetVertexConstraint(vid);
                if (vc.Fixed || vc.Target != null)
                    return true;
            }
            return false;
        }

        protected VertexConstraint get_vertex_constraint(int vid)
        {
            if (vertex_is_held(vid))
                return VertexConstraint.Pinned;
            if (constraints != null)
                return constraints.GetVertexConstraint(vid);
            return VertexConstraint.Unconstrained;
        }
        protected bool get_vertex_constraint(int vid, ref VertexConstraint  vc)
        {
            if (vertex_is_held(vid)) {
                vc = VertexConstraint.Pinned;
                return true;
            }
            return (constraints == null) ? false :
                constraints.GetVertexConstraint(vid, ref vc);
        }

    }
}
