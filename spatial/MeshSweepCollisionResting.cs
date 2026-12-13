// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    // The resting-contact certificate of MeshSweepCollision (ClassifyRestingContacts, docs/design/CCD.md 10.14).
    public partial class MeshSweepCollision
    {
        enum RigidMode { None, AMoves, BMoves }

        // which mesh moves by one common translation while the other is static (None: nothing is classified)
        RigidMode rigid = RigidMode.None;

        RigidMode rigid_mode()
        {
            bool staticA = is_translation(meshA, endA, true), staticB = is_translation(meshB, endB, true);
            if (staticB && is_translation(meshA, endA, false)) return RigidMode.AMoves;
            if (staticA && is_translation(meshB, endB, false)) return RigidMode.BMoves;
            return RigidMode.None;
        }

        // every vertex moves by the same vector (exactly: end - start as the sum of two doubles, compared bit for bit); with zeroOnly: by zero
        static bool is_translation(DMesh3 m, Vector3d[] end, bool zeroOnly)
        {
            bool first = true;
            double hx = 0, hy = 0, hz = 0, lx = 0, ly = 0, lz = 0;
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid), q = end[vid];
                double ax = diff(q.x, p.x, out double ex), ay = diff(q.y, p.y, out double ey), az = diff(q.z, p.z, out double ez);
                if (zeroOnly) {
                    if (ax != 0 || ay != 0 || az != 0 || ex != 0 || ey != 0 || ez != 0) return false;
                    continue;
                }
                if (first) { hx = ax; hy = ay; hz = az; lx = ex; ly = ey; lz = ez; first = false; continue; }
                if (ax != hx || ay != hy || az != hz || ex != lx || ey != ly || ez != lz) return false;
            }
            return true;
        }

        // a - b = hi + err exactly (TwoSum; the inputs are finite and within 2^1000)
        static double diff(double a, double b, out double err)
        {
            double nb = -b, s = a + nb, bb = s - a;
            err = (a - (s - bb)) + (nb - bb);
            return s;
        }

        // Is the pair a resting contact (see ClassifyRestingContacts)? Exact. M is the moving mesh, S the static one.
        // Certificate: a plane P (of a triangle of the star of S's primitive, with its outward normal n) such that
        //  (1) the star of S's primitive (the triangles at the primitive's vertices) lies behind P or on it, and the part of S's primitive on P
        //      (its vertices on P, g_S) is covered by the triangles of that star in P whose outward normal is n (F_S);
        //  (2) the star of M's primitive lies in front of P or on it, and g_M is covered by the triangles of its star in P with outward normal -n (F_M);
        //  (3) M moves to the front of P or along it (n . w >= 0; the sign is that of the end position of a vertex of g_M, which is on P at t = 0).
        // Then at every time the contact points lie in P (S is behind, M in front), in the closure of a triangle of F_S and of one of F_M; a point just
        // outside such a triangle (a point of its interior near the contact, offset along its outward normal) is outside its solid; the open
        // half-space of P beyond that triangle is connected and meets the surface of the solid near the contact nowhere (the surface there is in the star),
        // so it is all outside: each solid is near the contact in its closed half-space, the interiors are disjoint, and the pair touches but does not
        // penetrate. Sound for closed, consistently oriented manifold solids and a rigid translation; anything else is not certified.
        bool is_resting(PairRef p)
        {
            if (Options.MinSeparation > 0) return false;
            bool mIsA = rigid == RigidMode.AMoves;
            DMesh3 mm = mIsA ? meshA : meshB, sm = mIsA ? meshB : meshA;
            Vector3d[] mEnd = mIsA ? endA : endB;
            // First is of mesh A if p.OfA; it is a primitive of M if that mesh is M
            bool firstIsM = p.OfA == mIsA;
            var mVerts = new List<int>(); var sVerts = new List<int>();
            if (p.Kind == SweepContactKind.VertexTriangle) {
                DMesh3 tm = firstIsM ? sm : mm;
                (firstIsM ? mVerts : sVerts).Add(p.First);
                Index3i it = tm.GetTriangle(p.Second);
                var tVerts = firstIsM ? sVerts : mVerts;
                tVerts.Add(it.a); tVerts.Add(it.b); tVerts.Add(it.c);
            } else {
                // edge-edge of a mesh sweep: First is an edge of A, Second of B
                if (p.OfA == false) return false;
                Index2i ea = meshA.GetEdgeV(p.First), eb = meshB.GetEdgeV(p.Second);
                (mIsA ? mVerts : sVerts).Add(ea.a); (mIsA ? mVerts : sVerts).Add(ea.b);
                (mIsA ? sVerts : mVerts).Add(eb.a); (mIsA ? sVerts : mVerts).Add(eb.b);
            }
            List<int> sStar = star(sm, sVerts), mStar = star(mm, mVerts);
            foreach (int ts in sStar) {
                Index3i s = sm.GetTriangle(ts);
                Vector3d s0 = sm.GetVertex(s.a), s1 = sm.GetVertex(s.b), s2 = sm.GetVertex(s.c);
                if (all_side(sm, sStar, s0, s1, s2, -1) == false) continue;
                if (all_side(mm, mStar, s0, s1, s2, +1) == false) continue;
                // F_S: the star triangles in the plane with the same outward normal; F_M: with the opposite one
                int k = dominant_axis(s0, s1, s2), sign = orient_along(k, s0, s1, s2);
                if (sign == 0) continue;
                List<Index3i> fs = in_plane(sm, sStar, s0, s1, s2, k, sign), fm = in_plane(mm, mStar, s0, s1, s2, k, -sign);
                List<int> gs = on_plane(sm, sVerts, s0, s1, s2), gm = on_plane(mm, mVerts, s0, s1, s2);
                if (gs.Count == 0 || gm.Count == 0) continue;
                if (covered(gs, fs) == false) continue;
                if (covered(gm, fm) == false) continue;
                if (ExactPredicates.Orient3d(s0, s1, s2, mEnd[gm[0]]) < 0) continue;
                return true;
            }
            return false;
        }

        // the distinct triangles incident to the vertices, in the order of the vertices
        static List<int> star(DMesh3 m, List<int> verts)
        {
            var list = new List<int>();
            foreach (int v in verts)
                foreach (int t in m.VtxTrianglesItr(v))
                    if (list.Contains(t) == false) list.Add(t);
            return list;
        }

        // all vertices of the triangles are on the given side of the plane of (s0, s1, s2) or on it (side +1: the side of its normal)
        static bool all_side(DMesh3 m, List<int> tris, Vector3d s0, Vector3d s1, Vector3d s2, int side)
        {
            foreach (int t in tris) {
                Index3i tri = m.GetTriangle(t);
                for (int c = 0; c < 3; ++c)
                    if (ExactPredicates.Orient3d(s0, s1, s2, m.GetVertex(tri[c])) * side < 0) return false;
            }
            return true;
        }

        // the triangles (as vertex ids) that lie in the plane and whose projection along axis k has the orientation sign
        static List<Index3i> in_plane(DMesh3 m, List<int> tris, Vector3d s0, Vector3d s1, Vector3d s2, int k, int sign)
        {
            var list = new List<Index3i>();
            foreach (int t in tris) {
                Index3i tri = m.GetTriangle(t);
                Vector3d a = m.GetVertex(tri.a), b = m.GetVertex(tri.b), c = m.GetVertex(tri.c);
                if (ExactPredicates.Orient3d(s0, s1, s2, a) != 0 || ExactPredicates.Orient3d(s0, s1, s2, b) != 0 || ExactPredicates.Orient3d(s0, s1, s2, c) != 0) continue;
                if (orient_along(k, a, b, c) == sign) list.Add(tri);
            }
            return list;
        }

        // the vertices of the primitive on the plane
        static List<int> on_plane(DMesh3 m, List<int> verts, Vector3d s0, Vector3d s1, Vector3d s2)
        {
            var list = new List<int>();
            foreach (int v in verts)
                if (ExactPredicates.Orient3d(s0, s1, s2, m.GetVertex(v)) == 0) list.Add(v);
            return list;
        }

        // the part of the primitive on the plane (its vertices g: a vertex, an edge or the triangle) lies in the closure of one triangle of F:
        // all of g are vertices of one triangle of F
        static bool covered(List<int> g, List<Index3i> f)
        {
            foreach (Index3i t in f) {
                bool all = true;
                foreach (int v in g)
                    if (t.a != v && t.b != v && t.c != v) { all = false; break; }
                if (all) return true;
            }
            return false;
        }

        static int dominant_axis(Vector3d s0, Vector3d s1, Vector3d s2)
        {
            Vector3d n = (s1 - s0).Cross(s2 - s0);
            double ax = Math.Abs(n.x), ay = Math.Abs(n.y), az = Math.Abs(n.z);
            return ax >= ay && ax >= az ? 0 : (ay >= az ? 1 : 2);
        }

        // the orientation of the triangle projected along axis k (the other two axes in cyclic order), the sign of that normal component
        static int orient_along(int k, Vector3d a, Vector3d b, Vector3d c)
        {
            return ExactPredicates.Orient2d(proj(k, a), proj(k, b), proj(k, c));
        }

        static Vector2d proj(int k, Vector3d p)
        {
            return k == 0 ? new Vector2d(p.y, p.z) : (k == 1 ? new Vector2d(p.z, p.x) : new Vector2d(p.x, p.y));
        }
    }
}
