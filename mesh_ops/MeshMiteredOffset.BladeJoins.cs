// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    // MeshMiteredOffset, the joins at thin blades (MITERED_BLADE_JOINS.md).
    public partial class MeshMiteredOffset
    {
        /// <summary> (#2062) |n1 + n2| up to which two face normals count as antiparallel (a blade tip): 2 / this exceeds every allowed MiterLimit (1e4 at most), so the wedge between them is a bevel </summary>
        const double NearRazorSumLength = 1e-4;

        /// <summary> (#2062) per face, the number of faces of its patch (the faces with the same patch id; -1, the patch id of an invalid face, counts its own group) </summary>
        internal static int[] patch_face_counts(int[] patchId)
        {
            var count = new Dictionary<int, int>();
            foreach (int pid in patchId) { count.TryGetValue(pid, out int c); count[pid] = c + 1; }
            var result = new int[patchId.Length];
            for (int t = 0; t < patchId.Length; ++t) result[t] = count[patchId[t]];
            return result;
        }

        /// <summary>
        /// (#2062) The joins at the blades of the mesh: edges whose miter is longer than MiterLimit, so that their wedge ends in a bevel. <see cref="Used"/> is set where such a join
        /// differs from the one without this object (null: none does). The derivation is in docs/design/MITERED_BLADE_JOINS.md
        /// </summary>
        internal sealed class BladeJoins
        {
            internal bool Used;
        }

        /// <summary> (#2062) two faces with these normals form a blade: they meet at less than about 29 degrees, and their miter (1 / cos of half the angle of the normals) is longer than the limit </summary>
        internal static bool is_blade(Vector3d n1, Vector3d n2, double miterLimit) => (n1 + n2).Length * Math.Max(miterLimit, BladeMiter) < 2.0;

        /// <summary> (#2062) the miter from which on an edge counts as a blade where MiterLimit is smaller, so that a low limit does not change the corners of a box </summary>
        const double BladeMiter = 4.0;

        /// <summary> (#2062) part of n1 + n2 along the edge, relative to its length, up to which the bevel direction of a blade is taken from n1 + n2 (rounding, not a patch normal) </summary>
        const double BladeTilt = 1e-6;

        /// <summary>
        /// (#2062) The bevel direction of a blade's wedge from the edge itself: perpendicular to it and to n1 - n2, away from the face. n1 + n2 gives that direction only while both normals
        /// are perpendicular to the edge; the mean normal of a patch is not, and for nearly opposite normals its tilt decides the direction of the sum. False where n1 + n2 is good
        /// (every crease of two faces with their own normals) or is no blade.
        /// </summary>
        internal static bool blade_rim_direction(Vector3d pa, Vector3d pb, Vector3d pc0, Vector3d n1, Vector3d n2, double miterLimit, out Vector3d rim)
        {
            rim = Vector3d.Zero;
            Vector3d sum = n1 + n2;
            double sumLen = sum.Length;
            if (!(sumLen > 1e-12) || !is_blade(n1, n2, miterLimit) || !safe_normalize(pb - pa, out Vector3d edge, out _))
                return false;
            if (Math.Abs(sum.Dot(edge)) <= BladeTilt * sumLen)
                return false;
            // (the same bits whichever of the two normals the caller lists first, #2051: the order changes the sign only, and the face decides it)
            if (!safe_normalize((n1 - n2).Cross(edge), out rim, out _))
                return false;
            if (rim.Dot(pc0 - pa) > 0)
                rim = -rim;
            return true;
        }

        /// <summary> (#2062) the point x of the plane through rim and n with n . x = 1 and rim . x = miterLimit: where the offset plane of a blade's face meets the bevel </summary>
        internal static Vector3d blade_bevel_point(Vector3d rim, Vector3d n, double miterLimit) => miterLimit * rim + (1.0 - miterLimit * rim.Dot(n)) * blade_bevel_slide(rim, n);

        /// <summary> (#2062) the vector w of the plane through rim and n with n . w = 1 and rim . w = 0: moves a point of the bevel plane onto a shifted plane of the face </summary>
        internal static Vector3d blade_bevel_slide(Vector3d rim, Vector3d n)
        {
            Vector3d w = n - rim.Dot(n) * rim;
            return w / w.LengthSquared;
        }

        /// <summary> how far behind its vertex a corner may reach (-axis . x), in units of d: 0.01, less at short edges </summary>
        internal static double back_stop_rhs(List<(Vector3d dir, double rhs, double maxLenNorm)> edges)
        {
            double rhs = 0.01;
            for (int i = 0; i < edges.Count; ++i)
                rhs = Math.Min(rhs, 0.25 * edges[i].maxLenNorm);
            return rhs;
        }

        /// <summary>
        /// (#2062) True where the back stop of a corner (-axis . x at most <paramref name="backStopRhs"/>) cuts into the cone of the vertex, the points with dir . x at most 0 for every edge:
        /// those within 1 are the points the corner has to cover. It never does where the axis is a combination of the reversed edge directions, as at an ordinary convex corner; the mean of a
        /// blade's normals can point anywhere.
        /// </summary>
        internal static bool back_stop_cuts_vertex_cone(List<(Vector3d dir, double rhs, double maxLenNorm)> edges, Vector3d axis, double backStopRhs)
        {
            // (the box holds the unit ball; -axis . x is largest at a vertex of the clipped box)
            var cone = ConvexPolyhedron.CreateBox(1.0);
            for (int i = 0; i < edges.Count; ++i)
                if (!cone.Clip(edges[i].dir, 0.0, 1e-12))
                    return false;
            var used = cone.CollectUsedVertexIndices();
            for (int i = 0; i < used.Count; ++i)
                if (-axis.Dot(cone.Verts[used[i]]) > 0.1 * backStopRhs)
                    return true;
            return false;
        }

        /// <summary>
        /// (#2062) Two of the bevels at a vertex differ, in any bit: a rim corner, or a tip that is only nearly straight, whose two wedges do not share their cap. A straight tip of two
        /// coplanar patches with a vertex in its middle has one bevel direction, its wedges share the cap (#2051), and it needs no corner
        /// </summary>
        internal static bool has_two_bevels(List<(Vector3d n, double rhs)> planes)
        {
            if (planes != null)
                for (int i = 1; i < planes.Count; ++i)
                    if (planes[i].n != planes[0].n)
                        return true;
            return false;
        }
    }
}
