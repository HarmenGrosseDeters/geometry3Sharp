// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using g3;

namespace gs
{
    public partial class MeshOffset
    {
        // (tests) false: the check for missing surface looks at every patch, as before (the answer is the same)
        internal bool UseCrossingProof = true;

        // The proof for cover_offset. bounds: what the band certificate proved for each triangle of the result; a triangle above band is a bad one. null: the result has a hole,
        // so it has no inside
        const double ProofRoom = 1.0 / 1024;
        internal static Func<DMeshAABBTree3, CrossingProof> crossing_proof(DMeshAABBTree3 tree, DMesh3 result, double[] bounds, double d, double near)
        {
            if (!result.IsClosed()) return null;
            double band = near * (1 - ProofRoom);
            var bad = new DMesh3(MeshComponents.None);
            foreach (int tid in result.TriangleIndices()) {
                if (bounds[tid] <= band) continue;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                result.GetTriVertices(tid, ref a, ref b, ref c);
                bad.AppendTriangle(bad.AppendVertex(a), bad.AppendVertex(b), bad.AppendVertex(c));
            }
            DMeshAABBTree3 badTree = bad.TriangleCount > 0 ? new DMeshAABBTree3(bad, true) : null;
            return (resultTree) => { var c = new CrossingProof(tree, resultTree, badTree, d, near, band); return c.Usable ? c : null; };
        }

        /// <summary>
        /// Proves for a piece of the offset surface of any size that all of it is near the result, from what the band certificate says (#3201).
        /// A piece is the set p + |d| u, with a point p of an input element and a unit direction u of a small set. Let every triangle of the result that
        /// is not in the list of the bad ones lie in the layer |sd - d| &lt;= band, and let reach be a little larger than band. Then the piece is within
        /// reach of the result if
        ///   (1) the inner copy p + (|d| - reach) u and the outer copy p + (|d| + reach) u do not touch the result, and
        ///   (2) the result, a closed surface, has one of the two copies inside and the other outside (the parity of the crossings at one point of each:
        ///       a copy is connected and does not touch the result, so the parity is the same all over it). It is counted along the line between the two points.
        /// The line from p + (|d| - reach) u to p + (|d| + reach) u then crosses the result, at most reach away from p + |d| u.
        /// (1) for the inner copy: p is at most |d| - reach away, so |sd| is at most that and sd - d is beyond the band, on whatever side of the input it is.
        /// (1) for the outer copy: every triangle of the input must be at least |d| + band away. It is if it lies below the plane through p with the normal u,
        /// raised by reach - band, for each p and u of the piece (the outer copy is |d| + reach above that plane), or if it is far enough from the copy's middle.
        /// Both copies must also be free of the bad triangles. A piece that is not proven is split by the caller, down to the patches of PatchSearch.
        /// </summary>
        internal sealed class CrossingProof
        {
            readonly DMeshAABBTree3 input, result, bad;
            readonly double ad, reach, room, slack;
            /// <summary> false: no room between band and within, or the distance too small against them </summary>
            public readonly bool Usable;
            /// <summary> a triangle of the input that was too near to the outer copy of the last piece, or InvalidID </summary>
            public int Blocker = DMesh3.InvalidID;

            // the piece in work: directions from u0 to u1 around the unit axis e (u0 = u1: a face), or within capRadius (a chord) of u0
            Vector3d at, u0, u1, e, middle;
            double capRadius, far, height;
            bool arc, blocked;
            readonly DMeshAABBTree3.TreeTraversal walk;

            /// <summary> within: what the piece has to be proven to be near to the result; band &lt; within: what the result's triangles are certified for, except those of bad (null: none) </summary>
            public CrossingProof(DMeshAABBTree3 input, DMeshAABBTree3 result, DMeshAABBTree3 bad, double d, double within, double band)
            {
                this.input = input; this.result = result; this.bad = bad;
                ad = Math.Abs(d); slack = 1e-11 * (1 + ad); reach = within - slack; room = reach - band - slack;
                Usable = room > slack && reach < 0.9 * ad;
                walk = new DMeshAABBTree3.TreeTraversal {
                    NextBoxDF = (box, depth) => !blocked && !box_clear(box),
                    NextTriangleF = (tid) => { if (!blocked && !triangle_clear(tid)) { blocked = true; Blocker = tid; } }
                };
            }

            /// <summary> the piece over a flat part of a face: p within radius of centre, in the plane through it with the normal n; error: of a point p + |d| n </summary>
            public bool Face(Vector3d centre, Vector3d n, double radius, double error)
            {
                arc = false; capRadius = 0; u0 = u1 = n;
                return proven(centre, n, radius, error);
            }

            /// <summary> the piece over an edge: p within half of centre along e, the directions from a to b (at most half a turn apart), both normal to e </summary>
            public bool Edge(Vector3d centre, Vector3d axis, double half, Vector3d a, Vector3d b, double angle, double error)
            {
                if (!(angle < 0.99 * Math.PI)) return false;
                arc = true; capRadius = 0; e = axis; u0 = a; u1 = b;
                double chord = 2 * (ad + reach) * Math.Sin(0.25 * angle);
                return proven(centre, (a + b).Normalized, Math.Sqrt(half * half + chord * chord), error);
            }

            /// <summary> the piece over a vertex: all directions within the chord radius of m </summary>
            public bool Vertex(Vector3d c, Vector3d m, double radius)
            {
                arc = false; capRadius = radius; u0 = u1 = m;
                return proven(c, m, (ad + reach) * radius, 0);
            }

            bool proven(Vector3d p, Vector3d m, double radius, double error)
            {
                height = room - error;
                if (!(height > 0)) return false;
                at = p;
                Vector3d outer = p + (ad + reach) * m, inner = p + (ad - reach) * m;
                double r = radius + error + slack;
                if (bad != null && (bad.FindNearestTriangle(outer, r) != DMesh3.InvalidID || bad.FindNearestTriangle(inner, r) != DMesh3.InvalidID)) return false;
                middle = outer; far = ad + reach - room + r; blocked = false;
                if (Blocker != DMesh3.InvalidID && !triangle_clear(Blocker)) return false;       // (mostly the same as for the larger piece)
                Blocker = DMesh3.InvalidID;
                input.DoTraversal(walk);
                if (blocked) return false;
                int parity = result.SegmentParity(inner, m, 2 * reach);
                return parity >= 0 ? parity == 1 : result.IsInside(outer) != result.IsInside(inner);
            }

            // the largest (w - p) u over the piece is at most height
            bool below(Vector3d w)
            {
                Vector3d v = w - at;
                double m = v.Dot(u0);
                if (capRadius > 0) return m + capRadius * v.Length <= height;
                if (!arc) return m <= height;
                double m1 = v.Dot(u1);
                if (m > height || m1 > height) return false;
                // (inside the arc it is larger only if v points between the two ends)
                v -= v.Dot(e) * e;
                if (v.Dot(u0 + u1) <= 0) return true;
                Vector3d side = u0.Cross(u1);
                if (u0.Cross(v).Dot(side) <= 0 || v.Cross(u1).Dot(side) <= 0) return true;
                return v.Length <= height;
            }

            bool triangle_clear(int tid)
            {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                input.Mesh.GetTriVertices(tid, ref a, ref b, ref c);
                if (below(a) && below(b) && below(c)) return true;
                return MeshQueries.TriDistanceSqr(input.Mesh, tid, middle) >= far * far;
            }

            bool box_clear(AxisAlignedBox3d box)
            {
                if (box.DistanceSquared(middle) >= far * far) return true;
                if (!arc && capRadius == 0) {
                    Vector3d c = box.Center, x = box.Extents;
                    return (c - at).Dot(u0) + x.x * Math.Abs(u0.x) + x.y * Math.Abs(u0.y) + x.z * Math.Abs(u0.z) <= height;
                }
                for (int i = 0; i < 8; ++i)
                    if (!below(box.Corner(i))) return false;
                return true;
            }
        }
    }
}
