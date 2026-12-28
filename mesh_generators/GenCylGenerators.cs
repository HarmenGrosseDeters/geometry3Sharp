using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    /// <summary>
    /// Sweep a 2D Profile Polygon along a 3D Path.
    /// Supports closed and open paths, and capping open paths.
    /// The ring at a path point is halfway between the two segments that meet there, widened into a mitre joint, so
    /// that both segments keep the radius of the profile (a segment shorter than the profile counts in proportion to
    /// its length, and repeated points are passed over). The widening is at most MiterLimit (2 by default) and at most
    /// what the shorter segment can take; where the ring would still fold a segment over or press it flat, it is left
    /// unwidened or lies across the difference of the two neighbors.
    /// A mitre reaches further from the path than the profile does: up to MiterLimit times as far at a sharp corner
    /// (1.41 times at 90 degrees). Another part of the path that passes the outside of such a corner can therefore
    /// cross the tube although it is more than a diameter away from the path.
    /// Triangles face outward for either direction of the profile. Clockwise = true turns those of a
    /// counter-clockwise profile inward (reverse a clockwise profile for that).
    /// However caps are triangulated using a fan around a center vertex (which you
    /// can set using CapCenter). If Polygon is non-convex, this will have foldovers.
    /// In that case, you have to triangulate and append it yourself.
    /// 
    /// If your profile curve does not contain the polygon bbox center, 
    /// set OverrideCapCenter=true and set CapCenter to a suitable center point.
    /// 
    /// The output normals are currently set to those for a circular profile.
    /// Call MeshNormals.QuickCompute() on the output DMesh to estimate proper
    /// vertex normals
    /// 
    /// </summary>
    public class TubeGenerator : MeshGenerator
    {
        public List<Vector3d> Vertices;
        public Polygon2d Polygon;

        public bool Capped = true;

        // center of endcap triangle fan, relative to Polygon
        public bool OverrideCapCenter = false;
        public Vector2d CapCenter = Vector2d.Zero;

        public bool ClosedLoop = false;

        /// <summary>
        /// The largest factor by which a ring is widened at a corner, at least 1. At a sharp corner the tube reaches
        /// up to this many profile radii from the path. 1 does not widen: the tube stays within the profile radius of the
        /// path, and its segments narrow towards sharp corners. It does not mean fewer self-crossings: with a flat
        /// profile, for example, the tube crosses itself more often than with the default.
        /// </summary>
        public double MiterLimit = 2.0;

        // [TODO] Frame3d ??
        public Frame3f Frame = Frame3f.Identity;

        // set to true if you are going to texture this or want sharp edges
        public bool NoSharedVertices = true;

        public int startCapCenterIndex = -1;
        public int endCapCenterIndex = -1;

        public TubeGenerator()
        {
        }

        public TubeGenerator(Polygon2d tubePath, Frame3f pathPlane, Polygon2d tubeShape, int nPlaneNormal = 2)
        {
            Vertices = new List<Vector3d>();
            foreach (Vector2d v in tubePath.Vertices)
                Vertices.Add(pathPlane.FromPlaneUV((Vector2f)v, nPlaneNormal));
            Polygon = new Polygon2d(tubeShape);
            ClosedLoop = true;
            Capped = false;
        }
        public TubeGenerator(PolyLine2d tubePath, Frame3f pathPlane, Polygon2d tubeShape, int nPlaneNormal = 2)
        {
            Vertices = new List<Vector3d>();
            foreach (Vector2d v in tubePath.Vertices)
                Vertices.Add(pathPlane.FromPlaneUV((Vector2f)v, nPlaneNormal));
            Polygon = new Polygon2d(tubeShape);
            ClosedLoop = false;
            Capped = true;
        }
        public TubeGenerator(DCurve3 tubePath, Polygon2d tubeShape)
        {
            Vertices = new List<Vector3d>(tubePath.Vertices);
            Polygon = new Polygon2d(tubeShape);
            ClosedLoop = tubePath.Closed;
            Capped = ! ClosedLoop;
        }



        override public MeshGenerator Generate()
        {
            if (Polygon == null)
                Polygon = Polygon2d.MakeCircle(1.0f, 8);

            int NV = Vertices.Count;
            if (NV < 2)
                throw new ArgumentOutOfRangeException(nameof(Vertices), "TubeGenerator: a path needs at least two points");
            if (!(MiterLimit >= 1))
                throw new ArgumentOutOfRangeException(nameof(MiterLimit), "TubeGenerator: the miter limit is at least 1");
            int Slices = Polygon.VertexCount;
            int nRings = (ClosedLoop && NoSharedVertices) ? NV + 1 : NV;
            int nRingSize = (NoSharedVertices) ? Slices + 1 : Slices;
            int nCapVertices = (NoSharedVertices) ? Slices + 1 : 1;
            if (Capped == false || ClosedLoop == true)
                nCapVertices = 0;

            vertices = new VectorArray3d(nRings * nRingSize + 2 * nCapVertices);
            uv = new VectorArray2f(vertices.Count);
            normals = new VectorArray3f(vertices.Count);

            int quad_strips = (ClosedLoop) ? NV : NV-1;
            int nSpanTris = quad_strips * (2 * Slices);
            int nCapTris = (Capped && ClosedLoop == false) ? 2 * Slices : 0;
            triangles = new IndexArray3i(nSpanTris + nCapTris);

            // a clockwise profile would give a tube that is inside out
            bool flip = Clockwise || Polygon.IsClockwise;

            // the radius of the profile around the path: segments shorter than that barely say where the tube goes
            double size = 0;
            foreach (Vector2d pv in Polygon.Vertices)
                size = Math.Max(size, pv.Length);
            Ring[] rings = make_rings(size);

            Frame3f fCur = new Frame3f(Frame);
            Vector3d dv = rings[0].Direction;
            fCur.Origin = (Vector3f)Vertices[0];
            align_to(ref fCur, dv);
            Frame3f fStart = new Frame3f(fCur);

            // On a closed loop the propagated frame does not in general come back to fStart, it is
            // rotated around the tangent. Measure that rotation and spread it evenly over the rings,
            // so that the last ring matches the first one.
            float seam_twist = 0;
            if (ClosedLoop) {
                Frame3f fLoop = new Frame3f(fStart);
                for (int ri = 1; ri <= NV; ++ri)
                    align_to(ref fLoop, rings[ri % NV].Direction);
                seam_twist = MathUtil.PlaneAngleSignedD(fLoop.X, fStart.X, fStart.Z);
            }
            // spread over the points that differ from the one before, so that a copy gets the ring of its point
            int[] step = new int[NV + 1];
            for (int i = 1; i <= NV; ++i)
                step[i] = step[i - 1] + ((Vertices[i % NV] != Vertices[i - 1]) ? 1 : 0);

            double circumference = Polygon.ArcLength;
            double pathLength = CurveUtils.ArcLength(Vertices, ClosedLoop);
            double accum_path_u = 0;

            // generate tube
            for (int ri = 0; ri < nRings; ++ri) {
                int vi = ri % NV;

                // propagate frame
                Ring ring = rings[vi];
                Vector3d tangent = ring.Direction;
                fCur.Origin = (Vector3f)Vertices[vi];
                align_to(ref fCur, tangent);
                Frame3f fRing = (seam_twist != 0) ? fCur.Rotated(seam_twist * (float)step[ri] / (float)step[NV], 2) : fCur;

                // generate vertices
                int nStartR = ri * nRingSize;

                double accum_ring_v = 0;
                for (int j = 0; j < nRingSize; ++j) {
                    int k = nStartR + j;
                    Vector2d pv = Polygon.Vertices[j % Slices];
                    Vector2d pvNext = Polygon.Vertices[(j + 1) % Slices];
                    Vector3d v = fRing.FromPlaneUV((Vector2f)pv, 2);
                    // (the normal is that of the ring before it is widened)
                    vertices[k] = (ring.Widen == 1) ? v : v + (ring.Widen - 1) * (v - (Vector3d)fCur.Origin).Dot(ring.Bend) * ring.Bend;

                    uv[k] = new Vector2f(accum_path_u, accum_ring_v);
                    accum_ring_v += (pv.Distance(pvNext) / circumference);

                    Vector3f n = (Vector3f)(v - fCur.Origin).Normalized;
                    normals[k] = n;
                }

                int viNext = (ri + 1) % NV;
                double d = Vertices[vi].Distance(Vertices[viNext]);
                accum_path_u += d / pathLength;
            }


            // generate triangles
            int ti = 0;
            int nStop = (ClosedLoop && NoSharedVertices == false) ? nRings : (nRings - 1);
            for (int ri = 0; ri < nStop; ++ri) {
                int r0 = ri * nRingSize;
                int r1 = r0 + nRingSize;
                if (ClosedLoop && ri == nStop - 1 && NoSharedVertices == false)
                    r1 = 0;
                for (int k = 0; k < nRingSize - 1; ++k) {
                    triangles.Set(ti++, r0 + k, r0 + k + 1, r1 + k + 1, flip);
                    triangles.Set(ti++, r0 + k, r1 + k + 1, r1 + k, flip);
                }
                if (NoSharedVertices == false) {      // last quad if we aren't sharing vertices
                    int M = nRingSize-1;
                    triangles.Set(ti++, r0 + M, r0, r1, flip);
                    triangles.Set(ti++, r0 + M, r1, r1 + M, flip);
                }
            }

            if (Capped && ClosedLoop == false) {
                Vector2d c = (OverrideCapCenter) ? CapCenter : Polygon.Bounds.Center;

                // add endcap verts
                int nBottomC = nRings * nRingSize;
                vertices[nBottomC] = fStart.FromPlaneUV((Vector2f)c,2);
                uv[nBottomC] = new Vector2f(0.5f, 0.5f);
                normals[nBottomC] = -fStart.Z;
                startCapCenterIndex = nBottomC;

                int nTopC = nBottomC + 1;
                vertices[nTopC] = fCur.FromPlaneUV((Vector2f)c, 2);
                uv[nTopC] = new Vector2f(0.5f, 0.5f);
                normals[nTopC] = fCur.Z;
                endCapCenterIndex = nTopC;

                if (NoSharedVertices) {
                    // duplicate first loop and make a fan w/ bottom-center
                    int nExistingB = 0;
                    int nStartB = nTopC + 1;
                    for (int k = 0; k < Slices; ++k) {
                        vertices[nStartB + k] = vertices[nExistingB + k];
                        Vector2d vuv = ((Polygon[k] - c).Normalized + Vector2d.One) * 0.5;
                        uv[nStartB + k] = (Vector2f)vuv;
                        normals[nStartB + k] = normals[nBottomC];
                    }
                    append_disc(Slices, nBottomC, nStartB, true, flip, ref ti);

                    // duplicate second loop and make fan
                    int nExistingT = nRingSize * (nRings - 1);
                    int nStartT = nStartB + Slices;
                    for (int k = 0; k < Slices; ++k) {
                        vertices[nStartT + k] = vertices[nExistingT + k];
                        uv[nStartT + k] = uv[nStartB + k];
                        normals[nStartT + k] = normals[nTopC];
                    }
                    append_disc(Slices, nTopC, nStartT, true, !flip, ref ti);

                } else {
                    append_disc(Slices, nBottomC, 0, true, flip, ref ti);
                    append_disc(Slices, nTopC, nRingSize * (nRings-1), true, !flip, ref ti);
                }
            }

            return this;
        }


        // the ring at a path point: across Direction, stretched by Widen along Bend (a unit vector across Direction)
        internal struct Ring
        {
            public Vector3d Direction, Bend;
            public double Widen;
        }

        // Each corner gets the mitre ring (halfway between the segments, widened by 1 / cos(half the turn), limited)
        // unless that would fold a segment over, ie the two rings at its ends would cross within it. Such a corner
        // first loses the widening and then, if the segment still folds, takes the ring across the difference of its
        // neighbors. A segment that folds in the result therefore has that last kind of ring at both ends.
        internal Ring[] make_rings(double size)
        {
            const int Plain = 0, Halfway = 1, Mitre = 2;
            int NV = Vertices.Count;
            int[] before = distinct_neighbours(-1), after = distinct_neighbours(1);

            // copies of a point share one ring, kept at the first of them
            int[] first = new int[NV];
            for (int i = 0; i < NV; ++i)
                first[i] = (i > 0 && Vertices[i] == Vertices[i - 1]) ? first[i - 1] : i;
            if (ClosedLoop) {
                for (int i = 0; i < NV - 1 && Vertices[i] == Vertices[NV - 1] && first[i] == 0; ++i)
                    first[i] = first[NV - 1];
            }

            var level = new int[NV];
            var rings = new Ring[NV];
            for (int i = 0; i < NV; ++i) {
                if (first[i] != i)
                    continue;
                level[i] = Mitre;
                rings[i] = ring_at(i, Mitre, before, after, size);
            }

            // Folded segments, shortest first: an order that is the same wherever the path starts and whichever way it
            // runs, so that the rings do not depend on that.
            var todo = new SortedSet<(double length, double x, double y, double z, int start)>();
            void look_at(int a)
            {
                Vector3d p = Vertices[a], q = Vertices[after[a]];
                if (folds(q - p, rings[a], rings[first[after[a]]], size))
                    todo.Add(((q - p).LengthSquared, p.x + q.x, p.y + q.y, p.z + q.z, a));
            }
            for (int i = 0; i < NV; ++i) {
                if (first[i] == i && after[i] >= 0)
                    look_at(i);
            }

            while (todo.Count > 0) {
                var next = todo.Min;
                todo.Remove(next);
                int a = next.start, b = first[after[a]];
                int top = Math.Max(level[a], level[b]);
                if (top == Plain || folds(Vertices[after[a]] - Vertices[a], rings[a], rings[b], size) == false)
                    continue;
                foreach (int i in new[] { a, b }) {
                    if (level[i] != top)
                        continue;
                    level[i] = top - 1;
                    rings[i] = ring_at(i, level[i], before, after, size);
                    // the segments that end here are looked at again
                    if (after[i] >= 0)
                        look_at(i);
                    if (before[i] >= 0)
                        look_at(first[before[i]]);
                }
                look_at(a);
            }

            for (int i = 0; i < NV; ++i)
                rings[i] = rings[first[i]];
            return rings;
        }

        Ring ring_at(int i, int level, int[] before, int[] after, double size)
        {
            Vector3d from = (before[i] < 0) ? Vertices[i] : Vertices[before[i]];
            Vector3d to = (after[i] < 0) ? Vertices[i] : Vertices[after[i]];
            Ring plain = new Ring { Direction = (to - from).Normalized, Widen = 1 };
            if (level == 0)
                return plain;
            Ring ring = new Ring { Direction = path_direction(i, before, after, size), Widen = 1 };
            if (before[i] < 0 || after[i] < 0)
                return ring;
            Vector3d incoming = Vertices[i] - from, outgoing = to - Vertices[i];
            double inLength = incoming.Normalize(), outLength = outgoing.Normalize();
            // where the path all but turns back, the difference of the neighbors can lie less flat to the segments
            double flat = Math.Min(Math.Abs(ring.Direction.Dot(incoming)), Math.Abs(ring.Direction.Dot(outgoing)));
            if (Math.Min(Math.Abs(plain.Direction.Dot(incoming)), Math.Abs(plain.Direction.Dot(outgoing))) > flat + 1e-6)
                return plain;
            if (level == 1)
                return ring;
            double cos = 0.5 * (incoming + outgoing).Length;
            Vector3d bend = outgoing - incoming;
            bend -= bend.Dot(ring.Direction) * ring.Direction;
            if (cos > 1 - 1e-12 || bend.Normalize() < 1e-9)
                return ring;
            // a mitre reaches radius * tan(half the turn) along its segments: at most half of the shorter one
            double reach = 0.5 * Math.Min(inLength, outLength) / size;
            ring.Widen = Math.Min(Math.Min(MiterLimit, Math.Sqrt(1 + reach * reach)), 1 / cos);
            ring.Bend = bend;
            return ring;
        }

        // A ring point lies, along the segment, at most radius * |lean| from its path point: lean is the part of the
        // ring's normal across the segment (times the widening). The rings cross within the segment if the difference
        // of their leans reaches further than the segment is long.
        internal static bool folds(Vector3d segment, in Ring a, in Ring b, double size)
        {
            double length = segment.Normalize();
            if (a.Direction.Dot(segment) < 0 || b.Direction.Dot(segment) < 0)
                return true;
            Vector3d lean = a.Widen * (a.Direction - a.Direction.Dot(segment) * segment)
                - b.Widen * (b.Direction - b.Direction.Dot(segment) * segment);
            return !(length > size * lean.Length);
        }

        // The direction of the path at vertex i: halfway between the segments that meet there. A segment longer than
        // the profile counts the same however long it is (a difference of the neighbors leans towards the longer
        // segment and flattens the tube at corners), a shorter one in proportion to its length.
        Vector3d path_direction(int i, int[] before, int[] after, double size)
        {
            Vector3d incoming = (before[i] < 0) ? Vector3d.Zero : Vertices[i] - Vertices[before[i]];
            Vector3d outgoing = (after[i] < 0) ? Vector3d.Zero : Vertices[after[i]] - Vertices[i];
            double inLength = incoming.Normalize(), outLength = outgoing.Normalize();
            Vector3d sum = Math.Min(inLength, size) * incoming + Math.Min(outLength, size) * outgoing;
            double weight = Math.Min(size, Math.Max(inLength, outLength));
            if (weight > 0)
                sum /= weight;      // the longer segment counts as 1
            if (sum.Length < 1e-6)      // the path turns back on itself (or all points are equal)
                return outgoing;
            Vector3d halfway = sum.Normalized;
            // equal or short segments and straight paths: the difference of the neighbors is the same direction
            Vector3d chord = CurveUtils.GetTangent(Vertices, i, ClosedLoop);
            return (halfway.Dot(chord) > 1 - 1e-12) ? chord : halfway;
        }

        // for every vertex i the index of the first point before (step -1) or after (step 1) it that differs from it,
        // or -1. Copies of one point share the answer, so that a long run of them takes linear time.
        int[] distinct_neighbours(int step)
        {
            int NV = Vertices.Count;
            int[] found = new int[NV];
            // visit against the step: from the end of an open path, on a closed loop from the last copy of a run
            int first = (step > 0) ? NV - 1 : 0;
            if (ClosedLoop) {
                first = -1;
                for (int i = 0; i < NV && first < 0; ++i) {
                    if (Vertices[i] != Vertices[(i + step + NV) % NV])
                        first = i;
                }
                if (first < 0) {
                    for (int i = 0; i < NV; ++i)
                        found[i] = -1;
                    return found;
                }
            }
            for (int n = 0; n < NV; ++n) {
                int i = (first - n * step + NV) % NV;
                int next = i + step;
                if (ClosedLoop)
                    next = (next + NV) % NV;
                if (next >= 0 && next < NV && Vertices[i] == Vertices[next])
                    found[i] = found[next];
                else
                    found[i] = first_distinct(i, step);
            }
            return found;
        }

        int first_distinct(int i, int step)
        {
            int NV = Vertices.Count;
            for (int k = 1; k < NV; ++k) {
                int j = i + k * step;
                if (ClosedLoop)
                    j = (j % NV + NV) % NV;
                else if (j < 0 || j >= NV)
                    break;
                if ((Vertices[j] - Vertices[i]).Normalized != Vector3d.Zero)
                    return j;
            }
            return -1;
        }

        // the frame is carried along the path in float: without normalizing, the profile grows on long curved paths
        static void align_to(ref Frame3f f, Vector3d direction)
        {
            f.AlignAxis(2, (Vector3f)direction);
            if (Math.Abs(f.Rotation.LengthSquared - 1) > 1e-5f)
                f.Rotation = f.Rotation.Normalized;
        }
    }
}