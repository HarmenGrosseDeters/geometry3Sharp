// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary> The outcome of <see cref="PolyhedralGeodesicDistance.TracePath(int)"/>. </summary>
    public enum PolyhedralGeodesicPathStatus
    {
        /// <summary> Points is the shortest path from Source to the target; Length is its length </summary>
        Ok,
        /// <summary> the last Compute did not end with Ok or PartiallyReached (it was not called, or ended with WindowLimit, Cancelled, NoSource, ...): no path, empty Points </summary>
        NotComputed,
        /// <summary> a vertex id that is not a vertex, a triangle id that is not a triangle, or barycentric coordinates that are negative, not finite or do not sum to 1: no path </summary>
        InvalidTarget,
        /// <summary> the target has no distance (cut off by MaxDistance, in another component than every source, or one of the UnreachedVertices): no path </summary>
        Unreached,
        /// <summary> the unfolding of the path did not end at a source (the walk left the mesh at a boundary, or ran out of its step budget), or ended at one with a path
        /// whose length is not the distance. <b>Points is not a path</b>: it holds the points the walk found, in target-to-source order; only Distance and Source are
        /// meaningful (for a point in a triangle after a Proven run only Distance: Source is -1). Rare on ordinary meshes; next to triangles narrower than about 1e-5 of the extent a few percent of the targets end here (hardly any where the run is Proven) </summary>
        TraceFailed
    }

    /// <summary> A point of a surface path: where it is on the mesh. </summary>
    public struct SurfacePathPoint
    {
        /// <summary> the 3D position (for a point on an edge: the edge's first vertex plus T times the edge vector) </summary>
        public Vector3d Position;
        /// <summary> the mesh vertex the point is at, or -1 </summary>
        public int Vertex;
        /// <summary> the edge the point is in the interior of, or -1 (for a vertex, and for the target point of a face-point query) </summary>
        public int Edge;
        /// <summary> for a point on an edge: the fraction of the way from the edge's first vertex (DMesh3.GetEdgeV(Edge).a) to its second, in (0, 1); else 0 </summary>
        public double T;
        /// <summary> -1, except for the target of a face-point query: the triangle that contains it </summary>
        public int Face;
    }

    /// <summary>
    /// The shortest path on the surface from the nearest source to a target (<see cref="PolyhedralGeodesicDistance.TracePath(int)"/>).
    /// Points go from the source to the target. Between two consecutive points the path is a straight segment inside one triangle:
    /// Faces[i] is that triangle for the segment from Points[i] to Points[i + 1] (for a segment along an edge, one of the two triangles of the edge).
    /// A point of the path is a vertex, a point in the interior of an edge, or (the last point of a face-point query) a point in a triangle; the path bends only at
    /// vertices with an angle of at least 2 pi (saddles, boundary vertices).
    /// </summary>
    public sealed class PolyhedralGeodesicPath
    {
        public PolyhedralGeodesicPathStatus Status { get; internal set; }
        /// <summary> the source the path starts at (any of several that are equally near), -1 unless the path was found or TraceFailed </summary>
        public int Source { get; internal set; } = -1;
        /// <summary> the distance of the target from the sources: Distance[v] of the run for a vertex, for a point in a triangle the smallest length of a straight segment
        /// from the point to a window of the triangle's edges or to a corner plus the corner's distance; NaN if there is no distance </summary>
        public double Distance { get; internal set; } = double.NaN;
        /// <summary> the sum of the lengths of the segments between consecutive Points (in 3D); equals Distance to about 1e-14 relative on ordinary meshes; next to narrow triangles it can be up to 1e-6 of the extent longer (GEODESICS_PROOFS.md A.8); 0 unless Status is Ok </summary>
        public double Length { get; internal set; }
        public List<SurfacePathPoint> Points { get; internal set; } = new List<SurfacePathPoint>();
        public List<int> Faces { get; internal set; } = new List<int>();
    }

    public sealed partial class PolyhedralGeodesicDistance
    {
        /// <summary> test hook: a cap on the steps of one trace (a step is one triangle crossed or one edge walked); 0 means 2 x triangles + 16 </summary>
        internal int TraceStepCap;

        /// <summary>
        /// The shortest path from the nearest source to the vertex <paramref name="targetVertex"/> (the vertex of the last <see cref="Compute"/>): backtracing through the
        /// windows (Mitchell, Mount and Papadimitriou 1987; Surazhsky et al. 2005): the run records at every vertex how its distance arose (the window and the unfolded
        /// image of its origin, or the edge from a pseudo-source), and the path is the straight line to that image, unfolded back across the triangles it crosses until it reaches
        /// a vertex (a pseudo-source or a source), where it continues with that vertex's record. Valid until the next Compute; the mesh must not change in between. Only reads the instance: calls may run concurrently with each other, not with Compute. Assumes no edge much shorter than 1e-7 of the extent (GEODESICS_PROOFS.md A.8).
        /// Costs memory: 32 bytes per vertex are kept during Compute for this, and the run's windows stay in memory after it.
        /// </summary>
        public PolyhedralGeodesicPath TracePath(int targetVertex)
        {
            var res = new PolyhedralGeodesicPath();
            if (!CanTrace()) { res.Status = PolyhedralGeodesicPathStatus.NotComputed; return res; }
            if (targetVertex < 0 || targetVertex >= Mesh.MaxVertexID || !Mesh.IsVertex(targetVertex)) { res.Status = PolyhedralGeodesicPathStatus.InvalidTarget; return res; }
            if (split != null) return PathOnSplit(targetVertex);
            if (!(Distance[targetVertex] < double.PositiveInfinity)) { res.Status = PolyhedralGeodesicPathStatus.Unreached; return res; }
            res.Distance = Distance[targetVertex]; res.Source = NearestSource[targetVertex];
            var pts = new List<SurfacePathPoint> { VertexPoint(targetVertex) }; var fcs = new List<int>();
            if (Proven) { var way = new List<PolyhedralGeodesicCheck.Step>(); return Finish(res, pts, fcs, proof.PathFrom(targetVertex, way) && AddSteps(way, pts, fcs)); }
            int steps = 0;
            bool ok = Walk(targetVertex, pts, fcs, ref steps);
            return Finish(res, pts, fcs, ok);
        }

        /// <summary>
        /// The shortest path from the nearest source to the point with the barycentric coordinates <paramref name="barycentric"/> in the triangle <paramref name="triangle"/>
        /// (in the order of <c>DMesh3.GetTriangle</c>). The distance of the point is the smallest of: a corner's distance plus the straight segment to the point, and
        /// sigma + the distance to the unfolded origin image over every window of the triangle's three edges that the segment to the image crosses.
        /// A point that is a corner (one coordinate 1, the others 0) gives exactly the result of the vertex query. See <see cref="TracePath(int)"/>.
        /// <para><see cref="MaxErrorBound"/> is stated for the vertices. Next to needle triangles the distance of a point can be off by more, by up to about 1e-6 of the extent.</para>
        /// <para>After a <see cref="Proven"/> run Distance is the length of the path, rounded up, so never below the true distance. It is accepted where it is within 1e-6 of the extent of the
        /// smallest value that the proven intervals on the triangle's edges give the point; the true distance is not below that value by more than the run's error. If no such path is found, the result is TraceFailed and Distance is that value.</para>
        /// </summary>
        public PolyhedralGeodesicPath TracePath(int triangle, Vector3d barycentric)
        {
            var res = new PolyhedralGeodesicPath();
            if (!CanTrace()) { res.Status = PolyhedralGeodesicPathStatus.NotComputed; return res; }
            double b0 = barycentric.x, b1 = barycentric.y, b2 = barycentric.z;
            if (triangle < 0 || triangle >= Mesh.MaxTriangleID || !Mesh.IsTriangle(triangle) || !(b0 >= -1e-12 && b1 >= -1e-12 && b2 >= -1e-12) || !(Math.Abs(b0 + b1 + b2 - 1) <= 1e-9) || double.IsNaN(b0 + b1 + b2))
            { res.Status = PolyhedralGeodesicPathStatus.InvalidTarget; return res; }
            Index3i tri = Mesh.GetTriangle(triangle);
            if (b0 == 1 && b1 == 0 && b2 == 0) return TracePath(tri.a);
            if (b1 == 1 && b0 == 0 && b2 == 0) return TracePath(tri.b);
            if (b2 == 1 && b0 == 0 && b1 == 0) return TracePath(tri.c);
            if (split != null) return PathOnSplit(triangle, barycentric);
            Vector3d pa = Mesh.GetVertex(tri.a) - frameOrigin, pb = Mesh.GetVertex(tri.b) - frameOrigin, pc = Mesh.GetVertex(tri.c) - frameOrigin;
            double wsum = Math.Max(b0, 0) + Math.Max(b1, 0) + Math.Max(b2, 0);   // normalised: a sum within 1e-9 of 1 is accepted
            Vector3d p = (Math.Max(b0, 0) * pa + Math.Max(b1, 0) * pb + Math.Max(b2, 0) * pc) / wsum;
            if (Proven) return ProvenPath(res, triangle, p);
            // candidates: the corners (straight segment inside the triangle) and the windows on the three edge sides that enter the triangle
            double best = double.PositiveInfinity; int bestCorner = -1, bestE = -1, bestSide = -1, bestOrigin = -1; double bestSx = 0, bestSy = 0, bestPx = 0, bestPy = 0;
            for (int k = 0; k < 3; ++k) {
                int v = tri[k];
                double dv = (dist[v] <= maxDistU && dist[v] < double.PositiveInfinity) ? dist[v] : double.NaN;                        // NaN beyond MaxDistance (dist[] holds tentative values there)
                if (!(dv < double.PositiveInfinity)) continue;
                double c = dv + Down(p - (Mesh.GetVertex(v) - frameOrigin)).Length;
                if (c < best) { best = c; bestCorner = v; bestE = -1; }
            }
            Index3i te = Mesh.GetTriEdges(triangle);
            double tol = 64 * cEps;
            Vector3d pUnit = Down(p);
            for (int k = 0; k < 3; ++k) {
                int e = te[k]; int side = SideOf(e, triangle);
                Index2i ev = Mesh.GetEdgeV(e); double L = elen[e];
                PlacePoint(ev.a, ev.b, pUnit, L, out double px, out double py);
                for (int c = head[side]; c >= 0; c = Next(c)) {
                    ref Window w = ref W(c);
                    if (!(w.B1 > w.B0)) continue;
                    double sy = Math.Min(w.Sy, 0);
                    double x = py > 0 ? px + (w.Sx - px) * (py / (py - sy)) : px;
                    if (x < w.B0 - tol || x > w.B1 + tol) continue;
                    double cand = w.Sigma + Hyp(px - w.Sx, py - w.Sy);
                    if (cand < best) { best = cand; bestCorner = -1; bestE = e; bestSide = side; bestOrigin = w.Origin; bestSx = w.Sx; bestSy = w.Sy; bestPx = px; bestPy = py; }
                }
            }
            // (the same floor as for vertices, #3320)
            if (sources.Length <= ChordSourceLimit && best < double.PositiveInfinity) {
                double L = double.PositiveInfinity;
                foreach (int s in sources) L = Math.Min(L, ChordLower(pUnit.x, pUnit.y, pUnit.z, vx[s], vy[s], vz[s]));
                if (L - best > 64 * cEps) best = L;
            }
            if (!(best <= maxDistU && best < double.PositiveInfinity)) { res.Status = PolyhedralGeodesicPathStatus.Unreached; return res; }
            res.Distance = Up(best);
            var target = new SurfacePathPoint { Position = p + frameOrigin, Vertex = -1, Edge = -1, T = 0, Face = triangle };
            var pts = new List<SurfacePathPoint> { target }; var fcs = new List<int>();
            int steps = 0; bool ok; int via;
            if (bestE < 0) {
                res.Source = near[bestCorner];
                pts.Add(VertexPoint(bestCorner)); fcs.Add(triangle);
                ok = Walk(bestCorner, pts, fcs, ref steps);
            } else {
                res.Source = near[bestOrigin];
                via = TraceLeg(bestE, bestSide, bestSx, bestSy, bestOrigin, bestPx, bestPy, triangle, pts, fcs, ref steps);
                ok = via >= 0 && Walk(via, pts, fcs, ref steps);
            }
            return Finish(res, pts, fcs, ok);
        }

        bool CanTrace() => (Status == PolyhedralGeodesicStatus.Ok || Status == PolyhedralGeodesicStatus.PartiallyReached) && (split != null || (Proven ? proof != null : vrec != null)) && Distance != null;

        // the path that bounds a distance of the second attempt from above: its points as the proof found them, next to needles too
        bool AddSteps(List<PolyhedralGeodesicCheck.Step> way, List<SurfacePathPoint> pts, List<int> fcs)
        {
            foreach (PolyhedralGeodesicCheck.Step s in way) {
                int along = pts[pts.Count - 1].Edge;
                if (s.Triangle >= 0) fcs.Add(s.Triangle); else { Index2i et = Mesh.GetEdgeT(along); fcs.Add(et.a >= 0 ? et.a : et.b); }
                pts.Add(s.Vertex >= 0 ? VertexPoint(s.Vertex) : EdgePoint(s.Edge, s.At / proof.L[s.Edge] * elen[s.Edge]));
            }
            return true;
        }

        // p: the point, from frameOrigin. Its distance is the length of the path, rounded up, as at a vertex. Where no path of about the least value was found, it is that value, which has the proven lower bound
        PolyhedralGeodesicPath ProvenPath(PolyhedralGeodesicPath res, int triangle, Vector3d p)
        {
            var way = new List<PolyhedralGeodesicCheck.Step>(); Vector3d q = Down(p); bool rounded = false;
            bool ok = proof.PathFrom(triangle, q.x, q.y, q.z, way, out double length, out double least);
            ok = ok && length - least <= ProvenTolerance * extent; double d = ok ? length : least;
            if (!(d <= maxDistU && d < double.PositiveInfinity)) { res.Status = PolyhedralGeodesicPathStatus.Unreached; return res; }
            res.Distance = UpOutward(d, ref rounded); if (ok) res.Source = way[way.Count - 1].Vertex;
            var pts = new List<SurfacePathPoint> { new SurfacePathPoint { Position = p + frameOrigin, Vertex = -1, Edge = -1, T = 0, Face = triangle } }; var fcs = new List<int>();
            return Finish(res, pts, fcs, ok && AddSteps(way, pts, fcs));
        }

        PolyhedralGeodesicPath Finish(PolyhedralGeodesicPath res, List<SurfacePathPoint> pts, List<int> fcs, bool ok)
        {
            if (!ok) { res.Status = PolyhedralGeodesicPathStatus.TraceFailed; res.Points = pts; res.Faces = fcs; return res; }
            // the walk runs in rounded unfoldings: a path that does not have the distance's length went a wrong way (narrow triangles) and is not returned as one
            double len = LengthOf(pts), distance = Down(res.Distance), limit = 1e-6 * extent;
            if (len - distance > PathSlack * extent) {
                if (len - distance > limit) limit = 1e-9 * extent;       // (a walk that went wrong is returned only where it could be put right)
                if (EndAtMissedVertices(pts, fcs)) len = LengthOf(pts);
            }
            bool off = !(Math.Abs(len - distance) <= limit);
            if (off) { res.Status = PolyhedralGeodesicPathStatus.TraceFailed; res.Points = pts; res.Faces = fcs; return res; }
            pts.Reverse(); fcs.Reverse();
            res.Source = pts[0].Vertex;                      // the vertex the walk ended at (a source); equals the root of the run except at near ties
            len = Up(len);
            res.Status = PolyhedralGeodesicPathStatus.Ok; res.Points = pts; res.Faces = fcs; res.Length = len;
            return res;
        }

        internal const double PathSlack = 1e-12;     // of the extent: the paths of ordinary meshes are closer to the distance

        double LengthOf(List<SurfacePathPoint> pts)
        {
            double len = 0;
            for (int i = pts.Count - 2; i >= 0; --i) len += Down(pts[i + 1].Position - pts[i].Position).Length;      // (from the source end: the order of the returned points)
            return len;
        }

        // A narrow triangle turns the unfolded origin image by about eps / width, so the walk can pass beside a vertex that the shortest path goes through, and then runs round it. Where consecutive
        // points lie on edges of one vertex, the path through that vertex runs in the same triangles; it is taken where it is shorter. So the result stays a path on the surface and only gets shorter.
        internal bool EndAtMissedVertices(List<SurfacePathPoint> pts, List<int> fcs)
        {
            bool changed = false;
            for (bool again = true; again;) {       // (it ends: every change leaves fewer points on edges; a vertex taken late can make an earlier one shorter)
                again = false;
                for (int i = 1; i + 1 < pts.Count; ++i) {
                    if (pts[i].Edge < 0) continue;
                    Index2i ev = Mesh.GetEdgeV(pts[i].Edge);
                    if (TryThrough(ev.a, i, pts, fcs) || TryThrough(ev.b, i, pts, fcs)) again = changed = true;
                }
            }
            return changed;
        }

        bool TryThrough(int v, int first, List<SurfacePathPoint> pts, List<int> fcs)
        {
            int last = first;
            while (first > 0 && IsAtOrOnEdgeOf(pts[first - 1], v)) --first;
            while (last + 1 < pts.Count && IsAtOrOnEdgeOf(pts[last + 1], v)) ++last;
            SurfacePathPoint through = VertexPoint(v);
            double before = 0, after = 0;
            for (int i = Math.Max(first - 1, 0); i <= last && i + 1 < pts.Count; ++i) before += Down(pts[i + 1].Position - pts[i].Position).Length;
            if (first > 0) after += Down(through.Position - pts[first - 1].Position).Length;
            if (last + 1 < pts.Count) after += Down(pts[last + 1].Position - through.Position).Length;
            if (!(after < before)) return false;
            pts.RemoveRange(first, last - first); fcs.RemoveRange(first, last - first);
            pts[first] = through;
            return true;
        }

        bool IsAtOrOnEdgeOf(in SurfacePathPoint p, int v)
        {
            if (p.Edge < 0) return p.Vertex == v;
            Index2i ev = Mesh.GetEdgeV(p.Edge);
            return ev.a == v || ev.b == v;
        }

        SurfacePathPoint VertexPoint(int v) => new SurfacePathPoint { Position = Mesh.GetVertex(v), Vertex = v, Edge = -1, T = 0, Face = -1 };

        SurfacePathPoint EdgePoint(int e, double x)
        {
            Index2i ev = Mesh.GetEdgeV(e); double L = elen[e];
            if (x <= 0) return VertexPoint(ev.a);
            if (x >= L) return VertexPoint(ev.b);
            double t = x / L; Vector3d a = Mesh.GetVertex(ev.a), b = Mesh.GetVertex(ev.b);
            return new SurfacePathPoint { Position = a + (b - a) * t, Vertex = -1, Edge = e, T = t, Face = -1 };
        }

        // the position of the point p in the frame of the edge (a at the origin, b on +x), on the side y >= 0
        void PlacePoint(int a, int b, Vector3d p, double L, out double x, out double y)
        {
            double ux = vx[b] - vx[a], uy = vy[b] - vy[a], uz = vz[b] - vz[a], wx = p.x - vx[a], wy = p.y - vy[a], wz = p.z - vz[a];
            double dot = ux * wx + uy * wy + uz * wz;
            double cx = uy * wz - uz * wy, cy = uz * wx - ux * wz, cz = ux * wy - uy * wx;
            x = dot / L; y = Math.Sqrt(cx * cx + cy * cy + cz * cz) / L;
        }

        // from the vertex v back to a source, following the records of the run; the points are appended (target to source order)
        bool Walk(int v, List<SurfacePathPoint> pts, List<int> fcs, ref int steps)
        {
            int cap = TraceStepCap > 0 ? TraceStepCap : 2 * Mesh.TriangleCount + 16;
            while (true) {
                if (++steps > cap) return false;
                switch (vrec[v].Kind) {
                    case 1: return true;
                    case 2: {
                        int u = vrec[v].Org; int e = Mesh.FindEdge(v, u);
                        if (e < 0) return false;
                        Index2i et = Mesh.GetEdgeT(e); fcs.Add(et.a >= 0 ? et.a : et.b); pts.Add(VertexPoint(u)); v = u; break;
                    }
                    case 3: {
                        int e = vrec[v].E, side = vrec[v].Side; Index2i ev = Mesh.GetEdgeV(e); double L = elen[e];
                        double px, py; int cf = -1;
                        if (v == ev.a) { px = 0; py = 0; } else if (v == ev.b) { px = L; py = 0; }
                        else { Place(ev.a, ev.b, v, L, out px, out py); cf = side >= 0 ? FaceOfSide(side) : -1; }
                        int u = TraceLeg(e, side, vrec[v].X, vrec[v].Y, vrec[v].Org, px, py, cf, pts, fcs, ref steps);
                        if (u < 0) return false;
                        v = u; break;
                    }
                    default: return false;
                }
            }
        }

        // One straight leg: from the point Q = (qx, qy) in the frame of the edge e (qy >= 0, in the triangle cf when qy > 0, else on the edge) to the unfolded image S = (sx, sy)
        // (sy <= 0) of a vertex, back across the triangles. The vertex the leg ends at (a corner of the triangle whose unfolded position is S) is returned and its point
        // appended, -1 on failure. side: the edge side the window entered (-1: a terminal window on a boundary edge).
        int TraceLeg(int e, int side, double sx, double sy, int origin, double qx, double qy, int cf, List<SurfacePathPoint> pts, List<int> fcs, ref int steps)
        {
            int cap = TraceStepCap > 0 ? TraceStepCap : 2 * Mesh.TriangleCount + 16;
            double posTolGlobal = 1e-9 * extent, posTol = posTolGlobal;
            int pf;
            { Index2i et = Mesh.GetEdgeT(e); if (side >= 0) pf = Other(e, FaceOfSide(side)); else pf = et.a >= 0 ? et.a : et.b; }
            sy = Math.Min(sy, 0);
            while (true) {
                if (pf < 0) return -1;
                if (++steps > cap) return -1;
                Index2i ev = Mesh.GetEdgeV(e); double L = elen[e];
                // (a height of exactly 0 is a needle or a target within rounding of the edge: the crossing still belongs to the path, unless its last point is already on this edge)
                if (qy > 0 || !IsOnEdge(pts[pts.Count - 1], e, ev)) {
                    double t = qy > 0 ? qy / (qy - sy) : 0;
                    double xx = Math.Min(Math.Max(qx + (sx - qx) * t, 0), L);
                    // the line crosses the edge at one of its end vertices: the leg ends there (a subpath of a shortest path is shortest: the vertex continues with its own record)
                    double tolX = qy > 0 ? Math.Min(posTolGlobal, 1e-6 * L) : 0;      // (at height 0 the last point itself lies there: the walk goes on along its own window)
                    int endV = xx <= tolX ? ev.a : (xx >= L - tolX ? ev.b : -1);
                    if (endV >= 0) { fcs.Add(cf); pts.Add(VertexPoint(endV)); return endV; }
                    fcs.Add(cf); pts.Add(EdgePoint(e, xx)); qx = xx; qy = 0;
                }
                int cp = Third(pf, ev.a, ev.b);
                Place(ev.a, ev.b, cp, L, out double cx, out double cy); double Cy = -cy;
                // the tolerance for 'at a vertex' is 1e-9 extent but at most a millionth of the smallest edge of the triangle: a feature near the tolerance would be snapped away
                posTol = Math.Min(posTolGlobal, 1e-6 * Math.Min(L, Math.Min(Hyp(cx, cy), Hyp(cx - L, cy))));
                // S at a corner: the leg ends there. S is the image of the vertex `origin`, and a narrow triangle on the way turns it by eps / width
                // (5e-9 for a width of 1e-7), far above posTol: at the origin itself the tolerance is that of the frames, or the walk goes on past it
                int corner = -1;
                if (cp == origin && Hyp(sx - cx, sy - Cy) <= posTolGlobal * 100) corner = origin;
                if (corner < 0)
                if (Hyp(sx, sy) <= posTol) corner = ev.a; else if (Hyp(sx - L, sy) <= posTol) corner = ev.b; else if (Hyp(sx - cx, sy - Cy) <= posTol) corner = cp;
                if (corner >= 0) {
                    if (pts[pts.Count - 1].Vertex != corner) { fcs.Add(pf); pts.Add(VertexPoint(corner)); }
                    return corner;
                }
                // the segment from Q to S passes through the third corner (the path runs along an edge of the triangle, or through a flat vertex): the leg ends at it
                {
                    double ddx = sx - qx, ddy = sy, dd = Hyp(ddx, ddy);
                    double tproj = ((cx - qx) * ddx + (Cy) * ddy) / dd;
                    double off = Math.Abs((cx - qx) * ddy - Cy * ddx) / dd;
                    if (off <= posTol && tproj > 0 && tproj < dd) { fcs.Add(pf); pts.Add(VertexPoint(cp)); return cp; }
                }
                // the ray from Q to S leaves the triangle through the edge (a, cp) or (b, cp): cross(C - Q, S - Q) < 0 means on the side of a
                double cr = (cx - qx) * sy + cy * (sx - qx);
                bool viaA = cr < 0;
                int third = viaA ? ev.b : ev.a;     // the corner not on the exit edge
                int u1 = viaA ? ev.a : ev.b;
                int e2 = Mesh.FindEdge(u1, cp);
                if (e2 < 0) return -1;
                Index2i ev2 = Mesh.GetEdgeV(e2); double L2 = elen[e2];
                // the positions of the corners in the current frame
                double ax = 0, ay = 0, bx = L, by = 0, ccx = cx, ccy = Cy;
                double p2ax, p2ay, p2bx, p2by, ptx, pty;
                { // ev2.a, ev2.b, third
                    Pos(ev2.a, ev.a, ev.b, cp, ax, ay, bx, by, ccx, ccy, out p2ax, out p2ay);
                    Pos(ev2.b, ev.a, ev.b, cp, ax, ay, bx, by, ccx, ccy, out p2bx, out p2by);
                    Pos(third, ev.a, ev.b, cp, ax, ay, bx, by, ccx, ccy, out ptx, out pty);
                }
                double dx = p2bx - p2ax, dy = p2by - p2ay, dl = Hyp(dx, dy); double ux = dx / dl, uy = dy / dl;
                double sg = (ux * (pty - p2ay) - uy * (ptx - p2ax)) >= 0 ? 1 : -1;
                Map(ux, uy, sg, p2ax, p2ay, qx, 0, out double nqx, out double nqy);
                Map(ux, uy, sg, p2ax, p2ay, sx, sy, out double nsx, out double nsy);
                // rounding: the exit edge is in the triangle's frame at y = 0, S beyond it
                // Q is the last point; when that is the vertex shared with the exit edge, Q stays on the exit edge and the ray turns around the vertex (no snapping by a distance:
                // in a sliver triangle a point far along the edge is close to the line of the next edge)
                if (pts[pts.Count - 1].Vertex == u1) nqy = 0; else if (nqy < 0) nqy = 0;
                if (nsy > 0) nsy = 0;
                cf = pf; pf = Other(e2, pf); e = e2; qx = nqx; qy = nqy; sx = nsx; sy = nsy;
            }
        }

        static bool IsOnEdge(in SurfacePathPoint p, int e, Index2i ends) => p.Vertex >= 0 ? p.Vertex == ends.a || p.Vertex == ends.b : p.Edge == e;

        // The error of a distance that is too short is at most the length of any path on the surface less the distance (GEODESICS_PROOFS.md A.15, #3492). Next to a needle a window's Xi holds
        // the detour of its whole opened interval, although the vertex it reaches is hit by a real ray. So where xiV is large, the path to the vertex is traced back to the next
        // vertex, whose own bound is known (ascending distances), and its length bounds the true distance. A trace that fails changes nothing. An edge bounds both errors: the true
        // distances of its ends differ by at most its length.
        // The path that bounds the error decides the source too: the value itself can come from a window whose own error is far larger than the bound stated here, and so from a source far away (#3930)
        void LimitByPaths(bool finished = true)     // (finished false, at a stop: only the bound for too short, which holds at any time; cov holds only for vertices that no later window lowers)
        {
            List<int> large = null;
            for (int v = 0; v < dist.Length; ++v)
                if (Mesh.IsVertex(v) && dist[v] <= maxDistU && dist[v] < double.PositiveInfinity && (finished ? Math.Max(xiV[v], cov[v]) : xiV[v]) > PathLimit * extent) (large ?? (large = new List<int>())).Add(v);
            if (large == null) return;
            large.Sort((a, b) => dist[a] != dist[b] ? dist[a].CompareTo(dist[b]) : a.CompareTo(b));
            var pts = new List<SurfacePathPoint>(); var fcs = new List<int>();
            foreach (int v in large) {
                double least = 0, most = double.PositiveInfinity; int source = -1;
                void Bound(double length, int from) { if (length < most) { most = length; source = from; } }
                if (xiV[v] > PathLimit * extent) { double length = PathToNextVertex(v, pts, fcs, out int next); if (next >= 0) Bound(length, near[next]); }
                if (AbsorbCopies) Bound(upper[v] * (1 + 4 * Eps), upperRoot[v]);        // (another window's bound can be smaller than that of the one whose value stayed)
                foreach (int e in Mesh.VtxEdgesItr(v)) {        // (an edge is a path too: next to a needle the neighbour is close)
                    Index2i ev = Mesh.GetEdgeV(e); int u = ev.a == v ? ev.b : ev.a;
                    if (!(dist[u] <= maxDistU && dist[u] < double.PositiveInfinity)) continue;
                    Bound(AddLength(dist[u] + xiV[u], elen[e]), near[u]); least = Math.Max(least, dist[u] - AddLength(cov[u], elen[e]));
                }
                if (most < dist[v] + xiV[v]) near[v] = source;
                xiV[v] = Math.Min(xiV[v], Math.Max(0, most - dist[v]) + cEps); if (finished) cov[v] = Math.Min(cov[v], Math.Max(0, dist[v] - least) + cEps);
            }
        }
        internal const double PathLimit = 1e-8;

        // an upper bound of the true distance of v: the length of the traced path to the next vertex on it plus that vertex's bound; infinite where the trace is not a path
        double PathToNextVertex(int v, List<SurfacePathPoint> pts, List<int> fcs, out int next)
        {
            next = -1; VRec rec = vrec[v]; if (rec.Kind != 3) return double.PositiveInfinity;      // (an edge: its neighbour gives the bound)
            pts.Clear(); fcs.Clear(); pts.Add(VertexPoint(v));
            Index2i ev = Mesh.GetEdgeV(rec.E); double L = elen[rec.E], px = 0, py = 0; int cf = -1, steps = 0;
            if (v == ev.b) px = L; else if (v != ev.a) { Place(ev.a, ev.b, v, L, out px, out py); cf = rec.Side >= 0 ? FaceOfSide(rec.Side) : -1; }
            int u = TraceLeg(rec.E, rec.Side, rec.X, rec.Y, rec.Org, px, py, cf, pts, fcs, ref steps);
            if (u < 0 || u == v || !(dist[u] <= maxDistU) || pts.Count != fcs.Count + 1) return double.PositiveInfinity;
            next = u; double sum = dist[u] + xiV[u]; Vector3d p = InFrameOf(pts[0]);
            for (int i = 0; i < fcs.Count; ++i) {
                if (!OnFace(pts[i], fcs[i]) || !OnFace(pts[i + 1], fcs[i])) return double.PositiveInfinity;
                Vector3d q = InFrameOf(pts[i + 1]);
                sum = AddLength(sum, (q - p).Length); p = q;
            }
            return sum;
        }

        // (upwards: cEps holds the rounding of both points and of the length, the factor that of the sums, also for a path much longer than the extent)
        double AddLength(double sum, double length) => (sum + length + cEps) * (1 + 8 * Eps);

        internal bool OnFace(in SurfacePathPoint p, int t)
        {
            if (t < 0 || (p.Vertex < 0 && (p.Edge < 0 || !(p.T >= 0 && p.T <= 1)))) return false;
            Index3i tri = Mesh.GetTriangle(t); Index2i ev = p.Vertex >= 0 ? new Index2i(p.Vertex, p.Vertex) : Mesh.GetEdgeV(p.Edge);
            return (tri.a == ev.a || tri.b == ev.a || tri.c == ev.a) && (tri.a == ev.b || tri.b == ev.b || tri.c == ev.b);
        }

        // the point in the units and the frame of the run
        Vector3d InFrameOf(in SurfacePathPoint p)
        {
            if (p.Vertex >= 0) return new Vector3d(vx[p.Vertex], vy[p.Vertex], vz[p.Vertex]);
            Index2i ev = Mesh.GetEdgeV(p.Edge); Vector3d a = new Vector3d(vx[ev.a], vy[ev.a], vz[ev.a]), b = new Vector3d(vx[ev.b], vy[ev.b], vz[ev.b]);
            return a + (b - a) * p.T;
        }

        static void Pos(int v, int a, int b, int c, double ax, double ay, double bx, double by, double cx, double cy, out double x, out double y)
        {
            if (v == a) { x = ax; y = ay; } else if (v == b) { x = bx; y = by; } else { x = cx; y = cy; }
        }

        // the point (x, y) in the frame with the origin (ox, oy), the x axis (ux, uy) and the y axis rotated by +-90 degrees (sg)
        static void Map(double ux, double uy, double sg, double ox, double oy, double x, double y, out double nx, out double ny)
        {
            double rx = x - ox, ry = y - oy;
            nx = rx * ux + ry * uy;
            ny = sg * (ux * ry - uy * rx);
        }
    }
}
