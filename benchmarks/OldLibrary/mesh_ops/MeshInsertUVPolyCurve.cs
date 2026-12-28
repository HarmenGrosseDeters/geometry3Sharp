using System;
using System.Collections.Generic;
using System.Linq;

namespace g3
{

    /// <summary>
    /// Cut mesh with a path of 2D line segments
    /// Assumptions:
    ///   - mesh vertex x/y coordinates are 2D coordinates we want to use. Replace PointF if this is not the case.
    ///   - segments of Curve lie entirely within UV-triangles
    ///   
    /// Limitations:
    ///   - currently not robust to near-parallel line segments that are within epsilon-band of the
    ///     input loop. In this case, we will include all such segments in the 'cut' set, but we
    ///     will probably not be able to find a connected path through them. 
    ///   - not robust to degenerate geometry. Strongly recommend that you use Validate() and/or
    ///     preprocess the input mesh to remove degenerate faces/edges
    /// 
    /// </summary>
    public class MeshInsertUVPolyCurve
	{
		public DMesh3 Mesh;
        public PolyLine2d Curve;
        public bool IsLoop;             // if true, Curve is closed polygon

        // This function provides the UV-space coordinates. Default is to return vertex_pos.xy
        public Func<int, Vector2d> PointF;

        // this function sets UV-space coordinates. Default is to set x=x, y=y, z=0
        public Action<int, Vector2d> SetPointF;

        // the spans & loops take some compute time and can be disabled if you don't need it...
        public bool EnableCutSpansAndLoops = true;

        // probably always makes sense to use this...maybe not for very small problems?
        public bool UseTriSpatial = true;

        // Points and edges within this distance are considered the same. The default
        // value is relative to the largest UV dimension of the input curve.
        // Other values are absolute distances in UV space.
        public double SpatialEpsilon = MathUtil.ZeroTolerance;

        // Results

        // (ordered) vertex ids of Curve vertices after insertion into mesh
        public int[] CurveVertices;

        // (unordered) edges that lie on the curve.
        public HashSet<int> OnCutEdges;


        // Edge loops and spans inserted into the mesh by this operation
        public List<EdgeSpan> Spans;
        public List<EdgeLoop> Loops;



        public MeshInsertUVPolyCurve(DMesh3 mesh, PolyLine2d curve, bool isLoop = false)
		{
			Mesh = mesh;
            Curve = curve;
            IsLoop = isLoop;

            PointF = (vid) => { return Mesh.GetVertex(vid).xy; };
            SetPointF = (vid, pos) => { Mesh.SetVertex(vid, new Vector3d(pos.x, pos.y, 0)); };
        }


        public MeshInsertUVPolyCurve(DMesh3 mesh, Polygon2d loop)
        {
            Mesh = mesh;
            Curve = new PolyLine2d(loop.Vertices);
            IsLoop = true;

            PointF = (vid) => { return Mesh.GetVertex(vid).xy; };
            SetPointF = (vid, pos) => { Mesh.SetVertex(vid, new Vector3d(pos.x, pos.y, 0)); };
        }

        public MeshInsertUVPolyCurve(DMesh3 mesh, PolyLine2d path)
        {
            Mesh = mesh;
            Curve = new PolyLine2d(path.Vertices);
            IsLoop = false;

            PointF = (vid) => { return Mesh.GetVertex(vid).xy; };
            SetPointF = (vid, pos) => { Mesh.SetVertex(vid, new Vector3d(pos.x, pos.y, 0)); };
        }


        AxisAlignedBox2d uv_bounds()
        {
            AxisAlignedBox2d bounds = AxisAlignedBox2d.Empty;
            foreach (int vid in Mesh.VertexIndices()) {
                if (Mesh.GetVtxEdgeCount(vid) > 0)
                    bounds.Contain(PointF(vid));
            }
            return bounds;
        }


        static double uv_size(AxisAlignedBox2d bounds)
        {
            double size = bounds.MaxDim;
            return size > 0 && !double.IsInfinity(size) ? size : 1;
        }


        static Segment2d uv_segment(Vector2d a, Vector2d b, double normalizationEpsilon)
        {
            Vector2d direction = b - a;
            double length = direction.Normalize(normalizationEpsilon);
            return new Segment2d(0.5 * (a + b), direction, 0.5 * length);
        }


        public virtual ValidationStatus Validate(double fDegenerateTol = MathUtil.ZeroTolerancef)
		{
            if (fDegenerateTol == MathUtil.ZeroTolerancef)
                fDegenerateTol *= uv_size(Curve.Bounds);
            double dist_sqr_thresh = fDegenerateTol * fDegenerateTol;

            int nStop = IsLoop ? Curve.VertexCount - 1 : Curve.VertexCount;
            for ( int k = 0; k < nStop; ++k ) {
                Vector2d v0 = Curve[k];
                Vector2d v1 = Curve[(k + 1) % Curve.VertexCount];
                if (v0.DistanceSquared(v1) < dist_sqr_thresh)
                    return ValidationStatus.NearDenegerateInputGeometry;
            }

            foreach ( int eid in Mesh.EdgeIndices()) {
                Index2i ev = Mesh.GetEdgeV(eid);
                if (PointF(ev.a).DistanceSquared(PointF(ev.b)) < dist_sqr_thresh)
                    return ValidationStatus.NearDegenerateMeshEdges;
            }

			return ValidationStatus.Ok;
		}



        // we use this simple 2D bins data structure to speed up containment queries

        TriangleBinsGrid2d triSpatial;

        void spatial_add_triangle(int tid) {
            if (triSpatial == null)
                return;
            Index3i tv = Mesh.GetTriangle(tid);
            Vector2d a = PointF(tv.a), b = PointF(tv.b), c = PointF(tv.c);
            triSpatial.InsertTriangleUnsafe(tid, ref a, ref b, ref c);
        }
        void spatial_add_triangles(int t0, int t1) {
            if (triSpatial == null)
                return;
            spatial_add_triangle(t0);
            if (t1 != DMesh3.InvalidID)
                spatial_add_triangle(t1);
        }
        void spatial_remove_triangle(int tid) {
            if (triSpatial == null)
                return;
            Index3i tv = Mesh.GetTriangle(tid);
            Vector2d a = PointF(tv.a), b = PointF(tv.b), c = PointF(tv.c);
            triSpatial.RemoveTriangleUnsafe(tid, ref a, ref b, ref c);
        }
        void spatial_remove_triangles(int t0, int t1) {
            if (triSpatial == null)
                return;
            spatial_remove_triangle(t0);
            if (t1 != DMesh3.InvalidID)
                spatial_remove_triangle(t1);
        }


        // (sequentially) find each triangle that path point lies in, and insert a vertex for
        // that point into mesh.
        void insert_corners(HashSet<int> MeshVertsOnCurve, AxisAlignedBox2d bounds, double spatialEpsilon, double normalizationEpsilon)
        {
            PrimalQuery2d query = new PrimalQuery2d(PointF);

            triSpatial = null;
            if (UseTriSpatial) {
                int count = Mesh.TriangleCount + Curve.VertexCount;
                int bins = 32;
                if (count < 25) bins = 8;
                else if (count < 100) bins = 16;
                triSpatial = new TriangleBinsGrid2d(bounds, bins);
                foreach (int tid in Mesh.TriangleIndices())
                    spatial_add_triangle(tid);
            }

            Func<int, Vector2d, bool> inTriangleF = (tid, pos) => {
                Index3i tv = Mesh.GetTriangle(tid);
                int query_result = query.ToTriangleUnsigned(pos, tv.a, tv.b, tv.c);
                return (query_result == -1 || query_result == 0);
            };

            CurveVertices = new int[Curve.VertexCount];
            for ( int i = 0; i < Curve.VertexCount; ++i ) {
                Vector2d vInsert = Curve[i];
                bool inserted = false;

                // find the triangle that contains this curve point
                int contain_tid = DMesh3.InvalidID;
                if (triSpatial != null) {
                    contain_tid = triSpatial.FindContainingTriangle(vInsert, inTriangleF);
                } else {
                    foreach (int tid in Mesh.TriangleIndices()) {
                        Index3i tv = Mesh.GetTriangle(tid);
                        // [RMS] using unsigned query here because we do not need to care about tri CW/CCW orientation
                        //   (right? otherwise we have to explicitly invert mesh. Nothing else we do depends on tri orientation)
                        //int query_result = query.ToTriangle(vInsert, tv.a, tv.b, tv.c);
                        int query_result = query.ToTriangleUnsigned(vInsert, tv.a, tv.b, tv.c);
                        if (query_result == -1 || query_result == 0) {
                            contain_tid = tid;
                            break;
                        }
                    }
                }

                // if we found one, insert the point via face-poke or edge-split,
                // unless it is exactly at existing vertex, in which case we can re-use it
                if ( contain_tid != DMesh3.InvalidID ) {
                    Index3i tv = Mesh.GetTriangle(contain_tid);
                    Vector3d bary = MathUtil.BarycentricCoords(vInsert, PointF(tv.a), PointF(tv.b), PointF(tv.c));
                    // SpatialEpsilon is our zero-tolerance, so merge if we are closer than that
                    bool is_existing_v;
                    int vid = insert_corner_from_bary(i, contain_tid, bary, 0.01, 100 * spatialEpsilon, normalizationEpsilon, out is_existing_v);
                    if (vid >= 0) {
                        CurveVertices[i] = vid;
                        if (is_existing_v)
                            MeshVertsOnCurve.Add(vid);
                        inserted = true;
                    } 
                }

                // if we did not find containing triangle, 
                // try matching with any existing vertices.
                // This can happen if curve point is right on mesh border...
                if (inserted == false) {
                    foreach (int vid in Mesh.VertexIndices()) {
                        Vector2d v = PointF(vid);
                        if (vInsert.Distance(v) < spatialEpsilon) {
                            CurveVertices[i] = vid;
                            MeshVertsOnCurve.Add(vid);
                            inserted = true;
                        }
                    }
                }

                // A point on an edge can test outside the triangles on both sides of it, by the rounding of the
                // test: take a triangle that has it within the tolerance.
                if (inserted == false) {
                    int near_tid = nearest_triangle(vInsert, spatialEpsilon);
                    if (near_tid != DMesh3.InvalidID) {
                        Index3i tv = Mesh.GetTriangle(near_tid);
                        Vector3d bary = MathUtil.BarycentricCoords(vInsert, PointF(tv.a), PointF(tv.b), PointF(tv.c));
                        bool is_existing_v;
                        int vid = insert_corner_from_bary(i, near_tid, bary, 0.01, 100 * spatialEpsilon, normalizationEpsilon, out is_existing_v);
                        if (vid >= 0) {
                            CurveVertices[i] = vid;
                            if (is_existing_v)
                                MeshVertsOnCurve.Add(vid);
                            inserted = true;
                        }
                    }
                }


                if (inserted == false) {
                    throw new Exception("MeshInsertUVPolyCurve.insert_corners: curve vertex " 
                        + i.ToString() + " is not inside or on any mesh triangle!");
                }
            }
        }



        // the triangle whose edges come closest to a point outside of all of them, within the distance
        int nearest_triangle(Vector2d p, double distance)
        {
            int nearest = DMesh3.InvalidID;
            double best = distance * distance;
            foreach (int tid in Mesh.TriangleIndices()) {
                Index3i tv = Mesh.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    Vector2d a = PointF(tv[k]), d = PointF(tv[(k + 1) % 3]) - a;
                    double length2 = d.LengthSquared;
                    double t = length2 > 0 ? MathUtil.Clamp((p - a).Dot(d) / length2, 0, 1) : 0;
                    double distance2 = (a + t * d).DistanceSquared(p);
                    if (distance2 <= best) {
                        best = distance2;
                        nearest = tid;
                    }
                }
            }
            return nearest;
        }



        // insert point at bary_coords inside tid. If point is at vtx, just use that vtx.
        // If it is on an edge, do an edge split. Otherwise poke face.
        int insert_corner_from_bary(int iCorner, int tid, Vector3d bary_coords, 
            double bary_tol, double spatial_tol, double normalizationEpsilon, out bool is_existing_v)
        {
            is_existing_v = false;
            Vector2d vInsert = Curve[iCorner];
            Index3i tv = Mesh.GetTriangle(tid);

            // handle cases where corner is on a vertex
            int cornerv = -1;
            if (bary_coords.x > 1 - bary_tol)
                cornerv = tv.a;
            else if (bary_coords.y > 1 - bary_tol)
                cornerv = tv.b;
            else if (bary_coords.z > 1 - bary_tol)
                cornerv = tv.c;
            if (cornerv != -1 && PointF(cornerv).Distance(vInsert) < spatial_tol) {
                is_existing_v = true;
                return cornerv;
            }

            // handle cases where corner is on an edge
            int split_edge = -1;
            if (bary_coords.x < bary_tol)
                split_edge = 1;
            else if (bary_coords.y < bary_tol)
                split_edge = 2;
            else if (bary_coords.z < bary_tol)
                split_edge = 0;
            if (split_edge >= 0) {
                int eid = Mesh.GetTriEdge(tid, split_edge);

                Index2i ev = Mesh.GetEdgeV(eid);
                Segment2d seg = uv_segment(PointF(ev.a), PointF(ev.b), normalizationEpsilon);
                if (seg.DistanceSquared(vInsert) < spatial_tol*spatial_tol) {
                    Index2i et = Mesh.GetEdgeT(eid);
                    spatial_remove_triangles(et.a, et.b);

                    // split where the corner is, so that the new vertex has the attributes of that point
                    Vector2d pa = PointF(ev.a), pb = PointF(ev.b);
                    double t = CutParameters.OnEdge(new Vector3d(pa.x, pa.y, 0), new Vector3d(pb.x, pb.y, 0), new Vector3d(vInsert.x, vInsert.y, 0));
                    DMesh3.EdgeSplitInfo split_info;
                    MeshResult splitResult = Mesh.SplitEdge(eid, out split_info, t);
                    if (splitResult != MeshResult.Ok)
                        throw new Exception("MeshInsertUVPolyCurve.insert_corner_from_bary: edge split failed in case sum==2 - " + splitResult.ToString());
                    SetPointF(split_info.vNew, vInsert);

                    spatial_add_triangles(et.a, et.b);
                    spatial_add_triangles(split_info.eNewT2, split_info.eNewT3);

                    return split_info.vNew;
                }
            }

            spatial_remove_triangle(tid);

            // otherwise corner is inside triangle
            DMesh3.PokeTriangleInfo pokeinfo;
            MeshResult result = Mesh.PokeTriangle(tid, bary_coords, out pokeinfo);
            if (result != MeshResult.Ok)
                throw new Exception("MeshInsertUVPolyCurve.insert_corner_from_bary: face poke failed - " + result.ToString());

            SetPointF(pokeinfo.new_vid, vInsert);

            spatial_add_triangle(tid);
            spatial_add_triangle(pokeinfo.new_t1);
            spatial_add_triangle(pokeinfo.new_t2);

            return pokeinfo.new_vid;
        }



        


        public virtual bool Apply()
		{
            HashSet<int> OnCurveVerts = new HashSet<int>();     // original vertices that were epsilon-coincident w/ curve vertices
            AxisAlignedBox2d bounds = uv_bounds();
            AxisAlignedBox2d curveBounds = Curve.Bounds;
            double size = double.IsInfinity(bounds.MaxDim) ? 1 : uv_size(curveBounds);
            bool useRelativeEpsilon = SpatialEpsilon == MathUtil.ZeroTolerance;
            double spatialEpsilon = useRelativeEpsilon ? SpatialEpsilon * size : SpatialEpsilon;
            double normalizationEpsilon = MathUtil.Epsilon * size;
            insert_corners(OnCurveVerts, bounds, spatialEpsilon, normalizationEpsilon);

            // Inserted vertices are stored in UV coordinates, so rounding at their
            // coordinate magnitude also affects the distance to the segment.
            double magnitude = Math.Max(Math.Max(Math.Abs(curveBounds.Min.x), Math.Abs(curveBounds.Max.x)),
                                        Math.Max(Math.Abs(curveBounds.Min.y), Math.Abs(curveBounds.Max.y)));
            double segmentEpsilon = useRelativeEpsilon
                ? Math.Max(spatialEpsilon, 4 * MathUtil.Epsilon * magnitude)
                : spatialEpsilon;

            // [RMS] not using this?
            //HashSet<int> corner_v = new HashSet<int>(CurveVertices);

            // not sure we need to track all of these
            HashSet<int> ZeroEdges = new HashSet<int>();
            HashSet<int> ZeroVertices = new HashSet<int>();
            OnCutEdges = new HashSet<int>();

            HashSet<int> NewEdges = new HashSet<int>();
            HashSet<int> NewCutVertices = new HashSet<int>();
            sbyte[] signs = new sbyte[2 * Mesh.MaxVertexID + 2*Curve.VertexCount];

            HashSet<int> segTriangles = new HashSet<int>();
            HashSet<int> segVertices = new HashSet<int>();
            HashSet<int> segEdges = new HashSet<int>();

            // loop over segments, insert each one in sequence
            int N = (IsLoop) ? Curve.VertexCount : Curve.VertexCount - 1;
            for ( int si = 0; si < N; ++si ) {
                int i0 = si;
                int i1 = (si + 1) % Curve.VertexCount;
                Segment2d seg = uv_segment(Curve[i0], Curve[i1], normalizationEpsilon);

                int i0_vid = CurveVertices[i0];
                int i1_vid = CurveVertices[i1];

                // both ends became one vertex (a repeated point, or points within the tolerance): nothing to cut
                if (i0_vid == i1_vid)
                    continue;

                // If these vertices are already connected by an edge, we can just continue.
                int existing_edge = Mesh.FindEdge(i0_vid, i1_vid);
                if ( existing_edge != DMesh3.InvalidID ) {
                    add_cut_edge(existing_edge);
                    continue;
                }

                // WhichSide compares an area, so convert the distance band to a determinant band.
                double sideEpsilon = useRelativeEpsilon ? segmentEpsilon * seg.Length : SpatialEpsilon;
                if (triSpatial != null) {
                    segTriangles.Clear(); segVertices.Clear(); segEdges.Clear();
                    AxisAlignedBox2d segBounds = new AxisAlignedBox2d(seg.P0); segBounds.Contain(seg.P1);
                    segBounds.Expand(MathUtil.ZeroTolerancef * 10 * size);
                    triSpatial.FindTrianglesInRange(segBounds, segTriangles);
                    IndexUtil.TrianglesToVertices(Mesh, segTriangles, segVertices);
                    IndexUtil.TrianglesToEdges(Mesh, segTriangles, segEdges);
                }

                int MaxVID = Mesh.MaxVertexID;
                IEnumerable<int> vertices = Interval1i.Range(MaxVID);
                if (triSpatial != null)
                    vertices = segVertices;

                // compute edge-crossing signs
                // [TODO] could walk along mesh from a to b, rather than computing for entire mesh?
                if ( signs.Length < MaxVID )
                    signs = new sbyte[2*MaxVID];
                gParallel.ForEach(vertices, (vid) => {
                    if (Mesh.IsVertex(vid)) {
                        if (vid == i0_vid || vid == i1_vid) {
                            signs[vid] = 0;
                        } else {
                            Vector2d v2 = PointF(vid);
                            // tolerance defines band in which we will consider values to be zero
                            signs[vid] = (sbyte)seg.WhichSide(v2, sideEpsilon);
                        }
                    } else
                        signs[vid] = sbyte.MaxValue;
                });

                // have to skip processing of new edges. If edge id
                // is > max at start, is new. Otherwise if in NewEdges list, also new.
                // (need both in case we re-use an old edge index)
                int MaxEID = Mesh.MaxEdgeID;
                NewEdges.Clear();
                NewCutVertices.Clear();
                NewCutVertices.Add(i0_vid);
                NewCutVertices.Add(i1_vid);

                // cut existing edges with segment
                IEnumerable<int> edges = Interval1i.Range(MaxEID);
                if (triSpatial != null)
                    edges = segEdges;
                foreach ( int eid in edges ) { 
                    if (Mesh.IsEdge(eid) == false)
                        continue;
                    if (eid >= MaxEID || NewEdges.Contains(eid))
                        continue;

                    // cannot cut boundary edges?
                    if (Mesh.IsBoundaryEdge(eid))
                        continue;

                    Index2i ev = Mesh.GetEdgeV(eid);
                    int eva_sign = signs[ev.a];
                    int evb_sign = signs[ev.b];

                    // [RMS] should we be using larger epsilon here? If we don't track OnCurveVerts explicitly, we 
                    // need to at least use same epsilon we passed to insert_corner_from_bary...do we still also
                    // need that to catch the edges we split in the poke?
                    bool eva_in_segment = false;
                    if ( eva_sign == 0 ) 
                        eva_in_segment = OnCurveVerts.Contains(ev.a) || Math.Abs(seg.Project(PointF(ev.a))) < (seg.Extent + segmentEpsilon);
                    bool evb_in_segment = false;
                    if (evb_sign == 0)
                        evb_in_segment = OnCurveVerts.Contains(ev.b) || Math.Abs(seg.Project(PointF(ev.b))) < (seg.Extent + segmentEpsilon);

                    // If one or both vertices are on-segment, we have special case.
                    // If just one vertex is on the segment, we can skip this edge.
                    // If both vertices are on segment, then we can just re-use this edge.
                    if (eva_in_segment || evb_in_segment) {
                        if (eva_in_segment && evb_in_segment) {
                            ZeroEdges.Add(eid);
                            add_cut_edge(eid);
                            NewCutVertices.Add(ev.a); NewCutVertices.Add(ev.b);
                        } else {
                            int zvid = eva_in_segment ? ev.a : ev.b;
                            ZeroVertices.Add(zvid);
                            NewCutVertices.Add(zvid);
                        }
                        continue;
                    }

                    // no crossing
                    if (eva_sign * evb_sign > 0)
                        continue;

                    // compute segment/segment intersection
                    Vector2d va = PointF(ev.a);
                    Vector2d vb = PointF(ev.b);
                    Segment2d edge_seg = uv_segment(va, vb, normalizationEpsilon);
                    // (the tolerance route of IntrSegment2Segment2, as before its exact decision: this insertion relies on edges
                    // that are parallel to within DotThreshold counting as one, see "numerics are different" below. An
                    // IntervalThreshold above 0 selects it; double.Epsilon does not change the intervals.)
                    IntrSegment2Segment2 intr = new IntrSegment2Segment2(seg, edge_seg) { IntervalThreshold = double.Epsilon };
                    intr.Compute();
                    if (intr.Type == IntersectionType.Segment) {
                        // [RMS] we should have already caught this above, so if it happens here it is probably spurious?
                        // we should have caught this case above, but numerics are different so it might occur again
                        ZeroEdges.Add(eid);
                        NewCutVertices.Add(ev.a); NewCutVertices.Add(ev.b);
                        add_cut_edge(eid);
                        continue;
                    } else if (intr.Type != IntersectionType.Point) {
                        continue; // no intersection
                    }
                    Vector2d x = intr.Point0;
                    double t = Math.Sqrt(x.DistanceSquared(va) / va.DistanceSquared(vb));

                    // this case happens if we aren't "on-segment" but after we do the test the intersection pt 
                    // is within epsilon of one end of the edge. This is a spurious t-intersection and we
                    // can ignore it. Some other edge should exist that picks up this vertex as part of it.
                    // [TODO] what about if this edge is degenerate?
                    bool x_in_segment = Math.Abs(edge_seg.Project(x)) < (edge_seg.Extent - segmentEpsilon);
                    if (! x_in_segment ) {
                        continue;
                    }

                    Index2i et = Mesh.GetEdgeT(eid);
                    spatial_remove_triangles(et.a, et.b);

                    // split edge at this segment
                    DMesh3.EdgeSplitInfo splitInfo;
                    MeshResult result = Mesh.SplitEdge(eid, out splitInfo, t);
                    if (result != MeshResult.Ok) {
                        throw new Exception("MeshInsertUVSegment.Apply: SplitEdge failed - " + result.ToString());
                        //return false;
                    }

                    // move split point to intersection position
                    SetPointF(splitInfo.vNew, x);
                    NewCutVertices.Add(splitInfo.vNew);

                    NewEdges.Add(splitInfo.eNewBN);
                    NewEdges.Add(splitInfo.eNewCN);

                    spatial_add_triangles(et.a, et.b);
                    spatial_add_triangles(splitInfo.eNewT2, splitInfo.eNewT3);

                    // some splits - but not all - result in new 'other' edges that are on
                    // the polypath. We want to keep track of these edges so we can extract loop later.
                    Index2i ecn = Mesh.GetEdgeV(splitInfo.eNewCN);
                    if (NewCutVertices.Contains(ecn.a) && NewCutVertices.Contains(ecn.b))
                        add_cut_edge(splitInfo.eNewCN);

                    // since we don't handle bdry edges this should never be false, but maybe we will handle bdry later...
                    if (splitInfo.eNewDN != DMesh3.InvalidID) {
                        NewEdges.Add(splitInfo.eNewDN);
                        Index2i edn = Mesh.GetEdgeV(splitInfo.eNewDN);
                        if (NewCutVertices.Contains(edn.a) && NewCutVertices.Contains(edn.b))
                            add_cut_edge(splitInfo.eNewDN);
                    }
                }
            }

            // extract the cut paths
            if (EnableCutSpansAndLoops)
                find_cut_paths(OnCutEdges);

            return true;

		} // Apply()


        // useful to have all these calls centralized for debugging...
        void add_cut_edge(int eid) {
            OnCutEdges.Add(eid);
        }




        // vertices of other inserted curves, which Simplify() leaves where they are
        internal HashSet<int> KeepVertices;

        /// <summary>
        /// Generally after calling Apply(), we have over-triangulated the mesh, because we have split
        /// the original edges multiple times, etc. This function will walk the edges and collapse 
        /// the unnecessary edges/vertices along the inserted loops. A vertex stays where the border of the mesh, or the border
        /// between two triangle groups, has a corner or crosses the loop: these borders keep their course (seen in x,y).
        /// </summary>
        public void Simplify()
        {
            for ( int k = 0; k < Loops.Count; ++k) {
                EdgeLoop newloop = simplify(Loops[k]);
                Loops[k] = newloop;
            }
        }

        // would the collapse of the edge to that point turn a triangle over in x,y? (on a curved surface the normals in 3D
        // do not show it)
        bool turns_in_uv(int eid, Vector2d to)
        {
            Index2i ev = Mesh.GetEdgeV(eid), et = Mesh.GetEdgeT(eid);
            for (int k = 0; k < 2; ++k) {
                foreach (int tid in Mesh.VtxTrianglesItr(ev[k])) {
                    if (tid == et.a || tid == et.b)
                        continue;
                    Index3i t = Mesh.GetTriangle(tid);
                    Vector2d a = Mesh.GetVertex(t.a).xy, b = Mesh.GetVertex(t.b).xy, c = Mesh.GetVertex(t.c).xy;
                    double before = (b - a).Cross(c - a);
                    if (t.a == ev[k])
                        a = to;
                    else if (t.b == ev[k])
                        b = to;
                    else
                        c = to;
                    if (before * (b - a).Cross(c - a) < 0)
                        return true;
                }
            }
            return false;
        }


        // Would the border of the mesh, or a border between triangle groups, take another course (in x,y) if this vertex went to
        // that point, along an edge? The two border edges at the vertex then run to the point instead.
        bool bends_a_border(int vid, Vector2d to, double tolerance)
        {
            Vector2d v = Mesh.GetVertex(vid).xy, a = v, b = v;
            int count = 0;
            foreach (int eid in Mesh.VtxEdgesItr(vid)) {
                Index2i et = Mesh.GetEdgeT(eid);
                if (et.b != DMesh3.InvalidID && Mesh.GetTriangleGroup(et.a) == Mesh.GetTriangleGroup(et.b))
                    continue;
                Index2i ev = Mesh.GetEdgeV(eid);
                Vector2d other = Mesh.GetVertex(ev.a == vid ? ev.b : ev.a).xy;
                if (count == 0)
                    a = other;
                else
                    b = other;
                ++count;
            }
            if (count == 0)
                return false;
            return count != 2 || corner_distance(v, a, to, b) > tolerance || corner_distance(to, a, v, b) > tolerance;
        }

        // distance of p to the path from a over corner to b
        static double corner_distance(Vector2d p, Vector2d a, Vector2d corner, Vector2d b)
        {
            return Math.Sqrt(Math.Min(Segment2d.FastDistanceSquared(ref a, ref corner, ref p), Segment2d.FastDistanceSquared(ref corner, ref b, ref p)));
        }


        // Walk along edge loop and collapse to inserted curve vertices. 
        EdgeLoop simplify(EdgeLoop loop)
        {
            HashSet<int> fixed_verts = new HashSet<int>(CurveVertices);
            if (KeepVertices != null)
                fixed_verts.UnionWith(KeepVertices);

            // what the vertices on a straight border are off its line by rounding
            AxisAlignedBox2d bounds = Curve.Bounds;
            double tolerance = 1e-8 * bounds.MaxDim + 1e-14 * Math.Max(Math.Max(Math.Abs(bounds.Min.x), Math.Abs(bounds.Max.x)), Math.Max(Math.Abs(bounds.Min.y), Math.Abs(bounds.Max.y)));

            List<int> remaining_edges = new List<int>();
            for ( int li = 0; li < loop.EdgeCount; ++li) {
                int eid = loop.Edges[li];
                Index2i ev = Mesh.GetEdgeV(eid);
                
                // cannot collapse edge between two vertices that have to stay: "original" polygon verts (ie created by face
                // pokes), vertices of another ring, or those that hold a border of the mesh or of a triangle group in place
                bool stays_a = fixed_verts.Contains(ev.a) || bends_a_border(ev.a, Mesh.GetVertex(ev.b).xy, tolerance);
                bool stays_b = fixed_verts.Contains(ev.b) || bends_a_border(ev.b, Mesh.GetVertex(ev.a).xy, tolerance);
                if (stays_a && stays_b) {
                    remaining_edges.Add(eid);
                    continue;
                }

                // if one of them has to stay, we need to keep it (and its position!)
                int keep = ev.a, discard = ev.b;
                Vector3d set_to = Vector3d.Zero;
                bool to_middle = false;
                if (stays_b) {
                    keep = ev.b;
                    discard = ev.a;
                    set_to = Mesh.GetVertex(ev.b);
                } else if (stays_a) {
                    set_to = Mesh.GetVertex(ev.a);
                } else {
                    set_to = 0.5 * (Mesh.GetVertex(ev.a) + Mesh.GetVertex(ev.b));
                    to_middle = true;
                }
                
                // make sure we are not going to flip any normals
                // [OPTIMIZATION] May be possible to do this more efficiently because we know we are in
                //   2D and each tri should have same cw/ccw orientation. But we don't quite "know" we
                //   are in 2D here, as CollapseEdge function is operating on the mesh coordinates...
                if (MeshUtil.CheckIfCollapseCreatesFlip(Mesh, eid, set_to) || turns_in_uv(eid, set_to.xy)) {
                    remaining_edges.Add(eid);
                    continue;
                }

                // cannot collapse if the 'other' edges we would discard are OnCutEdges. This would
                // result in loop potentially being broken. bad!
                Index4i einfo = Mesh.GetEdge(eid);
                int c = IndexUtil.find_tri_other_vtx(keep, discard, Mesh.GetTriangle(einfo.c));
                // (an edge on the border of the mesh has no second triangle)
                int d = einfo.d == DMesh3.InvalidID ? DMesh3.InvalidID : IndexUtil.find_tri_other_vtx(keep, discard, Mesh.GetTriangle(einfo.d));
                int ec = Mesh.FindEdge(discard, c);
                int ed = d == DMesh3.InvalidID ? DMesh3.InvalidID : Mesh.FindEdge(discard, d);
                if (OnCutEdges.Contains(ec) || OnCutEdges.Contains(ed)) {
                    remaining_edges.Add(eid);
                    continue;
                }

                // a vertex that moves to the middle of the edge takes normal, color and UV from there too
                NewVertexInfo first = to_middle ? Mesh.GetVertexAll(keep) : new NewVertexInfo();
                NewVertexInfo second = to_middle ? Mesh.GetVertexAll(discard) : new NewVertexInfo();

                // do collapse and update internal data structures
                DMesh3.EdgeCollapseInfo collapse;
                MeshResult result = Mesh.CollapseEdge(keep, discard, out collapse);
                if ( result == MeshResult.Ok ) {
                    Mesh.SetVertex(collapse.vKept, set_to);
                    if (to_middle && first.bHaveN)
                        Mesh.SetVertexNormal(collapse.vKept, (first.n + second.n).Normalized);
                    if (to_middle && first.bHaveC)
                        Mesh.SetVertexColor(collapse.vKept, 0.5f * (first.c + second.c));
                    if (to_middle && first.bHaveUV)
                        Mesh.SetVertexUV(collapse.vKept, 0.5f * (first.uv + second.uv));
                    OnCutEdges.Remove(collapse.eCollapsed);
                } else {
                    remaining_edges.Add(eid);
                }
            }

            return EdgeLoop.FromEdges(Mesh, remaining_edges);
        }





        void find_cut_paths(HashSet<int> CutEdges)
        {
            Spans = new List<EdgeSpan>();
            Loops = new List<EdgeLoop>();

            // [TODO] what about if vert appears more than twice in list? we should check for that!

            HashSet<int> Remaining = new HashSet<int>(CutEdges);
            while ( Remaining.Count > 0 ) {
                int start_edge = Remaining.First();
                Remaining.Remove(start_edge);
                Index2i start_edge_v = Mesh.GetEdgeV(start_edge);

                bool isLoop;
                List<int> forwardSpan = walk_edge_span_forward(Mesh, start_edge, start_edge_v.a, Remaining, out isLoop);
                if (isLoop == false) {
                    List<int> backwardSpan = walk_edge_span_forward(Mesh, start_edge, start_edge_v.b, Remaining, out isLoop);
                    if (isLoop)
                        throw new Exception("find_cut_paths: how did this possibly happen?!?");
                    if (backwardSpan.Count > 1) {
                        backwardSpan.Reverse();
                        backwardSpan.RemoveAt(backwardSpan.Count - 1);
                        backwardSpan.AddRange(forwardSpan);
                        Index2i start_ev = Mesh.GetEdgeV(backwardSpan[0]);
                        Index2i end_ev = Mesh.GetEdgeV(backwardSpan[backwardSpan.Count - 1]);
                        // [RMS] >2 check here catches two-edge span case, where we do have shared vert but
                        //   can never be loop unless we have duplicate edge (!)
                        isLoop = backwardSpan.Count > 2 && IndexUtil.find_shared_edge_v(ref start_ev, ref end_ev) != DMesh3.InvalidID;
                        forwardSpan = backwardSpan;
                    }
                }

                if (isLoop) {
                    EdgeLoop loop = EdgeLoop.FromEdges(Mesh, forwardSpan);
                    Util.gDevAssert(loop.CheckValidity());
                    Loops.Add(loop);
                } else {
                    EdgeSpan span = EdgeSpan.FromEdges(Mesh, forwardSpan);
                    Util.gDevAssert(span.CheckValidity());
                    Spans.Add(span);
                }
            }

        }




        static List<int> walk_edge_span_forward(DMesh3 mesh, int start_edge, int start_pivot_v, HashSet<int> EdgeSet, out bool bClosedLoop)
        {
            bClosedLoop = false;

            List<int> edgeSpan = new List<int>();
            edgeSpan.Add(start_edge);

            // we update this as we step
            //int cur_edge = start_edge;
            int cur_pivot_v = start_pivot_v;
            int stop_pivot_v = IndexUtil.find_edge_other_v(mesh.GetEdgeV(start_edge), start_pivot_v);
            Util.gDevAssert(stop_pivot_v != DMesh3.InvalidID);

            bool done = false;
            while (!done) {

                // find outgoing edge in set and connected to current pivot vtx
                int next_edge = -1;
                foreach (int nbr_edge in mesh.VtxEdgesItr(cur_pivot_v)) {
                    if (EdgeSet.Contains(nbr_edge)) {
                        next_edge = nbr_edge;
                        break;
                    }
                }

                // could not find - must be done span
                if (next_edge == -1) {
                    done = true;
                    break;
                }

                // figure out next pivot vtx (is 'other' from current pivot on next edge)
                Index2i next_edge_v = mesh.GetEdgeV(next_edge);
                if (next_edge_v.a == cur_pivot_v) {
                    cur_pivot_v = next_edge_v.b;
                } else if (next_edge_v.b == cur_pivot_v) {
                    cur_pivot_v = next_edge_v.a;
                } else {
                    throw new Exception("walk_edge_span_forward: found valid next edge but not connected to previous vertex??");
                }

                edgeSpan.Add(next_edge);
                EdgeSet.Remove(next_edge);

                // if this happens, we closed a loop
                if (cur_pivot_v == stop_pivot_v) {
                    done = true;
                    bClosedLoop = true;
                }
            }

            return edgeSpan;
        }




    }
}
