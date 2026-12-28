using System;
using System.Collections;
using System.Collections.ObjectModel;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Runtime.CompilerServices;

// DMesh3: boundary and group tests, bowties, bounds, closedness, winding number, metadata and the raw buffers
namespace g3
{
    public partial class DMesh3
    {
        public bool tri_has_v(int tID, int vID) {
			int i = 3*tID;
            return triangles[i] == vID 
                || triangles[i + 1] == vID
                || triangles[i + 2] == vID;
        }

        public bool tri_is_boundary(int tID) {
			int i = 3*tID;
            return IsBoundaryEdge(triangle_edges[i])
                || IsBoundaryEdge(triangle_edges[i + 1])
                || IsBoundaryEdge(triangle_edges[i + 2]);
        }

        public bool tri_has_neighbour_t(int tCheck, int tNbr) {
			int i = 3*tCheck;
            return edge_has_t(triangle_edges[i], tNbr)
                || edge_has_t(triangle_edges[i + 1], tNbr)
                || edge_has_t(triangle_edges[i + 2], tNbr);
        }

        public bool tri_has_sequential_v(int tID, int vA, int vB)
        {
			int i = 3*tID;
            int v0 = triangles[i], v1 = triangles[i + 1], v2 = triangles[i + 2];
            if (v0 == vA && v1 == vB) return true;
            if (v1 == vA && v2 == vB) return true;
            if (v2 == vA && v0 == vB) return true;
            return false;
        }

		//! returns edge ID
		public int find_tri_neighbour_edge(int tID, int vA, int vB)
		{
			int i = 3*tID;
			int tv0 = triangles[i], tv1 = triangles[i+1];
			if ( IndexUtil.same_pair_unordered(tv0, tv1, vA, vB) ) return triangle_edges[3*tID];
			int tv2 = triangles[i+2];
			if ( IndexUtil.same_pair_unordered(tv1, tv2, vA, vB) ) return triangle_edges[3*tID+1];
			if ( IndexUtil.same_pair_unordered(tv2, tv0, vA, vB) ) return triangle_edges[3*tID+2];
			return InvalidID;	
		}

		// returns 0/1/2
		public int find_tri_neighbour_index(int tID, int vA, int vB)
		{
			int i = 3*tID;
			int tv0 = triangles[i], tv1 = triangles[i+1];
			if ( IndexUtil.same_pair_unordered(tv0, tv1, vA, vB) ) return 0;
			int tv2 = triangles[i+2];
			if ( IndexUtil.same_pair_unordered(tv1, tv2, vA, vB) ) return 1;
			if ( IndexUtil.same_pair_unordered(tv2, tv0, vA, vB) ) return 2;
			return InvalidID;	
		}


        public bool IsBoundaryEdge(int eid) {
            return edges[4 * eid + 3] == InvalidID;
        }
        [System.Obsolete("edge_is_boundary will be removed in future, use IsBoundaryEdge instead")]
        public bool edge_is_boundary(int eid) {
            return edges[4 * eid + 3] == InvalidID;
        }

        public bool edge_has_v(int eid, int vid) {
			int i = 4*eid;
            return (edges[i] == vid) || (edges[i + 1] == vid);
        }
        public bool edge_has_t(int eid, int tid) {
			int i = 4*eid;
            return (edges[i + 2] == tid) || (edges[i + 3] == tid);
        }
        public int edge_other_v(int eID, int vID)
        {
			int i = 4*eID;
            int ev0 = edges[i], ev1 = edges[i + 1];
            return (ev0 == vID) ? ev1 : ((ev1 == vID) ? ev0 : InvalidID);
        }
        public int edge_other_t(int eID, int tid) {
			int i = 4*eID;
            int et0 = edges[i + 2], et1 = edges[i + 3];
            return (et0 == tid) ? et1 : ((et1 == tid) ? et0 : InvalidID);
        }


        [System.Obsolete("vertex_is_boundary will be removed in future, use IsBoundaryVertex instead")]
        public bool vertex_is_boundary(int vID) {
            return IsBoundaryVertex(vID);
        }
        public bool IsBoundaryVertex(int vID) {
            // (no iterator: the Remesher asks this for four vertices of every edge it looks at)
            return vertex_edges.AnyAtSlot(vID, edges, 3, InvalidID);
        }


        /// <summary>
        /// Returns true if any edge of triangle is a boundary edge
        /// </summary>
        public bool IsBoundaryTriangle(int tID)
        {
            debug_check_is_triangle(tID);
            int i = 3 * tID;
            return IsBoundaryEdge(triangle_edges[i]) || IsBoundaryEdge(triangle_edges[i + 1]) || IsBoundaryEdge(triangle_edges[i + 2]);
        }





        // queries


        /// <summary>
        /// Returns true if the two triangles connected to edge have different group IDs
        /// </summary>
        public bool IsGroupBoundaryEdge(int eID)
        {
            if ( IsEdge(eID) == false )
                throw new Exception("DMesh3.IsGroupBoundaryEdge: " + eID + " is not a valid edge");
            if (triangle_groups == null)
                throw new Exception("DMesh3.IsGroupBoundaryEdge: no triangle groups!");
            int et1 = edges[4 * eID + 3];
            if (et1 == InvalidID)
                return false;
            int g1 = triangle_groups[et1];
            int et0 = edges[4 * eID + 2];
            int g0 = triangle_groups[et0];
            return g1 != g0;
        }


        /// <summary>
        /// returns true if vertex has more than one tri group in its tri nbrhood
        /// </summary>
        public bool IsGroupBoundaryVertex(int vID)
        {
            if (IsVertex(vID) == false)
                throw new Exception("DMesh3.IsGroupBoundaryVertex: " + vID + " is not a valid vertex");
            if (triangle_groups == null)
                throw new Exception("DMesh3.IsGroupBoundaryVertex: no triangle groups!");
            int group_id = int.MinValue;
            foreach (int eID in vertex_edges.Values(vID)) {
                int et0 = edges[4 * eID + 2];
                int g0 = triangle_groups[et0];
                if (group_id != g0) {
                    if (group_id == int.MinValue)
                        group_id = g0;
                    else
                        return true;        // saw multiple group IDs
                }
                int et1 = edges[4 * eID + 3];
                if (et1 != InvalidID) {
                    int g1 = triangle_groups[et1];
                    if (group_id != g1)
                        return true;        // saw multiple group IDs
                }
            }
            return false;
        }



        /// <summary>
        /// returns true if 3 or more different groups meet at vertex. (Two groups that alternate around the vertex are no junction,
        /// although more than two group boundary edges meet there.)
        /// </summary>
        public bool IsGroupJunctionVertex(int vID)
        {
            if (IsVertex(vID) == false)
                throw new Exception("DMesh3.IsGroupJunctionVertex: " + vID + " is not a valid vertex");
            if (triangle_groups == null)
                throw new Exception("DMesh3.IsGroupJunctionVertex: no triangle groups!");
            Index2i groups = Index2i.Max;
            foreach (int eID in vertex_edges.Values(vID)) {
                Index2i et = new Index2i(edges[4 * eID + 2], edges[4 * eID + 3]);
                for (int k = 0; k < 2; ++k) {
                    if (et[k] == InvalidID)
                        continue;
                    int g0 = triangle_groups[et[k]];
                    if (g0 != groups.a && g0 != groups.b) {
                        if (groups.a != Index2i.Max.a && groups.b != Index2i.Max.b)
                            return true;
                        if (groups.a == Index2i.Max.a)
                            groups.a = g0;
                        else
                            groups.b = g0;
                    }
                }
            }
            return false;
        }


        /// <summary>
        /// returns up to 4 group IDs at vertex (unused entries are int.MaxValue). Returns false if > 4 encountered
        /// </summary>
        public bool GetVertexGroups(int vID, out Index4i groups)
        {
            groups = Index4i.Max;
            int ng = 0;

            if (IsVertex(vID) == false)
                throw new Exception("DMesh3.GetVertexGroups: " + vID + " is not a valid vertex");
            if (triangle_groups == null)
                throw new Exception("DMesh3.GetVertexGroups: no triangle groups!");
            foreach (int eID in vertex_edges.Values(vID)) {
                int et0 = edges[4 * eID + 2];
                int g0 = triangle_groups[et0];
                if ( groups.Contains(g0) == false ) {
                    if (ng == 4)
                        return false;
                    groups[ng++] = g0;
                }
                int et1 = edges[4 * eID + 3];
                if ( et1 != InvalidID ) {
                    int g1 = triangle_groups[et1];
                    if (groups.Contains(g1) == false) {
                        if (ng == 4)
                            return false;
                        groups[ng++] = g1;
                    }
                }
            }
            return true;
        }



        /// <summary>
        /// returns all group IDs at vertex
        /// </summary>
        public bool GetAllVertexGroups(int vID, ref List<int> groups)
        {
            if (IsVertex(vID) == false)
                throw new Exception("DMesh3.GetAllVertexGroups: " + vID + " is not a valid vertex");
            if (triangle_groups == null)
                throw new Exception("DMesh3.GetAllVertexGroups: no triangle groups!");
            foreach (int eID in vertex_edges.Values(vID)) {
                int et0 = edges[4 * eID + 2];
                int g0 = triangle_groups[et0];
                if (groups.Contains(g0) == false)
                    groups.Add(g0);
                int et1 = edges[4 * eID + 3];
                if ( et1 != InvalidID ) {
                    int g1 = triangle_groups[et1];
                    if (groups.Contains(g1) == false)
                        groups.Add(g1);
                }
            }
            return true;
        }
        public List<int> GetAllVertexGroups(int vID) {
            List<int> result = new List<int>();
            GetAllVertexGroups(vID, ref result);
            return result;
        }



        /// <summary>
        /// returns true if vID is a "bowtie" vertex, ie multiple disjoint triangle sets in one-ring
        /// </summary>
        public bool IsBowtieVertex(int vID)
        {
            if (vertices_refcount.isValid(vID)) {
				int nEdges = vertex_edges.Count(vID);
				if (nEdges == 0)
					return false;

                // find a boundary edge to start at
                int start_eid = -1;
                bool start_at_boundary = false;
                foreach (int eid in vertex_edges.Values(vID)) {
                    if (edges[4 * eid + 3] == DMesh3.InvalidID) {
                        start_at_boundary = true;
                        start_eid = eid;
                        break;
                    }
                }
                // if no boundary edge, start at arbitrary edge
                if (start_eid == -1)
                    start_eid = vertex_edges.First(vID);
                // initial triangle
                int start_tid = edges[4 * start_eid + 2];

                int prev_tid = start_tid;
                int prev_eid = start_eid;

                // walk forward to next edge. if we hit start edge or boundary edge,
                // we are done the walk. count number of edges as we go.
                int count = 1;
                while (true) {
                    int i = 3 * prev_tid;
                    Index3i tv = new Index3i(triangles[i], triangles[i+1], triangles[i+2]);
                    Index3i te = new Index3i(triangle_edges[i], triangle_edges[i+1], triangle_edges[i+2]);
                    int vert_idx = IndexUtil.find_tri_index(vID, ref tv);
                    int e1 = te[vert_idx], e2 = te[(vert_idx+2) % 3];
                    int next_eid = (e1 == prev_eid) ? e2 : e1;
                    if (next_eid == start_eid)
                        break;
                    Index2i next_eid_tris = GetEdgeT(next_eid);
                    int next_tid = (next_eid_tris.a == prev_tid) ? next_eid_tris.b : next_eid_tris.a;
                    if (next_tid == DMesh3.InvalidID) {
                        break;
                    }
                    prev_eid = next_eid;
                    prev_tid = next_tid;
                    count++;
                }

                // if we did not see all edges at vertex, we have a bowtie
                int target_count = (start_at_boundary) ? nEdges - 1 : nEdges;
                bool is_bowtie = (target_count != count);
                return is_bowtie;

            } else
                throw new Exception("DMesh3.IsBowtieVertex: " + vID + " is not a valid vertex");
        }


        /// <summary>
        /// Computes bounding box of all vertices.
        /// </summary>
        /// <summary> bounds of the vertices; AxisAlignedBox3d.Empty for a mesh without vertices </summary>
        public AxisAlignedBox3d GetBounds()
        {
            if (VertexCount == 0)
                return AxisAlignedBox3d.Empty;
            int n = vertices_refcount.max_index;
            int first = 0;
            while (first < n && !vertices_refcount.isValidUnsafe(first))
                ++first;
            if (first >= n)
                return AxisAlignedBox3d.Empty;
            double x = vertices[3*first], y = vertices[3*first + 1], z = vertices[3*first + 2];
            double minx = x, maxx = x, miny = y, maxy = y, minz = z, maxz = z;
            for (int vi = first + 1; vi < n; ++vi) {
                if (!vertices_refcount.isValidUnsafe(vi))
                    continue;
                x = vertices[3*vi]; y = vertices[3*vi + 1]; z = vertices[3*vi + 2];
                if (x < minx) minx = x; else if (x > maxx) maxx = x;
                if (y < miny) miny = y; else if (y > maxy) maxy = y;
                if (z < minz) minz = z; else if (z > maxz) maxz = z;
            }
            return new AxisAlignedBox3d(minx, miny, minz, maxx, maxy, maxz);
        }

        AxisAlignedBox3d cached_bounds;

        /// <summary>
        /// cached bounding box, lazily re-computed on access if mesh has changed
        /// </summary>
        public AxisAlignedBox3d CachedBounds
        {
            get {
                if (cached_bounds_timestamp != Timestamp) {
                    cached_bounds = GetBounds();
                    cached_bounds_timestamp = Timestamp;
                }
                return cached_bounds;
            }
        }

        /// <summary>
        /// Returns true if the mesh has at least one triangle and no boundary edges (every edge has two triangles).
        /// Does not check orientation consistency or self-intersections. O(edges); see CachedIsClosed for a cached version.
        /// </summary>
        public bool IsClosed() {
            if (TriangleCount == 0)
                return false;
            // [RMS] under possibly-mistaken belief that foreach() has some overhead...
            if (MaxEdgeID / EdgeCount > 5) {
                foreach (int eid in edges_refcount.Indices())
                    if (IsBoundaryEdge(eid))
                        return false;
            } else {
                int N = MaxEdgeID;
                for (int i = 0; i < N; ++i)
                    if (edges_refcount.isValid(i) && IsBoundaryEdge(i))
                        return false;
            }
            return true;            
        }

        /// <summary> IsClosed(), cached until the mesh changes (Timestamp) </summary>
        public bool CachedIsClosed {
            get {
                if (cached_is_closed_timestamp != Timestamp) {
                    cached_is_closed = IsClosed();
                    cached_is_closed_timestamp = Timestamp;
                }
                return cached_is_closed;
            }
        }




        /// <summary> returns true if vertices, edges, and triangles are all "dense" (Count == MaxID) </summary>
        public bool IsCompact {
            get { return vertices_refcount.is_dense && edges_refcount.is_dense && triangles_refcount.is_dense; }
        }

        /// <summary> Returns true if vertex count == max vertex id </summary>
        public bool IsCompactV {
            get { return vertices_refcount.is_dense; }
        }

        /// <summary> returns true if triangle count == max triangle id </summary>
        public bool IsCompactT {
            get { return triangles_refcount.is_dense; }
        }

        /// <summary> returns measure of compactness in range [0,1], where 1 is fully compacted (also a mesh without vertices or triangles) </summary>
        public double CompactMetric {
            get {
                double v = (MaxVertexID > 0) ? (double)VertexCount / (double)MaxVertexID : 1;
                double t = (MaxTriangleID > 0) ? (double)TriangleCount / (double)MaxTriangleID : 1;
                return (v + t) * 0.5;
            }
        }



        /// <summary>
        /// Compute mesh winding number, from Jacobson et al, Robust Inside-Outside Segmentation using Generalized Winding Numbers
        /// http://igl.ethz.ch/projects/winding-number/
        /// returns ~0 for points outside a closed, consistently oriented mesh, and a positive or negative integer
        /// for points inside, with value > 1 depending on how many "times" the point inside the mesh (like in 2D polygon winding)
        /// </summary>
        public double WindingNumber(Vector3d v)
        {
            double sum = 0;
            int n = triangles_refcount.max_index;
            for (int tid = 0; tid < n; ++tid)
                if (triangles_refcount.isValidUnsafe(tid))
                    sum += GetTriSolidAngle(tid, ref v);
            return sum / (4.0 * Math.PI);
        }




        // Metadata support

        public bool HasMetadata {
            get { return Metadata != null && Metadata.Keys.Count > 0; }
        }
        public void AttachMetadata(string key, object o)
        {
            if (Metadata == null)
                Metadata = new Dictionary<string, object>();
            Metadata.Add(key, o);
        }
        public object FindMetadata(string key)
        {
            if (Metadata == null)
                return null;
            object o = null;
            bool bFound = Metadata.TryGetValue(key, out o);
            return (bFound) ? o : null;
        }
        public bool RemoveMetadata(string key)
        {
            if (Metadata == null)
                return false;
            return Metadata.Remove(key);
        }
        public void ClearMetadata()
        {
            if (Metadata != null) {
                Metadata.Clear();
                Metadata = null;
            }
        }







        // direct access to internal dvectors - dangerous!!

        public DVector<double> VerticesBuffer {
            get { return vertices; }
            set { vertices = value; }
        }
        public RefCountVector VerticesRefCounts {
            get { return vertices_refcount; }
            set { vertices_refcount = value; }
        }
        public DVector<float> NormalsBuffer {
            get { return normals; }
            set { normals = value; }
        }
        public DVector<float> ColorsBuffer {
            get { return colors; }
            set { colors = value; }
        }
        public DVector<float> UVBuffer {
            get { return uv; }
            set { uv = value; }
        }

        public DVector<int> TrianglesBuffer {
            get { return triangles; }
            set { triangles = value; }
        }
        public RefCountVector TrianglesRefCounts {
            get { return triangles_refcount; }
            set { triangles_refcount = value; }
        }
        public DVector<int> GroupsBuffer {
            get { return triangle_groups; }
            set { triangle_groups = value; }
        }

        public DVector<int> EdgesBuffer{
            get { return edges; }
            set { edges = value; }
        }
        public RefCountVector EdgesRefCounts {
            get { return edges_refcount; }
            set { edges_refcount = value; }
        }
        public SmallListSet VertexEdges {
            get { return vertex_edges; }
            set { vertex_edges = value; }
        }
    }
}
