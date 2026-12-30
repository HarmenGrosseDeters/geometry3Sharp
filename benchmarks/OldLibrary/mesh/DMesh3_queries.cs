using System;
using System.Collections;
using System.Collections.ObjectModel;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Runtime.CompilerServices;

// DMesh3: iterators, finding edges and triangles, and the one-ring of a vertex
namespace g3
{
    public partial class DMesh3
    {
        // iterators

        /// <summary> Enumerate the IDs of all live vertices (including isolated ones), in increasing order </summary>
        public IEnumerable<int> VertexIndices() {
            foreach (int vid in vertices_refcount.Indices())
                yield return vid;
        }
        /// <summary> Enumerate the IDs of all live triangles, in increasing order </summary>
        public IEnumerable<int> TriangleIndices() {
            foreach (int tid in triangles_refcount.Indices())
                yield return tid;
        }
        public IEnumerable<int> EdgeIndices() {
            foreach (int eid in edges_refcount.Indices())
                yield return eid;
        }


        /// <summary>
        /// Enumerate ids of boundary edges
        /// </summary>
        public IEnumerable<int> BoundaryEdgeIndices() {
            int n = edges_refcount.max_index;
            for (int eid = 0; eid < n; ++eid) {
                if (edges_refcount.isValidUnsafe(eid) && edges[4 * eid + 3] == InvalidID)
                    yield return eid;
            }
        }


        /// <summary>
        /// Enumerate positions of all live vertices, in the order of VertexIndices() (IDs are not returned)
        /// </summary>
        public IEnumerable<Vector3d> Vertices() {
            foreach (int vid in vertices_refcount.Indices()) {
                int i = 3 * vid;
                yield return new Vector3d(vertices[i], vertices[i + 1], vertices[i + 2]);
            }
        }

        /// <summary>
        /// Enumerate vertex-index triples of all live triangles, in the order of TriangleIndices() (IDs are not returned)
        /// </summary>
        public IEnumerable<Index3i> Triangles() {
            foreach (int tid in triangles_refcount.Indices()) {
                int i = 3 * tid;
                yield return new Index3i(triangles[i], triangles[i + 1], triangles[i + 2]);
            }
        }

        /// <summary>
        /// Enumerage edges. return value is [v0,v1,t0,t1], where t1 will be InvalidID if this is a boundary edge
        /// </summary>
        public IEnumerable<Index4i> Edges() {
            foreach (int eid in edges_refcount.Indices()) {
                int i = 4 * eid;
                yield return new Index4i(edges[i], edges[i + 1], edges[i + 2], edges[i + 3]);
            }
        }


        // queries

        /// <summary>
        /// Find edgeid for edge [a,b], or InvalidID if there is none (also if a and b are the same vertex)
        /// </summary>
        public int FindEdge(int vA, int vB) {
            debug_check_is_vertex(vA);
            debug_check_is_vertex(vB);
            return find_edge(vA, vB);
        }

        /// <summary>
        /// Find edgeid for edge [a,b] from triangle that contains the edge.
        /// This is faster than FindEdge() because it is constant-time
        /// </summary>
        public int FindEdgeFromTri(int vA, int vB, int tID) {
            return find_edge_from_tri(vA, vB, tID);
        }

		/// <summary>
        /// If edge has vertices [a,b], and is connected two triangles [a,b,c] and [a,b,d],
        /// this returns [c,d], or [c,InvalidID] for a boundary edge
        /// </summary>
        public Index2i GetEdgeOpposingV(int eID)
        {
            // [TODO] there was a comment here saying this does more work than necessary??
			// ** it is important that verts returned maintain [c,d] order!!
			int i = 4*eID;
            int a = edges[i], b = edges[i + 1];
            int t0 = edges[i + 2], t1 = edges[i + 3];
			int c = IndexUtil.find_tri_other_vtx(a, b, triangles, t0);
            if (t1 != InvalidID) {
				int d = IndexUtil.find_tri_other_vtx(a, b, triangles, t1);
                return new Index2i(c, d);
            } else
                return new Index2i(c, InvalidID);
        }


        /// <summary>
        /// Find triangle made up of any permutation of vertices [a,b,c]. InvalidID if there is none, also if two of the vertices are equal.
        /// </summary>
        public int FindTriangle(int a, int b, int c)
        {
            if (a == b || b == c || a == c)
                return InvalidID;
            int eid = find_edge(a, b);
            if (eid == InvalidID)
                return InvalidID;
            int ei = 4 * eid;

            // triangles attached to edge [a,b] must contain verts a and b...
            int ti = 3 * edges[ei + 2];
            if (triangles[ti] == c || triangles[ti + 1] == c || triangles[ti + 2] == c )
                return edges[ei + 2];
            if (edges[ei + 3] != InvalidID) {
                ti = 3 * edges[ei + 3];
                if (triangles[ti] == c || triangles[ti + 1] == c || triangles[ti + 2] == c )
                    return edges[ei + 3];
            }

            return InvalidID;
        }



        /// <summary>
        /// Enumerate "other" vertices of edges connected to vertex (ie vertex one-ring)
        /// </summary>
		public IEnumerable<int> VtxVerticesItr(int vID) {
			if ( vertices_refcount.isValid(vID) ) {
                foreach ( int eid in vertex_edges.ValueItr(vID) )
                    yield return edge_other_v(eid, vID);
			}
		}


        /// <summary>
        /// Enumerate edge ids connected to vertex (ie edge one-ring)
        /// </summary>
		public IEnumerable<int> VtxEdgesItr(int vID) {
			if ( vertices_refcount.isValid(vID) ) {
                return vertex_edges.ValueItr(vID);
			}
            return Enumerable.Empty<int>();
        }


        /// <summary>
        /// Returns count of boundary edges at vertex, and 
        /// the first two boundary edges if found. 
        /// If return is > 2, call VtxAllBoundaryEdges
        /// </summary>
        public int VtxBoundaryEdges(int vID, ref int e0, ref int e1)
        {
            if ( vertices_refcount.isValid(vID) ) {
                int count = 0;
                foreach (int eid in vertex_edges.Values(vID)) {
                    int ei = 4 * eid;
                    if ( edges[ei+3] == InvalidID ) {
                        if (count == 0)
                            e0 = eid;
                        else if (count == 1)
                            e1 = eid;
                        count++;
                    }
                }
                return count;
            }
            Debug.Assert(false);
            return -1;
        }

        /// <summary>
        /// Find edge ids of boundary edges connected to vertex.
        /// e needs to be large enough (ie call VtxBoundaryEdges, or as large as max one-ring)
        /// returns count, ie number of elements of e that were filled
        /// </summary>
        public int VtxAllBoundaryEdges(int vID, int[] e)
        {
            if (vertices_refcount.isValid(vID)) {
                int count = 0;
                foreach (int eid in vertex_edges.Values(vID)) {
                    int ei = 4 * eid;
                    if ( edges[ei+3] == InvalidID ) 
                        e[count++] = eid;
                }
                return count;
            }
            Debug.Assert(false);
            return -1;
        }


        /// <summary>
        /// Get triangle one-ring at vertex. 
        /// bUseOrientation is more efficient but returns incorrect result if vertex is a bowtie
        /// </summary>
        public MeshResult GetVtxTriangles(int vID, List<int> vTriangles, bool bUseOrientation)
        {
            if (!IsVertex(vID))
                return MeshResult.Failed_NotAVertex;

            if (bUseOrientation) {
                foreach (int eid in vertex_edges.Values(vID)) {
                    int vOther = edge_other_v(eid, vID);
					int i = 4*eid;
                    int et0 = edges[i + 2];
                    if (tri_has_sequential_v(et0, vID, vOther))
                        vTriangles.Add(et0);
                    int et1 = edges[i + 3];
                    if (et1 != InvalidID && tri_has_sequential_v(et1, vID, vOther))
                        vTriangles.Add(et1);
                }
            } else {
                // brute-force method
                foreach (int eid in vertex_edges.Values(vID)) {
					int i = 4*eid;					
                    int t0 = edges[i + 2];
                    if (vTriangles.Contains(t0) == false)
                        vTriangles.Add(t0);
                    int t1 = edges[i + 3];
                    if (t1 != InvalidID && vTriangles.Contains(t1) == false)
                        vTriangles.Add(t1);
                }
            }
            return MeshResult.Ok;
        }


        /// <summary>
        /// return # of triangles attached to vID, or -1 if invalid vertex
        /// if bBruteForce = true, explicitly checks, which creates a list and is expensive
        /// default is false, uses orientation, no memory allocation
        /// </summary>
        public int GetVtxTriangleCount(int vID, bool bBruteForce = false)
        {
            if ( bBruteForce ) {
                List<int> vTriangles = new List<int>();
                if (GetVtxTriangles(vID, vTriangles, false) != MeshResult.Ok)
                    return -1;
                return vTriangles.Count;
            }

            if (!IsVertex(vID))
                return -1;
            int N = 0;
            foreach (int eid in vertex_edges.Values(vID)) {
                int vOther = edge_other_v(eid, vID);
				int i = 4*eid;
                int et0 = edges[i + 2];
                if (tri_has_sequential_v(et0, vID, vOther))
                    N++;
                int et1 = edges[i + 3];
                if (et1 != InvalidID && tri_has_sequential_v(et1, vID, vOther))
                    N++;
            }
            return N;
        }


        /// <summary>
        /// iterate over triangle IDs of vertex one-ring
        /// </summary>
		public IEnumerable<int> VtxTrianglesItr(int vID) {
			if ( IsVertex(vID) ) {
				foreach (int eid in vertex_edges.ValueItr(vID)) {
					int vOther = edge_other_v(eid, vID);
					int i = 4*eid;
					int et0 = edges[i + 2];
					if (tri_has_sequential_v(et0, vID, vOther))
						yield return et0;
					int et1 = edges[i + 3];
					if (et1 != InvalidID && tri_has_sequential_v(et1, vID, vOther))
						yield return et1;
				}
			}
		}

        /// <summary>
        /// Zero-allocation counterpart of VtxTrianglesItr(vID), appending the 1-ring triangles in the same order.
        /// </summary>
        internal void GetVtxTrianglesFast(int vID, List<int> vTriangles)
        {
            if (!IsVertex(vID)) return;
            foreach (int eid in vertex_edges.Values(vID)) {
                int vOther = edge_other_v(eid, vID);
                int i = 4 * eid;
                int et0 = edges[i + 2];
                if (tri_has_sequential_v(et0, vID, vOther))
                    vTriangles.Add(et0);
                int et1 = edges[i + 3];
                if (et1 != InvalidID && tri_has_sequential_v(et1, vID, vOther))
                    vTriangles.Add(et1);
            }
        }

        /// <summary>
        /// Zero-allocation counterpart of VtxVerticesItr(vID), appending the 1-ring neighbor vertex IDs.
        /// </summary>
        internal void GetVtxNeighborsFast(int vID, List<int> vNeighbors)
        {
            if (!vertices_refcount.isValid(vID)) return;
            foreach (int eid in vertex_edges.Values(vID))
                vNeighbors.Add(edge_other_v(eid, vID));
        }

        /// <summary>
        /// Closed bounding box of vID and all its 1-ring neighbor vertices (exact union of all 1-ring triangle boxes)
        /// without allocating an iterator.
        /// </summary>
        internal AxisAlignedBox3d GetVtxOneRingBounds(int vID)
        {
            if (!vertices_refcount.isValid(vID)) return AxisAlignedBox3d.Empty;
            var bx = new AxisAlignedBox3d(GetVertex(vID));
            foreach (int eid in vertex_edges.Values(vID))
                bx.Contain(GetVertex(edge_other_v(eid, vID)));
            return bx;
        }

        /// <summary>
        /// Zero-allocation struct enumerable over edge IDs incident to vID (exact same order as VtxEdgesItr).
        /// </summary>
        internal VtxEdgeEnumerable VtxEdgesFast(int vID)
        {
            return new VtxEdgeEnumerable(this, vID);
        }

        /// <summary>
        /// Zero-allocation struct enumerable over neighbor vertex IDs of vID (exact same order as VtxVerticesItr).
        /// </summary>
        internal VtxVertexEnumerable VtxVerticesFast(int vID)
        {
            return new VtxVertexEnumerable(this, vID);
        }

        /// <summary>
        /// Zero-allocation struct enumerable over triangle IDs incident to vID (exact same order as VtxTrianglesItr).
        /// </summary>
        internal VtxTriangleEnumerable VtxTrianglesFast(int vID)
        {
            return new VtxTriangleEnumerable(this, vID);
        }

        internal readonly struct VtxEdgeEnumerable
        {
            readonly DMesh3 mesh;
            readonly int vID;
            internal VtxEdgeEnumerable(DMesh3 mesh, int vID) { this.mesh = mesh; this.vID = vID; }
            public VtxEdgeEnumerator GetEnumerator() { return new VtxEdgeEnumerator(mesh, vID); }
        }

        internal struct VtxEdgeEnumerator
        {
            SmallListSet.ValueEnumerator inner;
            readonly bool active;

            internal VtxEdgeEnumerator(DMesh3 mesh, int vID)
            {
                if (mesh != null && mesh.vertices_refcount.isValid(vID)) {
                    inner = mesh.vertex_edges.Values(vID).GetEnumerator();
                    active = true;
                } else {
                    inner = default;
                    active = false;
                }
            }

            public int Current { get { return inner.Current; } }
            public bool MoveNext() { return active && inner.MoveNext(); }
        }

        internal readonly struct VtxVertexEnumerable
        {
            readonly DMesh3 mesh;
            readonly int vID;
            internal VtxVertexEnumerable(DMesh3 mesh, int vID) { this.mesh = mesh; this.vID = vID; }
            public VtxVertexEnumerator GetEnumerator() { return new VtxVertexEnumerator(mesh, vID); }
        }

        internal struct VtxVertexEnumerator
        {
            readonly DMesh3 mesh;
            readonly int vID;
            SmallListSet.ValueEnumerator inner;
            readonly bool active;
            int current;

            internal VtxVertexEnumerator(DMesh3 mesh, int vID)
            {
                this.mesh = mesh;
                this.vID = vID;
                current = InvalidID;
                if (mesh != null && mesh.vertices_refcount.isValid(vID)) {
                    inner = mesh.vertex_edges.Values(vID).GetEnumerator();
                    active = true;
                } else {
                    inner = default;
                    active = false;
                }
            }

            public int Current { get { return current; } }
            public bool MoveNext()
            {
                if (!active || !inner.MoveNext())
                    return false;
                current = mesh.edge_other_v(inner.Current, vID);
                return true;
            }
        }

        internal readonly struct VtxTriangleEnumerable
        {
            readonly DMesh3 mesh;
            readonly int vID;
            internal VtxTriangleEnumerable(DMesh3 mesh, int vID) { this.mesh = mesh; this.vID = vID; }
            public VtxTriangleEnumerator GetEnumerator() { return new VtxTriangleEnumerator(mesh, vID); }
        }

        internal struct VtxTriangleEnumerator
        {
            readonly DMesh3 mesh;
            readonly int vID;
            SmallListSet.ValueEnumerator inner;
            readonly bool active;
            int pendingTri;
            int current;

            internal VtxTriangleEnumerator(DMesh3 mesh, int vID)
            {
                this.mesh = mesh;
                this.vID = vID;
                pendingTri = InvalidID;
                current = InvalidID;
                if (mesh != null && mesh.IsVertex(vID)) {
                    inner = mesh.vertex_edges.Values(vID).GetEnumerator();
                    active = true;
                } else {
                    inner = default;
                    active = false;
                }
            }

            public int Current { get { return current; } }
            public bool MoveNext()
            {
                if (!active)
                    return false;
                if (pendingTri != InvalidID) {
                    current = pendingTri;
                    pendingTri = InvalidID;
                    return true;
                }
                while (inner.MoveNext()) {
                    int eid = inner.Current;
                    int vOther = mesh.edge_other_v(eid, vID);
                    int i = 4 * eid;
                    int et0 = mesh.edges[i + 2];
                    int et1 = mesh.edges[i + 3];
                    bool has0 = mesh.tri_has_sequential_v(et0, vID, vOther);
                    bool has1 = et1 != InvalidID && mesh.tri_has_sequential_v(et1, vID, vOther);
                    if (has0) {
                        current = et0;
                        if (has1)
                            pendingTri = et1;
                        return true;
                    }
                    if (has1) {
                        current = et1;
                        return true;
                    }
                }
                return false;
            }
        }


        /// <summary>
        ///  from edge and vert, returns other vert, two opposing verts, and two triangles.
        ///  At a boundary edge oppV2 and t2 are InvalidID.
        /// </summary>
        public void GetVtxNbrhood(int eID, int vID, ref int vOther, ref int oppV1, ref int oppV2, ref int t1, ref int t2)
		{
			int i = 4*eID;
			vOther = (edges[i] == vID) ? edges[i+1] : edges[i];
			t1 = edges[i + 2];
			oppV1 = IndexUtil.find_tri_other_vtx(vID, vOther, triangles, t1);
			t2 = edges[i + 3];
			if ( t2 != InvalidID )
				oppV2 = IndexUtil.find_tri_other_vtx(vID, vOther, triangles, t2);
			else
				oppV2 = InvalidID;
		}


        /// <summary>
        /// Fastest possible one-ring centroid. This is used inside many other algorithms
        /// so it helps to have it be maximally efficient
        /// </summary>
        public void VtxOneRingCentroid(int vID, ref Vector3d centroid)
        {
            centroid = Vector3d.Zero;
            if (vertices_refcount.isValid(vID)) {
                int n = 0;
                foreach (int eid in vertex_edges.Values(vID)) {
                    int other_idx = 3 * edge_other_v(eid, vID);
                    centroid.x += vertices[other_idx];
                    centroid.y += vertices[other_idx + 1];
                    centroid.z += vertices[other_idx + 2];
                    n++;
                }
                if (n > 0) {
                    double d = 1.0 / n;
                    centroid.x *= d; centroid.y *= d; centroid.z *= d;
                }
            }
        }



        // vertices with more edges than this are searched from the other end if that has fewer
        const int LongEdgeList = 16;

        int find_edge(int vA, int vB)
        {
            // [RMS] edge vertices must be sorted (min,max),
            //   that means we only need one index-check in inner loop.
            //   commented out code is robust to incorrect ordering, but slower.
            int vO = Math.Max(vA, vB);
            int vI = Math.Min(vA, vB);
            if (vI == vO)
                return InvalidID;       // (the search below would find an edge from a smaller vertex to vO)
            // The list of a vertex of high degree is long: search the shorter one. An edge of vO whose smaller vertex is vI is the
            // edge (vI, vO), and a valid mesh has at most one, so both searches find the same edge.
            int n = vertex_edges.Count(vI);
            if (n > LongEdgeList && vO < vertex_edges.Size && vertex_edges.Count(vO) < n)
                return vertex_edges.FindByKey(vO, edges, vI, InvalidID, 0);
            // (the first edge of vI with edges[4 eid + 1] == vO, as foreach over ValueItr(vI), without its iterator)
            return vertex_edges.FindByKey(vI, edges, vO, InvalidID, 1);

            // this is slower, likely because it creates new func<> every time. can we do w/o that?
            //return vertex_edges.Find(vI, (eid) => { return edges[4 * eid + 1] == vO; }, InvalidID);
        }

        int find_edge_from_tri(int vA, int vB, int tID)
        {
            int i = 3 * tID;
            int t0 = triangles[i], t1 = triangles[i + 1];
            if (IndexUtil.same_pair_unordered(vA, vB, t0, t1))
                return triangle_edges[i];
            int t2 = triangles[i + 2];
            if (IndexUtil.same_pair_unordered(vA, vB, t1, t2))
                return triangle_edges[i+1];
            if (IndexUtil.same_pair_unordered(vA, vB, t2, t0))
                return triangle_edges[i+2];
            return InvalidID;
        }
    }
}
