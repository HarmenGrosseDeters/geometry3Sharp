using System;
using System.Collections;
using System.Collections.ObjectModel;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Runtime.CompilerServices;

// DMesh3: compact copies, compacting in place and rebuilding the topology
namespace g3
{
    public partial class DMesh3
    {
        /// <summary>
        /// Result of CompactCopy: MapV maps vertex IDs of the source mesh to vertex IDs of this mesh. An ID below the source's MaxVertexID that
        /// is no vertex of the source gives int.MinValue (IndexMap.InvalidIndex), except if the source is compact: then MapV is the identity.
        /// </summary>
        public struct CompactInfo
        {
            public IIndexMap MapV;
        }
        /// <summary>
        /// Replace the contents of THIS mesh with a compact copy of mesh copy (no gaps in the ID spaces; vertices and
        /// triangles keep their relative order, unreferenced vertices are kept). Returns the vertex ID map.
        /// Usually called through the constructor new DMesh3(mesh, true).
        /// </summary>
        public CompactInfo CompactCopy(DMesh3 copy, bool bNormals = true, bool bColors = true, bool bUVs = true)
        {
            if (copy == this)
                copy = new DMesh3(this);        // the arrays are replaced below, before they are read

            if ( copy.IsCompact ) {
                Copy(copy, bNormals, bColors, bUVs);
                CompactInfo ci = new CompactInfo() { MapV = new IdentityIndexMap() };
                return ci;
            }

            vertices = new DVector<double>();
            vertex_edges = new SmallListSet();
            vertices_refcount = new RefCountVector();
            triangles = new DVector<int>();
            triangle_edges = new DVector<int>();
            triangles_refcount = new RefCountVector();
            edges = new DVector<int>();
            edges_refcount = new RefCountVector();
            max_group_id = 0;

            normals = (bNormals && copy.normals != null) ? new DVector<float>() : null;
            NormalsLeftOut = bNormals && copy.NormalsLeftOut;
            colors = (bColors && copy.colors != null) ? new DVector<float>() : null;
            uv = (bUVs && copy.uv != null) ? new DVector<float>() : null;
            triangle_groups = (copy.triangle_groups != null) ? new DVector<int>() : null;

            ReserveCapacity(copy.VertexCount, copy.TriangleCount, copy.EdgeCount);

            // [TODO] if we knew some of these were dense we could copy directly...

            NewVertexInfo vinfo = new NewVertexInfo();
            int[] mapV = new_vertex_map(copy.MaxVertexID);
            int maxV = copy.vertices_refcount.max_index;
            for (int vid = 0; vid < maxV; ++vid) {
                if (!copy.vertices_refcount.isValidUnsafe(vid))
                    continue;
                copy.GetVertex(vid, ref vinfo, bNormals, bColors, bUVs);
                mapV[vid] = AppendVertex(vinfo);
            }

            // [TODO] would be much faster to explicitly copy triangle & edge data structures!!

            int maxT = copy.triangles_refcount.max_index;
            for (int tid = 0; tid < maxT; ++tid) {
                if (!copy.triangles_refcount.isValidUnsafe(tid))
                    continue;
                Index3i t = copy.GetTriangle(tid);
                t.a = mapV[t.a]; t.b = mapV[t.b]; t.c = mapV[t.c];
                int g = (copy.HasTriangleGroups) ? copy.GetTriangleGroup(tid) : InvalidID;
                AppendTriangle(t, g);
                max_group_id = Math.Max(max_group_id, g+1);
            }

            updateTimeStamp(true);      // (the appends count, but a source without vertices has none)

            return new CompactInfo() {
                MapV = new IndexMap(mapV, mapV.Length)
            };
        }

        // map of a source mesh's vertex IDs with every entry invalid
        static int[] new_vertex_map(int maxVertexID)
        {
            int[] mapV = new int[maxVertexID];
            for (int i = 0; i < mapV.Length; ++i)
                mapV[i] = int.MinValue;     // IndexMap.InvalidIndex
            return mapV;
        }



        /// <summary>
        /// Rebuild mesh topology.
        /// assumes that we have initialized vertices, triangles, and edges buffers,
        /// and edges refcounts. Discards old derived topology and rebuilds vertex and tri refcounts,
        /// triangle edges and vertex edges. Vertices that were live stay live, also without edges.
        /// Throws InvalidOperationException, before it changes anything, if a vertex would get more than 32,766 triangles (its count is a short).
        /// </summary>
        public void RebuildFromEdgeRefcounts()
        {
            int MaxVID = vertices.Length / 3;
            int MaxTID = triangles.Length / 3;

            // the vertex counts first, so that nothing is changed when one does not fit: the triangles after the rebuild are those of the valid edges
            {
                bool[] seen = new bool[MaxTID];
                int[] perVertex = new int[MaxVID];
                for (int eid = 0, MaxEdge = edges.Length / 4; eid < MaxEdge; ++eid) {
                    if (edges_refcount.isValid(eid) == false)
                        continue;
                    for (int j = 2; j <= 3; ++j) {
                        int t = edges[4 * eid + j];
                        if (t < 0 || t >= MaxTID || seen[t])
                            continue;
                        seen[t] = true;
                        for (int k = 0; k < 3; ++k) {
                            int v = triangles[3 * t + k];
                            if (v >= 0 && v < MaxVID && ++perVertex[v] > short.MaxValue - 1)
                                throw new InvalidOperationException("DMesh3.RebuildFromEdgeRefcounts: vertex " + v + " has more than " + (short.MaxValue - 1) + " triangles (its count is a short); the mesh is not changed");
                        }
                    }
                }
            }

            triangle_edges.resize(triangles.Length);
            triangles_refcount.RawRefCounts.resize(MaxTID);
            for (int tid = 0; tid < MaxTID; ++tid)
                triangles_refcount.set_Unsafe(tid, RefCountVector.invalid);

            vertex_edges = new SmallListSet();
            vertex_edges.Resize(MaxVID);
            vertices_refcount.RawRefCounts.resize(MaxVID);
            for (int vid = 0; vid < MaxVID; ++vid) {
                if (vertices_refcount.isValidUnsafe(vid)) {
                    allocate_edges_list(vid);
                    vertices_refcount.set_Unsafe(vid, 1);
                } else
                    vertices_refcount.set_Unsafe(vid, RefCountVector.invalid);
            }

            int MaxEID = edges.Length / 4;
            for ( int eid = 0; eid < MaxEID; ++eid ) {
                if (edges_refcount.isValid(eid) == false)
                    continue;
                int va = edges[4 * eid];
                int vb = edges[4 * eid + 1];
                int t0 = edges[4 * eid + 2];
                int t1 = edges[4 * eid + 3];

                // set vertex and tri refcounts to 1
                // find edges [a,b] in each triangle and set its tri-edge to this edge

                if (vertices_refcount.isValidUnsafe(va) == false) {
                    allocate_edges_list(va);
                    vertices_refcount.set_Unsafe(va, 1);
                }
                if (vertices_refcount.isValidUnsafe(vb) == false) {
                    allocate_edges_list(vb);
                    vertices_refcount.set_Unsafe(vb, 1);
                }
                triangles_refcount.set_Unsafe(t0, 1);
                Index3i tri0 = GetTriangle(t0);
                int idx0 = IndexUtil.find_edge_index_in_tri(va, vb, ref tri0);
                triangle_edges[3 * t0 + idx0] = eid;

                if (t1 != InvalidID) {
                    triangles_refcount.set_Unsafe(t1, 1);
                    Index3i tri1 = GetTriangle(t1);
                    int idx1 = IndexUtil.find_edge_index_in_tri(va, vb, ref tri1);
                    triangle_edges[3 * t1 + idx1] = eid;
                }

                // add this edge to both vertices
                vertex_edges.Insert(va, eid);
                vertex_edges.Insert(vb, eid);
            }

            // iterate over triangles and increment vtx refcount for each tri
            bool has_groups = HasTriangleGroups;
            max_group_id = 0;
            for ( int tid = 0; tid < MaxTID; ++tid ) {
                if (triangles_refcount.isValid(tid) == false)
                    continue;
                int a = triangles[3 * tid], b = triangles[3 * tid + 1], c = triangles[3 * tid + 2];
                vertices_refcount.increment(a);
                vertices_refcount.increment(b);
                vertices_refcount.increment(c);

                if (has_groups) {
                    int gid = triangle_groups[tid];
                    if (gid >= max_group_id)
                        max_group_id = (gid < int.MaxValue) ? gid + 1 : int.MaxValue;
                }
            }

            vertices_refcount.rebuild_free_list();
            triangles_refcount.rebuild_free_list();
            edges_refcount.rebuild_free_list();

            updateTimeStamp(true);
        }



        /// <summary>
        /// Compact mesh in-place, by moving vertices around and rewriting indices.
        /// Should be faster if the amount of compacting is not too significant, and
        /// is useful in some places.
        /// [TODO] vertex_edges is not compacted. does not affect indices, but does keep memory.
        /// 
        /// If bComputeCompactInfo=false, the returned CompactInfo is not initialized
        /// </summary>
        public CompactInfo CompactInPlace(bool bComputeCompactInfo = false)
        {
            IndexMap mapV = (bComputeCompactInfo) ? new IndexMap(MaxVertexID, VertexCount) : null;
            CompactInfo ci = new CompactInfo();
            ci.MapV = mapV;
            if (mapV != null) {
                // vertices that do not move keep their id; the loop below only records the moved ones
                foreach (int vid in VertexIndices())
                    mapV[vid] = vid;
            }

            // find first free vertex, and last used vertex
            int iLastV = MaxVertexID - 1, iCurV = 0;
            while (iLastV >= 0 && vertices_refcount.isValidUnsafe(iLastV) == false)
                iLastV--;
            while (iCurV < MaxVertexID && vertices_refcount.isValidUnsafe(iCurV))
                iCurV++;

            DVector<short> vref = vertices_refcount.RawRefCounts;

            while (iCurV < iLastV) {
                int kc = iCurV * 3, kl = iLastV * 3;
                vertices[kc] = vertices[kl];  vertices[kc+1] = vertices[kl+1];  vertices[kc+2] = vertices[kl+2];
                if ( normals != null ) {
                    normals[kc] = normals[kl];  normals[kc+1] = normals[kl+1];  normals[kc+2] = normals[kl+2];
                }
                if (colors != null) {
                    colors[kc] = colors[kl];  colors[kc+1] = colors[kl+1];  colors[kc+2] = colors[kl+2];
                }
                if (uv != null) {
                    int ukc = iCurV * 2, ukl = iLastV * 2;
                    uv[ukc] = uv[ukl]; uv[ukc+1] = uv[ukl+1];
                }

                foreach ( int eid in vertex_edges.Values(iLastV) ) {
                    // replace vertex in edges
                    replace_edge_vertex(eid, iLastV, iCurV);

                    // replace vertex in triangles
                    int t0 = edges[4*eid + 2];
                    replace_tri_vertex(t0, iLastV, iCurV);
                    int t1 = edges[4*eid + 3];
                    if ( t1 != DMesh3.InvalidID )
                        replace_tri_vertex(t1, iLastV, iCurV);
                }

                // shift vertex refcount to new position
                vref[iCurV] = vref[iLastV];
                vref[iLastV] = RefCountVector.invalid;

                // Isolated vertices may have no allocated adjacency list, or an empty retained block.
                if (vertex_edges.Count(iLastV) > 0)
                    vertex_edges.Move(iLastV, iCurV);
                else
                    vertex_edges.Clear(iLastV);

                if (mapV != null)
                    mapV[iLastV] = iCurV;

                // move cur forward one, last back one, and  then search for next valid
                iLastV--; iCurV++;
                while (iLastV >= 0 && vertices_refcount.isValidUnsafe(iLastV) == false)
                    iLastV--;
                while (iCurV < iLastV && vertices_refcount.isValidUnsafe(iCurV))
                    iCurV++;
            }

            // trim vertices data structures
            vertices_refcount.TrimDense(VertexCount);
            vertices.resize(VertexCount*3);
            if (normals != null)
                normals.resize(VertexCount * 3);
            if (colors != null)
                colors.resize(VertexCount * 3);
            if (uv != null)
                uv.resize(VertexCount * 2);

            // [TODO] vertex_edges!!!

            /* shift triangles */

            // find first free triangle, and last valid triangle
            int iLastT = MaxTriangleID - 1, iCurT = 0;
            while (iLastT >= 0 && triangles_refcount.isValidUnsafe(iLastT) == false)
                iLastT--;
            while (iCurT < MaxTriangleID && triangles_refcount.isValidUnsafe(iCurT))
                iCurT++;

            DVector<short> tref = triangles_refcount.RawRefCounts;

            while (iCurT < iLastT) {
                int kc = iCurT * 3, kl = iLastT * 3;

                // shift triangle
                for (int j = 0; j < 3; ++j) {
                    triangles[kc + j] = triangles[kl + j];
                    triangle_edges[kc + j] = triangle_edges[kl + j];
                }
                if (triangle_groups != null)
                    triangle_groups[iCurT] = triangle_groups[iLastT];

                // update edges
                for ( int j = 0; j < 3; ++j ) {
                    int eid = triangle_edges[kc + j];
                    replace_edge_triangle(eid, iLastT, iCurT);
                }

                // shift triangle refcount to new position
                tref[iCurT] = tref[iLastT];
                tref[iLastT] = RefCountVector.invalid;

                // move cur forward one, last back one, and  then search for next valid
                iLastT--; iCurT++;
                while (iLastT >= 0 && triangles_refcount.isValidUnsafe(iLastT) == false)
                    iLastT--;
                while (iCurT < iLastT && triangles_refcount.isValidUnsafe(iCurT))
                    iCurT++;
            }

            // trim triangles data structures
            triangles_refcount.TrimDense(TriangleCount);
            triangles.resize(TriangleCount*3);
            triangle_edges.resize(TriangleCount*3);
            if (triangle_groups != null)
                triangle_groups.resize(TriangleCount);

            /* shift edges */

            // find first free edge, and last used edge
            int iLastE = MaxEdgeID - 1, iCurE = 0;
            while (iLastE >= 0 && edges_refcount.isValidUnsafe(iLastE) == false)
                iLastE--;
            while (iCurE < MaxEdgeID && edges_refcount.isValidUnsafe(iCurE))
                iCurE++;

            DVector<short> eref = edges_refcount.RawRefCounts;

            while (iCurE < iLastE) {
                int kc = iCurE * 4, kl = iLastE * 4;

                // shift edge
                for (int j = 0; j < 4; ++j) {
                    edges[kc + j] = edges[kl + j];
                }

                // replace edge in vertex edges lists
                int v0 = edges[kc], v1 = edges[kc + 1];
                vertex_edges.Replace(v0, (eid) => { return eid == iLastE; }, iCurE);
                vertex_edges.Replace(v1, (eid) => { return eid == iLastE; }, iCurE);

                // replace edge in triangles
                replace_triangle_edge(edges[kc + 2], iLastE, iCurE);
                if (edges[kc + 3] != DMesh3.InvalidID)
                    replace_triangle_edge(edges[kc + 3], iLastE, iCurE);

                // shift triangle refcount to new position
                eref[iCurE] = eref[iLastE];
                eref[iLastE] = RefCountVector.invalid;

                // move cur forward one, last back one, and  then search for next valid
                iLastE--; iCurE++;
                while (iLastE >= 0 && edges_refcount.isValidUnsafe(iLastE) == false)
                    iLastE--;
                while (iCurE < iLastE && edges_refcount.isValidUnsafe(iCurE))
                    iCurE++;
            }

            // trim edge data structures
            edges_refcount.TrimDense(EdgeCount);
            edges.resize(EdgeCount*4);

            updateTimeStamp(true);      // ids changed, so cached data (bounds, spatial structures) is stale
            return ci;
        }
    }
}
