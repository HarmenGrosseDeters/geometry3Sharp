using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Diagnostics;

namespace g3
{


	/// <summary>
	/// Extract boundary EdgeLoops for a triangle subregion of a DMesh3. Each loop is a simple cycle
	/// (bowtie vertices split walks into simple loops) oriented along the region boundary orientation,
	/// or along the majority of its edges if triangles along the region boundary are inconsistently
	/// oriented (see SawInconsistentOrientation, IsConsistentlyOriented). The mesh is not modified.
	/// </summary>
    public class MeshRegionBoundaryLoops : IEnumerable<EdgeLoop>
    {
        public DMesh3 Mesh;
        public List<EdgeLoop> Loops;

        /// <summary>
        /// true if a region boundary loop had to be walked against the region boundary orientation
        /// somewhere (inconsistently oriented triangles along the boundary). Such loops follow the
        /// majority orientation.
        /// </summary>
        public bool SawInconsistentOrientation = false;

        // list of included triangles and edges
        IndexFlagSet triangles;
        IndexFlagSet edges;


        public MeshRegionBoundaryLoops(DMesh3 mesh, int[] RegionTris, bool bAutoCompute = true)
        {
            this.Mesh = mesh;

            // make flag set for included triangles (matches upstream: invalid ids throw)
            triangles = new IndexFlagSet(mesh.MaxTriangleID, RegionTris.Length);
            for (int i = 0; i < RegionTris.Length; ++i)
                triangles[RegionTris[i]] = true;

            // make flag set for region boundary edges
            edges = new IndexFlagSet(mesh.MaxEdgeID, RegionTris.Length);
            for (int i = 0; i < RegionTris.Length; ++i) {
                int tid = RegionTris[i];
                Index3i te = Mesh.GetTriEdges(tid);
                for (int j = 0; j < 3; ++j) {
                    int eid = te[j];
                    if (!edges.Contains(eid)) {
                        Index2i et = mesh.GetEdgeT(eid);
                        if (et.b == DMesh3.InvalidID || triangles[et.a] != triangles[et.b])
                            edges.Add(eid);
                    }
                }
            }

            if (bAutoCompute)
                Compute();
        }

        public int Count {
            get { return Loops.Count; }
        }

        public EdgeLoop this[int index] {
            get { return Loops[index]; }
        }

        public IEnumerator<EdgeLoop> GetEnumerator() {
            return Loops.GetEnumerator();
        }
        IEnumerator IEnumerable.GetEnumerator() {
            return Loops.GetEnumerator();
        }


        /// <summary>
        /// Index of Loop with largest vertex count (0 if there are no loops, so check Count first)
        /// </summary>
        public int MaxVerticesLoopIndex {
            get {
                int j = 0;
                for (int i = 1; i < Loops.Count; ++i) {
                    if (Loops[i].Vertices.Length > Loops[j].Vertices.Length)
                        j = i;
                }
                return j;
            }
        }


        /// <summary>
        /// true if every edge of the loop runs in its region boundary orientation (as given by the
        /// adjacent triangle inside RegionTris).
        /// </summary>
        public bool IsConsistentlyOriented(EdgeLoop loop)
        {
            int N = loop.Vertices.Length;
            for (int j = 0; j < N; ++j) {
                int tid_in = DMesh3.InvalidID, tid_out = DMesh3.InvalidID;
                if (!edge_is_boundary(loop.Edges[j], ref tid_in, ref tid_out))
                    return false;
                if (get_oriented_edgev(loop.Edges[j], tid_in, tid_out).a != loop.Vertices[j])
                    return false;
            }
            return true;
        }


        bool edge_is_boundary(int eid)
        {
            return edges.Contains(eid);
        }

        // returns true for both internal region borders and mesh boundary edges of the region
        // tid_in and tid_out are triangles 'in' and 'out' of set, respectively
        bool edge_is_boundary(int eid, ref int tid_in, ref int tid_out)
        {
            if (edges.Contains(eid) == false)
                return false;

            tid_in = tid_out = DMesh3.InvalidID;
            Index2i et = Mesh.GetEdgeT(eid);
            if (et.b == DMesh3.InvalidID) {       // mesh boundary edge
                tid_in = et.a;
                tid_out = et.b;
                return true;
            }

            bool in0 = triangles[et.a];
            bool in1 = triangles[et.b];
            if (in0 != in1) {
                tid_in = (in0) ? et.a : et.b;
                tid_out = (in0) ? et.b : et.a;
                return true;
            }
            return false;
        }


        // return same indices as GetEdgeV, but oriented based on attached region triangle
        Index2i get_oriented_edgev(int eID, int tid_in, int tid_out)
        {
            Index2i edgev = Mesh.GetEdgeV(eID);
            int a = edgev.a, b = edgev.b;
            Index3i tri = Mesh.GetTriangle(tid_in);
            int ai = IndexUtil.find_edge_index_in_tri(a, b, ref tri);
            return new Index2i(tri[ai], tri[(ai + 1) % 3]);
        }

        Index2i get_oriented_edgev(int eID)
        {
            int tid_in = DMesh3.InvalidID, tid_out = DMesh3.InvalidID;
            edge_is_boundary(eID, ref tid_in, ref tid_out);
            return get_oriented_edgev(eID, tid_in, tid_out);
        }


        // returns first two region boundary edges, and count of total region boundary edges
        public int vertex_boundary_edges(int vID, ref int e0, ref int e1)
        {
            int count = 0;
            foreach (int eid in Mesh.VtxEdgesItr(vID)) {
                if (edge_is_boundary(eid)) {
                    if (count == 0)
                        e0 = eid;
                    else if (count == 1)
                        e1 = eid;
                    count++;
                }
            }
            return count;
        }


        // e needs to be large enough (ie call vertex_boundary_edges, or as large as max one-ring)
        // returns count, ie number of elements of e that were filled
        public int all_vertex_boundary_edges(int vID, int[] e)
        {
            int count = 0;
            foreach (int eid in Mesh.VtxEdgesItr(vID)) {
                if (edge_is_boundary(eid))
                    e[count++] = eid;
            }
            return count;
        }


        /// <summary>
        /// Find the set of simple EdgeLoops bounding 'in' triangles. Preserves upstream walk order,
        /// start vertices, and BowtieVertices wherever triangles are consistently oriented and bowties
        /// decompose cleanly; falls back to an O(N) closed-walk + stack cycle splitter on inconsistently
        /// oriented boundaries or interleaved bowties. Always returns true unless the underlying mesh
        /// connectivity is broken (throws MeshBoundaryLoopsException).
        /// </summary>
        public bool Compute()
        {
            SawInconsistentOrientation = false;
            Loops = new List<EdgeLoop>();

            if (edges.Count == 0)
                return true;

            IndexFlagSet used_edge = new IndexFlagSet(Mesh.MaxEdgeID, edges.Count);
            List<int> loop_edges = new List<int>();
            List<int> loop_verts = new List<int>();
            List<int> bowties = new List<int>();
            int[] all_e = new int[16];
            bool needFallback = false;

            foreach (int eid in edges) {
                if (used_edge[eid])
                    continue;
                if (!edge_is_boundary(eid))
                    continue;

                int eStart = eid;
                used_edge[eStart] = true;
                loop_edges.Add(eStart);
                int eCur = eid;

                bool bClosed = false;
                while (!bClosed) {
                    int tid_in = DMesh3.InvalidID, tid_out = DMesh3.InvalidID;
                    edge_is_boundary(eCur, ref tid_in, ref tid_out);

                    Index2i ev = get_oriented_edgev(eCur, tid_in, tid_out);
                    int cure_a = ev.a, cure_b = ev.b;
                    loop_verts.Add(cure_a);

                    int e0 = -1, e1 = 1;
                    int bdry_nbrs = vertex_boundary_edges(cure_b, ref e0, ref e1);

                    if (bdry_nbrs < 2)
                        throw new MeshBoundaryLoopsException("MeshRegionBoundaryLoops.Compute: found broken neighbourhood at vertex " + cure_b) { UnclosedLoop = true };

                    int eNext = -1;
                    if (bdry_nbrs > 2) {
                        if (cure_b == loop_verts[0]) {
                            eNext = -2;
                        } else {
                            if (bdry_nbrs >= all_e.Length)
                                all_e = new int[bdry_nbrs];
                            int num_be = all_vertex_boundary_edges(cure_b, all_e);
                            Debug.Assert(num_be == bdry_nbrs);

                            eNext = find_left_turn_edge(eCur, cure_b, all_e, num_be, used_edge);
                            if (eNext == -1) {
                                needFallback = true;
                                break;
                            }
                        }

                        if (!bowties.Contains(cure_b))
                            bowties.Add(cure_b);

                    } else {
                        Debug.Assert(e0 == eCur || e1 == eCur);
                        eNext = (e0 == eCur) ? e1 : e0;
                    }

                    if (eNext == -2) {
                        bClosed = true;
                    } else if (eNext == eStart) {
                        bClosed = true;
                    } else {
                        if (used_edge[eNext] || get_oriented_edgev(eNext).a != cure_b) {
                            needFallback = true;
                            break;
                        }
                        loop_edges.Add(eNext);
                        eCur = eNext;
                        used_edge[eCur] = true;
                    }
                }

                if (needFallback)
                    break;

                if (bowties.Count > 0) {
                    List<EdgeLoop> subloops = extract_subloops(loop_verts, loop_edges, bowties);
                    if (subloops == null) {
                        needFallback = true;
                        break;
                    }
                    for (int i = 0; i < subloops.Count; ++i)
                        add_simple(subloops[i]);
                } else {
                    EdgeLoop loop = new EdgeLoop(Mesh);
                    loop.Vertices = loop_verts.ToArray();
                    loop.Edges = loop_edges.ToArray();
                    Loops.Add(loop);
                }

                loop_edges.Clear();
                loop_verts.Clear();
                bowties.Clear();
            }

            if (needFallback)
                return compute_closed_walks_fallback();

            return true;
        }


        // A part that extract_subloops cut out can still pass a vertex twice (three corners of the region at one vertex):
        // split it there. Any other loop is added as it is.
        void add_simple(EdgeLoop loop)
        {
            if (new HashSet<int>(loop.Vertices).Count == loop.Vertices.Length) {
                Loops.Add(loop);
                return;
            }
            MeshBoundaryLoops.SplitWalkIntoSimpleLoops(new List<int>(loop.Vertices), new List<int>(loop.Edges), loop.Vertices[0],
                (vertices, edges_in_loop) => Loops.Add(new EdgeLoop(Mesh) {
                    Vertices = vertices.ToArray(), Edges = edges_in_loop.ToArray(), BowtieVertices = loop.BowtieVertices
                }));
        }


        // Fallback for inconsistently oriented region boundaries or interleaved bowties where
        // upstream's oriented walk hangs or extract_subloops fails.
        bool compute_closed_walks_fallback()
        {
            SawInconsistentOrientation = false;
            Loops = new List<EdgeLoop>();

            IndexFlagSet used_edge = new IndexFlagSet(Mesh.MaxEdgeID, edges.Count);
            int[] all_e = new int[16];
            List<int> walkV = new List<int>(), walkE = new List<int>();

            foreach (int eStart in edges) {
                if (used_edge[eStart])
                    continue;

                walkV.Clear();
                walkE.Clear();
                Index2i ev = get_oriented_edgev(eStart);
                int startV = ev.a, curV = ev.b, curE = eStart;
                used_edge[eStart] = true;
                walkV.Add(startV);
                walkE.Add(eStart);

                while (curV != startV) {
                    int nbe = collect_unused_boundary_edges(curV, used_edge, ref all_e);
                    if (nbe == 0)
                        throw new MeshBoundaryLoopsException("MeshRegionBoundaryLoops.Compute: found broken neighbourhood at vertex " + curV) { UnclosedLoop = true };

                    int eNext = choose_next_edge(curE, curV, all_e, nbe, used_edge);
                    used_edge[eNext] = true;
                    walkV.Add(curV);
                    walkE.Add(eNext);
                    curV = Mesh.edge_other_v(eNext, curV);
                    curE = eNext;
                }

                MeshBoundaryLoops.SplitWalkIntoSimpleLoops(walkV, walkE, walkV[0], add_loop);
            }

            return true;
        }


        int collect_unused_boundary_edges(int vid, IndexFlagSet used_edge, ref int[] all_e)
        {
            int nbe = vertex_boundary_edges(vid, ref all_e[0], ref all_e[1]);
            if (nbe > 2) {
                if (nbe > all_e.Length)
                    all_e = new int[2 * nbe];
                nbe = all_vertex_boundary_edges(vid, all_e);
            }
            int outCount = 0;
            for (int k = 0; k < nbe; ++k) {
                int e = all_e[k];
                if (!used_edge[e])
                    all_e[outCount++] = e;
            }
            return outCount;
        }


        int choose_next_edge(int curE, int curV, int[] unused_edges, int count, IndexFlagSet used_edge)
        {
            if (count == 1)
                return unused_edges[0];
            int eNext = find_left_turn_edge(curE, curV, unused_edges, count, used_edge);
            if (eNext != -1)
                return eNext;
            return unused_edges[0];
        }


        // loop edge j connects vertices j and j+1. Orient along the majority of its region boundary edges.
        void add_loop(List<int> vertices, List<int> edges_in_loop)
        {
            List<int> bowties = null;
            int e0 = -1, e1 = -1;
            for (int i = 1; i <= vertices.Count; ++i) {
                int v = vertices[i % vertices.Count];
                if (vertex_boundary_edges(v, ref e0, ref e1) > 2) {
                    if (bowties == null)
                        bowties = new List<int>();
                    if (!bowties.Contains(v))
                        bowties.Add(v);
                }
            }
            int[] bowtieArr = (bowties != null) ? bowties.ToArray() : null;
            Loops.Add(MeshBoundaryLoops.BuildOrientedLoop(Mesh, vertices, edges_in_loop, get_oriented_edgev, ref SawInconsistentOrientation, bowtieArr));
        }


        Vector3d get_vtx_normal(int vid, int incoming_e)
        {
            Vector3d sum = Vector3d.Zero;
            int count = 0;
            foreach (int ti in Mesh.VtxTrianglesItr(vid)) {
                Vector3d tn = MeshBoundaryLoops.SafeTriUnitNormal(Mesh, ti);
                if (tn != Vector3d.Zero) {
                    sum += tn;
                    count++;
                }
            }
            if (count > 0 && sum.MaxAbs > 1e-12 * count)
                return MeshBoundaryLoops.SafeUnitVector(sum);
            int tid_in = DMesh3.InvalidID, tid_out = DMesh3.InvalidID;
            if (edge_is_boundary(incoming_e, ref tid_in, ref tid_out) && tid_in != DMesh3.InvalidID)
                return MeshBoundaryLoops.SafeTriUnitNormal(Mesh, tid_in);
            return Vector3d.Zero;
        }


        int find_left_turn_edge(int incoming_e, int bowtie_v, int[] bdry_edges, int bdry_edges_count, IndexFlagSet used_edges)
        {
            Vector3d n = get_vtx_normal(bowtie_v, incoming_e);
            int other_v = Mesh.edge_other_v(incoming_e, bowtie_v);
            Vector3d ab = MeshBoundaryLoops.SafeEdgeDirection(Mesh.GetVertex(other_v), Mesh.GetVertex(bowtie_v));

            int best_e = -1;
            double best_score = double.PositiveInfinity;
            int fallback_e = -1;

            for (int i = 0; i < bdry_edges_count; ++i) {
                int bdry_eid = bdry_edges[i];
                if (used_edges[bdry_eid])
                    continue;
                Index2i bdry_ev = get_oriented_edgev(bdry_eid);
                if (bdry_ev.a != bowtie_v)
                    continue;

                if (fallback_e == -1)
                    fallback_e = bdry_eid;

                Vector3d bc = MeshBoundaryLoops.SafeEdgeDirection(Mesh.GetVertex(bowtie_v), Mesh.GetVertex(bdry_ev.b));
                if (MeshBoundaryLoops.TryProjectedTurnScore(ab, bc, n, out double score) && score < best_score) {
                    best_score = score;
                    best_e = bdry_eid;
                }
            }

            return (best_e != -1) ? best_e : fallback_e;
        }


        // Upstream subloop extraction for walks with bowties; returns null if bowties are interleaved
        // so Compute() falls back to compute_closed_walks_fallback().
        List<EdgeLoop> extract_subloops(List<int> loopV, List<int> loopE, List<int> bowties)
        {
            List<EdgeLoop> subs = new List<EdgeLoop>();

            List<int> dupes = new List<int>();
            foreach (int bv in bowties) {
                if (count_in_list(loopV, bv) > 1)
                    dupes.Add(bv);
            }

            if (dupes.Count == 0) {
                subs.Add(new EdgeLoop(Mesh) {
                    Vertices = loopV.ToArray(), Edges = loopE.ToArray(), BowtieVertices = bowties.ToArray()
                });
                return subs;
            }

            while (dupes.Count > 0) {
                int bi = 0, bv = 0;
                int start_i = -1, end_i = -1;
                int bv_shortest = -1;
                int shortest = int.MaxValue;
                for (; bi < dupes.Count; ++bi) {
                    bv = dupes[bi];
                    if (is_simple_bowtie_loop(loopV, dupes, bv, out start_i, out end_i)) {
                        int len = count_span(loopV, start_i, end_i);
                        if (len < shortest) {
                            bv_shortest = bv;
                            shortest = len;
                        }
                    }
                }
                if (bv_shortest == -1)
                    return null;
                if (bv != bv_shortest) {
                    bv = bv_shortest;
                    is_simple_bowtie_loop(loopV, dupes, bv, out start_i, out end_i);
                }

                Debug.Assert(loopV[start_i] == bv && loopV[end_i] == bv);

                EdgeLoop loop = new EdgeLoop(Mesh);
                loop.Vertices = extract_span(loopV, start_i, end_i, true);
                loop.Edges = EdgeLoop.VertexLoopToEdgeLoop(Mesh, loop.Vertices);
                loop.BowtieVertices = bowties.ToArray();
                subs.Add(loop);

                if (count_in_list(loopV, bv) < 2)
                    dupes.Remove(bv);
            }

            int nLeft = 0;
            for (int i = 0; i < loopV.Count; ++i) {
                if (loopV[i] != -1)
                    nLeft++;
            }
            if (nLeft > 0) {
                EdgeLoop loop = new EdgeLoop(Mesh);
                loop.Vertices = new int[nLeft];
                int vi = 0;
                for (int i = 0; i < loopV.Count; ++i) {
                    if (loopV[i] != -1)
                        loop.Vertices[vi++] = loopV[i];
                }
                loop.Edges = EdgeLoop.VertexLoopToEdgeLoop(Mesh, loop.Vertices);
                loop.BowtieVertices = bowties.ToArray();
                subs.Add(loop);
            }

            return subs;
        }

        bool is_simple_bowtie_loop(List<int> loopV, List<int> bowties, int bowtieV, out int start_i, out int end_i)
        {
            start_i = find_index(loopV, 0, bowtieV);
            end_i = find_index(loopV, start_i + 1, bowtieV);

            if (is_simple_path(loopV, bowties, bowtieV, start_i, end_i)) {
                return true;
            } else if (is_simple_path(loopV, bowties, bowtieV, end_i, start_i)) {
                int tmp = start_i; start_i = end_i; end_i = tmp;
                return true;
            } else
                return false;
        }

        bool is_simple_path(List<int> loopV, List<int> bowties, int bowtieV, int i1, int i2)
        {
            int N = loopV.Count;
            for (int i = i1; i != i2; i = (i + 1) % N) {
                int vi = loopV[i];
                if (vi == -1)
                    continue;
                if (vi != bowtieV && bowties.Contains(vi))
                    return false;
            }
            return true;
        }

        int[] extract_span(List<int> loop, int i0, int i1, bool bMarkInvalid)
        {
            int num = count_span(loop, i0, i1);
            int[] a = new int[num];
            int ai = 0;
            int N = loop.Count;
            for (int i = i0; i != i1; i = (i + 1) % N) {
                if (loop[i] != -1) {
                    a[ai++] = loop[i];
                    if (bMarkInvalid)
                        loop[i] = -1;
                }
            }
            return a;
        }

        int count_span(List<int> l, int i0, int i1)
        {
            int c = 0;
            int N = l.Count;
            for (int i = i0; i != i1; i = (i + 1) % N) {
                if (l[i] != -1)
                    c++;
            }
            return c;
        }

        int find_index(List<int> loop, int start, int item)
        {
            for (int i = start; i < loop.Count; ++i)
                if (loop[i] == item)
                    return i;
            return -1;
        }

        int count_in_list(List<int> loop, int item)
        {
            int c = 0;
            for (int i = 0; i < loop.Count; ++i)
                if (loop[i] == item)
                    c++;
            return c;
        }

    }

}
