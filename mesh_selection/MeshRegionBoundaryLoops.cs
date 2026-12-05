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

            // make flag set for included triangles (ignore invalid/deleted ids)
            triangles = new IndexFlagSet(mesh.MaxTriangleID, RegionTris.Length);
            for (int i = 0; i < RegionTris.Length; ++i) {
                int tid = RegionTris[i];
                if (mesh.IsTriangle(tid))
                    triangles[tid] = true;
            }

            // make flag set for region boundary edges
            edges = new IndexFlagSet(mesh.MaxEdgeID, RegionTris.Length);
            for (int i = 0; i < RegionTris.Length; ++i) {
                int tid = RegionTris[i];
                if (!mesh.IsTriangle(tid))
                    continue;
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
        /// Find the set of simple EdgeLoops bounding 'in' triangles. Every vertex has even region
        /// boundary valence on a valid DMesh3, so walks always close and decompose into simple loops
        /// even with bowties or inconsistently oriented triangles. Always returns true unless the
        /// underlying mesh connectivity is broken (throws MeshBoundaryLoopsException).
        /// </summary>
        public bool Compute()
        {
            SawInconsistentOrientation = false;
            Loops = new List<EdgeLoop>();

            if (edges.Count == 0)
                return true;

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

                split_into_simple_loops(walkV, walkE);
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
            int eNext = find_topological_left_turn_edge(curE, curV, used_edge);
            if (eNext != -1)
                return eNext;
            eNext = find_left_turn_edge(curE, curV, unused_edges, count, used_edge);
            if (eNext != -1)
                return eNext;
            return unused_edges[0];
        }


        // For an internal region boundary edge arriving at bowtie_v, walk purely topologically across
        // the outside-region triangle fan around bowtie_v to the adjacent outgoing region boundary edge.
        int find_topological_left_turn_edge(int incoming_e, int bowtie_v, IndexFlagSet used_edges)
        {
            int tid_in = DMesh3.InvalidID, tid_out = DMesh3.InvalidID;
            if (!edge_is_boundary(incoming_e, ref tid_in, ref tid_out) || tid_out == DMesh3.InvalidID)
                return -1;
            if (get_oriented_edgev(incoming_e, tid_in, tid_out).b != bowtie_v)
                return -1;

            int maxSteps = Mesh.GetVtxEdgeCount(bowtie_v);
            int prevE = incoming_e;
            int curT = tid_out;
            for (int step = 0; step < maxSteps; ++step) {
                Index3i te = Mesh.GetTriEdges(curT);
                int nextE = DMesh3.InvalidID;
                for (int k = 0; k < 3; ++k) {
                    int ek = te[k];
                    if (ek != prevE && Mesh.edge_has_v(ek, bowtie_v)) {
                        nextE = ek;
                        break;
                    }
                }
                if (nextE == DMesh3.InvalidID || nextE == incoming_e)
                    return -1;
                if (edge_is_boundary(nextE)) {
                    if (!used_edges[nextE] && get_oriented_edgev(nextE).a == bowtie_v)
                        return nextE;
                    return -1;
                }
                Index2i et = Mesh.GetEdgeT(nextE);
                int nextT = (et.a == curT) ? et.b : et.a;
                if (nextT == DMesh3.InvalidID || triangles[nextT])
                    return -1;
                prevE = nextE;
                curT = nextT;
            }
            return -1;
        }


        // walk is v0 -e0-> v1 -e1-> ... -> v0. Cut out a loop whenever a vertex repeats.
        void split_into_simple_loops(List<int> walkV, List<int> walkE)
        {
            int N = walkE.Count;
            List<int> stackV = new List<int>(), stackE = new List<int>();
            Dictionary<int, int> stackPos = new Dictionary<int, int>();
            for (int i = 0; i <= N; ++i) {
                int v = (i < N) ? walkV[i] : walkV[0];
                if (stackPos.TryGetValue(v, out int k)) {
                    add_loop(stackV.GetRange(k, stackV.Count - k), stackE.GetRange(k, stackE.Count - k));
                    for (int j = k; j < stackV.Count; ++j)
                        stackPos.Remove(stackV[j]);
                    stackV.RemoveRange(k, stackV.Count - k);
                    stackE.RemoveRange(k, stackE.Count - k);
                }
                if (i < N) {
                    stackPos[v] = stackV.Count;
                    stackV.Add(v);
                    stackE.Add(walkE[i]);
                }
            }
        }


        // loop edge j connects vertices j and j+1. Orient along the majority of its region boundary edges.
        void add_loop(List<int> vertices, List<int> edges_in_loop)
        {
            int N = vertices.Count;
            int nForward = 0;
            for (int j = 0; j < N; ++j) {
                if (get_oriented_edgev(edges_in_loop[j]).a == vertices[j])
                    nForward++;
            }
            if (nForward != 0 && nForward != N)
                SawInconsistentOrientation = true;
            if (2 * nForward < N) {
                vertices.Reverse();
                if (N > 1)
                    edges_in_loop.Reverse(0, N - 1);
            }
            EdgeLoop loop = new EdgeLoop(Mesh);
            loop.Vertices = vertices.ToArray();
            loop.Edges = edges_in_loop.ToArray();
            Loops.Add(loop);
        }


        Vector3d get_vtx_normal(int vid, int incoming_e)
        {
            Vector3d sum = Vector3d.Zero;
            int count = 0;
            foreach (int ti in Mesh.VtxTrianglesItr(vid)) {
                if (!triangles[ti])
                    continue;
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

    }

}
