using System;
using System.Collections.Generic;

namespace g3
{
	public partial class Reducer
	{
        // A second reduction of the same mesh from the collapses of the first (#2429). A pass that ends with a few triangles through each other was repeated as a whole, on contours of a
        // million triangles for a few dozen of them. Here the recorded collapses are applied in their order, without a queue, except those at the vertices ReplayWithout; DoReduce then
        // goes on at the vertices where one was left out. The quadrics are added up as in the first pass, so every error is still that against the planes of the whole mesh.

        /// <summary> the CollapseLog and CollapsePositions of an earlier pass over the same mesh with the same settings, to apply before the queue is built (null: none) </summary>
        internal List<Index2i> ReplayLog = null;
        internal List<Vector3d> ReplayPositions = null;
        /// <summary> no recorded collapse that keeps or removes one of these vertices is applied </summary>
        internal bool[] ReplayWithout = null;
        /// <summary> how many recorded collapses the last pass applied </summary>
        internal int ReplayedCollapses;

        // the vertices at which the replay left something to do; the queue starts with their edges only: the first pass was done with all others, and they stay as it left them
        bool[] replayRest;
        bool is_queued(int eid)
        {
            if (mesh.IsEdge(eid) == false)
                return false;
            if (replayRest == null && seamVertices == 0)
                return true;
            Index2i ev = mesh.GetEdgeV(eid);
            if (replayRest == null)
                return ev.a >= seamVertices || ev.b >= seamVertices;    // (a patch: no collapse between two vertices of its border)
            return replayRest[ev.a] || replayRest[ev.b];
        }

        void start_collapse_log()
        {
            replayRest = null;
            collapseLog = RecordCollapseLog ? new List<Index2i>() : null;
            collapsePositions = RecordCollapseLog ? new List<Vector3d>() : null;
            ReplayedCollapses = 0;
        }

        // (states that a collapse changes and replay_log doesn't: then the whole mesh is reduced, as without a log)
        bool can_replay()
        {
            return ReplayPositions != null && ReplayPositions.Count == ReplayLog.Count && ReplayWithout != null && pairTwin == null && constraints == null
                && !(MaxDeviation > 0) && !(SampleDeviation > 0) && KeepClearOf == null && PreventPartJumps == false;
        }

        // Precompute, the reference normals and the quadrics of the whole mesh, then the recorded collapses
        void replay_log()
        {
            Precompute();
            ensure_reference_normals();
            if (Cancelled())
                return;
            InitializeVertexQuadrics();

            // the vertices whose surroundings are not those of the first pass: there a recorded collapse goes through all checks again
            bool[] other = replayRest = new bool[mesh.MaxVertexID];
            Array.Copy(ReplayWithout, other, Math.Min(other.Length, ReplayWithout.Length));
            bool prevent = PreventSelfIntersections;
            PreventSelfIntersections = false;       // (its grid is built after the replay; the end result is checked)
            localSiVerts = null; localDevVerts = null;
            bowtieState = new sbyte[mesh.MaxVertexID];
            bowtieStamp = mesh.ShapeTimestamp;
            try {
                for (int i = 0; i < ReplayLog.Count; ++i) {
                    if ((i & 4095) == 0 && Cancelled())
                        return;
                    int keep = ReplayLog[i].a, remove = ReplayLog[i].b;
                    bool applied = false;
                    int eid = (is_marked(ReplayWithout, keep, remove, -1, -1) || mesh.IsVertex(keep) == false || mesh.IsVertex(remove) == false) ? DMesh3.InvalidID : mesh.FindEdge(keep, remove);
                    if (eid != DMesh3.InvalidID) {
                        if (near(other, keep) || near(other, remove)) {
                            // (not the error: where collapses were left out, the vertices have fewer planes than in the first pass, never more)
                            QuadricError q = edge_quadric(keep, remove);
                            int kept;
                            if (CollapseEdge(eid, ReplayPositions[i], out kept) == ProcessResult.Ok_Collapsed) {
                                vertQuadrics[kept] = q;
                                applied = kept == keep;
                                ++ReplayedCollapses;
                                if (applied == false)
                                    other[kept] = true;
                            }
                        } else {
                            DMesh3.EdgeCollapseInfo info;
                            if (mesh.CollapseEdge(keep, remove, out info) == MeshResult.Ok) {
                                mesh.SetVertex(keep, ReplayPositions[i]);
                                vertQuadrics[keep] = new QuadricError(ref vertQuadrics[keep], ref vertQuadrics[remove]);
                                if (refNormals != null) {
                                    refNormals[keep] += refNormals[remove];
                                    refLengths[keep] += refLengths[remove];
                                }
                                forget_bowtie_states(keep, remove);
                                if (collapseLog != null) {
                                    collapseLog.Add(ReplayLog[i]);
                                    collapsePositions.Add(ReplayPositions[i]);
                                }
                                applied = true;
                                ++ReplayedCollapses;
                            }
                        }
                    }
                    if (applied == false)
                        other[keep] = other[remove] = true;
                }
            } finally {
                PreventSelfIntersections = prevent;
                bowtieState = null;
            }
        }

        bool near(bool[] mask, int v)
        {
            if (mask[v])
                return true;
            foreach (int nb in mesh.VtxVerticesFast(v))
                if (mask[nb])
                    return true;
            return false;
        }
	}
}
