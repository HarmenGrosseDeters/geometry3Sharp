using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace g3
{
    public class MeshIsoCurves
    {
        public DMesh3 Mesh;
        public Func<Vector3d, double> ValueF = null;

        /// <summary>
        /// Optional - provide value at vertex (which may be precomputed)
        /// </summary>
        public Func<int, double> VertexValueF = null;

        /// <summary>
        /// If true, then we internally precompute vertex values.
        /// ***THIS COMPUTATION IS MULTI-THREADED***
        /// </summary>
        public bool PrecomputeVertexValues = false;


        public enum RootfindingModes { SingleLerp, LerpSteps, Bisection }

        /// <summary>
        /// Which rootfinding method will be used to converge on surface along edges
        /// </summary>
        public RootfindingModes RootMode = RootfindingModes.SingleLerp;

        /// <summary>
        /// number of iterations of rootfinding method (ignored for SingleLerp)
        /// </summary>
        public int RootModeSteps = 5;


        public DGraph3 Graph = null;

        /// <summary>
        /// Outcome of the most recent Compute(). Compute() returns nothing and an empty Graph is ambiguous, so this
        /// tells a valid field without a crossing apart from a field with non-finite values.
        /// </summary>
        public enum ComputeStatus
        {
            /// <summary>Compute() has not finished yet (also while it runs, or if ValueF threw)</summary>
            NotComputed = 0,
            /// <summary>All field values were finite and the Graph has at least one edge</summary>
            Ok = 1,
            /// <summary>All field values were finite and the iso value does not cross any triangle: an empty Graph is correct</summary>
            NoCrossing = 2,
            /// <summary>
            /// A NaN or infinite field value occurred in a processed triangle. Such a triangle adds nothing to the Graph,
            /// except that Bisection still finds the jump between +infinity and -infinity. The Graph is not a statement
            /// about the whole field. Only the field values at the vertices are checked, not the ones that
            /// Bisection and LerpSteps sample between them.
            /// </summary>
            NonFiniteInput = 3
        }

        /// <summary>
        /// Status of the most recent Compute(); reset at the start of every call.
        /// </summary>
        public ComputeStatus Status { get; private set; } = ComputeStatus.NotComputed;

        public enum TriangleCase
        {
            EdgeEdge = 1,
            EdgeVertex = 2,
            OnEdge = 3
        }

        public bool WantGraphEdgeInfo = false;

        /// <summary>
        /// Information about edge of the computed Graph. 
        /// mesh_tri is triangle ID of crossed triangle
        /// mesh_edges depends on case. EdgeEdge is [edgeid,edgeid], EdgeVertex is [edgeid,vertexid], and OnEdge is [edgeid,-1]
        /// </summary>
        public struct GraphEdgeInfo
        {
            public TriangleCase caseType;
            public int mesh_tri;
            public Index2i mesh_edges;
            public Index2i order;
        }
        public DVector<GraphEdgeInfo> GraphEdges = null;

        // locations of edge crossings that we found during rootfinding. key is edge id.
        Dictionary<int, Vector3d> EdgeLocations = new Dictionary<int, Vector3d>();


        public MeshIsoCurves(DMesh3 mesh, Func<Vector3d, double> valueF)
        {
            Mesh = mesh;
            ValueF = valueF;
        }

        public void Compute()
        {
            compute_full(Mesh.TriangleIndices(), true);
        }
        public void Compute(IEnumerable<int> Triangles)
        {
            compute_full(Triangles);
        }


        /*
         * Internals
         */

        Dictionary<Vector3d, int> Vertices;

        protected void compute_full(IEnumerable<int> Triangles, bool bIsFullMeshHint = false)
        {
            Status = ComputeStatus.NotComputed;
            bool nonFinite = false;
            Graph = new DGraph3();
            if (WantGraphEdgeInfo)
                GraphEdges = new DVector<GraphEdgeInfo>();

            Vertices = new Dictionary<Vector3d, int>();
            EdgeLocations.Clear();      // crossings of a previous Compute() are stale


            // multithreaded precomputation of per-vertex values
            double[] vertex_values = null;
            if (PrecomputeVertexValues) {
                vertex_values = new double[Mesh.MaxVertexID];
                IEnumerable<int> verts = Mesh.VertexIndices();
                if (bIsFullMeshHint == false) {
                    MeshVertexSelection vertices = new MeshVertexSelection(Mesh);
                    vertices.SelectTriangleVertices(Triangles);
                    verts = vertices;
                }
                gParallel.ForEach(verts, (vid) => {
                    vertex_values[vid] = ValueF(Mesh.GetVertex(vid));
                });
                VertexValueF = (vid) => { return vertex_values[vid]; };
            }


            List<int> flatEdges = new List<int>();      // graph edges of flat triangles, oriented at the end
            HashSet<int> triangles = (WantGraphEdgeInfo && bIsFullMeshHint == false) ? new HashSet<int>() : null;

            foreach (int tid in Triangles) {
                if (triangles != null)
                    triangles.Add(tid);

                Vector3dTuple3 tv = new Vector3dTuple3();
                Mesh.GetTriVertices(tid, ref tv.V0, ref tv.V1, ref tv.V2);
                Index3i triVerts = Mesh.GetTriangle(tid);

                Vector3d f = (VertexValueF != null) ?
                    new Vector3d(VertexValueF(triVerts.a), VertexValueF(triVerts.b), VertexValueF(triVerts.c))
                    : new Vector3d(ValueF(tv.V0), ValueF(tv.V1), ValueF(tv.V2));

                // round f to 0 within epsilon?

                // No crossing is defined where a value is NaN (Min keeps a NaN). Between +infinity and -infinity in
                // one triangle nothing can be interpolated, but Bisection only needs the signs: it finds the jump.
                // Such triangles add nothing to the Graph, so a field that is NaN everywhere gives an empty Graph;
                // Status reports NonFiniteInput then.
                double fMin = Math.Min(f.x, Math.Min(f.y, f.z)), fMax = Math.Max(f.x, Math.Max(f.y, f.z));
                if (double.IsNaN(fMin) || double.IsInfinity(fMin) || double.IsInfinity(fMax))
                    nonFinite = true;
                if (double.IsNaN(fMin))
                    continue;
                if (RootMode != RootfindingModes.Bisection && double.IsNegativeInfinity(fMin) && double.IsPositiveInfinity(fMax))
                    continue;

                // (signs are compared, not multiplied: a product of two small values underflows to 0, of two large ones
                // overflows; R15)
                if (f.x < 0 && f.y < 0 && f.z < 0)
                    continue;
                if (f.x > 0 && f.y > 0 && f.z > 0)
                    continue;

                Index3i triEdges = Mesh.GetTriEdges(tid);

                if (f.x == 0 || f.y == 0 || f.z == 0) {
                    int z0 = (f.x == 0) ? 0 : ((f.y == 0) ? 1 : 2);
                    int i1 = (z0+1) % 3, i2 = (z0+2) % 3;
                    if (SameSign(f[i1], f[i2]))
                        continue;       // single-vertex-crossing case, skip here and let other edges catch it

                    if (f[i1] == 0 || f[i2] == 0) {
                        // on-edge case
                        int z1 = f[i1] == 0 ? i1 : i2;
                        if ( (z0+1)%3 != z1 ) {     
                            int tmp = z0; z0 = z1; z1 = tmp;        // catch reverse-orientation cases
                        }
                        int e0 = add_or_append_vertex(Mesh.GetVertex(triVerts[z0]));
                        int e1 = add_or_append_vertex(Mesh.GetVertex(triVerts[z1]));
                        int graph_eid = Graph.AppendEdge(e0, e1, (int)TriangleCase.OnEdge);
						if (graph_eid >= 0 && WantGraphEdgeInfo)
                        {
                            // the third vertex is on the left of (e0,e1): the smaller values go there, as for the other cases
                            double fLeft = f[(z1 + 1) % 3];
                            add_on_edge(graph_eid, tid, triEdges[z0], (fLeft <= 0) ? new Index2i(e0, e1) : new Index2i(e1, e0));
                            if (fLeft == 0)
                                flatEdges.Add(graph_eid);
                        }

                    } else {
                        // edge/vertex case
                        Util.gDevAssert(!SameSign(f[i1], f[i2]));

                        int vert_vid = add_or_append_vertex(Mesh.GetVertex(triVerts[z0]));

                        int i = i1, j = i2;
                        if (triVerts[j] < triVerts[i]) {
                            int tmp = i; i = j; j = tmp;
                        }
                        Vector3d cross = find_crossing(tv[i], tv[j], f[i], f[j]);
                        int cross_vid = add_or_append_vertex(cross);
                        add_edge_pos(triVerts[i], triVerts[j], cross);

                        if (vert_vid != cross_vid) {
                            int graph_eid = Graph.AppendEdge(vert_vid, cross_vid, (int)TriangleCase.EdgeVertex);
                            if (graph_eid >= 0 && WantGraphEdgeInfo)
                                add_edge_vert(graph_eid, tid, triEdges[(z0 + 1) % 3], triVerts[z0], f[i1] > 0 ? new Index2i(vert_vid, cross_vid) : new Index2i(cross_vid, vert_vid));
                        } // else degenerate edge
                    }

                } else {
                    Index3i cross_verts = Index3i.Min;
                    int less_than = 0;
                    for (int tei = 0; tei < 3; ++tei) {
                        int i = tei, j = (tei + 1) % 3;
                        if (f[i] < 0)
                            less_than++;
                        if (SameSign(f[i], f[j]))
                            continue;
                        if ( triVerts[j] < triVerts[i] ) {
                            int tmp = i; i = j; j = tmp;
                        }
                        Vector3d cross = find_crossing(tv[i], tv[j], f[i], f[j]);
                        cross_verts[tei] = add_or_append_vertex(cross);
                        add_edge_pos(triVerts[i], triVerts[j], cross);
                    }
                    int e0 = (cross_verts.a == int.MinValue) ? 1 : 0;
                    int e1 = (cross_verts.c == int.MinValue) ? 1 : 2;
                    if (e0 == 0 && e1 == 2) {       // preserve orientation order
                        e0 = 2; e1 = 0;
                    }

                    // preserving orientation does not mean we get a *consistent* orientation across faces.
                    // To do that, we need to assign "sides". Either we have 1 less-than-0 or 1 greater-than-0 vtx.
                    // Arbitrary decide that we want loops oriented like bdry loops would be if we discarded less-than side.
                    // In that case, when we are "cutting off" one vertex, orientation would end up flipped
                    if (less_than == 1) {
                        int tmp = e0; e0 = e1; e1 = tmp;
                    }

                    int ev0 = cross_verts[e0];
                    int ev1 = cross_verts[e1];
                    // [RMS] if function is garbage, we can end up w/ case where both crossings
                    //   happen at same vertex, even though values are not the same (eg if
                    //   some values are double.MaxValue). We will just fail in these cases.
                    if (ev0 != ev1) {
                        Util.gDevAssert(ev0 != int.MinValue && ev1 != int.MinValue);
                        int graph_eid = Graph.AppendEdge(ev0, ev1, (int)TriangleCase.EdgeEdge);
						if (graph_eid >= 0 && WantGraphEdgeInfo)
                            add_edge_edge(graph_eid, tid, new Index2i(triEdges[e0], triEdges[e1]), new Index2i(ev0,ev1));
                    }
                }
            }


            foreach (int graph_eid in flatEdges)
                OrientFlatEdge(graph_eid, triangles);

            Vertices = null;
            Status = nonFinite ? ComputeStatus.NonFiniteInput
                : (Graph.EdgeCount > 0 ? ComputeStatus.Ok : ComputeStatus.NoCrossing);
        }

        // An edge between a flat triangle (all values 0) and one that is not: that one decides which side is smaller. It has to be one of the
        // triangles of this Compute(), because the values at other vertices may not be known. order goes the way of triangle tid, on its right
        // is the other triangle.
        void OrientFlatEdge(int graph_eid, HashSet<int> triangles)
        {
            GraphEdgeInfo einfo = GraphEdges[graph_eid];
            int mesh_edge = einfo.mesh_edges.a;
            Index2i et = Mesh.GetEdgeT(mesh_edge);
            int other = (et.a == einfo.mesh_tri) ? et.b : et.a;
            if (other == DMesh3.InvalidID || (triangles != null && triangles.Contains(other) == false))
                return;
            Index2i ev = Mesh.GetEdgeV(mesh_edge);
            int vid = IndexUtil.find_tri_other_vtx(ev.a, ev.b, Mesh.GetTriangle(other));
            double f = (VertexValueF != null) ? VertexValueF(vid) : ValueF(Mesh.GetVertex(vid));
            if (f < 0) {
                einfo.order = new Index2i(einfo.order.b, einfo.order.a);
                GraphEdges[graph_eid] = einfo;
            }
        }

        // both values are non-zero and on the same side of 0 (no product: it can underflow or overflow)
        static bool SameSign(double a, double b)
        {
            return (a < 0 && b < 0) || (a > 0 && b > 0);
        }


        int add_or_append_vertex(Vector3d pos)
        {
            int vid;
            if (Vertices.TryGetValue(pos, out vid) == false) {
                vid = Graph.AppendVertex(pos);
                Vertices.Add(pos, vid);
            }
            return vid;
        }


        void add_edge_edge(int graph_eid, int mesh_tri, Index2i mesh_edges, Index2i order)
        {
            GraphEdgeInfo einfo = new GraphEdgeInfo() {
                caseType = TriangleCase.EdgeEdge,
                mesh_edges = mesh_edges,
                mesh_tri = mesh_tri,
                order = order
            };
            GraphEdges.insertAt(einfo, graph_eid);
        }

        void add_edge_vert(int graph_eid, int mesh_tri, int mesh_edge, int mesh_vert, Index2i order)
        {
            GraphEdgeInfo einfo = new GraphEdgeInfo() {
                caseType = TriangleCase.EdgeVertex,
                mesh_edges = new Index2i(mesh_edge, mesh_vert),
                mesh_tri = mesh_tri,
                order = order
            };
            GraphEdges.insertAt(einfo, graph_eid);
        }

        void add_on_edge(int graph_eid, int mesh_tri, int mesh_edge, Index2i order)
        {
            GraphEdgeInfo einfo = new GraphEdgeInfo() {
                caseType = TriangleCase.OnEdge,
                mesh_edges = new Index2i(mesh_edge, -1),
                mesh_tri = mesh_tri,
                order = order
            };
            GraphEdges.insertAt(einfo, graph_eid);
        }


        // [TODO] should convert this to a utility function
        Vector3d find_crossing(Vector3d a, Vector3d b, double fA, double fB)
        {
            if (fB < fA) {
                Vector3d tmp = a; a = b; b = tmp;
                double f = fA; fA = fB; fB = f;
            }

            if (RootMode == RootfindingModes.Bisection) {
                for ( int k = 0; k < RootModeSteps; ++k ) {
                    Vector3d c = Vector3d.Lerp(a, b, 0.5);
                    double f = ValueF(c);
                    if ( f < 0 ) {
                        fA = f;  a = c;
                    } else {
                        fB = f;  b = c;
                    }
                }
                return Vector3d.Lerp(a, b, 0.5);

            } else {
                // really should check this every iteration...
                // (no line through two equal values; this was an absolute 1e-8 on the field difference, which at a scale of 2^-24
                // took every edge of the mesh as flat: R15. Any difference above 0 has a crossing: lerp_crossing clamps it into [a, b])
                if ( fB - fA == 0 )
                    return a;

                double t = 0;
                if (RootMode == RootfindingModes.LerpSteps) {
                    for (int k = 0; k < RootModeSteps; ++k) {
                        t = lerp_crossing(fA, fB);
                        Vector3d c = (1 - t)*a + (t)*b;
                        double f = ValueF(c);
                        if (double.IsNaN(f))
                            break;      // no sign here: stay with the bracket so far
                        if (f < 0) {
                            fA = f; a = c;
                        } else {
                            fB = f; b = c;
                        }
                    }
                }

                t = lerp_crossing(fA, fB);
                return (1 - t) * a + (t) * b;
            }
        }

        // where the line through (0, fA) and (1, fB), fA <= fB, reaches 0. An infinite value has no line: the crossing
        // is at the other, finite end (for +infinity the formula gives that, for -infinity it gives NaN).
        static double lerp_crossing(double fA, double fB)
        {
            if (double.IsNegativeInfinity(fA))
                return 1;
            // fB - fA overflows for finite values of about 1e308 and opposite signs (then the quotient is 0 and the
            // crossing lands on an end): rescale the bracket by 2, which is exact and keeps the result under 2^k scaling
            if (double.IsInfinity(fB - fA) && !double.IsInfinity(fA) && !double.IsInfinity(fB)) {
                fA *= 0.5; fB *= 0.5;
            }
            return MathUtil.Clamp((0 - fA) / (fB - fA), 0, 1);
        }



        void add_edge_pos(int a, int b, Vector3d crossing_pos)
        {
            int eid = Mesh.FindEdge(a, b);
            if (eid == DMesh3.InvalidID)
                throw new Exception("MeshIsoCurves.add_edge_split: invalid edge?");
            if (EdgeLocations.ContainsKey(eid))
                return;
            EdgeLocations[eid] = crossing_pos;
        }


        /// <summary>
        /// Split the mesh edges at the iso-crossings, unless edge is
        /// shorter than min_len, or inserted point would be within min_len or vertex, or on it
        /// [TODO] do we want to return any info here??
        /// </summary>
        public void SplitAtIsoCrossings(double min_len = 0)
        {
            foreach ( var pair in EdgeLocations ) {
                int eid = pair.Key;
                Vector3d pos = pair.Value;
                if (!Mesh.IsEdge(eid))
                    continue;

                Index2i ev = Mesh.GetEdgeV(eid);
                Vector3d a = Mesh.GetVertex(ev.a);
                Vector3d b = Mesh.GetVertex(ev.b);
                if (a.Distance(b) < min_len)
                    continue;
                if (a.Distance(pos) < min_len || b.Distance(pos) < min_len)
                    continue;
                // (a crossing at an end of the edge, eg next to an infinite value: its vertex is already there, and a
                // split would add an edge of length 0)
                if (pos == a || pos == b)
                    continue;

                DMesh3.EdgeSplitInfo splitInfo;
                if (Mesh.SplitEdge(eid, out splitInfo, CutParameters.OnEdge(a, b, pos)) == MeshResult.Ok)
                    Mesh.SetVertex(splitInfo.vNew, pos);
            }

            // edge ids now refer to the split halves, so the crossings cannot be used again
            EdgeLocations.Clear();
        }




        /// <summary>
        /// DGraph3 edges are not oriented, which means they cannot inherit orientation from mesh.
        /// This function returns true if, for a given graph_eid, the vertex pair returned by
        /// Graph.GetEdgeV(graph_eid) should be reversed to be consistent with mesh orientation.
        /// The larger values are then on the right, seen from outside (the side the triangle normals point to). An edge of the mesh
        /// that lies on the level has no such direction, and an arbitrary one, if the values of the computed triangles do not differ
        /// across it: larger (or smaller) on both sides, like a ridge, or a flat triangle next to a flat one or to none.
        /// Mainly intended to be passed to DGraph3Util.ExtractCurves
        /// </summary>
        public bool ShouldReverseGraphEdge(int graph_eid)
        {
            if (GraphEdges == null)
                throw new Exception("MeshIsoCurves.OrientEdge: must track edge graph info to orient edge");

            Index2i graph_ev = Graph.GetEdgeV(graph_eid);
            GraphEdgeInfo einfo = GraphEdges[graph_eid];

            if (graph_ev.b == einfo.order.a && graph_ev.a == einfo.order.b) {
                return true;
            }
            Util.gDevAssert(graph_ev.a == einfo.order.a && graph_ev.b == einfo.order.b);
            return false;
        }


    }



}
