// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using g3;

namespace gs
{
    /// <summary>
    /// Extract topological information about the mesh based on identifying
    /// semantic edges/vertices/etc
    /// 
    /// WIP
    /// 
    /// </summary>
    public class MeshTopology
    {
        public DMesh3 Mesh;

        double crease_angle = 30.0f;
        public double CreaseAngle {
            get { return crease_angle; }
            set { crease_angle = value; invalidate_topology(); }
        }

        // The quad pipeline (CrossField, PositionField, QuadRemesher; #1713) sets this: the crease threshold cos(CreaseAngle) is then the correctly
        // rounded CoreMath one, so a dihedral within an ulp of the angle gets the same label on every platform. The public path keeps Math.Cos
        // (the behaviour of 1.0.324).
        internal bool CorrectlyRoundedThreshold;

        public MeshTopology(DMesh3 mesh)
        {
            Mesh = mesh;
        }


        public HashSet<int> BoundaryEdges;
        public HashSet<int> CreaseEdges;
        public HashSet<int> AllEdges;

        public HashSet<int> AllVertices;
        public HashSet<int> JunctionVertices;

        public EdgeLoop[] Loops;
        public EdgeSpan[] Spans;

        int topo_timestamp = -1;
        DMesh3 topo_mesh = null;        // the mesh of the last computation
        bool computed = false;
        /// <summary>
        /// keep the elements when the mesh is edited: those computed (a new Mesh or CreaseAngle still computes them again), or those that the
        /// caller filled in before the first computation
        /// </summary>
        public bool IgnoreTimestamp = false;


        /// <summary>
        /// Compute the topology elements
        /// </summary>
        public void Compute()
        {
            validate_topology();
        }


        /// <summary>
        /// add topological edges/vertices as constraints for remeshing 
        /// </summary>
        public void AddRemeshConstraints(MeshConstraints constraints)
        {
            validate_topology();

            int set_index = 10;

            foreach (EdgeSpan span in Spans) {
                DCurveProjectionTarget target = new DCurveProjectionTarget(span.ToCurve(), true);
                MeshConstraintUtil.ConstrainVtxSpanTo(constraints, Mesh, span.Vertices, target, set_index++);
            }

            foreach (EdgeLoop loop in Loops) {
                DCurveProjectionTarget target = new DCurveProjectionTarget(loop.ToCurve(), true);
                MeshConstraintUtil.ConstrainVtxLoopTo(constraints, Mesh, loop.Vertices, target, set_index++);
            }

            VertexConstraint corners = VertexConstraint.Pinned;
            corners.FixedSetID = -1;
            foreach (int vid in JunctionVertices) {
                if (constraints.HasVertexConstraint(vid)) {
                    VertexConstraint v = constraints.GetVertexConstraint(vid);
                    v.Target = null;
                    v.Fixed = true;
                    v.FixedSetID = -1;
                    constraints.SetOrUpdateVertexConstraint(vid, v);
                } else {
                    constraints.SetOrUpdateVertexConstraint(vid, corners);
                }
            }
        }



        void invalidate_topology()
        {
            topo_mesh = null;
        }


        void validate_topology()
        {
            if (IgnoreTimestamp && computed == false && AllEdges != null)
                return;
            if ( topo_mesh != Mesh || (IgnoreTimestamp == false && Mesh.ShapeTimestamp != topo_timestamp) ) {
                find_crease_edges(CreaseAngle);
                extract_topology();
                topo_timestamp = Mesh.ShapeTimestamp;
                topo_mesh = Mesh;
                computed = true;
            }
        }



        static double Pow2(int exp)
        {
            long bits = (long)(exp + 1023) << 52;
            return BitConverter.Int64BitsToDouble(bits);
        }

        static bool try_unit(Vector3d v, out Vector3d unit)
        {
            unit = Vector3d.Zero;
            if (!v.IsFinite)
                return false;
            double m = v.MaxAbs;
            if (m == 0 || !MathUtil.IsFinite(m))
                return false;
            if (m > 1e300) {
                v *= 0.25;
                m = v.MaxAbs;
            } else if (m < 1e-290) {
                v *= Pow2(1000);
                m = v.MaxAbs;
            }
            int e = (int)((BitConverter.DoubleToInt64Bits(m) >> 52) & 0x7FFL) - 1023;
            Vector3d vs = v * Pow2(-e);
            double len = vs.Length;
            if (!(len > 0) || !MathUtil.IsFinite(len))
                return false;
            unit = vs / len;
            return true;
        }

        // Returns false only if any vertex of the triangle is non-finite.
        // Uses Mesh.GetTriNormal directly on ordinary triangles (bit-identical to upstream) and falls back
        // to power-of-two edge scaling only when GetTriNormal returns non-finite or zero (extreme scales
        // or degenerate slivers; genuinely collinear slivers still yield Vector3d.Zero).
        bool try_tri_normal(int tid, out Vector3d normal)
        {
            normal = Vector3d.Zero;
            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
            Mesh.GetTriVertices(tid, ref v0, ref v1, ref v2);
            if (!v0.IsFinite || !v1.IsFinite || !v2.IsFinite)
                return false;

            Vector3d n = Mesh.GetTriNormal(tid);
            if (n.IsFinite && n != Vector3d.Zero) {
                normal = n;
                return true;
            }

            Vector3d e01, e12, e20;
            bool extremeCoords = v0.MaxAbs > 1e300 || v1.MaxAbs > 1e300 || v2.MaxAbs > 1e300;
            if (extremeCoords) {
                Vector3d s0 = v0 * 0.25, s1 = v1 * 0.25, s2 = v2 * 0.25;
                e01 = s1 - s0;
                e12 = s2 - s1;
                e20 = s0 - s2;
            } else {
                e01 = v1 - v0;
                e12 = v2 - v1;
                e20 = v0 - v2;
                // GetTriNormal normalizes e01 and e12 with MathUtil.Epsilon; if both are well inside
                // the safe normalization range (or coincident), Zero means a genuinely collinear/degenerate
                // triangle and must stay Zero rather than normalizing ~1e-17 rounding noise.
                if (n.IsFinite) {
                    double m01 = e01.MaxAbs, m12 = e12.MaxAbs;
                    if (m01 == 0 || m12 == 0 || (m01 >= 1e-14 && m01 <= 1e150 && m12 >= 1e-14 && m12 <= 1e150))
                        return true;
                }
            }

            // Normalize all three edges by their common power-of-two scale to compare lengths without overflow/underflow.
            double m = Math.Max(e01.MaxAbs, Math.Max(e12.MaxAbs, e20.MaxAbs));
            if (m == 0 || !MathUtil.IsFinite(m))
                return true;
            if (m > 1e300) {
                e01 *= 0.25; e12 *= 0.25; e20 *= 0.25;
                m = Math.Max(e01.MaxAbs, Math.Max(e12.MaxAbs, e20.MaxAbs));
            } else if (m < 1e-290) {
                double lift = Pow2(1000);
                e01 *= lift; e12 *= lift; e20 *= lift;
                m = Math.Max(e01.MaxAbs, Math.Max(e12.MaxAbs, e20.MaxAbs));
            }
            int e = (int)((BitConverter.DoubleToInt64Bits(m) >> 52) & 0x7FFL) - 1023;
            double inv = Pow2(-e);
            double l01 = (e01 * inv).LengthSquared;
            double l12 = (e12 * inv).LengthSquared;
            double l20 = (e20 * inv).LengthSquared;

            // Cross the two edges meeting at the vertex opposite the longest edge (largest included angle,
            // cyclic-order-independent) so valid needles keep full precision regardless of vertex permutation.
            Vector3d a, b;
            if (l01 >= l12 && l01 >= l20) {
                a = e12; b = e20;
            } else if (l12 >= l01 && l12 >= l20) {
                a = e20; b = e01;
            } else {
                a = e01; b = e12;
            }

            if (!try_unit(a, out Vector3d ua) || !try_unit(b, out Vector3d ub))
                return true;

            Vector3d cross = ua.Cross(ub);
            if (cross.Length <= MathUtil.Epsilon || !try_unit(cross, out normal))
                normal = Vector3d.Zero;
            return true;
        }

        void find_crease_edges(double angle_tol)
        {
            CreaseEdges = new HashSet<int>();
            BoundaryEdges = new HashSet<int>();

            angle_tol = Math.Min(angle_tol, 180);     // no fold is sharper; the cosine rises again beyond
            double dot_tol = CorrectlyRoundedThreshold ? g3.CoreMathPort.CoreMath.Cos(angle_tol * MathUtil.Deg2Rad) : Math.Cos(angle_tol * MathUtil.Deg2Rad);

            foreach ( int eid in Mesh.EdgeIndices() ) {
                Index2i et = Mesh.GetEdgeT(eid);
                if ( et.b == DMesh3.InvalidID ) {
                    BoundaryEdges.Add(eid);
                    continue;
                }

                if (!try_tri_normal(et.a, out Vector3d n0) || !try_tri_normal(et.b, out Vector3d n1))
                    continue;

                // If the two triangles are inconsistently oriented, their normals point in opposite
                // directions on a flat surface, so turn one of them. The sign of the dot counts, so that
                // edges folded back onto themselves (dot ~ -1) are creases too.
                double dot = n0.Dot(n1);
                if (consistent_orientation(eid, et) == false)
                    dot = -dot;
                if ( dot < dot_tol ) {
                    CreaseEdges.Add(eid);
                }
            }

            AllEdges = new HashSet<int>(CreaseEdges);
            foreach ( int eid in BoundaryEdges ) 
                AllEdges.Add(eid);

            AllVertices = new HashSet<int>();
            IndexUtil.EdgesToVertices(Mesh, AllEdges, AllVertices);
        }





        bool consistent_orientation(int eid, Index2i et)
        {
            Index2i ev = Mesh.GetEdgeV(eid);
            Index3i t0 = Mesh.GetTriangle(et.a), t1 = Mesh.GetTriangle(et.b);
            bool dir0 = IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref t0) != DMesh3.InvalidID;
            bool dir1 = IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref t1) != DMesh3.InvalidID;
            return dir0 != dir1;
        }


        void extract_topology()
        {
            DGraph3 graph = new DGraph3();

            // add vertices to graph, and store mappings
            int[] mapV = new int[Mesh.MaxVertexID];
            int[] mapVFrom = new int[AllVertices.Count];
            foreach (int vid in AllVertices) {
                int new_vid = graph.AppendVertex(Mesh.GetVertex(vid));
                mapV[vid] = new_vid;
                mapVFrom[new_vid] = vid;
            }

            // add edges to graph. graph-to-mesh eid mapping is stored via graph edge-group-id
            int[] mapE = new int[Mesh.MaxEdgeID];
            foreach (int eid in AllEdges) {
                Index2i ev = Mesh.GetEdgeV(eid);
                int new_a = mapV[ev.a];
                int new_b = mapV[ev.b];
                int new_eid = graph.AppendEdge(new_a, new_b, eid);
                mapE[eid] = new_eid;
            }

            // extract the graph topology
            DGraph3Util.Curves curves = DGraph3Util.ExtractCurves(graph, true);

            // reconstruct mesh spans / curves / junctions from graph topology

            int NP = curves.PathEdges.Count;
            Spans = new EdgeSpan[NP];
            for (int pi = 0; pi < NP; ++pi) {
                List<int> pathE = curves.PathEdges[pi];
                for (int k = 0; k < pathE.Count; ++k) {
                    pathE[k] = graph.GetEdgeGroup(pathE[k]);
                }
                Spans[pi] =  EdgeSpan.FromEdges(Mesh, pathE);
            }

            int NL = curves.LoopEdges.Count;
            Loops = new EdgeLoop[NL];
            for (int li = 0; li < NL; ++li) {
                List<int> loopE = curves.LoopEdges[li];
                for (int k = 0; k < loopE.Count; ++k) {
                    loopE[k] = graph.GetEdgeGroup(loopE[k]);
                }
                Loops[li] = EdgeLoop.FromEdges(Mesh, loopE);
            }

            JunctionVertices = new HashSet<int>();
            foreach (int gvid in curves.JunctionV)
                JunctionVertices.Add(mapVFrom[gvid]);
        }





        public DMesh3 MakeElementsMesh(Polygon2d spanProfile, Polygon2d loopProfile)
        {
            DMesh3 result = new DMesh3();
            validate_topology();

            foreach (EdgeSpan span in Spans) {
                DCurve3 curve = span.ToCurve(Mesh);
                TubeGenerator tubegen = new TubeGenerator(curve, spanProfile);
                MeshEditor.Append(result, tubegen.Generate().MakeDMesh());
            }

            foreach (EdgeLoop loop in Loops) {
                DCurve3 curve = loop.ToCurve(Mesh);
                TubeGenerator tubegen = new TubeGenerator(curve, loopProfile);
                MeshEditor.Append(result, tubegen.Generate().MakeDMesh());
            }

            return result;
        }





    }
}
