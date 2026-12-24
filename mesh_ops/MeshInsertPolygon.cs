using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Insert Polygon into Mesh. Assumption is that Mesh has 3D coordinates (u,v,0).
    /// This is basically a helper/wrapper around MeshInsertUVPolyCurve.
    /// Inserted edge set is avaliable as .InsertedPolygonEdges, and
    /// triangles inside polygon as .InteriorTriangles
    /// </summary>
    public class MeshInsertPolygon
    {
        public DMesh3 Mesh;
        public GeneralPolygon2d Polygon;


        public bool SimplifyInsertion = true;

        public MeshInsertUVPolyCurve OuterInsert;
        public List<MeshInsertUVPolyCurve> HoleInserts;
        public HashSet<int> InsertedPolygonEdges;
        public MeshFaceSelection InteriorTriangles;

        // Vertices closer than the insertion's merge distance (1e-6 of the ring's size) become one mesh vertex.
        static bool is_ring(Polygon2d polygon)
        {
            AxisAlignedBox2d bounds = polygon.VertexCount > 0 ? polygon.GetBounds() : AxisAlignedBox2d.Zero;
            double size = bounds.MaxDim > 0 && !double.IsInfinity(bounds.MaxDim) ? bounds.MaxDim : 1;
            double merge = 100 * MathUtil.ZeroTolerance * size;
            // a NaN is never "apart" from anything: such a ring is not one without area, the insertion refuses it
            for (int i = 0; i < polygon.VertexCount; ++i)
                if (polygon[i].IsFinite == false)
                    return true;
            var different = new List<Vector2d>(3);
            for (int i = 0; i < polygon.VertexCount && different.Count < 3; ++i) {
                Vector2d v = polygon[i];
                if (different.TrueForAll(w => v.Distance(w) > merge))
                    different.Add(v);
            }
            return different.Count >= 3;
        }

        public bool Insert()
        {
            // before the mesh is touched
            if (is_ring(Polygon.Outer) == false)
                throw new Exception("MeshInsertPolygon: the outer ring has fewer than three different vertices");

            OuterInsert = new MeshInsertUVPolyCurve(Mesh, Polygon.Outer);
            // (a repeated vertex reports NearDenegerateInputGeometry, and Apply() takes it)
            Util.gDevAssert(OuterInsert.Validate() != ValidationStatus.NearDegenerateMeshEdges);
            bool outerApplyOK = OuterInsert.Apply();
            if (outerApplyOK == false || OuterInsert.Loops.Count == 0)
                return false;
            if (SimplifyInsertion)
                OuterInsert.Simplify();

            HoleInserts = new List<MeshInsertUVPolyCurve>(Polygon.Holes.Count);
            for (int hi = 0; hi < Polygon.Holes.Count; ++hi) {
                MeshInsertUVPolyCurve insert = new MeshInsertUVPolyCurve(Mesh, Polygon.Holes[hi]);
                HoleInserts.Add(insert);
                // such a hole has no area: it is left out of the mesh, and its entry has no loops
                if (is_ring(Polygon.Holes[hi]) == false) {
                    insert.Loops = new List<EdgeLoop>();
                    insert.Spans = new List<EdgeSpan>();
                    continue;
                }
                Util.gDevAssert(insert.Validate() != ValidationStatus.NearDegenerateMeshEdges);
                insert.Apply();
                if (SimplifyInsertion)
                    insert.Simplify();
            }


            // find a triangle connected to loop that is inside the polygon
            //   [TODO] maybe we could be a bit more robust about this? at least
            //   check if triangle is too degenerate...
            int seed_tri = -1;
            EdgeLoop outer_loop = OuterInsert.Loops[0];
            for (int i = 0; i < outer_loop.EdgeCount; ++i) {
                if ( ! Mesh.IsEdge(outer_loop.Edges[i]) )
                    continue;

                Index2i et = Mesh.GetEdgeT(outer_loop.Edges[i]);
                Vector3d ca = Mesh.GetTriCentroid(et.a);
                bool in_a = Polygon.Outer.Contains(ca.xy);
                Vector3d cb = Mesh.GetTriCentroid(et.b);
                bool in_b = Polygon.Outer.Contains(cb.xy);
                if (in_a && in_b == false) {
                    seed_tri = et.a;
                    break;
                } else if (in_b && in_a == false) {
                    seed_tri = et.b;
                    break;
                }
            }
            if (seed_tri == -1)
                throw new Exception("MeshPolygonsInserter: could not find seed triangle!");

            // make list of all outer & hole edges
            InsertedPolygonEdges = new HashSet<int>(outer_loop.Edges);
            for (int hi = 0; hi < HoleInserts.Count; ++hi) {
                if (is_ring(Polygon.Holes[hi]) == false)
                    continue;
                foreach (int eid in HoleInserts[hi].Loops[0].Edges)
                    InsertedPolygonEdges.Add(eid);
            }

            // flood-fill inside loop from seed triangle
            InteriorTriangles = new MeshFaceSelection(Mesh);
            InteriorTriangles.FloodFill(seed_tri, null, (eid) => { return InsertedPolygonEdges.Contains(eid) == false; });

            return true;
        }


        // The rules for repeated and merged vertices let insertions finish that stopped with an error before them, and
        // some of those come out wrong. TriangulatedPolygonGenerator checks the result of such an insertion.
        internal bool UsedRepeatRule
        {
            get {
                if (OuterInsert.UsedRepeatRule)
                    return true;
                for (int hi = 0; hi < HoleInserts.Count; ++hi) {
                    if (HoleInserts[hi].UsedRepeatRule || is_ring(Polygon.Holes[hi]) == false)
                        return true;
                }
                return false;
            }
        }


        // Area of InteriorTriangles against that of the exact triangulation of the same rings (which also reads a hole in
        // a hole, a hole listed twice or one outside the outer ring right), within 1e-4 of the outer ring's area.
        // Only for a Mesh that covers the whole Polygon and lies in the plane z = 0.
        internal bool CoversPolygonArea()
        {
            var input = new ConstrainedMesh2Input();
            add_ring(input, Polygon.Outer, false);
            for (int hi = 0; hi < Polygon.Holes.Count; ++hi) {
                if (is_ring(Polygon.Holes[hi]))
                    add_ring(input, Polygon.Holes[hi], true);
            }
            ConstrainedTriangulation2Result exact = new ConstrainedDelaunayMesh2().Compute(input);
            if (exact.Status == Triangulation2Status.Failed)
                return false;

            double expected = 0;
            if (exact.Mesh != null) {
                foreach (Index3i t in exact.Mesh.Triangles) {
                    Vector2d a = exact.Mesh.Vertices[t.a];
                    expected += 0.5 * (exact.Mesh.Vertices[t.b] - a).Cross(exact.Mesh.Vertices[t.c] - a);
                }
            }
            double area = 0;
            foreach (int tid in InteriorTriangles)
                area += Mesh.GetTriArea(tid);
            // written so that a NaN does not pass
            return Math.Abs(area - expected) <= 1e-4 * unsigned_area(Polygon.Outer);
        }

        static void add_ring(ConstrainedMesh2Input input, Polygon2d ring, bool hole)
        {
            var indices = new int[ring.VertexCount];
            for (int i = 0; i < indices.Length; ++i) {
                indices[i] = input.Points.Count;
                input.Points.Add(ring[i]);
            }
            input.Rings.Add(new Mesh2Ring(indices, hole));
        }

        // (relative to the first vertex: Polygon2d.SignedArea loses the digits of a small ring far from the origin)
        static double unsigned_area(Polygon2d ring)
        {
            double doubled = 0;
            for (int i = 1; i + 1 < ring.VertexCount; ++i)
                doubled += (ring[i] - ring[0]).Cross(ring[i + 1] - ring[0]);
            return 0.5 * Math.Abs(doubled);
        }

    }
}
