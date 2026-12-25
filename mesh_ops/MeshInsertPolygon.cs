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
    /// <remarks>
    /// Insert() returns false where the result would be wrong: a triangle that a ring still crosses, or a triangle on the
    /// wrong side (inside means inside the outer ring and in no hole). Both are judged within 1e-5 of the polygon's size.
    /// The mesh is changed then too. Parts of the polygon where the mesh has no triangles are not judged. The selection
    /// is filled from one triangle, so a polygon that its holes cut into separate pieces returns false.
    /// </remarks>
    public class MeshInsertPolygon
    {
        public DMesh3 Mesh;
        public GeneralPolygon2d Polygon;


        public bool SimplifyInsertion = true;

        public MeshInsertUVPolyCurve OuterInsert;
        public List<MeshInsertUVPolyCurve> HoleInserts;
        public HashSet<int> InsertedPolygonEdges;
        public MeshFaceSelection InteriorTriangles;

        public bool Insert()
        {
            OuterInsert = new MeshInsertUVPolyCurve(Mesh, Polygon.Outer);
            Util.gDevAssert(OuterInsert.Validate() == ValidationStatus.Ok);
            bool outerApplyOK = OuterInsert.Apply();
            if (outerApplyOK == false || OuterInsert.Loops.Count == 0)
                return false;
            if (SimplifyInsertion)
                OuterInsert.Simplify();

            double tolerance = 1e-5 * Polygon.Bounds.MaxDim;
            HoleInserts = new List<MeshInsertUVPolyCurve>(Polygon.Holes.Count);
            for (int hi = 0; hi < Polygon.Holes.Count; ++hi) {
                MeshInsertUVPolyCurve insert = new MeshInsertUVPolyCurve(Mesh, Polygon.Holes[hi]);
                Util.gDevAssert(insert.Validate() == ValidationStatus.Ok);
                insert.Apply();
                if (SimplifyInsertion) {
                    insert.KeepVertices = ring_vertices(tolerance);
                    insert.Simplify();
                }
                HoleInserts.Add(insert);
            }


            // a later ring can split edges of an earlier one (where rings touch or share a side): take up the new pieces
            OuterInsert.Loops[0] = follow_splits(OuterInsert.Loops[0], tolerance);
            foreach (MeshInsertUVPolyCurve hole in HoleInserts) {
                if (hole.Loops.Count > 0)
                    hole.Loops[0] = follow_splits(hole.Loops[0], tolerance);
            }

            // find a triangle connected to loop that is inside the polygon
            //   [TODO] maybe we could be a bit more robust about this? at least
            //   check if triangle is too degenerate...
            // Where a hole shares a piece of the outline, the triangle inside that piece is in the hole. One in the
            // polygon is taken first; without any, one in the outline, and the check below then returns false.
            int seed_tri = -1, hole_tri = -1;
            EdgeLoop outer_loop = OuterInsert.Loops[0];
            for (int i = 0; i < outer_loop.EdgeCount; ++i) {
                if ( ! Mesh.IsEdge(outer_loop.Edges[i]) )
                    continue;

                Index2i et = Mesh.GetEdgeT(outer_loop.Edges[i]);
                Vector3d ca = Mesh.GetTriCentroid(et.a);
                bool in_a = Polygon.Outer.Contains(ca.xy);
                Vector3d cb = Mesh.GetTriCentroid(et.b);
                bool in_b = Polygon.Outer.Contains(cb.xy);
                if (in_a == in_b)
                    continue;
                int tid = in_a ? et.a : et.b;
                if (Polygon.Contains((in_a ? ca : cb).xy)) {
                    seed_tri = tid;
                    break;
                }
                hole_tri = tid;
            }
            if (seed_tri == -1)
                seed_tri = hole_tri;
            if (seed_tri == -1)
                throw new Exception("MeshPolygonsInserter: could not find seed triangle!");

            // make list of all outer & hole edges
            InsertedPolygonEdges = new HashSet<int>(outer_loop.Edges);
            foreach (var insertion in HoleInserts) {
                // (a hole of no area leaves no loop; the check below judges what it covers)
                if (insertion.Loops.Count == 0)
                    continue;
                foreach (int eid in insertion.Loops[0].Edges)
                    InsertedPolygonEdges.Add(eid);
            }

            // flood-fill inside loop from seed triangle
            InteriorTriangles = new MeshFaceSelection(Mesh);
            InteriorTriangles.FloodFill(seed_tri, null, (eid) => { return InsertedPolygonEdges.Contains(eid) == false; });

            return new RingCheck(Polygon, tolerance).Holds(Mesh, InteriorTriangles);
        }


        // the vertices on the rings inserted so far, also where a later ring split their edges
        HashSet<int> ring_vertices(double tolerance)
        {
            var vertices = new HashSet<int>(follow_splits(OuterInsert.Loops[0], tolerance).Vertices);
            foreach (MeshInsertUVPolyCurve hole in HoleInserts) {
                if (hole.Loops.Count > 0)
                    vertices.UnionWith(follow_splits(hole.Loops[0], tolerance).Vertices);
            }
            return vertices;
        }


        // The loop with each step that is no longer an edge replaced by the pieces over vertices on the segment between its
        // ends. Where all steps are edges, or there is no such chain, the loop stays as it is.
        EdgeLoop follow_splits(EdgeLoop loop, double tolerance)
        {
            var vertices = new List<int>(loop.VertexCount);
            bool changed = false;
            var chain = new List<int>();
            for (int i = 0; i < loop.VertexCount; ++i) {
                int u = loop.Vertices[i], v = loop.Vertices[(i + 1) % loop.VertexCount];
                if (Mesh.IsVertex(u) && Mesh.IsVertex(v) && Mesh.FindEdge(u, v) == DMesh3.InvalidID
                        && find_chain(u, v, tolerance, chain)) {
                    vertices.AddRange(chain);
                    changed = true;
                } else
                    vertices.Add(u);
            }
            if (changed == false)
                return loop;
            var edges = new int[vertices.Count];
            for (int i = 0; i < edges.Length; ++i) {
                edges[i] = Mesh.FindEdge(vertices[i], vertices[(i + 1) % vertices.Count]);
                if (edges[i] == DMesh3.InvalidID)
                    return loop;
            }
            return new EdgeLoop(Mesh, vertices.ToArray(), edges, false);
        }


        // the vertices from u to before v, along mesh edges over vertices on the segment u-v
        bool find_chain(int u, int v, double tolerance, List<int> chain)
        {
            chain.Clear();
            if (Mesh.IsVertex(u) == false || Mesh.IsVertex(v) == false)
                return false;
            Vector2d a = Mesh.GetVertex(u).xy, d = Mesh.GetVertex(v).xy - a;
            double t = 0;
            while (u != v) {
                chain.Add(u);
                if (Mesh.FindEdge(u, v) != DMesh3.InvalidID)
                    break;
                int next = DMesh3.InvalidID;
                double nextT = 1;
                foreach (int n in Mesh.VtxVerticesItr(u)) {
                    Vector2d p = Mesh.GetVertex(n).xy - a;
                    double pt = p.Dot(d) / d.LengthSquared;
                    if (pt > t && pt < nextT && (p - pt * d).Length <= tolerance) {
                        next = n;
                        nextT = pt;
                    }
                }
                if (next == DMesh3.InvalidID)
                    return false;
                u = next;
                t = nextT;
            }
            return true;
        }


        // Is the mesh cut along the rings, and are exactly the triangles of the polygon selected? The ring segments are
        // held in the cells of a grid, so that each triangle looks only at the segments near it.
        class RingCheck
        {
            readonly double tolerance;
            // (both ends as given: Segment2d holds a centre and direction, and its ends come back rounded)
            readonly List<Vector2d> starts = new List<Vector2d>(), ends = new List<Vector2d>();
            readonly List<int> rings = new List<int>();   // 0 the outer ring, then the holes
            readonly AxisAlignedBox2d box;
            readonly int cells;
            readonly List<int>[] grid, rows;
            readonly int[] seen;
            readonly bool[] odd;

            public RingCheck(GeneralPolygon2d polygon, double tolerance)
            {
                this.tolerance = tolerance;
                add(polygon.Outer, 0);
                for (int hi = 0; hi < polygon.Holes.Count; ++hi)
                    add(polygon.Holes[hi], hi + 1);
                box = polygon.Bounds;
                foreach (Vector2d v in starts)
                    box.Contain(v);
                cells = Math.Max(1, (int)Math.Sqrt(starts.Count));
                grid = new List<int>[cells * cells];
                rows = new List<int>[cells];
                seen = new int[starts.Count];
                odd = new bool[polygon.Holes.Count + 1];
                for (int i = 0; i < starts.Count; ++i) {
                    Vector2d a = starts[i], b = ends[i];
                    int x0 = column(Math.Min(a.x, b.x) - tolerance), x1 = column(Math.Max(a.x, b.x) + tolerance);
                    int y0 = row(Math.Min(a.y, b.y) - tolerance), y1 = row(Math.Max(a.y, b.y) + tolerance);
                    for (int y = y0; y <= y1; ++y) {
                        (rows[y] ?? (rows[y] = new List<int>())).Add(i);
                        for (int x = x0; x <= x1; ++x)
                            (grid[y * cells + x] ?? (grid[y * cells + x] = new List<int>())).Add(i);
                    }
                }
            }

            void add(Polygon2d ring, int id)
            {
                for (int i = 0; i < ring.VertexCount; ++i) {
                    starts.Add(ring[i]);
                    ends.Add(ring[(i + 1) % ring.VertexCount]);
                    rings.Add(id);
                }
            }

            int column(double x) => cell((x - box.Min.x) / box.Width);
            int row(double y) => cell((y - box.Min.y) / box.Height);
            int cell(double fraction) => fraction > 0 ? (int)Math.Min(fraction * cells, cells - 1) : 0;

            public bool Holds(DMesh3 mesh, MeshFaceSelection selected)
            {
                int stamp = 0;
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i t = mesh.GetTriangle(tid);
                    Vector2d a = mesh.GetVertex(t.a).xy, b = mesh.GetVertex(t.b).xy, c = mesh.GetVertex(t.c).xy;
                    // outside the rings' box, a triangle that is not selected is right
                    if (selected.IsSelected(tid) == false && (Math.Min(a.x, Math.Min(b.x, c.x)) > box.Max.x
                            || Math.Max(a.x, Math.Max(b.x, c.x)) < box.Min.x || Math.Min(a.y, Math.Min(b.y, c.y)) > box.Max.y
                            || Math.Max(a.y, Math.Max(b.y, c.y)) < box.Min.y))
                        continue;
                    double longest = Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a)));
                    // a triangle no higher than the tolerance has no inside to cross or to be on the wrong side with
                    if (Math.Abs((b - a).Cross(c - a)) <= 2 * tolerance * longest)
                        continue;
                    if (inside((a + b + c) / 3) != selected.IsSelected(tid))
                        return false;
                    ++stamp;
                    int x0 = column(Math.Min(a.x, Math.Min(b.x, c.x))), x1 = column(Math.Max(a.x, Math.Max(b.x, c.x)));
                    int y0 = row(Math.Min(a.y, Math.Min(b.y, c.y))), y1 = row(Math.Max(a.y, Math.Max(b.y, c.y)));
                    for (int y = y0; y <= y1; ++y) {
                        for (int x = x0; x <= x1; ++x) {
                            var near = grid[y * cells + x];
                            if (near == null)
                                continue;
                            foreach (int i in near) {
                                if (seen[i] == stamp)
                                    continue;
                                seen[i] = stamp;
                                if (crosses(starts[i], ends[i], a, b, c))
                                    return false;
                            }
                        }
                    }
                }
                return true;
            }

            // inside the outer ring and in no hole: the parity of the crossings of a ray towards +x, per ring
            bool inside(Vector2d p)
            {
                var near = rows[row(p.y)];
                if (near == null)
                    return false;
                Array.Clear(odd, 0, odd.Length);
                foreach (int i in near) {
                    Vector2d a = starts[i], b = ends[i];
                    if ((a.y > p.y) != (b.y > p.y) && p.x < a.x + (b.x - a.x) * ((p.y - a.y) / (b.y - a.y)))
                        odd[rings[i]] = !odd[rings[i]];
                }
                if (odd[0] == false)
                    return false;
                for (int k = 1; k < odd.Length; ++k) {
                    if (odd[k])
                        return false;
                }
                return true;
            }

            // more than the tolerance of the segment lies deeper than the tolerance inside the triangle
            bool crosses(Vector2d start, Vector2d end, Vector2d a, Vector2d b, Vector2d c)
            {
                Vector2d d = end - start;
                double from = 0, to = 1;
                double orientation = (b - a).Cross(c - a) > 0 ? 1 : -1;
                return clip(start, d, a, b, orientation, ref from, ref to) && clip(start, d, b, c, orientation, ref from, ref to)
                    && clip(start, d, c, a, orientation, ref from, ref to) && (to - from) * d.Length > tolerance;
            }

            bool clip(Vector2d p, Vector2d d, Vector2d u, Vector2d v, double orientation, ref double from, ref double to)
            {
                Vector2d edge = v - u;
                double height = orientation * edge.Cross(p - u) - tolerance * edge.Length;
                double change = orientation * edge.Cross(d);
                if (change == 0)
                    return height > 0;
                double at = -height / change;
                if (change > 0)
                    from = Math.Max(from, at);
                else
                    to = Math.Min(to, at);
                return from < to;
            }
        }

    }
}
