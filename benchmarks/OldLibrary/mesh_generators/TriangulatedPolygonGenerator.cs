using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Triangulate a 2D polygon-with-holes with <see cref="ConstrainedDelaunayMesh2"/> (exact predicates). The triangles are
    /// counter-clockwise in the xy plane (<see cref="Generate"/> with Clockwise set: clockwise); both kinds of result have
    /// <see cref="FixedNormal"/> as their vertex normals. UVs are those of a rectangle around the polygon, 10 % of its diagonal larger on
    /// each side. With <see cref="Subdivisions"/> above 1 the points of a grid of that many points per side over this
    /// rectangle that lie inside the polygon become vertices too.
    /// </summary>
    /// <remarks>
    /// Points within the mesher's tolerance (2^-41 of the polygon's extent) of each other or of an edge count as on it
    /// (see <see cref="ConstrainedDelaunayMesh2"/>). Where that loses a point or an edge of a ring that comes this close to
    /// itself, eg a spike thinner than the tolerance, an exception is thrown instead of returning a polygon with another
    /// shape. A hole of fewer than three different vertices is left out; such an outer ring is refused.
    /// The triangles lie inside the outer ring and in no hole; each ring by itself is read by the even-odd rule, and a
    /// ring that runs several times over the same points, or within the tolerance of them, counts once. Turns that differ by
    /// more are read as they are; where the even-odd rule leaves almost nothing of such a ring (less than 1e-5 of its
    /// signed area), an exception is thrown.
    /// </remarks>
    public class TriangulatedPolygonGenerator : MeshGenerator
    {
        public GeneralPolygon2d Polygon;
        public Vector3f FixedNormal = Vector3f.AxisZ;

        public TrivialRectGenerator.UVModes UVMode = TrivialRectGenerator.UVModes.FullUVSquare;

        public int Subdivisions = 1;

        override public MeshGenerator Generate()
        {
            MeshInsertPolygon insert;
            DMesh3 base_mesh = ComputeResult(out insert);

            DMesh3 compact = new DMesh3(base_mesh, true);

            int NV = compact.VertexCount;
            vertices = new VectorArray3d(NV);
            uv = new VectorArray2f(NV);
            normals = new VectorArray3f(NV);
            for (int vi = 0; vi < NV; ++vi) {
                vertices[vi] = compact.GetVertex(vi);
                uv[vi] = compact.GetVertexUV(vi);
                normals[vi] = FixedNormal;
            }

            int NT = compact.TriangleCount;
            triangles = new IndexArray3i(NT);
            for (int ti = 0; ti < NT; ++ti) {
                Index3i t = compact.GetTriangle(ti);
                triangles[ti] = Clockwise ? new Index3i(t.a, t.c, t.b) : t;
            }

            return this;
        }




        /// <summary>
        /// Computes the triangulation. In some cases we would like more info coming back than we get by using the
        /// Generate() api. The mesh is in the polygon's coordinates; <paramref name="insertion"/> holds the edge loops of
        /// the rings on that mesh (OuterInsert.Loops, HoleInserts[i].Loops; empty for a hole that is left out), their edges
        /// (InsertedPolygonEdges), all triangles (InteriorTriangles), and as Polygon the input moved to the origin.
        /// </summary>
        public DMesh3 ComputeResult(out MeshInsertPolygon insertion)
        {
            AxisAlignedBox2d bounds = Polygon.Bounds;
            double padding = 0.1 * bounds.DiagonalLength;
            bounds.Expand(padding);

            TrivialRectGenerator rectgen = (Subdivisions == 1) ?
                new TrivialRectGenerator() : new GriddedRectGenerator() { EdgeVertices = Subdivisions };
            rectgen.Width = (float)bounds.Width;
            rectgen.Height = (float)bounds.Height;
            rectgen.IndicesMap = new Index2i(1, 2);
            rectgen.UVMode = UVMode;
            rectgen.Generate();

            if (is_ring(Polygon.Outer) == false)
                throw new Exception("TriangulatedPolygonGenerator: the outer ring has fewer than three different vertices");

            GeneralPolygon2d shiftPolygon = new GeneralPolygon2d(Polygon);
            Vector2d shift = bounds.Center;
            shiftPolygon.Translate(-shift);

            double tolerance = shiftPolygon.Bounds.MaxDim * ConstrainedDelaunayMesh2.AutoToleranceFactor;
            double repeat = RepeatDistance * tolerance;
            var rings = new List<Polygon2d>() { once(shiftPolygon.Outer, repeat) };
            var sources = new List<Polygon2d>() { once(Polygon.Outer, repeat) };
            var ringOfHole = new int[Polygon.Holes.Count];
            for (int hi = 0; hi < Polygon.Holes.Count; ++hi) {
                ringOfHole[hi] = -1;
                if (is_ring(Polygon.Holes[hi])) {
                    ringOfHole[hi] = rings.Count;
                    rings.Add(once(shiftPolygon.Holes[hi], repeat));
                    sources.Add(once(Polygon.Holes[hi], repeat));
                }
            }

            var input = new ConstrainedMesh2Input();
            var original = new List<Vector2d>();
            var ringPoints = new int[rings.Count][];
            for (int r = 0; r < rings.Count; ++r) {
                ringPoints[r] = new int[rings[r].VertexCount];
                for (int i = 0; i < ringPoints[r].Length; ++i) {
                    if (sources[r][i].IsFinite == false)
                        throw new Exception("TriangulatedPolygonGenerator: the polygon has a vertex that is not finite");
                    ringPoints[r][i] = input.Points.Count;
                    input.Points.Add(rings[r][i]);
                    original.Add(sources[r][i]);
                }
                input.Rings.Add(new Mesh2Ring(ringPoints[r], r > 0));
            }
            if (Subdivisions > 1) {
                for (int i = 0; i < rectgen.vertices.Count; ++i) {
                    Vector3d v = rectgen.vertices[i];
                    input.Points.Add(new Vector2d(v.x, v.y));
                }
            }

            // (the exact triangulation of the points in a line is empty; the old cut threw there)
            if (in_a_line(rings[0], tolerance))
                throw new Exception("TriangulatedPolygonGenerator: the outer ring encloses no area");

            // a ring that covers its own region an even number of times would vanish without a word
            foreach (Polygon2d ring in rings) {
                if (cancels_itself(ring, repeat))
                    throw new Exception("TriangulatedPolygonGenerator: a ring runs over itself and encloses almost no area");
            }

            ConstrainedTriangulation2Result result = new ConstrainedDelaunayMesh2().Compute(input);
            if (result.Status == Triangulation2Status.Failed)
                throw new Exception("TriangulatedPolygonGenerator: triangulation failed (" + result.FailureKind + ")");
            ConstrainedMesh2 exact = result.Mesh;

            DMesh3 mesh = new DMesh3();
            mesh.EnableVertexNormals(FixedNormal);
            mesh.EnableVertexUVs(Vector2f.Zero);
            if (Subdivisions != 1)
                mesh.EnableTriangleGroups();

            var meshID = new int[exact == null ? 0 : exact.Vertices.Count];
            for (int i = 0; i < meshID.Length; ++i)
                meshID[i] = -1;
            var uvMin = rectgen.uv[0];
            var uvMax = rectgen.uv[0];
            for (int i = 1; i < rectgen.uv.Count; ++i) {
                Vector2f uv = rectgen.uv[i];
                uvMin = new Vector2f(Math.Min(uvMin.x, uv.x), Math.Min(uvMin.y, uv.y));
                uvMax = new Vector2f(Math.Max(uvMax.x, uv.x), Math.Max(uvMax.y, uv.y));
            }
            var atPosition = new Dictionary<Vector2d, int>();
            var localPositions = new List<Vector2d>();   // by mesh vertex ID, before the move back
            if (exact != null) {
                // the mesher lets the innermost ring decide, which is the outer ring inside a hole that surrounds it
                // (boxes of the triangles, not of the outer ring: a spike of no width may stick out of the hole)
                AxisAlignedBox2d filled = AxisAlignedBox2d.Empty;
                foreach (Index3i t in exact.Triangles) {
                    for (int k = 0; k < 3; ++k)
                        filled.Contain(exact.Vertices[t[k]]);
                }
                var around = rings.FindAll(ring => ring != rings[0] && surrounds(ring.GetBounds(), filled));

                foreach (Index3i t in exact.Triangles) {
                    if (around.Count > 0) {
                        Vector2d center = (exact.Vertices[t.a] + exact.Vertices[t.b] + exact.Vertices[t.c]) / 3;
                        if (around.Exists(ring => inside_even_odd(ring, center)))
                            continue;
                    }
                    Index3i ids = Index3i.Zero;
                    for (int k = 0; k < 3; ++k) {
                        int v = t[k];
                        if (meshID[v] < 0) {
                            Vector2d local = exact.Vertices[v];
                            // input vertices keep the input's coordinates, without the rounding of the two moves
                            Vector2d p = v < original.Count ? original[v] : local + shift;
                            float u = (float)(local.x / rectgen.Width + 0.5), w = (float)(local.y / rectgen.Height + 0.5);
                            meshID[v] = mesh.AppendVertex(new NewVertexInfo(new Vector3d(p.x, p.y, 0), FixedNormal) {
                                bHaveUV = true,
                                uv = new Vector2f(uvMin.x + u * (uvMax.x - uvMin.x), uvMin.y + w * (uvMax.y - uvMin.y))
                            });
                            atPosition[local] = v;
                            localPositions.Add(local);
                        }
                        ids[k] = meshID[v];
                    }
                    if (mesh.AppendTriangle(ids, Subdivisions != 1 ? 0 : -1) < 0)
                        throw new Exception("TriangulatedPolygonGenerator: could not append a triangle");
                }
            }

            // the mesh vertex of each ring point (InvalidID if the mesh does not have it)
            var ringVertices = new int[rings.Count][];
            for (int r = 0; r < rings.Count; ++r) {
                ringVertices[r] = new int[ringPoints[r].Length];
                for (int i = 0; i < ringPoints[r].Length; ++i) {
                    int v = exact == null ? -1 : exact.InputToVertex[ringPoints[r][i]];
                    int w;
                    if (v >= 0 && meshID[v] < 0 && atPosition.TryGetValue(exact.Vertices[v], out w))
                        v = w;
                    ringVertices[r][i] = v >= 0 && meshID[v] >= 0 ? meshID[v] : DMesh3.InvalidID;
                }
            }

            var loops = new EdgeLoop[rings.Count];
            bool lost = false;
            for (int r = 0; r < rings.Count; ++r)
                loops[r] = ring_loop(mesh, localPositions, ringVertices[r], tolerance, ref lost);
            // only a ring that comes within the tolerance of itself can lose a part of its shape; others that lose an edge or
            // a point here (holes that are degenerate, or touch or cross other rings) are read right by the mesher
            if (lost && comes_close_to_itself(rings, tolerance))
                throw new Exception("TriangulatedPolygonGenerator: a part of the polygon is thinner than the tolerance and would be lost");

            insertion = make_insertion(mesh, shiftPolygon, loops, ringOfHole);
            return mesh;
        }


        // (Polygon2d.Contains counts turns, which differs where a ring crosses itself)
        static bool inside_even_odd(Polygon2d ring, Vector2d p)
        {
            bool inside = false;
            for (int i = 0, j = ring.VertexCount - 1; i < ring.VertexCount; j = i++) {
                Vector2d a = ring[j], b = ring[i];
                if ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x)
                    inside = !inside;
            }
            return inside;
        }


        // edges may touch (AxisAlignedBox2d.Contains takes only the open box)
        static bool surrounds(AxisAlignedBox2d a, AxisAlignedBox2d b)
        {
            return a.Min.x <= b.Min.x && a.Min.y <= b.Min.y && a.Max.x >= b.Max.x && a.Max.y >= b.Max.y;
        }


        // A ring that runs the same way round several times, as if it ran once; other rings as given.
        static Polygon2d once(Polygon2d ring, double distance)
        {
            var points = new List<Vector2d>(ring.VertexCount);
            for (int i = 0; i < ring.VertexCount; ++i) {
                if (points.Count == 0 || points[points.Count - 1].Distance(ring[i]) > distance)
                    points.Add(ring[i]);
            }
            while (points.Count > 1 && points[points.Count - 1].Distance(points[0]) <= distance)
                points.RemoveAt(points.Count - 1);
            int n = points.Count;
            for (int period = 3; period <= n / 2; ++period) {
                if (n % period != 0)
                    continue;
                int i = period;
                while (i < n && points[i].Distance(points[i - period]) <= distance)
                    ++i;
                if (i == n)
                    return new Polygon2d(points.GetRange(0, period));
            }
            return ring;
        }


        // Is not a line, and encloses next to nothing by the even-odd rule: no area where it comes to a point twice, or
        // almost none of the area it runs around (turns of a ring that differ by more than rounding).
        static bool cancels_itself(Polygon2d ring, double distance)
        {
            bool repeats = comes_back(ring, distance), narrow = has_wide_part(ring) == false;
            if ((repeats == false && narrow == false) || in_a_line(ring, distance))
                return false;
            var input = new ConstrainedMesh2Input();
            var indices = new int[ring.VertexCount];
            for (int i = 0; i < ring.VertexCount; ++i) {
                indices[i] = i;
                input.Points.Add(ring[i]);
            }
            input.Rings.Add(new Mesh2Ring(indices, false));
            ConstrainedTriangulation2Result result = new ConstrainedDelaunayMesh2().Compute(input);
            if (result.Status == Triangulation2Status.Failed)
                return false;   // the whole polygon reports it
            double area = 0;
            if (result.Mesh != null) {
                foreach (Index3i t in result.Mesh.Triangles) {
                    Vector2d a = result.Mesh.Vertices[t.a];
                    area += Math.Abs((result.Mesh.Vertices[t.b] - a).Cross(result.Mesh.Vertices[t.c] - a)) / 2;
                }
            }
            if (repeats && area <= distance * ring.Perimeter)
                return true;
            return narrow && area < AlmostNoArea * Math.Abs(ring.SignedArea);
        }


        // of a ring's signed area: below this share the even-odd rule has left almost nothing of it
        const double AlmostNoArea = 1e-5;

        // Some horizontal line lies in the ring's even-odd region over a real share of the ring's width. Then the rule has
        // not left almost nothing, and the area need not be computed. Rings that run twice around their region, moved a
        // little, show only the narrow gaps between the turns.
        static bool has_wide_part(Polygon2d ring)
        {
            AxisAlignedBox2d box = ring.GetBounds();
            var crossings = new List<double>();
            foreach (double share in new[] { 0.2371, 0.5137, 0.7719 }) {
                double y = box.Min.y + share * box.Height;
                crossings.Clear();
                for (int i = 0, j = ring.VertexCount - 1; i < ring.VertexCount; j = i++) {
                    Vector2d a = ring[j], b = ring[i];
                    if ((a.y > y) != (b.y > y))
                        crossings.Add((b.x - a.x) * (y - a.y) / (b.y - a.y) + a.x);
                }
                crossings.Sort();
                double inside = 0;
                for (int i = 0; i + 1 < crossings.Count; i += 2)
                    inside += crossings[i + 1] - crossings[i];
                if (inside > 1e-3 * box.Width)
                    return true;
            }
            return false;
        }


        // two vertices within the distance that are not neighbours along the ring (neighbours that close count as one)
        static bool comes_back(Polygon2d ring, double distance)
        {
            var points = new List<Vector2d>(ring.VertexCount);
            for (int i = 0; i < ring.VertexCount; ++i) {
                if (points.Count == 0 || points[points.Count - 1].Distance(ring[i]) > distance)
                    points.Add(ring[i]);
            }
            while (points.Count > 1 && points[points.Count - 1].Distance(points[0]) <= distance)
                points.RemoveAt(points.Count - 1);
            points.Sort((a, b) => a.x.CompareTo(b.x));
            for (int i = 0; i < points.Count; ++i) {
                for (int j = i + 1; j < points.Count && points[j].x - points[i].x <= distance; ++j) {
                    if (points[i].Distance(points[j]) <= distance)
                        return true;
                }
            }
            return false;
        }


        // all points within the tolerance of the line through the first and the point farthest from it
        static bool in_a_line(Polygon2d ring, double tolerance)
        {
            if (ring.VertexCount == 0)
                return true;
            Vector2d start = ring[0], far = start;
            for (int i = 1; i < ring.VertexCount; ++i) {
                if (ring[i].DistanceSquared(start) > far.DistanceSquared(start))
                    far = ring[i];
            }
            Vector2d along = far - start;
            double length = along.Length;
            for (int i = 1; i < ring.VertexCount; ++i) {
                if (Math.Abs(along.Cross(ring[i] - start)) > tolerance * length)
                    return false;
            }
            return true;
        }


        // Three different vertices or more. A vertex that is not finite counts, so that such a ring is refused, not left out.
        static bool is_ring(Polygon2d polygon)
        {
            AxisAlignedBox2d bounds = polygon.VertexCount > 0 ? polygon.GetBounds() : AxisAlignedBox2d.Zero;
            double repeat = RepeatDistance * ConstrainedDelaunayMesh2.AutoToleranceFactor * bounds.MaxDim;
            var different = new List<Vector2d>(3);
            for (int i = 0; i < polygon.VertexCount && different.Count < 3; ++i) {
                Vector2d v = polygon[i];
                if (v.IsFinite == false)
                    return true;
                if (different.TrueForAll(w => v.Distance(w) > repeat))
                    different.Add(v);
            }
            return different.Count >= 3;
        }


        // The loop of mesh edges along a ring: from one ring vertex to the next directly, or over vertices that lie on the
        // segment between them (of another ring, the grid, or a crossing). null if there is none. lost is set if a ring point
        // or edge is not in the mesh, or an edge only over other points of the same ring.
        static EdgeLoop ring_loop(DMesh3 mesh, List<Vector2d> positions, int[] ring, double tolerance, ref bool lost)
        {
            var vertices = new List<int>(ring.Length);
            var own = new HashSet<int>(ring);
            bool complete = true;
            for (int i = 0; i < ring.Length; ++i) {
                int u = ring[i], v = ring[(i + 1) % ring.Length];
                if (u == DMesh3.InvalidID || v == DMesh3.InvalidID) {
                    lost = true;
                    complete = false;
                    continue;
                }
                Vector2d a = positions[u], d = positions[v] - a;
                double t = 0;
                while (u != v) {
                    vertices.Add(u);
                    if (mesh.FindEdge(u, v) != DMesh3.InvalidID)
                        break;
                    int next = DMesh3.InvalidID;
                    double nextT = 1;
                    foreach (int n in mesh.VtxVerticesItr(u)) {
                        Vector2d p = positions[n] - a;
                        double pt = p.Dot(d) / d.LengthSquared;
                        if (pt > t && pt < nextT && (p - pt * d).Length <= 2 * tolerance) {
                            next = n;
                            nextT = pt;
                        }
                    }
                    if (next == DMesh3.InvalidID) {
                        lost = true;
                        complete = false;
                        break;
                    }
                    // over a point of the same ring instead of its own edge: the mesher has moved the ring there
                    if (next != v && own.Contains(next))
                        lost = true;
                    u = next;
                    t = nextT;
                }
            }
            if (complete == false || vertices.Count < 3)
                return null;
            var edges = new int[vertices.Count];
            for (int i = 0; i < edges.Length; ++i)
                edges[i] = mesh.FindEdge(vertices[i], vertices[(i + 1) % vertices.Count]);
            return new EdgeLoop(mesh, vertices.ToArray(), edges, false);
        }


        // in tolerances: what is lost between two points this close (2^-35 of the extent) is a repeat, not a part of the shape
        const double RepeatDistance = 64;

        // A point of a ring within the tolerance of an edge of the same ring, not on it exactly and not at its ends.
        // Points within RepeatDistance tolerances of the point before them are left out first: those are repeats.
        static bool comes_close_to_itself(List<Polygon2d> rings, double tolerance)
        {
            foreach (Polygon2d ring in rings) {
                var points = new List<Vector2d>(ring.VertexCount);
                for (int i = 0; i < ring.VertexCount; ++i) {
                    if (points.Count == 0 || points[points.Count - 1].Distance(ring[i]) > RepeatDistance * tolerance)
                        points.Add(ring[i]);
                }
                while (points.Count > 1 && points[points.Count - 1].Distance(points[0]) <= RepeatDistance * tolerance)
                    points.RemoveAt(points.Count - 1);
                if (points.Count >= 3 && (has_thin_tip(points, tolerance) || has_near_point(points, tolerance)))
                    return true;
            }
            return false;
        }


        // Two edges from one point that run along each other within the tolerance, without being exactly in a line: a needle
        // whose tip can be lost although no point comes near the middle of an edge.
        static bool has_thin_tip(List<Vector2d> points, double tolerance)
        {
            int n = points.Count;
            for (int i = 0; i < n; ++i) {
                Vector2d p = points[(i + n - 1) % n], tip = points[i], q = points[(i + 1) % n];
                Vector2d a = p - tip, b = q - tip;
                if (a.Dot(b) > 0 && Math.Abs(a.Cross(b)) <= tolerance * Math.Max(a.Length, b.Length)
                        && ExactPredicates.Orient2d(p, tip, q) != 0)
                    return true;
            }
            return false;
        }


        // (the points in a grid of about one per cell; each edge looks only at the cells it passes)
        static bool has_near_point(List<Vector2d> points, double tolerance)
        {
            int n = points.Count;
            AxisAlignedBox2d box = new AxisAlignedBox2d(points[0]);
            foreach (Vector2d p in points)
                box.Contain(p);
            int g = Math.Max(1, (int)Math.Sqrt(n));
            double cellW = Math.Max(box.Width / g, double.Epsilon), cellH = Math.Max(box.Height / g, double.Epsilon);
            int cell_x(double x) => (int)MathUtil.Clamp((x - box.Min.x) / cellW, 0, g - 1);
            int cell_y(double y) => (int)MathUtil.Clamp((y - box.Min.y) / cellH, 0, g - 1);

            var start = new int[g * g + 1];
            foreach (Vector2d p in points)
                start[cell_x(p.x) * g + cell_y(p.y) + 1]++;
            for (int i = 0; i < g * g; ++i)
                start[i + 1] += start[i];
            var byCell = new Vector2d[n];
            var fill = (int[])start.Clone();
            foreach (Vector2d p in points)
                byCell[fill[cell_x(p.x) * g + cell_y(p.y)]++] = p;

            double tolerance2 = tolerance * tolerance;
            for (int i = 0; i < n; ++i) {
                Vector2d a = points[i], b = points[(i + 1) % n], d = b - a;
                double length2 = d.LengthSquared;
                double lowX = Math.Min(a.x, b.x) - tolerance, highX = Math.Max(a.x, b.x) + tolerance;
                for (int cx = cell_x(lowX), lastX = cell_x(highX); cx <= lastX; ++cx) {
                    // the part of the edge over this column of cells
                    double ya = a.y, yb = b.y;
                    if (d.x != 0) {
                        double left = Math.Max(lowX, box.Min.x + cx * cellW), right = Math.Min(highX, box.Min.x + (cx + 1) * cellW);
                        ya = a.y + d.y * MathUtil.Clamp((left - a.x) / d.x, 0, 1);
                        yb = a.y + d.y * MathUtil.Clamp((right - a.x) / d.x, 0, 1);
                    }
                    int cy = cell_y(Math.Min(ya, yb) - tolerance), lastY = cell_y(Math.Max(ya, yb) + tolerance);
                    for (int k = start[cx * g + cy]; k < start[cx * g + lastY + 1]; ++k) {
                        Vector2d p = byCell[k], w = p - a;
                        double cross = d.Cross(w);
                        if (cross * cross > tolerance2 * length2)
                            continue;
                        if (w.LengthSquared <= tolerance2 || (p - b).LengthSquared <= tolerance2)
                            continue;
                        double along = w.Dot(d);
                        if (along < 0 || along > length2)
                            continue;
                        if (ExactPredicates.Orient2d(a, b, p) != 0)
                            return true;
                    }
                }
            }
            return false;
        }


        static MeshInsertPolygon make_insertion(DMesh3 mesh, GeneralPolygon2d polygon, EdgeLoop[] loops, int[] ringOfHole)
        {
            var insertion = new MeshInsertPolygon() { Mesh = mesh, Polygon = polygon };
            insertion.InsertedPolygonEdges = new HashSet<int>();
            MeshInsertUVPolyCurve ring_insert(Polygon2d curve, int ring)
            {
                var insert = new MeshInsertUVPolyCurve(mesh, curve) { Loops = new List<EdgeLoop>(), Spans = new List<EdgeSpan>() };
                if (ring >= 0 && loops[ring] != null) {
                    insert.Loops.Add(loops[ring]);
                    foreach (int eid in loops[ring].Edges)
                        insertion.InsertedPolygonEdges.Add(eid);
                }
                return insert;
            }
            insertion.OuterInsert = ring_insert(polygon.Outer, 0);
            insertion.HoleInserts = new List<MeshInsertUVPolyCurve>(ringOfHole.Length);
            for (int hi = 0; hi < ringOfHole.Length; ++hi)
                insertion.HoleInserts.Add(ring_insert(polygon.Holes[hi], ringOfHole[hi]));

            insertion.InteriorTriangles = new MeshFaceSelection(mesh);
            foreach (int tid in mesh.TriangleIndices())
                insertion.InteriorTriangles.Select(tid);
            return insertion;
        }


    }
}
