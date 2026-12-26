using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Insert Polygon into Mesh. Assumption is that Mesh has 3D coordinates (u,v,0).
    /// The triangles that the rings cross are retriangulated with <see cref="ConstrainedDelaunayMesh2"/>.
    /// Inserted edge set is avaliable as .InsertedPolygonEdges, and
    /// triangles inside polygon as .InteriorTriangles
    /// </summary>
    /// <remarks>
    /// Inside means inside the outer ring and in no hole. New vertices take height, normal, color and UV from the
    /// triangle they lie in, and new triangles its group. Insert() returns false and leaves the mesh as it is where the
    /// rings leave the mesh, or where the mesh around them is folded or overlaps itself in (u,v). It also returns false
    /// where the result would be wrong: a triangle that a ring still crosses or that is on the wrong side (both judged
    /// within 1e-5 of the polygon's size), or a ring whose winding number and crossing count disagree (wound twice).
    /// The mesh is changed then, and so it is where no triangle lies inside. Parts of the polygon where the mesh has no triangles are not judged.
    /// </remarks>
    public class MeshInsertPolygon
    {
        public DMesh3 Mesh;
        public GeneralPolygon2d Polygon;


        public bool SimplifyInsertion = true;

        /// <summary> The loop (or none, for a ring without area) and corner vertices of the outer ring. </summary>
        public MeshInsertUVPolyCurve OuterInsert;
        /// <summary> The same for each hole, in the order of Polygon.Holes. </summary>
        public List<MeshInsertUVPolyCurve> HoleInserts;
        public HashSet<int> InsertedPolygonEdges;
        public MeshFaceSelection InteriorTriangles;

        public bool Insert()
        {
            var rings = new List<Polygon2d>(Polygon.Holes.Count + 1) { Polygon.Outer };
            rings.AddRange(Polygon.Holes);
            OuterInsert = null;
            HoleInserts = null;
            InsertedPolygonEdges = null;
            InteriorTriangles = null;

            List<int>[] chains;
            int[][] corners;
            double tolerance = 1e-5 * Polygon.Bounds.MaxDim;
            // an outline without area (in a line, or back and forth) has no inside and leaves no loop
            bool noArea = Math.Abs(Polygon.Outer.SignedArea) <= tolerance * Polygon.Outer.ArcLength;
            if (cut_rings(rings, out chains, out corners) == false || (noArea == false && chains[0].Count < 3))
                return false;

            var inserts = new MeshInsertUVPolyCurve[rings.Count];
            for (int ri = 0; ri < rings.Count; ++ri)
                inserts[ri] = ring_insert(rings[ri], chains[ri], corners[ri]);
            OuterInsert = inserts[0];
            HoleInserts = new List<MeshInsertUVPolyCurve>(inserts);
            HoleInserts.RemoveAt(0);

            if (SimplifyInsertion) {
                for (int ri = 0; ri < rings.Count; ++ri) {
                    // (a loop that runs through a vertex twice stays as it is: the collapses cannot follow it)
                    if (inserts[ri].Loops.Count == 0 || new HashSet<int>(chains[ri]).Count != chains[ri].Count)
                        continue;
                    var others = new HashSet<int>();
                    for (int other = 0; other < rings.Count; ++other) {
                        if (other == ri)
                            continue;
                        others.UnionWith(corners[other]);     // (the tip of a spike is not on the loop)
                        if (inserts[other].Loops.Count > 0)
                            others.UnionWith(inserts[other].Loops[0].Vertices);
                    }
                    inserts[ri].KeepVertices = others;
                    inserts[ri].Simplify();
                }
            }

            InsertedPolygonEdges = new HashSet<int>();
            foreach (MeshInsertUVPolyCurve insert in inserts) {
                if (insert.Loops.Count > 0)
                    InsertedPolygonEdges.UnionWith(insert.Loops[0].Edges);
            }

            var check = new RingCheck(Polygon, tolerance, inserts);
            InteriorTriangles = select_inside(check);
            return (noArea || InteriorTriangles.Count > 0) && check.Holds(Mesh, InteriorTriangles);
        }


        // Each triangle by the side its centre is on. A sliver along a ring, whose centre can round to the other side,
        // goes with a neighbor that no ring separates it from.
        MeshFaceSelection select_inside(RingCheck check)
        {
            var side = new byte[Mesh.MaxTriangleID];     // 0 not decided (a sliver), 1 outside, 2 inside
            var decided = new Queue<int>();
            var slivers = new List<int>();
            foreach (int tid in Mesh.TriangleIndices()) {
                Index3i t = Mesh.GetTriangle(tid);
                Vector2d a = Mesh.GetVertex(t.a).xy, b = Mesh.GetVertex(t.b).xy, c = Mesh.GetVertex(t.c).xy;
                if (check.Outside(a, b, c))
                    side[tid] = 1;
                else if (check.Sliver(a, b, c)) {
                    slivers.Add(tid);
                    continue;
                } else
                    side[tid] = check.Inside((a + b + c) / 3, out _) ? (byte)2 : (byte)1;
                decided.Enqueue(tid);
            }
            while (decided.Count > 0) {
                int tid = decided.Dequeue();
                Index3i edges = Mesh.GetTriEdges(tid);
                for (int k = 0; k < 3; ++k) {
                    if (InsertedPolygonEdges.Contains(edges[k]))
                        continue;
                    Index2i et = Mesh.GetEdgeT(edges[k]);
                    int next = et.a == tid ? et.b : et.a;
                    if (next != DMesh3.InvalidID && side[next] == 0) {
                        side[next] = side[tid];
                        decided.Enqueue(next);
                    }
                }
            }

            var selection = new MeshFaceSelection(Mesh);
            foreach (int tid in slivers) {
                if (side[tid] == 0 && check.Inside(Mesh.GetTriCentroid(tid).xy, out _))
                    side[tid] = 2;
            }
            foreach (int tid in Mesh.TriangleIndices()) {
                if (side[tid] == 2)
                    selection.Select(tid);
            }
            return selection;
        }


        MeshInsertUVPolyCurve ring_insert(Polygon2d ring, List<int> chain, int[] corners)
        {
            var insert = new MeshInsertUVPolyCurve(Mesh, ring) {
                CurveVertices = corners, Loops = new List<EdgeLoop>(), Spans = new List<EdgeSpan>(), OnCutEdges = new HashSet<int>()
            };
            if (chain.Count < 3)
                return insert;
            var edges = new int[chain.Count];
            for (int i = 0; i < edges.Length; ++i)
                edges[i] = Mesh.FindEdge(chain[i], chain[(i + 1) % chain.Count]);
            insert.OnCutEdges.UnionWith(edges);
            insert.Loops.Add(new EdgeLoop(Mesh, chain.ToArray(), edges, false));
            return insert;
        }


        // Retriangulate the triangles near the rings, with their edges and the rings as constraints. Gives for each ring
        // the vertices at its corners and the chain of vertices along it. Where this returns false the mesh is unchanged.
        bool cut_rings(List<Polygon2d> rings, out List<int>[] chains, out int[][] corners)
        {
            chains = null;
            corners = null;
            List<int> near = near_triangles(rings);
            if (near.Count == 0)
                return false;

            var oldVertices = new List<int>();
            var inputId = new Dictionary<int, int>();
            var edges = new List<int>();
            var edgeSeen = new HashSet<int>();
            var nearSet = new HashSet<int>(near);
            foreach (int tid in near) {
                Index3i t = Mesh.GetTriangle(tid), te = Mesh.GetTriEdges(tid);
                for (int k = 0; k < 3; ++k) {
                    if (inputId.ContainsKey(t[k]) == false) {
                        inputId[t[k]] = oldVertices.Count;
                        oldVertices.Add(t[k]);
                    }
                    if (edgeSeen.Add(te[k]))
                        edges.Add(te[k]);
                }
            }
            var input = new ConstrainedMesh2Input();
            foreach (int vid in oldVertices) {
                Vector2d p = Mesh.GetVertex(vid).xy;
                if (in_range(p) == false)
                    return false;
                input.Points.Add(p);
            }

            const int RimMarker = 1, FirstRingMarker = 2;
            var rim = new List<Index2i>();
            foreach (int eid in edges) {
                Index2i ev = Mesh.GetEdgeV(eid), et = Mesh.GetEdgeT(eid);
                bool onRim = et.b == DMesh3.InvalidID || nearSet.Contains(et.a) == false || nearSet.Contains(et.b) == false;
                if (onRim && et.b != DMesh3.InvalidID)
                    rim.Add(ev);
                input.Segments.Add(new Mesh2Segment(inputId[ev.a], inputId[ev.b], onRim ? RimMarker : 0));
            }

            var firstPoint = new int[rings.Count];
            for (int ri = 0; ri < rings.Count; ++ri) {
                if (rings[ri].VertexCount < 3)
                    return false;
                firstPoint[ri] = input.Points.Count;
                for (int i = 0; i < rings[ri].VertexCount; ++i) {
                    if (in_range(rings[ri][i]) == false)
                        return false;
                    input.Points.Add(rings[ri][i]);
                }
            }
            int marker = FirstRingMarker;
            for (int ri = 0; ri < rings.Count; ++ri) {
                int n = rings[ri].VertexCount;
                for (int i = 0; i < n; ++i, ++marker) {
                    if (rings[ri][i] != rings[ri][(i + 1) % n])
                        input.Segments.Add(new Mesh2Segment(firstPoint[ri] + i, firstPoint[ri] + (i + 1) % n, marker));
                }
            }

            ConstrainedTriangulation2Result result = new ConstrainedDelaunayMesh2().Compute(input);
            if (result.Status == Triangulation2Status.Failed)
                return false;
            ConstrainedMesh2 flat = result.Mesh;

            // the mesh vertex of each output vertex, -1 where it is new
            var meshId = new int[flat.Vertices.Count];
            for (int i = 0; i < meshId.Length; ++i)
                meshId[i] = -1;
            for (int i = 0; i < oldVertices.Count; ++i) {
                int v = flat.InputToVertex[i];
                if (v < 0 || meshId[v] != -1)
                    return false;       // two mesh vertices closer than the mesher's tolerance
                meshId[v] = oldVertices[i];
            }

            bool[] inDomain = domain(flat, RimMarker);
            var domainEdges = new HashSet<long>(EdgeKeyComparer.Instance);
            double newArea = 0;
            for (int ti = 0; ti < inDomain.Length; ++ti) {
                if (inDomain[ti] == false)
                    continue;
                Index3i t = flat.Triangles[ti];
                newArea += Math.Abs((flat.Vertices[t.b] - flat.Vertices[t.a]).Cross(flat.Vertices[t.c] - flat.Vertices[t.a]));
                for (int k = 0; k < 3; ++k)
                    domainEdges.Add(pair(t[k], t[(k + 1) % 3]));
            }

            // the edges to the rest of the mesh must stay whole
            foreach (Index2i ev in rim) {
                if (domainEdges.Contains(pair(flat.InputToVertex[inputId[ev.a]], flat.InputToVertex[inputId[ev.b]])) == false)
                    return false;
            }

            // where the triangles fold or overlap in (u,v) their areas add up to more than what they cover
            double oldArea = 0;
            int clockwise = 0;
            foreach (int tid in near) {
                Index3i t = Mesh.GetTriangle(tid);
                Vector2d a = Mesh.GetVertex(t.a).xy;
                double cross = (Mesh.GetVertex(t.b).xy - a).Cross(Mesh.GetVertex(t.c).xy - a);
                oldArea += Math.Abs(cross);
                clockwise += cross < 0 ? 1 : (cross > 0 ? -1 : 0);
            }
            if (Math.Abs(newArea - oldArea) > 1e-8 * oldArea)
                return false;

            // the chain of output vertices along each ring
            var pieces = new Dictionary<int, List<Index2i>>();
            foreach (Mesh2Subsegment piece in flat.Subsegments) {
                foreach (int m in piece.Markers) {
                    if (m < FirstRingMarker)
                        continue;
                    List<Index2i> list;
                    if (pieces.TryGetValue(m, out list) == false)
                        pieces[m] = list = new List<Index2i>();
                    list.Add(new Index2i(piece.A, piece.B));
                }
            }
            var flatChains = new List<int>[rings.Count];
            marker = FirstRingMarker;
            for (int ri = 0; ri < rings.Count; ++ri) {
                int n = rings[ri].VertexCount;
                var chain = new List<int>();
                for (int i = 0; i < n; ++i, ++marker) {
                    int from = flat.InputToVertex[firstPoint[ri] + i], to = flat.InputToVertex[firstPoint[ri] + (i + 1) % n];
                    if (from < 0 || to < 0)
                        return false;
                    if (from != to && append_path(pieces, marker, from, to, chain) == false)
                        return false;
                }
                for (int i = 0; i < chain.Count; ++i) {
                    if (chain.Count >= 2 && domainEdges.Contains(pair(chain[i], chain[(i + 1) % chain.Count])) == false)
                        return false;   // the ring leaves the mesh
                }
                remove_spikes(chain);
                flatChains[ri] = chain;
            }

            // the corners must lie on the mesh too
            var used = new bool[flat.Vertices.Count];
            for (int ti = 0; ti < inDomain.Length; ++ti) {
                if (inDomain[ti]) {
                    Index3i t = flat.Triangles[ti];
                    used[t.a] = used[t.b] = used[t.c] = true;
                }
            }
            for (int ri = 0; ri < rings.Count; ++ri) {
                for (int i = 0; i < rings[ri].VertexCount; ++i) {
                    if (used[flat.InputToVertex[firstPoint[ri] + i]] == false)
                        return false;
                }
            }

            replace_triangles(near, flat, inDomain, meshId, clockwise > 0);

            chains = new List<int>[rings.Count];
            corners = new int[rings.Count][];
            for (int ri = 0; ri < rings.Count; ++ri) {
                chains[ri] = new List<int>(flatChains[ri].Count);
                foreach (int v in flatChains[ri])
                    chains[ri].Add(meshId[v]);
                corners[ri] = new int[rings[ri].VertexCount];
                for (int i = 0; i < corners[ri].Length; ++i)
                    corners[ri][i] = meshId[flat.InputToVertex[firstPoint[ri] + i]];
            }
            return true;
        }


        // The triangles that a ring segment reaches. The boxes of the segments are held in the cells of a grid.
        List<int> near_triangles(List<Polygon2d> rings)
        {
            var boxes = new List<AxisAlignedBox2d>();
            var segments = new List<Segment2dEnds>();
            AxisAlignedBox2d all = AxisAlignedBox2d.Empty;
            foreach (Polygon2d ring in rings) {
                for (int i = 0; i < ring.VertexCount; ++i) {
                    Vector2d a = ring[i];
                    var box = new AxisAlignedBox2d(a);
                    box.Contain(ring[(i + 1) % ring.VertexCount]);
                    box.Expand(1e-9 * (box.MaxDim + Math.Abs(a.x) + Math.Abs(a.y)));
                    boxes.Add(box);
                    segments.Add(new Segment2dEnds { A = a, B = ring[(i + 1) % ring.VertexCount] });
                    all.Contain(box);
                }
            }
            int cells = Math.Max(1, (int)Math.Sqrt(boxes.Count));
            var grid = new List<int>[cells * cells];
            Func<double, double, int> cell = (value, width) => {
                double f = value / width * cells;
                return f > 0 ? (int)Math.Min(f, cells - 1) : 0;
            };
            for (int i = 0; i < boxes.Count; ++i) {
                AxisAlignedBox2d b = boxes[i];
                for (int y = cell(b.Min.y - all.Min.y, all.Height); y <= cell(b.Max.y - all.Min.y, all.Height); ++y) {
                    for (int x = cell(b.Min.x - all.Min.x, all.Width); x <= cell(b.Max.x - all.Min.x, all.Width); ++x)
                        (grid[y * cells + x] ?? (grid[y * cells + x] = new List<int>())).Add(i);
                }
            }

            var near = new List<int>();
            var taken = new HashSet<int>();
            foreach (int tid in Mesh.TriangleIndices()) {
                Index3i t = Mesh.GetTriangle(tid);
                Vector2d va = Mesh.GetVertex(t.a).xy, vb = Mesh.GetVertex(t.b).xy, vc = Mesh.GetVertex(t.c).xy;
                var box = new AxisAlignedBox2d(va);
                box.Contain(vb);
                box.Contain(vc);
                if (box.Intersects(all) == false)
                    continue;
                bool meets = false;
                int x1 = cell(box.Max.x - all.Min.x, all.Width), y1 = cell(box.Max.y - all.Min.y, all.Height);
                for (int y = cell(box.Min.y - all.Min.y, all.Height); y <= y1 && meets == false; ++y) {
                    for (int x = cell(box.Min.x - all.Min.x, all.Width); x <= x1 && meets == false; ++x) {
                        var list = grid[y * cells + x];
                        if (list == null)
                            continue;
                        foreach (int i in list) {
                            if (box.Intersects(boxes[i]) && reaches(va, vb, vc, segments[i])) {
                                meets = true;
                                break;
                            }
                        }
                    }
                }
                if (meets && taken.Add(tid))
                    near.Add(tid);
            }

            return near;
        }


        internal struct Segment2dEnds
        {
            public Vector2d A, B;
        }


        // Does the segment come to the triangle: no line along the segment or along a side has them apart. A small margin
        // takes along what the segment only comes close to.
        internal static bool reaches(Vector2d a, Vector2d b, Vector2d c, Segment2dEnds segment)
        {
            Vector2d s0 = segment.A, s1 = segment.B, d = s1 - s0;
            double length = d.Length;
            if (length == 0)
                return true;
            double margin = 1e-9 * (length + Math.Abs(s0.x) + Math.Abs(s0.y));
            double x = d.Cross(a - s0) / length, y = d.Cross(b - s0) / length, z = d.Cross(c - s0) / length;
            if (Math.Min(x, Math.Min(y, z)) > margin || Math.Max(x, Math.Max(y, z)) < -margin)
                return false;
            return beside(a, b, c, s0, s1, margin) == false && beside(b, c, a, s0, s1, margin) == false
                && beside(c, a, b, s0, s1, margin) == false;
        }


        // are both points beyond the line through u and v, away from the third corner w
        static bool beside(Vector2d u, Vector2d v, Vector2d w, Vector2d p, Vector2d q, double margin)
        {
            Vector2d side = v - u;
            double length = side.Length;
            if (length == 0)
                return false;
            double turn = side.Cross(w - u) < 0 ? -1 : 1;
            return Math.Max(turn * side.Cross(p - u), turn * side.Cross(q - u)) < -margin * length;
        }


        // what the mesher takes
        static bool in_range(Vector2d p) => Math.Abs(p.x) <= 1e70 && Math.Abs(p.y) <= 1e70;


        static long pair(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;


        // The output triangles that are part of the mesh: from the hull inwards, in or out changes at each piece of the rim
        static bool[] domain(ConstrainedMesh2 flat, int rimMarker)
        {
            var rimPieces = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (Mesh2Subsegment piece in flat.Subsegments) {
                if (Array.IndexOf(piece.Markers, rimMarker) >= 0)
                    rimPieces.Add(pair(piece.A, piece.B));
            }
            int count = flat.Triangles.Count;
            var first = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            var across = new int[3 * count];
            for (int i = 0; i < across.Length; ++i)
                across[i] = -1;
            for (int ti = 0; ti < count; ++ti) {
                Index3i t = flat.Triangles[ti];
                for (int k = 0; k < 3; ++k) {
                    long key = pair(t[k], t[(k + 1) % 3]);
                    int other;
                    if (first.TryGetValue(key, out other)) {
                        across[3 * ti + k] = other / 3;
                        across[other] = ti;
                    } else
                        first[key] = 3 * ti + k;
                }
            }

            var side = new byte[count];     // 0 not reached, 1 outside, 2 inside
            var stack = new Stack<int>();
            for (int ti = 0; ti < count; ++ti) {
                for (int k = 0; k < 3; ++k) {
                    Index3i t = flat.Triangles[ti];
                    if (across[3 * ti + k] == -1 && side[ti] == 0) {
                        side[ti] = rimPieces.Contains(pair(t[k], t[(k + 1) % 3])) ? (byte)2 : (byte)1;
                        stack.Push(ti);
                    }
                }
            }
            while (stack.Count > 0) {
                int ti = stack.Pop();
                Index3i t = flat.Triangles[ti];
                for (int k = 0; k < 3; ++k) {
                    int next = across[3 * ti + k];
                    if (next != -1 && side[next] == 0) {
                        side[next] = rimPieces.Contains(pair(t[k], t[(k + 1) % 3])) ? (byte)(3 - side[ti]) : side[ti];
                        stack.Push(next);
                    }
                }
            }
            var inside = new bool[count];
            for (int ti = 0; ti < count; ++ti)
                inside[ti] = side[ti] == 2;
            return inside;
        }


        // append the path over the pieces of one ring segment, without its end
        static bool append_path(Dictionary<int, List<Index2i>> pieces, int marker, int from, int to, List<int> chain)
        {
            List<Index2i> list;
            if (pieces.TryGetValue(marker, out list) == false)
                return false;
            var next = new Dictionary<int, List<int>>();
            foreach (Index2i piece in list) {
                for (int k = 0; k < 2; ++k) {
                    List<int> ends;
                    if (next.TryGetValue(piece[k], out ends) == false)
                        next[piece[k]] = ends = new List<int>();
                    ends.Add(piece[1 - k]);
                }
            }
            // search from the end, so that the walk back reads forwards
            var parent = new Dictionary<int, int> { { to, to } };
            var queue = new Queue<int>();
            queue.Enqueue(to);
            while (queue.Count > 0 && parent.ContainsKey(from) == false) {
                int u = queue.Dequeue();
                List<int> ends;
                if (next.TryGetValue(u, out ends) == false)
                    continue;
                foreach (int v in ends) {
                    if (parent.ContainsKey(v) == false) {
                        parent[v] = u;
                        queue.Enqueue(v);
                    }
                }
            }
            if (parent.ContainsKey(from) == false)
                return false;
            for (int u = from; u != to; u = parent[u])
                chain.Add(u);
            return true;
        }


        // take out the steps that go to a vertex and straight back: a ring without area leaves no loop
        static void remove_spikes(List<int> chain)
        {
            var kept = new List<int>(chain.Count);
            foreach (int v in chain) {
                if (kept.Count > 0 && kept[kept.Count - 1] == v)
                    continue;
                if (kept.Count > 1 && kept[kept.Count - 2] == v)
                    kept.RemoveAt(kept.Count - 1);
                else
                    kept.Add(v);
            }
            int lo = 0, hi = kept.Count;
            while (hi - lo > 2) {
                if (kept[lo] == kept[hi - 1])
                    --hi;
                else if (kept[lo + 1] == kept[hi - 1]) {
                    ++lo;
                    --hi;
                } else if (kept[lo] == kept[hi - 2])
                    hi -= 2;
                else
                    break;
            }
            chain.Clear();
            if (hi - lo > 2)
                chain.AddRange(kept.GetRange(lo, hi - lo));
        }


        // Put the output triangles in place of the near ones. A triangle that no ring runs through keeps its id.
        void replace_triangles(List<int> near, ConstrainedMesh2 flat, bool[] inDomain, int[] meshId,
            bool clockwise)
        {
            var oldTriangles = new Index3i[near.Count];
            var corners = new NewVertexInfo[near.Count, 3];
            var groups = new int[near.Count];
            var uv = new Vector2d[near.Count, 3];
            var bounds = AxisAlignedBox2d.Empty;
            for (int i = 0; i < near.Count; ++i) {
                oldTriangles[i] = Mesh.GetTriangle(near[i]);
                groups[i] = Mesh.HasTriangleGroups ? Mesh.GetTriangleGroup(near[i]) : -1;
                for (int k = 0; k < 3; ++k) {
                    Mesh.GetVertex(oldTriangles[i][k], ref corners[i, k], true, true, true);
                    uv[i, k] = corners[i, k].v.xy;
                    bounds.Contain(uv[i, k]);
                }
            }
            var unchanged = new Dictionary<Index3i, int>();
            for (int i = 0; i < near.Count; ++i)
                unchanged[sorted(oldTriangles[i])] = i;

            var bins = new TriangleBinsGrid2d(bounds, Math.Max(8, Math.Min(256, (int)Math.Sqrt(near.Count))));
            for (int i = 0; i < near.Count; ++i)
                bins.InsertTriangleUnsafe(i, ref uv[i, 0], ref uv[i, 1], ref uv[i, 2]);

            var keep = new bool[near.Count];
            var add = new List<Index3i>();
            var addGroup = new List<int>();
            for (int ti = 0; ti < inDomain.Length; ++ti) {
                if (inDomain[ti] == false)
                    continue;
                Index3i t = flat.Triangles[ti];
                var ids = new Index3i(meshId[t.a], meshId[t.b], meshId[t.c]);
                int old;
                if (ids.a >= 0 && ids.b >= 0 && ids.c >= 0 && unchanged.TryGetValue(sorted(ids), out old)) {
                    keep[old] = true;
                    continue;
                }
                Vector2d centre = (flat.Vertices[t.a] + flat.Vertices[t.b] + flat.Vertices[t.c]) / 3;
                int holder = containing(bins, uv, near.Count, centre);
                for (int k = 0; k < 3; ++k) {
                    int v = t[k];
                    if (meshId[v] >= 0)
                        continue;
                    Vector2d p = flat.Vertices[v];
                    int from = containing(bins, uv, near.Count, p);
                    meshId[v] = Mesh.AppendVertex(at(p, corners, uv, from));
                }
                ids = new Index3i(meshId[t.a], meshId[t.b], meshId[t.c]);
                // the turn of the old triangle it lies in (parts of a mesh can turn the other way), else that of most
                double turn = (uv[holder, 1] - uv[holder, 0]).Cross(uv[holder, 2] - uv[holder, 0]);
                add.Add((turn != 0 ? turn < 0 : clockwise) ? new Index3i(ids.a, ids.c, ids.b) : ids);
                addGroup.Add(groups[holder]);
            }

            for (int i = 0; i < near.Count; ++i) {
                if (keep[i] == false)
                    Mesh.RemoveTriangle(near[i], false);
            }
            for (int i = 0; i < add.Count; ++i) {
                if (Mesh.AppendTriangle(add[i], addGroup[i]) < 0)
                    throw new Exception("MeshInsertPolygon: could not append a triangle");
            }
        }


        static Index3i sorted(Index3i t)
        {
            if (t.a > t.b) { int s = t.a; t.a = t.b; t.b = s; }
            if (t.b > t.c) { int s = t.b; t.b = t.c; t.c = s; }
            if (t.a > t.b) { int s = t.a; t.a = t.b; t.b = s; }
            return t;
        }


        internal static int containing(TriangleBinsGrid2d bins, Vector2d[,] uv, int count, Vector2d p)
        {
            Func<int, Vector2d, bool> holds = (i, q) => outside_by(uv, i, q) <= 0;
            int found = bins.FindContainingTriangle(p, holds);
            if (found != DMesh3.InvalidID)
                return found;
            found = 0;      // (where all are without area)
            double best = double.MaxValue;
            for (int i = 0; i < count; ++i) {
                double d = outside_by(uv, i, p);
                if (d < best) {
                    best = d;
                    found = i;
                }
            }
            return found;
        }


        // how far the point is outside of the triangle's edges, 0 or less where it is in the triangle
        static double outside_by(Vector2d[,] uv, int i, Vector2d p)
        {
            Vector2d a = uv[i, 0], b = uv[i, 1], c = uv[i, 2];
            double orientation = (b - a).Cross(c - a);
            // (a triangle next to no area holds nothing: its barycentric coordinates are not to be had)
            double longest2 = Math.Max((b - a).LengthSquared, Math.Max((c - b).LengthSquared, (a - c).LengthSquared));
            if (Math.Abs(orientation) <= 1e-12 * longest2)
                return double.MaxValue;
            double s = orientation > 0 ? 1 : -1;
            double d0 = -s * (b - a).Cross(p - a) / (b - a).Length;
            double d1 = -s * (c - b).Cross(p - b) / (c - b).Length;
            double d2 = -s * (a - c).Cross(p - c) / (a - c).Length;
            return Math.Max(d0, Math.Max(d1, d2));
        }


        // the vertex at p, with height and attributes of the old triangle there
        static NewVertexInfo at(Vector2d p, NewVertexInfo[,] corners, Vector2d[,] uv, int i)
        {
            Vector3d bary = MathUtil.BarycentricCoords(p, uv[i, 0], uv[i, 1], uv[i, 2]);
            if (double.IsNaN(bary.x + bary.y + bary.z) || double.IsInfinity(bary.x + bary.y + bary.z))
                bary = new Vector3d(1, 0, 0);
            NewVertexInfo a = corners[i, 0], b = corners[i, 1], c = corners[i, 2];
            var info = new NewVertexInfo {
                v = new Vector3d(p.x, p.y, bary.x * a.v.z + bary.y * b.v.z + bary.z * c.v.z),
                bHaveN = a.bHaveN, bHaveC = a.bHaveC, bHaveUV = a.bHaveUV
            };
            if (info.bHaveN) {
                Vector3f n = (float)bary.x * a.n + (float)bary.y * b.n + (float)bary.z * c.n;
                info.n = n.Normalized;
            }
            if (info.bHaveC)
                info.c = (float)bary.x * a.c + (float)bary.y * b.c + (float)bary.z * c.c;
            if (info.bHaveUV)
                info.uv = (float)bary.x * a.uv + (float)bary.y * b.uv + (float)bary.z * c.uv;
            return info;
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
            readonly int[] winding;

            public RingCheck(GeneralPolygon2d polygon, double tolerance, MeshInsertUVPolyCurve[] inserts)
            {
                this.tolerance = tolerance;
                add(polygon.Outer, 0);
                for (int hi = 0; hi < polygon.Holes.Count; ++hi) {
                    // a hole without area that left no loop covers nothing, so no triangle can be wrong about it
                    Polygon2d hole = polygon.Holes[hi];
                    if (inserts[hi + 1].Loops.Count > 0 || Math.Abs(hole.SignedArea) > tolerance * hole.ArcLength)
                        add(polygon.Holes[hi], hi + 1);
                }
                box = polygon.Bounds;
                foreach (Vector2d v in starts)
                    box.Contain(v);
                cells = Math.Max(1, (int)Math.Sqrt(starts.Count));
                grid = new List<int>[cells * cells];
                rows = new List<int>[cells];
                seen = new int[starts.Count];
                odd = new bool[polygon.Holes.Count + 1];
                winding = new int[polygon.Holes.Count + 1];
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

            /// <summary> all three outside of the box of the rings, on one side of it </summary>
            public bool Outside(Vector2d a, Vector2d b, Vector2d c) =>
                Math.Min(a.x, Math.Min(b.x, c.x)) > box.Max.x || Math.Max(a.x, Math.Max(b.x, c.x)) < box.Min.x
                || Math.Min(a.y, Math.Min(b.y, c.y)) > box.Max.y || Math.Max(a.y, Math.Max(b.y, c.y)) < box.Min.y;

            // a triangle no higher than the tolerance has no inside to cross or to be on the wrong side with
            public bool Sliver(Vector2d a, Vector2d b, Vector2d c) =>
                Math.Abs((b - a).Cross(c - a)) <= 2 * tolerance * Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a)));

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
                    if (selected.IsSelected(tid) == false && Outside(a, b, c))
                        continue;
                    if (Sliver(a, b, c))
                        continue;
                    bool ambiguous;
                    if (Inside((a + b + c) / 3, out ambiguous) != selected.IsSelected(tid) || ambiguous)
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

            // inside the outer ring and in no hole: the parity of the crossings of a ray towards +x, per ring. Where a
            // ring's winding number says otherwise (wound twice), what is inside of it is not clear.
            public bool Inside(Vector2d p, out bool ambiguous)
            {
                ambiguous = false;
                var near = rows[row(p.y)];
                if (near == null)
                    return false;
                Array.Clear(odd, 0, odd.Length);
                Array.Clear(winding, 0, winding.Length);
                foreach (int i in near) {
                    Vector2d a = starts[i], b = ends[i];
                    if ((a.y > p.y) != (b.y > p.y) && p.x < a.x + (b.x - a.x) * ((p.y - a.y) / (b.y - a.y))) {
                        odd[rings[i]] = !odd[rings[i]];
                        winding[rings[i]] += b.y > a.y ? 1 : -1;
                    }
                }
                bool inside = odd[0];
                for (int k = 0; k < odd.Length; ++k) {
                    if ((winding[k] != 0) != odd[k])
                        ambiguous = true;
                    if (k > 0 && odd[k])
                        inside = false;
                }
                return inside;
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
