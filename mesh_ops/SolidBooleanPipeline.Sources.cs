// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        /// <summary>
        /// Experimental. When true (default false), Compute() fills <see cref="Sources"/>. The result is the same mesh
        /// either way.
        /// </summary>
        public bool TrackSources = false;

        /// <summary>
        /// Experimental. Per triangle of Result, the triangles of <see cref="Inputs"/> it comes from (see
        /// <see cref="SourceMap"/>), or null unless <see cref="TrackSources"/> is true and Compute() returned a Result.
        /// <see cref="SourceKind.On"/> is checked against the inputs as passed, also where the boolean ran on a snapped or
        /// repaired copy. A triangle that the reduction or a later step changed is On only if one input triangle holds it
        /// within <see cref="SourceMap.Tolerance"/>, and <see cref="SourceKind.Carried"/> otherwise. A triangle of a repaired
        /// copy that no input triangle holds (a fill, a moved triangle) is <see cref="SourceKind.Unknown"/>, and so is every
        /// triangle of a batched union (<see cref="BatchUnion"/>).
        /// </summary>
        public SourceMap Sources { get; private set; }

        // for tests: how often the last map searched an input for a triangle that neither its id nor its corners named
        internal int SourceSearchesForTests;

        // Inputs as the caller passed them, while Compute() runs with TrackSources
        List<DMesh3> callerInputs;

        sealed class SourceSnapshot
        {
            public Index3i[] Triangles;      // per triangle id (-1: unused)
            public Vector3d[] Vertices;      // per vertex id
        }

        static SourceSnapshot snapshotEdits(DMesh3 mesh)
        {
            var s = new SourceSnapshot { Triangles = new Index3i[mesh.MaxTriangleID], Vertices = new Vector3d[mesh.MaxVertexID] };
            for (int tid = 0; tid < s.Triangles.Length; ++tid)
                s.Triangles[tid] = mesh.IsTriangle(tid) ? mesh.GetTriangle(tid) : new Index3i(-1, -1, -1);
            for (int vid = 0; vid < s.Vertices.Length; ++vid)
                if (mesh.IsVertex(vid))
                    s.Vertices[vid] = mesh.GetVertex(vid);
            return s;
        }

        // Sources of result in terms of the caller's inputs. booleanMap: of the boolean's mesh, in terms of used (null: not
        // known). before: that mesh before the edits. result is the compact copy of reducedFrom, which the edits made of it.
        SourceMap pipelineSources(SourceMap booleanMap, List<DMesh3> used, List<int> active, SourceSnapshot before, DMesh3 reducedFrom, DMesh3 result)
        {
            var match = new SourceMatch(callerInputs, used, active, booleanMap, grid);
            var builder = new SourceMap.Builder(result.MaxTriangleID);

            // the triangle of reducedFrom behind each triangle of result (the compact copy keeps their order). The edits only
            // remove triangles and move vertices, so an id of reducedFrom still means the triangle it had in the snapshot
            var oldOf = new List<int>(result.TriangleCount);
            foreach (int tid in reducedFrom.TriangleIndices())
                oldOf.Add(tid);

            var changed = new bool[result.MaxTriangleID];
            var vertices = new HashSet<int>();
            var corners = new Vector3d[3];
            for (int tid = 0; tid < result.MaxTriangleID; ++tid) {
                if (result.IsTriangle(tid) == false || tid >= oldOf.Count)
                    continue;
                result.GetTriVertices(tid, ref corners[0], ref corners[1], ref corners[2]);
                if (unchanged(before, oldOf[tid], corners))
                    continue;
                changed[tid] = true;
                Index3i tv = reducedFrom.GetTriangle(oldOf[tid]);
                vertices.Add(tv.a);
                vertices.Add(tv.b);
                vertices.Add(tv.c);
            }
            // the triangles that had one of those vertices before the edits
            var atVertex = new Dictionary<int, List<int>>();
            for (int b = 0; vertices.Count > 0 && b < before.Triangles.Length; ++b) {
                if (before.Triangles[b].a < 0)
                    continue;
                for (int k = 0; k < 3; ++k) {
                    int v = before.Triangles[b][k];
                    if (vertices.Contains(v) == false)
                        continue;
                    List<int> at;
                    if (atVertex.TryGetValue(v, out at) == false)
                        atVertex[v] = at = new List<int>();
                    at.Add(b);
                }
            }

            var list = new List<TriangleProvenance>();
            var candidates = new List<TriangleProvenance>();
            var seen = new HashSet<TriangleProvenance>();
            for (int tid = 0; tid < result.MaxTriangleID; ++tid) {
                if (result.IsTriangle(tid) == false)
                    continue;
                list.Clear();
                SourceKind kind = SourceKind.Unknown;
                if (tid < oldOf.Count) {
                    int old = oldOf[tid];
                    kind = match.Of(old, list);
                    if (changed[tid]) {
                        // (the sources it had and those around its vertices; On only where one of them holds it)
                        candidates.Clear();
                        seen.Clear();
                        foreach (TriangleProvenance p in list)
                            if (seen.Add(p))
                                candidates.Add(p);
                        Index3i tv = reducedFrom.GetTriangle(old);
                        var around = new List<TriangleProvenance>();
                        for (int k = 0; k < 3; ++k) {
                            List<int> at;
                            if (atVertex.TryGetValue(tv[k], out at) == false)
                                continue;
                            foreach (int b in at) {
                                around.Clear();
                                match.Of(b, around);
                                foreach (TriangleProvenance p in around)
                                    if (seen.Add(p))
                                        candidates.Add(p);
                            }
                        }
                        result.GetTriVertices(tid, ref corners[0], ref corners[1], ref corners[2]);
                        TriangleProvenance best;
                        double distance;
                        bool on = ExactMeshBoolean.best_source(match.Inputs, candidates, corners, match.Tolerance, out best, out distance);
                        list.Clear();
                        if (on) {
                            kind = SourceKind.On;
                            list.Add(best);
                        } else if (kind != SourceKind.Unknown && best.IsValid) {
                            kind = SourceKind.Carried;
                            list.Add(best);
                        } else
                            kind = SourceKind.Unknown;
                    }
                }
                builder.Add(tid, kind, list);
            }
            SourceSearchesForTests = match.Searches;
            return builder.Build(match.Tolerance);
        }

        // whether a triangle of the snapshot has exactly these corners, in the same turn
        static bool unchanged(SourceSnapshot before, int tid, Vector3d[] corners)
        {
            if (tid >= before.Triangles.Length || before.Triangles[tid].a < 0)
                return false;
            Index3i f = before.Triangles[tid];
            for (int r = 0; r < 3; ++r)
                if (before.Vertices[f[r]].Equals(corners[0]) && before.Vertices[f[(r + 1) % 3]].Equals(corners[1])
                    && before.Vertices[f[(r + 2) % 3]].Equals(corners[2]))
                    return true;
            return false;
        }

        // The boolean's sources, which are triangles of the meshes it got, as triangles of the caller's inputs: each such
        // triangle is matched to an input triangle that holds its corners within the rounding of the coordinates and of InputGrid
        sealed class SourceMatch
        {
            public readonly DMesh3[] Inputs;
            // every On triangle of the boolean's mesh lies on the matched input triangles within this distance
            public readonly double Tolerance;
            public int Searches;
            readonly List<DMesh3> used;
            readonly List<int> active;
            readonly SourceMap map;
            readonly double bound;
            readonly Dictionary<TriangleProvenance, TriangleProvenance> matched = new Dictionary<TriangleProvenance, TriangleProvenance>();
            readonly TriangleBoxTree[] trees;
            readonly int[][] treeTriangles;
            // per input, the triangles by their corner positions: first[key] is the lowest id, next[id] the next one or -1
            readonly Dictionary<Vector3d, int>[] points;
            readonly Dictionary<Index3i, int>[] first;
            readonly int[][] next;

            public SourceMatch(List<DMesh3> inputs, List<DMesh3> used, List<int> active, SourceMap map, double grid)
            {
                Inputs = inputs.ToArray();
                this.used = used;
                this.active = active;
                this.map = map;
                trees = new TriangleBoxTree[Inputs.Length];
                treeTriangles = new int[Inputs.Length][];
                points = new Dictionary<Vector3d, int>[Inputs.Length];
                first = new Dictionary<Index3i, int>[Inputs.Length];
                next = new int[Inputs.Length][];
                double size = 0;
                foreach (DMesh3 m in Inputs)
                    foreach (int v in m.VertexIndices()) {
                        Vector3d p = m.GetVertex(v);
                        size = Math.Max(size, Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))));
                    }
                // (InputGrid moves a vertex by at most half a step along each axis)
                bound = size * Math.Pow(2, -48) + (grid > 0 ? grid : 0);
                bool same = true;
                for (int k = 0; k < used.Count; ++k)
                    same &= ReferenceEquals(used[k], Inputs[active[k]]);
                Tolerance = map == null ? bound : map.Tolerance + (same ? 0 : bound);
            }

            // the kind and the input triangles of triangle tid of the boolean's mesh
            public SourceKind Of(int tid, List<TriangleProvenance> list)
            {
                list.Clear();
                if (map == null)
                    return SourceKind.Unknown;
                for (int i = 0; i < map.SourceCount(tid); ++i) {
                    TriangleProvenance p = map.Source(tid, i);
                    TriangleProvenance q = find(p.MeshIndex, p.SourceTriangle);
                    // (one part unmatched: the union of the rest says nothing about this triangle)
                    if (q.IsValid == false) {
                        list.Clear();
                        return SourceKind.Unknown;
                    }
                    q.Reversed = q.Reversed != p.Reversed;
                    if (!list.Contains(q))
                        list.Add(q);
                }
                list.Sort(ExactMeshBoolean.compare_prov);
                return map.Kind(tid);
            }

            // triangle t of mesh k of the boolean as an input triangle (Reversed: turned the other way), or None
            TriangleProvenance find(int k, int t)
            {
                var key = new TriangleProvenance { MeshIndex = k, SourceTriangle = t };
                TriangleProvenance found;
                if (matched.TryGetValue(key, out found))
                    return found;
                found = TriangleProvenance.None;
                int input = active[k];
                DMesh3 mesh = used[k], given = Inputs[input];
                if (ReferenceEquals(mesh, given)) {
                    found = new TriangleProvenance { MeshIndex = input, SourceTriangle = t };
                } else {
                    var c = new Vector3d[3];
                    mesh.GetTriVertices(t, ref c[0], ref c[1], ref c[2]);
                    var candidates = new List<TriangleProvenance>();
                    // (the same id first: snapping and a repair that only adds triangles keep it)
                    if (given.IsTriangle(t))
                        candidates.Add(new TriangleProvenance { MeshIndex = input, SourceTriangle = t });
                    TriangleProvenance best;
                    double distance;
                    bool on = ExactMeshBoolean.best_source(Inputs, candidates, c, bound, out best, out distance);
                    // (a repair renumbers the triangles it keeps. The same id may then be another triangle, or a reversed copy
                    // of a face that the input also has the right way round)
                    if (!on || turned(best, c)) {
                        int sameId = candidates.Count;
                        sameCorners(input, c, candidates);
                        // (no triangle has exactly these corners: search for the ones that hold them)
                        if (candidates.Count == sameId) {
                            ++Searches;
                            near(input, c, candidates);
                        }
                        if (!ExactMeshBoolean.best_source(Inputs, candidates, c, bound, out best, out distance))
                            best = TriangleProvenance.None;
                    }
                    if (best.IsValid) {
                        found = best;
                        found.Reversed = turned(best, c);
                    }
                }
                matched[key] = found;
                return found;
            }

            // whether the input triangle faces the other way than the corners
            bool turned(TriangleProvenance p, Vector3d[] c)
            {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, d = Vector3d.Zero;
                Inputs[p.MeshIndex].GetTriVertices(p.SourceTriangle, ref a, ref b, ref d);
                return ExactMeshBoolean.scaled_cross(c[1] - c[0], c[2] - c[0]).Dot(ExactMeshBoolean.scaled_cross(b - a, d - a)) < 0;
            }

            // the triangles of an input with these corner positions, in any order
            void sameCorners(int input, Vector3d[] c, List<TriangleProvenance> candidates)
            {
                DMesh3 m = Inputs[input];
                if (first[input] == null) {
                    var at = points[input] = new Dictionary<Vector3d, int>(m.VertexCount);
                    var head = first[input] = new Dictionary<Index3i, int>(m.TriangleCount);
                    next[input] = new int[m.MaxTriangleID];
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, d = Vector3d.Zero;
                    for (int t = m.MaxTriangleID - 1; t >= 0; --t) {
                        if (m.IsTriangle(t) == false)
                            continue;
                        m.GetTriVertices(t, ref a, ref b, ref d);
                        Index3i key = sortedIds(pointId(at, a), pointId(at, b), pointId(at, d));
                        int after;
                        next[input][t] = head.TryGetValue(key, out after) ? after : -1;
                        head[key] = t;
                    }
                }
                int i, j, k, tid;
                if (points[input].TryGetValue(c[0], out i) && points[input].TryGetValue(c[1], out j) && points[input].TryGetValue(c[2], out k)
                    && first[input].TryGetValue(sortedIds(i, j, k), out tid))
                    for (; tid >= 0; tid = next[input][tid])
                        candidates.Add(new TriangleProvenance { MeshIndex = input, SourceTriangle = tid });
            }

            static int pointId(Dictionary<Vector3d, int> at, Vector3d p)
            {
                int id;
                if (at.TryGetValue(p, out id) == false)
                    at[p] = id = at.Count;
                return id;
            }

            static Index3i sortedIds(int a, int b, int c)
            {
                return new Index3i(Math.Min(a, Math.Min(b, c)), Math.Max(Math.Min(a, b), Math.Min(Math.Max(a, b), c)), Math.Max(a, Math.Max(b, c)));
            }

            // the triangles of an input near the corners
            void near(int input, Vector3d[] c, List<TriangleProvenance> candidates)
            {
                DMesh3 m = Inputs[input];
                if (trees[input] == null) {
                    var ids = new List<int>(m.TriangleCount);
                    var boxes = new List<AxisAlignedBox3d>(m.TriangleCount);
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, d = Vector3d.Zero;
                    foreach (int t in m.TriangleIndices()) {
                        m.GetTriVertices(t, ref a, ref b, ref d);
                        var box = new AxisAlignedBox3d(a);
                        box.Contain(b);
                        box.Contain(d);
                        ids.Add(t);
                        boxes.Add(box);
                    }
                    treeTriangles[input] = ids.ToArray();
                    trees[input] = new TriangleBoxTree(boxes);
                }
                var query = new AxisAlignedBox3d(c[0]);
                query.Contain(c[1]);
                query.Contain(c[2]);
                var hits = new List<int>();
                trees[input].Query(new AxisAlignedBox3d(query.Min.x - bound, query.Min.y - bound, query.Min.z - bound,
                    query.Max.x + bound, query.Max.y + bound, query.Max.z + bound), hits);
                foreach (int h in hits)
                    candidates.Add(new TriangleProvenance { MeshIndex = input, SourceTriangle = treeTriangles[input][h] });
            }
        }
    }
}
