using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using g3;

namespace Net48ProfileHarness
{
    /// <summary>
    /// Standalone port of the core workload in tests/geometry3Sharp.Tests/DMesh3PropertyTests.cs
    /// (without xUnit), preserving the exact seeds, commands, topology checks, and snapshot checks.
    /// </summary>
    static class DMeshPropertyWork
    {
        static readonly int[] Seeds = { 7, 29, 101, 503, 1709, 4093, 8191, 65537 };
        static readonly int[] ClosedSeeds = { 7, 101, 1709, 8191 };
        static readonly string[] Fixtures = { "empty", "isolated", "triangle", "grid", "box" };
        static readonly Vector3d Bary = new Vector3d(0.5, 0.25, 0.25);
        const int Steps = 160;
        const int TriangleCap = 256;

        enum Op
        {
            AppendVertex, Disconnected, Attach, Move, Attributes, Split, Flip, Collapse, Poke,
            RemoveTriangle, RemoveIsolated, RemoveVertex, Compact, Rebuild, Restore
        }

        static readonly Op[] AllOps = (Op[])Enum.GetValues(typeof(Op));
        static readonly Op[] ClosedOps = { Op.Move, Op.Attributes, Op.Split, Op.Flip, Op.Collapse, Op.Poke, Op.Compact, Op.Rebuild, Op.Restore };

        sealed class Command
        {
            public Op Kind;
            public int A = -1, B = -1, Group;
            public bool Flag;
            public Vector3d Position, Position1, Position2;
        }

        struct Vertex
        {
            public Vector3d P;
            public Vector3f N, C;
            public Vector2f UV;
        }

        struct Face
        {
            public Index3i V;
            public int Group;
            public Face(Index3i v, int group) { V = v; Group = group; }
            public string Key => Oriented(V) + " g" + Group;
        }

        sealed class Snapshot
        {
            public readonly Dictionary<int, Vertex> Vertices = new Dictionary<int, Vertex>();
            public readonly Dictionary<int, Face> Faces = new Dictionary<int, Face>();
            public readonly Dictionary<int, Index4i> Edges = new Dictionary<int, Index4i>();
            public readonly bool Normals, Colors, UVs, Groups;

            public Snapshot(DMesh3 mesh)
            {
                Normals = mesh.HasVertexNormals;
                Colors = mesh.HasVertexColors;
                UVs = mesh.HasVertexUVs;
                Groups = mesh.HasTriangleGroups;
                foreach (int v in mesh.VertexIndices())
                {
                    Vertices.Add(v, new Vertex
                    {
                        P = mesh.GetVertex(v),
                        N = Normals ? mesh.GetVertexNormal(v) : Vector3f.Zero,
                        C = Colors ? mesh.GetVertexColor(v) : Vector3f.Zero,
                        UV = UVs ? mesh.GetVertexUV(v) : Vector2f.Zero
                    });
                }
                foreach (int t in mesh.TriangleIndices())
                    Faces.Add(t, new Face(mesh.GetTriangle(t), Groups ? mesh.GetTriangleGroup(t) : -1));
                foreach (int e in mesh.EdgeIndices())
                    Edges.Add(e, mesh.GetEdge(e));
            }
        }

        sealed class State
        {
            public readonly DMesh3 Mesh;
            public readonly bool Closed;
            public int StepsRun;
            public int OkCount;
            public State(DMesh3 mesh, bool closed = false) { Mesh = mesh; Closed = closed; }
        }

        static void Check(bool cond, string message)
        {
            if (!cond)
                throw new InvalidOperationException("DMeshPropertyWork invariant failed: " + message);
        }

        static Index2i Pair(int a, int b) => a < b ? new Index2i(a, b) : new Index2i(b, a);
        static bool Has(Index3i t, int v) => t.a == v || t.b == v || t.c == v;
        static IEnumerable<int> Corners(Index3i t) { yield return t.a; yield return t.b; yield return t.c; }
        static IEnumerable<Index2i> Sides(Index3i t) { yield return Pair(t.a, t.b); yield return Pair(t.b, t.c); yield return Pair(t.c, t.a); }

        static string Oriented(Index3i t)
        {
            int j = t.a < t.b && t.a < t.c ? 0 : (t.b < t.c ? 1 : 2);
            return t[j] + "," + t[(j + 1) % 3] + "," + t[(j + 2) % 3];
        }

        static int Other(Index3i t, int a, int b) => Corners(t).Single(v => v != a && v != b);
        static int[] Sorted(IEnumerable<int> ids) => ids.OrderBy(i => i).ToArray();

        static Dictionary<int, List<Index3i>> Stars(IEnumerable<Index3i> triangles)
        {
            var stars = new Dictionary<int, List<Index3i>>();
            foreach (Index3i t in triangles)
            {
                foreach (int v in Corners(t))
                {
                    if (!stars.TryGetValue(v, out List<Index3i> star))
                        stars.Add(v, star = new List<Index3i>());
                    star.Add(t);
                }
            }
            return stars;
        }

        static bool SingleFan(int v, List<Index3i> star)
        {
            var reached = new HashSet<int> { 0 };
            var todo = new Stack<int>();
            todo.Push(0);
            while (todo.Count > 0)
            {
                Index3i t = star[todo.Pop()];
                for (int i = 0; i < star.Count; ++i)
                {
                    if (!reached.Contains(i) && Corners(t).Any(w => w != v && Has(star[i], w)))
                    {
                        reached.Add(i);
                        todo.Push(i);
                    }
                }
            }
            return reached.Count == star.Count;
        }

        static bool Manifold(List<Index3i> triangles)
        {
            var uses = new Dictionary<Index2i, int>();
            foreach (Index3i t in triangles)
            {
                foreach (Index2i side in Sides(t))
                {
                    uses.TryGetValue(side, out int n);
                    if (n == 2) return false;
                    uses[side] = n + 1;
                }
            }
            return Stars(triangles).All(s => SingleFan(s.Key, s.Value));
        }

        static bool LinkCondition(List<Index3i> triangles, int a, int b)
        {
            const int dummy = -2;
            var uses = new Dictionary<Index2i, int>();
            foreach (Index3i t in triangles)
            {
                foreach (Index2i side in Sides(t))
                {
                    uses.TryGetValue(side, out int n);
                    uses[side] = n + 1;
                }
            }
            List<Index3i> closed = triangles.Concat(uses.Where(u => u.Value == 1).Select(u => new Index3i(u.Key.a, u.Key.b, dummy))).ToList();
            var linkA = new HashSet<int>();
            var linkB = new HashSet<int>();
            var linkAB = new HashSet<int>();
            var edgesA = new HashSet<Index2i>();
            var edgesB = new HashSet<Index2i>();
            foreach (Index3i t in closed)
            {
                bool hasA = Has(t, a), hasB = Has(t, b);
                if (hasA && hasB) linkAB.Add(Other(t, a, b));
                if (hasA)
                {
                    int[] o = Corners(t).Where(v => v != a).ToArray();
                    linkA.UnionWith(o);
                    edgesA.Add(Pair(o[0], o[1]));
                }
                if (hasB)
                {
                    int[] o = Corners(t).Where(v => v != b).ToArray();
                    linkB.UnionWith(o);
                    edgesB.Add(Pair(o[0], o[1]));
                }
            }
            linkA.IntersectWith(linkB);
            return linkA.SetEquals(linkAB) && !edgesA.Overlaps(edgesB);
        }

        static void CheckTopology(DMesh3 m)
        {
            Check(m.CheckValidity(false, FailMode.ReturnOnly), "CheckValidity");
            var s = new Snapshot(m);
            Check(s.Vertices.Count == m.VertexCount, "VertexCount");
            Check(s.Faces.Count == m.TriangleCount, "TriangleCount");
            Check(s.Edges.Count == m.EdgeCount, "EdgeCount");
            var incidence = new Dictionary<Index2i, List<int>>();
            foreach (var face in s.Faces)
            {
                foreach (Index2i side in Sides(face.Value.V))
                {
                    if (!incidence.TryGetValue(side, out List<int> ts))
                        incidence.Add(side, ts = new List<int>());
                    ts.Add(face.Key);
                }
            }
            Check(incidence.Count == m.EdgeCount, "incidence count");
            var neighbours = s.Vertices.Keys.ToDictionary(v => v, v => new List<int>());
            var vertexEdges = s.Vertices.Keys.ToDictionary(v => v, v => new List<int>());
            foreach (var edge in s.Edges)
            {
                Index4i e = edge.Value;
                Check(incidence.TryGetValue(Pair(e.a, e.b), out List<int> expected), "edge without a triangle");
                Check(expected.Count <= 2, "edge in more than two triangles");
                Check(Sorted(expected).SequenceEqual(Sorted(new[] { e.c, e.d }.Where(t => t >= 0))), "edge tris");
                Check(e.c >= 0, "first edge triangle");
                Check((expected.Count == 1) == m.IsBoundaryEdge(edge.Key), "boundary edge");
                Check(edge.Key == m.FindEdge(e.a, e.b), "FindEdge ab");
                Check(edge.Key == m.FindEdge(e.b, e.a), "FindEdge ba");
                neighbours[e.a].Add(e.b);
                neighbours[e.b].Add(e.a);
                vertexEdges[e.a].Add(edge.Key);
                vertexEdges[e.b].Add(edge.Key);
                if (expected.Count == 2)
                {
                    Index3i t0 = s.Faces[expected[0]].V, t1 = s.Faces[expected[1]].V;
                    int d0 = Enumerable.Range(0, 3).Single(j => Pair(t0[j], t0[(j + 1) % 3]) == Pair(e.a, e.b));
                    int d1 = Enumerable.Range(0, 3).Single(j => Pair(t1[j], t1[(j + 1) % 3]) == Pair(e.a, e.b));
                    Check(t0[d0] == t1[(d1 + 1) % 3], "shared edge orientation");
                }
            }
            foreach (var face in s.Faces)
            {
                Index3i t = face.Value.V, te = m.GetTriEdges(face.Key);
                for (int j = 0; j < 3; ++j)
                {
                    Check(s.Vertices.ContainsKey(t[j]), "triangle on dead vertex");
                    Index2i ev = m.GetEdgeV(te[j]);
                    Check(Pair(t[j], t[(j + 1) % 3]) == Pair(ev.a, ev.b), "tri edge verts");
                }
            }
            var stars = Stars(s.Faces.Values.Select(f => f.V));
            var starIds = s.Vertices.Keys.ToDictionary(v => v, v => new List<int>());
            foreach (var face in s.Faces)
                foreach (int v in Corners(face.Value.V))
                    starIds[v].Add(face.Key);
            foreach (var vertex in s.Vertices)
            {
                int v = vertex.Key;
                Check(vertex.Value.P.IsFinite, "finite position");
                Check(Sorted(starIds[v]).SequenceEqual(Sorted(m.VtxTrianglesItr(v))), "VtxTrianglesItr");
                var oriented = new List<int>();
                Check(m.GetVtxTriangles(v, oriented, true) == MeshResult.Ok, "GetVtxTriangles");
                Check(Sorted(starIds[v]).SequenceEqual(Sorted(oriented)), "GetVtxTriangles set");
                Check(Sorted(vertexEdges[v]).SequenceEqual(Sorted(m.VtxEdgesItr(v))), "VtxEdgesItr");
                Check(Sorted(neighbours[v]).SequenceEqual(Sorted(m.VtxVerticesItr(v))), "VtxVerticesItr");
                Check(starIds[v].Count == m.GetVtxTriangleCount(v), "GetVtxTriangleCount");
                if (stars.TryGetValue(v, out List<Index3i> star))
                    Check(SingleFan(v, star), "bowtie vertex " + v);
            }
            bool closed = s.Faces.Count > 0 && incidence.Values.All(ts => ts.Count == 2);
            Check(closed == m.IsClosed(), "IsClosed");
            Check(closed == m.CachedIsClosed, "CachedIsClosed");
            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            foreach (var v in s.Vertices.Values)
                bounds.Contain(v.P);
            Check(bounds.Min == m.CachedBounds.Min && bounds.Max == m.CachedBounds.Max, "CachedBounds");
        }

        static void CheckClosed(DMesh3 m)
        {
            Check(m.IsClosed(), "closed mesh stays closed");
            Check(m.VertexCount - m.EdgeCount + m.TriangleCount == 2, "Euler characteristic");
            var reached = new HashSet<int> { m.VertexIndices().Min() };
            var todo = new Stack<int>(reached);
            while (todo.Count > 0)
                foreach (int next in m.VtxVerticesItr(todo.Pop()))
                    if (reached.Add(next))
                        todo.Push(next);
            Check(m.VertexCount == reached.Count, "connected closed mesh");
        }

        static Vertex Attributes(Vector3d p, int tag)
        {
            int k = 1 + tag % 23;
            return new Vertex
            {
                P = p,
                N = new Vector3f(k, k + 1, k + 2).Normalized,
                C = new Vector3f(k / 32f, (k + 1) / 32f, (k + 2) / 32f),
                UV = new Vector2f(k / 16f, -k / 32f)
            };
        }

        static int Add(DMesh3 mesh, Vertex v) => mesh.AppendVertex(new NewVertexInfo
        {
            v = v.P, n = v.N, c = v.C, uv = v.UV,
            bHaveN = true, bHaveC = true, bHaveUV = true
        });

        static DMesh3 Fixture(string name, bool attributes = true)
        {
            var m = new DMesh3(attributes, attributes, attributes, attributes);
            if (name == "isolated")
            {
                Add(m, Attributes(Vector3d.Zero, 1));
                Add(m, Attributes(new Vector3d(2, 3, 4), 2));
            }
            else if (name == "triangle")
            {
                m.AppendTriangle(
                    Add(m, Attributes(Vector3d.Zero, 1)),
                    Add(m, Attributes(Vector3d.AxisX, 2)),
                    Add(m, Attributes(Vector3d.AxisY, 3)), 17);
            }
            else if (name == "grid")
            {
                const int n = 3;
                for (int y = 0; y <= n; ++y)
                    for (int x = 0; x <= n; ++x)
                        Add(m, Attributes(new Vector3d(x, y, 0), m.MaxVertexID));
                for (int y = 0; y < n; ++y)
                    for (int x = 0; x < n; ++x)
                    {
                        int a = y * (n + 1) + x, b = a + 1, c = a + n + 1, d = c + 1;
                        m.AppendTriangle(a, b, d, 10 + y * n + x);
                        m.AppendTriangle(a, d, c, 40 + y * n + x);
                    }
            }
            else if (name == "box")
            {
                for (int k = 0; k < 8; ++k)
                    Add(m, Attributes(new Vector3d((k + 1) / 2 % 2, k / 2 % 2, k / 4), k + 1));
                int[][] faces =
                {
                    new[] { 0, 2, 1 }, new[] { 0, 3, 2 }, new[] { 4, 5, 6 }, new[] { 4, 6, 7 },
                    new[] { 0, 1, 5 }, new[] { 0, 5, 4 }, new[] { 1, 2, 6 }, new[] { 1, 6, 5 },
                    new[] { 2, 3, 7 }, new[] { 2, 7, 6 }, new[] { 3, 0, 4 }, new[] { 3, 4, 7 }
                };
                for (int j = 0; j < faces.Length; ++j)
                    m.AppendTriangle(faces[j][0], faces[j][1], faces[j][2], 80 + j);
            }
            return m;
        }

        static Vertex Weighted(Vertex a, Vertex b, Vertex c, Vector3d w)
        {
            return new Vertex
            {
                P = w.x * a.P + w.y * b.P + w.z * c.P,
                N = new Vector3f(
                    w.x * a.N.x + w.y * b.N.x + w.z * c.N.x,
                    w.x * a.N.y + w.y * b.N.y + w.z * c.N.y,
                    w.x * a.N.z + w.y * b.N.z + w.z * c.N.z).Normalized,
                C = new Vector3f(
                    w.x * a.C.x + w.y * b.C.x + w.z * c.C.x,
                    w.x * a.C.y + w.y * b.C.y + w.z * c.C.y,
                    w.x * a.C.z + w.y * b.C.z + w.z * c.C.z),
                UV = new Vector2f(
                    w.x * a.UV.x + w.y * b.UV.x + w.z * c.UV.x,
                    w.x * a.UV.y + w.y * b.UV.y + w.z * c.UV.y)
            };
        }

        static void SameSnapshot(Snapshot expected, DMesh3 mesh)
        {
            var actual = new Snapshot(mesh);
            Check(expected.Normals == actual.Normals && expected.Colors == actual.Colors &&
                  expected.UVs == actual.UVs && expected.Groups == actual.Groups, "channel flags");
            Check(Sorted(expected.Vertices.Keys).SequenceEqual(Sorted(actual.Vertices.Keys)), "snapshot verts");
            Check(Sorted(expected.Faces.Keys).SequenceEqual(Sorted(actual.Faces.Keys)), "snapshot faces");
            Check(Sorted(expected.Edges.Keys).SequenceEqual(Sorted(actual.Edges.Keys)), "snapshot edges");
            foreach (var t in expected.Faces)
                Check(t.Value.Key == actual.Faces[t.Key].Key, "snapshot face key");
            foreach (var e in expected.Edges)
                Check(e.Value == actual.Edges[e.Key], "snapshot edge value");
        }

        static void Apply(State state, Command c)
        {
            DMesh3 m = state.Mesh;
            state.StepsRun++;
            var before = new Snapshot(m);
            var vertices = new Dictionary<int, Vertex>(before.Vertices);
            List<Face> faces = before.Faces.Values.ToList();
            int noGroup(int g) => before.Groups ? g : -1;
            int a = c.A, b = c.B;
            bool ok = true;
            bool? possible = true;
            bool keepsIDs = true;
            switch (c.Kind)
            {
                case Op.AppendVertex:
                {
                    Vertex value = Attributes(c.Position, c.Group);
                    vertices.Add(Add(m, value), value);
                    break;
                }
                case Op.Disconnected:
                {
                    Vector3d[] points = { c.Position, c.Position1, c.Position2 };
                    int[] ids = new int[3];
                    for (int j = 0; j < 3; ++j)
                    {
                        Vertex value = Attributes(points[j], c.Group + j);
                        ids[j] = Add(m, value);
                        vertices.Add(ids[j], value);
                    }
                    Check(m.AppendTriangle(ids[0], ids[1], ids[2], c.Group) >= 0, "separate triangle");
                    faces.Add(new Face(new Index3i(ids[0], ids[1], ids[2]), noGroup(c.Group)));
                    break;
                }
                case Op.Attach:
                {
                    Vertex value = Attributes(c.Position, c.Group);
                    int v = Add(m, value);
                    vertices.Add(v, value);
                    possible = faces.Count(f => Sides(f.V).Contains(Pair(a, b))) == 1;
                    int t = m.AppendTriangle(b, a, v, c.Group);
                    ok = t >= 0;
                    if (!ok) Check(t == DMesh3.NonManifoldID, "NonManifoldID");
                    else faces.Add(new Face(new Index3i(b, a, v), noGroup(c.Group)));
                    break;
                }
                case Op.Move:
                {
                    m.SetVertex(a, c.Position);
                    Vertex value = vertices[a];
                    value.P = c.Position;
                    vertices[a] = value;
                    break;
                }
                case Op.Attributes:
                {
                    Vertex value = Attributes(vertices[a].P, c.Group);
                    if (m.HasVertexNormals) m.SetVertexNormal(a, value.N);
                    if (m.HasVertexColors) m.SetVertexColor(a, value.C);
                    if (m.HasVertexUVs) m.SetVertexUV(a, value.UV);
                    vertices[a] = value;
                    if (b >= 0 && m.HasTriangleGroups)
                    {
                        Face face = before.Faces[b];
                        faces[faces.FindIndex(f => f.Key == face.Key)] = new Face(face.V, c.Group);
                        m.SetTriangleGroup(b, c.Group);
                    }
                    break;
                }
                case Op.Split:
                {
                    Index4i e = before.Edges[a];
                    ok = m.SplitEdge(a, out DMesh3.EdgeSplitInfo info, 0.5) == MeshResult.Ok;
                    if (!ok) break;
                    vertices.Add(info.vNew, Weighted(vertices[e.a], vertices[e.b], default(Vertex), new Vector3d(0.5, 0.5, 0)));
                    var split = new List<Face>();
                    foreach (Face f in faces)
                    {
                        if (!Has(f.V, e.a) || !Has(f.V, e.b)) { split.Add(f); continue; }
                        int j = Enumerable.Range(0, 3).Single(i => Pair(f.V[i], f.V[(i + 1) % 3]) == Pair(e.a, e.b));
                        int x = f.V[j], y = f.V[(j + 1) % 3], z = f.V[(j + 2) % 3];
                        split.Add(new Face(new Index3i(x, info.vNew, z), f.Group));
                        split.Add(new Face(new Index3i(info.vNew, y, z), f.Group));
                    }
                    faces = split;
                    break;
                }
                case Op.Flip:
                {
                    Index4i e = before.Edges[a];
                    possible = false;
                    if (e.d >= 0)
                    {
                        Index3i t0 = before.Faces[e.c].V, t1 = before.Faces[e.d].V;
                        int v0 = Other(t0, e.a, e.b), v1 = Other(t1, e.a, e.b);
                        possible = !faces.Any(f => Has(f.V, v0) && Has(f.V, v1));
                    }
                    ok = m.FlipEdge(a, out DMesh3.EdgeFlipInfo _) == MeshResult.Ok;
                    if (ok && possible == true)
                    {
                        Index3i t0 = before.Faces[e.c].V, t1 = before.Faces[e.d].V;
                        int j = Enumerable.Range(0, 3).Single(i => Pair(t0[i], t0[(i + 1) % 3]) == Pair(e.a, e.b));
                        int x = t0[j], y = t0[(j + 1) % 3], v0 = t0[(j + 2) % 3], v1 = Other(t1, x, y);
                        faces = faces.Where(f => !Has(f.V, x) || !Has(f.V, y)).ToList();
                        faces.Add(new Face(new Index3i(v0, v1, y), before.Faces[e.c].Group));
                        faces.Add(new Face(new Index3i(v1, v0, x), before.Faces[e.d].Group));
                    }
                    break;
                }
                case Op.Collapse:
                {
                    List<Face> next = faces.Where(f => !Has(f.V, a) || !Has(f.V, b)).Select(f =>
                    {
                        Index3i t = f.V;
                        for (int j = 0; j < 3; ++j) if (t[j] == b) t[j] = a;
                        return new Face(t, f.Group);
                    }).ToList();
                    possible = LinkCondition(faces.Select(f => f.V).ToList(), a, b);
                    ok = m.CollapseEdge(a, b, out DMesh3.EdgeCollapseInfo _) == MeshResult.Ok;
                    if (ok) { faces = next; vertices.Remove(b); }
                    break;
                }
                case Op.Poke:
                {
                    Face f = before.Faces[a];
                    ok = m.PokeTriangle(a, Bary, out DMesh3.PokeTriangleInfo info) == MeshResult.Ok;
                    if (!ok) break;
                    vertices.Add(info.new_vid, Weighted(vertices[f.V.a], vertices[f.V.b], vertices[f.V.c], Bary));
                    faces.RemoveAt(faces.FindIndex(g => g.Key == f.Key));
                    faces.Add(new Face(new Index3i(f.V.a, f.V.b, info.new_vid), f.Group));
                    faces.Add(new Face(new Index3i(f.V.b, f.V.c, info.new_vid), f.Group));
                    faces.Add(new Face(new Index3i(f.V.c, f.V.a, info.new_vid), f.Group));
                    break;
                }
                case Op.RemoveTriangle:
                {
                    Face f = before.Faces[a];
                    List<Face> next = faces.Where(g => g.Key != f.Key).ToList();
                    possible = Manifold(next.Select(g => g.V).ToList());
                    ok = m.RemoveTriangle(a, c.Flag, true) == MeshResult.Ok;
                    if (ok)
                    {
                        faces = next;
                        if (c.Flag)
                            foreach (int v in Corners(f.V))
                                if (!faces.Any(g => Has(g.V, v)))
                                    vertices.Remove(v);
                    }
                    break;
                }
                case Op.RemoveIsolated:
                {
                    ok = m.RemoveVertex(a, false, true) == MeshResult.Ok;
                    if (ok) vertices.Remove(a);
                    break;
                }
                case Op.RemoveVertex:
                {
                    possible = null;
                    List<Face> next = faces.Where(f => !Has(f.V, a)).ToList();
                    ok = m.RemoveVertex(a, true, true) == MeshResult.Ok;
                    if (ok)
                    {
                        Check(Manifold(next.Select(f => f.V).ToList()), "RemoveVertex bowtie");
                        faces = next;
                        vertices.Remove(a);
                    }
                    break;
                }
                case Op.Compact:
                {
                    DMesh3.CompactInfo info = m.CompactInPlace(true);
                    Check(m.IsCompact, "compact");
                    var mapped = new Dictionary<int, Vertex>();
                    foreach (var v in vertices) mapped.Add(info.MapV[v.Key], v.Value);
                    vertices = mapped;
                    faces = faces.Select(f => new Face(new Index3i(info.MapV[f.V.a], info.MapV[f.V.b], info.MapV[f.V.c]), f.Group)).ToList();
                    keepsIDs = false;
                    break;
                }
                case Op.Rebuild:
                {
                    m.RebuildFromEdgeRefcounts();
                    SameSnapshot(before, m);
                    break;
                }
                case Op.Restore:
                {
                    using (var stream = new MemoryStream())
                    {
                        using (var writer = new BinaryWriter(stream, System.Text.Encoding.UTF8, true))
                            gSerialization.Store(m, writer);
                        stream.Position = 0;
                        using (var reader = new BinaryReader(stream))
                            gSerialization.Restore(m, reader);
                    }
                    SameSnapshot(before, m);
                    break;
                }
            }
            if (ok) state.OkCount++;
            if (possible.HasValue) Check(possible.Value == ok, c.Kind + " possible vs ok");
            CheckTopology(m);
            if (keepsIDs && faces.Count > 0)
                Check(m.TriangleCount == faces.Count, "keepsIDs tri count");
            if (state.Closed) CheckClosed(m);
        }

        static Command Choose(DMesh3 m, Random random, int index, Op[] ops, Op atCap)
        {
            Op op = m.TriangleCount >= TriangleCap ? atCap : ops[random.Next(ops.Length)];
            int[] vertices = Sorted(m.VertexIndices()), triangles = Sorted(m.TriangleIndices()), edges = Sorted(m.EdgeIndices());
            int Pick(int[] ids) => ids[random.Next(ids.Length)];
            var c = new Command
            {
                Kind = op,
                Group = 100 + index,
                Flag = random.Next(2) == 0,
                Position = new Vector3d(64 + index * 2, random.Next(-8, 9) / 4.0, random.Next(-8, 9) / 4.0)
            };
            c.Position1 = c.Position + Vector3d.AxisX;
            c.Position2 = c.Position + Vector3d.AxisY;
            switch (op)
            {
                case Op.AppendVertex:
                case Op.Disconnected:
                case Op.Compact:
                case Op.Rebuild:
                case Op.Restore:
                    return c;
                case Op.Attach:
                case Op.Split:
                case Op.Flip:
                case Op.Collapse:
                    if (edges.Length == 0) break;
                    c.A = Pick(edges);
                    if (op == Op.Collapse)
                    {
                        Index2i ev = m.GetEdgeV(c.A);
                        c.A = c.Flag ? ev.a : ev.b;
                        c.B = c.Flag ? ev.b : ev.a;
                    }
                    else if (op == Op.Attach)
                    {
                        Index2i ev = m.GetEdgeV(c.A);
                        Index3i t = m.GetTriangle(m.GetEdgeT(c.A).a);
                        int j = Enumerable.Range(0, 3).Single(i => Pair(t[i], t[(i + 1) % 3]) == Pair(ev.a, ev.b));
                        c.A = t[j];
                        c.B = t[(j + 1) % 3];
                    }
                    return c;
                case Op.Move:
                case Op.Attributes:
                    if (vertices.Length == 0) break;
                    c.A = Pick(vertices);
                    c.B = triangles.Length > 0 ? Pick(triangles) : -1;
                    if (op == Op.Move)
                        c.Position = m.GetVertex(c.A) + new Vector3d(random.Next(-2, 3) / 16.0, random.Next(-2, 3) / 16.0, random.Next(-2, 3) / 16.0);
                    return c;
                case Op.Poke:
                case Op.RemoveTriangle:
                    if (triangles.Length == 0) break;
                    c.A = Pick(triangles);
                    return c;
                case Op.RemoveVertex:
                    if (vertices.Length == 0) break;
                    c.A = Pick(vertices);
                    return c;
                case Op.RemoveIsolated:
                    int[] isolated = vertices.Where(v => m.GetVtxEdgeCount(v) == 0).ToArray();
                    if (isolated.Length == 0) break;
                    c.A = Pick(isolated);
                    return c;
            }
            c.Kind = Op.Disconnected;
            return c;
        }

        static ulong HashMesh(ulong h, DMesh3 m)
        {
            h = Program.Mix(h, (ulong)m.VertexCount);
            h = Program.Mix(h, (ulong)m.TriangleCount);
            h = Program.Mix(h, (ulong)m.EdgeCount);
            foreach (int v in Sorted(m.VertexIndices()))
            {
                Vector3d p = m.GetVertex(v);
                h = Program.Mix(h, (ulong)v);
                h = Program.Mix(h, (ulong)BitConverter.DoubleToInt64Bits(p.x));
                h = Program.Mix(h, (ulong)BitConverter.DoubleToInt64Bits(p.y));
                h = Program.Mix(h, (ulong)BitConverter.DoubleToInt64Bits(p.z));
            }
            foreach (int t in Sorted(m.TriangleIndices()))
            {
                Index3i tv = m.GetTriangle(t);
                h = Program.Mix(h, (ulong)t);
                h = Program.Mix(h, (ulong)tv.a);
                h = Program.Mix(h, (ulong)tv.b);
                h = Program.Mix(h, (ulong)tv.c);
            }
            return h;
        }

        public static string RunOpenSuite()
        {
            ulong h = Program.FnvOffset;
            int totalOk = 0;
            foreach (string fixture in Fixtures)
            {
                for (int i = 0; i < Seeds.Length; ++i)
                {
                    DMesh3 mesh = Fixture(fixture, i % 2 == 0);
                    var state = new State(mesh, closed: false);
                    CheckTopology(mesh);
                    var random = new Random(Seeds[i]);
                    for (int j = 0; j < Steps; ++j)
                        Apply(state, Choose(mesh, random, j, AllOps, Op.RemoveTriangle));
                    totalOk += state.OkCount;
                    h = Program.Mix(h, (ulong)state.OkCount);
                    h = HashMesh(h, mesh);
                }
            }
            return string.Format(CultureInfo.InvariantCulture, "open:ok={0}:h={1:X16}", totalOk, h);
        }

        public static string RunClosedSuite()
        {
            ulong h = Program.FnvOffset;
            int totalOk = 0;
            foreach (int seed in ClosedSeeds)
            {
                DMesh3 mesh = Fixture("box", attributes: true);
                var state = new State(mesh, closed: true);
                CheckTopology(mesh);
                var random = new Random(seed);
                for (int j = 0; j < Steps; ++j)
                    Apply(state, Choose(mesh, random, j, ClosedOps, Op.Collapse));
                totalOk += state.OkCount;
                h = Program.Mix(h, (ulong)state.OkCount);
                h = HashMesh(h, mesh);
            }
            return string.Format(CultureInfo.InvariantCulture, "closed:ok={0}:h={1:X16}", totalOk, h);
        }
    }
}
