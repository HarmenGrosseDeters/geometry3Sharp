using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using g3.Clipper2;
using gs;

static partial class Program
{
    /// <summary>A mesh as plain arrays, read by the library's reader (its reading is rated separately).</summary>
    sealed class Tris
    {
        public List<Vector3d> V = new List<Vector3d>();
        public List<Index3i> T = new List<Index3i>();
        public DMesh3 Mesh()
        {
            var m = new DMesh3(MeshComponents.None);
            foreach (var p in V) m.AppendVertex(p);
            foreach (var t in T) if (m.AppendTriangle(t.a, t.b, t.c) < 0) return null;
            return m;
        }
        public double Diag()
        {
            var b = AxisAlignedBox3d.Empty;
            foreach (var p in V) b.Contain(p);
            return b.DiagonalLength;
        }
    }

    static Tris LoadTris(string path)
    {
        var m = StandardMeshReader.ReadMergedMesh(path) ?? throw new Exception("mesh not read");
        var r = new Tris();
        var map = new Dictionary<int, int>();
        foreach (int v in m.VertexIndices()) { map[v] = r.V.Count; r.V.Add(m.GetVertex(v)); }
        foreach (int t in m.TriangleIndices()) { var x = m.GetTriangle(t); r.T.Add(new Index3i(map[x.a], map[x.b], map[x.c])); }
        return r;
    }

    static Tris FromMesh(DMesh3 m)
    {
        var r = new Tris();
        var map = new Dictionary<int, int>();
        foreach (int v in m.VertexIndices()) { map[v] = r.V.Count; r.V.Add(m.GetVertex(v)); }
        foreach (int t in m.TriangleIndices()) { var x = m.GetTriangle(t); r.T.Add(new Index3i(map[x.a], map[x.b], map[x.c])); }
        return r;
    }

    static Tris CanarySphere() => FromMesh(new Sphere3Generator_NormalizedCube { EdgeVertices = 8 }.Generate().MakeDMesh());

    /// <summary>A sphere hanging 3 units up beside a small box: its lowest point is unsupported, the box stands on the plate.</summary>
    static Tris CanaryHanging()
    {
        var r = CanarySphere();
        for (int i = 0; i < r.V.Count; i++) r.V[i] += new Vector3d(0, 0, 3);
        var box = FromMesh(new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh());
        // a box with duplicated corners is welded by position
        var ids = new Dictionary<Vector3d, int>();
        var remap = box.V.Select(p => { var q = p + new Vector3d(5, 0, 0); if (!ids.TryGetValue(q, out int id)) { id = r.V.Count; r.V.Add(q); ids[q] = id; } return id; }).ToArray();
        foreach (var t in box.T) r.T.Add(new Index3i(remap[t.a], remap[t.b], remap[t.c]));
        return r;
    }

    static (bool manifold, bool closed, double volume) Topology(Tris m)
    {
        var und = new Dictionary<(int, int), int>();
        var dir = new HashSet<(int, int)>();
        bool manifold = true, oriented = true;
        foreach (var t in m.T)
            for (int k = 0; k < 3; k++) {
                int a = t[k], b = t[(k + 1) % 3];
                var key = a < b ? (a, b) : (b, a);
                und[key] = und.GetValueOrDefault(key) + 1;
                if (!dir.Add((a, b))) oriented = false;
            }
        if (und.Values.Any(c => c > 2)) manifold = false;
        double vol = 0;
        foreach (var t in m.T) vol += m.V[t.a].Dot(m.V[t.b].Cross(m.V[t.c])) / 6;
        return (manifold && oriented, und.Values.All(c => c == 2), vol);
    }

    static bool VertexManifold(Tris m)
    {
        var fan = new List<Index3i>[m.V.Count];
        foreach (var t in m.T) for (int k = 0; k < 3; k++) (fan[t[k]] ??= new List<Index3i>()).Add(t);
        for (int v = 0; v < m.V.Count; v++) {
            var f = fan[v];
            if (f == null) continue;
            var seen = new bool[f.Count];
            var stack = new Stack<int>();
            stack.Push(0); seen[0] = true;
            int n = 1;
            while (stack.Count > 0) {
                var a = f[stack.Pop()];
                for (int j = 0; j < f.Count; j++) {
                    if (seen[j]) continue;
                    var b = f[j];
                    int shared = 0;
                    for (int k = 0; k < 3; k++) if (a[k] != v && (a[k] == b.a || a[k] == b.b || a[k] == b.c)) shared++;
                    if (shared > 0) { seen[j] = true; stack.Push(j); n++; }
                }
            }
            if (n != f.Count) return false;
        }
        return true;
    }

    static double Winding(Tris m, Vector3d p)
    {
        double sum = 0;
        foreach (var t in m.T) {
            Vector3d a = m.V[t.a] - p, b = m.V[t.b] - p, c = m.V[t.c] - p;
            double la = a.Length, lb = b.Length, lc = c.Length;
            sum += 2 * Math.Atan2(a.Dot(b.Cross(c)), la * lb * lc + a.Dot(b) * lc + b.Dot(c) * la + c.Dot(a) * lb);
        }
        return sum / (4 * Math.PI);
    }

    // ---------------- overhang

    static Verdict Overhang(Tris m, int plant)
    {
        var mesh = m.Mesh();
        if (mesh == null) return Verdict.Skip("the reader's mesh cannot be rebuilt");
        var sw = Stopwatch.StartNew();
        var a = new OverhangAnalysis(mesh);
        var status = a.Compute();
        long ms = sw.ElapsedMilliseconds;
        if (status != OverhangAnalysisStatus.Success) return Verdict.Refused(ms, status + " " + a.Error);
        double minZ = m.T.SelectMany(t => new[] { m.V[t.a].z, m.V[t.b].z, m.V[t.c].z }).Min(), maxZ = m.V.Max(p => p.z);
        double tol = 1e-5 * (maxZ - minZ), cos = Math.Cos(45 * Math.PI / 180);
        var got = new HashSet<int>(a.OverhangTriangleIds);
        if (plant == 1) got.Remove(got.First());
        int missed = 0, extra = 0;
        for (int i = 0; i < m.T.Count; i++) {
            var t = m.T[i];
            Vector3d p = m.V[t.a], n = (m.V[t.b] - p).Cross(m.V[t.c] - p);
            if (n.Length == 0) continue;
            double down = -n.z / n.Length;
            double top = Math.Max(p.z, Math.Max(m.V[t.b].z, m.V[t.c].z)) - minZ;
            if (Math.Abs(down - cos) < 1e-7 || Math.Abs(top - tol) < 0.5 * tol) continue;
            bool want = down > cos && top > tol;
            if (want && !got.Contains(i)) missed++;
            if (!want && got.Contains(i)) extra++;
        }
        if (missed + extra > 0) return Verdict.Wrong(ms, $"overhang triangles: {missed} missing, {extra} too many of {m.T.Count}");

        var (manifold, closed, volume) = Topology(m);
        if (!manifold || !closed || volume <= 0) return Verdict.Right(ms, "triangles right; lowest points not judged (not a closed outward solid)");
        // flat plateaus with no lower neighbour, above the plate
        int[] parent = Enumerable.Range(0, m.V.Count).ToArray();
        int Find(int x) { while (parent[x] != x) x = parent[x] = parent[parent[x]]; return x; }
        var edges = m.T.SelectMany(t => new[] { (t.a, t.b), (t.b, t.c), (t.c, t.a) }).ToList();
        foreach (var (i, j) in edges) if (m.V[i].z == m.V[j].z) parent[Find(i)] = Find(j);
        var lower = new HashSet<int>();
        var used = new HashSet<int>();
        foreach (var (i, j) in edges) {
            used.Add(i);
            if (m.V[j].z < m.V[i].z) lower.Add(Find(i));
        }
        var reported = new HashSet<int>(a.UnsupportedMinimumVertexIds);
        double diag = m.Diag();
        int undecided = 0, checkedCount = 0, missedMin = 0, extraMin = 0, buried = 0;
        // bodies of the file: a lowest point of one body can lie inside another
        int[] body = Enumerable.Range(0, m.V.Count).ToArray();
        int Body(int x) { while (body[x] != x) x = body[x] = body[body[x]]; return x; }
        foreach (var (i, j) in edges) body[Body(i)] = Body(j);
        foreach (var plateau in used.GroupBy(Find).Where(g => !lower.Contains(g.Key))) {
            if (m.V[plateau.Key].z - minZ <= 2 * tol) continue;
            if (checkedCount >= 100) break;
            checkedCount++;
            var set = new HashSet<int>(plateau);
            // points just under the plateau: below flat triangles of it if it has any, else beside its lowest vertex
            var probes = m.T.Where(t => set.Contains(t.a) && set.Contains(t.b) && set.Contains(t.c)).Take(5).Select(t => (m.V[t.a] + m.V[t.b] + m.V[t.c]) / 3).ToList();
            if (probes.Count == 0) {
                var p = m.V[plateau.First()];
                double e = 1e-7 * diag;
                probes = new List<Vector3d> { p + new Vector3d(e, e * 0.37, 0), p + new Vector3d(-e * 0.53, e, 0), p + new Vector3d(-e, -e * 0.71, 0), p + new Vector3d(e * 0.41, -e, 0) };
            }
            var w = probes.Select(p => Winding(m, p - new Vector3d(0, 0, 1e-6 * diag))).ToList();
            bool air = w.All(x => x < 0.25), solid = w.All(x => x > 0.75);
            bool rep = set.Any(reported.Contains);
            if (air && !rep) missedMin++;
            else if (solid && rep) {
                extraMin++;
                var own = new Tris { V = m.V, T = m.T.Where(t => Body(t.a) == Body(plateau.Key)).ToList() };
                if (Winding(own, probes[0] - new Vector3d(0, 0, 1e-6 * diag)) < 0.25) buried++;
            }
            else if (!air && !solid) undecided++;
        }
        if (missedMin + extraMin > 0) return Verdict.Wrong(ms, $"unsupported lowest points: {missedMin} missing, {extraMin} on solid material (of these {buried} inside another body of the file), of {checkedCount}");
        return Verdict.Right(ms, $"triangles and {checkedCount - undecided} lowest points right ({undecided} undecided)");
    }

    // ---------------- vertex cache layout

    static double Acmr(IReadOnlyList<int> idx)
    {
        var cache = new LinkedList<int>();
        var where = new Dictionary<int, LinkedListNode<int>>();
        int miss = 0;
        foreach (int v in idx) {
            if (where.TryGetValue(v, out var n)) cache.Remove(n);
            else { miss++; n = new LinkedListNode<int>(v); where[v] = n; if (cache.Count == 32) { where.Remove(cache.Last.Value); cache.RemoveLast(); } }
            cache.AddFirst(n);
        }
        return miss / (double)(idx.Count / 3);
    }

    static string TriKey(Vector3d a, Vector3d b, Vector3d c)
    {
        string[] s = { $"{a.x:R},{a.y:R},{a.z:R}", $"{b.x:R},{b.y:R},{b.z:R}", $"{c.x:R},{c.y:R},{c.z:R}" };
        int k = 0;
        for (int i = 1; i < 3; i++) if (string.CompareOrdinal(s[i], s[k]) < 0) k = i;
        return s[k] + ";" + s[(k + 1) % 3] + ";" + s[(k + 2) % 3];
    }

    static bool SameTriangles(IEnumerable<string> a, IEnumerable<string> b) => a.OrderBy(x => x, StringComparer.Ordinal).SequenceEqual(b.OrderBy(x => x, StringComparer.Ordinal));

    static Verdict Layout(Tris m, int plant)
    {
        var mesh = m.Mesh();
        if (mesh == null) return Verdict.Skip("the reader's mesh cannot be rebuilt");
        var sw = Stopwatch.StartNew();
        var o = new MeshLayoutOptimizer(mesh);
        bool ok = o.Compute();
        long ms = sw.ElapsedMilliseconds;
        if (!ok) return Verdict.Refused(ms, o.Status + " " + o.Error);
        var r = FromMesh(o.ResultMesh);
        if (plant == 1) r.V[0] += new Vector3d(1, 0, 0);
        if (!SameTriangles(m.T.Select(t => TriKey(m.V[t.a], m.V[t.b], m.V[t.c])), r.T.Select(t => TriKey(r.V[t.a], r.V[t.b], r.V[t.c]))))
            return Verdict.Wrong(ms, "the triangles changed");
        var after = o.ResultIndices.ToList();
        if (plant == 2) (after[1], after[2]) = (after[2], after[1]);
        if (after.Count != 3 * m.T.Count || after.Any(i => i < 0 || i >= r.V.Count)) return Verdict.Wrong(ms, "the index buffer has the wrong size or range");
        var fromBuffer = Enumerable.Range(0, m.T.Count).Select(k => TriKey(r.V[after[3 * k]], r.V[after[3 * k + 1]], r.V[after[3 * k + 2]]));
        if (!SameTriangles(m.T.Select(t => TriKey(m.V[t.a], m.V[t.b], m.V[t.c])), fromBuffer)) return Verdict.Wrong(ms, "the index buffer does not draw the input triangles");
        double before = Acmr(m.T.SelectMany(t => new[] { t.a, t.b, t.c }).ToList()), now = Acmr(after);
        if (Math.Abs(now - o.AfterStats.AcmrLru) > 1e-9) return Verdict.Wrong(ms, $"stated cache misses {o.AfterStats.AcmrLru:f3}, recomputed {now:f3}");
        if (now > before + 0.02) return Verdict.Wrong(ms, $"cache misses per triangle rose from {before:f3} to {now:f3}");
        return Verdict.Right(ms, $"misses per triangle {before:f3} to {now:f3}");
    }

    // ---------------- subdivision

    static bool SamePoints(List<Vector3d> a, List<Vector3d> b, double tol, out double worst)
    {
        worst = 0;
        if (a.Count != b.Count) { worst = double.PositiveInfinity; return false; }
        (long, long, long) Cell(Vector3d p) => ((long)Math.Floor(p.x / (4 * tol)), (long)Math.Floor(p.y / (4 * tol)), (long)Math.Floor(p.z / (4 * tol)));
        var grid = new Dictionary<(long, long, long), List<Vector3d>>();
        foreach (var q in b) { var c = Cell(q); if (!grid.TryGetValue(c, out var l)) grid[c] = l = new List<Vector3d>(); l.Add(q); }
        foreach (var p in a) {
            var (x, y, z) = Cell(p);
            bool found = false;
            for (long i = x - 1; i <= x + 1 && !found; i++)
                for (long j = y - 1; j <= y + 1 && !found; j++)
                    for (long k = z - 1; k <= z + 1 && !found; k++)
                        if (grid.TryGetValue((i, j, k), out var l)) {
                            int at = l.FindIndex(q => q.Distance(p) <= tol);
                            if (at >= 0) { l.RemoveAt(at); found = true; }
                        }
            if (!found) { worst = b.Min(q => q.Distance(p)); return false; }
        }
        return true;
    }

    /// <summary>The standard rules on a polygon mesh: Loop for triangles, Catmull-Clark for any faces; boundary as a cubic B-spline.</summary>
    static List<Vector3d> Refine(List<Vector3d> v, List<int[]> faces, bool loop, out List<int[]> outFaces)
    {
        var edges = new Dictionary<(int, int), List<int>>();
        for (int f = 0; f < faces.Count; f++)
            for (int k = 0; k < faces[f].Length; k++) {
                int a = faces[f][k], b = faces[f][(k + 1) % faces[f].Length];
                var key = a < b ? (a, b) : (b, a);
                if (!edges.TryGetValue(key, out var l)) edges[key] = l = new List<int>();
                l.Add(f);
            }
        var facePoint = faces.Select(f => f.Aggregate(Vector3d.Zero, (s, i) => s + v[i]) / f.Length).ToList();
        var nbr = new List<int>[v.Count];
        var vf = new List<int>[v.Count];
        var border = new List<int>[v.Count];
        for (int i = 0; i < v.Count; i++) { nbr[i] = new List<int>(); vf[i] = new List<int>(); border[i] = new List<int>(); }
        for (int f = 0; f < faces.Count; f++) foreach (int i in faces[f]) vf[i].Add(f);
        var edgePoints = new List<Vector3d>();
        foreach (var (key, fs) in edges) {
            var (a, b) = key;
            nbr[a].Add(b); nbr[b].Add(a);
            if (fs.Count == 1) { border[a].Add(b); border[b].Add(a); edgePoints.Add((v[a] + v[b]) * 0.5); }
            else if (loop) {
                Vector3d opp = Vector3d.Zero;
                foreach (int f in fs) opp += v[faces[f].First(i => i != a && i != b)];
                edgePoints.Add((v[a] + v[b]) * 0.375 + opp * 0.125);
            } else edgePoints.Add((v[a] + v[b] + facePoint[fs[0]] + facePoint[fs[1]]) * 0.25);
        }
        var r = new List<Vector3d>();
        for (int i = 0; i < v.Count; i++) {
            int n = nbr[i].Count;
            if (n == 0) r.Add(v[i]);
            else if (border[i].Count == 2) r.Add(v[i] * 0.75 + (v[border[i][0]] + v[border[i][1]]) * 0.125);
            else if (loop) {
                double c = 0.375 + 0.25 * Math.Cos(2 * Math.PI / n), beta = n == 3 ? 3.0 / 16 : (0.625 - c * c) / n;
                r.Add(v[i] * (1 - n * beta) + nbr[i].Aggregate(Vector3d.Zero, (s, j) => s + v[j]) * beta);
            } else {
                Vector3d F = vf[i].Aggregate(Vector3d.Zero, (s, f) => s + facePoint[f]) / vf[i].Count;
                Vector3d R = nbr[i].Aggregate(Vector3d.Zero, (s, j) => s + (v[i] + v[j]) * 0.5) / n;
                r.Add((F + R * 2 + v[i] * (n - 3)) / n);
            }
        }
        var edgeIndex = new Dictionary<(int, int), int>();
        foreach (var key in edges.Keys) edgeIndex[key] = v.Count + edgeIndex.Count;
        int Mid(int a, int b) => edgeIndex[a < b ? (a, b) : (b, a)];
        r.AddRange(edgePoints);
        outFaces = new List<int[]>();
        if (loop)
            foreach (var f in faces) {
                int a = f[0], b = f[1], c = f[2], ab = Mid(a, b), bc = Mid(b, c), ca = Mid(c, a);
                outFaces.Add(new[] { a, ab, ca }); outFaces.Add(new[] { b, bc, ab }); outFaces.Add(new[] { c, ca, bc }); outFaces.Add(new[] { ab, bc, ca });
            }
        else {
            r.AddRange(facePoint);
            for (int f = 0; f < faces.Count; f++)
                for (int k = 0, n = faces[f].Length; k < n; k++)
                    outFaces.Add(new[] { faces[f][k], Mid(faces[f][k], faces[f][(k + 1) % n]), v.Count + edges.Count + f, Mid(faces[f][(k + n - 1) % n], faces[f][k]) });
        }
        return r;
    }

    /// <summary>null, or how the result differs from the standard rules applied twice: every vertex, and every face with its orientation.</summary>
    static string SameSurface(List<Vector3d> got, List<int[]> gotFaces, Tris m, bool loop, double tol)
    {
        var v = Refine(m.V, m.T.Select(t => new[] { t.a, t.b, t.c }).ToList(), loop, out var f);
        var want = Refine(v, f, loop, out var wantFaces);
        if (got.Count != want.Count) return $"{got.Count} vertices against {want.Count}";
        if (gotFaces.Count != wantFaces.Count) return $"{gotFaces.Count} faces instead of {wantFaces.Count}";
        (long, long, long) Cell(Vector3d p) => ((long)Math.Floor(p.x / (4 * tol)), (long)Math.Floor(p.y / (4 * tol)), (long)Math.Floor(p.z / (4 * tol)));
        var grid = new Dictionary<(long, long, long), List<int>>();
        for (int i = 0; i < want.Count; i++) { var c = Cell(want[i]); if (!grid.TryGetValue(c, out var l)) grid[c] = l = new List<int>(); l.Add(i); }
        var map = new int[got.Count];
        var taken = new bool[want.Count];
        for (int n = 0; n < got.Count; n++) {
            var (x, y, z) = Cell(got[n]);
            int best = -1;
            for (long i = x - 1; i <= x + 1 && best < 0; i++)
                for (long j = y - 1; j <= y + 1 && best < 0; j++)
                    for (long k = z - 1; k <= z + 1 && best < 0; k++)
                        if (grid.TryGetValue((i, j, k), out var l))
                            foreach (int w in l)
                                if (!taken[w] && want[w].Distance(got[n]) <= tol) { best = w; break; }
            if (best < 0) return "a vertex is not where the rules put it";
            map[n] = best; taken[best] = true;
        }
        static string Key(int[] face)
        {
            int k = Array.IndexOf(face, face.Min());
            return string.Join(",", face.Skip(k).Concat(face.Take(k)));
        }
        var a = gotFaces.Select(face => Key(face.Select(i => map[i]).ToArray())).OrderBy(s => s, StringComparer.Ordinal);
        return a.SequenceEqual(wantFaces.Select(Key).OrderBy(s => s, StringComparer.Ordinal)) ? null : "the faces connect other vertices or turn the other way";
    }

    static Verdict Loop(Tris m, int plant)
    {
        var mesh = m.Mesh();
        if (mesh == null) return Verdict.Skip("the reader's mesh cannot be rebuilt");
        var sw = Stopwatch.StartNew();
        var s = new LoopSubdivision(mesh) { Levels = 2 };
        bool ok = s.Compute();
        long ms = sw.ElapsedMilliseconds;
        if (!ok) return Verdict.Refused(ms, s.Status + " " + s.Error);
        if (!Topology(m).manifold || !VertexManifold(m)) return Verdict.Skip("non-manifold input accepted; no unique right answer");
        var r = FromMesh(s.Result);
        if (plant == 1) r.V[0] += new Vector3d(m.Diag() * 1e-3, 0, 0);
        var resultFaces = r.T.Select(t => new[] { t.a, t.b, t.c }).ToList();
        if (plant == 2) resultFaces[0] = new[] { resultFaces[0][0], resultFaces[0][2], resultFaces[0][1] };
        string why = SameSurface(r.V, resultFaces, m, true, 1e-9 * m.Diag());
        if (why != null) return Verdict.Wrong(ms, why);
        var rt = Topology(r);
        if (!rt.manifold || rt.closed != Topology(m).closed) return Verdict.Wrong(ms, "topology changed");
        return Verdict.Right(ms, $"{m.T.Count} triangles");
    }

    static Verdict Catmull(Tris m, int plant)
    {
        var poly = new DPolyMesh();
        foreach (var p in m.V) poly.AppendVertex(p);
        foreach (var t in m.T) poly.AppendFace(new[] { t.a, t.b, t.c });
        var sw = Stopwatch.StartNew();
        var s = new CatmullClarkSubdivision(poly) { Levels = 2 };
        bool ok = s.Compute();
        long ms = sw.ElapsedMilliseconds;
        if (!ok) return Verdict.Refused(ms, s.Status + " " + s.Error);
        if (!Topology(m).manifold || !VertexManifold(m)) return Verdict.Skip("non-manifold input accepted; no unique right answer");
        var got = Enumerable.Range(0, s.Result.VertexCount).Select(s.Result.GetVertex).ToList();
        if (plant == 1) got[0] += new Vector3d(m.Diag() * 1e-3, 0, 0);
        var resultFaces = Enumerable.Range(0, s.Result.FaceCount).Select(s.Result.GetFace).ToList();
        if (plant == 2) Array.Reverse(resultFaces[0]);
        string why = SameSurface(got, resultFaces, m, false, 1e-9 * m.Diag());
        if (why != null) return Verdict.Wrong(ms, why);
        return Verdict.Right(ms, $"{m.T.Count} faces");
    }

    // ---------------- Godot mesh data (the part that runs without the engine)

    static Verdict GodotData(Tris m, int plant)
    {
        var mesh = m.Mesh();
        if (mesh == null) return Verdict.Skip("the reader's mesh cannot be rebuilt");
        var sw = Stopwatch.StartNew();
        GodotMeshData d;
        DMesh3 back;
        try {
            d = GodotMeshData.FromDMesh3(mesh);
            back = d.ToDMesh3(new GodotMeshImportOptions { WeldVertices = false });
        } catch (Exception e) {
            return Verdict.Refused(sw.ElapsedMilliseconds, e.GetType().Name + " " + e.Message);
        }
        long ms = sw.ElapsedMilliseconds;
        Vector3d F(Vector3d p) => new Vector3d((float)p.x, (float)p.y, (float)p.z);
        var want = m.T.Select(t => TriKey(F(m.V[t.a]), F(m.V[t.b]), F(m.V[t.c]))).ToList();
        var b = FromMesh(back);
        if (plant == 1) { var t = b.T[0]; b.T[0] = new Index3i(t.a, t.c, t.b); }
        if (!SameTriangles(want, b.T.Select(t => TriKey(b.V[t.a], b.V[t.b], b.V[t.c])))) return Verdict.Wrong(ms, "triangles differ after the round trip");
        // the buffers themselves must be clockwise, Godot's front face
        var cw = d.Surfaces.SelectMany(s => Enumerable.Range(0, s.Indices.Length / 3).Select(k => {
            Vector3d P(int i) { var v = s.Vertices[s.Indices[3 * k + i]]; return new Vector3d(v.X, v.Y, v.Z); }
            return TriKey(P(0), P(2), P(1));
        })).ToList();
        if (!SameTriangles(want, cw)) return Verdict.Wrong(ms, "buffers are not the clockwise triangles of the input");
        return Verdict.Right(ms, $"{m.T.Count} triangles");
    }

    // ---------------- nesting of part outlines

    /// <summary>Closed loops of the cross section near mid height; null where the section does not close.</summary>
    static GeneralPolygon2d Outline(Tris m)
    {
        var box = AxisAlignedBox3d.Empty;
        foreach (var p in m.V) box.Contain(p);
        foreach (double at in new[] { 0.5017, 0.3013, 0.7011, 0.1019 }) {
            double z = box.Min.z + at * box.Height;
            var next = new Dictionary<(int, int), (int, int)>();
            var pt = new Dictionary<(int, int), Vector2d>();
            bool bad = false;
            foreach (var t in m.T) {
                (int, int) from = default, to = default;
                int found = 0;
                for (int k = 0; k < 3; k++) {
                    int a = t[k], b = t[(k + 1) % 3];
                    bool ua = m.V[a].z > z, ub = m.V[b].z > z;
                    if (ua == ub) continue;
                    var key = a < b ? (a, b) : (b, a);
                    Vector3d p = m.V[key.Item1], q = m.V[key.Item2], x = p + (q - p) * ((z - p.z) / (q.z - p.z));
                    pt[key] = new Vector2d(x.x, x.y);
                    if (ua) from = key; else to = key;
                    found++;
                }
                if (found == 2 && !next.TryAdd(from, to)) bad = true;
            }
            if (bad || next.Count == 0) continue;
            var loops = new List<Polygon2d>();
            while (next.Count > 0 && !bad) {
                var start = next.Keys.First();
                var cur = start;
                var loop = new List<Vector2d>();
                do {
                    loop.Add(pt[cur]);
                    if (!next.Remove(cur, out var n)) { bad = true; break; }
                    cur = n;
                } while (cur != start);
                if (loop.Count >= 3) loops.Add(new Polygon2d(loop));
            }
            if (bad || loops.Count == 0) continue;
            var outer = loops.OrderByDescending(l => Math.Abs(l.SignedArea)).First();
            var size = outer.GetBounds();
            if (Math.Abs(outer.SignedArea) < 1e-6 * size.MaxDim * size.MaxDim || SelfCrosses(outer)) continue;
            var g = new GeneralPolygon2d(outer);
            foreach (var h in loops.Where(l => l != outer && InPolygon(outer, l[0]) && !SelfCrosses(l)).OrderByDescending(l => Math.Abs(l.SignedArea)).Take(8)) {
                if (h.SignedArea * outer.SignedArea > 0) h.Reverse();
                try { g.AddHole(h, true, false); } catch (Exception) { }
            }
            return g;
        }
        return null;
    }

    static bool SegmentsCross(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
    {
        double o1 = (b - a).DotPerp(c - a), o2 = (b - a).DotPerp(d - a), o3 = (d - c).DotPerp(a - c), o4 = (d - c).DotPerp(b - c);
        return o1 * o2 < 0 && o3 * o4 < 0;
    }

    static bool SelfCrosses(Polygon2d p)
    {
        int n = p.VertexCount;
        if (n > 3000) return true;
        for (int i = 0; i < n; i++)
            for (int j = i + 2; j < n; j++)
                if (SegmentsCross(p[i], p[(i + 1) % n], p[j], p[(j + 1) % n])) return true;
        return false;
    }

    static bool InPolygon(Polygon2d p, Vector2d q)
    {
        bool inside = false;
        for (int i = 0, j = p.VertexCount - 1; i < p.VertexCount; j = i++)
            if (p[i].y > q.y != p[j].y > q.y && q.x < p[i].x + (p[j].x - p[i].x) * (q.y - p[i].y) / (p[j].y - p[i].y)) inside = !inside;
        return inside;
    }

    static double PointSegment(Vector2d p, Vector2d a, Vector2d b)
    {
        var d = b - a;
        double l = d.LengthSquared, t = l > 0 ? Math.Clamp((p - a).Dot(d) / l, 0, 1) : 0;
        return p.Distance(a + d * t);
    }

    static bool InSolid(GeneralPolygon2d g, Vector2d p) => InPolygon(g.Outer, p) && !g.Holes.Any(h => InPolygon(h, p));

    /// <summary>null, or how two placed parts break the spacing.</summary>
    static string TooClose(GeneralPolygon2d a, GeneralPolygon2d b, double spacing)
    {
        var ba = a.Outer.GetBounds(); var bb = b.Outer.GetBounds();
        if (ba.Min.x > bb.Max.x + spacing || bb.Min.x > ba.Max.x + spacing || ba.Min.y > bb.Max.y + spacing || bb.Min.y > ba.Max.y + spacing) return null;
        var la = a.Holes.Prepend(a.Outer).ToList(); var lb = b.Holes.Prepend(b.Outer).ToList();
        double min = double.MaxValue;
        foreach (var x in la) for (int i = 0; i < x.VertexCount; i++)
            foreach (var y in lb) for (int j = 0; j < y.VertexCount; j++) {
                Vector2d p = x[i], q = x[(i + 1) % x.VertexCount], r = y[j], s = y[(j + 1) % y.VertexCount];
                if (SegmentsCross(p, q, r, s)) return "outlines cross";
                min = Math.Min(min, Math.Min(Math.Min(PointSegment(p, r, s), PointSegment(q, r, s)), Math.Min(PointSegment(r, p, q), PointSegment(s, p, q))));
            }
        if (InSolid(a, b.Outer[0]) || InSolid(b, a.Outer[0])) return "one part lies in the material of another";
        return min < spacing - 1e-4 ? $"distance {min:g4} below the asked {spacing}" : null;
    }

    static double AreaOf(GeneralPolygon2d g) => Math.Abs(g.Outer.SignedArea) - g.Holes.Sum(h => Math.Abs(h.SignedArea));

    static Verdict Nesting(List<Tris> meshes, int plant)
    {
        var parts = new List<GeneralPolygon2d>();
        var rnd = new Random(meshes.Sum(m => m.T.Count));
        foreach (var m in meshes) {
            var g = Outline(m);
            if (g == null) continue;
            var b = g.Outer.GetBounds();
            double scale = (25 + 35 * rnd.NextDouble()) / b.MaxDim;   // large enough that a set needs several sheets
            Polygon2d Move(Polygon2d p) => new Polygon2d(p.Vertices.Select(v => (v - b.Min) * scale).ToArray());
            var r = new GeneralPolygon2d(Move(g.Outer));
            foreach (var h in g.Holes) { try { r.AddHole(Move(h), true, false); } catch (Exception) { } }
            parts.Add(r);
        }
        if (parts.Count < 3) return Verdict.Skip("fewer than 3 outlines");
        var options = new Nesting2dOptions { PartSpacing = 1, Margin = 2 };
        var sw = Stopwatch.StartNew();
        var res = new Nesting2d().Pack(parts, options);
        long ms = sw.ElapsedMilliseconds;
        if (!res.Ok && res.Placements.Count == 0) return Verdict.Refused(ms, res.Status + " " + res.Error);
        foreach (var p in res.Placements) {
            double a = p.RotationDegrees * Math.PI / 180, c = Math.Cos(a), q = Math.Sin(a);
            Vector2d shift = p.Translation + (plant == 2 ? new Vector2d(1, 0) : Vector2d.Zero);
            var moved = parts[p.PartIndex].Outer.Vertices.Select(v => new Vector2d(c * v.x - q * v.y, q * v.x + c * v.y) + shift).ToList();
            var there = p.PlacedPolygon.Outer.Vertices.ToList();
            // the placed outline may drop vertices in the middle of a straight edge: compare with the edges, not the corners
            double Off(List<Vector2d> from, List<Vector2d> to) => from.Max(v => Enumerable.Range(0, to.Count).Min(k => PointSegment(v, to[k], to[(k + 1) % to.Count])));
            double off = Math.Max(Off(moved, there), Off(there, moved));
            if (off > 1e-3) return Verdict.Wrong(ms, $"rotation and translation do not give the placed outline (off by {off:g3})");
        }
        var placed = res.Placements.Select(p => (p.PartIndex, p.SheetIndex, Poly: p.PlacedPolygon)).ToList();
        if (plant == 1) placed[1] = (placed[1].PartIndex, placed[0].SheetIndex, placed[0].Poly);
        var all = placed.Select(p => p.PartIndex).Concat(res.UnplacedPartIndices).OrderBy(x => x).ToList();
        if (!all.SequenceEqual(Enumerable.Range(0, parts.Count))) return Verdict.Wrong(ms, "a part is missing or placed twice");
        foreach (var p in placed) {
            var b = p.Poly.Outer.GetBounds();
            if (b.Min.x < options.Margin - 1e-4 || b.Min.y < options.Margin - 1e-4 || b.Max.x > options.SheetWidth - options.Margin + 1e-4 || b.Max.y > options.SheetHeight - options.Margin + 1e-4)
                return Verdict.Wrong(ms, "a part crosses the margin of its sheet");
            if (Math.Abs(AreaOf(p.Poly) - AreaOf(parts[p.PartIndex])) > 1e-5 * AreaOf(parts[p.PartIndex]) + 1e-3) return Verdict.Wrong(ms, "a placed part has another area than the input");
        }
        for (int i = 0; i < placed.Count; i++)
            for (int j = i + 1; j < placed.Count; j++)
                if (placed[i].SheetIndex == placed[j].SheetIndex) {
                    string why = TooClose(placed[i].Poly, placed[j].Poly, options.PartSpacing);
                    if (why != null) return Verdict.Wrong(ms, why);
                }
        double fill = placed.Sum(p => AreaOf(p.Poly)) / (res.Sheets.Count * options.SheetWidth * options.SheetHeight);
        string d = $"{parts.Count} parts, {res.Sheets.Count} sheets, filled {fill:p0}";
        return res.UnplacedPartIndices.Count > 0 ? Verdict.Refused(ms, d + $", {res.UnplacedPartIndices.Count} unplaced") : Verdict.Right(ms, d);
    }
}
