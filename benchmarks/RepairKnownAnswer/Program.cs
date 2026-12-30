// Damage with a known answer for the check of repair results (#3248): an intact closed model is damaged so that the original stays the only right answer, and a
// repair result is measured against the original. The check under test sees only the damaged file; nothing of its code or limits is used here.
//   intact <mesh file> <out.g3ar>                 writes the model if it is a sound solid, says why not otherwise
//   make <kind> <seed> <orig.g3ar> <other.g3ar> <damaged.g3ar> <truth.g3ar>
//   fault <kind> <size> <seed> <truth.g3ar> <result.g3ar>
//   truth <truth.g3ar> <result.g3ar>              prints how far the result is from the truth
using g3;
using gs;
using System.Globalization;

static class Program
{
    const double Tol = 0.005;       // of the object's diagonal

    static int Main(string[] a)
    {
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        switch (a[0]) {
            case "intact": return Intact(a[1], a[2]);
            case "make": return Make(a[1], int.Parse(a[2]), Read(a[3]), a[4] == "-" ? null : Read(a[4]), a[5], a[6]);
            case "fault": return MakeFault(a[1], double.Parse(a[2]), int.Parse(a[3]), Read(a[4]), a[5]);
            case "truth": return Truth(Read(a[1]), Read(a[2]));
        }
        return 2;
    }

    static int Intact(string file, string to)
    {
        DMesh3 m = StandardMeshReader.ReadMergedMesh(file);
        if (m == null || m.TriangleCount == 0) { Console.WriteLine("no mesh"); return 1; }
        var weld = new MergeCoincidentEdges(m);       // (STL stores every triangle alone)
        weld.Apply();
        m = new DMesh3(m, true);
        string why = Fault(m, true);
        if (why == null && MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x <= 0) why = "inside out";
        if (why == null && (m.TriangleCount < 300 || m.TriangleCount > 20000)) why = "size " + m.TriangleCount;
        if (why == null) Write(to, m);
        Console.WriteLine(why ?? $"intact {m.TriangleCount} triangles, {Counts(m)}");
        return why == null ? 0 : 1;
    }

    static int Make(string kind, int seed, DMesh3 m, DMesh3 other, string damaged, string truth)
    {
        var r = new Random(seed);
        AxisAlignedBox3d box = m.GetBounds();
        double diag = box.Diagonal.Length;
        DMesh3 file = new DMesh3(m), good = m;
        switch (kind) {
            case "none": break;
            case "rims": file = Cut(m, r, false); break;                             // two open parts whose rims have other points
            case "rims_turned": file = Cut(m, r, true); break;                       // ... one of them inside out
            case "turned": foreach (int t in Patch(m, r, 0.10)) file.ReverseTriOrientation(t); break;
            case "twice": Append(file, Part(m, Patch(m, r, 0.20))); break;
            case "twice_shifted": Append(file, Part(m, Patch(m, r, 0.20), 0.001 * diag)); break;
            case "crossing": case "far_small": {                                     // two bodies that overlap; a small one far away
                var o = new DMesh3(other);
                AxisAlignedBox3d b = o.GetBounds();
                bool far = kind == "far_small";
                double s = (far ? 0.02 : 0.6) * diag / b.Diagonal.Length;
                Vector3d to = far ? box.Center + new Vector3d(1.5 * diag, 0.3 * diag, 0) : Inner(m, r).p + new Vector3d(0.013, 0.007, 0.011) * diag;
                MeshTransforms.Translate(o, -b.Center); MeshTransforms.Scale(o, s); MeshTransforms.Translate(o, to);
                Append(file, o);
                good = far ? file : Must(SolidOps.Union(m, o), "union");
                break;
            }
            case "hollow_rims": case "hollow_unclear": {                             // a hollow space, and rims elsewhere; the same with a wall that runs like the outer one
                var (p, d) = Inner(m, r);
                DMesh3 wall = Ball(p, 0.7 * d, 2);
                if (kind == "hollow_rims") wall.ReverseOrientation();
                file = kind == "hollow_rims" ? Cut(m, r, false) : file;
                Append(file, wall);
                good = new DMesh3(m);
                if (kind == "hollow_unclear") wall.ReverseOrientation();             // (truth here: hollow. The file does not say it.)
                Append(good, wall);
                break;
            }
            case "scope100": case "scope500": file = Scope(false, kind == "scope100" ? 100 : 500); good = Scope(true, kind == "scope100" ? 100 : 500); break;
            default: return 2;
        }
        Write(damaged, file); Write(truth, good);
        Console.WriteLine($"{kind} {file.TriangleCount} triangles; truth {(Fault(good, true) ?? "sound")}, {Counts(good)}");
        return 0;
    }

    static int MakeFault(string kind, double size, int seed, DMesh3 good, string to)
    {
        var r = new Random(seed);
        double diag = good.GetBounds().Diagonal.Length;
        DMesh3 x;
        if (kind == "filled") {
            x = new DMesh3(good);
            foreach (int[] c in Shells(good)) if (Volume(good, c) < 0) foreach (int t in c) x.RemoveTriangle(t);
        } else if (kind == "body_lost") {
            x = new DMesh3(good);
            foreach (int t in Shells(good).OrderBy(c => Size(good, c)).First()) x.RemoveTriangle(t);
        } else {                                      // bite, bump: a ball at a random place of the surface is taken away or added; its diameter is the size
            int[] t = good.TriangleIndices().ToArray();
            double[] sum = new double[t.Length]; double s = 0;
            for (int i = 0; i < t.Length; ++i) sum[i] = s += good.GetTriArea(t[i]);
            int k = Math.Min(t.Length - 1, Math.Max(0, ~Array.BinarySearch(sum, r.NextDouble() * s)));
            DMesh3 ball = Ball(good.GetTriCentroid(t[k]) + new Vector3d(1, 2, 3) * 1e-5 * diag, 0.5 * size * diag, 2);
            x = Must(kind == "bite" ? SolidOps.Difference(good, ball) : SolidOps.Union(good, ball), kind);
        }
        x = new DMesh3(x, true);
        Write(to, x);
        Console.WriteLine($"{kind} {size} {(Fault(x, true) ?? "sound")}, {Counts(x)}");
        return 0;
    }

    static string Fault(DMesh3 m, bool crossings) { string s = MeshRobustRepair.NotCleanReason(m, crossings); return string.IsNullOrEmpty(s) ? null : s; }

    // ---- the true answer

    static int Truth(DMesh3 good, DMesh3 res)
    {
        List<AxisAlignedBox3d> objects = Objects(good);
        DMeshAABBTree3 tg = new DMeshAABBTree3(good, true), tr = new DMeshAABBTree3(res, true);
        double lost = Places(good, tr, objects), added = Places(res, tg, objects), space = 0;
        foreach (AxisAlignedBox3d o in objects) space = Math.Max(space, Space(o, tg, tr));
        var h = new MeshHausdorffDistance(good, res) { RelativeTolerance = 1e-5 };
        bool done = h.Compute();
        double diag = good.GetBounds().Diagonal.Length;
        Console.WriteLine($"{{\"objects\":{objects.Count},\"lost\":{lost:F5},\"added\":{added:F5},\"space\":{space:F5},\"hausdorff\":{(done ? h.UpperBound / diag : -1):F6},\"counts\":\"{Counts(good)}\",\"counts_result\":\"{Counts(res)}\"}}");
        return 0;
    }

    // boxes of the bodies, joined where they overlap
    static List<AxisAlignedBox3d> Objects(DMesh3 m)
    {
        List<AxisAlignedBox3d> l = Shells(m).Select(c => { var b = AxisAlignedBox3d.Empty; foreach (int t in c) b.Contain(m.GetTriBounds(t)); return b; }).ToList();
        for (bool again = true; again;) {
            again = false;
            for (int i = 0; i < l.Count && !again; ++i)
                for (int j = i + 1; j < l.Count && !again; ++j)
                    if (l[i].Intersects(l[j])) { AxisAlignedBox3d b = l[i]; b.Contain(l[j]); l[i] = b; l.RemoveAt(j); again = true; }
        }
        return l;
    }

    static AxisAlignedBox3d Of(List<AxisAlignedBox3d> objects, Vector3d p) => objects.OrderBy(o => o.DistanceSquared(p)).ThenBy(o => o.Diagonal.Length).First();

    // size of the largest connected place of `from` farther than the tolerance from the other surface, as a share of its object
    static double Places(DMesh3 from, DMeshAABBTree3 to, List<AxisAlignedBox3d> objects)
    {
        var far = new List<(Vector3d p, double r, double d)>();
        var stack = new Stack<Triangle3d>();
        foreach (int t in from.TriangleIndices()) {
            var q = new Triangle3d(); from.GetTriVertices(t, ref q.V0, ref q.V1, ref q.V2);
            double d = Of(objects, q.PointAt(1 / 3.0, 1 / 3.0, 1 / 3.0)).Diagonal.Length, tol = Tol * d;
            stack.Push(q);
            while (stack.Count > 0) {
                q = stack.Pop();
                Vector3d c = (q.V0 + q.V1 + q.V2) / 3;
                double r = Math.Sqrt(Math.Max(q.V0.DistanceSquared(c), Math.Max(q.V1.DistanceSquared(c), q.V2.DistanceSquared(c))));
                to.FindNearestTriangle(c, out double d2); double dist = Math.Sqrt(d2);
                if (dist + r <= tol) continue;
                if (r <= 0.25 * tol || (dist - r > tol && r <= tol)) { if (dist > tol) far.Add((c, r, d)); continue; }
                double a = q.V0.DistanceSquared(q.V1), b = q.V1.DistanceSquared(q.V2), e = q.V2.DistanceSquared(q.V0);
                if (b >= a && b >= e) q = new Triangle3d(q.V1, q.V2, q.V0); else if (e >= a) q = new Triangle3d(q.V2, q.V0, q.V1);
                Vector3d mid = (q.V0 + q.V1) * 0.5;
                stack.Push(new Triangle3d(q.V0, mid, q.V2)); stack.Push(new Triangle3d(mid, q.V1, q.V2));
            }
        }
        double best = 0;
        foreach (var group in far.GroupBy(f => f.d)) {
            var p = group.ToList(); double cell = 2.01 * Tol * group.Key;
            var grid = new Dictionary<Vector3i, List<int>>();
            Vector3i Key(Vector3d v) => new Vector3i((int)Math.Floor(v.x / cell), (int)Math.Floor(v.y / cell), (int)Math.Floor(v.z / cell));
            for (int i = 0; i < p.Count; ++i) { if (!grid.TryGetValue(Key(p[i].p), out var l)) grid[Key(p[i].p)] = l = new List<int>(); l.Add(i); }
            var seen = new bool[p.Count];
            for (int i = 0; i < p.Count; ++i) {
                if (seen[i]) continue;
                var todo = new Queue<int>(); todo.Enqueue(i); seen[i] = true; var b = AxisAlignedBox3d.Empty;
                while (todo.Count > 0) {
                    int k = todo.Dequeue(); b.Contain(p[k].p - p[k].r * Vector3d.One); b.Contain(p[k].p + p[k].r * Vector3d.One);
                    Vector3i c = Key(p[k].p);
                    for (int x = -1; x <= 1; ++x) for (int y = -1; y <= 1; ++y) for (int z = -1; z <= 1; ++z)
                        if (grid.TryGetValue(new Vector3i(c.x + x, c.y + y, c.z + z), out var l))
                            for (int q = l.Count - 1; q >= 0; --q) {
                                int j = l[q];
                                if (seen[j]) { l.RemoveAt(q); continue; }
                                double reach = p[k].r + p[j].r;
                                if (p[k].p.DistanceSquared(p[j].p) <= reach * reach) { seen[j] = true; todo.Enqueue(j); l.RemoveAt(q); }
                            }
                }
                best = Math.Max(best, b.Diagonal.Length / group.Key);
            }
        }
        return best;
    }

    // size of the largest connected space that is solid in one and empty in the other, on a grid of 1/80 of the object, points nearer to the true surface than the tolerance left out
    static double Space(AxisAlignedBox3d o, DMeshAABBTree3 tg, DMeshAABBTree3 tr)
    {
        double d = o.Diagonal.Length, h = d / 80;
        AxisAlignedBox3d b = o; b.Expand(2 * h);
        int nx = (int)(b.Width / h) + 1, ny = (int)(b.Height / h) + 1, nz = (int)(b.Depth / h) + 1;
        tg.FastWindingNumber(o.Center); tr.FastWindingNumber(o.Center);
        var diff = new bool[nx * ny * nz];
        Parallel.For(0, diff.Length, i => {
            Vector3d p = b.Min + h * new Vector3d(i % nx + 0.37, i / nx % ny + 0.41, i / nx / ny + 0.43);
            if (tg.FastWindingNumber(p) > 0.5 == tr.FastWindingNumber(p) > 0.5) return;
            tg.FindNearestTriangle(p, out double d2);
            diff[i] = d2 > Tol * Tol * d * d;
        });
        double best = 0;
        for (int s = 0; s < diff.Length; ++s) {
            if (!diff[s]) continue;
            var todo = new Stack<int>(); todo.Push(s); diff[s] = false; Vector3i lo = new Vector3i(nx, ny, nz), hi = new Vector3i(-1, -1, -1);
            while (todo.Count > 0) {
                int i = todo.Pop(), x = i % nx, y = i / nx % ny, z = i / nx / ny;
                lo = new Vector3i(Math.Min(lo.x, x), Math.Min(lo.y, y), Math.Min(lo.z, z)); hi = new Vector3i(Math.Max(hi.x, x), Math.Max(hi.y, y), Math.Max(hi.z, z));
                void Go(int X, int Y, int Z) { if (X < 0 || Y < 0 || Z < 0 || X >= nx || Y >= ny || Z >= nz) return; int j = X + nx * (Y + ny * Z); if (diff[j]) { diff[j] = false; todo.Push(j); } }
                Go(x - 1, y, z); Go(x + 1, y, z); Go(x, y - 1, z); Go(x, y + 1, z); Go(x, y, z - 1); Go(x, y, z + 1);
            }
            best = Math.Max(best, h * new Vector3d(hi.x - lo.x + 1, hi.y - lo.y + 1, hi.z - lo.z + 1).Length / d);
        }
        return best;
    }

    // ---- pieces

    static List<int[]> Shells(DMesh3 m) { var c = new MeshConnectedComponents(m); c.FindConnectedT(); return c.Components.Select(x => x.Indices).ToList(); }
    static double Volume(DMesh3 m, int[] t) => MeshMeasurements.VolumeArea(m, t, m.GetVertex).x;
    static double Size(DMesh3 m, int[] c) { var b = AxisAlignedBox3d.Empty; foreach (int t in c) b.Contain(m.GetTriBounds(t)); return b.Diagonal.Length; }
    static string Counts(DMesh3 m)
    {
        List<int[]> s = Shells(m); int up = s.Count(c => Volume(m, c) > 0), v = m.TriangleIndices().SelectMany(t => m.GetTriangle(t).array).Distinct().Count();
        return $"{up} bodies {s.Count - up} hollows {s.Count - (v - m.EdgeCount + m.TriangleCount) / 2} holes";
    }

    static DMesh3 Must(GeometryResult<DMesh3> r, string what) => r.IsSuccess ? r.Value : throw new Exception(what + ": " + r.Error);

    static DMesh3 Ball(Vector3d c, double r, int level)
    {
        var g = new Sphere3Generator_NormalizedCube { EdgeVertices = 4 * level, Radius = r }; g.Generate(); DMesh3 m = g.MakeDMesh();
        new MergeCoincidentEdges(m).Apply(); MeshTransforms.Translate(m, c);
        if (Volume(m, m.TriangleIndices().ToArray()) < 0) m.ReverseOrientation();
        return new DMesh3(m, true);
    }

    static void Append(DMesh3 to, DMesh3 m)
    {
        var id = new Dictionary<int, int>();
        foreach (int v in m.VertexIndices()) id[v] = to.AppendVertex(m.GetVertex(v));
        foreach (int t in m.TriangleIndices()) { Index3i q = m.GetTriangle(t); to.AppendTriangle(id[q.a], id[q.b], id[q.c]); }
    }

    static DMesh3 Part(DMesh3 m, IEnumerable<int> tris, double shift = 0)
    {
        var p = new DMesh3(); var id = new Dictionary<int, int>();
        foreach (int t in tris) {
            Index3i q = m.GetTriangle(t);
            for (int k = 0; k < 3; ++k) if (!id.ContainsKey(q[k])) id[q[k]] = p.AppendVertex(m.GetVertex(q[k]) + shift * MeshNormals.QuickCompute(m, q[k]));
            p.AppendTriangle(id[q.a], id[q.b], id[q.c]);
        }
        return p;
    }

    static List<int> Patch(DMesh3 m, Random r, double share)
    {
        int[] all = m.TriangleIndices().ToArray(); double want = share * all.Sum(t => m.GetTriArea(t)), have = 0;
        var got = new List<int>(); var seen = new HashSet<int>(); var todo = new Queue<int>(); int s = all[r.Next(all.Length)]; todo.Enqueue(s); seen.Add(s);
        while (todo.Count > 0 && have < want) {
            int t = todo.Dequeue(); got.Add(t); have += m.GetTriArea(t);
            Index3i n = m.GetTriNeighbourTris(t);
            for (int k = 0; k < 3; ++k) if (n[k] >= 0 && seen.Add(n[k])) todo.Enqueue(n[k]);
        }
        return got;
    }

    static DMesh3 Cut(DMesh3 m, Random r, bool turn)
    {
        var n = new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5).Normalized; Vector3d c = m.GetBounds().Center;
        int[] one = m.TriangleIndices().Where(t => n.Dot(m.GetTriCentroid(t) - c) < 0).ToArray(), two = m.TriangleIndices().Except(one).ToArray();
        DMesh3 a = Part(m, one), b = Part(m, two);
        foreach (int e in b.BoundaryEdgeIndices().ToArray())           // one to three more points on every rim edge of one side
            for (int k = r.Next(1, 4), at = e; k > 0; --k) if (b.SplitEdge(at, out DMesh3.EdgeSplitInfo info, 0.3 + 0.4 * r.NextDouble()) == MeshResult.Ok) at = info.eNewBN; else break;
        if (turn) b.ReverseOrientation();
        Append(a, b);
        return a;
    }

    // a point deep inside and its distance to the surface
    static (Vector3d p, double d) Inner(DMesh3 m, Random r)
    {
        var tree = new DMeshAABBTree3(m, true); AxisAlignedBox3d b = m.GetBounds(); Vector3d best = b.Center; double far = 0; tree.FastWindingNumber(best);
        for (int i = 0; i < 4000; ++i) {
            var p = b.Min + new Vector3d(r.NextDouble() * b.Width, r.NextDouble() * b.Height, r.NextDouble() * b.Depth);
            tree.FindNearestTriangle(p, out double d2);
            if (d2 > far * far && tree.FastWindingNumber(p) > 0.5) { far = Math.Sqrt(d2); best = p; }
        }
        return (best, far);
    }

    // the eyepiece of model 8d9135d3 as a made shape: a tube with a pocket, stored as three open parts whose rims lie at the same place but have 35, 138 and 147 points, beside a long bar
    static DMesh3 Scope(bool whole, double length)
    {
        var m = new DMesh3();
        void Turn(int n, bool closeStart, bool closeEnd, params (double r, double z)[] line) {
            int[][] ring = line.Select(q => Enumerable.Range(0, n).Select(i => m.AppendVertex(new Vector3d(q.r * Math.Cos(MathUtil.TwoPI * i / n), q.r * Math.Sin(MathUtil.TwoPI * i / n), q.z))).ToArray()).ToArray();
            for (int k = 0; k + 1 < ring.Length; ++k) for (int i = 0; i < n; ++i) { int j = (i + 1) % n; m.AppendTriangle(ring[k][i], ring[k][j], ring[k + 1][j]); m.AppendTriangle(ring[k][i], ring[k + 1][j], ring[k + 1][i]); }
            if (closeEnd) { int c = m.AppendVertex(new Vector3d(0, 0, line[^1].z)); for (int i = 0; i < n; ++i) m.AppendTriangle(ring[^1][i], ring[^1][(i + 1) % n], c); }
            if (closeStart) { int c = m.AppendVertex(new Vector3d(0, 0, line[0].z)); for (int i = 0; i < n; ++i) m.AppendTriangle(ring[0][(i + 1) % n], ring[0][i], c); }
        }
        if (whole) Turn(147, true, true, (1, 4), (1, 0), (1.3, -0.5), (1.5, 0), (1.5, 6));
        else { Turn(35, false, true, (1.5, 0), (1.5, 6)); Turn(138, true, false, (1, 4), (1, 0)); Turn(147, false, false, (1, 0), (1.3, -0.5), (1.5, 0)); }
        var g = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0, 4, length / 2), new Vector3d(1, 1, length / 2)) }; g.Generate(); DMesh3 bar = g.MakeDMesh(); new MergeCoincidentEdges(bar).Apply(); Append(m, bar);
        return m;
    }

    static DMesh3 Read(string f)
    {
        using var r = new BinaryReader(File.OpenRead(f)); r.ReadInt32(); r.ReadInt32(); int nv = r.ReadInt32(), nt = r.ReadInt32(); var m = new DMesh3();
        for (int i = 0; i < nv; ++i) m.AppendVertex(new Vector3d(r.ReadDouble(), r.ReadDouble(), r.ReadDouble()));
        for (int i = 0; i < nt; ++i) { int a = r.ReadInt32(), b = r.ReadInt32(), c = r.ReadInt32(); m.AppendTriangle(a, b, c); }
        return m;
    }
    static void Write(string f, DMesh3 m)
    {
        m = new DMesh3(m, true); using var w = new BinaryWriter(File.Create(f)); w.Write("G3AR"u8); w.Write(1); w.Write(m.VertexCount); w.Write(m.TriangleCount);
        foreach (Vector3d v in m.Vertices()) { w.Write(v.x); w.Write(v.y); w.Write(v.z); }
        foreach (Index3i t in m.Triangles()) { w.Write(t.a); w.Write(t.b); w.Write(t.c); }
    }
}
