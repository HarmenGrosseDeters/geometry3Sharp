// Plane cuts of a real model, judged without the report of the operation (#3366). README.md.
//   PlaneCutThingi <mesh> [planes] [budget_s]     one JSON row: MeshPlaneCut + FillHoles ("plain") and SolidPlaneCut ("solid") on the same planes
//   PlaneCutThingi canary                         generated solids with known answers and planted errors; exit 1 if the judge or a cut is wrong
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;
using gs;
using Defects = gs.MeshRobustRepair.Defects;

static class PlaneCutThingi
{
    record struct Plane(string Kind, Vector3d O, Vector3d N);

    // "random" and "axis" are the ordinary kinds, the others are chosen to be difficult
    static readonly string[] Kinds = { "random", "axis", "vertex", "axisvertex", "edge", "3vertices", "face", "nearface", "nearaxis", "tilt" };
    const double VolumeTolerance = 1e-6;      // of the cubed diagonal
    const int Points = 64;

    static int Main(string[] args)
    {
        if (args.Length < 1) { Console.Error.WriteLine("usage: PlaneCutThingi <mesh> [planes] [budget_s] | canary"); return 1; }
        if (args[0] == "canary") return Canary();
        DMesh3 mesh = StandardMeshReader.ReadMergedMesh(args[0]);
        if (mesh == null || mesh.TriangleCount == 0) { Console.WriteLine("{\"verdict\":\"empty\"}"); return 0; }
        if (!mesh.IsClosed()) new MergeCoincidentEdges(mesh).Apply();      // (STL: a triangle soup)
        Console.WriteLine(JsonSerializer.Serialize(Measure(new DMesh3(mesh, true), args.Length > 1 ? int.Parse(args[1]) : 20, args.Length > 2 ? double.Parse(args[2]) : 120)));
        return 0;
    }

    static Dictionary<string, object> Measure(DMesh3 mesh, int planes, double budget)
    {
        var watch = Stopwatch.StartNew();
        var judge = new Judge(mesh);
        var row = new Dictionary<string, object> { ["verdict"] = "ok", ["tris"] = mesh.TriangleCount, ["defects"] = MeshRobustRepair.DescribeDefects(judge.Input), ["solid"] = judge.IsSolid };
        if (judge.Redrawn > 0) { row["points_redrawn"] = judge.Redrawn; row["points_unused"] = judge.Unused; }
        var cells = new SortedDictionary<string, int>(StringComparer.Ordinal);
        var bad = new List<string>();
        var times = new Dictionary<string, List<double>> { ["plain"] = new(), ["solid"] = new() };
        int exact = 0, contacts = 0, done = 0, marked = 0;
        var unmarked = new List<string>();
        foreach (Plane p in Planes(mesh, planes, 11)) {
            if (watch.Elapsed.TotalSeconds > budget) { row["truncated"] = true; break; }
            ++done;
            var t = Stopwatch.StartNew();
            DMesh3 plain = Plain(mesh, p.O, p.N, out Defects marks);
            times["plain"].Add(t.Elapsed.TotalMilliseconds);
            string half = plain == null ? "refused" : judge.Half(plain, p.O, p.N);
            Count("plain", p.Kind, half != "" && plain != null && marks != Defects.None ? "marked" : half);
            if (half == "" && marks != Defects.None) ++marked;       // (right for the judge, eg parts that only touch)
            if (half != "" && plain != null && marks == Defects.None && unmarked.Count < 20) unmarked.Add(p.Kind + " " + (done - 1) + ": " + half);
            t.Restart();
            var cut = new SolidPlaneCut(mesh, p.O, p.N);
            string verdict = "";
            try { if (!cut.Compute()) verdict = "refused " + cut.Status; } catch (Exception e) { verdict = "exception " + e.GetType().Name; }
            times["solid"].Add(t.Elapsed.TotalMilliseconds);
            if (verdict == "") verdict = judge.Both(cut);
            if (cut.IsExact) ++exact;
            if (cut.KeptKind == SolidPlaneCut.HalfKind.SolidWithContacts || cut.RemovedKind == SolidPlaneCut.HalfKind.SolidWithContacts) ++contacts;
            Count("solid", p.Kind, verdict);
        }
        void Count(string arm, string kind, string verdict)
        {
            string word = verdict == "" ? "right" : verdict.StartsWith("refused") ? "refused" : verdict == "marked" ? "marked" : "wrong";
            string key = arm + " " + kind + " " + word;
            cells[key] = cells.GetValueOrDefault(key) + 1;
            if (word != "right" && arm == "solid" && bad.Count < 20) bad.Add(kind + " " + (done - 1) + ": " + verdict);
        }
        row["cuts"] = done; row["cells"] = cells; row["bad"] = bad; row["plain_unmarked"] = unmarked; row["plain_right_marked"] = marked; row["exact"] = exact; row["contacts"] = contacts;
        foreach (var kv in times)
            if (kv.Value.Count > 0) { kv.Value.Sort(); row[kv.Key + "_ms"] = Math.Round(kv.Value[kv.Value.Count / 2], 1); row[kv.Key + "_max_ms"] = Math.Round(kv.Value[^1], 1); }
        return row;
    }

    static DMesh3 Plain(DMesh3 mesh, Vector3d o, Vector3d n) => Plain(mesh, o, n, out _);

    // marks: what the cut itself says is not clean in a half that it does not refuse
    static DMesh3 Plain(DMesh3 mesh, Vector3d o, Vector3d n, out Defects marks)
    {
        marks = Defects.None;
        var copy = new DMesh3(mesh);
        var cut = new MeshPlaneCut(copy, o, n);
        try {
            if (!cut.Cut() || cut.CutLoopsFailed || cut.FoundOpenSpans || !cut.FillHoles()) return null;
            marks = cut.CutDefects;
            return new DMesh3(copy, true);
        } catch (Exception) { return null; }
    }

    sealed class Judge
    {
        readonly DMesh3 mesh, resolved;      // resolved: the solid of an input with crossing or nested shells
        readonly double diagonal, cube;
        readonly Vector3d[] points;
        const int PartPoints = 8, MaxParts = 200;      // per component, the smallest ones
        readonly bool[] inside;
        public readonly int Redrawn, Unused;      // points on the surface: replaced by another, and left out
        public readonly Defects Input;
        // closed and consistently oriented, so that there is a right answer
        public bool IsSolid => (Input & (Defects.NotClosed | Defects.InconsistentOrientation | Defects.InsideOutComponents)) == 0;

        public Judge(DMesh3 input)
        {
            mesh = input;
            diagonal = input.CachedBounds.DiagonalLength;
            cube = diagonal * diagonal * diagonal;
            Input = MeshRobustRepair.FindDefects(input);
            if (!IsSolid) return;
            try { resolved = ExactMeshBoolean.Resolve(input); } catch (Exception) { }
            var random = new Random(7);
            AxisAlignedBox3d b = input.CachedBounds;
            int[] tris = input.TriangleIndices().ToArray();
            var parts = new MeshConnectedComponents(input);
            parts.FindConnectedT();
            int[][] small = parts.Count < 2 ? new int[0][] : parts.Components.Select(c => c.Indices).OrderBy(Extent).Take(MaxParts).ToArray();
            points = new Vector3d[Points + PartPoints * small.Length];
            inside = new bool[points.Length];
            Vector3d PartPoint(int i)
            {
                // a lost small part changes the volume by less than the tolerance: points beside its own surface, at a distance of its own size
                int[] part = small[(i - Points) / PartPoints];
                int t = part[random.Next(part.Length)];
                return input.GetTriCentroid(t) + (i % 4 == 0 ? 0.05 : -0.05) * Extent(part) * input.GetTriNormal(t);
            }
            Vector3d Point(int i)
            {
                if (i % 2 == 0)
                    return b.Min + new Vector3d(random.NextDouble() * b.Width, random.NextDouble() * b.Height, random.NextDouble() * b.Depth);
                int t = tris[random.Next(tris.Length)];
                double u = random.NextDouble(), v = random.NextDouble();
                if (u + v > 1) { u = 1 - u; v = 1 - v; }
                Vector3d a = input.GetTriVertex(t, 0);
                return a + u * (input.GetTriVertex(t, 1) - a) + v * (input.GetTriVertex(t, 2) - a) + (i % 4 == 1 ? 1e-4 : -1e-4) * diagonal * input.GetTriNormal(t);
            }
            double Extent(int[] part)
            {
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (int t in part) box.Contain(input.GetTriBounds(t));
                return box.DiagonalLength;
            }
            for (int i = Points; i < points.Length; ++i) points[i] = PartPoint(i);
            for (int i = 0; i < Points; ++i) points[i] = Point(i);
            // on the surface "inside" has no answer (a triangle without area has no normal, so its point stays on it): such a point is drawn again
            for (int i = 0; i < points.Length; ++i) {
                for (int tries = 0; OnSurface(points[i], i < Points ? double.MaxValue : Extent(small[(i - Points) / PartPoints])); ++tries) {
                    if (tries == 100) { ++Unused; points[i] = new Vector3d(double.NaN); break; }      // (a part without any area)
                    ++Redrawn;
                    points[i] = i < Points ? Point(i) : PartPoint(i);
                }
                inside[i] = Winding(input, points[i]) > 0.5;
            }
        }

        // closer to a triangle than the rounding of the coordinates and of the exact boolean may matter
        bool OnSurface(Vector3d p, double part)
        {
            double near = Math.Min(1e-9 * diagonal, 0.01 * part);      // (the point of a tiny part is 0.05 of its size away)
            foreach (int t in mesh.TriangleIndices()) {
                Vector3d a = mesh.GetTriVertex(t, 0), b = mesh.GetTriVertex(t, 1), c = mesh.GetTriVertex(t, 2);
                if (Math.Min(a.x, Math.Min(b.x, c.x)) > p.x + near || Math.Max(a.x, Math.Max(b.x, c.x)) < p.x - near
                    || Math.Min(a.y, Math.Min(b.y, c.y)) > p.y + near || Math.Max(a.y, Math.Max(b.y, c.y)) < p.y - near
                    || Math.Min(a.z, Math.Min(b.z, c.z)) > p.z + near || Math.Max(a.z, Math.Max(b.z, c.z)) < p.z - near) continue;
                if (new DistPoint3Triangle3(p, new Triangle3d(a, b, c)).GetSquared() <= near * near) return true;
            }
            return false;
        }

        // "" if the mesh is the part of the solid on the side n points away from
        public string Half(DMesh3 half, Vector3d o, Vector3d n)
        {
            if (!IsSolid) return "a result for an input that is no solid";
            if (half.TriangleCount > 0) {
                Defects d = MeshRobustRepair.FindDefects(half);
                if (d == Defects.SelfIntersections && OnlyTouches(half)) d = Defects.None;
                if (d != Defects.None) return MeshRobustRepair.DescribeDefects(d);
            }
            // seen from a point in the plane the cut face adds nothing to the volume
            double volume = Volume(half, o), error = Math.Abs(volume - ClippedVolume(mesh, o, n));
            if (resolved != null) error = Math.Min(error, Math.Abs(volume - ClippedVolume(resolved, o, n)));
            if (!(error <= VolumeTolerance * cube)) return "volume " + (error / cube).ToString("e1");
            int wrong = 0;
            for (int i = 0; i < points.Length; ++i) {
                double h = (points[i] - o).Dot(n);
                if (Math.Abs(h) > (i < Points ? 1e-5 : 2e-6) * diagonal && (Winding(half, points[i]) > 0.5) != (h < 0 && inside[i])) ++wrong;
            }
            return wrong > 0 ? "points " + wrong : "";
        }

        public string Both(SolidPlaneCut cut)
        {
            string kept = Half(cut.Kept, cut.PlaneOrigin, cut.PlaneNormal), removed = Half(cut.Removed, cut.PlaneOrigin, -cut.PlaneNormal);
            if (kept != "" || removed != "") return "kept: " + kept + "; removed: " + removed;
            double sum = Volume(cut.Kept, cut.PlaneOrigin) + Volume(cut.Removed, cut.PlaneOrigin), error = Math.Abs(sum - Volume(mesh, cut.PlaneOrigin));
            if (resolved != null) error = Math.Min(error, Math.Abs(sum - Volume(resolved, cut.PlaneOrigin)));
            return error <= VolumeTolerance * cube ? "" : "sum of the volumes " + (error / cube).ToString("e1");
        }

        // vertices at one position welded, no pair crosses beyond what it shares: the pairs of FindDefects that remain are touches
        static bool OnlyTouches(DMesh3 half)
        {
            var id = new Dictionary<Vector3d, int>();
            int Id(int v) { Vector3d p = half.GetVertex(v); if (!id.TryGetValue(p, out int k)) id[p] = k = v; return k; }
            foreach (Index2i pair in MeshRepairMetrics.SelfIntersectionPairs(half)) {
                Triangle3d a = new Triangle3d(), b = new Triangle3d();
                half.GetTriVertices(pair.a, ref a.V0, ref a.V1, ref a.V2);
                half.GetTriVertices(pair.b, ref b.V0, ref b.V1, ref b.V2);
                Index3i ta = half.GetTriangle(pair.a), tb = half.GetTriangle(pair.b);
                if (ExactTriangleIntersection.IntersectsBeyondShared(new Index3i(Id(ta.a), Id(ta.b), Id(ta.c)), ref a, new Index3i(Id(tb.a), Id(tb.b), Id(tb.c)), ref b)) return false;
            }
            return true;
        }
    }

    static double Volume(DMesh3 m, Vector3d o)
    {
        double sum = 0;
        foreach (int t in m.TriangleIndices()) sum += (m.GetTriVertex(t, 0) - o).Dot((m.GetTriVertex(t, 1) - o).Cross(m.GetTriVertex(t, 2) - o));
        return sum / 6;
    }

    static double ClippedVolume(DMesh3 m, Vector3d o, Vector3d n)
    {
        double sum = 0;
        var p = new Vector3d[3]; var f = new double[3]; var q = new Vector3d[4];
        foreach (int t in m.TriangleIndices()) {
            for (int j = 0; j < 3; ++j) { p[j] = m.GetTriVertex(t, j) - o; f[j] = p[j].Dot(n); }
            int k = 0;
            for (int j = 0; j < 3; ++j) {
                int l = (j + 1) % 3;
                if (f[j] <= 0) q[k++] = p[j];
                if ((f[j] < 0 && f[l] > 0) || (f[j] > 0 && f[l] < 0)) { double u = f[j] / (f[j] - f[l]); q[k++] = (1 - u) * p[j] + u * p[l]; }
            }
            for (int j = 2; j < k; ++j) sum += q[0].Dot(q[j - 1].Cross(q[j]));
        }
        return sum / 6;
    }

    // the sum of the solid angles, without the library's trees
    static double Winding(DMesh3 m, Vector3d p)
    {
        double sum = 0;
        foreach (int t in m.TriangleIndices()) {
            Vector3d a = m.GetTriVertex(t, 0) - p, b = m.GetTriVertex(t, 1) - p, c = m.GetTriVertex(t, 2) - p;
            double la = a.Length, lb = b.Length, lc = c.Length;
            sum += Math.Atan2(a.Dot(b.Cross(c)), la * lb * lc + a.Dot(b) * lc + b.Dot(c) * la + c.Dot(a) * lb);
        }
        return sum / (2 * Math.PI);
    }

    static List<Plane> Planes(DMesh3 m, int count, int seed)
    {
        var r = new Random(seed);
        var planes = new List<Plane>();
        AxisAlignedBox3d b = m.CachedBounds;
        double d = b.DiagonalLength;
        int[] tris = m.TriangleIndices().ToArray();
        double[] area = tris.Select(m.GetTriArea).ToArray();
        double total = area.Sum();
        Vector3d[] axes = { Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ };
        int Large() { double x = r.NextDouble() * total; for (int i = 0; i < tris.Length; ++i) if ((x -= area[i]) <= 0) return tris[i]; return tris[^1]; }
        Vector3d Corner() => m.GetTriVertex(tris[r.Next(tris.Length)], r.Next(3));
        Vector3d Inner() => b.Center + 0.9 * new Vector3d((r.NextDouble() - 0.5) * b.Width, (r.NextDouble() - 0.5) * b.Height, (r.NextDouble() - 0.5) * b.Depth);
        Vector3d Axis() => axes[r.Next(3)];
        double Small() => (r.Next(2) == 0 ? 1 : -1) * Math.Pow(10, -5 - r.Next(11)) * d;
        Vector3d Direction()
        {
            while (true) {
                var v = new Vector3d(2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1);
                if (v.LengthSquared <= 1 && v.LengthSquared > 0.01) return v.Normalized;
            }
        }
        for (int tries = 0; planes.Count < count && tries < 20 * count; ++tries) {
            string kind = Kinds[planes.Count % Kinds.Length];
            int t = Large();
            Vector3d o = Corner(), n = Direction();
            switch (kind) {
                case "random": o = Inner(); break;
                case "axis": o = Inner(); n = Axis(); break;
                case "vertex": break;
                case "axisvertex": n = Axis(); break;
                case "edge": o = m.GetTriVertex(t, 0); n = (m.GetTriVertex(t, 1) - o).Normalized.Cross(n).Normalized; break;
                case "3vertices": n = (Corner() - o).Normalized.Cross((Corner() - o).Normalized); n = n.Length < 1e-3 ? Vector3d.Zero : n.Normalized; break;
                case "face": o = m.GetTriVertex(t, r.Next(3)); n = m.GetTriNormal(t); break;
                case "nearface": n = m.GetTriNormal(t); o = m.GetTriVertex(t, 0) + Small() * n; break;
                case "nearaxis": n = Axis(); o += Small() * n; break;
                case "tilt": o = m.GetTriVertex(t, 0); n = (Axis() + Math.Pow(10, -3 - r.Next(10)) * n).Normalized; break;
            }
            if (Math.Abs(n.Length - 1) < 1e-9) planes.Add(new Plane(kind, o, n));
        }
        return planes;
    }

    static DMesh3 Box(double a, double b)
    {
        return new TrivialBox3Generator { Box = new Box3d(new Vector3d((a + b) / 2, (a + b) / 2, (a + b) / 2), new Vector3d((b - a) / 2, (b - a) / 2, (b - a) / 2)), NoSharedVertices = false }.Generate().MakeDMesh();
    }

    // every edge split on one side only, the gap closed by a triangle without area
    static DMesh3 WithFlatTriangles(DMesh3 m)
    {
        var r = new DMesh3();
        foreach (int v in m.VertexIndices()) r.AppendVertex(m.GetVertex(v));
        var middle = new Dictionary<int, int>();
        foreach (int e in m.EdgeIndices()) middle[e] = r.AppendVertex(0.5 * (m.GetVertex(m.GetEdgeV(e).a) + m.GetVertex(m.GetEdgeV(e).b)));
        foreach (int t in m.TriangleIndices()) {
            Index3i v = m.GetTriangle(t), e = m.GetTriEdges(t);
            var ring = new List<int>();
            for (int j = 0; j < 3; ++j) {
                ring.Add(v[j]);
                if (m.GetEdgeT(e[j]).a == t) ring.Add(middle[e[j]]);      // (this side has the point)
                else r.AppendTriangle(v[j], middle[e[j]], v[(j + 1) % 3]);
            }
            int center = r.AppendVertex(m.GetTriCentroid(t));
            for (int j = 0; j < ring.Count; ++j) r.AppendTriangle(center, ring[j], ring[(j + 1) % ring.Count]);
        }
        return r;
    }

    static int Canary()
    {
        int failures = 0;
        void Check(string name, bool ok) { Console.WriteLine((ok ? "ok      " : "FAILED  ") + name); if (!ok) ++failures; }
        DMesh3 hollow = Box(0, 3), inner = Box(1, 2);
        inner.ReverseOrientation();
        MeshEditor.Append(hollow, inner);
        var judge = new Judge(hollow);
        Vector3d o = new Vector3d(1.5, 1.4, 2.5), z = Vector3d.AxisZ;
        DMesh3 right = Plain(hollow, o, z);
        Check("the right half is right", judge.Half(right, o, z) == "");
        var open = new DMesh3(right);
        open.RemoveTriangle(open.TriangleIndices().First());
        Check("a missing triangle is found", judge.Half(open, o, z) != "");
        Check("a filled hollow is found", judge.Half(Plain(Box(0, 3), o, z), o, z) != "");
        Check("the wrong side is found", judge.Half(right, o, -z) != "");
        Check("a missing half is found", judge.Half(new DMesh3(), o, z) != "");
        DMesh3 large = Box(0, 10), two = Box(0, 10);
        MeshEditor.Append(two, Box(20, 20.001));
        Vector3d below = new Vector3d(5, 5, 2);
        Check("a lost part of 1e-4 of the size is found", new Judge(two).Half(Plain(large, below, -z), below, -z) != "" && new Judge(two).Half(Plain(two, below, -z), below, -z) == "");
        DMesh3 tiny = Box(0, 10);
        MeshEditor.Append(tiny, Box(20, 20 + 1e-7));
        Check("a lost part of 1e-8 of the size is found", new Judge(tiny).Half(Plain(large, below, -z), below, -z) != "");
        DMesh3 nested = Box(0, 3);
        MeshEditor.Append(nested, Box(1, 2));
        Vector3d middle = new Vector3d(1.5, 1.4, 1.5);
        var caps = new DMesh3(nested);
        var capped = new MeshPlaneCut(caps, middle, z);
        capped.Cut();
        capped.FillHoles();
        Check("the overlapping caps of nested shells are found", new Judge(nested).Half(caps, middle, z) != "");
        Check("and MeshPlaneCut reports them", capped.CapNotClean && Plain(nested, middle, z) == null);
        // a box with a triangle without area at every edge: points on them are no evidence
        DMesh3 flat = WithFlatTriangles(Box(0, 3));
        var flatJudge = new Judge(flat);
        Check("points on triangles without area are drawn again", flatJudge.IsSolid && flatJudge.Redrawn > 0 && flatJudge.Unused == 0);
        Check("and a missing half of that box is still found", flatJudge.Half(new DMesh3(), o, z) != "");
        foreach (var (name, solid) in new[] { ("hollow", hollow), ("nested", nested), ("with triangles without area", flat) }) {
            var row = Measure(solid, 40, 60);
            Check("SolidPlaneCut on 40 planes: " + name + " " + string.Join("; ", (List<string>)row["bad"]), ((List<string>)row["bad"]).Count == 0 && (int)row["cuts"] == 40);
        }
        var openBox = Box(0, 3);
        openBox.RemoveTriangle(0);
        Check("an open input is refused", ((SortedDictionary<string, int>)Measure(openBox, 10, 60)["cells"]).All(c => !c.Key.StartsWith("solid") || c.Key.EndsWith("refused")));
        return failures > 0 ? 1 : 0;
    }
}
