using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using g3;
using gs;

namespace FragmentAssembly
{
    static class Program
    {
        public static bool CongruentRule = true;    // count a piece on the true place of a congruent one as right

        static readonly (string name, double sigma, double wear)[] Levels = {
            ("L0", 0, 0), ("L1", 0.001, 0.005), ("L2", 0.0025, 0.01), ("L3", 0.005, 0.02), ("L4", 0.01, 0.04)
        };

        static int Main(string[] args)
        {
            CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
            var levels = new List<string>(Levels.Select(l => l.name));
            int pieceCount = 10, runSeed = 1;
            bool verbose = false, census = false;
            var inputs = new List<string>();
            for (int i = 0; i < args.Length; ++i) {
                if (args[i] == "--levels") levels = args[++i].Split(',').ToList();
                else if (args[i] == "--pieces") pieceCount = int.Parse(args[++i]);
                else if (args[i] == "--seed") runSeed = int.Parse(args[++i]);
                else if (args[i] == "--verbose") verbose = true;
                else if (args[i] == "--census") census = true;
                else if (args[i] == "--set") {
                    var kv = args[++i].Split('=');
                    var f = typeof(Matcher).GetField(kv[0]) ?? typeof(Faces).GetField(kv[0]) ?? typeof(Degrade).GetField(kv[0]) ?? typeof(Program).GetField(kv[0]);
                    f.SetValue(null, Convert.ChangeType(kv[1], f.FieldType));
                } else inputs.Add(args[i]);
            }
            if (inputs.Count == 0) {
                // no arguments: print the usage
                Console.WriteLine("usage: FragmentAssembly <input>... [--pieces n] [--levels L0,L1] [--seed s] [--set Field=value]");
                Console.WriteLine("input: pillar | blob | cube8 | mesh file; a+b mixes the pieces of two inputs");
                return 1;
            }
            Console.WriteLine("input,level,pieces,faces,candidates,claimed,right,wrong,largest_right,mixed,ambiguous_faces,seconds");
            foreach (var input in inputs)
                foreach (var level in Levels.Where(l => levels.Contains(l.name)))
                    Run(input, level.name, level.sigma, level.wear, pieceCount, runSeed, verbose, census);
            return 0;
        }

        static DMesh3 Load(string name)
        {
            if (name == "pillar")
                return Box(new Vector3d(1, 2.5, 0.8));
            if (name == "cube8")
                return Box(new Vector3d(1, 1, 1));
            if (name == "blob") {
                var gen = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 24 };
                DMesh3 m = gen.Generate().MakeDMesh();
                foreach (int v in m.VertexIndices()) {
                    Vector3d p = m.GetVertex(v);
                    double f = 1 + 0.25 * Math.Sin(3 * p.x) * Math.Sin(2 * p.y + 1) + 0.15 * Math.Sin(4 * p.z + 2);
                    m.SetVertex(v, new Vector3d(1.3 * p.x, p.y, 0.8 * p.z) * f);
                }
                return m;
            }
            DMesh3 read = StandardMeshReader.ReadMesh(name);
            new MergeCoincidentEdges(read).Apply();
            return new DMesh3(read, true);
        }

        static DMesh3 Box(Vector3d size) =>
            new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, size * 0.5) }.Generate().MakeDMesh();

        static List<DMesh3> Break(string name, int count, int seed)
        {
            DMesh3 solid = Load(name);
            List<Vector3d> seeds;
            if (name == "cube8") {
                seeds = new List<Vector3d>();
                for (int i = 0; i < 8; ++i)
                    seeds.Add(new Vector3d((i & 1) - 0.5, ((i >> 1) & 1) - 0.5, ((i >> 2) & 1) - 0.5) * 0.5);
            } else
                seeds = SolidFracture.RandomSeeds(solid, count, seed);
            var fracture = new SolidFracture(solid, seeds);
            if (!fracture.Compute())
                throw new InvalidOperationException(name + ": " + fracture.Status + " " + fracture.Error);
            return fracture.Pieces.Select(p => p.Mesh).ToList();
        }

        // where the true contacts are lost: one row per contact of two pieces
        static void Census(string input, string level, List<DMesh3> exact, int[] order, List<Rigid> home, Matcher matcher)
        {
            (Vector3d, Vector3d, Vector3d) Key(Vector3d a, Vector3d b, Vector3d c)
            {
                var v = new[] { a, b, c };
                Array.Sort(v, (x, y) => x.x != y.x ? x.x.CompareTo(y.x) : x.y != y.y ? x.y.CompareTo(y.y) : x.z.CompareTo(y.z));
                return (v[0], v[1], v[2]);
            }
            var keys = exact.Select(m => new HashSet<(Vector3d, Vector3d, Vector3d)>(m.TriangleIndices().Select(t => {
                Index3i x = m.GetTriangle(t);
                return Key(m.GetVertex(x.a), m.GetVertex(x.b), m.GetVertex(x.c));
            }))).ToList();
            var at = new int[order.Length];
            for (int i = 0; i < order.Length; ++i) at[order[i]] = i;
            for (int a = 0; a < exact.Count; ++a)
                for (int b = a + 1; b < exact.Count; ++b) {
                    double area = 0, total = 0, totalB = 0;
                    Vector3d normal = Vector3d.Zero, center = Vector3d.Zero;
                    DMesh3 m = exact[a];
                    foreach (int t in m.TriangleIndices()) {
                        m.GetTriInfo(t, out Vector3d nt, out double at_, out Vector3d c);
                        total += at_;
                        Index3i x = m.GetTriangle(t);
                        if (keys[b].Contains(Key(m.GetVertex(x.a), m.GetVertex(x.b), m.GetVertex(x.c)))) {
                            area += at_; normal += nt * at_; center += c * at_;
                        }
                    }
                    if (area == 0) continue;
                    foreach (int t in exact[b].TriangleIndices()) totalB += exact[b].GetTriArea(t);
                    center /= area; normal.Normalize();
                    Face Find(int piece, Vector3d want)
                    {
                        int i = at[piece];
                        Face best = null;
                        foreach (var f in matcher.AllFaces)
                            if (f.Piece == i && home[i].Turn(f.N).Dot(want) > 0.95
                                && home[i].Map(f.Center).Distance(center) < 0.3 * Math.Sqrt(area)
                                && Math.Abs(f.Area - area) < 0.3 * Math.Max(f.Area, area))
                                best = f;
                        return best;
                    }
                    Face fa = Find(a, normal), fb = Find(b, -normal);
                    bool fit = fa != null && fb != null && matcher.Candidates.Any(c => (c.A == fa && c.B == fb) || (c.A == fb && c.B == fa));
                    var edges = new Dictionary<(Vector3d, Vector3d), int>();
                    var parts = new Dictionary<Vector3d, Vector3d>();
                    Vector3d Root(Vector3d v) { while (parts[v] != v) v = parts[v] = parts[parts[v]]; return v; }
                    foreach (int t in m.TriangleIndices()) {
                        Index3i x = m.GetTriangle(t);
                        if (!keys[b].Contains(Key(m.GetVertex(x.a), m.GetVertex(x.b), m.GetVertex(x.c)))) continue;
                        for (int k = 0; k < 3; ++k) {
                            Vector3d u = m.GetVertex(x[k]), v = m.GetVertex(x[(k + 1) % 3]);
                            var e = Key(u, v, v);
                            var id = (e.Item1, e.Item3);
                            edges[id] = edges.TryGetValue(id, out int c) ? c + 1 : 1;
                            parts.TryAdd(u, u); parts.TryAdd(v, v);
                            parts[Root(u)] = Root(v);
                        }
                    }
                    double rim = edges.Where(e => e.Value == 1).Sum(e => e.Key.Item1.Distance(e.Key.Item2));
                    AxisAlignedBox3d all = AxisAlignedBox3d.Empty;
                    foreach (var piece in exact) all.Contain(piece.CachedBounds);
                    double width = 2 * area / rim / (Degrade.EdgeLength * all.DiagonalLength);
                    int islands = parts.Keys.ToList().Select(Root).Distinct().Count();
                    Console.WriteLine($"W,{System.IO.Path.GetFileNameWithoutExtension(input)},{width:F2},{islands},{(fa != null ? 1 : 0) + (fb != null ? 1 : 0)},{Math.Min(area / total, area / totalB):F3}");
                    Console.WriteLine($"C,{System.IO.Path.GetFileNameWithoutExtension(input)},{level},{a},{b},{area / total:F3},{area / totalB:F3},{(fa != null ? 1 : 0) + (fb != null ? 1 : 0)},{(fit ? 1 : 0)}");
                }
        }

        static void Run(string input, string level, double sigma, double wear, int count, int seed, bool verbose, bool census)
        {
            var exact = new List<DMesh3>();
            var owner = new List<int>();
            var names = input.Split('+');
            double scale = 0;
            for (int o = 0; o < names.Length; ++o) {
                var parts = Break(names[o], count / names.Length, seed + o);
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (var p in parts) box.Contain(p.CachedBounds);
                scale = Math.Max(scale, box.DiagonalLength);
                foreach (var p in parts) { exact.Add(p); owner.Add(o); }
            }

            var rng = new Rng(seed * 1000 + (int)(sigma * 100000));
            var order = Enumerable.Range(0, exact.Count).ToArray();
            for (int i = order.Length - 1; i > 0; --i) {
                int j = (int)(rng.Next() * (i + 1));
                (order[i], order[j]) = (order[j], order[i]);
            }
            var found = new List<DMesh3>();
            var home = new List<Rigid>();
            foreach (int i in order) {
                var (mesh, back) = Degrade.Apply(exact[i], scale, sigma, wear, rng);
                found.Add(mesh);
                home.Add(back);
            }

            var watch = Stopwatch.StartNew();
            var matcher = new Matcher(found);
            matcher.Compute();
            watch.Stop();

            // scoring; only this part knows the truth
            int n = found.Count;
            if (census)
                Census(input, level, exact, order, home, matcher);
            var truth = new DMeshAABBTree3[n];
            var truthMesh = new DMesh3[n];
            for (int i = 0; i < n; ++i) {
                truthMesh[i] = new DMesh3(found[i]);
                foreach (int v in truthMesh[i].VertexIndices())
                    truthMesh[i].SetVertex(v, home[i].Map(truthMesh[i].GetVertex(v)));
                truth[i] = new DMeshAABBTree3(truthMesh[i], true);
            }
            double limit = 0.02 * scale;
            bool Right(int i, Rigid placed)
            {
                double sum = 0;
                foreach (int v in found[i].VertexIndices())
                    sum += placed.Map(found[i].GetVertex(v)).DistanceSquared(home[i].Map(found[i].GetVertex(v)));
                if (Math.Sqrt(sum / found[i].VertexCount) <= limit)
                    return true;
                // or on the true place of a congruent piece
                for (int j = 0; CongruentRule && j < n; ++j) {
                    if (j == i || owner[order[j]] != owner[order[i]]) continue;
                    double d = 0;
                    foreach (int v in found[i].VertexIndices()) {
                        truth[j].FindNearestTriangle(placed.Map(found[i].GetVertex(v)), out double d2);
                        d += d2;
                        if (d > limit * limit * found[i].VertexCount) break;
                    }
                    double mine = MeshMeasurements.VolumeArea(found[i], found[i].TriangleIndices(), found[i].GetVertex).y;
                    double theirs = MeshMeasurements.VolumeArea(found[j], found[j].TriangleIndices(), found[j].GetVertex).y;
                    if (Math.Sqrt(d / found[i].VertexCount) <= limit && Math.Abs(mine - theirs) < 0.1 * theirs)
                        return true;
                }
                return false;
            }

            if (verbose) {
                int hits = 0;
                var pairs = new HashSet<(int, int)>();
                for (int k = 0; k < matcher.Candidates.Count; ++k) {
                    var c = matcher.Candidates[k];
                    int a = c.A.Piece, b = c.B.Piece;
                    bool ok = Right(b, home[a].After(c.BtoA));
                    if (ok) { ++hits; pairs.Add((Math.Min(a, b), Math.Max(a, b))); }
                    if (ok || k < 12)
                        Console.WriteLine($"# cand {k}: {(ok ? "TRUE " : "false")} {a}-{b} res {c.Residual:F4} rim {c.Rim:F2} area {c.A.Area / c.B.Area:F2}");
                }
                foreach (var (c, support) in matcher.Accepted)
                    Console.WriteLine($"# join {(Right(c.B.Piece, home[c.A.Piece].After(c.BtoA)) ? "TRUE " : "false")} res {c.Residual:F4} rim {c.Rim:F2} support {support}");
                Console.WriteLine($"# true candidates {hits}, piece pairs {pairs.Count}");
            }
            int claimed = 0, right = 0, largest = 0, mixed = 0;
            foreach (var group in Enumerable.Range(0, n).GroupBy(i => matcher.Cluster[i]).Where(g => g.Count() > 1)) {
                var members = group.ToList();
                claimed += members.Count;
                if (members.Select(i => owner[order[i]]).Distinct().Count() > 1) ++mixed;
                int best = 0;
                foreach (int anchor in members) {
                    Rigid world = home[anchor].After(matcher.Pose[anchor].Inverse());
                    int good = members.Count(i => owner[order[i]] == owner[order[anchor]] && Right(i, world.After(matcher.Pose[i])));
                    if (verbose && good > best)
                        Console.WriteLine($"# cluster of {members.Count}: {good} right around piece {anchor}");
                    best = Math.Max(best, good);
                }
                if (best < 2) best = 0;
                right += best;
                largest = Math.Max(largest, best);
            }
            Console.WriteLine($"{System.IO.Path.GetFileNameWithoutExtension(input)},{level},{n},{matcher.AllFaces.Count},{matcher.Candidates.Count},"
                + $"{claimed},{right},{claimed - right},{largest},{mixed},{matcher.Ambiguous},{watch.Elapsed.TotalSeconds:F1}");
        }
    }
}
