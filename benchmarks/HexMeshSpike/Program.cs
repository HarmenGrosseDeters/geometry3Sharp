using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;
using gs;

namespace HexMeshSpike
{
    public static class Program
    {
        public static int Main(string[] args)
        {
            if (args.Length == 0)
            {
                Console.WriteLine("Usage:");
                Console.WriteLine("  HexMeshSpike --canaries [--debug] [--out <csv>]");
                Console.WriteLine("  HexMeshSpike --hexme <cache_dir> [--debug] [--out <csv>] [--limit <n>]");
                Console.WriteLine("  HexMeshSpike --thingi <cache_dir> [--debug] [--out <csv>] [--limit <n>]");
                return 1;
            }

            string mode = args[0];
            bool debug = args.Contains("--debug");
            string outCsv = GetArg(args, "--out");
            int limit = int.TryParse(GetArg(args, "--limit"), out int lim) ? lim : int.MaxValue;
            int skip = int.TryParse(GetArg(args, "--skip"), out int sk) ? sk : 0;
            string namesArg = GetArg(args, "--names");
            HashSet<string> nameFilter = string.IsNullOrWhiteSpace(namesArg)
                ? null
                : new HashSet<string>(namesArg.Split(',', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries), StringComparer.OrdinalIgnoreCase);

            if (mode == "--canaries")
                return RunCanaries(debug, outCsv);
            if (mode == "--hexme")
                return RunHexMe(args[1], debug, outCsv, limit, skip, nameFilter);
            if (mode == "--thingi")
                return RunThingi(args[1], debug, outCsv, limit, skip, nameFilter);

            Console.Error.WriteLine($"Unknown mode: {mode}");
            return 1;
        }

        static string GetArg(string[] args, string flag)
        {
            int idx = Array.IndexOf(args, flag);
            return (idx >= 0 && idx + 1 < args.Length) ? args[idx + 1] : null;
        }

        // ------------------------------------------------------------------
        // Procedural closed manifold canary builders (zero mesh files)
        // ------------------------------------------------------------------

        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(min.x, min.y, min.z));
            int v1 = m.AppendVertex(new Vector3d(max.x, min.y, min.z));
            int v2 = m.AppendVertex(new Vector3d(max.x, max.y, min.z));
            int v3 = m.AppendVertex(new Vector3d(min.x, max.y, min.z));
            int v4 = m.AppendVertex(new Vector3d(min.x, min.y, max.z));
            int v5 = m.AppendVertex(new Vector3d(max.x, min.y, max.z));
            int v6 = m.AppendVertex(new Vector3d(max.x, max.y, max.z));
            int v7 = m.AppendVertex(new Vector3d(min.x, max.y, max.z));
            // Outward CCW
            m.AppendTriangle(v0, v2, v1); m.AppendTriangle(v0, v3, v2); // -Z
            m.AppendTriangle(v4, v5, v6); m.AppendTriangle(v4, v6, v7); // +Z
            m.AppendTriangle(v0, v1, v5); m.AppendTriangle(v0, v5, v4); // -Y
            m.AppendTriangle(v2, v3, v7); m.AppendTriangle(v2, v7, v6); // +Y
            m.AppendTriangle(v0, v4, v7); m.AppendTriangle(v0, v7, v3); // -X
            m.AppendTriangle(v1, v2, v6); m.AppendTriangle(v1, v6, v5); // +X
            return m;
        }

        /// <summary>Extrude a simple closed CCW 2D polygon along Z in [z0, z1] (exact prism mesh).</summary>
        static DMesh3 MakePrismZ(IReadOnlyList<Vector2d> poly, double z0, double z1, bool triangulateFan = true)
        {
            var m = new DMesh3();
            int n = poly.Count;
            int[] bot = new int[n], top = new int[n];
            for (int i = 0; i < n; i++)
            {
                bot[i] = m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, z0));
                top[i] = m.AppendVertex(new Vector3d(poly[i].x, poly[i].y, z1));
            }
            for (int i = 0; i < n; i++)
            {
                int j = (i + 1) % n;
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            // Triangulate cap via ear clipping (works for any simple CCW polygon, convex or concave!)
            var tris = EarClip(poly);
            foreach (var (a, b, c) in tris)
            {
                m.AppendTriangle(top[a], top[b], top[c]);
                m.AppendTriangle(bot[a], bot[c], bot[b]);
            }
            if (MeshStatsHelper.ComputeSignedVolume(m) < 0) m.ReverseOrientation();
            return m;
        }

        static List<(int, int, int)> EarClip(IReadOnlyList<Vector2d> poly)
        {
            var idx = Enumerable.Range(0, poly.Count).ToList();
            var tris = new List<(int, int, int)>();
            double Cross2(Vector2d a, Vector2d b, Vector2d c) => (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
            bool InTri(Vector2d p, Vector2d a, Vector2d b, Vector2d c)
            {
                double c1 = Cross2(a, b, p), c2 = Cross2(b, c, p), c3 = Cross2(c, a, p);
                return c1 >= 0 && c2 >= 0 && c3 >= 0;
            }
            while (idx.Count > 3)
            {
                bool clipped = false;
                for (int i = 0; i < idx.Count; i++)
                {
                    int i0 = idx[(i + idx.Count - 1) % idx.Count];
                    int i1 = idx[i];
                    int i2 = idx[(i + 1) % idx.Count];
                    Vector2d a = poly[i0], b = poly[i1], c = poly[i2];
                    if (Cross2(a, b, c) <= 1e-14) continue;
                    bool anyIn = false;
                    for (int k = 0; k < idx.Count; k++)
                    {
                        int ik = idx[k];
                        if (ik == i0 || ik == i1 || ik == i2) continue;
                        if (InTri(poly[ik], a, b, c)) { anyIn = true; break; }
                    }
                    if (!anyIn)
                    {
                        tris.Add((i0, i1, i2));
                        idx.RemoveAt(i);
                        clipped = true;
                        break;
                    }
                }
                if (!clipped) throw new InvalidOperationException("Ear clipping failed");
            }
            if (idx.Count == 3) tris.Add((idx[0], idx[1], idx[2]));
            return tris;
        }

        static DMesh3 MakeLBlock()
        {
            // [0,2]x[0,2]x[0,1] \ (1,2]x(1,2]x[0,1], exact volume = 3.0
            var poly = new[]
            {
                new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 1),
                new Vector2d(1, 1), new Vector2d(1, 2), new Vector2d(0, 2),
            };
            return MakePrismZ(poly, 0, 1);
        }

        static DMesh3 MakeThinLBracket()
        {
            // Thin-walled 1:10 L-bracket: legs of length 1.0, thickness 0.1, depth 0.5
            var poly = new[]
            {
                new Vector2d(0, 0), new Vector2d(1.0, 0), new Vector2d(1.0, 0.1),
                new Vector2d(0.1, 0.1), new Vector2d(0.1, 1.0), new Vector2d(0, 1.0),
            };
            return MakePrismZ(poly, 0, 0.5);
        }

        static DMesh3 MakeSteppedBlockWithBoss()
        {
            // Base [0,1]x[0,1]x[0,0.5] + 1/8-scale boss [0.4375,0.5625]^2 x [0.5,0.625]
            // Built as clean union via exact boolean so it is guaranteed watertight self-intersection-free.
            var baseBox = MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 0.5));
            var boss = MakeBox(new Vector3d(0.4375, 0.4375, 0.5), new Vector3d(0.5625, 0.5625, 0.625));
            // Stitch directly on z=0.5 using slightly overlapping boolean
            boss = MakeBox(new Vector3d(0.4375, 0.4375, 0.45), new Vector3d(0.5625, 0.5625, 0.625));
            var b = new ExactMeshBoolean(baseBox, boss, ExactMeshBoolean.Operations.Union);
            if (!b.Compute() || b.Result == null) throw new InvalidOperationException("Stepped block boolean failed");
            return b.Result;
        }

        static DMesh3 MakeHollowCube()
        {
            // [0,4]^3 outer + reversed (1,3)^3 inner cavity -> 2 shells, chi = 4
            var outer = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            var inner = MakeBox(new Vector3d(1, 1, 1), new Vector3d(3, 3, 3));
            inner.ReverseOrientation();
            var editor = new MeshEditor(outer);
            editor.AppendMesh(inner);
            return outer;
        }

        static DMesh3 MakeSphere(double r = 1.0)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = r, EdgeVertices = 16 };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 MakeTorus(double R = 1.0, double r = 0.35, int nU = 48, int nV = 24)
        {
            var m = new DMesh3();
            var vid = new int[nU, nV];
            for (int i = 0; i < nU; i++)
            {
                double u = 2.0 * Math.PI * i / nU;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < nV; j++)
                {
                    double v = 2.0 * Math.PI * j / nV;
                    double cv = Math.Cos(v), sv = Math.Sin(v);
                    double rad = R + r * cv;
                    vid[i, j] = m.AppendVertex(new Vector3d(rad * cu, rad * su, r * sv));
                }
            }
            for (int i = 0; i < nU; i++)
            {
                int i1 = (i + 1) % nU;
                for (int j = 0; j < nV; j++)
                {
                    int j1 = (j + 1) % nV;
                    m.AppendTriangle(vid[i, j], vid[i1, j], vid[i1, j1]);
                    m.AppendTriangle(vid[i, j], vid[i1, j1], vid[i, j1]);
                }
            }
            if (MeshStatsHelper.ComputeSignedVolume(m) < 0) m.ReverseOrientation();
            return m;
        }

        static DMesh3 MakeFilletedBox(double half = 0.5, double fillet = 0.12)
        {
            // Rounded box via normalized-cube sphere vertices projected onto Minkowski sum of inner box and sphere of radius fillet
            var g = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 14 };
            g.Generate();
            var m = g.MakeDMesh();
            double inner = half - fillet;
            foreach (int vid in m.VertexIndices())
            {
                Vector3d n = m.GetVertex(vid).Normalized;
                // Smooth box projection: inner box point + fillet * n
                Vector3d b = new Vector3d(
                    Math.Clamp(n.x * 2.5, -inner, inner),
                    Math.Clamp(n.y * 2.5, -inner, inner),
                    Math.Clamp(n.z * 2.5, -inner, inner));
                // Project onto exact SDF surface |max(|p|-inner,0)| = fillet via simple ray normalization
                Vector3d p = m.GetVertex(vid);
                double lo = 0.0, hi = 2.0 * half;
                for (int it = 0; it < 30; it++)
                {
                    double mid = 0.5 * (lo + hi);
                    Vector3d q = mid * p;
                    Vector3d d = new Vector3d(
                        Math.Max(Math.Abs(q.x) - inner, 0),
                        Math.Max(Math.Abs(q.y) - inner, 0),
                        Math.Max(Math.Abs(q.z) - inner, 0));
                    double sdf = d.Length + Math.Min(Math.Max(Math.Abs(q.x) - inner, Math.Max(Math.Abs(q.y) - inner, Math.Abs(q.z) - inner)), 0) - fillet;
                    if (sdf < 0) lo = mid; else hi = mid;
                }
                m.SetVertex(vid, (0.5 * (lo + hi)) * p);
            }
            if (MeshStatsHelper.ComputeSignedVolume(m) < 0) m.ReverseOrientation();
            return m;
        }

        static DMesh3 MakeRotatedCube(double deg = 45.0)
        {
            var m = MakeBox(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.5, 0.5, 0.5));
            var q = Quaterniond.AxisAngleD(Vector3d.AxisZ, deg) * Quaterniond.AxisAngleD(Vector3d.AxisX, 20.0);
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, q * m.GetVertex(vid));
            return m;
        }

        static DMesh3 MakeFlangeWithHole(double rOut = 1.0, double rIn = 0.4, double h = 0.5, int segs = 40)
        {
            // Exact annular prism with through-hole (chi = 0)
            var m = new DMesh3();
            int[] ob = new int[segs], ot = new int[segs], ib = new int[segs], it = new int[segs];
            for (int i = 0; i < segs; i++)
            {
                double a = 2.0 * Math.PI * i / segs;
                double ca = Math.Cos(a), sa = Math.Sin(a);
                ob[i] = m.AppendVertex(new Vector3d(rOut * ca, rOut * sa, 0));
                ot[i] = m.AppendVertex(new Vector3d(rOut * ca, rOut * sa, h));
                ib[i] = m.AppendVertex(new Vector3d(rIn * ca, rIn * sa, 0));
                it[i] = m.AppendVertex(new Vector3d(rIn * ca, rIn * sa, h));
            }
            for (int i = 0; i < segs; i++)
            {
                int j = (i + 1) % segs;
                // Outer wall
                m.AppendTriangle(ob[i], ob[j], ot[j]); m.AppendTriangle(ob[i], ot[j], ot[i]);
                // Inner wall (normal points inward into hole)
                m.AppendTriangle(ib[j], ib[i], it[i]); m.AppendTriangle(ib[j], it[i], it[j]);
                // Top ring
                m.AppendTriangle(it[i], ot[i], ot[j]); m.AppendTriangle(it[i], ot[j], it[j]);
                // Bottom ring
                m.AppendTriangle(ib[j], ob[j], ob[i]); m.AppendTriangle(ib[j], ob[i], ib[i]);
            }
            if (MeshStatsHelper.ComputeSignedVolume(m) < 0) m.ReverseOrientation();
            return m;
        }

        static DMesh3 ScalePow2(DMesh3 src, int exp)
        {
            var m = new DMesh3(src);
            foreach (int vid in m.VertexIndices())
            {
                Vector3d v = m.GetVertex(vid);
                m.SetVertex(vid, new Vector3d(
                    Math.ScaleB(v.x, exp), Math.ScaleB(v.y, exp), Math.ScaleB(v.z, exp)));
            }
            return m;
        }

        static bool AreHexMeshesBitIdenticalScaled(SpikeHexMesh a, SpikeHexMesh b, int bScaleExp)
        {
            if (a == null || b == null) return false;
            if (a.NumVertices != b.NumVertices || a.NumHexes != b.NumHexes) return false;
            for (int i = 0; i < a.NumVertices; i++)
            {
                Vector3d va = a.Vertices[i];
                Vector3d vb = b.Vertices[i];
                if (BitConverter.DoubleToInt64Bits(va.x) != BitConverter.DoubleToInt64Bits(Math.ScaleB(vb.x, -bScaleExp)) ||
                    BitConverter.DoubleToInt64Bits(va.y) != BitConverter.DoubleToInt64Bits(Math.ScaleB(vb.y, -bScaleExp)) ||
                    BitConverter.DoubleToInt64Bits(va.z) != BitConverter.DoubleToInt64Bits(Math.ScaleB(vb.z, -bScaleExp)))
                    return false;
            }
            for (int i = 0; i < a.NumHexes; i++)
            {
                var ha = a.Hexes[i];
                var hb = b.Hexes[i];
                for (int k = 0; k < 8; k++) if (ha[k] != hb[k]) return false;
            }
            return true;
        }

        static bool TestTransitionUnit(bool debug)
        {
            // Paired 2x2x2 coarse blocks in an 8x8x8 coarse grid (parents are [0,2),[2,4),[4,6),[6,8) per axis).
            // Only the center vertex of each 2x2 coarse-to-4x4 fine face (oddCount == 2) is marked as a transition vertex.
            bool VerifyBlock(string label, Func<int, int, int, bool> refineParent)
            {
                int G = TransitionSchemesData.GridScale;
                var primal = new IntPrimalMesh();
                int rootN = 8;
                int coarseS = 2 * G;
                for (int x = 0; x < rootN; x++)
                for (int y = 0; y < rootN; y++)
                for (int z = 0; z < rootN; z++)
                {
                    if (refineParent(x / 2, y / 2, z / 2))
                    {
                        for (int dx = 0; dx < 2; dx++)
                        for (int dy = 0; dy < 2; dy++)
                        for (int dz = 0; dz < 2; dz++)
                            primal.AddCube(new Int3(x * coarseS + dx * G, y * coarseS + dy * G, z * coarseS + dz * G), G, 2);
                    }
                    else
                    {
                        primal.AddCube(new Int3(x * coarseS, y * coarseS, z * coarseS), coarseS, 1);
                    }
                }

                bool[] tVerts = new bool[primal.Verts.Count];
                for (int vid = 0; vid < primal.Verts.Count; vid++)
                {
                    int minL = int.MaxValue, maxL = -1;
                    foreach (int pid in primal.V2P[vid])
                    {
                        minL = Math.Min(minL, primal.PolyLabels[pid]);
                        maxL = Math.Max(maxL, primal.PolyLabels[pid]);
                    }
                    if (minL == maxL) continue;
                    Int3 p = primal.Verts[vid];
                    int maxCoord = rootN * coarseS;
                    bool onOuter = p.X == 0 || p.Y == 0 || p.Z == 0 ||
                                   p.X == maxCoord || p.Y == maxCoord || p.Z == maxCoord;
                    if (!onOuter && p.X % coarseS == 0 && p.Y % coarseS == 0 && p.Z % coarseS == 0)
                    {
                        int oddCount = ((p.X / coarseS) & 1) + ((p.Y / coarseS) & 1) + ((p.Z / coarseS) & 1);
                        if (oddCount == 2)
                            tVerts[vid] = true;
                    }
                }

                var outP = TransitionInstaller.Install(primal, tVerts, out int installed);
                int bad = 0, good = 0;
                for (int vid = 0; vid < outP.Verts.Count; vid++)
                {
                    if (outP.V2P[vid].Count == 0 || outP.VertIsOnSurface(vid)) continue;
                    bool ok = outP.V2E[vid].Count == 6 && outP.V2P[vid].Count == 8;
                    if (ok)
                    {
                        foreach (int eid in outP.V2E[vid])
                            if (outP.E2P[eid].Count != 4 || !outP.TryGetEdgeOrderedPolyRing(eid, out var r) || r.Count != 4)
                            { ok = false; break; }
                    }
                    if (ok) good++; else bad++;
                }
                Console.WriteLine($"  transition-unit [{label,-22}] schemes={installed,3} dualHex={good,4} nonHex={bad}");
                return bad == 0 && good > 0;
            }

            bool ok1 = VerifyBlock("paired-single", (px, py, pz) => px == 1 && py == 1 && pz == 1);
            bool ok2 = VerifyBlock("paired-concave-edge", (px, py, pz) =>
                (px == 1 && py == 1 && pz == 1) || (px == 2 && py == 1 && pz == 1) || (px == 1 && py == 2 && pz == 1));
            bool ok3 = VerifyBlock("paired-concave-corner", (px, py, pz) =>
                px >= 1 && px <= 2 && py >= 1 && py <= 2 && pz >= 1 && pz <= 2 && !(px == 2 && py == 2 && pz == 2));
            return ok1 && ok2 && ok3;
        }

        static int RunCanaries(bool debug, string outCsv)
        {
            Console.WriteLine("=== Stage 0 HexMeshSpike: Self-Tests & Canaries ===");
            var (oracleOk, oracleDetail) = HexMeshOracle.RunSelfTest();
            Console.WriteLine($"Oracle self-test: {(oracleOk ? "PASS" : "FAIL")} ({oracleDetail})");
            if (!oracleOk) return 2;

            bool transOk = TestTransitionUnit(debug);
            Console.WriteLine($"Transition unit test: {(transOk ? "PASS" : "FAIL")}");

            // Clean-input refusal tests
            var openBox = MakeBox(Vector3d.Zero, Vector3d.One);
            openBox.RemoveTriangle(0);
            var openRes = OctreeDualMesher.Mesh(openBox);
            Console.WriteLine($"Refusal (open box): status={openRes.Status} (expected NotCleanInput) reason={openRes.Reason}");

            var selfInt = MakeBox(Vector3d.Zero, Vector3d.One);
            var box2 = MakeBox(new Vector3d(0.5, 0.5, 0.5), new Vector3d(1.5, 1.5, 1.5));
            new MeshEditor(selfInt).AppendMesh(box2);
            var siRes = OctreeDualMesher.Mesh(selfInt);
            Console.WriteLine($"Refusal (self-intersecting): status={siRes.Status} (expected NotCleanInput) reason={siRes.Reason}");

            var canaries = new List<(string name, DMesh3 mesh, OctreeDualOptions opts, int? exactHexes, double? minMSJ, double? minASJ, bool expectExact)>
            {
                ("cube-n4", MakeBox(Vector3d.Zero, Vector3d.One),
                    new OctreeDualOptions { UniformGrid = true, UniformCellsPerAxis = 4, DebugLog = debug }, 64, 0.999999, 0.999999, true),
                ("cube-n8", MakeBox(Vector3d.Zero, Vector3d.One),
                    new OctreeDualOptions { UniformGrid = true, UniformCellsPerAxis = 8, DebugLog = debug }, 512, 0.999999, 0.999999, true),
                ("L-block-k2", MakeLBlock(),
                    new OctreeDualOptions { UniformGrid = true, UniformCellsPerAxis = 4, DebugLog = debug }, 24, 0.999999, 0.999999, true),
                ("stepped-boss", MakeSteppedBlockWithBoss(),
                    new OctreeDualOptions { BaseDepth = 3, SurfaceDepth = 5, MaxOctreeDepth = 6, DebugLog = debug }, null, 0.15, null, false),
                ("hollow-cube", MakeHollowCube(),
                    new OctreeDualOptions { UniformGrid = true, UniformCellsPerAxis = 4, DebugLog = debug }, null, 0.999999, 0.999999, true),
                ("sphere", MakeSphere(1.0),
                    new OctreeDualOptions { BaseDepth = 3, SurfaceDepth = 4, MaxOctreeDepth = 5, DebugLog = debug }, null, 0.25, 0.70, false),
                ("torus", MakeTorus(1.0, 0.35),
                    new OctreeDualOptions { BaseDepth = 3, SurfaceDepth = 5, MaxOctreeDepth = 6, DebugLog = debug }, null, 0.25, 0.70, false),
                ("filleted-box", MakeFilletedBox(0.5, 0.12),
                    new OctreeDualOptions { BaseDepth = 3, SurfaceDepth = 4, MaxOctreeDepth = 5, DebugLog = debug }, null, 0.25, 0.70, false),
                ("rotated-cube-45", MakeRotatedCube(45.0),
                    new OctreeDualOptions { BaseDepth = 3, SurfaceDepth = 4, MaxOctreeDepth = 5, DebugLog = debug }, null, 0.15, null, false),
                ("flange-hole", MakeFlangeWithHole(1.0, 0.4, 0.5),
                    new OctreeDualOptions { BaseDepth = 3, SurfaceDepth = 5, MaxOctreeDepth = 6, DebugLog = debug }, null, 0.15, null, false),
                ("thin-L-bracket", MakeThinLBracket(),
                    new OctreeDualOptions { BaseDepth = 3, SurfaceDepth = 5, MaxOctreeDepth = 6, DebugLog = debug }, null, 0.15, null, false),
            };

            Console.WriteLine();
            Console.WriteLine($"{"Name",-18} {"Status",-18} {"Hexes",7} {"D",2} {"Sch",4} {"NH",3} {"Pil",3} {"MSJ",7} {"ASJ",7} {"P01",7} {"HD%",7} {"VolE%",7} {"Time",6} {"2^-10",5} {"2^10",5} {"Rep",4} {"Note"}");
            bool allOk = true;
            var csvRows = new List<string> { "name,status,hexes,depth,schemes,non_hex,pillowed,msj,asj,p01,hausdorff_rel,vol_err,wall_s,pow2_small_exact,pow2_large_exact,repeat_exact,reason" };

            foreach (var c in canaries)
            {
                var r1 = OctreeDualMesher.Mesh(c.mesh, c.opts);
                var rRep = OctreeDualMesher.Mesh(c.mesh, c.opts);
                var rSmall = OctreeDualMesher.Mesh(ScalePow2(c.mesh, -10), c.opts);
                var rLarge = OctreeDualMesher.Mesh(ScalePow2(c.mesh, 10), c.opts);

                bool repOk = r1.Status == rRep.Status && AreHexMeshesBitIdenticalScaled(r1.HexMesh, rRep.HexMesh, 0);
                bool smallOk = r1.Status == rSmall.Status && AreHexMeshesBitIdenticalScaled(r1.HexMesh, rSmall.HexMesh, -10);
                bool largeOk = r1.Status == rLarge.Status && AreHexMeshesBitIdenticalScaled(r1.HexMesh, rLarge.HexMesh, 10);

                string note = r1.Reason ?? "";
                bool pass = r1.Status == HexMeshStatus.Success && r1.OracleReason == null && repOk && smallOk && largeOk;
                if (c.exactHexes.HasValue && r1.HexMesh?.NumHexes != c.exactHexes.Value)
                { pass = false; note += $" [hexes!={c.exactHexes}]"; }
                if (c.minMSJ.HasValue && (r1.Quality == null || r1.Quality.MinSJ < c.minMSJ.Value))
                { pass = false; note += $" [MSJ<{c.minMSJ}]"; }
                if (c.minASJ.HasValue && (r1.Quality == null || r1.Quality.AvgSJ < c.minASJ.Value))
                { pass = false; note += $" [ASJ<{c.minASJ}]"; }
                if (c.expectExact && (r1.HausdorffRelDiag > 1e-12 || r1.RelVolumeError > 1e-12 || r1.Quality?.NumIrregularInteriorEdges != 0))
                { pass = false; note += $" [exact check failed]"; }

                if (!pass) allOk = false;

                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "{0,-18} {1,-18} {2,7} {3,2} {4,4} {5,3} {6,3} {7,7:F4} {8,7:F4} {9,7:F4} {10,7:F3} {11,7:F3} {12,6:F2} {13,5} {14,5} {15,4} {16}",
                    c.name, r1.Status, r1.HexMesh?.NumHexes ?? 0, r1.DepthUsed, r1.SchemesInstalled,
                    r1.NonHexDualCells, r1.Pillowed ? "Y" : "N",
                    r1.Quality?.MinSJ ?? 0, r1.Quality?.AvgSJ ?? 0, r1.Quality?.P01SJ ?? 0,
                    r1.HausdorffRelDiag * 100.0, r1.RelVolumeError * 100.0, r1.WallSeconds,
                    smallOk ? "OK" : "DIFF", largeOk ? "OK" : "DIFF", repOk ? "OK" : "DIFF",
                    note));

                csvRows.Add(string.Format(CultureInfo.InvariantCulture,
                    "{0},{1},{2},{3},{4},{5},{6},{7:G8},{8:G8},{9:G8},{10:G8},{11:G8},{12:F3},{13},{14},{15},\"{16}\"",
                    c.name, r1.Status, r1.HexMesh?.NumHexes ?? 0, r1.DepthUsed, r1.SchemesInstalled,
                    r1.NonHexDualCells, r1.Pillowed, r1.Quality?.MinSJ ?? 0, r1.Quality?.AvgSJ ?? 0, r1.Quality?.P01SJ ?? 0,
                    r1.HausdorffRelDiag, r1.RelVolumeError, r1.WallSeconds, smallOk, largeOk, repOk, note.Replace("\"", "'")));
            }

            if (outCsv != null) File.WriteAllLines(outCsv, csvRows);
            Console.WriteLine($"\nCanaries summary: {(allOk ? "ALL PASS" : "SOME FAILED")}");
            return allOk ? 0 : 1;
        }

        // ------------------------------------------------------------------
        // Real-data corpus runners: HexMe & Thingi10K
        // ------------------------------------------------------------------

        static int RunHexMe(string cacheDir, bool debug, string outCsv, int limit, int skip = 0, HashSet<string> nameFilter = null)
        {
            string hexmeDir = Path.Combine(cacheDir, "hexme");
            string manifestPath = Path.Combine(hexmeDir, "manifest.json");
            if (!File.Exists(manifestPath))
            {
                Console.Error.WriteLine($"Missing {manifestPath}. Run fetch_data.py first.");
                return 2;
            }

            using var doc = JsonDocument.Parse(File.ReadAllText(manifestPath));
            var files = doc.RootElement.GetProperty("files").EnumerateArray()
                .Select(e => e.GetProperty("path").GetString())
                .ToList();

            // Group by base model name (e.g. s01c_cube.vtk -> key "s01_cube", variant 'c'/'u', skipping 'b')
            var rx = new System.Text.RegularExpressions.Regex(@"^([a-z]\d+)([cub])_(.+)$", System.Text.RegularExpressions.RegexOptions.IgnoreCase);
            var groups = new SortedDictionary<string, (string cPath, string uPath)>();
            foreach (var rel in files)
            {
                string full = Path.Combine(hexmeDir, rel);
                string fn = Path.GetFileNameWithoutExtension(rel);
                var m = rx.Match(fn);
                if (!m.Success) continue;
                string variant = m.Groups[2].Value.ToLowerInvariant();
                if (variant == "b") continue;
                string key = $"{m.Groups[1].Value.ToLowerInvariant()}_{m.Groups[3].Value}";
                groups.TryGetValue(key, out var g);
                if (variant == "c") g.cPath = full;
                else if (variant == "u") g.uPath = full;
                groups[key] = g;
            }

            var items = new List<(string name, Func<DMesh3> load)>();
            foreach (var kv in groups.Skip(skip).Take(limit))
            {
                if (nameFilter != null && !nameFilter.Contains(kv.Key)) continue;
                string cP = kv.Value.cPath, uP = kv.Value.uPath;
                items.Add((kv.Key, () =>
                {
                    DMesh3 m = null;
                    if (cP != null)
                    {
                        m = HexMeVtkReader.ReadBoundarySurface(cP, out _, out _);
                        if (!string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(m, true)) && uP != null)
                            m = HexMeVtkReader.ReadBoundarySurface(uP, out _, out _);
                    }
                    else if (uP != null)
                    {
                        m = HexMeVtkReader.ReadBoundarySurface(uP, out _, out _);
                    }
                    return m;
                }));
            }

            return RunCorpus("HexMe", items, debug, outCsv);
        }

        static int RunThingi(string cacheDir, bool debug, string outCsv, int limit, int skip = 0, HashSet<string> nameFilter = null)
        {
            string thingiDir = Path.Combine(cacheDir, "thingi10k");
            string manifestPath = Path.Combine(thingiDir, "manifest.json");
            if (!File.Exists(manifestPath))
            {
                Console.Error.WriteLine($"Missing {manifestPath}. Run fetch_data.py first.");
                return 2;
            }

            using var doc = JsonDocument.Parse(File.ReadAllText(manifestPath));
            var items = new List<(string name, Func<DMesh3> load)>();
            foreach (var el in doc.RootElement.GetProperty("files").EnumerateArray().Skip(skip).Take(limit))
            {
                string id = el.GetProperty("id").GetString();
                if (nameFilter != null && !nameFilter.Contains(id)) continue;
                string fn = el.GetProperty("file").GetString();
                string full = Path.Combine(thingiDir, "meshes", fn);
                items.Add((id, (Func<DMesh3>)(() => StandardMeshReader.ReadMesh(full))));
            }
            return RunCorpus("Thingi10K", items, debug, outCsv);
        }

        static int RunCorpus(string corpusName, List<(string name, Func<DMesh3> load)> items, bool debug, string outCsv)
        {
            Console.WriteLine($"=== Stage 0 HexMeshSpike: {corpusName} ({items.Count} models) ===");
            var opts = new OctreeDualOptions
            {
                BaseDepth = 3,
                SurfaceDepth = 5,
                MaxOctreeDepth = 9,
                MaxHexes = 250_000,
                TimeoutSeconds = 60.0,
                AllowDepthRetry = true,
                EnableFitting = true,
                DebugLog = debug,
            };

            const string header = "name,tris,status,hexes,depth,schemes,non_hex,pillowed,msj,asj,p01,hausdorff_rel,vol_err,wall_s,oracle_ok,reason";
            if (outCsv != null) File.WriteAllText(outCsv, header + Environment.NewLine);
            var results = new List<(string name, int tris, OctreeDualResult r)>();

            int idx = 0;
            foreach (var (name, load) in items)
            {
                idx++;
                DMesh3 m;
                try
                {
                    m = load();
                }
                catch (Exception ex)
                {
                    var fr = new OctreeDualResult { Status = HexMeshStatus.NotCleanInput, Reason = $"load error: {ex.Message}" };
                    results.Add((name, 0, fr));
                    Console.WriteLine($"[{idx,3}/{items.Count}] {name,-26} LOAD_ERR {ex.Message}");
                    continue;
                }

                var r = OctreeDualMesher.Mesh(m, opts);
                results.Add((name, m.TriangleCount, r));
                bool oracleOk = r.Status == HexMeshStatus.Success && r.OracleReason == null;
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "[{0,3}/{1}] {2,-26} {3,-18} tris={4,6} hex={5,7} d={6} msj={7,6:F3} asj={8,6:F3} hd={9,5:F2}% ve={10,5:F2}% t={11,5:F2}s {12}",
                    idx, items.Count, name, r.Status, m.TriangleCount, r.HexMesh?.NumHexes ?? 0, r.DepthUsed,
                    r.Quality?.MinSJ ?? 0, r.Quality?.AvgSJ ?? 0,
                    r.HausdorffRelDiag * 100.0, r.RelVolumeError * 100.0, r.WallSeconds,
                    r.Reason));

                if (outCsv != null)
                {
                    string row = string.Format(CultureInfo.InvariantCulture,
                        "{0},{1},{2},{3},{4},{5},{6},{7},{8:G8},{9:G8},{10:G8},{11:G8},{12:G8},{13:F3},{14},\"{15}\"",
                        name, m.TriangleCount, r.Status, r.HexMesh?.NumHexes ?? 0, r.DepthUsed, r.SchemesInstalled,
                        r.NonHexDualCells, r.Pillowed, r.Quality?.MinSJ ?? 0, r.Quality?.AvgSJ ?? 0, r.Quality?.P01SJ ?? 0,
                        r.HausdorffRelDiag, r.RelVolumeError, r.WallSeconds, oracleOk, (r.Reason ?? "").Replace("\"", "'"));
                    File.AppendAllText(outCsv, row + Environment.NewLine);
                }
            }

            // Summary against locked #3092 thresholds
            int notClean = results.Count(x => x.r.Status == HexMeshStatus.NotCleanInput);
            int budget = results.Count(x => x.r.Status == HexMeshStatus.HexBudgetExceeded);
            var resolvable = results.Where(x => x.r.Status != HexMeshStatus.NotCleanInput && x.r.Status != HexMeshStatus.HexBudgetExceeded).ToList();
            var successes = resolvable.Where(x => x.r.Status == HexMeshStatus.Success).ToList();
            int oraclePass = successes.Count(x => x.r.OracleReason == null);
            int posMsj = successes.Count(x => x.r.Quality != null && x.r.Quality.MinSJ > 0);
            int p01Ok = successes.Count(x => x.r.Quality != null && x.r.Quality.P01SJ >= 0.25);

            double Median(IEnumerable<double> vals)
            {
                var s = vals.OrderBy(v => v).ToArray();
                if (s.Length == 0) return 0;
                return s.Length % 2 == 1 ? s[s.Length / 2] : 0.5 * (s[s.Length / 2 - 1] + s[s.Length / 2]);
            }
            double P95(IEnumerable<double> vals)
            {
                var s = vals.OrderBy(v => v).ToArray();
                if (s.Length == 0) return 0;
                double idx95 = 0.95 * (s.Length - 1);
                int lo = (int)Math.Floor(idx95), hi = Math.Min(s.Length - 1, lo + 1);
                return s[lo] * (1 - (idx95 - lo)) + s[hi] * (idx95 - lo);
            }

            Console.WriteLine();
            Console.WriteLine($"--- {corpusName} Summary (#3092 locked gates) ---");
            Console.WriteLine($"Total={results.Count}, NotClean={notClean}, BudgetExceeded={budget}, Resolvable={resolvable.Count}, Success={successes.Count} ({(resolvable.Count > 0 ? 100.0 * successes.Count / resolvable.Count : 0):F1}%)");
            foreach (var grp in results.GroupBy(x => x.r.Status).OrderByDescending(g => g.Count()))
                Console.WriteLine($"  {grp.Key,-22}: {grp.Count()}");
            if (successes.Count > 0)
            {
                Console.WriteLine($"Oracle pass           : {oraclePass}/{successes.Count} ({100.0 * oraclePass / successes.Count:F1}%) [gate 100.0%]");
                Console.WriteLine($"MSJ > 0               : {posMsj}/{successes.Count} ({100.0 * posMsj / successes.Count:F1}%) [gate 100.0%]");
                Console.WriteLine($"Median MSJ            : {Median(successes.Select(x => x.r.Quality.MinSJ)):F4} [gate >= 0.15, kill < 0.10]");
                Console.WriteLine($"Median ASJ            : {Median(successes.Select(x => x.r.Quality.AvgSJ)):F4} [gate >= 0.65, kill < 0.55]");
                Console.WriteLine($"p01(SJ) >= 0.25       : {p01Ok}/{successes.Count} ({100.0 * p01Ok / successes.Count:F1}%) [gate >= 90%]");
                Console.WriteLine($"Median Hausdorff %diag: {100 * Median(successes.Select(x => x.r.HausdorffRelDiag)):F3}% [gate <= 0.5%]");
                Console.WriteLine($"p95    Hausdorff %diag: {100 * P95(successes.Select(x => x.r.HausdorffRelDiag)):F3}% [gate <= 2.0%]");
                Console.WriteLine($"Median RelVolErr %    : {100 * Median(successes.Select(x => x.r.RelVolumeError)):F3}% [gate <= 1.0%]");
                Console.WriteLine($"Median WallTime s     : {Median(successes.Select(x => x.r.WallSeconds)):F2}s [gate <= 10s, kill > 20s]");
                Console.WriteLine($"Flagged > 20s         : {successes.Count(x => x.r.WallSeconds > 20.0)}");
            }
            return 0;
        }
    }
}
