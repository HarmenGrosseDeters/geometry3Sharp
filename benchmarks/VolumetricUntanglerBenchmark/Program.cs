using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.Json;
using System.Text.RegularExpressions;
using g3;
using gs;

namespace VolumetricUntanglerBenchmark
{
    class Program
    {
        const double UntangleTimeoutSeconds = 30.0;
        const double PrepTimeoutSeconds = 30.0;

        const string CsvHeader =
            "corpus,name,elem_type,elems,free_vtx,status,init_invalid,final_invalid,stages,sweeps,untangle_s,prep_s,min_sj,oracle_ok,boundary_exact,note";

        static readonly int[][] LocalTetEdges = {
            new[] { 0, 1 }, new[] { 0, 2 }, new[] { 0, 3 },
            new[] { 1, 2 }, new[] { 1, 3 }, new[] { 2, 3 }
        };

        static readonly int[][] LocalHexFaces = {
            new[] { 0, 3, 2, 1 }, new[] { 4, 5, 6, 7 }, new[] { 0, 1, 5, 4 },
            new[] { 1, 2, 6, 5 }, new[] { 2, 3, 7, 6 }, new[] { 3, 0, 4, 7 }
        };

        static readonly int[][] LocalHexEdges = {
            new[] { 0, 1 }, new[] { 1, 2 }, new[] { 2, 3 }, new[] { 3, 0 },
            new[] { 4, 5 }, new[] { 5, 6 }, new[] { 6, 7 }, new[] { 7, 4 },
            new[] { 0, 4 }, new[] { 1, 5 }, new[] { 2, 6 }, new[] { 3, 7 }
        };

        static string GetArg(string[] args, string flag)
        {
            for (int i = 0; i < args.Length - 1; i++)
                if (args[i] == flag) return args[i + 1];
            return null;
        }

        static int GetIntArg(string[] args, string flag, int def)
        {
            string s = GetArg(args, flag);
            return s != null ? int.Parse(s, CultureInfo.InvariantCulture) : def;
        }

        static string TryGitHead()
        {
            try {
                var psi = new ProcessStartInfo("git", "rev-parse HEAD") {
                    RedirectStandardOutput = true,
                    RedirectStandardError = true,
                    UseShellExecute = false,
                    CreateNoWindow = true
                };
                using var p = Process.Start(psi);
                if (p == null) return "unknown";
                string output = p.StandardOutput.ReadToEnd().Trim();
                p.WaitForExit(3000);
                return p.ExitCode == 0 && output.Length > 0 ? output : "unknown";
            } catch {
                return "unknown";
            }
        }

        static string CsvEsc(string s)
        {
            if (string.IsNullOrEmpty(s)) return "";
            s = s.Replace("\r", " ").Replace("\n", " ");
            if (s.Contains(',') || s.Contains('"')) return "\"" + s.Replace("\"", "\"\"") + "\"";
            return s;
        }

        static StreamWriter OpenCsv(string path)
        {
            if (string.IsNullOrEmpty(path)) return null;
            string dir = Path.GetDirectoryName(path);
            if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
            var w = new StreamWriter(path, false);
            w.WriteLine(CsvHeader);
            w.Flush();
            return w;
        }

        static void WriteRow(
            StreamWriter w, string corpus, string name, string elemType,
            int elems, int freeVtx, string status, int initInv, int finalInv,
            int stages, int sweeps, double untangleS, double prepS,
            string minSj, bool oracleOk, bool bndExact, string note)
        {
            if (w == null) return;
            w.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "{0},{1},{2},{3},{4},{5},{6},{7},{8},{9},{10:F4},{11:F4},{12},{13},{14},{15}",
                CsvEsc(corpus), CsvEsc(name), elemType, elems, freeVtx,
                CsvEsc(status), initInv, finalInv, stages, sweeps,
                untangleS, prepS, minSj, oracleOk, bndExact, CsvEsc(note)));
            w.Flush();
        }

        sealed class FastScanner : IDisposable
        {
            readonly StreamReader _sr;
            string _line = "";
            int _pos = 0;

            public FastScanner(string path) { _sr = new StreamReader(path, Encoding.ASCII, false, 1 << 20); }
            public void Dispose() => _sr.Dispose();

            public string Next()
            {
                while (true) {
                    while (_pos < _line.Length && _line[_pos] <= ' ') _pos++;
                    if (_pos < _line.Length) {
                        int start = _pos;
                        while (_pos < _line.Length && _line[_pos] > ' ') _pos++;
                        return _line.Substring(start, _pos - start);
                    }
                    _line = _sr.ReadLine();
                    if (_line == null) return null;
                    _pos = 0;
                }
            }
        }

        readonly struct TriKey : IEquatable<TriKey>
        {
            public readonly int A, B, C;
            public TriKey(int a, int b, int c)
            {
                if (a > b) (a, b) = (b, a);
                if (b > c) (b, c) = (c, b);
                if (a > b) (a, b) = (b, a);
                A = a; B = b; C = c;
            }
            public bool Equals(TriKey o) => A == o.A && B == o.B && C == o.C;
            public override bool Equals(object o) => o is TriKey t && Equals(t);
            public override int GetHashCode() => HashCode.Combine(A, B, C);
        }

        readonly struct QuadKey : IEquatable<QuadKey>
        {
            public readonly int A, B, C, D;
            public QuadKey(int a, int b, int c, int d)
            {
                int[] arr = { a, b, c, d };
                Array.Sort(arr);
                A = arr[0]; B = arr[1]; C = arr[2]; D = arr[3];
            }
            public bool Equals(QuadKey o) => A == o.A && B == o.B && C == o.C && D == o.D;
            public override bool Equals(object o) => o is QuadKey q && Equals(q);
            public override int GetHashCode() => HashCode.Combine(A, B, C, D);
        }

        static bool ReadVtkUnstructured(
            string path, out List<Vector3d> verts, out int[][] cells, out byte[] cellTypes, out string error)
        {
            verts = new List<Vector3d>();
            cells = null;
            cellTypes = null;
            error = null;
            int nCells = 0;

            using (var sc = new FastScanner(path)) {
                while (true) {
                    string tok = sc.Next();
                    if (tok == null) break;
                    if (tok.Equals("POINTS", StringComparison.OrdinalIgnoreCase)) {
                        int n = int.Parse(sc.Next(), CultureInfo.InvariantCulture);
                        _ = sc.Next();
                        verts.Capacity = n;
                        for (int i = 0; i < n; i++) {
                            double x = double.Parse(sc.Next(), CultureInfo.InvariantCulture);
                            double y = double.Parse(sc.Next(), CultureInfo.InvariantCulture);
                            double z = double.Parse(sc.Next(), CultureInfo.InvariantCulture);
                            verts.Add(new Vector3d(x, y, z));
                        }
                    } else if (tok.Equals("CELLS", StringComparison.OrdinalIgnoreCase)) {
                        nCells = int.Parse(sc.Next(), CultureInfo.InvariantCulture);
                        _ = sc.Next();
                        cells = new int[nCells][];
                        for (int i = 0; i < nCells; i++) {
                            int k = int.Parse(sc.Next(), CultureInfo.InvariantCulture);
                            var c = new int[k];
                            for (int j = 0; j < k; j++)
                                c[j] = int.Parse(sc.Next(), CultureInfo.InvariantCulture);
                            cells[i] = c;
                        }
                    } else if (tok.Equals("CELL_TYPES", StringComparison.OrdinalIgnoreCase)) {
                        int nTypes = int.Parse(sc.Next(), CultureInfo.InvariantCulture);
                        cellTypes = new byte[nTypes];
                        for (int i = 0; i < nTypes; i++)
                            cellTypes[i] = (byte)int.Parse(sc.Next(), CultureInfo.InvariantCulture);
                        break;
                    }
                }
            }

            if (cells == null || cellTypes == null || cellTypes.Length != nCells) {
                error = "invalid VTK cells/types";
                return false;
            }
            return true;
        }

        static TetMesh3 ReadVtkTetMesh(string path, out string error)
        {
            if (!ReadVtkUnstructured(path, out var verts, out var cells, out var cellTypes, out error))
                return null;

            var mesh = new TetMesh3();
            var usedMap = new int[verts.Count];
            Array.Fill(usedMap, -1);
            int MapV(int old)
            {
                int m = usedMap[old];
                if (m >= 0) return m;
                m = mesh.Vertices.Count;
                mesh.Vertices.Add(verts[old]);
                usedMap[old] = m;
                return m;
            }

            var faceMap = new Dictionary<TriKey, (int count, int a, int b, int c)>();
            void AddFace(int a, int b, int c)
            {
                var k = new TriKey(a, b, c);
                if (faceMap.TryGetValue(k, out var cur))
                    faceMap[k] = (cur.count + 1, cur.a, cur.b, cur.c);
                else
                    faceMap[k] = (1, a, b, c);
            }

            for (int i = 0; i < cells.Length; i++) {
                if (cellTypes[i] != 10 || cells[i].Length != 4) continue;
                int[] c = cells[i];
                int i0 = MapV(c[0]), i1 = MapV(c[1]), i2 = MapV(c[2]), i3 = MapV(c[3]);
                double o = ExactPredicates.Orient3d(mesh.Vertices[i0], mesh.Vertices[i1], mesh.Vertices[i2], mesh.Vertices[i3]);
                if (o < 0) (i1, i2) = (i2, i1);
                mesh.Tets.Add(new Index4i(i0, i1, i2, i3));
                AddFace(i0, i2, i1);
                AddFace(i0, i1, i3);
                AddFace(i1, i2, i3);
                AddFace(i2, i0, i3);
            }

            if (mesh.Tets.Count == 0) {
                error = "no VTK_TETRA cells";
                return null;
            }

            foreach (var kv in faceMap) {
                if (kv.Value.count == 1)
                    mesh.BoundaryTriangles.Add(new Index3i(kv.Value.a, kv.Value.b, kv.Value.c));
            }
            return mesh;
        }

        static bool ReadVtkHexMesh(string path, out List<Vector3d> outVerts, out List<int[]> outHexes, out string error)
        {
            outVerts = null;
            outHexes = null;
            if (!ReadVtkUnstructured(path, out var verts, out var cells, out var cellTypes, out error))
                return false;

            var mappedVerts = new List<Vector3d>();
            var mappedHexes = new List<int[]>();
            var usedMap = new int[verts.Count];
            Array.Fill(usedMap, -1);
            int MapV(int old)
            {
                int m = usedMap[old];
                if (m >= 0) return m;
                m = mappedVerts.Count;
                mappedVerts.Add(verts[old]);
                usedMap[old] = m;
                return m;
            }

            for (int i = 0; i < cells.Length; i++) {
                if (cellTypes[i] != 12 || cells[i].Length != 8) continue;
                int[] c = cells[i];
                mappedHexes.Add(new[] {
                    MapV(c[0]), MapV(c[1]), MapV(c[2]), MapV(c[3]),
                    MapV(c[4]), MapV(c[5]), MapV(c[6]), MapV(c[7])
                });
            }

            if (mappedHexes.Count == 0) {
                error = "no VTK_HEXAHEDRON cells";
                return false;
            }
            outVerts = mappedVerts;
            outHexes = mappedHexes;
            return true;
        }

        static Vector3d RandomUnitVector(Random rng)
        {
            while (true) {
                double z = rng.NextDouble() * 2.0 - 1.0;
                double phi = rng.NextDouble() * 2.0 * Math.PI;
                double r = Math.Sqrt(Math.Max(0.0, 1.0 - z * z));
                var v = new Vector3d(r * Math.Cos(phi), r * Math.Sin(phi), z);
                if (v.LengthSquared > 0.25) return v;
            }
        }

        static bool VerifyPinnedBoundaryExact(IReadOnlyList<Vector3d> orig, IReadOnlyList<Vector3d> outV, bool[] isBnd)
        {
            if (outV == null || outV.Count != orig.Count) return false;
            for (int i = 0; i < orig.Count; i++) {
                if (isBnd[i] && (orig[i].x != outV[i].x || orig[i].y != outV[i].y || orig[i].z != outV[i].z))
                    return false;
            }
            return true;
        }

        static double Median(double[] xs)
        {
            Array.Sort(xs);
            return xs[xs.Length / 2];
        }

        static TetMesh3 MakeTetGrid(int n, out List<int> interior)
        {
            var mesh = new TetMesh3();
            int stride = n + 1;
            int Idx(int ix, int iy, int iz) => (iz * stride + iy) * stride + ix;
            interior = new List<int>();
            for (int iz = 0; iz <= n; iz++)
                for (int iy = 0; iy <= n; iy++)
                    for (int ix = 0; ix <= n; ix++) {
                        mesh.Vertices.Add(new Vector3d((double)ix / n, (double)iy / n, (double)iz / n));
                        if (ix > 0 && ix < n && iy > 0 && iy < n && iz > 0 && iz < n)
                            interior.Add(Idx(ix, iy, iz));
                    }
            for (int iz = 0; iz < n; iz++)
                for (int iy = 0; iy < n; iy++)
                    for (int ix = 0; ix < n; ix++) {
                        int v0 = Idx(ix, iy, iz), v1 = Idx(ix + 1, iy, iz), v2 = Idx(ix + 1, iy + 1, iz), v3 = Idx(ix, iy + 1, iz);
                        int v4 = Idx(ix, iy, iz + 1), v5 = Idx(ix + 1, iy, iz + 1), v6 = Idx(ix + 1, iy + 1, iz + 1), v7 = Idx(ix, iy + 1, iz + 1);
                        mesh.Tets.Add(new Index4i(v0, v1, v2, v6));
                        mesh.Tets.Add(new Index4i(v0, v2, v3, v6));
                        mesh.Tets.Add(new Index4i(v0, v3, v7, v6));
                        mesh.Tets.Add(new Index4i(v0, v7, v4, v6));
                        mesh.Tets.Add(new Index4i(v0, v4, v5, v6));
                        mesh.Tets.Add(new Index4i(v0, v5, v1, v6));
                    }
            for (int iy = 0; iy < n; iy++)
                for (int ix = 0; ix < n; ix++) {
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, iy, 0), Idx(ix + 1, iy + 1, 0), Idx(ix + 1, iy, 0)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, iy, 0), Idx(ix, iy + 1, 0), Idx(ix + 1, iy + 1, 0)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, iy, n), Idx(ix + 1, iy, n), Idx(ix + 1, iy + 1, n)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, iy, n), Idx(ix + 1, iy + 1, n), Idx(ix, iy + 1, n)));
                }
            for (int iz = 0; iz < n; iz++)
                for (int ix = 0; ix < n; ix++) {
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, 0, iz), Idx(ix + 1, 0, iz), Idx(ix + 1, 0, iz + 1)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, 0, iz), Idx(ix + 1, 0, iz + 1), Idx(ix, 0, iz + 1)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, n, iz), Idx(ix + 1, n, iz + 1), Idx(ix + 1, n, iz)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(ix, n, iz), Idx(ix, n, iz + 1), Idx(ix + 1, n, iz + 1)));
                }
            for (int iz = 0; iz < n; iz++)
                for (int iy = 0; iy < n; iy++) {
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(0, iy, iz), Idx(0, iy, iz + 1), Idx(0, iy + 1, iz + 1)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(0, iy, iz), Idx(0, iy + 1, iz + 1), Idx(0, iy + 1, iz)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(n, iy, iz), Idx(n, iy + 1, iz), Idx(n, iy + 1, iz + 1)));
                    mesh.BoundaryTriangles.Add(new Index3i(Idx(n, iy, iz), Idx(n, iy + 1, iz + 1), Idx(n, iy, iz + 1)));
                }
            return mesh;
        }

        static void MakeHexGrid(int n, out List<Vector3d> verts, out List<int[]> hexes, out List<int> interior)
        {
            verts = new List<Vector3d>();
            hexes = new List<int[]>();
            interior = new List<int>();
            int stride = n + 1;
            int Idx(int ix, int iy, int iz) => (iz * stride + iy) * stride + ix;
            for (int iz = 0; iz <= n; iz++)
                for (int iy = 0; iy <= n; iy++)
                    for (int ix = 0; ix <= n; ix++) {
                        verts.Add(new Vector3d((double)ix / n, (double)iy / n, (double)iz / n));
                        if (ix > 0 && ix < n && iy > 0 && iy < n && iz > 0 && iz < n)
                            interior.Add(Idx(ix, iy, iz));
                    }
            for (int iz = 0; iz < n; iz++)
                for (int iy = 0; iy < n; iy++)
                    for (int ix = 0; ix < n; ix++) {
                        hexes.Add(new[] {
                            Idx(ix, iy, iz), Idx(ix + 1, iy, iz), Idx(ix + 1, iy + 1, iz), Idx(ix, iy + 1, iz),
                            Idx(ix, iy, iz + 1), Idx(ix + 1, iy, iz + 1), Idx(ix + 1, iy + 1, iz + 1), Idx(ix, iy + 1, iz + 1)
                        });
                    }
        }

        static int RunCanaries(string outCsv)
        {
            using var w = OpenCsv(outCsv);
            bool allPass = true;

            List<int> ti;
            TetMesh3 tm = MakeTetGrid(4, out ti);
            var rng1 = new Random(42);
            foreach (int vid in ti) {
                tm.Vertices[vid] = new Vector3d(
                    0.1 + 0.8 * rng1.NextDouble(),
                    0.1 + 0.8 * rng1.NextDouble(),
                    0.1 + 0.8 * rng1.NextDouble());
            }
            var sw1 = Stopwatch.StartNew();
            var r1 = new VolumetricMeshUntangler(tm) { EnableParallel = true }.Compute();
            sw1.Stop();
            var bnd1 = new bool[tm.Vertices.Count];
            foreach (Index3i f in tm.BoundaryTriangles) { bnd1[f.a] = bnd1[f.b] = bnd1[f.c] = true; }
            bool bndEx1 = VerifyPinnedBoundaryExact(tm.Vertices, r1.Vertices, bnd1);
            bool ok1 = r1.Status == VolumetricUntangleStatus.Success && r1.InitialInvalidElements > 0 &&
                       r1.FinalInvalidElements == 0 && TetMeshQuality.NotValidReason(r1.TetMesh) == null &&
                       bndEx1 && sw1.Elapsed.TotalSeconds < 1.0;
            WriteRow(w, "canary", "canary-tet-cube-n4", "tet", tm.Tets.Count, ti.Count, r1.Status.ToString(),
                r1.InitialInvalidElements, r1.FinalInvalidElements, r1.StagesUsed, r1.SweepsUsed,
                sw1.Elapsed.TotalSeconds, 0, "", ok1, bndEx1, ok1 ? "" : "CANARY_FAIL");
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "canary-tet-cube-n4: ok={0} inv={1}->{2} t={3:F3}s", ok1, r1.InitialInvalidElements, r1.FinalInvalidElements, sw1.Elapsed.TotalSeconds));
            allPass &= ok1;

            List<Vector3d> hv; List<int[]> hh; List<int> hi;
            MakeHexGrid(4, out hv, out hh, out hi);
            var origHv = new List<Vector3d>(hv);
            var rng2 = new Random(42);
            foreach (int vid in hi) {
                Vector3d p = hv[vid];
                hv[vid] = new Vector3d(
                    p.x + (rng2.NextDouble() * 2.0 - 1.0) * (1.2 / 4.0),
                    p.y + (rng2.NextDouble() * 2.0 - 1.0) * (1.2 / 4.0),
                    p.z + (rng2.NextDouble() * 2.0 - 1.0) * (1.2 / 4.0));
            }
            var sw2 = Stopwatch.StartNew();
            var r2 = new VolumetricMeshUntangler(hv, hh) { EnableParallel = true }.Compute();
            sw2.Stop();
            var bnd2 = Enumerable.Repeat(true, hv.Count).ToArray();
            foreach (int vid in hi) bnd2[vid] = false;
            bool bndEx2 = VerifyPinnedBoundaryExact(hv, r2.Vertices, bnd2);
            bool ok2 = r2.Status == VolumetricUntangleStatus.Success && r2.InitialInvalidElements > 0 &&
                       r2.FinalInvalidElements == 0 && HexMeshQuality.NotValidReason(r2.Vertices, hh) == null &&
                       r2.MinScaledJacobian > 0.5 && bndEx2 && sw2.Elapsed.TotalSeconds < 1.0;
            WriteRow(w, "canary", "canary-hex-cube-n4", "hex", hh.Count, hi.Count, r2.Status.ToString(),
                r2.InitialInvalidElements, r2.FinalInvalidElements, r2.StagesUsed, r2.SweepsUsed,
                sw2.Elapsed.TotalSeconds, 0, r2.MinScaledJacobian.ToString("F6", CultureInfo.InvariantCulture), ok2, bndEx2, ok2 ? "" : "CANARY_FAIL");
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "canary-hex-cube-n4: ok={0} inv={1}->{2} minSJ={3:F4} t={4:F3}s", ok2, r2.InitialInvalidElements, r2.FinalInvalidElements, r2.MinScaledJacobian, sw2.Elapsed.TotalSeconds));
            allPass &= ok2;

            var sw3 = Stopwatch.StartNew();
            var r3 = new VolumetricMeshUntangler(origHv, hh) { EnableParallel = true }.Compute();
            sw3.Stop();
            bool bndEx3 = VerifyPinnedBoundaryExact(origHv, r3.Vertices, bnd2);
            bool ok3 = r3.Status == VolumetricUntangleStatus.Success && r3.InitialInvalidElements == 0 &&
                       r3.FinalInvalidElements == 0 && r3.StagesUsed == 0 &&
                       Math.Abs(r3.MinScaledJacobian - 1.0) < 1e-12 &&
                       HexMeshQuality.NotValidReason(r3.Vertices, hh) == null && bndEx3;
            WriteRow(w, "canary", "canary-hex-cube-clean", "hex", hh.Count, hi.Count, r3.Status.ToString(),
                r3.InitialInvalidElements, r3.FinalInvalidElements, r3.StagesUsed, r3.SweepsUsed,
                sw3.Elapsed.TotalSeconds, 0, r3.MinScaledJacobian.ToString("F6", CultureInfo.InvariantCulture), ok3, bndEx3, ok3 ? "" : "CANARY_FAIL");
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "canary-hex-cube-clean: ok={0} inv={1}->{2} stg={3} minSJ={4:F4} t={5:F3}s", ok3, r3.InitialInvalidElements, r3.FinalInvalidElements, r3.StagesUsed, r3.MinScaledJacobian, sw3.Elapsed.TotalSeconds));
            allPass &= ok3;

            return allPass ? 0 : 1;
        }

        static int RunScaling()
        {
            foreach (int n in new[] { 4, 8, 12, 16 }) {
                List<int> interior;
                TetMesh3 mesh = MakeTetGrid(n, out interior);
                var rng = new Random(42);
                foreach (int vid in interior) {
                    mesh.Vertices[vid] = new Vector3d(
                        0.1 + 0.8 * rng.NextDouble(),
                        0.1 + 0.8 * rng.NextDouble(),
                        0.1 + 0.8 * rng.NextDouble());
                }
                new VolumetricMeshUntangler(mesh) { EnableParallel = false }.Compute();
                new VolumetricMeshUntangler(mesh) { EnableParallel = true }.Compute();

                var tSer = new double[3];
                var tPar = new double[3];
                VolumetricUntangleResult rSer = null, rPar = null;
                var sw = new Stopwatch();
                for (int r = 0; r < 3; r++) {
                    sw.Restart();
                    rSer = new VolumetricMeshUntangler(mesh) { EnableParallel = false }.Compute();
                    sw.Stop();
                    tSer[r] = sw.Elapsed.TotalMilliseconds;
                    sw.Restart();
                    rPar = new VolumetricMeshUntangler(mesh) { EnableParallel = true }.Compute();
                    sw.Stop();
                    tPar[r] = sw.Elapsed.TotalMilliseconds;
                }
                bool bitEq = rSer.Vertices.SequenceEqual(rPar.Vertices);
                bool ok = rPar.Ok && bitEq && TetMeshQuality.NotValidReason(rPar.TetMesh) == null;
                double msSer = Median(tSer), msPar = Median(tPar);
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "Tet n={0,2} | elems={1,6} | free={2,5} | inv={3,5}->{4} | stg={5,2} swp={6,3} | ser={7,7:F1}ms par={8,7:F1}ms ({9:F2}x) | bitEq={10} | ok={11}",
                    n, mesh.Tets.Count, interior.Count, rPar.InitialInvalidElements, rPar.FinalInvalidElements,
                    rPar.StagesUsed, rPar.SweepsUsed, msSer, msPar, msSer / msPar, bitEq, ok));
                if (!ok) return 1;
            }

            foreach (int n in new[] { 4, 8, 12 }) {
                List<Vector3d> verts; List<int[]> hexes; List<int> interior;
                MakeHexGrid(n, out verts, out hexes, out interior);
                var rng = new Random(42);
                foreach (int vid in interior) {
                    Vector3d p = verts[vid];
                    verts[vid] = new Vector3d(
                        p.x + (rng.NextDouble() * 2.0 - 1.0) * (1.2 / n),
                        p.y + (rng.NextDouble() * 2.0 - 1.0) * (1.2 / n),
                        p.z + (rng.NextDouble() * 2.0 - 1.0) * (1.2 / n));
                }
                new VolumetricMeshUntangler(verts, hexes) { EnableParallel = false }.Compute();
                new VolumetricMeshUntangler(verts, hexes) { EnableParallel = true }.Compute();

                var tSer = new double[3];
                var tPar = new double[3];
                VolumetricUntangleResult rSer = null, rPar = null;
                var sw = new Stopwatch();
                for (int r = 0; r < 3; r++) {
                    sw.Restart();
                    rSer = new VolumetricMeshUntangler(verts, hexes) { EnableParallel = false }.Compute();
                    sw.Stop();
                    tSer[r] = sw.Elapsed.TotalMilliseconds;
                    sw.Restart();
                    rPar = new VolumetricMeshUntangler(verts, hexes) { EnableParallel = true }.Compute();
                    sw.Stop();
                    tPar[r] = sw.Elapsed.TotalMilliseconds;
                }
                bool bitEq = rSer.Vertices.SequenceEqual(rPar.Vertices);
                bool ok = rPar.Ok && bitEq && HexMeshQuality.NotValidReason(rPar.Vertices, hexes) == null;
                double msSer = Median(tSer), msPar = Median(tPar);
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "Hex n={0,2} | elems={1,6} | free={2,5} | inv={3,5}->{4} | stg={5,2} swp={6,3} | ser={7,7:F1}ms par={8,7:F1}ms ({9:F2}x) | minSJ={10:F4} | bitEq={11} | ok={12}",
                    n, hexes.Count, interior.Count, rPar.InitialInvalidElements, rPar.FinalInvalidElements,
                    rPar.StagesUsed, rPar.SweepsUsed, msSer, msPar, msSer / msPar, rPar.MinScaledJacobian, bitEq, ok));
                if (!ok) return 1;
            }
            return 0;
        }

        static void RunTetCase(StreamWriter w, string corpus, string name, TetMesh3 rest, double prepS)
        {
            if (rest == null || rest.Tets.Count == 0) {
                WriteRow(w, corpus, name, "tet", 0, 0, "SkippedPrep", 0, 0, 0, 0, 0, prepS, "", false, false, "empty tet mesh");
                return;
            }
            string restReason = TetMeshQuality.NotValidReason(rest);
            if (restReason != null) {
                WriteRow(w, corpus, name, "tet", rest.Tets.Count, 0, "SkippedSource", 0, 0, 0, 0, 0, prepS, "", false, false, "invalid rest: " + restReason);
                return;
            }

            int nv = rest.Vertices.Count;
            var isBnd = new bool[nv];
            foreach (Index3i f in rest.BoundaryTriangles) { isBnd[f.a] = isBnd[f.b] = isBnd[f.c] = true; }
            var freeV = new List<int>();
            for (int i = 0; i < nv; i++)
                if (!isBnd[i]) freeV.Add(i);
            if (freeV.Count == 0) {
                WriteRow(w, corpus, name, "tet", rest.Tets.Count, 0, "SkippedSource", 0, 0, 0, 0, 0, prepS, "", false, false, "zero interior vertices");
                return;
            }

            var minEdge = new double[nv];
            Array.Fill(minEdge, double.MaxValue);
            for (int ti = 0; ti < rest.Tets.Count; ti++) {
                Index4i t = rest.Tets[ti];
                for (int e = 0; e < 6; e++) {
                    int a = t[LocalTetEdges[e][0]], b = t[LocalTetEdges[e][1]];
                    double len = (rest.Vertices[b] - rest.Vertices[a]).Length;
                    if (len > 0 && len < minEdge[a]) minEdge[a] = len;
                    if (len > 0 && len < minEdge[b]) minEdge[b] = len;
                }
            }

            var tangled = new TetMesh3();
            tangled.Vertices.AddRange(rest.Vertices);
            tangled.Tets.AddRange(rest.Tets);
            tangled.BoundaryTriangles.AddRange(rest.BoundaryTriangles);
            var rng = new Random(42);
            foreach (int vid in freeV) {
                double le = minEdge[vid] < double.MaxValue ? minEdge[vid] : 0.0;
                tangled.Vertices[vid] = rest.Vertices[vid] + RandomUnitVector(rng) * (1.5 * le);
            }

            var sw = Stopwatch.StartNew();
            VolumetricUntangleResult res;
            try {
                res = new VolumetricMeshUntangler(tangled) {
                    RestVertices = rest.Vertices,
                    MaxStages = 16,
                    SweepsPerStage = 6,
                    PolishSweeps = 4,
                    ShapeWeight = 0.85,
                    EnableParallel = true,
                    CancelF = () => sw.Elapsed.TotalSeconds >= UntangleTimeoutSeconds
                }.Compute();
                sw.Stop();
            } catch (Exception ex) {
                sw.Stop();
                WriteRow(w, corpus, name, "tet", rest.Tets.Count, freeV.Count, "Exception", 0, 0, 0, 0, sw.Elapsed.TotalSeconds, prepS, "", false, false, ex.GetType().Name + ": " + ex.Message);
                return;
            }

            bool bndExact = res.Vertices != null && VerifyPinnedBoundaryExact(tangled.Vertices, res.Vertices, isBnd);
            bool oracleOk = false;
            string note = res.Error ?? "";
            if (res.Status == VolumetricUntangleStatus.Success && res.TetMesh != null) {
                string reason = TetMeshQuality.NotValidReason(res.TetMesh);
                oracleOk = (reason == null && res.FinalInvalidElements == 0 && bndExact);
                if (reason != null) note = "ORACLE_FAIL: " + reason;
                else if (!bndExact) note = "BOUNDARY_CHANGED";
            }

            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "[{0}] {1,-26} elems={2,7} free={3,6} {4,-16} inv={5}->{6} stg={7,2} swp={8,2} t={9:F3}s oracle={10} bnd={11}",
                corpus, name, rest.Tets.Count, freeV.Count, res.Status,
                res.InitialInvalidElements, res.FinalInvalidElements,
                res.StagesUsed, res.SweepsUsed, sw.Elapsed.TotalSeconds, oracleOk, bndExact));
            WriteRow(w, corpus, name, "tet", rest.Tets.Count, freeV.Count, res.Status.ToString(),
                res.InitialInvalidElements, res.FinalInvalidElements, res.StagesUsed, res.SweepsUsed,
                sw.Elapsed.TotalSeconds, prepS, "", oracleOk, bndExact, note);
        }

        static void RunHexCase(StreamWriter w, string corpus, string name, List<Vector3d> restVerts, List<int[]> hexes, double prepS)
        {
            string restReason = HexMeshQuality.NotValidReason(restVerts, hexes);
            if (restReason != null) {
                WriteRow(w, corpus, name, "hex", hexes.Count, 0, "SkippedSource", 0, 0, 0, 0, 0, prepS, "", false, false, "invalid rest: " + restReason);
                Console.WriteLine($"[{corpus}] {name,-26} SKIP_SOURCE {restReason}");
                return;
            }

            int nv = restVerts.Count;
            var faceMap = new Dictionary<QuadKey, int>(hexes.Count * 6);
            var minEdge = new double[nv];
            Array.Fill(minEdge, double.MaxValue);
            foreach (int[] h in hexes) {
                for (int f = 0; f < 6; f++) {
                    int[] lf = LocalHexFaces[f];
                    var qk = new QuadKey(h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]]);
                    faceMap.TryGetValue(qk, out int c);
                    faceMap[qk] = c + 1;
                }
                for (int e = 0; e < 12; e++) {
                    int a = h[LocalHexEdges[e][0]], b = h[LocalHexEdges[e][1]];
                    double len = (restVerts[b] - restVerts[a]).Length;
                    if (len > 0 && len < minEdge[a]) minEdge[a] = len;
                    if (len > 0 && len < minEdge[b]) minEdge[b] = len;
                }
            }

            var isBnd = new bool[nv];
            foreach (var kv in faceMap) {
                if (kv.Value == 1)
                    isBnd[kv.Key.A] = isBnd[kv.Key.B] = isBnd[kv.Key.C] = isBnd[kv.Key.D] = true;
            }
            var freeV = new List<int>();
            for (int i = 0; i < nv; i++)
                if (!isBnd[i]) freeV.Add(i);
            if (freeV.Count == 0) {
                WriteRow(w, corpus, name, "hex", hexes.Count, 0, "SkippedSource", 0, 0, 0, 0, 0, prepS, "", false, false, "zero interior vertices");
                return;
            }

            var inputVerts = new List<Vector3d>(restVerts);
            var rng = new Random(42);
            foreach (int vid in freeV) {
                double le = minEdge[vid] < double.MaxValue ? minEdge[vid] : 0.0;
                inputVerts[vid] = restVerts[vid] + RandomUnitVector(rng) * (1.2 * le);
            }

            var sw = Stopwatch.StartNew();
            VolumetricUntangleResult res;
            try {
                res = new VolumetricMeshUntangler(inputVerts, hexes) {
                    MaxStages = 16,
                    SweepsPerStage = 6,
                    PolishSweeps = 4,
                    ShapeWeight = 0.85,
                    EnableParallel = true,
                    CancelF = () => sw.Elapsed.TotalSeconds >= UntangleTimeoutSeconds
                }.Compute();
                sw.Stop();
            } catch (Exception ex) {
                sw.Stop();
                WriteRow(w, corpus, name, "hex", hexes.Count, freeV.Count, "Exception", 0, 0, 0, 0, sw.Elapsed.TotalSeconds, prepS, "", false, false, ex.GetType().Name + ": " + ex.Message);
                return;
            }

            bool bndExact = res.Vertices != null && VerifyPinnedBoundaryExact(inputVerts, res.Vertices, isBnd);
            bool oracleOk = false;
            string note = res.Error ?? "";
            string minSjStr = res.Status == VolumetricUntangleStatus.Success
                ? res.MinScaledJacobian.ToString("F6", CultureInfo.InvariantCulture)
                : "";
            if (res.Status == VolumetricUntangleStatus.Success && res.Vertices != null) {
                string reason = HexMeshQuality.NotValidReason(res.Vertices, hexes);
                oracleOk = (reason == null && res.FinalInvalidElements == 0 && bndExact);
                if (reason != null) note = "ORACLE_FAIL: " + reason;
                else if (!bndExact) note = "BOUNDARY_CHANGED";
            }

            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "[{0}] {1,-26} elems={2,7} free={3,6} {4,-16} inv={5}->{6} stg={7,2} swp={8,2} t={9:F3}s minSJ={10} oracle={11} bnd={12}",
                corpus, name, hexes.Count, freeV.Count, res.Status,
                res.InitialInvalidElements, res.FinalInvalidElements,
                res.StagesUsed, res.SweepsUsed, sw.Elapsed.TotalSeconds, minSjStr, oracleOk, bndExact));
            WriteRow(w, corpus, name, "hex", hexes.Count, freeV.Count, res.Status.ToString(),
                res.InitialInvalidElements, res.FinalInvalidElements, res.StagesUsed, res.SweepsUsed,
                sw.Elapsed.TotalSeconds, prepS, minSjStr, oracleOk, bndExact, note);
        }

        static int RunHexMeTet(string cacheDir, string outCsv, int skip, int limit)
        {
            string hexmeDir = Path.Combine(cacheDir, "hexme");
            using var doc = JsonDocument.Parse(File.ReadAllText(Path.Combine(hexmeDir, "manifest.json")));
            var rx = new Regex(@"^([a-z]\d+)([cub])_(.+)$", RegexOptions.IgnoreCase);
            var cPaths = new SortedDictionary<string, string>();
            foreach (var el in doc.RootElement.GetProperty("files").EnumerateArray()) {
                string rel = el.GetProperty("path").GetString();
                var m = rx.Match(Path.GetFileNameWithoutExtension(rel));
                if (!m.Success || !m.Groups[2].Value.Equals("c", StringComparison.OrdinalIgnoreCase)) continue;
                cPaths[$"{m.Groups[1].Value.ToLowerInvariant()}_{m.Groups[3].Value}"] = Path.Combine(hexmeDir, rel);
            }

            using var w = OpenCsv(outCsv);
            foreach (var kv in cPaths.Skip(skip).Take(limit)) {
                var psw = Stopwatch.StartNew();
                string err = null;
                TetMesh3 tm = null;
                try { tm = ReadVtkTetMesh(kv.Value, out err); }
                catch (Exception ex) { err = ex.Message; }
                psw.Stop();
                if (tm == null) {
                    WriteRow(w, "hexme-tet", kv.Key, "tet", 0, 0, "SkippedSource", 0, 0, 0, 0, 0, psw.Elapsed.TotalSeconds, "", false, false, err ?? "read error");
                    continue;
                }
                RunTetCase(w, "hexme-tet", kv.Key, tm, psw.Elapsed.TotalSeconds);
            }
            return 0;
        }

        static int RunThingiTet(string cacheDir, string outCsv, int skip, int limit)
        {
            string thingiDir = Path.Combine(cacheDir, "thingi10k");
            using var doc = JsonDocument.Parse(File.ReadAllText(Path.Combine(thingiDir, "manifest.json")));
            var items = doc.RootElement.GetProperty("files").EnumerateArray()
                .Select(el => (id: el.GetProperty("id").GetString(), path: Path.Combine(thingiDir, "meshes", el.GetProperty("file").GetString())))
                .Skip(skip).Take(limit).ToList();

            using var w = OpenCsv(outCsv);
            foreach (var (id, path) in items) {
                var psw = Stopwatch.StartNew();
                TetMesh3 tm = null;
                string prepErr = null;
                try {
                    DMesh3 m = StandardMeshReader.ReadMesh(path);
                    double diag = m.CachedBounds.DiagonalLength;
                    if (!(diag > 0) || !double.IsFinite(diag)) {
                        prepErr = "degenerate bounds";
                    } else {
                        var mesher = new MeshTetrahedralization(m) {
                            TargetEdgeLength = diag / 15.0,
                            RelativeAlpha = 8,
                            RelativeOffset = 200,
                            CancelF = () => psw.Elapsed.TotalSeconds >= PrepTimeoutSeconds
                        };
                        if (!mesher.Compute())
                            prepErr = psw.Elapsed.TotalSeconds >= PrepTimeoutSeconds ? "prep timeout (30s)" : "tet mesher returned false";
                        else
                            tm = mesher.Result;
                    }
                } catch (Exception ex) {
                    prepErr = ex.GetType().Name + ": " + ex.Message;
                }
                psw.Stop();
                if (tm == null) {
                    WriteRow(w, "thingi-tet", id, "tet", 0, 0, "SkippedPrep", 0, 0, 0, 0, 0, psw.Elapsed.TotalSeconds, "", false, false, prepErr ?? "null result");
                    continue;
                }
                RunTetCase(w, "thingi-tet", id, tm, psw.Elapsed.TotalSeconds);
            }
            return 0;
        }

        static int RunHexDir(string hexDir, string outCsv, int skip, int limit)
        {
            var files = Directory.GetFiles(hexDir, "*.vtk").OrderBy(p => p, StringComparer.OrdinalIgnoreCase)
                .Skip(skip).Take(limit).ToList();
            using var w = OpenCsv(outCsv);
            foreach (string path in files) {
                string name = Path.GetFileNameWithoutExtension(path);
                var psw = Stopwatch.StartNew();
                List<Vector3d> verts = null;
                List<int[]> hexes = null;
                string err = null;
                try { ReadVtkHexMesh(path, out verts, out hexes, out err); }
                catch (Exception ex) { err = ex.Message; }
                psw.Stop();
                if (err != null) {
                    WriteRow(w, "hex-dir", name, "hex", 0, 0, "SkippedSource", 0, 0, 0, 0, 0, psw.Elapsed.TotalSeconds, "", false, false, err);
                    continue;
                }
                RunHexCase(w, "hex-dir", name, verts, hexes, psw.Elapsed.TotalSeconds);
            }
            return 0;
        }

        static int Main(string[] args)
        {
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "Commit={0}, AssemblyVersion={1}, CPU={2}, Runtime={3}",
                TryGitHead(),
                typeof(VolumetricMeshUntangler).Assembly.GetName().Version,
                Environment.ProcessorCount,
                Environment.Version));

            string outCsv = GetArg(args, "--out");
            int skip = GetIntArg(args, "--skip", 0);
            int limit = GetIntArg(args, "--limit", int.MaxValue);

            if (args.Contains("--canaries")) return RunCanaries(outCsv);
            if (args.Contains("--runner-canaries")) return RunnerSingleMesh.RunRunnerCanaries(outCsv ?? "canaries.csv");
            if (args.Contains("--sliding-canaries")) {
                bool trace = args.Contains("--sliding-trace");
                bool profile = args.Contains("--sliding-profile");
                bool verifyReuse = args.Contains("--verify-reuse");
                string filter = GetArg(args, "--canary-filter");
                return RunnerSliding.RunSlidingCanaries(outCsv ?? "sliding_canaries.csv", trace, profile, filter, verifyReuse);
            }
            if (args.Contains("--scaling")) return RunScaling();
            string singleMesh = GetArg(args, "--single-mesh");
            if (singleMesh != null) {
                string id = GetArg(args, "--id") ?? Path.GetFileNameWithoutExtension(singleMesh);
                string tracks = GetArg(args, "--tracks") ?? "1a,1b,2";
                int invLimit = GetIntArg(args, "--inv-limit", 10);
                string invState = GetArg(args, "--inv-state");
                string out1a = GetArg(args, "--out-1a");
                string out1b = GetArg(args, "--out-1b");
                string out2 = GetArg(args, "--out-2");
                string out1c = GetArg(args, "--out-1c");
                string out1s = GetArg(args, "--out-1s");
                int surfaceDepth = GetIntArg(args, "--surface-depth", 5);
                bool slidingTrace = args.Contains("--sliding-trace");
                bool slidingProfile = args.Contains("--sliding-profile");
                bool verifyReuse = args.Contains("--verify-reuse");
                bool adaptive = !args.Contains("--no-adaptive");
                string capsArg = GetArg(args, "--hex-caps");
                int[] hexCaps = null;
                if (capsArg != null) {
                    var parsed = capsArg.Split(',', StringSplitOptions.RemoveEmptyEntries)
                        .Select(s => int.Parse(s.Trim(), CultureInfo.InvariantCulture)).ToArray();
                    hexCaps = (parsed.Length == 1 && parsed[0] == 0) ? Array.Empty<int>() : parsed;
                }
                int rc = 0;
                var trSet = new HashSet<string>(tracks.Split(',', StringSplitOptions.RemoveEmptyEntries), StringComparer.OrdinalIgnoreCase);
                var baseTracks = string.Join(",", trSet.Where(t => t == "1a" || t == "1b" || t == "2" || t.Equals("1a", StringComparison.OrdinalIgnoreCase) || t.Equals("1b", StringComparison.OrdinalIgnoreCase)));
                if (baseTracks.Length > 0)
                    rc |= RunnerSingleMesh.RunSingleMesh(singleMesh, id, baseTracks, invLimit, invState, out1a, out1b, out2);
                if (trSet.Contains("1c") || trSet.Contains("1s"))
                    rc |= RunnerSliding.RunSingleMeshSliding(singleMesh, id, tracks, out1c, out1s, surfaceDepth, slidingTrace, slidingProfile, verifyReuse, adaptive, hexCaps);
                return rc;
            }
            string dir;
            if ((dir = GetArg(args, "--hexme-tet")) != null) return RunHexMeTet(dir, outCsv, skip, limit);
            if ((dir = GetArg(args, "--thingi-tet")) != null) return RunThingiTet(dir, outCsv, skip, limit);
            if ((dir = GetArg(args, "--hex-dir")) != null) return RunHexDir(dir, outCsv, skip, limit);

            Console.Error.WriteLine("Usage: --canaries | --runner-canaries [--out <csv>] | --sliding-canaries [--out <csv>] [--canary-filter <name>] [--sliding-trace] [--sliding-profile] [--verify-reuse] | --single-mesh <file> --id <id> [--tracks 1a,1b,2,1c,1s] [--surface-depth N] [--hex-caps 20000,40000,60000|0] [--no-adaptive] [--sliding-trace] [--sliding-profile] [--verify-reuse] [--inv-limit N] [--inv-state <file>] [--out-1a <csv>] [--out-1b <csv>] [--out-2 <csv>] [--out-1c <csv>] [--out-1s <csv>] | --scaling | --hexme-tet <cacheDir> | --thingi-tet <cacheDir> | --hex-dir <dir> [--out <csv>] [--skip N] [--limit M]");
            return 2;
        }
    }
}
