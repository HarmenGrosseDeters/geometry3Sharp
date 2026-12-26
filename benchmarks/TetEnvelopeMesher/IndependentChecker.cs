using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text;

namespace TetEnvelopeMesher
{
    /// <summary> a welded triangle surface as plain arrays (x,y,z per vertex; 3 indices per triangle) </summary>
    public sealed class Surf
    {
        public double[] V; public int[] F;
        public int NV => V.Length / 3; public int NF => F.Length / 3;
    }

    /// <summary> a tet mesh as plain arrays (x,y,z per vertex; 4 indices per tet) </summary>
    public sealed class Tets
    {
        public double[] V; public int[] T;
        public int NT => T.Length / 4;
    }

    public sealed class CheckReport
    {
        public bool Pass; public List<string> Fails = new List<string>();
        public int NumTets, Inverted, FaceErrors, NonManifoldBoundary;
        public double Volume, InputVolume, VolErr;
        public int Parts, Shells, Hollows, Euler, InParts, InShells, InHollows, InEuler;
        public double Eps, MaxDistInToOut, MaxDistOutToIn; public long FarIn, FarOut, SamplesIn, SamplesOut;
        public double MinDih, MaxDih; public int Below1, Below5, Above179;
        public string Line()
        {
            string dist(double x) => double.IsPositiveInfinity(x) ? ">6eps" : $"{x / Eps:F2}eps";
            return $"{(Pass ? "PASS" : "FAIL")} tets={NumTets} inverted={Inverted} faceErr={FaceErrors} nonMfdBnd={NonManifoldBoundary} " +
                   $"vol={Volume:G6}/{InputVolume:G6} ({VolErr * 100:F3}%) parts/hollows/euler={Parts}/{Hollows}/{Euler} vs input {InParts}/{InHollows}/{InEuler} " +
                   $"dist in->out max={dist(MaxDistInToOut)} far={FarIn}/{SamplesIn} out->in max={dist(MaxDistOutToIn)} far={FarOut}/{SamplesOut} " +
                   $"dihedral min={MinDih:F3} max={MaxDih:F3} (<1deg {Below1}, <5deg {Below5}, >179deg {Above179})" +
                   (Fails.Count > 0 ? " | " + string.Join("; ", Fails) : "");
        }
    }

    /// <summary>
    /// Independent checker, taken over from the G2 prototype (branch exp/g2-tets-interleaved, 5b96a0f4). Shares no code with the method: no g3 types, no Delaunay3, no ExactPredicates,
    /// no AABB tree, no winding numbers. Own exact orientation (BigInteger on the doubles), own face matching, own
    /// components, own ray parity for nesting, own hash grid for the two-sided distance, own dihedral angles.
    /// </summary>
    public static class IndependentChecker
    {
        public const double VolumeTolerance = 0.01;   // 1 % relative
        public const double DistanceLimitEps = 2.0;   // 2 eps, eps = 1e-3 * input bbox diagonal

        // ------------------------------------------------------------ input
        public static Surf ReadStl(string path)
        {
            byte[] bytes = File.ReadAllBytes(path);
            var tris = new List<double>();
            bool binary = bytes.Length >= 84 && 84 + 50L * BitConverter.ToUInt32(bytes, 80) == bytes.Length;
            if (binary) {
                uint n = BitConverter.ToUInt32(bytes, 80);
                for (int i = 0; i < n; ++i) {
                    int o = 84 + 50 * i + 12;
                    for (int k = 0; k < 9; ++k) tris.Add(BitConverter.ToSingle(bytes, o + 4 * k));
                }
            } else {
                foreach (string raw in Encoding.ASCII.GetString(bytes).Split('\n')) {
                    string l = raw.Trim();
                    if (!l.StartsWith("vertex")) continue;
                    var p = l.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                    for (int k = 1; k <= 3; ++k) tris.Add(double.Parse(p[k], CultureInfo.InvariantCulture));
                }
            }
            return Weld(tris.ToArray());
        }

        /// <summary> weld a triangle soup (9 doubles per triangle) by exact coordinate equality; drops triangles with repeated vertices </summary>
        public static Surf Weld(double[] soup)
        {
            var map = new Dictionary<(double, double, double), int>();
            var v = new List<double>(); var f = new List<int>();
            for (int t = 0; t < soup.Length / 9; ++t) {
                var id = new int[3];
                for (int k = 0; k < 3; ++k) {
                    var key = (soup[9 * t + 3 * k], soup[9 * t + 3 * k + 1], soup[9 * t + 3 * k + 2]);
                    if (!map.TryGetValue(key, out int i)) { i = v.Count / 3; v.Add(key.Item1); v.Add(key.Item2); v.Add(key.Item3); map[key] = i; }
                    id[k] = i;
                }
                if (id[0] == id[1] || id[1] == id[2] || id[0] == id[2]) continue;
                f.AddRange(id);
            }
            return new Surf { V = v.ToArray(), F = f.ToArray() };
        }

        // ------------------------------------------------------------ exact orientation
        static (BigInteger m, int e) decompose(double x)
        {
            if (x == 0) return (BigInteger.Zero, 0);
            long bits = BitConverter.DoubleToInt64Bits(x);
            bool neg = bits < 0;
            int exp = (int)((bits >> 52) & 0x7FF);
            long man = bits & 0xFFFFFFFFFFFFFL;
            if (exp == 0) exp = 1; else man |= 1L << 52;
            exp -= 1075;
            var m = new BigInteger(man);
            return (neg ? -m : m, exp);
        }

        /// <summary> exact sign of det[b-a, c-a, d-a] for double coordinates </summary>
        public static int OrientExact(double[] p, double[] q, double[] r, double[] s)
        {
            double ax = q[0] - p[0], ay = q[1] - p[1], az = q[2] - p[2];
            double bx = r[0] - p[0], by = r[1] - p[1], bz = r[2] - p[2];
            double cx = s[0] - p[0], cy = s[1] - p[1], cz = s[2] - p[2];
            double det = ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
            double perm = Math.Abs(ax) * (Math.Abs(by * cz) + Math.Abs(bz * cy)) + Math.Abs(ay) * (Math.Abs(bx * cz) + Math.Abs(bz * cx)) + Math.Abs(az) * (Math.Abs(bx * cy) + Math.Abs(by * cx));
            if (Math.Abs(det) > 1e-12 * perm) return Math.Sign(det);
            var all = new[] { p, q, r, s };
            var dec = new (BigInteger m, int e)[12];
            int emin = int.MaxValue;
            for (int i = 0; i < 4; ++i) for (int k = 0; k < 3; ++k) { dec[3 * i + k] = decompose(all[i][k]); if (dec[3 * i + k].m != 0) emin = Math.Min(emin, dec[3 * i + k].e); }
            if (emin == int.MaxValue) return 0;
            var I = new BigInteger[12];
            for (int j = 0; j < 12; ++j) I[j] = dec[j].m << (dec[j].e - emin < 0 ? 0 : dec[j].e - emin);
            for (int j = 0; j < 12; ++j) if (dec[j].m == 0) I[j] = 0;
            BigInteger X(int i, int k) => I[3 * i + k];
            BigInteger Ax = X(1, 0) - X(0, 0), Ay = X(1, 1) - X(0, 1), Az = X(1, 2) - X(0, 2);
            BigInteger Bx = X(2, 0) - X(0, 0), By = X(2, 1) - X(0, 1), Bz = X(2, 2) - X(0, 2);
            BigInteger Cx = X(3, 0) - X(0, 0), Cy = X(3, 1) - X(0, 1), Cz = X(3, 2) - X(0, 2);
            BigInteger D = Ax * (By * Cz - Bz * Cy) - Ay * (Bx * Cz - Bz * Cx) + Az * (Bx * Cy - By * Cx);
            return D.Sign;
        }

        // ------------------------------------------------------------ main check
        static readonly int[,] FACE = { { 1, 2, 3 }, { 0, 3, 2 }, { 0, 1, 3 }, { 0, 2, 1 } };

        public static CheckReport Check(Surf input, Tets mesh)
        {
            var r = new CheckReport { NumTets = mesh.NT };
            double[] P(int i) => new[] { mesh.V[3 * i], mesh.V[3 * i + 1], mesh.V[3 * i + 2] };
            // input properties
            input_props(input, out r.InShells, out r.InEuler, out r.InputVolume, out r.InParts, out r.InHollows, out double diag);
            r.Eps = 1e-3 * diag;
            if (mesh.NT == 0) { r.Fails.Add("empty result"); return r; }

            // orientation
            for (int t = 0; t < mesh.NT; ++t)
                if (OrientExact(P(mesh.T[4 * t]), P(mesh.T[4 * t + 1]), P(mesh.T[4 * t + 2]), P(mesh.T[4 * t + 3])) <= 0) r.Inverted++;

            // face matching
            var faces = new Dictionary<(int, int, int), (int count, int tet, int a, int b, int c, int parity)>();
            int faceErr = 0;
            for (int t = 0; t < mesh.NT; ++t)
                for (int f = 0; f < 4; ++f) {
                    int a = mesh.T[4 * t + FACE[f, 0]], b = mesh.T[4 * t + FACE[f, 1]], c = mesh.T[4 * t + FACE[f, 2]];
                    var key = sort3(a, b, c);
                    int par = parity(a, b, c);
                    if (faces.TryGetValue(key, out var e)) {
                        if (e.count >= 2 || e.parity == par) faceErr++;
                        faces[key] = (e.count + 1, e.tet, e.a, e.b, e.c, e.parity);
                    } else faces[key] = (1, t, a, b, c, par);
                }
            r.FaceErrors = faceErr;
            var bnd = new List<(int a, int b, int c)>();
            foreach (var e in faces.Values) if (e.count == 1) bnd.Add((e.a, e.b, e.c));

            // boundary manifold: every directed edge once, its reverse once; every vertex link one cycle
            var dirEdge = new Dictionary<(int, int), int>();
            foreach (var (a, b, c) in bnd) foreach (var de in new[] { (a, b), (b, c), (c, a) }) dirEdge[de] = dirEdge.TryGetValue(de, out int n) ? n + 1 : 1;
            int nm = 0;
            foreach (var kv in dirEdge) { if (kv.Value != 1) nm++; if (!dirEdge.ContainsKey((kv.Key.Item2, kv.Key.Item1))) nm++; }
            var link = new Dictionary<int, List<(int, int)>>();
            foreach (var (a, b, c) in bnd) {
                add_link(link, a, b, c); add_link(link, b, c, a); add_link(link, c, a, b);
            }
            foreach (var kv in link) {
                var next = new Dictionary<int, int>();
                bool bad = false;
                foreach (var (x, y) in kv.Value) { if (next.ContainsKey(x)) bad = true; next[x] = y; }
                if (!bad) {
                    int start = kv.Value[0].Item1, cur = start, steps = 0;
                    do { if (!next.TryGetValue(cur, out cur)) { bad = true; break; } steps++; } while (cur != start && steps <= next.Count);
                    if (steps != next.Count) bad = true;
                }
                if (bad) nm++;
            }
            r.NonManifoldBoundary = nm;

            // parts (tets connected by faces), shells (boundary connected by edges), Euler of the boundary
            var uf = new int[mesh.NT]; for (int i = 0; i < uf.Length; ++i) uf[i] = i;
            var firstTet = new Dictionary<(int, int, int), int>();
            for (int t = 0; t < mesh.NT; ++t)
                for (int f = 0; f < 4; ++f) {
                    var key = sort3(mesh.T[4 * t + FACE[f, 0]], mesh.T[4 * t + FACE[f, 1]], mesh.T[4 * t + FACE[f, 2]]);
                    if (firstTet.TryGetValue(key, out int o)) union(uf, o, t); else firstTet[key] = t;
                }
            r.Parts = Enumerable.Range(0, mesh.NT).Select(i => find(uf, i)).Distinct().Count();
            var bf = new int[bnd.Count * 3];
            for (int i = 0; i < bnd.Count; ++i) { bf[3 * i] = bnd[i].a; bf[3 * i + 1] = bnd[i].b; bf[3 * i + 2] = bnd[i].c; }
            r.Shells = shells(bf, out int bV, out int bE);
            r.Euler = bV - bE + bnd.Count;
            r.Hollows = r.Shells - r.Parts;

            // volume
            double vol = 0;
            for (int t = 0; t < mesh.NT; ++t) vol += det(P(mesh.T[4 * t]), P(mesh.T[4 * t + 1]), P(mesh.T[4 * t + 2]), P(mesh.T[4 * t + 3])) / 6.0;
            r.Volume = vol;
            r.VolErr = r.InputVolume != 0 ? Math.Abs(vol - r.InputVolume) / Math.Abs(r.InputVolume) : double.NaN;

            // two-sided distance
            var bs = new Surf { V = mesh.V, F = bf };
            double lim = DistanceLimitEps * r.Eps;
            (r.MaxDistInToOut, r.FarIn, r.SamplesIn) = one_sided(input, bs, r.Eps, lim);
            (r.MaxDistOutToIn, r.FarOut, r.SamplesOut) = one_sided(bs, input, r.Eps, lim);

            // dihedral angles
            r.MinDih = 180; r.MaxDih = 0;
            for (int t = 0; t < mesh.NT; ++t) {
                var (mn, mx) = dihedral(P(mesh.T[4 * t]), P(mesh.T[4 * t + 1]), P(mesh.T[4 * t + 2]), P(mesh.T[4 * t + 3]));
                r.MinDih = Math.Min(r.MinDih, mn); r.MaxDih = Math.Max(r.MaxDih, mx);
                if (mn < 1) r.Below1++; if (mn < 5) r.Below5++; if (mx > 179) r.Above179++;
            }

            if (r.Inverted > 0) r.Fails.Add($"{r.Inverted} inverted tets");
            if (r.FaceErrors > 0) r.Fails.Add($"{r.FaceErrors} face matching errors");
            if (r.NonManifoldBoundary > 0) r.Fails.Add($"boundary not closed/manifold ({r.NonManifoldBoundary})");
            if (r.Parts != r.InParts) r.Fails.Add($"parts {r.Parts} != {r.InParts}");
            if (r.Hollows != r.InHollows) r.Fails.Add($"hollows {r.Hollows} != {r.InHollows}");
            if (r.Euler != r.InEuler) r.Fails.Add($"euler {r.Euler} != {r.InEuler}");
            if (!(r.VolErr <= VolumeTolerance)) r.Fails.Add($"volume error {r.VolErr * 100:F2}% > 1%");
            if (r.FarIn > 0) r.Fails.Add($"input farther than 2eps from the boundary at {r.FarIn} samples");
            if (r.FarOut > 0) r.Fails.Add($"boundary farther than 2eps from the input at {r.FarOut} samples");
            r.Pass = r.Fails.Count == 0;
            return r;
        }

        static void add_link(Dictionary<int, List<(int, int)>> link, int v, int a, int b)
        {
            if (!link.TryGetValue(v, out var l)) link[v] = l = new List<(int, int)>();
            l.Add((a, b));
        }
        static (int, int, int) sort3(int a, int b, int c)
        {
            if (a > b) (a, b) = (b, a); if (b > c) (b, c) = (c, b); if (a > b) (a, b) = (b, a);
            return (a, b, c);
        }
        static int parity(int a, int b, int c) { int n = 0; if (a > b) n++; if (a > c) n++; if (b > c) n++; return n & 1; }
        static int find(int[] uf, int x) { while (uf[x] != x) { uf[x] = uf[uf[x]]; x = uf[x]; } return x; }
        static void union(int[] uf, int a, int b) { a = find(uf, a); b = find(uf, b); if (a != b) uf[Math.Max(a, b)] = Math.Min(a, b); }
        static double det(double[] p, double[] q, double[] r, double[] s)
        {
            double ax = q[0] - p[0], ay = q[1] - p[1], az = q[2] - p[2], bx = r[0] - p[0], by = r[1] - p[1], bz = r[2] - p[2], cx = s[0] - p[0], cy = s[1] - p[1], cz = s[2] - p[2];
            return ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
        }

        /// <summary> connected components of a triangle set by shared edges; also the used vertex and edge counts </summary>
        static int shells(int[] F, out int nV, out int nE)
        {
            int nf = F.Length / 3;
            var uf = new int[nf]; for (int i = 0; i < nf; ++i) uf[i] = i;
            var edgeFirst = new Dictionary<(int, int), int>();
            var verts = new HashSet<int>();
            for (int t = 0; t < nf; ++t)
                for (int k = 0; k < 3; ++k) {
                    int a = F[3 * t + k], b = F[3 * t + (k + 1) % 3];
                    verts.Add(a);
                    var key = a < b ? (a, b) : (b, a);
                    if (edgeFirst.TryGetValue(key, out int o)) union(uf, o, t); else edgeFirst[key] = t;
                }
            nV = verts.Count; nE = edgeFirst.Count;
            return Enumerable.Range(0, nf).Select(i => find(uf, i)).Distinct().Count();
        }

        static void input_props(Surf s, out int nShells, out int euler, out double volume, out int parts, out int hollows, out double diag)
        {
            nShells = shells(s.F, out int nV, out int nE);
            euler = nV - nE + s.NF;
            volume = 0;
            double[] lo = { double.MaxValue, double.MaxValue, double.MaxValue }, hi = { double.MinValue, double.MinValue, double.MinValue };
            for (int i = 0; i < s.NV; ++i) for (int k = 0; k < 3; ++k) { lo[k] = Math.Min(lo[k], s.V[3 * i + k]); hi[k] = Math.Max(hi[k], s.V[3 * i + k]); }
            diag = Math.Sqrt((hi[0] - lo[0]) * (hi[0] - lo[0]) + (hi[1] - lo[1]) * (hi[1] - lo[1]) + (hi[2] - lo[2]) * (hi[2] - lo[2]));
            for (int t = 0; t < s.NF; ++t) {
                double[] a = vtx(s, s.F[3 * t]), b = vtx(s, s.F[3 * t + 1]), c = vtx(s, s.F[3 * t + 2]);
                volume += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0;
            }
            // shell id per triangle
            int nf = s.NF;
            var uf = new int[nf]; for (int i = 0; i < nf; ++i) uf[i] = i;
            var edgeFirst = new Dictionary<(int, int), int>();
            for (int t = 0; t < nf; ++t)
                for (int k = 0; k < 3; ++k) {
                    int a = s.F[3 * t + k], b = s.F[3 * t + (k + 1) % 3];
                    var key = a < b ? (a, b) : (b, a);
                    if (edgeFirst.TryGetValue(key, out int o)) union(uf, o, t); else edgeFirst[key] = t;
                }
            var roots = Enumerable.Range(0, nf).Select(i => find(uf, i)).ToArray();
            var shellIds = roots.Distinct().OrderBy(x => x).ToList();
            parts = 0; hollows = 0;
            double[] dir = { 0.5772156649, 0.3183098861, 0.7536373347 };
            foreach (int sid in shellIds) {
                int t0 = Array.IndexOf(roots, sid);
                double[] a = vtx(s, s.F[3 * t0]), b = vtx(s, s.F[3 * t0 + 1]), c = vtx(s, s.F[3 * t0 + 2]);
                double[] o = { (a[0] + b[0] + c[0]) / 3, (a[1] + b[1] + c[1]) / 3, (a[2] + b[2] + c[2]) / 3 };
                int hits = 0;
                for (int t = 0; t < nf; ++t) {
                    if (roots[t] == sid) continue;
                    if (ray_hits(o, dir, vtx(s, s.F[3 * t]), vtx(s, s.F[3 * t + 1]), vtx(s, s.F[3 * t + 2]))) hits++;
                }
                if ((hits & 1) == 0) parts++; else hollows++;
            }
        }
        static double[] vtx(Surf s, int i) => new[] { s.V[3 * i], s.V[3 * i + 1], s.V[3 * i + 2] };

        static bool ray_hits(double[] o, double[] d, double[] a, double[] b, double[] c)
        {
            double[] e1 = { b[0] - a[0], b[1] - a[1], b[2] - a[2] }, e2 = { c[0] - a[0], c[1] - a[1], c[2] - a[2] };
            double[] p = cross(d, e2);
            double det = dot(e1, p);
            if (Math.Abs(det) < 1e-300) return false;
            double inv = 1 / det;
            double[] s = { o[0] - a[0], o[1] - a[1], o[2] - a[2] };
            double u = dot(s, p) * inv; if (u < 0 || u > 1) return false;
            double[] q = cross(s, e1);
            double v = dot(d, q) * inv; if (v < 0 || u + v > 1) return false;
            return dot(e2, q) * inv > 0;
        }
        static double[] cross(double[] a, double[] b) => new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
        static double dot(double[] a, double[] b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

        // ------------------------------------------------------------ distance: samples on "from" at spacing eps, nearest triangle of "to" in a hash grid
        public const double SearchCapEps = 6.0;   // distances above this are only reported as "> cap"
        static (double max, long far, long samples) one_sided(Surf from, Surf to, double eps, double lim)
        {
            double cell = 2 * eps;
            var tc = new double[9 * to.NF];
            for (int t = 0; t < to.NF; ++t) for (int k = 0; k < 3; ++k) for (int q = 0; q < 3; ++q) tc[9 * t + 3 * k + q] = to.V[3 * to.F[3 * t + k] + q];
            var grid = new Dictionary<(long, long, long), List<int>>();
            for (int t = 0; t < to.NF; ++t) {
                long[] lo = new long[3], hi = new long[3];
                for (int k = 0; k < 3; ++k) {
                    double mn = Math.Min(tc[9 * t + k], Math.Min(tc[9 * t + 3 + k], tc[9 * t + 6 + k])), mx = Math.Max(tc[9 * t + k], Math.Max(tc[9 * t + 3 + k], tc[9 * t + 6 + k]));
                    lo[k] = (long)Math.Floor(mn / cell); hi[k] = (long)Math.Floor(mx / cell);
                }
                for (long i = lo[0]; i <= hi[0]; ++i) for (long j = lo[1]; j <= hi[1]; ++j) for (long k = lo[2]; k <= hi[2]; ++k) {
                    if (!grid.TryGetValue((i, j, k), out var l)) grid[(i, j, k)] = l = new List<int>();
                    l.Add(t);
                }
            }
            int maxRing = (int)Math.Ceiling(SearchCapEps * eps / cell);
            double max = 0; long far = 0, samples = 0;
            for (int t = 0; t < from.NF; ++t) {
                double[] a = vtx(from, from.F[3 * t]), b = vtx(from, from.F[3 * t + 1]), c = vtx(from, from.F[3 * t + 2]);
                double le = Math.Max(len(a, b), Math.Max(len(b, c), len(c, a)));
                int n = Math.Max(1, (int)Math.Ceiling(le / eps));
                for (int i = 0; i <= n; ++i)
                    for (int j = 0; j <= n - i; ++j) {
                        double u = (double)i / n, v = (double)j / n, w = 1 - u - v;
                        double px = w * a[0] + u * b[0] + v * c[0], py = w * a[1] + u * b[1] + v * c[1], pz = w * a[2] + u * b[2] + v * c[2];
                        double dd = nearest(px, py, pz, tc, grid, cell, maxRing);
                        samples++;
                        if (dd > lim) far++;
                        max = Math.Max(max, dd);
                    }
            }
            return (max, far, samples);
        }
        static double len(double[] a, double[] b) => Math.Sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));

        static double nearest(double px, double py, double pz, double[] tc, Dictionary<(long, long, long), List<int>> grid, double cell, int maxRing)
        {
            long ci = (long)Math.Floor(px / cell), cj = (long)Math.Floor(py / cell), ck = (long)Math.Floor(pz / cell);
            double best = double.PositiveInfinity;
            for (int ring = 0; ring <= maxRing; ++ring) {
                for (long i = ci - ring; i <= ci + ring; ++i)
                    for (long j = cj - ring; j <= cj + ring; ++j)
                        for (long k = ck - ring; k <= ck + ring; ++k) {
                            if (Math.Max(Math.Abs(i - ci), Math.Max(Math.Abs(j - cj), Math.Abs(k - ck))) != ring) continue;
                            if (!grid.TryGetValue((i, j, k), out var l)) continue;
                            foreach (int t in l) best = Math.Min(best, point_tri(px, py, pz, tc, 9 * t));
                        }
                if (best <= ring * cell) return best;
            }
            return best <= maxRing * cell ? best : double.PositiveInfinity;
        }

        /// <summary> distance from p to triangle tc[o..o+8] (closest point by Voronoi regions, Ericson, Real-Time Collision Detection 5.1.5) </summary>
        static double point_tri(double px, double py, double pz, double[] tc, int o)
        {
            double ax = tc[o], ay = tc[o + 1], az = tc[o + 2], bx = tc[o + 3], by = tc[o + 4], bz = tc[o + 5], cx = tc[o + 6], cy = tc[o + 7], cz = tc[o + 8];
            double abx = bx - ax, aby = by - ay, abz = bz - az, acx = cx - ax, acy = cy - ay, acz = cz - az;
            double apx = px - ax, apy = py - ay, apz = pz - az;
            double d1 = abx * apx + aby * apy + abz * apz, d2 = acx * apx + acy * apy + acz * apz;
            double dist(double qx, double qy, double qz) => Math.Sqrt((px - qx) * (px - qx) + (py - qy) * (py - qy) + (pz - qz) * (pz - qz));
            if (d1 <= 0 && d2 <= 0) return dist(ax, ay, az);
            double bpx = px - bx, bpy = py - by, bpz = pz - bz;
            double d3 = abx * bpx + aby * bpy + abz * bpz, d4 = acx * bpx + acy * bpy + acz * bpz;
            if (d3 >= 0 && d4 <= d3) return dist(bx, by, bz);
            double vc = d1 * d4 - d3 * d2;
            if (vc <= 0 && d1 >= 0 && d3 <= 0) { double v = d1 / (d1 - d3); return dist(ax + v * abx, ay + v * aby, az + v * abz); }
            double cpx = px - cx, cpy = py - cy, cpz = pz - cz;
            double d5 = abx * cpx + aby * cpy + abz * cpz, d6 = acx * cpx + acy * cpy + acz * cpz;
            if (d6 >= 0 && d5 <= d6) return dist(cx, cy, cz);
            double vb = d5 * d2 - d1 * d6;
            if (vb <= 0 && d2 >= 0 && d6 <= 0) { double w = d2 / (d2 - d6); return dist(ax + w * acx, ay + w * acy, az + w * acz); }
            double va = d3 * d6 - d5 * d4;
            if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) { double w = (d4 - d3) / ((d4 - d3) + (d5 - d6)); return dist(bx + w * (cx - bx), by + w * (cy - by), bz + w * (cz - bz)); }
            double den = 1 / (va + vb + vc);
            double vv = vb * den, ww = vc * den;
            return dist(ax + abx * vv + acx * ww, ay + aby * vv + acy * ww, az + abz * vv + acz * ww);
        }
        static double[] sub(double[] a, double[] b) => new[] { a[0] - b[0], a[1] - b[1], a[2] - b[2] };
        static double[] mul(double[] a, double s) => new[] { a[0] * s, a[1] * s, a[2] * s };

        /// <summary> smallest and largest of the 6 dihedral angles, in degrees </summary>
        static (double min, double max) dihedral(double[] p0, double[] p1, double[] p2, double[] p3)
        {
            double[][] p = { p0, p1, p2, p3 };
            var n = new double[4][];
            for (int f = 0; f < 4; ++f) {
                double[] a = p[FACE[f, 0]], b = p[FACE[f, 1]], c = p[FACE[f, 2]];
                double[] nn = cross(sub(b, a), sub(c, a));
                double l = Math.Sqrt(dot(nn, nn));
                n[f] = l > 0 ? mul(nn, 1 / l) : new double[] { 0, 0, 0 };
            }
            double mn = 180, mx = 0;
            for (int i = 0; i < 4; ++i)
                for (int j = i + 1; j < 4; ++j) {
                    // faces i and j (opposite vertices i, j) share the edge between the other two vertices
                    double cs = Math.Clamp(-dot(n[i], n[j]), -1, 1);
                    double ang = Math.Acos(cs) * 180 / Math.PI;
                    mn = Math.Min(mn, ang); mx = Math.Max(mx, ang);
                }
            return (mn, mx);
        }
    }
}
