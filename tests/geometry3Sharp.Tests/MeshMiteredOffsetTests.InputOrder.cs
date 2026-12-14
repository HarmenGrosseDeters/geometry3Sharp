using System;
using System.Collections.Generic;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    // #2764: where does the order of the input triangles enter MeshMiteredOffset? Stage hashes per ordering, keyed by coordinates (order free).
    // Findings (2026-12-14): the patch partition never depends on the order on these inputs; the canonical normals (fp sum order) and the emitted pieces do;
    // CanonicalInputOrderEnabled makes every stage and the result identical for all orders (it does not make a failing geometry succeed).
    [Collection("MiteredOffsetProbeSwitches")]
    public class MeshMiteredOffsetTests_InputOrder
    {
        readonly ITestOutputHelper o; public MeshMiteredOffsetTests_InputOrder(ITestOutputHelper o) { this.o = o; }
        static string H(string s) { using (var sha = SHA256.Create()) return BitConverter.ToString(sha.ComputeHash(Encoding.UTF8.GetBytes(s))).Replace("-", "").Substring(0, 10); }
        static string K(Vector3d p) => BitConverter.DoubleToInt64Bits(p.x).ToString("X") + "," + BitConverter.DoubleToInt64Bits(p.y).ToString("X") + "," + BitConverter.DoubleToInt64Bits(p.z).ToString("X");
        static string TK(Vector3d[] v, Index3i f) { var a = new[] { K(v[f.a]), K(v[f.b]), K(v[f.c]) }; Array.Sort(a, StringComparer.Ordinal); return string.Join("|", a); }

        static DMesh3 ShuffleTriangles(DMesh3 m, int seed)
        {
            var r = new DMesh3();
            var map = new Dictionary<int, int>();
            foreach (int v in m.VertexIndices()) map[v] = r.AppendVertex(m.GetVertex(v));
            var tris = m.TriangleIndices().Select(t => m.GetTriangle(t)).ToList();
            var rng = new Random(seed * 7919 + 1);
            for (int i = tris.Count - 1; i > 0; --i) { int j = rng.Next(i + 1); (tris[i], tris[j]) = (tris[j], tris[i]); }
            foreach (var f in tris) r.AppendTriangle(new Index3i(map[f.a], map[f.b], map[f.c]));
            return r;
        }

        (string partition, string normals, string planes, string pieces, string status, string result) Stages(DMesh3 m, double fracOfDiag, MeshMiteredOffset.OffsetModes mode)
        {
            string part = "", norm = "", pl = "", pcs = "";
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = mode, Distance = fracOfDiag * m.CachedBounds.DiagonalLength, MiterLimit = 4.0, SafeRounding = true, SimplifyFlatRegions = true };
            op.PatchStageHook = info => {
                var groups = new Dictionary<int, List<int>>();
                for (int t = 0; t < info.Tris.Count; ++t) if (info.Valid[t] && info.PatchId[t] >= 0) { if (!groups.TryGetValue(info.PatchId[t], out var l)) groups[info.PatchId[t]] = l = new List<int>(); l.Add(t); }
                var parts = new List<string>(); var norms = new List<string>(); var pls = new List<string>();
                foreach (var kv in groups) {
                    var keys = kv.Value.Select(t => TK(info.Verts, info.Tris[t])).OrderBy(x => x, StringComparer.Ordinal).ToList();
                    string pk = string.Join(";", keys);
                    parts.Add(pk);
                    norms.Add(H(pk) + ":" + K(info.Normal[kv.Value[0]]));
                    pls.Add(H(pk) + ":" + info.Active(kv.Key) + ":" + BitConverter.DoubleToInt64Bits(info.Spread(kv.Key)).ToString("X"));
                }
                part = H(string.Join("#", parts.OrderBy(x => x, StringComparer.Ordinal)));
                norm = H(string.Join("#", norms.OrderBy(x => x, StringComparer.Ordinal)));
                pl = H(string.Join("#", pls.OrderBy(x => x, StringComparer.Ordinal)));
            };
            op.PiecesStageHook = (wm, comb) => { pcs = H(string.Join(";", comb.TriangleIndices().Select(t => { var f = comb.GetTriangle(t); var a = new[] { K(comb.GetVertex(f.a)), K(comb.GetVertex(f.b)), K(comb.GetVertex(f.c)) }; Array.Sort(a, StringComparer.Ordinal); return string.Join("|", a); }).OrderBy(x => x, StringComparer.Ordinal))); };
            op.Compute();
            string res = op.Result == null ? "-" : H(string.Join(";", op.Result.TriangleIndices().Select(t => { var f = op.Result.GetTriangle(t); var a = new[] { K(op.Result.GetVertex(f.a)), K(op.Result.GetVertex(f.b)), K(op.Result.GetVertex(f.c)) }; Array.Sort(a, StringComparer.Ordinal); return string.Join("|", a); }).OrderBy(x => x, StringComparer.Ordinal)));
            return (part, norm, pl, pcs, op.Status == MeshMiteredOffset.OffsetStatus.Success ? "ok" : "refused", res);
        }

        const int Orders = 5;

        List<(string, string, string, string, string, string)> Report(string name, Func<DMesh3, int, DMesh3> perm, DMesh3 m, double frac, MeshMiteredOffset.OffsetModes mode)
        {
            var rows = new List<(string, string, string, string, string, string)>();
            for (int p = 0; p < Orders; ++p) rows.Add(Stages(p == 0 ? m : perm(m, p), frac, mode));
            var ret = rows;
            o.WriteLine($"{name}: orders distinct: partition {rows.Select(r => r.Item1).Distinct().Count()}, canonical normals {rows.Select(r => r.Item2).Distinct().Count()}, plane flags/spread {rows.Select(r => r.Item3).Distinct().Count()}, pieces {rows.Select(r => r.Item4).Distinct().Count()}, status {string.Join("", rows.Select(r => r.Item5 == "ok" ? "o" : "r"))}, result {rows.Select(r => r.Item6).Distinct().Count()}");
            return ret;
        }

        [Theory]
        [InlineData("shuffle")]
        [InlineData("permute")]
        public void CanonicalInputOrder_GivesOneResultForEveryOrderOfTheTriangles(string family)
        {
            var sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 6 }.Generate().MakeDMesh();
            var inputs = new List<(string, DMesh3, double)> { ("repro s=1e-9", Issue2363ApexRepro.Build(1e-9), 0.005), ("cube-sphere", sphere, 0.05) };
            Func<DMesh3, int, DMesh3> perm = family == "shuffle" ? (Func<DMesh3, int, DMesh3>)ShuffleTriangles : Invariance.Permuted;
            try {
                MeshMiteredOffset.CanonicalInputOrderEnabled = true;
                foreach (var (name, m, frac) in inputs) {
                    {
                        string fam = family;
                        var rows = Report($"{name} {fam}", perm, m, frac, MeshMiteredOffset.OffsetModes.Outward);
                        Assert.Single(rows.Select(r => r.Item1).Distinct());   // patch partition
                        Assert.Single(rows.Select(r => r.Item2).Distinct());   // canonical normals
                        Assert.Single(rows.Select(r => r.Item3).Distinct());   // plane flags and spread
                        Assert.Single(rows.Select(r => r.Item4).Distinct());   // pieces
                        Assert.Single(rows.Select(r => r.Item5).Distinct());   // status
                        Assert.Single(rows.Select(r => r.Item6).Distinct());   // result
                    }
                }
            } finally { MeshMiteredOffset.CanonicalInputOrderEnabled = false; }
        }

        [Fact]
        public void WithoutIt_ThePatchPartitionIsStillTheSame_AndTheCanonicalNormalsAreNot()
        {
            MeshMiteredOffset.CanonicalInputOrderEnabled = false;
            var rows = Report("repro s=1e-9 shuffle (switch off)", ShuffleTriangles, Issue2363ApexRepro.Build(1e-9), 0.005, MeshMiteredOffset.OffsetModes.Outward);
            Assert.Single(rows.Select(r => r.Item1).Distinct());
            Assert.True(rows.Select(r => r.Item2).Distinct().Count() > 1, "the sum order of the canonical normal no longer depends on the order: update the finding of #2764");
        }
    }
}
