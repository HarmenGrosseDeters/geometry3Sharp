using System;
using System.Collections.Generic;
using System.IO;
using System.Security.Cryptography;
using System.Text.RegularExpressions;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression tests for the #2178 edge-key hash collision bug in <see cref="MeshMiteredOffset"/> and its
    /// <see cref="MeshMiteredOffset.CoplanarSimplifier"/>: 64-bit edge keys packed as <c>((long)u &lt;&lt; 32) | (uint)v</c>
    /// collide under the default <see cref="long"/> hash (<c>u ^ v</c>) on meshes with coherent vertex IDs, causing
    /// quadratic probing (about 85 s on 96k-triangle sphere offsets in #2114). Using <see cref="PairKeys.Comparer"/>
    /// (<see cref="EdgeKeyComparer.Instance"/>) keeps hash chains bounded while staying bit-identical.
    /// </summary>
    public class MeshMiteredOffsetTests_EdgeKeyHash
    {
        sealed class CountingComparer : IEqualityComparer<long>
        {
            readonly IEqualityComparer<long> inner;
            public long Hashes;
            public long Comparisons;

            public CountingComparer(IEqualityComparer<long> inner)
            {
                this.inner = inner;
            }

            public bool Equals(long x, long y)
            {
                ++Comparisons;
                return inner.Equals(x, y);
            }

            public int GetHashCode(long key)
            {
                ++Hashes;
                return inner.GetHashCode(key);
            }
        }

        static DMesh3 SubdividedBox(int edgeVertices)
        {
            var gen = new GridBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 1.0, 1.0)),
                EdgeVertices = edgeVertices,
                NoSharedVertices = false
            };
            gen.Generate();
            return gen.MakeDMesh();
        }

        static DMesh3 SubdividedOpenPatch(int side)
        {
            var m = new DMesh3();
            int n = side + 1;
            for (int y = 0; y < n; ++y) {
                for (int x = 0; x < n; ++x)
                    m.AppendVertex(new Vector3d((double)x / side, (double)y / side, 0.0));
            }
            for (int y = 0; y < side; ++y) {
                for (int x = 0; x < side; ++x) {
                    int v00 = y * n + x;
                    int v10 = v00 + 1;
                    int v01 = v00 + n;
                    int v11 = v01 + 1;
                    m.AppendTriangle(v00, v10, v11);
                    m.AppendTriangle(v00, v11, v01);
                }
            }
            return m;
        }

        static string ExactMeshHash(DMesh3 m)
        {
            using (var ms = new MemoryStream())
            using (var bw = new BinaryWriter(ms)) {
                bw.Write(m.VertexCount);
                bw.Write(m.TriangleCount);
                foreach (int vid in m.VertexIndices()) {
                    bw.Write(vid);
                    Vector3d p = m.GetVertex(vid);
                    bw.Write(BitConverter.DoubleToInt64Bits(p.x));
                    bw.Write(BitConverter.DoubleToInt64Bits(p.y));
                    bw.Write(BitConverter.DoubleToInt64Bits(p.z));
                }
                foreach (int tid in m.TriangleIndices()) {
                    bw.Write(tid);
                    Index3i t = m.GetTriangle(tid);
                    bw.Write(t.a);
                    bw.Write(t.b);
                    bw.Write(t.c);
                }
                using (var sha = SHA256.Create())
                    return BitConverter.ToString(sha.ComputeHash(ms.ToArray())).Replace("-", "");
            }
        }

        static string RepoRoot()
        {
            for (var d = new DirectoryInfo(AppContext.BaseDirectory); d != null; d = d.Parent) {
                if (Directory.Exists(Path.Combine(d.FullName, "mesh_ops")) && File.Exists(Path.Combine(d.FullName, "CLAUDE.md")))
                    return d.FullName;
            }
            return null;
        }

        [Fact]
        public void CoplanarSimplifier_CoherentGridMesh_UsesShortChainsAndMatchesDefaultHashBitForBit()
        {
            // Large coherent subdivided box (28 subdivisions/face -> 9,408 triangles): production PairKeys.Comparer
            // keeps hash chains short (< 3 comparisons per hash) and collapses all flat faces down to 12 triangles.
            DMesh3 large = SubdividedBox(29);
            Assert.True(large.TriangleCount >= 9000);

            var prodLarge = new CountingComparer(EdgeKeyComparer.Instance);
            DMesh3 simplifiedLarge;
            long workLarge;
            int removedLarge;
            PairKeys.ForTests = prodLarge;
            try {
                simplifiedLarge = MeshMiteredOffset.CoplanarSimplifier.Run(
                    large, 0.05, large.CachedBounds.DiagonalLength, Math.Max(65536L, 64L * large.TriangleCount),
                    CancellationToken.None, out workLarge, out removedLarge, requireNonDegenerate: true);
            } finally {
                PairKeys.ForTests = null;
            }

            Assert.NotNull(simplifiedLarge);
            Assert.Equal(12, simplifiedLarge.TriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(simplifiedLarge, checkSelfIntersections: true));
            Assert.True(removedLarge > 4000, "expected thousands of interior/crease vertices removed, got " + removedLarge);
            Assert.True(prodLarge.Hashes > 50000, "CoplanarSimplifier must use PairKeys.Comparer: hashes=" + prodLarge.Hashes);
            double prodChain = (double)prodLarge.Comparisons / prodLarge.Hashes;
            Assert.True(prodChain < 3.0, $"production comparer chain too long: {prodChain:F2} (hashes={prodLarge.Hashes}, comparisons={prodLarge.Comparisons})");

            // Smaller coherent grid box (14 subdivisions/face -> 2,352 triangles): compare production comparer
            // against EqualityComparer<long>.Default on the exact same mesh. Default hash collides heavily (> 10x),
            // while both comparers must produce the bit-identical output mesh.
            DMesh3 medium = SubdividedBox(15);
            long budget = Math.Max(65536L, 64L * medium.TriangleCount);

            var prodMed = new CountingComparer(EdgeKeyComparer.Instance);
            DMesh3 outProd;
            PairKeys.ForTests = prodMed;
            try {
                outProd = MeshMiteredOffset.CoplanarSimplifier.Run(
                    medium, 0.05, medium.CachedBounds.DiagonalLength, budget,
                    CancellationToken.None, out _, out _, requireNonDegenerate: true);
            } finally {
                PairKeys.ForTests = null;
            }

            var defMed = new CountingComparer(EqualityComparer<long>.Default);
            DMesh3 outDef;
            PairKeys.ForTests = defMed;
            try {
                outDef = MeshMiteredOffset.CoplanarSimplifier.Run(
                    medium, 0.05, medium.CachedBounds.DiagonalLength, budget,
                    CancellationToken.None, out _, out _, requireNonDegenerate: true);
            } finally {
                PairKeys.ForTests = null;
            }

            Assert.NotNull(outProd);
            Assert.NotNull(outDef);
            Assert.Equal(12, outProd.TriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(outProd, checkSelfIntersections: true));
            Assert.Equal(ExactMeshHash(outDef), ExactMeshHash(outProd));

            double prodMedChain = (double)prodMed.Comparisons / prodMed.Hashes;
            double defMedChain = (double)defMed.Comparisons / defMed.Hashes;
            Assert.True(prodMedChain < 3.0, $"production chain {prodMedChain:F2}");
            Assert.True(defMedChain > 10.0, $"expected default long hash to collide on coherent grid IDs, got {defMedChain:F2}");
        }

        [Theory]
        [InlineData(MeshMiteredOffset.OffsetModes.Outward)]
        [InlineData(MeshMiteredOffset.OffsetModes.Inward)]
        [InlineData(MeshMiteredOffset.OffsetModes.DoubleSided)]
        public void MeshMiteredOffset_CoherentSolid_UsesShortChainsAndIsBitIdenticalToDefaultHash(MeshMiteredOffset.OffsetModes mode)
        {
            DMesh3 input = mode == MeshMiteredOffset.OffsetModes.DoubleSided
                ? SubdividedOpenPatch(8)
                : SubdividedBox(4);
            if (mode != MeshMiteredOffset.OffsetModes.DoubleSided) {
                var rot = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 23.0);
                foreach (int vid in input.VertexIndices())
                    input.SetVertex(vid, rot * input.GetVertex(vid));
            }

            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(input),
                Mode = mode,
                Distance = 0.05,
                MiterLimit = 2.0,
                SimplifyFlatRegions = true,
                ConvexInsetEnabled = false
            };

            var prod = new CountingComparer(EdgeKeyComparer.Instance);
            PairKeys.ForTests = prod;
            try {
                Assert.True(op.Compute(), op.Error);
            } finally {
                PairKeys.ForTests = null;
            }
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            string hashProd = ExactMeshHash(op.Result);

            Assert.True(prod.Hashes > 1000, $"MeshMiteredOffset ({mode}) must use PairKeys.Comparer: hashes={prod.Hashes}");
            double chain = (double)prod.Comparisons / prod.Hashes;
            Assert.True(chain < 3.0, $"MeshMiteredOffset ({mode}) chain too long: {chain:F2} (hashes={prod.Hashes}, comparisons={prod.Comparisons})");

            // Reuse same instance with EqualityComparer<long>.Default: must produce the exact same bits.
            op.Mesh = new DMesh3(input);
            PairKeys.ForTests = EqualityComparer<long>.Default;
            try {
                Assert.True(op.Compute(), op.Error);
            } finally {
                PairKeys.ForTests = null;
            }
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            Assert.Equal(hashProd, ExactMeshHash(op.Result));

            // Reuse a third time with production comparer: deterministic bit-identical output.
            op.Mesh = new DMesh3(input);
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(hashProd, ExactMeshHash(op.Result));
        }

        [Fact]
        public void MeshMiteredOffsetFile_EveryLongKeyedSetHasAComparer()
        {
            string root = RepoRoot();
            Assert.NotNull(root);
            string[] paths = Directory.GetFiles(Path.Combine(root, "mesh_ops"), "MeshMiteredOffset*.cs");   // (the class is split into several files)
            Assert.True(paths.Length > 1);
            Array.Sort(paths, StringComparer.Ordinal);
            string text = string.Join("\n", Array.ConvertAll(paths, File.ReadAllText));

            var missing = new List<string>();
            int total = 0;
            foreach (Match m in Regex.Matches(text, @"new\s+(?:HashSet|Dictionary)<long(?=[,>])")) {
                int i = text.IndexOf('<', m.Index);
                int depth = 0;
                while (i < text.Length) {
                    if (text[i] == '<') depth++;
                    else if (text[i] == '>' && --depth == 0) { i++; break; }
                    i++;
                }
                while (i < text.Length && char.IsWhiteSpace(text[i])) i++;
                if (i >= text.Length) continue;
                if (text[i] == '{') {
                    total++;
                    missing.Add(text.Substring(m.Index, i - m.Index + 1));
                    continue;
                }
                if (text[i] != '(') continue;
                int argStart = i + 1;
                int pDepth = 1;
                i = argStart;
                while (i < text.Length && pDepth > 0) {
                    if (text[i] == '(') pDepth++;
                    else if (text[i] == ')') pDepth--;
                    i++;
                }
                string args = text.Substring(argStart, i - argStart - 1);
                total++;
                if (!args.Contains("PairKeys.Comparer") && !args.Contains("EdgeKeyComparer.Instance"))
                    missing.Add(text.Substring(m.Index, i - m.Index));
            }
            Assert.True(total >= 14, "expected at least 14 long-keyed collections in MeshMiteredOffset*.cs, found " + total);
            Assert.True(missing.Count == 0, "default-hashed long collections in MeshMiteredOffset*.cs: " + string.Join("; ", missing));
        }
    }
}
