// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using System;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Small offset distances (#2145): the rounding of the offset's exact booleans calls a triangle degenerate below min(1e-12, 1e-4 (d/diag)^2) diag^2
    /// (MeshMiteredOffset.rounding_degenerate_area) instead of the fixed 1e-12 diag^2. The final check keeps 1e-12.
    /// - A box keeps its d x d corners and is offset cleanly down to 1e-9 of its diagonal. Before, it was refused below about 1.8e-6.
    /// - An acute part is offset down to a few 1e-6 of its diagonal. Below that its slivers are refused at the final check, with the cause in the message.
    /// </summary>
    public class MeshMiteredOffsetSmallDistanceTests
    {
        readonly ITestOutputHelper output;
        public MeshMiteredOffsetSmallDistanceTests(ITestOutputHelper output) { this.output = output; }

        static DMesh3 Box(double s)
        {
            var g = new TrivialBox3Generator { Box = new Box3d(new Vector3d(s / 2, s / 2, s / 2), new Vector3d(s / 2, s / 2, s / 2)), NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        // a k-pointed star prism: rOut the tips, rIn the notches, h the height (the tips' edges are acute)
        static DMesh3 Star(int k, double rIn, double rOut, double h)
        {
            var m = new DMesh3();
            int n = 2 * k;
            var bot = new int[n];
            var top = new int[n];
            for (int i = 0; i < n; i++) {
                double a = Math.PI * i / k, r = (i % 2 == 0) ? rOut : rIn;
                bot[i] = m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), 0));
                top[i] = m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), h));
            }
            int cb = m.AppendVertex(new Vector3d(0, 0, 0)), ct = m.AppendVertex(new Vector3d(0, 0, h));
            for (int i = 0; i < n; i++) {
                int j = (i + 1) % n;
                m.AppendTriangle(cb, bot[j], bot[i]);
                m.AppendTriangle(ct, top[i], top[j]);
                m.AppendTriangle(bot[i], bot[j], top[j]);
                m.AppendTriangle(bot[i], top[j], top[i]);
            }
            return m;
        }

        static MeshMiteredOffset Run(DMesh3 m, MeshMiteredOffset.OffsetModes mode, double d)
        {
            var op = new MeshMiteredOffset { Mesh = m, Mode = mode, Distance = d };
            op.Compute();
            return op;
        }

        // the success contract: clean, closed, the offset where it must be
        static void AssertCleanOffsetBox(MeshMiteredOffset op, double s, double d, MeshMiteredOffset.OffsetModes mode, string label)
        {
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{label}: {op.Status} {op.Error}");
            Assert.True(op.RoundingClean, label);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.True(op.Result.IsClosed(), label);
            AxisAlignedBox3d b = op.Result.CachedBounds;
            double sign = mode == MeshMiteredOffset.OffsetModes.Outward ? 1 : -1;
            // the box [0, s]^3 offset by d is [-d, s + d]^3 (Outward, mitered corners) or [d, s - d]^3 (Inward), within the rounding's 5 % of d
            Assert.True(Math.Abs(b.Max.x - (s + sign * d)) <= 0.05 * d, $"{label}: max x {b.Max.x:R}, expected {s + sign * d:R}");
            Assert.True(Math.Abs(b.Min.z - (-sign * d)) <= 0.05 * d, $"{label}: min z {b.Min.z:R}, expected {-sign * d:R}");
        }

        // a unit box: d = 1e-6 of the diagonal, below the old limit of 1.8e-6 (Outward was RoundingNotClean in the boolean), and 1e-8, near the frame's floor
        [Theory]
        [InlineData(1e-6, MeshMiteredOffset.OffsetModes.Outward)]
        [InlineData(1e-8, MeshMiteredOffset.OffsetModes.Outward)]
        [InlineData(1e-6, MeshMiteredOffset.OffsetModes.Inward)]
        public void Box_AtASmallDistance_IsOffsetCleanly(double relative, MeshMiteredOffset.OffsetModes mode)
        {
            DMesh3 box = Box(6);
            double d = relative * box.CachedBounds.DiagonalLength;
            AssertCleanOffsetBox(Run(box, mode, d), 6, d, mode, $"{mode} d/diag={relative}");
        }

        // a star prism with acute tips: 1e-5 of the diagonal now succeeds (it was refused in the boolean below about 1.8e-5 before, and also with a factor
        // c = 1e-2 instead of 1e-4); 1e-6 is below its limit (about 5.6e-6) and is refused at the final check, naming the cause
        [Fact]
        public void AcuteStar_AboveItsLimit_Succeeds_BelowIt_IsRefusedWithTheCause()
        {
            DMesh3 star = Star(5, 0.6, 3, 6);
            double diag = star.CachedBounds.DiagonalLength;

            var ok = Run(star, MeshMiteredOffset.OffsetModes.Outward, 1e-5 * diag);
            Assert.True(ok.Status == MeshMiteredOffset.OffsetStatus.Success, $"{ok.Status} {ok.Error}");
            Assert.True(ok.RoundingClean);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(ok.Result, checkSelfIntersections: true));
            Assert.True(ok.Result.IsClosed());

            var refused = Run(star, MeshMiteredOffset.OffsetModes.Outward, 1e-6 * diag);
            output.WriteLine(refused.Error);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, refused.Status);
            Assert.Null(refused.Result);
            // refused at the final check (not in the boolean as RoundingNotClean), with the cause
            Assert.Contains("cleanliness verification: degenerate triangles", refused.Error);
            Assert.Contains("of the diagonal", refused.Error);
            Assert.Contains("#2145", refused.Error);
            Assert.DoesNotContain("RoundingNotClean", refused.Error);
        }

        // the results from d = 1e-4 of the diagonal up are those of master before #2145, bit for bit (FNV-1a hashes of the vertex ids, coordinate bits
        // and triangles, taken on master 21670bb1)
        [Theory]
        [InlineData("star", MeshMiteredOffset.OffsetModes.Outward, 1e-4, 136, 0xE5964A7397777A76UL)]
        [InlineData("star", MeshMiteredOffset.OffsetModes.Outward, 2e-4, 144, 0x52CDC1C1F94E9B99UL)]
        [InlineData("star", MeshMiteredOffset.OffsetModes.Outward, 1e-2, 136, 0xC439B754F5925A9AUL)]
        [InlineData("star", MeshMiteredOffset.OffsetModes.Inward, 1e-3, 76, 0xE1AEE686008228E1UL)]
        [InlineData("box", MeshMiteredOffset.OffsetModes.Outward, 1e-4, 12, 0x17D690A2365FD00DUL)]
        [InlineData("box", MeshMiteredOffset.OffsetModes.Outward, 1e-3, 12, 0x447965BCF99F00ADUL)]
        public void FromATenThousandthOfTheDiagonal_ResultsAreUnchanged(string shape, MeshMiteredOffset.OffsetModes mode, double relative, int triangles, ulong hash)
        {
            DMesh3 m = shape == "star" ? Star(5, 0.6, 3, 6) : Box(6);
            var op = Run(m, mode, relative * m.CachedBounds.DiagonalLength);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{op.Status} {op.Error}");
            Assert.Equal(triangles, op.Result.TriangleCount);
            Assert.Equal(hash.ToString("X16"), Hash(op.Result).ToString("X16"));
        }

        static ulong Hash(DMesh3 m)
        {
            ulong h = 14695981039346656037UL;
            void Add(ulong x) { for (int i = 0; i < 8; i++) { h ^= (x >> (8 * i)) & 0xff; h *= 1099511628211UL; } }
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                Add((ulong)v);
                Add((ulong)BitConverter.DoubleToInt64Bits(p.x));
                Add((ulong)BitConverter.DoubleToInt64Bits(p.y));
                Add((ulong)BitConverter.DoubleToInt64Bits(p.z));
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i tri = m.GetTriangle(t);
                Add((ulong)t); Add((ulong)tri.a); Add((ulong)tri.b); Add((ulong)tri.c);
            }
            return h;
        }

        // invariance: in every similarity the box at d = 1e-6 diag is offset cleanly, or refused because d is below the world floor (1024 ulp of the
        // coordinates, the rotated millimetre frame at UTM); the 2^k frames give the identity's result scaled, bit for bit
        [Fact]
        public void Box_AtASmallDistance_UnderSimilarities_IsCleanOrBelowTheFloor_Pow2IsBitIdentical()
        {
            DMesh3 box = Box(6);
            double d = 1e-6 * box.CachedBounds.DiagonalLength;
            var reference = Run(box, MeshMiteredOffset.OffsetModes.Outward, d);
            AssertCleanOffsetBox(reference, 6, d, MeshMiteredOffset.OffsetModes.Outward, "identity");
            int clean = 0;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 input = Invariance.Transformed(box, s);
                var op = Run(input, MeshMiteredOffset.OffsetModes.Outward, s.ApplyLength(d));
                output.WriteLine($"{s.Name}: {op.Status} {op.Error}");
                if (op.Status == MeshMiteredOffset.OffsetStatus.InvalidParameters) {
                    Assert.Contains("floating-point resolution", op.Error);
                    continue;
                }
                if (s.IsRotated && op.Status == MeshMiteredOffset.OffsetStatus.Failed) {
                    // a rotated box's faces are planar only up to the rounding of the rotation: its offset has slivers like an acute part's, refused with the cause
                    Assert.Contains("cleanliness verification: degenerate triangles", op.Error);
                    Assert.Contains("#2145", op.Error);
                    Assert.Null(op.Result);
                    continue;
                }
                Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{s.Name}: {op.Status} {op.Error}");
                Assert.True(op.RoundingClean, s.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
                Assert.True(op.Result.IsClosed(), s.Name);
                ++clean;
                if (s.IsExact && s.Scale != 1 && !s.IsRotated && s.Translation == Vector3d.Zero)
                    Assert.Equal("", Invariance.Difference(reference.Result, Invariance.MappedBack(op.Result, s)));
            }
            Assert.True(clean >= 6, $"only {clean} frames clean");
        }

        // reuse: one instance, small d, a large d in between, small d again: the same results bit for bit
        [Fact]
        public void Reuse_ComputeTwice_WithALargeDistanceInBetween_GivesTheSameResult()
        {
            DMesh3 box = Box(6);
            double diag = box.CachedBounds.DiagonalLength;
            var op = new MeshMiteredOffset { Mesh = box, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 1e-6 * diag };
            Assert.True(op.Compute());
            DMesh3 first = op.Result;
            op.Distance = 0.05 * diag;
            Assert.True(op.Compute());
            DMesh3 large = op.Result;
            op.Distance = 1e-6 * diag;
            Assert.True(op.Compute());
            Assert.Equal("", Invariance.Difference(first, op.Result));
            Assert.True(op.RoundingClean);

            var fresh = Run(box, MeshMiteredOffset.OffsetModes.Outward, 0.05 * diag);
            Assert.Equal("", Invariance.Difference(fresh.Result, large));
        }
    }
}
