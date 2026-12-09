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

        // a k-pointed star prism: rOut the tips, rIn the notches, h the height (the tips' edges are acute). CoreMath (correctly rounded) instead of
        // Math.Cos / Sin, whose last bit differs between the libm of Linux, Windows and .NET Framework: the pinned hashes need the same input everywhere
        internal static DMesh3 Star(int k, double rIn, double rOut, double h)
        {
            var m = new DMesh3();
            int n = 2 * k;
            var bot = new int[n];
            var top = new int[n];
            for (int i = 0; i < n; i++) {
                double a = Math.PI * i / k, r = (i % 2 == 0) ? rOut : rIn;
                bot[i] = m.AppendVertex(new Vector3d(r * g3.CoreMathPort.CoreMath.Cos(a), r * g3.CoreMathPort.CoreMath.Sin(a), 0));
                top[i] = m.AppendVertex(new Vector3d(r * g3.CoreMathPort.CoreMath.Cos(a), r * g3.CoreMathPort.CoreMath.Sin(a), h));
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
        [InlineData(1e-9, MeshMiteredOffset.OffsetModes.Outward)]
        [InlineData(1e-6, MeshMiteredOffset.OffsetModes.Inward)]
        public void Box_AtASmallDistance_IsOffsetCleanly(double relative, MeshMiteredOffset.OffsetModes mode)
        {
            DMesh3 box = Box(6);
            double d = relative * box.CachedBounds.DiagonalLength;
            AssertCleanOffsetBox(Run(box, mode, d), 6, d, mode, $"{mode} d/diag={relative}");
        }

        // a star prism with acute tips: 1e-5 of the diagonal now succeeds (it was refused in the boolean below about 1.8e-5 before, and also with a factor
        // c = 1e-2 instead of 1e-4)
        [Fact]
        public void AcuteStar_AboveItsLimit_Succeeds()
        {
            DMesh3 star = Star(5, 0.6, 3, 6);
            var ok = Run(star, MeshMiteredOffset.OffsetModes.Outward, 1e-5 * star.CachedBounds.DiagonalLength);
            Assert.True(ok.Status == MeshMiteredOffset.OffsetStatus.Success, $"{ok.Status} {ok.Error}");
            Assert.True(ok.RoundingClean);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(ok.Result, checkSelfIntersections: true));
            Assert.True(ok.Result.IsClosed());
        }

        // the same star at 1e-6 of the diagonal, below its limit (about 5.6e-6): refused at the final check (not in the boolean), naming the cause
        [Fact]
        public void AcuteStar_BelowItsLimit_IsRefusedWithTheCause()
        {
            DMesh3 star = Star(5, 0.6, 3, 6);
            var refused = Run(star, MeshMiteredOffset.OffsetModes.Outward, 1e-6 * star.CachedBounds.DiagonalLength);
            output.WriteLine(refused.Error);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, refused.Status);
            Assert.Null(refused.Result);
            Assert.Contains("cleanliness verification: degenerate triangles", refused.Error);
            Assert.Contains("likely cause is the offset of an acute part", refused.Error);
            Assert.Contains("#2145", refused.Error);
            Assert.DoesNotContain("RoundingNotClean", refused.Error);
        }

        // without the coplanar cleanup a small offset keeps its strips of width d: below about 1.4e-6 of the diagonal they are under 1e-12 diag^2, and the
        // refusal names SimplifyFlatRegions as the cause (before #2145 it was RoundingNotClean in the boolean)
        [Fact]
        public void Box_WithoutTheCoplanarCleanup_AtASmallDistance_IsRefusedNamingIt()
        {
            DMesh3 box = Box(6);
            var op = new MeshMiteredOffset { Mesh = box, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 1e-6 * box.CachedBounds.DiagonalLength, SimplifyFlatRegions = false };
            op.Compute();
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, op.Status);
            Assert.Contains("with SimplifyFlatRegions = false a small offset keeps its strips", op.Error);
        }

        // a box rotated about z (its faces stay planar in rounding: the rotation keeps z, the side faces are vertical) at 1e-6 and 1e-9 of the diagonal
        [Theory]
        [InlineData(1e-6)]
        [InlineData(1e-9)]
        public void BoxRotatedAboutZ_AtASmallDistance_IsOffsetCleanly(double relative)
        {
            DMesh3 box = Invariance.Transformed(Box(6), Similarity.RotatedZ);
            var op = Run(box, MeshMiteredOffset.OffsetModes.Outward, relative * box.CachedBounds.DiagonalLength);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{op.Status} {op.Error}");
            Assert.True(op.RoundingClean);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.True(op.Result.IsClosed());
        }

        // DoubleSided: an open L-shaped sheet (two squares meeting at a right-angled crease) thickened by 1e-6 and 1e-8 of its diagonal (before #2145:
        // RoundingNotClean from 1e-6)
        [Theory]
        [InlineData(1e-6)]
        [InlineData(1e-8)]
        public void OpenSheet_DoubleSided_AtASmallDistance_IsThickenedCleanly(double relative)
        {
            DMesh3 sheet = LSheet();
            double d = relative * sheet.CachedBounds.DiagonalLength;
            var op = Run(sheet, MeshMiteredOffset.OffsetModes.DoubleSided, d);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{op.Status} {op.Error}");
            Assert.True(op.RoundingClean);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.True(op.Result.IsClosed());
            AxisAlignedBox3d b = op.Result.CachedBounds;
            Assert.True(Math.Abs(b.Min.z - (-d)) <= 0.05 * d, $"min z {b.Min.z:R}, expected {-d:R}");
        }

        static DMesh3 LSheet()
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(4, 0, 0)), c = m.AppendVertex(new Vector3d(4, 4, 0));
            int d = m.AppendVertex(new Vector3d(0, 4, 0)), e = m.AppendVertex(new Vector3d(4, 0, 4)), f = m.AppendVertex(new Vector3d(4, 4, 4));
            m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); m.AppendTriangle(b, e, f); m.AppendTriangle(b, f, c);
            return m;
        }

        // Pinned FNV-1a hashes of vertex IDs, coordinate bits, and triangles from d = 1e-4 of the diagonal up:
        // star (asymmetric non-dyadic X range) was re-pinned under #2214 exact per-axis work-frame origin (clean, closed, same triangle counts
        // and bounds); re-pinned under V2 of lever S2 (#2326), #2355 (zip_strip), and #2230 / #2257 Step B (dynamic min-degree removal order
        // breaks cocircular ties or orders the same triangles differently; on star Outward 1e-2, MeshMiteredOffset's post-boolean coplanar
        // cleanup now matches the 136 triangles of 1e-4 / 2e-4 with identical volume to 1e-9).
        [Theory]
        [InlineData("star", MeshMiteredOffset.OffsetModes.Outward, 1e-4, 136, 0xC0246F73FBC1EBA1UL)]
        [InlineData("star", MeshMiteredOffset.OffsetModes.Outward, 2e-4, 136, 0x7E34CD5E6E6D70C4UL)]
        [InlineData("star", MeshMiteredOffset.OffsetModes.Outward, 1e-2, 136, 0x13AE2BA3EE8FEFF1UL)]
        [InlineData("star", MeshMiteredOffset.OffsetModes.Inward, 1e-3, 76, 0x05819AA470DEAFCBUL)]
        [InlineData("box", MeshMiteredOffset.OffsetModes.Outward, 1e-4, 12, 0x0C3E5AB8A0C419ABUL)]
        [InlineData("box", MeshMiteredOffset.OffsetModes.Outward, 1e-3, 12, 0x4B32FA0792D38177UL)]
        [InlineData("sheet", MeshMiteredOffset.OffsetModes.DoubleSided, 1e-4, 20, 0x8A5C9665055FC247UL)]
        [InlineData("sheet", MeshMiteredOffset.OffsetModes.DoubleSided, 1e-3, 20, 0x8F7512EBBF307823UL)]
        public void FromATenThousandthOfTheDiagonal_PinnedHashesMatchBaseline(string shape, MeshMiteredOffset.OffsetModes mode, double relative, int triangles, ulong hash)
        {
            DMesh3 m = shape == "star" ? Star(5, 0.6, 3, 6) : shape == "sheet" ? LSheet() : Box(6);
            var op = Run(m, mode, relative * m.CachedBounds.DiagonalLength);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{op.Status} {op.Error}");
            Assert.Equal(triangles, op.Result.TriangleCount);
            Assert.Equal(hash.ToString("X16"), Hash(op.Result).ToString("X16"));
        }

        // a box with a separate tiny box (edge e of the diagonal, 2 units away): the default run succeeds, and its result is master's bit for bit
        // (the small-offset rounding alone would fragment it: the cleanup reverted and gave 138 + 134 triangles instead of 12 + 12)
        [Theory]
        [InlineData(3e-6, 1e-5, 24, 0x6D8FD9172B41E23CUL)]
        [InlineData(3e-5, 3e-6, 24, 0x1322C9AB356C0495UL)]
        public void BoxWithATinyBox_DefaultRunSucceeds_ResultIsMasters(double e, double relative, int triangles, ulong hash)
        {
            DMesh3 mesh = BoxWithTinyBox(e);
            var op = Run(mesh, MeshMiteredOffset.OffsetModes.Outward, relative * mesh.CachedBounds.DiagonalLength);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{op.Status} {op.Error}");
            Assert.Equal(triangles, op.Result.TriangleCount);
            Assert.Equal(hash.ToString("X16"), Hash(op.Result).ToString("X16"));
        }

        internal static DMesh3 BoxWithTinyBox(double e)
        {
            DMesh3 mesh = Box(6);
            double s = e * Math.Sqrt(3) * 6;
            var g = new TrivialBox3Generator { Box = new Box3d(new Vector3d(8 + s / 2, 3 + s / 2, 3 + s / 2), new Vector3d(s / 2, s / 2, s / 2)), NoSharedVertices = false };
            g.Generate();
            MeshEditor.Append(mesh, g.MakeDMesh());
            return mesh;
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
