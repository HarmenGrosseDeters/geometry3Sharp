using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair.RecoverLostSurface (#3248): the exact result that only the volume checks refused, in place of a grid result that lost visible surface.
    /// First the whole repair, then each condition of the choice (MeshRobustRepairRefusedResult) from both sides of its limit.
    /// </summary>
    public class MeshRobustRepairRecoverLostSurfaceTests
    {
        readonly ITestOutputHelper o;
        public MeshRobustRepairRecoverLostSurfaceTests(ITestOutputHelper output) { o = output; }

        static DMesh3 Box(double x, double y, double z, double half, bool inward = false)
        {
            DMesh3 m = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(x, y, z), new Vector3d(half, half, half)) }.Generate().MakeDMesh();
            if (inward)
                m.ReverseOrientation();
            return m;
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }

        static DMesh3 Sphere(double radius)
        {
            return new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = 4 }.Generate().MakeDMesh();
        }

        // a sphere as loose triangles, a share of them missing: too open for the winding number to say what is inside near the holes
        internal static DMesh3 SphereSoup(double missing, int seed, double reversed = 0)
        {
            var rnd = new Random(seed);
            DMesh3 s = Sphere(1);
            var m = new DMesh3();
            foreach (int t in s.TriangleIndices()) {
                if (rnd.NextDouble() < missing)
                    continue;
                Vector3d a = Vector3d.Zero, b = a, c = a;
                s.GetTriVertices(t, ref a, ref b, ref c);
                bool flip = rnd.NextDouble() < reversed;
                m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(flip ? c : b), m.AppendVertex(flip ? b : c));
            }
            return m;
        }

        static MeshRobustRepair Run(DMesh3 mesh, bool recover, Action<MeshRobustRepair> configure = null)
        {
            var r = new MeshRobustRepair(new DMesh3(mesh)) { RecoverLostSurface = recover, SolidifyResolution = 48, WrapRelativeAlpha = 20 };
            configure?.Invoke(r);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            return r;
        }

        static string Bits(DMesh3 m)
        {
            return string.Join(";", m.VertexIndices().Select(v => {
                Vector3d p = m.GetVertex(v);
                return BitConverter.DoubleToInt64Bits(p.x) + "," + BitConverter.DoubleToInt64Bits(p.y) + "," + BitConverter.DoubleToInt64Bits(p.z);
            })) + "|" + string.Join(";", m.TriangleIndices().Select(t => m.GetTriangle(t).ToString()));
        }

        // seeds with 20 % of the triangles missing on which the grid lost surface and the exact result was refused
        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        public void RefusedExactResult_IsTaken_WhereTheGridLostSurface(int seed)
        {
            DMesh3 input = SphereSoup(0.2, seed);
            var off = Run(input, false);
            var on = Run(input, true);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, off.ResultPath);
            Assert.False(off.RecoveredLostSurface);
            Assert.True(on.RecoveredLostSurface);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, on.ResultPath);
            Assert.True(on.UsedExactResolve && !on.UsedSolidify && !on.UsedAlphaWrap && on.ExactResolveReason == "" && on.ResultReason == "");
            double missing, extra;
            double before = MeshRepairMetrics.VolumeIoU(Sphere(1), off.Mesh, out missing, out extra), after = MeshRepairMetrics.VolumeIoU(Sphere(1), on.Mesh, out missing, out extra);
            o.WriteLine($"{before} {after} agreement {on.RepairVolumeIoU}");
            Assert.True(after > before + 0.01 && after > 0.99);
            Assert.Equal(on.RefusedResultReport.AgreementExact, on.RepairVolumeIoU);
            // corners of the input that are farther than 0.1 % of the diagonal from the result
            o.WriteLine($"lost corners {LostCorners(input, off.Mesh)} {LostCorners(input, on.Mesh)} of {input.VertexCount}");
            Assert.Equal(0, LostCorners(input, on.Mesh));
            Assert.True(LostCorners(input, off.Mesh) > 0);
        }

        static int LostCorners(DMesh3 from, DMesh3 to)
        {
            var tree = new DMeshAABBTree3(to, true);
            double limit = 1e-3 * from.CachedBounds.DiagonalLength;
            return from.VertexIndices().Count(v => {
                double d2;
                tree.FindNearestTriangle(from.GetVertex(v), out d2);
                return Math.Sqrt(d2) > limit;
            });
        }

        [Fact]
        public void Off_ByDefault_AndWithoutEffectWhereTheChoiceKeepsTheFallback()
        {
            Assert.False(new MeshRobustRepair(new DMesh3()).RecoverLostSurface);
            // seed 6: the exact result loses 3 % of the visible surface. The last input is clean after the repair stage: no fallback, no choice
            foreach (DMesh3 input in new DMesh3[] { SphereSoup(0.2, 6), SphereSoup(0.2, 1, reversed: 0.4), SphereSoup(0.2, 0) }) {
                var off = Run(input, false);
                var on = Run(input, true);
                Assert.False(on.RecoveredLostSurface);
                Assert.Equal(Bits(off.Mesh), Bits(on.Mesh));
                Assert.Equal(off.ResultPath, on.ResultPath);
                Assert.Equal(off.ExactResolveReason, on.ExactResolveReason);
                Assert.Equal(off.RepairVolumeIoU, on.RepairVolumeIoU);
                Assert.Equal(off.TopologyChanged, on.TopologyChanged);
                Assert.Equal(off.GenusAfter, on.GenusAfter);
            }
        }

        [Fact]
        public void NeedsTheRefusedResults_OfAcceptInputAsGiven()
        {
            Assert.False(Run(SphereSoup(0.2, 1), true, c => c.AcceptInputAsGiven = false).RecoveredLostSurface);
        }

        [Fact]
        public void Reuse_AndRepeat_GiveTheSameBits_AndResetTheFlag()
        {
            DMesh3 input = SphereSoup(0.2, 4);
            var r = Run(input, true);
            string first = Bits(r.Mesh);
            Assert.True(r.RecoveredLostSurface);
            Assert.True(r.Apply());         // (the result as input)
            Assert.False(r.RecoveredLostSurface);
            r.Mesh.Copy(input);
            Assert.True(r.Apply());
            Assert.True(r.RecoveredLostSurface);
            Assert.Equal(first, Bits(r.Mesh));
        }

        [Fact]
        public void CancelDuringTheChoice_MakesApplyFalse()
        {
            var r = new MeshRobustRepair(SphereSoup(0.2, 1)) { RecoverLostSurface = true, SolidifyResolution = 48, AlphaWrapFallback = false };
            r.CancelF = () => r.UsedSolidify;       // (set just before the choice)
            Assert.False(r.Apply());
            Assert.False(r.RecoveredLostSurface);
            r = new MeshRobustRepair(SphereSoup(0.2, 1)) { SolidifyResolution = 48, AlphaWrapFallback = false };
            r.RecoverLostSurface = true;
            Assert.True(r.Apply());
            Assert.True(r.RecoveredLostSurface);
        }

        public static IEnumerable<object[]> Names() { return Similarity.Names(); }

        [Theory]
        [MemberData(nameof(Names))]
        public void Invariance_TheSameChoice(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 input = SphereSoup(0.2, 4);
            var b = Run(input, true);
            var r = Run(Invariance.Transformed(input, s), true);
            Assert.True(b.RecoveredLostSurface);
            Assert.True(r.RecoveredLostSurface);
            if (s.IsExact) {
                Assert.Equal(b.RefusedResultReport, r.RefusedResultReport);
                Assert.Equal(b.Mesh.VertexCount, r.Mesh.VertexCount);
                foreach (int v in b.Mesh.VertexIndices())
                    Assert.Equal(b.Mesh.GetVertex(v) * s.Scale, r.Mesh.GetVertex(v));
            }
        }

        static MeshRobustRepairRefusedResult.Report Choose(DMesh3 input, DMesh3 exact, DMesh3 fallback)
        {
            return MeshRobustRepairRefusedResult.Choose(input, exact, fallback, null);
        }

        [Fact]
        public void ALargeGain_IsTaken_NoGain_IsNot()
        {
            DMesh3 input = Join(Box(0, 0, 0, 0.5), Box(3, 0, 0, 0.4));      // the second box: 0.39 of the area
            Assert.True(Choose(input, input, Box(0, 0, 0, 0.5)).Take);
            Assert.False(Choose(input, Box(0, 0, 0, 0.5), Box(0, 0, 0, 0.5)).Take);
            Assert.False(Choose(input, Box(0, 0, 0, 0.5), input).Take);
            Assert.False(Choose(input, input, input).Take);
        }

        [Fact]
        public void ALossBelowTheLimitOfTheMark_KeepsTheFallback()
        {
            // the small box: side^2 / (1 + side^2) of the area
            foreach (double side in new double[] { 0.085, 0.12 }) {
                DMesh3 input = Join(Box(0, 0, 0, 0.5), Box(1, 0, 0, side / 2));
                var r = Choose(input, input, Box(0, 0, 0, 0.5));
                o.WriteLine($"{side} {r.VisibleLostFallback}");
                Assert.Equal(side > 0.1, r.Take);
            }
        }

        [Fact]
        public void WithoutALargeGain_TheExactResultMustKeepNearlyAll()
        {
            // the fallback loses a box of 0.14 of the area; the exact result keeps it and loses a small one of 0.012 or 0.033
            foreach (double side in new double[] { 0.12, 0.2 }) {
                DMesh3 input = Join(Box(0, 0, 0, 0.5), Box(1.5, 0, 0, 0.2), Box(-1, 0, 0, side / 2));
                var r = Choose(input, Join(Box(0, 0, 0, 0.5), Box(1.5, 0, 0, 0.2)), Join(Box(0, 0, 0, 0.5), Box(-1, 0, 0, side / 2)));
                o.WriteLine($"{side} {r.VisibleLostFallback} {r.VisibleLostExact} {r.AgreementFallback} {r.AgreementExact}");
                Assert.Equal(side < 0.15, r.Take);
            }
        }

        [Fact]
        public void WithoutALargeGain_MoreLossOfTheWholeSurface_KeepsTheFallback()
        {
            // a body inside the first box (its surface is hidden): the exact result keeps the side box but not the body
            DMesh3 input = Join(Box(0, 0, 0, 0.5), Box(0, 0, 0, 0.3), Box(1.5, 0, 0, 0.2));
            DMesh3 exact = Join(Box(0, 0, 0, 0.5), Box(1.5, 0, 0, 0.2)), fallback = Join(Box(0, 0, 0, 0.5), Box(0, 0, 0, 0.3));
            Assert.False(Choose(input, exact, fallback).Take);
            // both without it: taken
            Assert.True(Choose(input, exact, Box(0, 0, 0, 0.5)).Take);
        }

        [Fact]
        public void WithoutALargeGain_AddedVolume_KeepsTheFallback()
        {
            DMesh3 input = Join(Box(0, 0, 0, 0.5), Box(1.5, 0, 0, 0.2));
            var r = Choose(input, Join(input, Box(0, 2, 0, 0.35)), Box(0, 0, 0, 0.5));
            Assert.True(r.VisibleLostExact == 0 && r.VisibleLostFallback > 0.1);
            Assert.True(r.AgreementExact < r.AgreementFallback);
            Assert.False(r.Take);
            // no less than the fallback, but below 0.95 (the fallback adds more)
            r = Choose(input, Join(input, Box(0, 2, 0, 0.35)), Join(Box(0, 0, 0, 0.5), Box(0, 2, 0, 0.45)));
            Assert.True(r.AgreementExact > r.AgreementFallback && r.AgreementExact < 0.95);
            Assert.False(r.Take);
            // a large gain decides alone
            input = Join(Box(0, 0, 0, 0.5), Box(3, 0, 0, 0.4));
            Assert.True(Choose(input, Join(input, Box(0, 2, 0, 0.45)), Box(0, 0, 0, 0.5)).Take);
        }

        [Fact]
        public void InconsistentTriangles_KeepTheFallback()
        {
            DMesh3 ball = Sphere(1), side = Box(3, 0, 0, 1);
            int n = 0;
            foreach (double share in new double[] { 0, 0.01, 0.05, 0.3 }) {
                var rnd = new Random(1);
                var soup = new DMesh3();
                DMesh3 all = Join(ball, side);
                foreach (int t in all.TriangleIndices()) {
                    Index3i tri = all.GetTriangle(t);
                    bool flip = rnd.NextDouble() < share;
                    soup.AppendTriangle(soup.AppendVertex(all.GetVertex(tri.a)), soup.AppendVertex(all.GetVertex(flip ? tri.c : tri.b)), soup.AppendVertex(all.GetVertex(flip ? tri.b : tri.c)));
                }
                var r = Choose(soup, all, ball);
                o.WriteLine($"{share} {r.InconsistentEdges} {r.Take}");
                Assert.Equal(r.InconsistentEdges <= 0.05, r.Take);
                n += r.Take ? 1 : 0;
                if (share == 0)
                    Assert.Equal(0.0, r.InconsistentEdges);
            }
            Assert.InRange(n, 1, 3);
            // two triangles over a shared edge, one of them reversed: that edge is the only one with two triangles
            var two = new DMesh3();
            two.AppendTriangle(two.AppendVertex(new Vector3d(0, 0, 0)), two.AppendVertex(new Vector3d(1, 0, 0)), two.AppendVertex(new Vector3d(0, 1, 0)));
            two.AppendTriangle(two.AppendVertex(new Vector3d(1, 0, 0)), two.AppendVertex(new Vector3d(1, 1, 0)), two.AppendVertex(new Vector3d(0, 1, 0)));
            Assert.Equal(0.0, MeshRobustRepairRefusedResult.InconsistentEdgeShare(two));
            two.ReverseTriOrientation(1);
            Assert.Equal(1.0, MeshRobustRepairRefusedResult.InconsistentEdgeShare(two));
        }

        [Fact]
        public void AStoredHollow_ThatTheFallbackKept_IsNotFilled()
        {
            DMesh3 housing = Box(0, 0, 0, 0.5), hollow = Box(0, 0, 0, 0.3, inward: true), side = Box(3, 0, 0, 0.6);
            DMesh3 input = Join(housing, hollow, side);
            Assert.True(Choose(input, input, Join(housing, hollow)).Take);
            var r = Choose(input, Join(housing, side), Join(housing, hollow));
            Assert.True(r.FillsHollow);
            Assert.False(r.Take);
            // the fallback filled it too: nothing is lost by taking the exact result
            Assert.True(Choose(input, Join(housing, side), housing).Take);
            // stored inside out as a whole
            DMesh3 turned = new DMesh3(input);
            turned.ReverseOrientation();
            Assert.False(Choose(turned, Join(housing, side), Join(housing, hollow)).Take);
            // wound like its housing: a body, not a hollow. Only a hollow of the fallback's own surface counts then
            DMesh3 body = Join(housing, Box(0, 0, 0, 0.3), side);
            Assert.True(Choose(body, Join(housing, side), housing).Take);
        }

        static DMeshAABBTree3 Tree(DMesh3 m) { return new DMeshAABBTree3(m, true); }

        [Fact]
        public void FillsAStoredHollow_SeesAHollowWhoseWallHasAHole_ButNoOverlappingBody()
        {
            DMesh3 housing = Sphere(1), wall = Sphere(0.6);
            wall.ReverseOrientation();
            wall.RemoveTriangle(wall.TriangleIndices().First());
            DMesh3 given = Join(housing, wall), hollow = Sphere(0.6);
            hollow.ReverseOrientation();
            DMesh3 kept = Join(housing, hollow);
            Assert.True(MeshRobustRepairRefusedResult.FillsAStoredHollow(given, Tree(given), Tree(kept), Tree(housing)));
            Assert.False(MeshRobustRepairRefusedResult.FillsAStoredHollow(given, Tree(given), Tree(kept), Tree(kept)));
            Assert.False(MeshRobustRepairRefusedResult.FillsAStoredHollow(given, Tree(given), Tree(housing), Tree(housing)));
            // the same without the hole, wound like the housing
            DMesh3 body = Join(housing, Sphere(0.6));
            Assert.False(MeshRobustRepairRefusedResult.FillsAStoredHollow(body, Tree(body), Tree(kept), Tree(housing)));
            // an inside-out box that overlaps another by half: the winding numbers cancel there, but it is not inside the other
            DMesh3 overlap = Join(Box(0, 0, 0, 0.5), Box(0.5, 0, 0, 0.5, inward: true)), empty = Box(5, 0, 0, 0.5);
            Assert.False(MeshRobustRepairRefusedResult.FillsAStoredHollow(overlap, Tree(overlap), Tree(empty), Tree(Join(Box(0, 0, 0, 0.5), Box(0.5, 0, 0, 0.5)))));
        }

        [Fact]
        public void FillsAHollow_IsAboutTheHollowsOfTheFallback()
        {
            DMesh3 housing = Box(0, 0, 0, 0.5), kept = Join(housing, Box(0, 0, 0, 0.3, inward: true));
            Assert.True(MeshRobustRepairRefusedResult.FillsAHollow(kept, Tree(kept), Tree(housing)));
            Assert.False(MeshRobustRepairRefusedResult.FillsAHollow(kept, Tree(kept), Tree(kept)));
            Assert.False(MeshRobustRepairRefusedResult.FillsAHollow(housing, Tree(housing), Tree(housing)));
            // of two hollows, one is filled
            DMesh3 two = Join(Box(0, 0, 0, 1), Box(-0.5, 0, 0, 0.3, inward: true), Box(0.5, 0, 0, 0.3, inward: true));
            DMesh3 one = Join(Box(0, 0, 0, 1), Box(-0.5, 0, 0, 0.3, inward: true));
            Assert.True(MeshRobustRepairRefusedResult.FillsAHollow(two, Tree(two), Tree(one)));
        }

        [Fact]
        public void Choice_ParallelEqualsSerial_AndACancelTakesNothing()
        {
            DMesh3 input = SphereSoup(0.2, 3), fallback = Box(0, 0, 0, 0.5), exact = Sphere(1);
            var a = MeshRobustRepairRefusedResult.Choose(input, exact, fallback, null, true);
            var b = MeshRobustRepairRefusedResult.Choose(input, exact, fallback, null, false);
            Assert.True(a.Take);
            Assert.Equal(a, b);
            Assert.False(MeshRobustRepairRefusedResult.Choose(input, exact, fallback, () => true).Take);
        }
    }
}
