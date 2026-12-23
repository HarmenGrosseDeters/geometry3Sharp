// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// (#2363) A box with a pyramid on its top face whose base corner A touches a box edge. Each half of the edge has a face of the pyramid at A as clip plane of its miter wedge, and the two
    /// halves share their end cap at A, so each took over the plane of the other (#2579). There the plane rises along the edge: it cut the miter lower and lower and at last the edge itself.
    /// Failed, "result vertex distance (0*d) is below offset distance bound (0.9*d)"; the real models 560534 and 1120764 refused in the same way. Public API only (runs against the base library too).
    /// </summary>
    public class MeshMiteredOffsetRisingClipPlaneTests
    {
        const MeshMiteredOffset.OffsetModes Outward = MeshMiteredOffset.OffsetModes.Outward;

        // the box is x -4..0, y -3..3, z -3..0; the pyramid of height h has the base A (0, 0), (-1, w), (-2, 0), (-1, -w); turned by a random rotation (seed 0: not turned)
        static DMesh3 BoxWithBoss(double h, double w, int seed)
        {
            var p = new Dictionary<string, Vector3d> {
                ["A"] = new Vector3d(0, 0, 0), ["T1"] = new Vector3d(0, -3, 0), ["T2"] = new Vector3d(0, 3, 0), ["T3"] = new Vector3d(-4, 3, 0), ["T4"] = new Vector3d(-4, -3, 0),
                ["b1"] = new Vector3d(0, -3, -3), ["b2"] = new Vector3d(0, 3, -3), ["b3"] = new Vector3d(-4, 3, -3), ["b4"] = new Vector3d(-4, -3, -3),
                ["B"] = new Vector3d(-1, w, 0), ["C"] = new Vector3d(-1, -w, 0), ["E"] = new Vector3d(-2, 0, 0), ["P"] = new Vector3d(-1, 0, h) };
            const string faces = "A T2 B,B T2 T3,B T3 E,E T3 T4,E T4 C,C T4 T1,C T1 A,A B P,B E P,E C P,C A P,A T1 b1,A b1 b2,A b2 T2,T2 b2 b3,T2 b3 T3,T3 b3 b4,T3 b4 T4,T4 b4 b1,T4 b1 T1,b1 b4 b3,b1 b3 b2";
            var rng = new Random(seed);
            Quaterniond q = seed == 0 ? Quaterniond.Identity
                : new Quaterniond(new Vector3d(rng.NextDouble() - .5, rng.NextDouble() - .5, rng.NextDouble() - .5).Normalized, 360.0 * rng.NextDouble());
            var m = new DMesh3();
            var id = new Dictionary<string, int>();
            foreach (var kv in p) id[kv.Key] = m.AppendVertex(q * kv.Value);
            foreach (string f in faces.Split(',')) { string[] t = f.Split(' '); m.AppendTriangle(id[t[0]], id[t[1]], id[t[2]]); }
            return m;
        }

        static MeshMiteredOffset Run(DMesh3 m, MeshMiteredOffset.OffsetModes mode, double d, double miterLimit = 4.0)
        {
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = mode, Distance = d, MiterLimit = miterLimit };
            op.Compute();
            return op;
        }

        // the mesh and, far from it, two boxes that overlap: no longer a clean solid, so DoubleSided is the plain union of both sides (#3278) and shows what the tests below are about, the bounds
        // of the distance check
        static DMesh3 WithOverlappingBoxes(DMesh3 m)
        {
            foreach (double x in new[] { 20.0, 21.0 }) {
                var box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(x, 0.3 * x, 0.1 * x), new Vector3d(1, 1, 1)), NoSharedVertices = false };
                box.Generate();
                MeshEditor.Append(m, box.MakeDMesh());
            }
            return m;
        }

        static void AssertGoodOffset(MeshMiteredOffset op, DMesh3 input, string label)
        {
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, label + ": " + op.Status + " " + op.Error);
            Assert.True(op.Result.IsClosed(), label);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            var tree = new DMeshAABBTree3(input, true);
            foreach (int v in op.Result.VertexIndices()) {
                tree.FindNearestTriangleByClosestPoint(op.Result.GetVertex(v), out double dist);
                Assert.True(dist >= 0.998 * op.Distance, label + ": vertex at " + dist / op.Distance + " d");
            }
            MiteredOffsetOracle.ContainmentReport rep = MiteredOffsetOracle.CheckSampledContainment(input, op.Result, op.Mode, op.Distance, op.MiterLimit);
            Assert.True(rep.Passed, label + ": " + rep.FailureSummary);
        }

        public static IEnumerable<object[]> Cases()
        {
            foreach (double h in new[] { 0.5, 1.0 })
                foreach (double w in new[] { 0.6, 1.0, 1.5 })
                    foreach (int seed in new[] { 0, 1, 2, 3 })
                        yield return new object[] { h, w, seed };
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void Outward_BossThatTouchesABoxEdge(double h, double w, int seed)
        {
            DMesh3 m = BoxWithBoss(h, w, seed);
            Assert.True(m.IsClosed() && Invariance.Volume(m) > 72);
            foreach (double d in new[] { 0.03, 0.2 })
                AssertGoodOffset(Run(m, Outward, d), m, $"h {h} w {w} seed {seed} d {d}");
        }

        // the same shape as a cavity: its edges are the ones the Inward offset builds wedges on
        [Theory]
        [MemberData(nameof(Cases))]
        public void Inward_CavityWithBoss(double h, double w, int seed)
        {
            DMesh3 m = BoxWithBoss(h, w, seed);
            m.ReverseOrientation();
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(10, 10, 10)) }.Generate().MakeDMesh();
            if (Invariance.Volume(box) < 0) box.ReverseOrientation();
            MeshEditor.Append(m, box);
            AssertGoodOffset(Run(m, MeshMiteredOffset.OffsetModes.Inward, 0.05), m, $"cavity h {h} w {w} seed {seed}");
        }

        // the cut of the miter is local: at the ends of the box edge the corners (d, +-(3 + d), d) are there, sqrt(3) d from the box
        [Theory]
        [InlineData(0.03)]
        [InlineData(0.1)]
        public void Outward_TheMiterIsWholeAtTheEndsOfTheEdge(double d)
        {
            MeshMiteredOffset op = Run(BoxWithBoss(1.0, 1.0, 0), Outward, d);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            foreach (int s in new[] { -1, 1 }) {
                var corner = new Vector3d(d, s * (3 + d), d);
                Assert.True(op.Result.VertexIndices().Min(v => op.Result.GetVertex(v).Distance(corner)) < 1e-4 * d);
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Outward_SameInEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            foreach (int seed in new[] { 0, 1 }) {
                const double d = 0.05;
                DMesh3 m = BoxWithBoss(1.0, 1.0, seed), t = Invariance.Transformed(m, s);
                MeshMiteredOffset a = Run(m, Outward, d), b = Run(t, Outward, d * s.Scale);
                AssertGoodOffset(b, t, name);
                DMesh3 back = Invariance.MappedBack(b.Result, s);
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(a.Result, back) ?? "");
                Assert.Equal(Invariance.Volume(a.Result), Invariance.Volume(back), 1e-5 * Invariance.Volume(a.Result));
            }
        }

        [Fact]
        public void Reuse_SameResultTwice()
        {
            var op = new MeshMiteredOffset { Mesh = BoxWithBoss(1.0, 1.0, 1), Mode = Outward, Distance = 0.05 };
            Assert.True(op.Compute(), op.Error);
            DMesh3 first = op.Result;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result) ?? "");
        }

        // Two miters of a boss can meet a little outside the distance envelope at a very low miter limit. The library's check allows 5 % more than sqrt(3) MiterLimit d; a result that only the
        // taper makes possible has to keep 2 % (as the oracle), else the input stays refused as before. A result without a taper keeps the 5 %.
        [Theory]
        [InlineData(0.05)]
        [InlineData(0.2)]
        public void DoubleSided_ATaperedResultBeyondTheNarrowerBoundStaysRefused(double d)
        {
            MeshMiteredOffset op = Run(WithOverlappingBoxes(BoxWithBoss(0.25, 1.0, 0)), MeshMiteredOffset.OffsetModes.DoubleSided, d, 1.1);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, op.Status);
            Assert.Contains("(1.983*d) exceeds mitered offset bound (1.943*d)", op.Error);   // (1.1 sqrt(3) = 1.905; with 5 % the bound would be 2.001 d)
            AssertGoodOffset(Run(BoxWithBoss(0.25, 1.0, 0), MeshMiteredOffset.OffsetModes.DoubleSided, d), BoxWithBoss(0.25, 1.0, 0), "default miter limit");
            // (closed, the shell is Outward minus Inward, where the solid absorbs what stands out here (#3278))
            AssertGoodOffset(Run(BoxWithBoss(0.25, 1.0, 0), MeshMiteredOffset.OffsetModes.DoubleSided, d, 1.1), BoxWithBoss(0.25, 1.0, 0), "closed");
        }

        [Fact]
        public void DoubleSided_AResultWithoutATaperKeepsTheWiderBound()
        {
            // a box with a boss whose clip planes do not rise along an edge: a success with a vertex at 2.144 d (1.2 sqrt(3) = 2.078, 2 % more 2.120, 5 % more 2.182)
            var m = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(0, 0, 0), new Vector3d(-1.2594, -2.9466, 0.5089), new Vector3d(1.0695, 2.5023, -0.4321), new Vector3d(-2.5457, 4.1358, 0.0795),
                new Vector3d(-4.8747, -1.3131, 1.0205), new Vector3d(-1.8, -3.2229, -2.4291), new Vector3d(0.5289, 2.226, -3.3701), new Vector3d(-3.0863, 3.8595, -2.8584), new Vector3d(-5.4153, -1.5894, -1.9175),
                new Vector3d(-0.6475, 0.8414, 0.04), new Vector3d(-1.2708, -0.8447, 0.3133), new Vector3d(-1.8076, 0.8168, 0.2558), new Vector3d(-0.7755, 0.4379, 0.5475) })
                m.AppendVertex(v);
            DMesh3 same = BoxWithBoss(1.0, 1.0, 0);
            foreach (Index3i t in same.Triangles()) m.AppendTriangle(t);
            m = WithOverlappingBoxes(m);
            MeshMiteredOffset op = Run(m, MeshMiteredOffset.OffsetModes.DoubleSided, 0.1111, 1.2);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            var tree = new DMeshAABBTree3(m, true);
            double max = op.Result.VertexIndices().Max(v => { tree.FindNearestTriangleByClosestPoint(op.Result.GetVertex(v), out double dist); return dist; });
            Assert.InRange(max / 0.1111, 2.13, 2.16);
        }
    }
}
