using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3278: MeshMiteredOffset.DoubleSided put the polyhedra of both sides into one union. A corner tip that runs through the surface to the other side, where Outward absorbs it into the solid, then
    // stood out of the shell (up to MiterLimit d), and the result was a Success. For a closed solid the shell is now exactly the outward offset minus the inward one; at an open sheet, which has no
    // solid to absorb it, such a tip ends at the natural miter of its corner.
    public class MeshMiteredOffsetTwoSidedShellTests
    {
        const MeshMiteredOffset.OffsetModes Outward = MeshMiteredOffset.OffsetModes.Outward, Inward = MeshMiteredOffset.OffsetModes.Inward, DoubleSided = MeshMiteredOffset.OffsetModes.DoubleSided;

        // a fan of triangles around vertex 0 and, if closed, a second one around the last vertex below it. Vertex 0 lies on or a little off a straight ridge between two nearly opposite edges
        static DMesh3 Star(double[] xyz, bool closed)
        {
            var m = new DMesh3();
            int nv = xyz.Length / 3 - (closed ? 0 : 1), n = xyz.Length / 3 - 2;
            for (int i = 0; i < nv; ++i) m.AppendVertex(new Vector3d(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]));
            for (int k = 0; k < n; ++k) {
                m.AppendTriangle(0, 1 + k, 1 + (k + 1) % n);
                if (closed) m.AppendTriangle(n + 1, 1 + (k + 1) % n, 1 + k);
            }
            return m;
        }

        // before: largest distance 10.00 d (4.36 d in Outward and Inward), 2.04 d^3 too much
        static readonly double[] TipA = { 0, 0, 0, 1.3502, 0, 0, 0.5515, 0.5766, -0.0233, 0.2079, 0.5701, -0.0217, -0.6021, 1.1462, 0.177, -1.5852, 1.2534, 0.3752, -2.8271, -0.0002, 0, -0.1198, 0.2507, -2.3653 };
        // 4.47 d (4.32 d), 7.18 d^3 too much
        static readonly double[] TipB = { 0, 0, 0, 0.94058, 0, -0.00016, 1.62188, 1.67141, -0.44159, 0.92232, 2.25859, -0.59592, -0.66231, 1.69044, -0.44777, -0.61228, 0.34267, -0.09038, -1.79809, -0.00042, -0.00039, 0.12416, -2.06549, -2.30582 };
        // the largest distance is right, 1.05 d^3 too much
        static readonly double[] Saddle = { 0, 0, 0, 1.553, 0.148, 0.059, 0.671, 0.928, -0.017, -0.043, 1.334, -0.052, -0.561, 0.332, 0.014, -1.087, -0.537, 0.026, -0.519, -1.323, -0.043, 0.265, -0.608, -0.016, -0.02, 0.054, -2.167 };
        // 1.96 d (1.89 d), 0.30 d^3 too much; the bevel caps of MiterLimit 1.5 must stay whole
        static readonly double[] Ridge = { 0, 0, 0, 0.769, 0, 0.003, 1.208, 1.58, -0.027, -1.006, 1.742, -0.025, -1.315, 0, -0.008, -0.41, -0.679, -1.317, 0.438, -1.601, -3.104, 0.001, -0.01, -2.228 };

        // a corner that is cut back at the box (#2363): the planes that bound such a corner at an open sheet would take 0.013 d^3 away here
        static readonly double[] CutBack = { 0, 0, 0, 0.7092, 0, 0.0033, 2.0309, 1.1289, -0.6512, 0.9923, 1.1856, -0.6842, 0.1284, 1.0764, -0.6254, -0.3168, 1.2765, -0.7443, -0.9524, 1.4618, -0.8443,
            -0.9234, 0.561, -0.3253, -1.7781, -0.0166, 0.0032, -0.1466, 0.0827, -2.396 };

        static (double[] xyz, double d, double miterLimit) Case(string name) => name switch {
            "tipA" => (TipA, 0.051, 10), "tipB" => (TipB, 0.045, 4), "saddle" => (Saddle, 0.012, 4), "ridge" => (Ridge, 0.018, 1.5), "cutBack" => (CutBack, 0.012, 4), _ => throw new ArgumentException(name) };

        static MeshMiteredOffset Run(DMesh3 m, MeshMiteredOffset.OffsetModes mode, double d, double miterLimit)
        {
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = mode, Distance = d, MiterLimit = miterLimit };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, mode + ": " + op.Status + " " + op.Error);
            Assert.True(op.Result.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            return op;
        }

        static double MaxDistance(MeshMiteredOffset op, DMesh3 input)
        {
            var tree = new DMeshAABBTree3(input, true);
            return op.Result.VertexIndices().Max(v => { tree.FindNearestTriangleByClosestPoint(op.Result.GetVertex(v), out double dist); return dist; }) / op.Distance;
        }

        static void AssertShellIsOutwardMinusInward(DMesh3 m, double d, double miterLimit)
        {
            MeshMiteredOffset shell = Run(m, DoubleSided, d, miterLimit), outward = Run(m, Outward, d, miterLimit), inward = Run(m, Inward, d, miterLimit);
            double d3 = d * d * d, excess = Invariance.Volume(shell.Result) - (Invariance.Volume(outward.Result) - Invariance.Volume(inward.Result));
            Assert.InRange(excess / d3, -0.005, 0.005);
            Assert.InRange(MaxDistance(shell, m), 1.0, Math.Max(MaxDistance(outward, m), MaxDistance(inward, m)) + 1e-3);
            MiteredOffsetOracle.ContainmentReport rep = MiteredOffsetOracle.CheckSampledContainment(m, shell.Result, DoubleSided, d, miterLimit);
            Assert.True(rep.Passed, rep.FailureSummary);
        }

        [Theory]
        [InlineData("tipA")]
        [InlineData("tipB")]
        [InlineData("saddle")]
        [InlineData("ridge")]
        [InlineData("cutBack")]
        public void ClosedSolid_TheShellIsOutwardMinusInward(string name)
        {
            var (xyz, d, miterLimit) = Case(name);
            AssertShellIsOutwardMinusInward(Star(xyz, closed: true), d, miterLimit);
        }

        [Fact]
        public void ClosedSolid_WithACavity()
        {
            DMesh3 m = Star(TipB, closed: true);
            m.ReverseOrientation();
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(5, 5, 5)) }.Generate().MakeDMesh();
            if (Invariance.Volume(box) < 0) box.ReverseOrientation();
            MeshEditor.Append(m, box);
            AssertShellIsOutwardMinusInward(m, 0.045, 4);
        }

        // the thickening has no preferred side: an inside-out solid gives the same shell
        [Fact]
        public void InsideOutSolid_GivesTheSameShell()
        {
            DMesh3 m = Star(TipA, closed: true), turned = new DMesh3(m);
            turned.ReverseOrientation();
            Assert.True(Invariance.Volume(m) > 0);
            MeshMiteredOffset a = Run(m, DoubleSided, 0.051, 10), b = Run(turned, DoubleSided, 0.051, 10);
            Assert.InRange((Invariance.Volume(a.Result) - Invariance.Volume(b.Result)) / Math.Pow(0.051, 3), -0.001, 0.001);
            Assert.Equal(MaxDistance(a, m), MaxDistance(b, m), 1e-6);
        }

        // a triangle folded back exactly by 180 degrees on its neighbour (slivers of this kind sit in real files, eg 92417), here a fin of no thickness that stands out over an edge of the box, or,
        // for the same box as a cavity, a slit that runs into the solid. Each side needs its own wedge at the fold edges: with one for both the slit was open down to the surface
        [Theory]
        [InlineData(false, 0.05)]
        [InlineData(false, 0.3)]
        [InlineData(true, 0.05)]
        [InlineData(true, 0.3)]
        public void ClosedSolid_WithATriangleFoldedBack(bool cavity, double d)
        {
            // the box [0,4]^3; the vertex (2,3,4) of the grid on its top is pulled in the plane of the top across the edge y = 4
            var gen = new GridBox3Generator { Box = new Box3d(new Vector3d(2, 2, 2), new Vector3d(2, 2, 2)), EdgeVertices = 5, NoSharedVertices = false };
            DMesh3 m = gen.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            int v = m.VertexIndices().Single(i => m.GetVertex(i).Distance(new Vector3d(2, 3, 4)) < 1e-9);
            m.SetVertex(v, new Vector3d(1.625, 4 + 0.002 * d, 4));   // (a fin that stands out farther is a thin blade (#2062), refused in every mode)
            Assert.Contains(m.TriangleIndices(), t => m.GetTriNormal(t).z < -0.5 && m.GetTriCentroid(t).z > 3.9);
            if (cavity) {
                m.ReverseOrientation();
                DMesh3 box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(2, 2, 2), new Vector3d(5, 5, 5)) }.Generate().MakeDMesh();
                if (Invariance.Volume(box) < 0) box.ReverseOrientation();
                MeshEditor.Append(m, box);
            }
            AssertShellIsOutwardMinusInward(m, d, 4);
        }

        // overlapping solids have no single inside: both surfaces are thickened, also where one runs through the other solid
        [Fact]
        public void OverlappingSolids_KeepTheirInnerWalls()
        {
            DMesh3 Box(Vector3d c)
            {
                DMesh3 b = new TrivialBox3Generator { Box = new Box3d(c, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
                if (Invariance.Volume(b) < 0) b.ReverseOrientation();
                return b;
            }
            DMesh3 m = Box(Vector3d.Zero);
            MeshEditor.Append(m, Box(new Vector3d(1.1, 0.3, 0.2)));
            var tree = new DMeshAABBTree3(Run(m, DoubleSided, 0.1, 4).Result, true);
            foreach (double off in new[] { -0.09, -0.01, 0.01, 0.09 })
                Assert.Equal(1.0, tree.WindingNumber(new Vector3d(1 + off, 0.31, 0.17)), 1e-6);   // the wall x = 1 of the first box, inside the second
            Assert.Equal(0.0, tree.WindingNumber(new Vector3d(1.3, 0.31, 0.17)), 1e-6);
        }

        [Fact]
        public void OpenSheet_TheTipEndsAtTheNaturalMiter()
        {
            // 3 triangles in a narrow strip, almost flat: before 4.004 d
            var strip = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(2.134867, 0.022589, -0.000209), new Vector3d(1.898664, 0.019955, -0.000178), new Vector3d(2.134416, 0.044714, 0.000047),
                new Vector3d(1.89842, 0.039893, 0.000043), new Vector3d(2.134096, 0.066918, -0.000073) })
                strip.AppendVertex(v);
            strip.AppendTriangle(1, 0, 2); strip.AppendTriangle(1, 2, 3); strip.AppendTriangle(3, 2, 4);
            Assert.InRange(MaxDistance(Run(strip, DoubleSided, 1, 4), strip), 1.0, 1.01);

            // the fan of tipA without the solid below it: before 10.00 d
            DMesh3 fan = Star(TipA, closed: false);
            MeshMiteredOffset op = Run(fan, DoubleSided, 0.051, 10);
            Assert.InRange(MaxDistance(op, fan), 1.0, 1.1);
            MiteredOffsetOracle.ContainmentReport rep = MiteredOffsetOracle.CheckSampledContainment(fan, op.Result, DoubleSided, 0.051, 10);
            Assert.True(rep.Passed, rep.FailureSummary);
        }

        // a flat half fan with a wall below it, and in the fan a sliver triangle whose normal lies in the plane of the fan. The sliver makes the natural miter of the corner longer than MiterLimit, so
        // it cuts nothing; the tip leaves the sheet on its other side. Before 6.0 d; the sheet without the sliver gives 1.41 d
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void OpenSheet_TheTipBelowAFanWithASliverIsCut(bool turned)
        {
            const double d = 0.1;
            DMesh3 m = Star(new[] { 0, 0, 0, 2.0601, 0, 0, 1.5844, 0.7687, 0, 1.5844, 0.7687, -0.000028, 0.7105, 0.9017, 0, 0.3802, 1.7356, 0, -0.3944, 1.6395, 0, -1.5695, 1.9102, 0,
                -2.149, 0.9889, 0, -1.1909, -0.0244, 0, -1.1951, -0.0529, -1.27904, 1.0415, -0.0529, -1.27904, 0, 0, 0 }, closed: false);
            if (turned) m.ReverseOrientation();
            MeshMiteredOffset op = Run(m, DoubleSided, d, 4);
            Assert.InRange(MaxDistance(op, m), 1.0, 1.42);
            MiteredOffsetOracle.ContainmentReport rep = MiteredOffsetOracle.CheckSampledContainment(m, op.Result, DoubleSided, d, 4);
            Assert.True(rep.Passed, rep.FailureSummary);
        }

        // The cuts must not take volume that belongs to the shell. 1: the caps of a small MiterLimit reach beyond the natural miter, a cut there would take 1.8 d^3, all of it part of Outward minus Inward
        // of the solid with this corner. 2: a tip above the surface that is longer than the ridge miter but on the right side of every face (0.4 d^3, part of that shell too). 3: a valley of the corner has a longer miter
        // than its ridges and must not let the tip below the sheet grow (2.38 d)
        [Theory]
        [InlineData(1, 0.139, 1.5, 849.38, 1.535)]
        [InlineData(2, 0.066, 4, 1771.26, 1.311)]
        [InlineData(3, 0.18, 1.5, 180.35, 1.232)]
        public void OpenSheet_TheCutsKeepWhatBelongsToTheShell(int which, double d, double miterLimit, double volume, double maxDistance)
        {
            double[] xyz = which switch {
                1 => new[] { 0, 0, 0, 2.97523, 0, -0.00025, 1.39472, 1.64714, -1.21537, -0.39545, 1.6289, -1.20141, -2.63352, -1E-05, 4E-05, 0, 0, 0 },
                2 => new[] { 0, 0, 0, 1.69378, 0, -0.00074, 0.84216, 0.47659, -0.11584, 0.39883, 0.64237, -0.15509, 0.70813, 1.89805, -0.46152, -0.48282, 1.68517, -0.40751, -0.976, 1.05548, -0.25479, -1.70324, 0.65523, -0.15938, -2.16095, -0.00102, -0.00145, 0, 0, 0 },
                _ => new[] { 0, 0, 0, 2.08014, 0, 0.00186, 1.37447, 1.25101, 0.12137, 0.23317, 0.73596, -0.1495, -0.56342, 1.43595, -0.09884, -0.66995, 0.39637, -0.19579, -0.81043, 0.00018, 0.00097, 0, 0, 0 } };
            DMesh3 m = Star(xyz, closed: false);
            MeshMiteredOffset op = Run(m, DoubleSided, d, miterLimit);
            Assert.Equal(volume, Invariance.Volume(op.Result) / (d * d * d), 0.05);
            Assert.Equal(maxDistance, MaxDistance(op, m), 0.005);
        }

        // three faces of a cube around a corner: the shell is known exactly, 11^3 - 9^3 = 602 d^3, and its outer corner is the natural miter sqrt(3) d
        [Fact]
        public void OpenSheet_CubeCornerIsExact()
        {
            const double d = 0.1;
            DMesh3 m = Star(new double[] { 0, 0, 0, -1, 0, 0, -1, -1, 0, 0, -1, 0, 0, -1, -1, 0, 0, -1, -1, 0, -1, 0, 0, 0 }, closed: false);
            MeshMiteredOffset op = Run(m, DoubleSided, d, 4);
            Assert.Equal(602, Invariance.Volume(op.Result) / (d * d * d), 1e-3);
            Assert.Equal(Math.Sqrt(3), MaxDistance(op, m), 1e-6);
        }

        // sheets whose tip cut leaves a degenerate triangle in the rounding: master gave a Success with spikes of 2.91 d and 2.01 d, one cut distance alone gives a refusal. The run with the cut a
        // little farther out succeeds; where no tip is cut, or the first run succeeds, there is no such run
        [Fact]
        public void OpenSheet_ARefusedRoundingRunsAgainWithTheCutFartherOut()
        {
            var a = Star(new[] { 0, 0, 0, 2.6630470092236282, 0, 9.206065286272998E-07, 0.8802603902436762, 0.550823783595041, -0.9291930682722198, 0.8147734454944465, 1.123672433893397, -1.8955403373638626,
                -0.006546637623461525, 1.2147921551254919, -2.0492517587678996, -0.8112905626109459, 1.87865307702359, -3.1691273100490855, -0.5004147209630867, 0.33895094930611386, -0.5717832054877664,
                -1.6736696976196477, 0.00019693859322814913, 2.6037236133746488E-06, 0, 0, 0 }, closed: false);
            // narrow strips along the rim
            foreach ((int from, int to, Vector3d v) in new[] { (2, 1, new Vector3d(1.5989313807702954, 0.4495376225509795, -0.7514063221218565)), (3, 2, new Vector3d(0.8919970523995591, 0.8288843872319557, -1.3982578061803912)),
                (5, 4, new Vector3d(-0.225125114379985, 1.4084162412507704, -2.375878762185657)), (6, 5, new Vector3d(-0.7396701984003486, 1.4564114256078209, -2.456842296179747)),
                (7, 6, new Vector3d(-0.9720845141492945, 0.3167726620956879, -0.5374607091642466)), (1, 7, new Vector3d(-0.6045190590938482, 0.07048582501912551, -0.0013142553054408324)) })
                a.AppendTriangle(from, to, a.AppendVertex(v));
            MeshMiteredOffset op = Run(a, DoubleSided, 0.07921207926446672, 4);
            // (the creases to the steep triangle have a miter of 1.99 d, the corner where one ends at the rim 2.09 d)
            Assert.InRange(MaxDistance(op, a), 1.99, 2.1);
            Assert.InRange(op.SheetTipRuns, 1, 2);
            DMesh3 first = op.Result;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result) ?? "");
            Assert.InRange(op.SheetTipRuns, 1, 2);

            Assert.Equal(0, Run(Star(TipA, closed: false), DoubleSided, 0.051, 10).SheetTipRuns);
        }

        // the solid and its copy turned by 180 degrees about its edge (a, b): the two touch along that edge
        static DMesh3 TouchingPair(DMesh3 m, int a, int b)
        {
            Vector3d o = m.GetVertex(a), u = (m.GetVertex(b) - o).Normalized;
            var pair = new DMesh3(m);
            var id = new int[m.MaxVertexID];
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v) - o;
                id[v] = pair.AppendVertex(v == a || v == b ? m.GetVertex(v) : o + 2 * u.Dot(p) * u - p);
            }
            foreach (Index3i t in m.Triangles()) pair.AppendTriangle(id[t.a], id[t.b], id[t.c]);
            return pair;
        }

        [Fact]
        public void SolidsTouchingAlongAnEdge_TheShellIsOutwardMinusInward()
        {
            // before: largest distance 5.9 d, 1.34 d^3 too much
            DMesh3 m = Star(new[] { 0, 0, 0, 2.2776, 0, 0, 1.5776, 1.1848, 0.3943, 0.1712, 0.6696, -0.0439, -0.3274, 0.9979, 0.0639, -0.9565, 0.9436, -0.1171, -1.1676, -0.0008, 0, 0.0668, -0.0682, -2.3143 }, closed: true);
            AssertShellIsOutwardMinusInward(TouchingPair(m, 2, 1), 0.044, 10);
        }

        // Inward has a gap at the touching edge here (0.63 d) and refuses, and so does the exact shell: the plain union of both sides, which was all of DoubleSided before #3278, closes it
        [Fact]
        public void SolidsTouchingAlongAnEdge_WithAGapOfInward_StillSucceed()
        {
            DMesh3 m = TouchingPair(Star(new[] { 0, 0, 0, 2.6300041184900347, 0, -8.156651557363003E-11, 1.0425906794087276, 0.6544623207873913, -0.8097025311848787, 0.22423408623359148, 2.3888652134388435,
                -2.9555104227224627, -1.7867612529841432, 1.5148691021838943, -1.8742000986377727, -2.7349773118453427, -0.13801835257237693, 7.380673159429187E-10, 0.06749040508525929, -0.39759649772189815,
                -2.508076457077673 }, closed: true), 0, 2);
            const double d = 0.021730437222287232;
            Assert.False(new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = Inward, Distance = d }.Compute());
            MeshMiteredOffset op = Run(m, DoubleSided, d, 4);
            Assert.Equal(1, op.PlainUnionRuns);
            Assert.InRange(MaxDistance(op, m), 1.0, 4.1);
            Assert.Equal(0, Run(Star(TipA, closed: true), DoubleSided, 0.051, 10).PlainUnionRuns);
        }

        // a small open sheet at x = 900: with it the input is no closed solid, and d = 1 is about 1/1000 of its diagonal
        static DMesh3 WithFarSheet(DMesh3 m, double scale = 1)
        {
            var both = new DMesh3(m);
            var sheet = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(900, 0, 0), new Vector3d(904, 0, 0.3), new Vector3d(904, 5, 0), new Vector3d(900, 5, 0.2) }) sheet.AppendVertex(v * scale);
            sheet.AppendTriangle(0, 1, 2); sheet.AppendTriangle(0, 2, 3);
            MeshEditor.Append(both, sheet);
            return both;
        }

        static DMesh3 Triangles(double[] xyz, int[] triangles)
        {
            var m = new DMesh3();
            for (int i = 0; i < xyz.Length; i += 3) m.AppendVertex(new Vector3d(xyz[i], xyz[i + 1], xyz[i + 2]));
            for (int i = 0; i < triangles.Length; i += 3) m.AppendTriangle(triangles[i], triangles[i + 1], triangles[i + 2]);
            return m;
        }

        // the solid is closed whatever else the file holds: beside a far open sheet each part gives the shell it gives alone. (With one rule for the whole input the solid lost its exact shell: 2.04 d^3
        // too much for tipA, or its tips were cut like those of a sheet)
        [Theory]
        [InlineData("tipA", false)]
        [InlineData("tipA", true)]
        [InlineData("tipB", false)]
        [InlineData("saddle", false)]
        [InlineData("saddle", true)]
        [InlineData("ridge", false)]
        public void ClosedSolidBesideAnOpenSheet_EachGivesItsOwnShell(string name, bool insideOut)
        {
            var (xyz, d, miterLimit) = Case(name);
            DMesh3 solid = Star(xyz, closed: true), sheet = WithFarSheet(new DMesh3(), 0.01);
            if (insideOut) solid.ReverseOrientation();
            MeshMiteredOffset both = Run(WithFarSheet(solid, 0.01), DoubleSided, d, miterLimit), a = Run(solid, DoubleSided, d, miterLimit), b = Run(sheet, DoubleSided, d, miterLimit);
            double d3 = d * d * d;
            Assert.InRange((Invariance.Volume(both.Result) - Invariance.Volume(a.Result) - Invariance.Volume(b.Result)) / d3, -0.005, 0.005);
            Assert.Equal(Math.Max(MaxDistance(a, solid), MaxDistance(b, sheet)), MaxDistance(both, WithFarSheet(solid, 0.01)), 1e-3);
        }

        // a sheet at z = height over the top (z = 1) of a box, through the box's shell, or inside the box: the shell is the union of both slabs, also in the inner half of the box's shell
        [Theory]
        [InlineData(1.05)]
        [InlineData(0.95)]
        [InlineData(0.85)]
        [InlineData(0.3)]
        [InlineData(1.6)]
        public void SheetNearASolid_BothAreThickened(double height)
        {
            const double d = 0.1;
            foreach (bool insideOut in new[] { false, true }) {
                // (a small box of 0.4 far from the sheet comes first)
                DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new Vector3d(-5, 0, 0), new Vector3d(0.2, 0.2, 0.2)) }.Generate().MakeDMesh();
                MeshEditor.Append(m, new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh());
                if (Invariance.Volume(m) < 0 != insideOut) m.ReverseOrientation();
                var sheet = Triangles(new[] { -0.5, -0.5, height, 0.5, -0.5, height, 0.5, 0.5, height, -0.5, 0.5, height }, new[] { 0, 1, 2, 0, 2, 3 });
                MeshEditor.Append(m, sheet);
                MeshMiteredOffset op = Run(m, DoubleSided, d, 4);
                var tree = new DMeshAABBTree3(op.Result, true);
                for (double z = -1.2875; z < 1.9; z += 0.025) {
                    bool wall = Math.Abs(Math.Abs(z) - 1) < d, slab = Math.Abs(z - height) < d;
                    Assert.Equal(wall || slab ? 1.0 : 0.0, tree.WindingNumber(new Vector3d(0.03, 0.11, z)), 1e-6);
                    Assert.Equal(wall ? 1.0 : 0.0, tree.WindingNumber(new Vector3d(0.73, 0.11, z)), 1e-6);
                }
                // 2.2^3 - 1.8^3, 0.6^3 - 0.2^3 and the part of the sheet's slab outside the walls (the rim of a sheet is flush)
                double outside = Math.Max(0, 2 * d - Math.Max(0, Math.Min(height + d, 1 + d) - Math.Max(height - d, 1 - d)));
                Assert.Equal(2.2 * 2.2 * 2.2 - 1.8 * 1.8 * 1.8 + 0.6 * 0.6 * 0.6 - 0.2 * 0.2 * 0.2 + outside, Invariance.Volume(op.Result), 1e-6);
            }
        }

        // d is about 1/1000 of the diagonal: the rounding of the exact shell, or of a sheet with cut tips, leaves a degenerate triangle. A cut 10 % farther out, or in the end the plain union of
        // both sides (all of DoubleSided before #3278), still succeeds
        [Theory]
        [InlineData("solid", 0, 1)]
        [InlineData("fan, cut farther out", 2, 0)]
        [InlineData("fan", 2, 1)]
        public void SmallDistance_ARefusedRoundingRunsAgain(string which, int tipRuns, int unionRuns)
        {
            int[] fan = { 0, 1, 3, 0, 3, 4, 0, 4, 2, 0, 5, 1, 0, 6, 5, 0, 2, 6 };
            (DMesh3 m, double miterLimit) = which switch {
                "solid" => (Triangles(new[] { 1.7932, 0, -0.0003, -2.6205, -0.011, 0.0004, 0, 0, 0, -3.6949, 9.7653, -0.0004 }, new[] { 0, 1, 2, 3, 1, 0, 1, 3, 2, 2, 3, 0 }), 4.0),
                "fan" => (Triangles(new[] { 0, 0, 0, 18.0543, 0, 0, -3.0293, 0, -0.0001, 16.2422, 0.3668, -0.8575, -3.1443, 0.3668, -0.8575, 19.0272, -0.3668, -0.8575, -2.2724, -0.3668, -0.8575 }, fan), 10.0),
                _ => (Triangles(new[] { 0, 0, 0, 12.0397, 0, 0, -1.0044, 0, -0.0001, 12.0649, 1.4894, -3.6658, -1.1751, 1.4894, -3.6658, 10.4952, -1.4894, -3.6658, -0.8024, -1.4894, -3.6658 }, fan), 4.0) };
            // each part alone has a finer rounding and needs no further run
            DMesh3 alone = m, sheet = WithFarSheet(new DMesh3());
            MeshMiteredOffset a = Run(alone, DoubleSided, 1, miterLimit), b = Run(sheet, DoubleSided, 1, miterLimit);
            Assert.Equal(0, a.SheetTipRuns + a.PlainUnionRuns);
            m = WithFarSheet(m);
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = DoubleSided, Distance = 1, MiterLimit = miterLimit };
            // (the rounding repair solves the solid since #3305: without passes it leaves the slivers in all but the last run)
            if (which == "solid")
                op.BooleanCreatedHook = b => { if (op.PlainUnionRuns == 0) b.FirstRepairMaxPassesForTests = 0; };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(tipRuns, op.SheetTipRuns);
            Assert.Equal(unionRuns, op.PlainUnionRuns);
            Assert.Equal(Invariance.Volume(a.Result) + Invariance.Volume(b.Result), Invariance.Volume(op.Result), 1e-2);
            Assert.Equal(Math.Max(MaxDistance(a, alone), MaxDistance(b, sheet)), MaxDistance(op, m), 1e-3);
            DMesh3 first = op.Result;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result) ?? "");
            op.SkipExtraRunsForTests = true;
            Assert.False(op.Compute());
            Assert.Equal(0, op.SheetTipRuns + op.PlainUnionRuns);
        }

        // a sheet that every run refuses reports the first refusal
        [Fact]
        public void SmallDistance_AllRunsRefuse_TheFirstRefusalStands()
        {
            DMesh3 m = WithFarSheet(Triangles(new[] { 0, 0, 0, 4.201, 0, 0, 0.0651, 2.7082, -0.0006, -2.7161, -0.0003, 0, -3.8227, -2.3279, -0.0008, 1.416, -9.7662, -0.0009 },
                new[] { 0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 5, 0, 5, 1 }));
            MeshMiteredOffset Refused(bool skip)
            {
                var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = DoubleSided, Distance = 1, SkipExtraRunsForTests = skip };
                Assert.False(op.Compute());
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, op.Status);
                Assert.Null(op.Result);
                return op;
            }
            MeshMiteredOffset first = Refused(true), all = Refused(false);
            Assert.Equal((0, 0), (first.SheetTipRuns, first.PlainUnionRuns));
            Assert.Equal((2, 1), (all.SheetTipRuns, all.PlainUnionRuns));
            Assert.Equal((first.Error, first.PolyhedraCount, first.Contacts, first.RoundingClean), (all.Error, all.PolyhedraCount, all.Contacts, all.RoundingClean));
        }

        // The inner surface is much smaller than the solid, and with it the area below which the boolean's rounding takes a triangle for degenerate. The shell is judged as a whole: a sliver that the
        // boolean of the inner surface left was refused only in the final check, and the last run gave the plain union, with its tips
        [Theory]
        [InlineData(1.2, new[] { 0, 0, 0, 5.51, 0, 0, 5.64, 6.63, -0, -11.52, 18.5, -0.01, -3.62, 0.02, 0, -2.33, -3.22, -0, 3.37, -8.14, -0, -0.54, 1.57, -3.58 },
            new[] { 1, 0, 2, 2, 7, 1, 2, 0, 3, 3, 7, 2, 3, 0, 4, 4, 7, 3, 4, 0, 5, 5, 7, 4, 5, 0, 6, 6, 7, 5, 6, 0, 1, 1, 7, 6 })]
        [InlineData(4.0, new[] { 0, 0, 0, 1.898, 0, 0, 10.495, 12.016, -0.002, -1.693, 6.684, -0, -15.44, 0, 0, -2.814, -0.937, -0, -0.436, -4.443, -0, 1.753, -1.972, -0, 0.238, -0.728, -2.701 },
            new[] { 0, 1, 2, 8, 2, 1, 0, 2, 3, 8, 3, 2, 0, 3, 4, 8, 4, 3, 0, 4, 5, 8, 5, 4, 0, 5, 6, 8, 6, 5, 0, 6, 7, 8, 7, 6, 0, 7, 1, 8, 1, 7 })]
        public void CoveredCutLines_ASliverOfTheSmallInnerSurface_DoesNotCostTheExactShell(double miterLimit, double[] xyz, int[] triangles)
        {
            DMesh3 m = Triangles(xyz, triangles);
            var all = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = DoubleSided, Distance = 1, MiterLimit = miterLimit, LeaveOutCoveredLines = false };
            var left = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = DoubleSided, Distance = 1, MiterLimit = miterLimit, MinBoxOverlaps = 0, MinCrossings = 0 };
            foreach (MeshMiteredOffset op in new[] { all, left }) {
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Status + " " + op.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
                Assert.Equal(0, op.PlainUnionRuns);
            }
            Assert.True(left.UsedCoveredLines);
            Assert.Equal(Invariance.Volume(all.Result), Invariance.Volume(left.Result), 1e-3);
        }

        // the distance check refuses the shell: where its two surfaces were computed apart, the last run follows, else the refusal has nothing to do with them and stands
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void CoveredCutLines_RefusedByTheDistanceCheck_HasALastRun(bool covers)
        {
            int calls = 0;
            var op = new MeshMiteredOffset { Mesh = Star(TipA, closed: true), Mode = DoubleSided, Distance = 0.051, MiterLimit = 10, LeaveOutCoveredLines = covers, MinBoxOverlaps = 0, MinCrossings = 0 };
            op.VerifyHook = (res, input, dw) => {
                if (calls++ == 0)
                    res.SetVertex(res.VertexIndices().First(), input.GetVertex(input.VertexIndices().First()) + 0.25 * dw * Vector3d.AxisZ);
            };
            Assert.Equal(covers, op.Compute());
            Assert.Equal((covers ? 1 : 0, covers ? 2 : 1), (op.PlainUnionRuns, calls));
            Assert.Equal(covers ? MeshMiteredOffset.OffsetStatus.Success : MeshMiteredOffset.OffsetStatus.Failed, op.Status);
        }

        // the final check finds a defect in both runs of the exact shell, with the joins at blades and without, and in the last run with them: the last run without them still gives its result
        [Fact]
        public void ADefectInTheFinalCheck_TheLastRunAlsoGoesWithoutBladeJoins()
        {
            DMesh3 m = MeshMiteredOffsetBladeJoinTests.Knife(5, out double d, out double miterLimit);
            MeshMiteredOffset WithDefects(int defects)
            {
                int calls = 0;
                var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = DoubleSided, Distance = d, MiterLimit = miterLimit };
                op.VerifyHook = (res, input, dw) => {
                    if (calls++ < defects)
                        res.RemoveTriangle(res.TriangleIndices().First(), true, false);      // (a hole)
                };
                op.Compute();
                Assert.Equal(defects + (op.Status == MeshMiteredOffset.OffsetStatus.Success ? 1 : 0), calls);
                return op;
            }
            for (int defects = 0; defects < 5; ++defects) {
                MeshMiteredOffset op = WithDefects(defects);
                Assert.Equal(defects < 4 ? MeshMiteredOffset.OffsetStatus.Success : MeshMiteredOffset.OffsetStatus.Failed, op.Status);
                Assert.Equal((defects < 2 ? 0 : 1, Math.Min(defects, 3) % 2), (op.PlainUnionRuns, op.RunsWithoutBladeJoins));
            }
        }

        // a refusal that has nothing to do with the exact shell costs no further run
        [Fact]
        public void ARefusedSolid_HasNoLastRun()
        {
            var op = new MeshMiteredOffset { Mesh = Star(TipA, closed: true), Mode = DoubleSided, Distance = 0.051, ForceRefusedRunsForTests = 100 };
            Assert.False(op.Compute());
            Assert.Equal((MeshMiteredOffset.OffsetStatus.Failed, 0, 0), (op.Status, op.SheetTipRuns, op.PlainUnionRuns));
        }

        // a triangle that hangs on an edge of a flat tetrahedron: three faces meet there, so the whole part counts as open and its tips are cut. The cut can come closer to the input than
        // 0.95 d (0.94 d here); the last run then gives the result of master
        [Fact]
        public void SheetHangingOnAnEdgeOfASolid_IsNotLost()
        {
            DMesh3 m = Triangles(new[] { 5.889611, 0, 0.002224, -54.450454, -0.476281, -0.001346, 0, 0, 0, 0.379322, 1.240832, -0.00215 }, new[] { 1, 0, 2, 1, 3, 0, 3, 1, 2, 3, 2, 0 });
            MeshEditor.Append(m, Triangles(new[] { 5.889611, 0, 0.002224, -54.450454, -0.476281, -0.001346, -24.57695, 3.829254, 2.201 }, new[] { 1, 0, 2 }));
            var op = new MeshMiteredOffset { Mesh = m, Mode = DoubleSided, Distance = 1, MiterLimit = 2.7 };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            Assert.Equal(1, op.PlainUnionRuns);
        }

        // two open sheets beside a solid, one of them with a tip to cut: each part as on its own (every open part is found, and its tips are cut also beside a solid)
        [Theory]
        [InlineData(0.01)]
        [InlineData(-0.01)]
        public void TwoOpenSheetsBesideASolid_EachGivesItsOwnShell(double side)
        {
            var (xyz, d, miterLimit) = Case("tipA");
            DMesh3 star = Star(xyz, closed: false), box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(-5, 0, 0), 4 * d * Vector3d.One) }.Generate().MakeDMesh();
            DMesh3 all = WithFarSheet(box, side);
            MeshEditor.Append(all, star);       // (before or after the plain sheet at x = 9 or -9: the open parts after the first one count too)
            MeshMiteredOffset both = Run(all, DoubleSided, d, miterLimit);
            double sum = 0, most = 0;
            foreach (DMesh3 part in new[] { box, star, WithFarSheet(new DMesh3(), side) }) {
                MeshMiteredOffset one = Run(part, DoubleSided, d, miterLimit);
                sum += Invariance.Volume(one.Result);
                most = Math.Max(most, MaxDistance(one, part));
            }
            Assert.Equal(sum / (d * d * d), Invariance.Volume(both.Result) / (d * d * d), 5e-3);
            Assert.Equal(most, MaxDistance(both, all), 1e-3);
        }
        // Where many polyhedra overlap the parts of the cut lines inside them are left out (docs/design/MITERED_COVERED_CUT_LINES.md). That holds for one union of all polyhedra. Here the tip of an outer
        // corner that runs through the surface covers a part of the inner surface, so the two surfaces are computed apart: the same shell as with every line
        [Theory]
        [InlineData("tipA")]
        [InlineData("tipB")]
        [InlineData("saddle")]
        [InlineData("ridge")]
        [InlineData("solid and sheet")]
        [InlineData("tipA, inside out, and sheet")]
        [InlineData("tipB, inside out, and sheet")]
        [InlineData("saddle, inside out, and sheet")]
        [InlineData("ridge, inside out, and sheet")]
        [InlineData("sheet through a box")]
        [InlineData("cavity")]
        [InlineData("tipA, hollow")]
        [InlineData("saddle, hollow")]
        [InlineData("nothing left inside")]
        public void CoveredCutLines_TheSameShellAsWithEveryLine(string name)
        {
            double d = 0.1, miterLimit = 4;
            DMesh3 m;
            DMesh3 Box(double h) => new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, h * Vector3d.One) }.Generate().MakeDMesh();
            if (name == "solid and sheet") {
                m = WithFarSheet(Star(TipA, closed: true), 0.01);
                (d, miterLimit) = (0.051, 10);
            } else if (name.EndsWith(", inside out, and sheet")) {      // (the far sheet makes the outer surface much larger than the inner one: one tolerance for both)
                double[] xyz;
                (xyz, d, miterLimit) = Case(name.Substring(0, name.IndexOf(',')));
                m = Star(xyz, closed: true);
                m.ReverseOrientation();
                m = WithFarSheet(m, 0.01);
            } else if (name == "sheet through a box") {
                m = Box(1);
                if (Invariance.Volume(m) < 0) m.ReverseOrientation();
                MeshEditor.Append(m, Triangles(new[] { -0.5, 0, -1.5, 0.5, 0, -1.5, 0.5, 0.1, 1.5, -0.5, 0.1, 1.5 }, new[] { 0, 1, 2, 0, 2, 3 }));
            } else if (name == "cavity") {
                m = Box(1);
                if (Invariance.Volume(m) < 0) m.ReverseOrientation();
                DMesh3 hole = Box(0.5);
                if (Invariance.Volume(hole) > 0) hole.ReverseOrientation();
                MeshEditor.Append(m, hole);
            } else if (name.EndsWith(", hollow")) {      // (the two sides change places: here a corner outside covers a part of the inner surface)
                double[] xyz;
                (xyz, d, miterLimit) = Case(name.Substring(0, name.IndexOf(',')));
                DMesh3 hole = Star(xyz, closed: true);
                hole.ReverseOrientation();
                m = Box(2 * hole.CachedBounds.MaxDim);
                if (Invariance.Volume(m) < 0) m.ReverseOrientation();
                MeshEditor.Append(m, hole);
            } else if (name == "nothing left inside")
                m = Box(0.09);
            else {
                double[] xyz;
                (xyz, d, miterLimit) = Case(name);
                m = Star(xyz, closed: true);
            }
            var all = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = DoubleSided, Distance = d, MiterLimit = miterLimit, LeaveOutCoveredLines = false };
            var left = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = DoubleSided, Distance = d, MiterLimit = miterLimit, MinBoxOverlaps = 0, MinCrossings = 0 };
            foreach (MeshMiteredOffset op in new[] { all, left }) {
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Status + " " + op.Error);
                Assert.True(op.Result.IsClosed());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
                Assert.Equal(0, op.PlainUnionRuns);
            }
            Assert.False(all.UsedCoveredLines);
            Assert.True(left.UsedCoveredLines);
            Assert.Equal(Invariance.Volume(all.Result) / (d * d * d), Invariance.Volume(left.Result) / (d * d * d), 1e-3);
            Assert.Equal(MaxDistance(all, m), MaxDistance(left, m), 1e-4);
            DMeshAABBTree3 a = new DMeshAABBTree3(all.Result, true), b = new DMeshAABBTree3(left.Result, true);
            var rnd = new Random(7);
            AxisAlignedBox3d box = all.Result.CachedBounds;
            for (int i = 0; i < 400; ++i) {
                Vector3d p = box.Min + new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble()) * box.Diagonal;
                Assert.Equal(a.WindingNumber(p), b.WindingNumber(p), 1e-6);
            }
        }

        // a sheet folded over at a knife edge: the bevelled miter of the fold stands 4.11 d out along the whole edge and at the vertex on it. It is right and must not be cut
        [Fact]
        public void OpenSheet_TheMiterOfAFoldStays()
        {
            const double d = 0.012669405839481921;
            DMesh3 m = Star(new[] { 0, 0, 0, 1.4458188287357827, 0.0020683139988866544, -0.00010390345062595417, 0.1466884225130543, 0.2179568814485805, -0.016317535185365523,
                -2.265441413639924, 0.4153314805768463, -0.04047862380228563, 0.7058048242355165, -1.2872385445312125E-06, -1.8829382497642655E-13, 0, 0, 0 }, closed: false);
            MeshMiteredOffset op = Run(m, DoubleSided, d, 4);
            var tree = new DMeshAABBTree3(m, true);
            double Reach(Func<double, bool> where) => op.Result.VertexIndices().Where(v => where(op.Result.GetVertex(v).Length / d)).Max(v => {
                tree.FindNearestTriangleByClosestPoint(op.Result.GetVertex(v), out double dist); return dist / d; });
            Assert.InRange(Reach(r => r > 50), 4.05, 4.15);
            Assert.InRange(Reach(r => r < 10), 4.05, 4.15);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SameInEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            foreach (bool closed in new[] { true, false }) {
                const double d = 0.051;
                DMesh3 m = Star(TipA, closed), t = Invariance.Transformed(m, s);
                MeshMiteredOffset a = Run(m, DoubleSided, d, 10), b = Run(t, DoubleSided, d * s.Scale, 10);
                DMesh3 back = Invariance.MappedBack(b.Result, s);
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(a.Result, back) ?? "");
                Assert.InRange((Invariance.Volume(a.Result) - Invariance.Volume(back)) / (d * d * d), -0.05, 0.05);
                Assert.Equal(MaxDistance(a, m), MaxDistance(b, t), 1e-3);
            }
        }

        [Fact]
        public void Reuse_SameResultTwice()
        {
            var op = new MeshMiteredOffset { Mesh = Star(TipB, closed: true), Mode = DoubleSided, Distance = 0.045 };
            Assert.True(op.Compute(), op.Error);
            DMesh3 first = op.Result;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result) ?? "");
        }
    }
}
