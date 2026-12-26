using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
namespace geometry3Sharp.Tests
{
    // (#2062) The joins at the blades of a mesh (docs/internal/design/MITERED_BLADE_JOINS.md): random thin sheets and knives, the inputs that the fuzzer found, the second try without the joins, and the
    // helpers on synthetic data.
    public class MeshMiteredOffsetBladeJoinTests
    {
        static double LogU(Random r, double a, double b) => Math.Pow(10, a + (b - a) * r.NextDouble());

        static void RandomRotation(DMesh3 m, Random r)
        {
            var q = new Quaterniond(new Vector3d(r.NextDouble() - .5, r.NextDouble() - .5, r.NextDouble() - .5).Normalized, 360 * r.NextDouble());
            MeshTransforms.Rotate(m, Vector3d.Zero, q);
        }

        // a closed thin sheet over a star polygon with a slightly bent rim: a fan to an apex a little above it and one to an apex a little below, some rim edges with a vertex in their middle
        internal static DMesh3 Sheet(int seed, out double d, out double miterLimit)
        {
            var r = new Random(seed * 7919 + 11);
            int n = 3 + r.Next(6);
            double bend = r.Next(4) == 0 ? 0 : LogU(r, -9, -1.5);
            d = LogU(r, -2.3, -0.3);
            miterLimit = new[] { 1.2, 1.5, 2, 4, 4, 4, 10 }[r.Next(7)];
            double wild = r.NextDouble();
            var ring = new List<Vector3d>();
            for (int i = 0; i < n; i++)
            {
                double an = 2 * Math.PI * (i + 0.8 * wild * (r.NextDouble() - .5)) / n, L = 1 - 0.7 * wild * r.NextDouble();
                ring.Add(new Vector3d(L * Math.Cos(an), L * Math.Sin(an), bend * (r.NextDouble() - .5)));
            }
            if (r.Next(3) == 0)
            {
                var split = new List<Vector3d>();
                for (int i = 0; i < n; i++)
                {
                    split.Add(ring[i]);
                    if (r.Next(2) != 0) continue;
                    Vector3d a = ring[i], b = ring[(i + 1) % n];
                    double t = .1 + .8 * r.NextDouble();
                    Vector3d o = (b - a).Cross(Vector3d.AxisZ).Normalized;
                    split.Add(a + t * (b - a) + (r.Next(2) == 0 ? 0 : LogU(r, -9, -1.5) * (r.Next(2) * 2 - 1)) * o);
                }
                ring = split; n = ring.Count;
            }
            var m = new DMesh3();
            foreach (Vector3d p in ring) m.AppendVertex(p);
            double up = LogU(r, -10, -1), down = LogU(r, -10, -1);
            Vector3d Apex() => new Vector3d(0.1 * (r.NextDouble() - .5), 0.1 * (r.NextDouble() - .5), 0);
            int A = m.AppendVertex(Apex() + up * Vector3d.AxisZ), B = m.AppendVertex(Apex() - down * Vector3d.AxisZ);
            for (int i = 0; i < n; i++) { m.AppendTriangle(A, i, (i + 1) % n); m.AppendTriangle(B, (i + 1) % n, i); }
            if (r.Next(2) == 0) RandomRotation(m, r);
            return m;
        }

        // an extruded thin triangle: a knife whose edge has vertices in its middle, straight or slightly bent
        internal static DMesh3 Knife(int seed, out double d, out double miterLimit)
        {
            var r = new Random(seed * 104729 + 3);
            d = LogU(r, -2, -0.5);
            miterLimit = new[] { 1.5, 2, 4, 4, 4, 10 }[r.Next(6)];
            int k = 2 + r.Next(4);
            double h = LogU(r, -8, -0.7), bend = r.Next(3) == 0 ? 0 : LogU(r, -9, -2), slant = r.NextDouble() - .5;
            var m = new DMesh3();
            var id = new int[k, 3];
            for (int i = 0; i < k; i++)
            {
                double y = i / (double)(k - 1) * 2;
                id[i, 0] = m.AppendVertex(new Vector3d(1 + bend * (r.NextDouble() - .5) + 0.2 * slant * y, y, bend * (r.NextDouble() - .5)));
                id[i, 1] = m.AppendVertex(new Vector3d(0, y, h));
                id[i, 2] = m.AppendVertex(new Vector3d(0, y, -h * r.NextDouble()));
            }
            for (int i = 0; i + 1 < k; i++)
                for (int e = 0; e < 3; e++)
                {
                    int f = (e + 1) % 3;
                    if (r.Next(2) == 0) { m.AppendTriangle(id[i, e], id[i + 1, e], id[i + 1, f]); m.AppendTriangle(id[i, e], id[i + 1, f], id[i, f]); }
                    else { m.AppendTriangle(id[i, e], id[i + 1, e], id[i, f]); m.AppendTriangle(id[i + 1, e], id[i + 1, f], id[i, f]); }
                }
            m.AppendTriangle(id[0, 0], id[0, 1], id[0, 2]); m.AppendTriangle(id[k - 1, 0], id[k - 1, 2], id[k - 1, 1]);
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }

        static MeshMiteredOffset Run(DMesh3 m, double d, double miterLimit, bool joins = true, MeshMiteredOffset.OffsetModes mode = MeshMiteredOffset.OffsetModes.Outward)
        {
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = mode, Distance = d, MiterLimit = miterLimit, NoBladeJoinsForTests = !joins };
            op.Compute();
            return op;
        }

        static void AssertGood(MeshMiteredOffset op, DMesh3 input, string label)
        {
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, label + ": " + op.Status + " " + op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            MeshMiteredOffsetThinBladeTests.AssertNoNotch(op.Result, input, op.Distance, label);
            var tree = new DMeshAABBTree3(input, true);
            foreach (int v in op.Result.VertexIndices())
            {
                tree.FindNearestTriangleByClosestPoint(op.Result.GetVertex(v), out double dist);
                Assert.True(dist <= op.MiterLimit * Math.Sqrt(3) * 1.05 * op.Distance, label + ": vertex at " + dist / op.Distance + " d");
            }
        }

        // random sheets and knives: every valid one succeeds, without a notch; most of the sheets and many knives are refused without the joins (the known gain)
        [Theory]
        [InlineData(true, 0, 20, 3)]
        [InlineData(true, 20, 20, 3)]
        [InlineData(true, 40, 20, 3)]
        [InlineData(false, 0, 20, 3)]
        [InlineData(false, 20, 20, 3)]
        [InlineData(false, 40, 20, 3)]
        public void RandomBlades_Outward_Succeed(bool sheets, int first, int count, int atLeastRefusedWithout)
        {
            int refusedWithout = 0, valid = 0;
            for (int seed = first; seed < first + count; ++seed)
            {
                DMesh3 m = sheets ? Sheet(seed, out double d, out double limit) : Knife(seed, out d, out limit);
                var op = Run(m, d, limit);
                if (op.Status == MeshMiteredOffset.OffsetStatus.InsideOut) continue;      // (a generated sheet or knife that crosses itself)
                ++valid;
                AssertGood(op, m, (sheets ? "sheet " : "knife ") + seed);
                Assert.Equal(0, op.RunsWithoutBladeJoins);
                if (Run(m, d, limit, joins: false).Status != MeshMiteredOffset.OffsetStatus.Success) ++refusedWithout;
            }
            Assert.True(valid >= count / 2, "valid " + valid);
            Assert.True(refusedWithout >= atLeastRefusedWithout, "refused without the joins: " + refusedWithout);
        }

        // a success with a notch between its vertices, where the vertex check cannot see it: this knife's offset came within 0.96 d of the input
        [Fact]
        public void ANotchBetweenTheVertices_IsClosed()
        {
            DMesh3 m = Knife(48, out double d, out double limit);
            var before = Run(m, d, limit, joins: false);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, before.Status);
            Assert.ThrowsAny<Xunit.Sdk.XunitException>(() => MeshMiteredOffsetThinBladeTests.AssertNoNotch(before.Result, m, d, "before", 0.98));
            AssertGood(Run(m, d, limit), m, "knife 48");
        }

        // the 8-triangle blade that a fuzz chain of the nightly run was reduced to (seed 1045530): refused with a vertex at 0.25 d without the joins, in every frame clean with them
        static DMesh3 FuzzBlade()
        {
            var m = new DMesh3();
            foreach (var v in new[] {
                new Vector3d(0.140177735151286, 0.42020634781308513, -0.051254305368285236), new Vector3d(-0.4472953245462848, -0.8852893404037391, -0.05122373804465831),
                new Vector3d(-0.34879785477525455, -0.925277073546044, -0.05122373755930542), new Vector3d(0.140177735151286, 0.42020634781308513, -0.05119316955797078),
                new Vector3d(0.8987797412714944, -0.4262460351273449, -0.05119316955797078), new Vector3d(0.9110674360876241, -0.4209322515583037, -0.05125371084875075) })
                m.AppendVertex(v);
            foreach (var t in new[] { new Index3i(1, 0, 2), new Index3i(1, 2, 3), new Index3i(2, 0, 5), new Index3i(2, 4, 3), new Index3i(3, 4, 5), new Index3i(3, 0, 1), new Index3i(4, 2, 5), new Index3i(0, 3, 5) })
                m.AppendTriangle(t);
            return m;
        }

        [Fact]
        public void FuzzBlade_SucceedsInEveryFrame_ExactScalesBitForBit()
        {
            const double d = 0.028664058257448225, limit = 2.251695684740178;
            DMesh3 m = FuzzBlade();
            var without = Run(m, d, limit, joins: false);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, without.Status);
            Assert.StartsWith("result vertex distance (0.25", without.Error);
            Assert.False(without.BladeJoinsUsed);
            var reference = Run(m, d, limit);
            AssertGood(reference, m, "reference");
            Assert.True(reference.BladeJoinsUsed);
            foreach (Similarity s in Similarity.All())
            {
                DMesh3 framed = Invariance.Transformed(m, s);
                var op = Run(framed, s.ApplyLength(d), limit);
                AssertGood(op, framed, s.Name);
                if (s.IsExact && s.Scale != 1 && s.IsRotated == false && s.Translation == Vector3d.Zero)
                    Assert.Equal("", Invariance.Difference(reference.Result, Invariance.MappedBack(op.Result, s)));
            }
        }

        // two bottom faces that are one patch only within the coplanar tolerance: the parts along it have to share one plane, planes that differ by the spread of the patch cut each
        // other into slivers that the rounding does not clean up (10 of these 40 scales were refused)
        [Theory]
        [InlineData(1e-7)]
        [InlineData(1e-9)]
        public void MergedPatchAtABlade_SharesOnePlane_EveryScaleSucceeds(double t)
        {
            for (int k = 0; k < 40; ++k)
            {
                double scale = Math.Pow(10, 6 * new Random(k).NextDouble() - 3);
                var m = new DMesh3();
                foreach (var v in new[] { new Vector3d(-1, 0, 0), new Vector3d(1.3, 0, 0), new Vector3d(0.2, 1.1, 0), new Vector3d(0.3, 1.0, -t) }) m.AppendVertex(scale * v);
                m.AppendTriangle(0, 1, 2); m.AppendTriangle(1, 0, 3); m.AppendTriangle(1, 3, 2); m.AppendTriangle(0, 2, 3);
                var op = Run(m, 0.05 * scale, 4);
                Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, "scale " + scale + ": " + op.Error);
                Assert.Equal(0, op.RunsWithoutBladeJoins);
            }
        }

        // an input without a blade is untouched, bit for bit: a box with split edges, also with a miter limit below that of its edges
        [Theory]
        [InlineData(1.2)]
        [InlineData(4.0)]
        public void WithoutABlade_NothingChanges(double limit)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.7, 0.4)) }.Generate().MakeDMesh();
            foreach (int e in m.EdgeIndices().ToList()) m.SplitEdge(e, out _, 0.3);
            var with = Run(m, 0.1, limit);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, with.Status);
            Assert.False(with.BladeJoinsUsed);
            Assert.Equal("", Invariance.Difference(Run(m, 0.1, limit, joins: false).Result, with.Result));
        }

        // DoubleSided cuts the corners on both sides of the surface: these knives are refused with a vertex at 0 d if only one side is cut
        [Theory]
        [InlineData(71)]
        [InlineData(74)]
        [InlineData(83)]
        [InlineData(128)]
        public void DoubleSided_KnifeCornersOnBothSidesAreCut(int seed)
        {
            DMesh3 m = Knife(seed, out double d, out double limit);
            AssertGood(Run(m, d, limit, mode: MeshMiteredOffset.OffsetModes.DoubleSided), m, "knife " + seed);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, Run(m, d, limit, joins: false, mode: MeshMiteredOffset.OffsetModes.DoubleSided).Status);
        }

        // Open sheets folded flat at an inner vertex: the rim edge across can be nearer than d to that vertex, and the flush plane of its line would cut a gap into
        // the corner beside the edge, 2 d away from the rim (0.94, 0.33 and 0.37 d). Points at the rim itself are exempt: the sheet ends flush there.
        [Theory]
        [InlineData(0.08588851063051749, 4, "0 0 0  0.10768494106578874 0.07117207104486072 1.737835251122045E-08  0.47142838107807966 0.019460763604077624 1.2549067334660792E-07  0.4362798360364052 -0.031178587176961318 8.643487771514413E-08  0.6178162345049785 -0.01131439558732228 -7.054738857973268E-08  0.7023215606308862 0.0008249748762292684 -1.3196065692231032E-07  0.7118723243960156 0.05070016129993124 -1.0152958155220226E-07", "0 1 2  0 2 3  0 3 4  0 4 5  0 5 6  0 6 1")]
        [InlineData(0.034247550029910416, 4, "5.809464769349184 5.424215875297886 -3.977332466271395  5.958923790519538 5.546496444868895 -4.052080014529259  5.843793222329187 5.438549405193869 -3.998525370161098  5.83913338368591 5.433875730798251 -3.996446919701602  5.859180656755583 5.449024796927939 -4.006839571154484", "0 1 2  0 2 3  0 3 4  0 4 1")]
        [InlineData(0.10404241940131963, 4.5, "0 0 0  0.8137919846457988 0.05560135448617751 1.553496348020915E-08  0.5822355549306787 0.0025407018556339897 3.567230173334722E-08  0.7277117879691166 -0.11226363279291826 1.7725039317760857E-08  0.10549932590847265 -0.025968499462369704 -2.391020540202444E-08  0.1623605814618634 0.004958681005549925 -2.8891008142836185E-08  0.4439307238730908 0.0019371809302363714 2.7198666581929353E-08", "6 1 2  6 2 3  0 3 4  0 4 5  0 5 1  6 0 1  6 3 0")]
        [InlineData(0.11971150822081378, 4.5, "0 0 0  0.6353499175242138 0.18316287975609633 1.4868635476430623E-07  0.9177542707959844 -0.009006605803890294 1.3992388133572516E-07  0.4099659507710516 -0.014877609003843243 -2.1256001165602418E-08  0.440334935022558 0.010860953403605836 -1.8445361591494521E-07", "0 1 2  0 2 3  0 3 4  0 4 1", 0.21982)]
        public void DoubleSided_FlatFoldNearARim_HasNoGap(double d, double limit, string vertices, string triangles, double volume = 0)
        {
            double[] c = vertices.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries).Select(t => double.Parse(t, System.Globalization.CultureInfo.InvariantCulture)).ToArray();
            int[] f = triangles.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries).Select(int.Parse).ToArray();
            var m = new DMesh3();
            for (int i = 0; i < c.Length; i += 3) m.AppendVertex(new Vector3d(c[i], c[i + 1], c[i + 2]));
            for (int i = 0; i < f.Length; i += 3) m.AppendTriangle(f[i], f[i + 1], f[i + 2]);

            var op = Run(m, d, limit, mode: MeshMiteredOffset.OffsetModes.DoubleSided);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.True(op.BladeJoinsUsed && op.RunsWithoutBladeJoins == 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            var rim = m.BoundaryEdgeIndices().Select(e => new Segment3d(m.GetVertex(m.GetEdgeV(e).a), m.GetVertex(m.GetEdgeV(e).b))).ToList();
            var tree = new DMeshAABBTree3(m, true);
            const int n = 9;
            foreach (int t in op.Result.TriangleIndices())
                for (int i = 0; i <= n; ++i)
                    for (int j = 0; i + j <= n; ++j)
                    {
                        Vector3d p = op.Result.GetTriBaryPoint(t, i / (double)n, j / (double)n, (n - i - j) / (double)n);
                        tree.FindNearestTriangleByClosestPoint(p, out double dist);
                        // (the miter limit bounds the cut planes; where two of them meet the corner is up to sqrt(2) farther)
                        Assert.True(dist <= Math.Sqrt(2) * Math.Sqrt(limit * limit + 1) * d, "a point at " + dist / d + " d");
                        if (dist < 0.999 * d)
                            Assert.True(rim.Any(s => s.DistanceSquared(p) < 1.21 * d * d), "a point at " + dist / d + " d");
                    }
            // the other side of the rule: the corner still ends at the rim plane, or at d from the vertex where that is nearer (without any rim plane at a blade the last sheet has 0.257)
            if (volume > 0)
                Assert.InRange(Math.Abs(Invariance.Volume(op.Result)), 0.999 * volume, 1.001 * volume);
            foreach (double scale in new[] { Math.Pow(2, -30), 1024.0 })
            {
                var scaled = new DMesh3(m);
                MeshTransforms.Scale(scaled, scale);
                var big = Run(scaled, d * scale, limit, mode: MeshMiteredOffset.OffsetModes.DoubleSided);
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, big.Status);
                MeshTransforms.Scale(big.Result, 1 / scale);
                Assert.Equal("", Invariance.Difference(op.Result, big.Result));
            }
        }

        // the moved rim plane is such a join too: here it is the only one, and it adds pieces
        [Fact]
        public void PieceLimit_AMovedRimPlaneCounts()
        {
            var m = new DMesh3();
            foreach (Vector3d v in new[] {
                new Vector3d(-1.995193776188303E-07, 3.1224533205403844E-07, 1.2093674453366916E-06), new Vector3d(0.03902174853036179, 0.03216568718544033, 1.0588742193393565E-07),
                new Vector3d(0.025544751227991103, 0.008231296062815046, 3.379796671739807E-07), new Vector3d(0.17979384357582043, -0.014001343519969121, 3.1462101973572767E-07),
                new Vector3d(0.24908319798121514, -0.2086751186139689, -4.0834662780103945E-07), new Vector3d(0.16968180816230946, -0.1428679255157653, -8.083478300040731E-07),
                new Vector3d(0.05020004055528319, -0.01665513685386224, -2.111758835531549E-07), new Vector3d(0.15989281626465537, 0.02852674983278097, 2.1042287189187745E-07),
                new Vector3d(0.17811458843198485, 0.11595309509501177, -1.214468332741915E-06) })
                m.AppendVertex(v);
            for (int i = 1; i < 8; ++i) m.AppendTriangle(0, i, i + 1);
            m.AppendTriangle(0, 8, 1);
            const double d = 0.09392477825672586;
            var without = Run(m, d, 4, joins: false, mode: MeshMiteredOffset.OffsetModes.DoubleSided);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, without.Status);
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = d, MiterLimit = 4, MaxPieces = without.BooleanPieces };
            op.Compute();
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.True(op.BladeJoinsUsed);
            Assert.Equal(1, op.RunsWithoutBladeJoins);
            Assert.Equal("", Invariance.Difference(without.Result, op.Result));
        }

        // the joins add pieces: with a limit on their number that the offset without them keeps, that offset is the result
        [Fact]
        public void PieceLimit_ASuccessWithoutTheJoinsStaysOne()
        {
            int tried = 0;
            for (int seed = 0; seed < 60 && tried < 2; ++seed)
            {
                DMesh3 m = Knife(seed, out double d, out double limit);
                var without = Run(m, d, limit, joins: false);
                var with = Run(m, d, limit);
                if (without.Status != MeshMiteredOffset.OffsetStatus.Success || with.BooleanPieces <= without.BooleanPieces)
                    continue;
                ++tried;
                var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, MiterLimit = limit, MaxPieces = without.BooleanPieces };
                op.Compute();
                Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
                Assert.Equal(1, op.RunsWithoutBladeJoins);
                Assert.Equal("", Invariance.Difference(without.Result, op.Result));

                // refused by both: the status and the counts of the first run
                op.MaxPieces = 1;
                op.Compute();
                Assert.Equal(MeshMiteredOffset.OffsetStatus.BudgetExceeded, op.Status);
                Assert.Equal(with.PolyhedraCount, op.PolyhedraCount);
            }
            Assert.Equal(2, tried);
        }

        // an open sheet folded back along an edge: the ends of the fold lie on the open rim, where the sheet ends flush, so the rule for blades leaves them alone
        [Fact]
        public void DoubleSided_FoldOfAnOpenSheet_IsUnchangedAtTheRim()
        {
            var m = new DMesh3();
            foreach (var v in new[] { new Vector3d(0.002, 0, 0.0018), new Vector3d(0.0009, 2, 0.001), new Vector3d(-0.89, 0.07, 0.093), new Vector3d(-1.37, 2.39, 0.213), new Vector3d(-0.71, 0.3, -0.126), new Vector3d(-0.65, 1.81, -0.113) })
                m.AppendVertex(v);
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(1, 3, 2); m.AppendTriangle(1, 0, 4); m.AppendTriangle(5, 1, 4);
            var op = Run(m, 0.052, 2, mode: MeshMiteredOffset.OffsetModes.DoubleSided);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.False(op.BladeJoinsUsed);
            Assert.Equal("", Invariance.Difference(Run(m, 0.052, 2, joins: false, mode: MeshMiteredOffset.OffsetModes.DoubleSided).Result, op.Result));
        }

        // a knife with exactly plane sides and vertices in the middle of its straight edge: its wedges share their end caps there (#2051), it needs no corner and gets none
        [Fact]
        public void StraightTip_ItsMiddleVerticesGetNoCorner()
        {
            var m = new DMesh3();
            for (int i = 0; i < 4; ++i)
                foreach (Vector2d p in new[] { new Vector2d(1, 0), new Vector2d(0, 0.02), new Vector2d(0, -0.02) }) m.AppendVertex(new Vector3d(p.x, i, p.y));
            for (int i = 0; i < 3; ++i)
                for (int e = 0; e < 3; ++e)
                {
                    int a = 3 * i + e, b = 3 * i + (e + 1) % 3;
                    m.AppendTriangle(a, a + 3, b + 3); m.AppendTriangle(a, b + 3, b);
                }
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(9, 11, 10);
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            var op = Run(m, 0.1, 4);
            AssertGood(op, m, "straight tip");
            Assert.False(op.BladeJoinsUsed);
            var before = Run(m, 0.1, 4, joins: false);
            Assert.Equal(before.PolyhedraCount, op.PolyhedraCount);
            Assert.Equal("", Invariance.Difference(before.Result, op.Result));
        }

        // a refusal with the joins is followed by a run without them, and the result is that run's; where both refuse, the first refusal stands; a mesh without a blade has one run
        [Fact]
        public void SecondTry_WithoutTheJoins()
        {
            DMesh3 m = Knife(48, out double d, out double limit);
            var without = Run(m, d, limit, joins: false);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, without.Status);

            MeshMiteredOffset Broken(DMesh3 mesh, double dist, double lim, Func<int, bool> broken)
            {
                int calls = 0;
                var op = new MeshMiteredOffset { Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = dist, MiterLimit = lim };
                op.VerifyHook = (res, input, dw) => {
                    int c = calls++;
                    if (broken(c)) { int v = res.VertexIndices().First(); Vector3d at = input.GetVertex(input.VertexIndices().First()); res.SetVertex(v, at + (c == 0 ? 0.25 : 0.5) * dw * Vector3d.AxisZ); }
                };
                op.Compute();
                return op;
            }
            var second = Broken(new DMesh3(m), d, limit, c => c == 0);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, second.Status);
            Assert.Equal(1, second.RunsWithoutBladeJoins);
            Assert.Equal("", Invariance.Difference(without.Result, second.Result));
            // the instance goes back to the joins
            second.VerifyHook = null;
            Assert.True(second.Compute());
            Assert.Equal(0, second.RunsWithoutBladeJoins);
            Assert.Equal("", Invariance.Difference(Run(m, d, limit).Result, second.Result));

            var both = Broken(new DMesh3(m), d, limit, c => true);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, both.Status);
            Assert.Equal(1, both.RunsWithoutBladeJoins);
            Assert.Null(both.Result);
            Assert.DoesNotContain("(0.5*d)", both.Error);      // (0.25 d in the first run, 0.5 d in the second)
            Assert.StartsWith("result vertex distance", both.Error);
            Assert.Equal(Run(m, d, limit).PolyhedraCount, both.PolyhedraCount);
            Assert.NotEqual(without.PolyhedraCount, both.PolyhedraCount);
            Assert.Equal(Run(m, d, limit).BooleanPieces, both.BooleanPieces);
            Assert.NotEqual(without.BooleanPieces, both.BooleanPieces);

            // cancelled during the second run: that is the status, not the refusal of the first
            int runs = 0;
            using var source = new System.Threading.CancellationTokenSource();
            var cancelled = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, MiterLimit = limit };
            cancelled.Cancellation = source.Token;
            cancelled.VerifyHook = (res, input, dw) => {
                if (++runs == 1)
                    res.SetVertex(res.VertexIndices().First(), input.GetVertex(input.VertexIndices().First()) + 0.25 * dw * Vector3d.AxisZ);
                else
                    source.Cancel();
            };
            cancelled.Compute();
            Assert.Equal(1, cancelled.RunsWithoutBladeJoins);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Cancelled, cancelled.Status);

            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            Assert.Equal(0, Broken(box, 0.1, 4, c => true).RunsWithoutBladeJoins);
            // and none after a mesh with one on the same instance
            second.Mesh = new DMesh3(box);
            second.Distance = 0.1;
            second.VerifyHook = (res, input, dw) => res.SetVertex(res.VertexIndices().First(), input.GetVertex(0) + 0.25 * dw * Vector3d.AxisZ);
            second.Compute();
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, second.Status);
            Assert.False(second.BladeJoinsUsed);
            Assert.Equal(0, second.RunsWithoutBladeJoins);
        }

        // ---- the helpers ----

        static readonly Vector3d Top = new Vector3d(0, 0, 1);
        static Vector3d Bottom(double x, double y) => new Vector3d(x, y, -1).Normalized;

        [Fact]
        public void IsBlade_BothSidesOfTheLimit()
        {
            Vector3d Pair(double sum) { double a = 2 * Math.Asin(sum / 2); return new Vector3d(Math.Sin(a), 0, -Math.Cos(a)); }     // |Top + Pair(sum)| = sum
            Assert.True(MeshMiteredOffset.is_blade(Top, Pair(0.49), 4));
            Assert.False(MeshMiteredOffset.is_blade(Top, Pair(0.51), 4));
            Assert.True(MeshMiteredOffset.is_blade(Top, Pair(0.199), 10));
            Assert.False(MeshMiteredOffset.is_blade(Top, Pair(0.201), 10));
            Assert.False(MeshMiteredOffset.is_blade(Top, Pair(0.51), 1.2));        // (a miter limit below 4 makes no blade of a blunter edge)
            Assert.True(MeshMiteredOffset.is_blade(Top, Pair(0.49), 1.2));
        }

        // the edge along x, the face in y > 0: outside is -y, whatever the tilt of the patch normal
        [Fact]
        public void RimDirection_IsPerpendicularToTheEdge_AwayFromTheFace_InEitherOrder()
        {
            Vector3d pa = Vector3d.Zero, pb = new Vector3d(2, 0, 0), opp = new Vector3d(0.5, 1, 0);
            foreach (Vector3d n2 in new[] { Bottom(-4e-7, -4e-7), Bottom(3e-7, 1e-9), Bottom(-1e-6, 1e-12) })
            {
                Assert.True(MeshMiteredOffset.blade_rim_direction(pa, pb, opp, Top, n2, 4, out Vector3d rim));
                Assert.True(Math.Abs(rim.x) < 1e-15 && rim.y < -0.999999, rim.ToString());
                Assert.True(MeshMiteredOffset.blade_rim_direction(pa, pb, opp, n2, Top, 4, out Vector3d swapped));
                Assert.Equal(rim, swapped);
                Assert.True(MeshMiteredOffset.blade_rim_direction(pa, pb, new Vector3d(0.5, -1, 0), Top, n2, 4, out Vector3d other));
                Assert.Equal(-rim, other);
            }
        }

        [Fact]
        public void RimDirection_KeepsTheSumWhereItIsGood()
        {
            Vector3d pa = Vector3d.Zero, pb = new Vector3d(2, 0, 0), opp = new Vector3d(0.5, 1, 0);
            Assert.False(MeshMiteredOffset.blade_rim_direction(pa, pb, opp, Top, Bottom(0, -4e-7), 4, out _));           // both normals perpendicular to the edge
            Assert.False(MeshMiteredOffset.blade_rim_direction(pa, pb, opp, Top, Bottom(5e-10, -1e-3), 4, out _));       // a tilt of 5e-7 of the sum
            Assert.True(MeshMiteredOffset.blade_rim_direction(pa, pb, opp, Top, Bottom(2e-9, -1e-3), 4, out _));         // 2e-6
            Assert.False(MeshMiteredOffset.blade_rim_direction(pa, pb, opp, Top, new Vector3d(0.6, -0.8, 0), 4, out _)); // no blade
            Assert.False(MeshMiteredOffset.blade_rim_direction(pa, pb, opp, Top, -Top, 4, out _));                       // the exact fold has its own branch
        }

        [Fact]
        public void BevelPoint_LiesOnBothPlanes_AndTheSlideKeepsTheBevel()
        {
            Vector3d rim = new Vector3d(0, -1, 0);
            foreach (Vector3d n in new[] { Top, Bottom(-4e-7, -4e-7), Bottom(0.02, -0.1) })
                foreach (double limit in new[] { 1.2, 4.0, 1000.0 })
                {
                    Vector3d p = MeshMiteredOffset.blade_bevel_point(rim, n, limit), w = MeshMiteredOffset.blade_bevel_slide(rim, n);
                    Assert.Equal(1.0, n.Dot(p), 10);
                    Assert.Equal(limit, rim.Dot(p), 10);
                    Assert.Equal(1.0, n.Dot(w), 12);
                    Assert.Equal(0.0, rim.Dot(w), 12);
                }
        }

        [Fact]
        public void TwoBevels_AnyBitCounts()
        {
            var a = (new Vector3d(1, 0, 0), 4.0);
            Assert.False(MeshMiteredOffset.has_two_bevels(null));
            Assert.False(MeshMiteredOffset.has_two_bevels(new List<(Vector3d, double)> { a }));
            Assert.False(MeshMiteredOffset.has_two_bevels(new List<(Vector3d, double)> { a, a, a }));
            Assert.True(MeshMiteredOffset.has_two_bevels(new List<(Vector3d, double)> { a, a, (new Vector3d(1, 1e-300, 0), 4.0) }));
        }

        // the lemma of the design note: the back stop spares the vertex cone exactly where its axis is a combination of the reversed edge directions
        [Fact]
        public void BackStop_CutsTheConeOnlyWhereTheAxisPointsAwayFromIt()
        {
            List<(Vector3d dir, double rhs, double maxLenNorm)> Edges(params Vector3d[] dirs) => dirs.Select(v => (v.Normalized, 0.02, 10.0)).ToList();
            var rim = Edges(new Vector3d(1, 0, 0), new Vector3d(0, 1, 0));      // the corner of a sheet in the xy plane; its cone is x <= 0, y <= 0
            Assert.False(MeshMiteredOffset.back_stop_cuts_vertex_cone(rim, new Vector3d(-1, -1, 0).Normalized, 0.01));
            Assert.False(MeshMiteredOffset.back_stop_cuts_vertex_cone(rim, new Vector3d(-1, 0, 0), 0.01));
            Assert.True(MeshMiteredOffset.back_stop_cuts_vertex_cone(rim, new Vector3d(-1, 0.1, 0).Normalized, 0.01));
            Assert.True(MeshMiteredOffset.back_stop_cuts_vertex_cone(rim, new Vector3d(1, 1, 0).Normalized, 0.01));
            Assert.True(MeshMiteredOffset.back_stop_cuts_vertex_cone(rim, new Vector3d(-1, -1, 0.5).Normalized, 0.01));      // (the cone holds the whole z axis)
            // the tolerance follows the back stop, which moves close to the vertex at a short edge
            Vector3d tilted = new Vector3d(-1, 2e-4, 0).Normalized;
            Assert.False(MeshMiteredOffset.back_stop_cuts_vertex_cone(rim, tilted, 0.01));
            Assert.True(MeshMiteredOffset.back_stop_cuts_vertex_cone(rim, tilted, 0.001));
            Assert.Equal(0.01, MeshMiteredOffset.back_stop_rhs(rim));
            Assert.Equal(0.001, MeshMiteredOffset.back_stop_rhs(new List<(Vector3d, double, double)> { rim[0], (rim[1].dir, 0.001, 0.004) }));
            var r = new Random(5);
            for (int k = 0; k < 200; ++k)
            {
                var dirs = Enumerable.Range(0, 3 + r.Next(4)).Select(_ => new Vector3d(r.NextDouble() - .5, r.NextDouble() - .5, -r.NextDouble()).Normalized).ToArray();
                Vector3d axis = Vector3d.Zero;
                foreach (Vector3d dir in dirs) axis -= r.NextDouble() * dir;
                Assert.False(MeshMiteredOffset.back_stop_cuts_vertex_cone(Edges(dirs), axis.Normalized, 0.01), "case " + k);
            }
        }

        // a tip that is cut at a blade ends at MiterLimit; cut at the natural miter of the corner (nearer) it covers d as well, but 34 of 256 d^3 are missing
        [Fact]
        public void BladeTip_IsCutAtTheMiterLimit()
        {
            var m = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(3, 0, 0), new Vector3d(-3, 0.05, 0), Vector3d.Zero, new Vector3d(0.5, 4, 0.001) })
                m.AppendVertex(v);
            foreach (Index3i t in new[] { new Index3i(0, 1, 2), new Index3i(3, 1, 0), new Index3i(1, 3, 2), new Index3i(2, 3, 0) })
                m.AppendTriangle(t);
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            MeshMiteredOffset op = Run(m, 1, 4);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.True(op.BladeJoinsUsed);
            Assert.InRange(Invariance.Volume(op.Result), 256.30, 256.32);
        }
    }
}
