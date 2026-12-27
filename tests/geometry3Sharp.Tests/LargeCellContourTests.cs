using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// LargeCellContour (#3201): the offset surface on a grid with cells of one to four times the size, its certificate and its check for missing surface. The option of MeshOffset that uses it
    /// comes after it; here the parts are called one after the other.
    /// </summary>
    [Collection("LargeCellContour switches")]     // (its statics)
    public class LargeCellContourTests
    {
        const double Ad = 0.1, H = 0.025, Tol = 0.5 * H;

        sealed class Made
        {
            public DMesh3 Input; public LargeCellContour Maker; public LargeCellContour.SlabAABBTree Tree; public LargeCellContour.Stage Stage; public double D, H;
            public DMesh3 Mesh { get { return Stage.Mesh; } }
            public bool Certified { get { return Stage.Uncertified == 0 && Stage.Deviation <= 0.5 * H; } }
            public bool Complete { get { return Stage.Cover.Bound <= 0.5 * H; } }
        }

        // (the grid as MeshOffset makes it: the box of the input, the offset and two cells, shifted by a part of a cell)
        static Made Make(DMesh3 m, double d, double h = H, bool parallel = true, Action<LargeCellContour> set = null, LargeCellContour maker = null)
        {
            maker = maker ?? new LargeCellContour();
            maker.UseParallel = parallel;
            set?.Invoke(maker);
            var made = new Made { Input = m, Maker = maker, Tree = new LargeCellContour.SlabAABBTree(m, true), D = d, H = h };
            AxisAlignedBox3d box = m.CachedBounds;
            Vector3d margin = (Math.Max(d, 0) + 2 * h) * Vector3d.One, origin = box.Min - margin - h * new Vector3d(0.3719, 0.1931, 0.4507), size = (box.Max + margin - origin) / h;
            Action<string> phase = name => { };
            made.Stage = maker.ContourStage(m, made.Tree, d, h, origin, (int)Math.Ceiling(size.x) + 1, (int)Math.Ceiling(size.y) + 1, (int)Math.Ceiling(size.z) + 1, 0.5 * h, 0.5 * h, phase);
            if (made.Stage != null) {
                Assert.True(maker.CertifyStage(made.Stage, m, made.Tree, d, 0.5 * h, 0.5 * h, phase));
                Assert.True(maker.CheckStage(made.Stage, m, made.Tree, d, h, 0.5 * h, phase));
            }
            return made;
        }

        static DMesh3 Box(Vector3d min, Vector3d max)
        {
            return new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)) }.Generate().MakeDMesh();
        }

        static DMesh3 Turned(DMesh3 m, double degrees = 25)
        {
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, degrees));
            return m;
        }

        // a block with a plate that is 2 |d| + cells cells thick: inwards a sheet of that many cells is left of the plate
        static DMesh3 BlockWithPlate(double cells)
        {
            double half = Ad + 0.5 * cells * H;
            var u = new ExactMeshBoolean(Box(Vector3d.Zero, 1.4 * Vector3d.One), Box(new Vector3d(1.2, 0.4, 0.7 - half), new Vector3d(2.3, 1, 0.7 + half)), ExactMeshBoolean.Operations.Union);
            Assert.True(u.Compute());
            return Turned(u.Result);
        }

        // a ball with waves on a thin plate, turned: cells of several sizes, saddles, long triangles
        static DMesh3 WavyBallOnPlate()
        {
            var ball = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 14 }.Generate().MakeDMesh();
            foreach (int v in ball.VertexIndices()) { Vector3d p = ball.GetVertex(v); ball.SetVertex(v, (1 + 0.12 * Math.Sin(7 * p.x) * Math.Cos(6 * p.y)) * p); }
            DMesh3 m = Box(new Vector3d(-3, -2, -2.4), new Vector3d(3, 2, -1.6));
            MeshEditor.Append(m, ball);
            return Turned(m);
        }

        static void AssertClean(Made o)
        {
            Assert.True(o.Maker.SelfIntersectionFree && o.Maker.NonManifoldTriangles == 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Mesh, checkSelfIntersections: true) ?? "");
        }

        // the farthest that points of the result are off the distance, by a search over all triangles of the input (nothing of the certificate); the side by the winding number
        static double WorstDeviation(Made o, int each)
        {
            double worst = 0;
            foreach (int t in o.Mesh.TriangleIndices()) {
                if (t % each != 0) continue;
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                o.Mesh.GetTriVertices(t, ref a, ref b, ref c);
                foreach (Vector3d p in new[] { a, 0.5 * (a + b), 0.5 * (b + c), (a + b + c) / 3 }) {
                    double sq = double.MaxValue;
                    foreach (int k in o.Input.TriangleIndices()) {
                        Vector3d x = Vector3d.Zero, y = Vector3d.Zero, z = Vector3d.Zero;
                        o.Input.GetTriVertices(k, ref x, ref y, ref z);
                        sq = Math.Min(sq, new DistPoint3Triangle3(p, new Triangle3d(x, y, z)).GetSquared());
                    }
                    worst = Math.Max(worst, Math.Abs(Math.Sqrt(sq) - Math.Abs(o.D)));
                    Assert.Equal(o.D < 0, o.Input.WindingNumber(p) > 0.5);
                }
            }
            return worst;
        }

        [Theory]
        [InlineData(Ad)] [InlineData(-Ad)]
        public void FlatParts_GetLargerCells_AndACertificateThatHolds(double d)
        {
            Made o = Make(BlockWithPlate(4), d);
            AssertClean(o);
            Assert.True(o.Certified && o.Complete, $"{o.Stage.Uncertified} uncertified, deviation {o.Stage.Deviation / H} cells, bound {o.Stage.Cover.Bound / H} cells");
            Assert.InRange(WorstDeviation(o, 7), 0, o.Stage.Deviation * (1 + 1e-9));
            var one = new MeshOffset(o.Input, d) { RelativeCellSize = 0.25 };
            Assert.True(one.Compute() && one.BandCertified);
            Assert.True(o.Stage.Grid.ByLevel[2].Count > 0 && o.Maker.CellShare < 0.7, $"{o.Maker.CellShare}");
            Assert.True(1.5 * o.Mesh.TriangleCount < one.Result.TriangleCount, $"{o.Mesh.TriangleCount} of {one.Result.TriangleCount}");
            Assert.Equal(Invariance.Volume(one.Result), Invariance.Volume(o.Mesh), 2);
        }

        [Theory]
        [InlineData(0.15)] [InlineData(-0.12)]
        public void CurvedParts_AreWithinTheBand(double d)
        {
            Made o = Make(WavyBallOnPlate(), d, 0.5 * Math.Abs(d));
            AssertClean(o);
            Assert.InRange(o.Maker.CellShare, 0.01, 0.99);
            Assert.True(o.Stage.Grid.ByLevel[0].Count > 0);
            // (the triangles that are not certified are named one by one)
            Assert.Equal(o.Stage.Uncertified, o.Stage.Bad.Count);
            var bad = new HashSet<int>(o.Stage.Bad);
            double tol = 0.25 * Math.Abs(d);
            foreach (int t in o.Mesh.TriangleIndices())
                Assert.Equal(!bad.Contains(t), o.Stage.PerTriangle[t] <= tol);
            if (bad.Count == 0) Assert.InRange(WorstDeviation(o, 97), 0, tol);
        }

        // what the grid cannot hold is found missing, whether the pieces are proven at once from the certificate or one by one
        [Theory]
        [InlineData(0.2)] [InlineData(0.4)]
        public void AThinSheet_IsNamedMissing(double cells)
        {
            Made o = Make(BlockWithPlate(cells), -Ad);
            Assert.True(o.Certified);
            Assert.False(o.Complete);
            Assert.NotEmpty(o.Stage.Cover.Missing);
            AssertCheckAgrees(o);
        }

        static void AssertCheckAgrees(Made o)
        {
            MeshOffset.Cover oneByOne = MeshOffset.cover_offset(o.Input, new DMeshAABBTree3(o.Input, true), o.Mesh, o.D, o.H, 0.5 * o.H, true, () => false);
            Assert.Equal(oneByOne.Bound <= 0.5 * o.H, o.Complete);
            Assert.InRange(o.Stage.Cover.Largest, 0.9 * oneByOne.Largest, 1.1 * oneByOne.Largest + 1e-9);
        }

        // a part of the result is taken away: the certificate of what is left still holds, and the check, which builds on it, has to see the gap
        [Theory]
        [InlineData(Ad)] [InlineData(-Ad)]
        public void APartTakenAway_IsFound(double d)
        {
            DMesh3 m = Box(Vector3d.Zero, Vector3d.One);
            MeshEditor.Append(m, Box(new Vector3d(1.6, 0, 0), new Vector3d(2.1, 0.5, 0.5)));
            Made o = Make(Turned(m), d);
            Assert.True(o.Certified && o.Complete);
            AssertCheckAgrees(o);
            var parts = new MeshConnectedComponents(o.Mesh);
            parts.FindConnectedT();
            Assert.Equal(2, parts.Count);
            MeshEditor.RemoveTriangles(o.Mesh, parts.Components.OrderBy(c => c.Indices.Length).First().Indices);
            Assert.True(o.Maker.CheckStage(o.Stage, m, o.Tree, d, H, Tol, name => { }));
            Assert.False(o.Complete);
            Assert.InRange(o.Stage.Cover.Largest, 0.5, 3);
            AssertCheckAgrees(o);
        }

        [Fact]
        public void AMovedVertex_LosesTheCertificate()
        {
            Made o = Make(BlockWithPlate(4), Ad);
            Assert.True(o.Certified);
            var normals = new MeshNormals(o.Mesh);
            normals.Compute();
            foreach (int v in new[] { 0, o.Mesh.MaxVertexID / 2, o.Mesh.MaxVertexID - 1 }) {
                Vector3d p = o.Mesh.GetVertex(v), up = normals[v];
                o.Mesh.SetVertex(v, p + 1.5 * H * up);
                o.Stage.Bad.Clear();
                Assert.True(o.Maker.CertifyStage(o.Stage, o.Input, o.Tree, o.D, Tol, Tol, name => { }));
                Assert.True(o.Stage.Uncertified > 0);
                Assert.Contains(o.Stage.Bad, t => { Index3i i = o.Mesh.GetTriangle(t); return i.a == v || i.b == v || i.c == v; });
                o.Mesh.SetVertex(v, p);
            }
        }

        [Theory]
        [InlineData(4, Ad)] [InlineData(0.4, -Ad)]
        public void EveryRun_GivesTheSame(double cells, double d)
        {
            DMesh3 m = BlockWithPlate(cells);
            Made o = Make(m, d);
            foreach (Made other in new[] { Make(m, d, parallel: false), Make(m, d), Make(m, d, maker: o.Maker) }) {
                Assert.Equal("", Invariance.Difference(o.Mesh, other.Mesh));
                Assert.Equal((o.Stage.Deviation, o.Stage.Uncertified, o.Stage.Cover.Bound, o.Stage.Cover.Patches), (other.Stage.Deviation, other.Stage.Uncertified, other.Stage.Cover.Bound, other.Stage.Cover.Patches));
            }
        }

        // (sizes near 1 at the origin, where MeshOffset brings its input before it makes a grid: the margins for rounding are absolute there)
        [Theory]
        [InlineData(1, 0)] [InlineData(1, 70)] [InlineData(0.7, 110)] [InlineData(1.9, 200)] [InlineData(4, 25)]
        public void EveryFrame_IsCertified(double scale, double degrees)
        {
            DMesh3 m = Turned(BlockWithPlate(4), degrees);
            MeshTransforms.Scale(m, scale);
            foreach (int side in new[] { -1, 1 }) {
                Made o = Make(m, side * scale * Ad, scale * H);
                AssertClean(o);
                Assert.True(o.Certified && o.Complete, $"{o.Stage.Uncertified} uncertified, bound {o.Stage.Cover.Bound / o.H} cells");
            }
        }

        // what a large cell states of a triangle anywhere in it (section 2 of the note), asked of many small triangles, not only of those of the mesh: never less than measured.
        // Beyond EtaMax from its plane it states nothing
        [Theory]
        [InlineData(0, Ad)] [InlineData(0, -Ad)] [InlineData(1, Ad)] [InlineData(1, -Ad)] [InlineData(2, Ad)] [InlineData(2, -Ad)] [InlineData(3, Ad)] [InlineData(3, -Ad)]
        public void WhatALargeCellStates_HoldsEverywhereInIt(int shape, double d)
        {
            DMesh3 m = shape == 0 ? WavyBallOnPlate() : shape == 1 ? BlockWithPlate(0.4) : shape == 2 ? BlockWithPlate(4) : Ball();
            Made o = Make(m, d, shape == 0 ? 0.5 * Ad : H);
            var random = new Random(5);
            Func<double, double, double> between = (a, b) => a + (b - a) * random.NextDouble();
            var scratch = new LargeCellContour.BandCertScratch();
            int stated = 0, beyond = 0;
            double most = double.MinValue;
            foreach (LargeCellContour.OctreeLeaf leaf in o.Stage.Grid.ByLevel.Skip(1).SelectMany(l => l.Values).Where(l => l.Kind == LargeCellContour.LeafKind.Certified && l.SlabValidForCert)
                .OrderBy(l => LargeCellContour.OctreeKey.Pack(l.Level, l.I, l.J, l.L)).Take(1500)) {
                AxisAlignedBox3d box = o.Stage.Grid.CellBox(leaf.Level, leaf.I, leaf.J, leaf.L);
                var meta = new LargeCellContour.TriCertMeta { L0 = leaf, LeafCount = 1 };
                for (int i = 0; i < 30; ++i) {
                    // (at a height of up to 1.5 EtaMax over the plane, often at the side of the cell)
                    Vector3d p = Vector3d.Zero;
                    for (int k = 0; k < 3; ++k) p[k] = MathUtil.Clamp(between(box.Min[k] - 0.2 * box.Width, box.Max[k] + 0.2 * box.Width), box.Min[k], box.Max[k]);
                    p += (leaf.PlaneAlpha + between(-1.5, 1.5) * leaf.EtaMax - leaf.PlaneN.Dot(p)) * leaf.PlaneN;
                    if (!box.Contains(p)) continue;
                    double off = Math.Abs(leaf.PlaneN.Dot(p) - leaf.PlaneAlpha), dev;
                    Vector3d q = p, r = p;
                    bool ok = o.Maker.TryCertifyTriangleBySlabs(ref meta, ref p, ref q, ref r, 100, 0, scratch, out dev);
                    Assert.Equal(off <= leaf.EtaMax, ok);
                    if (!ok) { ++beyond; continue; }
                    ++stated;
                    double u = Math.Sqrt(MeshQueries.TriDistanceSqr(m, o.Tree.FindNearestTriangle(p), p)), sd = o.Tree.IsInside(p) ? -u : u;
                    Assert.True(Math.Abs(sd - d) <= dev + 1e-12, $"stated {dev}, measured {Math.Abs(sd - d)}, plane {off} away");
                    most = Math.Max(most, (Math.Abs(sd - d) - off) / H);
                }
            }
            Assert.True(stated > 300 && beyond > 100, $"{stated} {beyond}");
            Assert.True(shape < 3 || most > 0.01, $"{most}");      // (over a surface that is not flat the distance from the plane alone would be too little)
        }

        static DMesh3 Ball()
        {
            return Turned(new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 14 }.Generate().MakeDMesh());
        }

        static DMesh3 ThinPlate(double degrees) { return Turned(Box(new Vector3d(-1.5, -1.2, -0.01), new Vector3d(1.5, 1.2, 0.01)), degrees); }

        // cells larger than MeshOffset allows: polygons are missing, and a mesh with holes is not given out
        [Fact]
        public void TooLargeCells_GiveNoMesh_InsteadOfOneWithHoles()
        {
            Assert.Null(Make(ThinPlate(25), Ad, 0.7 * Ad).Stage);
        }

        // a plate so thin that a large cell reaches through it to the offset of its other side (condition 4 of section 2)
        [Theory]
        [InlineData(0)] [InlineData(25)] [InlineData(70)]
        public void AThinPlate_HasBothSides_AlsoWhereACellReachesThroughIt(double degrees)
        {
            Made o = Make(ThinPlate(degrees), Ad, 0.5 * Ad);
            AssertClean(o);
            Assert.True(o.Stage.Grid.ByLevel.Skip(1).Any(l => l.Count > 0));
            Assert.True(o.Certified && o.Complete, $"{o.Stage.Uncertified} uncertified, bound {o.Stage.Cover.Bound / o.H} cells");
        }

        // the large cells of a turned thin plate: with the proof of ClearPart more of them inside, so fewer triangles (outside its long triangles block none)
        [Theory]
        [InlineData(0.3, 1)] [InlineData(-0.12, 1.2)]
        public void ClearParts_GiveMoreLargeCells(double d, double fewer)
        {
            DMesh3 m = Turned(Box(new Vector3d(-3, -2, -0.3), new Vector3d(3, 2, 0.3)));
            Made now = Make(m, d, 0.25 * Math.Abs(d)), before;
            LargeCellContour.ProveClearParts = false;
            try { before = Make(m, d, 0.25 * Math.Abs(d)); } finally { LargeCellContour.ProveClearParts = true; }
            Assert.True(now.Certified && now.Complete);
            AssertClean(now);
            AssertClean(before);      // (inwards it has two triangles off by 0.51 cells, which MeshOffset repairs)
            Assert.True(fewer * now.Mesh.TriangleCount <= before.Mesh.TriangleCount, $"{now.Mesh.TriangleCount}, before {before.Mesh.TriangleCount}");
        }

        [Fact]
        public void TooFewLargerCells_GiveNoMesh()
        {
            DMesh3 m = BlockWithPlate(4);
            double share = Make(m, Ad).Maker.CellShare;
            Assert.Null(Make(m, Ad, set: c => c.MaxCellShare = 0.99 * share).Stage);
            Assert.NotNull(Make(m, Ad, set: c => c.MaxCellShare = 1.01 * share).Stage);
        }

        [Fact]
        public void TooManyNodes_GiveNoMesh()
        {
            Assert.Null(Make(BlockWithPlate(4), Ad, set: c => c.MaxStoredNodes = 1000).Stage);
        }

        [Fact]
        public void Cancelled_GivesNoMesh()
        {
            DMesh3 m = BlockWithPlate(4);
            int all = 0;
            Assert.NotNull(Make(m, Ad, parallel: false, set: c => c.CancelF = () => { ++all; return false; }).Stage);
            var tree = new LargeCellContour.SlabAABBTree(m, true);
            foreach (int stop in new[] { 0, 1, all / 8, all / 4 }) {
                int asked = 0;
                var maker = new LargeCellContour { UseParallel = false, CancelF = () => asked++ >= stop };
                Assert.Null(maker.ContourStage(m, tree, Ad, H, m.CachedBounds.Min - (Ad + 2.4 * H) * Vector3d.One, 120, 120, 120, Tol, Tol, name => { }));
            }
        }

        // the quads are worked out ahead on several threads: the mesh and its ids must be those of the way one by one
        [Theory]
        [InlineData(0.15)] [InlineData(-0.12)]
        public void PlannedQuads_GiveTheMeshOfTheOnesMadeOneByOne(double d)
        {
            DMesh3 m = WavyBallOnPlate();
            Made serial = Make(m, d, 0.5 * Math.Abs(d), parallel: false);
            Assert.True(serial.Mesh.TriangleCount > 4 * LargeCellContour.PlanLeast, serial.Mesh.TriangleCount + " triangles");
            int leastBefore = LargeCellContour.PlanLeast, batchBefore = LargeCellContour.PlanBatch;
            try {
                foreach (int batch in new[] { 0, batchBefore, 1000, 4097 }) {
                    LargeCellContour.PlanLeast = batch == 0 ? int.MaxValue : leastBefore;      // (0: none is planned)
                    LargeCellContour.PlanBatch = batch == 0 ? batchBefore : batch;
                    Made planned = Make(m, d, 0.5 * Math.Abs(d));
                    Assert.Equal("", Invariance.Difference(serial.Mesh, planned.Mesh));
                    Assert.Equal(serial.Stage.Deviation, planned.Stage.Deviation);
                }
            } finally { LargeCellContour.PlanLeast = leastBefore; LargeCellContour.PlanBatch = batchBefore; }
        }

        // Triangles below the area floor go away in place, also where the surface cuts only a corner of a large cell, so that the vertex of the cell has nowhere to go but inwards
        [Fact]
        public void Needles_AreRemovedInPlace()
        {
            int found = 0;
            double before = LargeCellContour.AreaFloorFactor;
            LargeCellContour.AreaFloorFactor = 1e4;
            try {
                for (int k = 0; k < 12; ++k) {
                    Made o = Make(Turned(Box(new Vector3d(-3, -2, -0.3), new Vector3d(3, 2, 0.3)), 20 + 5 * k), 0.2, 0.05);
                    if (o.Maker.NeedlesFound == 0) continue;
                    ++found;
                    Assert.True(o.Maker.NeedlesRemoved, k + ": " + o.Maker.NeedlesFound + " needles stay");
                    Assert.True(o.Certified && o.Complete);
                    AssertClean(o);
                }
            } finally { LargeCellContour.AreaFloorFactor = before; }
            Assert.True(found >= 3, found + " cases with needles");
        }

        // --- a later contour, with small cells around some places, joined with the first (LargeCellContour.SmallerStage) ---

        // the first contour of a block after the given vertices were moved, and the one with small cells around a point of its top
        static Made Later(Func<Vector3d, Vector3d> move, out LargeCellContour.Stage later, out double[] known, out Vector3d at)
        {
            Made o = Make(Box(Vector3d.Zero, new Vector3d(2, 2, 0.6)), Ad);
            foreach (int v in o.Mesh.VertexIndices().ToList()) o.Mesh.SetVertex(v, move(o.Mesh.GetVertex(v)));
            o.Stage.Bad.Clear();
            Assert.True(o.Maker.CertifyStage(o.Stage, o.Input, o.Tree, o.D, Tol, Tol, name => { }));
            at = new Vector3d(1, 1, 0.6 + Ad);
            Vector3d origin = o.Stage.Grid.Origin, c = (at - origin) / H;
            o.Maker.KeepSmall(new List<Vector3i> { new Vector3i((int)c.x, (int)c.y, (int)c.z) }, 4);
            later = o.Maker.SmallerStage(o.Stage, o.Input, o.Tree, o.D, H, Tol, origin, out known, new HashSet<Vector3i>(), name => { });
            return o;
        }

        [Fact]
        public void ALaterContour_IsJoinedWithTheFirst()
        {
            LargeCellContour.Stage later; double[] known; Vector3d at;
            Made o = Later(p => p, out later, out known, out at);
            Assert.NotNull(later);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(later.Mesh, checkSelfIntersections: true) ?? "");
            Assert.True(later.Mesh.TriangleCount > o.Mesh.TriangleCount);
            Assert.Contains(later.Mesh.TriangleIndices(), t => known[t] >= 0);
            Assert.Contains(later.Mesh.TriangleIndices(), t => known[t] < 0);
        }

        // a triangle of the first contour without a certificate is measured again in the later one, also where it stays
        [Fact]
        public void ALaterContour_TakesOverOnlyCertifiedTriangles()
        {
            LargeCellContour.Stage later; double[] known; Vector3d at;
            Func<Vector3d, bool> corner = p => p.x > 1.8 && p.y > 1.8 && p.z > 0.3;
            Made o = Later(p => corner(p) ? p + 1.5 * H * Vector3d.One : p, out later, out known, out at);
            Assert.NotNull(later);
            Assert.True(o.Stage.Bad.Count > 0 && o.Stage.Bad.Count == o.Stage.Uncertified);
            var bad = new HashSet<Vector3d>(o.Stage.Bad.Select(t => o.Mesh.GetTriCentroid(t)));
            double[] whole = MeshOffset.known_deviations(o.Stage, later.Mesh, o.Stage.Grid.Origin, H, new HashSet<Vector3i>());
            int stays = 0;
            foreach (int t in later.Mesh.TriangleIndices()) {
                if (!bad.Contains(later.Mesh.GetTriCentroid(t))) continue;
                ++stays;
                Assert.True(known[t] < 0 && whole[t] < 0, $"{known[t]} {whole[t]}");
            }
            Assert.Equal(bad.Count, stays);
            Assert.Contains(later.Mesh.TriangleIndices(), t => known[t] >= 0 && whole[t] >= 0);
        }

        // the first contour moved around the seam, so the two do not fit there: more is made new, or there is no mesh, but never one that is open
        [Theory]
        [InlineData(0.05)] [InlineData(0.4)]
        public void ALaterContour_ThatDoesNotFit_IsNeverLeftOpen(double cells)
        {
            LargeCellContour.Stage later; double[] known; Vector3d at;
            Later(p => p.z > 0.6 && Math.Max(Math.Abs(p.x - 1), Math.Abs(p.y - 1)) < 0.75 ? p + cells * H * Vector3d.AxisZ : p, out later, out known, out at);
            if (later != null) Assert.Equal("", MeshRobustRepair.NotCleanReason(later.Mesh, checkSelfIntersections: true) ?? "");
        }

        // a vertex of the first contour far beside the part that is made new, pulled below its other side, and those around it lifted: its triangles go down through the new part
        [Fact]
        public void ALaterContour_ThatCrossesTheFirst_IsNotTaken()
        {
            LargeCellContour.Stage later; double[] known; Vector3d at, pulled = Vector3d.Zero;
            Later(p => {
                if (p.z < 0.6 || p.Distance(new Vector3d(1.75, 1, 0.6 + Ad)) > 0.25) return p;
                if (pulled == Vector3d.Zero && Math.Abs(p.x - 1.75) < 0.08 && Math.Abs(p.y - 1) < 0.08) { pulled = p; return new Vector3d(0.25, 1.013, p.z - 0.06); }
                return p + 0.06 * Vector3d.AxisZ;
            }, out later, out known, out at);
            Assert.NotEqual(Vector3d.Zero, pulled);
            Assert.Null(later);
        }
    }
}
