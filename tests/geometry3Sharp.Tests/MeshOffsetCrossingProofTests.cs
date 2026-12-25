using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The proof for large pieces in MeshOffset's check for missing surface (#3201, MeshOffsetCrossing.cs): it only saves patches. So the check with it must give the answer
    /// of the check without it, above all on results that lack surface: what the grid stepped over, and results damaged on purpose.
    /// </summary>
    public class MeshOffsetCrossingProofTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1) => DegenerateFamilies.Box(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1));

        static DMesh3 Together(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }

        static DMesh3 Union(DMesh3 a, DMesh3 b)
        {
            var u = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            Assert.True(u.Compute());
            return u.Result;
        }

        static DMesh3 Ball(double r, Vector3d c, int n)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = r, EdgeVertices = n };
            DMesh3 m = g.Generate().MakeDMesh();
            MeshTransforms.Translate(m, c);
            return m;
        }

        // d = 0.25 or -0.25
        static DMesh3 Shape(string name)
        {
            switch (name) {
                case "box": return Box(0, 0, 0, 2, 1.7, 1.5);
                case "ball": return Ball(1, Vector3d.Zero, 12);
                case "cavity": {        // (a ball-shaped hollow space in a box)
                    DMesh3 hole = Ball(0.6, new Vector3d(1, 1, 1), 5);
                    hole.ReverseOrientation();
                    return Together(Box(0, 0, 0, 2, 2, 2), hole);
                }
                case "wall": return Union(Box(0, 0, 0, 2, 2, 2), Box(1, 0.3, 0.8, 4, 1.8, 0.8 + 0.51));      // (0.01 more than twice the distance: a thin sheet inside)
                case "gap": return Union(Union(Box(0, 0, 0, 3, 1.5, 0.5), Box(0, 0, 0.3, 0.5, 1.5, 1.3)), Box(0, 0, 0.5 + 0.51, 3, 1.5, 1.5));      // (the same outside)
                case "ledge": return Union(Box(0, 0, 0, 3, 1.5, 0.5), Box(1.9, 0, 0.3, 3, 1.5, 1.3));
                case "two": return Together(Box(0, 0, 0, 1, 1, 1), Box(1.52, 0, 0, 2.5, 1, 1), Box(0, 1.8, 0, 1, 2.5, 1));
                case "star": {
                    DMesh3 m = Ball(1, Vector3d.Zero, 6);
                    var r = new Random(5);
                    foreach (int v in m.VertexIndices().ToArray()) m.SetVertex(v, m.GetVertex(v) * (0.7 + 0.6 * r.NextDouble()));
                    return m;
                }
            }
            throw new ArgumentException(name);
        }

        // the result as it is ("none"), or damaged
        static DMesh3 Damaged(DMesh3 result, string how, Random r)
        {
            var m = new DMesh3(result);
            int[] all = m.TriangleIndices().ToArray();
            Vector3d at = m.GetTriCentroid(all[r.Next(all.Length)]);
            var parts = new MeshConnectedComponents(m);
            switch (how) {
                case "none": break;
                case "hole": foreach (int t in all) if (m.GetTriCentroid(t).Distance(at) < 0.3) m.RemoveTriangle(t); break;
                case "one triangle less": m.RemoveTriangle(all[r.Next(all.Length)]); break;
                case "part lost": parts.FindConnectedT(); foreach (int t in parts.Components[r.Next(parts.Count)].Indices) m.RemoveTriangle(t); break;
                case "inside out": parts.FindConnectedT(); foreach (int t in parts.Components[r.Next(parts.Count)].Indices) m.ReverseTriOrientation(t); break;
                case "pit": foreach (int v in m.VertexIndices().ToArray()) if (m.GetVertex(v).Distance(at) < 0.25) m.SetVertex(v, 0.5 * m.GetVertex(v) + 0.5 * m.CachedBounds.Center); break;
                case "bump": foreach (int v in m.VertexIndices().ToArray()) if (m.GetVertex(v).Distance(at) < 0.2) m.SetVertex(v, m.GetVertex(v) + 0.075 * (m.GetVertex(v) - m.CachedBounds.Center).Normalized); break;     // (1.5 of the tolerance)
                case "pinched": foreach (int v in m.VertexIndices().ToArray()) if (m.GetVertex(v).Distance(at) < 0.4) m.SetVertex(v, at + 0.01 * (m.GetVertex(v) - at)); break;
                default: throw new ArgumentException(how);
            }
            return m;
        }

        sealed class Case { public DMesh3 Input, Result; public DMeshAABBTree3 Tree; public double[] Bounds; public double D, H, Tol; }

        static MeshOffset.Cover Cover(Case c, bool proof, bool parallel = false, long most = 1 << 25, double block = 512)
        {
            return MeshOffset.cover_offset(c.Input, c.Tree, c.Result, c.D, c.H, c.Tol, parallel, () => false, block: block, mostPatches: most,
                crossing: proof ? MeshOffset.crossing_proof(c.Tree, c.Result, c.Bounds, c.D, c.Tol) : null);
        }

        static Case Measured(DMesh3 input, DMesh3 result, double d, double h, double tol)
        {
            var c = new Case { Input = input, Result = result, D = d, H = h, Tol = tol, Tree = new DMeshAABBTree3(input, true), Bounds = new double[result.MaxTriangleID] };
            MeshOffset.band_deviation(input, c.Tree, result, d, tol, 4, true, out _, new List<int>(), 0, null, c.Bounds);
            return c;
        }

        static Case Offset(DMesh3 input, double d, double rel, double tol, string how = "none", int seed = 1)
        {
            var o = new MeshOffset(input, d) { RelativeCellSize = rel, BandTolerance = tol, CheckMissingSurface = false, RefineMissingSurface = false };
            Assert.True(o.Compute());
            return Measured(input, Damaged(o.Result, how, new Random(seed)), d, o.UsedCellSize, tol);
        }

        static void AssertSame(MeshOffset.Cover without, MeshOffset.Cover with)
        {
            Assert.Equal(without.Bound, with.Bound);
            Assert.Equal(without.Largest, with.Largest);
            Assert.Equal(without.Missing, with.Missing);
            Assert.Equal(without.Thin.Select(t => t.At), with.Thin.Select(t => t.At));
            // (a piece that is proven leaves no undecided point; the answer does not say that there were some)
            Assert.True(with.Open.Count <= without.Open.Count);
            Assert.True(with.Patches <= without.Patches);
        }

        public static IEnumerable<object[]> Shapes() =>
            from s in new[] { "box", "ball", "cavity", "wall", "gap", "ledge", "two", "star" } from d in new[] { 0.25, -0.25 } select new object[] { s, d };

        [Theory]
        [MemberData(nameof(Shapes))]
        public void SameAnswerAsPatchByPatch_AlsoOnDamagedResults(string shape, double d)
        {
            DMesh3 m = Shape(shape);
            int seed = 0;
            foreach (string how in new[] { "none", "hole", "one triangle less", "part lost", "inside out", "pit", "pinched", "bump" }) {
                Case c = Offset(m, d, how == "none" ? 0.25 : 0.4, how == "none" ? 0.03 : 0.05, how, ++seed);
                if (c.Result.TriangleCount == 0) continue;
                MeshOffset.Cover a = Cover(c, false), b = Cover(c, true);
                AssertSame(a, b);
                if (how == "hole" || how == "part lost") Assert.True(b.Bound > c.Tol);
            }
        }

        [Fact]
        public void LargePiecesAreProven_NotSearched()
        {
            foreach (string shape in new[] { "box" })
                foreach (double d in new[] { 0.25, -0.25 }) {
                    Case c = Offset(Shape(shape), d, 0.125, 0.015);
                    MeshOffset.Cover a = Cover(c, false), b = Cover(c, true);
                    AssertSame(a, b);
                    Assert.Equal(c.Tol, b.Bound);
                    Assert.True(2 * a.Patches > 3 * b.Patches, shape + d + " " + a.Patches + " " + b.Patches);
                }
        }

        // A plate, and as its result the box around it at the distance, with the certificate of a perfect result: what the proof says of a piece over the top face
        static MeshOffset.CrossingProof OverPlate(DMesh3 input, DMesh3 result, DMesh3 bad, double d = 0.25, double within = 0.05)
        {
            return new MeshOffset.CrossingProof(new DMeshAABBTree3(input, true), new DMeshAABBTree3(result, true), bad == null ? null : new DMeshAABBTree3(bad, true), d, within, within * 0.999);
        }
        static readonly Vector3d Up = Vector3d.AxisZ;
        static DMesh3 Plate() => Box(-5, -5, -1, 5, 5, 0);
        static DMesh3 Around() => Box(-5.25, -5.25, -1.25, 5.25, 5.25, 0.25);

        [Fact]
        public void Face_ProvenOnlyWhereTheResultCrosses()
        {
            MeshOffset.CrossingProof p = OverPlate(Plate(), Around(), null);
            Assert.True(p.Usable);
            Assert.True(p.Face(Vector3d.Zero, Up, 3, 0));
            Assert.True(p.Face(new Vector3d(1, 2, 0), Up, 1e-3, 0));
            Assert.False(p.Face(Vector3d.Zero, Up, 3, 0.05));       // (an error as large as the room)
            // no result there, a result with both of its sheets there, and one a little too far away
            Assert.False(OverPlate(Plate(), Box(6, 6, 0, 7, 7, 0.25), null).Face(Vector3d.Zero, Up, 3, 0));
            Assert.False(OverPlate(Plate(), Box(-5, -5, 0.24, 5, 5, 0.26), null).Face(Vector3d.Zero, Up, 3, 0));
            Assert.False(OverPlate(Plate(), Box(-5, -5, -1, 5, 5, 0.31), null).Face(Vector3d.Zero, Up, 3, 0));
            Assert.False(OverPlate(Plate(), Box(-5, -5, -1, 5, 5, 0.19), null).Face(Vector3d.Zero, Up, 3, 0));
            // the crossings beyond the piece do not count
            Assert.True(OverPlate(Plate(), Together(Around(), Box(-1, -1, 1, 1, 1, 2)), null).Face(Vector3d.Zero, Up, 3, 0));
        }

        [Fact]
        public void Face_NotProven_WhereAnUncertifiedTriangleIsNear()
        {
            // a pit beside the middle: the middle alone crosses the result
            DMesh3 pit = Box(1, 1, -0.5, 2, 2, 0.4), result = new ExactBooleanOf(Around(), pit).Result;
            var bad = new DMesh3();
            foreach (int t in pit.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                pit.GetTriVertices(t, ref a, ref b, ref c);
                bad.AppendTriangle(bad.AppendVertex(a), bad.AppendVertex(b), bad.AppendVertex(c));
            }
            MeshOffset.CrossingProof p = OverPlate(Plate(), result, bad);
            Assert.False(p.Face(Vector3d.Zero, Up, 3, 0));
            Assert.True(p.Face(Vector3d.Zero, Up, 0.9, 0));
        }

        sealed class ExactBooleanOf
        {
            public readonly DMesh3 Result;
            public ExactBooleanOf(DMesh3 a, DMesh3 b)
            {
                var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference);
                Assert.True(op.Compute());
                Result = op.Result;
            }
        }

        [Theory]
        [InlineData(0.26, false)]       // (nearer than the distance plus the band: the result need not pass between)
        [InlineData(0.29, false)]
        [InlineData(0.31, true)]
        public void Face_NotProven_WhereTheInputIsAboveTheRim(double z, bool proven)
        {
            MeshOffset.CrossingProof p = OverPlate(Together(Plate(), Box(1, -5, z, 5, 5, 3)), Around(), null);
            Assert.False(p.Face(Vector3d.Zero, Up, 3, 0));
            Assert.True(p.Face(Vector3d.Zero, Up, 0.5, 0));
            // (over all of it once it is out of reach: 0.25 + 0.05 + 0.25 above the face)
            Assert.True(OverPlate(Together(Plate(), Box(1, -5, z + 0.3, 5, 5, 3)), Around(), null).Face(Vector3d.Zero, Up, 0.5, 0));
            Assert.Equal(proven, OverPlate(Together(Plate(), Box(1, -5, z + 0.3, 5, 5, 3)), Around(), null).Face(new Vector3d(2, 0, 0), Up, 1e-3, 0));
        }

        [Fact]
        public void EdgeAndVertex_ProvenOnlyWhereTheResultCrosses()
        {
            // a convex edge and a corner, and a round result: the box's own offset
            DMesh3 m = Box(0, 0, 0, 1, 1, 1);
            var o = new MeshOffset(m, 0.25) { CellSize = 0.02, BandTolerance = 0.01 };
            Assert.True(o.Compute());
            Assert.True(o.BandCertified);
            MeshOffset.CrossingProof p = OverPlate(m, o.Result, null, 0.25, 0.0101), none = OverPlate(m, Box(5, 5, 5, 6, 6, 6), null, 0.25, 0.0101);
            Vector3d x = Vector3d.AxisX, y = Vector3d.AxisY, z = Vector3d.AxisZ, at = new Vector3d(0.5, 1, 1), corner = new Vector3d(1, 1, 1), m3 = (x + y + z).Normalized;
            Assert.True(p.Edge(at, x, 0.4, y, z, Math.PI / 2, 0));
            Assert.False(none.Edge(at, x, 0.4, y, z, Math.PI / 2, 0));
            Assert.True(p.Vertex(corner, m3, 0.5));
            Assert.False(none.Vertex(corner, m3, 0.5));
            // directions that run into the box: its other faces are nearer than the distance there
            Assert.False(p.Edge(at, x, 0.4, y, (z - 0.5 * y).Normalized, Math.Acos((z - 0.5 * y).Normalized.y), 0));
            Assert.False(p.Vertex(corner, m3, 1.0));
            // a part of the input inside the arc, clear of both of its ends
            Vector3d q = new Vector3d(0.5, 1 + 0.19, 1 + 0.19);
            MeshOffset.CrossingProof blocked = OverPlate(Together(m, Box(q.x - 0.01, q.y - 0.01, q.z - 0.01, q.x + 0.01, q.y + 0.01, q.z + 0.01)), o.Result, null, 0.25, 0.0101);
            Assert.False(blocked.Edge(at, x, 0.4, y, z, Math.PI / 2, 0));
        }

        // the edge of a thin blade: a part of the input before the edge that both ends of the wide arc miss
        [Fact]
        public void Edge_NotProven_WhereTheInputIsInsideTheArc()
        {
            DMesh3 blade = Box(-5, -5, -0.001, 5, 0, 0.001), result = Box(-6, -6, -1, 6, 0.25, 1), dot = Box(-0.01, 0.09, -0.01, 0.01, 0.1, 0.01);
            double half = 0.45 * Math.PI;
            Vector3d a = new Vector3d(0, Math.Cos(half), -Math.Sin(half)), b = new Vector3d(0, Math.Cos(half), Math.Sin(half));
            Func<DMesh3, bool> proven = (input) => new MeshOffset.CrossingProof(new DMeshAABBTree3(input, true), new DMeshAABBTree3(result, true), null, 0.25, 0.05, 0.02)
                .Edge(Vector3d.Zero, Vector3d.AxisX, 0.1, a, b, 2 * half, 0);
            Assert.True(proven(blade));
            Assert.False(proven(Together(blade, dot)));
        }

        [Fact]
        public void NoRoom_NoProof()
        {
            DMesh3 m = Plate();
            var t = new DMeshAABBTree3(m, true);
            Assert.False(new MeshOffset.CrossingProof(t, t, null, 0.25, 0.05, 0.05).Usable);
            Assert.False(new MeshOffset.CrossingProof(t, t, null, 0.05, 0.05, 0.04).Usable);
        }

        [Fact]
        public void SegmentParity_CountsOnlyTheSegment()
        {
            var t = new DMeshAABBTree3(Together(Box(0, 0, 0, 1, 1, 1), Box(0, 0, 2, 1, 1, 3)), true);
            Vector3d p = new Vector3d(0.5, 0.5, -1);        // (on the diagonals of the faces: a crossing of two triangles' common edge counts once)
            foreach (var (length, parity) in new[] { (0.5, 0), (1.5, 1), (2.5, 0), (3.5, 1), (9.0, 0) })
                Assert.Equal(parity, t.SegmentParity(p, Vector3d.AxisZ, length));
            // a crossing nearly in the plane of a face: not decided
            Assert.Equal(-1, t.SegmentParity(new Vector3d(0.2, -1e-7, 0.5), new Vector3d(1, 1e-6, 0).Normalized, 0.5));
            Assert.Equal(1, t.SegmentParity(new Vector3d(-0.5, 0.5, 0.5), new Vector3d(1, 1e-6, 0).Normalized, 1));
            var r = new Random(3);
            var ball = new DMeshAABBTree3(Ball(1, Vector3d.Zero, 9), true);
            for (int i = 0; i < 500; ++i) {
                Vector3d a = 2.4 * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5), b = 2.4 * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5);
                int n = ball.SegmentParity(a, (b - a).Normalized, a.Distance(b));
                if (n >= 0) Assert.Equal(ball.IsInside(a) != ball.IsInside(b), n == 1);
            }
        }

        [Fact]
        public void Serial_Parallel_AndTheLimit_GiveTheSame()
        {
            Case c = Offset(Shape("wall"), -0.25, 0.0625, 0.0078, "pit");
            MeshOffset.Cover s = Cover(c, true), p = Cover(c, true, parallel: true), old = Cover(c, false, parallel: true);
            AssertSame(old, p);
            Assert.True(p.Missing.Count > 0);
            foreach (long most in new[] { 1L << 25, 0L }) {
                s = Cover(c, true, false, most, 32); p = Cover(c, true, true, most, 32);      // (small blocks, so that there are several turns)
                AssertSame(s, p);
                Assert.Equal(s.Patches, p.Patches);
                Assert.Equal(s.CappedBlocks, p.CappedBlocks);
                Assert.Equal(s.Open, p.Open);
            }
        }

        // finer cells around the triangles that are not certified: the bounds of the first result are not those of the second
        [Fact]
        public void Compute_TheSameWithAndWithout_WhenTheBandWasRefined()
        {
            DMesh3 m = Box(-1.5, -1.5, -1.5, 1.5, 1.5, 1.5);
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 53));
            foreach (double tol in new[] { 0.09, 0.05 }) {
                MeshOffset run(bool proof)
                {
                    var o = new MeshOffset(m, -0.4) { RefineMissingSurface = false, RefineUncertified = true, UseCrossingProof = proof, BandTolerance = tol * 0.4 };
                    Assert.True(o.Compute());
                    return o;
                }
                MeshOffset a = run(false), b = run(true);
                Assert.True(b.RefineRounds > 0);
                Assert.Equal("", Invariance.Difference(a.Result, b.Result));
                Assert.Equal(a.SurfaceComplete, b.SurfaceComplete);
                Assert.Equal(a.MissingBound, b.MissingBound);
                Assert.Equal(a.MissingPoints, b.MissingPoints);
            }
        }

        [Theory]
        [InlineData("box", 0.25)]
        [InlineData("wall", -0.25)]
        [InlineData("star", 0.25)]
        public void Compute_TheSameWithAndWithout_InExactFrames(string shape, double d)
        {
            MeshOffset run(Similarity s, bool proof, bool refineBand = false)
            {
                var o = new MeshOffset(Invariance.Transformed(Shape(shape), s), d * s.Scale) { RelativeCellSize = 0.35, RefineMissingSurface = false, UseCrossingProof = proof, RefineUncertified = refineBand };
                Assert.True(o.Compute());
                return o;
            }
            foreach (bool refineBand in new[] { false, true })
                foreach (Similarity s in refineBand ? new[] { Similarity.Identity } : Similarity.All()) {
                    MeshOffset a = run(s, false, refineBand), b = run(s, true, refineBand);
                    Assert.Equal("", Invariance.Difference(a.Result, b.Result));
                    Assert.Equal(a.SurfaceComplete, b.SurfaceComplete);
                    Assert.Equal(a.MissingPoints, b.MissingPoints);
                    Assert.Equal(a.MissingBound, b.MissingBound);
                    Assert.Equal(a.MissingThinPoints, b.MissingThinPoints);
                    if (s != Similarity.Identity && !s.IsExact) continue;
                    if (!refineBand) Assert.True(a.OffsetPointsChecked > b.OffsetPointsChecked);
                    MeshOffset one = run(Similarity.Identity, true, refineBand);
                    Assert.Equal(one.OffsetPointsChecked, b.OffsetPointsChecked);
                    Assert.Equal(one.MissingBound * s.Scale, b.MissingBound);
                }
        }
    }
}
