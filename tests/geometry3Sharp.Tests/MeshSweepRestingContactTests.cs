using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshSweepCollision.ClassifyRestingContacts (issue 2703, docs/design/CCD.md 10.14): contacts at t = 0 of solids that rest on,
    /// slide along or move away from each other are resting contacts; real hits and later impacts are still found.
    /// </summary>
    public class MeshSweepRestingContactTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var c = new Vector3d((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
            return new TrivialBox3Generator() { Box = new Box3d(c, new Vector3d((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2)) }.Generate().MakeDMesh();
        }

        static Vector3d[] Moved(DMesh3 m, Vector3d w)
        {
            var e = new Vector3d[m.MaxVertexID];
            foreach (int vid in m.VertexIndices()) e[vid] = m.GetVertex(vid) + w;
            return e;
        }

        static MeshSweepCollision Sweep(DMesh3 a, Vector3d w, DMesh3 b, bool classify)
        {
            var s = new MeshSweepCollision(a, Moved(a, w), b, Moved(b, Vector3d.Zero)) { ClassifyRestingContacts = classify };
            s.Compute();
            return s;
        }

        // B = unit box [0,1]^3; A = unit box at the given offset
        static DMesh3 B() { return Box(0, 0, 0, 1, 1, 1); }
        static DMesh3 A(double dx, double dy, double dz) { return Box(dx, dy, dz, dx + 1, dy + 1, dz + 1); }

        [Fact]
        public void Fixture_BoxesAreOutwardOriented()
        {
            Assert.True(MeshMeasurements.VolumeArea(B(), B().TriangleIndices(), B().GetVertex).x > 0);
        }

        // the six rows of the issue (face to face along x; on top along y)
        public static IEnumerable<object[]> Rows()
        {
            yield return new object[] { "side face, slides down", 1.0, 0.0, 0.0, 0.0, -0.5, 0.0, true };
            yield return new object[] { "side face, moves away", 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, true };
            yield return new object[] { "side face, slides along z", 1.0, 0.0, 0.0, 0.0, 0.0, 0.5, true };
            yield return new object[] { "on top, slides sideways", 0.0, 1.0, 0.0, 0.5, 0.0, 0.0, true };
            yield return new object[] { "on top, slides diagonally", 0.0, 1.0, 0.0, 0.5, 0.0, -0.25, true };
            yield return new object[] { "on top, moves up", 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, true };
            yield return new object[] { "on top, moves up and sideways", 0.0, 1.0, 0.0, 0.25, 0.5, 0.0, true };
            yield return new object[] { "on top, moves down: a real hit", 0.0, 1.0, 0.0, 0.0, -0.5, 0.0, false };
            yield return new object[] { "side face, moves into B: a real hit", 1.0, 0.0, 0.0, -0.5, 0.0, 0.0, false };
            yield return new object[] { "offset footprint on top, moves down: a real hit", 0.5, 1.0, 0.25, 0.0, -0.5, 0.0, false };
            yield return new object[] { "offset footprint on top, slides", 0.5, 1.0, 0.25, 0.5, 0.0, 0.0, true };
            yield return new object[] { "offset footprint on top, moves up", 0.5, 1.0, 0.25, 0.0, 1.0, 0.0, true };
        }

        [Theory]
        [MemberData(nameof(Rows))]
        public void IssueRows(string row, double ox, double oy, double oz, double wx, double wy, double wz, bool resting)
        {
            DMesh3 a = A(ox, oy, oz), b = B();
            var w = new Vector3d(wx, wy, wz);
            Assert.NotEmpty(row);
            // the default is unchanged: a contact at 0
            var plain = Sweep(a, w, b, false);
            Assert.Equal(MeshSweepStatus.Collision, plain.Status);
            Assert.Equal(0.0, plain.EarliestTimeOfImpact);
            Assert.Empty(plain.RestingContacts);
            var s = Sweep(a, w, b, true);
            if (resting) {
                Assert.Equal(MeshSweepStatus.NoCollision, s.Status);
                Assert.Equal(double.PositiveInfinity, s.EarliestTimeOfImpact);
                Assert.Empty(s.Contacts);
                Assert.NotEmpty(s.RestingContacts);
            } else {
                Assert.Equal(MeshSweepStatus.Collision, s.Status);
                Assert.Equal(0.0, s.EarliestTimeOfImpact);
                Assert.NotEmpty(s.Contacts);
            }
            // the option moves pairs, it does not lose any: every contact of the default result is in one of the two lists
            var all = new HashSet<(SweepContactKind, int, int, bool)>(s.Contacts.Concat(s.RestingContacts).Select(k => (k.Kind, k.First, k.Second, k.FirstOfMeshA)));
            foreach (SweepContact k in plain.Contacts)
                Assert.Contains((k.Kind, k.First, k.Second, k.FirstOfMeshA), all);
        }

        [Fact]
        public void AboveAndMovingDown_IsStillTheRealImpactTime()
        {
            var s = Sweep(A(0, 1.01, 0), new Vector3d(0, -1, 0), B(), true);
            Assert.Equal(MeshSweepStatus.Collision, s.Status);
            Assert.InRange(s.EarliestTimeOfImpact, 0.01 - 1e-5, 0.01);
            Assert.Empty(s.RestingContacts);
        }

        [Fact]
        public void RestingOnB_ThenHitsC_FindsTheLaterImpact()
        {
            // A rests on B and slides to the right until it hits C (A spans x in [0,1], C starts at x = 2: contact at t = 0.5 for w = 2)
            DMesh3 b = Box(0, 0, 0, 1, 1, 1), c = Box(2, 1, 0, 3, 2, 1);
            DMesh3 obstacles = new DMesh3(b);
            new MeshEditor(obstacles).AppendMesh(c);
            DMesh3 a = A(0, 1, 0);
            // (one pair per chunk: the bound of the pairs abandoned after the near contact of an earlier one must not come from a resting pair)
            var s = new MeshSweepCollision(a, Moved(a, new Vector3d(2, 0, 0)), obstacles, Moved(obstacles, Vector3d.Zero)) { ClassifyRestingContacts = true, AbandonChunk = 1, Parallel = false };
            s.Compute();
            Assert.Equal(MeshSweepStatus.Collision, s.Status);
            Assert.InRange(s.EarliestTimeOfImpact, 0.5 - 1e-5, 0.5);
            Assert.NotEmpty(s.RestingContacts);
            Assert.All(s.Contacts, k => Assert.True(k.Result.TimeOfImpact > 0.4));
        }

        [Fact]
        public void BoxesTouchingAtAnEdge_SlideDownTheSide()
        {
            // A touches B along the edge x = 1, y = 1 only (A is above and beside B), and moves down along B's side face: the edge-edge
            // and vertex pairs of the edge touch at t = 0 and stay in the plane x = 1
            var s = Sweep(A(1, 1, 0), new Vector3d(0, -0.5, 0), B(), true);
            Assert.Equal(MeshSweepStatus.NoCollision, s.Status);
            Assert.NotEmpty(s.RestingContacts);
        }

        [Fact]
        public void BoxesTouchingAtAnEdge_MovingIntoB_IsAHit()
        {
            var s = Sweep(A(1, 1, 0), new Vector3d(-0.5, -0.5, 0), B(), true);
            Assert.Equal(MeshSweepStatus.Collision, s.Status);
            Assert.Equal(0.0, s.EarliestTimeOfImpact);
        }

        [Fact]
        public void StaticTouchingMeshes_AreResting()
        {
            var s = Sweep(A(1, 0, 0), Vector3d.Zero, B(), true);
            Assert.Equal(MeshSweepStatus.NoCollision, s.Status);
            Assert.NotEmpty(s.RestingContacts);
        }

        [Fact]
        public void TheStaticMeshMayBeA()
        {
            // B moves instead (the roles swapped): the same rows
            DMesh3 a = B();
            DMesh3 b = A(1, 0, 0);
            var down = new MeshSweepCollision(a, Moved(a, Vector3d.Zero), b, Moved(b, new Vector3d(0, -0.5, 0))) { ClassifyRestingContacts = true };
            Assert.Equal(MeshSweepStatus.NoCollision, down.Compute());
            var into = new MeshSweepCollision(a, Moved(a, Vector3d.Zero), b, Moved(b, new Vector3d(-0.5, 0, 0))) { ClassifyRestingContacts = true };
            Assert.Equal(MeshSweepStatus.Collision, into.Compute());
            Assert.Equal(0.0, into.EarliestTimeOfImpact);
        }

        [Fact]
        public void NotARigidTranslation_NothingIsClassified()
        {
            DMesh3 a = A(1, 0, 0), b = B();
            Vector3d[] end = Moved(a, new Vector3d(0, -0.5, 0));
            end[0] += new Vector3d(0, 0, 1e-3);                  // one vertex moves differently
            var s = new MeshSweepCollision(a, end, b, Moved(b, Vector3d.Zero)) { ClassifyRestingContacts = true };
            Assert.Equal(MeshSweepStatus.Collision, s.Compute());
            Assert.Empty(s.RestingContacts);
            // both move
            var both = new MeshSweepCollision(a, Moved(a, new Vector3d(0, -0.5, 0)), b, Moved(b, new Vector3d(0, 0.25, 0))) { ClassifyRestingContacts = true };
            Assert.Equal(MeshSweepStatus.Collision, both.Compute());
            Assert.Empty(both.RestingContacts);
            // a self sweep
            var self = new MeshSweepCollision(a, Moved(a, Vector3d.Zero)) { ClassifyRestingContacts = true };
            self.Compute();
            Assert.Empty(self.RestingContacts);
        }

        [Fact]
        public void MinSeparation_DisablesTheClassification()
        {
            var s = new MeshSweepCollision(A(1, 0, 0), Moved(A(1, 0, 0), new Vector3d(0, -0.5, 0)), B(), Moved(B(), Vector3d.Zero)) { ClassifyRestingContacts = true };
            s.Options.MinSeparation = 0.01;
            Assert.Equal(MeshSweepStatus.Collision, s.Compute());
            Assert.Empty(s.RestingContacts);
        }

        [Fact]
        public void ReuseAndParallelEqualsSerial()
        {
            DMesh3 a = A(1, 0, 0), b = B();
            var s = new MeshSweepCollision(a, Moved(a, new Vector3d(0, -0.5, 0)), b, Moved(b, Vector3d.Zero)) { ClassifyRestingContacts = true };
            s.Compute();
            var first = s.RestingContacts.Select(k => (k.Kind, k.First, k.Second, k.FirstOfMeshA)).ToList();
            s.Compute();
            Assert.Equal(first, s.RestingContacts.Select(k => (k.Kind, k.First, k.Second, k.FirstOfMeshA)).ToList());
            s.Parallel = false;
            s.Compute();
            Assert.Equal(first, s.RestingContacts.Select(k => (k.Kind, k.First, k.Second, k.FirstOfMeshA)).ToList());
            // the option switched off again: the default result
            s.ClassifyRestingContacts = false;
            Assert.Equal(MeshSweepStatus.Collision, s.Compute());
            Assert.Empty(s.RestingContacts);
        }

        [Fact]
        public void PowerOfTwoScales_GiveTheSameClassification()
        {
            foreach (Similarity sim in Similarity.All())
                if (sim.IsExact) {
                    Func<Vector3d, Vector3d> f = v => sim.Apply(v);
                    foreach (var row in new[] { (new Vector3d(1, 0, 0), new Vector3d(0, -0.5, 0), true), (new Vector3d(1, 0, 0), new Vector3d(-0.5, 0, 0), false), (new Vector3d(0, 1, 0), new Vector3d(0.5, 0, 0), true) }) {
                        DMesh3 a = A(row.Item1.x, row.Item1.y, row.Item1.z), b = B();
                        foreach (int vid in a.VertexIndices()) a.SetVertex(vid, f(a.GetVertex(vid)));
                        foreach (int vid in b.VertexIndices()) b.SetVertex(vid, f(b.GetVertex(vid)));
                        var s = new MeshSweepCollision(a, Moved(a, row.Item2 * sim.Scale), b, Moved(b, Vector3d.Zero)) { ClassifyRestingContacts = true };
                        s.Compute();
                        Assert.Equal(row.Item3, s.Status == MeshSweepStatus.NoCollision);
                    }
                }
        }

        // L-shaped solid (a box [0,3]^2 x [0,1] without the corner [0,1)^2): a notch that hugs the corner of B = [0,1]^3
        static DMesh3 LShape()
        {
            DMesh3 l = ExactMeshBoolean.Union(new[] { Box(1, 0, 0, 3, 3, 1), Box(0, 1, 0, 3, 3, 1) });
            Assert.NotNull(l);
            Assert.True(l.IsClosed());
            return l;
        }

        [Fact]
        public void NotchOfAnLShapedStaticSolid_ASolidInTheNotchMovingIntoTheFloorIsAHit()
        {
            // static S = L-shape (B role), M = unit box in the notch x in [0,1], y in [0,1], moving down... the notch is the corner [0,1)^2:
            // the L's walls are x = 1 (for y < 1) and y = 1 (for x < 1). M moves left into the wall x = 0? no: the notch is open to -x and -y.
            // M = [0,1]^2 box touches the wall x = 1 and the wall y = 1; moving to +x or +y goes into the walls (hits); to -x or -y it leaves.
            DMesh3 m = Box(0, 0, 0, 1, 1, 1), l = LShape();
            foreach (var w in new[] { new Vector3d(0.5, 0, 0), new Vector3d(0, 0.5, 0), new Vector3d(0.25, 0.25, 0) }) {
                var s = new MeshSweepCollision(m, Moved(m, w), l, Moved(l, Vector3d.Zero)) { ClassifyRestingContacts = true };
                Assert.Equal(MeshSweepStatus.Collision, s.Compute());
                Assert.Equal(0.0, s.EarliestTimeOfImpact);
                // the pairs at the corner of the notch: the vertex (1,1,z) of M slides along the ledge plane y = 1, but the wall triangle it touches has
                // vertices below that plane (its star reaches over the plane): not resting, the wall is hit
                foreach (SweepContact c in s.RestingContacts)
                    if (c.Kind == SweepContactKind.VertexTriangle && c.FirstOfMeshA) {
                        Index3i t = l.GetTriangle(c.Second);
                        bool wall = new[] { t.a, t.b, t.c }.All(v => l.GetVertex(v).x == 1);
                        Vector3d p = m.GetVertex(c.First);
                        Assert.False(wall && p.x == 1 && p.y == 1, "the corner vertex of M against the wall triangle is a resting pair");
                    }
            }
            // sliding out of the notch along both walls is no hit; the certificate may refuse (conservative) but must not report a later time
            var out1 = new MeshSweepCollision(m, Moved(m, new Vector3d(-0.5, 0, 0)), l, Moved(l, Vector3d.Zero)) { ClassifyRestingContacts = true };
            out1.Compute();
            Assert.True(out1.Status == MeshSweepStatus.NoCollision || out1.EarliestTimeOfImpact == 0.0);
        }

        [Fact]
        public void LShapedMovingSolidAroundACorner_MovingIntoTheCornerIsAHit()
        {
            // M = L-shape, S = unit box B in its notch (the roles of the two solids swapped against the test above)
            DMesh3 l = LShape(), b = Box(0, 0, 0, 1, 1, 1);
            foreach (var w in new[] { new Vector3d(-0.5, 0, 0), new Vector3d(0, -0.5, 0), new Vector3d(-0.25, -0.25, 0) }) {
                var s = new MeshSweepCollision(l, Moved(l, w), b, Moved(b, Vector3d.Zero)) { ClassifyRestingContacts = true };
                Assert.Equal(MeshSweepStatus.Collision, s.Compute());
                Assert.Equal(0.0, s.EarliestTimeOfImpact);
                // the corner vertex (1,1,z) of the L-shape against the top triangles of B: it slides along y = 1, but the L-shape below it enters B
                foreach (SweepContact c in s.RestingContacts)
                    if (c.Kind == SweepContactKind.VertexTriangle && c.FirstOfMeshA) {
                        Index3i t = b.GetTriangle(c.Second);
                        bool top = new[] { t.a, t.b, t.c }.All(v => b.GetVertex(v).y == 1);
                        Vector3d p = l.GetVertex(c.First);
                        Assert.False(top && p.x == 1 && p.y == 1, "the inner corner vertex of the L-shape against the top of B is a resting pair");
                    }
            }
        }

        // Soundness against an analytic oracle: axis-aligned boxes with dyadic coordinates and translations. If the interiors overlap at some t in
        // [0, 1] the option must report a collision no later than the first overlap, and never earlier than the default result; the
        // classification must also pay off (many of the touching cases without overlap are resting).
        [Fact]
        public void Fuzz_NeverHidesAnInteriorOverlap()
        {
            var rng = new Random(2703);
            double[] sizes = { 0.5, 1, 1.5 }, offs = { -1.5, -1, -0.5, 0, 0.5, 1, 1.5 }, ws = { -1, -0.5, -0.25, 0, 0.25, 0.5, 1 };
            int noOverlapTouching = 0, classified = 0, overlaps = 0, cases = 0;
            while (cases < 600) {
                double[] sz = { sizes[rng.Next(3)], sizes[rng.Next(3)], sizes[rng.Next(3)] };
                double[] a0 = new double[3], w = new double[3];
                for (int i = 0; i < 3; ++i) { a0[i] = offs[rng.Next(offs.Length)]; w[i] = ws[rng.Next(ws.Length)]; }
                // B = [0,1]^3; the boxes touch at t = 0 (closed intervals meet on every axis) and are not overlapping then
                bool touch = true, open0 = true;
                for (int i = 0; i < 3; ++i) {
                    double lo = a0[i], hi = a0[i] + sz[i];
                    if (hi < 0 || lo > 1) touch = false;
                    if (!(hi > 0 && lo < 1)) open0 = false;
                }
                if (!touch || open0) continue;
                ++cases;
                // the first interior overlap in [0, 1]
                double tlo = double.NegativeInfinity, thi = double.PositiveInfinity;
                for (int i = 0; i < 3; ++i) {
                    double lo = a0[i], hi = a0[i] + sz[i];
                    if (w[i] == 0) { if (!(hi > 0 && lo < 1)) { tlo = double.PositiveInfinity; thi = double.NegativeInfinity; } }
                    else if (w[i] > 0) { tlo = Math.Max(tlo, (0 - hi) / w[i]); thi = Math.Min(thi, (1 - lo) / w[i]); }
                    else { tlo = Math.Max(tlo, (1 - lo) / w[i]); thi = Math.Min(thi, (0 - hi) / w[i]); }
                }
                bool overlap = tlo < thi && thi > 0 && tlo < 1;
                double first = Math.Max(tlo, 0);
                DMesh3 a = Box(a0[0], a0[1], a0[2], a0[0] + sz[0], a0[1] + sz[1], a0[2] + sz[2]), b = B();
                var wv = new Vector3d(w[0], w[1], w[2]);
                var plain = Sweep(a, wv, b, false);
                var s = Sweep(a, wv, b, true);
                string tag = $"a0=({a0[0]},{a0[1]},{a0[2]}) size=({sz[0]},{sz[1]},{sz[2]}) w=({w[0]},{w[1]},{w[2]})";
                Assert.True(s.EarliestTimeOfImpact >= plain.EarliestTimeOfImpact, tag);
                if (overlap) {
                    ++overlaps;
                    Assert.True(s.Status == MeshSweepStatus.Collision && s.EarliestTimeOfImpact <= first + 1e-6, tag + $" status {s.Status} toi {s.EarliestTimeOfImpact} first {first}");
                } else {
                    ++noOverlapTouching;
                    if (s.Status == MeshSweepStatus.NoCollision) ++classified;
                }
            }
            Assert.True(overlaps > 50, "overlaps " + overlaps);
            Assert.True(classified > 50, "classified " + classified + " of " + noOverlapTouching);
        }
    }
}
