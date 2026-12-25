using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshSweepCollision.AllowTerminalContact: a status of its own for a contact only at t = 1 </summary>
    public class MeshSweepTerminalContactTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
            => DegenerateFamilies.Box(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1));

        static MeshSweepCollision Sweep(DMesh3 moving, Vector3d by, DMesh3 still, bool solid = true, bool all = false, bool parallel = true)
        {
            var s = new MeshSweepCollision(moving, by, still) {
                ExactCertification = true, AllowTerminalContact = true, SolidParts = solid, CollectAll = all, Parallel = parallel
            };
            s.Compute();
            return s;
        }

        // The first contact of two closed axis-parallel boxes with integer corners, the first moving by (integer) `by`: in
        // exact rationals, the start of the times in [0, 1] at which the closed boxes meet. They are solids here: a box
        // inside the other is a contact from the start. Returns num / den; false if they never meet in [0, 1].
        static bool BoxContact(int[] a, int[] b, int[] by, out long num, out long den)
        {
            long lo = 0, loD = 1, hi = 1, hiD = 1;
            num = 0; den = 1;
            for (int c = 0; c < 3; ++c) {
                // a_min + t v <= b_max  and  a_max + t v >= b_min
                long v = by[c], enter = b[c] - a[3 + c], leave = b[3 + c] - a[c];
                if (v == 0) {
                    if (enter > 0 || leave < 0) return false;
                    continue;
                }
                if (v < 0) { long t = enter; enter = -leave; leave = -t; v = -v; }
                if (enter * loD > lo * v) { lo = enter; loD = v; }
                if (leave * hiD < hi * v) { hi = leave; hiD = v; }
            }
            num = lo; den = loD;
            return lo * hiD <= hi * loD;
        }

        static int[] RandomBox(Random r)
        {
            var q = new int[6];
            for (int c = 0; c < 3; ++c) { q[c] = r.Next(-4, 4); q[3 + c] = q[c] + r.Next(1, 4); }
            return q;
        }

        static DMesh3 Box(int[] q) => Box(q[0], q[1], q[2], q[3], q[4], q[5]);

        // an integer matrix of determinant 1: it keeps every contact and every time, and no face stays axis-parallel
        static Vector3d Shear(Vector3d p) => new Vector3d(p.x + 2 * p.y - p.z, p.y + 3 * p.z, p.x + 2 * p.y);

        static DMesh3 Sheared(DMesh3 m)
        {
            var c = new DMesh3(m);
            foreach (int v in c.VertexIndices()) c.SetVertex(v, Shear(c.GetVertex(v)));
            return c;
        }

        [Theory]
        [InlineData(1, false, false)]
        [InlineData(2, false, true)]
        [InlineData(3, true, false)]
        public void Boxes_StatusIsThatOfTheExactContactTime(int seed, bool sheared, bool collectAll)
        {
            var r = new Random(seed);
            int terminal = 0, early = 0, none = 0;
            for (int n = 0; n < 250; ++n) {
                int[] a = RandomBox(r), b = RandomBox(r);
                var by = new[] { r.Next(-4, 5), r.Next(-4, 5), r.Next(-4, 5) };
                // (every second case: aimed at a flush arrival on one axis)
                if (n % 2 == 0) {
                    int c = r.Next(3);
                    by[c] = r.Next(2) == 0 ? b[c] - a[3 + c] : b[3 + c] - a[c];
                }
                bool meet = BoxContact(a, b, by, out long num, out long den);
                var expected = !meet ? MeshSweepStatus.NoCollision : num == den ? MeshSweepStatus.TerminalContactOnly : MeshSweepStatus.Collision;
                DMesh3 ma = Box(a), mb = Box(b);
                var v = new Vector3d(by[0], by[1], by[2]);
                if (sheared) { ma = Sheared(ma); mb = Sheared(mb); v = Shear(v); }
                var s = Sweep(ma, v, mb, all: collectAll);
                string at = $"case {n}: a {string.Join(",", a)} b {string.Join(",", b)} by {string.Join(",", by)}";
                Assert.True(expected == s.Status, $"{at}: {expected} expected, {s.Status}");
                if (expected == MeshSweepStatus.TerminalContactOnly) {
                    ++terminal;
                    Assert.Equal(0, s.ExactEarliestTimeOfImpact.CompareTo(ExactCcdTime.One));
                    Assert.Equal(1.0, s.EarliestTimeOfImpact);
                    Assert.NotEmpty(s.Contacts);
                } else if (meet)
                    ++early;
                else
                    ++none;
            }
            // (each kind is well represented)
            Assert.True(terminal > 7 && early > 30 && none > 100, $"{terminal} {early} {none}");
        }

        static DMesh3 Hollow()
        {
            DMesh3 m = Box(0, 0, 0, 10, 10, 10), inner = Box(1, 1, 1, 9, 9, 9);
            inner.ReverseOrientation();
            new MeshEditor(m).AppendMesh(inner);
            return m;
        }

        [Fact]
        public void ContainedParts_CavityWallAtTheEndIsTerminal_InsideTheSolidIsNot()
        {
            // in the cavity, up to its wall
            Assert.Equal(MeshSweepStatus.TerminalContactOnly, Sweep(Box(2, 2, 2, 3, 3, 3), new Vector3d(6, 0, 0), Hollow()).Status);
            Assert.Equal(MeshSweepStatus.NoCollision, Sweep(Box(2, 2, 2, 3, 3, 3), new Vector3d(5, 0, 0), Hollow()).Status);
            // inside the solid of a box, up to its skin from inside: overlapping the whole time
            var s = Sweep(Box(2, 2, 2, 3, 3, 3), new Vector3d(7, 0, 0), Box(0, 0, 0, 10, 10, 10));
            Assert.Equal(MeshSweepStatus.Collision, s.Status);
            Assert.Equal(0.0, s.EarliestTimeOfImpact);
            Assert.Equal(SweepContactKind.VertexInSolid, s.Contacts[0].Kind);
            // (without SolidParts the surfaces alone are judged, as for NoCollision)
            Assert.Equal(MeshSweepStatus.TerminalContactOnly, Sweep(Box(2, 2, 2, 3, 3, 3), new Vector3d(7, 0, 0), Box(0, 0, 0, 10, 10, 10), solid: false).Status);
            // the other way round: the still part inside the moving solid
            Assert.Equal(MeshSweepStatus.Collision, Sweep(Box(0, 0, 0, 10, 10, 10), new Vector3d(-7, 0, 0), Box(2, 2, 2, 3, 3, 3)).Status);
        }

        static DMesh3 Triangle(Vector3d a, Vector3d b, Vector3d c)
        {
            var m = new DMesh3();
            m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
            return m;
        }

        [Fact]
        public void OpenParts_TouchAtTheEndIsTerminal_CrossingIsACollision()
        {
            DMesh3 floor = Triangle(new Vector3d(-8, -8, 0), new Vector3d(8, -8, 0), new Vector3d(0, 8, 0));
            // a fin standing on its edge lands, then goes through
            DMesh3 fin = Triangle(new Vector3d(-1, 0, 2), new Vector3d(1, 0, 2), new Vector3d(0, 0, 4));
            Assert.Equal(MeshSweepStatus.TerminalContactOnly, Sweep(fin, new Vector3d(0, 0, -2), floor, solid: false).Status);
            Assert.Equal(MeshSweepStatus.Collision, Sweep(fin, new Vector3d(0, 0, -3), floor, solid: false).Status);
            // a flat sheet that lands on the floor (coplanar at the end only), and one that slides in its plane to a touch
            DMesh3 lid = Triangle(new Vector3d(-1, -1, 2), new Vector3d(1, -1, 2), new Vector3d(0, 1, 2));
            Assert.Equal(MeshSweepStatus.TerminalContactOnly, Sweep(lid, new Vector3d(0, 0, -2), floor, solid: false).Status);
            DMesh3 beside = Triangle(new Vector3d(10, -8, 0), new Vector3d(14, -8, 0), new Vector3d(12, 0, 0));
            Assert.Equal(MeshSweepStatus.TerminalContactOnly, Sweep(beside, new Vector3d(-2, 0, 0), floor, solid: false).Status);
            Assert.Equal(MeshSweepStatus.Collision, Sweep(beside, new Vector3d(-3, 0, 0), floor, solid: false).Status);
            // already touching at the start
            Assert.Equal(MeshSweepStatus.Collision, Sweep(Triangle(new Vector3d(-1, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 0, 2)),
                                                          new Vector3d(0, 0, 1), floor, solid: false).Status);
        }

        [Fact]
        public void OffByOneUlp_IsNotTerminal()
        {
            // (the front face is at x = 0 so that its end position, the translation itself, is not rounded)
            DMesh3 b = Box(1, 0, 0, 2, 1, 1);
            Assert.Equal(MeshSweepStatus.TerminalContactOnly, Sweep(Box(-1, 0, 0, 0, 1, 1), new Vector3d(1, 0, 0), b).Status);
            Assert.Equal(MeshSweepStatus.Collision, Sweep(Box(-1, 0, 0, 0, 1, 1), new Vector3d(1.0 + Math.Pow(2, -52), 0, 0), b).Status);
            Assert.Equal(MeshSweepStatus.NoCollision, Sweep(Box(-1, 0, 0, 0, 1, 1), new Vector3d(1.0 - Math.Pow(2, -53), 0, 0), b).Status);
        }

        // a contact nearer to t = 1 than a double can say: the time is compared exactly, not by its rounded bounds
        [Theory]
        [InlineData(0, MeshSweepStatus.TerminalContactOnly)]
        [InlineData(1, MeshSweepStatus.Collision)]
        [InlineData(-1, MeshSweepStatus.NoCollision)]
        public void ContactCloserToTheEndThanADoubleCanSay_IsNotTerminal(int side, MeshSweepStatus expected)
        {
            DMesh3 a = Box(-2, 0, 0, -1, 1, 1), b = Box(0, 0, 0, 1, 1, 1);
            var end = new Vector3d[a.MaxVertexID];
            foreach (int v in a.VertexIndices()) {
                Vector3d p = a.GetVertex(v);
                end[v] = new Vector3d(p.x == -1 ? side * Math.Pow(2, -60) : -1, p.y, p.z);
            }
            var still = b.VertexIndices().Select(v => b.GetVertex(v)).ToArray();
            foreach (bool all in new[] { false, true }) {
                var s = new MeshSweepCollision(a, end, b, still) { ExactCertification = true, AllowTerminalContact = true, SolidParts = true, CollectAll = all };
                Assert.Equal(expected, s.Compute());
            }
        }

        [Fact]
        public void WithoutTheOption_TheSameSweepIsACollision_AndTheOptionNeedsTheExactWholeStep()
        {
            DMesh3 a = Box(0, 0, 0, 1, 1, 1), b = Box(2, 0, 0, 3, 1, 1);
            var by = new Vector3d(1, 0, 0);
            var s = new MeshSweepCollision(a, by, b) { ExactCertification = true };
            Assert.Equal(MeshSweepStatus.Collision, s.Compute());
            var first = s.Contacts.ToList();
            s.AllowTerminalContact = true;
            Assert.Equal(MeshSweepStatus.TerminalContactOnly, s.Compute());
            Assert.Equal(first.Count, s.Contacts.Count);
            s.ExactCertification = false;
            Assert.Equal(MeshSweepStatus.InvalidInput, s.Compute());
            Assert.Contains("AllowTerminalContact", s.Error);
            s.ExactCertification = true;
            s.Options.TimeLimit = 0.5;
            Assert.Equal(MeshSweepStatus.InvalidInput, s.Compute());
            s.Options.TimeLimit = 1;
            Assert.Equal(MeshSweepStatus.TerminalContactOnly, s.Compute());
        }

        // ---- the claim "no contact before the end means no overlap at the end", attacked with tetrahedra that deform
        // (vertices move independently, also inside out), against an exact separating-axis test on the end positions

        static DMesh3 Tet(Vector3d[] p)
        {
            var m = new DMesh3();
            foreach (var q in p) m.AppendVertex(q);
            foreach (var f in new[] { new Index3i(0, 2, 1), new Index3i(0, 1, 3), new Index3i(0, 3, 2), new Index3i(1, 2, 3) })
                m.AppendTriangle(f.a, f.b, f.c);
            return m;
        }

        // whether the interiors of two tetrahedra with small integer corners meet (a flat one has none): they do not iff
        // some face normal or cross product of two edges separates them; all numbers are exact in double
        static bool Overlap(Vector3d[] a, Vector3d[] b)
        {
            foreach (var t in new[] { a, b })
                if ((t[1] - t[0]).Cross(t[2] - t[0]).Dot(t[3] - t[0]) == 0) return false;
            var axes = new List<Vector3d>();
            var edges = new[] { new[] { 0, 1 }, new[] { 0, 2 }, new[] { 0, 3 }, new[] { 1, 2 }, new[] { 1, 3 }, new[] { 2, 3 } };
            foreach (var t in new[] { a, b })
                foreach (var f in new[] { new[] { 0, 1, 2 }, new[] { 0, 1, 3 }, new[] { 0, 2, 3 }, new[] { 1, 2, 3 } })
                    axes.Add((t[f[1]] - t[f[0]]).Cross(t[f[2]] - t[f[0]]));
            foreach (var e in edges)
                foreach (var g in edges)
                    axes.Add((a[e[1]] - a[e[0]]).Cross(b[g[1]] - b[g[0]]));
            foreach (var n in axes) {
                if (n == Vector3d.Zero) continue;
                if (a.Max(p => p.Dot(n)) <= b.Min(p => p.Dot(n)) || b.Max(p => p.Dot(n)) <= a.Min(p => p.Dot(n)))
                    return false;
            }
            return true;
        }

        [Theory]
        [InlineData(11)]
        [InlineData(12)]
        public void DeformingTetrahedra_NoCollisionAndTerminalMeanNoOverlapAtTheEnd(int seed)
        {
            var r = new Random(seed);
            Vector3d Point() => new Vector3d(2 * r.Next(-4, 5), 2 * r.Next(-4, 5), 2 * r.Next(-4, 5));
            int terminal = 0, none = 0, overlapAtEnd = 0;
            for (int n = 0; n < 1500; ++n) {
                var a = new[] { Point(), Point(), Point(), Point() };
                var b = new[] { Point(), Point(), Point(), Point() };
                var end = new[] { Point(), Point(), Point(), Point() };
                if (n % 2 == 0) {
                    // a translation, and one vertex that arrives on a vertex or an edge of b
                    var shift = new Vector3d(r.Next(-3, 4), r.Next(-3, 4), r.Next(-3, 4)) * 2;
                    for (int i = 0; i < 4; ++i) end[i] = a[i] + shift;
                    end[r.Next(4)] = 0.5 * (b[r.Next(4)] + b[r.Next(4)]);
                }
                var s = new MeshSweepCollision(Tet(a), end, Tet(b), b) { ExactCertification = true, AllowTerminalContact = true, SolidParts = true };
                s.Compute();
                if (s.Status == MeshSweepStatus.Collision) {
                    if (Overlap(end, b)) ++overlapAtEnd;
                    continue;
                }
                if (s.Status == MeshSweepStatus.TerminalContactOnly)
                    ++terminal;
                else {
                    Assert.Equal(MeshSweepStatus.NoCollision, s.Status);
                    ++none;
                }
                string at = $"case {n}: a {string.Join("; ", a)} end {string.Join("; ", end)} b {string.Join("; ", b)}";
                Assert.False(Overlap(a, b), "overlap at the start, " + at);
                Assert.False(Overlap(end, b), "overlap at the end, " + at);
            }
            Assert.True(terminal > 20 && none > 100 && overlapAtEnd > 100, $"{terminal} {none} {overlapAtEnd}");
        }

        [Fact]
        public void EveryFrame_SerialAndParallel()
        {
            DMesh3 a = Box(0, 0, 0, 1, 1, 1), b = Box(2, 0, 0, 3, 1, 1);
            foreach (Similarity sim in Similarity.All().Where(x => x.IsExact)) {
                DMesh3 ta = Invariance.Transformed(a, sim), tb = Invariance.Transformed(b, sim);
                var end = new Vector3d[ta.MaxVertexID];
                DMesh3 moved = Box(1, 0, 0, 2, 1, 1);
                DMesh3 tm = Invariance.Transformed(moved, sim);
                foreach (int v in ta.VertexIndices()) end[v] = tm.GetVertex(v);
                var still = new Vector3d[tb.MaxVertexID];
                foreach (int v in tb.VertexIndices()) still[v] = tb.GetVertex(v);
                foreach (bool parallel in new[] { false, true }) {
                    var s = new MeshSweepCollision(ta, end, tb, still) { ExactCertification = true, AllowTerminalContact = true, SolidParts = true, Parallel = parallel };
                    Assert.Equal(MeshSweepStatus.TerminalContactOnly, s.Compute());
                }
            }
        }
    }
}
