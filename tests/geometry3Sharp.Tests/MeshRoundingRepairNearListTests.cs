using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// NearList and NearSurface of the measured drift (#2764): "not near" is a proof, the parts of a triangle are near only what the triangle is near, the
    /// surface around a point that is near is in the tree, and the distance of a triangle or needle is never below the sampled one.
    /// </summary>
    public class MeshRoundingRepairNearListTests
    {
        static Vector3d Any(Random r, double size) => size * new Vector3d(2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1);

        // a triangle, a long thin one, a needle on a line but for rounding, or one with equal corners
        static Vector3d[] Triangle(Random r)
        {
            Vector3d a = Any(r, 1), b = Any(r, 1), c = Any(r, 1);
            switch (r.Next(5)) {
                case 0: return new[] { a, b, c };
                case 1: return new[] { a, b, b + Any(r, 0.02) };
                case 2: return new[] { a, b, a + r.NextDouble() * (b - a) };
                case 3: return new[] { a, b, b };
                default: return new[] { a, a + Any(r, 0.05), a + Any(r, 0.05) };
            }
        }

        static double Distance(Vector3d p, Vector3d[] t)
        {
            // (the nearest of the triangle and its sides: the distance query alone is not reliable for a needle)
            double d = Enumerable.Range(0, 3).Min(k => new Segment3d(t[k], t[(k + 1) % 3]).DistanceSquared(p));
            if ((t[1] - t[0]).Cross(t[2] - t[0]).Length > 1e-9)
                d = Math.Min(d, new DistPoint3Triangle3(p, new Triangle3d(t[0], t[1], t[2])).GetSquared());
            return Math.Sqrt(d);
        }

        static IEnumerable<Vector3d> Samples(Vector3d[] t, int n)
        {
            for (int i = 0; i <= n; ++i)
                for (int j = 0; i + j <= n; ++j)
                    yield return (i * t[0] + j * t[1] + (n - i - j) * t[2]) / n;
        }

        [Fact]
        public void NotNear_IsAProof_AndTightForThinTriangles()
        {
            var r = new Random(1);
            int apart = 0, boxesMeet = 0;
            for (int i = 0; i < 4000; ++i) {
                Vector3d[] t = Triangle(r), u = Triangle(r);
                double radius = Math.Pow(10, -4 * r.NextDouble() - 0.5);
                var list = new MeshRoundingRepair.NearList();
                list.Add(t[0], t[1], t[2], radius);
                bool near = list.Meets(u[0], u[1], u[2]);
                Assert.Equal(near, list.Near(u[0], u[1], u[2]).Any);
                double sampled = Samples(u, 12).Min(p => Distance(p, t));
                if (near == false)
                    Assert.True(sampled > radius);
                if (near == false && list.MeetsWide(u[0], u[1], u[2]))
                    apart++;
                AxisAlignedBox3d a = AxisAlignedBox3d.Empty, b = AxisAlignedBox3d.Empty;
                foreach (Vector3d p in t) a.Contain(p);
                foreach (Vector3d p in u) b.Contain(p);
                a.Expand(radius);
                if (near == false && a.Intersects(b))
                    boxesMeet++;
            }
            // (the axes of both triangles count, and most pairs with common boxes are not near)
            Assert.True(apart > 100, apart.ToString());
            Assert.True(boxesMeet > 800, boxesMeet.ToString());
        }

        // a point whose distance is just below the radius is near, for every kind of triangle
        [Fact]
        public void APointWithinTheRadius_IsNear()
        {
            var r = new Random(2);
            for (int i = 0; i < 4000; ++i) {
                Vector3d[] t = Triangle(r);
                double radius = Math.Pow(10, -9 * r.NextDouble() - 1), x = r.NextDouble(), y = r.NextDouble() * (1 - x);
                Vector3d p = x * t[0] + y * t[1] + (1 - x - y) * t[2] + 0.999999 * radius * Any(r, 1).Normalized;
                var list = new MeshRoundingRepair.NearList();
                list.Add(t[0], t[1], t[2], radius);
                Assert.True(list.Meets(p, p, p));
                Vector3d q = p + Any(r, 1), s = p + Any(r, 1);
                Assert.True(list.Meets(p, q, s));
                Assert.True(list.MeetsWide(p, q, s));
            }
        }

        // what a part is near, its triangle is near; and the surface within r of a point that is near with radius R is near with R + r
        [Fact]
        public void Parts_And_TheSurfaceAround()
        {
            var r = new Random(3);
            for (int i = 0; i < 600; ++i) {
                double radius = Math.Pow(10, -3 * r.NextDouble() - 1), bound = 0.5 * radius;
                var lost = new MeshRoundingRepair.NearList();
                var around = new MeshRoundingRepair.NearList();
                for (int k = 0; k < 20; ++k) {
                    Vector3d[] t = Triangle(r);
                    lost.Add(t[0], t[1], t[2], radius);
                    around.Add(t[0], t[1], t[2], radius + bound);
                }
                Vector3d[] u = Triangle(r);
                MeshRoundingRepair.NearPart here = lost.Near(u[0], u[1], u[2]);
                foreach (Vector3d p in Samples(u, 8)) {
                    bool near = lost.Meets(p, p, p);
                    Assert.Equal(near, here.Meets(p, p, p));
                    Vector3d q = p + 0.999 * bound * Any(r, 1).Normalized;
                    if (near)
                        Assert.True(around.MeetsWide(q, q + Any(r, 1), q + Any(r, 1)));
                }
            }
        }

        // #3697: the list asks a tree of its boxes. Every answer is the one of asking each triangle alone, also after another Add, for a part of a triangle and with wider radii
        [Theory]
        [InlineData(1.0)]
        [InlineData(1024.0)]
        [InlineData(1.0 / 1024)]
        public void ManyTriangles_AnswerAsEachOneAlone(double scale)
        {
            var r = new Random(5);
            int near = 0, far = 0, partsNear = 0, partsFar = 0, onlyWider = 0;
            for (int i = 0; i < 60; ++i) {
                double radius = Math.Pow(10, -3 * r.NextDouble() - 1), size = i % 3 == 0 ? 1 : 0.1;
                var list = new MeshRoundingRepair.NearList();
                var alone = new List<MeshRoundingRepair.NearList>();
                var aloneWider = new List<MeshRoundingRepair.NearList>();
                double wider = 0.5 * radius;
                for (int round = 0; round < 2; ++round) {
                    for (int k = 0; k < 40; ++k) {
                        Vector3d at = Any(r, 1);
                        Vector3d[] t = Triangle(r).Select(p => scale * (at + size * p)).ToArray();
                        list.Add(t[0], t[1], t[2], scale * radius);
                        alone.Add(new MeshRoundingRepair.NearList());
                        alone.Last().Add(t[0], t[1], t[2], scale * radius);
                        aloneWider.Add(new MeshRoundingRepair.NearList());
                        aloneWider.Last().Add(t[0], t[1], t[2], scale * (radius + wider));
                    }
                    for (int k = 0; k < 20; ++k) {
                        Vector3d at = Any(r, 1);
                        Vector3d[] u = Triangle(r).Select(p => scale * (at + 0.1 * p)).ToArray();
                        bool any = alone.Any(l => l.Meets(u[0], u[1], u[2]));
                        Assert.Equal(any, list.Meets(u[0], u[1], u[2]));
                        Assert.Equal(alone.Any(l => l.MeetsWide(u[0], u[1], u[2])), list.MeetsWide(u[0], u[1], u[2]));
                        MeshRoundingRepair.NearPart part = list.Near(u[0], u[1], u[2]);
                        Assert.Equal(any, part.Any);
                        if (any) near++; else far++;
                        List<int> of = Enumerable.Range(0, alone.Count).Where(j => alone[j].Meets(u[0], u[1], u[2])).ToList();
                        foreach (Vector3d p in Samples(u, 4)) {
                            Vector3d q = (p + u[0]) / 2;
                            part.Wider = 0;
                            bool here = of.Any(j => alone[j].Meets(p, q, q));
                            Assert.Equal(here, part.Meets(p, q, q));
                            part.Wider = scale * wider;
                            bool there = of.Any(j => aloneWider[j].Meets(p, q, q));
                            Assert.Equal(there, part.Meets(p, q, q));
                            // (a triangle that the whole is not near is not asked, however near the widened part is)
                            if (there && here == false) onlyWider++;
                            if (here) partsNear++; else partsFar++;
                        }
                    }
                }
            }
            Assert.True(near > 50 && far > 200 && partsNear > 200 && partsFar > 200 && onlyWider > 20, near + " " + far + " " + partsNear + " " + partsFar + " " + onlyWider);
        }

        [Fact]
        public void AnEmptyList_IsNearNothing()
        {
            var list = new MeshRoundingRepair.NearList();
            Assert.False(list.Meets(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY));
            Assert.False(list.MeetsWide(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY));
            Assert.False(list.Near(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY).Any);
        }

        // a needle (or a triangle) over a fan of thin triangles, one corner of which is lifted: an upper bound of the sampled distance, below the
        // limit, with a number of parts of the order of the triangles it lies over
        [Theory]
        [InlineData(0.0)]
        [InlineData(0.6)]
        public void OverAFanOfThinTriangles_FewParts(double lift)
        {
            const int n = 40;
            const double limit = 1e-4;
            var r = new Random(4);
            Matrix3d turn = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 50);
            var fan = new List<Vector3d[]>();
            Vector3d at(int i) => turn * new Vector3d(0, (double)i / n, i == n / 2 ? lift * limit : 0);
            for (int i = 0; i < n; ++i)
                fan.Add(new[] { turn * new Vector3d(1, 0.5, 0), at(i), at(i + 1) });
            var all = new MeshRoundingRepair.NearList();
            all.Add(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, 4);
            var surface = new MeshRoundingRepair.NearSurface();
            for (int t = 0; t < n; ++t)
                surface.AddIfNear(all, t, fan[t][0], fan[t][1], fan[t][2]);
            surface.Build();
            for (int i = 0; i < 60; ++i) {
                Vector3d inside() { double x = r.NextDouble(); return turn * new Vector3d(x, 0.5 * x + (1 - x) * r.NextDouble(), 0); }
                Vector3d a = inside(), b = inside(), c = i % 2 == 0 ? inside() : a + r.NextDouble() * (b - a);
                long parts = 1 << 16;
                var close = new Dictionary<int, double>();
                double far = surface.Distance(a, b, c, limit / 4, limit, null, close, ref parts);
                double sampled = Samples(new[] { a, b, c }, 30).Max(p => fan.Min(t => Distance(p, t)));
                // (the sampled distance is a root of a square: about 1e-8 for a point in a triangle)
                Assert.InRange(far, sampled - 1e-7, limit);
                Assert.Equal(far, close.Values.Max());
                Assert.False(surface.Stopped);
                Assert.InRange((1 << 16) - parts, 0, 12 * n);
            }
        }

        // a needle is measured as its longest side, whichever that is; its height counts too
        [Fact]
        public void ANeedle_IsItsLongestSide_PlusItsHeight()
        {
            const double limit = 1e-4, height = 1e-12;
            var all = new MeshRoundingRepair.NearList();
            all.Add(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, 4);
            var surface = new MeshRoundingRepair.NearSurface();
            surface.AddIfNear(all, 0, new Vector3d(-1, -1, 0), new Vector3d(3, -1, 0), new Vector3d(-1, 3, 0));
            surface.Build();
            // (b is a distance of 0.8 of the limit away from the surface: a side without it does not see that)
            Vector3d a = Vector3d.Zero, b = new Vector3d(0.7, 0, 0.8 * limit), m = 0.4 * b + new Vector3d(0, height, 0);
            foreach (Vector3d[] t in new[] { new[] { a, b, m }, new[] { m, a, b }, new[] { b, m, a }, new[] { b, a, m }, new[] { m, b, a }, new[] { a, m, b } }) {
                long parts = 1 << 16;
                Assert.InRange(surface.Distance(t[0], t[1], t[2], limit / 4, limit, null, null, ref parts), 0.8 * limit, 0.8 * limit + 3 * height);
            }
            Vector3d c = new Vector3d(0.7, 0, 0), h = new Vector3d(0.3, 0, height);
            long left = 1 << 16;
            Assert.InRange(surface.Distance(Vector3d.Zero, c, h, limit / 4, limit, null, null, ref left), height, 3 * height);
        }

        // the tip of a needle is within the radius of a listed triangle and its longest side is not: the tip is measured all the same
        [Fact]
        public void ANeedle_WhoseTipAloneIsNearAListedTriangle_IsMeasured()
        {
            const double limit = 1e-4, height = 1e-11;
            Vector3d P(double x, double y, double z) => new Vector3d(x, y, z);
            var lost = new MeshRoundingRepair.NearList();
            lost.Add(P(0.5, 1, 0), P(0, 2, 0), P(1, 2, 0), 1 - 0.5 * height);
            Assert.False(lost.Meets(P(0, 0, 0), P(1, 0, 0), P(1, 0, 0)));
            Assert.True(lost.Meets(P(0.5, height, 0), P(0.5, height, 0), P(0.5, height, 0)));
            var around = new MeshRoundingRepair.NearList();
            around.Add(P(0.5, 1, 0), P(0, 2, 0), P(1, 2, 0), 2);
            var surface = new MeshRoundingRepair.NearSurface();
            surface.AddIfNear(around, 0, P(-3, -3, -0.5 * limit), P(6, 0, -0.5 * limit), P(-3, 3, -0.5 * limit));
            surface.Build();
            long parts = 1 << 16;
            Assert.InRange(surface.Distance(P(0, 0, 0), P(1, 0, 0), P(0.5, height, 0), limit / 4, limit, lost.Near(P(0, 0, 0), P(1, 0, 0), P(0.5, height, 0)), null, ref parts), 0.5 * limit, 0.51 * limit);
            // (the caller's list keeps its radii)
            Assert.False(lost.Meets(P(0, 0, 0), P(1, 0, 0), P(1, 0, 0)));
        }

        // the farthest point of a needle lies inside one half of it: a slope that falls away below the needle, and a small sheet at its low end
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ANeedle_IsMeasuredOnBothHalves(bool turned)
        {
            const double limit = 1e-4, deep = 0.8 * limit;
            var all = new MeshRoundingRepair.NearList();
            all.Add(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, 4);
            var surface = new MeshRoundingRepair.NearSurface();
            Vector3d P(double x, double y, double z) => new Vector3d(turned ? 1 - x : x, y, z);
            surface.AddIfNear(all, 0, P(-3, -3, 3 * deep), P(6, 0, -6 * deep), P(-3, 3, 3 * deep));
            surface.AddIfNear(all, 1, P(0.9, -1, 0), P(3, 0, 0), P(0.9, 1, 0));
            surface.Build();
            long parts = 1 << 16;
            Assert.InRange(surface.Distance(new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0.4, 1e-12, 0), limit / 16, limit, null, null, ref parts), 0.89 * deep, limit);
        }

        // the surface around the listed triangles is chosen by their axes alone: also a triangle that only its own axes prove apart is taken
        [Fact]
        public void TheSurfaceAround_IsChosenByTheListedAxes()
        {
            var r = new Random(5);
            int only = 0;
            for (int i = 0; i < 2000; ++i) {
                Vector3d[] t = Triangle(r), u = Triangle(r);
                var list = new MeshRoundingRepair.NearList();
                list.Add(t[0], t[1], t[2], 0.01);
                var surface = new MeshRoundingRepair.NearSurface();
                surface.AddIfNear(list, 0, u[0], u[1], u[2]);
                Assert.Equal(list.MeetsWide(u[0], u[1], u[2]) ? 1 : 0, surface.Count);
                if (surface.Count == 1 && list.Meets(u[0], u[1], u[2]) == false)
                    only++;
            }
            Assert.True(only > 50, only.ToString());
        }
    }
}
