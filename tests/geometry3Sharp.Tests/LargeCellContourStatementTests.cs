using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The slab rule of LargeCellContour (section 2 of MESH_OFFSET_LARGER_CELLS.md), asked directly for one cell over inputs made to mislead it: random placements around the cases
    /// that each of its conditions excludes. What an accepted cell states is measured with distances to all triangles, and the side by the winding number.
    /// </summary>
    public class LargeCellContourStatementTests
    {
        const double H = 0.1;

        static DMesh3 Box(Vector3d min, Vector3d max)
        {
            return new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)) }.Generate().MakeDMesh();
        }

        // the solid over a convex outline (counterclockwise in x, z) from y = -size to size
        static DMesh3 Prism(double size, params Vector2d[] o)
        {
            var m = new DMesh3();
            int n = o.Length;
            foreach (double y in new[] { -size, size }) foreach (Vector2d p in o) m.AppendVertex(new Vector3d(p.x, y, p.y));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(j, i, n + j); m.AppendTriangle(n + j, i, n + i);
                if (i > 0 && i < n - 1) { m.AppendTriangle(0, i, i + 1); m.AppendTriangle(n, n + i + 1, n + i); }
            }
            Assert.True(m.IsClosed() && Invariance.Volume(m) > 0);
            return m;
        }

        // the signed distance, inside where the winding number is odd
        sealed class Judge
        {
            readonly DMesh3 m; readonly Triangle3d[] tris;
            public Judge(DMesh3 m)
            {
                this.m = m;
                tris = m.TriangleIndices().Select(t => new Triangle3d(m.GetTriVertex(t, 0), m.GetTriVertex(t, 1), m.GetTriVertex(t, 2))).ToArray();
            }
            public double Signed(Vector3d p)
            {
                double sq = double.MaxValue;
                for (int i = 0; i < tris.Length; ++i) sq = Math.Min(sq, DistPoint3Triangle3.DistanceSqr(ref p, ref tris[i], out _, out _));
                return (((int)Math.Round(m.WindingNumber(p)) & 1) != 0 ? -1 : 1) * Math.Sqrt(sq);
            }
        }

        public enum Shape { PartBeside, SomethingBelow, Blade, InsideAnother, Roof, PartAtACorner }

        // the input for outward offsets with its wall at z = 0 around the origin
        static DMesh3 Made(Shape shape, double ad, double cell, Func<double, double, double> between)
        {
            const double wide = 3;
            switch (shape) {
                case Shape.PartBeside: {
                    // a small part whose own offset reaches into the cell from the side, or from above
                    DMesh3 m = Box(new Vector3d(-wide, -wide, -1.5), new Vector3d(wide, wide, 0));
                    double r = between(0.4, 1.6) * ad + between(0, 1) * cell, t = between(0, 2 * Math.PI), s = between(0.005, 0.05);
                    var at = new Vector3d(r * Math.Cos(t), r * Math.Sin(t), ad + between(-0.4, 1.3) * ad);
                    MeshEditor.Append(m, Box(at - s * Vector3d.One, at + s * Vector3d.One));
                    return m;
                }
                case Shape.SomethingBelow: {
                    // a thin plate, and a foot under a part of it (apart from it by a hair, which no point here is in): the cell reaches through the plate
                    double t = between(0.02, 0.6) * ad, x = between(-1, 1) * cell, y = between(-1, 1) * cell;
                    DMesh3 m = Box(new Vector3d(-wide, -wide, -t), new Vector3d(wide, wide, 0));
                    MeshEditor.Append(m, Box(new Vector3d(x, y, -t - 1.5), new Vector3d(x + between(0.1, 1.5) * cell, y + between(0.1, 1.5) * cell, -t - 1e-6)));
                    return m;
                }
                case Shape.Blade: {
                    // both faces of a blade look like one wall from far; its edge runs over the cell, where the
                    // wall ends (no cell is accepted: the lower face looks away)
                    double x = between(0, 0.6) * cell, t = between(0.001, 0.02) * cell * 4, back = between(1, 3);
                    return Prism(wide, new Vector2d(x, 0), new Vector2d(-back, 0.5 * t), new Vector2d(-back, -0.5 * t));
                }
                case Shape.InsideAnother: {
                    // the wall lies deep in another part (or not), so that the points above it are inside
                    DMesh3 m = Box(new Vector3d(-wide, -wide, -1), new Vector3d(wide, wide, 0));
                    double x = between(-2, 2);
                    MeshEditor.Append(m, Box(new Vector3d(x, -wide - 1, -2), new Vector3d(wide + 2, wide + 1, 2)));
                    return m;
                }
                default: {
                    // two flat sides that meet over the cell
                    double x = between(-0.5, 0.5) * cell;
                    return Prism(wide, new Vector2d(-wide, -1), new Vector2d(wide, -1), new Vector2d(wide, -between(0, 0.1)), new Vector2d(x, 0), new Vector2d(-wide, -between(0, 0.1)));
                }
            }
        }

        // an input aimed at one cell (its corners as they lie over the wall at z = 0), and where the middle of the cell has to be
        static DMesh3 Aimed(double ad, double cell, Vector3d[] corners, Func<double, double, double> between, out Vector3d centre)
        {
            const double wide = 3;
            // a flat roof, and a crumb whose offset reaches over the lowest of the upper corners, a little deeper than the cell states; higher up the crumb is out of reach
            double g = between(0.06, 0.16), w = 0.25 * cell * g, delta = w + 0.02 * H, range = delta - 0.01 * H, f = between(0.6, 1);
            Vector3d low = corners.OrderByDescending(c => c.z).Take(4).Last();
            centre = new Vector3d(0, 0, ad - w - f * range - low.z);
            Vector3d q = centre + low, away = new Vector3d(low.x, low.y, 0).Normalized;
            double t = between(-0.6, 0.6);
            Vector3d dir = (new Vector3d(away.x * Math.Cos(t) - away.y * Math.Sin(t), away.x * Math.Sin(t) + away.y * Math.Cos(t), between(-0.2, 0.8))).Normalized;
            DMesh3 m = Prism(wide, new Vector2d(-wide, -1), new Vector2d(wide, -1), new Vector2d(wide, -wide * g), new Vector2d(0, 0), new Vector2d(-wide, -wide * g));
            Vector3d at = q + (ad - delta - f * range - between(0, 0.1) * H) * dir;
            MeshEditor.Append(m, Box(at - 0.001 * Vector3d.One, at + 0.001 * Vector3d.One));
            return m;
        }

        [Theory]
        [InlineData(Shape.PartAtACorner, false)] [InlineData(Shape.PartAtACorner, true)]
        [InlineData(Shape.PartBeside, false)] [InlineData(Shape.SomethingBelow, false)] [InlineData(Shape.Blade, false)] [InlineData(Shape.InsideAnother, false)] [InlineData(Shape.Roof, false)]
        [InlineData(Shape.PartBeside, true)] [InlineData(Shape.SomethingBelow, true)] [InlineData(Shape.Blade, true)] [InlineData(Shape.InsideAnother, true)] [InlineData(Shape.Roof, true)]
        public void WhatACellStates_HoldsOverInputsMadeToMisleadIt(Shape shape, bool inwards)
        {
            var random = new Random(11 + (int)shape);
            Func<double, double, double> between = (a, b) => a + (b - a) * random.NextDouble();
            int leaves = 0, empty = 0, refused = 0;
            for (int run = 0; run < 400; ++run) {
                bool aimed = shape == Shape.PartAtACorner;
                int k = aimed ? 2 : 1 + run % 2;
                double cell = H * (1 << k), ad = between(2, 5) * H, d = inwards ? -ad : ad, tau = Math.Min(0.5 * H, 0.25 * ad);
                Quaterniond turn = Quaterniond.AxisAngleD(new Vector3d(between(-1, 1), between(-1, 1), between(-1, 1)).Normalized, between(0, 180));
                if (aimed) turn = Quaterniond.AxisAngleD(new Vector3d(between(-1, 1), between(-1, 1), 0).Normalized, between(5, 35));
                Vector3d middle = Vector3d.Zero;
                DMesh3 m;
                if (aimed) {
                    Quaterniond back = turn.Inverse();
                    m = Aimed(ad, cell, Enumerable.Range(0, 8).Select(i => back * (cell * new Vector3d((i & 1) - 0.5, ((i >> 1) & 1) - 0.5, ((i >> 2) & 1) - 0.5))).ToArray(), between, out middle);
                } else m = Made(shape, ad, cell, between);
                if (inwards) {      // (what was outside becomes the solid, in a large box)
                    m.ReverseOrientation();
                    MeshEditor.Append(m, Box(-8 * Vector3d.One, 8 * Vector3d.One));
                }
                MeshTransforms.Rotate(m, Vector3d.Zero, turn);
                var judge = new Judge(m);
                var tree = new LargeCellContour.SlabAABBTree(m, true);
                LargeCellContour.TriNormCache normals = LargeCellContour.BuildTriNormCache(m, ad, H);
                var scratch = new LargeCellContour.SlabScratch();       // (one for all cells: it remembers a point of the last)
                int stop = 2;
                double most = new LargeCellContour().SlabDeltas(H, 0.5 * H, tau, ref stop)[k], slack = 1e-11 * 20;
                for (int c = 0; c < 12; ++c) {
                    Vector3d centre = turn * new Vector3d(between(-0.3, 0.3) * cell, between(-0.3, 0.3) * cell, ad + between(-0.8, 0.8) * cell);
                    if (aimed) centre = turn * middle + 0.01 * c * cell * new Vector3d(between(-1, 1), between(-1, 1), between(-1, 1));
                    if (shape == Shape.InsideAnother) centre += turn * new Vector3d(between(-2.5, 2.5), 0, 0);
                    var box = new AxisAlignedBox3d(centre - 0.5 * cell * Vector3d.One, centre + 0.5 * cell * Vector3d.One);
                    for (int i = 0; i < 8; ++i) scratch.Corners[i] = box.Corner(i);
                    int outcome = LargeCellContour.TryAcceptSlabLeaf(m, tree, normals, box, k, 0, 0, 0, tree.FindNearestTriangle(centre), 0,
                        d, ad, inwards ? -1 : 1, inwards, H, tau, most, 19, slack, scratch, out LargeCellContour.OctreeLeaf leaf, out _);
                    if (outcome == 0) { ++refused; continue; }
                    if (outcome == 2) ++leaves; else ++empty;
                    int side = 0;
                    for (int i = 0; i < 72; ++i) {
                        // (the corners, then points anywhere, often on the sides of the cell, then near the corners)
                        Vector3d p = centre;
                        for (int j = 0; j < 3; ++j) p[j] += i < 8 || i >= 40 ? (((i >> j) & 1) - 0.5) * (i < 8 ? 1 : between(0.3, 1)) * cell : MathUtil.Clamp(between(-0.7, 0.7), -0.5, 0.5) * cell;
                        double off = judge.Signed(p) - d;
                        if (outcome == 1) {
                            if (Math.Abs(off) < 1e-9) continue;
                            if (side == 0) side = Math.Sign(off);
                            Assert.True(side == Math.Sign(off), $"run {run}: surface in an empty cell");
                            continue;
                        }
                        double s = leaf.PlaneN.Dot(p) - leaf.PlaneAlpha;
                        if (Math.Abs(s) <= leaf.EtaMax) Assert.True(Math.Abs(off) <= leaf.SlabDelta + Math.Abs(s) + 1e-9, $"run {run}: stated {(leaf.SlabDelta + Math.Abs(s)) / H} cells, measured {Math.Abs(off) / H}");
                        if (s >= leaf.SlabDelta) Assert.True(off > -1e-9, $"run {run}: nearer than the offset {s / H} cells above the plane, by {-off / H}");
                        if (s <= -leaf.SlabDelta) Assert.True(off < 1e-9, $"run {run}: farther than the offset {-s / H} cells below the plane, by {off / H}");
                    }
                }
            }
            Assert.True((leaves >= 20 || shape == Shape.Blade) && refused > 100, $"{leaves} leaves, {empty} empty, {refused} refused");
        }

        // The band of a triangle over two or four leaves: each part of it is asked of its own leaf. Leaves with planes, widths and ranges of their own; what has to come out is found at the
        // corners of the parts, which are corners of the triangle, places where its sides cross a plane, and the place where it crosses both
        [Theory]
        [InlineData(2)] [InlineData(4)]
        public void ATriangleOverSeveralLeaves_IsAskedOfEachWhereItLies(int count)
        {
            var random = new Random(3);
            Func<double, double, double> between = (a, b) => a + (b - a) * random.NextDouble();
            var maker = new LargeCellContour();
            var scratch = new LargeCellContour.BandCertScratch();
            int proven = 0, notProven = 0, byRange = 0;
            for (int run = 0; run < 20000; ++run) {
                int axis0 = random.Next(3), axis1 = (axis0 + 1 + random.Next(2)) % 3;
                double plane0 = between(-0.4, 0.4), plane1 = between(-0.4, 0.4), near = between(0.1, 0.5);
                var leaves = new LargeCellContour.OctreeLeaf[4];
                for (int i = 0; i < 4; ++i)
                    leaves[i] = new LargeCellContour.OctreeLeaf {
                        Level = 1, Kind = LargeCellContour.LeafKind.Certified, PlaneN = (Vector3d.AxisZ + 0.1 * new Vector3d(between(-1, 1), between(-1, 1), 0)).Normalized,
                        PlaneAlpha = between(-0.05, 0.05), SlabDelta = between(0.02, 0.15), EtaMax = between(0.05, 0.6)
                    };
                var v = new Vector3d[3];
                for (int i = 0; i < 3; ++i) v[i] = new Vector3d(between(-1, 1), between(-1, 1), between(-0.05, 0.05));
                var corners = new List<Vector3d>(v);
                foreach (var (axis, plane) in new[] { (axis0, plane0), (axis1, plane1) }.Take(count / 2))
                    for (int i = 0; i < 3; ++i) {
                        Vector3d a = v[i], b = v[(i + 1) % 3];
                        double t = (plane - a[axis]) / (b[axis] - a[axis]);
                        if (t > 0 && t < 1) corners.Add(a + t * (b - a));
                    }
                if (count == 4) {
                    // (a + s (b - a) + t (c - a) on both planes)
                    Vector3d e = v[1] - v[0], f = v[2] - v[0];
                    double det = e[axis0] * f[axis1] - e[axis1] * f[axis0], r0 = plane0 - v[0][axis0], r1 = plane1 - v[0][axis1];
                    if (Math.Abs(det) < 1e-3) continue;
                    double s = (r0 * f[axis1] - r1 * f[axis0]) / det, t = (e[axis0] * r1 - e[axis1] * r0) / det;
                    if (s > 0 && t > 0 && s + t < 1) corners.Add(v[0] + s * e + t * f);
                }
                // (the leaves around the two planes in turn: both below, the second only above ...)
                double most = 0, margin = 1;
                bool ok = true, inRange = true;
                foreach (Vector3d p in corners)
                    for (int i = 0; i < count; ++i) {
                        double x = p[axis0] - plane0, y = p[axis1] - plane1;
                        bool here = (i == 0 || i == 3 ? x < 1e-12 : x > -1e-12) && (count == 2 || (i < 2 ? y < 1e-12 : y > -1e-12));
                        if (!here) continue;
                        double off = Math.Abs(leaves[i].PlaneN.Dot(p) - leaves[i].PlaneAlpha);
                        inRange &= off <= leaves[i].EtaMax;
                        ok &= off <= leaves[i].EtaMax && off + leaves[i].SlabDelta <= near;
                        margin = Math.Min(margin, Math.Min(Math.Abs(off - leaves[i].EtaMax), Math.Abs(off + leaves[i].SlabDelta - near)));
                        most = Math.Max(most, off + leaves[i].SlabDelta);
                    }
                if (margin < 1e-9) continue;
                var meta = new LargeCellContour.TriCertMeta { L0 = leaves[0], L1 = leaves[1], L2 = count == 4 ? leaves[2] : null, L3 = count == 4 ? leaves[3] : null, LeafCount = (byte)count, Axis0 = (byte)axis0, Axis1 = (byte)axis1, Plane0 = plane0, Plane1 = plane1 };
                bool got = maker.TryCertifyTriangleBySlabs(ref meta, ref v[0], ref v[1], ref v[2], near, 0, scratch, out double dev);
                Assert.True(ok == got, $"run {run}: expected {ok}");
                if (ok) { ++proven; Assert.InRange(dev, most - 1e-12, most + 1e-12); } else { ++notProven; if (!inRange && most <= near) ++byRange; }
            }
            Assert.True(proven > 500 && notProven > 500 && byRange > 100, $"{proven} proven, {notProven} not, {byRange} by the range alone");
        }
    }
}
