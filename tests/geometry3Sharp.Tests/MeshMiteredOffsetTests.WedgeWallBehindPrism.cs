using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2979: the new points that an endpoint clip creates on a wedge wall are rounded copies on the wall plane. Tilted outwards (to the wedge's side of the plane of the
    /// adjacent face prism's wall) they leave a hair-thin void against that wall. <c>put_clipped_wall_points_behind_prism_walls</c> puts them on or behind all four triangle planes of the prism wall quad.
    /// </summary>
    public class MeshMiteredOffsetTests_WedgeWallBehindPrism
    {
        // a convex wedge along an edge (pa, pb) with unit normals n1, n2, clipped by a plane that cuts both walls; the points of wall `o` that the clip created
        static (MeshMiteredOffset.ConvexPolyhedron poly, Vector3d[] ptsA, Vector3d[] ptsB, int k) ClippedWedge(Random rng, bool fix, double scale = 1.0)
        {
            double x0 = 0.75 + rng.NextDouble() * 0.25;
            var pa = scale * new Vector3d(x0, rng.NextDouble() - 0.5, 0.2 + rng.NextDouble() * 0.05);
            var pb = new Vector3d(pa.x, pa.y + scale * (0.04 + rng.NextDouble() * 0.01), pa.z - scale * rng.NextDouble() * 1e-3);
            double d = 0.0039 * scale;
            Vector3d n1 = new Vector3d(0.02 * (rng.NextDouble() - 0.5), 0.02 * (rng.NextDouble() - 0.5), 1.0).Normalized;
            double side = rng.Next(2) == 0 ? 1.0 : -1.0; // the wedge on either side of the wall plane: either diagonal of the wall quad is the one that matters
            Vector3d n2 = new Vector3d(side, 0.01 * (rng.NextDouble() - 0.5), 0.05 * rng.NextDouble()).Normalized;
            Vector3d u = (n1 + n2).Normalized;
            double apexLen = d / Math.Max(1e-3, u.Dot(n1));
            var profile = new[] { Vector3d.Zero, d * n1, apexLen * u, d * n2 };
            int k = profile.Length;
            var ptsA = new Vector3d[k]; var ptsB = new Vector3d[k];
            for (int i = 0; i < k; ++i) { ptsA[i] = pa + profile[i]; ptsB[i] = pb + profile[i]; }
            var poly = MeshMiteredOffset.ConvexPolyhedron.CreateExtrudedPrism(ptsA, ptsB, 1, 2, false);
            // a clip plane that cuts the wedge near the middle of both walls, tilted a little
            Vector3d cn = new Vector3d(0.5 * (rng.NextDouble() - 0.5), 0.5 * (rng.NextDouble() - 0.5), 1.0).Normalized;
            Vector3d mid = ptsA[1] + (ptsB[3] - ptsA[1]) * (0.1 + 0.8 * rng.NextDouble());
            poly.Clip(cn, cn.Dot(mid), 1e-15 * scale);
            if (fix) MeshMiteredOffset.put_clipped_wall_points_behind_prism_walls(poly, ptsA, ptsB, k);
            return (poly, ptsA, ptsB, k);
        }

        // number of new wall points that lie on the wedge's side of one of the four triangle planes of the prism wall quad (a void against that wall), and the largest move in ulps
        static int PointsOnWedgeSide(MeshMiteredOffset.ConvexPolyhedron poly, Vector3d[] ptsA, Vector3d[] ptsB, int k)
        {
            int bad = 0;
            for (int w = 0; w < 2; ++w) {
                int o = w == 0 ? 1 : k - 1, r = w == 0 ? k - 1 : 1;
                Vector3d p0 = ptsA[0], p1 = ptsB[0], p2 = ptsB[o], p3 = ptsA[o], refPt = ptsA[r];
                Vector3d nrm = (p1 - p0).Cross(p3 - p0).Normalized;
                double len = Math.Max((p1 - p0).Length, (p3 - p0).Length);
                var t = new[] { (p0, p1, p2), (p0, p2, p3), (p0, p1, p3), (p1, p2, p3) };
                foreach (Vector3d q in poly.Verts) {
                    bool original = false;
                    for (int i = 0; i < k; ++i) original |= q == ptsA[i] || q == ptsB[i];
                    if (original || Math.Abs(nrm.Dot(q - p0)) > 1e-9 * len) continue;
                    foreach (var (a, b, c) in t) {
                        int rs = ExactPredicates.Orient3d(a, b, c, refPt);
                        if (rs != 0 && ExactPredicates.Orient3d(a, b, c, q) == rs) { ++bad; break; }
                    }
                }
            }
            return bad;
        }

        [Fact]
        public void ClippedWallPoints_AreOnOrBehindThePrismWall()
        {
            int without = 0, with = 0, cases = 0;
            for (int seed = 0; seed < 30000; ++seed) {
                var off = ClippedWedge(new Random(seed), fix: false);
                var on = ClippedWedge(new Random(seed), fix: true);
                without += PointsOnWedgeSide(off.poly, off.ptsA, off.ptsB, off.k);
                with += PointsOnWedgeSide(on.poly, on.ptsA, on.ptsB, on.k);
                ++cases;
            }
            Assert.True(without > 0, "the generator must produce clipped wall points on the wedge side of the prism wall, or the test checks nothing");
            Assert.Equal(0, with);
        }

        [Fact]
        public void ClippedWallPoints_MoveByUlpsOnly()
        {
            double maxMove = 0;
            for (int seed = 0; seed < 30000; ++seed) {
                var off = ClippedWedge(new Random(seed), fix: false);
                var on = ClippedWedge(new Random(seed), fix: true);
                Assert.Equal(off.poly.Verts.Count, on.poly.Verts.Count);
                for (int i = 0; i < off.poly.Verts.Count; ++i) {
                    bool original = false;
                    for (int j = 0; j < off.k; ++j) original |= off.poly.Verts[i] == off.ptsA[j] || off.poly.Verts[i] == off.ptsB[j];
                    // the corners of the wedge (the hinge and the outer points that the prism shares) stay bit for bit
                    if (original) Assert.Equal(off.poly.Verts[i], on.poly.Verts[i]);
                    maxMove = Math.Max(maxMove, (off.poly.Verts[i] - on.poly.Verts[i]).Length);
                }
            }
            Assert.True(maxMove < 4e-9 * 0.06, "a point moved " + maxMove);
        }

        [Fact]
        public void ClippedWallPoint_FarOutsideByManyUlps_IsBroughtBehind()
        {
            // a point 1e-9 d (about 17,000 ulp) in front of the wall: the step grows until the exact test is satisfied, and the move stays tiny
            for (int seed = 0; seed < 200; ++seed) {
                var c = ClippedWedge(new Random(seed), fix: false);
                int idx = -1;
                for (int i = 0; i < c.poly.Verts.Count && idx < 0; ++i) {
                    bool original = false;
                    for (int j = 0; j < c.k; ++j) original |= c.poly.Verts[i] == c.ptsA[j] || c.poly.Verts[i] == c.ptsB[j];
                    if (!original) idx = i;
                }
                if (idx < 0) continue;
                Vector3d p0 = c.ptsA[0], nrm = (c.ptsB[0] - p0).Cross(c.ptsA[1] - p0).Normalized;
                bool wallA = Math.Abs(nrm.Dot(c.poly.Verts[idx] - p0)) <= 1e-9;
                if (!wallA) continue;
                Vector3d toWedge = nrm.Dot(c.ptsA[c.k - 1] - p0) > 0 ? nrm : -nrm;
                Vector3d before = c.poly.Verts[idx];
                c.poly.Verts[idx] = before + 1e-9 * 0.0039 * toWedge;
                MeshMiteredOffset.put_clipped_wall_points_behind_prism_walls(c.poly, c.ptsA, c.ptsB, c.k);
                Assert.Equal(0, PointsOnWedgeSide(c.poly, c.ptsA, c.ptsB, c.k));
                Assert.True((c.poly.Verts[idx] - before).Length < 1e-10, "moved " + (c.poly.Verts[idx] - before).Length);
                return;
            }
            Assert.Fail("no clipped wall point found");
        }

        [Fact]
        public void BadlyTwistedWallQuad_NeverMovesAPointFarther_ThanTheBound()
        {
            // the corner ptsB[1] of the prism wall is lifted by 1e-8 of the wall length off the plane of the other three: the four triangle planes then differ by far more than rounding,
            // and satisfying all of them would take a longer move. A move is capped at 4e-9 of the wall length (a point is only taken as a wall point within 1e-9 of it): beyond that it stays as clipped.
            double maxMove = 0;
            int checkedPoints = 0;
            for (int seed = 0; seed < 3000; ++seed) {
                var c = ClippedWedge(new Random(seed), fix: false);
                Vector3d p0 = c.ptsA[0];
                Vector3d nrm = (c.ptsB[0] - p0).Cross(c.ptsA[1] - p0).Normalized;
                double len = Math.Max((c.ptsB[0] - p0).Length, (c.ptsA[1] - p0).Length);
                c.ptsB[1] += 1e-8 * len * nrm;
                var before = new List<Vector3d>(c.poly.Verts);
                MeshMiteredOffset.put_clipped_wall_points_behind_prism_walls(c.poly, c.ptsA, c.ptsB, c.k);
                for (int i = 0; i < before.Count; ++i) {
                    double mv = (c.poly.Verts[i] - before[i]).Length;
                    if (mv > 0) ++checkedPoints;
                    maxMove = Math.Max(maxMove, mv / len);
                }
            }
            Assert.True(checkedPoints > 0, "the twisted quads must make some points move, or the bound is not exercised");
            Assert.True(maxMove <= 4e-9 * 1.0001, "a point moved " + maxMove + " of the wall length");
        }

        [Theory]
        [InlineData(3e-16)]
        [InlineData(3e-15)]
        [InlineData(3e-14)]
        public void WedgesSharingACap_MoveASharedSplitPointAlike(double wallShift)
        {
            // two wedges with the same clip (collinear edges share their end cap, so their split point is bitwise the same) but a different prism wall each: without the book each
            // moves the point on its own and the shared cap no longer cancels; with the book the second takes the result of the first
            int differWithout = 0, differWith = 0, shared = 0;
            for (int seed = 0; seed < 4000; ++seed) {
                var a = ClippedWedge(new Random(seed), fix: false);
                var b = ClippedWedge(new Random(seed), fix: false);
                var a0 = ClippedWedge(new Random(seed), fix: false);
                var b0 = ClippedWedge(new Random(seed), fix: false);
                // the second wedge's prism wall lies a little further out in front of its wedge side
                Vector3d p0 = b.ptsA[0];
                Vector3d nrm = (b.ptsB[0] - p0).Cross(b.ptsA[1] - p0).Normalized;
                Vector3d toWedge = nrm.Dot(b.ptsA[b.k - 1] - p0) > 0 ? nrm : -nrm;
                foreach (var pts in new[] { b.ptsA, b.ptsB, b0.ptsA, b0.ptsB }) { pts[1] += wallShift * toWedge; }
                var book = new MeshMiteredOffset.WedgeClipBook();
                MeshMiteredOffset.put_clipped_wall_points_behind_prism_walls(a.poly, a.ptsA, a.ptsB, a.k, book);
                MeshMiteredOffset.put_clipped_wall_points_behind_prism_walls(b.poly, b.ptsA, b.ptsB, b.k, book);
                MeshMiteredOffset.put_clipped_wall_points_behind_prism_walls(a0.poly, a0.ptsA, a0.ptsB, a0.k);
                MeshMiteredOffset.put_clipped_wall_points_behind_prism_walls(b0.poly, b0.ptsA, b0.ptsB, b0.k);
                ++shared;
                bool d0 = false, d1 = false;
                for (int i = 0; i < a.poly.Verts.Count; ++i) {
                    d1 |= a.poly.Verts[i] != b.poly.Verts[i];
                    d0 |= a0.poly.Verts[i] != b0.poly.Verts[i];
                }
                if (d0) ++differWithout;
                if (d1) ++differWith;
            }
            Assert.True(differWithout > 0, "without the book the two wedges must differ for some seed, or the test checks nothing (" + shared + " seeds)");
            Assert.Equal(0, differWith); // (the second wedge keeps the point of the first even where its own wall would need a further move: the shared cap cancels, #2579)
        }

        // ---- the pipeline (#2979): a sinusoid terrain block whose offset has a hinge crack without the nudge ----

        // a terrain block as the mine demo makes it: a height field on a grid (alternating diagonals), vertical sides, a flat bottom fanned from its centre
        static DMesh3 TerrainBlock(double L, double cell, double sx, double sy, double amp)
        {
            int n = (int)Math.Round(L / cell);
            var m = new DMesh3();
            var vid = new int[n + 1, n + 1];
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) {
                    double x = i * cell, y = j * cell;
                    vid[i, j] = m.AppendVertex(new Vector3d(x, y, 120 + amp * Math.Sin(x / sx) * Math.Cos(y / sy)));
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = vid[i, j], b = vid[i + 1, j], c = vid[i + 1, j + 1], d = vid[i, j + 1];
                    if (((i + j) & 1) == 0) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
                    else { m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); }
                }
            var ring = new List<int>();
            for (int i = 0; i < n; ++i) ring.Add(vid[i, 0]);
            for (int j = 0; j < n; ++j) ring.Add(vid[n, j]);
            for (int i = n; i > 0; --i) ring.Add(vid[i, n]);
            for (int j = n; j > 0; --j) ring.Add(vid[0, j]);
            var bot = new List<int>();
            foreach (int v in ring) { var p = m.GetVertex(v); bot.Add(m.AppendVertex(new Vector3d(p.x, p.y, -50))); }
            int centre = m.AppendVertex(new Vector3d(0.5 * L, 0.5 * L, -50));
            for (int k = 0; k < ring.Count; ++k) {
                int k2 = (k + 1) % ring.Count;
                m.AppendTriangle(ring[k2], ring[k], bot[k]);
                m.AppendTriangle(ring[k2], bot[k], bot[k2]);
                m.AppendTriangle(bot[k2], bot[k], centre);
            }
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            return m;
        }

        // 14 x 14 cells of 100 m, Outward 2 m: on master the offset is refused (a vertex of the result at 0 d from the input, the hinge crack between a clipped wedge wall and a prism wall);
        // with the nudge it is a clean closed solid (about 1 s)
        static MeshMiteredOffset Offset(DMesh3 input, double d)
        {
            var op = new MeshMiteredOffset { Mesh = new DMesh3(input), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, SafeRounding = true };
            op.Compute();
            return op;
        }

        static void AssertClean(MeshMiteredOffset op, string label)
        {
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, label + ": " + op.Status + " " + op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
        }

        [Fact]
        public void TerrainBlock_HingeCrack_IsAClosedCleanSolidThroughThePipeline()
        {
            DMesh3 input = TerrainBlock(1400, 100, 350, 327, 8);
            MeshMiteredOffset op = Offset(input, 2.0);
            AssertClean(op, "terrain");
            Assert.True(MeshMeasurements.VolumeArea(op.Result, op.Result.TriangleIndices(), op.Result.GetVertex).x > MeshMeasurements.VolumeArea(input, input.TriangleIndices(), input.GetVertex).x);
        }

        [Fact]
        public void TerrainBlock_HingeCrack_Pow2FramesBitForBit()
        {
            DMesh3 input = TerrainBlock(1400, 100, 350, 327, 8);
            MeshMiteredOffset reference = Offset(input, 2.0);
            AssertClean(reference, "reference");
            int exactFrames = 0;
            foreach (Similarity s in Similarity.All()) {
                if (!(s.IsExact && s.Scale != 1 && !s.IsRotated && s.Translation == Vector3d.Zero)) continue;
                DMesh3 framed = Invariance.Transformed(input, s);
                MeshMiteredOffset op = Offset(framed, s.ApplyLength(2.0));
                AssertClean(op, s.Name);
                ++exactFrames;
                Assert.Equal("", Invariance.Difference(reference.Result, Invariance.MappedBack(op.Result, s)));
                if (exactFrames == 3) break; // (each frame is a 1 s offset)
            }
            Assert.True(exactFrames > 0);
        }

        [Fact]
        public void TerrainBlock_HingeCrack_ReuseGivesTheSameResult()
        {
            DMesh3 input = TerrainBlock(1400, 100, 350, 327, 8);
            var again = new MeshMiteredOffset { Mesh = new DMesh3(input), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 2.0, SafeRounding = true };
            Assert.True(again.Compute());
            var first = new DMesh3(again.Result);
            Assert.True(again.Compute());
            Assert.Equal("", Invariance.Difference(first, again.Result));
        }

        [Theory]
        [InlineData(10)]
        [InlineData(-10)]
        public void ClippedWallPoints_Pow2Scaling_GivesTheScaledPoints(int k)
        {
            // the move is homogeneous: its step is relative to the point (max |q| 2^-53), its bound to the wall length, so scaling the whole wedge by 2^k scales the result bit for bit
            double s = Math.Pow(2, k);
            int moved = 0;
            for (int seed = 0; seed < 3000; ++seed) {
                var a = ClippedWedge(new Random(seed), fix: true);
                var b = ClippedWedge(new Random(seed), fix: true, scale: s);
                var c = ClippedWedge(new Random(seed), fix: false);
                Assert.Equal(a.poly.Verts.Count, b.poly.Verts.Count);
                for (int i = 0; i < a.poly.Verts.Count; ++i) {
                    Assert.Equal(s * a.poly.Verts[i], b.poly.Verts[i]);
                    if (a.poly.Verts[i] != c.poly.Verts[i]) ++moved;
                }
            }
            Assert.True(moved > 0, "no point moved, the test checks nothing");
        }

        [Fact]
        public void AFreshBook_GivesTheResultWithoutABook_AndRecordsWhatItMoved()
        {
            // a book that holds nothing yet must not change the move; (a map that outlived its compute would give the first wedge another wedge's point)
            int recorded = 0;
            for (int seed = 0; seed < 3000; ++seed) {
                var a = ClippedWedge(new Random(seed), fix: false);
                var b = ClippedWedge(new Random(seed), fix: false);
                var book = new MeshMiteredOffset.WedgeClipBook();
                MeshMiteredOffset.put_clipped_wall_points_behind_prism_walls(a.poly, a.ptsA, a.ptsB, a.k);
                MeshMiteredOffset.put_clipped_wall_points_behind_prism_walls(b.poly, b.ptsA, b.ptsB, b.k, book);
                for (int i = 0; i < a.poly.Verts.Count; ++i) Assert.Equal(a.poly.Verts[i], b.poly.Verts[i]);
                recorded += book.NudgeMap.Count;
                var again = ClippedWedge(new Random(seed), fix: false);
                var fresh = new MeshMiteredOffset.WedgeClipBook();
                MeshMiteredOffset.put_clipped_wall_points_behind_prism_walls(again.poly, again.ptsA, again.ptsB, again.k, fresh);
                for (int i = 0; i < a.poly.Verts.Count; ++i) Assert.Equal(a.poly.Verts[i], again.poly.Verts[i]);
            }
            Assert.True(recorded > 0);
        }

        [Fact]
        public void BadlyTwistedWallQuad_WithTheBook_RecordsOnlyMovesWithinTheBound()
        {
            // a point whose move would pass the cap stays as clipped, and the book must record that, not the point after the over-long move: a later wedge that takes the
            // book's result would otherwise move a point by far more than the bound
            int recorded = 0;
            for (int seed = 0; seed < 3000; ++seed) {
                var c = ClippedWedge(new Random(seed), fix: false);
                Vector3d p0 = c.ptsA[0];
                Vector3d nrm = (c.ptsB[0] - p0).Cross(c.ptsA[1] - p0).Normalized;
                double len = Math.Max((c.ptsB[0] - p0).Length, (c.ptsA[1] - p0).Length);
                c.ptsB[1] += 1e-8 * len * nrm;
                var clipped = new List<Vector3d>(c.poly.Verts);
                var book = new MeshMiteredOffset.WedgeClipBook();
                MeshMiteredOffset.put_clipped_wall_points_behind_prism_walls(c.poly, c.ptsA, c.ptsB, c.k, book);
                foreach (var kv in book.NudgeMap) {
                    Vector3d q = new Vector3d(BitConverter.Int64BitsToDouble(kv.Key.Item1), BitConverter.Int64BitsToDouble(kv.Key.Item2), BitConverter.Int64BitsToDouble(kv.Key.Item3));
                    Assert.True((kv.Value - q).Length <= 4e-9 * len * 1.0001, "the book holds a move of " + (kv.Value - q).Length / len + " of the wall length");
                    ++recorded;
                }
                for (int i = 0; i < clipped.Count; ++i)
                    Assert.True((c.poly.Verts[i] - clipped[i]).Length <= 4e-9 * len * 1.0001);
            }
            Assert.True(recorded > 0);
        }
    }
}
