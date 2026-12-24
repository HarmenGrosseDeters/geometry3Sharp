using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #3130: the building blocks of the convex decomposition: hull axes, deep common points, repair positions, probe samples. </summary>
    public class MeshConvexDecompositionPartsTests
    {
        static Vector3d[] Cloud(Random rnd, int n, Vector3d center)
        {
            var p = new Vector3d[n];
            for (int i = 0; i < n; ++i)
                p[i] = center + new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
            return p;
        }

        // The extremes of the previous axis only save work: the answer is that of the full projections, also at the tolerance itself.
        [Fact]
        public void IsSeparatedOnUnitAxis_EqualsTheFullProjections()
        {
            var rnd = new Random(3130);
            int separated = 0, joined = 0;
            for (int t = 0; t < 200; ++t) {
                Vector3d[] a = Cloud(rnd, 12, Vector3d.Zero), b = Cloud(rnd, 9, new Vector3d(0.9, 0.2, 0.1));
                var extremes = new Index4i(0, 0, 0, 0);
                for (int k = 0; k < 40; ++k) {
                    Vector3d u = Cloud(rnd, 1, Vector3d.Zero)[0].Normalized;
                    double minA = a.Min(p => p.Dot(u)), maxA = a.Max(p => p.Dot(u)), minB = b.Min(p => p.Dot(u)), maxB = b.Max(p => p.Dot(u));
                    double depth = Math.Min(maxA - minB, maxB - minA);
                    foreach (double tol in new[] { 1e-9, Math.Max(depth, 1e-9), Math.Max(0.9 * depth, 1e-9), Math.Max(1.1 * depth, 1e-9) }) {
                        bool expected = maxA <= minB + tol || maxB <= minA + tol;
                        Assert.Equal(expected, MeshConvexDecomposition.IsSeparatedOnUnitAxis(a, b, u, tol, ref extremes));
                        if (expected) separated++; else joined++;
                    }
                }
            }
            Assert.True(separated > 1000 && joined > 1000, $"{separated} separated, {joined} joined");
        }

        // #3130: the tree search that stops early says true only if a triangle is that near, and else gives the nearest distance.
        [Fact]
        public void FindTriangleWithin_AgreesWithAllTriangles()
        {
            var rnd = new Random(31);
            DMesh3 mesh = MeshConvexDecompositionTests.BuildTorus(24, 12, 2.0, 0.6);
            var tree = new DMeshAABBTree3(mesh, autoBuild: true);
            int near = 0, far = 0;
            for (int t = 0; t < 2000; ++t) {
                Vector3d q = 6.0 * Cloud(rnd, 1, Vector3d.Zero)[0];
                double min = mesh.TriangleIndices().Min(tid => MeshQueries.TriDistanceSqr(mesh, tid, q));
                double stop = Math.Sqrt(min) * (t % 4 == 0 ? 1.0 : t % 4 == 1 ? 0.999 : t % 4 == 2 ? 1.5 : 0.5);
                double limit = double.MaxValue;
                bool within = tree.FindTriangleWithin(q, stop, ref limit, out int found);
                Assert.Equal(Math.Sqrt(min) <= stop, within);
                if (within) {
                    near++;
                    Assert.True(Math.Sqrt(MeshQueries.TriDistanceSqr(mesh, found, q)) <= stop);
                } else {
                    far++;
                    Assert.Equal(min, limit);
                    Assert.Equal(min, MeshQueries.TriDistanceSqr(mesh, found, q));
                }
                // (nothing below the limit passed in: it stays)
                double half = 0.5 * min;
                Assert.False(tree.FindTriangleWithin(q, 0.0, ref half, out int none));
                Assert.Equal(DMesh3.InvalidID, none);
                Assert.Equal(0.5 * min, half);
            }
            Assert.True(near > 500 && far > 500, $"{near} near, {far} far");
        }

        // #3130: the two-sided distance of a cut piece with its early stops is that of all triangles and all openings for every sample.
        [Fact]
        public void ProbeHausdorff_EqualsTheFullSearchOverAllSamples()
        {
            const int samples = 256;
            var shapes = new[] {
                MeshConvexDecompositionTests.BuildLBracket(), MeshConvexDecompositionTests.BuildSlottedToaster(),
                MeshConvexDecompositionTests.BuildHollowOpenBox(), MeshConvexDecompositionTests.BuildTorus(24, 12, 2.0, 0.6)
            };
            int pieces = 0, secondDirection = 0, withOpenings = 0;
            foreach (DMesh3 shape in shapes) {
                MeshTransforms.Rotate(shape, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 17));
                var whole = MeshConvexDecomposition.ProbePiece.FromDMesh(shape);
                for (int k = 0; k < 12; ++k) {
                    Vector3d n = new Vector3d(Math.Cos(k), Math.Sin(2 * k), 0.3 * k - 1.5).Normalized;
                    double offset = n.Dot(whole.Bounds.Center) + 0.05 * (k % 5 - 2);
                    if (!MeshConvexDecomposition.SplitProbeMulti(whole, n, offset, out List<MeshConvexDecomposition.ProbePiece> parts))
                        continue;
                    foreach (var piece in parts) {
                        ConvexHull3 hull = Hull(piece.Vertices);
                        double one = MeshConvexDecomposition.ComputeProbeConcavity(piece, 1.0, samples, computeDir2: false, hullOverride: hull).BoundaryHausdorff;
                        double expected = one;
                        DMesh3 surface = piece.ToSurfaceDMesh();
                        foreach (Vector3d q in MeshConvexDecomposition.SampleTrianglesDeterministic(hull.HullVertices, hull.HullTriangles, samples / 2)) {
                            double d = surface.TriangleIndices().Min(tid => Math.Sqrt(MeshQueries.TriDistanceSqr(surface, tid, q)));
                            foreach (var opening in piece.Openings)
                                d = Math.Min(d, opening.DistanceToPoint(q));
                            expected = Math.Max(expected, d);
                        }
                        Assert.Equal(expected, MeshConvexDecomposition.ComputeProbeConcavity(piece, 1.0, samples, hullOverride: hull).BoundaryHausdorff);
                        pieces++;
                        if (expected > one) secondDirection++;
                        if (piece.Openings.Count > 0) withOpenings++;
                    }
                }
            }
            Assert.True(pieces > 40 && secondDirection > 10 && withOpenings > 40, $"{pieces} pieces, {secondDirection} second, {withOpenings} open");
        }

        static ConvexHull3 Hull(IReadOnlyList<Vector3d> points)
        {
            var h = new ConvexHull3(points) { BuildMesh = false, MergeCoplanarFaces = true };
            Assert.True(h.Compute(), h.Error);
            return h;
        }

        // Vertices within 1e-10 of an edge, down to its rounding, of a cube give facets that are needles. Their normals are rounding noise, which pushed
        // the search for a common point away; the exact certificate alone judges them.
        [Fact]
        public void HaveDeepCommonPoint_FoundDespiteNeedleFacets()
        {
            var rnd = new Random(7);
            int needles = 0;
            for (int t = 0; t < 200; ++t) {
                Matrix3d rot = Matrix3d.AxisAngleD(Cloud(rnd, 1, Vector3d.Zero)[0].Normalized, 360 * rnd.NextDouble());
                var a = new List<Vector3d>();
                for (int c = 0; c < 8; ++c)
                    a.Add(rot * new Vector3d(c & 1, (c >> 1) & 1, (c >> 2) & 1));
                double off = new[] { 1e-10, 1e-14, 1e-16, 0 }[t % 4];
                for (int k = 1; k <= 9; ++k)
                    a.Add(rot * new Vector3d(0.1 * k, off * (rnd.NextDouble() - 0.6), off * (rnd.NextDouble() - 0.6)));
                List<Vector3d> b = a.Select(p => p + rot * new Vector3d(0.3, 0.2, 0.1)).ToList();
                ConvexHull3 ha = Hull(a), hb = Hull(b);
                if (ha.HullFacets.Any(f => IsNeedle(ha, f)))
                    needles++;
                AxisAlignedBox3d ba = Bounds(ha.HullVertices), bb = Bounds(hb.HullVertices);
                Assert.True(MeshConvexDecomposition.HaveDeepCommonPoint(ha, hb, ba, bb, 1e-9), $"case {t}");
                Assert.True(MeshConvexDecomposition.HullsOverlapInterior(ha, hb, 1e-9, commonPointShortcut: false));

                // touching along a face: no common interior
                ConvexHull3 hc = Hull(a.Select(p => p + rot * new Vector3d(0, 0, 1)).ToList());
                Assert.False(MeshConvexDecomposition.HaveDeepCommonPoint(ha, hc, ba, Bounds(hc.HullVertices), 1e-9), $"touching, case {t}");
            }
            Assert.True(needles > 100, $"needles in {needles} cases");
        }

        // A flat spike that ends in a needle facet, and a box beyond that end: without the needle the spike would go on into the box.
        [Fact]
        public void HaveDeepCommonPoint_NeedleFacetStillBounds()
        {
            ConvexHull3 spike = Hull(new[] { new Vector3d(0, 0, 0), new Vector3d(1, -1, 0), new Vector3d(1, 1, 0), new Vector3d(1, 0, 1e-7) });
            Assert.Contains(spike.HullFacets, f => IsNeedle(spike, f) && f.All(i => spike.HullVertices[i].x == 1));
            ConvexHull3 box = Hull(MeshConvexDecompositionTests.MakeBox(1.1, -1, -1, 2, 1, 1).Vertices().ToList());
            Assert.False(MeshConvexDecomposition.HaveDeepCommonPoint(spike, box, Bounds(spike.HullVertices), Bounds(box.HullVertices), 1e-10));
            // control: the same box around the end of the spike
            ConvexHull3 around = Hull(MeshConvexDecompositionTests.MakeBox(0.5, -1, -1, 2, 1, 1).Vertices().ToList());
            Assert.True(MeshConvexDecomposition.HaveDeepCommonPoint(spike, around, Bounds(spike.HullVertices), Bounds(around.HullVertices), 1e-10));
        }

        static bool IsNeedle(ConvexHull3 h, int[] f)
        {
            double best = 0;
            for (int k = 1; k + 1 < f.Length; ++k) {
                Vector3d u = h.HullVertices[f[k]] - h.HullVertices[f[0]], v = h.HullVertices[f[k + 1]] - h.HullVertices[f[0]];
                best = Math.Max(best, u.Cross(v).Length / (u.Length * v.Length));
            }
            return best < 1e-6;
        }

        static AxisAlignedBox3d Bounds(Vector3d[] points)
        {
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (Vector3d p in points)
                box.Contain(p);
            return box;
        }

        // The rollout samples miss the holes of a layer of the plate, all samples find them.
        [Fact]
        public void ConfirmedConcavity_SeesTheHolesOfALayer()
        {
            DMesh3 plate = MeshConvexDecompositionReliabilityTests.Plate(3, 2, 8, 0.1);
            var whole = MeshConvexDecomposition.ProbePiece.FromDMesh(plate);
            Assert.True(MeshConvexDecomposition.SplitProbe(whole, Vector3d.AxisZ, 0.05, out var layer, out _));
            double tau = 0.05 * Bounds(plate.Vertices().ToArray()).DiagonalLength;
            Assert.True(layer.ConfirmedConcavity(0.3, 2000, tau) > tau);
            Assert.Equal(layer.ConfirmedConcavity(0.3, 2000, tau), layer.ConfirmedConcavity(0.3, 2000, tau));
        }

        // A flat disc with notches in its rim: one cut parallel to its faces is enough. The planes at the notches took every place of the search.
        [Theory]
        [InlineData(100, 0.3, 0)]
        [InlineData(100, 0.6, 37)]
        public void NotchedDisc_OneCut(int notches, double depth, double degrees)
        {
            var disc = new DMesh3();
            foreach (double z in new[] { 0, 0.205 }) {
                disc.AppendVertex(new Vector3d(0, 0, z));
                for (int i = 0; i < notches; ++i) {
                    double mid = 2 * Math.PI * (i + 0.5) / notches;
                    double w = 0.4 * Math.PI / notches;
                    foreach ((double r, double a) in new[] { (1.0, -1.1 * w), (1 - depth, -w), (1 - depth, w), (1.0, 1.1 * w) })
                        disc.AppendVertex(new Vector3d(r * Math.Cos(mid + a), r * Math.Sin(mid + a), z));
                }
            }
            int n = 4 * notches, top = n + 1;
            for (int i = 1; i <= n; ++i) {
                int j = i % n + 1;
                disc.AppendTriangle(0, j, i);
                disc.AppendTriangle(top, top + i, top + j);
                disc.AppendTriangle(i, j, top + j);
                disc.AppendTriangle(i, top + j, top + i);
            }
            disc = MeshConvexDecompositionReliabilityTests.Rotated(disc, degrees);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(disc, true));
            var d = new MeshConvexDecomposition(disc);
            Assert.True(d.Compute(), d.Error);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(disc, d, checkCertifiedConcavity: false);
            Assert.Equal(2, d.Hulls.Count);
        }

        // A plate with 16 separate L-shaped walls on it. The cut along the top of the plate separates all of them; moved by a rounding step into the
        // plate it leaves them joined by a film, and the score preferred that.
        [Theory]
        [InlineData(0)]
        [InlineData(30)]
        public void WallsOnAPlate_AreSeparatedByOneCut(double degrees)
        {
            var parts = new List<DMesh3> { MeshConvexDecompositionTests.MakeBox(0, 0, 0, 8, 8, 1) };
            for (int i = 0; i < 16; ++i) {
                double x = 2 * (i % 4) + 0.3, y = 2 * (i / 4) + 0.3;
                parts.Add(MeshConvexDecompositionTests.MakeBox(x, y, 0.5, x + 1.4, y + 0.3, 2.5));
                parts.Add(MeshConvexDecompositionTests.MakeBox(x, y, 0.5, x + 0.3, y + 1.4, 2.5));
            }
            var union = new ExactMeshBoolean(parts.ToArray(), ExactMeshBoolean.Operations.Union) { SafeRounding = true, StrictRounding = true };
            Assert.True(union.Compute(), union.Error);
            DMesh3 plate = MeshConvexDecompositionReliabilityTests.Rotated(union.Result, degrees);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(plate, true));
            List<MeshConvexDecomposition.CuttingPlane> top = MeshConvexDecomposition.ExtractConcaveEdgePlanes(plate, 8).GetRange(0, 1);
            Vector3d corner = plate.GetVertex(0);
            Assert.Equal(1.0, Math.Abs(top[0].Offset - corner.Dot(top[0].Normal)), 9);
            long attempts = 0;
            Assert.True(MeshConvexDecomposition.TryCommitExactCut(plate, top, 0.3, out var below, out var above, out _, out string error, ref attempts), error);
            Assert.Equal(17, below.Count + above.Count);
        }

        // A step whose far corner lies a little above the plane of the rest: a cut along the step took off a film there (6e-6 of the volume and less).
        // The cut goes past it, except where the corner is too high for that.
        [Theory]
        [InlineData(5e-5, 0, 2)]
        [InlineData(5e-5, 37, 2)]
        [InlineData(2e-5, 0, 2)]
        [InlineData(5e-5, 0, 2, -1)]     // (plane turned round: the film is on its other side)
        [InlineData(-1.0, 0, 3)]     // (a thin spike instead of a bent step: higher than a hundredth of the size, it stays a part)
        public void BentStep_CutLeavesNoFilm(double raise, double degrees, int parts, int side = 1)
        {
            DMesh3 l = MeshConvexDecompositionTests.BuildLBracket();     // (step at y = 0.5 from x = 0.5 to 2)
            if (raise > 0) {
                int corner = l.VertexIndices().Single(v => l.GetVertex(v) == new Vector3d(2, 0.5, 1));
                l.SetVertex(corner, new Vector3d(2, 0.5 + raise, 1));
            } else {
                var u = new ExactMeshBoolean(l, MeshConvexDecompositionTests.MakeBox(1.5, 0.25, 0.5, 1.505, 0.6, 0.505), ExactMeshBoolean.Operations.Union);
                Assert.True(u.Compute(), u.Error);
                l = u.Result;
            }
            l = MeshConvexDecompositionReliabilityTests.Rotated(l, degrees);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(l, true));
            // the plane of the step's flat part, from the inner edge and the corner that stays
            Matrix3d rot = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, degrees);
            Vector3d n = side * (rot * Vector3d.AxisY);
            var step = new List<MeshConvexDecomposition.CuttingPlane> { new MeshConvexDecomposition.CuttingPlane(n, n.Dot(rot * new Vector3d(0.5, 0.5, 0)), 0.1, true, 1) };
            long attempts = 0;
            Assert.True(MeshConvexDecomposition.TryCommitExactCut(l, step, 0.3, out var below, out var above, out _, out string error, ref attempts, pastFilms: true), error);
            double volume = MeshConvexDecomposition.SignedVolume(l);
            Assert.Equal(parts, below.Count + above.Count);
        }

        // Cuts past films only after a run that ended in CutFailed and left a film. The hook refuses films (or every part), as an overlap of their hulls would.
        [Theory]
        [InlineData(5e-5, false, 1.0, 2, 5)]            // second run: two clean parts (parts seen: 3, then 2)
        [InlineData(5e-5, false, 0.0078125, 2, 5)]
        [InlineData(5e-5, true, 1.0, 3, 5)]             // both runs fail: the result of the first one stays
        [InlineData(0.0, true, 1.0, 2, 2)]              // no film: no second run
        public void BentStep_SecondRunOnlyAfterAFilmFailed(double raise, bool refuseAll, double scale, int parts, int partsSeen)
        {
            DMesh3 l = BentBracket(raise);
            MeshTransforms.Scale(l, scale);
            double film = 1e-5 * MeshConvexDecomposition.SignedVolume(l);
            int seen = 0;
            MeshConvexDecomposition d = AlongTheStep(l, scale, part => {
                seen++;
                if (!refuseAll && MeshConvexDecomposition.SignedVolume(part) > film) return part;
                var open = new DMesh3(part);
                open.RemoveTriangle(open.TriangleIndices().First());
                return open;
            });
            for (int run = 0; run < 2; ++run) {
                seen = 0;
                Assert.Equal(!refuseAll, d.Compute());
                Assert.Equal(refuseAll ? ConvexDecompositionStatus.CutFailed : ConvexDecompositionStatus.Success, d.Status);
                Assert.Equal(refuseAll, d.Error != "");
                Assert.Equal(parts, d.Hulls.Count);
                Assert.Equal(parts, d.Pieces.Count);
                Assert.Equal(parts, (int)d.Counts["hull_count"]);
                Assert.Equal(partsSeen, seen);
            }
            if (!refuseAll)
                MeshConvexDecompositionOracleTests.AssertValidDecomposition(l, d, checkCertifiedConcavity: false);
        }

        [Fact]
        public void BentStep_CancelInTheSecondRun_LeavesNoResult()
        {
            int seen = 0;
            MeshConvexDecomposition d = AlongTheStep(BentBracket(5e-5), 1.0, part => {
                seen++;
                var open = new DMesh3(part);
                open.RemoveTriangle(open.TriangleIndices().First());
                return open;
            });
            d.CancelF = () => seen >= 3;
            Assert.False(d.Compute());
            Assert.Equal(ConvexDecompositionStatus.Cancelled, d.Status);
            Assert.Empty(d.Hulls);
            Assert.Empty(d.Pieces);
        }

        [Fact]
        public void BentStep_NoSecondRunAfterABudget()
        {
            int seen = 0;
            MeshConvexDecomposition d = AlongTheStep(BentBracket(5e-5), 1.0, part => { seen++; return part; });
            d.MaxHulls = 2;     // (two parts and the film)
            Assert.False(d.Compute());
            Assert.Equal(ConvexDecompositionStatus.BudgetExceeded, d.Status);
            Assert.Equal(1, seen);
        }

        // A box just above the low side of the step: only the overlap step cuts, along the bottom of the box.
        [Fact]
        public void BentStep_FilmOfTheOverlapStep_GetsASecondRun()
        {
            DMesh3 l = BentBracket(5e-5);
            MeshEditor.Append(l, MeshConvexDecompositionTests.MakeBox(0.75, 0.5 + 1.0 / (1 << 17), 0.03125, 1.875, 0.75, 0.125));
            double film = 1e-5 * MeshConvexDecomposition.SignedVolume(l);
            int seen = 0, films = 0;
            MeshConvexDecomposition d = AlongTheStep(l, 1.0, part => {
                seen++;
                if (MeshConvexDecomposition.SignedVolume(part) > film) return part;
                films++;
                var open = new DMesh3(part);
                open.RemoveTriangle(open.TriangleIndices().First());
                return open;
            });
            d.PreventHullOverlap = true;
            d.ConcavityThreshold = 0.9;
            bool ok = d.Compute();
            Assert.True(ok, d.Error);
            Assert.Equal(1, films);
            Assert.Equal(3, d.Hulls.Count);
        }

        static DMesh3 BentBracket(double raise)
        {
            DMesh3 l = MeshConvexDecompositionTests.BuildLBracket();
            int corner = l.VertexIndices().Single(v => l.GetVertex(v) == new Vector3d(2, 0.5, 1));
            l.SetVertex(corner, new Vector3d(2, 0.5 + raise, 1));
            return l;
        }

        // Every split is the cut along the step. (working frame: centred, scaled by a power of two)
        static MeshConvexDecomposition AlongTheStep(DMesh3 l, double scale, Func<DMesh3, DMesh3> partHook)
        {
            AxisAlignedBox3d b = l.CachedBounds;
            double offset = (0.5 * scale - b.Center.y) / Math.Pow(2, MeshConvexDecomposition.BinaryExponent(b.MaxDim));
            return new MeshConvexDecomposition(l) {
                MergeHulls = false,
                PreventHullOverlap = false,
                MctsIterations = 0,
                RankedPlanesTestHook = _ => new List<MeshConvexDecomposition.CuttingPlane> { new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisY, offset, 0.1, true, 1) },
                CallerPartTestHook = partHook
            };
        }

        // The cut past the film may not make things worse: it would shave a new film off a tooth that ends just above the step, or join a foot to the
        // rest by the lowest layer of an arm. The cut along the step stays then, with its film.
        [Theory]
        [InlineData(false, 1)]
        [InlineData(true, 2)]
        public void BentStep_CutPastTheFilmWouldHarm_IsNotTaken(bool foot, int partsBelow)
        {
            DMesh3 l = MeshConvexDecompositionTests.BuildLBracket();
            int corner = l.VertexIndices().Single(v => l.GetVertex(v) == new Vector3d(2, 0.5, 1));
            l.SetVertex(corner, new Vector3d(2, 0.5 + 5e-5, 1));
            const double justAbove = 0.5 + 3e-5;
            foreach (DMesh3 box in new[] {
                MeshConvexDecompositionTests.MakeBox(-1, foot ? justAbove : 0.8, 0.1, 0.2, 0.9, 0.9),
                MeshConvexDecompositionTests.MakeBox(-1, foot ? 0.1 : justAbove, 0.2, foot ? -0.8 : -0.9, 0.85, 0.8) }) {
                var u = new ExactMeshBoolean(l, box, ExactMeshBoolean.Operations.Union);
                Assert.True(u.Compute(), u.Error);
                l = u.Result;
            }
            Assert.Equal("", MeshRobustRepair.NotCleanReason(l, true));
            var step = new List<MeshConvexDecomposition.CuttingPlane> { new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisY, 0.5, 0.1, true, 1) };
            long attempts = 0;
            Assert.True(MeshConvexDecomposition.TryCommitExactCut(l, step, 0.3, out var below, out var above, out _, out string error, ref attempts, pastFilms: true), error);
            Assert.Equal(partsBelow, below.Count);
            Assert.Equal(2, above.Count);
        }

        // The rule for a moved cut by itself: each side counts alone, only a loss counts, and only parts above 1e-5 of the volume.
        [Fact]
        public void JoinsParts_CountsEachSide_WithoutFilms()
        {
            List<DMesh3> Parts(params double[] volumes) => new List<double>(volumes).ConvertAll(v => MeshConvexDecompositionTests.MakeBox(0, 0, 0, 1, 1, v));
            Assert.True(MeshConvexDecomposition.JoinsParts(Parts(0.4), Parts(0.6), Parts(0.2, 0.2), Parts(0.6), 1));
            Assert.True(MeshConvexDecomposition.JoinsParts(Parts(0.4), Parts(0.6), Parts(0.4), Parts(0.3, 0.3), 1));
            Assert.True(MeshConvexDecomposition.JoinsParts(Parts(0.4), Parts(0.3, 0.3), Parts(0.2, 0.2), Parts(0.6), 1));    // a gain on the other side does not make up for it
            Assert.True(MeshConvexDecomposition.JoinsParts(Parts(0.4), Parts(0.6), Parts(0.4, 2e-5), Parts(0.6), 1));         // a small part is a part
            Assert.False(MeshConvexDecomposition.JoinsParts(Parts(0.4), Parts(0.6), Parts(0.4), Parts(0.6), 1));
            Assert.False(MeshConvexDecomposition.JoinsParts(Parts(0.2, 0.2), Parts(0.6), Parts(0.4), Parts(0.6), 1));
            Assert.False(MeshConvexDecomposition.JoinsParts(Parts(0.4), Parts(0.6), Parts(0.4, 5e-6), Parts(5e-6, 0.6), 1)); // without the films of the cut at the plane
        }

        // A block with three cavities, a loose block in one of them, and a cavity in that block. The second cavity of a solid used to throw.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]     // (the smallest enclosing solid counts, whatever the order)
        public void SeveralCavities_StayWithTheirSolid(bool looseBlockFirst)
        {
            DMesh3 Cavity(double x0, double x1, double r)
            {
                DMesh3 c = MeshConvexDecompositionTests.MakeBox(x0, 1 - r, 1 - r, x1, 1 + r, 1 + r);
                c.ReverseOrientation();
                return c;
            }
            DMesh3 outer = MeshConvexDecompositionTests.MakeBox(0, 0, 0, 6, 2, 2), loose = MeshConvexDecompositionTests.MakeBox(2.5, 0.5, 0.5, 3.5, 1.5, 1.5);
            DMesh3 m = new DMesh3(looseBlockFirst ? loose : outer);
            foreach (DMesh3 part in new[] { looseBlockFirst ? outer : loose, Cavity(0.5, 1.5, 0.5), Cavity(2.2, 3.8, 0.8), Cavity(4.5, 5.5, 0.4), Cavity(2.75, 3.25, 0.25) })
                MeshEditor.Append(m, part);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));

            List<DMesh3> solids = MeshConvexDecomposition.SplitCavityAwareSolids(m);
            Assert.Equal(new[] { 0.875, 24 - 1.0 - 1.6 * 1.6 * 1.6 - 0.64 }, solids.Select(MeshConvexDecomposition.SignedVolume).OrderBy(v => v).Select(v => Math.Round(v, 9)));

            var d = new MeshConvexDecomposition(m);
            Assert.True(d.Compute(), d.Error);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(m, d, checkCertifiedConcavity: false);
        }

        // A cached split or concavity is the one computed directly; a value cut off early is not kept.
        [Fact]
        public void ProbePiece_CachedValuesEqualDirectOnes()
        {
            var torus = MeshConvexDecomposition.ProbePiece.FromDMesh(MeshConvexDecompositionTests.BuildTorus(12, 8, 1.0, 0.35));
            double direct = MeshConvexDecomposition.ComputeProbeConcavity(torus, 0.3, 256, computeHb: true, computeDir2: false).Concavity;
            double cutOff = torus.SearchConcavity(0.3, 256, 0.1 * direct);
            Assert.InRange(cutOff, 0.1 * direct, direct);
            Assert.Equal(direct, torus.SearchConcavity(0.3, 256));
            Assert.Equal(direct, torus.SearchConcavity(0.3, 256, 0.1 * direct));

            var plane = new MeshConvexDecomposition.CuttingPlane(new Vector3d(1, 0, 0), 0.1, 0);
            Assert.True(MeshConvexDecomposition.SplitProbeMulti(torus, plane.Normal, plane.Offset, out var parts));
            var cached = torus.SplitCached(plane);
            Assert.Same(cached, torus.SplitCached(plane));
            Assert.Equal(parts.Select(p => p.Volume), cached.Select(p => p.Volume));
            Assert.Null(torus.SplitCached(new MeshConvexDecomposition.CuttingPlane(new Vector3d(1, 0, 0), 5, 0)));
        }

        // This cut leaves needles that cannot be repaired within the hull of the half: the cut reports how far a vertex left it, and
        // is taken only if no other plane does better.
        [Theory]
        [InlineData(1)]
        [InlineData(-1)]    // the vertex leaves the other half
        public void CutBeyondTheHull_IsReported_AndTakenOnlyAsLastResort(int side)
        {
            // (the measured drift of the rounding repair repairs them now, #2764: switched off)
            MeshRoundingRepair.NoMeasuredDriftOnThisThread = true;
            try {
                CutBeyondTheHull(side);
            } finally {
                MeshRoundingRepair.NoMeasuredDriftOnThisThread = false;
            }
        }

        static void CutBeyondTheHull(int side)
        {
            DMesh3 torus = MeshConvexDecompositionReliabilityTests.Rotated(MeshConvexDecompositionTests.BuildTorus(10, 6, 1.0, 0.35), 11);
            Vector3d p = torus.GetVertex(13);
            Vector3d normal = side * (torus.GetVertex(33) - p).Cross(torus.GetVertex(52) - p).Normalized;
            double offset = normal.Dot(p);
            Assert.True(MeshConvexDecomposition.ExactPlaneCut(torus, normal, offset, out DMesh3 neg, out DMesh3 pos, out _, out string error, out double crossing), error);
            double over = Math.Max(neg.Vertices().Max(v => normal.Dot(v) - offset), pos.Vertices().Max(v => offset - normal.Dot(v)));
            Assert.True(over > 1e-9, "the case must push a vertex over the cut plane");
            Assert.InRange(crossing, 0.5 * over, 1e-6);

            var bad = new MeshConvexDecomposition.CuttingPlane(normal, offset, 0);
            var good = new MeshConvexDecomposition.CuttingPlane(Vector3d.AxisX, 0.123, 0);
            long attempts = 0;
            Assert.True(MeshConvexDecomposition.TryCommitExactCut(torus, new List<MeshConvexDecomposition.CuttingPlane> { bad, good }, 0.3, out _, out _, out int used, out _, ref attempts));
            Assert.Equal(1, used);
            Assert.True(MeshConvexDecomposition.TryCommitExactCut(torus, new List<MeshConvexDecomposition.CuttingPlane> { bad }, 0.3, out _, out _, out used, out _, ref attempts));
            Assert.Equal(0, used);
        }

        // A unit cube turned about z, with points on its edges: the first three corners of its top face are often in line up to rounding and give
        // no normal. The cube is convex, and its measured concavity must say so.
        [Fact]
        public void ConcavityOfATurnedCube_FaceStartsWithNearlyCollinearCorners()
        {
            var square = new[] { (0.0, 0.0), (1, 0), (1, 1), (0, 1), (0.5, 0), (1, 0.5), (0.5, 1), (0, 0.5), (0.3, 0), (1, 0.3), (0.3, 1), (0, 0.3) };
            for (int k = 1; k < 90; ++k) {
                double c = Math.Cos(k * Math.PI / 180), s = Math.Sin(k * Math.PI / 180);
                var hull = new ConvexHull3(square.SelectMany(p => new[] { 0.0, 1.0 }.Select(z => new Vector3d(c * p.Item1 - s * p.Item2, s * p.Item1 + c * p.Item2, z))).ToList());
                Assert.True(hull.Compute(), hull.Error);
                var r = MeshConvexDecomposition.ComputeProbeConcavity(MeshConvexDecomposition.ProbePiece.FromDMesh(hull.Result), 0.3, 2000);
                Assert.True(r.Concavity < 1e-4, $"turned by {k} degrees: {r.Concavity}");
            }
        }

        // The union of a cube with a copy turned by 1e-8, rounded without repair, has needles and small crossings: the repair moves
        // vertices. With no allowed position every vertex left is where it was.
        [Fact]
        public void RoundingRepair_AllowedPosition_IsAHardConstraint()
        {
            int moved = 0;
            var rnd = new Random(5);
            for (int t = 0; t < 40; ++t) {
                DMesh3 a = MeshConvexDecompositionTests.MakeBox(-1, -1, -1, 1, 1, 1), b = new DMesh3(a);
                Matrix3d rot = Matrix3d.AxisAngleD(Cloud(rnd, 1, Vector3d.Zero)[0].Normalized, 1e-8);
                foreach (int vid in b.VertexIndices())
                    b.SetVertex(vid, rot * b.GetVertex(vid));
                var union = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { SafeRounding = false };
                Assert.True(union.Compute(), union.Error);
                var before = new HashSet<Vector3d>(union.Result.Vertices());
                DMesh3 free = new DMesh3(union.Result), kept = new DMesh3(union.Result), all = new DMesh3(union.Result);
                Repair(free, null);
                Repair(all, (v, p) => true);
                Repair(kept, (v, p) => false);
                Assert.Equal(free.Vertices(), all.Vertices());
                Assert.True(kept.Vertices().All(before.Contains), $"case {t}: a vertex moved");
                if (!free.Vertices().All(before.Contains))
                    moved++;
            }
            Assert.True(moved > 0, "no case moves a vertex without the constraint");
        }

        static void Repair(DMesh3 mesh, Func<int, Vector3d, bool> allowed)
        {
            new MeshRoundingRepair(mesh) {
                SharedPositionsTouch = true, FixedWhereCoarse = false, UlpFactor = 0, AbsoluteTolerance = 0,
                MaxDisplacement = 1e-6, DegenerateArea = 1e-9, AllowedPositionF = allowed
            }.Apply();
        }
    }
}
