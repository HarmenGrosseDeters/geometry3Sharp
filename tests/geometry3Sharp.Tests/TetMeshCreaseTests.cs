// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Sharp creases in the tet boundary (docs/algorithms/TET_MESHING.md, P4(b), S1-F): MeshTetrahedralization.CreaseAngleDegrees and
    /// TetFeatureSurface. Off by default (the output as before bit for bit); with it the wrap's surface gets the feature pass, is made Delaunay
    /// conforming and meshed; a recovery that does not finish falls back to the rounded wrap.
    /// </summary>
    public class TetMeshCreaseTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1) =>
            new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)), new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0))) }.Generate().MakeDMesh();

        // an L-shaped prism: one re-entrant (concave) edge, which the alpha wrap bridges
        static readonly Lazy<DMesh3> LShared = new Lazy<DMesh3>(() => ExactMeshBoolean.Union(new List<DMesh3> { Box(0, 0, 0, 1, 0.5, 0.4), Box(0, 0, 0, 0.5, 1, 0.4) }));
        internal static DMesh3 LShape() => LShared.Value;

        // a slot (0.2 wide, 0.2 deep) in the top of a plate: two re-entrant edges at its bottom; after the flips edges are still missing (they need Steiner points on edges)
        // CanonicalOrder normalizes vertex/triangle numbering (compact, vertices lexicographically x/y/z, triangles by sorted vertex ids)
        // so the test does not depend on the boolean's internal id numbering (#2442)
        internal static DMesh3 BuildSlotUnion(bool minDegreeOrder = true)
        {
            var op = new ExactMeshBoolean(new List<DMesh3> { Box(0, 0, 0, 1.2, 0.8, 0.2), Box(0, 0, 0, 1.2, 0.3, 0.4), Box(0, 0.5, 0, 1.2, 0.8, 0.4) }, ExactMeshBoolean.Operations.Union) {
                SimplifyMinDegreeOrder = minDegreeOrder
            };
            Assert.True(op.Compute());
            return op.Result;
        }

        static DMesh3 CanonicalOrder(DMesh3 mesh)
        {
            var compact = new DMesh3(mesh, true);
            int nv = compact.VertexCount;
            var verts = new int[nv];
            for (int i = 0; i < nv; ++i) verts[i] = i;
            Array.Sort(verts, (u, v) => {
                Vector3d a = compact.GetVertex(u), b = compact.GetVertex(v);
                int c = (a.x + 0.0).CompareTo(b.x + 0.0);
                if (c != 0) return c;
                c = (a.y + 0.0).CompareTo(b.y + 0.0);
                if (c != 0) return c;
                c = (a.z + 0.0).CompareTo(b.z + 0.0);
                return c != 0 ? c : u.CompareTo(v);
            });
            var remap = new int[nv];
            var ordered = new DMesh3();
            for (int i = 0; i < nv; ++i)
                remap[verts[i]] = ordered.AppendVertex(compact.GetVertex(verts[i]));
            var tris = new List<(Index3i key, Index3i tri)>(compact.TriangleCount);
            foreach (int t in compact.TriangleIndices()) {
                Index3i tv = compact.GetTriangle(t);
                int a = remap[tv.a], b = remap[tv.b], c = remap[tv.c];
                int s0 = a, s1 = b, s2 = c;
                if (s0 > s1) { int w = s0; s0 = s1; s1 = w; }
                if (s1 > s2) { int w = s1; s1 = s2; s2 = w; }
                if (s0 > s1) { int w = s0; s0 = s1; s1 = w; }
                tris.Add((new Index3i(s0, s1, s2), new Index3i(a, b, c)));
            }
            tris.Sort((x, y) => {
                int c = x.key.a.CompareTo(y.key.a);
                if (c != 0) return c;
                c = x.key.b.CompareTo(y.key.b);
                if (c != 0) return c;
                return x.key.c.CompareTo(y.key.c);
            });
            foreach (var item in tris)
                ordered.AppendTriangle(item.tri);
            return ordered;
        }

        static readonly Lazy<DMesh3> SlotShared = new Lazy<DMesh3>(() => CanonicalOrder(BuildSlotUnion()));

        static MeshTetrahedralization Make(DMesh3 m, double crease = 30, double alpha = 40) => new MeshTetrahedralization(m) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = alpha, CreaseAngleDegrees = crease };
        static void Run(MeshTetrahedralization tm) { Assert.True(tm.Compute(), tm.Status.ToString()); Assert.Equal(MeshTetrahedralization.TetStatus.Success, tm.Status); }

        // the reference runs are deterministic and read only: computed once
        static readonly Lazy<MeshTetrahedralization> RoundedRef = new Lazy<MeshTetrahedralization>(() => { var tm = Make(LShape(), 0); Run(tm); return tm; });
        // the crease option runs on the input in canonical order (#2442), so its fallback equals the default run on that copy
        static readonly Lazy<MeshTetrahedralization> RoundedCanonRef = new Lazy<MeshTetrahedralization>(() => { var tm = Make(MeshCanonicalOrder.Copy(LShape()), 0); Run(tm); return tm; });
        static readonly Lazy<MeshTetrahedralization> FeaturedRef = new Lazy<MeshTetrahedralization>(() => { var tm = Make(LShape()); Run(tm); return tm; });

        // the concave edge of the L (x = y = 0.5, z in 0..0.4): the mean distance of 9 points on it to the boundary, in offsets
        static double ConcaveCreaseDistance(MeshTetrahedralization tm)
        {
            var b = tm.Result.ToSurfaceMesh();
            var tree = new DMeshAABBTree3(b, true);
            double sum = 0;
            for (int i = 0; i <= 8; ++i) {
                var p = new Vector3d(0.5, 0.5, 0.4 * i / 8.0);
                tree.FindNearestTriangle(p, out double d2); sum += Math.Sqrt(d2) / tm.UsedOffset;
            }
            return sum / 9;
        }

        // ------------------------------------------------------------------------------------------------ off by default

        [Fact]
        public void Default_IsOff_AndSwitchedOffValuesGiveTheDefaultResult()
        {
            Assert.Equal(0.0, new MeshTetrahedralization(new DMesh3()) { MaxVolumeError = 0, RequireSameTopology = false }.CreaseAngleDegrees);
            var def = RoundedRef.Value;
            Assert.DoesNotContain(def.Counts.Keys, k => k.StartsWith("crease"));
            foreach (double off in new[] { -1.0, double.NaN, double.PositiveInfinity, double.NegativeInfinity }) {
                var tm = Make(LShape(), off); Run(tm);
                Assert.Equal(def.Result.Tets, tm.Result.Tets);
                Assert.Equal(def.Result.Vertices, tm.Result.Vertices);
                Assert.Equal(def.Counts, tm.Counts);
            }
        }

        [Fact]
        public void CreaseAngleAboveEveryCrease_GivesTheDefaultResult()
        {
            // the L-shape's creases turn by 90 degrees: with 100 none is a crease, and the pass changes nothing
            var tm = Make(LShape(), 100); Run(tm);
            var def = RoundedCanonRef.Value;
            Assert.Equal(def.Result.Tets, tm.Result.Tets);
            Assert.Equal(def.Result.Vertices, tm.Result.Vertices);
            Assert.DoesNotContain(tm.Counts.Keys, k => k.StartsWith("crease"));
        }

        [Fact]
        public void InputWithoutCreases_GivesTheDefaultResult()
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { EdgeVertices = 8 }.Generate().MakeDMesh();
            var a = new MeshTetrahedralization(MeshCanonicalOrder.Copy(sphere)) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 20 }; Run(a);   // the crease run uses the canonical copy (#2442)
            var b = new MeshTetrahedralization(sphere) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 20, CreaseAngleDegrees = 30 }; Run(b);
            Assert.Equal(a.Result.Tets, b.Result.Tets);
            Assert.Equal(a.Result.Vertices, b.Result.Vertices);
            Assert.False(b.Counts.ContainsKey("crease_recovery_failed"));
        }

        // ------------------------------------------------------------------------------------------------ the success path

        [Fact]
        public void LShape_KeepsTheConcaveCrease_AndEveryInvariant()
        {
            var tm = FeaturedRef.Value;
            Assert.Equal(1, tm.Counts["crease_recovered"]);
            Assert.False(tm.Counts.ContainsKey("crease_recovery_failed"));
            Assert.True(tm.Counts["crease_missing_triangles"] > 0, "the featured surface needed a recovery");
            TetMeshingStage2Tests.Invariants(tm);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(tm.Result.ToSurfaceMesh()));
            Assert.True(tm.Targets.MinDihedralMet);
            double rounded = ConcaveCreaseDistance(RoundedRef.Value), featured = ConcaveCreaseDistance(tm);
            Assert.True(featured < 0.5 * rounded, "concave crease " + featured + " offsets (featured) against " + rounded + " (rounded)");
            Assert.True(featured < 3.5, featured.ToString());
        }

        // ------------------------------------------------------------------------------------------------ reuse, threads, scale

        [Fact]
        public void Reuse_ComputeTwiceOnOneInstance_GivesTheSameResult()
        {
            var tm = Make(LShape());
            Run(tm);
            var tets = tm.Result.Tets.ToList(); var verts = tm.Result.Vertices.ToList(); var counts = new Dictionary<string, long>(tm.Counts);
            Run(tm);
            Assert.Equal(tets, tm.Result.Tets);
            Assert.Equal(verts, tm.Result.Vertices);
            Assert.Equal(counts, tm.Counts);
        }

        [Fact]
        public void EveryMaxThreads_AndRepeatedRuns_GiveTheSameResult()
        {
            var a = FeaturedRef.Value;
            foreach (int threads in new[] { 1, 3 }) {
                var tm = Make(LShape()); tm.MaxThreads = threads; Run(tm);
                Assert.Equal(a.Result.Tets, tm.Result.Tets);
                Assert.Equal(a.Result.Vertices, tm.Result.Vertices);
                Assert.Equal(a.Counts, tm.Counts);
            }
        }

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void Similarity_ValidAndPow2ScalesBitForBit(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            DMesh3 input = LShape();
            var a = FeaturedRef.Value;
            DMesh3 moved = Invariance.Transformed(input, s);
            var b = Make(moved);
            if (!s.IsExact) {
                // the relative alpha and offset are fractions of the bounding box diagonal, which a rotation changes: give the moved input the same absolute alpha and offset
                double ratio = moved.CachedBounds.DiagonalLength / (s.Scale * input.CachedBounds.DiagonalLength);
                b.RelativeAlpha = a.RelativeAlpha * ratio; b.RelativeOffset = a.RelativeOffset * ratio;
            }
            Run(b);
            TetMeshingStage2Tests.Invariants(b);
            if (s.IsExact) {
                Assert.Equal(a.Result.Tets, b.Result.Tets);
                for (int i = 0; i < a.Result.Vertices.Count; ++i) Assert.Equal(s.Scale * a.Result.Vertices[i], b.Result.Vertices[i]);
                Assert.Equal(a.Counts, b.Counts);
            } else {
                // not bit for bit (rounding of the moved coordinates), but the same method: recovered, the tets within 25 %, the crease as close
                Assert.Equal(1, b.Counts["crease_recovered"]);
                Assert.InRange((double)b.Result.Tets.Count, 0.75 * a.Result.Tets.Count, 1.25 * a.Result.Tets.Count);
                Assert.True(b.Targets.MinDihedralMet);
                var tree = new DMeshAABBTree3(b.Result.ToSurfaceMesh(), true);
                double sum = 0;
                for (int i = 0; i <= 8; ++i) {
                    tree.FindNearestTriangle(s.Apply(new Vector3d(0.5, 0.5, 0.4 * i / 8.0)), out double d2); sum += Math.Sqrt(d2) / b.UsedOffset;
                }
                Assert.True(sum / 9 < 3.5, (sum / 9).ToString());
            }
        }
        public static IEnumerable<object[]> SimilarityNames() => Similarity.Names();

        // ------------------------------------------------------------------------------------------------ the fallback

        [Fact]
        public void RecoveryBudgetTooSmall_FallsBackToTheRoundedWrap()
        {
            // the slot needs Steiner points (the L-shape, in canonical order, needs none), so a budget of 0 stops the recovery
            var tm = Make(SlotShared.Value); tm.CreaseSteinerLimit = 0;
            Run(tm);
            Assert.Equal(1, tm.Counts["crease_recovery_failed"]);
            Assert.False(tm.Counts.ContainsKey("crease_recovered"));
            var def = new MeshTetrahedralization(MeshCanonicalOrder.Copy(SlotShared.Value)) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 40 }; Run(def);
            Assert.Equal(def.Result.Tets, tm.Result.Tets);
            Assert.Equal(def.Result.Vertices, tm.Result.Vertices);
            TetMeshingStage2Tests.Invariants(tm);
        }

        [Fact]
        public void Cancelled_AfterTheWrap_IsReportedAsCancelled()
        {
            MeshTetrahedralization tm = null;
            tm = Make(LShape());
            tm.CancelF = () => tm.Wrap != null;
            Assert.False(tm.Compute());
            Assert.Equal(MeshTetrahedralization.TetStatus.Cancelled, tm.Status);
            Assert.Null(tm.Result);
        }

        // ------------------------------------------------------------------------------------------------ TetFeatureSurface

        // the featured surface of the L-shape (the wrap + the feature pass), a copy
        static DMesh3 FeaturedSurface(out MeshAlphaWrap wrap, bool near = true)
        {
            wrap = new MeshAlphaWrap(LShape()) { SkipNearFacets = near, RelativeAlpha = 40, RelativeOffset = 600 };
            Assert.True(wrap.Compute());
            var fp = new AlphaWrapFeaturePass(new DMesh3(wrap.Result, true), LShape(), wrap.UsedAlpha, wrap.UsedOffset);
            Assert.True(fp.Compute());
            return fp.Mesh;
        }

        [Fact]
        public void Recover_MakesEverySurfaceTriangleAFacet_AndTheInsideCellsFillTheSurface()
        {
            DMesh3 s = FeaturedSurface(out MeshAlphaWrap wrap);
            double floor = 0.125 * Math.Min(wrap.UsedOffset, wrap.UsedAlpha - wrap.UsedOffset);
            TetFeatureSurface r = TetFeatureSurface.Recover(s, floor, 1000, null);
            Assert.NotNull(r);
            Assert.True(r.MissingTrianglesBefore > 0 && r.Flips > 0);
            foreach (int t in r.Surface.TriangleIndices()) {
                Index3i tv = r.Surface.GetTriangle(t);
                Assert.True(r.Dt.IsFacet(r.Ids[tv.a], r.Ids[tv.b], r.Ids[tv.c], out _, out _));
            }
            // the cells labelled inside are a tet mesh of exactly the surface: their volume is the volume of the closed surface
            double vol = 0;
            foreach (int c in r.Dt.CellIndices()) {
                if (r.Dt.CellLabel(c) != 1) continue;
                Index4i q = r.Dt.GetCell(c);
                Vector3d a = r.Dt.GetVertex(q.a);
                vol += (r.Dt.GetVertex(q.b) - a).Dot((r.Dt.GetVertex(q.c) - a).Cross(r.Dt.GetVertex(q.d) - a)) / 6;
            }
            double surfaceVol = MeshMeasurements.VolumeArea(r.Surface, r.Surface.TriangleIndices(), r.Surface.GetVertex).x;
            Assert.True(vol > 0);
            Assert.Equal(surfaceVol, vol, 9);
        }

        [Fact]
        public void Recover_StopsAtTheFloorAndAtTheBudget_WithoutAResult()
        {
            // the L-shape needs Steiner points (the test above has Steiner > 0 or flips only: use the budget and floor on a surface that does)
            DMesh3 s = FeaturedSurface(out MeshAlphaWrap wrap, near: false);
            double floor = 0.125 * Math.Min(wrap.UsedOffset, wrap.UsedAlpha - wrap.UsedOffset);
            var ok = TetFeatureSurface.Recover(new DMesh3(s, true), floor, 1000, null);
            Assert.NotNull(ok);
            Assert.True(ok.Steiner > 0, "this input needs Steiner points");
            Assert.Null(TetFeatureSurface.Recover(new DMesh3(s, true), floor, 0, null));                          // the budget
            Assert.Null(TetFeatureSurface.Recover(new DMesh3(s, true), 1e3 * wrap.UsedAlpha, 1000, null));        // the floor: no edge may be split
            Assert.Null(TetFeatureSurface.Recover(new DMesh3(s, true), floor, 1000, () => true));                 // cancelled
        }

        // Slow: wrap, feature pass, recovery and two tetrahedralizations: 3.6 s alone, 5.1 s in the loaded full run (#1928)
        [Trait("Category", "Slow")]
        [Fact]
        public void Slot_NeedsEdgeSplits_AndStaysValidAndCloser()
        {
            DMesh3 slot = SlotShared.Value;
            var wrap = new MeshAlphaWrap(slot) { RelativeAlpha = 40, RelativeOffset = 600 };
            Assert.True(wrap.Compute());
            var fp = new AlphaWrapFeaturePass(new DMesh3(wrap.Result, true), slot, wrap.UsedAlpha, wrap.UsedOffset);
            Assert.True(fp.Compute());
            double floor = 0.125 * Math.Min(wrap.UsedOffset, wrap.UsedAlpha - wrap.UsedOffset);
            var r = TetFeatureSurface.Recover(fp.Mesh, floor, 1000, null);
            Assert.NotNull(r);
            Assert.True(r.MissingEdgesBefore > 0 && r.Steiner > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Surface));
            var tm = Make(slot); Run(tm);
            Assert.Equal(1, tm.Counts["crease_recovered"]);
            TetMeshingStage2Tests.Invariants(tm);
            // the slot's bottom edges (y = 0.3 and 0.5, z = 0.2) are closer to the boundary than with the rounded wrap
            var rounded = new MeshTetrahedralization(slot) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 40 }; Run(rounded);
            Func<MeshTetrahedralization, double> dist = m => {
                var tree = new DMeshAABBTree3(m.Result.ToSurfaceMesh(), true);
                double sum = 0; int n = 0;
                for (int i = 1; i < 12; ++i) foreach (double y in new[] { 0.3, 0.5 }) { tree.FindNearestTriangle(new Vector3d(0.1 * i, y, 0.2), out double d2); sum += Math.Sqrt(d2); n++; }
                return sum / n / m.UsedOffset;
            };
            Assert.True(dist(tm) < 0.5 * dist(rounded), dist(tm) + " against " + dist(rounded));
        }

        [Fact]
        public void WithALocalAlpha_StaysValid()
        {
            DMesh3 input = LShape();
            var tm = new MeshTetrahedralization(input) { MaxVolumeError = 0, RequireSameTopology = false, RelativeAlpha = 20, CreaseAngleDegrees = 30, MaxSurfaceDeviation = input.CachedBounds.DiagonalLength / 150 };
            Run(tm);
            TetMeshingStage2Tests.Invariants(tm);
            Assert.True(tm.Counts.ContainsKey("local_alpha_passes"));
            Assert.True(tm.Counts.ContainsKey("crease_recovered") || tm.Counts.ContainsKey("crease_recovery_failed"));
        }

        [Fact]
        public void Recover_RefusesASurfaceThatTouchesTheInput()
        {
            DMesh3 s = FeaturedSurface(out MeshAlphaWrap wrap);
            double floor = 0.125 * Math.Min(wrap.UsedOffset, wrap.UsedAlpha - wrap.UsedOffset);
            Assert.NotNull(TetFeatureSurface.Recover(new DMesh3(s, true), floor, 1000, null, LShape()));
            // an input that crosses the surface (the L-shape grown 10 %) is touched
            var big = new DMesh3(LShape(), true);
            foreach (int v in big.VertexIndices()) big.SetVertex(v, big.GetVertex(v) * 1.1);
            Assert.Null(TetFeatureSurface.Recover(new DMesh3(s, true), floor, 1000, null, big));
        }

        static string TetDifference(TetMesh3 a, TetMesh3 b)
        {
            if (a.Vertices.Count != b.Vertices.Count || a.Tets.Count != b.Tets.Count) return "sizes " + a.Vertices.Count + "/" + a.Tets.Count + " against " + b.Vertices.Count + "/" + b.Tets.Count;
            for (int i = 0; i < a.Vertices.Count; ++i) if (a.Vertices[i] != b.Vertices[i]) return "vertex " + i;
            for (int i = 0; i < a.Tets.Count; ++i) if (a.Tets[i] != b.Tets[i]) return "tet " + i;
            return "";
        }

        // #2442: the slot union in the boolean's own numbering and in random vertex / triangle orders (seeds 5, 22, 25 failed the recovery with
        // "split edge floor" before the input was put in a canonical order); the result is the same bit for bit, whichever the order.
        // Slow: one wrap, feature pass, recovery and tetrahedralization per order (4 orders)
        [Trait("Category", "Slow")]
        [Fact]
        public void Crease_ResultDoesNotDependOnInputIdOrder()
        {
            DMesh3 raw = BuildSlotUnion(minDegreeOrder: false);
            var reference = Make(raw); Run(reference);
            Assert.Equal(1, reference.Counts["crease_recovered"]);
            foreach (int seed in new[] { 5, 22, 25 }) {
                var tm = Make(Invariance.Permuted(raw, seed)); Run(tm);
                Assert.Equal(1, tm.Counts["crease_recovered"]);
                Assert.Equal("", TetDifference(reference.Result, tm.Result));
                Assert.Equal("", MeshRobustRepair.NotCleanReason(tm.Result.ToSurfaceMesh()));
            }
        }

        [Fact]
        public void Crease_ComputeTwice_KeepsTheInputAndTheResult()
        {
            DMesh3 input = LShape();
            DMesh3 before = new DMesh3(input, true);
            var tm = Make(input); Run(tm);
            Assert.Same(input, tm.Mesh);
            Assert.Equal("", Invariance.Difference(before, input));
            TetMesh3 first = tm.Result;
            Run(tm);
            Assert.Equal("", TetDifference(first, tm.Result));
        }

        [Fact]
        public void CanonicalOrder_IsTheSameForEveryIdOrder_AndForPowerOfTwoScales()
        {
            DMesh3 raw = LShape();
            DMesh3 canon = MeshCanonicalOrder.Copy(raw);
            for (int seed = 0; seed < 5; ++seed) {
                DMesh3 c = MeshCanonicalOrder.Copy(Invariance.Permuted(raw, seed));
                for (int v = 0; v < canon.VertexCount; ++v) Assert.Equal(canon.GetVertex(v), c.GetVertex(v));
                Assert.Equal(canon.TriangleCount, c.TriangleCount);
                for (int t = 0; t < canon.TriangleCount; ++t) Assert.Equal(canon.GetTriangle(t), c.GetTriangle(t));
            }
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                DMesh3 scaled = MeshCanonicalOrder.Copy(Invariance.Transformed(raw, s));
                DMesh3 expected = Invariance.Transformed(canon, s);
                for (int v = 0; v < canon.VertexCount; ++v) Assert.Equal(expected.GetVertex(v), scaled.GetVertex(v));
                for (int t = 0; t < canon.TriangleCount; ++t) Assert.Equal(expected.GetTriangle(t), scaled.GetTriangle(t));
            }
        }

        [Fact]
        public void CanonicalOrder_NegativeZeroIsZero_AndCoincidentVerticesKeepTheirIdOrder()
        {
            // -0.0 and +0.0 are one coordinate: the same mesh with one sign flipped gives the same numbering
            DMesh3 a = Box(0, 0, 0, 1, 1, 1), b = new DMesh3(a, true);
            foreach (int v in b.VertexIndices()) { Vector3d p = b.GetVertex(v); if (p.x == 0) b.SetVertex(v, new Vector3d(-0.0, p.y, p.z)); }
            DMesh3 ca = MeshCanonicalOrder.Copy(a), cb = MeshCanonicalOrder.Copy(b);
            for (int t = 0; t < ca.TriangleCount; ++t) Assert.Equal(ca.GetTriangle(t), cb.GetTriangle(t));
            // 200 coincident vertices: the old id decides, so triangle j (v_j, a_j, b_j) comes j-th (a_j sits at y = j)
            var m = new DMesh3();
            const int n = 200;
            for (int j = 0; j < n; ++j) {
                int v = m.AppendVertex(new Vector3d(0, 0, 1)), p = m.AppendVertex(new Vector3d(1, j, 0)), q = m.AppendVertex(new Vector3d(2, j, 0));
                m.AppendTriangle(v, p, q);
            }
            DMesh3 c = MeshCanonicalOrder.Copy(m);
            Assert.Equal(n, c.TriangleCount);
            for (int k = 0; k < n; ++k) {
                Index3i tri = c.GetTriangle(k);
                Assert.Equal(k, tri.a);
                Assert.Equal((double)k, c.GetVertex(tri.b).y);
            }
        }

        [Fact]
        public void CanonicalOrder_NormalizesSlotUnion_ForBothMasterAndMinDegreeOrder()
        {
            DMesh3 masterRaw = BuildSlotUnion(minDegreeOrder: false);
            DMesh3 stepBRaw = BuildSlotUnion(minDegreeOrder: true);
            DMesh3 masterCanon = CanonicalOrder(masterRaw);
            DMesh3 stepBCanon = CanonicalOrder(stepBRaw);
            // Vertex lists are bit-identical (same 24 vertices in lexicographic x/y/z order)
            Assert.Equal(masterCanon.VertexCount, stepBCanon.VertexCount);
            Assert.Equal(masterCanon.TriangleCount, stepBCanon.TriangleCount);
            for (int v = 0; v < masterCanon.VertexCount; ++v)
                Assert.Equal(masterCanon.GetVertex(v), stepBCanon.GetVertex(v));
            // Any vertex/triangle ID permutation produces the bit-identical canonical mesh
            DMesh3 perm = new DMesh3();
            var vmap = new Dictionary<int, int>();
            for (int v = stepBRaw.MaxVertexID - 1; v >= 0; --v)
                if (stepBRaw.IsVertex(v)) vmap[v] = perm.AppendVertex(stepBRaw.GetVertex(v));
            for (int t = stepBRaw.MaxTriangleID - 1; t >= 0; --t)
                if (stepBRaw.IsTriangle(t)) { Index3i tv = stepBRaw.GetTriangle(t); perm.AppendTriangle(vmap[tv.a], vmap[tv.b], vmap[tv.c]); }
            DMesh3 permCanon = CanonicalOrder(perm);
            Assert.Equal(stepBCanon.VertexCount, permCanon.VertexCount);
            Assert.Equal(stepBCanon.TriangleCount, permCanon.TriangleCount);
            for (int v = 0; v < stepBCanon.VertexCount; ++v)
                Assert.Equal(stepBCanon.GetVertex(v), permCanon.GetVertex(v));
            for (int t = 0; t < stepBCanon.TriangleCount; ++t)
                Assert.Equal(stepBCanon.GetTriangle(t), permCanon.GetTriangle(t));
            // 42 of 44 oriented triangles match identically (same cyclic triple); the only diff is the 1 cocircular 0.2x0.2 square diagonal on x = 1.2
            Func<Index3i, Index3i> cyclicMin = tv =>
                (tv.a < tv.b && tv.a < tv.c) ? tv : (tv.b < tv.c ? new Index3i(tv.b, tv.c, tv.a) : new Index3i(tv.c, tv.a, tv.b));
            var masterSet = new HashSet<Index3i>();
            foreach (int t in masterCanon.TriangleIndices()) masterSet.Add(cyclicMin(masterCanon.GetTriangle(t)));
            var stepBSet = new HashSet<Index3i>();
            foreach (int t in stepBCanon.TriangleIndices()) stepBSet.Add(cyclicMin(stepBCanon.GetTriangle(t)));
            int sameTris = 0;
            foreach (Index3i tv in stepBSet)
                if (masterSet.Contains(tv)) sameTris++;
            Assert.Equal(42, sameTris);
            // The 2 differing triangles on each side partition the same cocircular square on x = 1.2
            var diffM = new HashSet<int>();
            var diffB = new HashSet<int>();
            foreach (Index3i tv in masterSet) if (!stepBSet.Contains(tv)) { diffM.Add(tv.a); diffM.Add(tv.b); diffM.Add(tv.c); }
            foreach (Index3i tv in stepBSet) if (!masterSet.Contains(tv)) { diffB.Add(tv.a); diffB.Add(tv.b); diffB.Add(tv.c); }
            Assert.Equal(4, diffM.Count);
            Assert.Equal(diffM, diffB);
        }

        [Fact]
        public void Recover_OfARecoveredSurface_NeedsNothing()
        {
            DMesh3 s = FeaturedSurface(out MeshAlphaWrap wrap);
            double floor = 0.125 * Math.Min(wrap.UsedOffset, wrap.UsedAlpha - wrap.UsedOffset);
            var first = TetFeatureSurface.Recover(s, floor, 1000, null);
            Assert.NotNull(first);
            var again = TetFeatureSurface.Recover(first.Surface, floor, 0, null);
            Assert.NotNull(again);
            Assert.Equal(0, again.Steiner);
            Assert.Equal(0, again.MissingTrianglesBefore);
            Assert.Equal(0, again.MissingEdgesBefore);
        }
    }
}
