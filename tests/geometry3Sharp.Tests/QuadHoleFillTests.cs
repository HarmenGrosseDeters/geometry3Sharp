using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// QuadHoleFill (#2338 option A, docs/design/QUAD_EXTRACTION_GUARANTEE.md section 8): the fallback that closes the holes of a closed input's
    /// open result, on hand-built polygon meshes, and its effect in QuadRemesher (only where the result was refused before)
    /// </summary>
    public class QuadHoleFillTests
    {
        static Vector3d Corner(int i) => new Vector3d(i & 1, (i >> 1) & 1, (i >> 2) & 1);

        // the faces of the unit cube, counter-clockwise from outside
        static readonly int[][] CubeFaces = {
            new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 } };

        static DPolyMesh Poly(IEnumerable<Vector3d> vertices, IEnumerable<int[]> faces)
        {
            var pm = new DPolyMesh();
            foreach (Vector3d v in vertices) pm.AppendVertex(v);
            foreach (int[] f in faces) pm.AppendFace(f);
            return pm;
        }

        static DPolyMesh Cube(params int[] without) => Poly(Enumerable.Range(0, 8).Select(Corner), CubeFaces.Where((f, i) => !without.Contains(i)));

        // the input surface: the cube triangulated (Euler characteristic 2), outward normals
        static DMesh3 CubeSurface(bool inward = false)
        {
            DMesh3 m = Cube().ToDMesh3(out int[] _);
            if (inward) m.ReverseOrientation();
            return m;
        }

        static void AssertClosedResult(DPolyMesh r, int euler)
        {
            Assert.NotNull(r);
            Assert.Null(QuadRemesher.OpenReason(r));
            PolyMeshMetrics pm = PolyMeshMetrics.Compute(r);
            Assert.True(pm.IsManifold);
            Assert.Equal(euler, pm.EulerCharacteristic);
            Assert.True(pm.MaxSides <= 6);
        }

        [Fact]
        public void OneMissingFace_IsFilled()
        {
            DPolyMesh r = QuadHoleFill.TryClose(Cube(1), CubeSurface(), 6, out int added, out string why);
            Assert.Null(why);
            Assert.Equal(1, added);
            AssertClosedResult(r, 2);
            Assert.Equal(6, r.FaceCount);
        }

        // without the top, front and back faces the hole has 8 sides and is bent (a U over three sides of the cube), so it is no simple polygon in
        // the plane of its normal: the shortest chord whose two parts face the surface splits it into a quad and a hexagon
        [Fact]
        public void HoleAboveMaxSides_IsSplit()
        {
            DPolyMesh open = Cube(1, 2, 3);
            List<int[]> holes = QuadHoleFill.Holes(Enumerable.Range(0, open.FaceCount).Select(f => FaceOf(open, f)).ToList());
            Assert.Equal(new[] { 8 }, holes.Select(h => h.Length).ToArray());
            DPolyMesh r = QuadHoleFill.TryClose(open, CubeSurface(), 6, out int added, out string why);
            Assert.Null(why);
            Assert.Equal(2, added);
            AssertClosedResult(r, 2);
            Assert.Equal(new[] { 4, 4, 4, 4, 6 }, Enumerable.Range(0, r.FaceCount).Select(f => FaceOf(r, f).Length).OrderBy(x => x).ToArray());
        }

        // an octahedron without two faces that share only the top vertex: two holes pinched at it, each closed on its own
        [Fact]
        public void HolesPinchedAtAVertex_AreFilledApart()
        {
            Vector3d[] v = { new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(-1, 0, 0), new Vector3d(0, -1, 0), new Vector3d(0, 0, 1), new Vector3d(0, 0, -1) };
            int[][] faces = { new[] { 0, 1, 4 }, new[] { 1, 2, 4 }, new[] { 2, 3, 4 }, new[] { 3, 0, 4 }, new[] { 1, 0, 5 }, new[] { 2, 1, 5 }, new[] { 3, 2, 5 }, new[] { 0, 3, 5 } };
            DMesh3 surface = Poly(v, faces).ToDMesh3(out int[] _);
            DPolyMesh open = Poly(v, faces.Where((f, i) => i != 0 && i != 2));
            List<int[]> holes = QuadHoleFill.Holes(Enumerable.Range(0, open.FaceCount).Select(f => FaceOf(open, f)).ToList());
            Assert.Equal(new[] { 3, 3 }, holes.Select(h => h.Length).ToArray());
            DPolyMesh r = QuadHoleFill.TryClose(open, surface, 6, out int added, out string why);
            Assert.Null(why);
            Assert.Equal(2, added);
            AssertClosedResult(r, 2);
        }

        // A3 and the area guard: with the surface turned inside out, every fill of the missing top faces away, so the hole is merged with
        // original faces until the fill faces that surface; the merged fill is bent over the cube's edges and its triangles cover 1.138 of the
        // input's area, above MaxAreaRatio: refused
        [Fact]
        public void MergedFillAboveTheAreaBound_IsRefused()
        {
            Assert.Null(QuadHoleFill.TryClose(Cube(1), CubeSurface(inward: true), 6, out int added, out string why));
            Assert.Equal(0, added);
            Assert.Equal("area 1.138 of the input's", why);
        }

        // a double cover is refused: a cube with only its bottom face left and the surface turned inside out, whose fill is a pillow of two faces
        // over the bottom (closed, Euler characteristic 2, but it covers 0.333 of the input, below MinOpenCoverage)
        [Fact]
        public void PillowOverOneFace_IsRefused()
        {
            Assert.Null(QuadHoleFill.TryClose(Cube(1, 2, 3, 4, 5), CubeSurface(inward: true), 6, out int added, out string why));
            Assert.Equal(0, added);
            Assert.Equal("coverage 0.333", why);
        }

        // the refusals: a surface of another Euler characteristic, an edge with three faces
        [Fact]
        public void OtherEulerCharacteristic_IsRefused()
        {
            DMesh3 two = CubeSurface(); DMesh3 shifted = CubeSurface();
            MeshTransforms.Translate(shifted, new Vector3d(3, 0, 0));
            MeshEditor.Append(two, shifted);                    // two cubes: Euler characteristic 4
            Assert.Null(QuadHoleFill.TryClose(Cube(1), two, 6, out int _, out string why));
            Assert.StartsWith("Euler", why);
        }

        [Fact]
        public void EdgeWithThreeFaces_IsRefused()
        {
            DPolyMesh open = Poly(Enumerable.Range(0, 8).Select(Corner), CubeFaces.Skip(1).Concat(new[] { new[] { 0, 1, 5, 4 } }));
            Assert.Null(QuadHoleFill.TryClose(open, CubeSurface(), 6, out int _, out string why));
            Assert.Equal("an edge has more than two faces", why);
        }

        // a hole above the cap (MaxHoleSides x maxSides = 48 sides) is a region the extraction lost, not a dropped face: a prism of 60 sides
        // without its top cap is refused at once (and the split's O(n^3) work per chord stays bounded)
        [Fact]
        public void HoleAboveTheCap_IsRefused()
        {
            const int n = 60;
            var v = new List<Vector3d>();
            for (int i = 0; i < n; ++i) v.Add(new Vector3d(Math.Cos(2 * Math.PI * i / n), Math.Sin(2 * Math.PI * i / n), 0));
            for (int i = 0; i < n; ++i) v.Add(v[i] + new Vector3d(0, 0, 1));
            var sides = Enumerable.Range(0, n).Select(i => new[] { i, (i + 1) % n, n + (i + 1) % n, n + i }).ToList();
            int[] bottom = Enumerable.Range(0, n).Reverse().ToArray(), top = Enumerable.Range(n, n).ToArray();
            DMesh3 surface = Poly(v, sides.Concat(new[] { bottom, top })).ToDMesh3(out int[] _);
            var sw = System.Diagnostics.Stopwatch.StartNew();
            Assert.Null(QuadHoleFill.TryClose(Poly(v, sides.Concat(new[] { bottom })), surface, 6, out int added, out string why));
            Assert.Equal("a hole of 60 sides, above 48", why);
            Assert.True(sw.Elapsed.TotalSeconds < 1);
        }

        // the input's Euler characteristic counts the vertices with triangles: an isolated vertex of the input does not make the fill differ
        [Fact]
        public void IsolatedInputVertex_DoesNotChangeTheEulerCharacteristic()
        {
            DMesh3 surface = CubeSurface();
            surface.AppendVertex(new Vector3d(5, 5, 5));
            DPolyMesh r = QuadHoleFill.TryClose(Cube(1), surface, 6, out int added, out string why);
            Assert.Null(why);
            AssertClosedResult(r, 2);
        }

        // far from the origin, small: a cube of side 2^-14 at 2^26 from the origin (2^12 ulps of its coordinates per side): the missing face is
        // filled as at the origin (the Newell normals are taken relative to a vertex of the loop; with distinct vertices the sum from absolute
        // positions keeps its sign too, so this is a regression check, not a mutant killer)
        [Fact]
        public void HoleFarFromTheOrigin_IsFilled()
        {
            double side = Math.Pow(2, -14); var shift = new Vector3d(Math.Pow(2, 26), 3 * Math.Pow(2, 25), Math.Pow(2, 24));
            Func<int, Vector3d> at = i => side * Corner(i) + shift;
            DPolyMesh open = Poly(Enumerable.Range(0, 8).Select(at), CubeFaces.Where((f, i) => i != 1));
            DMesh3 surface = Poly(Enumerable.Range(0, 8).Select(at), CubeFaces).ToDMesh3(out int[] _);
            DPolyMesh r = QuadHoleFill.TryClose(open, surface, 6, out int added, out string why);
            Assert.Null(why);
            Assert.Equal(1, added);
            AssertClosedResult(r, 2);
        }

        // a vertex with two fans that the fill does not join: two square pyramids touching at their apex, without their bases; the holes close,
        // but the apex stays a vertex of two fans: refused
        [Fact]
        public void VertexOfTwoFans_IsRefused()
        {
            var v = new List<Vector3d> { Vector3d.Zero };
            for (int i = 0; i < 4; ++i) v.Add(new Vector3d(CornerXY(i).x, CornerXY(i).y, -1));
            for (int i = 0; i < 4; ++i) v.Add(new Vector3d(CornerXY(i).x, CornerXY(i).y, 1));
            var sides = new List<int[]>();
            for (int i = 0; i < 4; ++i) { sides.Add(new[] { 0, 1 + i, 1 + (i + 1) % 4 }); sides.Add(new[] { 0, 5 + (i + 1) % 4, 5 + i }); }
            var bases = new List<int[]> { new[] { 4, 3, 2, 1 }, new[] { 5, 6, 7, 8 } };
            DMesh3 surface = Poly(v, sides.Concat(bases)).ToDMesh3(out int[] _);
            Assert.Null(QuadHoleFill.TryClose(Poly(v, sides), surface, 6, out int added, out string why));
            Assert.StartsWith("not manifold", why);
        }

        static Vector2d CornerXY(int i) => new Vector2d(new[] { 1, 0, -1, 0 }[i], new[] { 0, 1, 0, -1 }[i]);

        static int[] FaceOf(DPolyMesh r, int f)
        {
            int[] offs = r.FaceOffsets.ToArray(), idx = r.FaceIndices.ToArray();
            return idx.Skip(offs[f]).Take(offs[f + 1] - offs[f]).ToArray();
        }

        // ------------------------------------------------------------------------------------------------ in QuadRemesher

        static QuadRemesher Plate(int seed, bool fallback = true)
        {
            DMesh3 m = QuadBooleanScenarioShapes.Shape("plate");
            if (seed > 0) m = QuadBooleanScenarioShapes.RandomTieFlips(m, seed);
            new Reducer(m).ReduceToTriangleCount(m.TriangleCount / 3);
            return new QuadRemesher(new DMesh3(m, true)) { TargetEdgeLength = QuadBooleanScenarioShapes.TargetOf("plate"), HoleFallback = fallback };
        }

        // a result that closes without the fallback is the same bit for bit with it (the fallback runs only at the refusal): the plate seeds
        // that close, and the wedge and twin-box seeds of #2339
        public static IEnumerable<object[]> ClosedToday()
        {
            yield return new object[] { "plate", 6 };
            yield return new object[] { "plate", 8 };
            foreach (int s in new[] { 0, 1, 2 }) { yield return new object[] { "wedge", s }; yield return new object[] { "twin-box", s }; }
        }

        [Theory, MemberData(nameof(ClosedToday))]
        public void ClosedResult_IsTheSameWithTheFallback(string name, int seed)
        {
            QuadRemesher off = QuadExtractionInvariantsTests.CaseOf(name, seed); off.HoleFallback = false; off.Compute();
            QuadRemesher on = QuadExtractionInvariantsTests.CaseOf(name, seed); on.Compute();
            Assert.Equal(QuadRemeshStatus.Success, off.Status);
            Assert.Equal(0, on.FallbackFaces);
            Assert.Equal(QuadBooleanScenarioShapes.Hash(off.Result), QuadBooleanScenarioShapes.Hash(on.Result));
        }

        // invariance over Similarity.All() of a run the fallback closes (plate seed 0): under the 2^k scales the same polygon mesh bit for bit
        // (scaled) and the same number of fallback faces; in the other frames closed, or refused with a reason
        public static IEnumerable<object[]> Frames() => Similarity.Names();

        // the identity run, shared by the frames
        static readonly Lazy<QuadRemesher> Plate0 = new Lazy<QuadRemesher>(() => { QuadRemesher q = Plate(0); q.Compute(); return q; });

        [Theory, MemberData(nameof(Frames))]
        public void FallbackResult_IsInvariantUnderSimilarities(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            QuadRemesher a = Plate0.Value;
            QuadRemesher b = Plate(0);
            b.Mesh = Invariance.Transformed(b.Mesh, sim); b.TargetEdgeLength *= sim.Scale;
            b.Compute();
            if (sim.IsExact) {
                Assert.Equal(a.Status, b.Status);
                Assert.Equal(a.FallbackFaces, b.FallbackFaces);
                Assert.Equal(QuadBooleanScenarioShapes.Hash(a.Result), QuadBooleanScenarioShapes.Hash(b.Result, sim.Scale));
                return;
            }
            if (b.Status == QuadRemeshStatus.Success) { QuadBooleanScenarioShapes.AssertClosed(b, -2, frame); return; }
            Assert.Equal(QuadRemeshStatus.NoFaces, b.Status);
            Assert.False(string.IsNullOrEmpty(b.Error));          // (eg "no face was extracted" in the rotated UTM frame at 1e-3)
        }

        // reuse: one instance computes the fallback case, a case that closes without it and the fallback case again, each as a fresh instance
        [Fact]
        public void FallbackResult_ReusedInstance_EqualsFreshInstance()
        {
            QuadRemesher fresh0 = Plate0.Value, fresh6 = Plate(6);
            fresh6.Compute();
            QuadRemesher qr = Plate(0);
            qr.Compute();
            Assert.Equal(QuadBooleanScenarioShapes.Hash(fresh0.Result), QuadBooleanScenarioShapes.Hash(qr.Result));
            foreach (QuadRemesher expected in new[] { fresh6, fresh0 }) {
                qr.Mesh = expected.Mesh;
                qr.Compute();
                Assert.Equal(expected.Status, qr.Status);
                Assert.Equal(expected.FallbackFaces, qr.FallbackFaces);
                Assert.Equal(QuadBooleanScenarioShapes.Hash(expected.Result), QuadBooleanScenarioShapes.Hash(qr.Result));
            }
        }

        // the backstop's cases of #1797 and #2353, closed now: the unit box of 11 x 11 vertices per side with a given Field (no refinement; A2
        // fills its dropped faces), and the refined profile whose polygon result does not triangulate closed (A4 splits the blocked face)
        [Fact]
        public void GivenFieldOpenResult_ClosesByTheFallback()
        {
            DMesh3 m = QuadBooleanScenarioShapes.Box(Vector3d.Zero, Vector3d.One, 11);
            var cf = new CrossField(m);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            var qr = new QuadRemesher(m) { Field = cf, TargetEdgeLength = 0.1 };
            qr.Compute();
            QuadBooleanScenarioShapes.AssertClosed(qr, 2, "box-ev11 with a given field");
            Assert.True(qr.FallbackFaces > 0);
            Assert.Equal(0, qr.RefinementSplits);
        }

        [Fact]
        public void BlockedFace_IsSplitByTheFallback()
        {
            QuadRemesher qr = QuadExtractionInvariantsTests.CaseOf("profile 16 2 refined", 0);
            qr.Compute();
            QuadBooleanScenarioShapes.AssertClosed(qr, 0, "profile 16 2 refined");
            Assert.True(qr.FallbackFaces > 0);
        }

        // a refused plate seed closes by the fallback: closed, the input's Euler characteristic, and without the fallback it was refused
        [Fact]
        public void RefusedPlate_ClosesByTheFallback()
        {
            QuadRemesher off = Plate(0, fallback: false); off.Compute();
            Assert.Equal(QuadRemeshStatus.NoFaces, off.Status);
            QuadRemesher on = Plate(0); on.Compute();
            QuadBooleanScenarioShapes.AssertClosed(on, -2, "plate seed 0");
            Assert.True(on.FallbackFaces > 0);
        }
    }
}
