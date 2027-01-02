using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // TargetEdgeLength of SmoothedHoleFill and AutoHoleFill is 0 by default: the mean edge length of the hole's rim, not a fixed 2.5 that ignored
    // the size of the model
    public class SmoothedHoleFillDefaultLengthTests
    {
        // the unit sphere without its cap above 0.8, along a tilted axis; ball: a small ball below the opening that reaches through the plane of the rim,
        // so that every flat fill cuts it and only the smooth one goes over it
        static DMesh3 Cap(bool ball)
        {
            var sphere = new Sphere3Generator_NormalizedCube { EdgeVertices = 24 };
            sphere.Generate();
            DMesh3 m = sphere.MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            Vector3d n = new Vector3d(0.31, 0.17, 1).Normalized;
            Assert.True(new MeshPlaneCut(m, n * 0.8, n).Cut());
            if (ball) {
                var small = new Sphere3Generator_NormalizedCube { EdgeVertices = 8, Radius = 0.2 };
                small.Generate();
                DMesh3 b = small.MakeDMesh();
                new MergeCoincidentEdges(b).Apply();
                MeshTransforms.Translate(b, n * 0.65);
                MeshEditor.Append(m, b);
            }
            return m;
        }

        static EdgeLoop Hole(DMesh3 m) => Assert.Single(new MeshBoundaryLoops(m).Loops);

        static double MeanRim(DMesh3 m, EdgeLoop l) => l.Edges.Average(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1)));

        static DMesh3 Fill(DMesh3 input, double? length, out SmoothedHoleFill fill)
        {
            var m = new DMesh3(input);
            fill = new SmoothedHoleFill(m, Hole(m));
            if (length.HasValue) fill.TargetEdgeLength = length.Value;
            Assert.True(fill.Apply());
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            Assert.True(m.IsClosed());
            Assert.True(Invariance.AllFinite(m));
            return m;
        }

        public static System.Collections.Generic.IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void TheDefaultFill_IsTheSameAtEverySizeAndPlace(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 input = Cap(false);
            DMesh3 here = Fill(input, null, out SmoothedHoleFill a);
            DMesh3 there = Fill(Invariance.Transformed(input, s), null, out SmoothedHoleFill b);
            Assert.True(a.FillVertices.Length > 100);
            Assert.InRange(b.FillTriangles.Length, a.FillTriangles.Length * 0.9, a.FillTriangles.Length * 1.1);
            Assert.InRange(b.FillEdgeLength / s.Scale, a.FillEdgeLength * 0.9, a.FillEdgeLength * 1.1);
            if (s.IsExact)
                Assert.Equal("", Invariance.Difference(here, Invariance.MappedBack(there, s)));
        }

        [Fact]
        public void TheDefault_IsTheMeanEdgeOfTheRim_AndTheFieldStaysZero()
        {
            DMesh3 input = Cap(false);
            DMesh3 byDefault = Fill(input, null, out SmoothedHoleFill f);
            Assert.Equal(0, f.TargetEdgeLength);
            var loop = Hole(input);
            double sum = 0;
            for (int i = 0; i < loop.Vertices.Length; ++i)
                sum += input.GetVertex(loop.Vertices[i]).Distance(input.GetVertex(loop.Vertices[(i + 1) % loop.Vertices.Length]));
            DMesh3 asked = Fill(input, sum / loop.Vertices.Length, out _);
            Assert.Equal("", Invariance.Difference(byDefault, asked));
        }

        [Fact]
        public void OneInstance_TakesTheLengthOfEachHole()
        {
            DMesh3 m = Cap(false), large = Cap(false);
            MeshTransforms.Scale(large, 100);
            MeshTransforms.Translate(large, new Vector3d(500, 0, 0));
            MeshEditor.Append(m, large);
            var loops = new MeshBoundaryLoops(m).Loops.OrderBy(l => MeanRim(m, l)).ToList();
            double first = MeanRim(m, loops[0]), second = MeanRim(m, loops[1]);
            var f = new SmoothedHoleFill(m, loops[0]);
            Assert.True(f.Apply());
            Assert.InRange(f.FillEdgeLength, 0.6 * first, 1.6 * first);
            f.FillLoop = loops[1];
            Assert.True(f.Apply());
            Assert.InRange(f.FillEdgeLength, 0.6 * second, 1.6 * second);
            Assert.True(m.IsClosed());
        }

        [Fact]
        public void AThrowingApply_LeavesTheFieldAtZero()
        {
            DMesh3 m = Cap(false);
            var f = new SmoothedHoleFill(m, Hole(m)) { ConfigureRemesherF = (r, before) => throw new InvalidOperationException("stop") };
            Assert.Throws<InvalidOperationException>(() => f.Apply());
            Assert.Equal(0, f.TargetEdgeLength);
        }

        // (no length to take: every corner of the rim at one place)
        [Fact]
        public void ARimWithoutLength_IsRefused()
        {
            DMesh3 m = Cap(false);
            EdgeLoop loop = Hole(m);
            foreach (int v in loop.Vertices) m.SetVertex(v, new Vector3d(0, 0, 1));
            var before = new DMesh3(m);
            var f = new SmoothedHoleFill(m, loop);
            Assert.False(f.Apply());
            Assert.Equal(0, f.TargetEdgeLength);
            Assert.Equal("", Invariance.Difference(before, m));
        }

        [Fact]
        public void AutoHoleFill_ReachingTheSmoothFill_IsTheSameAtEverySize()
        {
            DMesh3 input = Cap(true);
            int[] added = new int[2];
            double[] size = { 1, 256 };
            for (int k = 0; k < 2; ++k) {
                var m = new DMesh3(input);
                MeshTransforms.Scale(m, size[k]);
                int before = m.TriangleCount;
                var f = new AutoHoleFill(m, new MeshBoundaryLoops(m).Loops[0]);
                Assert.True(f.Apply());
                Assert.Equal("smoothed", f.UsedFill);
                Assert.True(m.IsClosed());
                Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
                added[k] = m.TriangleCount - before;
            }
            Assert.True(added[0] > 1000);
            Assert.Equal(added[0], added[1]);
        }

        // a tube closed below and open on top, with n corners around: the missing part is the flat disc at z = 0. ring: a flat strip of that width
        // around the hole, then the tube's side
        static DMesh3 Tube(int n = 24, double ring = 0)
        {
            var rings = new System.Collections.Generic.List<(double r, double z)> { (1, 0) };
            if (ring > 0) rings.Add((1 + ring, 0));
            rings.Add((1 + ring, -4));
            rings.Add((1 + ring, -6));
            var m = new DMesh3();
            foreach (var (r, z) in rings)
                for (int i = 0; i < n; ++i)
                    m.AppendVertex(new Vector3d(r * Math.Cos(2 * Math.PI * i / n), r * Math.Sin(2 * Math.PI * i / n), z));
            for (int k = 0; k + 1 < rings.Count; ++k)
                for (int i = 0; i < n; ++i) {
                    int a = k * n + i, b = k * n + (i + 1) % n;
                    m.AppendTriangle(a, a + n, b + n);
                    m.AppendTriangle(a, b + n, b);
                }
            int bottom = m.AppendVertex(new Vector3d(0, 0, -6)), last = (rings.Count - 1) * n;
            for (int i = 0; i < n; ++i)
                m.AppendTriangle(bottom, last + (i + 1) % n, last + i);
            return m;
        }

        // the same horn from a flat face around the hole that ends at a sharp edge: there the surface at the rim leans fully into the hole
        [Fact]
        public void TheDefaultFill_OfAHoleInAFlatFace_IsNoHorn()
        {
            DMesh3 input = Tube(40, 0.1);
            DMesh3 m = Fill(input, null, out SmoothedHoleFill f);
            Assert.True(f.RefinedAndFaired);
            foreach (int vid in f.FillVertices)
                Assert.InRange(m.GetVertex(vid).z, -0.2, 0.2);
            Fill(input, MeanRim(input, Hole(input)), out SmoothedHoleFill asked);
            Assert.True(asked.FillRise > 1);
        }

        // with the edge length of the rim the smoothing draws the slope of the walls out into a horn; the default takes the faired fill instead,
        // a length that the caller sets is followed as before
        [Theory]
        [MemberData(nameof(Frames))]
        public void TheDefaultFill_OfAnOpenTube_IsNoHorn(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 input = Tube();
            DMesh3 there = Fill(Invariance.Transformed(input, s), null, out SmoothedHoleFill f);
            Assert.True(f.RefinedAndFaired);
            Assert.True(f.FillVertices.Length > 0);
            DMesh3 back = Invariance.MappedBack(there, s);
            foreach (int vid in f.FillVertices)
                Assert.InRange(back.GetVertex(vid).z, -0.2, 0.2);
            if (s.IsExact)
                Assert.Equal("", Invariance.Difference(Fill(input, null, out _), back));
        }

        [Fact]
        public void ASetLength_KeepsTheSmoothFillOfTheOpenTube()
        {
            DMesh3 input = Tube();
            Fill(input, MeanRim(input, Hole(input)), out SmoothedHoleFill f);
            Assert.False(f.RefinedAndFaired);
            Assert.True(f.FillRise > 1);
        }

        // an ellipsoid without one end rises that far too. Its sides lean towards each other, little at the cut near its middle, so the smooth fill is right
        // and stays; at a fine rim the faired fill is nearly flat, so it can't be told from a cured horn by its height
        [Theory]
        [InlineData(2, 0.2, 24)]
        [InlineData(2, 0.6, 24)]
        [InlineData(4, 0.2, 16)]
        [InlineData(2, 0.6, 48)]
        public void TheDefaultFill_OfAHighDome_StaysSmooth(double stretch, double cut, int vertices)
        {
            var sphere = new Sphere3Generator_NormalizedCube { EdgeVertices = vertices };
            sphere.Generate();
            DMesh3 input = sphere.MakeDMesh();
            new MergeCoincidentEdges(input).Apply();
            foreach (int v in input.VertexIndices()) {
                Vector3d p = input.GetVertex(v);
                input.SetVertex(v, new Vector3d(p.x, p.y, stretch * p.z));
            }
            Assert.True(new MeshPlaneCut(input, new Vector3d(0, 0, stretch * cut), Vector3d.AxisZ).Cut());
            Fill(input, null, out SmoothedHoleFill f);
            Assert.False(f.RefinedAndFaired);
            Assert.True(f.FillRise > 0.25);
        }

        // a flat hole with many rim edges is meshed in its plane at once, with triangles like the rim: remeshing 1,000 rim edges took 34 s
        [Theory]
        [MemberData(nameof(Frames))]
        public void ALargeFlatHole_IsMeshedInItsPlane_WithEdgesLikeTheRim(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 input = Tube(400, 0.5);
            DMesh3 there = Fill(Invariance.Transformed(input, s), null, out SmoothedHoleFill f);
            Assert.True(f.FilledInPlane);
            Assert.False(f.RefinedAndFaired);
            DMesh3 back = Invariance.MappedBack(there, s);
            double rim = 2 * Math.Sin(Math.PI / 400);
            foreach (int tid in f.FillTriangles) {
                Index3i t = back.GetTriangle(tid);
                for (int k = 0; k < 3; ++k)
                    Assert.InRange(back.GetVertex(t[k]).Distance(back.GetVertex(t[(k + 1) % 3])), 0.3 * rim, 2 * rim);
            }
            // (the area of the disc by equilateral triangles of the rim's length is 29,400)
            Assert.InRange(f.FillTriangles.Length, 26000, 33000);
            foreach (int vid in f.FillVertices)
                Assert.InRange(back.GetVertex(vid).z, -1e-3, 1e-3);
            if (s.IsExact) {
                DMesh3 here = Fill(input, null, out _);
                Assert.Equal("", Invariance.Difference(here, back));
            }
        }

        [Fact]
        public void ALargeHole_ThatIsNotFlat_OrHasALengthSet_IsNotMeshedInItsPlane()
        {
            DMesh3 wavy = Tube(400, 0.5);
            for (int i = 0; i < 400; ++i)
                wavy.SetVertex(i, wavy.GetVertex(i) + new Vector3d(0, 0, 0.05 * Math.Sin(3 * 2 * Math.PI * i / 400)));
            Fill(wavy, null, out SmoothedHoleFill f);
            Assert.False(f.FilledInPlane);
            DMesh3 flat = Tube(400, 0.5);
            Fill(flat, 0.1, out SmoothedHoleFill asked);
            Assert.False(asked.FilledInPlane);
        }

        // a flat mesh that is not sound is taken back, with its vertices, before the usual fill
        [Fact]
        public void ALargeFlatHole_WhoseFlatMeshIsDeclined_GetsTheUsualFill()
        {
            DMesh3 m = Tube(400, 0.5);
            var f = new SmoothedHoleFill(m, Hole(m)) { DeclineFlatForTests = true };
            Assert.True(f.Apply());
            Assert.False(f.FilledInPlane);
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            Assert.True(m.IsClosed());
            foreach (int vid in m.VertexIndices())
                Assert.True(m.GetVtxEdgeCount(vid) > 0);
        }

        // half a ball cut at or near its middle: the sides lean in little or not at all, the missing part is a dome, and no flat lid or faired fill
        // replaces it, with 400 rim edges or fewer
        [Theory]
        [InlineData(52, 0.0)]
        [InlineData(48, 0.01)]
        [InlineData(56, 0.01)]
        [InlineData(50, -0.3)]
        public void ALargeDomedHole_GetsNoFlatLid(int vertices, double cut)
        {
            var sphere = new Sphere3Generator_NormalizedCube { EdgeVertices = vertices };
            sphere.Generate();
            DMesh3 input = sphere.MakeDMesh();
            new MergeCoincidentEdges(input).Apply();
            Assert.True(new MeshPlaneCut(input, new Vector3d(0, 0, cut), Vector3d.AxisZ).Cut());
            DMesh3 m = Fill(input, null, out SmoothedHoleFill f);
            Assert.False(f.FilledInPlane);
            Assert.False(f.RefinedAndFaired);
            Assert.True(f.FillVertices.Max(v => m.GetVertex(v).z) > cut + 0.25);
        }

        // vertex colours would be lost on the new vertices of a flat mesh: such a hole is remeshed as before
        [Fact]
        public void ALargeFlatHole_OfAColouredMesh_IsRemeshed()
        {
            DMesh3 m = Tube(400, 0.5);
            m.EnableVertexColors(new Vector3f(1, 0, 0));
            var f = new SmoothedHoleFill(m, Hole(m));
            Assert.True(f.Apply());
            Assert.False(f.FilledInPlane);
            foreach (int v in f.FillVertices)
                Assert.True(m.GetVertexColor(v).x > 0.9f);
        }

        // where the faired fill is too high as well, the smooth one is put back whole
        [Fact]
        public void AHorn_WhoseFairedFillIsAsHigh_StaysAsItWas()
        {
            DMesh3 m = Tube(40, 0.1);
            var f = new SmoothedHoleFill(m, Hole(m)) { KeepSmoothForTests = true };
            Assert.True(f.Apply());
            Assert.False(f.RefinedAndFaired);
            Assert.True(f.FillRise > 1);
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            Assert.True(m.IsClosed());
            foreach (int v in m.VertexIndices())
                Assert.True(m.GetVtxEdgeCount(v) > 0);
        }

        // the same egg cut along its own edges: the rim is jagged, and the edges on the flanks of its teeth run up the steep side. They must not make the
        // surface look as if it ran flat into the hole (a mean over single edges read 0.63 to 0.77 where the sides stand at 0.25 to 0.45)
        [Theory]
        [InlineData(2.3, 0.83, 20)]
        [InlineData(3.24, 0.836, 18)]
        [InlineData(3.4, 0.667, 32)]
        public void TheDefaultFill_OfAHighDome_WithAJaggedRim_StaysSmooth(double stretch, double cut, int vertices)
        {
            var sphere = new Sphere3Generator_NormalizedCube { EdgeVertices = vertices };
            sphere.Generate();
            DMesh3 input = sphere.MakeDMesh();
            new MergeCoincidentEdges(input).Apply();
            foreach (int tid in input.TriangleIndices().ToArray())
                if (input.GetTriCentroid(tid).z > cut) input.RemoveTriangle(tid);
            foreach (int v in input.VertexIndices()) {
                Vector3d p = input.GetVertex(v);
                input.SetVertex(v, new Vector3d(p.x, p.y, stretch * p.z));
            }
            Fill(input, null, out SmoothedHoleFill f);
            Assert.False(f.RefinedAndFaired);
            Assert.True(f.FillRise > 0.25);
        }

        // teeth with long flanks: the lean is read over a stretch of the rim that grows with it, so that the flanks do not read the steep side as flat
        // (the sides stand at 0.31; over one edge to each side they read 0.76, past the 0.6 from which a surface counts as running flat into the hole)
        [Fact]
        public void TheLean_OfARimWithLongTeeth_IsThatOfTheSide()
        {
            var sphere = new Sphere3Generator_NormalizedCube { EdgeVertices = 32 };
            sphere.Generate();
            DMesh3 m = sphere.MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            foreach (int tid in m.TriangleIndices().ToArray()) {
                Vector3d c = m.GetTriCentroid(tid);
                if (c.z > 0.83 + 0.15 * Math.Sign(Math.Sin(6 * Math.Atan2(c.y, c.x)))) m.RemoveTriangle(tid);
            }
            foreach (int v in m.VertexIndices().ToArray()) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, new Vector3d(p.x, p.y, 3.4 * p.z));
            }
            EdgeLoop hole = Hole(m);
            Assert.InRange(new SmoothedHoleFill(m, hole).rim_lean(hole), 0.2, 0.45);
        }

        // a part standing in the opening: the flat mesh would cross it, so it is taken back and the mesh is as before
        [Fact]
        public void TheFlatMesh_ThroughAPartInTheOpening_IsTakenBack()
        {
            DMesh3 m = Tube(400, 0.5);
            EdgeLoop hole = Hole(m);
            var box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.1, 0.1, 0.3)) };
            box.Generate();
            MeshEditor.Append(m, box.MakeDMesh());
            var before = new DMesh3(m);
            var f = new SmoothedHoleFill(m, hole) { TargetEdgeLength = MeanRim(m, hole) };
            Assert.False(f.flat_at_once(hole));
            Assert.False(f.FilledInPlane);
            Assert.Equal(before.TriangleCount, m.TriangleCount);
            Assert.Equal(before.VertexCount, m.VertexCount);
        }

        // a rim that is only nearly flat (0.7 of its edge length high) is not pressed into a plane
        [Fact]
        public void TheFlatMesh_OfARimThatIsNotQuiteFlat_IsNotMade()
        {
            DMesh3 m = Tube(400, 0.5);
            for (int i = 0; i < 800; ++i)
                m.SetVertex(i, m.GetVertex(i) + new Vector3d(0, 0, 0.0055 * Math.Sin(2 * 2 * Math.PI * i / 400)));
            EdgeLoop hole = Hole(m);
            Assert.False(new SmoothedHoleFill(m, hole) { TargetEdgeLength = MeanRim(m, hole) }.flat_at_once(hole));
        }

        // the sides fall away by 10 degrees: not inside a flat face
        [Fact]
        public void ALargeHole_WithSidesFallingAway_IsNotMeshedInItsPlane()
        {
            DMesh3 m = Tube(400, 0.5);
            for (int i = 400; i < 800; ++i)
                m.SetVertex(i, m.GetVertex(i) - new Vector3d(0, 0, 0.5 * Math.Tan(10 * MathUtil.Deg2Rad)));
            Fill(m, null, out SmoothedHoleFill f);
            Assert.False(f.FilledInPlane);
        }

        [Fact]
        public void TheFlatMesh_SetsTheNormalsOfItsNewVerticesAndKeepsRimNormals()
        {
            DMesh3 m = Tube(400, 0.5);
            m.EnableVertexNormals(Vector3f.AxisX);
            foreach (int v in m.VertexIndices())
                m.SetVertexNormal(v, Vector3f.AxisX);
            EdgeLoop hole = Hole(m);
            var f = new SmoothedHoleFill(m, hole);
            Assert.True(f.Apply());
            Assert.True(f.FilledInPlane);
            Assert.NotEmpty(f.FillVertices);
            foreach (int v in f.FillVertices)
                Assert.True(m.GetVertexNormal(v).z > 0.99f);
            foreach (int v in hole.Vertices)
                Assert.Equal(Vector3f.AxisX, m.GetVertexNormal(v));
        }

        [Fact]
        public void ALargeFlatHole_OfAMeshWithTextureCoordinates_IsRemeshed()
        {
            DMesh3 m = Tube(400, 0.5);
            m.EnableVertexUVs(new Vector2f(0.5f, 0.5f));
            var f = new SmoothedHoleFill(m, Hole(m));
            Assert.True(f.Apply());
            Assert.False(f.FilledInPlane);
        }
    }
}
