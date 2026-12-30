using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4178: where the triangles around the hole are remeshed, an opening next to it was worn wider by the smoothing and the remeshing, and
    // Apply() returned true. Its rim stays as it is now, and a fill whose region comes apart is refused
    public class SmoothedHoleFillOtherOpeningTests
    {
        // a box of 3 x 3 x 1 with a square hole in the top and a second opening of one triangle, rings edges away from the hole (0: they
        // share a vertex); obstacle: a second body stands in the hole and ends in its plane, so that no fill inside the hole is possible
        static DMesh3 Part(int rings, bool obstacle, out EdgeLoop hole)
        {
            var box = new GridBox3Generator { Box = new Box3d(new Vector3d(1.5, 1.5, 0.5), new Vector3d(1.5, 1.5, 0.5)), EdgeVertices = 10, NoSharedVertices = false };
            box.Generate();
            DMesh3 m = box.MakeDMesh();
            Func<int, bool> top = t => m.GetTriCentroid(t).z > 0.999999;
            foreach (int t in m.TriangleIndices().ToList()) {
                Vector3d c = m.GetTriCentroid(t);
                if (top(t) && Math.Abs(c.x - 1.5) < 0.5 && Math.Abs(c.y - 1.5) < 0.5)
                    m.RemoveTriangle(t);
            }
            var at = new HashSet<int>(m.VertexIndices().Where(v => m.IsBoundaryVertex(v)));
            for (int k = 0; k < rings; ++k)
                foreach (int v in at.ToList())
                    foreach (int w in m.VtxVerticesItr(v)) at.Add(w);
            int second = m.TriangleIndices().Where(t => top(t) && m.GetTriNeighbourTris(t).array.All(n => n >= 0) && m.GetTriangle(t).array.Count(at.Contains) == 1)
                .OrderBy(t => (m.GetTriCentroid(t) - new Vector3d(1.5, 0, 1)).LengthSquared).ThenBy(t => t).First();
            var rim = new HashSet<int>(m.GetTriangle(second).array);
            m.RemoveTriangle(second);
            if (obstacle) {
                var post = new TrivialBox3Generator { Box = new Box3d(new Vector3d(1.6, 1.4, 0.9), new Vector3d(0.15, 0.15, 0.1)), NoSharedVertices = false };
                post.Generate();
                MeshEditor.Append(m, post.MakeDMesh());
            }
            hole = new MeshBoundaryLoops(m).Loops.OrderByDescending(l => l.VertexCount).First();
            Assert.True(hole.VertexCount == 12 && Openings(m).Count == 15);
            return m;
        }

        static List<string> Openings(DMesh3 m)
        {
            Func<int, string> at = v => { Vector3d p = m.GetVertex(v); return $"{p.x:R} {p.y:R} {p.z:R}"; };
            return m.EdgeIndices().Where(m.IsBoundaryEdge).Select(e => {
                string a = at(m.GetEdgeV(e).a), b = at(m.GetEdgeV(e).b);
                return string.CompareOrdinal(a, b) < 0 ? a + " | " + b : b + " | " + a;
            }).OrderBy(s => s, StringComparer.Ordinal).ToList();
        }

        static List<string> OtherOpening(DMesh3 m, EdgeLoop hole)
        {
            var filled = new DMesh3(m);
            Assert.True(new SimpleHoleFiller(filled, new EdgeLoop(filled, hole.Vertices, hole.Edges, false)).Fill());
            List<string> other = Openings(filled);
            Assert.Equal(3, other.Count);
            return other;
        }

        static string Print(DMesh3 m) => string.Join(";", m.TriangleIndices().Select(t => {
            Index3i v = m.GetTriangle(t);
            return $"{t}: {m.GetVertex(v.a)} {m.GetVertex(v.b)} {m.GetVertex(v.c)}";
        }));

        static SmoothedHoleFill Fill(DMesh3 m, EdgeLoop hole, string way, double size = 1)
        {
            var f = new SmoothedHoleFill(m, hole) { TargetEdgeLength = 0.25 * size };
            if (way != "default") f.KeepSurroundings = false;
            if (way == "no guard") { f.VolumeGuard = 0; f.FallBackToConstrained = false; }
            if (way.StartsWith("offset")) { f.OffsetDistance = 0.1 * size; f.OffsetDirection = Vector3d.AxisZ; }
            if (way == "offset, small triangles") { f.OffsetDistance = 0.3 * size; f.TargetEdgeLength = 0.15 * size; }
            return f;
        }

        [Theory]
        [InlineData("default", 0)]
        [InlineData("default", 1)]
        [InlineData("default", 2)]
        [InlineData("remeshed", 0)]
        [InlineData("remeshed", 1)]
        [InlineData("remeshed", 2)]
        [InlineData("no guard", 0)]
        [InlineData("offset", 0)]
        [InlineData("offset", 1)]
        public void AnotherOpeningNextToTheHole_StaysAsItIs(string way, int rings)
        {
            EdgeLoop hole;
            DMesh3 m = Part(rings, way == "default", out hole);
            List<string> other = OtherOpening(m, hole);
            SmoothedHoleFill f = Fill(m, hole, way);
            Assert.True(f.Apply());
            Assert.True(f.SurroundingsRemeshed);
            Assert.Equal(other, Openings(m));
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly) && Invariance.AllFinite(m));
            Assert.DoesNotContain(m.VertexIndices(), v => m.GetVtxEdgeCount(v) == 0);
            // (and the part is closed once that one is filled too)
            Assert.True(new SimpleHoleFiller(m, new MeshBoundaryLoops(m).Loops.Single()).Fill());
            Assert.True(m.IsClosed());
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Frames))]
        public void InEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (string way in new[] { "remeshed", "offset", "offset, small triangles" }) {
                EdgeLoop hole;
                DMesh3 m = Part(0, false, out hole), t = Invariance.Transformed(m, s);
                var holeT = new EdgeLoop(t, (int[])hole.Vertices.Clone(), hole.Vertices.Select((v, i) => t.FindEdge(v, hole.Vertices[(i + 1) % 12])).ToArray(), false);
                List<string> other = OtherOpening(t, holeT);
                SmoothedHoleFill f = Fill(t, holeT, way, s.Scale);
                f.OffsetDirection = s.ApplyDirection(f.OffsetDirection);
                Assert.True(f.Apply(), way);
                Assert.Equal(other, Openings(t));
                if (s.IsExact) {
                    Assert.True(Fill(m, hole, way).Apply());
                    Assert.Equal(Print(Invariance.Transformed(m, s)), Print(t));
                }
            }
        }

        // the constraints of the region taken away: the remeshed region comes apart from the rest of the mesh
        [Theory]
        [InlineData("remeshed", true)]
        [InlineData("remeshed", false)]
        [InlineData("no guard", true)]
        [InlineData("no guard", false)]
        [InlineData("offset", true)]
        [InlineData("inside", true)]
        [InlineData("inside", false)]
        public void ARegionThatComesApart_IsNoFill(string way, bool firstRemesh)
        {
            EdgeLoop hole;
            DMesh3 m = Part(1, false, out hole);
            string before = Print(m);
            SmoothedHoleFill f = Fill(m, hole, way);
            f.FallBackToConstrained = false;
            f.ConstrainToHoleInterior = way == "inside";
            int calls = 0;
            f.ConfigureRemesherF = (r, first) => {
                if (first == firstRemesh) { r.SetExternalConstraints(new MeshConstraints()); r.KeepOpenBorders = false; calls++; }
            };
            bool ok = f.Apply();
            Assert.True(calls > 0);
            if (way == "inside" && ok) {
                // (the bare triangulation of the hole, which nothing is remeshed for)
                Assert.Empty(f.FillVertices);
                Assert.Equal(3, Openings(m).Count);
                return;
            }
            Assert.False(ok);
            Assert.Empty(f.FillTriangles);
            Assert.Equal(before, Print(m));
        }

        // a wavy sheet with holes and a remeshed region without its constraints, where a triangle with a new vertex finds no place in the mesh:
        // the refused fill takes that vertex out again, too
        [Theory]
        [InlineData(11, 5.864, 0.25, new[] { 155, 156, 157, 158, 159, 174, 175, 176, 177, 178, 194, 195, 196, 100, 101, 102, 103, 120, 121, 122, 140 })]
        [InlineData(13, 4.0120962215643825, 0.20518601117897128, new[] { 257, 258, 259, 260, 261, 280, 281, 282, 283, 284, 263, 150 })]
        public void ARefusedFill_LeavesNoLooseVertex(int n, double phase, double height, int[] removed)
        {
            var m = new DMesh3();
            for (int i = 0; i < n * n; ++i) {
                int x = i / n, y = i % n;
                m.AppendVertex(new Vector3d(3.0 * x / n, 3.0 * y / n, height * Math.Sin(0.7 * x + phase) * Math.Cos(0.6 * y)));
            }
            for (int x = 0; x + 1 < n; ++x) {
                for (int y = 0; y + 1 < n; ++y) {
                    int v = x * n + y;
                    m.AppendTriangle(v, v + n, v + 1);
                    m.AppendTriangle(v + 1, v + n, v + n + 1);
                }
            }
            foreach (int t in removed) m.RemoveTriangle(t);
            int vertices = m.VertexCount;
            string before = Print(m);
            EdgeLoop hole = new MeshBoundaryLoops(m).Loops.Where(l => l.VertexCount >= 4).OrderBy(l => l.VertexCount).First();
            var f = new SmoothedHoleFill(m, hole) { KeepSurroundings = false,
                TargetEdgeLength = 0.25 * hole.Edges.Average(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1))),
                ConfigureRemesherF = (r, first) => { if (n == 13 || first == false) r.SetExternalConstraints(new MeshConstraints()); }
            };
            Assert.False(f.Apply());
            Assert.Equal(before, Print(m));
            Assert.Equal(vertices, m.VertexCount);
        }

        // only the rim of the other opening is let go: it gets wider, or (moved: the passes only smooth) its vertices move
        // added: the region gets a triangle at its border that the mesh has no room for
        [Theory]
        [InlineData("wider", true)]
        [InlineData("wider", false)]
        [InlineData("moved", true)]
        [InlineData("moved", false)]
        [InlineData("added", true)]
        [InlineData("added", false)]
        public void ARemesherThatChangesTheRegionsRim_IsNoFill(string change, bool firstRemesh)
        {
            EdgeLoop hole;
            DMesh3 m = Part(0, false, out hole);
            string before = Print(m);
            int vertices = m.VertexCount;
            SmoothedHoleFill f = Fill(m, hole, "no guard");
            bool active = true;
            f.ConfigureRemesherF = (r, first) => {
                if (active == false || first != firstRemesh) return;
                r.KeepOpenBorders = false;      // (else the rim stays although nothing holds it)
                var region = ((RegionRemesher)r).Region;
                if (change != "wider")
                    r.EnableFlips = r.EnableSplits = r.EnableCollapses = false;
                if (change == "added") {
                    Index2i ev = r.Mesh.GetOrientedBoundaryEdgeV(r.Mesh.EdgeIndices().First(e => r.Mesh.IsBoundaryEdge(e)
                        && region.BaseBorderE.Contains(region.BaseMesh.FindEdge(region.SubToBaseV[r.Mesh.GetEdgeV(e).a], region.SubToBaseV[r.Mesh.GetEdgeV(e).b]))));
                    int top = r.Mesh.AppendVertex(r.Mesh.GetVertex(ev.a) + new Vector3d(0, 0, 0.3));
                    Assert.True(r.Mesh.AppendTriangle(ev.b, ev.a, top) >= 0);
                    r.Constraints.SetOrUpdateVertexConstraint(top, VertexConstraint.Pinned);
                    return;
                }
                var c = new MeshConstraints();
                foreach (int e in region.BaseBorderE) {
                    Index2i ev = region.MapVerticesToSubmesh(region.BaseMesh.GetEdgeV(e));
                    c.SetOrUpdateEdgeConstraint(r.Mesh.FindEdge(ev.a, ev.b), EdgeConstraint.FullyConstrained);
                    c.SetOrUpdateVertexConstraint(ev.a, VertexConstraint.Pinned);
                    c.SetOrUpdateVertexConstraint(ev.b, VertexConstraint.Pinned);
                }
                r.SetExternalConstraints(c);
            };
            Assert.False(f.Apply());
            Assert.Empty(f.FillTriangles);
            Assert.Equal(before, Print(m));
            Assert.Equal(vertices, m.VertexCount);          // (none without a triangle is left either)
            // (the same instance fills it once the remesher is left alone)
            active = false;
            Assert.True(f.Apply());
            Assert.Equal(3, Openings(m).Count);
        }

        // the loops of all openings, searched once: the rim of an opening keeps its vertex ids while the others are filled
        [Theory]
        [InlineData("remeshed", 0)]
        [InlineData("remeshed", 1)]
        [InlineData("no guard", 0)]
        [InlineData("offset", 1)]
        public void AllOpenings_FromLoopsSearchedOnce(string way, int rings)
        {
            EdgeLoop hole;
            DMesh3 m = Part(rings, false, out hole);
            EdgeLoop second = new MeshBoundaryLoops(m).Loops.Single(l => l.VertexCount == 3);
            Vector3d[] at = second.Vertices.Select(m.GetVertex).ToArray();
            SmoothedHoleFill f = Fill(m, hole, way);
            Assert.True(f.Apply() && f.SurroundingsRemeshed);
            Assert.Equal(at, second.Vertices.Select(m.GetVertex));
            Assert.All(second.Vertices, v => Assert.True(m.IsBoundaryVertex(v)));
            Assert.True(Fill(m, second, way).Apply());
            Assert.True(m.IsClosed());
        }

        // a remesher that closes the other opening itself: no vertex of its rim is left over
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ARemesherThatClosesTheOtherOpening_LeavesNoLooseVertex(bool firstRemesh)
        {
            EdgeLoop hole;
            DMesh3 m = Part(0, false, out hole);
            SmoothedHoleFill f = Fill(m, hole, "no guard");
            f.ConfigureRemesherF = (r, first) => {
                if (first != firstRemesh) return;
                var region = ((RegionRemesher)r).Region;
                Index2i[] rim = region.BaseBoundaryE.Select(e => region.MapVerticesToSubmesh(region.BaseMesh.GetEdgeV(e))).ToArray();
                Index2i ev = r.Mesh.GetOrientedBoundaryEdgeV(r.Mesh.FindEdge(rim[0].a, rim[0].b));
                int third = rim[1].a == ev.a || rim[1].a == ev.b ? rim[1].b : rim[1].a;
                Assert.True(rim.Length == 3 && r.Mesh.AppendTriangle(ev.b, ev.a, third) >= 0);
            };
            Assert.True(f.Apply() && f.SurroundingsRemeshed);
            Assert.True(m.IsClosed());
            Assert.DoesNotContain(m.VertexIndices(), v => m.GetVtxEdgeCount(v) == 0);
        }

        // where the remeshed surroundings give no sound fill, an offset fill is made inside the hole like any other. (They rise into a small box at x, z.
        // The fill was refused for a fold before, without the box: #4329)
        [Theory]
        [InlineData(0, true, 1.5, 1.012)]
        [InlineData(1, true, 1.5, 1.03)]
        [InlineData(0, false, 0.85, 1.06)]
        [InlineData(1, false, 0.8, 1.1)]
        public void AnOffsetFill_FallsBackToTheInsideOfTheHole(int rings, bool smooth, double x, double z)
        {
            DMesh3 WithBox(out EdgeLoop loop)
            {
                DMesh3 part = Part(rings, false, out loop);
                new MeshEditor(part).AppendMesh(new TrivialBox3Generator { Box = new Box3d(new Vector3d(x, 1.5, z), new Vector3d(0.05, 0.05, 0.004)) }.Generate().MakeDMesh());
                return part;
            }
            EdgeLoop hole;
            DMesh3 m = WithBox(out hole), before = new DMesh3(m);
            // (without the fallback on a mesh of its own: a second attempt on the same mesh gets other free ids, so another fill)
            DMesh3 n = WithBox(out EdgeLoop holeN);
            SmoothedHoleFill f = Fill(m, hole, "offset, small triangles"), none = Fill(n, holeN, "offset, small triangles");
            none.FallBackToConstrained = false;
            foreach (SmoothedHoleFill fill in new[] { f, none })
                if (smooth == false) { fill.EnableLaplacianSmooth = false; fill.OffsetDistance = rings == 0 ? 0.3 : 0.5; }
            Assert.False(none.Apply());
            Assert.Equal(Print(before), Print(n));
            Assert.True(f.Apply());
            Assert.True(f.ConstrainedFallbackUsed && f.SurroundingsRemeshed == false);
            Assert.Equal(before.TriangleCount + f.FillTriangles.Length, m.TriangleCount);
            Assert.All(before.TriangleIndices(), t => Assert.Equal(before.GetTriangle(t), m.GetTriangle(t)));
            Assert.All(before.VertexIndices(), v => Assert.Equal(before.GetVertex(v), m.GetVertex(v)));
            if (smooth == false) Assert.True(f.FillVertices.Max(v => m.GetVertex(v).z) > 1.05);
            Assert.True(new SimpleHoleFiller(m, new MeshBoundaryLoops(m).Loops.Single()).Fill());
            Assert.True(string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(m)), MeshRobustRepair.NotCleanReason(m));
        }

        // the settings that keep an offset, as the comment of OffsetDistance says (#4191)
        [Theory]
        [InlineData(0.2, false)]
        [InlineData(0.5, false)]
        [InlineData(0.2, true)]
        [InlineData(0.5, true)]
        public void WithoutSmoothing_TheOffsetIsKept(double distance, bool inside)
        {
            EdgeLoop hole;
            DMesh3 m = Part(2, false, out hole);
            SmoothedHoleFill f = Fill(m, hole, "offset");
            f.OffsetDistance = distance;
            f.ConstrainToHoleInterior = inside;
            f.EnableLaplacianSmooth = false;
            f.SmoothAlpha = 0;
            Assert.True(f.Apply());
            double height = f.FillVertices.Max(v => m.GetVertex(v).z) - 1;
            Assert.InRange(height, 0.8 * distance, 1.2 * distance);
        }

        // the edge lengths of the further attempts come from the loop's vertices: its edges can have new ids
        [Fact]
        public void EdgeIdsOfAnotherFillBefore_DoNotMatter()
        {
            EdgeLoop hole;
            DMesh3 m = Part(1, false, out hole), n = new DMesh3(m);
            var old = new EdgeLoop(n, hole.Vertices, hole.Edges.Select(e => e + 1).ToArray(), false);
            foreach (DMesh3 x in new[] { m, n }) {
                SmoothedHoleFill f = Fill(x, x == m ? hole : old, "default");
                f.ConstrainToHoleInterior = true;
                int calls = 0;
                f.ConfigureRemesherF = (r, first) => { if (calls++ == 0) r.SetExternalConstraints(new MeshConstraints()); };
                Assert.True(f.Apply() && f.AttemptCount == 2 && f.FillVertices.Length > 0);
            }
            Assert.Equal(Print(m), Print(n));
        }

        // only the first attempt comes apart: the next edge length still gives a remeshed fill
        [Fact]
        public void AnAttemptThatComesApart_IsFollowedByTheNext()
        {
            EdgeLoop hole;
            DMesh3 m = Part(1, false, out hole);
            SmoothedHoleFill f = Fill(m, hole, "default");
            f.ConstrainToHoleInterior = true;
            int calls = 0;
            f.ConfigureRemesherF = (r, first) => { if (calls++ == 0) r.SetExternalConstraints(new MeshConstraints()); };
            Assert.True(f.Apply());
            Assert.True(calls > 1 && f.AttemptCount == 2);
            Assert.NotEmpty(f.FillVertices);
            Assert.Equal(3, Openings(m).Count);
        }

        [Fact]
        public void OneInstance_FillsBothOpenings()
        {
            EdgeLoop hole;
            DMesh3 m = Part(0, false, out hole), again = new DMesh3(m);
            SmoothedHoleFill f = Fill(m, hole, "remeshed");
            Assert.True(f.Apply());
            f.FillLoop = null;          // (the largest opening left)
            Assert.True(f.Apply());
            Assert.True(m.IsClosed());
            f.Mesh = again;
            f.FillLoop = new MeshBoundaryLoops(again).Loops.OrderByDescending(l => l.VertexCount).First();
            Assert.True(f.Apply());
            DMesh3 fresh = Part(0, false, out hole);
            Assert.True(Fill(fresh, hole, "remeshed").Apply());
            Assert.Equal(Print(fresh), Print(again));
        }
    }
}
