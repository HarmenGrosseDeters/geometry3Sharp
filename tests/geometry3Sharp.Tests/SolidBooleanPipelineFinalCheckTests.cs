using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The final check of SolidBooleanPipeline (FinalCheck): a result with "self-intersections" is told apart into contacts
    /// only (OnlyContacts) and real crossings (SelfIntersectingTriangles).
    /// </summary>
    public class SolidBooleanPipelineFinalCheckTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            return new TrivialBox3Generator() { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))) }.Generate().MakeDMesh();
        }

        static DMesh3 Together(params DMesh3[] parts)
        {
            var m = new DMesh3();
            var ed = new MeshEditor(m);
            foreach (DMesh3 p in parts)
                ed.AppendMesh(p);
            return m;
        }

        // two boxes that touch along the edge x = y = 1 (not welded: duplicated vertices there)
        static DMesh3 EdgeTouching() { return Together(Box(0, 0, 0, 1, 1, 1), Box(1, 1, 0, 2, 2, 1)); }

        // the same plus a box that passes through the top face of the first one, away from the contact
        static DMesh3 EdgeTouchingAndCrossing() { return Together(Box(0, 0, 0, 1, 1, 1), Box(1, 1, 0, 2, 2, 1), Box(0.25, 0.25, 0.5, 0.5, 0.5, 1.5)); }

        static SolidBooleanReport Check(DMesh3 m)
        {
            var r = new SolidBooleanReport();
            SolidBooleanPipeline.FinalCheck(m, r);
            return r;
        }

        [Fact]
        public void EdgeContactOnly_IsOnlyContacts()
        {
            SolidBooleanReport r = Check(EdgeTouching());
            Assert.Equal("self-intersections", r.NotCleanReason);
            Assert.True(r.ContactsResult > 0);
            Assert.Equal(0, r.SelfIntersectingTriangles);
            Assert.True(r.OnlyContacts);
        }

        [Fact]
        public void ContactAndRealCrossing_AreReportedSeparately()
        {
            SolidBooleanReport r = Check(EdgeTouchingAndCrossing());
            Assert.Equal("self-intersections", r.NotCleanReason);
            Assert.True(r.ContactsResult > 0);
            Assert.True(r.SelfIntersectingTriangles > 0);
            Assert.False(r.OnlyContacts);
            // the crossing box alone against the first box: no contact, the same crossing triangles
            SolidBooleanReport c = Check(Together(Box(0, 0, 0, 1, 1, 1), Box(0.25, 0.25, 0.5, 0.5, 0.5, 1.5)));
            Assert.Equal(0, c.ContactsResult);
            Assert.Equal(c.SelfIntersectingTriangles, r.SelfIntersectingTriangles);
            Assert.False(c.OnlyContacts);
        }

        [Fact]
        public void CleanMesh_ComputesNothing()
        {
            SolidBooleanReport r = Check(Box(0, 0, 0, 1, 1, 1));
            Assert.Equal("", r.NotCleanReason);
            Assert.True(r.Clean);
            Assert.Equal(0, r.SelfIntersectingTriangles);
            Assert.False(r.OnlyContacts);
        }

        [Fact]
        public void AnotherReasonThanSelfIntersections_WithContacts_ComputesNothing()
        {
            // the contact is there but the mesh is not closed: NotCleanReason names that first, OnlyContacts is not set
            DMesh3 m = EdgeTouching();
            m.RemoveTriangle(0);
            SolidBooleanReport r = Check(m);
            Assert.True(r.ContactsResult > 0);
            Assert.NotEqual("", r.NotCleanReason);
            Assert.NotEqual("self-intersections", r.NotCleanReason);
            Assert.Equal(0, r.SelfIntersectingTriangles);
            Assert.False(r.OnlyContacts);
        }

        [Fact]
        public void FinalCheck_ResetsEarlierValues()
        {
            var r = new SolidBooleanReport();
            SolidBooleanPipeline.FinalCheck(EdgeTouchingAndCrossing(), r);
            Assert.True(r.SelfIntersectingTriangles > 0);
            SolidBooleanPipeline.FinalCheck(Box(0, 0, 0, 1, 1, 1), r);
            Assert.Equal(0, r.SelfIntersectingTriangles);
            Assert.False(r.OnlyContacts);
            Assert.Equal(0, r.ContactsResult);
            // OnlyContacts is reset on its own: from a contact alone to a mesh with another reason
            SolidBooleanPipeline.FinalCheck(EdgeTouching(), r);
            Assert.True(r.OnlyContacts);
            DMesh3 open = EdgeTouching();
            open.RemoveTriangle(0);
            SolidBooleanPipeline.FinalCheck(open, r);
            Assert.NotEqual("self-intersections", r.NotCleanReason);
            Assert.False(r.OnlyContacts);
            Assert.Equal(0, r.SelfIntersectingTriangles);
        }

        [Fact]
        public void PipelineUnionOfBoxesTouchingAtAnEdge_ReportsOnlyContacts()
        {
            var p = new SolidBooleanPipeline(new List<DMesh3> { Box(0, 0, 0, 1, 1, 1), Box(1, 1, 0, 2, 2, 1) }, ExactMeshBoolean.Operations.Union);
            Assert.True(p.Compute(), p.Error);
            Assert.Equal("self-intersections", p.Report.NotCleanReason);
            Assert.True(p.Report.ContactsResult > 0);
            Assert.Equal(0, p.Report.SelfIntersectingTriangles);
            Assert.True(p.Report.OnlyContacts);
            Assert.False(p.Report.Clean);
        }

        [Fact]
        public void PipelineOfDisjointBoxes_IsCleanWithDefaults()
        {
            var p = new SolidBooleanPipeline(new List<DMesh3> { Box(0, 0, 0, 1, 1, 1), Box(3, 0, 0, 4, 1, 1) }, ExactMeshBoolean.Operations.Union);
            Assert.True(p.Compute(), p.Error);
            Assert.True(p.Report.Clean, p.Report.NotCleanReason);
            Assert.Equal(0, p.Report.SelfIntersectingTriangles);
            Assert.False(p.Report.OnlyContacts);
        }

        [Fact]
        public void Reuse_ComputeTwiceGivesTheSameReport()
        {
            var p = new SolidBooleanPipeline(new List<DMesh3> { Box(0, 0, 0, 1, 1, 1), Box(1, 1, 0, 2, 2, 1) }, ExactMeshBoolean.Operations.Union);
            Assert.True(p.Compute(), p.Error);
            var first = (p.Report.NotCleanReason, p.Report.ContactsResult, p.Report.SelfIntersectingTriangles, p.Report.OnlyContacts);
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(first, (p.Report.NotCleanReason, p.Report.ContactsResult, p.Report.SelfIntersectingTriangles, p.Report.OnlyContacts));
            Assert.True(p.Report.OnlyContacts);
        }

        [Fact]
        public void CrossingTriangles_CountsADegenerateTriangle_AndATriangleThatSharesAVertexWithOne()
        {
            // vertex 0 has only a degenerate triangle (0, 3, 4) on a line, next to a proper one (1, 2, 10) it does not touch;
            // vertex 5 has a proper triangle (5, 6, 7) that shares vertex 6 with the degenerate (6, 8, 9); vertex 11 has a
            // proper triangle (11, 12, 13) alone. Nothing crosses anything.
            var m = new DMesh3();
            foreach (var p in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(-1, 0, 0), new Vector3d(-2, 0, 0),
                                      new Vector3d(10, 0, 0), new Vector3d(11, 0, 0), new Vector3d(10, 1, 0), new Vector3d(12, 0, 0), new Vector3d(13, 0, 0),
                                      new Vector3d(1, 1, 0), new Vector3d(20, 0, 0), new Vector3d(21, 0, 0), new Vector3d(20, 1, 0) })
                m.AppendVertex(p);
            int degenerate = m.AppendTriangle(0, 3, 4);
            m.AppendTriangle(1, 2, 10);
            int nextToDegenerate = m.AppendTriangle(5, 6, 7);
            m.AppendTriangle(6, 8, 9);
            m.AppendTriangle(11, 12, 13);
            Assert.Equal(new[] { degenerate }, SolidBooleanPipeline.CrossingTriangles(m, new[] { 0 }).ToArray());
            Assert.Equal(new[] { nextToDegenerate }, SolidBooleanPipeline.CrossingTriangles(m, new[] { 5 }).ToArray());
            Assert.Empty(SolidBooleanPipeline.CrossingTriangles(m, new[] { 11 }));
        }

        [Fact]
        public void CrossingTriangles_GrowsTheQueryBoxesByThePad()
        {
            // the tree was built while triangle U was 30 further along x; it now crosses T. A query box grown by 2 * 30 finds
            // it, one not grown does not (the boxes of the tree are those of the old positions; small triangles at x = 10 to 15
            // and 40 to 45 keep T alone in its leaf, so no box of the tree around U contains T)
            var m = new DMesh3();
            foreach (var p in new[] { new Vector3d(0, 0, 0), new Vector3d(2, 0, 0), new Vector3d(0, 2, 0),
                                      new Vector3d(0.5, 0.5, -1), new Vector3d(1, 0.5, 1), new Vector3d(0.5, 1, 1) })
                m.AppendVertex(p);
            int T = m.AppendTriangle(0, 1, 2);
            m.AppendTriangle(3, 4, 5);
            for (int k = 0; k < 12; ++k) {
                double x = k < 6 ? 10 + k : 34 + k;
                int a = m.AppendVertex(new Vector3d(x, 0, 0)), b = m.AppendVertex(new Vector3d(x + 0.1, 0, 0)), c = m.AppendVertex(new Vector3d(x, 0.1, 0));
                m.AppendTriangle(a, b, c);
            }
            var before = new DMesh3(m, false, MeshComponents.None);
            for (int v = 3; v < 6; ++v)
                before.SetVertex(v, before.GetVertex(v) + new Vector3d(30, 0, 0));
            var tree = new DMeshAABBTree3(before, true);
            Assert.Empty(SolidBooleanPipeline.CrossingTriangles(m, new[] { 0 }, tree, 0));
            Assert.Equal(new[] { T }, SolidBooleanPipeline.CrossingTriangles(m, new[] { 0 }, tree, 60).ToArray());
            Assert.Equal(new[] { T }, SolidBooleanPipeline.CrossingTriangles(m, new[] { 0 }).ToArray());
        }

        [Fact]
        public void PairPass_CopiesTheCountsOfThePairedResult()
        {
            // the pair pass keeps the paired result: its report fields are those of a final check of the returned mesh (a
            // consistency check; that the fields are copied is seen by SetFinalCheck_CopiesAllFourFields...)
            var inputs = new List<DMesh3> { SoupBox(Vector3d.Zero), SoupBox(new Vector3d(2, 2, 0)) };
            var p = new SolidBooleanPipeline(inputs, ExactMeshBoolean.Operations.Union) { PairContactsMode = SolidBooleanPipeline.PairContactsModes.Auto, TargetTriangleCount = 4 };
            Assert.True(p.Compute(), p.Error);
            Assert.True(p.Report.PairPassRan);
            Assert.True(p.Report.PairPassKept);
            SolidBooleanReport r = Check(p.Result);
            Assert.Equal(r.NotCleanReason, p.Report.NotCleanReason);
            Assert.Equal(r.ContactsResult, p.Report.ContactsResult);
            Assert.Equal(r.SelfIntersectingTriangles, p.Report.SelfIntersectingTriangles);
            Assert.Equal(r.OnlyContacts, p.Report.OnlyContacts);
        }

        static DMesh3 SoupBox(Vector3d c) { return ReducerPairedContactsTests.Soup(ReducerPairedContactsTests.Box(c, 8)); }

        // the fast count equals CrossingTriangles over all vertices
        static void AssertSameCount(DMesh3 m, string what)
        {
            Assert.True(SolidBooleanPipeline.CrossingTriangles(m, m.VertexIndices()).SetEquals(SolidBooleanPipeline.CrossingTrianglesOfAll(m)), what);
        }

        static DMesh3 Sphere(int n, Vector3d at)
        {
            var m = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = n }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, at);
            return m;
        }

        [Fact]
        public void CrossingTrianglesOfAll_IsTheSetOfCrossingTriangles()
        {
            AssertSameCount(EdgeTouching(), "edge contact");
            AssertSameCount(EdgeTouchingAndCrossing(), "contact and crossing");
            AssertSameCount(Together(Box(0, 0, 0, 1, 1, 1), Box(0.25, 0.25, 0.5, 0.5, 0.5, 1.5)), "crossing alone");
            AssertSameCount(Together(Box(0, 0, 0, 1, 1, 1), Box(1, 0, 0, 2, 1, 1)), "face contact, unwelded");
            AssertSameCount(Together(Box(0, 0, 0, 1, 1, 1), Box(0.25, 0.25, 1, 0.75, 0.75, 2)), "box on a face");
            AssertSameCount(Together(Box(0, 0, 0, 1, 1, 1), Box(1, 1, 1, 2, 2, 2)), "vertex contact");
            AssertSameCount(Together(Sphere(24, Vector3d.Zero), Sphere(24, new Vector3d(1.5, 0.2, 0.1))), "spheres crossing");
            AssertSameCount(Together(Sphere(40, Vector3d.Zero), Box(1, -0.5, -0.5, 2, 0.5, 0.5), Box(0, 0, 3, 1, 1, 4), Box(1, 1, 4, 2, 2, 5)), "a large sphere with a contact and a box that touches it");
            AssertSameCount(Sphere(40, Vector3d.Zero), "clean");
            SolidBooleanReport r = Check(Together(Box(0, 0, 0, 1, 1, 1), Box(1, 0, 0, 2, 1, 1)));
            Assert.True(r.SelfIntersectingTriangles > 0);      // (the conservative case: the face contact counts as crossing)
        }

        // the set of crossing triangles by brute force: every pair of triangles, positions as one vertex, the exact test of the pair
        static HashSet<int> BruteForce(DMesh3 m)
        {
            var canon = new Dictionary<Vector3d, int>();
            Func<int, int> id = v => {
                Vector3d p = m.GetVertex(v);
                var key = new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);
                int c;
                if (!canon.TryGetValue(key, out c)) canon[key] = c = v;
                return c;
            };
            int[] tris = m.TriangleIndices().ToArray();
            var crossing = new HashSet<int>();
            for (int i = 0; i < tris.Length; ++i)
                for (int j = i + 1; j < tris.Length; ++j) {
                    var A = new Triangle3d(); var B = new Triangle3d();
                    m.GetTriVertices(tris[i], ref A.V0, ref A.V1, ref A.V2);
                    m.GetTriVertices(tris[j], ref B.V0, ref B.V1, ref B.V2);
                    Index3i ta = m.GetTriangle(tris[i]), tb = m.GetTriangle(tris[j]);
                    if (ExactTriangleIntersection.IntersectsBeyondShared(new Index3i(id(ta.a), id(ta.b), id(ta.c)), ref A, new Index3i(id(tb.a), id(tb.b), id(tb.c)), ref B)) {
                        crossing.Add(tris[i]); crossing.Add(tris[j]);
                    }
                }
            return crossing;
        }

        [Fact]
        public void ACrossingNextToADuplicatedContactVertex_IsNotOnlyContacts_AndTheSetIsTheBruteForceOne()
        {
            // the boxes touch along the edge x = y = 1 (duplicated vertices there); a third box passes through both top faces and the
            // walls around that edge, so triangles at the duplicated contact vertices cross: not "only contacts"
            DMesh3[] meshes = {
                Together(Box(0, 0, 0, 1, 1, 1), Box(1, 1, 0, 2, 2, 1), Box(0.8, 0.8, 0.5, 1.2, 1.2, 1.5)),
                Together(Box(0, 0, 0, 1, 1, 1), Box(1, 1, 0, 2, 2, 1), Box(0.9, 0.6, 0.5, 1.1, 1.4, 1.5)),
                EdgeTouching(), EdgeTouchingAndCrossing(),
                Together(Box(0, 0, 0, 1, 1, 1), Box(1, 0, 0, 2, 1, 1)),
                Together(Sphere(10, Vector3d.Zero), Sphere(10, new Vector3d(1.2, 0.1, 0.2))) };
            for (int i = 0; i < meshes.Length; ++i) {
                HashSet<int> expected = BruteForce(meshes[i]);
                Assert.True(expected.SetEquals(SolidBooleanPipeline.CrossingTrianglesOfAll(meshes[i])), "mesh " + i);
                SolidBooleanReport r = Check(meshes[i]);
                Assert.Equal(expected.Count, r.SelfIntersectingTriangles);
            }
            SolidBooleanReport first = Check(meshes[0]);
            Assert.True(first.ContactsResult > 0);
            Assert.True(first.SelfIntersectingTriangles > 0);
            Assert.False(first.OnlyContacts);
            Assert.True(BruteForce(meshes[0]).Count > BruteForce(EdgeTouching()).Count);
            // the crossing is also found with the box standing across the contact edge itself
            Assert.False(Check(meshes[1]).OnlyContacts);
        }

        [Fact]
        public void CrossingTrianglesOfAll_IsTheSameSetOnEveryRun()
        {
            // the intersecting pairs are found in parallel: the set does not depend on the schedule
            DMesh3 m = Together(Sphere(30, Vector3d.Zero), Sphere(30, new Vector3d(1.2, 0.1, 0.2)), Sphere(30, new Vector3d(0.3, 1.1, -0.2)));
            HashSet<int> first = SolidBooleanPipeline.CrossingTrianglesOfAll(m);
            Assert.True(first.Count > 100);
            for (int i = 0; i < 4; ++i)
                Assert.True(first.SetEquals(SolidBooleanPipeline.CrossingTrianglesOfAll(m)));
        }

        [Fact]
        public void ManyIntersectingPairs_AboveTheCap_AreNotCounted_ButTheReasonIsStillGiven()
        {
            DMesh3 m = Together(Sphere(24, Vector3d.Zero), Sphere(24, new Vector3d(1.2, 0.1, 0.2)));
            int pairs = MeshRepairMetrics.SelfIntersectionPairs(m).Count;
            Assert.True(pairs > 20);
            // (the cap is the number of pairs: at it the count is made, above it not)
            var at = new SolidBooleanReport();
            SolidBooleanPipeline.FinalCheck(m, at, true, pairs);
            Assert.Equal("self-intersections", at.NotCleanReason);
            Assert.True(at.SelfIntersectingTriangles > 0);
            Assert.False(at.OnlyContacts);
            var above = new SolidBooleanReport() { OnlyContacts = true };
            SolidBooleanPipeline.FinalCheck(m, above, true, pairs - 1);
            Assert.Equal("self-intersections", above.NotCleanReason);
            Assert.Equal(-1, above.SelfIntersectingTriangles);
            Assert.False(above.OnlyContacts);
            Assert.True(above.ContactsResult >= 0);
            // a contact-only result under the cap keeps OnlyContacts (the default cap is 20000 pairs)
            SolidBooleanReport contact = Check(EdgeTouching());
            Assert.True(contact.OnlyContacts);
            Assert.True(MeshRepairMetrics.SelfIntersectionPairs(EdgeTouching()).Count < SolidBooleanPipeline.FinalCheckPairCap);
            // the cap itself
            Assert.Equal(20000, SolidBooleanPipeline.FinalCheckPairCap);
        }

        // cubes of size 1 in every second place of a cube of n places: each touches its neighbours along its edges, and nothing crosses. shift: of one of them, into a neighbour
        static DMesh3 Checkers(int n, double shift = 0)
        {
            var m = new DMesh3();
            for (int i = 0; i < n * n * n; ++i) {
                int x = i % n, y = i / n % n, z = i / (n * n);
                if ((x + y + z) % 2 != 0)
                    continue;
                var at = new Vector3d(x + (i == 0 ? shift : 0), y + (i == 0 ? shift : 0), z);
                MeshEditor.Append(m, new TrivialBox3Generator { Box = new Box3d(at, 0.5 * Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh());
            }
            return m;
        }

        // a solid of many parts that touch has more intersecting pairs than are counted, and was reported as one that crosses itself
        [Fact]
        public void ContactsAboveTheCap_AreOnlyContacts_AndOneCrossingAmongThemIsNot()
        {
            DMesh3 touching = Checkers(12), crossing = Checkers(12, 0.01);
            Assert.True(MeshRepairMetrics.SelfIntersectionsAtMost(touching, SolidBooleanPipeline.FinalCheckPairCap) > SolidBooleanPipeline.FinalCheckPairCap);
            foreach (Similarity s in Similarity.All()) {
                SolidBooleanReport r = Check(Invariance.Transformed(touching, s));
                if (s.IsExact)
                    Assert.Equal((s.Name, "self-intersections", 0, true), (s.Name, r.NotCleanReason, r.SelfIntersectingTriangles, r.OnlyContacts));
                r = Check(Invariance.Transformed(crossing, s));
                Assert.Equal((s.Name, "self-intersections", -1, false), (s.Name, r.NotCleanReason, r.SelfIntersectingTriangles, r.OnlyContacts));
            }
            var op = new SolidBooleanPipeline(touching, new TrivialBox3Generator { Box = new Box3d(new Vector3d(6.1, 6.2, 6.3), 1.7 * Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh(), ExactMeshBoolean.Operations.Difference);
            for (int run = 0; run < 2; ++run) {
                Assert.True(op.Compute(), op.Error);
                Assert.Equal(SolidBooleanResultKind.SolidWithContacts, op.Report.ResultKind);
            }
        }

        // the question above the cap (is there a crossing at all) has the answer of the count below it
        [Fact]
        public void AboveTheCap_TheAnswerIsTheOneOfTheCount()
        {
            var meshes = new List<DMesh3> { EdgeTouching(), Checkers(3), Checkers(3, 0.01), Checkers(3, 1e-13), Together(Sphere(8, Vector3d.Zero), Sphere(8, new Vector3d(1.2, 0.1, 0.2))),
                Together(Checkers(3), Sphere(8, new Vector3d(9, 9, 9))) };
            int only = 0;
            foreach (DMesh3 m in meshes) {
                SolidBooleanReport counted = Check(m), asked = new SolidBooleanReport();
                SolidBooleanPipeline.FinalCheck(m, asked, true, 0);
                Assert.Equal(counted.OnlyContacts, asked.OnlyContacts);
                Assert.Equal(counted.SelfIntersectingTriangles > 0 ? -1 : 0, asked.SelfIntersectingTriangles);
                only += asked.OnlyContacts ? 1 : 0;
            }
            Assert.Equal(3, only);
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+SolidBooleanPipelineFinalCheckTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class SolidBooleanPipelineFinalCheckTests
            {
                [Fact]
                public void AHeavilySelfIntersectingResult_FinishesFast_AndGivesTheReason()
                {
                    // two spheres of 40 thousand triangles that nearly coincide, one turned: the surfaces cross all over (far above the cap of pairs)
                    DMesh3 a = Sphere(80, Vector3d.Zero), b = Sphere(80, Vector3d.Zero);
                    MeshTransforms.Rotate(b, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(0.3, 0.5, 0.8).Normalized, 1.0));
                    DMesh3 m = Together(a, b);
                    var watch = System.Diagnostics.Stopwatch.StartNew();
                    SolidBooleanReport r = Check(m);
                    watch.Stop();
                    Assert.Equal("self-intersections", r.NotCleanReason);
                    Assert.Equal(-1, r.SelfIntersectingTriangles);
                    Assert.False(r.OnlyContacts);
                    Assert.True(watch.ElapsedMilliseconds < 5000, "the final check took " + watch.ElapsedMilliseconds + " ms");
                }
            }
        }

        [Fact]
        public void FinalCheck_WithoutTheCrossingCount_ReportsContactsAndReasonOnly()
        {
            DMesh3 m = EdgeTouchingAndCrossing();
            var light = new SolidBooleanReport() { SelfIntersectingTriangles = 5, OnlyContacts = true };
            SolidBooleanPipeline.FinalCheck(m, light, false);
            SolidBooleanReport full = Check(m);
            Assert.Equal(full.NotCleanReason, light.NotCleanReason);
            Assert.Equal(full.ContactsResult, light.ContactsResult);
            Assert.Equal(0, light.SelfIntersectingTriangles);
            Assert.False(light.OnlyContacts);
            Assert.True(full.SelfIntersectingTriangles > 0);
        }

        [Fact]
        public void ANegativeZeroAndAPositiveZero_AreOnePosition()
        {
            // two boxes touching along an edge at x = 0, one with the contact vertices at -0.0, the other at +0.0 (on .NET Core
            // -0.0 and +0.0 hash alike, so removing the "+ 0.0" of the canonical key is not seen here; it matters on net48 and
            // netstandard2.0, where the hash differs: the test documents the case, CI builds those targets but does not run them)
            DMesh3 a = Box(-1, 0, 0, 0, 1, 1), b = Box(0, 1, 0, 1, 2, 1);
            foreach (int v in a.VertexIndices()) {
                Vector3d p = a.GetVertex(v);
                if (p.x == 0)
                    a.SetVertex(v, new Vector3d(-0.0, p.y, p.z));
            }
            foreach (int v in b.VertexIndices()) {
                Vector3d p = b.GetVertex(v);
                if (p.x == 0)
                    b.SetVertex(v, new Vector3d(0.0, p.y, p.z));
            }
            DMesh3 m = Together(a, b);
            SolidBooleanReport r = Check(m);
            Assert.Equal("self-intersections", r.NotCleanReason);
            Assert.True(r.ContactsResult > 0);
            Assert.Equal(0, r.SelfIntersectingTriangles);
            Assert.True(r.OnlyContacts);
            AssertSameCount(m, "-0 and +0");
        }

        [Fact]
        public void SetFinalCheck_CopiesAllFourFields_IncludingACleanSourceOverANotCleanTarget()
        {
            SolidBooleanReport crossing = Check(EdgeTouchingAndCrossing()), contact = Check(EdgeTouching()), clean = Check(Box(0, 0, 0, 1, 1, 1));
            foreach (var pair in new[] { (crossing, contact), (contact, crossing), (clean, crossing), (clean, contact), (crossing, clean), (contact, clean) }) {
                var target = new SolidBooleanReport();
                target.SetFinalCheck(pair.Item2);
                target.SetFinalCheck(pair.Item1);
                Assert.Equal(pair.Item1.ContactsResult, target.ContactsResult);
                Assert.Equal(pair.Item1.NotCleanReason, target.NotCleanReason);
                Assert.Equal(pair.Item1.SelfIntersectingTriangles, target.SelfIntersectingTriangles);
                Assert.Equal(pair.Item1.OnlyContacts, target.OnlyContacts);
            }
            Assert.True(crossing.SelfIntersectingTriangles > 0 && crossing.ContactsResult > 0 && !crossing.OnlyContacts);
            Assert.True(contact.OnlyContacts && contact.ContactsResult > 0);
            Assert.True(clean.Clean);
        }

        [Theory]
        [MemberData(nameof(FrameNames))]
        public void Counts_AreInvariantOverSimilarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            foreach (DMesh3 m in new[] { EdgeTouching(), EdgeTouchingAndCrossing() }) {
                SolidBooleanReport a = Check(m);
                SolidBooleanReport b = Check(Invariance.Transformed(m, s));
                Assert.Equal(a.NotCleanReason, b.NotCleanReason);
                Assert.Equal(a.ContactsResult, b.ContactsResult);
                Assert.Equal(a.SelfIntersectingTriangles, b.SelfIntersectingTriangles);
                Assert.Equal(a.OnlyContacts, b.OnlyContacts);
            }
        }

        public static IEnumerable<object[]> FrameNames() { return Similarity.Names(); }
    }
}
