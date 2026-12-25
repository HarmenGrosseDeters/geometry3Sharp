using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;
using Check = gs.SolidBooleanPipeline.ResultCheck;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Hollow spaces and small parts that a repair fills or loses (#1786): a cut opens them, and the share of the whole solid does not show them
    /// </summary>
    public class SolidBooleanPipelineLostPartsTests
    {
        const double Cut = 5.03;

        static DMesh3 Box(double a, double b) => Box(new Vector3d(a, a, a), new Vector3d(b, b, b));
        static DMesh3 Box(Vector3d min, Vector3d max)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(min, max)), NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            return m;
        }
        static DMesh3 Hollow(double a, double b) { DMesh3 m = Box(a, b); m.ReverseOrientation(); return m; }
        static DMesh3 Open(DMesh3 m) { m.RemoveTriangle(3); return m; }
        static DMesh3 Tool() => Box(new Vector3d(Cut, -20, -20), new Vector3d(30, 30, 30));
        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }
        static DMesh3 Soup(DMesh3 m)
        {
            var s = new DMesh3();
            foreach (int t in m.TriangleIndices()) {
                Index3i v = m.GetTriangle(t);
                s.AppendTriangle(s.AppendVertex(m.GetVertex(v.a)), s.AppendVertex(m.GetVertex(v.b)), s.AppendVertex(m.GetVertex(v.c)));
            }
            return s;
        }
        static DMesh3 Exact(DMesh3 a, DMesh3 b, Ops op)
        {
            var e = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op);
            Assert.True(e.Compute(), e.Error);
            return e.Result;
        }
        // the check of the operation on given and tool, where the repair made repaired of given
        static Check Run(DMesh3 given, DMesh3 repaired, Ops op, DMesh3 tool = null, bool serial = false)
            => Check.Run(new List<DMesh3> { given, tool ?? Tool() }, op, Exact(repaired, tool ?? Tool(), op), 0.01, CancellationToken.None, serial);

        // a hollow space of 6.4 %, 0.7 % and 0.0002 % of the body, cut open, in a file as a repair gets it
        [Theory]
        [InlineData(3, 7, "")] [InlineData(4.1, 6, "")] [InlineData(4.95, 5.08, "")] [InlineData(4.1, 6, "soup")] [InlineData(4.95, 5.08, "soup")] [InlineData(4.1, 6, "outer hole")]
        [InlineData(4.1, 6, "inner hole")] [InlineData(4.95, 5.08, "inner hole")]
        public void AFilledHollowSpace_IsSeen_AKeptOneIsNoFault(double a, double b, string kind)
        {
            DMesh3 kept = Join(Box(0, 10), Hollow(a, b)), filled = Box(0, 10);
            DMesh3 given = kind == "outer hole" ? Join(Open(Box(0, 10)), Hollow(a, b)) : kind == "inner hole" ? Join(Box(0, 10), Open(Hollow(a, b))) : kind == "soup" ? Soup(kept) : kept;
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                Assert.Equal(0, Run(given, kept, op).LostParts);
                Assert.Equal(1, Run(given, filled, op).LostParts);
            }
        }

        // the six walls of a box, each a sheet of eight triangles of its own, drawn in by gap at its edges: no wall touches another
        static DMesh3 Walls(Vector3d centre, double half, double gap, int walls = 6)
        {
            var m = new DMesh3();
            for (int w = 0; w < walls; ++w) {
                int axis = w / 2, u = (axis + 1) % 3, v = (axis + 2) % 3;
                double side = w % 2 == 0 ? -half : half, h = half - gap;
                var id = new int[9];
                for (int k = 0; k < 9; ++k) {
                    Vector3d p = centre;
                    p[axis] += side;
                    p[u] += (k % 3 - 1) * h;
                    p[v] += (k / 3 - 1) * h;
                    id[k] = m.AppendVertex(p);
                }
                for (int k = 0; k < 4; ++k) {
                    int a = id[k / 2 * 3 + k % 2], b = id[k / 2 * 3 + k % 2 + 1], c = id[k / 2 * 3 + k % 2 + 3], d = id[k / 2 * 3 + k % 2 + 4];
                    if (side > 0) {
                        m.AppendTriangle(a, b, d);
                        m.AppendTriangle(a, d, c);
                    } else {
                        m.AppendTriangle(a, d, b);
                        m.AppendTriangle(a, c, d);
                    }
                }
            }
            return m;
        }

        // a small box stored as six walls that do not touch is a solid: lost it is seen, kept it is no fault, in every frame. One wall alone encloses nothing
        [Fact]
        public void ALostBoxOfWallsWithGaps_IsSeen_OneWallIsNot()
        {
            var at = new Vector3d(12, 5, 5);
            DMesh3 big = Box(0, 10), kept = Join(Box(0, 10), Box(at - 0.5 * Vector3d.One, at + 0.5 * Vector3d.One));
            foreach (double gap in new[] { 0.001, 0.03, 0.06 }) {
                DMesh3 given = Join(Box(0, 10), Walls(at, 0.5, gap));
                foreach (Similarity s in Similarity.All()) {
                    DMesh3 g = Invariance.Transformed(given, s), t = Invariance.Transformed(Tool(), s);
                    Assert.True(Run(g, Invariance.Transformed(big, s), Ops.Intersection, t).LostParts > 0, "gap " + gap + " " + s);
                    Assert.Equal(0, Run(g, Invariance.Transformed(kept, s), Ops.Intersection, t).LostParts);
                }
                Assert.Equal(Run(given, big, Ops.Intersection).LostParts, Run(given, big, Ops.Intersection, null, true).LostParts);
            }
            Assert.Equal(0, Run(Join(Box(0, 10), Walls(at, 0.5, 0.1, 1)), big, Ops.Intersection).LostParts);
            // beside a body with a hole, which the walls touch: with the body in one group a box this small does not count
            DMesh3 body = Box(0, 10);
            body.RemoveTriangle(3);
            var by = new Vector3d(10.5, 5, 5);
            foreach (double gap in new[] { 0.001, 0.03 }) {
                Assert.Equal(1, Run(Join(body, Walls(by, 0.5, gap)), big, Ops.Intersection).LostParts);
                Assert.Equal(0, Run(Join(body, Walls(by, 0.5, gap)), Join(Box(0, 10), Box(by - 0.5 * Vector3d.One, by + 0.5 * Vector3d.One)), Ops.Intersection).LostParts);
            }
        }

        // the walls by themselves and once together, whether they are close or not; other open parts are not joined across such a gap
        [Fact]
        public void Groups_JoinSeparateWallsOnce()
        {
            foreach (double gap in new[] { 0.001, 0.06 }) {
                List<Check.Group> g = Check.Groups(Walls(Vector3d.Zero, 0.5, gap), true);
                Assert.Equal(7, g.Count);
                Assert.Single(g, x => x.Parts.Count == 6);
            }
            Assert.Single(Check.Groups(Walls(Vector3d.Zero, 0.5, 0.06, 1), true));
            Assert.Equal(2, Check.Groups(Join(Open(Box(0, 1)), Open(Box(new Vector3d(1.2, 0, 0), new Vector3d(2.2, 1, 1)))), true).Count);
        }

        // a small solid beside a large one, and one that the operation does not show: inside other material, or cut away
        [Fact]
        public void ALostSolid_IsSeen_WhereItDecides()
        {
            DMesh3 big = Box(0, 10), beside = Box(-1, -0.9), within = Box(2, 2.1), away = Box(new Vector3d(11, 0, 0), new Vector3d(11.1, .1, .1));
            foreach (Ops op in new[] { Ops.Union, Ops.Difference }) {
                Assert.Equal(1, Run(Join(big, beside), big, op).LostParts);
                Assert.Equal(0, Run(Join(big, beside), Join(big, beside), op).LostParts);
                Assert.Equal(0, Run(Join(big, within), big, op).LostParts);
                Assert.Equal(0, Run(Join(big, away), big, op).LostParts);
            }
            Assert.Equal(2, Run(Join(big, beside, away, Box(-3, -2.9)), big, Ops.Union).LostParts);
            // of the second input
            Assert.Equal(1, Check.Run(new List<DMesh3> { big, Join(Tool(), Box(2, 2.1)) }, Ops.Difference, Exact(big, Tool(), Ops.Difference), 0.01, CancellationToken.None).LostParts);
            DMesh3 tool = Tool(), more = Join(tool, Box(-1, -0.9));
            Assert.Equal(1, Check.Run(new List<DMesh3> { big, more }, Ops.Union, Exact(big, tool, Ops.Union), 0.01, CancellationToken.None).LostParts);
            Assert.Equal(0, Check.Run(new List<DMesh3> { big, more }, Ops.Union, Exact(big, more, Ops.Union), 0.01, CancellationToken.None).LostParts);
            // nine tenths of it are in the other input: what shows decides
            Assert.Equal(1, Run(Join(big, Box(new Vector3d(20, 28, 20), new Vector3d(21, 30.2, 21))), big, Ops.Union).LostParts);
            // a hollow space that the other input fills
            Assert.Equal(0, Run(Join(big, Hollow(7, 8)), big, Ops.Union).LostParts);
        }

        // open parts whose boxes meet share one group: one of them is seen by itself, the group is not counted again
        [Fact]
        public void OneOpenPartOfMany_IsSeen()
        {
            var parts = new List<DMesh3>();
            for (int i = 0; i < 12; ++i)
                parts.Add(Box(new Vector3d(-2 + .001 * i, i, 0), new Vector3d(-1, i + .995, .3)));
            DMesh3 all = Join(parts.ToArray()), given = Join(parts.Select(p => Open(new DMesh3(p))).ToArray());
            Assert.Single(Check.Groups(given, false));
            Assert.Equal(0, Run(given, all, Ops.Union).LostParts);
            Assert.Equal(1, Run(given, Join(parts.Skip(1).ToArray()), Ops.Union).LostParts);
            Assert.Equal(3, Run(given, Join(parts.Skip(3).ToArray()), Ops.Union).LostParts);
            Assert.Equal(12, Run(Join(Box(20, 21), given), Box(20, 21), Ops.Union).LostParts);
        }

        // a separate box with 30 % cut off, in many places
        [Fact]
        public void AThirdOfAPart_IsSeen()
        {
            var parts = new List<DMesh3> { Box(0, 10) };
            var cut = new List<DMesh3> { Box(0, 10) };
            for (int i = 0; i < 12; ++i) {
                parts.Add(Box(new Vector3d(-2, 1.5 * i, 0), new Vector3d(-1, 1.5 * i + 1, 1)));
                cut.Add(Box(new Vector3d(-2, 1.5 * i, 0), new Vector3d(-1, 1.5 * i + 1, .65)));
            }
            Assert.Equal(12, Run(Join(parts.ToArray()), Join(cut.ToArray()), Ops.Union).LostParts);
        }

        // more than a quarter of it is gone, or less; and of a part that is hidden up to 1 % nothing is said, of one that shows a little more it is
        [Fact]
        public void APart_IsLost_WhereAQuarterOfWhatShowsIsMissing()
        {
            Func<double, DMesh3> beside = z => Box(new Vector3d(-2, 0, 0), new Vector3d(-1, 1, z));
            Assert.Equal(1, Run(Join(Box(0, 10), beside(1)), Join(Box(0, 10), beside(0.65)), Ops.Union).LostParts);
            Assert.Equal(0, Run(Join(Box(0, 10), beside(1)), Join(Box(0, 10), beside(0.85)), Ops.Union).LostParts);
            foreach (double shows in new[] { 0.01, 0.05, 0.2 })
                Assert.Equal(shows > 0.02 ? 1 : 0, Run(Join(Box(0, 10), Box(new Vector3d(-shows, 1, 1), new Vector3d(1 - shows, 2, 2))), Box(0, 10), Ops.Union).LostParts);
        }

        // a separate shell that faces inward is a solid (nonzero rule); an open part counts only where it is clear what is inside
        [Fact]
        public void ALostPart_IsSeen_ThatFacesInward()
        {
            DMesh3 inward = Hollow(-1, -0.5);
            Assert.Equal(1, Run(Join(Box(0, 10), inward), Box(0, 10), Ops.Union).LostParts);
            Assert.Equal(0, Run(Join(Box(0, 10), inward), Join(Box(0, 10), Box(-1, -0.5)), Ops.Union).LostParts);
        }

        // twelve parts of which 3.5 % show: two of 64 points on average, too few for one alone
        [Fact]
        public void APartThatHardlyShows_GetsMorePoints()
        {
            var parts = new List<DMesh3> { Box(0, 10) };
            for (int i = 0; i < 12; ++i)
                parts.Add(Box(new Vector3d(-.035, .5 + .7 * i, 1), new Vector3d(.965, 1 + .7 * i, 2)));
            Assert.Equal(12, Run(Join(parts.ToArray()), Box(0, 10), Ops.Union).LostParts);
            Assert.Equal(0, Run(Join(parts.ToArray()), Join(parts.ToArray()), Ops.Union).LostParts);
        }

        // a solid that is there twice, in both inputs or in one with a small offset: one copy alone changes nothing, but both are gone
        [Fact]
        public void ASolidThatIsThereTwice_IsSeen()
        {
            DMesh3 big = Box(0, 10), small = Box(-3, -2.4), tool = Join(Tool(), small);
            foreach (bool copies in new[] { false, true }) {
                DMesh3 given = Join(big, small), file = copies ? Join(given, Box(-3.002, -2.398)) : given;
                Assert.Equal(copies ? 3 : 2, Check.Run(new List<DMesh3> { file, tool }, Ops.Union, Exact(big, Tool(), Ops.Union), 0.01, CancellationToken.None).LostParts);
                Assert.Equal(0, Check.Run(new List<DMesh3> { file, tool }, Ops.Union, Exact(given, Tool(), Ops.Union), 0.01, CancellationToken.None).LostParts);
            }
            Assert.Equal(2, Run(Join(big, small, Box(-3.002, -2.398)), big, Ops.Union).LostParts);
            // open, as a group of loose faces, in both inputs
            DMesh3 loose = Loose(small);
            Assert.True(Check.Run(new List<DMesh3> { Join(big, loose), Join(Tool(), loose) }, Ops.Union, Exact(big, Tool(), Ops.Union), 0.01, CancellationToken.None).LostParts > 0);
            // an open one with a loose sheet in it: by itself, and as a group with the sheet that has the same box
            DMesh3 sheet = new DMesh3();
            sheet.AppendTriangle(sheet.AppendVertex(new Vector3d(-2.8, -2.8, -2.8)), sheet.AppendVertex(new Vector3d(-2.6, -2.8, -2.8)), sheet.AppendVertex(new Vector3d(-2.8, -2.6, -2.7)));
            Assert.Equal(1, Run(Join(big, Open(new DMesh3(small)), sheet), big, Ops.Union).LostParts);
            // the wall of a hollow space close under the surface has nearly the same box, but it is no copy
            DMesh3 can = Join(Box(-4, -2), Hollow(-3.99, -2.01));
            Assert.True(Run(Join(big, can), Join(big, Box(-4, -2)), Ops.Union).LostParts > 0);
            Assert.Equal(0, Run(Join(big, can), Join(big, can), Ops.Union).LostParts);
        }

        [Fact]
        public void Twins_AreFoundByTheirBoxes()
        {
            var boxes = new List<AxisAlignedBox3d>();
            foreach (double x in new[] { 0, 5, 0.01, 0, 0.5 })
                boxes.Add(new AxisAlignedBox3d(x, 0, 0, x + 1, 1, x == 5 ? 2 : 1));
            boxes.Add(new AxisAlignedBox3d(0, 0, 0, 1, 1, 1.5));
            boxes.Add(new AxisAlignedBox3d(0.05, 0, 0, 1.05, 1, 1));      // (3 % of the diagonal away: no copy)
            List<int>[] twins = Check.Twins(boxes, 100);
            Assert.Equal(new[] { 2, 3 }, twins[0].OrderBy(k => k));
            Assert.Equal(new[] { 0, 3 }, twins[2].OrderBy(k => k));
            Assert.Null(twins[1]);
            Assert.Null(twins[4]);
            Assert.Null(twins[5]);
            Assert.Null(twins[6]);
            Assert.All(Check.Twins(boxes, 0), Assert.Null);
            twins = Check.Twins(Enumerable.Repeat(boxes[0], 40).ToList(), 1000);
            Assert.All(twins, t => Assert.Equal(Check.MaxTwins, t.Count));
        }

        // a closed part encloses little of its box where its wall is thin; an open one may be a sheet, so it has to fill some of it
        [Theory]
        [InlineData(0.1, false)] [InlineData(0.03, false)] [InlineData(0.02, false)] [InlineData(0.1, true)]
        public void ACupWithAThinWall_IsSeen(double wall, bool open)
        {
            Func<double, DMesh3> ball = radius => {
                DMesh3 b = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = 10, NoSharedVertices = false }.Generate().MakeDMesh();
                if (Invariance.Volume(b) < 0)
                    b.ReverseOrientation();
                MeshTransforms.Translate(b, new Vector3d(-4, 0, 0));
                return b;
            };
            DMesh3 cup = Exact(ball(2), Exact(ball(2 - wall), Box(new Vector3d(-9, -9, 0), new Vector3d(0, 9, 9)), Ops.Union), Ops.Difference);
            DMesh3 file = open ? Open(new DMesh3(cup)) : cup;
            Assert.Equal(1, Run(Join(Box(0, 10), file), Box(0, 10), Ops.Union).LostParts);
            Assert.Equal(0, Run(Join(Box(0, 10), file), Join(Box(0, 10), cup), Ops.Union).LostParts);
        }

        // open sheets beside a body, alone or crossing each other, enclose nothing: no part is lost with them
        [Fact]
        public void OpenSheets_AreNoLostPart()
        {
            Func<Vector3d, Vector3d, Vector3d, DMesh3> sheet = (o, u, v) => {
                var m = new DMesh3();
                for (int i = 0; i < 9; ++i)
                    m.AppendVertex(o + (i % 3) * .5 * u + (i / 3) * .5 * v);
                foreach (int i in new[] { 0, 1, 3, 4 }) {
                    m.AppendTriangle(i, i + 1, i + 4);
                    m.AppendTriangle(i, i + 4, i + 3);
                }
                return m;
            };
            DMesh3 flat = sheet(new Vector3d(-3, 1, 1), new Vector3d(1, .3, 0), new Vector3d(.1, 1, .4)), other = sheet(new Vector3d(-2.6, 1, .7), new Vector3d(.1, .2, 1), new Vector3d(.1, 1, .4));
            Assert.Equal(0, Run(Join(Box(0, 10), flat), Box(0, 10), Ops.Union).LostParts);
            Assert.Equal(0, Run(Join(Box(0, 10), flat, other), Box(0, 10), Ops.Union).LostParts);
        }

        static DMesh3 Loose(DMesh3 box)
        {
            var faces = new DMesh3();
            foreach (int t in box.TriangleIndices()) {
                Vector3d n = 0.01 * box.GetTriNormal(t);
                Index3i v = box.GetTriangle(t);
                faces.AppendTriangle(faces.AppendVertex(box.GetVertex(v.a) + n), faces.AppendVertex(box.GetVertex(v.b) + n), faces.AppendVertex(box.GetVertex(v.c) + n));
            }
            return faces;
        }

        // a solid whose faces do not touch is a part only as a group
        [Fact]
        public void LooseFaces_AreOnePart()
        {
            DMesh3 box = Box(-3, -2.5), faces = Loose(box);
            Assert.Equal(1, Run(Join(Box(0, 10), faces), Box(0, 10), Ops.Union).LostParts);
            Assert.Equal(0, Run(Join(Box(0, 10), faces), Join(Box(0, 10), box), Ops.Union).LostParts);
        }

        // a thin bar across its box gets points too, and dust is no part
        [Fact]
        public void AThinBarAcrossItsBox_IsSeen_DustIsNot()
        {
            DMesh3 bar = Box(new Vector3d(0, 0, 0), new Vector3d(5, .002, .002));
            MeshTransforms.Rotate(bar, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, -2, 1).Normalized, 50));
            MeshTransforms.Translate(bar, new Vector3d(-8, 12, 12));
            Assert.Equal(1, Run(Join(Box(0, 10), bar), Box(0, 10), Ops.Union).LostParts);
            // (the inputs' box has a diagonal of 77.9)
            foreach (double share in new[] { 0.9e-5, 1.1e-5 }) {
                double s = 2 * share * 77.94 / Math.Sqrt(3) / 1.02;
                Assert.Equal(share > 1e-5 ? 1 : 0, Run(Join(Box(0, 10), Box(-1, -1 + s)), Box(0, 10), Ops.Union).LostParts);
            }
        }

        [Fact]
        public void TheCount_IsTheSame_InAllFrames_SerialAndRepeated()
        {
            DMesh3 given = Join(Box(0, 10), Open(Hollow(4.1, 6)), Box(-1, -0.9), Hollow(2, 3)), repaired = Join(Box(0, 10), Hollow(2, 3));
            foreach (Similarity s in Similarity.All()) {
                DMesh3 g = Invariance.Transformed(given, s), t = Invariance.Transformed(Tool(), s), result = Invariance.Transformed(Exact(repaired, Tool(), Ops.Difference), s);
                foreach (bool serial in new[] { false, true, false })
                    Assert.Equal(2, Check.Run(new List<DMesh3> { g, t }, Ops.Difference, result, 0.01, CancellationToken.None, serial).LostParts);
            }
        }

        // the pipeline: a repair that fills the hollow space gives a marked result, one that keeps it an unmarked one
        [Theory]
        [InlineData(4.1, 6, true)] [InlineData(4.95, 5.08, true)] [InlineData(4.1, 6, false)] [InlineData(4.95, 5.08, false)]
        public void Pipeline_MarksAFilledHollowSpace(double a, double b, bool fill)
        {
            DMesh3 given = Join(Open(Box(0, 10)), Hollow(a, b)), made = fill ? Box(0, 10) : Join(Box(0, 10), Hollow(a, b));
            int nt = given.TriangleCount;
            var p = new SolidBooleanPipeline(given, Tool(), Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RobustRepairSetupForTests = r => {
                r.PassThroughCleanParts = false;
                r.MinVolumeIoU = 0;
                r.NoHollowsPutBack = true;       // (else the repair keeps the space, or refuses)
                r.RefuseFilledHollows = false;
                if (r.Mesh.TriangleCount == nt)
                    r.RepairF = m => new DMesh3(made);
            } };
            for (int run = 0; run < 2; ++run) {
                Assert.True(p.Compute(), p.Error);
                Assert.Equal(fill ? 1 : 0, p.Report.RepairLostParts);
                Assert.Equal(fill, p.Report.RepairVolumeNotConfirmed);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
            }
        }

        // the whole way with the real repair: the cut opens the hollow space, or the result says that it does not
        [Theory]
        [InlineData(3, 7, "outer")] [InlineData(4.1, 6, "outer")] [InlineData(4.95, 5.08, "outer")] [InlineData(3, 7, "inner")] [InlineData(4.1, 6, "inner")] [InlineData(4.95, 5.08, "inner")]
        public void Pipeline_OpensTheHollowSpace_OrMarks(double a, double b, string hole)
        {
            DMesh3 outer = Box(0, 10), inner = Hollow(a, b);
            var p = new SolidBooleanPipeline(Join(hole == "outer" ? Open(outer) : outer, hole == "inner" ? Open(inner) : inner), Tool(), Ops.Difference) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            Assert.True(p.Compute(), p.Error);
            double want = 100 * Cut - (b - a) * (b - a) * (Cut - a), v = Invariance.Volume(p.Result);
            Assert.True(p.Report.RepairVolumeNotConfirmed || Math.Abs(v - want) < 1e-9 * want, "volume " + v + " instead of " + want);
            if (hole == "outer")
                Assert.False(p.Report.RepairVolumeNotConfirmed);
        }

        // what the repair says about inner shells reaches the report, also from the cache and from InputRepair: a wall that faces outward (taken for solid), and one that had to be put back
        [Theory]
        [InlineData("outward")] [InlineData("two outward")] [InlineData("hole")] [InlineData("plain")]
        public void Pipeline_SaysWhatTheRepairDidWithInnerShells(string kind)
        {
            DMesh3 inner = kind == "outward" ? Box(4.1, 6) : kind == "two outward" ? Join(Box(1, 3), Box(6, 8)) : kind == "hole" ? Open(Hollow(4.1, 6)) : Hollow(4.1, 6), given = Join(Open(Box(0, 10)), inner);
            var cache = new SolidBooleanRepairCache();
            foreach (string way in new[] { "refusal", "cache", "robust", "auto" }) {
                bool onRefusal = way == "refusal" || way == "cache";
                var p = new SolidBooleanPipeline(given, Tool(), Ops.Difference) { RepairOnRefusal = onRefusal, RepairOnRefusalCache = onRefusal ? cache : null, SkipAutoRepairForTests = way == "robust", RobustRepairSetupForTests = r => r.PassThroughCleanParts = false };
                if (!onRefusal)
                    p.InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust;
                Assert.True(p.Compute(), p.Error);
                SolidBooleanInputRepair rep = p.Report.RepairedInputs.Single(r => r.Index == 0);
                Assert.Equal(way == "auto" ? "MeshAutoRepair" : "MeshRobustRepair", rep.Method);
                int shells = kind == "outward" ? 1 : kind == "two outward" ? 2 : 0;
                Assert.Equal(way == "auto" ? 0 : shells, rep.UnclearShellsFilled);
                if (way == "auto")      // (that copy keeps the shell, so the boolean sees and reports it)
                    Assert.Equal(shells > 0, p.Report.InputsWithWindingOutsideZeroOne.Contains(0));
                double want = 100 * Cut - (shells > 0 ? 0 : 1.9 * 1.9 * (Cut - 4.1)), v = Invariance.Volume(p.Result);
                Assert.True(Math.Abs(v - want) < 1e-9 * want, "volume " + v + " instead of " + want + ", method " + rep.Method + ", put back " + rep.HollowSpacesPutBack);
                Assert.False(p.Report.RepairVolumeNotConfirmed);
                Assert.Equal(kind == "hole" && way != "auto", rep.HollowSpacesPutBack);
                string route = string.Join("|", p.Report.Route.Select(r => r.Change));
                Assert.Equal(rep.HollowSpacesPutBack, route.Contains("hollow spaces put back"));
                Assert.Equal(rep.UnclearShellsFilled > 0, route.Contains("taken for solid: " + shells));
            }
        }
    }
}
