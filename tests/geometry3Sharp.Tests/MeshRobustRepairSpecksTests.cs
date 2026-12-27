using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The grid step of MeshRobustRepair closes tiny bodies beside the rim of a hole, which stand for nothing in the input: they are dropped (#4098). Pieces of real thin parts, small separate parts
    /// and small hollow spaces stay
    /// </summary>
    public class MeshRobustRepairSpecksTests
    {
        static DMesh3 Box(Vector3d center, Vector3d half, int n = 1, bool outward = true)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(center, half), EdgeVertices = n + 1, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) > 0 != outward) m.ReverseOrientation();
            return m;
        }
        static DMesh3 Joined(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }
        static DMesh3 Torus(double tube, int around, int across)
        {
            var m = new DMesh3();
            for (int i = 0; i < around; ++i)
                for (int j = 0; j < across; ++j) {
                    double u = 2 * Math.PI * i / around, v = 2 * Math.PI * j / across, r = 1 + tube * Math.Cos(v);
                    m.AppendVertex(new Vector3d(r * Math.Cos(u), r * Math.Sin(u), tube * Math.Sin(v)));
                }
            Func<int, int, int> at = (i, j) => (i % around) * across + j % across;
            for (int i = 0; i < around; ++i)
                for (int j = 0; j < across; ++j) {
                    m.AppendTriangle(at(i, j), at(i + 1, j), at(i + 1, j + 1));
                    m.AppendTriangle(at(i, j), at(i + 1, j + 1), at(i, j + 1));
                }
            return m;
        }
        // without the connected patch of this share of the triangles around triangle start
        static DMesh3 WithHole(DMesh3 mesh, int start, double share)
        {
            var m = new DMesh3(mesh);
            var seen = new HashSet<int>() { start };
            var next = new Queue<int>(seen);
            var patch = new List<int>();
            while (patch.Count < share * mesh.TriangleCount) {
                int t = next.Dequeue();
                patch.Add(t);
                Index3i nbr = mesh.GetTriNeighbourTris(t);
                for (int j = 0; j < 3; ++j)
                    if (seen.Add(nbr[j])) next.Enqueue(nbr[j]);
            }
            foreach (int t in patch)
                m.RemoveTriangle(t);
            return new DMesh3(m, true);
        }
        static MeshRobustRepair Repaired(DMesh3 input, bool keep = false, int resolution = 48)
        {
            var r = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = resolution, KeepSpecksForTests = keep };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            Assert.True(r.Mesh.IsClosed());
            Assert.True(Invariance.AllFinite(r.Mesh));
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r.ResultPath);
            return r;
        }
        static List<int[]> Bodies(DMesh3 m)
        {
            var c = new MeshConnectedComponents(m);
            c.FindConnectedT();
            return c.Components.Select(x => x.Indices).OrderBy(x => x.Length).ToList();
        }
        static HashSet<string> Triangles(DMesh3 m, IEnumerable<int> ids)
        {
            return new HashSet<string>(ids.Select(t => string.Join(" ", new[] { 0, 1, 2 }.Select(j => m.GetVertex(m.GetTriangle(t)[j])).Select(p => p.x.ToString("R") + "," + p.y.ToString("R") + "," + p.z.ToString("R")).OrderBy(s => s, StringComparer.Ordinal))));
        }

        public static IEnumerable<object[]> Tori() => new[] { new object[] { 0.2, 0 }, new object[] { 0.2, 7 }, new object[] { 0.3, 201 } };

        /// <summary> a ring with a large hole: the bodies beside the rim are gone, and every other triangle is as before </summary>
        [Theory, MemberData(nameof(Tori))]
        public void SpecksBesideTheRimOfAHole_AreDropped_AndNothingElse(double tube, int start)
        {
            DMesh3 input = WithHole(Torus(tube, 20, 11), start, 0.35);
            MeshRobustRepair r = Repaired(input), kept = Repaired(input, true);
            List<int[]> before = Bodies(kept.Mesh);
            Assert.InRange(before.Count, 6, 14);
            Assert.Single(Bodies(r.Mesh));
            Assert.Equal(before.Count - 1, r.SpecksDropped);
            Assert.Equal(0, kept.SpecksDropped);
            Assert.Equal(Triangles(kept.Mesh, before.Last()), Triangles(r.Mesh, r.Mesh.TriangleIndices()));
            Assert.Equal(kept.ResultLosses, r.ResultLosses);
            // without the checks of the result it is the plain grid result
            var plain = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 48, MinVolumeIoU = 0, RepairF = x => new DMesh3(), ExactResolve = false };
            Assert.True(plain.Apply(), plain.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, plain.ResultPath);
            Assert.Equal("0 " + before.Count, plain.SpecksDropped + " " + Bodies(plain.Mesh).Count);
        }

        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SpecksBesideTheRimOfAHole_AreDropped_InEveryFrame(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 input = WithHole(Torus(0.2, 20, 11), 7, 0.35);
            MeshRobustRepair r = Repaired(Invariance.Transformed(input, sim)), one = Repaired(input);
            Assert.Single(Bodies(r.Mesh));
            Assert.InRange(r.SpecksDropped, 1, 30);
            if (sim == Similarity.Pow2Small || sim == Similarity.Pow2Large) {
                Assert.Equal(one.SpecksDropped, r.SpecksDropped);
                Assert.Equal("", Invariance.Difference(one.Mesh, Invariance.MappedBack(r.Mesh, sim)));
            }
        }

        /// <summary> two rings apart are repaired one by one: SpecksDropped is the sum </summary>
        [Fact]
        public void TwoRings_CountTogether()
        {
            DMesh3 one = WithHole(Torus(0.2, 20, 11), 7, 0.35), two = WithHole(Torus(0.2, 20, 11), 0, 0.35);
            MeshTransforms.Translate(two, new Vector3d(5, 0, 0));
            MeshRobustRepair r = Repaired(Joined(one, two)), kept = Repaired(Joined(one, two), true);
            Assert.Equal(2, Bodies(r.Mesh).Count);
            Assert.InRange(r.SpecksDropped, 2, 40);
            Assert.Equal(Bodies(kept.Mesh).Count - 2, r.SpecksDropped);
            // far apart, the grid of both together is too coarse for either: each is repaired alone, and the count is that of these two results
            MeshTransforms.Translate(two, new Vector3d(400, 0, 0));
            r = new MeshRobustRepair(Joined(one, two));
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(2, r.ClusterCount);
            Assert.Equal(2, Bodies(r.Mesh).Count);
            kept = new MeshRobustRepair(Joined(one, two)) { KeepSpecksForTests = true };
            Assert.True(kept.Apply(), kept.ResultReason);
            Assert.Equal(Bodies(kept.Mesh).Count - 2, r.SpecksDropped);
        }

        [Fact]
        public void Reuse_AndOrderOfTheTriangles()
        {
            DMesh3 input = WithHole(Torus(0.2, 20, 11), 7, 0.35);
            MeshRobustRepair r = Repaired(input);
            DMesh3 first = r.Mesh;
            Assert.True(r.SpecksDropped > 0);
            r.Mesh = Box(Vector3d.Zero, Vector3d.One);
            Assert.True(r.Apply());
            Assert.Equal(0, r.SpecksDropped);
            r.Mesh = new DMesh3(input);
            Assert.True(r.Apply());
            Assert.Equal("", Invariance.Difference(first, r.Mesh));
            Assert.Single(Bodies(Repaired(Invariance.Permuted(input, 3)).Mesh));
        }

        /// <summary> the repair lost a part of a box, and the grid closes a small piece of the box beside the rim: the winding number is unclear there in what the grid got, but the file has solid </summary>
        [Fact]
        public void APieceThatIsSolidInTheFile_Stays()
        {
            DMesh3 ring = WithHole(Torus(0.29, 20, 11), 401, 0.34), box = Box(Vector3d.Zero, new Vector3d(0.25, 0.23, 0.08), 4);
            MeshTransforms.Rotate(box, Vector3d.Zero, new Quaterniond(new Vector3d(0.35, 0.92, 0.2).Normalized, 245));
            MeshTransforms.Translate(box, new Vector3d(0.32, 1.03, 0.12));
            DMesh3 file = Joined(ring, box), torn = new DMesh3(file);
            foreach (int t in file.TriangleIndices().Where(t => t >= ring.TriangleCount && file.GetTriCentroid(t).Distance(new Vector3d(0.22, 1.01, 0.05)) < 0.31).ToList())
                torn.RemoveTriangle(t);
            Func<bool, MeshRobustRepair> repaired = keep => {
                var r = new MeshRobustRepair(new DMesh3(file)) { SolidifyResolution = 48, AlphaWrapFallback = false, KeepSpecksForTests = keep, RepairF = x => new DMesh3(torn, true) };
                Assert.True(r.Apply(), r.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
                Assert.Equal(MeshRobustRepair.ResultPaths.Solidify + " False", r.ResultPath + " " + r.UsedInput);
                return r;
            };
            MeshRobustRepair with = repaired(false), all = repaired(true);
            var inFile = new DMeshAABBTree3(file, true);
            var inTorn = new DMeshAABBTree3(new DMesh3(torn, true), true);
            Func<DMesh3, List<double>> small = m => Bodies(m).Take(Bodies(m).Count - 1).Select(b => inFile.FastWindingNumber(new DSubmesh3(m, b).SubMesh.GetBounds().Center)).ToList();
            Assert.InRange(small(all.Mesh).Count, 3, 8);
            Assert.Single(small(all.Mesh), w => w > 0.95);
            Assert.InRange(Assert.Single(small(with.Mesh)), 0.95, 1.05);
            Assert.InRange(inTorn.FastWindingNumber(new DSubmesh3(with.Mesh, Bodies(with.Mesh)[0]).SubMesh.GetBounds().Center), 0.4, 0.74);
            Assert.Equal(small(all.Mesh).Count - 1, with.SpecksDropped);
        }

        static bool Center(Vector3d p) => p.x * p.x + p.y * p.y < 0.45;
        /// <summary> a wire that is thinner than a cell comes back in pieces, beside a body with a hole: the pieces are real, the specks of the body are not </summary>
        [Fact]
        public void PiecesOfAThinWire_SmallParts_AndSmallHollows_Stay()
        {
            DMesh3 ring = WithHole(Torus(0.2, 20, 11), 7, 0.35);
            // (all inside the ring, so that one grid takes them together. The wire is thick in two places and far thinner than a cell elsewhere)
            DMesh3 wire = Box(Vector3d.Zero, new Vector3d(0.6, 0.03, 0.03), 12);
            foreach (int v in wire.VertexIndices()) {
                Vector3d p = wire.GetVertex(v);
                double thick = Math.Abs(Math.Abs(p.x) - 0.3) < 0.11 ? 1 : 0.1;
                wire.SetVertex(v, new Vector3d(p.x, thick * p.y, thick * p.z));
            }
            // (open at one end, or it would be put back as a whole)
            wire.RemoveTriangle(wire.TriangleIndices().First(t => Math.Abs(wire.GetTriNormal(t).x) > 0.9));
            DMesh3 small = Box(new Vector3d(0, 0.4, 0), new Vector3d(0.05, 0.05, 0.05), 2);
            DMesh3 block = Box(new Vector3d(0, -0.45, 0), new Vector3d(0.15, 0.15, 0.15), 2), hollow = Box(new Vector3d(0, -0.45, 0), new Vector3d(0.07, 0.07, 0.07), 1, false);
            DMesh3 input = Joined(ring, wire, small, block, hollow);
            MeshRobustRepair r = Repaired(input), kept = Repaired(input, true);
            Assert.True(r.SpecksDropped > 0);
            Func<DMesh3, Func<Vector3d, bool>, List<int[]>> at = (m, where) => Bodies(m).Where(b => where(m.GetTriCentroid(b[0]))).ToList();
            foreach (var (name, where, atLeast) in new (string, Func<Vector3d, bool>, int)[] { ("wire", p => Center(p) && Math.Abs(p.y) < 0.25, 2), ("small part", p => Center(p) && p.y > 0.25, 1), ("block and hollow", p => Center(p) && p.y < -0.25, 2) }) {
                List<int[]> now = at(r.Mesh, where), then = at(kept.Mesh, where);
                Assert.True(then.Count >= atLeast, name + " " + then.Count);
                Assert.Equal(name + " " + then.Count, name + " " + now.Count);
            }
            Assert.Equal(6, Bodies(r.Mesh).Count);         // (the ring, two pieces of the wire, the small part, the block and its hollow)
        }

        const double Cell = 0.1;
        // the walls x = 1 and y = 1, one sheet of single triangles, with the solid at smaller x and y
        static DMesh3 Walls(bool soup = false)
        {
            DMesh3 m = Box(Vector3d.Zero, Vector3d.One, 2);
            foreach (int t in m.TriangleIndices().Where(t => m.GetTriNormal(t).x + m.GetTriNormal(t).y < 0.5).ToList())
                m.RemoveTriangle(t);
            m = new DMesh3(m, true);
            if (soup == false)
                return m;
            var s = new DMesh3();
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                s.AppendTriangle(s.AppendVertex(m.GetVertex(tv.a)), s.AppendVertex(m.GetVertex(tv.b)), s.AppendVertex(m.GetVertex(tv.c)));
            }
            return s;
        }
        // is the body dropped from a result that has a large body, too?
        static bool Dropped(DMesh3 body, DMesh3 input, double cell = Cell, Func<bool> cancelF = null, DMesh3 large = null)
        {
            large = large ?? Box(new Vector3d(-0.5, -0.5, 0), new Vector3d(1.4, 1.4, 1));
            DMesh3 result = Joined(body, large);
            int dropped = MeshRobustRepairSpecks.Drop(result, input, new DMesh3[0], cell, cancelF ?? (() => false));
            Assert.Equal(dropped, 2 - Bodies(result).Count);
            Assert.Equal(large.TriangleCount, Bodies(result).Last().Length);
            return dropped == 1;
        }

        [Fact]
        public void WhichBodiesAreSpecks()
        {
            Func<double, double, double, DMesh3> speck = (x, y, z) => Box(new Vector3d(x, y, z), new Vector3d(0.03, 0.03, 0.03));
            foreach (bool soup in new[] { false, true }) {
                DMesh3 walls = Walls(soup);
                // on one side of the sheet, also at its edge, a hollow one, and one with nothing near it
                Assert.True(Dropped(speck(1.01, 0, 0.3), walls));
                Assert.True(Dropped(speck(1, 1, 0.3), walls));
                Assert.True(Dropped(Box(new Vector3d(1.01, 0, 0.3), new Vector3d(0.03, 0.03, 0.03), 1, false), walls));
                Assert.True(Dropped(speck(3, 3, 3), walls));
                // up to 16 cells across
                Assert.True(Dropped(Box(new Vector3d(1, 0, 0), new Vector3d(0.03, 0.03, 0.79)), walls));
                Assert.False(Dropped(Box(new Vector3d(1, 0, 0), new Vector3d(0.03, 0.03, 0.81)), walls));
                // a thin plate has a second side
                DMesh3 back = Box(new Vector3d(0.99, 0, 0), new Vector3d(0.01, 1, 1), 2);
                Assert.False(Dropped(speck(1, 0, 0.3), Joined(walls, back)));
                // a part of its own, closed, or a flake: kept if the body is about as large as it, also if the wall is near
                DMesh3 flake = new DMesh3();
                flake.AppendTriangle(flake.AppendVertex(new Vector3d(1.05, 0, 0.3)), flake.AppendVertex(new Vector3d(1.05, 0.1, 0.3)), flake.AppendVertex(new Vector3d(1.05, 0, 0.4)));
                Assert.False(Dropped(speck(1.05, 0.03, 0.33), Joined(walls, flake)));
                Assert.False(Dropped(speck(3, 3, 3), Joined(walls, speck(3, 3, 3))));
                // a large sheet of its own is another wall of the large body if this lies on it, and else what the speck stands for
                foreach (double x in new[] { 1.05, 1.15, 3 }) {
                    DMesh3 sheet = new DMesh3();
                    sheet.AppendTriangle(sheet.AppendVertex(new Vector3d(x, -1, -1)), sheet.AppendVertex(new Vector3d(x, 1, -1)), sheet.AppendVertex(new Vector3d(x, 0, 1)));
                    Assert.Equal(x + " " + (x < 1.1), x + " " + Dropped(speck(x, 0, 0), Joined(walls, sheet)));
                }
                // what is within a cell counts, and nothing farther away
                Assert.False(Dropped(speck(3.11, 3, 3), Joined(walls, speck(3, 3, 3))));
                Assert.True(Dropped(speck(3.25, 3, 3), Joined(walls, speck(3, 3, 3))));
                // a small part beside the middle of a long triangle, and a second side beside the tip of a body
                Assert.False(Dropped(Box(new Vector3d(1, 0, 0), new Vector3d(0.03, 0.03, 0.5)), Joined(walls, Box(new Vector3d(0.93, 0, 0.17), new Vector3d(0.03, 0.03, 0.03)))));
                DMesh3 spike = new DMesh3();
                int a = spike.AppendVertex(new Vector3d(0.98, -0.02, -0.5)), b = spike.AppendVertex(new Vector3d(1.02, 0, -0.5)), c = spike.AppendVertex(new Vector3d(0.98, 0.02, -0.5)), d = spike.AppendVertex(new Vector3d(0.97, 0, 0.5));
                foreach (Index3i t in new[] { new Index3i(a, c, b), new Index3i(a, b, d), new Index3i(b, c, d), new Index3i(c, a, d) })
                    spike.AppendTriangle(t);
                Assert.True(Invariance.Volume(spike) > 0);
                Assert.True(Dropped(spike, walls));
                Assert.False(Dropped(spike, Joined(walls, Box(new Vector3d(1.02, 0, 0.5), new Vector3d(0.03, 0.9, 0.1)))));
            }
        }

        /// <summary>
        /// a piece in the corner of a closed box: the three sides that it lies on all face within a right angle of their mean direction, as one side of a sheet does. The file has solid there (or, with the
        /// box as a hollow space, nothing), so it is no speck. Just outside the corner it is one
        /// </summary>
        [Fact]
        public void ACornerOfAClosedPart_Stays()
        {
            Func<double, bool, DMesh3> corner = (x, outward) => Box(new Vector3d(x, x, x), new Vector3d(0.03, 0.03, 0.03), 2, outward);
            DMesh3 large = Box(new Vector3d(-0.07, -0.07, -0.07), new Vector3d(0.93, 0.93, 0.93)), closed = Box(Vector3d.Zero, Vector3d.One, 4), open = new DMesh3(closed);
            foreach (int t in open.TriangleIndices().Where(t => open.GetTriNormal(t).x < -0.9 && Math.Abs(open.GetTriCentroid(t).y) < 0.5 && Math.Abs(open.GetTriCentroid(t).z) < 0.5).ToList())
                open.RemoveTriangle(t);
            DMesh3 room = Joined(Box(Vector3d.Zero, new Vector3d(1.5, 1.5, 1.5), 4), Box(Vector3d.Zero, Vector3d.One, 4, false)), twice = Joined(closed, closed);
            Func<DMesh3, DMesh3> tear = m => {
                var left = new DMesh3(m);
                foreach (int t in left.TriangleIndices().Where(t => Math.Abs(left.GetTriNormal(t).z) > 0.9 || left.GetTriCentroid(t).x + left.GetTriCentroid(t).y < 0.9).ToList())
                    left.RemoveTriangle(t);
                return left;
            };
            DMesh3 torn = tear(closed), tornRoom = Joined(Box(Vector3d.Zero, new Vector3d(1.5, 1.5, 1.5), 4), tear(Box(Vector3d.Zero, Vector3d.One, 4, false)));
            DMesh3 turned = new DMesh3(closed);
            turned.ReverseOrientation();
            Assert.InRange(new DMeshAABBTree3(torn, true).FastWindingNumber(new Vector3d(0.96, 0.96, 0.96)), 0.5, 0.74);
            Assert.InRange(new DMeshAABBTree3(tornRoom, true).FastWindingNumber(new Vector3d(0.96, 0.96, 0.96)), 0.26, 0.5);
            // (an open sheet that runs the other way, across the corner: the file is unclear there, the box by itself is not)
            var sheet = new DMesh3();
            sheet.AppendTriangle(sheet.AppendVertex(new Vector3d(-6, -6, 1.3)), sheet.AppendVertex(new Vector3d(1.2, 7, 1.3)), sheet.AppendVertex(new Vector3d(7, 1.2, 1.3)));
            DMesh3 covered = Joined(closed, sheet);
            Assert.InRange(new DMeshAABBTree3(covered, true).FastWindingNumber(new Vector3d(0.96, 0.96, 0.96)), 0.5, 0.74);
            foreach (Similarity sim in Similarity.All()) {
                Func<DMesh3, DMesh3, DMesh3, bool> droppedWith = (body, input, file) => {
                    DMesh3 result = Invariance.Transformed(Joined(body, large), sim);
                    return MeshRobustRepairSpecks.Drop(result, Invariance.Transformed(input, sim), file == null ? new DMesh3[0] : new[] { new DMesh3(), Invariance.Transformed(file, sim) }, Cell * sim.Scale, () => false) == 1;
                };
                Func<DMesh3, DMesh3, bool> dropped = (body, input) => droppedWith(body, input, null);
                foreach (DMesh3 input in new[] { closed, open, twice, covered }) {
                    Assert.False(dropped(corner(0.96, true), input), sim.Name);
                    Assert.True(dropped(corner(1.04, true), input), sim.Name);
                    Assert.True(dropped(corner(0.96, false), input), sim.Name + ", a hollow space where the file has solid");
                }
                // (a repair lost most of the sides of the box, or of the room, before the grid: the file still has them)
                Assert.True(dropped(corner(0.96, true), torn), sim.Name);
                Assert.False(droppedWith(corner(0.96, true), torn, closed), sim.Name + ", solid in the file");
                Assert.False(droppedWith(corner(0.96, true), torn, turned), sim.Name + ", solid in the file, which is inside out there");
                Assert.True(dropped(corner(0.96, true), turned), sim.Name + ", the grid got it so: no solid there");
                Assert.False(droppedWith(corner(0.96, true), closed, torn), sim.Name + ", solid in what the grid got");
                Assert.True(droppedWith(corner(1.04, true), torn, closed), sim.Name);
                Assert.True(droppedWith(corner(0.96, false), torn, closed), sim.Name);
                Assert.True(dropped(corner(0.96, false), tornRoom), sim.Name);
                Assert.False(droppedWith(corner(0.96, false), tornRoom, room), sim.Name + ", empty in the file");
                Assert.True(droppedWith(corner(0.96, true), tornRoom, room), sim.Name);
                Assert.False(dropped(corner(0.96, false), room), sim.Name + ", the corner of a hollow space");
                Assert.True(dropped(corner(0.96, true), room), sim.Name + ", solid where the file has a hollow space");
            }
        }

        /// <summary> it is asked at points in the body, and most of them decide: a body across a face goes by its larger part, and one that lies around an edge does not count as solid for what the edge has between its arms </summary>
        [Fact]
        public void MostOfTheBodyDecides()
        {
            DMesh3 closed = Box(Vector3d.Zero, Vector3d.One, 4), large = Box(new Vector3d(-0.07, -0.07, -0.07), new Vector3d(0.93, 0.93, 0.93));
            Func<DMesh3, bool> dropped = body => MeshRobustRepairSpecks.Drop(Joined(body, large), closed, new DMesh3[0], Cell, () => false) == 1;
            Assert.False(dropped(Box(new Vector3d(0, 0, 0.99), new Vector3d(0.03, 0.03, 0.03))));
            Assert.True(dropped(Box(new Vector3d(0, 0, 1.01), new Vector3d(0.03, 0.03, 0.03))));
            // an angle on the outside of the edge, a prism over the outline
            var outline = new[] { new Vector2d(1.01, 0.4), new Vector2d(1.05, 0.4), new Vector2d(1.05, 1.05), new Vector2d(0.4, 1.05), new Vector2d(0.4, 1.01), new Vector2d(1.01, 1.01) };
            var angle = new DMesh3();
            foreach (double z in new[] { -0.05, 0.05 })
                foreach (Vector2d v in outline)
                    angle.AppendVertex(new Vector3d(v.x, v.y, z));
            foreach (var (i, j, k) in new[] { (0, 1, 2), (0, 2, 5), (5, 2, 3), (5, 3, 4) }) {
                angle.AppendTriangle(i, k, j);
                angle.AppendTriangle(6 + i, 6 + j, 6 + k);
            }
            for (int i = 0; i < 6; ++i) {
                angle.AppendTriangle(i, (i + 1) % 6, 6 + (i + 1) % 6);
                angle.AppendTriangle(i, 6 + (i + 1) % 6, 6 + i);
            }
            Assert.True(angle.IsClosed() && Invariance.Volume(angle) > 0);
            Assert.True(dropped(angle));
        }

        /// <summary> a sharp edge: the surface beside the body turns by more than a right angle from its mean direction </summary>
        [Fact]
        public void ABodyAtASharpEdge_Stays()
        {
            foreach (var (angle, stays) in new[] { (60.0, true), (80, false), (120, false) }) {
                // the wall x = 1 below the edge in three triangles, and one that goes back from the edge at this angle to the wall
                var input = new DMesh3();
                Func<double, double, double, int> v = (x, y, z) => input.AppendVertex(new Vector3d(x, y, z));
                double rad = angle * MathUtil.Deg2Rad;
                int p = v(1, 1, 0), lo = v(1, 1, -2), hi = v(1, 1, 2), l = v(1, -1, -3), h = v(1, -1, 3), back = v(1 - 2 * Math.Sin(rad), 1 - 2 * Math.Cos(rad), 0), lo2 = v(1, 1, -2), hi2 = v(1, 1, 2);
                foreach (Index3i t in new[] { new Index3i(p, l, lo), new Index3i(p, h, l), new Index3i(p, hi, h), new Index3i(hi2, lo2, back) })
                    input.AppendTriangle(t);
                Assert.True(input.GetTriNormal(0).x > 0.99 && Math.Abs(input.GetTriNormal(3).x + Math.Cos(rad)) < 1e-9 && input.GetTriNormal(3).y > 0);
                Assert.Equal(angle + " " + stays, angle + " " + (Dropped(Box(new Vector3d(1, 1, 0), new Vector3d(0.03, 0.03, 0.03)), input, large: Box(Vector3d.Zero, new Vector3d(0.95, 1, 3))) == false));
            }
        }

        [Fact]
        public void NothingToAsk_AndACancel_DropNothing()
        {
            DMesh3 speck = Box(new Vector3d(1.01, 0, 0.3), new Vector3d(0.03, 0.03, 0.03)), walls = Walls();
            Assert.False(Dropped(speck, walls, Cell, () => true));
            foreach (double cell in new[] { 0, -1, double.NaN, double.PositiveInfinity })
                Assert.False(Dropped(speck, walls, cell));
            Assert.False(Dropped(speck, new DMesh3()));
            Assert.Equal(0, MeshRobustRepairSpecks.Drop(new DMesh3(), walls, new DMesh3[0], Cell, () => false));
            // a single body is the result, however small, and of several the largest stays
            Assert.Equal(0, MeshRobustRepairSpecks.Drop(speck, walls, new DMesh3[0], Cell, () => false));
            DMesh3 two = Joined(Box(new Vector3d(1.01, 0.3, 0.3), new Vector3d(0.03, 0.03, 0.03)), Box(new Vector3d(1.01, 0.5, 0.3), new Vector3d(0.03, 0.03, 0.04)));
            DMesh3 piece = new DMesh3();
            piece.AppendTriangle(piece.AppendVertex(new Vector3d(1, 0.25, 0.1)), piece.AppendVertex(new Vector3d(1, 0.65, 0.3)), piece.AppendVertex(new Vector3d(1, 0.25, 0.5)));
            Assert.Equal(1, MeshRobustRepairSpecks.Drop(two, piece, new DMesh3[0], Cell, () => false));
            Assert.InRange(Invariance.Volume(two), 0.06 * 0.06 * 0.08 * 0.999, 0.06 * 0.06 * 0.08 * 1.001);
        }

        /// <summary>
        /// a body on a part of the input of which the large body shows less than half is what the grid kept of that part. The part is one long rectangle, or the same with one half in small triangles
        /// </summary>
        [Fact]
        public void ABodyOnAPartThatTheLargeBodyDoesNotShow_Stays()
        {
            foreach (int split in new[] { 1, 8, 32 })
                foreach (var (to, dropped) in new[] { (-1.5, false), (-0.6, false), (0.4, true), (4, true) }) {
                    // the rectangle y = -4 to 4 at x = 1, and a large body on it from y = -4 to about "to" (and two cells more)
                    var input = new DMesh3();
                    for (int k = 0; k < 2; ++k) {
                        int n = k == 0 ? 1 : split;
                        for (int i = 0; i < n; ++i) {
                            double lo = -4 + 4 * k + 4.0 * i / n, hi = lo + 4.0 / n;
                            int a = input.AppendVertex(new Vector3d(1, lo, 0)), b = input.AppendVertex(new Vector3d(1, hi, 0)), c = input.AppendVertex(new Vector3d(1, hi, 1)), d = input.AppendVertex(new Vector3d(1, lo, 1));
                            input.AppendTriangle(a, b, c);
                            input.AppendTriangle(a, c, d);
                        }
                    }
                    DMesh3 large = Box(new Vector3d(0, (to - 4) / 2, 0.5), new Vector3d(0.95, (to + 4) / 2, 0.5));
                    Assert.Equal(split + " " + to + " " + dropped, split + " " + to + " " + Dropped(Box(new Vector3d(1.01, 3, 0.5), new Vector3d(0.03, 0.03, 0.03)), input, large: large));
                }
        }

        // a shallow cap of a sphere, and a strip bent to an arc, both open and of single triangles across
        static DMesh3 Cap(Vector3d center, double radius, double height, int n = 24)
        {
            var m = new DMesh3();
            int top = m.AppendVertex(center + new Vector3d(0, 0, height));
            for (int k = 1; k <= 4; ++k)
                for (int i = 0; i < n; ++i) {
                    double u = 2 * Math.PI * i / n, r = k / 4.0;
                    m.AppendVertex(center + new Vector3d(radius * r * Math.Cos(u), radius * r * Math.Sin(u), height * (1 - r * r)));
                }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(top, 1 + i, 1 + j);
                for (int k = 0; k < 3; ++k) {
                    m.AppendTriangle(1 + k * n + i, 1 + (k + 1) * n + i, 1 + (k + 1) * n + j);
                    m.AppendTriangle(1 + k * n + i, 1 + (k + 1) * n + j, 1 + k * n + j);
                }
            }
            return m;
        }
        static DMesh3 Strip(Vector3d center, double length, double width, double height, int n = 16)
        {
            var m = new DMesh3();
            for (int i = 0; i <= n; ++i) {
                double s = 2.0 * i / n - 1;
                foreach (int side in new[] { -1, 1 })
                    m.AppendVertex(center + new Vector3d(length * s / 2, side * width / 2, height * (1 - s * s)));
                if (i > 0) {
                    m.AppendTriangle(2 * i - 2, 2 * i, 2 * i + 1);
                    m.AppendTriangle(2 * i - 2, 2 * i + 1, 2 * i - 1);
                }
            }
            return m;
        }

        public static IEnumerable<object[]> OpenPieces() => new[] { "cap", "strip" }.SelectMany(p => new[] { 0.08, 0.12 }.Select(h => new object[] { p, h }));

        /// <summary> a shallow open piece beside a body with a large hole: the flat bodies that the grid closes over the piece are what is left of it, the specks at the hole's rim are not </summary>
        [Theory, MemberData(nameof(OpenPieces))]
        public void WhatTheGridKeepsOfAShallowOpenPiece_Stays(string piece, double height)
        {
            DMesh3 ring = WithHole(Torus(0.2, 20, 11), 7, 0.35);
            DMesh3 input = Joined(ring, piece == "cap" ? Cap(Vector3d.Zero, 0.45, height) : Strip(Vector3d.Zero, 0.9, 0.2, height));
            MeshRobustRepair r = Repaired(input), kept = Repaired(input, true);
            Func<DMesh3, int> onPiece = m => Bodies(m).Count(b => Center(m.GetTriCentroid(b[0])));
            Assert.True(onPiece(kept.Mesh) >= 1);
            Assert.Equal(onPiece(kept.Mesh), onPiece(r.Mesh));
            Assert.InRange(r.SpecksDropped, 1, 30);
            Assert.Equal(1 + onPiece(kept.Mesh), Bodies(r.Mesh).Count);
        }

        /// <summary> a cancel while the specks are searched is a cancel of the repair </summary>
        [Fact]
        public void ACancelInTheRepair_ReturnsFalse()
        {
            DMesh3 input = WithHole(Torus(0.2, 20, 11), 7, 0.35);
            int specks = 0;
            var r = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 48 };
            r.CancelF = () => {
                if (new System.Diagnostics.StackTrace().GetFrames().Any(f => f.GetMethod()?.DeclaringType == typeof(MeshRobustRepairSpecks)))
                    ++specks;
                return specks > 0;
            };
            Assert.False(r.Apply());
            Assert.True(specks > 0);
        }
    }
}
