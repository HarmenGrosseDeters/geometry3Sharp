using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Skin weights by heat (MeshSkinWeights): bars, a pair of legs that touch and a block figure in separate pieces, all made of boxes, so that every
    /// rule has a case where it alone decides.
    /// </summary>
    public class MeshSkinWeightsTests
    {
        const int Trunk = 0, Left = 1, Right = 2;

        /// <summary>A closed box whose faces are grids, so that a joint has vertices around it.</summary>
        static DMesh3 Box(Vector3d lo, Vector3d hi, int nx = 1, int ny = 1, int nz = 1)
        {
            var gen = new GridBox3Generator {
                Box = new Box3d((lo + hi) / 2, (hi - lo) / 2), EdgeVertices = Math.Max(nx, Math.Max(ny, nz)) + 1, NoSharedVertices = false };
            return gen.Generate().MakeDMesh();
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var all = new DMesh3();
            var editor = new MeshEditor(all);
            foreach (var p in parts) editor.AppendMesh(p);
            return all;
        }

        /// <summary>A bar of length 10 along x with a joint in the middle.</summary>
        static MeshSkinWeights Bar(int steps = 20)
        {
            var mesh = Box(new Vector3d(-5, -0.5, -0.5), new Vector3d(5, 0.5, 0.5), steps);
            return new MeshSkinWeights(mesh, new[] {
                new Segment3d(new Vector3d(-4.8, 0, 0), Vector3d.Zero), new Segment3d(Vector3d.Zero, new Vector3d(4.8, 0, 0)) }) { ClosedMesh = mesh };
        }

        /// <summary>
        /// Trunk, two legs whose inner faces are 0.02 apart (less than a cell, so the closed surface fuses them), and, as a separate piece, a hand
        /// that leans against the left leg.
        /// </summary>
        static MeshSkinWeights Figure(Similarity s = null)
        {
            var mesh = Join(
                Box(new Vector3d(-1, -0.4, 4), new Vector3d(1, 0.4, 7), 8),
                Box(new Vector3d(-0.9, -0.35, 0), new Vector3d(-0.01, 0.35, 4.2), 10),
                Box(new Vector3d(0.01, -0.35, 0), new Vector3d(0.9, 0.35, 4.2), 10),
                Box(new Vector3d(-1.3, -0.2, 2.5), new Vector3d(-0.89, 0.2, 3.9), 4));
            var bones = new[] {
                (new Vector3d(0, 0, 4.2), new Vector3d(0, 0, 6.8)),
                (new Vector3d(-0.45, 0, 4), new Vector3d(-0.45, 0, 0.2)),
                (new Vector3d(0.45, 0, 4), new Vector3d(0.45, 0, 0.2)),
                (new Vector3d(-1.1, 0, 3.8), new Vector3d(-1.1, 0, 2.6)) };
            // no face on a plane of the closed surface's grid, where rounding would decide
            foreach (int v in mesh.VertexIndices()) { var p = mesh.GetVertex(v); mesh.SetVertex(v, new Vector3d(p.x + 0.0013 * p.z, p.y + 0.0021 * p.x, p.z + 0.0017 * p.y)); }
            s = s ?? Similarity.Identity;
            foreach (int v in mesh.VertexIndices()) mesh.SetVertex(v, s.Apply(mesh.GetVertex(v)));
            return new MeshSkinWeights(mesh, bones.Select(b => new Segment3d(s.Apply(b.Item1), s.Apply(b.Item2))).ToArray()) {
                BoneGroups = new[] { Trunk, Left, Right, 3 }, SolidResolution = 47 };
        }

        static double[] Row(MeshSkinWeights skin, int v)
        {
            var row = new double[skin.Bones.Count];
            for (int k = v * MeshSkinWeights.BonesPerVertex; k < (v + 1) * MeshSkinWeights.BonesPerVertex; k++)
                if (skin.BoneIndex[k] >= 0) row[skin.BoneIndex[k]] += skin.Weight[k];
            return row;
        }

        static void AssertWellFormed(MeshSkinWeights skin)
        {
            Assert.Equal(MeshSkinWeights.Status.Success, skin.ResultStatus);
            Assert.Equal(skin.Mesh.MaxVertexID * MeshSkinWeights.BonesPerVertex, skin.Weight.Length);
            for (int v = 0; v < skin.Mesh.MaxVertexID; v++) {
                var bones = skin.BoneIndex.Skip(v * MeshSkinWeights.BonesPerVertex).Take(MeshSkinWeights.BonesPerVertex).ToArray();
                var weights = skin.Weight.Skip(v * MeshSkinWeights.BonesPerVertex).Take(MeshSkinWeights.BonesPerVertex).ToArray();
                if (!skin.Mesh.IsVertex(v)) { Assert.All(bones, b => Assert.Equal(-1, b)); continue; }
                Assert.Equal(1, weights.Sum(), 12);
                Assert.True(bones[0] >= 0);
                for (int k = 0; k < bones.Length; k++) {
                    Assert.Equal(bones[k] >= 0, weights[k] > 0);
                    if (k > 0) Assert.True(weights[k] <= weights[k - 1], "strongest first");
                    if (k > 0) Assert.True(bones[k - 1] >= 0 || bones[k] < 0, "no gap in the run");
                }
                Assert.Equal(bones.Count(b => b >= 0), bones.Where(b => b >= 0).Distinct().Count());
            }
        }

        [Fact]
        public void Bar_FollowsItsBonesAndSharesTheJoint()
        {
            var skin = Bar();
            Assert.True(skin.Compute());
            AssertWellFormed(skin);
            foreach (int v in skin.Mesh.VertexIndices()) {
                double x = skin.Mesh.GetVertex(v).x, w = Row(skin, v)[1];
                if (x < -2) Assert.InRange(w, 0, 0.02);
                if (x > 2) Assert.InRange(w, 0.98, 1);
                if (Math.Abs(x) < 1e-9) Assert.InRange(w, 0.4, 0.6);
                foreach (int u in skin.Mesh.VtxVerticesItr(v))
                    if (skin.Mesh.GetVertex(u).x > x + 0.1) Assert.True(Row(skin, u)[1] >= w - 0.02, "the second bone takes over along the bar");
            }
        }

        [Fact]
        public void Bar_MovingTheJointSlightlyChangesTheWeightsSlightly()
        {
            // the ring in the middle is as near to one bone as to the other; which one is nearer by a hair must not decide
            double[] Middle(double joint)
            {
                var skin = Bar(10);
                skin.Bones = new[] { new Segment3d(new Vector3d(-4.8, 0, 0), new Vector3d(joint, 0, 0)), new Segment3d(new Vector3d(joint, 0, 0), new Vector3d(4.8, 0, 0)) };
                Assert.True(skin.Compute());
                var ring = skin.Mesh.VertexIndices().Where(v => Math.Abs(skin.Mesh.GetVertex(v).x) < 1e-9).ToList();
                Assert.True(ring.Count >= 8);
                return ring.Select(v => Row(skin, v)[1]).ToArray();
            }
            double[] a = Middle(-0.02), b = Middle(0.02);
            Assert.All(a.Zip(b, (x, y) => Math.Abs(x - y)), d => Assert.True(d < 0.05, d.ToString()));
        }

        /// <summary>
        /// Two bars, one of them stored inside out (the smaller, the larger, or one of two equal ones, whose volumes cancel): the weights of the bars that
        /// both face outward, because each part of ClosedMesh is turned by itself.
        /// </summary>
        [Theory]
        [InlineData(0.5, 0)]
        [InlineData(0.5, 1)]
        [InlineData(0.3, 0)]
        [InlineData(0.3, 1)]
        public void ClosedMesh_PartInsideOut_SameWeights(double half, int turned)
        {
            MeshSkinWeights Two(int inward)
            {
                var a = Box(new Vector3d(-5, -0.5, -0.5), new Vector3d(5, 0.5, 0.5), 20);
                var b = Box(new Vector3d(-5, 3 - half, -half), new Vector3d(5, 3 + half, half), 20);
                if (inward >= 0) (inward == 0 ? a : b).ReverseOrientation();
                var mesh = Join(a, b);
                var bones = new List<Segment3d>();
                foreach (double y in new[] { 0.0, 3.0 }) {
                    bones.Add(new Segment3d(new Vector3d(-4.8, y, 0), new Vector3d(0, y, 0)));
                    bones.Add(new Segment3d(new Vector3d(0, y, 0), new Vector3d(4.8, y, 0)));
                }
                return new MeshSkinWeights(mesh, bones.ToArray()) { ClosedMesh = mesh };
            }
            MeshSkinWeights right = Two(-1), skin = Two(turned);
            int[] before = skin.ClosedMesh.TriangleIndices().Select(t => skin.ClosedMesh.GetTriangle(t).a).ToArray();
            Assert.True(right.Compute());
            Assert.True(skin.Compute(), skin.ResultStatus.ToString());
            AssertWellFormed(skin);
            foreach (int v in skin.Mesh.VertexIndices()) {
                double[] want = Row(right, v), got = Row(skin, v);
                for (int b = 0; b < want.Length; b++)
                    Assert.Equal(want[b], got[b], 9);
            }
            Assert.Equal(before, skin.ClosedMesh.TriangleIndices().Select(t => skin.ClosedMesh.GetTriangle(t).a));  // the given mesh stays as it is
        }

        [Fact]
        public void Figure_NoVertexFollowsTwoLimbs()
        {
            var skin = Figure();
            Assert.True(skin.Compute());
            AssertWellFormed(skin);
            foreach (int v in skin.Mesh.VertexIndices()) {
                var p = skin.Mesh.GetVertex(v);
                var w = Row(skin, v);
                Assert.True(w.Skip(1).Count(x => x > 0) <= 1, $"two limbs at {p}: {string.Join(" ", w)}");
                if (p.z < 3 && p.x > -0.9 && Math.Abs(p.x) > 0.005 && Math.Abs(p.y) > 0.3) Assert.True(w[p.x < 0 ? Left : Right] > 0.9, $"leg at {p}: {string.Join(" ", w)}");
            }
        }

        [Fact]
        public void Figure_CrotchBelongsToTheTrunk()
        {
            // between the legs both pull alike: neither may win there, or the skin would tear from one side to the other
            var skin = Figure();
            Assert.True(skin.Compute());
            var between = skin.Mesh.VertexIndices().Where(v => { var p = skin.Mesh.GetVertex(v); return Math.Abs(p.x) < 0.006 && Math.Abs(p.z - 4) < 0.01; }).ToList();
            Assert.True(between.Count >= 9);
            Assert.All(between, v => Assert.True(Row(skin, v)[Trunk] > 0.85, string.Join(" ", Row(skin, v))));
        }

        [Fact]
        public void Figure_WithoutGroupsLegsPullEachOther()
        {
            // the case above needs its rule
            var skin = Figure();
            skin.BoneGroups = null;
            Assert.True(skin.Compute());
            Assert.Contains(skin.Mesh.VertexIndices(), v => Row(skin, v)[Left] > 0.1 && Row(skin, v)[Right] > 0.1);
        }

        [Fact]
        public void Figure_PieceFollowsOnlyLimbsInsideIt()
        {
            var skin = Figure();
            Assert.True(skin.Compute());
            // the skin of the leg under the hand: the heat there is the hand's, it goes to the leg and not to the trunk
            var covered = skin.Mesh.VertexIndices().Where(v => { var p = skin.Mesh.GetVertex(v); return Math.Abs(p.x + 0.9) < 0.006 && Math.Abs(p.y) < 0.1 && p.z > 2.5 && p.z < 3.6; }).ToList();
            Assert.Equal(9, covered.Count);
            Assert.All(covered, v => Assert.True(Row(skin, v)[Left] > 0.95, string.Join(" ", Row(skin, v))));
            var pieces = new MeshConnectedComponents(skin.Mesh);
            pieces.FindConnectedT();
            Assert.Equal(4, pieces.Count);
            foreach (var piece in pieces.Components) {
                var vertices = piece.Indices.SelectMany(t => { var x = skin.Mesh.GetTriangle(t); return new[] { x.a, x.b, x.c }; }).Distinct().ToList();
                double x0 = vertices.Average(v => skin.Mesh.GetVertex(v).x), z0 = vertices.Average(v => skin.Mesh.GetVertex(v).z);
                if (x0 < -1) Assert.All(vertices, v => Assert.Equal(0, Row(skin, v)[Left])); // the hand
                else if (z0 < 3 && x0 < 0) Assert.All(vertices, v => Assert.Equal(0, Row(skin, v)[3])); // the leg it leans on
            }
        }

        [Theory]
        [InlineData(Trunk)]
        [InlineData(Left)]
        public void Figure_BoneOutsideMovesNothing(int group)
        {
            // just in front of the hand and the left leg, nearer to some of their skin than the leg's own bone
            var skin = Figure();
            skin.Bones = skin.Bones.Concat(new[] { new Segment3d(new Vector3d(-0.95, 0.45, 3.8), new Vector3d(-0.95, 0.45, 2.6)) }).ToArray();
            skin.BoneGroups = new[] { Trunk, Left, Right, 3, group };
            Assert.True(skin.Compute());
            AssertWellFormed(skin);
            Assert.All(skin.Mesh.VertexIndices(), v => Assert.Equal(0, Row(skin, v)[4]));
        }

        [Fact]
        public void BoneOutside_StillServesWhatMayFollowNothingElse()
        {
            var bar = Bar();
            bar.Bones = bar.Bones.Concat(new[] { new Segment3d(new Vector3d(-1, 2, 0), new Vector3d(1, 2, 0)) }).ToArray();
            bar.AllowedBones = (v, b) => b == 2 || bar.Mesh.GetVertex(v).x < 4;
            Assert.True(bar.Compute());
            AssertWellFormed(bar);
            foreach (int v in bar.Mesh.VertexIndices()) Assert.Equal(bar.Mesh.GetVertex(v).x < 4 ? 0 : 1, Row(bar, v)[2]);
        }

        [Fact]
        public void SeparateLeg_AlsoFollowsTheTrunk()
        {
            var both = Figure();
            var mesh = Join(Box(new Vector3d(-1, -0.4, 4), new Vector3d(1, 0.4, 7), 8), Box(new Vector3d(-0.9, -0.35, 0), new Vector3d(-0.01, 0.35, 4.2), 10));
            var skin = new MeshSkinWeights(mesh, both.Bones.Take(2).ToArray()) { BoneGroups = new[] { Trunk, Left }, SolidResolution = 47 };
            Assert.True(skin.Compute());
            AssertWellFormed(skin);
            Assert.Contains(mesh.VertexIndices(), v => mesh.GetVertex(v).z < 3.9 && Row(skin, v)[0] > 0.1);
        }

        [Fact]
        public void ShearedTriangles_KeepTheWeightsSmooth()
        {
            // very slanted triangles have negative cotangents; kept, they would let a bone push heat away
            var skin = Bar();
            foreach (int v in skin.Mesh.VertexIndices()) {
                var p = skin.Mesh.GetVertex(v);
                skin.Mesh.SetVertex(v, new Vector3d(p.x + 8 * p.y * (1 - Math.Abs(p.x) / 5), p.y, p.z));
            }
            Assert.True(skin.Compute());
            AssertWellFormed(skin);
            double step = skin.Mesh.EdgeIndices().Max(e => { var x = skin.Mesh.GetEdgeV(e); return Math.Abs(Row(skin, x.a)[1] - Row(skin, x.b)[1]); });
            Assert.InRange(step, 0, 0.44);
        }

        [Fact]
        public void TextureSeams_ChangeNothing()
        {
            // every triangle with corners of its own, as after an import with seams everywhere: the pieces are still the four boxes
            var whole = Figure();
            Assert.True(whole.Compute());
            var mesh = new DMesh3(); var from = new List<int>();
            foreach (var t in whole.Mesh.Triangles()) {
                var ids = new[] { t.a, t.b, t.c }.Select(v => { from.Add(v); return mesh.AppendVertex(whole.Mesh.GetVertex(v)); }).ToArray();
                mesh.AppendTriangle(ids[0], ids[1], ids[2]);
            }
            var split = new MeshSkinWeights(mesh, whole.Bones) { BoneGroups = whole.BoneGroups, SolidResolution = whole.SolidResolution };
            Assert.True(split.Compute());
            for (int v = 0; v < from.Count; v++) {
                double[] a = Row(whole, from[v]), b = Row(split, v);
                for (int k = 0; k < a.Length; k++) Assert.Equal(a[k], b[k], 6);
            }
        }

        [Fact]
        public void BoneAreas_KeepTheSidesOfAWideTrunk()
        {
            // a wide plate with a middle bone and an arm bone that starts inside its side
            var mesh = Box(new Vector3d(-3, -0.4, 0), new Vector3d(3, 0.4, 6), 12);
            var skin = new MeshSkinWeights(mesh, new[] {
                new Segment3d(new Vector3d(0, 0, 0.3), new Vector3d(0, 0, 5.7)), new Segment3d(new Vector3d(2.7, 0, 5.7), new Vector3d(2.7, 0, 0.3)) }) { ClosedMesh = mesh };
            int side = mesh.VertexIndices().OrderBy(v => mesh.GetVertex(v).DistanceSquared(new Vector3d(2, 0.4, 3))).First();
            Assert.True(skin.Compute());
            Assert.True(Row(skin, side)[1] > 0.7);
            Vector3d a = new Vector3d(-2.4, 0, 0.3), b = new Vector3d(2.4, 0, 0.3), c = new Vector3d(2.4, 0, 5.7), d = new Vector3d(-2.4, 0, 5.7);
            skin.BoneAreas = new IReadOnlyList<Triangle3d>[] { new[] { new Triangle3d(a, b, c), new Triangle3d(a, c, d) }, null };
            Assert.True(skin.Compute());
            Assert.True(Row(skin, side)[0] > 0.7);
        }

        [Fact]
        public void AllowedBones_AreTheOnlyOnes()
        {
            var skin = Bar();
            skin.AllowedBones = (v, b) => b == 0 || skin.Mesh.GetVertex(v).y > 0;
            Assert.True(skin.Compute());
            AssertWellFormed(skin);
            foreach (int v in skin.Mesh.VertexIndices()) {
                var p = skin.Mesh.GetVertex(v);
                if (p.y <= 0) Assert.Equal(1, Row(skin, v)[0]);
                else if (p.x > 2) Assert.True(Row(skin, v)[1] > 0.9);
            }
            skin.AllowedBones = (v, b) => v > 0;
            Assert.False(skin.Compute());
            Assert.Equal(MeshSkinWeights.Status.InvalidInput, skin.ResultStatus);
        }

        [Fact]
        public void PartsThatSeeNoBone_HangOnTheNearestPlace()
        {
            // two buttons in a row above the right end: the outer one is nearer to the inner one than to the bar
            var bar = Bar();
            var mesh = Join(bar.Mesh, Box(new Vector3d(3, -0.1, 0.6), new Vector3d(3.2, 0.1, 0.7)), Box(new Vector3d(3, -0.1, 0.8), new Vector3d(3.2, 0.1, 0.9)));
            var skin = new MeshSkinWeights(mesh, bar.Bones) { ClosedMesh = mesh };
            Assert.True(skin.Compute());
            AssertWellFormed(skin);
            var buttons = mesh.VertexIndices().Where(v => mesh.GetVertex(v).z > 0.55).ToList();
            Assert.Equal(16, buttons.Count);
            Assert.All(buttons, v => Assert.True(Row(skin, v)[1] > 0.98));
            Assert.All(buttons, v => Assert.Equal(Row(skin, buttons[0]), Row(skin, v))); // rigid
        }

        [Fact]
        public void PartThatSeesNoBone_StaysRigidAcrossAJoint()
        {
            // a long buckle over the joint: its two ends are nearest to different bones
            var bar = Bar();
            double joint = bar.Bones[0].P1.x;
            var mesh = Join(bar.Mesh, Box(new Vector3d(joint - 1, -0.1, 0.6), new Vector3d(joint + 1.2, 0.1, 0.7)));
            var skin = new MeshSkinWeights(mesh, bar.Bones) { ClosedMesh = mesh };
            Assert.True(skin.Compute());
            AssertWellFormed(skin);
            var buckle = mesh.VertexIndices().Where(v => mesh.GetVertex(v).z > 0.55).ToList();
            Assert.Equal(8, buckle.Count);
            Assert.All(buckle, v => Assert.Equal(Row(skin, buckle[0]), Row(skin, v)));
        }

        [Fact]
        public void MoreThanFourBones_KeepTheStrongest()
        {
            // six equal bones side by side in one cube: many vertices are warmed by all of them
            var mesh = Box(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1), 6);
            var bones = Enumerable.Range(0, 6).Select(i => { var d = new Vector3d(Math.Cos(i * Math.PI / 3), Math.Sin(i * Math.PI / 3), 0); return new Segment3d(0.05 * d, 0.1 * d); }).ToArray();
            var skin = new MeshSkinWeights(mesh, bones) { ClosedMesh = mesh };
            Assert.True(skin.Compute());
            AssertWellFormed(skin);
            Assert.Contains(mesh.VertexIndices(), v => skin.BoneIndex[4 * v + 3] >= 0);
        }

        [Fact]
        public void Refusals_NameTheirReason()
        {
            var skin = Bar();
            Assert.Equal(MeshSkinWeights.Status.NotComputed, skin.ResultStatus);
            Assert.Throws<InvalidOperationException>(() => skin.Deform(new Quaterniond[2], new Vector3d[2]));
            Assert.True(skin.Compute());
            void Refused(MeshSkinWeights.Status expected, Action<MeshSkinWeights> change)
            {
                var s = Bar();
                Assert.True(s.Compute());
                change(s);
                Assert.False(s.Compute());
                Assert.Equal(expected, s.ResultStatus);
                Assert.Null(s.Weight);
                Assert.Null(s.BoneIndex);
            }
            Refused(MeshSkinWeights.Status.InvalidInput, s => s.Mesh = new DMesh3());
            Refused(MeshSkinWeights.Status.InvalidInput, s => s.Mesh = null);
            Refused(MeshSkinWeights.Status.InvalidInput, s => s.Bones = new Segment3d[0]);
            Refused(MeshSkinWeights.Status.InvalidInput, s => s.Bones = new[] { new Segment3d(Vector3d.Zero, new Vector3d(double.NaN, 0, 0)) });
            Refused(MeshSkinWeights.Status.InvalidInput, s => s.BoneGroups = new[] { 0 });
            Refused(MeshSkinWeights.Status.InvalidInput, s => s.BoneAreas = new IReadOnlyList<Triangle3d>[1]);
            Refused(MeshSkinWeights.Status.InvalidInput, s => { s.Mesh = new DMesh3(s.Mesh); s.Mesh.SetVertex(0, new Vector3d(double.PositiveInfinity, 0, 0)); });
            Refused(MeshSkinWeights.Status.InvalidInput, s => { s.ClosedMesh = new DMesh3(s.Mesh); s.ClosedMesh.SetVertex(0, new Vector3d(double.NaN, 0, 0)); });
            Refused(MeshSkinWeights.Status.NoClosedSurface, s => { s.ClosedMesh = new DMesh3(s.Mesh); s.ClosedMesh.RemoveTriangle(0); });
            Refused(MeshSkinWeights.Status.NoBoneInside, s => s.Bones = new[] { new Segment3d(new Vector3d(0, 0, 9), new Vector3d(1, 0, 9)) });
            Refused(MeshSkinWeights.Status.Cancelled, s => s.Cancel = new ProgressCancel(() => true));
        }

        [Fact]
        public void PointBonesAndDeletedVertices_AreFine()
        {
            var skin = Bar();
            var mesh = new DMesh3(skin.Mesh);
            int extra = mesh.AppendVertex(new Vector3d(0, 0, 3));
            mesh.RemoveVertex(extra);
            mesh.AppendVertex(new Vector3d(4, 0, 0.5)); // a loose vertex on the surface
            skin = new MeshSkinWeights(mesh, new[] { new Segment3d(new Vector3d(-4, 0, 0), new Vector3d(-4, 0, 0)), new Segment3d(new Vector3d(4, 0, 0), new Vector3d(4, 0, 0)) }) { ClosedMesh = skin.Mesh };
            Assert.True(skin.Compute());
            AssertWellFormed(skin);
            foreach (int v in mesh.VertexIndices()) if (Math.Abs(mesh.GetVertex(v).x) > 3) Assert.True(Row(skin, v)[mesh.GetVertex(v).x < 0 ? 0 : 1] > 0.95);
        }

        [Fact]
        public void InsideOutBodyAndFarLooseVertex_ChangeNothing()
        {
            var skin = Bar();
            Assert.True(skin.Compute());
            var weight = skin.Weight;
            skin.ClosedMesh = new DMesh3(skin.Mesh);
            skin.ClosedMesh.ReverseOrientation();
            Assert.True(skin.Compute());
            Assert.Equal(weight, skin.Weight);

            var figure = Figure();
            Assert.True(figure.Compute());
            weight = figure.Weight;
            figure.Mesh.AppendVertex(new Vector3d(0, 0, 1000));
            Assert.True(figure.Compute());
            AssertWellFormed(figure);
            Assert.Equal(weight, figure.Weight.Take(weight.Length));
        }

        [Fact]
        public void Similarities_GiveTheSameWeights()
        {
            var reference = Figure();
            Assert.True(reference.Compute());
            foreach (var s in Similarity.All()) {
                var skin = Figure(s);
                Assert.True(skin.Compute(), s.Name);
                AssertWellFormed(skin);
                if (s.IsExact) {
                    Assert.Equal(reference.BoneIndex, skin.BoneIndex);
                    Assert.Equal(reference.Weight, skin.Weight);
                    continue;
                }
                // the closed surface is a grid along the axes: another one after a rotation
                bool turned = !s.Rotation.EpsilonEqual(Matrix3d.Identity, 0);
                double worst = reference.Mesh.VertexIndices().Max(v => Row(reference, v).Zip(Row(skin, v), (a, b) => Math.Abs(a - b)).Max());
                double mean = reference.Mesh.VertexIndices().Average(v => Row(reference, v).Zip(Row(skin, v), (a, b) => Math.Abs(a - b)).Max());
                Assert.True(turned ? mean < 0.05 : worst < 0.01, $"{s.Name}: worst {worst}, mean {mean}");
            }
        }

        [Fact]
        public void ClosedMesh_SimilaritiesGiveTheSameWeights()
        {
            // no grid here: the same surface in every pose
            var reference = Bar();
            Assert.True(reference.Compute());
            foreach (var s in Similarity.All()) {
                var skin = Bar();
                var mesh = new DMesh3(skin.Mesh);
                foreach (int v in mesh.VertexIndices()) mesh.SetVertex(v, s.Apply(mesh.GetVertex(v)));
                skin = new MeshSkinWeights(mesh, skin.Bones.Select(b => new Segment3d(s.Apply(b.P0), s.Apply(b.P1))).ToArray()) { ClosedMesh = mesh };
                Assert.True(skin.Compute(), s.Name);
                double worst = mesh.VertexIndices().Max(v => Math.Abs(Row(reference, v)[0] - Row(skin, v)[0]));
                if (s.IsExact) Assert.Equal(reference.Weight, skin.Weight);
                else Assert.True(worst < 1e-3, $"{s.Name}: {worst}");
            }
        }

        [Fact]
        public void RepeatedAndSerialRuns_AreBitIdentical()
        {
            var skin = Figure();
            Assert.True(skin.Compute());
            var index = skin.BoneIndex; var weight = skin.Weight;
            var before = new DMesh3(skin.Mesh);
            Assert.True(skin.Compute());
            Assert.Equal(index, skin.BoneIndex);
            Assert.Equal(weight, skin.Weight);
            Assert.True(before.IsSameMesh(skin.Mesh, true, false, false, false, true));
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int seed in new[] { 0, 1, 7 }) {
                    gParallel.SerialOrderOnThisThread = seed;
                    var serial = Figure();
                    Assert.True(serial.Compute());
                    Assert.Equal(index, serial.BoneIndex);
                    Assert.Equal(weight, serial.Weight);
                }
            } finally { gParallel.SerialOnThisThread = false; gParallel.SerialOrderOnThisThread = 0; }
        }

        static double Girth(DMesh3 rest, DMesh3 moved, double x)
        {
            // mean distance from the axis of the ring at x, for motions that keep the axis
            var ring = rest.VertexIndices().Where(v => Math.Abs(rest.GetVertex(v).x - x) < 1e-6).ToList();
            Assert.True(ring.Count >= 8);
            return ring.Average(v => { var p = moved.GetVertex(v); return Math.Sqrt(p.y * p.y + p.z * p.z); });
        }

        [Fact]
        public void Deform_TwistKeepsItsThicknessWithDualQuaternions()
        {
            var skin = Bar();
            Assert.True(skin.Compute());
            var turn = new[] { Quaterniond.Identity, Quaterniond.AxisAngleD(Vector3d.AxisX, 150) };
            var none = new[] { Vector3d.Zero, Vector3d.Zero };
            double rest = Girth(skin.Mesh, skin.Mesh, 0);
            Assert.InRange(Girth(skin.Mesh, skin.Deform(turn, none), 0) / rest, 0.999, 1.001);
            Assert.InRange(Girth(skin.Mesh, skin.Deform(turn, none, MeshSkinWeights.Blending.Linear), 0) / rest, 0, 0.5);
            // -q is the same rotation
            var other = new[] { Quaterniond.Identity, -turn[1] };
            foreach (var blending in new[] { MeshSkinWeights.Blending.Linear, MeshSkinWeights.Blending.DualQuaternion })
                AssertSame(skin.Deform(turn, none, blending), skin.Deform(other, none, blending), 1e-12);
        }

        static void AssertSame(DMesh3 a, DMesh3 b, double tolerance)
        {
            foreach (int v in a.VertexIndices()) Assert.True(a.GetVertex(v).Distance(b.GetVertex(v)) <= tolerance, $"vertex {v}: {a.GetVertex(v)} and {b.GetVertex(v)}");
        }

        [Fact]
        public void Deform_OneMotionForAllBonesIsThatMotion()
        {
            foreach (var place in new[] { Vector3d.Zero, new Vector3d(632117.25, 5712043.5, 113.75) }) {
                var bar = Bar();
                var mesh = new DMesh3(bar.Mesh);
                MeshTransforms.Translate(mesh, place);
                var skin = new MeshSkinWeights(mesh, bar.Bones.Select(b => new Segment3d(b.P0 + place, b.P1 + place)).ToArray()) { ClosedMesh = mesh };
                Assert.True(skin.Compute());
                // a turn around the bar's own middle and a shift; far from the origin its translation is as large as the coordinates
                var q = Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 77);
                var shift = new Vector3d(0.5, -2, 1);
                var t = place - q * place + shift;
                var expected = new DMesh3(mesh);
                foreach (int v in mesh.VertexIndices()) expected.SetVertex(v, q * (mesh.GetVertex(v) - place) + place + shift);
                double tolerance = place == Vector3d.Zero ? 1e-12 : 1e-8;
                foreach (var blending in new[] { MeshSkinWeights.Blending.Linear, MeshSkinWeights.Blending.DualQuaternion }) {
                    AssertSame(expected, skin.Deform(new[] { q, 2.0 * q }, new[] { t, t }, blending), tolerance); // rotations are normalized
                    AssertSame(mesh, skin.Deform(new[] { Quaterniond.Identity, Quaterniond.Identity }, new[] { Vector3d.Zero, Vector3d.Zero }, blending), tolerance);
                }
            }
        }

        [Fact]
        public void Deform_BentBarStaysWhole()
        {
            var skin = Bar();
            Assert.True(skin.Compute());
            var before = new DMesh3(skin.Mesh);
            var bent = skin.Deform(new[] { Quaterniond.Identity, Quaterniond.AxisAngleD(Vector3d.AxisZ, 90) }, new[] { Vector3d.Zero, Vector3d.Zero });
            Assert.True(bent.IsClosed());
            Assert.True(before.IsSameMesh(skin.Mesh, true, false, false, false, true)); // the input stays
            foreach (int v in skin.Mesh.VertexIndices()) {
                var p = skin.Mesh.GetVertex(v);
                if (p.x > 3) Assert.True(bent.GetVertex(v).Distance(new Vector3d(-p.y, p.x, p.z)) < 0.1);
                if (p.x < -3) Assert.True(bent.GetVertex(v).Distance(p) < 0.1);
            }
            Assert.Throws<ArgumentException>(() => skin.Deform(new[] { Quaterniond.Identity }, new Vector3d[2]));
            Assert.Throws<ArgumentException>(() => skin.Deform(new[] { Quaterniond.Identity, Quaterniond.Zero }, new Vector3d[2]));
            Assert.Throws<ArgumentException>(() => skin.Deform(new[] { Quaterniond.Identity, Quaterniond.Identity }, new Vector3d[1]));
            skin.Mesh.AppendVertex(Vector3d.Zero);
            Assert.Throws<InvalidOperationException>(() => skin.Deform(new[] { Quaterniond.Identity, Quaterniond.Identity }, new Vector3d[2]));
        }
    }
}
