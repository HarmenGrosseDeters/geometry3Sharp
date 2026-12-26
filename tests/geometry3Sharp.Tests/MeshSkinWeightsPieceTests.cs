using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshSkinWeights: which bones run through a piece of the mesh (short, inside out, open, with only the trunk inside), where
    /// parts without a bone hang, and unused vertices of the closed surface (#3930).
    /// </summary>
    public class MeshSkinWeightsPieceTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1, int steps)
        {
            Vector3d lo = new Vector3d(x0, y0, z0), hi = new Vector3d(x1, y1, z1);
            return new GridBox3Generator { Box = new Box3d((lo + hi) / 2, (hi - lo) / 2), EdgeVertices = steps + 1, NoSharedVertices = false }.Generate().MakeDMesh();
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var all = new DMesh3();
            foreach (var p in parts) MeshEditor.Append(all, p);
            return all;
        }

        static Segment3d Bone(double x0, double y0, double z0, double x1, double y1, double z1) => new Segment3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1));

        static double Share(MeshSkinWeights skin, int v, int bone)
        {
            double sum = 0;
            for (int k = 4 * v; k < 4 * v + 4; k++) if (skin.BoneIndex[k] == bone) sum += skin.Weight[k];
            return sum;
        }

        static double Most(MeshSkinWeights skin, int vertices, int bone)
        {
            Assert.True(skin.Compute());
            return Enumerable.Range(0, vertices).Max(v => Share(skin, v, bone));
        }

        [Fact]
        public void PieceWithOnlyTheTrunkInside_DoesNotFollowTheHandBesideIt()
        {
            var robe = Box(-1, -0.4, 0, 1, 0.4, 5, 10);
            var skin = new MeshSkinWeights(Join(robe, Box(1.02, -0.3, 2, 1.5, 0.3, 3, 4)), new[] { Bone(0, 0, 0.3, 0, 0, 4.7), Bone(1.26, 0, 2.2, 1.26, 0, 2.8) }) {
                BoneGroups = new[] { 0, 1 }, SolidResolution = 50 };
            Assert.Equal(0, Most(skin, robe.MaxVertexID, 1));
        }

        // an arm along x, a cuff around it (the first vertices) and a hand of another limb that lies on the cuff
        static MeshSkinWeights Cuff(double from, double to, Action<DMesh3> change = null, Similarity s = null)
        {
            var cuff = Box(from, -0.5, -0.5, to, 0.5, 0.5, 6);
            change?.Invoke(cuff);
            double x = (from + to) / 2, half = Math.Min(0.35, (to - from) / 2);
            var mesh = Join(cuff, Box(-0.5, -0.3, -0.3, 8.5, 0.3, 0.3, 12), Box(x - half, 0.4, -0.45, x + half, 1.2, 0.45, 4));
            s = s ?? Similarity.Identity;
            foreach (int v in mesh.VertexIndices()) mesh.SetVertex(v, s.Apply(mesh.GetVertex(v)));
            var bones = new[] { Bone(0, 0, 0, 8, 0, 0), Bone(x - 0.1, 0.8, 0, x + 0.1, 0.8, 0) };
            return new MeshSkinWeights(mesh, bones.Select(b => new Segment3d(s.Apply(b.P0), s.Apply(b.P1))).ToArray()) { BoneGroups = new[] { 1, 2 }, SolidResolution = 60 };
        }

        [Theory]
        [InlineData(2.6, 3.4)]      // around a sample at 1/8 of the bone
        [InlineData(2.1, 2.9)]      // between two of them
        [InlineData(5.2, 5.4)]
        public void ShortPiece_FollowsOnlyTheLimbThatRunsThroughIt(double from, double to)
        {
            Assert.Equal(0, Most(Cuff(from, to), 218, 1));
        }

        [Fact]
        public void PieceInsideOut_FollowsOnlyTheLimbInsideIt()
        {
            Assert.Equal(0, Most(Cuff(2.6, 3.4, m => m.ReverseOrientation()), 218, 1));
            Assert.Equal(0, Most(Cuff(2.1, 2.9, m => m.ReverseOrientation()), 218, 1));
        }

        [Fact]
        public void ShortOpenTube_FollowsOnlyTheLimbInsideIt()
        {
            // a sleeve without its two ends: the bone cuts no triangle of it
            var skin = Cuff(2.05, 2.95, m => {
                foreach (int t in m.TriangleIndices().ToArray())
                    if (Math.Abs(m.GetTriNormal(t).x) > 0.5) m.RemoveTriangle(t, false);
            });
            Assert.True(skin.Compute());
            Assert.Equal(0, Enumerable.Range(0, 218).Where(v => skin.Mesh.GetVtxEdgeCount(v) > 0).Max(v => Share(skin, v, 1)));
        }

        // two plates around the arm and a bar below that joins them at their corners: the middle of the piece is empty
        static DMesh3 Clamp(double a0, double a1, double b0, double b1)
        {
            var clamp = Join(Box(a0, -0.5, -0.5, a1, 0.5, 0.5, 4), Box(b0, -0.5, -0.5, b1, 0.5, 0.5, 4), Box(a1, -0.8, -0.5, b0, -0.5, 0.5, 4));
            foreach (int v in clamp.VertexIndices()) {      // the corners are at one place to the last bit
                Vector3d p = clamp.GetVertex(v);
                clamp.SetVertex(v, new Vector3d(Math.Round(p.x, 6), Math.Round(p.y, 6), Math.Round(p.z, 6)));
            }
            return clamp;
        }

        [Theory]
        [InlineData(2.05, 2.15, 2.85, 2.95)]
        [InlineData(2.05, 2.1, 2.2, 2.95)]
        [InlineData(2.05, 2.8, 2.9, 2.95)]
        public void ClampWithAGap_FollowsOnlyTheLimbThatRunsThroughItsTwoPlates(double a0, double a1, double b0, double b1)
        {
            var clamp = Clamp(a0, a1, b0, b1);
            var mesh = Join(clamp, Box(-0.5, -0.3, -0.3, 8.5, 0.3, 0.3, 12), Box(2, 0.4, -0.45, 3, 1.2, 0.45, 4));
            var skin = new MeshSkinWeights(mesh, new[] { Bone(0, 0, 0, 8, 0, 0), Bone(2.4, 0.8, 0, 2.6, 0.8, 0) }) { BoneGroups = new[] { 1, 2 }, SolidResolution = 60 };
            Assert.Equal(0, Most(skin, clamp.MaxVertexID, 1));
        }

        [Fact]
        public void PieceThatABoneOnlyReachesInto_StillFollowsTheOthers()
        {
            // the arm's joint lies a little inside the trunk: that does not make the trunk the arm's. It bends a little around the shoulder
            var trunk = Box(-1, -0.4, 0, 1, 0.4, 5, 10);
            var arm = Box(0.9, -0.3, 4, 5, 0.3, 4.6, 8);
            var hand = Box(1.02, -0.3, 1, 1.5, 0.3, 2, 4);      // of the other arm, beside the trunk
            var skin = new MeshSkinWeights(Join(trunk, arm, hand), new[] { Bone(0, 0, 0.3, 0, 0, 4.7), Bone(0.8, 0, 4.3, 4.9, 0, 4.3), Bone(1.26, 0, 1.2, 1.26, 0, 1.8) }) {
                BoneGroups = new[] { 0, 1, 2 }, SolidResolution = 50 };
            Assert.Equal(0, Most(skin, trunk.MaxVertexID, 2));
            Assert.All(Enumerable.Range(0, trunk.MaxVertexID).Where(v => trunk.GetVertex(v).x < 0.5 || trunk.GetVertex(v).z < 3.5), v => Assert.InRange(Share(skin, v, 1), 0, 0.5));
        }

        [Theory]
        [InlineData(1.04)]
        [InlineData(1.06)]
        public void VestAroundTheShoulder_FollowsTheUpperArmButNotTheHandInFrontOfIt(double shoulder)
        {
            var vest = Box(-1.1, -0.5, 2, 1.1, 0.5, 3.9, 10);
            var mesh = Join(vest, Box(-1, -0.4, 1, 1, 0.4, 4, 10), Box(1.25, -0.25, 2.9, 1.9, 0.25, 3.8, 5), Box(1.1, -1.05, 2.4, 1.6, -0.6, 3.2, 5), Box(0.2, -1, 2.3, 0.9, -0.52, 2.9, 5));
            var bones = new[] { Bone(0, 0, 1.1, 0, 0, 3.8), Bone(shoulder, 0, 3.6, 1.57, 0, 3.2), Bone(1.57, 0, 3.2, 1.3, -0.9, 2.6), Bone(1.3, -0.9, 2.6, 0.4, -0.75, 2.6) };
            var skin = new MeshSkinWeights(mesh, bones) { BoneGroups = new[] { 0, 1, 1, 1 }, SolidResolution = 64 };
            Assert.Equal(0, Most(skin, vest.MaxVertexID, 3));
            Assert.Equal(0, Most(skin, vest.MaxVertexID, 2));
            Assert.True(Most(skin, vest.MaxVertexID, 1) > 0.5);
        }

        // the trunk's bone ends below the neck and only reaches into it
        [Fact]
        public void CollarThatTheTrunkOnlyReachesInto_DoesNotFollowTheHandBesideIt()
        {
            var collar = Box(-0.5, -0.45, 3.7, 0.5, 0.45, 4.6, 6);
            var mesh = Join(collar, Box(-1, -0.4, 1, 1, 0.4, 4, 10), Box(-0.2, 0.47, 3.95, 0.2, 0.9, 4.35, 4));
            var skin = new MeshSkinWeights(mesh, new[] { Bone(0, 0, 1.1, 0, 0, 3.8), Bone(-0.1, 0.7, 4.15, 0.1, 0.7, 4.15) }) { BoneGroups = new[] { 0, 1 }, SolidResolution = 60 };
            Assert.Equal(0, Most(skin, collar.MaxVertexID, 1));
        }

        // the arm's bone ends a little inside the cuff; the trunk is far from it
        [Fact]
        public void CuffThatOnlyALimbReachesInto_DoesNotFollowTheHandBesideIt()
        {
            var cuff = Box(1.2, -0.35, 0.1, 1.95, 0.35, 0.9, 6);
            var mesh = Join(cuff, Box(-1, -0.4, 1, 1, 0.4, 4, 10), Box(1.25, -0.25, 0.6, 1.9, 0.25, 3.8, 8), Box(1.37, 0.37, 0, 1.77, 0.8, 0.8, 4));
            var skin = new MeshSkinWeights(mesh, new[] { Bone(0, 0, 1.1, 0, 0, 3.8), Bone(1.57, 0, 3.6, 1.57, 0, 1.6), Bone(1.57, 0, 1.6, 1.57, 0, 0.8), Bone(1.47, 0.6, 0.5, 1.67, 0.6, 0.5) }) { BoneGroups = new[] { 0, 1, 1, 2 }, SolidResolution = 60 };
            Assert.Equal(0, Most(skin, cuff.MaxVertexID, 3));
        }

        [Fact]
        public void PieceWithoutABone_FollowsTheLimbItLiesOn()
        {
            var button = Box(2, 0.32, -0.1, 2.3, 0.4, 0.1, 2);
            var mesh = Join(button, Box(-1, -0.4, -3, 1, 0.4, 0.4, 10), Box(0.9, -0.3, -0.3, 5, 0.3, 0.3, 8));
            var skin = new MeshSkinWeights(mesh, new[] { Bone(0, 0, -2.8, 0, 0, 0), Bone(1.1, 0, 0, 4.8, 0, 0) }) { BoneGroups = new[] { 0, 1 }, SolidResolution = 60 };
            Assert.True(Most(skin, button.MaxVertexID, 1) > 0.5);
        }

        // high trousers, a swimsuit, a jacket: longer above the hips than below, so that the leg's bones fill less than a quarter of them
        [Theory]
        [InlineData(1.05, 0.8, 2.4, false)]
        [InlineData(1.05, 0.8, 2.4, true)]
        [InlineData(1.05, 0.8, 3.9, false)]
        [InlineData(1.15, 0.5, 4.1, false)]
        [InlineData(1.15, 0.6, 4.1, true)]
        public void GarmentFromTheHipsUp_FollowsTheLegsThatStartInIt(double x, double bottom, double top, bool splitLegs)
        {
            var garment = Box(-x, -0.45, bottom, x, 0.45, top, 12);
            var mesh = Join(garment, Box(-1, -0.4, 1, 1, 0.4, 4, 10), Box(-0.8, -0.3, -4, -0.1, 0.3, 1.1, 10), Box(0.1, -0.3, -4, 0.8, 0.3, 1.1, 10));
            var bones = new List<Segment3d> { Bone(0, 0, 1.1, 0, 0, 3.8) };
            var groups = new List<int> { 0 };
            for (int leg = 1; leg <= 2; leg++) {
                double at = leg == 1 ? -0.45 : 0.45;
                foreach (var z in splitLegs ? new[] { new[] { 1, -1.4 }, new[] { -1.4, -3.8 } } : new[] { new[] { 1, -3.8 } }) {
                    bones.Add(Bone(at, 0, z[0], at, 0, z[1])); groups.Add(leg);
                }
            }
            var skin = new MeshSkinWeights(mesh, bones.ToArray()) { BoneGroups = groups, SolidResolution = 80 };
            Assert.True(skin.Compute());
            var rim = Enumerable.Range(0, garment.MaxVertexID).Where(v => Math.Abs(mesh.GetVertex(v).z - bottom) < 1e-9 && Math.Abs(mesh.GetVertex(v).x) > 0.3).ToList();
            Assert.NotEmpty(rim);
            double Legs(int v, int leg) => Enumerable.Range(0, bones.Count).Where(b => groups[b] == leg).Sum(b => Share(skin, v, b));
            Assert.InRange(rim.Average(v => Legs(v, mesh.GetVertex(v).x < 0 ? 1 : 2)), 0.7, 1);
            Assert.All(rim, v => Assert.True(Legs(v, 1) == 0 || Legs(v, 2) == 0));
        }

        [Theory]
        [InlineData(0.7)]
        [InlineData(0.5)]
        [InlineData(0.0)]
        public void ShortTrousers_FollowTheLegsThatStartInThem(double bottom)
        {
            var shorts = Box(-1.05, -0.45, bottom, 1.05, 0.45, 1.6, 10);
            var mesh = Join(shorts, Box(-1, -0.4, 1, 1, 0.4, 4, 10), Box(-0.8, -0.3, -4, -0.1, 0.3, 1.1, 10), Box(0.1, -0.3, -4, 0.8, 0.3, 1.1, 10));
            var bones = new[] { Bone(0, 0, 1.1, 0, 0, 3.8), Bone(-0.45, 0, 1, -0.45, 0, -3.8), Bone(0.45, 0, 1, 0.45, 0, -3.8) };
            var skin = new MeshSkinWeights(mesh, bones) { BoneGroups = new[] { 0, 1, 2 }, SolidResolution = 80 };
            Assert.True(skin.Compute());
            var rim = Enumerable.Range(0, shorts.MaxVertexID).Where(v => mesh.GetVertex(v).z == bottom && Math.Abs(mesh.GetVertex(v).x) > 0.3).ToList();
            Assert.NotEmpty(rim);
            Assert.All(rim, v => Assert.True(Share(skin, v, mesh.GetVertex(v).x < 0 ? 1 : 2) > 0.5));
        }

        [Theory]
        [InlineData(7.6, 8.2, false)]
        [InlineData(7.8, 8.1, false)]
        [InlineData(7.8, 8.2, true)]        // around the wrist, where the arm's bone ends and the hand's begins
        public void CuffAtTheEndOfABone_FollowsOnlyItsLimb(double from, double to, bool hand)
        {
            var skin = Cuff(from, to);
            if (hand)
                skin = new MeshSkinWeights(Join(skin.Mesh, Box(8.4, -0.3, -0.3, 10.5, 0.3, 0.3, 4)), new[] { skin.Bones[0], skin.Bones[1], Bone(8, 0, 0, 10, 0, 0) }) {
                    BoneGroups = new[] { 1, 2, 1 }, SolidResolution = 60 };
            Assert.Equal(0, Most(skin, 218, 1));
        }

        [Theory]
        [InlineData(0.45, false)]
        [InlineData(0.2, true)]     // a good part of the cuff's height
        public void CuffThatAnotherLimbReachesInto_FollowsItOnlyFromAQuarterOn(double start, bool follows)
        {
            var arm = Cuff(2.1, 2.9);
            var skin = new MeshSkinWeights(arm.Mesh, new[] { arm.Bones[0], Bone(2.5, 0.05, start, 2.5, 0.05, 3) }) { BoneGroups = new[] { 1, 2 }, SolidResolution = 60 };
            Assert.Equal(follows, Most(skin, 218, 1) > 0);
        }

        [Fact]
        public void BoneWithoutLength_InTheGapOfAPiece_DoesNotRunThroughIt()
        {
            var clamp = Clamp(2.05, 2.15, 2.85, 2.95);
            var mesh = Join(clamp, Box(-0.5, -0.3, -0.3, 8.5, 0.3, 0.3, 12));
            var skin = new MeshSkinWeights(mesh, new[] { Bone(0, 0, 0, 8, 0, 0), Bone(2.5, 0, 0, 2.5, 0, 0) }) { BoneGroups = new[] { 1, 2 }, SolidResolution = 60 };
            Assert.Equal(0, Most(skin, clamp.MaxVertexID, 1));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilarities_ShortPiece(string name)
        {
            Similarity s = Similarity.ByName(name);
            var skin = Cuff(2.13, 2.89, null, s);
            Assert.Equal(0, Most(skin, 218, 1));
            if (s.IsExact) {
                var plain = Cuff(2.13, 2.89);
                Assert.True(plain.Compute());
                Assert.Equal(plain.BoneIndex, skin.BoneIndex);
                Assert.Equal(plain.Weight, skin.Weight);
            }
        }

        // ---- the closed surface ----

        static DMesh3 BarMesh() => Box(-5, -0.5, -0.5, 5, 0.5, 0.5, 20);
        static readonly Segment3d[] BarBones = { Bone(-4.8, 0, 0, 0, 0, 0), Bone(0, 0, 0, 4.8, 0, 0) };

        [Theory]
        [InlineData(1)]
        [InlineData(1000)]
        [InlineData(1e5)]
        public void UnusedVertexOfClosedMesh_ChangesNothing(double height)
        {
            DMesh3 bar = BarMesh(), body = new DMesh3(bar);
            var plain = new MeshSkinWeights(bar, BarBones) { ClosedMesh = bar };
            Assert.True(plain.Compute());
            body.AppendVertex(new Vector3d(0, 0, height));
            var skin = new MeshSkinWeights(bar, BarBones) { ClosedMesh = body };
            Assert.True(skin.Compute());
            Assert.Equal(plain.BoneIndex, skin.BoneIndex);
            Assert.Equal(plain.Weight, skin.Weight);
            Assert.Equal(bar.VertexCount + 1, body.VertexCount);     // the caller's mesh stays
        }

        [Fact]
        public void UnusedVertexOfClosedMeshBesideABoneOutside_DoesNotWarmIt()
        {
            DMesh3 bar = BarMesh(), body = new DMesh3(bar);
            body.AppendVertex(new Vector3d(0, 0, 1));
            var skin = new MeshSkinWeights(bar, BarBones.Concat(new[] { Bone(-1, 0, 0.9, 1, 0, 0.9) }).ToArray()) { ClosedMesh = body, AllowedBones = (v, b) => b != 0 };
            Assert.Equal(0, Most(skin, bar.MaxVertexID, 2));
        }

        [Fact]
        public void PartWithoutABone_TakesTheWeightsOfThePlaceUnderIt()
        {
            // the button stands within a triangle whose corners have different weights
            DMesh3 bar = BarMesh();
            foreach (double x in new[] { 0.02, 0.13, 0.27, 0.48 }) {
                var place = new Vector3d(x, -0.04, 0.5);
                var mesh = Join(bar, Box(x - 0.002, -0.042, 0.52, x + 0.002, -0.038, 0.524, 1));
                var skin = new MeshSkinWeights(mesh, BarBones) { ClosedMesh = mesh };
                Assert.True(skin.Compute());
                int t = bar.TriangleIndices().OrderBy(i => MeshQueries.TriangleDistance(bar, i, place).GetSquared()).First();
                Vector3d bary = MeshQueries.TriangleDistance(bar, t, place).TriangleBaryCoords;
                Index3i tri = bar.GetTriangle(t);
                double expected = bary.x * Share(skin, tri.a, 1) + bary.y * Share(skin, tri.b, 1) + bary.z * Share(skin, tri.c, 1);
                for (int v = bar.MaxVertexID; v < mesh.MaxVertexID; v++)
                    Assert.InRange(Share(skin, v, 1), expected - 0.01, expected + 0.01);
            }
        }
    }
}
