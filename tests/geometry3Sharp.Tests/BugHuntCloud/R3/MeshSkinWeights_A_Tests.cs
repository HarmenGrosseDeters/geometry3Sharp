using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshSkinWeights_A_Tests
    {
        static DMesh3 Box(Vector3d lo, Vector3d hi, int steps)
        {
            return new GridBox3Generator { Box = new Box3d((lo + hi) / 2, (hi - lo) / 2), EdgeVertices = steps + 1, NoSharedVertices = false }.Generate().MakeDMesh();
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var all = new DMesh3();
            var editor = new MeshEditor(all);
            foreach (var p in parts) editor.AppendMesh(p);
            return all;
        }

        static double Share(MeshSkinWeights skin, int v, int bone)
        {
            double sum = 0;
            for (int k = 4 * v; k < 4 * v + 4; k++) if (skin.BoneIndex[k] == bone) sum += skin.Weight[k];
            return sum;
        }

        static DMesh3 Bar()
        {
            return Box(new Vector3d(-5, -0.5, -0.5), new Vector3d(5, 0.5, 0.5), 20);
        }

        static Segment3d[] BarBones()
        {
            return new[] { new Segment3d(new Vector3d(-4.8, 0, 0), Vector3d.Zero), new Segment3d(Vector3d.Zero, new Vector3d(4.8, 0, 0)) };
        }

        static int VertexNear(DMesh3 mesh, Vector3d p)
        {
            return mesh.VertexIndices().OrderBy(v => mesh.GetVertex(v).DistanceSquared(p)).First();
        }

        [Fact]
        public void Deform_DualQuaternionTranslationDoesNotDependOnTheSignOfARotation()
        {
            var bar = Bar();
            var skin = new MeshSkinWeights(bar, BarBones()) { ClosedMesh = bar };
            Assert.True(skin.Compute());
            var shift = new Vector3d(10, 0, 0);
            var moved = skin.Deform(new[] { Quaterniond.Identity, -Quaterniond.Identity }, new[] { shift, shift });
            double worst = bar.VertexIndices().Max(v => moved.GetVertex(v).Distance(bar.GetVertex(v) + shift));
            Assert.True(worst < 1e-9, "largest error " + worst);
        }

        [Fact]
        public void Compute_UnusedVertexOfClosedMeshChangesNothing()
        {
            var bar = Bar();
            var plain = new MeshSkinWeights(bar, BarBones()) { ClosedMesh = bar };
            Assert.True(plain.Compute());
            var body = new DMesh3(bar);
            body.AppendVertex(new Vector3d(0, 0, 1000));
            var skin = new MeshSkinWeights(bar, BarBones()) { ClosedMesh = body };
            Assert.True(skin.Compute());
            double worst = bar.VertexIndices().Max(v => Math.Abs(Share(plain, v, 1) - Share(skin, v, 1)));
            Assert.True(worst < 1e-3, "largest change of a weight " + worst);
        }

        [Fact]
        public void Compute_BoneOutsideMovesNothingAlsoWithAnUnusedVertexBesideIt()
        {
            var bar = Bar();
            var body = new DMesh3(bar);
            body.AppendVertex(new Vector3d(0, 0, 1));
            var bones = BarBones().Concat(new[] { new Segment3d(new Vector3d(-1, 0, 0.9), new Vector3d(1, 0, 0.9)) }).ToArray();
            var skin = new MeshSkinWeights(bar, bones) { ClosedMesh = body, AllowedBones = (v, b) => b != 0 };
            Assert.True(skin.Compute());
            Assert.Equal(0.0, bar.VertexIndices().Max(v => Share(skin, v, 2)));
        }

        [Fact]
        public void BoneGroups_PieceRuleHoldsForAnInsideOutMesh()
        {
            var leg = Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 6), 12);
            var hand = Box(new Vector3d(-0.6, 0.2, 2), new Vector3d(-0.01, 0.8, 4), 6);
            var mesh = Join(leg, hand);
            mesh.ReverseOrientation();
            var skin = new MeshSkinWeights(mesh, new[] {
                new Segment3d(new Vector3d(0.5, 0.5, 0.3), new Vector3d(0.5, 0.5, 5.7)),
                new Segment3d(new Vector3d(-0.3, 0.5, 2.2), new Vector3d(-0.3, 0.5, 3.8)) }) { BoneGroups = new[] { 1, 2 }, SolidResolution = 40 };
            Assert.True(skin.Compute());
            Assert.Equal(0.0, Enumerable.Range(0, leg.MaxVertexID).Max(v => Share(skin, v, 1)));
        }

        [Fact]
        public void BoneGroups_ShortPieceFollowsOnlyTheLimbThatRunsThroughIt()
        {
            var arm = Box(new Vector3d(-5, -0.3, -0.3), new Vector3d(5, 0.3, 0.3), 12);
            var cuff = Box(new Vector3d(0.4, -0.5, -0.5), new Vector3d(0.8, 0.5, 0.5), 4);
            var leg = Box(new Vector3d(-5, 0.52, -0.5), new Vector3d(5, 1.5, 0.5), 12);
            var skin = new MeshSkinWeights(Join(arm, cuff, leg), new[] {
                new Segment3d(new Vector3d(-4.8, 0, 0), new Vector3d(4.8, 0, 0)),
                new Segment3d(new Vector3d(-4.8, 1, 0), new Vector3d(4.8, 1, 0)) }) { BoneGroups = new[] { 1, 2 }, SolidResolution = 50 };
            Assert.True(skin.Compute());
            Assert.Equal(0.0, Enumerable.Range(arm.MaxVertexID, cuff.MaxVertexID).Max(v => Share(skin, v, 1)));
        }

        [Fact]
        public void PartWithoutBone_TakesTheWeightsOfThePlaceItTouches()
        {
            var bar = Bar();
            var place = new Vector3d(0.48, -0.04, 0.5);
            int under = VertexNear(bar, place), before = VertexNear(bar, new Vector3d(0, -0.05, 0.5));
            var mesh = Join(bar, Box(place + new Vector3d(-0.002, -0.002, 0.02), place + new Vector3d(0.002, 0.002, 0.024), 1));
            var skin = new MeshSkinWeights(mesh, BarBones()) { ClosedMesh = mesh };
            Assert.True(skin.Compute());
            double expected = 0.96 * Share(skin, under, 1) + 0.04 * Share(skin, before, 1), button = Share(skin, bar.MaxVertexID, 1);
            Assert.True(Math.Abs(expected - button) < 0.05, "bar " + expected + ", button " + button);
        }

        [Fact]
        public void PartWithoutBone_HangsWhereItsFaceComesNearest()
        {
            var bar = Bar();
            int peak = VertexNear(bar, new Vector3d(-2, 0, 0.5));
            bar.SetVertex(peak, new Vector3d(-2, 0, 1.5));
            var mesh = Join(bar, Box(new Vector3d(-4.5, -0.3, 1.55), new Vector3d(4, 0.3, 1.65), 1));
            var skin = new MeshSkinWeights(mesh, BarBones()) { ClosedMesh = mesh };
            Assert.True(skin.Compute());
            Assert.True(Share(skin, peak, 0) > 0.95);
            double plate = Share(skin, bar.MaxVertexID, 0);
            Assert.True(plate > 0.95, "share of the bone under the peak " + plate);
        }
    }
}
