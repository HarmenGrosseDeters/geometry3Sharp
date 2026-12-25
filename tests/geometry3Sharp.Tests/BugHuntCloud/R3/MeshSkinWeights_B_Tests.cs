using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshSkinWeights_B_Tests
    {
        static DMesh3 Box(Vector3d lo, Vector3d hi, int n)
        {
            return new GridBox3Generator { Box = new Box3d((lo + hi) / 2, (hi - lo) / 2), EdgeVertices = n + 1, NoSharedVertices = false }.Generate().MakeDMesh();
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

        static Segment3d Seg(double a, double b, double c, double d, double e, double f)
        {
            return new Segment3d(new Vector3d(a, b, c), new Vector3d(d, e, f));
        }

        static MeshSkinWeights Bar()
        {
            var mesh = Box(new Vector3d(-5, -0.5, -0.5), new Vector3d(5, 0.5, 0.5), 20);
            return new MeshSkinWeights(mesh, new[] { Seg(-4.8, 0, 0, 0, 0, 0), Seg(0, 0, 0, 4.8, 0, 0) }) { ClosedMesh = mesh };
        }

        [Theory]
        [InlineData(1000.0)]
        [InlineData(100000.0)]
        public void Compute_UnusedVertexOfClosedMesh_ChangesNothing(double height)
        {
            var plain = Bar();
            Assert.True(plain.Compute());
            var skin = Bar();
            skin.ClosedMesh = new DMesh3(skin.Mesh);
            skin.ClosedMesh.AppendVertex(new Vector3d(0, 0, height));
            skin.Compute();
            Assert.Equal(MeshSkinWeights.Status.Success, skin.ResultStatus);
            double worst = skin.Mesh.VertexIndices().Max(v => Math.Abs(Share(plain, v, 1) - Share(skin, v, 1)));
            Assert.True(worst < 1e-3, "largest change of a weight: " + worst);
        }

        [Fact]
        public void Compute_ButtonFollowsTheNearestPlaceOfACoarseTriangle()
        {
            var bar = new DMesh3();
            double[] xs = { -5, -0.5, -0.25, 0, 0.25, 0.5, 5 };
            foreach (double x in xs) {
                bar.AppendVertex(new Vector3d(x, -0.5, -0.5)); bar.AppendVertex(new Vector3d(x, 0.5, -0.5));
                bar.AppendVertex(new Vector3d(x, 0.5, 0.5)); bar.AppendVertex(new Vector3d(x, -0.5, 0.5));
            }
            for (int i = 0; i + 1 < xs.Length; i++)
                for (int k = 0; k < 4; k++) {
                    int a = 4 * i + k, b = 4 * i + (k + 1) % 4, c = b + 4, d = a + 4;
                    bar.AppendTriangle(a, b, c); bar.AppendTriangle(a, c, d);
                }
            bar.AppendTriangle(0, 2, 1); bar.AppendTriangle(0, 3, 2);
            int e = 4 * (xs.Length - 1);
            bar.AppendTriangle(e, e + 1, e + 2); bar.AppendTriangle(e, e + 2, e + 3);
            Assert.True(bar.IsClosed());
            var mesh = Join(bar, Box(new Vector3d(4.8, -0.1, 0.6), new Vector3d(4.9, 0.1, 0.7), 1));
            var skin = new MeshSkinWeights(mesh, new[] { Seg(-4.8, 0, 0, 0, 0, 0), Seg(0, 0, 0, 4.8, 0, 0) }) { ClosedMesh = mesh };
            Assert.True(skin.Compute());
            double end = Enumerable.Range(e, 4).Min(v => Share(skin, v, 1));
            double least = end * (4.8 - 0.5) / 4.5;
            foreach (int v in mesh.VertexIndices())
                if (v >= bar.MaxVertexID) Assert.True(Share(skin, v, 1) >= least - 1e-9, "button " + Share(skin, v, 1) + ", the place under it at least " + least);
        }

        [Fact]
        public void Compute_PlateFollowsThePartUnderItsMiddle()
        {
            var under = Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.5, 0.5, 0.5), 4);
            var beside = Box(new Vector3d(5.3, 4.5, 0), new Vector3d(6.3, 5.5, 1), 4);
            var plate = Box(new Vector3d(-5, -5, 0.6), new Vector3d(5, 5, 0.7), 1);
            var mesh = Join(plate, under, beside);
            var skin = new MeshSkinWeights(mesh, new[] { Seg(-0.2, 0, 0, 0.2, 0, 0), Seg(5.6, 5, 0.5, 6, 5, 0.5) }) { ClosedMesh = mesh };
            Assert.True(skin.Compute());
            for (int v = 0; v < 8; v++) Assert.Equal(1.0, Share(skin, v, 0), 9);
        }

        [Fact]
        public void Compute_HandDoesNotPullTheRobeWithOnlyTheTrunkInside()
        {
            var robe = Box(new Vector3d(-1, -0.4, 0), new Vector3d(1, 0.4, 5), 10);
            var hand = Box(new Vector3d(1.02, -0.3, 2), new Vector3d(1.5, 0.3, 3), 4);
            var mesh = Join(robe, hand);
            var bones = new[] { Seg(0, 0, 0.3, 0, 0, 4.7), Seg(1.26, 0, 2.2, 1.26, 0, 2.8) };
            var skin = new MeshSkinWeights(mesh, bones) { BoneGroups = new[] { 0, 1 }, SolidResolution = 50 };
            Assert.True(skin.Compute());
            double most = Enumerable.Range(0, robe.MaxVertexID).Max(v => Share(skin, v, 1));
            Assert.True(most == 0, "share of the hand in a vertex of the robe: " + most);
        }

        static MeshSkinWeights Cuff(double from, double to, bool turned)
        {
            var arm = Box(new Vector3d(-0.5, -0.3, -0.3), new Vector3d(8.5, 0.3, 0.3), 12);
            var cuff = Box(new Vector3d(from, -0.5, -0.5), new Vector3d(to, 0.5, 0.5), 6);
            var hand = Box(new Vector3d(from + 0.05, 0.4, -0.45), new Vector3d(to - 0.05, 1.2, 0.45), 4);
            Assert.Equal(218, cuff.MaxVertexID);
            var mesh = Join(cuff, arm, hand);
            if (turned) mesh.ReverseOrientation();
            double x = (from + to) / 2;
            return new MeshSkinWeights(mesh, new[] { Seg(0, 0, 0, 8, 0, 0), Seg(x - 0.1, 0.8, 0, x + 0.1, 0.8, 0) }) { BoneGroups = new[] { 1, 2 }, SolidResolution = 60 };
        }

        static double MostOfTheOtherLimb(MeshSkinWeights skin)
        {
            Assert.True(skin.Compute());
            return Enumerable.Range(0, 218).Max(v => Share(skin, v, 1));
        }

        [Fact]
        public void Compute_InsideOutMesh_PieceFollowsOnlyTheLimbInsideIt()
        {
            double most = MostOfTheOtherLimb(Cuff(2.6, 3.4, true));
            Assert.True(most == 0, "share of the other limb in a vertex of the cuff: " + most);
        }

        [Fact]
        public void Compute_ShortPieceOnALongBone_FollowsOnlyTheLimbInsideIt()
        {
            double most = MostOfTheOtherLimb(Cuff(2.1, 2.9, false));
            Assert.True(most == 0, "share of the other limb in a vertex of the cuff: " + most);
        }
    }
}
