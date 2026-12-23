using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    // the check behind it, by its internal members (in a file of their own, so that the tests of the behaviour also build against a library without them)
    public partial class SolidBooleanPipelineAutoRepairLossTests
    {
        // a wider weld is tried only where it can join something
        [Fact]
        public void AWiderWeld_NeedsBoundaryVerticesThatAreNear()
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 open = Ball();
                open.RemoveTriangle(3);
                Assert.False(SolidBooleanPipeline.HasNearBoundary(Invariance.Transformed(Ball(), s), 1e-8, 4e-7));
                Assert.False(SolidBooleanPipeline.HasNearBoundary(Invariance.Transformed(open, s), 1e-8, 4e-7));
                DMesh3 cracked = Invariance.Transformed(Cracked(Ball(), 1e-6, 1), s);        // (3e-8 of the diagonal)
                Assert.True(SolidBooleanPipeline.HasNearBoundary(cracked, 1e-8, 4e-7));
                Assert.False(SolidBooleanPipeline.HasNearBoundary(cracked, 1e-6, 4e-6));
                Assert.True(s.Name != "identity" || SolidBooleanPipeline.HasNearBoundary(cracked, 1e-10, 1e-9) == false);      // (in the others rounding moves some as little as that)
            }
        }

        // the share is one of the whole solid: a few clear points say little where the rest of a large solid is not clear
        [Fact]
        public void TheClearShare_IsOneOfTheWholeSolid()
        {
            Assert.True(new SolidBooleanPipeline.ResultCheck { Solid = 60, ClearWrong = 8 }.ClearlyExceeds(0.01));
            Assert.False(new SolidBooleanPipeline.ResultCheck { Solid = 201, ClearWrong = 4 }.ClearlyExceeds(0.01));
            Assert.True(new SolidBooleanPipeline.ResultCheck { ClearSolid = 60, ClearWrong = 8 }.ClearlyExceeds(0.01));
            Assert.False(new SolidBooleanPipeline.ResultCheck { Solid = 60, ClearSolid = 1000, ClearWrong = 8 }.ClearlyExceeds(0.01));
            Assert.True(new SolidBooleanPipeline.ResultCheck { ClearWrong = 4 }.ClearlyExceeds(0.01));
        }

        // a bowl is unclear near its opening: the samples go on until the clear ones decide. And where they show an error, no lost part is looked for
        [Fact]
        public void TheCheck_GoesOnUntilTheClearPointsDecide()
        {
            DMesh3 bowl = Ball(), nothing = Far();
            foreach (int t in bowl.TriangleIndices().ToList())
                if (bowl.GetTriCentroid(t).z > 4)
                    bowl.RemoveTriangle(t);
            Func<DMesh3, bool, SolidBooleanPipeline.ResultCheck> run = (copy, clear) => SolidBooleanPipeline.ResultCheck.Run(new List<DMesh3> { bowl }, Ops.Union, copy, 0.01, default, false, clear, clear);
            SolidBooleanPipeline.ResultCheck early = run(Ball(), false), late = run(Ball(), true);
            Assert.True(late.ClearSolid > early.ClearSolid, late.ClearSolid + " " + early.ClearSolid);
            Assert.True(run(nothing, false).LostParts > 0);
            Assert.True(run(nothing, true).ClearlyExceeds(0.01));
            Assert.Equal(0, run(nothing, true).LostParts);
        }

        // what the check says: a part that is gone, one that was added, one that ran the other way in the file, and nothing where the file is not clear
        [Fact]
        public void TheCheck_CountsWhatIsClearlyWrong()
        {
            DMesh3 two = Ball(), inside = Ball(), far = Far();
            MeshEditor.Append(two, far);
            Func<DMesh3, DMesh3, SolidBooleanPipeline.ResultCheck> run = (file, copy) => SolidBooleanPipeline.ResultCheck.Run(new List<DMesh3> { file }, Ops.Union, copy, 0.01, default);
            Assert.False(run(two, two).ClearlyExceeds(0.01));
            Assert.Equal(0, run(two, two).ClearWrong);
            SolidBooleanPipeline.ResultCheck gone = run(two, far), added = run(far, two);
            Assert.True(gone.ClearlyExceeds(0.01) && added.ClearlyExceeds(0.01));
            Assert.Equal(0, gone.ClearInsideOut);
            Assert.Equal(1, gone.LostParts);
            inside.ReverseOrientation();
            MeshEditor.Append(inside, far);
            SolidBooleanPipeline.ResultCheck turned = run(inside, far);
            Assert.True(turned.ClearlyExceeds(0.01));
            Assert.Equal(turned.ClearWrong, turned.ClearInsideOut);
            // half a ball without its lid, closed by one that bulges: a guess, but not clearly wrong
            DMesh3 cup = Ball();
            foreach (int t in cup.TriangleIndices().Where(t => cup.GetTriCentroid(t).z > 0).ToArray())
                cup.RemoveTriangle(t);
            DMesh3 lid = Ball();
            foreach (int v in lid.VertexIndices()) {
                Vector3d x = lid.GetVertex(v);
                lid.SetVertex(v, new Vector3d(x.x, x.y, x.z > 0 ? 0.2 * x.z : x.z));
            }
            SolidBooleanPipeline.ResultCheck closed = run(new DMesh3(cup, true), lid);
            Assert.True(closed.Exceeds(0.01));
            Assert.False(closed.ClearlyExceeds(0.01));
        }
    }
}
