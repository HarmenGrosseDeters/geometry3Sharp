using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> exceptions that were swallowed reach the caller </summary>
    public class SwallowedStepErrorTests
    {
        static DMesh3 Box()
        {
            return new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
        }

        [Fact]
        public void MeshAutoRepair_KeepsTheExceptionsOfItsSteps_UntilTheNextApply()
        {
            var repair = new MeshAutoRepair(Box()) { StageHook = () => throw new InvalidOperationException("step") };
            Assert.True(repair.Apply());
            Assert.NotEmpty(repair.Errors);
            Assert.All(repair.Errors, e => Assert.Equal("step", e.Message));
            repair.StageHook = null;
            Assert.True(repair.Apply());
            Assert.Empty(repair.Errors);
        }
    }
}
