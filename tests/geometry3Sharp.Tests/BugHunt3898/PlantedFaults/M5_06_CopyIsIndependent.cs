using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_06_CopyIsIndependent
    {
        // TransformSequence(TransformSequence copy) makes a copy ("save the sequence", class comment). What is appended to
        // the copy is not part of the original.
        [Fact]
        public void AppendToCopy_LeavesTheOriginalUnchanged()
        {
            var original = new TransformSequence();
            original.AppendTranslation(1, 0, 0);
            var copy = new TransformSequence(original);
            copy.AppendScale(new Vector3d(10, 10, 10));
            Assert.Equal(new Vector3d(10, 0, 0), copy.TransformP(Vector3d.Zero));
            Assert.Equal(new Vector3d(1, 0, 0), original.TransformP(Vector3d.Zero));
        }
    }
}
