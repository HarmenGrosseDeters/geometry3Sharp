using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshScaleTolerance_A_Tests
    {
        [Fact]
        public void Relative_MeshAtOnePoint_GetsFactorWhereverThePointLies()
        {
            foreach (double x in new[] { 0.0, 5.0 }) {
                var m = new DMesh3();
                var p = new Vector3d(x, x, x);
                m.AppendTriangle(m.AppendVertex(p), m.AppendVertex(p), m.AppendVertex(p));
                Assert.Equal(1e-6, MeshScaleTolerance.Relative(m, 1e-6));
            }
        }
    }
}
