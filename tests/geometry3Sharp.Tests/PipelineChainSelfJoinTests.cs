using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // EMBER lever 2 (#2273), through the public API only: in a chain of SolidBooleanPipeline steps, each taking the previous clean result as its
    // first operand, the boolean does not join that operand with itself (the counter self_join_skipped of ExactMeshBoolean.Counts), and the
    // results are the same as ever (the counters of the cross pairs, the volume and the contract of every step)
    [Collection("SelfIntersectionCertificate")]      // (the certificates are switched off by other tests of that collection)
    public class PipelineChainSelfJoinTests
    {
        [Fact]
        public void ChainOfPipelineSteps_SkipsTheSelfJoinOfThePreviousResult()
        {
            DMesh3 cur = ScenarioParts.Box(Vector3d.Zero, new Vector3d(100, 60, 8));
            int step = 0;
            var skipped = new List<long>();
            foreach (var (name, op, tool) in ScenarioS2BooleanChainTests.Chain().Take(12)) {
                var p = new SolidBooleanPipeline(cur, tool, op);
                ExactMeshBoolean last = null;
                p.ConfigureBoolean = o => last = o;
                Assert.True(p.Compute(), $"{name}: {p.Status} {p.Error}");
                Assert.True(p.Report.Clean, name);
                ScenarioParts.AssertStep(name, p.Result);
                long n;
                skipped.Add(last != null && last.Counts.TryGetValue("self_join_skipped", out n) ? n : -1);
                cur = p.Result;
                step++;
            }
            // (the first step has the caller's plate; every later step has the clean result of the step before)
            Assert.True(skipped.Skip(1).All(n => n > 0), "self-joins skipped per step: " + string.Join(",", skipped));
        }
    }
}
