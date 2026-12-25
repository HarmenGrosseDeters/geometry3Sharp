using System;
using System.Collections.Generic;
using g3;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Deterministic reproduction and pre-registered verification tests for Issue #3893.
    /// Demonstrates that MeshSkinWeightsTests.RepeatedAndSerialRuns_AreBitIdentical leaks
    /// [ThreadStatic] gParallel.SerialOrderOnThisThread = 7, causing
    /// ExactPoint3FixedWidthTests.ExactPoints_ComputedConcurrently_AreComplete (which sets
    /// SerialOnThisThread = true without resetting SerialOrderOnThisThread = 0) to fail
    /// every time with two distinct valid EdgePlane points of the 520-point arrangement.
    /// </summary>
    public class Issue3893LeakReproTests
    {
        readonly ITestOutputHelper output;
        public Issue3893LeakReproTests(ITestOutputHelper output) { this.output = output; }

        static DMesh3 Box(Vector3d lo, Vector3d hi)
        {
            return new TrivialBox3Generator() { Box = new Box3d(new AxisAlignedBox3d(lo, hi)) }.Generate().MakeDMesh();
        }

        static DMesh3 Sphere(Vector3d center, double radius, int edgeVertices)
        {
            DMesh3 s = new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            MeshTransforms.Translate(s, center);
            return s;
        }

        /// <summary>
        /// Red reproduction test for Issue #3893: fails 100% of the time on unmodified master
        /// because MeshSkinWeightsTests.RepeatedAndSerialRuns_AreBitIdentical leaks
        /// gParallel.SerialOrderOnThisThread = 7 on the calling thread and
        /// ExactPoints_ComputedConcurrently_AreComplete does not reset it to 0.
        /// Passes 100% of the time once either (ideally both) tests reset SerialOrderOnThisThread = 0.
        /// </summary>
        [Fact]
        public void ExactPoints_AfterMeshSkinWeightsOnSameThread_FailsEveryTime()
        {
            try {
                new MeshSkinWeightsTests().RepeatedAndSerialRuns_AreBitIdentical();
                new ExactPoint3FixedWidthTests().ExactPoints_ComputedConcurrently_AreComplete();
            } finally {
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.SerialOnThisThread = false;
            }
        }

        /// <summary>
        /// Pre-registered canary: explicitly resetting gParallel.SerialOrderOnThisThread = 0
        /// between the two tests makes ExactPoints_ComputedConcurrently_AreComplete pass 5/5 times.
        /// </summary>
        [Fact]
        public void Canary_ResettingSerialOrderToZero_PassesFiveOfFive()
        {
            var skinTests = new MeshSkinWeightsTests();
            var fixedTests = new ExactPoint3FixedWidthTests();
            try {
                for (int i = 0; i < 5; ++i) {
                    skinTests.RepeatedAndSerialRuns_AreBitIdentical();
                    Assert.Equal(7, gParallel.SerialOrderOnThisThread);
                    gParallel.SerialOrderOnThisThread = 0;
                    fixedTests.ExactPoints_ComputedConcurrently_AreComplete();
                }
            } finally {
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.SerialOnThisThread = false;
            }
        }

        /// <summary>
        /// Pre-registered known-gain and 5/5 reproduction diagnostic:
        /// (1) confirms clean-reference points 436 and 457 match the Issue #3893 log verbatim;
        /// (2) confirms 5/5 consecutive runs of RepeatedAndSerialRuns_AreBitIdentical ->
        ///     ExactPoints_ComputedConcurrently_AreComplete on the same thread fail with two
        ///     distinct valid EdgePlane points of the 520-point clean reference.
        /// </summary>
        [Fact]
        public void Diagnostic_LeakExplainsIssue3893_CleanRef436And457_AndFiveOfFiveReproFailures()
        {
            // 1. Build clean (SerialOrderOnThisThread == 0) reference arrangement from ExactPoints_ComputedConcurrently_AreComplete
            DMesh3 box = Box(new Vector3d(-1.2, -1.1, -0.9), new Vector3d(0.3, 0.6, 1.1));
            DMesh3 sphere = Sphere(new Vector3d(-0.6, -0.5, 0.2), 0.7, 8);
            ExactMeshArrangement cleanRef;
            gParallel.SerialOrderOnThisThread = 0;
            gParallel.SerialOnThisThread = true;
            try {
                cleanRef = new ExactMeshArrangement(new List<DMesh3>() { box, sphere }) { FixedWidthPoints = false };
                cleanRef.Compute();
            } finally {
                gParallel.SerialOnThisThread = false;
            }

            Assert.Equal(520, cleanRef.PointCount);
            Assert.Equal(ExactMeshArrangement.PointKind.EdgePlane, cleanRef.KindOf(436));
            Assert.Equal(ExactMeshArrangement.PointKind.EdgePlane, cleanRef.KindOf(457));
            Assert.Equal("-6289020696990562.00000000 -28951490802377312.00000000 -10616009814310174.00000000", cleanRef.Exact(436).ToString());
            Assert.Equal("-25348611100480908.00000000 -28951490802377312.00000000 23651471985487464.00000000", cleanRef.Exact(457).ToString());

            var byStr = new Dictionary<string, int>(cleanRef.PointCount);
            int inputCount = 0, edgePlaneCount = 0;
            for (int id = 0; id < cleanRef.PointCount; ++id) {
                if (cleanRef.KindOf(id) == ExactMeshArrangement.PointKind.Input) inputCount++;
                else if (cleanRef.KindOf(id) == ExactMeshArrangement.PointKind.EdgePlane) edgePlaneCount++;
                byStr[cleanRef.Exact(id).ToString()] = id;
            }
            Assert.Equal(304, inputCount);
            Assert.Equal(216, edgePlaneCount);
            output.WriteLine($"Clean reference verified: PointCount={cleanRef.PointCount} (Input={inputCount}, EdgePlane={edgePlaneCount}), #436 and #457 match Issue #3893 log verbatim.");

            // 2. Replay RepeatedAndSerialRuns_AreBitIdentical -> ExactPoints_ComputedConcurrently_AreComplete 5 times on this thread
            var skinTests = new MeshSkinWeightsTests();
            var fixedTests = new ExactPoint3FixedWidthTests();
            try {
                for (int rep = 0; rep < 5; ++rep) {
                    skinTests.RepeatedAndSerialRuns_AreBitIdentical();
                    Assert.Equal(7, gParallel.SerialOrderOnThisThread);

                    var ex = Assert.Throws<Xunit.Sdk.EqualException>(() => fixedTests.ExactPoints_ComputedConcurrently_AreComplete());
                    string expStr = null, actStr = null;
                    foreach (string rawLine in ex.Message.Split(new[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries)) {
                        string line = rawLine.Trim();
                        if (line.StartsWith("Expected:", StringComparison.Ordinal))
                            expStr = line.Substring("Expected:".Length).Trim();
                        else if (line.StartsWith("Actual:", StringComparison.Ordinal))
                            actStr = line.Substring("Actual:".Length).Trim();
                    }
                    Assert.NotNull(expStr);
                    Assert.NotNull(actStr);
                    Assert.True(byStr.TryGetValue(expStr, out int expId), $"Expected value not in clean reference: {expStr}");
                    Assert.True(byStr.TryGetValue(actStr, out int actId), $"Actual value not in clean reference: {actStr}");
                    Assert.NotEqual(expId, actId);
                    Assert.Equal(ExactMeshArrangement.PointKind.EdgePlane, cleanRef.KindOf(expId));
                    Assert.Equal(ExactMeshArrangement.PointKind.EdgePlane, cleanRef.KindOf(actId));
                    output.WriteLine($"Rep {rep}: leaked SerialOrder=7 -> Expected clean-ref #{expId} ({expStr}) vs Actual clean-ref #{actId} ({actStr})");
                }
            } finally {
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.SerialOnThisThread = false;
            }
        }
    }
}
