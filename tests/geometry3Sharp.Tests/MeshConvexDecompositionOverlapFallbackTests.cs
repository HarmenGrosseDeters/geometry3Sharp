using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #4710: when the hulls cannot be kept apart, <see cref="MeshConvexDecomposition"/> runs again with overlap allowed
    /// and marks the result with <see cref="MeshConvexDecomposition.UsedOverlapFallback"/>.
    /// </summary>
    public class MeshConvexDecompositionOverlapFallbackTests
    {
        // Two disjoint balls whose hulls, simplified outward to 8 vertices, reach into each other: the strict run cannot succeed.
        static DMesh3 NearBalls()
        {
            var sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 4 };
            DMesh3 a = sphere.Generate().MakeDMesh();
            DMesh3 b = sphere.Generate().MakeDMesh();
            MeshTransforms.Translate(b, new Vector3d(1.44, 1.44, 0.0));
            MeshEditor.Append(a, b);
            return a;
        }

        static MeshConvexDecomposition Balls(DMesh3 m) => new MeshConvexDecomposition(m) {
            ConcavityThreshold = 0.9,
            MaxVerticesPerHull = 8,
            MergeHulls = false,
            CertifyConcavity = false
        };

        static void AssertSameHulls(IReadOnlyList<DMesh3> expected, IReadOnlyList<DMesh3> actual, Func<DMesh3, DMesh3> back, string label)
        {
            Assert.Equal(expected.Count, actual.Count);
            for (int i = 0; i < expected.Count; ++i) {
                DMesh3 h = back(actual[i]);
                Assert.True(expected[i].Vertices().SequenceEqual(h.Vertices()), label + ": vertices of hull " + i);
                Assert.True(expected[i].Triangles().SequenceEqual(h.Triangles()), label + ": triangles of hull " + i);
            }
        }

        [Fact]
        public void HullsThatCannotBeKeptApart_AreReturnedWithTheMark()
        {
            DMesh3 m = NearBalls();
            var strict = Balls(m);
            strict.AllowOverlapFallback = false;
            Assert.False(strict.Compute());
            Assert.Equal(ConvexDecompositionStatus.CutFailed, strict.Status);
            Assert.False(strict.UsedOverlapFallback);

            var d = Balls(m);
            Assert.True(d.Compute(), d.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, d.Status);
            Assert.True(d.UsedOverlapFallback);
            Assert.True(d.PreventHullOverlap);   // (the option stays as set)
            Assert.Equal(2, d.Hulls.Count);
            Assert.True(d.AllPartsClean);
            Assert.True(d.AllHullsConvexAndClean);
            foreach (DMesh3 hull in d.Hulls)
                MeshConvexDecompositionOracleTests.AssertHullValidAndConvex(hull, "hull");
            var a = new ConvexHull3(d.Hulls[0]) { BuildMesh = false };
            var b = new ConvexHull3(d.Hulls[1]) { BuildMesh = false };
            Assert.True(a.Compute() && b.Compute());
            Assert.True(MeshConvexDecomposition.HullsOverlapInterior(a, b, 1e-8 * d.ReferenceScale), "the mark is there for overlapping hulls");
            AssertSameHulls(strict.Hulls, d.Hulls, h => h, "the fallback's hulls here are the refused ones");
        }

        [Fact]
        public void ASuccessWithoutOverlap_IsUnchanged()
        {
            DMesh3 l = MeshConvexDecompositionTests.BuildLBracket();
            var strict = new MeshConvexDecomposition(l) { AllowOverlapFallback = false };
            var d = new MeshConvexDecomposition(l);
            Assert.True(strict.Compute(), strict.Error);
            Assert.True(d.Compute(), d.Error);
            Assert.False(d.UsedOverlapFallback);
            AssertSameHulls(strict.Hulls, d.Hulls, h => h, "L bracket");
        }

        // A chain the strict run cannot do within five hulls: the second run must drop the rule everywhere (split, resolve, merge),
        // so that its result is that of a run that never had it.
        [Fact]
        public void SecondRun_IsTheRunWithoutTheRule()
        {
            DMesh3 m = MeshConvexDecompositionLinkedPartsTests.HingeChain(3, 6);
            MeshConvexDecomposition Run() => new MeshConvexDecomposition(m) { MaxHulls = 5, MctsIterations = 0, SamplePointCount = 256 };
            var allowed = Run();
            allowed.PreventHullOverlap = false;
            Assert.True(allowed.Compute(), allowed.Error);
            var d = Run();
            Assert.True(d.Compute(), d.Error);
            Assert.True(d.UsedOverlapFallback);
            Assert.False(allowed.UsedOverlapFallback);
            AssertSameHulls(allowed.Hulls, d.Hulls, h => h, "hinge chain");
        }

        // With one hull allowed the second run fails too: the strict run's status, message and pieces stay.
        [Fact]
        public void WhereTheFallbackFailsToo_TheStrictResultStays()
        {
            DMesh3 m = NearBalls();
            var strict = Balls(m);
            strict.AllowOverlapFallback = false;
            strict.MaxHulls = 1;
            var d = Balls(m);
            d.MaxHulls = 1;
            var stages = new StageLog();
            d.Progress = stages;
            Assert.False(strict.Compute());
            Assert.False(d.Compute());
            Assert.Contains(stages.Seen, s => s.EndsWith("_overlap"));
            Assert.Contains("overlap", d.Error);
            Assert.Equal(strict.Error, d.Error);
            Assert.Equal(strict.Status, d.Status);
            Assert.False(d.UsedOverlapFallback);
            AssertSameHulls(strict.Hulls, d.Hulls, h => h, "strict pieces");
        }

        // A failure that has nothing to do with overlap is not tried again.
        [Fact]
        public void AnotherFailure_GetsNoSecondRun()
        {
            var stages = new StageLog();
            var d = new MeshConvexDecomposition(MeshConvexDecompositionTests.BuildLBracket()) { MaxHulls = 1, ConcavityThreshold = 0.01, Progress = stages };
            Assert.False(d.Compute());
            Assert.Equal(ConvexDecompositionStatus.BudgetExceeded, d.Status);
            Assert.NotEmpty(stages.Seen);
            Assert.DoesNotContain(stages.Seen, s => s.EndsWith("_overlap"));
        }

        [Fact]
        public void CancelInTheSecondRun_IsReportedAsCancelled()
        {
            var stages = new StageLog();
            var d = Balls(NearBalls());
            d.Progress = stages;
            d.CancelF = () => stages.Seen.Any(s => s.EndsWith("_overlap"));
            Assert.False(d.Compute());
            Assert.Equal(ConvexDecompositionStatus.Cancelled, d.Status);
            Assert.False(d.UsedOverlapFallback);
        }

        [Fact]
        public void Reuse_ResetsTheMark()
        {
            var d = Balls(NearBalls());
            Assert.True(d.Compute(), d.Error);
            var first = d.Hulls;
            Assert.True(d.Compute(), d.Error);
            Assert.True(d.UsedOverlapFallback);
            AssertSameHulls(first, d.Hulls, h => h, "second call");
            d.AllowOverlapFallback = false;
            Assert.False(d.Compute());
            Assert.False(d.UsedOverlapFallback);
            d.AllowOverlapFallback = true;
            d.MaxVerticesPerHull = 0;
            Assert.True(d.Compute(), d.Error);
            Assert.False(d.UsedOverlapFallback);
        }

        [Fact]
        public void Fallback_SerialEqualsParallel_AndUnderSimilarities()
        {
            DMesh3 m = NearBalls();
            var d0 = Balls(m);
            d0.MaxThreads = 1;
            Assert.True(d0.Compute(), d0.Error);
            var parallel = Balls(m);
            Assert.True(parallel.Compute(), parallel.Error);
            AssertSameHulls(d0.Hulls, parallel.Hulls, h => h, "parallel");
            foreach (Similarity sim in Similarity.All()) {
                var d = Balls(Invariance.Transformed(m, sim));
                Assert.True(d.Compute(), sim.Name + ": " + d.Error);
                Assert.Equal(d0.Hulls.Count, d.Hulls.Count);
                if (sim.IsExact) {
                    Assert.True(d.UsedOverlapFallback, sim.Name);
                    AssertSameHulls(d0.Hulls, d.Hulls, h => Invariance.MappedBack(h, sim), sim.Name);
                }
            }
        }

        sealed class StageLog : IProgress<OperationProgress>
        {
            public readonly List<string> Seen = new List<string>();
            public void Report(OperationProgress value) => Seen.Add(value.Stage);
        }
    }
}
