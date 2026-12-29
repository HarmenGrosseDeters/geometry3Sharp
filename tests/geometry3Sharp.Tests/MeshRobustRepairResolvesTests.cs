using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Reflection;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The work an Apply() does not do twice (#3554): the second reading where it is the same mesh as the first one, an exact resolve of the same mesh with the same settings, and the
    /// refusal of one for the input as given. Everything an Apply() gives has to be the same as without the shortcuts, bit for bit (DisableApplyCacheOnThisThread switches them off)
    /// </summary>
    public class MeshRobustRepairResolvesTests
    {
        internal static DMesh3 Box(Vector3d center, double half, int n = 2)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(center, half * Vector3d.One), EdgeVertices = n + 1, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }
        internal static DMesh3 Joined(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }
        internal static DMesh3 Reversed(DMesh3 m)
        {
            var r = new DMesh3(m);
            r.ReverseOrientation();
            return r;
        }
        // loose triangles; every n-th is stored a second time at the end of the file, moved by near
        internal static DMesh3 Soup(DMesh3 m, int every, double near)
        {
            var soup = new DMesh3();
            Action<int, Vector3d> add = (tid, d) => {
                Index3i t = m.GetTriangle(tid);
                soup.AppendTriangle(soup.AppendVertex(m.GetVertex(t.a) + d), soup.AppendVertex(m.GetVertex(t.b) + d), soup.AppendVertex(m.GetVertex(t.c) + d));
            };
            foreach (int tid in m.TriangleIndices()) add(tid, Vector3d.Zero);
            int k = 0;
            foreach (int tid in m.TriangleIndices())
                if (every > 0 && k++ % every == 0) add(tid, new Vector3d(near, near, -near));
            return soup;
        }

        static MeshRobustRepair Applied(DMesh3 input, bool shortcuts, bool[] ok = null, bool rejectTopologyChange = false)
        {
            bool before = MeshRobustRepair.DisableApplyCacheOnThisThread;
            MeshRobustRepair.DisableApplyCacheOnThisThread = shortcuts == false;
            try {
                var r = new MeshRobustRepair(new DMesh3(input)) { WrapInput = MeshRobustRepair.InputWraps.None, SolidifyResolution = 32, RejectTopologyChange = rejectTopologyChange };
                bool applied = r.Apply();
                if (ok != null) ok[0] = applied;
                return r;
            } finally {
                MeshRobustRepair.DisableApplyCacheOnThisThread = before;
            }
        }

        // every public number, flag, text and list of the instance, and its meshes
        internal static string Report(MeshRobustRepair r)
        {
            var s = new List<string>();
            Action<string, object> add = (name, v) => {
                if (v is DMesh3 m)
                    s.Add(name + "=" + m.TriangleCount + ":" + string.Join(",", m.Vertices().Select(p => BitConverter.DoubleToInt64Bits(p.x) ^ 3 * BitConverter.DoubleToInt64Bits(p.y) ^ 5 * BitConverter.DoubleToInt64Bits(p.z)))
                        + ":" + string.Join(",", m.Triangles().Select(t => t.ToString())));
                else if (v is List<int> a)
                    s.Add(name + "=" + string.Join(",", a));
                else if (v is List<Index2i> b)
                    s.Add(name + "=" + string.Join(",", b));
                else if (v == null || v is string || v is double || v is int || v is long || v is bool || v is Enum)
                    s.Add(name + "=" + Convert.ToString(v, CultureInfo.InvariantCulture));
            };
            foreach (PropertyInfo p in typeof(MeshRobustRepair).GetProperties(BindingFlags.Instance | BindingFlags.Public))
                if (p.GetIndexParameters().Length == 0) add(p.Name, p.GetValue(r));
            foreach (FieldInfo f in typeof(MeshRobustRepair).GetFields(BindingFlags.Instance | BindingFlags.Public))
                add(f.Name, f.GetValue(r));
            add("Solidify", r.Solidify?.Result);
            add("AlphaWrap", r.AlphaWrap?.Result);
            add("Rounding", r.ExactResolveRounding?.Mesh);
            add("Work", r.RetryCountedWork);
            return string.Join("\n", s);
        }
        static MeshRobustRepair AssertTheSame(DMesh3 input, string name, bool rejectTopologyChange = false)
        {
            bool[] with = new bool[1], without = new bool[1];
            MeshRobustRepair r = Applied(input, true, with, rejectTopologyChange), old = Applied(input, false, without, rejectTopologyChange);
            Assert.Equal(name + without[0], name + with[0]);
            Assert.Equal(name + "\n" + Report(old), name + "\n" + Report(r));
            Assert.Equal("False 0 0", old.SecondReadingSkipped + " " + old.ResolvesKept + " " + old.AsGivenRepeats);
            return r;
        }

        // a sheet that no repair can close
        internal static DMesh3 Sheet(double x)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(x, -2, 0)), b = m.AppendVertex(new Vector3d(x + 4, -2, 1)), c = m.AppendVertex(new Vector3d(x + 4, 2, 0)), d = m.AppendVertex(new Vector3d(x, 2, 1));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            return m;
        }

        // a box, and one inside out that crosses it: the plain reading's result lacks something
        internal static DMesh3 Crossing() => Joined(Box(Vector3d.Zero, 2), Reversed(Box(new Vector3d(1, 1, 1), 2)));

        /// <summary> copies a rounding apart meet the welded surface at edges that are full: both readings leave them out. The second repair would be the first one again </summary>
        [Fact]
        public void TheSameReading_IsNotRepairedAgain_InEveryFrame()
        {
            DMesh3 input = Soup(Crossing(), 5, 1e-11), first = null;
            foreach (Similarity sim in Similarity.All()) {
                MeshRobustRepair r = AssertTheSame(Invariance.Transformed(input, sim), sim.Name);
                if (sim.IsExact == false)
                    continue;       // (the weld of a rotated scene can decide otherwise)
                Assert.True(r.SecondReadingSkipped, sim.Name);
                Assert.False(r.UsedFullReading);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
                DMesh3 m = Invariance.MappedBack(r.Mesh, sim);
                first = first ?? m;
                Assert.Equal("", Invariance.Difference(first, m));
            }
        }

        /// <summary> the copies bit for bit the same: the second reading drops them, so it is another mesh, and is repaired </summary>
        [Fact]
        public void AnotherReading_IsRepaired()
        {
            Assert.False(AssertTheSame(Soup(Crossing(), 5, 0), "").SecondReadingSkipped);
            MeshRobustRepair r = AssertTheSame(Soup(Joined(Box(Vector3d.Zero, 2), Sheet(4)), 5, 0), "");
            Assert.True(r.UsedFullReading);
            Assert.False(r.SecondReadingSkipped);
        }

        /// <summary> both readings are the same mesh, but the check for bodies that are inside out is made in the second one only: it still refuses </summary>
        [Fact]
        public void TheSameReading_WithALostBody_IsStillRefused()
        {
            MeshRobustRepair r = AssertTheSame(Soup(MeshRobustRepairWeldedReadingTests.TwoBoxesWithATube(), 5, 1e-11), "");
            Assert.Contains(MeshRobustRepair.InsideOutPartLost, r.ResultReason);
            Assert.False(r.SecondReadingSkipped);
        }

        /// <summary> the second repair of a file that is inside out as a whole starts from the turned file, so it is another one </summary>
        [Fact]
        public void TheSameReading_OfAFileInsideOut_IsRepairedAgain()
        {
            // (two crossing boxes, and a larger one beside them that sets the direction of the whole)
            DMesh3 large = Box(new Vector3d(12, 0, 0), 4);
            Assert.True(AssertTheSame(Soup(Joined(Crossing(), large), 5, 1e-11), "outward").SecondReadingSkipped);
            Assert.False(AssertTheSame(Soup(Joined(Crossing(), Reversed(large)), 5, 1e-11), "inside out").SecondReadingSkipped);
        }

        /// <summary> parts far apart are repaired one by one, each with a reading of its own that is not compared: the second repair stays </summary>
        [Fact]
        public void TheSameReading_OfPartsFarApart_IsRepairedAgain()
        {
            DMesh3 near = Joined(Box(Vector3d.Zero, 2, 4), Reversed(Box(new Vector3d(1, 1, 1), 2, 4))), far = Box(new Vector3d(400, 0, 0), 2, 4);
            far.RemoveTriangle(0);
            MeshRobustRepair r = AssertTheSame(Soup(Joined(near, far), 5, 1e-11), "");
            Assert.Equal(2, r.ClusterCount);
            Assert.False(r.SecondReadingSkipped);
            Assert.True(r.UsedFullReading);
        }

        /// <summary> a result compared with the repair's own mesh as well (RejectTopologyChange) is judged each time </summary>
        [Fact]
        public void WithTheTopologyCompared_NoRefusalIsReused()
        {
            Assert.Equal(0, AssertTheSame(Scene(56), "", true).AsGivenRepeats);
        }

        // up to four boxes, some thin, open, inside out or crossing, sometimes a sheet; loose triangles, some stored twice, some the wrong way round
        static DMesh3 Scene(int seed)
        {
            var rnd = new Random(seed);
            var all = new DMesh3();
            int boxes = 1 + rnd.Next(4);
            for (int b = 0; b < boxes; b++) {
                var c = new Vector3d(4 * rnd.Next(3), 4 * rnd.Next(2), 0);
                if (rnd.Next(3) == 0) c += new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
                double q = rnd.Next(3) == 0 ? 1 : 2, thick = rnd.Next(4) == 0 ? 0.02 : q;
                DMesh3 m = Box(Vector3d.Zero, 1, 1 + rnd.Next(3));
                MeshTransforms.Scale(m, new Vector3d(q, q, thick), Vector3d.Zero);
                MeshTransforms.Translate(m, c);
                if (rnd.Next(3) == 0) m.ReverseOrientation();
                int cut = rnd.Next(3) == 0 ? rnd.Next(8) : 0;
                foreach (int t in m.TriangleIndices().ToArray())
                    if (t < cut) m.RemoveTriangle(t);
                MeshEditor.Append(all, m);
            }
            if (rnd.Next(3) == 0) {
                Vector3d p = new Vector3d(3, 3, 6);
                int a = all.AppendVertex(p), b = all.AppendVertex(p + new Vector3d(5, 0, 1)), c = all.AppendVertex(p + new Vector3d(5, 5, 0)), d = all.AppendVertex(p + new Vector3d(0, 5, 1));
                all.AppendTriangle(a, b, c);
                all.AppendTriangle(a, c, d);
            }
            double near = rnd.Next(2) == 0 ? 1e-11 : 0;
            int every = 2 + rnd.Next(12), k = 0, turn = rnd.Next(3) == 0 ? 3 + rnd.Next(20) : 0;
            var soup = new DMesh3();
            foreach (int t in all.TriangleIndices()) {
                Vector3d A = Vector3d.Zero, B = Vector3d.Zero, C = Vector3d.Zero;
                all.GetTriVertices(t, ref A, ref B, ref C);
                for (int copy = 0; copy < (k % every == 0 ? 2 : 1); ++copy) {
                    Vector3d move = copy * new Vector3d(near, near, -near);
                    int x = soup.AppendVertex(A + move), y = soup.AppendVertex(B + move), z = soup.AppendVertex(C + move);
                    if (copy == 0 && turn > 0 && k % turn == 1) soup.AppendTriangle(x, z, y); else soup.AppendTriangle(x, y, z);
                }
                ++k;
            }
            return soup;
        }

        /// <summary> resolves asked for twice, and results for the input as given that were refused before: the same outcome and counts without computing them </summary>
        [Theory]
        [InlineData(26)]
        [InlineData(56)]
        [InlineData(275)]
        public void WhatWasComputedOrRefusedBefore_IsNotComputedAgain(int seed)
        {
            MeshRobustRepair r = AssertTheSame(Scene(seed), "seed " + seed);
            Assert.True(r.ResolvesKept > 0 && r.AsGivenRepeats > 0, r.ResolvesKept + " " + r.AsGivenRepeats);
        }

        // turned, so that boxes that touch are a rounding apart: the result is separated at its contacts and rounded once more, and that is asked for again by the next attempt
        [Theory]
        [InlineData(92)]
        [InlineData(147)]
        [InlineData(57)]
        public void ARoundingOfASeparatedResult_IsNotRunAgain(int seed)
        {
            DMesh3 input = Scene(seed);
            MeshTransforms.Rotate(input, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37));
            MeshRobustRepair r = AssertTheSame(input, "seed " + seed);
            Assert.True(r.RoundingsKept > 0);
            // (one that changes the mesh, and one that leaves it)
            Assert.Equal(seed != 57, r.ExactRoundingEdits.Any(e => e.b > 0));
        }

        [Fact]
        public void TwiceOnOneInstance_AsTwoInstances()
        {
            DMesh3 input = Soup(Crossing(), 5, 1e-11), other = Soup(Joined(Box(Vector3d.Zero, 2), Sheet(4)), 5, 1e-11);
            MeshRobustRepair r = Applied(other, true);
            Assert.True(r.ResolvesKept > 0);
            r.Mesh = new DMesh3(input);
            r.Apply();
            MeshRobustRepair fresh = Applied(input, true);
            Assert.Equal(Report(fresh), Report(r));
            Assert.Equal(fresh.ResolvesAsked + " " + fresh.ResolvesKept + " " + fresh.AsGivenRepeats, r.ResolvesAsked + " " + r.ResolvesKept + " " + r.AsGivenRepeats);
            Assert.True(r.SecondReadingSkipped);
        }

        static ExactMeshBoolean Union(DMesh3 m, Action<ExactMeshBoolean> set = null)
        {
            var r = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) { SafeRounding = true, RefuseInsideOutInputs = false };
            set?.Invoke(r);
            return r;
        }

        /// <summary> a kept resolve is taken only for the same mesh and the same settings </summary>
        [Fact]
        public void AResolveIsKept_ForTheSameMeshAndSettingsOnly()
        {
            DMesh3 m = Joined(Box(Vector3d.Zero, 2), Box(new Vector3d(1, 1, 1), 2));
            var kept = new MeshRobustRepairResolves();
            MeshRobustRepairResolves.Outcome first = kept.Compute(m, Union(m)), again = kept.Compute(new DMesh3(m), Union(m));
            Assert.Equal("1 of 2", kept.Hits + " of " + kept.Asked);
            Assert.Equal("", Invariance.Difference(first.Result, again.Result));
            // (the caller changes what it gets)
            Assert.NotSame(first.Result, again.Result);
            first.Result.SetVertex(0, new Vector3d(100, 0, 0));
            again.Result.SetVertex(0, new Vector3d(100, 0, 0));
            Assert.NotEqual(100, kept.Compute(m, Union(m)).Result.GetVertex(0).x);

            int hits = kept.Hits;
            foreach (Action<ExactMeshBoolean> set in new Action<ExactMeshBoolean>[] {
                r => r.SafeRounding = false, r => r.StrictRounding = r.StrictRounding == false, r => r.RoundingConflictSearch = r.RoundingConflictSearch == false,
                r => r.AllowOpenMeshes = r.AllowOpenMeshes == false, r => r.RoundingMaxDisplacement *= 2, r => r.RoundingUlpFactor *= 2, r => r.RoundingAbsoluteTolerance = 1e-9,
                r => r.RoundingMaxPairTests += 1, r => r.RoundingPairTestsDefectScale *= 2, r => r.RoundingPairTestsMaxGrowth *= 2,
                r => r.RoundingLeftoverCure = r.RoundingLeftoverCure == false, r => r.RoundingLeftoverCureMaxPairTests += 1 })
                kept.Compute(m, Union(m, set));
            var moved = new DMesh3(m);
            Vector3d p = moved.GetVertex(3);
            moved.SetVertex(3, new Vector3d(BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(p.x) + 1), p.y, p.z));
            var turned = new DMesh3(m);
            turned.ReverseTriOrientation(5);
            var less = new DMesh3(m);
            less.RemoveTriangle(5);
            var order = new DMesh3();       // (the same triangles, in another order)
            foreach (int v in m.VertexIndices()) order.AppendVertex(m.GetVertex(v));
            foreach (int t in m.TriangleIndices().Reverse()) order.AppendTriangle(m.GetTriangle(t));
            foreach (DMesh3 other in new[] { moved, turned, less, order })
                kept.Compute(other, Union(other, r => r.AllowOpenMeshes = true));
            Assert.Equal(hits, kept.Hits);
            Assert.Equal(hits + 1 + 12 + 4, kept.Asked);
        }

        /// <summary> who takes a kept resolve gets a mesh of its own, and the rounding that it reports holds that mesh, as for a resolve computed now </summary>
        [Fact]
        public void AKeptResolve_ComesWithItsOwnMeshAndRounding()
        {
            DMesh3 m = Crossing();
            var kept = new MeshRobustRepairResolves();
            MeshRobustRepairResolves.Outcome first = kept.Compute(m, Union(m));
            Assert.True(first.RoundingHoldsResult);
            var given = new DMesh3(first.Result);
            for (int k = 0; k < 3; ++k) {
                MeshRobustRepairResolves.Outcome o = k == 0 ? first : kept.Compute(m, Union(m));
                Assert.Equal("", Invariance.Difference(given, o.Result));
                Assert.Same(o.Result, o.Rounding.Mesh);
                o.Result.SetVertex(0, new Vector3d(100, 0, 0));
                o.Result.RemoveTriangle(1);
            }
            Assert.Equal(2, kept.Hits);
        }

        /// <summary> a refusal is taken again only where all that its checks depend on is the same (the full reading looks at lost parts in another way, and matters only with them) </summary>
        [Fact]
        public void ARefusalIsKept_ForTheSameQuestionOnly()
        {
            string a = MeshRobustRepairResolves.Key(Box(Vector3d.Zero, 2)), b = MeshRobustRepairResolves.Key(Box(Vector3d.Zero, 3));
            var keys = new[] {
                MeshRobustRepairResolves.RefusalKey(a, a, false, false, 1, false, false), MeshRobustRepairResolves.RefusalKey(b, a, false, false, 1, false, false),
                MeshRobustRepairResolves.RefusalKey(a, b, false, false, 1, false, false), MeshRobustRepairResolves.RefusalKey(a, a, true, false, 1, false, false),
                MeshRobustRepairResolves.RefusalKey(a, a, false, true, 1, false, false), MeshRobustRepairResolves.RefusalKey(a, a, false, false, 0.5, false, false),
                MeshRobustRepairResolves.RefusalKey(a, a, false, false, 1, true, false), MeshRobustRepairResolves.RefusalKey(a, a, false, false, 1, true, true) };
            Assert.Equal(keys.Length, keys.Distinct().Count());
            Assert.Equal(keys[0], MeshRobustRepairResolves.RefusalKey(MeshRobustRepairResolves.Key(Box(Vector3d.Zero, 2)), a, false, false, 1, false, false));
        }

        /// <summary> parts far apart: an attempt that takes a kept resolve edits its own copy of the result, and the rounding it reports holds that copy, as without the shortcuts </summary>
        [Fact]
        public void AKeptResolve_ReportsTheMeshThatItsAttemptEdited()
        {
            // (a degenerate triangle stays in the result: every attempt edits it)
            DMesh3 far = Soup(Crossing(), 2, 1e-12);
            foreach (int vid in far.VertexIndices())
                far.SetVertex(vid, far.GetVertex(vid) + new Vector3d(200, 0, 0));
            MeshRobustRepair r = AssertTheSame(Joined(Soup(Crossing(), 3, 1e-12), far), "far");
            Assert.True(r.ResolvesKept > 0);
        }
    }
}
