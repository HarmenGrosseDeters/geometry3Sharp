using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary> what the pipeline keeps by itself of the repairs with RepairOnRefusal (RepairOnRefusalRemember, #1786). Every test has a memory of its own: tests run in parallel </summary>
    public class SolidBooleanRepairMemoryTests
    {
        static readonly Ops[] AllOps = { Ops.Union, Ops.Intersection, Ops.Difference };

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
            => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))) }.Generate().MakeDMesh();
        static DMesh3 Holed(DMesh3 m)
        {
            m.RemoveTriangle(m.TriangleIndices().First(t => m.GetTriNormal(t).z > 0.5));
            return m;
        }
        static DMesh3 Workpiece() => Holed(Box(0, 0, 0, 4, 4, 4));
        static DMesh3 Tool() => Holed(Box(1, 1, 2, 3, 3, 6));
        // every triangle a second time, the other way round, on corners of its own
        static DMesh3 BothSides(DMesh3 m)
        {
            var r = new DMesh3(m);
            var other = new DMesh3(m);
            other.ReverseOrientation();
            MeshEditor.Append(r, other);
            return r;
        }

        static SolidBooleanPipeline Run(SolidBooleanRepairMemory memory, DMesh3 a, DMesh3 b, Ops op, bool remember = true)
        {
            var p = new SolidBooleanPipeline(a, b, op) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairMemory = memory, RepairOnRefusalRemember = remember };
            Assert.True(p.Compute(), p.Error);
            return p;
        }
        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
        static double Expected(Ops op) => op == Ops.Union ? 72 : op == Ops.Intersection ? 8 : 56;
        static void Same(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.VertexIndices().Select(a.GetVertex), b.VertexIndices().Select(b.GetVertex));
            Assert.Equal(a.TriangleIndices().Select(a.GetTriangle), b.TriangleIndices().Select(b.GetTriangle));
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ThreeOperations_RepairEachInputOnce_WithTheSameResults(bool bothSides)
        {
            DMesh3 a = Workpiece(), b = Tool();
            if (bothSides)
                a = BothSides(a);       // (read on one side: the repair is that of a copy)
            var memory = new SolidBooleanRepairMemory();
            foreach (Ops op in AllOps) {
                SolidBooleanPipeline alone = Run(memory, a, b, op, false), kept = Run(memory, a, b, op);
                Assert.Equal(Expected(op), Volume(kept.Result), 9);
                Same(alone.Result, kept.Result);
                Assert.Equal(2, kept.Report.RepairedInputs.Count);
                Assert.All(alone.Report.RepairedInputs, r => Assert.False(r.Reused));
                Assert.All(kept.Report.RepairedInputs, r => Assert.Equal(op != Ops.Union, r.Reused));
                Assert.Equal(alone.Report.DoubledInputs.Count, kept.Report.DoubledInputs.Count);
            }
        }

        [Fact]
        public void TheDefault_Remembers()
        {
            var p = new SolidBooleanPipeline(Workpiece(), Tool(), Ops.Union);
            Assert.True(p.RepairOnRefusalRemember);
            Assert.Same(SolidBooleanRepairMemory.Shared, p.RepairMemory);
        }

        [Fact]
        public void NothingIsKept_WhereItIsNotWanted()
        {
            DMesh3 a = Box(0, 0, 0, 4, 4, 4), b = Tool();
            var memory = new SolidBooleanRepairMemory();
            Run(memory, a, b, Ops.Union, false);
            Assert.Null(memory.Of(b));
            // a cache of the caller stands in for the memory
            var p = new SolidBooleanPipeline(a, b, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairMemory = memory, RepairOnRefusalCache = new SolidBooleanRepairCache() };
            Assert.True(p.Compute(), p.Error);
            Assert.Null(memory.Of(b));
            Assert.NotNull(p.RepairOnRefusalCache.Find(b));
            // no refusal, no repair
            Run(memory, a, Box(1, 1, 2, 3, 3, 6), Ops.Union);
            Assert.Null(memory.Of(a));
            // a repair that a test has changed
            p = new SolidBooleanPipeline(a, b, Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairMemory = memory, RobustRepairSetupForTests = r => { } };
            Assert.True(p.Compute(), p.Error);
            Assert.Null(memory.Of(b));
        }

        [Fact]
        public void AChangeThroughARawBuffer_IsRepairedAgain()
        {
            DMesh3 a = Box(0, 0, 0, 4, 4, 4), b = Tool();
            var memory = new SolidBooleanRepairMemory();
            Assert.Equal(72, Volume(Run(memory, a, b, Ops.Union).Result), 9);
            int stamp = b.Timestamp;
            foreach (int v in b.VertexIndices())
                if (b.GetVertex(v).z == 6)
                    b.VerticesBuffer[3 * v + 2] = 8;
            Assert.Equal(stamp, b.Timestamp);
            SolidBooleanPipeline p = Run(memory, a, b, Ops.Union);
            Assert.Equal(80, Volume(p.Result), 9);
            Assert.False(Assert.Single(p.Report.RepairedInputs).Reused);
            Assert.True(Assert.Single(Run(memory, a, b, Ops.Union).Report.RepairedInputs).Reused);
        }

        [Theory]
        [InlineData("position")]
        [InlineData("triangle")]
        [InlineData("group")]
        [InlineData("normal")]
        [InlineData("color")]
        [InlineData("uv")]
        [InlineData("timestamp")]
        public void AnyChangeOfTheMesh_IsSeen(string what)
        {
            DMesh3 m = Tool();
            m.EnableVertexNormals(Vector3f.AxisZ);
            m.EnableVertexColors(Vector3f.One);
            m.EnableVertexUVs(Vector2f.Zero);
            m.EnableTriangleGroups();
            var memory = new SolidBooleanRepairMemory();
            SolidBooleanRepairCache kept = memory.For(m);
            Assert.Same(kept, memory.Of(m));
            Assert.Same(kept, memory.For(m));
            Assert.Null(memory.Of(new DMesh3(m)));
            var other = new SolidBooleanRepairMemory();
            SolidBooleanRepairCache keptThere = other.For(m);
            int last = m.VertexIndices().Last(), t = m.TriangleIndices().Last();
            if (what == "position") m.VerticesBuffer[3 * last + 1] += 1e-12;
            else if (what == "triangle") { int x = m.TrianglesBuffer[3 * t]; m.TrianglesBuffer[3 * t] = m.TrianglesBuffer[3 * t + 1]; m.TrianglesBuffer[3 * t + 1] = x; }
            else if (what == "group") m.GroupsBuffer[t] = 7;
            else if (what == "normal") m.NormalsBuffer[3 * last + 2] = -1;
            else if (what == "color") m.ColorsBuffer[3 * last] = 0.5f;
            else if (what == "uv") m.UVBuffer[2 * last + 1] = 0.5f;
            else { Vector3d p = m.GetVertex(last); m.SetVertex(last, p + Vector3d.AxisX); m.SetVertex(last, p); }
            Assert.Null(memory.Of(m));
            Assert.NotSame(keptThere, other.For(m));
        }

        [Fact]
        public void TheOldestMesh_GoesFirst()
        {
            var memory = new SolidBooleanRepairMemory();
            var meshes = Enumerable.Range(0, SolidBooleanRepairMemory.Capacity + 1).Select(i => Box(0, 0, 0, 1, 1, 1 + i)).ToList();
            foreach (DMesh3 m in meshes)
                memory.For(m);
            Assert.Null(memory.Of(meshes[0]));
            Assert.All(meshes.Skip(1), m => Assert.NotNull(memory.Of(m)));
            // a change makes no second place for the same mesh
            meshes[8].SetVertex(0, Vector3d.Zero - Vector3d.AxisZ);
            memory.For(meshes[8]);
            Assert.NotNull(memory.Of(meshes[1]));
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        static WeakReference[] RunAndDrop(SolidBooleanRepairMemory memory)
        {
            DMesh3 a = Box(0, 0, 0, 4, 4, 4), b = BothSides(Tool());
            Run(memory, a, b, Ops.Union);
            Assert.True(memory.Of(b).FindReading(b, false, true, out DMesh3 copy, out _, out _));
            DMesh3 repaired = memory.Of(copy).Find(copy).Repaired;
            Assert.NotNull(repaired);
            return new[] { new WeakReference(b), new WeakReference(copy), new WeakReference(repaired) };
        }

        [Fact]
        public void WhatIsKept_GoesWithTheMesh()
        {
            var memory = new SolidBooleanRepairMemory();
            WeakReference[] refs = RunAndDrop(memory);
            for (int i = 0; i < 200 && refs.Any(r => r.IsAlive); ++i) {      // (a thread of the pool can hold the last mesh it saw for a while)
                System.Threading.Thread.Sleep(i < 5 ? 0 : 20);
                GC.Collect(); GC.WaitForPendingFinalizers();
            }
            Assert.All(refs, r => Assert.False(r.IsAlive));
            GC.KeepAlive(memory);
        }

        [Fact]
        public void ParallelRuns_GiveTheSameResults()
        {
            DMesh3 a = Workpiece(), b = Tool();
            var memory = new SolidBooleanRepairMemory();
            List<DMesh3> alone = AllOps.Select(op => Run(memory, a, b, op, false).Result).ToList();
            var got = new DMesh3[12];
            System.Threading.Tasks.Parallel.For(0, got.Length, k => got[k] = Run(memory, a, b, AllOps[k % 3]).Result);
            for (int k = 0; k < got.Length; ++k)
                Same(alone[k % 3], got[k]);
            Assert.All(Run(memory, a, b, Ops.Union).Report.RepairedInputs, r => Assert.True(r.Reused));
        }

        // every corner of a triangle belongs to what is compared
        [Theory]
        [InlineData(0)] [InlineData(1)] [InlineData(2)]
        public void ACornerChangedInTheRawBuffer_IsSeen(int corner)
        {
            DMesh3 m = new TrivialBox3Generator { Box = Box3d.UnitZeroCentered }.Generate().MakeDMesh();
            var memory = new SolidBooleanRepairMemory();
            SolidBooleanRepairCache kept = memory.For(m);
            Assert.Same(kept, memory.Of(m));
            int stamp = m.Timestamp;
            m.TrianglesBuffer[corner] = (m.TrianglesBuffer[corner] + 5) % 8;
            Assert.Equal(stamp, m.Timestamp);
            Assert.Null(memory.Of(m));
        }
    }
}
