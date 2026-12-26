#if NET8_0_OR_GREATER
using System;
using System.Collections.Generic;
using System.Reflection;
using System.Runtime.CompilerServices;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The memory of DMeshAABBTree3's structure for inside/outside questions. The arrays for the fast decisions (#3795) made it 1.6 times as large, and building them allocated
    /// 3.5 times what was kept: a model of 5.7 million triangles that could be compared before ran out of memory on a machine with 16 GB.
    /// </summary>
    public class FastWindingMemoryTests
    {
        static DMesh3 Ball(int steps)
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = steps, Box = new Box3d(Vector3d.Zero, Vector3d.One) };
            gen.Generate();
            return gen.MakeDMesh();
        }

        // the bytes of all arrays that an object holds in private fields, each array once
        static long ArrayBytes(object o, HashSet<object> seen, Func<string, bool> counted)
        {
            long sum = 0;
            foreach (FieldInfo f in o.GetType().GetFields(BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public)) {
                object v = f.GetValue(o);
                if (v == null || counted(f.Name) == false)
                    continue;
                if (v is Array a)
                    sum += Bytes(a, seen);
                else if (f.FieldType.Name == "WindingRuns")
                    sum += ArrayBytes(v, seen, _ => true);
            }
            return sum;
        }
        static long Bytes(Array a, HashSet<object> seen)
        {
            if (a == null || seen.Add(a) == false)
                return 0;
            Type t = a.GetType().GetElementType();
            if (t.IsArray) {
                long sum = 0;
                foreach (object inner in a)
                    sum += Bytes((Array)inner, seen);
                return sum;
            }
            return a.LongLength * (int)typeof(Unsafe).GetMethod(nameof(Unsafe.SizeOf)).MakeGenericMethod(t).Invoke(null, null);
        }
        static long StructureBytes(DMeshAABBTree3 tree)
        {
            return ArrayBytes(tree, new HashSet<object>(ReferenceEqualityComparer.Instance), name => name.Contains("winding", StringComparison.OrdinalIgnoreCase));
        }

        [Fact]
        public void TheStructure_IsStoredOnce_AndBuiltWithoutSpareMemory()
        {
            if (FastWindingLeafKernel.Available == false)
                return;     // (no 256-bit vectors on this machine: there is no second set of arrays)
            DMesh3 m = Ball(110);
            Assert.True(m.TriangleCount > 100000, m.TriangleCount.ToString());
            double n = m.TriangleCount;
            var tree = new DMeshAABBTree3(m, true);
            double exact = tree.FastWindingNumber(new Vector3d(0.1, 0.2, 0.3));
            double plain = StructureBytes(tree) / n;
            // (all on this thread: what the arrays of the fast decisions take while they are built)
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 200; ++i)
                Assert.True(tree.FastWindingFor(new Vector3d(0.1, 0.2, 0.3), 0.5) > 0.5);
            double built = (GC.GetAllocatedBytesForCurrentThread() - before) / n;
            double all = StructureBytes(tree) / n;
            Assert.True(all > plain + 50, "the arrays for the fast decisions were not built: the test measures nothing");
            string found = $"bytes per triangle: {plain:F0} for FastWindingNumber (421 before), {all:F0} with the fast decisions (661 before), {built:F0} allocated for them (847 before)";
            Assert.True(plain < 260, found);
            Assert.True(all < 380, found);
            Assert.True(built < 1.1 * (all - plain) + 1, found);
            Assert.Equal(exact, tree.FastWindingNumber(new Vector3d(0.1, 0.2, 0.3)));
        }

    }
}
#endif
