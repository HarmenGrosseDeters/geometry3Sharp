using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        /// <summary>
        /// Hollow spaces that a boolean takes for solid because the surface around them is stored more often than their own walls (#1786): a box stored twice with its hollow stored once has the winding number
        /// 2 - 1 = 1 in the hollow. The same triangles are also those of a full box and a hollow one in one file, so the file does not say which is meant: the result stays, and the report names the input.
        /// Such a space is empty with every triangle stored once, and solid in the file as given. Only a file with triangles stored in the same orientation at different numbers of times can have one.
        /// </summary>
        internal static class FilledHollows
        {
            // (far from 1/2, so that the few repeated triangles of an open file do not count: they change the winding number near them by up to 1/2)
            const double Solid = 0.75, Empty = 0.25;
            /// <summary> how far in front of a triangle a point is taken, as a share of the diagonal </summary>
            const double Step = 1e-5;

            /// <summary> the mesh with every triangle stored once if a triangle looks into such a space, else null </summary>
            public static DMesh3 Find(DMesh3 mesh, Func<bool> cancel)
            {
                if (!MayRepeatTriangles(mesh))
                    return null;
                var at = new Dictionary<(Vector3d, Vector3d, Vector3d), int>();
                var first = new List<int>();
                var count = new List<int>();
                foreach (int t in mesh.TriangleIndices()) {
                    var key = Oriented(mesh, t);
                    if (at.TryGetValue(key, out int k))
                        count[k]++;
                    else {
                        at.Add(key, count.Count);
                        first.Add(t);
                        count.Add(1);
                    }
                }
                int most = 1, least = int.MaxValue;
                foreach (int c in count) {
                    most = Math.Max(most, c);
                    least = Math.Min(least, c);
                }
                if (most == 1 || least == most || cancel())
                    return null;
                var once = DMesh3.WithoutNormals();
                foreach (int t in first) {
                    Index3i v = mesh.GetTriangle(t);
                    once.AppendTriangle(once.AppendVertex(mesh.GetVertex(v.a)), once.AppendVertex(mesh.GetVertex(v.b)), once.AppendVertex(mesh.GetVertex(v.c)));
                }
                var given = new ResultCheck.WindingNumber(new DMesh3(mesh));
                var single = new ResultCheck.WindingNumber(once);
                double step = Step * MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
                bool found = false;
                gParallel.ForEach(Interval1i.Range(first.Count), k => {
                    // (what fills a space is stored more often than its walls)
                    if (count[k] == most || System.Threading.Volatile.Read(ref found) || cancel())
                        return;
                    // (both sides: in a file that is inside out as a whole the space is behind the walls)
                    for (int side = 1; side >= -1; side -= 2) {
                        Vector3d p = mesh.GetTriCentroid(first[k]) + side * step * mesh.GetTriNormal(first[k]);
                        if (Math.Abs(single.At(p, true)) < Empty && Math.Abs(given.At(p, true)) > Solid)
                            System.Threading.Volatile.Write(ref found, true);
                    }
                });
                return found && !cancel() ? once : null;
            }

            // whether two triangles have the same corners, by a hash of 64 bit: the quick answer for most files, and only a no is sure
            internal static bool MayRepeatTriangles(DMesh3 mesh)
            {
                ulong mix(ulong h)
                {
                    h = (h ^ (h >> 30)) * 0xbf58476d1ce4e5b9UL;
                    h = (h ^ (h >> 27)) * 0x94d049bb133111ebUL;
                    return h ^ (h >> 31);
                }
                // (0.0 is added so that -0.0 counts as 0.0, as in a comparison)
                ulong bits(double d) => (ulong)BitConverter.DoubleToInt64Bits(d + 0.0);
                var corner = new ulong[mesh.MaxVertexID];
                foreach (int v in mesh.VertexIndices()) {
                    Vector3d p = mesh.GetVertex(v);
                    corner[v] = mix(mix(mix(bits(p.x) + 1) + bits(p.y)) + bits(p.z));
                }
                var seen = new HashSet<long>(EdgeKeyComparer.Instance);
                foreach (int t in mesh.TriangleIndices()) {
                    Index3i i = mesh.GetTriangle(t);
                    if (!seen.Add(unchecked((long)(corner[i.a] + corner[i.b] + corner[i.c]))))
                        return true;
                }
                return false;
            }

            // the corners in the order of the orientation, from the smallest on
            static (Vector3d, Vector3d, Vector3d) Oriented(DMesh3 m, int t)
            {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                m.GetTriVertices(t, ref a, ref b, ref c);
                if (a.CompareTo(b) <= 0 && a.CompareTo(c) <= 0)
                    return (a, b, c);
                return b.CompareTo(c) <= 0 ? (b, c, a) : (c, a, b);
            }
        }

        bool hollowsLooked;     // (by the running Compute(), for the result with repaired copies)

        // Report.InputsWithFilledHollows: the inputs as given with such a space, where the result depends on it. After a success; where the inputs as given are refused, the operation cannot say it, and they are named
        void findFilledHollows(List<DMesh3> given)
        {
            List<DMesh3> empty = null;
            var found = new List<int>();
            for (int i = 0; i < given.Count; ++i) {
                // (not only the inputs in Report.InputsWithWindingOutsideZeroOne: with a body that floats in the hollow the classification does not name the solid around it)
                if (given[i] == null || isSheet(i))
                    continue;
                DMesh3 once = FilledHollows.Find(given[i], () => Cancellation.IsCancellationRequested);
                if (once == null)
                    continue;
                empty = empty ?? new List<DMesh3>(given);
                empty[i] = once;
                found.Add(i);
            }
            if (found.Count == 0 || sameResult(given, empty))
                return;
            Report.InputsWithFilledHollows.AddRange(found);
            Report.RepairVolumeNotConfirmed = true;
        }

        // whether the operation gives solids of the same volume for both readings (all inputs with such a space together: two of them can have the same one). A run that fails says nothing: false
        bool sameResult(List<DMesh3> a, List<DMesh3> b)
        {
            var volumes = new double[2];
            for (int k = 0; k < 2; ++k) {
                var run = new SolidBooleanPipeline(k == 0 ? a : b, Operation) { RepairOnRefusal = false, InputRoles = InputRoles, Orientation = Orientation, AllowInsideOutInputs = AllowInsideOutInputs, Cancellation = Cancellation };
                run.lookForFilledHollows = false;
                if (run.Compute() == false)
                    return false;
                Vector3d c = a[0].CachedBounds.Center;
                volumes[k] = MeshMeasurements.VolumeArea(run.Result, run.Result.TriangleIndices(), v => run.Result.GetVertex(v) - c).x;
            }
            return Math.Abs(volumes[0] - volumes[1]) <= 1e-9 * Math.Max(Math.Abs(volumes[0]), Math.Abs(volumes[1]));
        }

        bool lookForFilledHollows = true;
    }
}
