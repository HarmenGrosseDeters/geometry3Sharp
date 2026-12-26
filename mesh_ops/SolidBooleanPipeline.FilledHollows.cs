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

            /// <summary> a point in front of each triangle that looks into such a space, null if there is none </summary>
            public static List<Vector3d> Find(DMesh3 mesh, Func<bool> cancel)
            {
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
                var once = new DMesh3();
                foreach (int t in first) {
                    Index3i v = mesh.GetTriangle(t);
                    once.AppendTriangle(once.AppendVertex(mesh.GetVertex(v.a)), once.AppendVertex(mesh.GetVertex(v.b)), once.AppendVertex(mesh.GetVertex(v.c)));
                }
                var given = new ResultCheck.WindingNumber(new DMesh3(mesh));
                var single = new ResultCheck.WindingNumber(once);
                double step = Step * MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
                var points = new Vector3d[first.Count];
                var filled = new bool[first.Count];
                gParallel.ForEach(Interval1i.Range(first.Count), k => {
                    // (what fills a space is stored more often than its walls)
                    if (count[k] == most || cancel())
                        return;
                    points[k] = mesh.GetTriCentroid(first[k]) + step * mesh.GetTriNormal(first[k]);
                    filled[k] = Math.Abs(single.At(points[k], true)) < Empty && Math.Abs(given.At(points[k], true)) > Solid;
                });
                var found = new List<Vector3d>();
                for (int k = 0; k < filled.Length; ++k)
                    if (filled[k])
                        found.Add(points[k]);
                return found.Count == 0 || cancel() ? null : found;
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

        // Report.InputsWithFilledHollows: the inputs as given with such a space where the operation keeps or removes it. After a success
        void findFilledHollows(List<DMesh3> given, bool repaired)
        {
            ResultCheck.WindingNumber[] solids = null;
            for (int i = 0; i < given.Count; ++i) {
                // (free for a run without repairs: the classification has seen a winding number above 1 there)
                if (given[i] == null || isSheet(i) || (!repaired && !Report.InputsWithWindingOutsideZeroOne.Contains(i)))
                    continue;
                List<Vector3d> points = FilledHollows.Find(given[i], () => Cancellation.IsCancellationRequested);
                if (points == null)
                    continue;
                solids = solids ?? new ResultCheck.WindingNumber[given.Count];
                if (points.Exists(p => decides(given, i, p, solids)))
                    Report.InputsWithFilledHollows.Add(i);
            }
            Report.RepairVolumeNotConfirmed |= Report.InputsWithFilledHollows.Count > 0;
        }

        // whether the result at p depends on input i being solid there
        bool decides(List<DMesh3> given, int i, Vector3d p, ResultCheck.WindingNumber[] solids)
        {
            for (int j = 0; j < given.Count; ++j) {
                if (j == i || given[j] == null)
                    continue;
                bool wanted = Operation == ExactMeshBoolean.Operations.Intersection || (Operation == ExactMeshBoolean.Operations.Difference && j == 0);
                if (isSheet(j))
                    continue;
                solids[j] = solids[j] ?? new ResultCheck.WindingNumber(new DMesh3(given[j]));
                if (Math.Abs(solids[j].At(p)) >= 0.5 != wanted)
                    return false;
            }
            return true;
        }
    }
}
