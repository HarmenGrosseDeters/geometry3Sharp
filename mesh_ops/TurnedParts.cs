using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        /// <summary>
        /// Closed parts of a file that are inside out while the file as a whole is not (#3729, web pair 408: a small mirrored copy of a foot under a body). Alone in space such a part has the
        /// winding number -1, so a boolean loses it, and where it reaches into another part it takes a dent out of that one. A wall of a hollow space runs the same way, but has the solid around
        /// it: the winding number in it is 0. So points inside the part decide: it is turned if most of them have a negative winding number in the whole file. A part with another part in
        /// it is not turned, because the two belong together (a solid with its hollow space, both turned)
        /// </summary>
        internal static class TurnedParts
        {
            /// <summary> the points taken in the box of a part and under its surface </summary>
            internal const int Samples = 256;

            /// <summary> the triangles of the parts to turn (each part one list), null if there are none; volume: what they enclose </summary>
            public static List<List<int>> Find(DMesh3 mesh, out double volume)
            {
                volume = 0;
                int[] vid = ResultCheck.Weld(mesh);
                List<List<int>> parts = ResultCheck.Parts(mesh, vid);
                if (parts.Count < 2)
                    return null;
                var volumes = new double[parts.Count];
                var boxes = new AxisAlignedBox3d[parts.Count];
                double all = 0;
                bool any = false;
                for (int k = 0; k < parts.Count; ++k) {
                    boxes[k] = AxisAlignedBox3d.Empty;
                    foreach (int t in parts[k])
                        boxes[k].Contain(mesh.GetTriBounds(t));
                    volumes[k] = VolumeOf(mesh, parts[k], boxes[k].Center);
                    all += volumes[k];
                    any |= volumes[k] < 0;
                }
                // (a file that is inside out as a whole is turned as a whole, by the repair)
                if (any == false || !(all > 0))
                    return null;
                List<List<int>> turn = null;
                ResultCheck.WindingNumber file = null;
                for (int k = 0; k < parts.Count; ++k) {
                    if (!(volumes[k] < 0) || !IsClosed(mesh, vid, parts[k]) || HoldsAnother(mesh, parts, boxes, k))
                        continue;
                    file = file ?? new ResultCheck.WindingNumber(new DMesh3(mesh));
                    if (MostlyNegative(mesh, parts[k], boxes[k], file) == false)
                        continue;
                    (turn = turn ?? new List<List<int>>()).Add(parts[k]);
                    volume -= volumes[k];
                }
                return turn;
            }

            /// <summary> a copy of the mesh with these parts turned; every triangle keeps its id </summary>
            public static DMesh3 Turned(DMesh3 mesh, List<List<int>> parts)
            {
                var m = new DMesh3(mesh);
                foreach (List<int> part in parts)
                    foreach (int t in part)
                        m.ReverseTriOrientation(t);
                return m;
            }

            static double VolumeOf(DMesh3 m, List<int> part, Vector3d c)
            {
                double v = 0;
                foreach (int t in part) {
                    Index3i i = m.GetTriangle(t);
                    v += (m.GetVertex(i.a) - c).Dot((m.GetVertex(i.b) - c).Cross(m.GetVertex(i.c) - c)) / 6;
                }
                return v;
            }

            // every edge, by position, is run through as often one way as the other
            static bool IsClosed(DMesh3 m, int[] vid, List<int> part)
            {
                var net = new Dictionary<Index2i, int>();
                foreach (int t in part) {
                    Index3i i = m.GetTriangle(t);
                    for (int e = 0; e < 3; ++e) {
                        int a = vid[i[e]], b = vid[i[(e + 1) % 3]];
                        if (a == b)
                            continue;
                        var key = new Index2i(Math.Min(a, b), Math.Max(a, b));
                        net.TryGetValue(key, out int n);
                        net[key] = n + (a < b ? 1 : -1);
                    }
                }
                foreach (int n in net.Values)
                    if (n != 0)
                        return false;
                return true;
            }

            // whether a corner of another part lies in part k
            static bool HoldsAnother(DMesh3 m, List<List<int>> parts, AxisAlignedBox3d[] boxes, int k)
            {
                for (int j = 0; j < parts.Count; ++j)
                    if (j != k && boxes[k].Contains(boxes[j]) && Math.Abs(WindingOf(m, parts[k], m.GetVertex(m.GetTriangle(parts[j][0]).a))) > 0.5)
                        return true;
                return false;
            }

            static bool MostlyNegative(DMesh3 m, List<int> part, AxisAlignedBox3d box, ResultCheck.WindingNumber file)
            {
                var rng = new Random(31337);
                int inside = 0, negative = 0;
                for (int i = 0; i < Samples; ++i) {
                    // (in the box, and in turn half way through the part from a point of its surface: a thin part fills little of its box)
                    Vector3d p = i % 2 == 0
                        ? new Vector3d(box.Min.x + rng.NextDouble() * box.Width, box.Min.y + rng.NextDouble() * box.Height, box.Min.z + rng.NextDouble() * box.Depth)
                        : HalfWayThrough(m, part, rng);
                    if (Math.Abs(WindingOf(m, part, p)) < 0.5)
                        continue;
                    inside++;
                    if (file.At(p) < -0.5)
                        negative++;
                }
                return 2 * negative > inside;
            }

            // from a point of the surface against the way out, half way to the next triangle (the part is inside out, so the normals point inward)
            static Vector3d HalfWayThrough(DMesh3 m, List<int> part, Random rng)
            {
                int from = part[rng.Next(part.Count)];
                Index3i i = m.GetTriangle(from);
                double a = rng.NextDouble(), b = rng.NextDouble();
                if (a + b > 1) {
                    a = 1 - a;
                    b = 1 - b;
                }
                Vector3d p = m.GetVertex(i.a) * (1 - a - b) + m.GetVertex(i.b) * a + m.GetVertex(i.c) * b;
                var ray = new Ray3d(p, m.GetTriNormal(from));
                double nearest = double.MaxValue;
                foreach (int t in part) {
                    Index3i j = m.GetTriangle(t);
                    Vector3d u = m.GetVertex(j.a), v = m.GetVertex(j.b), w = m.GetVertex(j.c);
                    if (t != from && IntrRay3Triangle3.Intersects(ref ray, ref u, ref v, ref w, out double d) && d > 0 && d < nearest)
                        nearest = d;
                }
                return nearest < double.MaxValue ? ray.PointAt(0.5 * nearest) : p;
            }

            static double WindingOf(DMesh3 m, List<int> part, Vector3d p)
            {
                double w = 0;
                foreach (int t in part) {
                    Index3i i = m.GetTriangle(t);
                    w += MathUtil.TriSolidAngle(m.GetVertex(i.a), m.GetVertex(i.b), m.GetVertex(i.c), ref p);
                }
                return w / (4 * Math.PI);
            }
        }
    }
}
