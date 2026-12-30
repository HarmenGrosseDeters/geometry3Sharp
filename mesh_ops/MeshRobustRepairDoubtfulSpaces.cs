using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // MarkLostSurface: hollow spaces of the result that the input does not clearly have (#4679, #4698)
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// MarkLostSurface: the hollow spaces of the result that the input does not clearly have; with one or more, ResultLosses has UnclearHollowSpace. Either the space could be looked into from outside
        /// and the repair closed the opening, eg an open cockpit, or a through-hole that got a lid on each rim (counted if the lid is at least SmallLossMarkShare of the input's surface). Or its wall runs outward
        /// in the input like that of a solid, and it is hollow only because most of the shell around it runs inward, though not all: which of the two is turned wrong is not known. Or more of the input's surface goes
        /// on behind a lid that the repair made: it cut the space in two and filled the other end. Or the repair made a part of the wall, and the input is solid in the middle of the space (winding number above 0.75)
        /// </summary>
        public int DoubtfulHollowSpaces { get; private set; }

        internal void mark_doubtful_spaces(DMesh3 given)
        {
            phase_timer.Restart();
            DoubtfulHollowSpaces = MeshRepairDoubtfulSpaces.Count(given, Mesh, CancelF);
            if (DoubtfulHollowSpaces > 0)
                ResultLosses |= Losses.UnclearHollowSpace;
            // (the surface of the grid step and of the wrap is new everywhere)
            if ((ResultLosses & Losses.NarrowSpace) == 0 && ResultPath != ResultPaths.Solidify && ResultPath != ResultPaths.AlphaWrap && MeshRepairDoubtfulSpaces.IsCutOff(given, Mesh, CancelF))
                ResultLosses |= Losses.NarrowSpace;
            end_phase("doubtful_spaces");
        }
    }

    /// <summary> which hollow spaces of a repaired mesh does its input not clearly have? </summary>
    internal static class MeshRepairDoubtfulSpaces
    {
        /// <summary> a triangle of the result is made by the repair where its centre is farther than this share of the diagonal from the input </summary>
        internal const double Made = 1e-4;
        /// <summary> open: at least this share of the rays from the lid outward leaves without meeting the input. A space with a crack or a small hole in both walls has less </summary>
        internal const double OpenShare = 0.01;
        /// <summary> a wall runs against the input as a whole if less than this share of its area does not </summary>
        internal const double MixedShare = 0.1;
        /// <summary> the wall goes on behind the lid: along at least this share of the lid's rim </summary>
        internal const double GoesOnShare = 0.5;
        /// <summary> the input is solid where its winding number is above this: a hole in its surface takes less than a quarter of all directions there </summary>
        const double SolidWinding = 0.75;
        const int Points = 64, Rays = 128;

        /// <summary> 0 if cancelled </summary>
        internal static int Count(DMesh3 given, DMesh3 result, Func<bool> cancelF)
        {
            var parts = new MeshConnectedComponents(result);
            parts.FindConnectedT();
            if (parts.Count < 2 || given.TriangleCount == 0)
                return 0;
            DMeshAABBTree3 tree = null, solid = null;       // (of given and of result)
            double near = Made * MeshRepairMetrics.TriangleBounds(given).DiagonalLength, least = MeshRobustRepair.SmallLossMarkShare * MeshMeasurements.AreaT(given, given.TriangleIndices());
            var volume = new double[parts.Count];
            for (int k = 0; k < volume.Length; ++k)
                volume[k] = MeshMeasurements.VolumeArea(result, parts[k].Indices, result.GetVertex).x;
            var against = new double[parts.Count];      // (of the shells: the share of the area that runs against the input, once asked for)
            for (int k = 0; k < against.Length; ++k)
                against[k] = -1;
            AxisAlignedBox3d[] box = null;
            int count = 0;
            for (int k = 0; k < parts.Count; ++k) {
                if (cancelF != null && cancelF())
                    return 0;
                // (its lid can't be larger than the whole of it)
                if (!(volume[k] < 0) || MeshMeasurements.AreaT(result, parts[k].Indices) < least)
                    continue;
                tree = tree ?? new DMeshAABBTree3(given, true);
                var lid = new List<int>();
                double turned = against_input(tree, result, parts[k].Indices, near, lid), area = MeshMeasurements.AreaT(result, lid);
                if ((area >= least && (goes_on(tree, result, lid, near, ref solid) || is_open(tree, result, lid, area))) || (lid.Count > 0 && is_solid(tree, result, parts[k].Indices))) {
                    ++count;
                    continue;
                }
                if (turned < 1 - MixedShare)
                    continue;
                box = box ?? Array.ConvertAll(parts.Components.ToArray(), c => box_of(result, c.Indices));
                int around = shell_around(result, parts, box, volume, k);
                if (around < 0)
                    continue;
                if (against[around] < 0)
                    against[around] = against_input(tree, result, parts[around].Indices, near, null);
                if (against[around] < 1 - MixedShare)
                    ++count;
            }
            return count;
        }

        // of the area of these triangles that lies on the input: the share that runs against it. made: gets those that lie farther from it
        static double against_input(DMeshAABBTree3 given, DMesh3 result, int[] triangles, double near, List<int> made)
        {
            double same = 0, turned = 0;
            foreach (int t in triangles) {
                int u = given.FindNearestTriangle(result.GetTriCentroid(t), near);
                if (u == DMesh3.InvalidID) {
                    made?.Add(t);
                    continue;
                }
                double cos = given.Mesh.GetTriNormal(u).Dot(result.GetTriNormal(t));
                if (cos > 0.9) same += result.GetTriArea(t);
                else if (cos < -0.9) turned += result.GetTriArea(t);
            }
            return turned > 0 ? turned / (same + turned) : 0;
        }

        // the smallest solid part around the hollow space k, or -1. Of several with a larger box, one can be a frame or a cage that does not enclose the space
        static int shell_around(DMesh3 result, MeshConnectedComponents parts, AxisAlignedBox3d[] box, double[] volume, int k)
        {
            var around = new List<int>();
            for (int j = 0; j < box.Length; ++j)
                if (volume[j] > 0 && box[j].Contains(box[k]))
                    around.Add(j);
            if (around.Count > 1) {
                around.Sort((i, j) => volume[i] != volume[j] ? volume[i].CompareTo(volume[j]) : i.CompareTo(j));
                Vector3d corner = result.GetTriVertex(parts[k].Indices[0], 0);
                around.RemoveRange(0, Math.Max(0, around.FindIndex(j => encloses(result, parts[j].Indices, corner))));
            }
            return around.Count > 0 ? around[0] : -1;
        }
        static bool encloses(DMesh3 mesh, int[] part, Vector3d p)
        {
            double angle = 0;
            foreach (int t in part)
                angle += MathUtil.TriSolidAngle(mesh.GetTriVertex(t, 0), mesh.GetTriVertex(t, 1), mesh.GetTriVertex(t, 2), ref p);
            return Math.Abs(angle) > 2 * Math.PI;
        }
        static AxisAlignedBox3d box_of(DMesh3 mesh, int[] triangles)
        {
            var box = AxisAlignedBox3d.Empty;
            foreach (int t in triangles)
                box.Contain(mesh.GetTriBounds(t));
            return box;
        }

        /// <summary>
        /// Did the repair close a space off in the middle, so that its other end is filled: does a new piece of surface of the result (at least SmallLossMarkShare of the input's) have more of the input's surface behind it (goes_on)?
        /// Eg a bore whose end is stored the other way round: it reads as a solid plug. Unlike those of Count the space can be open to the outside. false if cancelled
        /// </summary>
        internal static bool IsCutOff(DMesh3 given, DMesh3 result, Func<bool> cancelF)
        {
            double near = Made * MeshRepairMetrics.TriangleBounds(given).DiagonalLength, least = MeshRobustRepair.SmallLossMarkShare * MeshMeasurements.AreaT(given, given.TriangleIndices());
            bool[] same = new MeshRobustRepairLostArea.Unchanged(given, result).Of(result);
            var made = new bool[result.MaxTriangleID];
            DMeshAABBTree3 tree = null, solid = null;
            int asked = 0;
            foreach (int t in result.TriangleIndices()) {
                if (same[t])
                    continue;
                if ((asked++ & 255) == 0 && cancelF != null && cancelF())
                    return false;
                tree = tree ?? new DMeshAABBTree3(given, true);
                made[t] = tree.FindNearestTriangle(result.GetTriCentroid(t), near) == DMesh3.InvalidID;
            }
            var piece = new List<int>();
            foreach (int first in result.TriangleIndices()) {
                if (made[first] == false)
                    continue;
                piece.Clear();
                piece.Add(first);
                made[first] = false;
                double area = 0;
                for (int i = 0; i < piece.Count; ++i) {
                    area += result.GetTriArea(piece[i]);
                    Index3i beside = result.GetTriNeighbourTris(piece[i]);
                    for (int j = 0; j < 3; ++j)
                        if (beside[j] != DMesh3.InvalidID && made[beside[j]]) {
                            made[beside[j]] = false;
                            piece.Add(beside[j]);
                        }
                }
                if (area >= least && goes_on(tree, result, piece, near, ref solid))
                    return true;
            }
            return false;
        }

        // Does the input have more surface at the rim of the lid, on the side of the result's solid? Then the lid did not close a hole but cut the space off: the rest of it was read as something else, eg the end of a bore that is
        // stored the other way round as a solid plug. solid: the tree of result, built once for all lids
        static bool goes_on(DMeshAABBTree3 given, DMesh3 result, List<int> lid, double near, ref DMeshAABBTree3 solid)
        {
            var isLid = new HashSet<int>(lid);
            DMeshAABBTree3 made = solid = solid ?? new DMeshAABBTree3(result, true);
            double rim = 0, more = 0;
            foreach (int t in lid)
                for (int j = 0; j < 3; ++j) {
                    int e = result.GetTriEdge(t, j);
                    if (isLid.Contains(result.GetEdgeT(e).a) && isLid.Contains(result.GetEdgeT(e).b))
                        continue;
                    Vector3d p = result.GetEdgePoint(e, 0.5), outward = -result.GetTriNormal(t);
                    Index2i ends = result.GetEdgeV(e);
                    Vector3d along = result.GetVertex(ends.b) - result.GetVertex(ends.a);
                    double length = along.Normalize();
                    rim += length;
                    bool found = false;
                    given.DoTraversal(new DMeshAABBTree3.TreeTraversal() {
                        NextBoxDF = (b, depth) => found == false && b.DistanceSquared(p) <= near * near,
                        NextTriangleF = u => {
                            if (found || MeshQueries.TriDistanceSqr(given.Mesh, u, p) > near * near)
                                return;
                            // (a little way along the triangle, straight away from the rim and to the solid's side)
                            Vector3d normal = given.Mesh.GetTriNormal(u), into = outward - outward.Dot(normal) * normal;
                            into -= into.Dot(along) * along;
                            Vector3d q = p + 10 * near * into.Normalized;
                            found = given.FindNearestTriangle(q, near) != DMesh3.InvalidID && made.FindNearestTriangle(q, 3 * near) == DMesh3.InvalidID;
                        }
                    });
                    more += found ? length : 0;
                }
            return rim > 0 && more >= GoesOnShare * rim;
        }

        // is the middle of the hollow space solid in the input? Then the repair made it, eg between faces that it closed one by one
        static bool is_solid(DMeshAABBTree3 given, DMesh3 result, int[] wall)
        {
            int largest = wall[0];
            foreach (int t in wall)
                if (result.GetTriArea(t) > result.GetTriArea(largest))
                    largest = t;
            Vector3d from = result.GetTriCentroid(largest), into = result.GetTriNormal(largest);      // (its solid is behind it)
            double far = double.PositiveInfinity;
            foreach (int t in wall) {
                if (t == largest)
                    continue;
                var hit = new IntrRay3Triangle3(new Ray3d(from, into, true), new Triangle3d(result.GetTriVertex(t, 0), result.GetTriVertex(t, 1), result.GetTriVertex(t, 2)));
                if (hit.Find())
                    far = Math.Min(far, hit.RayParameter);
            }
            return far < double.PositiveInfinity && given.WindingNumber(from + 0.5 * far * into) > SolidWinding;
        }

        // rays from points spread evenly over the lid, to the side of the result's solid: the way out that the lid closed
        static bool is_open(DMeshAABBTree3 given, DMesh3 result, List<int> lid, double area)
        {
            int free = 0, all = 0, next = 0;
            double passed = 0;
            foreach (int t in lid) {
                double size = result.GetTriArea(t);
                passed += size;
                // (a large triangle has several of the points: each at a place of its own)
                for (; next < Points && (next + 0.5) * area / Points < passed; ++next) {
                    double u = Math.Sqrt((next * 0.7548776662466927 + 0.5) % 1), v = (next * 0.5698402909980532 + 0.5) % 1;
                    Vector3d p = result.GetTriBaryPoint(t, 1 - u, u * (1 - v), u * v), outward = -result.GetTriNormal(t);
                    for (int i = 0; i < Rays; ++i) {
                        double z = 1 - (2 * i + 1) / (double)Rays, r = Math.Sqrt(1 - z * z), turn = i * 2.399963229728653;
                        var way = new Vector3d(r * Math.Cos(turn), r * Math.Sin(turn), z);
                        if (!(way.Dot(outward) > 0.05))
                            continue;
                        ++all;
                        free += given.FindNearestHitTriangle(new Ray3d(p, way)) == DMesh3.InvalidID ? 1 : 0;
                    }
                }
            }
            return all > 0 && free >= OpenShare * all;
        }
    }
}
