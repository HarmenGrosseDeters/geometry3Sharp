using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// The hollow-space report of <see cref="MeshRobustRepair"/> (#3248): the shells of the input that lie inside its solid and whose inside the result fills.
    /// A shell (a connected component, closed or with holes) is judged at sampled points of its box that it encloses and that lie in the solid without it. Where the
    /// shell runs against the solid the winding number of all is 0: a hollow space. Where it runs the same way it is 2: a wall with the wrong orientation, or a body
    /// modelled inside another, which the input does not say. Points where a winding number does not decide (between 1/4 and 3/4 off a whole number of shells, near a
    /// hole of the input) do not count. A gap too thin for random points of its box is judged at points halfway between its two sides. A shell of which more than a
    /// fifth lies outside the others is a part that overlaps them, not one inside. Under a hole of the body around a wall that runs inward the winding number is between: such
    /// a wall is only counted (Counts.UnderHole). WithWalls puts the walls of the filled ones back. Deterministic (fixed seed per shell, no sum across threads).
    /// </summary>
    internal static class MeshRobustRepairHollows
    {
        internal const int MaxShells = 1000;
        const int Points = 32, MinPoints = 8, Tries = 2048, MoreTries = 16384;

        /// <summary> false if no component of mesh lies in the box of another, and no closed one in a shell cut into open pieces: Count is then 0 and 0. Cheap (components and boxes; a tree only for the pieces) </summary>
        public static bool HasInnerShell(DMesh3 mesh)
        {
            return mesh.TriangleCount > 0 && inner_shells(mesh, out _, out _, out _).Count > 0;
        }

        // (inOne: the first so many lie in the box of one other, the rest in a shell cut into open pieces)
        static List<int> inner_shells(DMesh3 mesh, out MeshConnectedComponents comps, out AxisAlignedBox3d[] boxes, out int inOne)
        {
            comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            boxes = new AxisAlignedBox3d[comps.Count];
            for (int i = 0; i < boxes.Length; ++i)
                boxes[i] = bounds(mesh, comps[i].Indices);
            List<int> found = inside_another(boxes);
            // (and those in a shell that is cut into open pieces, none of which has them in its box)
            List<int> inPieces = MeshPostRepairCleanup.enclosed_by_open_together(mesh, comps.Components.Select(c => c.Indices).ToList(), boxes).Except(found).ToList();
            larger_first(inPieces, boxes);
            inOne = found.Count;
            found.AddRange(inPieces);
            if (found.Count > MaxShells)
                found.RemoveRange(MaxShells, found.Count - MaxShells);
            return found;
        }

        internal static void larger_first(List<int> found, AxisAlignedBox3d[] boxes)
        {
            found.Sort((a, b) => {
                int c = MeshRobustRepairLostParts.diagonal(boxes[b]).CompareTo(MeshRobustRepairLostParts.diagonal(boxes[a]));
                return c != 0 ? c : a.CompareTo(b);
            });
        }

        /// <summary> filled: hollow spaces of the input that result fills, by its reading (welded and oriented) or as it is given (given; the reading can turn the wall of
        /// a hollow space in a body with large holes the wrong way); unclear: filled shells that run the same way as the solid around them </summary>
        public static void Count(DMesh3 reading, DMesh3 given, DMesh3 result, out int filled, out int unclear, bool parallel = true)
        {
            Counts counts = Count(reading, given, result, parallel);
            filled = counts.Filled;
            unclear = counts.Unclear;
        }

        /// <summary> Thin: those of Filled that are at most MaxThin thick against the body of the result around them </summary>
        public struct Counts
        {
            public int Filled, Thin, Unclear;
            /// <summary> true if Count (or WithWalls) stopped because of a cancel; the counts are then incomplete </summary>
            public bool Cancelled;
            /// <summary> walls that run inward under a hole of the body around them, that the result has empty, or solid with solid around it (none of Filled) </summary>
            public int UnderHole;
            /// <summary> the boxes of the shells that Thin counts; null if there are none </summary>
            public List<AxisAlignedBox3d> ThinBoxes;

            /// <summary> the shells that Unclear counts, with points to look up in the file as given; null if there are none </summary>
            public List<ShellPoints> UnclearPoints;

            /// <summary> the other shells inside of which the result is solid, with the points where it is, eg one of several walls of a hollow space that lie a little apart (each is outside of the solid by itself); null if there are none </summary>
            public List<ShellPoints> OtherFilledPoints;

            /// <summary> does Thin count a shell with this box? </summary>
            public bool HasThin(AxisAlignedBox3d bounds)
            {
                double near = 1e-6 * MeshRobustRepairLostParts.diagonal(bounds);
                return ThinBoxes != null && ThinBoxes.Exists(b => b.Min.Distance(bounds.Min) <= near && b.Max.Distance(bounds.Max) <= near);
            }
        }

        /// <summary> a filled shell that runs the same way as the solid around it: its box, and points that it encloses </summary>
        public sealed class ShellPoints
        {
            public AxisAlignedBox3d Box;
            /// <summary> the area of the shell, for one that is not counted as unclear, else 0 </summary>
            public double Area;
            public List<Vector3d> Inside = new List<Vector3d>();

            public void Scale(double s)
            {
                Box = new AxisAlignedBox3d(s * Box.Min, s * Box.Max);
                Area *= s * s;
                for (int i = 0; i < Inside.Count; ++i)
                    Inside[i] *= s;
            }
        }

        static Func<bool> latch_cancel(Func<bool> cancelF, System.Threading.CancellationToken cancellation, out Func<bool> wasCancelled)
        {
            int hit = 0;
            wasCancelled = () => System.Threading.Volatile.Read(ref hit) != 0;
            if (cancelF == null && cancellation.CanBeCanceled == false)
                return () => false;
            return () => {
                if (System.Threading.Volatile.Read(ref hit) != 0)
                    return true;
                if (cancellation.IsCancellationRequested || (cancelF != null && cancelF())) {
                    System.Threading.Volatile.Write(ref hit, 1);
                    return true;
                }
                return false;
            };
        }

        static bool is_cancelled(Func<bool> cancelF, System.Threading.CancellationToken cancellation)
        {
            return cancellation.IsCancellationRequested || (cancelF != null && cancelF());
        }

        public static Counts Count(DMesh3 reading, DMesh3 given, DMesh3 result, bool parallel = true, Func<bool> cancelF = null, System.Threading.CancellationToken cancellation = default(System.Threading.CancellationToken))
        {
            Func<bool> latched = latch_cancel(cancelF, cancellation, out Func<bool> didCancel);
            Shell[] shells = judge(reading, given, result, parallel, latched, cancellation);
            return shells == null || didCancel() ? new Counts { Cancelled = true } : count(shells);
        }

        /// <summary> tests: number of judge() calls executed on the calling thread </summary>
        [ThreadStatic] internal static int JudgeCallsOnThisThread;

        /// <summary> the volume of the hollow spaces of the input that result fills (without the thin ones, see Counts), and their number. Of a wall with an open edge about the volume, as seen from the middle of its box. Unclear: as in Counts </summary>
        internal static double FilledVolume(DMesh3 reading, DMesh3 given, DMesh3 result, out int filled, out int unclear, Func<bool> cancelF)
        {
            filled = unclear = 0;
            Func<bool> latched = latch_cancel(cancelF, default(System.Threading.CancellationToken), out Func<bool> didCancel);
            Shell[] shells = judge(reading, given, result, true, latched, default(System.Threading.CancellationToken), needProbes: false);
            if (shells == null || didCancel())
                return double.NaN;
            double volume = 0;
            foreach (Shell shell in shells) {
                if (shell.Kind == Kinds.SameFilled)
                    ++unclear;
                if (shell.Kind != Kinds.HollowFilled || shell.Thin)
                    continue;
                ++filled;
                double own = 0;
                Vector3d c = shell.Box.Center;
                foreach (int t in shell.Triangles) {
                    Index3i v = reading.GetTriangle(t);
                    own += (reading.GetVertex(v.a) - c).Dot((reading.GetVertex(v.b) - c).Cross(reading.GetVertex(v.c) - c)) / 6;
                }
                volume += Math.Min(Math.Abs(own), shell.Box.Volume);
            }
            return volume;
        }

        /// <summary> does result fill a hollow space of the input that other does not fill? One that is thin (see Counts) in result does not count </summary>
        public static bool FillsAnother(DMesh3 reading, DMesh3 given, DMesh3 result, DMesh3 other)
        {
            // (the shells are those of the reading, in the same order for both)
            Shell[] byResult = judge(reading, given, result, true, needProbes: false);
            if (Array.Exists(byResult, s => s.Kind == Kinds.HollowFilled && s.Thin == false) == false)
                return false;
            Shell[] byOther = judge(reading, given, other, true, needProbes: false);
            for (int k = 0; k < byResult.Length; ++k)
                if (byResult[k].Kind == Kinds.HollowFilled && byResult[k].Thin == false
                    && (k >= byOther.Length || byOther[k].Kind != Kinds.HollowFilled || byOther[k].Thin))
                    return true;
            return false;
        }

        static Counts count(Shell[] shells)
        {
            var counts = new Counts();
            foreach (Shell shell in shells) {
                if (shell.Kind == Kinds.HollowFilled) ++counts.Filled;
                if (shell.Kind == Kinds.HollowFilled && shell.Thin) {
                    ++counts.Thin;
                    (counts.ThinBoxes ?? (counts.ThinBoxes = new List<AxisAlignedBox3d>())).Add(shell.Box);
                }
                if (shell.Kind == Kinds.SameFilled) {
                    ++counts.Unclear;
                    (counts.UnclearPoints ?? (counts.UnclearPoints = new List<ShellPoints>())).Add(shell.Probe);
                }
                else if (shell.Probe != null)
                    (counts.OtherFilledPoints ?? (counts.OtherFilledPoints = new List<ShellPoints>())).Add(shell.Probe);
                if (shell.UnderHole) ++counts.UnderHole;
            }
            return counts;
        }

        /// <summary> a gap at rounding level (owner 2026-12-23): 1 micrometre in a body of 100 mm </summary>
        const double MaxThin = 1e-5;

        /// <summary> a shell that encloses less than this share of the result's volume, and has fewer than MinPoints points where the result is solid, is not asked further </summary>
        const double MinShell = 1e-6;

        // HollowKept: a hollow space that the result has. Apart: most of the shell's inside is solid by the shell alone, eg a body in a hollow space
        enum Kinds { None, HollowKept, HollowFilled, SameFilled, Apart }
        struct Shell
        {
            public int[] Triangles;
            public AxisAlignedBox3d Box;
            public Kinds Kind;
            public bool Outward;        // at the points of a hollow space: does the shell by itself run outward?
            public ShellPoints Probe;   // where to ask what the file as given has there: SameFilled: points inside, else those inside that the result has solid (null: none)
            public bool Thin;           // a filled hollow space: nowhere thicker than MaxThin of the body of the result around it
            public bool UnderHole;      // see Counts
        }

        internal static AxisAlignedBox3d bounds(DMesh3 m, int[] tris)
        {
            var box = AxisAlignedBox3d.Empty;
            foreach (int t in tris)
                box.Contain(m.GetTriBounds(t));
            return box;
        }

        // a tree of each component of m by itself, built when first needed (also by several threads)
        internal static Lazy<DMeshAABBTree3>[] trees_of(DMesh3 m, MeshConnectedComponents comps)
        {
            return comps.Components.Select(c => new Lazy<DMeshAABBTree3>(() => {
                var part = new DMeshAABBTree3(new DSubmesh3(m, c.Indices).SubMesh, true);
                part.FastWindingNumber(Vector3d.Zero);
                return part;
            })).ToArray();
        }

        // is p in a component other than own that runs outward (or inward) there?
        static bool lies_in_another_like(Lazy<DMeshAABBTree3>[] alone, AxisAlignedBox3d[] boxes, int own, Vector3d p, bool outward)
        {
            for (int i = 0; i < alone.Length; ++i)
                if (i != own && boxes[i].Contains(p) && (outward ? 1 : -1) * alone[i].Value.FastWindingNumber(p) > 0.5)
                    return true;
            return false;
        }

        static Shell[] judge(DMesh3 reading, DMesh3 given, DMesh3 result, bool parallel, Func<bool> cancelF = null, System.Threading.CancellationToken cancellation = default(System.Threading.CancellationToken), bool needProbes = true)
        {
            ++JudgeCallsOnThisThread;
            if (reading.TriangleCount == 0 || result.TriangleCount == 0)
                return new Shell[0];
            Func<bool> latched = latch_cancel(cancelF, cancellation, out Func<bool> didCancel);
            cancelF = latched;
            if (latched())
                return null;
            List<int> inner = inner_shells(reading, out MeshConnectedComponents comps, out AxisAlignedBox3d[] boxes, out int inOne);
            var shells = new Shell[inner.Count];
            if (inner.Count == 0)
                return shells;
            if (latched())
                return null;
            // (the winding numbers are built here: the queries below run in parallel)
            var tree = new DMeshAABBTree3(reading, true);
            tree.FastWindingNumber(Vector3d.Zero);
            if (latched())
                return null;
            DMeshAABBTree3 givenTree = tree;
            if (ReferenceEquals(given, reading) == false) {
                givenTree = new DMeshAABBTree3(given, true);
                givenTree.FastWindingNumber(Vector3d.Zero);
                if (latched())
                    return null;
            }
            Lazy<DMeshAABBTree3>[] alone = trees_of(reading, comps);
            Func<Vector3d, bool> solid = MeshRepairMetrics.SolidInside(result);
            double volume = Math.Abs(MeshMeasurements.VolumeArea(result, result.TriangleIndices(), result.GetVertex).x);
            Action<int> judge = (k) => {
                if (latched())
                    return;
                shells[k] = new Shell { Triangles = comps[inner[k]].Indices, Box = boxes[inner[k]] };
                var own = new DMeshAABBTree3(new DSubmesh3(reading, shells[k].Triangles).SubMesh, true);
                AxisAlignedBox3d box = shells[k].Box;
                var rnd = new Random(1 + 7919 * k);
                var probe = new ShellPoints { Box = box };
                var enclosed = new List<Vector3d>();
                var hollowPoints = new List<(Vector3d At, bool Outward, bool Filled)>();
                int hollow = 0, hollowFilled = 0, hollowOutward = 0, same = 0, sameFilled = 0, outside = 0, solidAsGiven = 0, underHole = 0, underHoleSolid = 0, covered = 0;
                // (the file as given has a say against a hollow space only where it has another side of the wall. Asked when first needed: most walls never do)
                int otherSide = -1;
                Func<bool> twoSides = () => {
                    if (otherSide < 0)
                        otherSide = runs_the_other_way(reading, shells[k].Triangles, givenTree) ? 1 : 0;
                    return otherSide == 1;
                };
                int around = -1;
                Func<bool> inwardAround = () => {
                    if (around < 0)
                        around = lies_in_an_inward_body(reading, shells[k].Triangles, givenTree) ? 1 : 0;
                    return around == 1;
                };
                Action<Vector3d> look = (p) => {
                    double w = own.FastWindingNumber(p);
                    if (Math.Abs(w) < 0.75)
                        return;
                    enclosed.Add(p);
                    // (each number once: on a large input they are nearly all of the time)
                    double all = tree.FastWindingNumber(p), rest = all - w, asGiven = givenTree == tree ? all : givenTree.FastWindingNumber(p);
                    bool emptyAsGiven = Math.Abs(asGiven) <= 0.25;
                    // (under a hole of the body around it the winding number of a hollow space is not near 0. The wall of one and a body stored inside out in front of an open surface have the same
                    // triangles there: only counted, whether the result has it empty or as solid)
                    if (w <= -0.75 && rest >= 0.5 && rest < 0.75 && emptyAsGiven == false && asGiven < 0.25) {
                        ++underHole;
                        if (solid(p)) ++underHoleSolid;
                    }
                    if (Math.Abs(rest) < (emptyAsGiven ? 0.5 : 0.75)) {
                        ++outside;
                        return;
                    }
                    // (what the file as given has solid is no hollow space: the weld can keep only one of two sides)
                    // (nor is a shell that runs outward there: it is a body, and the reading has turned the open pieces around it inside out. Unless the body around it is inside out
                    // in the file too: then it is a hollow space whose wall is stored twice)
                    // (a file that says solid twice where the reading says empty has a body in a body, or a wall that runs the wrong way, which the weld has turned: it does not say which)
                    bool twiceAsGiven = Math.Abs(all) <= 0.25 && Math.Abs(asGiven) >= 1.5;
                    if (twiceAsGiven == false && (emptyAsGiven || (Math.Abs(all) <= 0.25 && (asGiven < 0.5 || ((w < 0 || inwardAround()) && twoSides() == false))))) {
                        ++hollow;
                        bool filledHere = 4 * outside <= Points && solid(p);
                        if (filledHere) ++hollowFilled;
                        if (w > 0) ++hollowOutward;
                        hollowPoints.Add((p, w > 0, filledHere));
                    } else if (w * rest > 0 || (twiceAsGiven && twoSides() == false)) {
                        ++same;
                        probe.Inside.Add(p);
                        if (4 * outside <= Points && solid(p)) ++sameFilled;
                    } else if (asGiven > 0.75 && Math.Abs(asGiven - all) > 0.5 && twoSides()) {
                        // (the weld has turned a part, joined two sides that both run inward, or kept the inward one of two sides only. Where it changed nothing, another part covers the wall, #4576)
                        ++solidAsGiven;
                    } else if (asGiven > 0.75)
                        ++covered;
                };
                // (more than a quarter of Points outside: it is neither a hollow space nor a shell in the solid, whatever the result has there; twice Points outside: hollow + same stays below)
                // (covered by another part, more tries look for a rest that is hollow; more again for one that only few points hit, eg an edge)
                int tries = 0;
                for (; tries < (hollow > 0 && hollow + same + outside < MinPoints ? MoreTries : Tries) && hollow < Points && same < Points && outside < 2 * Points && (tries < 512 || hollow + same + covered > 0); ++tries) {
                    if ((tries & 31) == 0 && is_cancelled(cancelF, cancellation))
                        return;
                    look(box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth));
                }
                if (is_cancelled(cancelF, cancellation))
                    return;
                // (so small a rest says nothing where another part that runs the same way as the shell reaches into it: then that one makes it empty, eg a body in two that are stored inside out)
                if (tries > Tries && hollowPoints.RemoveAll(h => lies_in_another_like(alone, boxes, inner[k], h.At, h.Outward)) > 0) {
                    hollow = hollowPoints.Count;
                    hollowFilled = hollowPoints.Count(h => h.Filled);
                    hollowOutward = hollowPoints.Count(h => h.Outward);
                }
                // (a gap much thinner than its box: random points miss it. Not where they lie in a solid of the file as given)
                if (hollow < MinPoints && same < MinPoints && outside < MinPoints && solidAsGiven < MinPoints) {
                    hollow = hollowFilled = hollowOutward = same = sameFilled = outside = underHole = underHoleSolid = 0;
                    probe.Inside.Clear();
                    foreach (Vector3d p in halfway(own)) {
                        if (is_cancelled(cancelF, cancellation))
                            return;
                        look(p);
                    }
                }
                if (is_cancelled(cancelF, cancellation))
                    return;
                shells[k].Outward = 2 * hollowOutward > hollow;
                // (one in several pieces that reaches out of them is a part that crosses them)
                if (k >= inOne && (outside > 0 || reaches_out(own, tree)))
                    return;
                if (hollow >= MinPoints && 4 * outside <= hollow && solidAsGiven <= hollow)
                    shells[k].Kind = 2 * hollowFilled > hollow ? Kinds.HollowFilled : Kinds.HollowKept;
                else if (same >= MinPoints && 4 * outside <= same && 2 * sameFilled > same) {
                    shells[k].Kind = Kinds.SameFilled;
                    shells[k].Probe = probe;
                }
                else if (outside >= MinPoints && hollow + same < outside)
                    shells[k].Kind = Kinds.Apart;
                // (of every other shell too, whatever kind it is or gets below: several walls of a hollow space that lie a little apart are none of these kinds)
                if (needProbes && shells[k].Kind != Kinds.SameFilled) {
                    var filled = new ShellPoints { Box = box };
                    filled.Inside.AddRange(enclosed.FindAll(p => solid(p)));
                    // (a body that nearly fills a hollow space leaves a gap at the wall: the random points miss it, those just inside the wall do not. A speck, as real files have them, does not matter)
                    Vector2d size = MeshMeasurements.VolumeArea(own.Mesh, own.Mesh.TriangleIndices(), own.Mesh.GetVertex);
                    if (filled.Inside.Count < MinPoints) {
                        if (Math.Abs(size.x) < MinShell * volume)
                            filled.Inside.Clear();
                        else
                            filled.Inside.AddRange(at_the_wall(own.Mesh).Where(p => Math.Abs(own.FastWindingNumber(p)) >= 0.75 && solid(p)));
                    }
                    if (filled.Inside.Count > 0) {
                        filled.Area = size.y;
                        shells[k].Probe = filled;
                    }
                }
                // (a solid that stands free in the result is a body)
                shells[k].UnderHole = underHole >= MinPoints && shells[k].Kind != Kinds.HollowFilled && (2 * underHoleSolid <= underHole || in_solid(own.Mesh, solid));
            };
            if (parallel)
                gParallel.ForEach(Interval1i.Range(inner.Count), judge);
            else
                gParallel.ForEach_Sequential(Interval1i.Range(inner.Count), judge);
            if (didCancel() || latched())
                return null;
            // (serial: the filter is a state of the tree)
            var component = new int[reading.MaxTriangleID];
            for (int i = 0; i < comps.Count; ++i)
                foreach (int t in comps[i].Indices)
                    component[t] = i;
            for (int k = 0; k < shells.Length; ++k) {
                if (latched())
                    return null;
                if ((shells[k].Kind == Kinds.HollowFilled || shells[k].Kind == Kinds.HollowKept) && (lies_on_others(tree, component, shells[k]) || (shells[k].Outward && in_an_inward_shell(reading, shells, k))))
                    shells[k].Kind = Kinds.None;
            }
            if (didCancel() || latched())
                return null;
            mark_thin(shells, reading, result);
            return didCancel() || latched() ? null : shells;
        }

        // does more than a hundredth of the shell (which runs inward) lie outside the other shells? The points in its box can miss a corner
        static bool reaches_out(DMeshAABBTree3 shell, DMeshAABBTree3 tree)
        {
            DMesh3 m = shell.Mesh;
            double all = 0, outside = 0;
            foreach (var (area, p) in MeshPostRepairCleanup.spread_points(m, m.TriangleIndices().ToArray(), true, 1e-4 * MeshRobustRepairLostParts.diagonal(m.CachedBounds))) {
                all += area;
                double w = shell.FastWindingNumber(p);
                if (w < -0.5 && Math.Abs(tree.FastWindingNumber(p) - w) < 0.5)
                    outside += area;
            }
            return outside > 0.01 * all;
        }

        // is the result solid all around the shell (which runs inward): just outside it, at up to 2 * Points of its triangles, nine of ten?
        static bool in_solid(DMesh3 shell, Func<Vector3d, bool> solid)
        {
            double off = 1e-6 * MeshRobustRepairLostParts.diagonal(shell.CachedBounds);
            int n = Math.Min(2 * Points, shell.TriangleCount), asked = 0, yes = 0;
            for (int i = 0; i < n; ++i) {
                int t = (int)((long)i * shell.TriangleCount / n);
                Vector3d normal = shell.GetTriNormal(t);
                if (normal.LengthSquared < 0.5)
                    continue;
                ++asked;
                if (solid(shell.GetTriCentroid(t) - off * normal)) ++yes;
            }
            return asked > 0 && 10 * yes >= 9 * asked;
        }

        // points close to the wall on both sides of up to 2 * Points of its triangles
        static IEnumerable<Vector3d> at_the_wall(DMesh3 shell)
        {
            double off = 1e-6 * MeshRobustRepairLostParts.diagonal(shell.CachedBounds);
            int n = Math.Min(2 * Points, shell.TriangleCount);
            for (int i = 0; i < n; ++i) {
                int t = (int)((long)i * shell.TriangleCount / n);
                Vector3d c = shell.GetTriCentroid(t), step = off * shell.GetTriNormal(t);
                yield return c - step;
                yield return c + step;
            }
        }

        static void mark_thin(Shell[] shells, DMesh3 reading, DMesh3 result)
        {
            var gaps = new ThinGaps(result);
            for (int k = 0; k < shells.Length; ++k)
                shells[k].Thin = shells[k].Kind == Kinds.HollowFilled && gaps.Contains(reading, shells[k].Triangles, out _);
        }

        /// <summary>
        /// Is the space in a shell at most MaxThin thick against the body of result that has filled it: its smallest component that encloses the space? Not against the whole mesh: a part far
        /// away would make every gap thin. Not against the component of the input: a body can be made of many small ones that overlap
        /// </summary>
        internal sealed class ThinGaps
        {
            readonly DMesh3 result;
            readonly double all;
            MeshConnectedComponents bodies;
            List<int> bySize;
            AxisAlignedBox3d[] boxes;
            DMeshAABBTree3[] trees;

            public ThinGaps(DMesh3 result)
            {
                this.result = result;
                all = MaxThin * result.CachedBounds.MaxDim;
            }

            /// <summary> triangles: the shell, triangles of mesh (joined or with their own corners) </summary>
            public bool Contains(DMesh3 mesh, IEnumerable<int> triangles, out Vector3d inside)
            {
                var own = new DMeshAABBTree3(new DSubmesh3(mesh, triangles).SubMesh, true);
                if (is_thin(own, all, out inside) == false)        // (nearly every hollow space)
                    return false;
                if (bodies == null) {
                    bodies = new MeshConnectedComponents(result);
                    bodies.FindConnectedT();
                    boxes = bodies.Components.Select(c => { AxisAlignedBox3d b = AxisAlignedBox3d.Empty; foreach (int t in c.Indices) b.Contain(result.GetTriBounds(t)); return b; }).ToArray();
                    bySize = Enumerable.Range(0, boxes.Length).OrderBy(j => boxes[j].MaxDim).ToList();
                    trees = new DMeshAABBTree3[boxes.Length];
                }
                foreach (int j in bySize) {
                    if (boxes[j].Contains(inside) == false)
                        continue;
                    trees[j] = trees[j] ?? new DMeshAABBTree3(new DSubmesh3(result, bodies[j].Indices).SubMesh, true);
                    if (trees[j].FastWindingNumber(inside) <= 0.5)
                        continue;
                    return is_thin(own, MaxThin * boxes[j].MaxDim, out _);
                }
                return false;
            }
        }

        // is the space in the shell nowhere thicker than limit? By the depth halfway to the surface opposite, at each triangle's centre and near its corners. (Not by volume over area: the
        // lobes of a shell that crosses itself cancel). inside: a point in it
        static bool is_thin(DMeshAABBTree3 shell, double limit, out Vector3d inside)
        {
            DMesh3 m = shell.Mesh;
            bool any = false;
            inside = Vector3d.Zero;
            for (int corner = -1; corner < 3; ++corner) {
                foreach (Vector3d p in halfway(shell, m.TriangleCount, corner)) {
                    if (Math.Abs(shell.FastWindingNumber(p)) < 0.75)
                        continue;
                    if (4 * MeshQueries.TriDistanceSqr(m, shell.FindNearestTriangle(p), p) > limit * limit)
                        return false;
                    inside = any ? inside : p;
                    any = true;
                }
            }
            return any;
        }

        // does the file as given have, for more than half of the area of these triangles of the reading, a triangle at the same place that runs the other way? A body that the weld has turned
        // and one that is stored with two sides have it nearly everywhere, the wall of a real hollow space with some triangles turned has it for those only. By the centroids: the other side
        // can have other diagonals. The distance is what the weld may move, a hundredth of an edge
        static bool runs_the_other_way(DMesh3 reading, int[] triangles, DMeshAABBTree3 givenTree)
        {
            DMesh3 given = givenTree.Mesh;
            double other = 0, all = 0;
            foreach (int t in triangles) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                reading.GetTriVertices(t, ref a, ref b, ref c);
                double area = MathUtil.Area(a, b, c);
                if (!(area > 0))
                    continue;
                all += area;
                Vector3d at = (a + b + c) / 3, normal = MathUtil.Normal(a, b, c);
                double near = 0.02 * Math.Sqrt(Math.Min(a.DistanceSquared(b), Math.Min(b.DistanceSquared(c), c.DistanceSquared(a))));
                bool found = false;
                givenTree.DoTraversal(new DMeshAABBTree3.TreeTraversal() {
                    NextBoxDF = (box, depth) => found == false && box.Distance(at) <= near,
                    NextTriangleF = (g) => {
                        if (found == false && given.GetTriNormal(g).Dot(normal) < -0.9)
                            found = MeshQueries.TriDistanceSqr(given, g, at) <= near * near;
                    }
                });
                if (found)
                    other += area;
            }
            return 2 * other > all;
        }

        // does the file as given have an inside-out body just outside of these triangles of the reading, a shell that runs outward? At more than half of up to 16 of them
        static bool lies_in_an_inward_body(DMesh3 reading, int[] triangles, DMeshAABBTree3 givenTree)
        {
            int n = Math.Min(16, triangles.Length), inward = 0;
            for (int i = 0; i < n; ++i) {
                int t = triangles[(int)((long)i * triangles.Length / n)];
                if (givenTree.FastWindingNumber(reading.GetTriCentroid(t) + 1e-3 * Math.Sqrt(reading.GetTriArea(t)) * reading.GetTriNormal(t)) < -0.5)
                    ++inward;
            }
            return 2 * inward > n;
        }

        // is shell k in the space of another shell? If k runs outward it is then a body in that space, also where a body around both with large holes does not reach with its winding number
        static bool in_an_inward_shell(DMesh3 m, Shell[] shells, int k)
        {
            int[] own = shells[k].Triangles;
            int n = Math.Min(16, own.Length);
            for (int j = 0; j < shells.Length; ++j) {
                if (j == k || shells[j].Box.Contains(shells[k].Box) == false)
                    continue;
                var tree = new DMeshAABBTree3(new DSubmesh3(m, shells[j].Triangles).SubMesh, true);
                int inside = 0;
                for (int i = 0; i < n; ++i)
                    if (tree.FastWindingNumber(m.GetTriCentroid(own[(int)((long)i * own.Length / n)])) < -0.75) ++inside;
                if (2 * inside > n)
                    return true;
            }
            return false;
        }

        // does the shell lie on the surface of the other components, at 7 of 10 of its triangles by area (the other side can have holes)? It is then the other side of a body stored with two sides,
        // and nothing is between the two. (component: the component of each triangle of mesh)
        static bool lies_on_others(DMeshAABBTree3 tree, int[] component, Shell shell)
        {
            int own = component[shell.Triangles[0]];
            return on_surface(tree, tree.Mesh, shell.Triangles, 1e-6 * MeshRobustRepairLostParts.diagonal(shell.Box), t => component[t] != own);
        }

        // do 7 of 10 of the triangles of m, by area, lie on the surface of tree (on the triangles that filter takes)? By the centres of up to 256
        static bool on_surface(DMeshAABBTree3 tree, DMesh3 m, int[] triangles, double near, Func<int, bool> filter)
        {
            int n = Math.Min(256, triangles.Length);
            double all = 0, on = 0;
            tree.TriangleFilterF = filter;
            for (int i = 0; i < n; ++i) {
                int t = triangles[(int)((long)i * triangles.Length / n)];
                double area = m.GetTriArea(t);
                all += area;
                if (tree.FindNearestTriangle(m.GetTriCentroid(t), near) != DMesh3.InvalidID)
                    on += area;
            }
            tree.TriangleFilterF = null;
            return on > 0.7 * all;
        }

        // points halfway between a triangle of the shell and the surface of the shell opposite it, to either side, from up to count triangles. corner: near this corner, -1: at the centre
        static IEnumerable<Vector3d> halfway(DMeshAABBTree3 shell, int count = 2 * Points, int corner = -1)
        {
            DMesh3 m = shell.Mesh;
            double none = 1e-9 * MeshRobustRepairLostParts.diagonal(m.CachedBounds);
            int n = Math.Min(count, m.TriangleCount);
            for (int i = 0; i < n; ++i) {
                int tid = (int)((long)i * m.TriangleCount / n);      // (a submesh: its ids have no gaps)
                Vector3d c = m.GetTriCentroid(tid), normal = m.GetTriNormal(tid);
                if (normal.LengthSquared < 0.5)
                    continue;
                if (corner >= 0)
                    c += 0.7 * (m.GetVertex(m.GetTriangle(tid)[corner]) - c);
                for (int side = -1; side <= 1; side += 2) {
                    var ray = new Ray3d(c, side * normal);
                    shell.TriangleFilterF = (t) => t != tid;
                    int hit = shell.FindNearestHitTriangle(ray);
                    shell.TriangleFilterF = null;
                    double gap = hit == DMesh3.InvalidID ? 0 : MeshQueries.TriangleIntersection(m, hit, ray).RayParameter;
                    if (gap > none)         // (two sides that lie on each other have nothing between them)
                        yield return c + 0.5 * gap * ray.Direction;
                }
            }
        }

        /// <summary>
        /// result with the walls of the hollow spaces of reading that it fills put back, as the input has them (a wall that is open or not clean: repaired by itself), with
        /// the bodies in them; what result has in such a hollow space goes. null if there is none, or none can be put back: a wall must lie in the solid of result and
        /// cross nothing, and the whole must be clean. Some may stay filled: see Count. counts: those of result, before anything is put back. ofAWall: the input is itself such a wall, so the
        /// repairs of its walls put back none
        /// </summary>
        public static DMesh3 WithWalls(DMesh3 reading, DMesh3 given, DMesh3 result, bool checkSelfIntersections, Func<bool> cancelF, MeshRobustRepairResolves keep = null)
        {
            return WithWalls(reading, given, result, checkSelfIntersections, cancelF, out _, keep: keep);
        }
        public static DMesh3 WithWalls(DMesh3 reading, DMesh3 given, DMesh3 result, bool checkSelfIntersections, Func<bool> cancelF, out Counts counts, bool ofAWall = false, MeshRobustRepairResolves keep = null, bool closedOnly = false, System.Threading.CancellationToken cancellation = default(System.Threading.CancellationToken))
        {
            return WithWalls(reading, given, result, checkSelfIntersections, cancelF, out counts, ofAWall, keep, closedOnly, cancellation, out _);
        }
        public static DMesh3 WithWalls(DMesh3 reading, DMesh3 given, DMesh3 result, bool checkSelfIntersections, Func<bool> cancelF, out Counts counts, bool ofAWall, MeshRobustRepairResolves keep, bool closedOnly, System.Threading.CancellationToken cancellation, out bool cancelled, bool needProbes = true)
        {
            cancelled = false;
            Func<bool> latched = latch_cancel(cancelF, cancellation, out Func<bool> didCancel);
            Shell[] shells = judge(reading, given, result, true, latched, cancellation, needProbes);
            if (shells == null || didCancel()) {
                counts = new Counts { Cancelled = true };
                cancelled = true;
                return null;
            }
            counts = count(shells);
            var filled = new List<Shell>();
            foreach (Shell s in shells)
                if (s.Kind == Kinds.HollowFilled && (closedOnly == false || is_closed(reading, s.Triangles)))
                    filled.Add(s);
            if (filled.Count == 0)
                return null;
            if (latched()) {
                counts.Cancelled = true;
                cancelled = true;
                return null;
            }
            // (KeepExactOnLoss asks for the walls of the fallback's result once per refused result, and the end of the repair for those of the one that stands)
            DMesh3 back = keep == null || keep.KeepsPutBack == false || closedOnly ? put_walls_back(reading, result, shells, filled, checkSelfIntersections, latched, cancellation, ofAWall, keep)
                : keep.PutBack(new[] { reading, given, result }, checkSelfIntersections, ofAWall, latched, () => put_walls_back(reading, result, shells, filled, checkSelfIntersections, latched, cancellation, ofAWall, keep));
            if (didCancel() || latched()) {
                counts.Cancelled = true;
                cancelled = true;
                return null;
            }
            return back;
        }
        static bool is_closed(DMesh3 m, int[] triangles)
        {
            return Array.TrueForAll(triangles, t => {
                Index3i e = m.GetTriEdges(t);
                return m.IsBoundaryEdge(e.a) == false && m.IsBoundaryEdge(e.b) == false && m.IsBoundaryEdge(e.c) == false;
            });
        }
        // the result with the walls of the filled spaces, those that fit; null: none does
        static DMesh3 put_walls_back(DMesh3 reading, DMesh3 result, Shell[] shells, List<Shell> filled, bool checkSelfIntersections, Func<bool> cancelF, System.Threading.CancellationToken cancellation, bool ofAWall, MeshRobustRepairResolves keep)
        {
            var walls = new List<DMesh3>();
            var wallOf = new Dictionary<DMesh3, int[]>();
            foreach (Shell s in filled) {
                if (is_cancelled(cancelF, cancellation))
                    return null;
                DMesh3 wall = closed_outward(reading, s.Triangles, cancelF, cancellation, ofAWall, keep);
                if (wall == null)
                    continue;
                walls.Add(wall);
                wallOf[wall] = s.Triangles;
            }
            if (is_cancelled(cancelF, cancellation))
                return null;
            // (what is solid in the spaces: the result without the walls' solids would lose it)
            List<Inside> insides = solids_in(reading, shells, walls, wallOf);
            if (is_cancelled(cancelF, cancellation))
                return null;
            // (a wall with a pillar from floor to ceiling in it, or with a body that is there twice or crosses another: put_back takes only bodies that lie apart)
            var through = new HashSet<DMesh3>();
            foreach (Inside s in insides)
                if (s.Apart == false)
                    through.Add(s.Wall);
            // (all at once, else in halves: one that does not fit does not cost the others. A try that loses a body in the spaces is none)
            DMesh3 all = null;
            var done = new HashSet<DMesh3>();
            int tries = MaxTries;
            Func<List<DMesh3>, Func<List<DMesh3>, DMesh3>, bool> take = (group, with) => {
                if (is_cancelled(cancelF, cancellation))
                    return false;
                DMesh3 next = group.Count > 0 && tries-- > 0 ? with(group) : null;
                if (is_cancelled(cancelF, cancellation) || next == null || keeps(next, insides, group) == false)
                    return false;
                all = next;
                done.UnionWith(group);
                // (the result has these now: a wall around them that is cut out later keeps them)
                for (int k = 0; k < shells.Length; ++k)
                    if (group.Exists(wall => wallOf[wall][0] == shells[k].Triangles[0]))
                        shells[k].Kind = Kinds.HollowKept;
                return true;
            };
            Action<List<DMesh3>, Func<List<DMesh3>, DMesh3>> put = null;
            put = (group, with) => {
                if (is_cancelled(cancelF, cancellation) || take(group, with) || group.Count < 2 || is_cancelled(cancelF, cancellation))
                    return;
                put(group.GetRange(0, group.Count / 2), with);
                put(group.GetRange(group.Count / 2, group.Count - group.Count / 2), with);
            };
            Func<List<DMesh3>, DMesh3> fitted = (group) => put_back(reading, shells, all ?? result, group, true, checkSelfIntersections, cancelF, cancellation, ofAWall, keep);
            List<DMesh3> plain = walls.FindAll(wall => through.Contains(wall) == false);
            if (plain.Count > 0 && take(plain, fitted) == false && is_cancelled(cancelF, cancellation) == false) {
                // (a wall that meets the surface around it in the input too, eg the bottom of a dent in the plane of the face: cut out exactly)
                var meets = new HashSet<int>();
                List<Index2i> readingPairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(reading, int.MaxValue, cancellation, cancelF, out bool siCancelled);
                if (siCancelled || is_cancelled(cancelF, cancellation))
                    return null;
                foreach (Index2i pair in readingPairs) {
                    meets.Add(pair.a);
                    meets.Add(pair.b);
                }
                List<DMesh3> meeting = plain.FindAll(wall => Array.Exists(wallOf[wall], meets.Contains));
                if (meeting.Count == 0 && plain.Count > 1) {
                    put(plain.GetRange(0, plain.Count / 2), fitted);
                    put(plain.GetRange(plain.Count / 2, plain.Count - plain.Count / 2), fitted);
                } else if (meeting.Count > 0) {
                    put(plain.FindAll(wall => meeting.Contains(wall) == false), fitted);
                    put(meeting, (group) => cut_out(reading, shells, all ?? result, group, new List<int[]>(), checkSelfIntersections, cancelF, cancellation, ofAWall, keep));
                    // (it may meet only what is not in the result)
                    if (plain.Count > 1)
                        put(meeting.FindAll(wall => done.Contains(wall) == false), fitted);
                }
            }
            if (is_cancelled(cancelF, cancellation))
                return null;
            // (those with solids of their own, if the walls alone fit: cut out with the solids put in)
            put(walls.FindAll(wall => done.Contains(wall) == false && insides.Exists(s => s.Wall == wall)), (group) => {
                var parts = new List<int[]>();
                foreach (Inside s in insides)
                    if (s.Apart == false && group.Contains(s.Wall) && parts.Contains(s.Triangles) == false)
                        parts.Add(s.Triangles);
                return put_back(reading, shells, all ?? result, group, false, checkSelfIntersections, cancelF, cancellation, ofAWall, keep) == null ? null
                    : cut_out(reading, shells, all ?? result, group, parts, checkSelfIntersections, cancelF, cancellation, ofAWall, keep);
            });
            // (those left that touch another part of the input at a point or along edges. Not a torn wall: what closes it can be another shape than the space)
            List<DMesh3> left = is_cancelled(cancelF, cancellation) ? new List<DMesh3>() : plain.FindAll(wall => done.Contains(wall) == false && is_closed(reading, wallOf[wall]));
            if (left.Count > 0)
                put(touching_walls(reading, left, wallOf), (group) => cut_out(reading, shells, all ?? result, group, new List<int[]>(), checkSelfIntersections, cancelF, cancellation, ofAWall, keep, true));
            return is_cancelled(cancelF, cancellation) ? null : all;
        }
        const int MaxTries = 128;

        // a component of the input that is solid (outward) in the space of a wall, at Points. Apart: a body that touches nothing (Kinds.Apart); else it reaches out of the space, is there twice or
        // crosses another
        sealed class Inside
        {
            public DMesh3 Wall;
            public int[] Triangles;
            public bool Apart, InSpace;     // InSpace: a shell with all of its surface in the space
            public List<Vector3d> Points;
        }

        // is result solid where the solids in the spaces of these walls are? By the majority of the points of each
        static bool keeps(DMesh3 result, List<Inside> insides, List<DMesh3> walls)
        {
            var of = new HashSet<DMesh3>(walls);
            List<Inside> asked = insides.FindAll(s => of.Contains(s.Wall));
            if (asked.Count == 0)
                return true;
            Func<Vector3d, bool> solid = MeshRepairMetrics.SolidInside(result);
            var lost = new bool[asked.Count];
            gParallel.ForEach(Interval1i.Range(asked.Count), (k) => {
                int n = 0;
                foreach (Vector3d p in asked[k].Points)
                    if (solid(p)) ++n;
                lost[k] = 2 * n <= asked[k].Points.Count;
            });
            return Array.IndexOf(lost, true) < 0;
        }

        // What the file says at a point, asked of each component by itself, so that doubled bodies, the two sides of one, and bodies that cross do not cancel each
        // other. Surely empty: a wall that runs inward encloses the point, and every outward component that encloses it also encloses that wall and does not lie on
        // it. Everything else that an outward component encloses is solid: in doubt nothing is taken away. Several threads can ask it
        sealed class Material
        {
            public readonly DMesh3 Mesh;
            public readonly MeshConnectedComponents Comps;
            public readonly AxisAlignedBox3d[] Boxes;
            readonly Part[] parts;      // null for a component that is not asked for
            readonly DMeshAABBTree3 readingTree;
            readonly ConcurrentDictionary<Index2i, bool> contains = new ConcurrentDictionary<Index2i, bool>(), on = new ConcurrentDictionary<Index2i, bool>();
            sealed class Part
            {
                public DMeshAABBTree3 Tree;
                public int[] Side;      // see Triangles
                public bool Turned;     // see Number
            }

            // spaces: the boxes in which it is asked
            public Material(DMesh3 mesh, List<AxisAlignedBox3d> spaces)
            {
                Mesh = mesh;
                Comps = new MeshConnectedComponents(mesh);
                Comps.FindConnectedT();
                parts = new Part[Comps.Count];
                readingTree = with_winding(mesh);
                Boxes = new AxisAlignedBox3d[Comps.Count];
                for (int i = 0; i < Boxes.Length; ++i) {
                    Boxes[i] = AxisAlignedBox3d.Empty;
                    foreach (int t in Comps[i].Indices)
                        Boxes[i].Contain(mesh.GetTriBounds(t));
                }
                // (all here, not when first asked: a build can be parallel by itself, so it must not run in a lock)
                gParallel.ForEach(Interval1i.Range(parts.Length), (i) => {
                    if (spaces.Exists(b => b.Intersects(Boxes[i])))
                        parts[i] = part(i);
                });
            }

            public DMeshAABBTree3 Tree(int i) { return parts[i].Tree; }

            // does a part of component i run inward with nothing solid around it?
            public bool Turned(int i) { return parts[i].Turned; }

            // the winding number of component i at p. The weld can turn a part of a shell the wrong way round, eg one of two bodies that touch: where a component runs inward and nothing
            // around it is solid (the reading is negative), it is no wall and counts as outward. So does a body that is inside out in the file
            public double Number(int i, Vector3d p)
            {
                double w = Tree(i).FastWindingNumber(p);
                return w < 0 && parts[i].Turned ? -w : w;
            }

            Part part(int i)
            {
                var part = new Part();
                part.Tree = with_winding(side(i, out part.Side));
                // (by the majority of up to Points random points)
                AxisAlignedBox3d box = Boxes[i];
                var rnd = new Random(1);
                int inward = 0, negative = 0;
                for (int k = 0; k < 512 && inward < Points; ++k) {
                    var p = box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
                    if (part.Tree.FastWindingNumber(p) > -0.75)
                        continue;
                    ++inward;
                    if (readingTree.FastWindingNumber(p) <= -0.5) ++negative;
                }
                part.Turned = 2 * negative > inward;
                return part;
            }

            // (the winding numbers are built here: the queries run in parallel)
            static DMeshAABBTree3 with_winding(DMesh3 m)
            {
                var tree = new DMeshAABBTree3(m, true);
                tree.FastWindingNumber(Vector3d.Zero);
                return tree;
            }

            // the triangles of component i; of a body stored with two sides that the weld has joined, those of one side
            public int[] Triangles(int i)
            {
                return parts[i].Side ?? Comps[i].Indices;
            }

            // component i as a mesh. Two sides that are joined enclose nothing by their winding number: then each triangle is taken once, all the same way round and outward
            DMesh3 side(int i, out int[] own)
            {
                own = null;
                int[] triangles = Comps[i].Indices;
                var once = new List<int>();
                var one = DMesh3.WithoutNormals();
                var ids = new Dictionary<Vector3d, int>();
                Func<int, int> at = (vid) => {
                    Vector3d p = Mesh.GetVertex(vid);
                    return ids.TryGetValue(p, out int id) ? id : ids[p] = one.AppendVertex(p);
                };
                var seen = new HashSet<(Vector3d, Vector3d, Vector3d)>();
                foreach (int t in triangles) {
                    Index3i tv = Mesh.GetTriangle(t);
                    var v = new[] { Mesh.GetVertex(tv.a), Mesh.GetVertex(tv.b), Mesh.GetVertex(tv.c) };
                    Array.Sort(v, compare);
                    if (seen.Add((v[0], v[1], v[2]))) {
                        once.Add(t);
                        one.AppendTriangle(at(tv.a), at(tv.b), at(tv.c));
                    }
                }
                if (once.Count < 4 || once.Count > 0.7 * triangles.Length)
                    return new DSubmesh3(Mesh, triangles).SubMesh;
                own = once.ToArray();
                new MeshRepairOrientation(one).OrientComponents();
                if (MeshMeasurements.VolumeArea(one, one.TriangleIndices(), one.GetVertex).x < 0)
                    one.ReverseOrientation();
                return one;
            }

            // does component i enclose component k (and not lie on it)?
            public bool Contains(int i, int k)
            {
                return contains.GetOrAdd(new Index2i(i, k), _ => Boxes[i].Contains(Boxes[k]) && lies_in(Tree(i), Mesh, Comps[k].Indices) && LiesOn(k, i) == false);
            }

            // does component k lie on the surface of component i?
            public bool LiesOn(int k, int i)
            {
                return on.GetOrAdd(new Index2i(k, i), _ => Boxes[i].Intersects(Boxes[k]) && on_surface(Tree(i), Mesh, Comps[k].Indices, 1e-6 * MeshRobustRepairLostParts.diagonal(Boxes[k]), null));
            }

            // among: the components whose box can contain p. outward: those that run outward and enclose p
            public bool Solid(Vector3d p, List<int> among, List<int> outward)
            {
                outward.Clear();
                var inward = new List<int>();
                foreach (int i in among) {
                    if (Boxes[i].Contains(p) == false)
                        continue;
                    double w = Number(i, p);
                    if (w >= 0.75) outward.Add(i);
                    if (w <= -0.75) inward.Add(i);
                }
                return outward.Count > 0 && (inward.Exists(k => outward.TrueForAll(i => Contains(i, k))) == false);
            }
        }

        // the solids in the spaces of the walls, except a body around one. wallOf: the walls' own triangles. Sets the kind of the bodies that lie apart in shells
        static List<Inside> solids_in(DMesh3 m, Shell[] shells, List<DMesh3> walls, Dictionary<DMesh3, int[]> wallOf)
        {
            var file = new Material(m, walls.ConvertAll(wall => wall.CachedBounds));
            var componentOf = new Dictionary<int, int>();
            for (int i = 0; i < file.Boxes.Length; ++i)
                componentOf[file.Comps[i].Indices[0]] = i;
            var shellOf = new Dictionary<int, int>();
            for (int k = 0; k < shells.Length; ++k)
                shellOf[shells[k].Triangles[0]] = k;
            var whole = new DMeshAABBTree3(m, true);
            // (each wall by itself, into its own list)
            var of = new List<Inside>[walls.Count];
            gParallel.ForEach(Interval1i.Range(walls.Count), (w) => {
                of[w] = solids_in(file, whole, walls[w], componentOf[wallOf[walls[w]][0]], shellOf);
            });
            var found = new List<Inside>();
            foreach (List<Inside> inside in of)
                foreach (Inside s in inside) {
                    // (put_back takes the ones apart, the cut gets the others as parts)
                    if (s.InSpace)
                        shells[shellOf[s.Triangles[0]]].Kind = s.Apart ? Kinds.Apart : Kinds.None;
                    found.Add(s);
                }
            return found;
        }

        // own: the component of the wall
        static List<Inside> solids_in(Material file, DMeshAABBTree3 whole, DMesh3 wall, int own, Dictionary<int, int> shellOf)
        {
            var found = new List<Inside>();
            DMesh3 m = file.Mesh;
            AxisAlignedBox3d box = wall.CachedBounds;
            var near = new List<int>();
            for (int i = 0; i < file.Boxes.Length; ++i)
                if (file.Boxes[i].Intersects(box))
                    near.Add(i);
            if (near.TrueForAll(i => i == own))
                return found;
            var space = new DMeshAABBTree3(wall, true);
            int[] wallTriangles = System.Linq.Enumerable.ToArray(wall.TriangleIndices());
            var outward = new List<int>();
            foreach (int i in near) {
                if (i == own)
                    continue;
                // (a body around the space, which would fill it: the space is empty of it only by the wall. One that the wall runs through covers a part of the space, eg all but an edge, #4576.
                // If holes make its winding number small at the wall: none of its surface is in the space)
                int[] triangles = file.Triangles(i);
                if (lies_in(file.Tree(i), wall, wallTriangles)) {
                    List<Vector3d> covered = file.Tree(i).TestIntersection(space) ? covered_by(file, i, whole, space) : null;
                    if (covered != null && covered.Count > 0)
                        found.Add(new Inside { Wall = wall, Triangles = triangles, Points = covered });
                    continue;
                }
                if (space.FastWindingNumber(m.GetTriCentroid(file.Comps[i].Indices[0])) < 0.5 && file.Tree(i).TestIntersection(space) == false)
                    continue;
                AxisAlignedBox3d common = file.Boxes[i].Intersect(box);
                List<int> among = near.FindAll(k => file.Boxes[k].Intersects(common));
                var rnd = new Random(1);
                List<Vector3d> points = below_surface(whole, triangles), filled = new List<Vector3d>();
                for (int k = 0; k < 512; ++k)
                    points.Add(common.Min + new Vector3d(rnd.NextDouble() * common.Width, rnd.NextDouble() * common.Height, rnd.NextDouble() * common.Depth));
                // (no other body can be there: then the points only have to say whether a result keeps this one)
                bool alone = among.TrueForAll(k => k == i || k == own || file.Contains(k, i)), apart = true;
                foreach (Vector3d p in points) {
                    if (alone && filled.Count == 2 * Points)
                        break;
                    if (common.Contains(p) && file.Number(i, p) >= 0.75 && space.FastWindingNumber(p) >= 0.75 && file.Solid(p, among, outward)) {
                        filled.Add(p);
                        // (no other body there, except one around this one)
                        apart &= outward.TrueForAll(o => o == i || file.Contains(o, i));
                    }
                }
                if (filled.Count == 0)
                    continue;
                bool inSpace = lies_in(space, m, triangles) && shellOf.ContainsKey(triangles[0]);
                apart &= inSpace && triangles.Length == file.Comps[i].Indices.Length;
                // (what the weld has turned is asked for by itself, else the other part could answer for it. Such a shell has to be repaired first: put_back takes it as it is)
                Predicate<Vector3d> turned = p => file.Turned(i) && file.Tree(i).FastWindingNumber(p) < 0;
                apart &= filled.Exists(turned) == false;
                foreach (List<Vector3d> part in new[] { filled.FindAll(p => turned(p) == false), filled.FindAll(turned) })
                    if (part.Count > 0)
                        found.Add(new Inside { Wall = wall, Triangles = triangles, Points = part, Apart = apart, InSpace = inSpace });
            }
            return found;
        }

        // points of the space in component i, whose surface meets the wall. None if one of them is empty in the file: then the space is hollow in i, too
        static List<Vector3d> covered_by(Material file, int i, DMeshAABBTree3 whole, DMeshAABBTree3 space)
        {
            var covered = new List<Vector3d>();
            AxisAlignedBox3d common = file.Boxes[i].Intersect(space.Bounds);
            var rnd = new Random(1);
            for (int k = 0; k < 512; ++k) {
                Vector3d p = common.Min + new Vector3d(rnd.NextDouble() * common.Width, rnd.NextDouble() * common.Height, rnd.NextDouble() * common.Depth);
                if (space.FastWindingNumber(p) < 0.75 || file.Number(i, p) < 0.75)
                    continue;
                // (halfway: where the space is hollow in i the file reads 0, in its solid 1; beside a hole somewhat less)
                if (whole.FastWindingNumber(p) < 0.5)
                    return new List<Vector3d>();
                covered.Add(p);
            }
            return covered;
        }

        // points in the material behind up to 2 * Points of these triangles of tree's mesh: halfway to the next surface of the whole, so that a thin wall gets points too
        static List<Vector3d> below_surface(DMeshAABBTree3 tree, int[] triangles)
        {
            var points = new List<Vector3d>();
            DMesh3 m = tree.Mesh;
            double off = 1e-7 * MeshRobustRepairLostParts.diagonal(tree.Bounds);
            int n = Math.Min(2 * Points, triangles.Length);
            for (int i = 0; i < n; ++i) {
                int tid = triangles[(int)((long)i * triangles.Length / n)];
                Vector3d normal = m.GetTriNormal(tid);
                if (normal.LengthSquared < 0.5)
                    continue;
                // (started a little behind the triangle: another one can lie on it)
                var ray = new Ray3d(m.GetTriCentroid(tid) - off * normal, -normal);
                int hit = tree.FindNearestHitTriangle(ray);
                if (hit != DMesh3.InvalidID)
                    points.Add(ray.Origin + 0.5 * MeshQueries.TriangleIntersection(m, hit, ray).RayParameter * ray.Direction);
            }
            return points;
        }

        // the component of m as a clean closed mesh that faces outward; null if it has none
        static DMesh3 closed_outward(DMesh3 m, int[] triangles, Func<bool> cancelF, System.Threading.CancellationToken cancellation, bool ofAWall, MeshRobustRepairResolves keep)
        {
            if (is_cancelled(cancelF, cancellation))
                return null;
            DMesh3 part = new DSubmesh3(m, triangles).SubMesh;
            if (MeshMeasurements.VolumeArea(part, part.TriangleIndices(), part.GetVertex).x < 0)
                part.ReverseOrientation();
            if (part.IsClosed() && MeshRobustRepair.NotCleanReasonCancellable(part, true, cancelF, cancellation) == "")
                return part;
            if (is_cancelled(cancelF, cancellation))
                return null;
            // (with its loose pieces: they are the wall where the component has a hole, which would be closed by a guess)
            // (the same wall is asked for in every try to put it back, and for every result that is judged)
            DMesh3 wall = with_loose_pieces(m, triangles);
            return keep == null ? repaired(wall, cancelF, cancellation, ofAWall) : keep.Closed(wall, ofAWall, cancelF, (w, cf, o) => repaired(w, cf, cancellation, o));
        }

        internal static DMesh3 repaired(DMesh3 part, Func<bool> cancelF, bool ofAWall)
        {
            return repaired(part, cancelF, default(System.Threading.CancellationToken), ofAWall);
        }

        internal static DMesh3 repaired(DMesh3 part, Func<bool> cancelF, System.Threading.CancellationToken cancellation, bool ofAWall)
        {
            // (no wrap: it lies outside the wall. A solidify keeps it within a cell, better than no hollow space. The volume of an open wall is not known within 1 %: how
            // its holes are closed is a guess, and the result is asked again whether the space is empty)
            // (it puts back the walls in the wall, but the repairs of those put back none: with its loose pieces a wall can be the whole input again, and each repair would
            // start the next one without an end, #3248)
            // (repaired returns only repair.Mesh and discards the MeshRobustRepair instance; with AlphaWrapFallback = false, RepairLostSurface = false,
            // RefuseOpenSurfaces = false and MaxLostSurfaceShare = 1, neither MarkLostSurface nor WrapInput affects Apply() or Mesh)
            var repair = new MeshRobustRepair(part) { AlphaWrapFallback = false, SolidifyResolution = 48, MinVolumeIoU = 0.9, CancelF = cancelF, Cancellation = cancellation, RepairsAWall = true, ResolveLostParts = false, NoHollowsPutBack = ofAWall, MaxLostSurfaceShare = 1, MarkLostSurface = false, WrapInput = MeshRobustRepair.InputWraps.None };
            return part.TriangleCount > 0 && repair.Apply() ? repair.Mesh : null;
        }

        // the component of m and the pieces that have an edge with it, or with another such piece, in common, as loose triangles, each once: a triangle
        // modelled twice takes the place of its neighbour in the welded input, which then lies there as a piece of its own
        static DMesh3 with_loose_pieces(DMesh3 m, int[] triangles)
        {
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            var pieces = new List<int[]>();
            foreach (var comp in comps.Components)
                if (comp.Indices[0] != triangles[0])
                    pieces.Add(comp.Indices);
            var soup = DMesh3.WithoutNormals();
            var edges = new HashSet<(Vector3d, Vector3d)>();
            var seen = new HashSet<(Vector3d, Vector3d, Vector3d)>();
            Action<int[]> add = (tris) => {
                foreach (int t in tris) {
                    Index3i tv = m.GetTriangle(t);
                    var v = new[] { m.GetVertex(tv.a), m.GetVertex(tv.b), m.GetVertex(tv.c) };
                    var sorted = (Vector3d[])v.Clone();
                    Array.Sort(sorted, compare);
                    if (seen.Add((sorted[0], sorted[1], sorted[2])))
                        soup.AppendTriangle(soup.AppendVertex(v[0]), soup.AppendVertex(v[1]), soup.AppendVertex(v[2]));
                    for (int i = 0; i < 3; ++i)
                        edges.Add(edge(v[i], v[(i + 1) % 3]));
                }
            };
            add(triangles);
            for (int left = -1; left != pieces.Count;) {
                left = pieces.Count;
                pieces.RemoveAll(piece => {
                    bool joins = Array.Exists(piece, t => {
                        Index3i tv = m.GetTriangle(t);
                        return edges.Contains(edge(m.GetVertex(tv.a), m.GetVertex(tv.b))) || edges.Contains(edge(m.GetVertex(tv.b), m.GetVertex(tv.c)))
                            || edges.Contains(edge(m.GetVertex(tv.c), m.GetVertex(tv.a)));
                    });
                    if (joins)
                        add(piece);
                    return joins;
                });
            }
            return soup;
        }
        static (Vector3d, Vector3d) edge(Vector3d a, Vector3d b)
        {
            return compare(a, b) <= 0 ? (a, b) : (b, a);
        }
        static int compare(Vector3d a, Vector3d b)
        {
            int c = a.x.CompareTo(b.x);
            if (c == 0) c = a.y.CompareTo(b.y);
            return c != 0 ? c : a.z.CompareTo(b.z);
        }

        static DMesh3 put_back(DMesh3 reading, Shell[] shells, DMesh3 result, List<DMesh3> walls, bool contentsToo, bool checkSelfIntersections, Func<bool> cancelF, System.Threading.CancellationToken cancellation, bool ofAWall, MeshRobustRepairResolves keep)
        {
            if (walls.Count == 0 || is_cancelled(cancelF, cancellation))
                return null;
            var tree = new DMeshAABBTree3(joined(walls), true);
            tree.FastWindingNumber(Vector3d.Zero);
            if (is_cancelled(cancelF, cancellation))
                return null;
            var comps = new MeshConnectedComponents(result);
            comps.FindConnectedT();
            var inWalls = new List<int[]>();
            foreach (var comp in comps.Components) {
                if (is_cancelled(cancelF, cancellation))
                    return null;
                if (lies_in(tree, result, comp.Indices))
                    inWalls.Add(comp.Indices);
            }
            // (contentsToo false: does the wall by itself fit?)
            Shell[] kept = contentsToo ? shells : new Shell[0];
            List<DMesh3> bodies = contents(tree, reading, kept, Kinds.Apart, cancelF, cancellation, ofAWall, keep), hollows = contents(tree, reading, kept, Kinds.HollowKept, cancelF, cancellation, ofAWall, keep);
            if (bodies == null || hollows == null || is_cancelled(cancelF, cancellation))
                return null;
            foreach (DMesh3 hollow in hollows)
                hollow.ReverseOrientation();
            Func<List<int[]>, List<DMesh3>, DMesh3> with_walls = (gone, outward) => {
                if (is_cancelled(cancelF, cancellation))
                    return null;
                var outer = new DMesh3(result);
                foreach (int[] triangles in gone)
                    foreach (int t in triangles)
                        if (outer.IsTriangle(t))
                            outer.RemoveTriangle(t);
                // (a wall that is not in the solid of outer is an inside-out part, or crosses it: not clean)
                DMesh3 inner = joined(outward);
                inner.ReverseOrientation();
                MeshEditor.AppendKeepingNormals(outer, inner);
                foreach (DMesh3 body in bodies)
                    MeshEditor.AppendKeepingNormals(outer, body);
                foreach (DMesh3 hollow in hollows)
                    MeshEditor.AppendKeepingNormals(outer, hollow);
                var whole = new DMesh3(outer, true);
                return MeshRobustRepair.NotCleanReasonCancellable(whole, checkSelfIntersections, cancelF, cancellation) == "" ? whole : null;
            };
            DMesh3 fits = with_walls(inWalls, walls);
            if (fits != null || is_cancelled(cancelF, cancellation))
                return is_cancelled(cancelF, cancellation) ? null : fits;
            // (result can have a wall as a body, turned outward and moved a little by the rounding: then the two cross each other, and what it was moved away from can cross the
            // wall. It is turned back where it lies)
            var moved = new List<DMesh3>(walls);
            var copies = new List<int[]>(inWalls);
            double near = MaxMoved * MeshRobustRepairLostParts.diagonal(result.CachedBounds);
            for (int i = 0; i < walls.Count; ++i) {
                if (is_cancelled(cancelF, cancellation))
                    return null;
                int[] copy = copy_of(walls[i], result, comps, near);
                if (copy == null)
                    continue;
                moved[i] = new DSubmesh3(result, copy).SubMesh;
                copies.Add(copy);
            }
            return copies.Count > inWalls.Count && is_cancelled(cancelF, cancellation) == false ? with_walls(copies, moved) : null;
        }
        // how far the rounding may move a vertex, by default (MeshRobustRepair.RoundingMaxDisplacement), as a share of the diagonal of the mesh
        const double MaxMoved = 1e-5;

        // the component of m that is the wall up to near: each lies on the other, with as many triangles (it was moved, not cut: so most others are not asked). null if there is
        // none, or more than one: with one of two turned, the other would fill the space
        static int[] copy_of(DMesh3 wall, DMesh3 m, MeshConnectedComponents comps, double near)
        {
            int[] found = null;
            DMeshAABBTree3 wallTree = null;
            foreach (var comp in comps.Components) {
                if (comp.Indices.Length != wall.TriangleCount)
                    continue;
                wallTree = wallTree ?? new DMeshAABBTree3(wall, true);
                if (Array.TrueForAll(comp.Indices, t => on_face(wallTree, m, t, near)) == false)
                    continue;
                DMesh3 part = new DSubmesh3(m, comp.Indices).SubMesh;
                var partTree = new DMeshAABBTree3(part, true);
                foreach (int t in wall.TriangleIndices())
                    if (on_face(partTree, wall, t, near) == false) {
                        part = null;
                        break;
                    }
                if (part == null)
                    continue;
                // (it runs outward: a wall that runs inward is one that the result has kept, eg around a thin body whose own wall this is)
                if (MeshMeasurements.VolumeArea(part, part.TriangleIndices(), part.GetVertex).x <= 0)
                    continue;
                if (found != null)
                    return null;
                found = comp.Indices;
            }
            return found;
        }

        /// <summary> (tests) invoked right before cut_out calls ExactMeshBoolean.Compute() </summary>
        [ThreadStatic] internal static Action<ExactMeshBoolean> CutOutBeforeBooleanTestHook;

        /// <summary> (tests) invoked right after cut_out calls ExactMeshBoolean.Compute() </summary>
        [ThreadStatic] internal static Action<ExactMeshBoolean> CutOutBooleanTestHook;

        // result without the solids of the walls, but with the bodies in them and the parts (components of reading) that go through them, by an exact boolean; null
        // if that is not clean
        static DMesh3 cut_out(DMesh3 reading, Shell[] shells, DMesh3 result, List<DMesh3> walls, List<int[]> parts, bool checkSelfIntersections, Func<bool> cancelF, System.Threading.CancellationToken cancellation, bool ofAWall, MeshRobustRepairResolves keep, bool touching = false)
        {
            if (walls.Count == 0 || is_cancelled(cancelF, cancellation))
                return null;
            DMesh3 inner = joined(walls);
            var tree = new DMeshAABBTree3(inner, true);
            tree.FastWindingNumber(Vector3d.Zero);
            if (is_cancelled(cancelF, cancellation))
                return null;
            List<DMesh3> bodies = contents(tree, reading, shells, Kinds.Apart, cancelF, cancellation, ofAWall, keep), hollows = contents(tree, reading, shells, Kinds.HollowKept, cancelF, cancellation, ofAWall, keep);
            if (bodies == null || hollows == null || is_cancelled(cancelF, cancellation))
                return null;
            foreach (int[] part in parts) {
                if (is_cancelled(cancelF, cancellation))
                    return null;
                DMesh3 body = closed_outward(reading, part, cancelF, cancellation, ofAWall, keep);
                if (body == null)
                    return null;
                bodies.Add(body);
            }
            var opened = new DMesh3(inner);
            open_faces(opened, result);
            if (is_cancelled(cancelF, cancellation))
                return null;
            // (two walls of a group are never in each other: put_back finds that not clean. So the hollow space of a body in the space is in hollows, or is cut out after this one)
            var cut = new ExactMeshBoolean(new[] { result, opened, joined(bodies), joined(hollows) }, w => (w[0] > 0 && w[1] <= 0) || w[2] > w[3]) { ReadOneSide = false, RefuseInsideOutInputs = false, SafeRounding = true, Cancellation = cancellation };
            CutOutBeforeBooleanTestHook?.Invoke(cut);
            bool computed = cut.Compute();
            CutOutBooleanTestHook?.Invoke(cut);
            return computed && is_cancelled(cancelF, cancellation) == false && cut.Result != null && cut.Result.TriangleCount > 0 ? clean(cut.Result, checkSelfIntersections, touching, cancelF, cancellation) : null;
        }

        // m if it is clean; touching: or with its touching walls taken apart, as the exact resolve does it, if it is clean then. Else null
        // (a wall that touches the surface around it, or another wall, at a point or along edges, #4098: the two cross there by the exact test)
        static DMesh3 clean(DMesh3 m, bool checkSelfIntersections, bool touching, Func<bool> cancelF, System.Threading.CancellationToken cancellation)
        {
            if (is_cancelled(cancelF, cancellation))
                return null;
            string reason = MeshRobustRepair.NotCleanReasonCancellable(m, checkSelfIntersections, cancelF, cancellation);
            if (is_cancelled(cancelF, cancellation))
                return null;
            if (reason == "" || touching == false || reason != "self-intersections")
                return reason == "" ? m : null;
            var apart = new DMesh3(m, true);
            if (is_cancelled(cancelF, cancellation))
                return null;
            MeshRobustRepair.SeparateTouchingVertices(apart, MeshRobustRepair.DefaultSeparateFraction);
            if (is_cancelled(cancelF, cancellation))
                return null;
            return MeshRobustRepair.NotCleanReasonCancellable(apart, checkSelfIntersections, cancelF, cancellation) == "" ? apart : null;
        }

        // the walls (triangles of m) with a corner at the place of a corner of another component of m
        static List<DMesh3> touching_walls(DMesh3 m, List<DMesh3> walls, Dictionary<DMesh3, int[]> wallOf)
        {
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            var partsAt = new Dictionary<Vector3d, int>();      // (-1: more than one)
            for (int i = 0; i < comps.Count; ++i) {
                foreach (int t in comps[i].Indices)
                    for (int k = 0; k < 3; ++k) {
                        Vector3d p = m.GetTriVertex(t, k);
                        partsAt[p] = partsAt.TryGetValue(p, out int other) && other != i ? -1 : i;
                    }
            }
            return walls.FindAll(wall => Array.Exists(wallOf[wall], t => {
                for (int k = 0; k < 3; ++k)
                    if (partsAt.TryGetValue(m.GetTriVertex(t, k), out int part) && part == -1)
                        return true;
                return false;
            }));
        }

        // Moves the faces of the walls (outward) that lie in the surface of result out of it, by 2^-30 of its size. In one plane up to the rounding of their
        // coordinates, they would leave films without a thickness over the opening, which overlap each other and make the cut not clean. A wall that touches the
        // surface with a corner or an edge only stays as it is
        static void open_faces(DMesh3 walls, DMesh3 result)
        {
            double size = MeshRobustRepairLostParts.diagonal(result.CachedBounds), near = size * Math.Pow(2, -36), step = size * Math.Pow(2, -30);
            var tree = new DMeshAABBTree3(result, true);
            var move = new Dictionary<int, Vector3d>();
            foreach (int t in walls.TriangleIndices()) {
                if (on_face(tree, walls, t, near) == false)
                    continue;
                Vector3d n = walls.GetTriNormal(t);
                Index3i tri = walls.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    move.TryGetValue(tri[k], out Vector3d d);
                    double missing = step - d.Dot(n);
                    move[tri[k]] = missing > 0 ? d + missing * n : d;
                }
            }
            foreach (KeyValuePair<int, Vector3d> v in move)
                walls.SetVertex(v.Key, walls.GetVertex(v.Key) + v.Value);
        }

        // do the centre and the corners of triangle t lie on tree? (by the closest points: the squared distances cancelled at 2^-26 of the size until #3898)
        static bool on_face(DMeshAABBTree3 tree, DMesh3 m, int t, double near)
        {
            Index3i tri = m.GetTriangle(t);
            for (int k = 0; k < 4; ++k) {
                tree.FindNearestTriangleByClosestPoint(k == 0 ? m.GetTriCentroid(t) : m.GetVertex(tri[k - 1]), out double distance);
                if (!(distance <= near))
                    return false;
            }
            return true;
        }

        static DMesh3 joined(List<DMesh3> parts)
        {
            var m = DMesh3.WithoutNormals();
            foreach (DMesh3 part in parts)
                MeshEditor.AppendKeepingNormals(m, part);
            return m;
        }

        // the shells of the kind in the walls (tree): the bodies (Apart), or the walls of the hollow spaces that the result had and that went with it (HollowKept),
        // outward; null if one cannot be closed
        static List<DMesh3> contents(DMeshAABBTree3 tree, DMesh3 reading, Shell[] shells, Kinds kind, Func<bool> cancelF, System.Threading.CancellationToken cancellation, bool ofAWall, MeshRobustRepairResolves keep)
        {
            var bodies = new List<DMesh3>();
            foreach (Shell s in shells) {
                if (is_cancelled(cancelF, cancellation))
                    return null;
                if (s.Kind != kind || lies_in(tree, reading, s.Triangles) == false)
                    continue;
                DMesh3 body = closed_outward(reading, s.Triangles, cancelF, cancellation, ofAWall, keep);
                if (body == null)
                    return null;
                bodies.Add(body);
            }
            return bodies;
        }

        // do the triangles lie in the solid of tree, or on its surface? At up to 256 of their centres, all of them: a part that reaches out is none of its contents
        static bool lies_in(DMeshAABBTree3 tree, DMesh3 m, int[] triangles)
        {
            int n = Math.Min(256, triangles.Length);
            double near = 1e-6 * MeshRobustRepairLostParts.diagonal(tree.Bounds);
            for (int i = 0; i < n; ++i) {
                Vector3d c = m.GetTriCentroid(triangles[(int)((long)i * triangles.Length / n)]);
                if (Math.Abs(tree.FastWindingNumber(c)) >= 0.75)
                    continue;
                tree.FindNearestTriangle(c, out double dsq);
                if (Math.Sqrt(dsq) > near)
                    return false;
            }
            return true;
        }

        // the components whose box lies in that of another (of the larger diagonal first, at most MaxShells); a sweep along x over the boxes by their minimum
        static List<int> inside_another(AxisAlignedBox3d[] boxes)
        {
            int n = boxes.Length;
            var order = new int[n];
            for (int i = 0; i < n; ++i) order[i] = i;
            // (at equal minimum the wider box first, so that every box that may contain another comes before it, or shares its minimum and maximum)
            Array.Sort(order, (a, b) => {
                int c = boxes[a].Min.x.CompareTo(boxes[b].Min.x);
                if (c == 0) c = boxes[b].Max.x.CompareTo(boxes[a].Max.x);
                return c != 0 ? c : a.CompareTo(b);
            });
            var found = new List<int>();
            var active = new List<int>();
            for (int i = 0; i < n; ++i) {
                AxisAlignedBox3d b = boxes[order[i]];
                active.RemoveAll(o => boxes[o].Max.x < b.Min.x);
                if (b.Volume > 0 && active.Exists(o => boxes[o].Contains(b)))
                    found.Add(order[i]);
                active.Add(order[i]);
            }
            larger_first(found, boxes);
            if (found.Count > MaxShells)
                found.RemoveRange(MaxShells, found.Count - MaxShells);
            return found;
        }
    }
}
