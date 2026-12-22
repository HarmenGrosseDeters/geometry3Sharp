using System;
using System.Collections.Generic;
using gs;

namespace g3
{
    public partial class Remesher
    {
        /// <summary> CheckedPasses: attempts of one pass that are guarded near the crossings only; the one after them is guarded everywhere </summary>
        internal const int MaxRegionAttempts = 5;

        /// <summary>
        /// (GuardedRemesh) with PreventSelfIntersections, for a mesh without self-intersections: the passes give a mesh without self-intersections, but
        /// the operations are only guarded where a pass made some. A pass runs, then the exact test of the whole mesh; if a triangle pair crosses, the
        /// mesh and the constraints are restored and the pass is repeated with the guard on around the crossing pairs of all attempts so far (a wider
        /// region each time), and after MaxRegionAttempts of those with the guard on everywhere. Less than one operation in a thousand
        /// creates a crossing, so one test after a pass costs far less than one per operation. A connected surface cannot pass through itself or another
        /// one in part without a crossing left at its rim; whole parts can: turned inside out (RejectInvertingPasses) or to the other side of a closed
        /// part (ShellNesting, compared before and after a pass; a pass that changes it with the guard everywhere is rolled back).
        /// </summary>
        internal bool CheckedPasses;

        /// <summary> CheckedPasses: repeated attempts, and passes that needed the guard everywhere, so far </summary>
        internal int PassesRepeated, PassesFullyGuarded;

        // not null: the guard looks only at triangles that meet this region (a pass of CheckedPasses; tests set it for a pass of their own)
        internal GuardRegion guardRegion;
        bool inCheckedPass;
        // during a checked pass: the vertex ids a collapse removed (a later split can reuse them on another part), as guardRemovedVertices
        bool[] checkedRemovedVertices;
        // the nesting after the last checked pass, valid while mesh.Timestamp is unchanged
        ShellNesting nestingCached;
        int nestingTimestamp = -1;

        // BasicRemeshPass as CheckedPasses describes it; false: not on (or this is one of its attempts)
        bool checked_pass()
        {
            if (CheckedPasses == false || PreventSelfIntersections == false || inCheckedPass)
                return false;
            var before = new DMesh3(mesh);
            MeshConstraints constraintsBefore = constraints?.Copy();
            ComponentSigns signsBefore = signsCached;
            bool signsValid = signsTimestamp == mesh.Timestamp;
            int crossings = SelfIntersectionsRejected, inverting = InvertingPassesRejected, deviation = DeviationRejected;
            var region = new GuardRegion(mesh.CachedBounds, 0.5 * MaxEdgeLength);
            ShellNesting nesting = nestingCached != null && nestingTimestamp == mesh.Timestamp ? nestingCached : ShellNesting.Of(mesh);
            void restore() {
                mesh.Copy(before);
                if (constraints != null)
                    constraints.CopyFrom(constraintsBefore);
                signsCached = signsBefore;
                signsTimestamp = signsValid ? mesh.Timestamp : -1;
                SelfIntersectionsRejected = crossings; InvertingPassesRejected = inverting; DeviationRejected = deviation;
            }
            inCheckedPass = true;
            gridMeanEdge = 0;
            try {
                bool everywhere = false;
                for (int attempt = 0; ; ++attempt) {
                    if (attempt > 0) {
                        restore();
                        PassesRepeated++;
                    }
                    checkedRemovedVertices = new bool[mesh.MaxVertexID];
                    everywhere |= attempt > MaxRegionAttempts;
                    guardRegion = everywhere ? null : region;
                    PreventSelfIntersections = attempt > 0;
                    triangleGrid = null;
                    BasicRemeshPass();
                    if (everywhere)
                        PassesFullyGuarded++;
                    if (Cancelled())
                        return true;
                    List<Index2i> pairs = everywhere ? null : MeshRepairMetrics.SelfIntersectionPairs(mesh);
                    if (everywhere || pairs.Count == 0) {
                        // free of crossings, but a whole part can have passed through another one: then it is on another side of it now
                        ShellNesting nestingAfter = ShellNesting.Of(mesh);
                        if (nestingAfter.SameAs(nesting, checkedRemovedVertices)) {
                            nestingCached = nestingAfter;
                            nestingTimestamp = mesh.Timestamp;
                            return true;
                        }
                        if (everywhere == false) {
                            everywhere = true;
                            continue;
                        }
                        restore();
                        nestingCached = nesting;
                        nestingTimestamp = mesh.Timestamp;
                        ModifiedEdgesLastPass = 0;
                        InvertingPassesRejected++;
                        OnPassRolledBack();
                        return true;
                    }
                    foreach (Index2i pair in pairs) {
                        AxisAlignedBox3d box = triangle_box(pair.a);
                        box.Contain(triangle_box(pair.b));
                        box.Expand(0.5 * (attempt + 1) * MaxEdgeLength);
                        region.Add(box);
                    }
                }
            } finally {
                guardRegion = null;
                PreventSelfIntersections = true;
                triangleGrid = null;
                inCheckedPass = false;
                checkedRemovedVertices = null;
            }
        }

        /// <summary> a union of boxes as cells of a grid (a superset of them), for a fast test whether a box meets it </summary>
        internal sealed class GuardRegion
        {
            readonly Vector3d origin;
            readonly double cell;
            readonly HashSet<long> cells = new HashSet<long>(EdgeKeyComparer.Instance);
            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            const long Bias = 1 << 20;

            // cells of the edge length, but not above 512 of them along the bounds (a box of a long triangle covers many)
            public GuardRegion(AxisAlignedBox3d meshBounds, double edgeLength)
            {
                origin = meshBounds.Min;
                double size = Math.Max(edgeLength, meshBounds.MaxDim / 512);
                cell = size > 0 && size < double.PositiveInfinity ? size : 1;
            }

            public bool IsEmpty => cells.Count == 0 && everything == false;
            bool everything;    // a box beyond the range of the cells (or not finite)

            public void Add(AxisAlignedBox3d box)
            {
                if (range(ref box, out Vector3i lo, out Vector3i hi) == false) { everything = true; return; }
                bounds.Contain(box);
                for (int k = lo.z; k <= hi.z; ++k)
                    for (int j = lo.y; j <= hi.y; ++j)
                        for (int i = lo.x; i <= hi.x; ++i)
                            cells.Add(key(i, j, k));
            }

            /// <summary> true if a cell of the region meets the closed box </summary>
            public bool Meets(AxisAlignedBox3d box)
            {
                if (everything)
                    return true;
                if (cells.Count == 0 || box.Min.x > bounds.Max.x || box.Max.x < bounds.Min.x || box.Min.y > bounds.Max.y || box.Max.y < bounds.Min.y
                        || box.Min.z > bounds.Max.z || box.Max.z < bounds.Min.z)
                    return false;
                if (range(ref box, out Vector3i lo, out Vector3i hi) == false)
                    return true;
                for (int k = lo.z; k <= hi.z; ++k)
                    for (int j = lo.y; j <= hi.y; ++j)
                        for (int i = lo.x; i <= hi.x; ++i)
                            if (cells.Contains(key(i, j, k)))
                                return true;
                return false;
            }

            static long key(int i, int j, int k) => (i + Bias) | ((j + Bias) << 21) | ((k + Bias) << 42);

            bool range(ref AxisAlignedBox3d box, out Vector3i lo, out Vector3i hi)
            {
                Vector3d a = (box.Min - origin) / cell, b = (box.Max - origin) / cell;
                lo = hi = Vector3i.Zero;
                const double Limit = Bias - 2;
                if (!(a.x > -Limit && a.y > -Limit && a.z > -Limit && b.x < Limit && b.y < Limit && b.z < Limit))
                    return false;
                lo = new Vector3i((int)Math.Floor(a.x), (int)Math.Floor(a.y), (int)Math.Floor(a.z));
                hi = new Vector3i((int)Math.Floor(b.x), (int)Math.Floor(b.y), (int)Math.Floor(b.z));
                return true;
            }
        }
    }
}
