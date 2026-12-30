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
        /// creates a crossing, so one test after a pass costs far less than one per operation. The test sees the end of a pass, not the way there (nor
        /// does the guard everywhere: it tests the end positions of the moves). Of what can pass through and leave no crossing, these are found: a
        /// closed part turned inside out (RejectInvertingPasses), and one on another side of a closed part (ShellNesting, compared before and after a
        /// pass; a pass that changes it with the guard everywhere, or still has a crossing then, is rolled back). Not found: parts beside each other that swap places, open sheets, and
        /// a strand whose middle passes another strand while its ends stay (so linked rings can come apart).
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
            var partsBefore = (int[])PartOfVertex?.Clone();
            PartLoss lossBefore = partLoss?.Copy();
            bool lossValid = part_loss_is_current();
            var lossSumBefore = partLossBefore;
            var heldBefore = (bool[])heldVertices?.Clone();
            int heldCountBefore = InvertingPartsHeld;
            Vector2d heldLengthsBefore = heldLengths;
            ComponentSigns signsBefore = signsCached;
            bool signsValid = signsTimestamp == mesh.Timestamp, heldValid = heldTimestamp == mesh.Timestamp;
            var volumeBefore = (volumeRatio, volumeFirst, volumeLast, volumeMeasured);
            int crossings = SelfIntersectionsRejected, inverting = InvertingPassesRejected, deviation = DeviationRejected;
            var region = new GuardRegion();
            ShellNesting nesting = nestingCached != null && nestingTimestamp == mesh.Timestamp ? nestingCached : ShellNesting.Of(mesh);
            void restore() {
                mesh.Copy(before);
                if (constraints != null)
                    constraints.CopyFrom(constraintsBefore);
                PartOfVertex = (int[])partsBefore?.Clone();
                partLoss = lossBefore?.Copy();
                partLossTimestamp = lossValid ? mesh.ShapeTimestamp : -1;
                partLossBefore = lossSumBefore;
                signsCached = signsBefore;
                signsTimestamp = signsValid ? mesh.Timestamp : -1;
                heldTimestamp = heldValid ? mesh.Timestamp : -1;
                (volumeRatio, volumeFirst, volumeLast, volumeMeasured) = volumeBefore;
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
                    if (Cancelled()) {
                        restore();
                        // a cancelled pass also leaves the held parts as before it. A repeated attempt does not: what an attempt released or held stays so
                        heldVertices = heldBefore;
                        InvertingPartsHeld = heldCountBefore;
                        heldLengths = heldLengthsBefore;
                        nestingCached = nesting;
                        nestingTimestamp = mesh.Timestamp;
                        ModifiedEdgesLastPass = 0;
                        OnPassRolledBack();
                        return true;
                    }
                    if (everywhere)
                        PassesFullyGuarded++;
                    // the pass turned a part inside out and was undone: free of crossings, but no pass. The next one would start from the same mesh and mostly
                    // do the same, so the guard, which keeps the walls apart, has to help
                    if (everywhere == false && InvertingPassesRejected > inverting) {
                        everywhere = true;
                        continue;
                    }
                    List<Index2i> pairs = MeshRepairMetrics.SelfIntersectionPairs(mesh);
                    if (everywhere || pairs.Count == 0) {
                        // free of crossings, but a whole part can have passed through another one: then it is on another side of it now
                        ShellNesting nestingAfter = ShellNesting.Of(mesh);
                        // (with the guard everywhere no crossing is left, except by moves it does not see: EnableSmoothInPlace)
                        if (pairs.Count == 0 && nestingAfter.SameAs(nesting, checkedRemovedVertices)) {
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
                        box.Expand((0.5 * attempt + 0.75) * MaxEdgeLength);
                        region.Add(box);
                    }
                }
            } finally {
                guardRegion = null;
                PreventSelfIntersections = true;
                triangleGrid = null;
                inCheckedPass = false;
                checkedRemovedVertices = null;
                cancel_inversion_guard();
                beforeSmoothing = null;
            }
        }

        /// <summary>
        /// a union of boxes, for a fast test whether a box meets it. A tree over the boxes, not cells of a grid: the boxes of long triangles
        /// that are not parallel to an axis are as large as the mesh, and the cost must not depend on that
        /// </summary>
        internal sealed class GuardRegion
        {
            readonly List<double> boxes = new List<double>();       // min x y z, max x y z of each
            SubStepBoxTree tree;                                    // of boxes; null: to build
            bool everything;                                        // a box that is not finite
            readonly double[] query = new double[6];
            int[] stack;

            public bool IsEmpty => boxes.Count == 0 && everything == false;

            public void Add(AxisAlignedBox3d box)
            {
                if (!(box.Min.IsFinite && box.Max.IsFinite)) { everything = true; return; }
                for (int k = 0; k < 3; ++k) boxes.Add(box.Min[k]);
                for (int k = 0; k < 3; ++k) boxes.Add(box.Max[k]);
                tree = null;
            }

            /// <summary> true if the closed box meets a box of the region </summary>
            public bool Meets(AxisAlignedBox3d box)
            {
                if (everything)
                    return true;
                if (tree == null) {
                    // (one sub-step, the whole step: only the whole-step boxes are used)
                    double[] whole = boxes.ToArray();
                    tree = new SubStepBoxTree(whole, whole.Length / 6, 1, (i, dst, o) => Array.Copy(whole, 6 * i, dst, o, 6), false);
                }
                return tree.MeetsWhole(box, query, ref stack);
            }
        }
    }
}
