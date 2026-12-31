// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using g3;

namespace gs
{
    /// <summary>
    /// Fill one boundary loop of a mesh, in place. Work in progress: the idea is that this class analyzes
    /// the hole and chooses the filling strategy. Currently the classification always picks the minimal fill,
    /// so Apply() runs MinimalHoleFill and, only if that fails (or its fill intersects the mesh, #2657), LiepaHoleFill
    /// (loop vertices only, triangles that meet the mesh are never chosen; loops up to its MaxLoopVertices) and then
    /// SmoothedHoleFill (remeshed to TargetEdgeLength, constrained to the hole). Each stage's fill is checked for
    /// intersections with the mesh; a true Apply() has none (a false one leaves the mesh's triangles as they were).
    /// Using MinimalHoleFill directly is equivalent except for the fallbacks.
    ///
    /// A true Apply() does not say that the fill has the shape that was there before: what a large hole held cannot be
    /// known from its boundary.
    ///
    /// Also contains prototype of filler that decomposes hole into spans based on normals and
    /// then uses PlanarSpansFiller. See comments, is not really functional.
    /// 
    /// </summary>
    public class AutoHoleFill
    {
        /// <summary> the mesh to fill, modified in place </summary>
        public DMesh3 Mesh;

        /// <summary>
        /// target edge length (absolute, model units) of the smoothed / planar fills; not used by the minimal
        /// fill. 0 (default): the mean edge length of the boundary of the hole, so the fill fits the model at any size.
        /// </summary>
        public double TargetEdgeLength = 0;

        /// <summary> the boundary loop to fill (eg from MeshBoundaryLoops) </summary>
        public EdgeLoop FillLoop;

        /*
         *  Outputs
         */

        /// <summary> the new triangles (ids in Mesh) of the fill after a true Apply(), empty after a false one, null before the first </summary>
        public int[] FillTriangles;

        /// <summary>
        /// Triangles of <see cref="FillTriangles"/> that are flat, as <see cref="SmoothedHoleFill.FlatTriangleCount"/>: the altitude is less than a
        /// millionth of the longest edge. 0 after a false Apply(), usually 0 after a true one. A very narrow slit can be closed by such a
        /// needle on a clean mesh too: flat is judged by the triangle's own shape, <see cref="MeshRobustRepair.NotCleanReason"/> by its area
        /// in the model, so the result can pass that check (and <see cref="MeshRobustRepair"/> keeps the needle). A mesh that has degenerate
        /// triangles already can get a slit closed by zero-area ones (on a mesh without them such a fill is refused): where NotCleanReason
        /// reports degenerate triangles, run <see cref="MeshRobustRepair"/>
        /// </summary>
        public int FlatTriangleCount { get; private set; }

        /// <summary> (tests) the longest loop the Liepa stage takes; null = its default </summary>
        internal int? LiepaMaxLoopVertices;
        /// <summary> (tests) the minimal stage declines without trying </summary>
        internal bool SkipMinimal;

        /// <summary> the filler that made the fill of the last Apply(): "minimal", "liepa" or "smoothed" ("" after a false one) </summary>
        public string UsedFill = "";

        /// <summary> "" after a true Apply(), otherwise why every filler that was tried gave up </summary>
        public string FailureReason { get; private set; } = "";
        readonly List<string> failures = new List<string>();

        /// <summary> the fill of the last Apply() is a smoothed one whose smoothing failed (see <see cref="SmoothedHoleFill.SmoothingFailed"/>): sound, but it can be less smooth </summary>
        public bool SmoothingFailed { get; private set; }

        /// <summary> the mean length of the edges inside the smoothed fill of the last Apply() (see <see cref="SmoothedHoleFill.FillEdgeLength"/>); NaN for the other fills </summary>
        public double FillEdgeLength { get; private set; } = double.NaN;

        /// <summary> how far the smoothed fill of the last Apply() rises beyond its rim, relative to the size of the hole (see <see cref="SmoothedHoleFill.FillRise"/>); NaN for the other fills </summary>
        public double FillRise { get; private set; } = double.NaN;


        /// <summary> fillLoop must be a boundary loop of mesh, oriented as from MeshBoundaryLoops </summary>
        public AutoHoleFill(DMesh3 mesh, EdgeLoop fillLoop)
        {
            this.Mesh = mesh;
            this.FillLoop = fillLoop;
        }


        enum UseFillType
        {
            PlanarFill,
            MinimalFill,
            PlanarSpansFill,
            SmoothFill
        }



        /// <summary>
        /// Fill the hole (see class comment). Returns true if a fill succeeded, false if all tried fillers failed.
        /// </summary>
        public bool Apply()
        {
            UseFillType type = classify_hole();
            UsedFill = "";
            FailureReason = "";
            failures.Clear();
            SmoothingFailed = false;
            FillEdgeLength = FillRise = double.NaN;
            FillTriangles = new int[0];
            FlatTriangleCount = 0;

            bool bResult = false;

            bool DISABLE_PLANAR_FILL = false;

            if (type == UseFillType.PlanarFill && DISABLE_PLANAR_FILL == false)
                bResult = fill_planar();
            else if (type == UseFillType.MinimalFill)
                bResult = fill_minimal();
            else if (type == UseFillType.PlanarSpansFill)
                bResult = fill_planar_spans();
            else
                bResult = fill_smooth();

            if (bResult)
                UsedFill = type == UseFillType.MinimalFill ? "minimal" : (type == UseFillType.SmoothFill ? "smoothed" : "other");

            if (bResult == false && type == UseFillType.MinimalFill) {
                bResult = fill_liepa();     // (a minimal fill that cuts through the surround: a triangulation of the loop that does not)
                if (bResult) UsedFill = "liepa";
            }

            if (bResult == false && type != UseFillType.SmoothFill) {
                bResult = fill_smooth();
                if (bResult) UsedFill = "smoothed";
            }

            if (bResult)
                FlatTriangleCount = SmoothedHoleFill.CountSlivers(Mesh, FillTriangles);
            if (bResult == false)
                FailureReason = failures.Count > 0 ? string.Join("; ", failures) : "no filler could fill the hole";
            return bResult;
        }

        bool failed(string filler, string reason)
        {
            failures.Add(filler + ": " + (string.IsNullOrEmpty(reason) ? "failed" : reason));
            return false;
        }




        UseFillType classify_hole()
        {
            return UseFillType.MinimalFill;
#if false

            int NV = FillLoop.VertexCount;
            int NE = FillLoop.EdgeCount;

            Vector3d size = FillLoop.ToCurve().GetBoundingBox().Diagonal;

            NormalHistogram hist = new NormalHistogram(4096, true);

            for (int k = 0; k < NE; ++k) {
                int eid = FillLoop.Edges[k];
                Index2i et = Mesh.GetEdgeT(eid);
                Vector3d n = Mesh.GetTriNormal(et.a);
                hist.Count(n, 1.0, true);
            }

            if (hist.UsedBins.Count == 1)
                return UseFillType.PlanarFill;

            //int nontrivial_bins = 0;
            //foreach ( int bin in hist.UsedBins ) {
            //    if (hist.Counts[bin] > 8)
            //        nontrivial_bins++;
            //}
            //if (nontrivial_bins > 0)
            //    return UseFillType.PlanarSpansFill;

            return UseFillType.SmoothFill;
#endif
        }




        bool fill_liepa()
        {
            LiepaHoleFill liepa = new LiepaHoleFill(Mesh, FillLoop);
            if (LiepaMaxLoopVertices.HasValue) liepa.MaxLoopVertices = LiepaMaxLoopVertices.Value;
            bool ok = liepa.Apply();
            if (ok) FillTriangles = liepa.FillTriangles;
            return ok || failed("liepa fill", liepa.FailureReason);
        }


        bool fill_smooth()
        {
            SmoothedHoleFill fill = new SmoothedHoleFill(Mesh, FillLoop);
            fill.TargetEdgeLength = TargetEdgeLength;
            fill.SmoothAlpha = 1.0f;
            fill.ConstrainToHoleInterior = true;
            //fill.SmoothSolveIterations = 3;   // do this if we have a complicated hole - should be able to tell by normal histogram...
            bool ok = fill.Apply();
            if (ok) FillTriangles = fill.FillTriangles;
            SmoothingFailed = fill.SmoothingFailed;
            FillEdgeLength = fill.FillEdgeLength;
            FillRise = fill.FillRise;
            return ok || failed("smoothed fill", fill.FailureReason);
        }



        bool fill_planar()
        {
            Vector3d n = Vector3d.Zero, c = Vector3d.Zero;
            int NE = FillLoop.EdgeCount;
            for (int k = 0; k < NE; ++k) {
                int eid = FillLoop.Edges[k];
                n += Mesh.GetTriNormal(Mesh.GetEdgeT(eid).a);
                c += Mesh.GetEdgePoint(eid, 0.5);
            }
            n.Normalize(); c /= (double)NE;

            PlanarHoleFiller filler = new PlanarHoleFiller(Mesh);
            filler.FillTargetEdgeLen = TargetEdgeLength;
            filler.AddFillLoop(FillLoop);
            filler.SetPlane(c, n);

            bool bOK = filler.Fill();
            return bOK || failed("planar fill", "");
        }



        bool fill_minimal()
        {
            if (SkipMinimal) return false;
            MinimalHoleFill minfill = new MinimalHoleFill(Mesh, FillLoop);
            bool bOK = minfill.Apply();
            if (bOK) FillTriangles = minfill.FillTriangles;
            return bOK || failed("minimal fill", minfill.FailureReason);
        }





        /// <summary>
        /// Here are reasons this isn't working:
        ///    1) find_coplanar_span_sets does not actually limit to coplanar (see comments)
        ///    2) 
        /// 
        /// </summary>
        bool fill_planar_spans()
        {
            Dictionary<Vector3d, List<EdgeSpan>> span_sets = find_coplanar_span_sets(Mesh, FillLoop);

            foreach ( var set in span_sets ) {
                Vector3d normal = set.Key;
                List<EdgeSpan> spans = set.Value;
                Vector3d pos = spans[0].GetVertex(0);

                if (spans.Count > 1) {
                    List<List<EdgeSpan>> subset_set = sort_planar_spans(spans, normal);
                    foreach ( var subset in subset_set) {
                        if (subset.Count == 1 ) {
                            PlanarSpansFiller filler = new PlanarSpansFiller(Mesh, subset);
                            filler.FillTargetEdgeLen = TargetEdgeLength;
                            filler.SetPlane(pos, normal);
                            filler.Fill();
                        }
                    }

                } else {
                    PlanarSpansFiller filler = new PlanarSpansFiller(Mesh, spans);
                    filler.FillTargetEdgeLen = TargetEdgeLength;
                    filler.SetPlane(pos, normal);
                    filler.Fill();
                }
            }

            return true;
        }


        /// <summary>
        /// This function is supposed to take a set of spans in a plane and sort them
        /// into regions that can be filled with a polygon. Currently kind of clusters
        /// based on intersecting bboxes. Does not work.
        /// 
        /// I think fundamentally it needs to look back at the input mesh, to see what 
        /// is connected/not-connected. Or possibly use polygon winding number? Need
        /// to somehow define what the holes are...
        /// </summary>
        List<List<EdgeSpan>> sort_planar_spans(List<EdgeSpan> allspans, Vector3d normal)
        {
            List<List<EdgeSpan>> result = new List<List<EdgeSpan>>();
            int N = allspans.Count;
            if (N == 0)
                return result;
            Frame3d polyFrame = new Frame3d(allspans[0].GetVertex(0), normal);

            List<PolyLine2d> plines = new List<PolyLine2d>();
            foreach (EdgeSpan span in allspans) {
                plines.Add(to_polyline(span, polyFrame));
            }

            bool[] bad_poly = new bool[N];
            for (int k = 0; k < N; ++k)
                bad_poly[k] = false;

            bool[] used = new bool[N];
            for (int k = 0; k < N; ++k) {
                if (used[k])
                    continue;
                bool is_bad = bad_poly[k];
                AxisAlignedBox2d bounds = plines[k].Bounds;
                used[k] = true;

                List<int> set = new List<int>() { k };

                for ( int j = k+1; j < N; ++j ) {
                    if (used[j])
                        continue;
                    AxisAlignedBox2d boundsj = plines[j].Bounds;
                    if ( bounds.Intersects(boundsj) ) {
                        used[j] = true;
                        is_bad = is_bad || bad_poly[j];
                        bounds.Contain(boundsj);
                        set.Add(j);
                    }
                }

                if ( is_bad == false ) {
                    List<EdgeSpan> span_set = new List<EdgeSpan>();
                    foreach (int idx in set)
                        span_set.Add(allspans[idx]);
                    result.Add(span_set);
                }

            }

            return result;
        }
        PolyLine2d to_polyline(EdgeSpan span, Frame3d polyFrame)
        {
            int NV = span.VertexCount;
            PolyLine2d poly = new PolyLine2d();
            for (int k = 0; k < NV; ++k)
                poly.AppendVertex(polyFrame.ToFrameP(span.GetVertex(k)).xy);
            return poly;
        }




        // NO DOES NOT WORK. DOES NOT FIND EDGE SPANS THAT ARE IN PLANE BUT HAVE DIFFERENT NORMAL!
        // NEED TO COLLECT UP SPANS USING NORMAL HISTOGRAM NORMALS!
        // ALSO NEED TO ACTUALLY CHECK FOR COPLANARITY, NOT JUST SAME NORMAL!!

        Dictionary<Vector3d,List<EdgeSpan>> find_coplanar_span_sets(DMesh3 mesh, EdgeLoop loop)
        {
            double dot_thresh = 0.999;

            Dictionary<Vector3d, List<EdgeSpan>> span_sets = new Dictionary<Vector3d, List<EdgeSpan>>();

            int NV = loop.Vertices.Length;
            int NE = loop.Edges.Length;

            Vector3d[] edge_normals = new Vector3d[NE];
            for (int k = 0; k < NE; ++k)
                edge_normals[k] = mesh.GetTriNormal(mesh.GetEdgeT(loop.Edges[k]).a);
            
            // find coplanar verts
            // [RMS] this is wrong, if normals vary smoothly enough we will mark non-coplanar spans as coplanar
            bool[] vert_coplanar = new bool[NV];
            int nc = 0;
            for ( int k = 0; k < NV; ++k ) {
                int prev = (k==0) ? NV-1 : k-1;
                if (edge_normals[k].Dot(ref edge_normals[prev]) > dot_thresh) {
                    vert_coplanar[k] = true;
                    nc++;
                }
            }
            if (nc < 2)
                return null;

            int iStart = 0;
            while (vert_coplanar[iStart])
                iStart++;

            int iPrev = iStart;
            int iCur = iStart+1;
            while (iCur != iStart) {
                if (vert_coplanar[iCur] == false) {
                    iPrev = iCur;
                    iCur = (iCur + 1) % NV;
                    continue;
                }

                List<int> edges = new List<int>() { loop.Edges[iPrev] };
                int span_start_idx = iCur;
                while (vert_coplanar[iCur]) {
                    edges.Add(loop.Edges[iCur]);
                    iCur = (iCur + 1) % NV;
                }

                if ( edges.Count > 1 ) {
                    Vector3d span_n = edge_normals[span_start_idx];
                    EdgeSpan span = EdgeSpan.FromEdges(mesh, edges);
                    span.CheckValidity();
                    foreach ( var pair in span_sets ) {
                        if ( pair.Key.Dot(ref span_n) > dot_thresh ) {
                            span_n = pair.Key;
                            break;
                        }
                    }
                    List<EdgeSpan> found;
                    if (span_sets.TryGetValue(span_n, out found) == false)
                        span_sets[span_n] = new List<EdgeSpan>() { span };
                    else
                        found.Add(span);
                }

            }



            return span_sets;

        }


    }
}
