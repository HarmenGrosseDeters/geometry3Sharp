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
    /// Stitch together two edge loops without any constraint that they have the same vertex count
    /// (otherwise can use MeshEditor.StitchLoop / StitchUnorderedEdges).
    /// 
    /// [TODO]
    ///    - something smarter than stitch_span_simple(). For example, equalize length we have
    ///      travelled along the span. Could also use normals to try to keep span "smooth"
    ///    - currently Loop0 and Loop1 need to be reversed/not depending on whether we are
    ///      stitching "through" mesh or not. If not set properly, then fill self-intersects.
    ///      Could we (optionally) resolve this automatically, eg by checking total of the two alternatives?
    /// </summary>
    public class MeshStitchLoops
    {
        public DMesh3 Mesh;
        public EdgeLoop Loop0;
        public EdgeLoop Loop1;

        // if you are not sure that loops have correct order relative to
        // existing boundary edges, set this to false and we will figure out ourselves
        public bool TrustLoopOrientations = true;

        public SetGroupBehavior Group = SetGroupBehavior.AutoGenerate;


        // span represents an interval of loop indices on either side that
        // need to be stitched together
        struct StitchSpan
        {
            public Interval1i span0;
            public Interval1i span1;
        }
        List<StitchSpan> spans = new List<StitchSpan>();


        public MeshStitchLoops(DMesh3 mesh, EdgeLoop l0, EdgeLoop l1)
        {
            Mesh = mesh;
            Loop0 = new EdgeLoop(l0);
            Loop1 = new EdgeLoop(l1);

            StitchSpan s = new StitchSpan() {
                span0 = new Interval1i(0, 0),
                span1 = new Interval1i(0, 0)
            };
            spans.Add(s);
        }


        /// <summary>
        /// specify subset of vertices that have known correspondences. 
        /// </summary>
        public void AddKnownCorrespondences(int[] verts0, int[] verts1)
        {
            if (verts0 == null)
                throw new ArgumentNullException(nameof(verts0));
            if (verts1 == null)
                throw new ArgumentNullException(nameof(verts1));

            int N = verts0.Length;
            if (N != verts1.Length)
                throw new ArgumentException("MeshStitchLoops.AddKnownCorrespondence: lengths not the same!");
            if (N < 2)
                throw new ArgumentException("MeshStitchLoops.AddKnownCorrespondences: at least 2 correspondences are required.");
            if (Loop0 == null || Loop1 == null || Loop0.Vertices == null || Loop1.Vertices == null
                || Loop0.Vertices.Length < 2 || Loop1.Vertices.Length < 2)
                throw new ArgumentException("MeshStitchLoops.AddKnownCorrespondences: loops must have at least 2 vertices.");

            // construct list of pair correspondences as loop indices
            List<Index2i> pairs = new List<Index2i>(N);
            HashSet<int> seen0 = new HashSet<int>();
            HashSet<int> seen1 = new HashSet<int>();
            for ( int k = 0; k < N; ++k ) {
                int i0 = Loop0.FindVertexIndex(verts0[k]);
                if (i0 < 0)
                    throw new ArgumentException($"MeshStitchLoops.AddKnownCorrespondences: vertex {verts0[k]} is not in Loop0.");
                int i1 = Loop1.FindVertexIndex(verts1[k]);
                if (i1 < 0)
                    throw new ArgumentException($"MeshStitchLoops.AddKnownCorrespondences: vertex {verts1[k]} is not in Loop1.");
                if (!seen0.Add(i0))
                    throw new ArgumentException($"MeshStitchLoops.AddKnownCorrespondences: duplicate correspondence vertex {verts0[k]} in Loop0.");
                if (!seen1.Add(i1))
                    throw new ArgumentException($"MeshStitchLoops.AddKnownCorrespondences: duplicate correspondence vertex {verts1[k]} in Loop1.");
                pairs.Add(new Index2i(i0, i1));
            }

            // sort by increasing index in loop0 (arbitrary)
            pairs.Sort((pair1, pair2) => { return pair1.a.CompareTo(pair2.a); });

            // verify Loop1 indices advance monotonically once around Loop1 (no wrap-around overlap or reversed order)
            int N1 = Loop1.Vertices.Length;
            long totalSteps1 = 0;
            for (int k = 0; k < pairs.Count; ++k) {
                int b1 = pairs[k].b;
                int b2 = pairs[(k + 1) % pairs.Count].b;
                int step = (b2 - b1 + N1) % N1;
                if (step == 0)
                    throw new ArgumentException("MeshStitchLoops.AddKnownCorrespondences: duplicate correspondence index in Loop1.");
                totalSteps1 += step;
            }
            if (totalSteps1 != N1)
                throw new ArgumentException("MeshStitchLoops.AddKnownCorrespondences: correspondences are not cyclically monotonic along Loop1.");

            // now construct spans
            List<StitchSpan> new_spans = new List<StitchSpan>(pairs.Count);
            for ( int k = 0; k < pairs.Count; ++k ) {
                Index2i p1 = pairs[k];
                Index2i p2 = pairs[(k + 1) % pairs.Count];
                StitchSpan s = new StitchSpan() {
                    span0 = new Interval1i(p1.a, p2.a),
                    span1 = new Interval1i(p1.b, p2.b)
                };
                new_spans.Add(s);
            }
            spans = new_spans;
        }




        public bool Stitch()
        {
            if (spans.Count == 1)
                throw new Exception("MeshStitchLoops.Stitch: blind stitching not supported yet...");
            if (Mesh == null)
                throw new InvalidOperationException("MeshStitchLoops.Stitch: Mesh is null.");
            if (Loop0 == null || Loop1 == null || Loop0.Vertices == null || Loop1.Vertices == null)
                throw new InvalidOperationException("MeshStitchLoops.Stitch: Loop0 and Loop1 must be non-null.");
            if (Loop0.Vertices.Length < 3 || Loop1.Vertices.Length < 3)
                throw new ArgumentException("MeshStitchLoops.Stitch: Loop0 and Loop1 must have at least 3 vertices.");
            if (spans.Count == 0)
                throw new InvalidOperationException("MeshStitchLoops.Stitch: no correspondence spans specified.");

            int N0 = Loop0.Vertices.Length;
            int N1 = Loop1.Vertices.Length;
            for (int si = 0; si < spans.Count; ++si) {
                StitchSpan s = spans[si];
                if (s.span0.a < 0 || s.span0.a >= N0 || s.span0.b < 0 || s.span0.b >= N0
                    || s.span1.a < 0 || s.span1.a >= N1 || s.span1.b < 0 || s.span1.b >= N1)
                    throw new ArgumentOutOfRangeException(nameof(spans), "MeshStitchLoops.Stitch: span index is out of range for Loop0/Loop1.");
            }

            int gid = Group.GetGroupID(Mesh);
            List<int> addedTris = new List<int>(Loop0.Vertices.Length + Loop1.Vertices.Length);
            bool all_ok = true;

            int NS = spans.Count;
            for ( int si = 0; si < NS && all_ok; si++ ) {
                StitchSpan s = spans[si];

                if (stitch_span_simple(s, gid, addedTris) == false)
                    all_ok = false;
            }

            if (all_ok == false) {
                for (int i = addedTris.Count - 1; i >= 0; --i) {
                    if (Mesh.IsTriangle(addedTris[i]))
                        Mesh.RemoveTriangle(addedTris[i], false, false);
                }
                return false;
            }

            return true;
        }



        /// <summary>
        /// this just does back-and-forth zippering, of as many quads as possible, and
        /// then a triangle-fan to finish whichever side is longer
        /// </summary>
        bool stitch_span_simple(StitchSpan s, int gid, List<int> addedTris)
        {
            int N0 = Loop0.Vertices.Length;
            int N1 = Loop1.Vertices.Length;

            // stitch as many quads as we can
            int cur0 = s.span0.a, end0 = s.span0.b;
            int cur1 = s.span1.a, end1 = s.span1.b;
            while (cur0 != end0 && cur1 != end1) {
                int next0 = (cur0 + 1) % N0;
                int next1 = (cur1 + 1) % N1;

                int a = Loop0.Vertices[cur0], b = Loop0.Vertices[next0];
                int c = Loop1.Vertices[cur1], d = Loop1.Vertices[next1];
                if (add_triangle(b, a, c, gid, addedTris) == false)
                    return false;
                if (add_triangle(c, d, b, gid, addedTris) == false)
                    return false;

                cur0 = next0;
                cur1 = next1;
            }

            // now finish remaining verts on one side
            int last_c = Loop1.Vertices[cur1];
            while (cur0 != end0) {
                int next0 = (cur0 + 1) % N0;
                int a = Loop0.Vertices[cur0], b = Loop0.Vertices[next0];
                if (add_triangle(b, a, last_c, gid, addedTris) == false)
                    return false;
                cur0 = next0;
            }

            // or the other (only one of these two loops will happen)
            int last_b = Loop0.Vertices[cur0];
            while (cur1 != end1) {
                int next1 = (cur1 + 1) % N1;
                int c = Loop1.Vertices[cur1], d = Loop1.Vertices[next1];
                if (add_triangle(c, d, last_b, gid, addedTris) == false)
                    return false;
                cur1 = next1;
            }

            return true;
        }




        bool add_triangle(int a, int b, int c, int gid, List<int> addedTris)
        {
            int new_tid = DMesh3.InvalidID;
            if (TrustLoopOrientations == false) {
                int eid = Mesh.FindEdge(a, b);
                if (eid == DMesh3.InvalidID || Mesh.IsBoundaryEdge(eid) == false)
                    return false;
                Index2i ab = Mesh.GetOrientedBoundaryEdgeV(eid);
                new_tid = Mesh.AppendTriangle(ab.b, ab.a, c, gid);
            } else {
                new_tid = Mesh.AppendTriangle(a, b, c, gid);
            }
            if (new_tid >= 0) {
                addedTris.Add(new_tid);
                return true;
            }
            return false;
        }




    }
}
