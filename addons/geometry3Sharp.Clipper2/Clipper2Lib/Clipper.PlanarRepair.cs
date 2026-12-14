// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt

#nullable enable
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

#if USINGZ
namespace Clipper2ZLib
#else
namespace g3.Clipper2.Vendored
#endif
{
  /// <summary>
  /// Exact integer-lattice validation and self-intersection / overlap repair for Clipper64 outputs.
  /// Leaves defect-free PolyTree64 and Paths64 outputs unchanged; repairs integer-rounding crossings,
  /// vertex-pinch crossings, T-junctions, collinear overlaps, and degenerate fragments via exact
  /// iterated integer-grid snap-rounding and planar DCEL winding-number face extraction.
  /// </summary>
  internal static class ClipperPlanarRepair
  {
    [ThreadStatic] internal static bool DisableForTesting;
    [ThreadStatic] internal static int RepairTriggerCount;
    [ThreadStatic] internal static int LastRepairRounds;
    [ThreadStatic] internal static long LastOutsideFaceSweepOps;
    [ThreadStatic] internal static long LastHasDefectSweepOps;
    [ThreadStatic] internal static long LastHasDefectEdgeSweepOps;
    // Optional per-thread repair area log (null by default -> zero overhead).
    // When non-null, appends 4 doubles per successful repair: preGridSq, postGridSq, absDeltaGridSq, signedDeltaGridSq.
    [ThreadStatic] internal static List<double>? RepairEventLog;

    private readonly struct PtKey : IEquatable<PtKey>, IComparable<PtKey>
    {
      public readonly long X;
      public readonly long Y;

      [MethodImpl(MethodImplOptions.AggressiveInlining)]
      public PtKey(long x, long y)
      {
        X = x;
        Y = y;
      }

      [MethodImpl(MethodImplOptions.AggressiveInlining)]
      public PtKey(Point64 pt)
      {
        X = pt.X;
        Y = pt.Y;
      }

      [MethodImpl(MethodImplOptions.AggressiveInlining)]
      public Point64 ToPoint64() => new Point64(X, Y);

      public bool Equals(PtKey other) => X == other.X && Y == other.Y;

      public override bool Equals(object? obj) => obj is PtKey other && Equals(other);

      public override int GetHashCode()
      {
        unchecked
        {
          return (X.GetHashCode() * 397) ^ Y.GetHashCode();
        }
      }

      public int CompareTo(PtKey other)
      {
        int cmp = X.CompareTo(other.X);
        return cmp != 0 ? cmp : Y.CompareTo(other.Y);
      }
    }

    private struct Seg
    {
      public Point64 A;
      public Point64 B;
      public long MinX;
      public long MinY;
      public long MaxX;
      public long MaxY;
      public int RingId;
      public int EdgeId;
      public int RingLen;
      public int CornerA;
      public int CornerB;
      public int Weight;

      public void ComputeBounds()
      {
        if (A.X <= B.X) { MinX = A.X; MaxX = B.X; }
        else { MinX = B.X; MaxX = A.X; }
        if (A.Y <= B.Y) { MinY = A.Y; MaxY = B.Y; }
        else { MinY = B.Y; MaxY = A.Y; }
      }
    }

    private struct BvhNode
    {
      public long MinX;
      public long MinY;
      public long MaxX;
      public long MaxY;
      public int LeftOrStart;
      public int RightOrCount; // >= 0 => internal (Right child index), < 0 => leaf (~count)
    }

    private struct RayEntry
    {
      public Point64 Origin;
      public Point64 Target;
      public int Half;
      public int CornerId; // unique ring-vertex incidence id around shared vertex
    }

    private struct SweepEdge
    {
      public Point64 Lo;
      public Point64 Hi;
      public int Payload;     // RingId (ring sweep) or DownHalfEdge (DCEL sweep)
      public bool IsDownward; // true if directed edge goes Hi -> Lo (A.Y > B.Y)
    }

    private struct AvlNode
    {
      public int Left;
      public int Right;
      public int Height;
    }

    private struct RingInfo
    {
      public Path64 Path;
      public Int192 TwiceArea;
      public long MinX;
      public long MinY;
      public long MaxX;
      public long MaxY;
      public int Depth;
      public int ParentIdx;
    }

    private struct HalfEdge
    {
      public int FromV;
      public int ToV;
      public int Weight; // W(leftFace) - W(rightFace)
      public int LeftFace;
      public int Next;
      public int VertSortedPos;
    }

    private static Int192 SumExactTwiceArea(List<Path64> paths)
    {
      Int192 total = Int192.Zero;
      for (int i = 0; i < paths.Count; ++i)
        total += InternalClipper.ExactTwiceArea(paths[i]);
      return total;
    }

    private static double Int192ToDoubleHalf(Int192 v)
    {
      if (v.IsZero) return 0.0;
      bool neg = v.W2 < 0;
      Int192 mag = neg ? -v : v;
      const double Two63 = 9223372036854775808.0; // 2^63
      const double Two127 = 170141183460469231731687303715884105728.0; // 2^127
      double res = (double) mag.W2 * Two127 + (double) mag.W1 * Two63 + (double) mag.W0 * 0.5;
      return neg ? -res : res;
    }

    private static void RecordRepairAreaEvent(Int192 preTwice, Int192 postTwice)
    {
      List<double>? log = RepairEventLog;
      if (log == null) return;
      double preGridSq = Int192ToDoubleHalf(preTwice);
      double postGridSq = Int192ToDoubleHalf(postTwice);
      double signedDeltaGridSq = Int192ToDoubleHalf(postTwice - preTwice);
      log.Add(preGridSq);
      log.Add(postGridSq);
      log.Add(Math.Abs(signedDeltaGridSq));
      log.Add(signedDeltaGridSq);
    }

    // -------------------------------------------------------------------------
    // Public Entry Points: Exact Integer-Lattice Validator
    // -------------------------------------------------------------------------

    public static bool HasDefect(PolyTree64 tree)
    {
      var rings = new List<RingInfo>();
      CollectTreeRings(tree, 0, -1, rings);
      if (rings.Count == 0)
      {
        LastHasDefectSweepOps = 0;
        LastHasDefectEdgeSweepOps = 0;
        return false;
      }
      return HasDefectInternal(rings, checkHierarchy: true);
    }

    public static bool HasDefect(Paths64 paths)
    {
      if (paths.Count == 0)
      {
        LastHasDefectSweepOps = 0;
        LastHasDefectEdgeSweepOps = 0;
        return false;
      }
      var rings = new List<RingInfo>(paths.Count);
      for (int i = 0; i < paths.Count; ++i)
      {
        Path64 p = paths[i];
        Rect64 b = ComputeBounds(p);
        rings.Add(new RingInfo
        {
          Path = p,
          TwiceArea = InternalClipper.ExactTwiceArea(p),
          MinX = b.left,
          MinY = b.top,
          MaxX = b.right,
          MaxY = b.bottom,
          Depth = 0,
          ParentIdx = -1
        });
      }
      return HasDefectInternal(rings, checkHierarchy: false);
    }

    private static void CollectTreeRings(PolyPath64 node, int depth, int parentRingIdx, List<RingInfo> rings)
    {
      for (int i = 0; i < node.Count; ++i)
      {
        PolyPath64 child = node.Child(i);
        int curIdx = parentRingIdx;
        if (child.Polygon != null)
        {
          Path64 p = child.Polygon;
          Rect64 b = ComputeBounds(p);
          curIdx = rings.Count;
          rings.Add(new RingInfo
          {
            Path = p,
            TwiceArea = InternalClipper.ExactTwiceArea(p),
            MinX = b.left,
            MinY = b.top,
            MaxX = b.right,
            MaxY = b.bottom,
            Depth = depth,
            ParentIdx = parentRingIdx
          });
        }
        if (child.Count > 0)
          CollectTreeRings(child, child.Polygon != null ? depth + 1 : depth, curIdx, rings);
      }
    }

    private static Rect64 ComputeBounds(Path64 path)
    {
      if (path.Count == 0) return new Rect64(0, 0, 0, 0);
      long minX = path[0].X, maxX = minX;
      long minY = path[0].Y, maxY = minY;
      for (int i = 1; i < path.Count; ++i)
      {
        Point64 pt = path[i];
        if (pt.X < minX) minX = pt.X;
        else if (pt.X > maxX) maxX = pt.X;
        if (pt.Y < minY) minY = pt.Y;
        else if (pt.Y > maxY) maxY = pt.Y;
      }
      return new Rect64(minX, minY, maxX, maxY);
    }

    private static bool HasDefectInternal(List<RingInfo> rings, bool checkHierarchy)
    {
      LastHasDefectSweepOps = 0;
      LastHasDefectEdgeSweepOps = 0;
      int totalSegs = 0;
      for (int r = 0; r < rings.Count; ++r)
      {
        RingInfo ri = rings[r];
        if (ri.Path.Count < 3 || ri.TwiceArea.IsZero)
          return true;
        if (checkHierarchy)
        {
          int expectedSign = (ri.Depth & 1) == 0 ? 1 : -1;
          if (ri.TwiceArea.Sign != expectedSign)
            return true;
        }
        totalSegs += ri.Path.Count;
      }

      if (totalSegs == 0) return false;

      // Build segment array + vertex frequency table in O(V)
      var segs = new Seg[totalSegs];
      var vertCounts = new Dictionary<PtKey, int>(totalSegs);
      int si = 0;
      int ringStart = 0;
      for (int r = 0; r < rings.Count; ++r)
      {
        Path64 p = rings[r].Path;
        int n = p.Count;
        for (int i = 0; i < n; ++i)
        {
          Point64 a = p[i];
          Point64 b = p[i + 1 < n ? i + 1 : 0];
          if (a.X == b.X && a.Y == b.Y)
            return true; // zero-length degenerate edge
          Point64 prev = p[i == 0 ? n - 1 : i - 1];
          if (Int192.CrossDiff(prev, a, a, b).IsZero && DotDiff(prev, a, a, b).Sign < 0)
            return true; // 180-degree foldback at any vertex (including degree-2)

          var keyA = new PtKey(a);
          if (vertCounts.TryGetValue(keyA, out int cnt))
            vertCounts[keyA] = cnt + 1;
          else
            vertCounts[keyA] = 1;

          segs[si] = new Seg
          {
            A = a,
            B = b,
            RingId = r,
            EdgeId = i,
            RingLen = n,
            CornerA = ringStart + i,
            CornerB = ringStart + (i + 1 < n ? i + 1 : 0),
            Weight = 1
          };
          segs[si].ComputeBounds();
          si++;
        }
        ringStart += n;
      }

      // Check shared vertices (count >= 2) for cyclic ray interleaving pinches or coincident rays
      if (HasVertexPinchDefect(segs, vertCounts))
        return true;

      // Exact O(E log E) Shamos-Hoey Y-sweep checks all crossings, vertex-on-interior T-junctions, and collinear overlaps
      if (HasEdgePairDefect(segs))
        return true;

      // All boundaries are clean, simple, and non-crossing. Verify nesting & zero region overlap via exact witnesses.
      if (HasHierarchyOrOverlapDefect(rings, checkHierarchy))
        return true;

      return false;
    }

    private static bool HasVertexPinchDefect(Seg[] segs, Dictionary<PtKey, int> vertCounts)
    {
      var multiIdx = new Dictionary<PtKey, List<RayEntry>>();
      for (int i = 0; i < segs.Length; ++i)
      {
        Seg s = segs[i];
        var ka = new PtKey(s.A);
        if (vertCounts[ka] >= 2)
        {
          if (!multiIdx.TryGetValue(ka, out var listA))
          {
            listA = new List<RayEntry>(4);
            multiIdx[ka] = listA;
          }
          listA.Add(new RayEntry
          {
            Origin = s.A,
            Target = s.B,
            Half = GetHalfPlane(s.B.X, s.A.X, s.B.Y, s.A.Y),
            CornerId = s.CornerA
          });
        }

        var kb = new PtKey(s.B);
        if (vertCounts[kb] >= 2)
        {
          if (!multiIdx.TryGetValue(kb, out var listB))
          {
            listB = new List<RayEntry>(4);
            multiIdx[kb] = listB;
          }
          listB.Add(new RayEntry
          {
            Origin = s.B,
            Target = s.A,
            Half = GetHalfPlane(s.A.X, s.B.X, s.A.Y, s.B.Y),
            CornerId = s.CornerB
          });
        }
      }

      if (multiIdx.Count == 0) return false;

      var rayCmp = new RayEntryAngleComparer();
      var cornerStack = new List<int>(8);
      var onStack = new HashSet<int>();
      foreach (var kv in multiIdx)
      {
        List<RayEntry> rays = kv.Value;
        rays.Sort(rayCmp);
        for (int i = 0; i < rays.Count; ++i)
        {
          int next = i + 1 < rays.Count ? i + 1 : 0;
          if (CompareRayAngle(rays[i], rays[next]) == 0)
            return true; // coincident ray / 180-deg foldback / tangent overlap
        }

        // Exact O(deg) cyclic chord-interleaving stack check: two corner chords intersect iff their endpoints interleave
        cornerStack.Clear();
        onStack.Clear();
        for (int i = 0; i < rays.Count; ++i)
        {
          int cid = rays[i].CornerId;
          if (onStack.Add(cid))
          {
            cornerStack.Add(cid);
          }
          else
          {
            int topIdx = cornerStack.Count - 1;
            if (cornerStack[topIdx] != cid)
              return true;
            cornerStack.RemoveAt(topIdx);
            onStack.Remove(cid);
          }
        }
      }

      return false;
    }

    private static bool HasEdgePairDefect(Seg[] segs)
    {
      int segCount = segs.Length;
      if (segCount < 2) return false;

      int nonHorzCount = 0;
      int horzCount = 0;
      for (int i = 0; i < segCount; ++i)
      {
        if (segs[i].A.Y != segs[i].B.Y) nonHorzCount++;
        else horzCount++;
      }

      var sweepEdges = new SweepEdge[nonHorzCount];
      int[] horzOrder = horzCount > 0 ? new int[horzCount] : Array.Empty<int>();
      int ne = 0;
      int he = 0;
      for (int i = 0; i < segCount; ++i)
      {
        Seg s = segs[i];
        if (s.A.Y != s.B.Y)
        {
          bool down = s.A.Y > s.B.Y;
          sweepEdges[ne++] = new SweepEdge
          {
            Lo = down ? s.B : s.A,
            Hi = down ? s.A : s.B,
            Payload = i,
            IsDownward = down
          };
        }
        else
        {
          horzOrder[he++] = i;
        }
      }

      int[] insOrder = nonHorzCount > 0 ? new int[nonHorzCount] : Array.Empty<int>();
      int[] delOrder = nonHorzCount > 0 ? new int[nonHorzCount] : Array.Empty<int>();
      for (int i = 0; i < nonHorzCount; ++i)
      {
        insOrder[i] = i;
        delOrder[i] = i;
      }
      if (nonHorzCount > 1)
      {
        Array.Sort(insOrder, new SweepLoYXComparer(sweepEdges));
        Array.Sort(delOrder, new SweepHiYXComparer(sweepEdges));
      }
      if (horzCount > 1)
        Array.Sort(horzOrder, new HorzSegComparer(segs));

      AvlNode[] avlNodes = nonHorzCount > 0 ? new AvlNode[nonHorzCount] : Array.Empty<AvlNode>();
      int[] stack = new int[64];
      bool[] leftStack = new bool[64];
      int[] popStack = new int[64];
      int root = -1;
      int iIdx = 0;
      int dIdx = 0;
      int hIdx = 0;
      long ops = 0;

      try
      {
        while (dIdx < nonHorzCount || iIdx < nonHorzCount || hIdx < horzCount)
        {
          long nextY = long.MaxValue;
          if (dIdx < nonHorzCount && sweepEdges[delOrder[dIdx]].Hi.Y < nextY)
            nextY = sweepEdges[delOrder[dIdx]].Hi.Y;
          if (iIdx < nonHorzCount && sweepEdges[insOrder[iIdx]].Lo.Y < nextY)
            nextY = sweepEdges[insOrder[iIdx]].Lo.Y;
          if (hIdx < horzCount && segs[horzOrder[hIdx]].MinY < nextY)
            nextY = segs[horzOrder[hIdx]].MinY;

          int dEnd = dIdx;
          while (dEnd < nonHorzCount && sweepEdges[delOrder[dEnd]].Hi.Y == nextY)
            dEnd++;
          int iEnd = iIdx;
          while (iEnd < nonHorzCount && sweepEdges[insOrder[iEnd]].Lo.Y == nextY)
            iEnd++;
          int hEnd = hIdx;
          while (hEnd < horzCount && segs[horzOrder[hEnd]].MinY == nextY)
            hEnd++;

          // Step 1: Delete segments ending at nextY and test newly adjacent neighbors
          int dStart = dIdx;
          for (int di = dStart; di < dEnd; ++di)
          {
            int edgeId = delOrder[di];
            root = AvlDeleteWithNeighbors(
              sweepEdges, avlNodes, root, edgeId,
              ref stack, ref leftStack, ref popStack,
              out bool found, out int pred, out int succ, ref ops);
            if (!found)
              return true; // tree key mismatch implies an earlier crossing inverted active edge order
            if (pred >= 0 && succ >= 0)
            {
              ops++;
              if (EdgesHaveDefect(in segs[sweepEdges[pred].Payload], in segs[sweepEdges[succ].Payload]))
                return true;
            }
          }
          dIdx = dEnd;

          // Step 2: Check horizontal segments at Y == nextY before inserting edges starting at nextY.
          // Closed pinch-free rings satisfy HasVertexPinchDefect == false, so any overlapping horizontal pair
          // extends to maximal chains with at least one chain endpoint strictly inside an edge of the other,
          // which is deterministically caught by the endpoint merges (2a/2b) below.
          if (hIdx < hEnd)
          {
            int hp;

            // 2a: Horizontal vs upper endpoints ending at Y == nextY (both sorted by X)
            hp = hIdx;
            for (int di = dStart; di < dEnd; ++di)
            {
              int edgeId = delOrder[di];
              long x = sweepEdges[edgeId].Hi.X;
              while (hp < hEnd && segs[horzOrder[hp]].MaxX <= x)
                hp++;
              if (hp >= hEnd) break;
              ops++;
              if (segs[horzOrder[hp]].MinX < x &&
                  EdgesHaveDefect(in segs[horzOrder[hp]], in segs[sweepEdges[edgeId].Payload]))
                return true;
            }

            // 2b: Horizontal vs lower endpoints starting at Y == nextY (both sorted by X)
            hp = hIdx;
            for (int ii = iIdx; ii < iEnd; ++ii)
            {
              int edgeId = insOrder[ii];
              long x = sweepEdges[edgeId].Lo.X;
              while (hp < hEnd && segs[horzOrder[hp]].MaxX <= x)
                hp++;
              if (hp >= hEnd) break;
              ops++;
              if (segs[horzOrder[hp]].MinX < x &&
                  EdgesHaveDefect(in segs[horzOrder[hp]], in segs[sweepEdges[edgeId].Payload]))
                return true;
            }

            // 2c: Horizontal vs active non-horizontal edges strictly spanning nextY
            if (root >= 0)
            {
              for (int k = hIdx; k < hEnd; ++k)
              {
                int hSegIdx = horzOrder[k];
                int cand = AvlFindFirstNotLeftOfPoint(sweepEdges, avlNodes, root, new Point64(segs[hSegIdx].MinX, nextY), ref ops);
                if (cand >= 0)
                {
                  ops++;
                  if (EdgesHaveDefect(in segs[hSegIdx], in segs[sweepEdges[cand].Payload]))
                    return true;
                }
              }
            }
            hIdx = hEnd;
          }

          // Step 3: Insert segments starting at nextY and test immediate neighbors
          for (int ii = iIdx; ii < iEnd; ++ii)
          {
            int edgeId = insOrder[ii];
            root = AvlInsertWithNeighbors(
              sweepEdges, avlNodes, root, edgeId,
              ref stack, ref leftStack, out int pred, out int succ, ref ops);
            if (pred >= 0)
            {
              ops++;
              if (EdgesHaveDefect(in segs[sweepEdges[edgeId].Payload], in segs[sweepEdges[pred].Payload]))
                return true;
            }
            if (succ >= 0)
            {
              ops++;
              if (EdgesHaveDefect(in segs[sweepEdges[edgeId].Payload], in segs[sweepEdges[succ].Payload]))
                return true;
            }
          }
          iIdx = iEnd;
        }
        return false;
      }
      finally
      {
        LastHasDefectEdgeSweepOps = ops;
      }
    }

    private static bool EdgesHaveDefect(in Seg e1, in Seg e2)
    {
      if (e1.MaxX < e2.MinX || e1.MinX > e2.MaxX ||
          e1.MaxY < e2.MinY || e1.MinY > e2.MaxY)
        return false;

      bool a1c = e1.A.X == e2.A.X && e1.A.Y == e2.A.Y;
      bool a1d = e1.A.X == e2.B.X && e1.A.Y == e2.B.Y;
      bool b1c = e1.B.X == e2.A.X && e1.B.Y == e2.A.Y;
      bool b1d = e1.B.X == e2.B.X && e1.B.Y == e2.B.Y;

      if (a1c || a1d || b1c || b1d)
        return false; // Duplicate/opposite edges and same-direction rays at shared vertices are caught by HasVertexPinchDefect

      int s1 = Int192.CrossDiff(e1.A, e1.B, e1.A, e2.A).Sign;
      int s2 = Int192.CrossDiff(e1.A, e1.B, e1.A, e2.B).Sign;
      int s3 = Int192.CrossDiff(e2.A, e2.B, e2.A, e1.A).Sign;
      int s4 = Int192.CrossDiff(e2.A, e2.B, e2.A, e1.B).Sign;

      // Proper crossing
      if (((s1 > 0 && s2 < 0) || (s1 < 0 && s2 > 0)) &&
          ((s3 > 0 && s4 < 0) || (s3 < 0 && s4 > 0)))
        return true;

      // Collinear overlap or vertex on interior of opposite segment (bounds already overlap)
      if ((s1 == 0 && PointInClosedBox(e2.A, in e1)) ||
          (s2 == 0 && PointInClosedBox(e2.B, in e1)) ||
          (s3 == 0 && PointInClosedBox(e1.A, in e2)) ||
          (s4 == 0 && PointInClosedBox(e1.B, in e2)))
        return true;

      return false;
    }

    internal const int DefaultMaxRounds = 20;

    // -------------------------------------------------------------------------
    // Exact O((E + M) log E) Flat-Array AVL Y-Sweep (Hierarchy & Exterior Winding)
    // -------------------------------------------------------------------------

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int CompareActiveEdges(in SweepEdge e1, int id1, in SweepEdge e2, int id2)
    {
      if (id1 == id2) return 0;
      if (e1.Lo.Y == e2.Lo.Y)
      {
        if (e1.Lo.X != e2.Lo.X)
          return e1.Lo.X < e2.Lo.X ? -1 : 1;
        int s = Int192.CrossDiff(e1.Lo, e1.Hi, e2.Lo, e2.Hi).Sign;
        if (s != 0) return s;
        return id1.CompareTo(id2);
      }
      if (e1.Lo.Y > e2.Lo.Y)
      {
        int s = Int192.CrossDiff(e2.Lo, e2.Hi, e2.Lo, e1.Lo).Sign;
        if (s != 0) return -s;
        int sc = Int192.CrossDiff(e1.Lo, e1.Hi, e2.Lo, e2.Hi).Sign;
        return sc != 0 ? sc : id1.CompareTo(id2);
      }
      else
      {
        int s = Int192.CrossDiff(e1.Lo, e1.Hi, e1.Lo, e2.Lo).Sign;
        if (s != 0) return s;
        int sc = Int192.CrossDiff(e1.Lo, e1.Hi, e2.Lo, e2.Hi).Sign;
        return sc != 0 ? sc : id1.CompareTo(id2);
      }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsEdgeLeftOfPoint(in SweepEdge e, Point64 q)
    {
      if (e.Lo.Y == q.Y)
        return e.Lo.X < q.X;
      return Int192.CrossDiff(e.Lo, e.Hi, e.Lo, q).Sign < 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int AvlHeight(AvlNode[] nodes, int id) => id < 0 ? 0 : nodes[id].Height;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void AvlUpdateHeight(AvlNode[] nodes, int id)
    {
      int hl = AvlHeight(nodes, nodes[id].Left);
      int hr = AvlHeight(nodes, nodes[id].Right);
      nodes[id].Height = 1 + (hl >= hr ? hl : hr);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int AvlRotateLeft(AvlNode[] nodes, int x)
    {
      int y = nodes[x].Right;
      nodes[x].Right = nodes[y].Left;
      nodes[y].Left = x;
      AvlUpdateHeight(nodes, x);
      AvlUpdateHeight(nodes, y);
      return y;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int AvlRotateRight(AvlNode[] nodes, int y)
    {
      int x = nodes[y].Left;
      nodes[y].Left = nodes[x].Right;
      nodes[x].Right = y;
      AvlUpdateHeight(nodes, y);
      AvlUpdateHeight(nodes, x);
      return x;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int AvlRebalance(AvlNode[] nodes, int n)
    {
      AvlUpdateHeight(nodes, n);
      int bf = AvlHeight(nodes, nodes[n].Left) - AvlHeight(nodes, nodes[n].Right);
      if (bf > 1)
      {
        int l = nodes[n].Left;
        if (AvlHeight(nodes, nodes[l].Left) < AvlHeight(nodes, nodes[l].Right))
          nodes[n].Left = AvlRotateLeft(nodes, l);
        return AvlRotateRight(nodes, n);
      }
      if (bf < -1)
      {
        int r = nodes[n].Right;
        if (AvlHeight(nodes, nodes[r].Right) < AvlHeight(nodes, nodes[r].Left))
          nodes[n].Right = AvlRotateRight(nodes, r);
        return AvlRotateLeft(nodes, n);
      }
      return n;
    }

    private static int AvlInsert(
      SweepEdge[] edges, AvlNode[] nodes, int root, int id,
      ref int[] stack, ref bool[] leftStack, ref long ops)
    {
      nodes[id] = new AvlNode { Left = -1, Right = -1, Height = 1 };
      if (root < 0)
      {
        ops++;
        return id;
      }

      int sp = 0;
      int cur = root;
      while (cur >= 0)
      {
        ops++;
        if (sp == stack.Length)
        {
          Array.Resize(ref stack, stack.Length * 2);
          Array.Resize(ref leftStack, leftStack.Length * 2);
        }
        stack[sp] = cur;
        bool goLeft = CompareActiveEdges(in edges[id], id, in edges[cur], cur) < 0;
        leftStack[sp] = goLeft;
        sp++;
        cur = goLeft ? nodes[cur].Left : nodes[cur].Right;
      }

      int child = id;
      for (int i = sp - 1; i >= 0; --i)
      {
        int p = stack[i];
        if (leftStack[i]) nodes[p].Left = child;
        else nodes[p].Right = child;
        child = AvlRebalance(nodes, p);
      }
      return child;
    }

    private static int AvlPopMin(AvlNode[] nodes, int root, ref int[] popStack, out int minNode, ref long ops)
    {
      int sp = 0;
      int cur = root;
      while (nodes[cur].Left >= 0)
      {
        ops++;
        if (sp == popStack.Length)
          Array.Resize(ref popStack, popStack.Length * 2);
        popStack[sp++] = cur;
        cur = nodes[cur].Left;
      }
      ops++;
      minNode = cur;
      int child = nodes[cur].Right;
      for (int i = sp - 1; i >= 0; --i)
      {
        int p = popStack[i];
        nodes[p].Left = child;
        child = AvlRebalance(nodes, p);
      }
      return child;
    }

    private static int AvlDelete(
      SweepEdge[] edges, AvlNode[] nodes, int root, int id,
      ref int[] stack, ref bool[] leftStack, ref int[] popStack, ref long ops)
    {
      int sp = 0;
      int cur = root;
      while (cur >= 0 && cur != id)
      {
        ops++;
        if (sp == stack.Length)
        {
          Array.Resize(ref stack, stack.Length * 2);
          Array.Resize(ref leftStack, leftStack.Length * 2);
        }
        stack[sp] = cur;
        bool goLeft = CompareActiveEdges(in edges[id], id, in edges[cur], cur) < 0;
        leftStack[sp] = goLeft;
        sp++;
        cur = goLeft ? nodes[cur].Left : nodes[cur].Right;
      }
      // Defensive fallback: non-crossing active edges stay sorted by CompareActiveEdges
      if (cur < 0) return root;
      ops++;

      int rep;
      int curLeft = nodes[cur].Left;
      int curRight = nodes[cur].Right;
      if (curLeft < 0)
      {
        rep = curRight;
      }
      else if (curRight < 0)
      {
        rep = curLeft;
      }
      else
      {
        int newRight = AvlPopMin(nodes, curRight, ref popStack, out int succ, ref ops);
        nodes[succ].Left = curLeft;
        nodes[succ].Right = newRight;
        rep = AvlRebalance(nodes, succ);
      }

      nodes[cur] = new AvlNode { Left = -1, Right = -1, Height = 0 };
      int child = rep;
      for (int i = sp - 1; i >= 0; --i)
      {
        int p = stack[i];
        if (leftStack[i]) nodes[p].Left = child;
        else nodes[p].Right = child;
        child = AvlRebalance(nodes, p);
      }
      return child;
    }

    private static int AvlInsertWithNeighbors(
      SweepEdge[] edges, AvlNode[] nodes, int root, int id,
      ref int[] stack, ref bool[] leftStack, out int pred, out int succ, ref long ops)
    {
      pred = -1;
      succ = -1;
      nodes[id] = new AvlNode { Left = -1, Right = -1, Height = 1 };
      if (root < 0)
      {
        ops++;
        return id;
      }

      int sp = 0;
      int cur = root;
      while (cur >= 0)
      {
        ops++;
        if (sp == stack.Length)
        {
          Array.Resize(ref stack, stack.Length * 2);
          Array.Resize(ref leftStack, leftStack.Length * 2);
        }
        stack[sp] = cur;
        bool goLeft = CompareActiveEdges(in edges[id], id, in edges[cur], cur) < 0;
        if (goLeft)
          succ = cur;
        else
          pred = cur;
        leftStack[sp] = goLeft;
        sp++;
        cur = goLeft ? nodes[cur].Left : nodes[cur].Right;
      }

      int child = id;
      for (int i = sp - 1; i >= 0; --i)
      {
        int p = stack[i];
        if (leftStack[i]) nodes[p].Left = child;
        else nodes[p].Right = child;
        child = AvlRebalance(nodes, p);
      }
      return child;
    }

    private static int AvlDeleteWithNeighbors(
      SweepEdge[] edges, AvlNode[] nodes, int root, int id,
      ref int[] stack, ref bool[] leftStack, ref int[] popStack,
      out bool found, out int pred, out int succ, ref long ops)
    {
      int ancPred = -1;
      int ancSucc = -1;
      int sp = 0;
      int cur = root;
      while (cur >= 0 && cur != id)
      {
        ops++;
        if (sp == stack.Length)
        {
          Array.Resize(ref stack, stack.Length * 2);
          Array.Resize(ref leftStack, leftStack.Length * 2);
        }
        stack[sp] = cur;
        bool goLeft = CompareActiveEdges(in edges[id], id, in edges[cur], cur) < 0;
        if (goLeft)
          ancSucc = cur;
        else
          ancPred = cur;
        leftStack[sp] = goLeft;
        sp++;
        cur = goLeft ? nodes[cur].Left : nodes[cur].Right;
      }
      if (cur < 0)
      {
        found = false;
        pred = -1;
        succ = -1;
        return root;
      }
      found = true;
      ops++;

      int curLeft = nodes[cur].Left;
      int curRight = nodes[cur].Right;
      if (curLeft >= 0)
      {
        int p = curLeft;
        while (nodes[p].Right >= 0)
        {
          ops++;
          p = nodes[p].Right;
        }
        pred = p;
      }
      else
      {
        pred = ancPred;
      }

      int rep;
      if (curLeft < 0)
      {
        if (curRight >= 0)
        {
          int s = curRight;
          while (nodes[s].Left >= 0)
          {
            ops++;
            s = nodes[s].Left;
          }
          succ = s;
        }
        else
        {
          succ = ancSucc;
        }
        rep = curRight;
      }
      else if (curRight < 0)
      {
        succ = ancSucc;
        rep = curLeft;
      }
      else
      {
        int newRight = AvlPopMin(nodes, curRight, ref popStack, out int succNode, ref ops);
        succ = succNode;
        nodes[succNode].Left = curLeft;
        nodes[succNode].Right = newRight;
        rep = AvlRebalance(nodes, succNode);
      }

      nodes[cur] = new AvlNode { Left = -1, Right = -1, Height = 0 };
      int child = rep;
      for (int i = sp - 1; i >= 0; --i)
      {
        int p = stack[i];
        if (leftStack[i]) nodes[p].Left = child;
        else nodes[p].Right = child;
        child = AvlRebalance(nodes, p);
      }
      return child;
    }

    private static int AvlFindPredecessor(
      SweepEdge[] edges, AvlNode[] nodes, int root, int queryEdgeId, ref long ops)
    {
      int best = -1;
      int cur = root;
      while (cur >= 0)
      {
        ops++;
        if (CompareActiveEdges(in edges[cur], cur, in edges[queryEdgeId], queryEdgeId) < 0)
        {
          best = cur;
          cur = nodes[cur].Right;
        }
        else
        {
          cur = nodes[cur].Left;
        }
      }
      return best;
    }

    private static int AvlFindRightmostLeftOfPoint(
      SweepEdge[] edges, AvlNode[] nodes, int root, Point64 q, ref long ops)
    {
      int best = -1;
      int cur = root;
      while (cur >= 0)
      {
        ops++;
        if (IsEdgeLeftOfPoint(in edges[cur], q))
        {
          best = cur;
          cur = nodes[cur].Right;
        }
        else
        {
          cur = nodes[cur].Left;
        }
      }
      return best;
    }

    private static int AvlFindFirstNotLeftOfPoint(
      SweepEdge[] edges, AvlNode[] nodes, int root, Point64 q, ref long ops)
    {
      int best = -1;
      int cur = root;
      while (cur >= 0)
      {
        ops++;
        if (IsEdgeLeftOfPoint(in edges[cur], q))
        {
          cur = nodes[cur].Right;
        }
        else
        {
          best = cur;
          cur = nodes[cur].Left;
        }
      }
      return best;
    }

    private sealed class SweepLoYComparer : IComparer<int>
    {
      private readonly SweepEdge[] _edges;
      public SweepLoYComparer(SweepEdge[] edges) { _edges = edges; }
      public int Compare(int a, int b)
      {
        int c = _edges[a].Lo.Y.CompareTo(_edges[b].Lo.Y);
        return c != 0 ? c : a.CompareTo(b);
      }
    }

    private sealed class SweepHiYComparer : IComparer<int>
    {
      private readonly SweepEdge[] _edges;
      public SweepHiYComparer(SweepEdge[] edges) { _edges = edges; }
      public int Compare(int a, int b)
      {
        int c = _edges[a].Hi.Y.CompareTo(_edges[b].Hi.Y);
        return c != 0 ? c : a.CompareTo(b);
      }
    }

    private sealed class SweepLoYXComparer : IComparer<int>
    {
      private readonly SweepEdge[] _edges;
      public SweepLoYXComparer(SweepEdge[] edges) { _edges = edges; }
      public int Compare(int a, int b)
      {
        int c = _edges[a].Lo.Y.CompareTo(_edges[b].Lo.Y);
        if (c != 0) return c;
        c = _edges[a].Lo.X.CompareTo(_edges[b].Lo.X);
        return c != 0 ? c : a.CompareTo(b);
      }
    }

    private sealed class SweepHiYXComparer : IComparer<int>
    {
      private readonly SweepEdge[] _edges;
      public SweepHiYXComparer(SweepEdge[] edges) { _edges = edges; }
      public int Compare(int a, int b)
      {
        int c = _edges[a].Hi.Y.CompareTo(_edges[b].Hi.Y);
        if (c != 0) return c;
        c = _edges[a].Hi.X.CompareTo(_edges[b].Hi.X);
        return c != 0 ? c : a.CompareTo(b);
      }
    }

    private sealed class HorzSegComparer : IComparer<int>
    {
      private readonly Seg[] _segs;
      public HorzSegComparer(Seg[] segs) { _segs = segs; }
      public int Compare(int a, int b)
      {
        int c = _segs[a].MinY.CompareTo(_segs[b].MinY);
        if (c != 0) return c;
        c = _segs[a].MinX.CompareTo(_segs[b].MinX);
        if (c != 0) return c;
        c = _segs[a].MaxX.CompareTo(_segs[b].MaxX);
        return c != 0 ? c : a.CompareTo(b);
      }
    }

    private sealed class RingMinYEdgeComparer : IComparer<int>
    {
      private readonly List<RingInfo> _rings;
      private readonly int[] _leftmostEdge;
      private readonly SweepEdge[] _edges;
      public RingMinYEdgeComparer(List<RingInfo> rings, int[] leftmostEdge, SweepEdge[] edges)
      {
        _rings = rings;
        _leftmostEdge = leftmostEdge;
        _edges = edges;
      }
      public int Compare(int r1, int r2)
      {
        int c = _rings[r1].MinY.CompareTo(_rings[r2].MinY);
        if (c != 0) return c;
        c = CompareActiveEdges(in _edges[_leftmostEdge[r1]], _leftmostEdge[r1], in _edges[_leftmostEdge[r2]], _leftmostEdge[r2]);
        return c != 0 ? c : r1.CompareTo(r2);
      }
    }

    private static void ComputeRingNestingBySweep(
      List<RingInfo> rings,
      out int[] wOut,
      out int[] container,
      out bool valid,
      out long sweepOps)
    {
      int m = rings.Count;
      wOut = new int[m];
      container = new int[m];
      for (int i = 0; i < m; ++i) container[i] = -1;
      sweepOps = 0;
      valid = true;

      int nonHorzCount = 0;
      for (int r = 0; r < m; ++r)
      {
        Path64 p = rings[r].Path;
        int n = p.Count;
        for (int i = 0; i < n; ++i)
        {
          if (p[i].Y != p[i + 1 < n ? i + 1 : 0].Y)
            nonHorzCount++;
        }
      }
      // Defensive invariant: non-zero-area simple rings always have >= 2 non-horizontal edges
      if (nonHorzCount == 0)
      {
        valid = false;
        return;
      }

      var sweepEdges = new SweepEdge[nonHorzCount];
      var leftmostEdge = new int[m];
      int ei = 0;
      for (int r = 0; r < m; ++r)
      {
        long rMinY = rings[r].MinY;
        Path64 p = rings[r].Path;
        int n = p.Count;
        int best = -1;
        for (int i = 0; i < n; ++i)
        {
          Point64 a = p[i];
          Point64 b = p[i + 1 < n ? i + 1 : 0];
          if (a.Y == b.Y) continue;
          bool isDownward = a.Y > b.Y;
          Point64 lo = isDownward ? b : a;
          Point64 hi = isDownward ? a : b;
          sweepEdges[ei] = new SweepEdge
          {
            Lo = lo,
            Hi = hi,
            Payload = r,
            IsDownward = isDownward
          };
          if (lo.Y == rMinY && (best < 0 || CompareActiveEdges(in sweepEdges[ei], ei, in sweepEdges[best], best) < 0))
            best = ei;
          ei++;
        }
        // Defensive invariant: every non-horizontal ring achieves its minimum Y on a non-horizontal edge
        if (best < 0)
        {
          valid = false;
          return;
        }
        leftmostEdge[r] = best;
      }

      for (int r = 0; r < m; ++r)
      {
        bool ringCCW = rings[r].TwiceArea.Sign > 0;
        if (sweepEdges[leftmostEdge[r]].IsDownward != ringCCW)
        {
          valid = false;
          return;
        }
      }

      int[] insOrder = new int[nonHorzCount];
      int[] delOrder = new int[nonHorzCount];
      for (int i = 0; i < nonHorzCount; ++i)
      {
        insOrder[i] = i;
        delOrder[i] = i;
      }
      Array.Sort(insOrder, new SweepLoYComparer(sweepEdges));
      Array.Sort(delOrder, new SweepHiYComparer(sweepEdges));

      int[] ringByY = new int[m];
      for (int r = 0; r < m; ++r) ringByY[r] = r;
      Array.Sort(ringByY, new RingMinYEdgeComparer(rings, leftmostEdge, sweepEdges));

      var avlNodes = new AvlNode[nonHorzCount];
      var stack = new int[64];
      var leftStack = new bool[64];
      var popStack = new int[64];
      int root = -1;
      var processed = new bool[m];
      int iIdx = 0;
      int dIdx = 0;
      int qIdx = 0;

      while (qIdx < m)
      {
        long nextY = rings[ringByY[qIdx]].MinY;
        if (dIdx < nonHorzCount && sweepEdges[delOrder[dIdx]].Hi.Y < nextY)
          nextY = sweepEdges[delOrder[dIdx]].Hi.Y;
        if (iIdx < nonHorzCount && sweepEdges[insOrder[iIdx]].Lo.Y < nextY)
          nextY = sweepEdges[insOrder[iIdx]].Lo.Y;

        while (dIdx < nonHorzCount && sweepEdges[delOrder[dIdx]].Hi.Y == nextY)
        {
          root = AvlDelete(sweepEdges, avlNodes, root, delOrder[dIdx], ref stack, ref leftStack, ref popStack, ref sweepOps);
          dIdx++;
        }

        while (iIdx < nonHorzCount && sweepEdges[insOrder[iIdx]].Lo.Y == nextY)
        {
          root = AvlInsert(sweepEdges, avlNodes, root, insOrder[iIdx], ref stack, ref leftStack, ref sweepOps);
          iIdx++;
        }

        while (qIdx < m && rings[ringByY[qIdx]].MinY == nextY)
        {
          int r = ringByY[qIdx];
          int predEdge = AvlFindPredecessor(sweepEdges, avlNodes, root, leftmostEdge[r], ref sweepOps);
          if (predEdge < 0)
          {
            wOut[r] = 0;
            container[r] = -1;
          }
          else
          {
            int rp = sweepEdges[predEdge].Payload;
            // Defensive invariant: predecessor ring has Lo.Y <= ring[r].MinY and earlier leftmost edge
            if (!processed[rp])
            {
              valid = false;
              return;
            }
            bool rpIsCCW = rings[rp].TwiceArea.Sign > 0;
            bool insideRp = (sweepEdges[predEdge].IsDownward == rpIsCCW);
            if (insideRp)
            {
              wOut[r] = wOut[rp] + (rpIsCCW ? 1 : -1);
              container[r] = rp;
            }
            else
            {
              wOut[r] = wOut[rp];
              container[r] = container[rp];
            }
          }
          processed[r] = true;
          qIdx++;
        }
      }
    }

    private static bool HasHierarchyOrOverlapDefect(List<RingInfo> rings, bool checkHierarchy)
    {
      int m = rings.Count;
      // Defensive invariant: a top-level single ring always has ParentIdx == -1 when collected from PolyTree64
      if (m == 1)
        return rings[0].TwiceArea.Sign < 0 || (checkHierarchy && rings[0].ParentIdx != -1);

      ComputeRingNestingBySweep(rings, out int[] wOut, out int[] container, out bool valid, out long sweepOps);
      LastHasDefectSweepOps = sweepOps;
      if (!valid)
        return true;

      for (int r = 0; r < m; ++r)
      {
        int expectedWOut = rings[r].TwiceArea.Sign > 0 ? 0 : 1;
        if (wOut[r] != expectedWOut)
          return true;
        if (checkHierarchy && container[r] != rings[r].ParentIdx)
          return true;
      }

      return false;
    }

    // -------------------------------------------------------------------------
    // Public Entry Points: Exact Iterated Snap-Rounding + DCEL Repair
    // -------------------------------------------------------------------------

    public static bool RepairTree(PolyTree64 tree, bool preserveCollinear, int maxRounds = DefaultMaxRounds)
    {
      LastRepairRounds = 0;
      var inputPaths = new List<Path64>();
      CollectTreePaths(tree, inputPaths);
      tree.Clear();
      if (inputPaths.Count == 0) return true;

      bool trackArea = RepairEventLog != null;
      Int192 preTwice = trackArea ? SumExactTwiceArea(inputPaths) : Int192.Zero;

      List<RingInfo>? repaired = BuildRepairedRings(inputPaths, preserveCollinear, maxRounds);
      if (repaired == null) return false;
      if (repaired.Count == 0)
      {
        if (trackArea) RecordRepairAreaEvent(preTwice, Int192.Zero);
        return true;
      }

      // Sort by absolute area descending with deterministic bbox/sign/vertex tie-breakers
      repaired.Sort((a, b) =>
      {
        int cmp = b.TwiceArea.Abs().CompareTo(a.TwiceArea.Abs());
        if (cmp != 0) return cmp;
        cmp = a.MinX.CompareTo(b.MinX);
        if (cmp != 0) return cmp;
        cmp = a.MinY.CompareTo(b.MinY);
        if (cmp != 0) return cmp;
        cmp = a.MaxX.CompareTo(b.MaxX);
        if (cmp != 0) return cmp;
        cmp = a.MaxY.CompareTo(b.MaxY);
        if (cmp != 0) return cmp;
        cmp = b.TwiceArea.Sign.CompareTo(a.TwiceArea.Sign);
        if (cmp != 0) return cmp;
        cmp = a.Path.Count.CompareTo(b.Path.Count);
        if (cmp != 0) return cmp;
        for (int vi = 0; vi < a.Path.Count; ++vi)
        {
          cmp = a.Path[vi].X.CompareTo(b.Path[vi].X);
          if (cmp != 0) return cmp;
          cmp = a.Path[vi].Y.CompareTo(b.Path[vi].Y);
          if (cmp != 0) return cmp;
        }
        return 0;
      });
      if (!AssignParentRings(repaired))
      {
        tree.Clear();
        return false;
      }

      var treeNodes = new PolyPath64[repaired.Count];
      for (int i = 0; i < repaired.Count; ++i)
      {
        int p = repaired[i].ParentIdx;
        if (p < 0)
        {
          treeNodes[i] = (PolyPath64) tree.AddChild(repaired[i].Path);
        }
        else
        {
          // Defensive invariant: rings are sorted by |area| descending so strictly enclosing parent p < i
          if (p >= i)
          {
            tree.Clear();
            return false;
          }
          treeNodes[i] = (PolyPath64) treeNodes[p].AddChild(repaired[i].Path);
        }
      }

      if (tree.Count > 0 && HasDefect(tree))
      {
        tree.Clear();
        return false;
      }

      if (trackArea)
      {
        Int192 postTwice = Int192.Zero;
        for (int i = 0; i < repaired.Count; ++i)
          postTwice += repaired[i].TwiceArea;
        RecordRepairAreaEvent(preTwice, postTwice);
      }
      return true;
    }

    public static bool RepairPaths(Paths64 paths, bool preserveCollinear, int maxRounds = DefaultMaxRounds)
    {
      LastRepairRounds = 0;
      if (paths.Count == 0) return true;
      var inputPaths = new List<Path64>(paths);
      paths.Clear();

      bool trackArea = RepairEventLog != null;
      Int192 preTwice = trackArea ? SumExactTwiceArea(inputPaths) : Int192.Zero;

      List<RingInfo>? repaired = BuildRepairedRings(inputPaths, preserveCollinear, maxRounds);
      if (repaired == null) return false;
      for (int i = 0; i < repaired.Count; ++i)
        paths.Add(repaired[i].Path);

      if (paths.Count > 0 && HasDefect(paths))
      {
        paths.Clear();
        return false;
      }

      if (trackArea)
      {
        Int192 postTwice = Int192.Zero;
        for (int i = 0; i < repaired.Count; ++i)
          postTwice += repaired[i].TwiceArea;
        RecordRepairAreaEvent(preTwice, postTwice);
      }
      return true;
    }

    private static void CollectTreePaths(PolyPath64 node, List<Path64> output)
    {
      for (int i = 0; i < node.Count; ++i)
      {
        PolyPath64 child = node.Child(i);
        if (child.Polygon != null)
          output.Add(child.Polygon);
        if (child.Count > 0)
          CollectTreePaths(child, output);
      }
    }

    private static List<RingInfo>? BuildRepairedRings(List<Path64> inputPaths, bool preserveCollinear, int maxRounds)
    {
      LastRepairRounds = 0;
      var segs = new List<Seg>();
      for (int r = 0; r < inputPaths.Count; ++r)
      {
        Path64 p = inputPaths[r];
        int n = p.Count;
        if (n < 3) continue;
        for (int i = 0; i < n; ++i)
        {
          Point64 a = p[i];
          Point64 b = p[i + 1 < n ? i + 1 : 0];
          if (a.X == b.X && a.Y == b.Y) continue;
          var s = new Seg { A = a, B = b, Weight = 1 };
          s.ComputeBounds();
          segs.Add(s);
        }
      }

      segs = CanonicalizeAndFoldSegments(segs);
      if (segs.Count == 0) return new List<RingInfo>();

      // Phase 2: Iterated integer-grid snap-rounding (<= maxRounds rounds)
      bool converged = false;
      for (int round = 0; round < maxRounds; ++round)
      {
        LastRepairRounds = round + 1;
        if (segs.Count == 0)
        {
          converged = true;
          break;
        }
        Seg[] segArr = segs.ToArray();
        int[] order = new int[segArr.Length];
        for (int i = 0; i < order.Length; ++i) order[i] = i;
        var nodes = new List<BvhNode>(segArr.Length * 2);
        BuildBvh(segArr, order, 0, order.Length, nodes);

        var splits = new Dictionary<int, List<Point64>>();
        var hotPixels = new HashSet<PtKey>();
        for (int i = 0; i < segArr.Length; ++i)
        {
          hotPixels.Add(new PtKey(segArr[i].A));
          hotPixels.Add(new PtKey(segArr[i].B));
        }

        // 2a. Pairwise crossing intersections + collinear segment endpoint overlap splits
        int[] stack = new int[128];
        for (int i = 0; i < segArr.Length; ++i)
        {
          Seg s1 = segArr[i];
          int sp = 0;
          stack[sp++] = 0;
          while (sp > 0)
          {
            BvhNode node = nodes[stack[--sp]];
            if (node.MaxX < s1.MinX || node.MinX > s1.MaxX ||
                node.MaxY < s1.MinY || node.MinY > s1.MaxY)
              continue;

            if (node.RightOrCount < 0)
            {
              int start = node.LeftOrStart;
              int end = start + (~node.RightOrCount);
              for (int k = start; k < end; ++k)
              {
                int j = order[k];
                if (j <= i) continue;
                CollectPairSplits(in segArr[i], in segArr[j], i, j, splits, hotPixels);
              }
            }
            else
            {
              if (sp + 2 >= stack.Length)
                Array.Resize(ref stack, stack.Length * 2);
              stack[sp++] = node.LeftOrStart;
              stack[sp++] = node.RightOrCount;
            }
          }
        }

        // 2b. Hot-pixel splits: every hot pixel inside OPEN unit square of another segment splits that segment
        foreach (PtKey pk in hotPixels)
        {
          Point64 v = pk.ToPoint64();
          int sp = 0;
          stack[sp++] = 0;
          while (sp > 0)
          {
            BvhNode node = nodes[stack[--sp]];
            if (v.X < node.MinX || v.X > node.MaxX ||
                v.Y < node.MinY || v.Y > node.MaxY)
              continue;

            if (node.RightOrCount < 0)
            {
              int start = node.LeftOrStart;
              int end = start + (~node.RightOrCount);
              for (int k = start; k < end; ++k)
              {
                int idx = order[k];
                Seg s = segArr[idx];
                if (v.X < s.MinX || v.X > s.MaxX || v.Y < s.MinY || v.Y > s.MaxY)
                  continue;
                if ((v.X == s.A.X && v.Y == s.A.Y) || (v.X == s.B.X && v.Y == s.B.Y))
                  continue;
                if (IsInsideOpenUnitPixel(s.A, s.B, v))
                  AddSplitPoint(splits, idx, v);
              }
            }
            else
            {
              if (sp + 2 >= stack.Length)
                Array.Resize(ref stack, stack.Length * 2);
              stack[sp++] = node.LeftOrStart;
              stack[sp++] = node.RightOrCount;
            }
          }
        }

        if (splits.Count == 0)
        {
          converged = true;
          break;
        }

        var nextSegs = new List<Seg>(segArr.Length + splits.Count * 2);
        bool changed = false;
        for (int i = 0; i < segArr.Length; ++i)
        {
          Seg s = segArr[i];
          if (!splits.TryGetValue(i, out List<Point64>? pts) || pts.Count == 0)
          {
            nextSegs.Add(s);
            continue;
          }

          Point64 origin = s.A;
          Point64 dest = s.B;
          pts.Sort((p1, p2) =>
          {
            int c = DotDiff(origin, p1, origin, dest).CompareTo(DotDiff(origin, p2, origin, dest));
            if (c != 0) return c;
            int cx = p1.X.CompareTo(p2.X);
            return cx != 0 ? cx : p1.Y.CompareTo(p2.Y);
          });

          Point64 cur = origin;
          for (int p = 0; p < pts.Count; ++p)
          {
            Point64 pt = pts[p];
            if ((pt.X == cur.X && pt.Y == cur.Y) || (pt.X == dest.X && pt.Y == dest.Y))
              continue;
            var sub = new Seg { A = cur, B = pt, Weight = s.Weight };
            sub.ComputeBounds();
            nextSegs.Add(sub);
            cur = pt;
            changed = true;
          }
          if (cur.X != dest.X || cur.Y != dest.Y)
          {
            var last = new Seg { A = cur, B = dest, Weight = s.Weight };
            last.ComputeBounds();
            nextSegs.Add(last);
          }
        }

        segs = CanonicalizeAndFoldSegments(nextSegs);
        if (segs.Count == 0 || !changed)
        {
          converged = true;
          break;
        }
      }

      if (!converged) return null;
      if (segs.Count == 0) return new List<RingInfo>();

      // Phase 3: Planar DCEL extraction + exact exterior winding + winding > 0 ring extraction
      List<Path64> extracted = ExtractBoundaryCyclesDcel(segs, out bool complete);
      if (!complete) return null;
      if (extracted.Count == 0) return new List<RingInfo>();

      if (!preserveCollinear)
        SimplifyCollinearNonPinchVertices(extracted);

      var rings = new List<RingInfo>(extracted.Count);
      for (int i = 0; i < extracted.Count; ++i)
      {
        Path64 p = extracted[i];
        Int192 ta = InternalClipper.ExactTwiceArea(p);
        if (ta.IsZero || p.Count < 3) continue;
        Rect64 b = ComputeBounds(p);
        rings.Add(new RingInfo
        {
          Path = p,
          TwiceArea = ta,
          MinX = b.left,
          MinY = b.top,
          MaxX = b.right,
          MaxY = b.bottom,
          Depth = 0,
          ParentIdx = -1
        });
      }
      return rings;
    }

    private static List<Seg> CanonicalizeAndFoldSegments(List<Seg> input)
    {
      var map = new Dictionary<(PtKey Lo, PtKey Hi), int>(input.Count);
      for (int i = 0; i < input.Count; ++i)
      {
        Seg s = input[i];
        if ((s.A.X == s.B.X && s.A.Y == s.B.Y) || s.Weight == 0) continue;
        var ka = new PtKey(s.A);
        var kb = new PtKey(s.B);
        bool forward = ka.CompareTo(kb) < 0;
        var key = forward ? (ka, kb) : (kb, ka);
        int signedW = forward ? s.Weight : -s.Weight;
        if (map.TryGetValue(key, out int prev))
          map[key] = prev + signedW;
        else
          map[key] = signedW;
      }

      var result = new List<Seg>(map.Count);
      foreach (var kv in map)
      {
        int w = kv.Value;
        if (w == 0) continue;
        Seg s;
        if (w > 0)
          s = new Seg { A = kv.Key.Lo.ToPoint64(), B = kv.Key.Hi.ToPoint64(), Weight = w };
        else
          s = new Seg { A = kv.Key.Hi.ToPoint64(), B = kv.Key.Lo.ToPoint64(), Weight = -w };
        s.ComputeBounds();
        result.Add(s);
      }
      return result;
    }

    private static void CollectPairSplits(
      in Seg e1, in Seg e2, int idx1, int idx2,
      Dictionary<int, List<Point64>> splits, HashSet<PtKey> hotPixels)
    {
      if (e1.MaxX < e2.MinX || e1.MinX > e2.MaxX ||
          e1.MaxY < e2.MinY || e1.MinY > e2.MaxY)
        return;

      bool shareA = (e1.A.X == e2.A.X && e1.A.Y == e2.A.Y) || (e1.A.X == e2.B.X && e1.A.Y == e2.B.Y);
      bool shareB = (e1.B.X == e2.A.X && e1.B.Y == e2.A.Y) || (e1.B.X == e2.B.X && e1.B.Y == e2.B.Y);

      if (shareA || shareB)
      {
        if (shareA && shareB) return; // already folded
        Point64 v = shareA ? e1.A : e1.B;
        Point64 p1 = shareA ? e1.B : e1.A;
        Point64 p2 = (e2.A.X == v.X && e2.A.Y == v.Y) ? e2.B : e2.A;
        if (Int192.CrossDiff(v, p1, v, p2).IsZero && DotDiff(v, p1, v, p2).Sign > 0)
        {
          if (DotDiff(v, p2, v, p1).CompareTo(DotDiff(v, p1, v, p1)) < 0)
            AddSplitPoint(splits, idx1, p2);
          else
            AddSplitPoint(splits, idx2, p1);
        }
        return;
      }

      int s1 = Int192.CrossDiff(e1.A, e1.B, e1.A, e2.A).Sign;
      int s2 = Int192.CrossDiff(e1.A, e1.B, e1.A, e2.B).Sign;
      int s3 = Int192.CrossDiff(e2.A, e2.B, e2.A, e1.A).Sign;
      int s4 = Int192.CrossDiff(e2.A, e2.B, e2.A, e1.B).Sign;

      if (((s1 > 0 && s2 < 0) || (s1 < 0 && s2 > 0)) &&
          ((s3 > 0 && s4 < 0) || (s3 < 0 && s4 > 0)))
      {
        if (InternalClipper.GetLineIntersectPt(e1.A, e1.B, e2.A, e2.B, out Point64 ip))
        {
          hotPixels.Add(new PtKey(ip));
          if ((ip.X != e1.A.X || ip.Y != e1.A.Y) && (ip.X != e1.B.X || ip.Y != e1.B.Y))
            AddSplitPoint(splits, idx1, ip);
          if ((ip.X != e2.A.X || ip.Y != e2.A.Y) && (ip.X != e2.B.X || ip.Y != e2.B.Y))
            AddSplitPoint(splits, idx2, ip);
        }
        return;
      }

      if (s1 == 0 && s2 == 0)
      {
        if (PointInStrictInteriorBox(e2.A, in e1)) AddSplitPoint(splits, idx1, e2.A);
        if (PointInStrictInteriorBox(e2.B, in e1)) AddSplitPoint(splits, idx1, e2.B);
        if (PointInStrictInteriorBox(e1.A, in e2)) AddSplitPoint(splits, idx2, e1.A);
        if (PointInStrictInteriorBox(e1.B, in e2)) AddSplitPoint(splits, idx2, e1.B);
      }
      else
      {
        if (s1 == 0 && PointInClosedBox(e2.A, in e1)) AddSplitPoint(splits, idx1, e2.A);
        if (s2 == 0 && PointInClosedBox(e2.B, in e1)) AddSplitPoint(splits, idx1, e2.B);
        if (s3 == 0 && PointInClosedBox(e1.A, in e2)) AddSplitPoint(splits, idx2, e1.A);
        if (s4 == 0 && PointInClosedBox(e1.B, in e2)) AddSplitPoint(splits, idx2, e1.B);
      }
    }

    private static void AddSplitPoint(Dictionary<int, List<Point64>> splits, int edgeIdx, Point64 pt)
    {
      if (!splits.TryGetValue(edgeIdx, out List<Point64>? list))
      {
        list = new List<Point64>(2);
        splits[edgeIdx] = list;
      }
      list.Add(pt);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static bool IsInsideOpenUnitPixel(Point64 a, Point64 b, Point64 v)
    {
      Int192 twiceAbsCross = Int192.CrossDiff(v, a, v, b).Abs().ShiftLeft1();
      ulong dx = b.X < a.X ? unchecked((ulong) a.X - (ulong) b.X) : unchecked((ulong) b.X - (ulong) a.X);
      ulong dy = b.Y < a.Y ? unchecked((ulong) a.Y - (ulong) b.Y) : unchecked((ulong) b.Y - (ulong) a.Y);
      ulong sum = unchecked(dx + dy);
      Int192 manhattan = sum < dx
        ? new Int192(sum, 1UL, 0L)
        : new Int192(sum, 0UL, 0L);
      return twiceAbsCross < manhattan;
    }

    // -------------------------------------------------------------------------
    // Phase 3: Planar DCEL Half-Edge Arrangement & Solid Boundary Extraction
    // -------------------------------------------------------------------------

    private static List<Path64> ExtractBoundaryCyclesDcel(List<Seg> segs, out bool complete)
    {
      complete = true;
      LastOutsideFaceSweepOps = 0;
      var ptToId = new Dictionary<PtKey, int>(segs.Count * 2);
      var coords = new List<Point64>(segs.Count * 2);
      int GetVertId(Point64 pt)
      {
        var k = new PtKey(pt);
        if (!ptToId.TryGetValue(k, out int id))
        {
          id = coords.Count;
          ptToId[k] = id;
          coords.Add(pt);
        }
        return id;
      }

      int eCount = segs.Count;
      var uIds = new int[eCount];
      var vIds = new int[eCount];
      var deg = new int[eCount * 2];
      for (int i = 0; i < eCount; ++i)
      {
        int u = GetVertId(segs[i].A);
        int v = GetVertId(segs[i].B);
        uIds[i] = u;
        vIds[i] = v;
        deg[u]++;
        deg[v]++;
      }

      int numVerts = coords.Count;
      // Prune dangling degree-1 vertices (whiskers cannot enclose nonzero area)
      bool[] alive = new bool[eCount];
      for (int i = 0; i < eCount; ++i) alive[i] = true;
      var vertEdges = new List<int>[numVerts];
      for (int v = 0; v < numVerts; ++v)
        vertEdges[v] = new List<int>(deg[v]);
      for (int i = 0; i < eCount; ++i)
      {
        vertEdges[uIds[i]].Add(i);
        vertEdges[vIds[i]].Add(i);
      }

      var pruneQueue = new Queue<int>();
      for (int v = 0; v < numVerts; ++v)
        if (deg[v] == 1) pruneQueue.Enqueue(v);

      while (pruneQueue.Count > 0)
      {
        int v = pruneQueue.Dequeue();
        if (deg[v] != 1) continue;
        int eFound = -1;
        List<int> ve = vertEdges[v];
        for (int k = 0; k < ve.Count; ++k)
        {
          if (alive[ve[k]]) { eFound = ve[k]; break; }
        }
        if (eFound < 0) continue;
        alive[eFound] = false;
        int other = uIds[eFound] == v ? vIds[eFound] : uIds[eFound];
        deg[v]--;
        deg[other]--;
        if (deg[other] == 1)
          pruneQueue.Enqueue(other);
      }

      int aliveCount = 0;
      for (int i = 0; i < eCount; ++i)
        if (alive[i]) aliveCount++;
      if (aliveCount == 0) return new List<Path64>();

      int numHalf = aliveCount * 2;
      var he = new HalfEdge[numHalf];
      var vertOut = new List<int>[numVerts];
      for (int v = 0; v < numVerts; ++v)
        if (deg[v] > 0) vertOut[v] = new List<int>(deg[v]);

      int hIdx = 0;
      for (int i = 0; i < eCount; ++i)
      {
        if (!alive[i]) continue;
        int u = uIds[i];
        int v = vIds[i];
        int w = segs[i].Weight;
        int h0 = hIdx;
        int h1 = hIdx + 1;
        he[h0] = new HalfEdge { FromV = u, ToV = v, Weight = w, LeftFace = -1, Next = -1 };
        he[h1] = new HalfEdge { FromV = v, ToV = u, Weight = -w, LeftFace = -1, Next = -1 };
        vertOut[u].Add(h0);
        vertOut[v].Add(h1);
        hIdx += 2;
      }

      // Sort outgoing half-edges CCW around every live vertex
      for (int v = 0; v < numVerts; ++v)
      {
        List<int>? list = vertOut[v];
        if (list == null || list.Count <= 1)
        {
          if (list != null && list.Count == 1)
            he[list[0]].VertSortedPos = 0;
          continue;
        }
        Point64 origin = coords[v];
        list.Sort((a, b) =>
        {
          int cmp = CompareHalfEdgeAngle(origin, coords[he[a].ToV], coords[he[b].ToV]);
          return cmp != 0 ? cmp : a.CompareTo(b);
        });
        for (int k = 0; k < list.Count; ++k)
          he[list[k]].VertSortedPos = k;
      }

      // Wire DCEL left-face next pointers: arriving at v on h, twin is h^1, step prev (CW) in CCW list
      for (int h = 0; h < numHalf; ++h)
      {
        int v = he[h].ToV;
        List<int> vo = vertOut[v];
        int pos = he[h ^ 1].VertSortedPos;
        int prevPos = pos == 0 ? vo.Count - 1 : pos - 1;
        he[h].Next = vo[prevPos];
      }

      // Trace connected components of vertices for exact W_ext ray casts
      int[] compOfVert = new int[numVerts];
      for (int v = 0; v < numVerts; ++v) compOfVert[v] = -1;
      var compMinVert = new List<int>();
      var bfsQueue = new Queue<int>();
      for (int v = 0; v < numVerts; ++v)
      {
        if (vertOut[v] == null || vertOut[v].Count == 0 || compOfVert[v] >= 0) continue;
        int cid = compMinVert.Count;
        int bestV = v;
        Point64 bestPt = coords[v];
        compOfVert[v] = cid;
        bfsQueue.Enqueue(v);
        while (bfsQueue.Count > 0)
        {
          int cur = bfsQueue.Dequeue();
          Point64 cp = coords[cur];
          if (cp.X < bestPt.X || (cp.X == bestPt.X && cp.Y < bestPt.Y))
          {
            bestPt = cp;
            bestV = cur;
          }
          List<int> vo = vertOut[cur];
          for (int k = 0; k < vo.Count; ++k)
          {
            int nxt = he[vo[k]].ToV;
            if (compOfVert[nxt] < 0)
            {
              compOfVert[nxt] = cid;
              bfsQueue.Enqueue(nxt);
            }
          }
        }
        compMinVert.Add(bestV);
      }

      // Trace face cycles
      var faceRepEdge = new List<int>();
      for (int h = 0; h < numHalf; ++h)
      {
        if (he[h].LeftFace >= 0) continue;
        int fid = faceRepEdge.Count;
        faceRepEdge.Add(h);
        int cur = h;
        do
        {
          he[cur].LeftFace = fid;
          cur = he[cur].Next;
        } while (cur != h);
      }

      int numFaces = faceRepEdge.Count;
      int[] faceWinding = new int[numFaces];
      bool[] faceVisited = new bool[numFaces];
      var faceQueue = new Queue<int>();

      // Determine each component's exterior face winding via O((E + C) log E) AVL Y-sweep when numComps > 1
      int numComps = compMinVert.Count;
      int[]? compParentFace = null;
      int[]? compProcessOrder = null;
      if (numComps > 1)
      {
        int nonHorzCount = 0;
        for (int h = 0; h < numHalf; h += 2)
        {
          if (coords[he[h].FromV].Y != coords[he[h].ToV].Y)
            nonHorzCount++;
        }
        if (nonHorzCount == 0)
        {
          complete = false;
          return new List<Path64>();
        }

        var sweepEdges = new SweepEdge[nonHorzCount];
        int sei = 0;
        for (int h = 0; h < numHalf; h += 2)
        {
          Point64 pA = coords[he[h].FromV];
          Point64 pB = coords[he[h].ToV];
          if (pA.Y == pB.Y) continue;
          bool down = pA.Y > pB.Y;
          sweepEdges[sei++] = new SweepEdge
          {
            Lo = down ? pB : pA,
            Hi = down ? pA : pB,
            Payload = down ? h : (h ^ 1), // downward half-edge has +X (east) on its LeftFace
            IsDownward = down
          };
        }

        int[] insOrder = new int[nonHorzCount];
        int[] delOrder = new int[nonHorzCount];
        for (int i = 0; i < nonHorzCount; ++i)
        {
          insOrder[i] = i;
          delOrder[i] = i;
        }
        Array.Sort(insOrder, new SweepLoYComparer(sweepEdges));
        Array.Sort(delOrder, new SweepHiYComparer(sweepEdges));

        int[] compByY = new int[numComps];
        for (int c = 0; c < numComps; ++c) compByY[c] = c;
        Array.Sort(compByY, new VertByYThenXComparer(coords, compMinVert));

        compParentFace = new int[numComps];
        var avlNodes = new AvlNode[nonHorzCount];
        var stack = new int[64];
        var leftStack = new bool[64];
        var popStack = new int[64];
        int root = -1;
        int iIdx = 0;
        int dIdx = 0;
        int qIdx = 0;
        long sweepOps = 0;

        while (qIdx < numComps)
        {
          long nextY = coords[compMinVert[compByY[qIdx]]].Y;
          if (dIdx < nonHorzCount && sweepEdges[delOrder[dIdx]].Hi.Y < nextY)
            nextY = sweepEdges[delOrder[dIdx]].Hi.Y;
          if (iIdx < nonHorzCount && sweepEdges[insOrder[iIdx]].Lo.Y < nextY)
            nextY = sweepEdges[insOrder[iIdx]].Lo.Y;

          while (dIdx < nonHorzCount && sweepEdges[delOrder[dIdx]].Hi.Y == nextY)
          {
            root = AvlDelete(sweepEdges, avlNodes, root, delOrder[dIdx], ref stack, ref leftStack, ref popStack, ref sweepOps);
            dIdx++;
          }

          while (iIdx < nonHorzCount && sweepEdges[insOrder[iIdx]].Lo.Y == nextY)
          {
            root = AvlInsert(sweepEdges, avlNodes, root, insOrder[iIdx], ref stack, ref leftStack, ref sweepOps);
            iIdx++;
          }

          while (qIdx < numComps && coords[compMinVert[compByY[qIdx]]].Y == nextY)
          {
            int cid = compByY[qIdx];
            Point64 q = coords[compMinVert[cid]];
            int bestEdge = AvlFindRightmostLeftOfPoint(sweepEdges, avlNodes, root, q, ref sweepOps);
            compParentFace[cid] = bestEdge >= 0 ? he[sweepEdges[bestEdge].Payload].LeftFace : -1;
            qIdx++;
          }
        }
        LastOutsideFaceSweepOps = sweepOps;

        compProcessOrder = new int[numComps];
        for (int c = 0; c < numComps; ++c) compProcessOrder[c] = c;
        Array.Sort(compProcessOrder, new VertByXThenYComparer(coords, compMinVert));
      }

      for (int ci = 0; ci < numComps; ++ci)
      {
        int cid = compProcessOrder != null ? compProcessOrder[ci] : ci;
        int vmin = compMinVert[cid];
        List<int> vo = vertOut[vmin];
        // Pick outgoing half-edge whose left face is unbounded exterior of component cid:
        // At min-X then min-Y, outgoing angles lie in (-90, +90]. In sorted order (half=0 then half=1),
        // last of half=0 (<= 90 deg) has exterior on its left; if all edges are in half=1, last of all.
        int extHe = vo[vo.Count - 1];
        for (int k = vo.Count - 1; k >= 0; --k)
        {
          int cand = vo[k];
          Point64 toPt = coords[he[cand].ToV];
          if (GetHalfPlane(toPt.X, coords[vmin].X, toPt.Y, coords[vmin].Y) == 0)
          {
            extHe = cand;
            break;
          }
        }

        int extFace = he[extHe].LeftFace;
        int wExt = 0;
        if (compParentFace != null)
        {
          int pf = compParentFace[cid];
          if (pf >= 0)
          {
            if (!faceVisited[pf])
            {
              complete = false;
              return new List<Path64>();
            }
            wExt = faceWinding[pf];
          }
        }

        faceWinding[extFace] = wExt;
        faceVisited[extFace] = true;
        faceQueue.Enqueue(extFace);
        while (faceQueue.Count > 0)
        {
          int f = faceQueue.Dequeue();
          int rep = faceRepEdge[f];
          int cur = rep;
          do
          {
            int twinFace = he[cur ^ 1].LeftFace;
            if (!faceVisited[twinFace])
            {
              faceVisited[twinFace] = true;
              faceWinding[twinFace] = faceWinding[f] - he[cur].Weight;
              faceQueue.Enqueue(twinFace);
            }
            cur = he[cur].Next;
          } while (cur != rep);
        }
      }

      // Select kept directed boundary edges: W(left) > 0 && W(right) <= 0
      bool[] isKept = new bool[numHalf];
      for (int h = 0; h < numHalf; ++h)
      {
        int wl = faceWinding[he[h].LeftFace];
        int wr = faceWinding[he[h ^ 1].LeftFace];
        if (wl > 0 && wr <= 0)
          isKept[h] = true;
      }

      // Group DCEL faces into connected Solid (W > 0) and Void (W <= 0) regions across shared edges
      int[] faceParent = new int[numFaces];
      for (int f = 0; f < numFaces; ++f) faceParent[f] = f;
      int FindFace(int x)
      {
        while (faceParent[x] != x)
        {
          faceParent[x] = faceParent[faceParent[x]];
          x = faceParent[x];
        }
        return x;
      }

      for (int h = 0; h < numHalf; h += 2)
      {
        int fL = he[h].LeftFace;
        int fR = he[h ^ 1].LeftFace;
        if ((faceWinding[fL] > 0) == (faceWinding[fR] > 0))
        {
          int rL = FindFace(fL);
          int rR = FindFace(fR);
          if (rL != rR) faceParent[rR] = rL;
        }
      }

      int[] faceReg = new int[numFaces];
      for (int f = 0; f < numFaces; ++f)
        faceReg[f] = FindFace(f);

      // Verify per vertex whether CW matching by exact (SolidRegion, VoidRegion) forms a bijection.
      // At 3+-region pinches (e.g., S1 -> V2 -> S2 -> V0) where inCount(S,V) != outCount(S,V),
      // exact matching has no target for an incoming edge, so we fall back to pure CW solid-hugging.
      bool[] useExactPairAtVert = new bool[numVerts];
      for (int v = 0; v < numVerts; ++v)
      {
        List<int> vo = vertOut[v];
        if (vo == null || vo.Count < 4) continue;
        int keptOutCount = 0;
        for (int i = 0; i < vo.Count; ++i)
          if (isKept[vo[i]]) keptOutCount++;
        if (keptOutCount < 2) continue;

        bool ok = true;
        ulong usedMask = 0;
        bool[] usedArr = vo.Count > 64 ? new bool[vo.Count] : Array.Empty<bool>();
        for (int i = 0; i < vo.Count; ++i)
        {
          int inHe = vo[i] ^ 1;
          if (!isKept[inHe]) continue;
          int sReg = faceReg[he[inHe].LeftFace];
          int vReg = faceReg[he[vo[i]].LeftFace];
          int pos = i;
          int foundPos = -1;
          for (int step = 1; step <= vo.Count; ++step)
          {
            pos = pos == 0 ? vo.Count - 1 : pos - 1;
            int cand = vo[pos];
            if (isKept[cand] &&
                faceReg[he[cand].LeftFace] == sReg &&
                faceReg[he[cand ^ 1].LeftFace] == vReg)
            {
              foundPos = pos;
              break;
            }
          }
          if (foundPos < 0)
          {
            ok = false;
            break;
          }
          if (usedArr.Length > 0)
          {
            if (usedArr[foundPos]) { ok = false; break; }
            usedArr[foundPos] = true;
          }
          else
          {
            ulong bit = 1UL << foundPos;
            if ((usedMask & bit) != 0) { ok = false; break; }
            usedMask |= bit;
          }
        }
        useExactPairAtVert[v] = ok;
      }

      // Trace disjoint cycles of kept half-edges
      bool[] walked = new bool[numHalf];
      var cycles = new List<Path64>();
      for (int h = 0; h < numHalf; ++h)
      {
        if (!isKept[h] || walked[h]) continue;
        var ring = new Path64();
        int cur = h;
        int guard = numHalf + 1;
        do
        {
          if (guard-- <= 0) break;
          walked[cur] = true;
          ring.Add(coords[he[cur].FromV]);

          // Step CW (prev in CCW vertOut list) from cur^1 to first kept outgoing edge
          int v = he[cur].ToV;
          List<int> vo = vertOut[v];
          int pos = he[cur ^ 1].VertSortedPos;
          int nextHe = -1;
          bool exactPair = useExactPairAtVert[v];
          int mySolid = exactPair ? faceReg[he[cur].LeftFace] : 0;
          int myVoid = exactPair ? faceReg[he[cur ^ 1].LeftFace] : 0;
          for (int step = 1; step <= vo.Count; ++step)
          {
            pos = pos == 0 ? vo.Count - 1 : pos - 1;
            int cand = vo[pos];
            if (isKept[cand] && (!exactPair ||
                (faceReg[he[cand].LeftFace] == mySolid &&
                 faceReg[he[cand ^ 1].LeftFace] == myVoid)))
            {
              nextHe = cand;
              break;
            }
          }
          cur = nextHe;
        } while (cur >= 0 && cur != h && !walked[cur]);

        if (cur == h && ring.Count >= 3)
        {
          cycles.Add(ring);
        }
        else
        {
          complete = false;
          return new List<Path64>();
        }
      }

      return cycles;
    }

    private sealed class VertByYThenXComparer : IComparer<int>
    {
      private readonly List<Point64> _coords;
      private readonly List<int> _minVerts;
      public VertByYThenXComparer(List<Point64> coords, List<int> minVerts)
      {
        _coords = coords;
        _minVerts = minVerts;
      }
      public int Compare(int c1, int c2)
      {
        Point64 p1 = _coords[_minVerts[c1]];
        Point64 p2 = _coords[_minVerts[c2]];
        int cmp = p1.Y.CompareTo(p2.Y);
        if (cmp != 0) return cmp;
        cmp = p1.X.CompareTo(p2.X);
        return cmp != 0 ? cmp : c1.CompareTo(c2);
      }
    }

    private sealed class VertByXThenYComparer : IComparer<int>
    {
      private readonly List<Point64> _coords;
      private readonly List<int> _minVerts;
      public VertByXThenYComparer(List<Point64> coords, List<int> minVerts)
      {
        _coords = coords;
        _minVerts = minVerts;
      }
      public int Compare(int c1, int c2)
      {
        Point64 p1 = _coords[_minVerts[c1]];
        Point64 p2 = _coords[_minVerts[c2]];
        int cmp = p1.X.CompareTo(p2.X);
        if (cmp != 0) return cmp;
        cmp = p1.Y.CompareTo(p2.Y);
        return cmp != 0 ? cmp : c1.CompareTo(c2);
      }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsCollinearForward(Point64 prev, Point64 curr, Point64 next)
    {
      return Int192.CrossDiff(prev, curr, curr, next).IsZero &&
             DotDiff(prev, curr, curr, next).Sign > 0;
    }

    private static void SimplifyCollinearNonPinchVertices(List<Path64> paths)
    {
      var counts = new Dictionary<PtKey, int>();
      for (int r = 0; r < paths.Count; ++r)
      {
        Path64 p = paths[r];
        for (int i = 0; i < p.Count; ++i)
        {
          var k = new PtKey(p[i]);
          counts[k] = counts.TryGetValue(k, out int c) ? c + 1 : 1;
        }
      }

      var kept = new List<Point64>();
      for (int r = 0; r < paths.Count; ++r)
      {
        Path64 p = paths[r];
        int n = p.Count;
        if (n <= 3) continue;
        kept.Clear();
        for (int i = 0; i < n; ++i)
        {
          Point64 pt = p[i];
          int remaining = n - i;
          while (kept.Count >= 2 && kept.Count + remaining > 3)
          {
            Point64 prev = kept[kept.Count - 2];
            Point64 curr = kept[kept.Count - 1];
            if (counts[new PtKey(curr)] <= 1 && IsCollinearForward(prev, curr, pt))
              kept.RemoveAt(kept.Count - 1);
            else
              break;
          }
          kept.Add(pt);
        }

        int head = 0;
        int tail = kept.Count - 1;
        while (tail - head + 1 > 3)
        {
          if (counts[new PtKey(kept[tail])] <= 1 && IsCollinearForward(kept[tail - 1], kept[tail], kept[head]))
          {
            tail--;
            continue;
          }
          if (counts[new PtKey(kept[head])] <= 1 && IsCollinearForward(kept[tail], kept[head], kept[head + 1]))
          {
            head++;
            continue;
          }
          break;
        }

        int outCount = tail - head + 1;
        if (outCount != n)
        {
          p.Clear();
          for (int k = head; k <= tail; ++k)
            p.Add(kept[k]);
        }
      }
    }

    private static bool AssignParentRings(List<RingInfo> rings)
    {
      int m = rings.Count;
      if (m == 0) return true;
      if (m == 1)
      {
        RingInfo r0 = rings[0];
        r0.ParentIdx = -1;
        rings[0] = r0;
        return true;
      }

      ComputeRingNestingBySweep(rings, out _, out int[] container, out bool valid, out _);
      if (!valid) return false;
      for (int i = 0; i < m; ++i)
      {
        RingInfo ri = rings[i];
        ri.ParentIdx = container[i];
        rings[i] = ri;
      }
      return true;
    }

    // -------------------------------------------------------------------------
    // Shared Exact Predicates & Flat Rect64 BVH
    // -------------------------------------------------------------------------

    private static void BuildBvh(Seg[] segs, int[] order, int start, int count, List<BvhNode> nodes)
    {
      int nodeIdx = nodes.Count;
      nodes.Add(default);

      long minX = segs[order[start]].MinX, maxX = segs[order[start]].MaxX;
      long minY = segs[order[start]].MinY, maxY = segs[order[start]].MaxY;
      for (int k = start + 1; k < start + count; ++k)
      {
        Seg s = segs[order[k]];
        if (s.MinX < minX) minX = s.MinX;
        if (s.MaxX > maxX) maxX = s.MaxX;
        if (s.MinY < minY) minY = s.MinY;
        if (s.MaxY > maxY) maxY = s.MaxY;
      }

      if (count <= 8)
      {
        nodes[nodeIdx] = new BvhNode
        {
          MinX = minX, MinY = minY, MaxX = maxX, MaxY = maxY,
          LeftOrStart = start, RightOrCount = ~count
        };
        return;
      }

      ulong spanX = unchecked((ulong) maxX - (ulong) minX);
      ulong spanY = unchecked((ulong) maxY - (ulong) minY);
      bool splitX = spanX >= spanY;

      long sumMin = long.MaxValue, sumMax = long.MinValue;
      for (int k = start; k < start + count; ++k)
      {
        Seg s = segs[order[k]];
        long c2 = splitX ? unchecked((s.MinX >> 1) + (s.MaxX >> 1)) : unchecked((s.MinY >> 1) + (s.MaxY >> 1));
        if (c2 < sumMin) sumMin = c2;
        if (c2 > sumMax) sumMax = c2;
      }

      if (sumMin == sumMax)
      {
        nodes[nodeIdx] = new BvhNode
        {
          MinX = minX, MinY = minY, MaxX = maxX, MaxY = maxY,
          LeftOrStart = start, RightOrCount = ~count
        };
        return;
      }

      long mid = unchecked(sumMin + (long) ((unchecked((ulong) sumMax - (ulong) sumMin)) >> 1));
      int i = start;
      int j = start + count - 1;
      while (i <= j)
      {
        Seg si = segs[order[i]];
        long c2 = splitX ? unchecked((si.MinX >> 1) + (si.MaxX >> 1)) : unchecked((si.MinY >> 1) + (si.MaxY >> 1));
        if (c2 <= mid)
        {
          i++;
        }
        else
        {
          int tmp = order[i];
          order[i] = order[j];
          order[j] = tmp;
          j--;
        }
      }

      int leftCount = i - start;
      if (leftCount <= 0 || leftCount >= count)
      {
        nodes[nodeIdx] = new BvhNode
        {
          MinX = minX, MinY = minY, MaxX = maxX, MaxY = maxY,
          LeftOrStart = start, RightOrCount = ~count
        };
        return;
      }

      int leftIdx = nodes.Count;
      BuildBvh(segs, order, start, leftCount, nodes);
      int rightIdx = nodes.Count;
      BuildBvh(segs, order, start + leftCount, count - leftCount, nodes);

      nodes[nodeIdx] = new BvhNode
      {
        MinX = minX, MinY = minY, MaxX = maxX, MaxY = maxY,
        LeftOrStart = leftIdx, RightOrCount = rightIdx
      };
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Int192 DotDiff(Point64 a1, Point64 a2, Point64 b1, Point64 b2)
    {
      return Int192.MulDiffSigned(a2.X, a1.X, b2.X, b1.X)
           + Int192.MulDiffSigned(a2.Y, a1.Y, b2.Y, b1.Y);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool PointInClosedBox(Point64 p, in Seg s)
    {
      return p.X >= s.MinX && p.X <= s.MaxX && p.Y >= s.MinY && p.Y <= s.MaxY;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool PointInStrictInteriorBox(Point64 p, in Seg s)
    {
      return PointInClosedBox(p, in s) &&
             !((p.X == s.A.X && p.Y == s.A.Y) || (p.X == s.B.X && p.Y == s.B.Y));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int GetHalfPlane(long toX, long fromX, long toY, long fromY)
    {
      return (toY > fromY || (toY == fromY && toX > fromX)) ? 0 : 1;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int CompareRayAngle(in RayEntry r1, in RayEntry r2)
    {
      if (r1.Half != r2.Half) return r1.Half < r2.Half ? -1 : 1;
      return Int192.CrossDiff(r1.Origin, r2.Target, r1.Origin, r1.Target).Sign;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int CompareHalfEdgeAngle(Point64 origin, Point64 to1, Point64 to2)
    {
      int h1 = GetHalfPlane(to1.X, origin.X, to1.Y, origin.Y);
      int h2 = GetHalfPlane(to2.X, origin.X, to2.Y, origin.Y);
      if (h1 != h2) return h1 < h2 ? -1 : 1;
      return Int192.CrossDiff(origin, to2, origin, to1).Sign;
    }

    private sealed class RayEntryAngleComparer : IComparer<RayEntry>
    {
      public int Compare(RayEntry x, RayEntry y) => CompareRayAngle(in x, in y);
    }
  }
}
