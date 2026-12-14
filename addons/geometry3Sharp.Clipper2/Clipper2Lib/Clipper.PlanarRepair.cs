// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt

#nullable enable
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

#if USINGZ
namespace Clipper2ZLib
#else
namespace g3.Clipper2.Vendored
#endif
{
  /// <summary>
  /// Exact integer-lattice validation and self-intersection / overlap repair for Clipper64 outputs.
  /// Leaves valid PolyTree64 and Paths64 outputs bit-identical; repairs integer-rounding crossings,
  /// vertex-pinch crossings, T-junctions, collinear overlaps, and degenerate fragments via exact
  /// iterated integer-grid snap-rounding and planar DCEL winding-number face extraction.
  /// </summary>
  internal static class ClipperPlanarRepair
  {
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
      public int DeltaW;   // +1 for outgoing edge (solid left), -1 for incoming edge
      public int CornerId; // unique ring-vertex incidence id around shared vertex
    }

    private struct RationalX
    {
      public BigInteger Num;
      public BigInteger Den; // strictly > 0

      public RationalX(BigInteger num, BigInteger den)
      {
        if (den.Sign < 0) { num = -num; den = -den; }
        Num = num;
        Den = den;
      }

      [MethodImpl(MethodImplOptions.AggressiveInlining)]
      public int CompareTo(in RationalX other) => (Num * other.Den).CompareTo(other.Num * Den);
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
      public RationalX WitnessX;
      public long WitnessY0; // y* = 2*WitnessY0 + 1 in doubled coords
      public bool HasWitness;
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

    // -------------------------------------------------------------------------
    // Public Entry Points: Exact Integer-Lattice Validator
    // -------------------------------------------------------------------------

    public static bool HasDefect(PolyTree64 tree)
    {
      var rings = new List<RingInfo>();
      CollectTreeRings(tree, 0, -1, rings);
      if (rings.Count == 0) return false;
      return HasDefectInternal(rings, checkHierarchy: true);
    }

    public static bool HasDefect(Paths64 paths)
    {
      if (paths.Count == 0) return false;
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

      // Build BVH and check all segment-pair proper crossings, vertex-on-interior, and collinear overlaps
      int[] order = new int[segs.Length];
      for (int i = 0; i < order.Length; ++i) order[i] = i;
      var nodes = new List<BvhNode>(segs.Length * 2);
      BuildBvh(segs, order, 0, order.Length, nodes);
      if (HasEdgePairDefect(segs, order, nodes))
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
            DeltaW = 1,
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
            DeltaW = -1,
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

        // Check local winding invariant: walking CCW around vertex, W changes by DeltaW (+1 on out, -1 on in).
        // For non-overlapping solid/void corners, max(W) - min(W) must be 1.
        int curW = 0;
        int minW = 0;
        int maxW = 0;
        for (int i = 0; i < rays.Count; ++i)
        {
          curW += rays[i].DeltaW;
          if (curW < minW) minW = curW;
          if (curW > maxW) maxW = curW;
        }
        if (maxW - minW > 1)
          return true;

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
            if (topIdx < 0 || cornerStack[topIdx] != cid)
              return true;
            cornerStack.RemoveAt(topIdx);
            onStack.Remove(cid);
          }
        }
        if (cornerStack.Count != 0)
          return true;
      }

      return false;
    }

    private static bool HasEdgePairDefect(Seg[] segs, int[] order, List<BvhNode> nodes)
    {
      int[] stack = new int[128];
      for (int i = 0; i < segs.Length; ++i)
      {
        Seg s1 = segs[i];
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
              if (EdgesHaveDefect(in s1, in segs[j]))
                return true;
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
      return false;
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
      {
        // Duplicate or opposite full edge
        if ((a1c && b1d) || (a1d && b1c))
          return true;

        // Shared single vertex: check collinear same-direction ray overlap
        Point64 v, p1, p2;
        if (a1c) { v = e1.A; p1 = e1.B; p2 = e2.B; }
        else if (a1d) { v = e1.A; p1 = e1.B; p2 = e2.A; }
        else if (b1c) { v = e1.B; p1 = e1.A; p2 = e2.B; }
        else { v = e1.B; p1 = e1.A; p2 = e2.A; }

        if (Int192.CrossDiff(v, p1, v, p2).IsZero)
        {
          Int192 dot = DotDiff(v, p1, v, p2);
          if (dot.Sign > 0)
            return true;
        }
        return false;
      }

      int s1 = Int192.CrossDiff(e1.A, e1.B, e1.A, e2.A).Sign;
      int s2 = Int192.CrossDiff(e1.A, e1.B, e1.A, e2.B).Sign;
      int s3 = Int192.CrossDiff(e2.A, e2.B, e2.A, e1.A).Sign;
      int s4 = Int192.CrossDiff(e2.A, e2.B, e2.A, e1.B).Sign;

      // Proper crossing
      if (((s1 > 0 && s2 < 0) || (s1 < 0 && s2 > 0)) &&
          ((s3 > 0 && s4 < 0) || (s3 < 0 && s4 > 0)))
        return true;

      // Collinear overlap (bounds already overlap)
      if (s1 == 0 && s2 == 0)
        return true;

      // Vertex on interior of opposite segment
      if ((s1 == 0 && PointInClosedBox(e2.A, in e1)) ||
          (s2 == 0 && PointInClosedBox(e2.B, in e1)) ||
          (s3 == 0 && PointInClosedBox(e1.A, in e2)) ||
          (s4 == 0 && PointInClosedBox(e1.B, in e2)))
        return true;

      return false;
    }

    internal const int DefaultMaxRounds = 20;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void ComputeRationalFloorCeil(in RationalX qx, out long qxLo, out long qxHi)
    {
      BigInteger q = BigInteger.DivRem(qx.Num, qx.Den, out BigInteger rem);
      long ql = (long) q;
      qxLo = rem.Sign < 0 ? unchecked(ql - 1L) : ql;
      qxHi = rem.Sign > 0 ? unchecked(ql + 1L) : ql;
    }

    private static bool HasHierarchyOrOverlapDefect(List<RingInfo> rings, bool checkHierarchy)
    {
      int m = rings.Count;
      int[]? ringOrder = null;
      List<BvhNode>? ringBvh = null;
      if (m > 8)
      {
        ringOrder = new int[m];
        for (int i = 0; i < m; ++i) ringOrder[i] = i;
        ringBvh = new List<BvhNode>(m * 2);
        BuildRingBvh(rings, ringOrder, 0, m, ringBvh);
      }

      int[]? stack = ringBvh != null ? new int[128] : null;
      var witnesses = new (RationalX X, long QxLo, long QxHi, long Y0)[m];
      for (int i = 0; i < m; ++i)
      {
        if (!TryComputeRingInteriorWitness(i, rings, ringOrder, ringBvh, ref stack, out RationalX qx, out long y0))
          return true;
        ComputeRationalFloorCeil(in qx, out long qxLo, out long qxHi);
        witnesses[i] = (qx, qxLo, qxHi, y0);
      }

      for (int i = 0; i < m; ++i)
      {
        RingInfo ri = rings[i];
        (RationalX qx, long qxLo, long qxHi, long y0) = witnesses[i];
        int otherWinding = 0;
        if (ringBvh == null)
        {
          for (int j = 0; j < m; ++j)
          {
            if (j == i) continue;
            RingInfo rj = rings[j];
            if (rj.MaxY <= y0 || rj.MinY > y0 || rj.MaxX < qxLo || rj.MinX > qxHi) continue;
            otherWinding += WindingLeftOfPointAtHalfY(rj.Path, in qx, qxLo, qxHi, y0);
          }
        }
        else
        {
          int sp = 0;
          stack![sp++] = 0;
          while (sp > 0)
          {
            BvhNode node = ringBvh[stack![--sp]];
            if (node.MaxY <= y0 || node.MinY > y0 || node.MaxX < qxLo || node.MinX > qxHi)
              continue;
            if (node.RightOrCount < 0)
            {
              int start = node.LeftOrStart;
              int end = start + (~node.RightOrCount);
              for (int k = start; k < end; ++k)
              {
                int j = ringOrder![k];
                if (j == i) continue;
                RingInfo rj = rings[j];
                if (rj.MaxY <= y0 || rj.MinY > y0 || rj.MaxX < qxLo || rj.MinX > qxHi) continue;
                otherWinding += WindingLeftOfPointAtHalfY(rj.Path, in qx, qxLo, qxHi, y0);
              }
            }
            else
            {
              if (sp + 2 >= stack!.Length)
                Array.Resize(ref stack, stack!.Length * 2);
              stack![sp++] = node.LeftOrStart;
              stack![sp++] = node.RightOrCount;
            }
          }
        }

        int expectedOtherWinding = ri.TwiceArea.Sign > 0 ? 0 : 1;
        if (otherWinding != expectedOtherWinding)
          return true;

        if (checkHierarchy && ri.ParentIdx >= 0)
        {
          RingInfo rp = rings[ri.ParentIdx];
          if (rp.MaxY <= y0 || rp.MinY > y0 || rp.MaxX < qxLo || rp.MinX > qxHi) return true;
          int parW = WindingLeftOfPointAtHalfY(rp.Path, in qx, qxLo, qxHi, y0);
          if (parW != rp.TwiceArea.Sign)
            return true;
        }
      }

      return false;
    }

    private static bool TryComputeRingInteriorWitness(
      int ringIdx, List<RingInfo> rings, int[]? ringOrder, List<BvhNode>? ringBvh, ref int[]? stack,
      out RationalX witnessX, out long y0)
    {
      RingInfo target = rings[ringIdx];
      y0 = target.MinY;
      if (target.MaxY <= y0)
      {
        witnessX = default;
        return false;
      }

      // Compute two leftmost crossings of target ring at y* = 2*y0 + 1
      bool hasFirst = false, hasSecond = false;
      RationalX x0 = default, xNext = default;
      Path64 p = target.Path;
      int n = p.Count;
      for (int i = 0; i < n; ++i)
      {
        Point64 a = p[i];
        Point64 b = p[i + 1 < n ? i + 1 : 0];
        if (!EdgeCrossesHalfY(a, b, y0, out RationalX xCross)) continue;
        if (!hasFirst)
        {
          x0 = xCross;
          hasFirst = true;
        }
        else
        {
          int cmp = xCross.CompareTo(x0);
          if (cmp < 0)
          {
            xNext = x0;
            x0 = xCross;
            hasSecond = true;
          }
          else if (cmp > 0 && (!hasSecond || xCross.CompareTo(xNext) < 0))
          {
            xNext = xCross;
            hasSecond = true;
          }
        }
      }

      if (!hasFirst || !hasSecond)
      {
        witnessX = default;
        return false;
      }

      ComputeRationalFloorCeil(in x0, out long x0Lo, out _);
      ComputeRationalFloorCeil(in xNext, out _, out long xNextHi);

      // Clamp xNext against any other ring's crossings that fall strictly inside (x0, xNext)
      if (ringBvh == null)
      {
        for (int j = 0; j < rings.Count; ++j)
        {
          if (j == ringIdx) continue;
          RingInfo rj = rings[j];
          if (rj.MaxY <= y0 || rj.MinY > y0 || rj.MaxX < x0Lo || rj.MinX > xNextHi) continue;
          Path64 pj = rj.Path;
          int nj = pj.Count;
          for (int k = 0; k < nj; ++k)
          {
            Point64 a = pj[k];
            Point64 b = pj[k + 1 < nj ? k + 1 : 0];
            if (!EdgeCrossesHalfY(a, b, y0, out RationalX xCross)) continue;
            if (xCross.CompareTo(x0) > 0 && xCross.CompareTo(xNext) < 0)
            {
              xNext = xCross;
              ComputeRationalFloorCeil(in xNext, out _, out xNextHi);
            }
          }
        }
      }
      else
      {
        int sp = 0;
        stack![sp++] = 0;
        while (sp > 0)
        {
          BvhNode node = ringBvh[stack![--sp]];
          if (node.MaxY <= y0 || node.MinY > y0 || node.MaxX < x0Lo || node.MinX > xNextHi)
            continue;
          if (node.RightOrCount < 0)
          {
            int start = node.LeftOrStart;
            int end = start + (~node.RightOrCount);
            for (int m = start; m < end; ++m)
            {
              int j = ringOrder![m];
              if (j == ringIdx) continue;
              RingInfo rj = rings[j];
              if (rj.MaxY <= y0 || rj.MinY > y0 || rj.MaxX < x0Lo || rj.MinX > xNextHi) continue;
              Path64 pj = rj.Path;
              int nj = pj.Count;
              for (int k = 0; k < nj; ++k)
              {
                Point64 a = pj[k];
                Point64 b = pj[k + 1 < nj ? k + 1 : 0];
                if (!EdgeCrossesHalfY(a, b, y0, out RationalX xCross)) continue;
                if (xCross.CompareTo(x0) > 0 && xCross.CompareTo(xNext) < 0)
                {
                  xNext = xCross;
                  ComputeRationalFloorCeil(in xNext, out _, out xNextHi);
                }
              }
            }
          }
          else
          {
            if (sp + 2 >= stack!.Length)
              Array.Resize(ref stack, stack!.Length * 2);
            stack![sp++] = node.LeftOrStart;
            stack![sp++] = node.RightOrCount;
          }
        }
      }

      BigInteger num = x0.Num * xNext.Den + xNext.Num * x0.Den;
      BigInteger den = (x0.Den * xNext.Den) << 1;
      BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(num), den);
      if (g > BigInteger.One) { num /= g; den /= g; }
      witnessX = new RationalX(num, den);
      return true;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool EdgeCrossesHalfY(Point64 a, Point64 b, long y0, out RationalX xCross)
    {
      long loX, loY, hiX, hiY;
      if (a.Y < b.Y)
      {
        if (a.Y > y0 || b.Y <= y0) { xCross = default; return false; }
        loX = a.X; loY = a.Y; hiX = b.X; hiY = b.Y;
      }
      else if (b.Y < a.Y)
      {
        if (b.Y > y0 || a.Y <= y0) { xCross = default; return false; }
        loX = b.X; loY = b.Y; hiX = a.X; hiY = a.Y;
      }
      else
      {
        xCross = default;
        return false;
      }

      BigInteger dy = (BigInteger) hiY - (BigInteger) loY;
      BigInteger dx = (BigInteger) hiX - (BigInteger) loX;
      BigInteger tNum = (((BigInteger) y0 - (BigInteger) loY) << 1) + BigInteger.One;
      BigInteger den = dy << 1;
      BigInteger num = (BigInteger) loX * den + dx * tNum;
      xCross = new RationalX(num, den);
      return true;
    }

    private static int WindingLeftOfPointAtHalfY(Path64 path, in RationalX qx, long qxLo, long qxHi, long y0)
    {
      int w = 0;
      int n = path.Count;
      for (int i = 0; i < n; ++i)
      {
        Point64 a = path[i];
        Point64 b = path[i + 1 < n ? i + 1 : 0];
        if (a.Y < b.Y)
        {
          if (a.Y > y0 || b.Y <= y0) continue;
        }
        else if (b.Y < a.Y)
        {
          if (b.Y > y0 || a.Y <= y0) continue;
        }
        else
        {
          continue;
        }

        long eMinX = a.X < b.X ? a.X : b.X;
        long eMaxX = a.X > b.X ? a.X : b.X;
        if (eMaxX < qxLo)
        {
          if (b.Y > a.Y) --w;
          else ++w;
          continue;
        }
        if (eMinX > qxHi)
          continue;

        if (EdgeCrossesHalfY(a, b, y0, out RationalX xCross) && xCross.CompareTo(qx) < 0)
        {
          if (b.Y > a.Y) --w;
          else ++w;
        }
      }
      return w;
    }

    // -------------------------------------------------------------------------
    // Public Entry Points: Exact Iterated Snap-Rounding + DCEL Repair
    // -------------------------------------------------------------------------

    public static bool RepairTree(PolyTree64 tree, bool preserveCollinear, int maxRounds = DefaultMaxRounds)
    {
      var inputPaths = new List<Path64>();
      CollectTreePaths(tree, inputPaths);
      tree.Clear();
      if (inputPaths.Count == 0) return true;

      List<RingInfo>? repaired = BuildRepairedRings(inputPaths, preserveCollinear, maxRounds);
      if (repaired == null) return false;
      if (repaired.Count == 0) return true;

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
      AssignParentRings(repaired);

      var treeNodes = new PolyPath64[repaired.Count];
      for (int i = 0; i < repaired.Count; ++i)
      {
        int p = repaired[i].ParentIdx;
        if (p < 0)
          treeNodes[i] = (PolyPath64) tree.AddChild(repaired[i].Path);
        else
          treeNodes[i] = (PolyPath64) treeNodes[p].AddChild(repaired[i].Path);
      }

      if (tree.Count > 0 && HasDefect(tree))
      {
        tree.Clear();
        return false;
      }
      return true;
    }

    public static bool RepairPaths(Paths64 paths, bool preserveCollinear, int maxRounds = DefaultMaxRounds)
    {
      if (paths.Count == 0) return true;
      var inputPaths = new List<Path64>(paths);
      paths.Clear();

      List<RingInfo>? repaired = BuildRepairedRings(inputPaths, preserveCollinear, maxRounds);
      if (repaired == null) return false;
      for (int i = 0; i < repaired.Count; ++i)
        paths.Add(repaired[i].Path);

      if (paths.Count > 0 && HasDefect(paths))
      {
        paths.Clear();
        return false;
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
    private static bool IsInsideOpenUnitPixel(Point64 a, Point64 b, Point64 v)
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

      // Build component undirected edge list only if multiple components exist (for exact W_ext ray cast)
      int numComps = compMinVert.Count;
      for (int cid = 0; cid < numComps; ++cid)
      {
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
        if (numComps > 1)
        {
          Point64 q = coords[vmin];
          for (int h = 0; h < numHalf; h += 2)
          {
            int cu = compOfVert[he[h].FromV];
            if (cu == cid) continue;
            Point64 pA = coords[he[h].FromV];
            Point64 pB = coords[he[h].ToV];
            wExt += ComponentEdgeWindingContributionLeft(pA, pB, he[h].Weight, q);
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

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int ComponentEdgeWindingContributionLeft(Point64 a, Point64 b, int w, Point64 q)
    {
      // Infinitesimal shifted ray left from (q.X, q.Y + eps'):
      // Half-open interval lo.Y <= q.Y < hi.Y; at lo.Y == q.Y, crossing lies left iff lo.X < q.X.
      if (a.Y <= q.Y && b.Y > q.Y)
      {
        bool left = a.Y == q.Y
          ? a.X < q.X
          : Int192.CrossDiff(a, b, a, q).Sign < 0;
        return left ? -w : 0;
      }
      if (b.Y <= q.Y && a.Y > q.Y)
      {
        bool left = b.Y == q.Y
          ? b.X < q.X
          : Int192.CrossDiff(a, b, a, q).Sign > 0;
        return left ? w : 0;
      }
      return 0;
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

    private static void AssignParentRings(List<RingInfo> rings)
    {
      int m = rings.Count;
      int[]? ringOrder = null;
      List<BvhNode>? ringBvh = null;
      if (m > 8)
      {
        ringOrder = new int[m];
        for (int i = 0; i < m; ++i) ringOrder[i] = i;
        ringBvh = new List<BvhNode>(m * 2);
        BuildRingBvh(rings, ringOrder, 0, m, ringBvh);
      }

      int[]? stack = ringBvh != null ? new int[128] : null;
      List<int>? candidates = ringBvh != null ? new List<int>(16) : null;
      for (int i = 0; i < m; ++i)
      {
        RingInfo ri = rings[i];
        if (!TryComputeRingInteriorWitness(i, rings, ringOrder, ringBvh, ref stack, out RationalX qx, out long y0))
        {
          ri.HasWitness = false;
          ri.ParentIdx = -1;
          rings[i] = ri;
          continue;
        }
        ComputeRationalFloorCeil(in qx, out long qxLo, out long qxHi);
        ri.WitnessX = qx;
        ri.WitnessY0 = y0;
        ri.HasWitness = true;

        // rings are sorted by |TwiceArea| descending, so smallest holder is the highest index j < i containing i
        int parent = -1;
        if (ringBvh == null)
        {
          for (int j = i - 1; j >= 0; --j)
          {
            RingInfo rj = rings[j];
            if (rj.TwiceArea.Sign == ri.TwiceArea.Sign) continue; // tree alternates outer(+) / hole(-) / island(+)
            if (ri.MinX < rj.MinX || ri.MaxX > rj.MaxX || ri.MinY < rj.MinY || ri.MaxY > rj.MaxY)
              continue;
            if (rj.MaxY <= y0 || rj.MinY > y0) continue;
            if (WindingLeftOfPointAtHalfY(rj.Path, in qx, qxLo, qxHi, y0) != 0)
            {
              parent = j;
              break;
            }
          }
        }
        else
        {
          candidates!.Clear();
          int sp = 0;
          stack![sp++] = 0;
          while (sp > 0)
          {
            BvhNode node = ringBvh[stack![--sp]];
            if (node.MaxX < ri.MaxX || node.MinX > ri.MinX ||
                node.MaxY < ri.MaxY || node.MinY > ri.MinY ||
                node.MaxY <= y0 || node.MinY > y0)
              continue;
            if (node.RightOrCount < 0)
            {
              int start = node.LeftOrStart;
              int end = start + (~node.RightOrCount);
              for (int k = start; k < end; ++k)
              {
                int j = ringOrder![k];
                if (j >= i) continue;
                RingInfo rj = rings[j];
                if (rj.TwiceArea.Sign == ri.TwiceArea.Sign) continue;
                if (ri.MinX < rj.MinX || ri.MaxX > rj.MaxX || ri.MinY < rj.MinY || ri.MaxY > rj.MaxY)
                  continue;
                if (rj.MaxY <= y0 || rj.MinY > y0) continue;
                candidates!.Add(j);
              }
            }
            else
            {
              if (sp + 2 >= stack!.Length)
                Array.Resize(ref stack, stack!.Length * 2);
              stack![sp++] = node.LeftOrStart;
              stack![sp++] = node.RightOrCount;
            }
          }

          if (candidates!.Count > 1)
            candidates!.Sort((a, b) => b.CompareTo(a));
          for (int k = 0; k < candidates!.Count; ++k)
          {
            int j = candidates![k];
            if (WindingLeftOfPointAtHalfY(rings[j].Path, in qx, qxLo, qxHi, y0) != 0)
            {
              parent = j;
              break;
            }
          }
        }
        ri.ParentIdx = parent;
        rings[i] = ri;
      }
    }

    // -------------------------------------------------------------------------
    // Shared Exact Predicates & Flat Rect64 BVH
    // -------------------------------------------------------------------------

    private static void BuildRingBvh(List<RingInfo> rings, int[] order, int start, int count, List<BvhNode> nodes)
    {
      int nodeIdx = nodes.Count;
      nodes.Add(default);

      RingInfo s0 = rings[order[start]];
      long minX = s0.MinX, maxX = s0.MaxX;
      long minY = s0.MinY, maxY = s0.MaxY;
      for (int k = start + 1; k < start + count; ++k)
      {
        RingInfo s = rings[order[k]];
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
        RingInfo s = rings[order[k]];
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
        RingInfo si = rings[order[i]];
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
      BuildRingBvh(rings, order, start, leftCount, nodes);
      int rightIdx = nodes.Count;
      BuildRingBvh(rings, order, start + leftCount, count - leftCount, nodes);

      nodes[nodeIdx] = new BvhNode
      {
        MinX = minX, MinY = minY, MaxX = maxX, MaxY = maxY,
        LeftOrStart = leftIdx, RightOrCount = rightIdx
      };
    }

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
