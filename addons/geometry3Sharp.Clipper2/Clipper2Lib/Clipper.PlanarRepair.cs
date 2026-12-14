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
    [ThreadStatic] internal static long LastRepairPhase2aOps;
    [ThreadStatic] internal static long LastRepairPhase2bOps;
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
      public int Prev;
      public int Next;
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

    private const long SafeCrossCoord = 1L << 51;
    private const ulong SafeCrossSpan = 1UL << 52;
    private const double FourU53 = 4.4408920985006262e-16; // 4 * 2^-53
    private const int MaxRetainedScratchCap = 65536;

    private sealed class DefectScratch
    {
      public bool InUse;
      public RingInfo[] Rings = Array.Empty<RingInfo>();
      public Seg[] Segs = Array.Empty<Seg>();
      public int[] NextSeg = Array.Empty<int>();
      public long[] VKeyX = Array.Empty<long>();
      public long[] VKeyY = Array.Empty<long>();
      public int[] VCount = Array.Empty<int>();
      public int[] VStamp = Array.Empty<int>();
      public int Stamp = 1;
      public SweepEdge[] SweepEdges = Array.Empty<SweepEdge>();
      public int[] HorzOrder = Array.Empty<int>();
      public int[] InsOrder = Array.Empty<int>();
      public int[] HeapChain = Array.Empty<int>();
      public long[] HeapHiY = Array.Empty<long>();
      public int[] EndBuf = Array.Empty<int>();
      public int[] AdvBuf = Array.Empty<int>();
      public long[] Keys = Array.Empty<long>();
      public AvlNode[] AvlNodes = Array.Empty<AvlNode>();
      public int[] LeftmostEdge = Array.Empty<int>();
      public int[] EdgeLeftmostRing = Array.Empty<int>();
      public int[] WOut = Array.Empty<int>();
      public int[] Container = Array.Empty<int>();
      public bool[] Processed = Array.Empty<bool>();
      public int[] Stack = new int[64];
      public bool[] LeftStack = new bool[64];
      public int[] PopStack = new int[64];

      public void EnsureRingCap(int m)
      {
        int cap = Math.Max(16, Math.Max(m, Rings.Length * 2));
        if (Rings.Length < m) Array.Resize(ref Rings, cap);
        if (LeftmostEdge.Length < m) LeftmostEdge = new int[cap];
        if (WOut.Length < m) WOut = new int[cap];
        if (Container.Length < m) Container = new int[cap];
        if (Processed.Length < m) Processed = new bool[cap];
      }

      public void EnsureSegCap(int e)
      {
        int cap = Math.Max(e, 32);
        if (Segs.Length < e) Segs = new Seg[cap];
        if (NextSeg.Length < e) NextSeg = new int[cap];
        if (SweepEdges.Length < e) SweepEdges = new SweepEdge[cap];
        if (HorzOrder.Length < e) HorzOrder = new int[cap];
        if (InsOrder.Length < e) InsOrder = new int[cap];
        if (HeapChain.Length < e) HeapChain = new int[cap];
        if (HeapHiY.Length < e) HeapHiY = new long[cap];
        if (EndBuf.Length < e) EndBuf = new int[cap];
        if (AdvBuf.Length < e) AdvBuf = new int[cap];
        if (Keys.Length < e) Keys = new long[cap];
        if (AvlNodes.Length < e) AvlNodes = new AvlNode[cap];
        if (EdgeLeftmostRing.Length < e) EdgeLeftmostRing = new int[cap];
      }

      public int NextVertexStamp(int totalSegs, out int mask)
      {
        long target = (long) totalSegs * 2L;
        int cap = 16;
        while (cap < target && cap < (1 << 29)) cap <<= 1;
        if (VStamp.Length < cap)
        {
          VKeyX = new long[cap];
          VKeyY = new long[cap];
          VCount = new int[cap];
          VStamp = new int[cap];
          Stamp = 1;
        }
        else
        {
          Stamp++;
          if (Stamp == int.MaxValue || Stamp <= 0)
          {
            Array.Clear(VStamp, 0, VStamp.Length);
            Stamp = 1;
          }
        }
        mask = cap - 1;
        return Stamp;
      }

      public void ReleaseLargeIfNeeded()
      {
        if (Rings.Length > MaxRetainedScratchCap) Rings = Array.Empty<RingInfo>();
        if (LeftmostEdge.Length > MaxRetainedScratchCap)
        {
          LeftmostEdge = Array.Empty<int>();
          WOut = Array.Empty<int>();
          Container = Array.Empty<int>();
          Processed = Array.Empty<bool>();
        }
        if (Segs.Length > MaxRetainedScratchCap)
        {
          Segs = Array.Empty<Seg>();
          NextSeg = Array.Empty<int>();
          SweepEdges = Array.Empty<SweepEdge>();
          HorzOrder = Array.Empty<int>();
          InsOrder = Array.Empty<int>();
          HeapChain = Array.Empty<int>();
          HeapHiY = Array.Empty<long>();
          EndBuf = Array.Empty<int>();
          AdvBuf = Array.Empty<int>();
          Keys = Array.Empty<long>();
          AvlNodes = Array.Empty<AvlNode>();
          EdgeLeftmostRing = Array.Empty<int>();
        }
        if (VStamp.Length > MaxRetainedScratchCap * 2)
        {
          VKeyX = Array.Empty<long>();
          VKeyY = Array.Empty<long>();
          VCount = Array.Empty<int>();
          VStamp = Array.Empty<int>();
          Stamp = 1;
        }
      }
    }

    [ThreadStatic] private static DefectScratch? _defectScratch;

    private static DefectScratch AcquireDefectScratch()
    {
      DefectScratch? s = _defectScratch;
      if (s == null)
      {
        s = new DefectScratch();
        _defectScratch = s;
      }
      else if (s.InUse)
      {
        return new DefectScratch();
      }
      s.InUse = true;
      return s;
    }

    private static void ReleaseDefectScratch(DefectScratch s)
    {
      if (ReferenceEquals(s, _defectScratch))
      {
        s.ReleaseLargeIfNeeded();
        s.InUse = false;
      }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int HashPointSlot(long x, long y, int mask)
    {
      unchecked
      {
        ulong h = ((ulong) x * 0x9E3779B97F4A7C15UL) ^ ((ulong) y * 0xBF58476D1CE4E5B9UL);
        h ^= h >> 30;
        h *= 0xBF58476D1CE4E5B9UL;
        h ^= h >> 27;
        return (int) (h & (ulong) mask);
      }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int FastCrossSign(Point64 a, Point64 b, Point64 c, Point64 d)
    {
      if (unchecked((ulong) a.X + (ulong) SafeCrossCoord) <= SafeCrossSpan &&
          unchecked((ulong) a.Y + (ulong) SafeCrossCoord) <= SafeCrossSpan &&
          unchecked((ulong) b.X + (ulong) SafeCrossCoord) <= SafeCrossSpan &&
          unchecked((ulong) b.Y + (ulong) SafeCrossCoord) <= SafeCrossSpan &&
          unchecked((ulong) c.X + (ulong) SafeCrossCoord) <= SafeCrossSpan &&
          unchecked((ulong) c.Y + (ulong) SafeCrossCoord) <= SafeCrossSpan &&
          unchecked((ulong) d.X + (ulong) SafeCrossCoord) <= SafeCrossSpan &&
          unchecked((ulong) d.Y + (ulong) SafeCrossCoord) <= SafeCrossSpan)
      {
        long dx1 = b.X - a.X;
        long dy1 = b.Y - a.Y;
        long dx2 = d.X - c.X;
        long dy2 = d.Y - c.Y;
        double p1 = (double) dx1 * (double) dy2;
        double p2 = (double) dy1 * (double) dx2;
        double det = p1 - p2;
        double err = FourU53 * (Math.Abs(p1) + Math.Abs(p2));
        if (det > err) return 1;
        if (det < -err) return -1;
      }
      return Int192.CrossDiff(a, b, c, d).Sign;
    }

    // Exact O(V) equivalence for a single simple strictly-CCW convex ring:
    // Every consecutive turn has turning angle theta_i in [0, pi) (cross >= 0, forward dot > 0 if collinear),
    // and Y-direction transitions from negative to positive exactly once (total turning angle = 2*pi, no self-crossings).
    private static bool IsCleanConvexSingleRing(Path64 p)
    {
      int n = p.Count;
      if (n < 3) return false;
      int firstDir = 0;
      int prevDir = 0;
      int upTransitions = 0;
      Point64 prev = p[n - 1];
      Point64 a = p[0];
      for (int i = 0; i < n; ++i)
      {
        Point64 b = p[i + 1 < n ? i + 1 : 0];
        if (a.X == b.X && a.Y == b.Y)
          return false;

        int cs = FastCrossSign(prev, a, a, b);
        if (cs < 0)
          return false;
        if (cs == 0 && DotDiff(prev, a, a, b).Sign <= 0)
          return false;

        int dy = b.Y.CompareTo(a.Y);
        if (dy != 0)
        {
          if (firstDir == 0)
          {
            firstDir = dy;
          }
          else if (prevDir < 0 && dy > 0)
          {
            upTransitions++;
            if (upTransitions > 1) return false;
          }
          prevDir = dy;
        }
        prev = a;
        a = b;
      }
      if (firstDir == 0) return false;
      if (prevDir < 0 && firstDir > 0) upTransitions++;
      return upTransitions == 1;
    }

    public static bool HasDefect(PolyTree64 tree)
    {
      LastHasDefectSweepOps = 0;
      LastHasDefectEdgeSweepOps = 0;
      if (tree.Count == 0)
        return false;

      if (tree.Count == 1)
      {
        PolyPath64 c0 = tree.Child(0);
        if (c0.Count == 0 && c0.Polygon != null)
        {
          Path64 p = c0.Polygon;
          Int192 ta = InternalClipper.ExactTwiceArea(p);
          if (p.Count < 3 || ta.Sign <= 0)
            return true;
          if (IsCleanConvexSingleRing(p))
            return false;

          DefectScratch singleScratch = AcquireDefectScratch();
          try
          {
            singleScratch.EnsureRingCap(1);
            singleScratch.Rings[0] = new RingInfo
            {
              Path = p,
              TwiceArea = ta,
              MinY = 0,
              Depth = 0,
              ParentIdx = -1
            };
            return HasDefectInternal(singleScratch, 1, checkHierarchy: true);
          }
          finally
          {
            if (singleScratch.Rings.Length > 0)
              Array.Clear(singleScratch.Rings, 0, 1);
            ReleaseDefectScratch(singleScratch);
          }
        }
      }

      DefectScratch scratch = AcquireDefectScratch();
      int ringCount = 0;
      try
      {
        CollectTreeRings(tree, 0, -1, scratch, ref ringCount);
        if (ringCount == 0)
          return false;
        return HasDefectInternal(scratch, ringCount, checkHierarchy: true);
      }
      finally
      {
        if (ringCount > 0)
          Array.Clear(scratch.Rings, 0, Math.Min(ringCount, scratch.Rings.Length));
        ReleaseDefectScratch(scratch);
      }
    }

    public static bool HasDefect(Paths64 paths)
    {
      LastHasDefectSweepOps = 0;
      LastHasDefectEdgeSweepOps = 0;
      int m = paths.Count;
      if (m == 0)
        return false;

      if (m == 1)
      {
        Path64 p = paths[0];
        Int192 ta = InternalClipper.ExactTwiceArea(p);
        if (p.Count < 3 || ta.Sign <= 0)
          return true;
        if (IsCleanConvexSingleRing(p))
          return false;

        DefectScratch singleScratch = AcquireDefectScratch();
        try
        {
          singleScratch.EnsureRingCap(1);
          singleScratch.Rings[0] = new RingInfo
          {
            Path = p,
            TwiceArea = ta,
            MinY = 0,
            Depth = 0,
            ParentIdx = -1
          };
          return HasDefectInternal(singleScratch, 1, checkHierarchy: false);
        }
        finally
        {
          if (singleScratch.Rings.Length > 0)
            Array.Clear(singleScratch.Rings, 0, 1);
          ReleaseDefectScratch(singleScratch);
        }
      }

      DefectScratch scratch = AcquireDefectScratch();
      try
      {
        scratch.EnsureRingCap(m);
        for (int i = 0; i < m; ++i)
        {
          Path64 p = paths[i];
          Int192 ta = InternalClipper.ExactTwiceArea(p);
          if (p.Count < 3 || ta.IsZero)
            return true;
          scratch.Rings[i] = new RingInfo
          {
            Path = p,
            TwiceArea = ta,
            MinY = ComputeMinY(p),
            Depth = 0,
            ParentIdx = -1
          };
        }
        return HasDefectInternal(scratch, m, checkHierarchy: false);
      }
      finally
      {
        if (m > 0)
          Array.Clear(scratch.Rings, 0, Math.Min(m, scratch.Rings.Length));
        ReleaseDefectScratch(scratch);
      }
    }

    private static void CollectTreeRings(
      PolyPath64 node, int depth, int parentRingIdx, DefectScratch scratch, ref int ringCount)
    {
      for (int i = 0; i < node.Count; ++i)
      {
        PolyPath64 child = node.Child(i);
        int curIdx = parentRingIdx;
        if (child.Polygon != null)
        {
          Path64 p = child.Polygon;
          curIdx = ringCount++;
          scratch.EnsureRingCap(ringCount);
          scratch.Rings[curIdx] = new RingInfo
          {
            Path = p,
            TwiceArea = InternalClipper.ExactTwiceArea(p),
            MinY = ComputeMinY(p),
            Depth = depth,
            ParentIdx = parentRingIdx
          };
        }
        if (child.Count > 0)
          CollectTreeRings(child, child.Polygon != null ? depth + 1 : depth, curIdx, scratch, ref ringCount);
      }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static long ComputeMinY(Path64 path)
    {
      if (path.Count == 0) return 0;
      long minY = path[0].Y;
      for (int i = 1; i < path.Count; ++i)
      {
        long y = path[i].Y;
        if (y < minY) minY = y;
      }
      return minY;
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

    private static bool HasDefectInternal(DefectScratch scratch, int ringCount, bool checkHierarchy)
    {
      LastHasDefectSweepOps = 0;
      LastHasDefectEdgeSweepOps = 0;
      RingInfo[] rings = scratch.Rings;
      int totalSegs = 0;
      for (int r = 0; r < ringCount; ++r)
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

      scratch.EnsureSegCap(totalSegs);
      Seg[] segs = scratch.Segs;
      int vStampMask;
      int vStamp = scratch.NextVertexStamp(totalSegs, out vStampMask);
      long[] vKeyX = scratch.VKeyX;
      long[] vKeyY = scratch.VKeyY;
      int[] vCount = scratch.VCount;
      int[] vStamps = scratch.VStamp;
      bool anySharedVertex = false;

      int si = 0;
      int ringStart = 0;
      for (int r = 0; r < ringCount; ++r)
      {
        Path64 p = rings[r].Path;
        int n = p.Count;
        Point64 prev = p[n - 1];
        Point64 a = p[0];
        for (int i = 0; i < n; ++i)
        {
          Point64 b = p[i + 1 < n ? i + 1 : 0];
          if (a.X == b.X && a.Y == b.Y)
            return true; // zero-length degenerate edge
          if (FastCrossSign(prev, a, a, b) == 0 && DotDiff(prev, a, a, b).Sign < 0)
            return true; // 180-degree foldback at any vertex (including degree-2)

          int slot = HashPointSlot(a.X, a.Y, vStampMask);
          while (vStamps[slot] == vStamp)
          {
            if (vKeyX[slot] == a.X && vKeyY[slot] == a.Y)
            {
              vCount[slot]++;
              anySharedVertex = true;
              goto VertInserted;
            }
            slot = (slot + 1) & vStampMask;
          }
          vStamps[slot] = vStamp;
          vKeyX[slot] = a.X;
          vKeyY[slot] = a.Y;
          vCount[slot] = 1;

        VertInserted:
          segs[si] = new Seg
          {
            A = a,
            B = b,
            RingId = r,
            CornerA = ringStart + i,
            CornerB = ringStart + (i + 1 < n ? i + 1 : 0),
            Weight = 1
          };
          segs[si].ComputeBounds();
          si++;
          prev = a;
          a = b;
        }
        ringStart += n;
      }

      // Check shared vertices (count >= 2) only when any shared vertex exists
      if (anySharedVertex && HasVertexPinchDefect(segs, totalSegs, vKeyX, vKeyY, vCount, vStamps, vStamp, vStampMask))
        return true;

      // Exact single fused O((C + H) log C + E) monotone-chain sweep checks edge crossings, T-junctions, collinear overlaps,
      // and (for multi-ring inputs) exterior winding and parent-ring hierarchy in one pass.
      if (HasEdgePairAndNestingDefect(scratch, totalSegs, ringCount, checkHierarchy, anySharedVertex, vStamp, vStampMask))
        return true;

      return false;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int LookupVertexCount(
      long x, long y, long[] vKeyX, long[] vKeyY, int[] vCount, int[] vStamps, int vStamp, int vStampMask)
    {
      int slot = HashPointSlot(x, y, vStampMask);
      while (vStamps[slot] == vStamp)
      {
        if (vKeyX[slot] == x && vKeyY[slot] == y)
          return vCount[slot];
        slot = (slot + 1) & vStampMask;
      }
      return 0;
    }

    private static bool HasVertexPinchDefect(
      Seg[] segs, int totalSegs,
      long[] vKeyX, long[] vKeyY, int[] vCount, int[] vStamps, int vStamp, int vStampMask)
    {
      var multiIdx = new Dictionary<PtKey, List<RayEntry>>();
      for (int i = 0; i < totalSegs; ++i)
      {
        Seg s = segs[i];
        if (LookupVertexCount(s.A.X, s.A.Y, vKeyX, vKeyY, vCount, vStamps, vStamp, vStampMask) >= 2)
        {
          var ka = new PtKey(s.A);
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

        if (LookupVertexCount(s.B.X, s.B.Y, vKeyX, vKeyY, vCount, vStamps, vStamp, vStampMask) >= 2)
        {
          var kb = new PtKey(s.B);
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

    private static void SortEndBufByHiX(SweepEdge[] edges, long[] keys, int[] endBuf, int count)
    {
      if (count <= 1) return;
      if (count <= 16)
      {
        for (int i = 1; i < count; ++i)
        {
          int cur = endBuf[i];
          long cx = edges[cur].Hi.X;
          int j = i - 1;
          while (j >= 0 && edges[endBuf[j]].Hi.X > cx)
          {
            endBuf[j + 1] = endBuf[j];
            j--;
          }
          endBuf[j + 1] = cur;
        }
        return;
      }
      for (int i = 0; i < count; ++i)
        keys[i] = edges[endBuf[i]].Hi.X;
      Array.Sort(keys, endBuf, 0, count);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void ChainHeapPush(
      int[] heapChain, long[] heapHiY, ref int heapCount, int chainId, long hiY, ref long ops)
    {
      int i = heapCount++;
      while (i > 0)
      {
        int p = (i - 1) >> 1;
        ops++;
        if (heapHiY[p] <= hiY) break;
        heapChain[i] = heapChain[p];
        heapHiY[i] = heapHiY[p];
        i = p;
      }
      heapChain[i] = chainId;
      heapHiY[i] = hiY;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void ChainHeapSiftDown(
      int[] heapChain, long[] heapHiY, int heapCount, int i, int chainId, long hiY, ref long ops)
    {
      int half = heapCount >> 1;
      while (i < half)
      {
        int left = (i << 1) + 1;
        int right = left + 1;
        int best = left;
        long bestY = heapHiY[left];
        if (right < heapCount && heapHiY[right] < bestY)
        {
          best = right;
          bestY = heapHiY[right];
        }
        ops++;
        if (hiY <= bestY) break;
        heapChain[i] = heapChain[best];
        heapHiY[i] = bestY;
        i = best;
      }
      heapChain[i] = chainId;
      heapHiY[i] = hiY;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int ChainHeapPop(
      int[] heapChain, long[] heapHiY, ref int heapCount, ref long ops)
    {
      int top = heapChain[0];
      int n = --heapCount;
      if (n > 0)
        ChainHeapSiftDown(heapChain, heapHiY, n, 0, heapChain[n], heapHiY[n], ref ops);
      return top;
    }

    private static void SortInsOrderByLoYActiveEdge(SweepEdge[] edges, long[] keys, int[] order, int count)
    {
      for (int i = 0; i < count; ++i)
      {
        order[i] = i;
        keys[i] = edges[i].Lo.Y;
      }
      if (count <= 1) return;
      Array.Sort(keys, order, 0, count);
      int start = 0;
      while (start < count)
      {
        long y = keys[start];
        int end = start + 1;
        while (end < count && keys[end] == y) end++;
        int len = end - start;
        if (len == 2)
        {
          int a = order[start], b = order[start + 1];
          if (CompareActiveEdges(in edges[a], a, in edges[b], b) > 0)
          {
            order[start] = b;
            order[start + 1] = a;
          }
        }
        else if (len > 2)
        {
          if (len <= 16)
          {
            for (int i = start + 1; i < end; ++i)
            {
              int cur = order[i];
              int j = i - 1;
              while (j >= start && CompareActiveEdges(in edges[order[j]], order[j], in edges[cur], cur) > 0)
              {
                order[j + 1] = order[j];
                j--;
              }
              order[j + 1] = cur;
            }
          }
          else
          {
            Array.Sort(order, start, len, new SweepActiveEdgeComparer(edges));
          }
        }
        start = end;
      }
    }

    private static void SortHorzOrderByMinYMinXMaxX(Seg[] segs, long[] keys, int[] horzOrder, int horzCount)
    {
      if (horzCount <= 1) return;
      for (int i = 0; i < horzCount; ++i)
        keys[i] = segs[horzOrder[i]].MinY;
      Array.Sort(keys, horzOrder, 0, horzCount);
      int start = 0;
      while (start < horzCount)
      {
        long y = keys[start];
        int end = start + 1;
        while (end < horzCount && keys[end] == y) end++;
        int len = end - start;
        if (len == 2)
        {
          int a = horzOrder[start], b = horzOrder[start + 1];
          long ax = segs[a].MinX, bx = segs[b].MinX;
          if (ax > bx || (ax == bx && (segs[a].MaxX > segs[b].MaxX || (segs[a].MaxX == segs[b].MaxX && a > b))))
          {
            horzOrder[start] = b;
            horzOrder[start + 1] = a;
          }
        }
        else if (len > 2)
        {
          if (len <= 16)
          {
            for (int i = start + 1; i < end; ++i)
            {
              int cur = horzOrder[i];
              long cx0 = segs[cur].MinX, cx1 = segs[cur].MaxX;
              int j = i - 1;
              while (j >= start)
              {
                int prev = horzOrder[j];
                long px0 = segs[prev].MinX, px1 = segs[prev].MaxX;
                if (px0 > cx0 || (px0 == cx0 && (px1 > cx1 || (px1 == cx1 && prev > cur))))
                {
                  horzOrder[j + 1] = prev;
                  j--;
                }
                else break;
              }
              horzOrder[j + 1] = cur;
            }
          }
          else
          {
            Array.Sort(horzOrder, start, len, new HorzSegComparer(segs));
          }
        }
        start = end;
      }
    }

    private static bool HasEdgePairAndNestingDefect(
      DefectScratch scratch, int segCount, int ringCount, bool checkHierarchy,
      bool anySharedVertex, int vStamp, int vStampMask)
    {
      if (segCount < 2) return false;
      Seg[] segs = scratch.Segs;
      int[] nextSeg = scratch.NextSeg;
      RingInfo[] rings = scratch.Rings;
      SweepEdge[] sweepEdges = scratch.SweepEdges;
      int[] horzOrder = scratch.HorzOrder;
      int[] leftmostEdge = scratch.LeftmostEdge;
      int[] edgeLeftmostRing = scratch.EdgeLeftmostRing;
      long[] vKeyX = scratch.VKeyX;
      long[] vKeyY = scratch.VKeyY;
      int[] vCount = scratch.VCount;
      int[] vStamps = scratch.VStamp;

      bool trackNesting = ringCount >= 2;
      if (trackNesting)
      {
        for (int r = 0; r < ringCount; ++r)
        {
          leftmostEdge[r] = -1;
          scratch.Processed[r] = false;
        }
      }

      int chainCount = 0;
      int horzCount = 0;
      int ringOff = 0;
      for (int r = 0; r < ringCount; ++r)
      {
        int n = rings[r].Path.Count;
        long rMinY = trackNesting ? rings[r].MinY : 0;
        for (int i = 0; i < n; ++i)
        {
          int segIdx = ringOff + i;
          Seg s = segs[segIdx];
          if (s.A.Y == s.B.Y)
          {
            horzOrder[horzCount++] = segIdx;
            nextSeg[segIdx] = -1;
            continue;
          }

          int prevRing = ringOff + (i > 0 ? i - 1 : n - 1);
          int nextRing = ringOff + (i + 1 < n ? i + 1 : 0);
          bool down = s.A.Y > s.B.Y;
          Point64 lo;
          Point64 hi;
          bool hasPrev;

          if (!down)
          {
            lo = s.A;
            hi = s.B;
            bool contNext = segs[nextRing].A.Y < segs[nextRing].B.Y &&
              (!anySharedVertex || LookupVertexCount(hi.X, hi.Y, vKeyX, vKeyY, vCount, vStamps, vStamp, vStampMask) == 1);
            nextSeg[segIdx] = contNext ? nextRing : -1;
            hasPrev = segs[prevRing].A.Y < segs[prevRing].B.Y &&
              (!anySharedVertex || LookupVertexCount(lo.X, lo.Y, vKeyX, vKeyY, vCount, vStamps, vStamp, vStampMask) == 1);
          }
          else
          {
            lo = s.B;
            hi = s.A;
            bool contPrev = segs[prevRing].A.Y > segs[prevRing].B.Y &&
              (!anySharedVertex || LookupVertexCount(hi.X, hi.Y, vKeyX, vKeyY, vCount, vStamps, vStamp, vStampMask) == 1);
            nextSeg[segIdx] = contPrev ? prevRing : -1;
            hasPrev = segs[nextRing].A.Y > segs[nextRing].B.Y &&
              (!anySharedVertex || LookupVertexCount(lo.X, lo.Y, vKeyX, vKeyY, vCount, vStamps, vStamp, vStampMask) == 1);
          }

          if (!hasPrev)
          {
            int c = chainCount++;
            sweepEdges[c] = new SweepEdge
            {
              Lo = lo,
              Hi = hi,
              Payload = segIdx,
              IsDownward = down
            };
            edgeLeftmostRing[c] = -1;
            if (trackNesting && lo.Y == rMinY)
            {
              int best = leftmostEdge[r];
              if (best < 0 || CompareActiveEdges(in sweepEdges[c], c, in sweepEdges[best], best) < 0)
                leftmostEdge[r] = c;
            }
          }
        }
        ringOff += n;
      }

      if (trackNesting)
      {
        for (int r = 0; r < ringCount; ++r)
        {
          int le = leftmostEdge[r];
          // Unreachable by construction (defensive invariant): non-zero-area rings checked in HasDefectInternal
          // always achieve their MinY on a non-horizontal edge.
          if (le < 0)
            return true;
          edgeLeftmostRing[le] = r;
          bool ringCCW = rings[r].TwiceArea.Sign > 0;
          // Unreachable by construction (defensive invariant): all valid non-crossing rings achieve their MinY
          // leftmost edge with CW/CCW orientation polarity matching TwiceArea; crossing rings are caught below.
          if (sweepEdges[le].IsDownward != ringCCW)
            return true;
        }
      }

      int[] insOrder = scratch.InsOrder;
      long[] keys = scratch.Keys;
      SortInsOrderByLoYActiveEdge(sweepEdges, keys, insOrder, chainCount);
      SortHorzOrderByMinYMinXMaxX(segs, keys, horzOrder, horzCount);

      AvlNode[] avlNodes = scratch.AvlNodes;
      int[] heapChain = scratch.HeapChain;
      long[] heapHiY = scratch.HeapHiY;
      int[] endBuf = scratch.EndBuf;
      int[] advBuf = scratch.AdvBuf;
      int[] wOut = scratch.WOut;
      int[] container = scratch.Container;
      bool[] processed = scratch.Processed;

      int root = -1;
      int heapCount = 0;
      int iIdx = 0;
      int hIdx = 0;
      long ops = 0;

      try
      {
        while (heapCount > 0 || iIdx < chainCount || hIdx < horzCount)
        {
          // Ultra-fast sole-advance path: single active monotone chain advances cleanly without other events at topY
          if (heapCount > 0)
          {
            long topY = heapHiY[0];
            if ((iIdx >= chainCount || sweepEdges[insOrder[iIdx]].Lo.Y > topY) &&
                (hIdx >= horzCount || segs[horzOrder[hIdx]].MinY > topY))
            {
              int c = heapChain[0];
              int nextSegIdx = nextSeg[sweepEdges[c].Payload];
              if (nextSegIdx >= 0 &&
                  (heapCount == 1 || (heapHiY[1] > topY && (heapCount == 2 || heapHiY[2] > topY))))
              {
                Seg ns = segs[nextSegIdx];
                bool down = sweepEdges[c].IsDownward;
                Point64 newLo = down ? ns.B : ns.A;
                Point64 newHi = down ? ns.A : ns.B;
                sweepEdges[c] = new SweepEdge
                {
                  Lo = newLo,
                  Hi = newHi,
                  Payload = nextSegIdx,
                  IsDownward = down
                };
                ChainHeapSiftDown(heapChain, heapHiY, heapCount, 0, c, newHi.Y, ref ops);

                int pred = avlNodes[c].Prev;
                if (pred >= 0)
                {
                  ops++;
                  if (EdgesHaveDefect(in segs[nextSegIdx], in segs[sweepEdges[pred].Payload]))
                    return true;
                }
                int succ = avlNodes[c].Next;
                if (succ >= 0)
                {
                  ops++;
                  if (EdgesHaveDefect(in segs[nextSegIdx], in segs[sweepEdges[succ].Payload]))
                    return true;
                }
                continue;
              }
            }
          }

          long nextY = long.MaxValue;
          if (heapCount > 0 && heapHiY[0] < nextY)
            nextY = heapHiY[0];
          if (iIdx < chainCount && sweepEdges[insOrder[iIdx]].Lo.Y < nextY)
            nextY = sweepEdges[insOrder[iIdx]].Lo.Y;
          if (hIdx < horzCount && segs[horzOrder[hIdx]].MinY < nextY)
            nextY = segs[horzOrder[hIdx]].MinY;

          int endCount = 0;
          int advCount = 0;
          while (heapCount > 0 && heapHiY[0] == nextY)
          {
            int c = ChainHeapPop(heapChain, heapHiY, ref heapCount, ref ops);
            if (nextSeg[sweepEdges[c].Payload] >= 0)
              advBuf[advCount++] = c;
            else
              endBuf[endCount++] = c;
          }

          int iEnd = iIdx;
          while (iEnd < chainCount && sweepEdges[insOrder[iEnd]].Lo.Y == nextY)
            iEnd++;
          int hEnd = hIdx;
          while (hEnd < horzCount && segs[horzOrder[hEnd]].MinY == nextY)
            hEnd++;

          // Phase 1: Delete chains ending at nextY and test newly adjacent neighbors
          for (int ei = 0; ei < endCount; ++ei)
          {
            int c = endBuf[ei];
            root = AvlDeleteWithNeighbors(
              sweepEdges, avlNodes, root, c,
              ref scratch.Stack, ref scratch.LeftStack, ref scratch.PopStack,
              out bool found, out int pred, out int succ, ref ops);
            // Unreachable by construction for crossing-free chains (defensive invariant): tree key mismatch
            // occurs only when an earlier undetected crossing inverted active edge order.
            if (!found)
              return true;
            if (pred >= 0 && succ >= 0)
            {
              ops++;
              if (EdgesHaveDefect(in segs[sweepEdges[pred].Payload], in segs[sweepEdges[succ].Payload]))
                return true;
            }
          }

          // Phase 2: Check horizontal segments at Y == nextY before advancing/inserting edges starting at nextY.
          // Closed pinch-free rings satisfy HasVertexPinchDefect == false, so any overlapping horizontal pair
          // extends to maximal chains with at least one chain endpoint strictly inside an edge of the other,
          // which is deterministically caught by the endpoint merges (2a/2b) below.
          if (hIdx < hEnd)
          {
            int hp;

            // 2a: Horizontal vs upper endpoints ending at Y == nextY (both sorted by X)
            if (endCount > 0)
            {
              SortEndBufByHiX(sweepEdges, keys, endBuf, endCount);
              hp = hIdx;
              for (int ei = 0; ei < endCount; ++ei)
              {
                int c = endBuf[ei];
                long x = sweepEdges[c].Hi.X;
                while (hp < hEnd && segs[horzOrder[hp]].MaxX <= x)
                  hp++;
                if (hp >= hEnd) break;
                ops++;
                if (segs[horzOrder[hp]].MinX < x &&
                    EdgesHaveDefect(in segs[horzOrder[hp]], in segs[sweepEdges[c].Payload]))
                  return true;
              }
            }

            // 2b: Horizontal vs lower endpoints starting at Y == nextY (both sorted by X)
            hp = hIdx;
            for (int ii = iIdx; ii < iEnd; ++ii)
            {
              int c = insOrder[ii];
              long x = sweepEdges[c].Lo.X;
              while (hp < hEnd && segs[horzOrder[hp]].MaxX <= x)
                hp++;
              if (hp >= hEnd) break;
              ops++;
              if (segs[horzOrder[hp]].MinX < x &&
                  EdgesHaveDefect(in segs[horzOrder[hp]], in segs[sweepEdges[c].Payload]))
                return true;
            }

            // 2c: Horizontal vs active non-horizontal edges spanning or continuing through nextY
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

          // Phase 3: Advance continuing chains at nextY in place and check their threaded neighbors
          if (advCount > 0)
          {
            for (int ai = 0; ai < advCount; ++ai)
            {
              int c = advBuf[ai];
              int nextSegIdx = nextSeg[sweepEdges[c].Payload];
              Seg ns = segs[nextSegIdx];
              bool down = sweepEdges[c].IsDownward;
              Point64 newLo = down ? ns.B : ns.A;
              Point64 newHi = down ? ns.A : ns.B;
              sweepEdges[c] = new SweepEdge
              {
                Lo = newLo,
                Hi = newHi,
                Payload = nextSegIdx,
                IsDownward = down
              };
              ChainHeapPush(heapChain, heapHiY, ref heapCount, c, newHi.Y, ref ops);
            }
            for (int ai = 0; ai < advCount; ++ai)
            {
              int c = advBuf[ai];
              int segIdx = sweepEdges[c].Payload;
              int pred = avlNodes[c].Prev;
              if (pred >= 0)
              {
                ops++;
                if (EdgesHaveDefect(in segs[segIdx], in segs[sweepEdges[pred].Payload]))
                  return true;
              }
              int succ = avlNodes[c].Next;
              if (succ >= 0)
              {
                ops++;
                if (EdgesHaveDefect(in segs[segIdx], in segs[sweepEdges[succ].Payload]))
                  return true;
              }
            }
          }

          // Phase 4: Insert chains starting at nextY (already ordered by CompareActiveEdges),
          // test immediate neighbors, and compute nesting for ring leftmost edges in the same pass.
          for (int ii = iIdx; ii < iEnd; ++ii)
          {
            int c = insOrder[ii];
            root = AvlInsertWithNeighbors(
              sweepEdges, avlNodes, root, c,
              ref scratch.Stack, ref scratch.LeftStack, out int pred, out int succ, ref ops);
            ChainHeapPush(heapChain, heapHiY, ref heapCount, c, sweepEdges[c].Hi.Y, ref ops);
            if (pred >= 0)
            {
              ops++;
              if (EdgesHaveDefect(in segs[sweepEdges[c].Payload], in segs[sweepEdges[pred].Payload]))
                return true;
            }
            if (succ >= 0)
            {
              ops++;
              if (EdgesHaveDefect(in segs[sweepEdges[c].Payload], in segs[sweepEdges[succ].Payload]))
                return true;
            }

            if (trackNesting)
            {
              int r = edgeLeftmostRing[c];
              if (r >= 0)
              {
                if (pred < 0)
                {
                  wOut[r] = 0;
                  container[r] = -1;
                }
                else
                {
                  int rp = segs[sweepEdges[pred].Payload].RingId;
                  // Unreachable by construction (defensive invariant): equal-Lo.Y insertions follow CompareActiveEdges
                  // so any enclosing ring rp precedes r on this scanline or started at an earlier MinY.
                  if (!processed[rp])
                    return true;
                  bool rpIsCCW = rings[rp].TwiceArea.Sign > 0;
                  bool insideRp = (sweepEdges[pred].IsDownward == rpIsCCW);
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
                int expectedWOut = rings[r].TwiceArea.Sign > 0 ? 0 : 1;
                if (wOut[r] != expectedWOut)
                  return true;
                if (checkHierarchy && container[r] != rings[r].ParentIdx)
                  return true;
              }
            }
          }
          iIdx = iEnd;
        }
        return false;
      }
      finally
      {
        LastHasDefectEdgeSweepOps = ops;
        LastHasDefectSweepOps = trackNesting ? ops : 0;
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

      int s1 = FastCrossSign(e1.A, e1.B, e1.A, e2.A);
      int s2 = FastCrossSign(e1.A, e1.B, e1.A, e2.B);
      if ((s1 > 0 && s2 > 0) || (s1 < 0 && s2 < 0))
        return false;

      int s3 = FastCrossSign(e2.A, e2.B, e2.A, e1.A);
      int s4 = FastCrossSign(e2.A, e2.B, e2.A, e1.B);
      if ((s3 > 0 && s4 > 0) || (s3 < 0 && s4 < 0))
        return false;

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
        int s = FastCrossSign(e1.Lo, e1.Hi, e2.Lo, e2.Hi);
        if (s != 0) return s;
        return id1.CompareTo(id2);
      }
      if (e1.Lo.Y > e2.Lo.Y)
      {
        int s = FastCrossSign(e2.Lo, e2.Hi, e2.Lo, e1.Lo);
        if (s != 0) return -s;
        int sc = FastCrossSign(e1.Lo, e1.Hi, e2.Lo, e2.Hi);
        return sc != 0 ? sc : id1.CompareTo(id2);
      }
      else
      {
        int s = FastCrossSign(e1.Lo, e1.Hi, e1.Lo, e2.Lo);
        if (s != 0) return s;
        int sc = FastCrossSign(e1.Lo, e1.Hi, e2.Lo, e2.Hi);
        return sc != 0 ? sc : id1.CompareTo(id2);
      }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsEdgeLeftOfPoint(in SweepEdge e, Point64 q)
    {
      if (e.Lo.Y == q.Y)
        return e.Lo.X < q.X;
      return FastCrossSign(e.Lo, e.Hi, e.Lo, q) < 0;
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
      nodes[id] = new AvlNode { Left = -1, Right = -1, Height = 1, Prev = -1, Next = -1 };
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

      nodes[cur] = new AvlNode { Left = -1, Right = -1, Height = 0, Prev = -1, Next = -1 };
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
      nodes[id] = new AvlNode { Left = -1, Right = -1, Height = 1, Prev = -1, Next = -1 };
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

      nodes[id].Prev = pred;
      nodes[id].Next = succ;
      if (pred >= 0) nodes[pred].Next = id;
      if (succ >= 0) nodes[succ].Prev = id;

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
      if (cur < 0)
      {
        found = false;
        pred = -1;
        succ = -1;
        return root;
      }
      found = true;
      ops++;

      pred = nodes[cur].Prev;
      succ = nodes[cur].Next;
      if (pred >= 0) nodes[pred].Next = succ;
      if (succ >= 0) nodes[succ].Prev = pred;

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
        int newRight = AvlPopMin(nodes, curRight, ref popStack, out int succNode, ref ops);
        nodes[succNode].Left = curLeft;
        nodes[succNode].Right = newRight;
        rep = AvlRebalance(nodes, succNode);
      }

      nodes[cur] = new AvlNode { Left = -1, Right = -1, Height = 0, Prev = -1, Next = -1 };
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

    private sealed class SweepActiveEdgeComparer : IComparer<int>
    {
      private readonly SweepEdge[] _edges;
      public SweepActiveEdgeComparer(SweepEdge[] edges) { _edges = edges; }
      public int Compare(int a, int b) => CompareActiveEdges(in _edges[a], a, in _edges[b], b);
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
      // Unreachable by construction (defensive invariant): all rings passed here have TwiceArea != 0
      // and therefore strictly contain >= 2 non-horizontal edges.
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
        // Unreachable by construction (defensive invariant): every non-zero-area ring achieves its minimum Y
        // on at least one non-horizontal edge.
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
            // Unreachable by construction (defensive invariant): simple non-crossing rings sorted by MinY and
            // CompareActiveEdges always process enclosing ancestor rings before their interior children.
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

    // -------------------------------------------------------------------------
    // Public Entry Points: Exact Iterated Snap-Rounding + DCEL Repair
    // -------------------------------------------------------------------------

    public static bool RepairTree(PolyTree64 tree, bool preserveCollinear, int maxRounds = DefaultMaxRounds)
    {
      LastRepairRounds = 0;
      LastRepairPhase2aOps = 0;
      LastRepairPhase2bOps = 0;
      LastOutsideFaceSweepOps = 0;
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
          // Unreachable by construction (defensive invariant): repaired is sorted by |TwiceArea| descending
          // and every simple strictly-enclosing parent ring has strictly larger enclosed area (p < i).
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
      LastRepairPhase2aOps = 0;
      LastRepairPhase2bOps = 0;
      LastOutsideFaceSweepOps = 0;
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

    private struct P2aEndpointRef
    {
      public PtKey Pt;
      public int SegIdx;
      public Point64 Other;
    }

    private struct P2aSweepEdge
    {
      public Point64 Lo;
      public Point64 Hi;
      public int SegIdx;
    }

    private struct AvlNodeP
    {
      public int Left;
      public int Right;
      public int Parent;
      public int Height;
      public int EdgeId;
    }

    private struct CrossPoint
    {
      public long FloorY;
      public long FloorX;
      public Int192 RemY;
      public Int192 RemX;
      public Int192 Den;
    }

    private struct CrossEvent
    {
      public CrossPoint Pt;
      public int EdgeA;
      public int EdgeB;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int AvlHeightP(AvlNodeP[] nodes, int id) => id < 0 ? 0 : nodes[id].Height;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void AvlUpdateHeightP(AvlNodeP[] nodes, int id)
    {
      int hl = AvlHeightP(nodes, nodes[id].Left);
      int hr = AvlHeightP(nodes, nodes[id].Right);
      nodes[id].Height = 1 + (hl >= hr ? hl : hr);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int AvlMinNodeP(AvlNodeP[] nodes, int id)
    {
      if (id < 0) return -1;
      while (nodes[id].Left >= 0) id = nodes[id].Left;
      return id;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int AvlPrevNodeP(AvlNodeP[] nodes, int id)
    {
      if (id < 0) return -1;
      int l = nodes[id].Left;
      if (l >= 0)
      {
        while (nodes[l].Right >= 0) l = nodes[l].Right;
        return l;
      }
      int p = nodes[id].Parent;
      while (p >= 0 && nodes[p].Left == id)
      {
        id = p;
        p = nodes[p].Parent;
      }
      return p;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int AvlNextNodeP(AvlNodeP[] nodes, int id)
    {
      if (id < 0) return -1;
      int r = nodes[id].Right;
      if (r >= 0)
      {
        while (nodes[r].Left >= 0) r = nodes[r].Left;
        return r;
      }
      int p = nodes[id].Parent;
      while (p >= 0 && nodes[p].Right == id)
      {
        id = p;
        p = nodes[p].Parent;
      }
      return p;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void AvlRotateLeftP(AvlNodeP[] nodes, ref int root, int x)
    {
      int p = nodes[x].Parent;
      int y = nodes[x].Right;
      int b = nodes[y].Left;
      nodes[x].Right = b;
      if (b >= 0) nodes[b].Parent = x;
      nodes[y].Left = x;
      nodes[x].Parent = y;
      nodes[y].Parent = p;
      if (p < 0) root = y;
      else if (nodes[p].Left == x) nodes[p].Left = y;
      else nodes[p].Right = y;
      AvlUpdateHeightP(nodes, x);
      AvlUpdateHeightP(nodes, y);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void AvlRotateRightP(AvlNodeP[] nodes, ref int root, int y)
    {
      int p = nodes[y].Parent;
      int x = nodes[y].Left;
      int b = nodes[x].Right;
      nodes[y].Left = b;
      if (b >= 0) nodes[b].Parent = y;
      nodes[x].Right = y;
      nodes[y].Parent = x;
      nodes[x].Parent = p;
      if (p < 0) root = x;
      else if (nodes[p].Left == y) nodes[p].Left = x;
      else nodes[p].Right = x;
      AvlUpdateHeightP(nodes, y);
      AvlUpdateHeightP(nodes, x);
    }

    private static int AvlRebalanceUpP(AvlNodeP[] nodes, int root, int cur, ref long ops)
    {
      while (cur >= 0)
      {
        ops++;
        int nextCur = nodes[cur].Parent;
        AvlUpdateHeightP(nodes, cur);
        int bf = AvlHeightP(nodes, nodes[cur].Left) - AvlHeightP(nodes, nodes[cur].Right);
        if (bf > 1)
        {
          int l = nodes[cur].Left;
          if (AvlHeightP(nodes, nodes[l].Left) < AvlHeightP(nodes, nodes[l].Right))
            AvlRotateLeftP(nodes, ref root, l);
          AvlRotateRightP(nodes, ref root, cur);
        }
        else if (bf < -1)
        {
          int r = nodes[cur].Right;
          if (AvlHeightP(nodes, nodes[r].Right) < AvlHeightP(nodes, nodes[r].Left))
            AvlRotateRightP(nodes, ref root, r);
          AvlRotateLeftP(nodes, ref root, cur);
        }
        cur = nextCur;
      }
      return root;
    }

    private static int AvlDeleteNodeP(
      AvlNodeP[] nodes, int root, int u, int[] nodeOfEdge, ref long ops)
    {
      ops++;
      nodeOfEdge[nodes[u].EdgeId] = -1;
      int uLeft = nodes[u].Left;
      int uRight = nodes[u].Right;
      int uParent = nodes[u].Parent;
      if (uLeft < 0 || uRight < 0)
      {
        int child = uLeft >= 0 ? uLeft : uRight;
        if (child >= 0) nodes[child].Parent = uParent;
        if (uParent < 0) root = child;
        else if (nodes[uParent].Left == u) nodes[uParent].Left = child;
        else nodes[uParent].Right = child;
        nodes[u] = new AvlNodeP { Left = -1, Right = -1, Parent = -1, Height = 0, EdgeId = -1 };
        return AvlRebalanceUpP(nodes, root, uParent, ref ops);
      }

      int s = uRight;
      while (nodes[s].Left >= 0)
      {
        ops++;
        s = nodes[s].Left;
      }
      int sp = nodes[s].Parent;
      int rebalStart;
      if (sp == u)
      {
        nodes[s].Parent = uParent;
        if (uParent < 0) root = s;
        else if (nodes[uParent].Left == u) nodes[uParent].Left = s;
        else nodes[uParent].Right = s;
        nodes[s].Left = uLeft;
        nodes[uLeft].Parent = s;
        rebalStart = s;
      }
      else
      {
        int sr = nodes[s].Right;
        nodes[sp].Left = sr;
        if (sr >= 0) nodes[sr].Parent = sp;
        nodes[s].Parent = uParent;
        if (uParent < 0) root = s;
        else if (nodes[uParent].Left == u) nodes[uParent].Left = s;
        else nodes[uParent].Right = s;
        nodes[s].Left = uLeft;
        nodes[uLeft].Parent = s;
        nodes[s].Right = uRight;
        nodes[uRight].Parent = s;
        nodes[s].Height = nodes[u].Height;
        rebalStart = sp;
      }
      nodes[u] = new AvlNodeP { Left = -1, Right = -1, Parent = -1, Height = 0, EdgeId = -1 };
      return AvlRebalanceUpP(nodes, root, rebalStart, ref ops);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int CompareActiveEdgesAtInsP2a(
      P2aSweepEdge[] edges, AvlNodeP[] nodes, int newId, int curNodeId)
    {
      int curId = nodes[curNodeId].EdgeId;
      if (newId == curId) return 0;
      ref readonly P2aSweepEdge eNew = ref edges[newId];
      ref readonly P2aSweepEdge eCur = ref edges[curId];
      if (eCur.Lo.Y == eNew.Lo.Y)
      {
        if (eNew.Lo.X != eCur.Lo.X)
          return eNew.Lo.X < eCur.Lo.X ? -1 : 1;
      }
      else
      {
        int s = FastCrossSign(eCur.Lo, eCur.Hi, eCur.Lo, eNew.Lo);
        if (s != 0) return -s;
      }
      int sc = FastCrossSign(eNew.Lo, eNew.Hi, eCur.Lo, eCur.Hi);
      return sc != 0 ? sc : newId.CompareTo(curId);
    }

    private static int AvlInsertP2a(
      P2aSweepEdge[] edges, AvlNodeP[] nodes, int root, int id, int[] nodeOfEdge, ref long ops)
    {
      nodes[id] = new AvlNodeP { Left = -1, Right = -1, Parent = -1, Height = 1, EdgeId = id };
      nodeOfEdge[id] = id;
      if (root < 0)
      {
        ops++;
        return id;
      }

      int cur = root;
      int parent = -1;
      bool wentLeft = false;
      while (cur >= 0)
      {
        ops++;
        parent = cur;
        wentLeft = CompareActiveEdgesAtInsP2a(edges, nodes, id, cur) < 0;
        cur = wentLeft ? nodes[cur].Left : nodes[cur].Right;
      }

      nodes[id].Parent = parent;
      if (wentLeft) nodes[parent].Left = id;
      else nodes[parent].Right = id;
      return AvlRebalanceUpP(nodes, root, parent, ref ops);
    }

    private static int AvlInsertPhase2b(
      SweepEdge[] edges, AvlNodeP[] nodes, int root, int id, ref long ops)
    {
      nodes[id] = new AvlNodeP { Left = -1, Right = -1, Parent = -1, Height = 1, EdgeId = id };
      if (root < 0)
      {
        ops++;
        return id;
      }

      int cur = root;
      int parent = -1;
      bool wentLeft = false;
      while (cur >= 0)
      {
        ops++;
        parent = cur;
        int curId = nodes[cur].EdgeId;
        wentLeft = CompareActiveEdges(in edges[id], id, in edges[curId], curId) < 0;
        cur = wentLeft ? nodes[cur].Left : nodes[cur].Right;
      }

      nodes[id].Parent = parent;
      if (wentLeft) nodes[parent].Left = id;
      else nodes[parent].Right = id;
      return AvlRebalanceUpP(nodes, root, parent, ref ops);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool PassesThroughIntP2a(in P2aSweepEdge e, Point64 q)
    {
      if (q.Y < e.Lo.Y || q.Y > e.Hi.Y) return false;
      long minX = e.Lo.X <= e.Hi.X ? e.Lo.X : e.Hi.X;
      long maxX = e.Lo.X >= e.Hi.X ? e.Lo.X : e.Hi.X;
      if (q.X < minX || q.X > maxX) return false;
      return FastCrossSign(e.Lo, e.Hi, e.Lo, q) == 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static ulong MulUInt64(ulong a, ulong b, out ulong lo)
    {
#if NET5_0_OR_GREATER
      return Math.BigMul(a, b, out lo);
#else
      InternalClipper.UInt128Struct p = InternalClipper.MultiplyUInt64(a, b);
      lo = p.lo64;
      return p.hi64;
#endif
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int CompareScalarFrac(
      long f1, in Int192 r1, in Int192 d1,
      long f2, in Int192 r2, in Int192 d2)
    {
      if (f1 != f2) return f1 < f2 ? -1 : 1;
      bool z1 = r1.IsZero;
      bool z2 = r2.IsZero;
      if (z1 || z2) return z1 == z2 ? 0 : (z1 ? -1 : 1);
      if (((ulong) r1.W2 | (ulong) d2.W2 | (ulong) r2.W2 | (ulong) d1.W2 |
           r1.W1 | d2.W1 | r2.W1 | d1.W1) == 0)
      {
        ulong hi1 = MulUInt64(r1.W0, d2.W0, out ulong lo1);
        ulong hi2 = MulUInt64(r2.W0, d1.W0, out ulong lo2);
        if (hi1 != hi2) return hi1 < hi2 ? -1 : 1;
        if (lo1 != lo2) return lo1 < lo2 ? -1 : 1;
        return 0;
      }
      return (r1.ToBigInteger() * d2.ToBigInteger()).CompareTo(r2.ToBigInteger() * d1.ToBigInteger());
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int CompareCrossPoint(in CrossPoint a, in CrossPoint b)
    {
      int cy = CompareScalarFrac(a.FloorY, in a.RemY, in a.Den, b.FloorY, in b.RemY, in b.Den);
      if (cy != 0) return cy;
      return CompareScalarFrac(a.FloorX, in a.RemX, in a.Den, b.FloorX, in b.RemX, in b.Den);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Int192 Int192FromUnsignedBigInt(System.Numerics.BigInteger b)
    {
      if (b.IsZero) return default;
      ulong w0 = (ulong) (b & ulong.MaxValue);
      b >>= 64;
      ulong w1 = (ulong) (b & ulong.MaxValue);
      b >>= 64;
      long w2 = (long) (ulong) (b & ulong.MaxValue);
      return new Int192(w0, w1, w2);
    }

    private static void ComputeCoordDivMod(
      in Int192 num, in Int192 den, long baseCoord, ulong adelta, bool neg,
      out long floorOut, out Int192 remOut)
    {
      if (adelta == 0)
      {
        floorOut = baseCoord;
        remOut = default;
        return;
      }
      if (!neg && ((ulong) num.W2 | num.W1 | (ulong) den.W2 | den.W1) == 0)
      {
        ulong hi = MulUInt64(num.W0, adelta, out ulong lo);
        if (hi == 0)
        {
          ulong q = lo / den.W0;
          ulong r = lo % den.W0;
          floorOut = unchecked((long) ((ulong) baseCoord + q));
          remOut = new Int192(r, 0UL, 0L);
          return;
        }
      }

      var prod = num.ToBigInteger() * new System.Numerics.BigInteger(adelta);
      var denB = den.ToBigInteger();
      var qB = System.Numerics.BigInteger.DivRem(prod, denB, out var rB);
      if (!neg)
      {
        floorOut = unchecked((long) ((ulong) baseCoord + (ulong) qB));
        remOut = Int192FromUnsignedBigInt(rB);
      }
      else if (rB.IsZero)
      {
        floorOut = unchecked((long) ((ulong) baseCoord - (ulong) qB));
        remOut = default;
      }
      else
      {
        floorOut = unchecked((long) ((ulong) baseCoord - (ulong) qB - 1UL));
        remOut = Int192FromUnsignedBigInt(denB - rB);
      }
    }

    private static bool EdgePassesThroughExactPoint(in P2aSweepEdge e, in CrossPoint p)
    {
      if (p.FloorY < e.Lo.Y || p.FloorY > e.Hi.Y) return false;
      if (p.FloorY == e.Hi.Y && !p.RemY.IsZero) return false;
      long minX = e.Lo.X <= e.Hi.X ? e.Lo.X : e.Hi.X;
      long maxX = e.Lo.X >= e.Hi.X ? e.Lo.X : e.Hi.X;
      if (p.FloorX < minX || p.FloorX > maxX) return false;
      if (p.FloorX == maxX && !p.RemX.IsZero) return false;

      if (p.RemY.IsZero && p.RemX.IsZero)
        return FastCrossSign(e.Lo, e.Hi, e.Lo, new Point64(p.FloorX, p.FloorY)) == 0;

      // Exact equation: ((FloorX - Lo.X) * Den + RemX) * dy == ((FloorY - Lo.Y) * Den + RemY) * dx
      var dB = p.Den.ToBigInteger();
      var lhs = (((System.Numerics.BigInteger) p.FloorX - (System.Numerics.BigInteger) e.Lo.X) * dB + p.RemX.ToBigInteger())
                * ((System.Numerics.BigInteger) e.Hi.Y - (System.Numerics.BigInteger) e.Lo.Y);
      var rhs = (((System.Numerics.BigInteger) p.FloorY - (System.Numerics.BigInteger) e.Lo.Y) * dB + p.RemY.ToBigInteger())
                * ((System.Numerics.BigInteger) e.Hi.X - (System.Numerics.BigInteger) e.Lo.X);
      return lhs == rhs;
    }

    private static void PushCrossEvent(ref CrossEvent[] heap, ref int heapCount, in CrossEvent ev, ref long ops)
    {
      if (heapCount == heap.Length)
        Array.Resize(ref heap, heap.Length * 2);
      int idx = heapCount++;
      heap[idx] = ev;
      while (idx > 0)
      {
        ops++;
        int parent = (idx - 1) >> 1;
        if (CompareCrossPoint(in heap[parent].Pt, in heap[idx].Pt) <= 0)
          break;
        CrossEvent tmp = heap[parent];
        heap[parent] = heap[idx];
        heap[idx] = tmp;
        idx = parent;
      }
    }

    private static CrossEvent PopCrossEvent(CrossEvent[] heap, ref int heapCount, ref long ops)
    {
      CrossEvent top = heap[0];
      int last = --heapCount;
      if (last > 0)
      {
        heap[0] = heap[last];
        int idx = 0;
        while (true)
        {
          ops++;
          int left = (idx << 1) + 1;
          if (left >= heapCount) break;
          int smallest = left;
          int right = left + 1;
          if (right < heapCount && CompareCrossPoint(in heap[right].Pt, in heap[left].Pt) < 0)
            smallest = right;
          if (CompareCrossPoint(in heap[idx].Pt, in heap[smallest].Pt) <= 0)
            break;
          CrossEvent tmp = heap[idx];
          heap[idx] = heap[smallest];
          heap[smallest] = tmp;
          idx = smallest;
        }
      }
      return top;
    }

    private static void TryPushCrossingP2a(
      P2aSweepEdge[] edges, int edgeLeft, int edgeRight,
      bool hasMinPoint, in CrossPoint minPt, long minIntY,
      ref CrossEvent[] heap, ref int heapCount, ref long ops)
    {
      if (edgeLeft < 0 || edgeRight < 0 || edgeLeft == edgeRight) return;
      ref readonly P2aSweepEdge e1 = ref edges[edgeLeft];
      ref readonly P2aSweepEdge e2 = ref edges[edgeRight];

      // Cheap Y-slope orientation guard: left crosses to right going upward iff slope(e1) > slope(e2)
      if (FastCrossSign(e1.Lo, e1.Hi, e2.Lo, e2.Hi) <= 0)
        return;

      long minX1 = e1.Lo.X <= e1.Hi.X ? e1.Lo.X : e1.Hi.X;
      long maxX1 = e1.Lo.X >= e1.Hi.X ? e1.Lo.X : e1.Hi.X;
      long minX2 = e2.Lo.X <= e2.Hi.X ? e2.Lo.X : e2.Hi.X;
      long maxX2 = e2.Lo.X >= e2.Hi.X ? e2.Lo.X : e2.Hi.X;
      if (maxX1 < minX2 || minX1 > maxX2 || e1.Hi.Y <= e2.Lo.Y || e2.Hi.Y <= e1.Lo.Y)
        return;

      int s1 = FastCrossSign(e1.Lo, e1.Hi, e1.Lo, e2.Lo);
      int s2 = FastCrossSign(e1.Lo, e1.Hi, e1.Lo, e2.Hi);
      if ((s1 >= 0 && s2 >= 0) || (s1 <= 0 && s2 <= 0))
        return;
      int s3 = FastCrossSign(e2.Lo, e2.Hi, e2.Lo, e1.Lo);
      int s4 = FastCrossSign(e2.Lo, e2.Hi, e2.Lo, e1.Hi);
      if ((s3 >= 0 && s4 >= 0) || (s3 <= 0 && s4 <= 0))
        return;

      Int192 den = Int192.CrossDiff(e1.Lo, e1.Hi, e2.Lo, e2.Hi);
      if (den.Sign <= 0) return;
      Int192 num1 = Int192.CrossDiff(e1.Lo, e2.Lo, e2.Lo, e2.Hi);
      if (num1.Sign <= 0 || num1.CompareTo(den) >= 0) return;

      // Unsigned 64-bit deltas avoid signed overflow even when |Hi - Lo| >= 2^63
      ulong ady1 = unchecked((ulong) e1.Hi.Y - (ulong) e1.Lo.Y);
      bool xNeg = e1.Hi.X < e1.Lo.X;
      ulong adx1 = xNeg
        ? unchecked((ulong) e1.Lo.X - (ulong) e1.Hi.X)
        : unchecked((ulong) e1.Hi.X - (ulong) e1.Lo.X);
      CrossPoint cp;
      cp.Den = den;
      ComputeCoordDivMod(in num1, in den, e1.Lo.Y, ady1, false, out cp.FloorY, out cp.RemY);
      ComputeCoordDivMod(in num1, in den, e1.Lo.X, adx1, xNeg, out cp.FloorX, out cp.RemX);

      if (hasMinPoint)
      {
        if (CompareCrossPoint(in cp, in minPt) <= 0)
          return;
      }
      else
      {
        if (cp.FloorY < minIntY)
          return;
      }

      PushCrossEvent(ref heap, ref heapCount, new CrossEvent { Pt = cp, EdgeA = edgeLeft, EdgeB = edgeRight }, ref ops);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool P2aSegmentsShareEndpoint(in Seg a, in Seg b)
    {
      return (a.A.X == b.A.X && a.A.Y == b.A.Y) || (a.A.X == b.B.X && a.A.Y == b.B.Y) ||
             (a.B.X == b.A.X && a.B.Y == b.A.Y) || (a.B.X == b.B.X && a.B.Y == b.B.Y);
    }

    private sealed class P2aEndpointPosComparer : IComparer<P2aEndpointRef>
    {
      public static readonly P2aEndpointPosComparer Instance = new P2aEndpointPosComparer();
      public int Compare(P2aEndpointRef a, P2aEndpointRef b) => CompareEndpointRefPos(in a, in b);
    }

    private sealed class P2aRayComparer : IComparer<P2aEndpointRef>
    {
      private readonly Point64 _v;
      public P2aRayComparer(Point64 v) { _v = v; }
      public int Compare(P2aEndpointRef a, P2aEndpointRef b) => CompareRayFromSharedVertex(_v, in a, in b);
    }

    private sealed class P2aDelTieComparer : IComparer<int>
    {
      private readonly P2aSweepEdge[] _edges;
      public P2aDelTieComparer(P2aSweepEdge[] edges) { _edges = edges; }
      public int Compare(int a, int b)
      {
        int c = _edges[a].Hi.X.CompareTo(_edges[b].Hi.X);
        return c != 0 ? c : a.CompareTo(b);
      }
    }

    private sealed class P2aInsTieComparer : IComparer<int>
    {
      private readonly P2aSweepEdge[] _edges;
      public P2aInsTieComparer(P2aSweepEdge[] edges) { _edges = edges; }
      public int Compare(int a, int b)
      {
        ref readonly P2aSweepEdge ea = ref _edges[a];
        ref readonly P2aSweepEdge eb = ref _edges[b];
        if (ea.Lo.X != eb.Lo.X) return ea.Lo.X < eb.Lo.X ? -1 : 1;
        int sc = FastCrossSign(ea.Lo, ea.Hi, eb.Lo, eb.Hi);
        return sc != 0 ? sc : a.CompareTo(b);
      }
    }

    private sealed class P2aBundleComparer : IComparer<(int EdgeId, int OrigPos)>
    {
      private readonly P2aSweepEdge[] _edges;
      public P2aBundleComparer(P2aSweepEdge[] edges) { _edges = edges; }
      public int Compare((int EdgeId, int OrigPos) a, (int EdgeId, int OrigPos) b)
      {
        int sc = FastCrossSign(_edges[a.EdgeId].Lo, _edges[a.EdgeId].Hi,
                               _edges[b.EdgeId].Lo, _edges[b.EdgeId].Hi);
        return sc != 0 ? sc : a.OrigPos.CompareTo(b.OrigPos);
      }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int CompareEndpointRefPos(in P2aEndpointRef a, in P2aEndpointRef b)
    {
      if (a.Pt.Y != b.Pt.Y) return a.Pt.Y < b.Pt.Y ? -1 : 1;
      if (a.Pt.X != b.Pt.X) return a.Pt.X < b.Pt.X ? -1 : 1;
      return a.SegIdx.CompareTo(b.SegIdx);
    }

    private static void SortEndpointRefsByVertex(P2aEndpointRef[] arr, int count)
    {
      if (count <= 1) return;
      var keys = new long[count];
      for (int i = 0; i < count; ++i) keys[i] = arr[i].Pt.Y;
      Array.Sort(keys, arr, 0, count);
      int start = 0;
      while (start < count)
      {
        long y = keys[start];
        int end = start + 1;
        while (end < count && keys[end] == y) end++;
        int len = end - start;
        if (len == 2)
        {
          if (CompareEndpointRefPos(in arr[start], in arr[start + 1]) > 0)
          {
            P2aEndpointRef tmp = arr[start];
            arr[start] = arr[start + 1];
            arr[start + 1] = tmp;
          }
        }
        else if (len > 2)
        {
          if (len <= 16)
          {
            for (int i = start + 1; i < end; ++i)
            {
              P2aEndpointRef key = arr[i];
              int j = i - 1;
              while (j >= start && CompareEndpointRefPos(in arr[j], in key) > 0)
              {
                arr[j + 1] = arr[j];
                j--;
              }
              arr[j + 1] = key;
            }
          }
          else
          {
            Array.Sort(arr, start, len, P2aEndpointPosComparer.Instance);
          }
        }
        start = end;
      }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int CompareRayFromSharedVertex(Point64 v, in P2aEndpointRef a, in P2aEndpointRef b)
    {
      int ha = (a.Other.Y > v.Y || (a.Other.Y == v.Y && a.Other.X > v.X)) ? 0 : 1;
      int hb = (b.Other.Y > v.Y || (b.Other.Y == v.Y && b.Other.X > v.X)) ? 0 : 1;
      if (ha != hb) return ha < hb ? -1 : 1;
      int c = FastCrossSign(v, b.Other, v, a.Other);
      if (c != 0) return c;
      int l = DotDiff(v, a.Other, v, a.Other).CompareTo(DotDiff(v, b.Other, v, b.Other));
      return l != 0 ? l : a.SegIdx.CompareTo(b.SegIdx);
    }

    private static void SortDelOrderP2a(P2aSweepEdge[] edges, int[] order, int count)
    {
      if (count <= 1) return;
      var keys = new long[count];
      for (int i = 0; i < count; ++i) keys[i] = edges[order[i]].Hi.Y;
      Array.Sort(keys, order, 0, count);
      int start = 0;
      while (start < count)
      {
        long y = keys[start];
        int end = start + 1;
        while (end < count && keys[end] == y) end++;
        int len = end - start;
        if (len == 2)
        {
          int a = order[start], b = order[start + 1];
          long ax = edges[a].Hi.X, bx = edges[b].Hi.X;
          if (ax > bx || (ax == bx && a > b))
          {
            order[start] = b;
            order[start + 1] = a;
          }
        }
        else if (len > 2)
        {
          if (len <= 16)
          {
            for (int i = start + 1; i < end; ++i)
            {
              int key = order[i];
              long kx = edges[key].Hi.X;
              int j = i - 1;
              while (j >= start)
              {
                int cur = order[j];
                long cx = edges[cur].Hi.X;
                if (cx < kx || (cx == kx && cur <= key)) break;
                order[j + 1] = cur;
                j--;
              }
              order[j + 1] = key;
            }
          }
          else
          {
            Array.Sort(order, start, len, new P2aDelTieComparer(edges));
          }
        }
        start = end;
      }
    }

    private static void SortInsOrderP2a(P2aSweepEdge[] edges, int[] order, int count)
    {
      if (count <= 1) return;
      var keys = new long[count];
      for (int i = 0; i < count; ++i) keys[i] = edges[order[i]].Lo.Y;
      Array.Sort(keys, order, 0, count);
      int start = 0;
      while (start < count)
      {
        long y = keys[start];
        int end = start + 1;
        while (end < count && keys[end] == y) end++;
        int len = end - start;
        if (len == 2)
        {
          int a = order[start], b = order[start + 1];
          ref readonly P2aSweepEdge ea = ref edges[a];
          ref readonly P2aSweepEdge eb = ref edges[b];
          bool swap = ea.Lo.X != eb.Lo.X
            ? ea.Lo.X > eb.Lo.X
            : FastCrossSign(ea.Lo, ea.Hi, eb.Lo, eb.Hi) is int sc && (sc > 0 || (sc == 0 && a > b));
          if (swap)
          {
            order[start] = b;
            order[start + 1] = a;
          }
        }
        else if (len > 2)
        {
          if (len <= 16)
          {
            for (int i = start + 1; i < end; ++i)
            {
              int key = order[i];
              ref readonly P2aSweepEdge ek = ref edges[key];
              int j = i - 1;
              while (j >= start)
              {
                int cur = order[j];
                ref readonly P2aSweepEdge ec = ref edges[cur];
                bool less = ec.Lo.X != ek.Lo.X
                  ? ec.Lo.X < ek.Lo.X
                  : FastCrossSign(ec.Lo, ec.Hi, ek.Lo, ek.Hi) is int sc && (sc != 0 ? sc < 0 : cur <= key);
                if (less) break;
                order[j + 1] = cur;
                j--;
              }
              order[j + 1] = key;
            }
          }
          else
          {
            Array.Sort(order, start, len, new P2aInsTieComparer(edges));
          }
        }
        start = end;
      }
    }

    private static void SortHorzOrderP2a(Seg[] segArr, int[] horzOrder, int count)
    {
      if (count <= 1) return;
      var keys = new long[count];
      for (int i = 0; i < count; ++i) keys[i] = segArr[horzOrder[i]].MinY;
      Array.Sort(keys, horzOrder, 0, count);
      int start = 0;
      while (start < count)
      {
        long y = keys[start];
        int end = start + 1;
        while (end < count && keys[end] == y) end++;
        int len = end - start;
        if (len == 2)
        {
          int a = horzOrder[start], b = horzOrder[start + 1];
          long ax = segArr[a].MinX, bx = segArr[b].MinX;
          if (ax > bx || (ax == bx && (segArr[a].MaxX > segArr[b].MaxX || (segArr[a].MaxX == segArr[b].MaxX && a > b))))
          {
            horzOrder[start] = b;
            horzOrder[start + 1] = a;
          }
        }
        else if (len > 2)
        {
          if (len <= 16)
          {
            for (int i = start + 1; i < end; ++i)
            {
              int key = horzOrder[i];
              Seg sk = segArr[key];
              int j = i - 1;
              while (j >= start)
              {
                int cur = horzOrder[j];
                Seg sc = segArr[cur];
                if (sc.MinX < sk.MinX || (sc.MinX == sk.MinX &&
                    (sc.MaxX < sk.MaxX || (sc.MaxX == sk.MaxX && cur <= key))))
                  break;
                horzOrder[j + 1] = cur;
                j--;
              }
              horzOrder[j + 1] = key;
            }
          }
          else
          {
            Array.Sort(horzOrder, start, len, new HorzSegComparer(segArr));
          }
        }
        start = end;
      }
    }

    private static void CollectPairSplitsBySweep(
      Seg[] segArr,
      Dictionary<int, List<Point64>> splits,
      HashSet<PtKey> hotPixels,
      ref long phase2aOps)
    {
      int nSegs = segArr.Length;
      if (nSegs < 2) return;

      // Step 0: Find all shared-endpoint collinear ray overlaps without quadratic vertex pairs
      var endRefs = new P2aEndpointRef[nSegs * 2];
      int nonHorzCount = 0;
      int horzCount = 0;
      for (int i = 0; i < nSegs; ++i)
      {
        Seg s = segArr[i];
        endRefs[i * 2] = new P2aEndpointRef { Pt = new PtKey(s.A), SegIdx = i, Other = s.B };
        endRefs[i * 2 + 1] = new P2aEndpointRef { Pt = new PtKey(s.B), SegIdx = i, Other = s.A };
        if (s.A.Y == s.B.Y) horzCount++;
        else nonHorzCount++;
      }
      SortEndpointRefsByVertex(endRefs, endRefs.Length);
      phase2aOps += nSegs * 2;

      int erIdx = 0;
      while (erIdx < endRefs.Length)
      {
        PtKey vKey = endRefs[erIdx].Pt;
        int erEnd = erIdx + 1;
        while (erEnd < endRefs.Length && endRefs[erEnd].Pt.X == vKey.X && endRefs[erEnd].Pt.Y == vKey.Y)
          erEnd++;
        int deg = erEnd - erIdx;
        if (deg == 2)
        {
          phase2aOps++;
          Point64 v = vKey.ToPoint64();
          int seg0 = endRefs[erIdx].SegIdx, seg1 = endRefs[erIdx + 1].SegIdx;
          if (seg0 != seg1)
          {
            Point64 p0 = endRefs[erIdx].Other;
            Point64 p1 = endRefs[erIdx + 1].Other;
            if (FastCrossSign(v, p0, v, p1) == 0 && DotDiff(v, p0, v, p1).Sign > 0)
            {
              if (DotDiff(v, p1, v, p1).CompareTo(DotDiff(v, p0, v, p0)) < 0)
                AddSplitPoint(splits, seg0, p1);
              else
                AddSplitPoint(splits, seg1, p0);
            }
          }
        }
        else if (deg >= 3)
        {
          Point64 v = vKey.ToPoint64();
          if (deg <= 16)
          {
            for (int i = erIdx + 1; i < erEnd; ++i)
            {
              P2aEndpointRef key = endRefs[i];
              int j = i - 1;
              while (j >= erIdx && CompareRayFromSharedVertex(v, in endRefs[j], in key) > 0)
              {
                endRefs[j + 1] = endRefs[j];
                j--;
                phase2aOps++;
              }
              endRefs[j + 1] = key;
            }
          }
          else
          {
            Array.Sort(endRefs, erIdx, deg, new P2aRayComparer(v));
            phase2aOps += deg;
          }
          int r = erIdx;
          while (r < erEnd)
          {
            int rHalf = (endRefs[r].Other.Y > v.Y || (endRefs[r].Other.Y == v.Y && endRefs[r].Other.X > v.X)) ? 0 : 1;
            int rEnd = r + 1;
            while (rEnd < erEnd)
            {
              int h2 = (endRefs[rEnd].Other.Y > v.Y || (endRefs[rEnd].Other.Y == v.Y && endRefs[rEnd].Other.X > v.X)) ? 0 : 1;
              if (h2 != rHalf || FastCrossSign(v, endRefs[r].Other, v, endRefs[rEnd].Other) != 0)
                break;
              rEnd++;
            }
            for (int a = r; a < rEnd - 1; ++a)
            {
              Point64 pa = endRefs[a].Other;
              for (int b = a + 1; b < rEnd; ++b)
              {
                phase2aOps++;
                if (endRefs[b].SegIdx == endRefs[a].SegIdx) continue;
                Point64 pb = endRefs[b].Other;
                if (pa.X == pb.X && pa.Y == pb.Y) continue;
                AddSplitPoint(splits, endRefs[b].SegIdx, pa);
              }
            }
            r = rEnd;
          }
        }
        erIdx = erEnd;
      }

      if (nonHorzCount == 0 && horzCount < 2)
        return;

      var edges = new P2aSweepEdge[nonHorzCount];
      int ei = 0;
      var horzOrder = horzCount > 0 ? new int[horzCount] : Array.Empty<int>();
      int hi = 0;
      for (int i = 0; i < nSegs; ++i)
      {
        Seg s = segArr[i];
        if (s.A.Y == s.B.Y)
        {
          horzOrder[hi++] = i;
        }
        else
        {
          bool down = s.A.Y > s.B.Y;
          edges[ei++] = new P2aSweepEdge
          {
            Lo = down ? s.B : s.A,
            Hi = down ? s.A : s.B,
            SegIdx = i
          };
        }
      }

      int[] delOrder = nonHorzCount > 0 ? new int[nonHorzCount] : Array.Empty<int>();
      int[] insOrder = nonHorzCount > 0 ? new int[nonHorzCount] : Array.Empty<int>();
      for (int i = 0; i < nonHorzCount; ++i)
      {
        delOrder[i] = i;
        insOrder[i] = i;
      }
      if (nonHorzCount > 1)
      {
        SortDelOrderP2a(edges, delOrder, nonHorzCount);
        SortInsOrderP2a(edges, insOrder, nonHorzCount);
      }
      if (horzCount > 1)
        SortHorzOrderP2a(segArr, horzOrder, horzCount);
      phase2aOps += nonHorzCount + horzCount;

      var nodes = nonHorzCount > 0 ? new AvlNodeP[nonHorzCount] : Array.Empty<AvlNodeP>();
      var nodeOfEdge = nonHorzCount > 0 ? new int[nonHorzCount] : Array.Empty<int>();
      var seenBundle = nonHorzCount > 0 ? new int[nonHorzCount] : Array.Empty<int>();
      for (int i = 0; i < nonHorzCount; ++i) nodeOfEdge[i] = -1;
      int root = -1;
      int bundleStamp = 0;
      var crossHeap = new CrossEvent[64];
      int crossHeapCount = 0;
      var seedEdges = new List<int>(8);
      var slotBuf = new List<int>(8);
      var bundleEdges = new List<(int EdgeId, int OrigPos)>(8);

      int delCursor = 0;
      int insCursor = 0;
      int horzCursor = 0;

      while (delCursor < nonHorzCount || insCursor < nonHorzCount || horzCursor < horzCount || crossHeapCount > 0)
      {
        bool hasIntEvent = delCursor < nonHorzCount || insCursor < nonHorzCount || horzCursor < horzCount;
        long nextIntY = long.MaxValue;
        if (delCursor < nonHorzCount && edges[delOrder[delCursor]].Hi.Y < nextIntY)
          nextIntY = edges[delOrder[delCursor]].Hi.Y;
        if (insCursor < nonHorzCount && edges[insOrder[insCursor]].Lo.Y < nextIntY)
          nextIntY = edges[insOrder[insCursor]].Lo.Y;
        if (horzCursor < horzCount && segArr[horzOrder[horzCursor]].MinY < nextIntY)
          nextIntY = segArr[horzOrder[horzCursor]].MinY;

        if (crossHeapCount > 0)
        {
          CrossPoint topPt = crossHeap[0].Pt;
          if (!hasIntEvent || topPt.FloorY < nextIntY)
          {
            ProcessCrossingBundleP2a(
              segArr, edges, nodes, nodeOfEdge, seenBundle, ref bundleStamp,
              ref crossHeap, ref crossHeapCount, in topPt,
              seedEdges, slotBuf, bundleEdges, splits, hotPixels, ref phase2aOps);
            continue;
          }
        }

        long y0 = nextIntY;

        // 1. Delete edges ending at Hi.Y == y0 (check endpoints hitting continuing active edges)
        int delStart = delCursor;
        while (delCursor < nonHorzCount && edges[delOrder[delCursor]].Hi.Y == y0)
        {
          int delId = delOrder[delCursor++];
          int u = nodeOfEdge[delId];
          if (u < 0) continue;

          Point64 hiPt = edges[delId].Hi;
          int delSegIdx = edges[delId].SegIdx;
          int scan = AvlPrevNodeP(nodes, u);
          while (scan >= 0)
          {
            int ne = nodes[scan].EdgeId;
            if (!PassesThroughIntP2a(in edges[ne], hiPt)) break;
            if (edges[ne].Hi.Y > y0)
              CollectPairSplits(in segArr[delSegIdx], in segArr[edges[ne].SegIdx], delSegIdx, edges[ne].SegIdx, splits, hotPixels);
            scan = AvlPrevNodeP(nodes, scan);
            phase2aOps++;
          }
          scan = AvlNextNodeP(nodes, u);
          while (scan >= 0)
          {
            int ne = nodes[scan].EdgeId;
            if (!PassesThroughIntP2a(in edges[ne], hiPt)) break;
            if (edges[ne].Hi.Y > y0)
              CollectPairSplits(in segArr[delSegIdx], in segArr[edges[ne].SegIdx], delSegIdx, edges[ne].SegIdx, splits, hotPixels);
            scan = AvlNextNodeP(nodes, scan);
            phase2aOps++;
          }

          int predNode = AvlPrevNodeP(nodes, u);
          int succNode = AvlNextNodeP(nodes, u);
          int predEdge = predNode >= 0 ? nodes[predNode].EdgeId : -1;
          int succEdge = succNode >= 0 ? nodes[succNode].EdgeId : -1;
          root = AvlDeleteNodeP(nodes, root, u, nodeOfEdge, ref phase2aOps);
          if (predEdge >= 0 && succEdge >= 0 && edges[predEdge].Hi.Y > y0 && edges[succEdge].Hi.Y > y0)
            TryPushCrossingP2a(edges, predEdge, succEdge, false, default, y0, ref crossHeap, ref crossHeapCount, ref phase2aOps);
        }
        int delEnd = delCursor;

        // 2. Process proper crossings whose exact rational height == y0
        while (crossHeapCount > 0 && crossHeap[0].Pt.FloorY == y0 && crossHeap[0].Pt.RemY.IsZero)
        {
          CrossPoint topPt = crossHeap[0].Pt;
          ProcessCrossingBundleP2a(
            segArr, edges, nodes, nodeOfEdge, seenBundle, ref bundleStamp,
            ref crossHeap, ref crossHeapCount, in topPt,
            seedEdges, slotBuf, bundleEdges, splits, hotPixels, ref phase2aOps);
        }

        // Find insBatch slice on y0 so Step 3 can merge against horzBatch
        int insStart = insCursor;
        while (insCursor < nonHorzCount && edges[insOrder[insCursor]].Lo.Y == y0)
          insCursor++;
        int insEnd = insCursor;

        // 3. Process horizontal segments at MinY == y0 against horz/del/ins/active continuing edges
        int horzStart = horzCursor;
        while (horzCursor < horzCount && segArr[horzOrder[horzCursor]].MinY == y0)
          horzCursor++;
        int horzEnd = horzCursor;
        if (horzStart < horzEnd)
        {
          int dBase = delStart;
          int iBase = insStart;
          for (int hIdx = horzStart; hIdx < horzEnd; ++hIdx)
          {
            int hSegId = horzOrder[hIdx];
            Seg hSeg = segArr[hSegId];
            phase2aOps++;

            // 3a. Horizontal vs Horizontal overlap on y0
            for (int h2Idx = hIdx + 1; h2Idx < horzEnd; ++h2Idx)
            {
              int h2SegId = horzOrder[h2Idx];
              Seg h2Seg = segArr[h2SegId];
              if (h2Seg.MinX > hSeg.MaxX) break;
              phase2aOps++;
              if (!P2aSegmentsShareEndpoint(in hSeg, in h2Seg))
                CollectPairSplits(in hSeg, in h2Seg, hSegId, h2SegId, splits, hotPixels);
            }

            // 3b. Horizontal vs edges ending at y0 (delBatch sorted by Hi.X)
            while (dBase < delEnd && edges[delOrder[dBase]].Hi.X < hSeg.MinX)
              dBase++;
            for (int k = dBase; k < delEnd && edges[delOrder[k]].Hi.X <= hSeg.MaxX; ++k)
            {
              phase2aOps++;
              int eSegId = edges[delOrder[k]].SegIdx;
              if (!P2aSegmentsShareEndpoint(in hSeg, in segArr[eSegId]))
                CollectPairSplits(in hSeg, in segArr[eSegId], hSegId, eSegId, splits, hotPixels);
            }

            // 3c. Horizontal vs edges starting at y0 (insBatch sorted by Lo.X)
            while (iBase < insEnd && edges[insOrder[iBase]].Lo.X < hSeg.MinX)
              iBase++;
            for (int k = iBase; k < insEnd && edges[insOrder[k]].Lo.X <= hSeg.MaxX; ++k)
            {
              phase2aOps++;
              int eSegId = edges[insOrder[k]].SegIdx;
              if (!P2aSegmentsShareEndpoint(in hSeg, in segArr[eSegId]))
                CollectPairSplits(in hSeg, in segArr[eSegId], hSegId, eSegId, splits, hotPixels);
            }

            // 3d. Horizontal vs continuing active edges in AVL tree spanning y0
            Point64 qMin = new Point64(hSeg.MinX, y0);
            int cur = root;
            int firstNode = -1;
            while (cur >= 0)
            {
              phase2aOps++;
              ref readonly P2aSweepEdge ec = ref edges[nodes[cur].EdgeId];
              if (FastCrossSign(ec.Lo, ec.Hi, ec.Lo, qMin) >= 0)
              {
                firstNode = cur;
                cur = nodes[cur].Left;
              }
              else
              {
                cur = nodes[cur].Right;
              }
            }
            Point64 qMax = new Point64(hSeg.MaxX, y0);
            cur = firstNode;
            while (cur >= 0)
            {
              phase2aOps++;
              ref readonly P2aSweepEdge ec = ref edges[nodes[cur].EdgeId];
              if (FastCrossSign(ec.Lo, ec.Hi, ec.Lo, qMax) > 0)
                break;
              CollectPairSplits(in hSeg, in segArr[ec.SegIdx], hSegId, ec.SegIdx, splits, hotPixels);
              cur = AvlNextNodeP(nodes, cur);
            }
          }
        }

        // 4. Insert edges starting at Lo.Y == y0 and schedule future crossings strictly > y0
        CrossPoint y0FloorCp = new CrossPoint
        {
          FloorY = y0,
          FloorX = long.MaxValue,
          RemY = default,
          RemX = default,
          Den = new Int192(1UL, 0UL, 0L)
        };
        for (int ii = insStart; ii < insEnd; ++ii)
        {
          int id = insOrder[ii];
          root = AvlInsertP2a(edges, nodes, root, id, nodeOfEdge, ref phase2aOps);

          Point64 loPt = edges[id].Lo;
          int newSegIdx = edges[id].SegIdx;
          int predNode = AvlPrevNodeP(nodes, id);
          int scan = predNode;
          while (scan >= 0)
          {
            int ne = nodes[scan].EdgeId;
            if (!PassesThroughIntP2a(in edges[ne], loPt)) break;
            if (edges[ne].Lo.Y < y0)
              CollectPairSplits(in segArr[newSegIdx], in segArr[edges[ne].SegIdx], newSegIdx, edges[ne].SegIdx, splits, hotPixels);
            scan = AvlPrevNodeP(nodes, scan);
            phase2aOps++;
          }
          int succNode = AvlNextNodeP(nodes, id);
          scan = succNode;
          while (scan >= 0)
          {
            int ne = nodes[scan].EdgeId;
            if (!PassesThroughIntP2a(in edges[ne], loPt)) break;
            if (edges[ne].Lo.Y < y0)
              CollectPairSplits(in segArr[newSegIdx], in segArr[edges[ne].SegIdx], newSegIdx, edges[ne].SegIdx, splits, hotPixels);
            scan = AvlNextNodeP(nodes, scan);
            phase2aOps++;
          }

          if (predNode >= 0)
            TryPushCrossingP2a(edges, nodes[predNode].EdgeId, id, true, in y0FloorCp, y0, ref crossHeap, ref crossHeapCount, ref phase2aOps);
          if (succNode >= 0)
            TryPushCrossingP2a(edges, id, nodes[succNode].EdgeId, true, in y0FloorCp, y0, ref crossHeap, ref crossHeapCount, ref phase2aOps);
        }
      }
    }

    private static void ProcessCrossingBundleP2a(
      Seg[] segArr,
      P2aSweepEdge[] edges,
      AvlNodeP[] nodes,
      int[] nodeOfEdge,
      int[] seenBundle,
      ref int bundleStamp,
      ref CrossEvent[] crossHeap,
      ref int crossHeapCount,
      in CrossPoint targetPt,
      List<int> seedEdges,
      List<int> slotBuf,
      List<(int EdgeId, int OrigPos)> bundleEdges,
      Dictionary<int, List<Point64>> splits,
      HashSet<PtKey> hotPixels,
      ref long phase2aOps)
    {
      seedEdges.Clear();
      while (crossHeapCount > 0 && CompareCrossPoint(in crossHeap[0].Pt, in targetPt) == 0)
      {
        CrossEvent ev = PopCrossEvent(crossHeap, ref crossHeapCount, ref phase2aOps);
        if (nodeOfEdge[ev.EdgeA] >= 0) seedEdges.Add(ev.EdgeA);
        if (nodeOfEdge[ev.EdgeB] >= 0) seedEdges.Add(ev.EdgeB);
      }
      if (seedEdges.Count < 2) return;

      bundleStamp++;
      for (int sIdx = 0; sIdx < seedEdges.Count; ++sIdx)
      {
        int seedEdge = seedEdges[sIdx];
        if (seenBundle[seedEdge] == bundleStamp) continue;
        int seedNode = nodeOfEdge[seedEdge];
        if (seedNode < 0 || !EdgePassesThroughExactPoint(in edges[seedEdge], in targetPt))
          continue;

        int firstNode = seedNode;
        while (true)
        {
          int p = AvlPrevNodeP(nodes, firstNode);
          if (p < 0) break;
          int pe = nodes[p].EdgeId;
          if (!EdgePassesThroughExactPoint(in edges[pe], in targetPt))
            break;
          firstNode = p;
        }

        slotBuf.Clear();
        bundleEdges.Clear();
        int curNode = firstNode;
        while (curNode >= 0)
        {
          int ce = nodes[curNode].EdgeId;
          if (curNode != firstNode && !EdgePassesThroughExactPoint(in edges[ce], in targetPt))
            break;
          seenBundle[ce] = bundleStamp;
          slotBuf.Add(curNode);
          bundleEdges.Add((ce, bundleEdges.Count));
          curNode = AvlNextNodeP(nodes, curNode);
        }

        int k = slotBuf.Count;
        if (k < 2) continue;
        phase2aOps += k;

        int repA = bundleEdges[0].EdgeId;
        int repB = -1;
        ref readonly P2aSweepEdge eRepA = ref edges[repA];
        for (int t = 1; t < k; ++t)
        {
          int cand = bundleEdges[t].EdgeId;
          ref readonly P2aSweepEdge eCand = ref edges[cand];
          if (FastCrossSign(eRepA.Lo, eRepA.Hi, eCand.Lo, eCand.Hi) != 0)
          {
            repB = cand;
            break;
          }
        }
        if (repB >= 0)
        {
          Seg segA = segArr[eRepA.SegIdx];
          Seg segB = segArr[edges[repB].SegIdx];
          if (InternalClipper.GetLineIntersectPt(segA.A, segA.B, segB.A, segB.B, out Point64 ip))
          {
            hotPixels.Add(new PtKey(ip));
            for (int t = 0; t < k; ++t)
            {
              int segIdx = edges[bundleEdges[t].EdgeId].SegIdx;
              Seg sk = segArr[segIdx];
              if ((ip.X != sk.A.X || ip.Y != sk.A.Y) && (ip.X != sk.B.X || ip.Y != sk.B.Y))
                AddSplitPoint(splits, segIdx, ip);
            }
          }
        }

        if (k == 2)
        {
          int e0 = bundleEdges[0].EdgeId;
          int e1 = bundleEdges[1].EdgeId;
          if (FastCrossSign(edges[e0].Lo, edges[e0].Hi, edges[e1].Lo, edges[e1].Hi) > 0)
          {
            nodes[slotBuf[0]].EdgeId = e1;
            nodes[slotBuf[1]].EdgeId = e0;
            nodeOfEdge[e1] = slotBuf[0];
            nodeOfEdge[e0] = slotBuf[1];
          }
        }
        else
        {
          if (k <= 16)
          {
            for (int i = 1; i < k; ++i)
            {
              var item = bundleEdges[i];
              int j = i - 1;
              while (j >= 0)
              {
                var prev = bundleEdges[j];
                int sc = FastCrossSign(edges[prev.EdgeId].Lo, edges[prev.EdgeId].Hi,
                                       edges[item.EdgeId].Lo, edges[item.EdgeId].Hi);
                if (sc < 0 || (sc == 0 && prev.OrigPos < item.OrigPos))
                  break;
                bundleEdges[j + 1] = prev;
                j--;
              }
              bundleEdges[j + 1] = item;
            }
          }
          else
          {
            bundleEdges.Sort(new P2aBundleComparer(edges));
          }
          for (int t = 0; t < k; ++t)
          {
            int newE = bundleEdges[t].EdgeId;
            nodes[slotBuf[t]].EdgeId = newE;
            nodeOfEdge[newE] = slotBuf[t];
          }
        }

        int leftOuter = AvlPrevNodeP(nodes, slotBuf[0]);
        if (leftOuter >= 0)
        {
          TryPushCrossingP2a(edges, nodes[leftOuter].EdgeId, nodes[slotBuf[0]].EdgeId,
            true, in targetPt, targetPt.FloorY, ref crossHeap, ref crossHeapCount, ref phase2aOps);
        }
        int rightOuter = AvlNextNodeP(nodes, slotBuf[k - 1]);
        if (rightOuter >= 0)
        {
          TryPushCrossingP2a(edges, nodes[slotBuf[k - 1]].EdgeId, nodes[rightOuter].EdgeId,
            true, in targetPt, targetPt.FloorY, ref crossHeap, ref crossHeapCount, ref phase2aOps);
        }
      }
    }

    private static void CollectHotPixelSplitsBySweep(
      Seg[] segArr,
      HashSet<PtKey> hotPixels,
      Dictionary<int, List<Point64>> splits,
      ref long phase2bOps)
    {
      if (segArr.Length == 0 || hotPixels.Count == 0) return;
      var hotPts = new Point64[hotPixels.Count];
      int hCount = 0;
      foreach (PtKey pk in hotPixels)
        hotPts[hCount++] = pk.ToPoint64();

      CollectDirectedHotPixelSplits(segArr, hotPts, swapXY: false, splits, ref phase2bOps);
      CollectDirectedHotPixelSplits(segArr, hotPts, swapXY: true, splits, ref phase2bOps);
    }

    private static void CollectDirectedHotPixelSplits(
      Seg[] segArr,
      Point64[] hotPts,
      bool swapXY,
      Dictionary<int, List<Point64>> splits,
      ref long phase2bOps)
    {
      int m = 0;
      for (int i = 0; i < segArr.Length; ++i)
      {
        Seg s = segArr[i];
        ulong dx = s.B.X < s.A.X ? unchecked((ulong) s.A.X - (ulong) s.B.X) : unchecked((ulong) s.B.X - (ulong) s.A.X);
        ulong dy = s.B.Y < s.A.Y ? unchecked((ulong) s.A.Y - (ulong) s.B.Y) : unchecked((ulong) s.B.Y - (ulong) s.A.Y);
        if (!swapXY ? (dy >= dx) : (dx > dy))
          m++;
      }
      if (m == 0) return;

      var edges = new SweepEdge[m];
      int ei = 0;
      for (int i = 0; i < segArr.Length; ++i)
      {
        Seg s = segArr[i];
        ulong dx = s.B.X < s.A.X ? unchecked((ulong) s.A.X - (ulong) s.B.X) : unchecked((ulong) s.B.X - (ulong) s.A.X);
        ulong dy = s.B.Y < s.A.Y ? unchecked((ulong) s.A.Y - (ulong) s.B.Y) : unchecked((ulong) s.B.Y - (ulong) s.A.Y);
        if (!swapXY ? (dy < dx) : (dx <= dy))
          continue;

        Point64 pa = swapXY ? new Point64(s.A.Y, s.A.X) : s.A;
        Point64 pb = swapXY ? new Point64(s.B.Y, s.B.X) : s.B;
        bool down = pa.Y > pb.Y;
        edges[ei++] = new SweepEdge
        {
          Lo = down ? pb : pa,
          Hi = down ? pa : pb,
          Payload = i,
          IsDownward = down
        };
      }

      var delKeys = new long[m];
      var delOrder = new int[m];
      var insKeys = new long[m];
      var insOrder = new int[m];
      for (int i = 0; i < m; ++i)
      {
        delKeys[i] = edges[i].Hi.Y;
        delOrder[i] = i;
        insKeys[i] = edges[i].Lo.Y;
        insOrder[i] = i;
      }
      if (m > 1)
      {
        Array.Sort(delKeys, delOrder);
        Array.Sort(insKeys, insOrder);
      }

      int hCount = hotPts.Length;
      var hotKeys = new long[hCount];
      var hotOrder = new int[hCount];
      for (int i = 0; i < hCount; ++i)
      {
        hotKeys[i] = swapXY ? hotPts[i].X : hotPts[i].Y;
        hotOrder[i] = i;
      }
      if (hCount > 1)
        Array.Sort(hotKeys, hotOrder);
      phase2bOps += m + hCount;

      var nodes = new AvlNodeP[m];
      var dummyMap = new int[m];
      for (int i = 0; i < m; ++i) dummyMap[i] = i;
      int root = -1;

      int delCursor = 0;
      int hotCursor = 0;
      int insCursor = 0;
      while (delCursor < m || insCursor < m)
      {
        long nextY = long.MaxValue;
        if (delCursor < m && delKeys[delCursor] < nextY) nextY = delKeys[delCursor];
        if (insCursor < m && insKeys[insCursor] < nextY) nextY = insKeys[insCursor];
        if (root >= 0)
        {
          if (hotCursor < hCount && hotKeys[hotCursor] < nextY)
            nextY = hotKeys[hotCursor];
        }
        else
        {
          while (hotCursor < hCount && hotKeys[hotCursor] < nextY)
            hotCursor++;
        }
        if (root < 0 && delCursor >= m && insCursor >= m)
          break;

        long y0 = nextY;

        while (delCursor < m && delKeys[delCursor] == y0)
        {
          int id = delOrder[delCursor++];
          if (dummyMap[id] >= 0)
            root = AvlDeleteNodeP(nodes, root, dummyMap[id], dummyMap, ref phase2bOps);
        }

        while (hotCursor < hCount && hotKeys[hotCursor] == y0)
        {
          int hOrigIdx = hotOrder[hotCursor++];
          if (root < 0) continue;

          Point64 origV = hotPts[hOrigIdx];
          Point64 tv = swapXY ? new Point64(origV.Y, origV.X) : origV;

          int cur;
          if (tv.X == long.MinValue)
          {
            cur = AvlMinNodeP(nodes, root);
          }
          else
          {
            Point64 qL = new Point64(tv.X - 1, y0);
            int p = root;
            cur = -1;
            while (p >= 0)
            {
              phase2bOps++;
              ref readonly SweepEdge ec = ref edges[nodes[p].EdgeId];
              if (FastCrossSign(ec.Lo, ec.Hi, ec.Lo, qL) > 0)
              {
                cur = p;
                p = nodes[p].Left;
              }
              else
              {
                p = nodes[p].Right;
              }
            }
          }

          bool hasRightBound = tv.X < long.MaxValue;
          Point64 qR = hasRightBound ? new Point64(tv.X + 1, y0) : default;
          while (cur >= 0)
          {
            phase2bOps++;
            ref readonly SweepEdge ec = ref edges[nodes[cur].EdgeId];
            if (hasRightBound && FastCrossSign(ec.Lo, ec.Hi, ec.Lo, qR) >= 0)
              break;

            int origSegIdx = ec.Payload;
            Seg origS = segArr[origSegIdx];
            if (origV.X >= origS.MinX && origV.X <= origS.MaxX &&
                origV.Y >= origS.MinY && origV.Y <= origS.MaxY &&
                (origV.X != origS.A.X || origV.Y != origS.A.Y) &&
                (origV.X != origS.B.X || origV.Y != origS.B.Y) &&
                IsInsideOpenUnitPixel(origS.A, origS.B, origV))
            {
              AddSplitPoint(splits, origSegIdx, origV);
            }
            cur = AvlNextNodeP(nodes, cur);
          }
        }

        while (insCursor < m && insKeys[insCursor] == y0)
        {
          int id = insOrder[insCursor++];
          dummyMap[id] = id;
          root = AvlInsertPhase2b(edges, nodes, root, id, ref phase2bOps);
        }
      }
    }

    private static List<RingInfo>? BuildRepairedRings(List<Path64> inputPaths, bool preserveCollinear, int maxRounds)
    {
      LastRepairRounds = 0;
      LastRepairPhase2aOps = 0;
      LastRepairPhase2bOps = 0;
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
#if NETSTANDARD2_0
      var persistentHotPixels = new HashSet<PtKey>();
#else
      var persistentHotPixels = new HashSet<PtKey>(segs.Count * 2);
#endif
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
        for (int i = 0; i < segArr.Length; ++i)
        {
          persistentHotPixels.Add(new PtKey(segArr[i].A));
          persistentHotPixels.Add(new PtKey(segArr[i].B));
        }

        var splits = new Dictionary<int, List<Point64>>();

        // 2a. Pairwise crossing intersections + collinear segment endpoint overlap splits
        long round2aOps = 0;
        CollectPairSplitsBySweep(segArr, splits, persistentHotPixels, ref round2aOps);
        LastRepairPhase2aOps += round2aOps;

        // 2b. Hot-pixel splits run only on crossing-free & collinear-overlap-free rounds
        if (splits.Count == 0)
        {
          long round2bOps = 0;
          CollectHotPixelSplitsBySweep(segArr, persistentHotPixels, splits, ref round2bOps);
          LastRepairPhase2bOps += round2bOps;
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
        // Unreachable by construction (defensive invariant): multiple DCEL boundary components
        // require nonzero enclosed area and therefore strictly contain >= 2 non-horizontal edges.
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
      return FastCrossSign(r1.Origin, r2.Target, r1.Origin, r1.Target);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int CompareHalfEdgeAngle(Point64 origin, Point64 to1, Point64 to2)
    {
      int h1 = GetHalfPlane(to1.X, origin.X, to1.Y, origin.Y);
      int h2 = GetHalfPlane(to2.X, origin.X, to2.Y, origin.Y);
      if (h1 != h2) return h1 < h2 ? -1 : 1;
      return FastCrossSign(origin, to2, origin, to1);
    }

    private sealed class RayEntryAngleComparer : IComparer<RayEntry>
    {
      public int Compare(RayEntry x, RayEntry y) => CompareRayAngle(in x, in y);
    }
  }
}
