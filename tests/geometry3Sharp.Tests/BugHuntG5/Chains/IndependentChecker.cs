using System;
using System.Collections.Generic;

namespace BugHuntG5.CoreChecker
{
    public sealed class RawMesh
    {
        public readonly double[] Vertices;
        public readonly int[] Triangles;
        public int VertexCount { get { return Vertices.Length / 3; } }
        public int TriangleCount { get { return Triangles.Length / 3; } }

        public RawMesh(double[] vertices, int[] triangles)
        {
            Vertices = vertices ?? new double[0];
            Triangles = triangles ?? new int[0];
        }

        public void GetVertex(int vid, out double x, out double y, out double z)
        {
            int o = vid * 3;
            x = Vertices[o];
            y = Vertices[o + 1];
            z = Vertices[o + 2];
        }

        public void GetBounds(out double minX, out double minY, out double minZ,
                              out double maxX, out double maxY, out double maxZ)
        {
            minX = minY = minZ = double.PositiveInfinity;
            maxX = maxY = maxZ = double.NegativeInfinity;
            int n = VertexCount;
            for (int i = 0; i < n; ++i)
            {
                int o = i * 3;
                double x = Vertices[o], y = Vertices[o + 1], z = Vertices[o + 2];
                if (x < minX) minX = x; if (x > maxX) maxX = x;
                if (y < minY) minY = y; if (y > maxY) maxY = y;
                if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
            }
            if (n == 0)
            {
                minX = minY = minZ = maxX = maxY = maxZ = 0.0;
            }
        }

        public void GetTriangleVertices(int tid,
            out double ax, out double ay, out double az,
            out double bx, out double by, out double bz,
            out double cx, out double cy, out double cz)
        {
            int o = tid * 3;
            GetVertex(Triangles[o], out ax, out ay, out az);
            GetVertex(Triangles[o + 1], out bx, out by, out bz);
            GetVertex(Triangles[o + 2], out cx, out cy, out cz);
        }

        public double BoundingDiagonal()
        {
            GetBounds(out double minX, out double minY, out double minZ,
                      out double maxX, out double maxY, out double maxZ);
            double dx = maxX - minX, dy = maxY - minY, dz = maxZ - minZ;
            return Math.Sqrt(dx * dx + dy * dy + dz * dz);
        }
    }

    public sealed class PartMetrics
    {
        public int PartIndex;
        public int TriangleCount;
        public int BoundaryEdges;
        public double Area;
        public double SignedVolume;
    }

    public sealed class TopologyReport
    {
        public int VertexCount;
        public int TriangleCount;
        public int NonFiniteVertices;
        public int InvalidIndexTriangles;
        public int CollapsedIndexTriangles;
        public int ZeroAreaTriangles;
        public int DegenerateAreaTriangles;
        public int BoundaryEdges;
        public int NonManifoldEdges;
        public int OrientationMismatchEdges;
        public int DuplicateFaces;
        public int OppositeDuplicateFaces;
        public double TotalArea;
        public double TotalSignedVolume;
        public double BoundingDiagonal;
        public List<PartMetrics> Parts = new List<PartMetrics>();

        public bool IsClosedManifoldOriented
        {
            get
            {
                return TriangleCount > 0
                    && NonFiniteVertices == 0
                    && InvalidIndexTriangles == 0
                    && CollapsedIndexTriangles == 0
                    && BoundaryEdges == 0
                    && NonManifoldEdges == 0
                    && OrientationMismatchEdges == 0
                    && DuplicateFaces == 0
                    && OppositeDuplicateFaces == 0;
            }
        }
    }

    public sealed class DistanceReport
    {
        public double MaxAtoB;
        public double MeanAtoB;
        public double MaxBtoA;
        public double MeanBtoA;
        public double SymmetricMax { get { return Math.Max(MaxAtoB, MaxBtoA); } }
    }

    public sealed class OccupancyReport
    {
        public int TestedPoints;
        public int SkippedNearBoundary;
        public int AmbiguousRayPoints;
        public int Mismatches;
        public double MaxSampleViolationX, MaxSampleViolationY, MaxSampleViolationZ;
        public int SampleExpectedInside;
        public int SampleActualInside;
    }

    public sealed class CrossingReport
    {
        public bool UsedBruteForce;
        public int ProperCrossings;
        public int CoplanarOverlaps;
        public int FirstTriA = -1;
        public int FirstTriB = -1;
    }

    public sealed class CheckVerdict
    {
        public bool Passed;
        public string StepName;
        public List<string> Violations = new List<string>();
        public TopologyReport Topology;
        public CrossingReport Crossings;
        public OccupancyReport Occupancy;
        public DistanceReport Distance;

        public string Summary()
        {
            if (Passed) return StepName + ": OK";
            return StepName + ": FAIL (" + string.Join("; ", Violations) + ")";
        }
    }

    public enum CheckerBoolOp
    {
        Union = 0,
        Difference = 1,
        Intersection = 2
    }

    public struct SplitMix64
    {
        private ulong state;
        public SplitMix64(ulong seed) { state = seed; }

        public ulong NextU64()
        {
            state += 0x9E3779B97F4A7C15UL;
            ulong z = state;
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            return z ^ (z >> 31);
        }

        public double NextDouble()
        {
            return (NextU64() >> 11) * (1.0 / (1UL << 53));
        }

        public double NextRange(double lo, double hi)
        {
            return lo + (hi - lo) * NextDouble();
        }
    }

    public sealed class IndependentBvh
    {
        public readonly RawMesh Mesh;
        private readonly double[] triBoxes;
        private readonly int[] triOrder;
        private readonly double[] nodeBoxes;
        private readonly int[] nodeLeft;
        private readonly int[] nodeRight;
        private readonly int[] nodeStart;
        private readonly int[] nodeCount;
        private int nodeUsed;
        public readonly int Root;

        public IndependentBvh(RawMesh mesh)
        {
            Mesh = mesh;
            int n = mesh.TriangleCount;
            triBoxes = new double[n * 6];
            triOrder = new int[n];
            for (int t = 0; t < n; ++t)
            {
                triOrder[t] = t;
                int o = t * 3;
                int a = mesh.Triangles[o], b = mesh.Triangles[o + 1], c = mesh.Triangles[o + 2];
                mesh.GetVertex(a, out double ax, out double ay, out double az);
                mesh.GetVertex(b, out double bx, out double by, out double bz);
                mesh.GetVertex(c, out double cx, out double cy, out double cz);
                int bo = t * 6;
                triBoxes[bo + 0] = Math.Min(ax, Math.Min(bx, cx));
                triBoxes[bo + 1] = Math.Min(ay, Math.Min(by, cy));
                triBoxes[bo + 2] = Math.Min(az, Math.Min(bz, cz));
                triBoxes[bo + 3] = Math.Max(ax, Math.Max(bx, cx));
                triBoxes[bo + 4] = Math.Max(ay, Math.Max(by, cy));
                triBoxes[bo + 5] = Math.Max(az, Math.Max(bz, cz));
            }
            int cap = Math.Max(1, 2 * n + 4);
            nodeBoxes = new double[cap * 6];
            nodeLeft = new int[cap];
            nodeRight = new int[cap];
            nodeStart = new int[cap];
            nodeCount = new int[cap];
            nodeUsed = 0;
            Root = n > 0 ? Build(0, n) : -1;
        }

        private int Build(int start, int count)
        {
            int id = nodeUsed++;
            double minX = double.PositiveInfinity, minY = double.PositiveInfinity, minZ = double.PositiveInfinity;
            double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity, maxZ = double.NegativeInfinity;
            for (int i = start; i < start + count; ++i)
            {
                int bo = triOrder[i] * 6;
                if (triBoxes[bo + 0] < minX) minX = triBoxes[bo + 0];
                if (triBoxes[bo + 1] < minY) minY = triBoxes[bo + 1];
                if (triBoxes[bo + 2] < minZ) minZ = triBoxes[bo + 2];
                if (triBoxes[bo + 3] > maxX) maxX = triBoxes[bo + 3];
                if (triBoxes[bo + 4] > maxY) maxY = triBoxes[bo + 4];
                if (triBoxes[bo + 5] > maxZ) maxZ = triBoxes[bo + 5];
            }
            int nb = id * 6;
            nodeBoxes[nb + 0] = minX; nodeBoxes[nb + 1] = minY; nodeBoxes[nb + 2] = minZ;
            nodeBoxes[nb + 3] = maxX; nodeBoxes[nb + 4] = maxY; nodeBoxes[nb + 5] = maxZ;

            if (count <= 8)
            {
                nodeLeft[id] = -1;
                nodeRight[id] = -1;
                nodeStart[id] = start;
                nodeCount[id] = count;
                return id;
            }

            double cMinX = double.PositiveInfinity, cMinY = double.PositiveInfinity, cMinZ = double.PositiveInfinity;
            double cMaxX = double.NegativeInfinity, cMaxY = double.NegativeInfinity, cMaxZ = double.NegativeInfinity;
            double sumX = 0.0, sumY = 0.0, sumZ = 0.0;
            for (int i = start; i < start + count; ++i)
            {
                int bo = triOrder[i] * 6;
                double cx = 0.5 * (triBoxes[bo + 0] + triBoxes[bo + 3]);
                double cy = 0.5 * (triBoxes[bo + 1] + triBoxes[bo + 4]);
                double cz = 0.5 * (triBoxes[bo + 2] + triBoxes[bo + 5]);
                if (cx < cMinX) cMinX = cx; if (cx > cMaxX) cMaxX = cx;
                if (cy < cMinY) cMinY = cy; if (cy > cMaxY) cMaxY = cy;
                if (cz < cMinZ) cMinZ = cz; if (cz > cMaxZ) cMaxZ = cz;
                sumX += cx; sumY += cy; sumZ += cz;
            }
            double dx = cMaxX - cMinX, dy = cMaxY - cMinY, dz = cMaxZ - cMinZ;
            int axis = (dx >= dy && dx >= dz) ? 0 : (dy >= dz ? 1 : 2);
            double midCoord = (axis == 0 ? sumX : (axis == 1 ? sumY : sumZ)) / count;

            int lo = start, hi = start + count - 1;
            while (lo <= hi)
            {
                int bo = triOrder[lo] * 6;
                double c = 0.5 * (triBoxes[bo + axis] + triBoxes[bo + 3 + axis]);
                if (c < midCoord)
                {
                    lo++;
                }
                else
                {
                    int tmp = triOrder[lo];
                    triOrder[lo] = triOrder[hi];
                    triOrder[hi] = tmp;
                    hi--;
                }
            }
            int leftCount = lo - start;
            if (leftCount <= 0 || leftCount >= count) leftCount = count / 2;

            nodeStart[id] = -1;
            nodeCount[id] = 0;
            nodeLeft[id] = Build(start, leftCount);
            nodeRight[id] = Build(start + leftCount, count - leftCount);
            return id;
        }

        public double DistanceToPoint(double px, double py, double pz)
        {
            if (Root < 0) return double.PositiveInfinity;
            double bestSq = double.PositiveInfinity;
            int[] stack = new int[128];
            int sp = 0;
            stack[sp++] = Root;
            while (sp > 0)
            {
                int id = stack[--sp];
                if (BoxDistSq(id, px, py, pz) >= bestSq) continue;
                int left = nodeLeft[id];
                if (left < 0)
                {
                    int s = nodeStart[id], cnt = nodeCount[id];
                    for (int i = s; i < s + cnt; ++i)
                    {
                        int t = triOrder[i];
                        double d2 = IndependentChecker.PointTriangleDistSq(Mesh, t, px, py, pz);
                        if (d2 < bestSq) bestSq = d2;
                    }
                }
                else
                {
                    int right = nodeRight[id];
                    double dL = BoxDistSq(left, px, py, pz);
                    double dR = BoxDistSq(right, px, py, pz);
                    if (dL < dR)
                    {
                        if (dR < bestSq) stack[sp++] = right;
                        if (dL < bestSq) stack[sp++] = left;
                    }
                    else
                    {
                        if (dL < bestSq) stack[sp++] = left;
                        if (dR < bestSq) stack[sp++] = right;
                    }
                }
            }
            return Math.Sqrt(bestSq);
        }

        private double BoxDistSq(int id, double px, double py, double pz)
        {
            int nb = id * 6;
            double dx = 0.0;
            if (px < nodeBoxes[nb + 0]) dx = nodeBoxes[nb + 0] - px;
            else if (px > nodeBoxes[nb + 3]) dx = px - nodeBoxes[nb + 3];
            double dy = 0.0;
            if (py < nodeBoxes[nb + 1]) dy = nodeBoxes[nb + 1] - py;
            else if (py > nodeBoxes[nb + 4]) dy = py - nodeBoxes[nb + 4];
            double dz = 0.0;
            if (pz < nodeBoxes[nb + 2]) dz = nodeBoxes[nb + 2] - pz;
            else if (pz > nodeBoxes[nb + 5]) dz = pz - nodeBoxes[nb + 5];
            return dx * dx + dy * dy + dz * dz;
        }

        private bool RayHitsBox(int id, double ox, double oy, double oz, double invDx, double invDy, double invDz, double pad)
        {
            int nb = id * 6;
            double t1 = (nodeBoxes[nb + 0] - pad - ox) * invDx;
            double t2 = (nodeBoxes[nb + 3] + pad - ox) * invDx;
            double tmin = Math.Min(t1, t2);
            double tmax = Math.Max(t1, t2);

            double t3 = (nodeBoxes[nb + 1] - pad - oy) * invDy;
            double t4 = (nodeBoxes[nb + 4] + pad - oy) * invDy;
            tmin = Math.Max(tmin, Math.Min(t3, t4));
            tmax = Math.Min(tmax, Math.Max(t3, t4));

            double t5 = (nodeBoxes[nb + 2] - pad - oz) * invDz;
            double t6 = (nodeBoxes[nb + 5] + pad - oz) * invDz;
            tmin = Math.Max(tmin, Math.Min(t5, t6));
            tmax = Math.Min(tmax, Math.Max(t5, t6));

            return tmax >= Math.Max(0.0, tmin);
        }

        public bool CastSignedRay(double ox, double oy, double oz,
                                  double dx, double dy, double dz,
                                  double diag,
                                  out int signedWinding, out int hitCount)
        {
            signedWinding = 0;
            hitCount = 0;
            if (Root < 0) return true;
            double invDx = 1.0 / dx, invDy = 1.0 / dy, invDz = 1.0 / dz;
            double pad = 1e-11 * Math.Max(1.0, diag);
            double tEps = 1e-10 * Math.Max(1.0, diag);
            int[] stack = new int[128];
            int sp = 0;
            stack[sp++] = Root;
            while (sp > 0)
            {
                int id = stack[--sp];
                if (!RayHitsBox(id, ox, oy, oz, invDx, invDy, invDz, pad)) continue;
                int left = nodeLeft[id];
                if (left < 0)
                {
                    int s = nodeStart[id], cnt = nodeCount[id];
                    for (int i = s; i < s + cnt; ++i)
                    {
                        int t = triOrder[i];
                        int status = IndependentChecker.RayTriangleMoller(
                            Mesh, t, ox, oy, oz, dx, dy, dz, tEps, out int sign);
                        if (status == -1) return false;
                        if (status == 1)
                        {
                            signedWinding += sign;
                            hitCount++;
                        }
                    }
                }
                else
                {
                    stack[sp++] = nodeRight[id];
                    stack[sp++] = left;
                }
            }
            return true;
        }

        public void TraverseOverlappingPairs(double pad, Action<int, int> onPair, int maxPairs = 500000)
        {
            if (Root < 0) return;
            int visited = 0;
            TraverseSelf(Root, pad, onPair, ref visited, maxPairs);
        }

        private bool BoxesOverlap(int a, int b, double pad)
        {
            int na = a * 6, nb = b * 6;
            return nodeBoxes[na + 0] <= nodeBoxes[nb + 3] + pad && nodeBoxes[na + 3] + pad >= nodeBoxes[nb + 0]
                && nodeBoxes[na + 1] <= nodeBoxes[nb + 4] + pad && nodeBoxes[na + 4] + pad >= nodeBoxes[nb + 1]
                && nodeBoxes[na + 2] <= nodeBoxes[nb + 5] + pad && nodeBoxes[na + 5] + pad >= nodeBoxes[nb + 2];
        }

        private void TraverseSelf(int id, double pad, Action<int, int> onPair, ref int visited, int maxPairs)
        {
            if (visited >= maxPairs) return;
            int left = nodeLeft[id];
            if (left < 0)
            {
                int s = nodeStart[id], cnt = nodeCount[id];
                for (int i = 0; i < cnt && visited < maxPairs; ++i)
                {
                    int ti = triOrder[s + i];
                    for (int j = i + 1; j < cnt && visited < maxPairs; ++j)
                    {
                        int tj = triOrder[s + j];
                        if (TriBoxesOverlap(ti, tj, pad)) { visited++; onPair(ti, tj); }
                    }
                }
                return;
            }
            int right = nodeRight[id];
            TraverseSelf(left, pad, onPair, ref visited, maxPairs);
            TraverseSelf(right, pad, onPair, ref visited, maxPairs);
            TraversePair(left, right, pad, onPair, ref visited, maxPairs);
        }

        private void TraversePair(int a, int b, double pad, Action<int, int> onPair, ref int visited, int maxPairs)
        {
            if (visited >= maxPairs || !BoxesOverlap(a, b, pad)) return;
            int aL = nodeLeft[a], bL = nodeLeft[b];
            if (aL < 0 && bL < 0)
            {
                int sa = nodeStart[a], ca = nodeCount[a];
                int sb = nodeStart[b], cb = nodeCount[b];
                for (int i = 0; i < ca && visited < maxPairs; ++i)
                {
                    int ti = triOrder[sa + i];
                    for (int j = 0; j < cb && visited < maxPairs; ++j)
                    {
                        int tj = triOrder[sb + j];
                        if (TriBoxesOverlap(ti, tj, pad)) { visited++; onPair(ti, tj); }
                    }
                }
                return;
            }
            if (aL < 0)
            {
                TraversePair(a, bL, pad, onPair, ref visited, maxPairs);
                TraversePair(a, nodeRight[b], pad, onPair, ref visited, maxPairs);
            }
            else if (bL < 0)
            {
                TraversePair(aL, b, pad, onPair, ref visited, maxPairs);
                TraversePair(nodeRight[a], b, pad, onPair, ref visited, maxPairs);
            }
            else
            {
                int na = a * 6, nb = b * 6;
                double sa = (nodeBoxes[na + 3] - nodeBoxes[na + 0]) + (nodeBoxes[na + 4] - nodeBoxes[na + 1]) + (nodeBoxes[na + 5] - nodeBoxes[na + 2]);
                double sb = (nodeBoxes[nb + 3] - nodeBoxes[nb + 0]) + (nodeBoxes[nb + 4] - nodeBoxes[nb + 1]) + (nodeBoxes[nb + 5] - nodeBoxes[nb + 2]);
                if (sa >= sb)
                {
                    TraversePair(aL, b, pad, onPair, ref visited, maxPairs);
                    TraversePair(nodeRight[a], b, pad, onPair, ref visited, maxPairs);
                }
                else
                {
                    TraversePair(a, bL, pad, onPair, ref visited, maxPairs);
                    TraversePair(a, nodeRight[b], pad, onPair, ref visited, maxPairs);
                }
            }
        }

        private bool TriBoxesOverlap(int ti, int tj, double pad)
        {
            int ba = ti * 6, bb = tj * 6;
            return triBoxes[ba + 0] <= triBoxes[bb + 3] + pad && triBoxes[ba + 3] + pad >= triBoxes[bb + 0]
                && triBoxes[ba + 1] <= triBoxes[bb + 4] + pad && triBoxes[ba + 4] + pad >= triBoxes[bb + 1]
                && triBoxes[ba + 2] <= triBoxes[bb + 5] + pad && triBoxes[ba + 5] + pad >= triBoxes[bb + 2];
        }
    }

    public static partial class IndependentChecker
    {
        private static readonly double[,] RayDirs = BuildRayDirs();

        private static double[,] BuildRayDirs()
        {
            double[,] raw = new double[,]
            {
                { 1.0, 0.3141592653589793, 0.2718281828459045 },
                { 0.1732050807568877, 1.0, 0.4142135623730950 },
                { 0.2360679774997897, 0.6180339887498949, 1.0 },
                { -0.8314696123025452, 0.4173829104827163, -0.3651284910274195 },
                { 0.5192837461928374, -0.7812394817263549, 0.3461928374651928 },
                { -0.2918374651928374, -0.4918273645192837, -0.8201928374651928 },
                { 0.7129384756192837, 0.1827364519283746, -0.6768192837465192 },
                { -0.4182736451928374, 0.8716253419283746, 0.2561728394651928 }
            };
            int n = raw.GetLength(0);
            for (int i = 0; i < n; ++i)
            {
                double len = Math.Sqrt(raw[i, 0] * raw[i, 0] + raw[i, 1] * raw[i, 1] + raw[i, 2] * raw[i, 2]);
                raw[i, 0] /= len; raw[i, 1] /= len; raw[i, 2] /= len;
            }
            return raw;
        }

        private sealed class LongMixComparer : IEqualityComparer<long>
        {
            public static readonly LongMixComparer Instance = new LongMixComparer();
            public bool Equals(long x, long y) { return x == y; }
            public int GetHashCode(long k)
            {
                ulong z = (ulong)k;
                z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
                z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
                z ^= z >> 31;
                return (int)(z ^ (z >> 32));
            }
        }

        private static long EdgeKey(int u, int v)
        {
            int lo = u < v ? u : v;
            int hi = u < v ? v : u;
            return ((long)lo << 32) | (uint)hi;
        }

        private static long DirectedEdgeKey(int u, int v)
        {
            return ((long)u << 32) | (uint)v;
        }

        public static TopologyReport CheckTopology(RawMesh mesh)
        {
            var rep = new TopologyReport();
            int vc = mesh.VertexCount;
            int tc = mesh.TriangleCount;
            rep.VertexCount = vc;
            rep.TriangleCount = tc;

            for (int i = 0; i < vc; ++i)
            {
                mesh.GetVertex(i, out double x, out double y, out double z);
                if (double.IsNaN(x) || double.IsInfinity(x)
                    || double.IsNaN(y) || double.IsInfinity(y)
                    || double.IsNaN(z) || double.IsInfinity(z))
                {
                    rep.NonFiniteVertices++;
                }
            }

            mesh.GetBounds(out double minX, out double minY, out double minZ,
                           out double maxX, out double maxY, out double maxZ);
            double refX = 0.5 * (minX + maxX);
            double refY = 0.5 * (minY + maxY);
            double refZ = 0.5 * (minZ + maxZ);
            double diag = mesh.BoundingDiagonal();
            rep.BoundingDiagonal = diag;
            double degenAreaTol = 1e-12 * diag * diag;

            var edgeTris = new Dictionary<long, List<int>>(tc * 3 / 2 + 16, LongMixComparer.Instance);
            var directedCounts = new Dictionary<long, int>(tc * 3 + 16, LongMixComparer.Instance);
            var faceMap = new Dictionary<string, int>(tc + 16);
            double[] triAreas = new double[tc];
            double[] triVols = new double[tc];

            for (int t = 0; t < tc; ++t)
            {
                int o = t * 3;
                int a = mesh.Triangles[o], b = mesh.Triangles[o + 1], c = mesh.Triangles[o + 2];
                if (a < 0 || a >= vc || b < 0 || b >= vc || c < 0 || c >= vc)
                {
                    rep.InvalidIndexTriangles++;
                    continue;
                }
                if (a == b || b == c || c == a)
                {
                    rep.CollapsedIndexTriangles++;
                    continue;
                }

                mesh.GetVertex(a, out double ax, out double ay, out double az);
                mesh.GetVertex(b, out double bx, out double by, out double bz);
                mesh.GetVertex(c, out double cx, out double cy, out double cz);

                double ux = bx - ax, uy = by - ay, uz = bz - az;
                double vx = cx - ax, vy = cy - ay, vz = cz - az;
                double nx = uy * vz - uz * vy;
                double ny = uz * vx - ux * vz;
                double nz = ux * vy - uy * vx;
                double area = 0.5 * Math.Sqrt(nx * nx + ny * ny + nz * nz);
                triAreas[t] = area;
                rep.TotalArea += area;
                if (area <= 0.0) rep.ZeroAreaTriangles++;
                if (area <= degenAreaTol) rep.DegenerateAreaTriangles++;

                double rax = ax - refX, ray = ay - refY, raz = az - refZ;
                double rbx = bx - refX, rby = by - refY, rbz = bz - refZ;
                double rcx = cx - refX, rcy = cy - refY, rcz = cz - refZ;
                double cbx = rby * rcz - rbz * rcy;
                double cby = rbz * rcx - rbx * rcz;
                double cbz = rbx * rcy - rby * rcx;
                double vol = (rax * cbx + ray * cby + raz * cbz) / 6.0;
                triVols[t] = vol;
                rep.TotalSignedVolume += vol;

                int[] eU = { a, b, c };
                int[] eV = { b, c, a };
                for (int k = 0; k < 3; ++k)
                {
                    long ek = EdgeKey(eU[k], eV[k]);
                    if (!edgeTris.TryGetValue(ek, out List<int> list))
                    {
                        list = new List<int>(2);
                        edgeTris[ek] = list;
                    }
                    list.Add(t);
                    long dk = DirectedEdgeKey(eU[k], eV[k]);
                    directedCounts.TryGetValue(dk, out int dc);
                    directedCounts[dk] = dc + 1;
                }

                int s0 = a, s1 = b, s2 = c;
                int parity = 0;
                if (s0 > s1) { int tmp = s0; s0 = s1; s1 = tmp; parity ^= 1; }
                if (s1 > s2) { int tmp = s1; s1 = s2; s2 = tmp; parity ^= 1; }
                if (s0 > s1) { int tmp = s0; s0 = s1; s1 = tmp; parity ^= 1; }
                string fkey = s0 + ":" + s1 + ":" + s2;
                int signBit = parity == 0 ? 1 : 2;
                if (faceMap.TryGetValue(fkey, out int mask))
                {
                    if ((mask & signBit) != 0) rep.DuplicateFaces++;
                    else rep.OppositeDuplicateFaces++;
                    faceMap[fkey] = mask | signBit;
                }
                else
                {
                    faceMap[fkey] = signBit;
                }
            }

            foreach (var kv in edgeTris)
            {
                int cnt = kv.Value.Count;
                if (cnt == 1)
                {
                    rep.BoundaryEdges++;
                }
                else if (cnt > 2)
                {
                    rep.NonManifoldEdges++;
                }
                else
                {
                    int u = (int)(kv.Key >> 32);
                    int v = (int)(uint)kv.Key;
                    directedCounts.TryGetValue(DirectedEdgeKey(u, v), out int fwd);
                    directedCounts.TryGetValue(DirectedEdgeKey(v, u), out int rev);
                    if (fwd != 1 || rev != 1) rep.OrientationMismatchEdges++;
                }
            }

            bool[] visited = new bool[tc];
            var queue = new Queue<int>();
            int partIdx = 0;
            for (int t = 0; t < tc; ++t)
            {
                if (visited[t]) continue;
                int o = t * 3;
                int a = mesh.Triangles[o], b = mesh.Triangles[o + 1], c = mesh.Triangles[o + 2];
                if (a < 0 || a >= vc || b < 0 || b >= vc || c < 0 || c >= vc || a == b || b == c || c == a)
                {
                    visited[t] = true;
                    continue;
                }
                var pm = new PartMetrics { PartIndex = partIdx++ };
                visited[t] = true;
                queue.Enqueue(t);
                while (queue.Count > 0)
                {
                    int cur = queue.Dequeue();
                    pm.TriangleCount++;
                    pm.Area += triAreas[cur];
                    pm.SignedVolume += triVols[cur];
                    int co = cur * 3;
                    int ca = mesh.Triangles[co], cb = mesh.Triangles[co + 1], cc = mesh.Triangles[co + 2];
                    long[] keys = { EdgeKey(ca, cb), EdgeKey(cb, cc), EdgeKey(cc, ca) };
                    for (int k = 0; k < 3; ++k)
                    {
                        List<int> nb = edgeTris[keys[k]];
                        if (nb.Count == 1) pm.BoundaryEdges++;
                        for (int j = 0; j < nb.Count; ++j)
                        {
                            int nt = nb[j];
                            if (!visited[nt])
                            {
                                visited[nt] = true;
                                queue.Enqueue(nt);
                            }
                        }
                    }
                }
                rep.Parts.Add(pm);
            }

            return rep;
        }

        public static int RayTriangleMoller(RawMesh mesh, int t,
                                            double ox, double oy, double oz,
                                            double dx, double dy, double dz,
                                            double tEps,
                                            out int sign)
        {
            sign = 0;
            int o = t * 3;
            mesh.GetVertex(mesh.Triangles[o], out double v0x, out double v0y, out double v0z);
            mesh.GetVertex(mesh.Triangles[o + 1], out double v1x, out double v1y, out double v1z);
            mesh.GetVertex(mesh.Triangles[o + 2], out double v2x, out double v2y, out double v2z);

            double e1x = v1x - v0x, e1y = v1y - v0y, e1z = v1z - v0z;
            double e2x = v2x - v0x, e2y = v2y - v0y, e2z = v2z - v0z;
            double px = dy * e2z - dz * e2y;
            double py = dz * e2x - dx * e2z;
            double pz = dx * e2y - dy * e2x;
            double det = e1x * px + e1y * py + e1z * pz;

            double e1LenSq = e1x * e1x + e1y * e1y + e1z * e1z;
            double e2LenSq = e2x * e2x + e2y * e2y + e2z * e2z;
            double scale = Math.Sqrt(e1LenSq * e2LenSq);
            if (scale == 0.0) return 0;

            double tx = ox - v0x, ty = oy - v0y, tz = oz - v0z;
            if (Math.Abs(det) < 1e-12 * scale)
            {
                double nx = e1y * e2z - e1z * e2y;
                double ny = e1z * e2x - e1x * e2z;
                double nz = e1x * e2y - e1y * e2x;
                double nLen = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                if (nLen > 0.0 && Math.Abs((tx * nx + ty * ny + tz * nz) / nLen) < tEps)
                    return -1;
                return 0;
            }

            double invDet = 1.0 / det;
            double u = (tx * px + ty * py + tz * pz) * invDet;
            if (u < -1e-9 || u > 1.0 + 1e-9) return 0;

            double qx = ty * e1z - tz * e1y;
            double qy = tz * e1x - tx * e1z;
            double qz = tx * e1y - ty * e1x;
            double v = (dx * qx + dy * qy + dz * qz) * invDet;
            if (v < -1e-9 || u + v > 1.0 + 1e-9) return 0;

            double dist = (e2x * qx + e2y * qy + e2z * qz) * invDet;
            if (dist < -tEps) return 0;
            if (dist <= tEps) return -1;

            if (u < 1e-8 || v < 1e-8 || (1.0 - u - v) < 1e-8) return -1;

            sign = det < 0.0 ? 1 : -1;
            return 1;
        }

        public static bool TryRayWinding(IndependentBvh bvh, double px, double py, double pz, double diag, out int winding)
        {
            winding = 0;
            int nDirs = RayDirs.GetLength(0);
            int clean = 0;
            int[] values = new int[3];
            for (int d = 0; d < nDirs && clean < 3; ++d)
            {
                if (bvh.CastSignedRay(px, py, pz, RayDirs[d, 0], RayDirs[d, 1], RayDirs[d, 2], diag, out int w, out int _))
                {
                    values[clean++] = w;
                }
            }
            if (clean < 3) return false;
            if (values[0] == values[1] && values[1] == values[2])
            {
                winding = values[0];
                return true;
            }
            return false;
        }

        public static double DirectSolidAngleWinding(RawMesh mesh, double px, double py, double pz)
        {
            double sum = 0.0;
            int tc = mesh.TriangleCount;
            for (int t = 0; t < tc; ++t)
            {
                int o = t * 3;
                mesh.GetVertex(mesh.Triangles[o], out double ax, out double ay, out double az);
                mesh.GetVertex(mesh.Triangles[o + 1], out double bx, out double by, out double bz);
                mesh.GetVertex(mesh.Triangles[o + 2], out double cx, out double cy, out double cz);
                ax -= px; ay -= py; az -= pz;
                bx -= px; by -= py; bz -= pz;
                cx -= px; cy -= py; cz -= pz;
                double la = Math.Sqrt(ax * ax + ay * ay + az * az);
                double lb = Math.Sqrt(bx * bx + by * by + bz * bz);
                double lc = Math.Sqrt(cx * cx + cy * cy + cz * cz);
                if (la == 0.0 || lb == 0.0 || lc == 0.0) continue;
                double num = ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
                double dab = ax * bx + ay * by + az * bz;
                double dbc = bx * cx + by * cy + bz * cz;
                double dca = cx * ax + cy * ay + cz * az;
                double den = la * lb * lc + dab * lc + dbc * la + dca * lb;
                sum += 2.0 * Math.Atan2(num, den);
            }
            return sum / (4.0 * Math.PI);
        }

        public static double PointTriangleDistSq(RawMesh mesh, int t, double px, double py, double pz)
        {
            int o = t * 3;
            mesh.GetVertex(mesh.Triangles[o], out double ax, out double ay, out double az);
            mesh.GetVertex(mesh.Triangles[o + 1], out double bx, out double by, out double bz);
            mesh.GetVertex(mesh.Triangles[o + 2], out double cx, out double cy, out double cz);

            double abx = bx - ax, aby = by - ay, abz = bz - az;
            double acx = cx - ax, acy = cy - ay, acz = cz - az;
            double apx = px - ax, apy = py - ay, apz = pz - az;

            double d1 = abx * apx + aby * apy + abz * apz;
            double d2 = acx * apx + acy * apy + acz * apz;
            if (d1 <= 0.0 && d2 <= 0.0) return apx * apx + apy * apy + apz * apz;

            double bpx = px - bx, bpy = py - by, bpz = pz - bz;
            double d3 = abx * bpx + aby * bpy + abz * bpz;
            double d4 = acx * bpx + acy * bpy + acz * bpz;
            if (d3 >= 0.0 && d4 <= d3) return bpx * bpx + bpy * bpy + bpz * bpz;

            double vc = d1 * d4 - d3 * d2;
            if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
            {
                double v = d1 / (d1 - d3);
                double dx = px - (ax + v * abx), dy = py - (ay + v * aby), dz = pz - (az + v * abz);
                return dx * dx + dy * dy + dz * dz;
            }

            double cpx = px - cx, cpy = py - cy, cpz = pz - cz;
            double d5 = abx * cpx + aby * cpy + abz * cpz;
            double d6 = acx * cpx + acy * cpy + acz * cpz;
            if (d6 >= 0.0 && d5 <= d6) return cpx * cpx + cpy * cpy + cpz * cpz;

            double vb = d5 * d2 - d1 * d6;
            if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
            {
                double w = d2 / (d2 - d6);
                double dx = px - (ax + w * acx), dy = py - (ay + w * acy), dz = pz - (az + w * acz);
                return dx * dx + dy * dy + dz * dz;
            }

            double va = d3 * d6 - d5 * d4;
            if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0)
            {
                double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                double dx = px - (bx + w * (cx - bx)), dy = py - (by + w * (cy - by)), dz = pz - (bz + w * (cz - bz));
                return dx * dx + dy * dy + dz * dz;
            }

            double denom = 1.0 / (va + vb + vc);
            double fv = vb * denom;
            double fw = vc * denom;
            double qx = ax + abx * fv + acx * fw;
            double qy = ay + aby * fv + acy * fw;
            double qz = az + abz * fv + acz * fw;
            double ex = px - qx, ey = py - qy, ez = pz - qz;
            return ex * ex + ey * ey + ez * ez;
        }

        public static double[] SampleSurfacePoints(RawMesh mesh, int sampleCount, ulong seed)
        {
            int tc = mesh.TriangleCount;
            if (tc == 0 || sampleCount <= 0) return new double[0];
            double[] cdf = new double[tc];
            double total = 0.0;
            for (int t = 0; t < tc; ++t)
            {
                int o = t * 3;
                mesh.GetVertex(mesh.Triangles[o], out double ax, out double ay, out double az);
                mesh.GetVertex(mesh.Triangles[o + 1], out double bx, out double by, out double bz);
                mesh.GetVertex(mesh.Triangles[o + 2], out double cx, out double cy, out double cz);
                double ux = bx - ax, uy = by - ay, uz = bz - az;
                double vx = cx - ax, vy = cy - ay, vz = cz - az;
                double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
                total += 0.5 * Math.Sqrt(nx * nx + ny * ny + nz * nz);
                cdf[t] = total;
            }
            if (total <= 0.0) return new double[0];
            var rng = new SplitMix64(seed);
            double[] pts = new double[sampleCount * 3];
            for (int i = 0; i < sampleCount; ++i)
            {
                double target = rng.NextDouble() * total;
                int lo = 0, hi = tc - 1;
                while (lo < hi)
                {
                    int mid = (lo + hi) >> 1;
                    if (cdf[mid] < target) lo = mid + 1;
                    else hi = mid;
                }
                int o = lo * 3;
                mesh.GetVertex(mesh.Triangles[o], out double ax, out double ay, out double az);
                mesh.GetVertex(mesh.Triangles[o + 1], out double bx, out double by, out double bz);
                mesh.GetVertex(mesh.Triangles[o + 2], out double cx, out double cy, out double cz);
                double r1 = Math.Sqrt(rng.NextDouble());
                double r2 = rng.NextDouble();
                double w0 = 1.0 - r1;
                double w1 = r1 * (1.0 - r2);
                double w2 = r1 * r2;
                pts[i * 3 + 0] = w0 * ax + w1 * bx + w2 * cx;
                pts[i * 3 + 1] = w0 * ay + w1 * by + w2 * cy;
                pts[i * 3 + 2] = w0 * az + w1 * bz + w2 * cz;
            }
            return pts;
        }

        public static DistanceReport ComputeSurfaceDistance(RawMesh a, RawMesh b, int samplesPerDirection, ulong seed,
                                                            IndependentBvh bvhA = null, IndependentBvh bvhB = null)
        {
            var rep = new DistanceReport();
            if (a.TriangleCount == 0 || b.TriangleCount == 0)
            {
                rep.MaxAtoB = rep.MeanAtoB = rep.MaxBtoA = rep.MeanBtoA = double.PositiveInfinity;
                return rep;
            }
            bvhA = bvhA ?? new IndependentBvh(a);
            bvhB = bvhB ?? new IndependentBvh(b);

            double[] ptsA = SampleSurfacePoints(a, samplesPerDirection, seed);
            int nA = ptsA.Length / 3;
            double sumA = 0.0, maxA = 0.0;
            for (int i = 0; i < nA; ++i)
            {
                double d = bvhB.DistanceToPoint(ptsA[i * 3], ptsA[i * 3 + 1], ptsA[i * 3 + 2]);
                sumA += d;
                if (d > maxA) maxA = d;
            }
            rep.MaxAtoB = maxA;
            rep.MeanAtoB = nA > 0 ? sumA / nA : 0.0;

            double[] ptsB = SampleSurfacePoints(b, samplesPerDirection, seed ^ 0x55AA55AAUL);
            int nB = ptsB.Length / 3;
            double sumB = 0.0, maxB = 0.0;
            for (int i = 0; i < nB; ++i)
            {
                double d = bvhA.DistanceToPoint(ptsB[i * 3], ptsB[i * 3 + 1], ptsB[i * 3 + 2]);
                sumB += d;
                if (d > maxB) maxB = d;
            }
            rep.MaxBtoA = maxB;
            rep.MeanBtoA = nB > 0 ? sumB / nB : 0.0;
            return rep;
        }

        public static CrossingReport CheckCrossings(RawMesh mesh, int bruteForceLimit = 2500, IndependentBvh bvh = null)
        {
            var rep = new CrossingReport();
            int tc = mesh.TriangleCount;
            if (tc < 2) return rep;
            double diag = Math.Max(1e-30, mesh.BoundingDiagonal());
            double eps = 1e-9 * diag;

            Action<int, int> testPair = (ti, tj) =>
            {
                int oa = ti * 3, ob = tj * 3;
                int a0 = mesh.Triangles[oa], a1 = mesh.Triangles[oa + 1], a2 = mesh.Triangles[oa + 2];
                int b0 = mesh.Triangles[ob], b1 = mesh.Triangles[ob + 1], b2 = mesh.Triangles[ob + 2];
                if (a0 == b0 || a0 == b1 || a0 == b2 || a1 == b0 || a1 == b1 || a1 == b2 || a2 == b0 || a2 == b1 || a2 == b2)
                    return;

                int hit = TriangleTriangleProperCrossing(mesh, ti, tj, eps);
                if (hit == 1)
                {
                    rep.ProperCrossings++;
                    if (rep.FirstTriA < 0) { rep.FirstTriA = ti; rep.FirstTriB = tj; }
                }
                else if (hit == 2)
                {
                    rep.CoplanarOverlaps++;
                    if (rep.FirstTriA < 0) { rep.FirstTriA = ti; rep.FirstTriB = tj; }
                }
            };

            if (tc <= bruteForceLimit)
            {
                rep.UsedBruteForce = true;
                double[] boxes = new double[tc * 6];
                for (int t = 0; t < tc; ++t)
                {
                    int o = t * 3;
                    mesh.GetVertex(mesh.Triangles[o], out double ax, out double ay, out double az);
                    mesh.GetVertex(mesh.Triangles[o + 1], out double bx, out double by, out double bz);
                    mesh.GetVertex(mesh.Triangles[o + 2], out double cx, out double cy, out double cz);
                    int bo = t * 6;
                    boxes[bo + 0] = Math.Min(ax, Math.Min(bx, cx));
                    boxes[bo + 1] = Math.Min(ay, Math.Min(by, cy));
                    boxes[bo + 2] = Math.Min(az, Math.Min(bz, cz));
                    boxes[bo + 3] = Math.Max(ax, Math.Max(bx, cx));
                    boxes[bo + 4] = Math.Max(ay, Math.Max(by, cy));
                    boxes[bo + 5] = Math.Max(az, Math.Max(bz, cz));
                }
                for (int i = 0; i < tc; ++i)
                {
                    int bi = i * 6;
                    for (int j = i + 1; j < tc; ++j)
                    {
                        int bj = j * 6;
                        if (boxes[bi + 0] > boxes[bj + 3] + eps || boxes[bi + 3] + eps < boxes[bj + 0]) continue;
                        if (boxes[bi + 1] > boxes[bj + 4] + eps || boxes[bi + 4] + eps < boxes[bj + 1]) continue;
                        if (boxes[bi + 2] > boxes[bj + 5] + eps || boxes[bi + 5] + eps < boxes[bj + 2]) continue;
                        testPair(i, j);
                    }
                }
            }
            else
            {
                rep.UsedBruteForce = false;
                bvh = bvh ?? new IndependentBvh(mesh);
                bvh.TraverseOverlappingPairs(eps, testPair);
            }
            return rep;
        }

        private static int TriangleTriangleProperCrossing(RawMesh mesh, int ti, int tj, double eps)
        {
            int oa = ti * 3, ob = tj * 3;
            mesh.GetVertex(mesh.Triangles[oa], out double a0x, out double a0y, out double a0z);
            mesh.GetVertex(mesh.Triangles[oa + 1], out double a1x, out double a1y, out double a1z);
            mesh.GetVertex(mesh.Triangles[oa + 2], out double a2x, out double a2y, out double a2z);

            mesh.GetVertex(mesh.Triangles[ob], out double b0x, out double b0y, out double b0z);
            mesh.GetVertex(mesh.Triangles[ob + 1], out double b1x, out double b1y, out double b1z);
            mesh.GetVertex(mesh.Triangles[ob + 2], out double b2x, out double b2y, out double b2z);

            double areaFloor = 1e-14 * (eps / 1e-9) * (eps / 1e-9);
            Cross(a1x - a0x, a1y - a0y, a1z - a0z, a2x - a0x, a2y - a0y, a2z - a0z, out double nax, out double nay, out double naz);
            double naLen = Math.Sqrt(nax * nax + nay * nay + naz * naz);
            if (naLen <= areaFloor) return 0;
            nax /= naLen; nay /= naLen; naz /= naLen;

            double db0 = (b0x - a0x) * nax + (b0y - a0y) * nay + (b0z - a0z) * naz;
            double db1 = (b1x - a0x) * nax + (b1y - a0y) * nay + (b1z - a0z) * naz;
            double db2 = (b2x - a0x) * nax + (b2y - a0y) * nay + (b2z - a0z) * naz;
            double coplanarEps = 1e-4 * eps;
            if ((db0 > coplanarEps && db1 > coplanarEps && db2 > coplanarEps)
                || (db0 < -coplanarEps && db1 < -coplanarEps && db2 < -coplanarEps))
                return 0;

            Cross(b1x - b0x, b1y - b0y, b1z - b0z, b2x - b0x, b2y - b0y, b2z - b0z, out double nbx, out double nby, out double nbz);
            double nbLen = Math.Sqrt(nbx * nbx + nby * nby + nbz * nbz);
            if (nbLen <= areaFloor) return 0;
            nbx /= nbLen; nby /= nbLen; nbz /= nbLen;

            double da0 = (a0x - b0x) * nbx + (a0y - b0y) * nby + (a0z - b0z) * nbz;
            double da1 = (a1x - b0x) * nbx + (a1y - b0y) * nby + (a1z - b0z) * nbz;
            double da2 = (a2x - b0x) * nbx + (a2y - b0y) * nby + (a2z - b0z) * nbz;
            if ((da0 > coplanarEps && da1 > coplanarEps && da2 > coplanarEps)
                || (da0 < -coplanarEps && da1 < -coplanarEps && da2 < -coplanarEps))
                return 0;

            if (Math.Abs(db0) <= coplanarEps && Math.Abs(db1) <= coplanarEps && Math.Abs(db2) <= coplanarEps
                && Math.Abs(da0) <= coplanarEps && Math.Abs(da1) <= coplanarEps && Math.Abs(da2) <= coplanarEps)
            {
                if (CoplanarTrianglesStrictlyOverlap(a0x, a0y, a0z, a1x, a1y, a1z, a2x, a2y, a2z,
                                                     b0x, b0y, b0z, b1x, b1y, b1z, b2x, b2y, b2z,
                                                     nax, nay, naz, eps))
                    return 2;
                return 0;
            }

            if (SegmentStrictlyPiercesTriangle(a0x, a0y, a0z, a1x, a1y, a1z, b0x, b0y, b0z, b1x, b1y, b1z, b2x, b2y, b2z, coplanarEps)
                || SegmentStrictlyPiercesTriangle(a1x, a1y, a1z, a2x, a2y, a2z, b0x, b0y, b0z, b1x, b1y, b1z, b2x, b2y, b2z, coplanarEps)
                || SegmentStrictlyPiercesTriangle(a2x, a2y, a2z, a0x, a0y, a0z, b0x, b0y, b0z, b1x, b1y, b1z, b2x, b2y, b2z, coplanarEps)
                || SegmentStrictlyPiercesTriangle(b0x, b0y, b0z, b1x, b1y, b1z, a0x, a0y, a0z, a1x, a1y, a1z, a2x, a2y, a2z, coplanarEps)
                || SegmentStrictlyPiercesTriangle(b1x, b1y, b1z, b2x, b2y, b2z, a0x, a0y, a0z, a1x, a1y, a1z, a2x, a2y, a2z, coplanarEps)
                || SegmentStrictlyPiercesTriangle(b2x, b2y, b2z, b0x, b0y, b0z, a0x, a0y, a0z, a1x, a1y, a1z, a2x, a2y, a2z, coplanarEps))
                return 1;

            return 0;
        }

        private static bool SegmentStrictlyPiercesTriangle(
            double p0x, double p0y, double p0z,
            double p1x, double p1y, double p1z,
            double v0x, double v0y, double v0z,
            double v1x, double v1y, double v1z,
            double v2x, double v2y, double v2z,
            double distEps)
        {
            double dx = p1x - p0x, dy = p1y - p0y, dz = p1z - p0z;
            double e1x = v1x - v0x, e1y = v1y - v0y, e1z = v1z - v0z;
            double e2x = v2x - v0x, e2y = v2y - v0y, e2z = v2z - v0z;
            double px = dy * e2z - dz * e2y;
            double py = dz * e2x - dx * e2z;
            double pz = dx * e2y - dy * e2x;
            double det = e1x * px + e1y * py + e1z * pz;
            double dLen = Math.Sqrt(dx * dx + dy * dy + dz * dz);
            double nLen = Math.Sqrt((e1y * e2z - e1z * e2y) * (e1y * e2z - e1z * e2y)
                                  + (e1z * e2x - e1x * e2z) * (e1z * e2x - e1x * e2z)
                                  + (e1x * e2y - e1y * e2x) * (e1x * e2y - e1y * e2x));
            if (dLen == 0.0 || nLen == 0.0 || Math.Abs(det) <= 1e-12 * dLen * nLen)
                return false;
            double invDet = 1.0 / det;
            double tx = p0x - v0x, ty = p0y - v0y, tz = p0z - v0z;
            double u = (tx * px + ty * py + tz * pz) * invDet;
            if (u <= 1e-7 || u >= 1.0 - 1e-7) return false;
            double qx = ty * e1z - tz * e1y;
            double qy = tz * e1x - tx * e1z;
            double qz = tx * e1y - ty * e1x;
            double v = (dx * qx + dy * qy + dz * qz) * invDet;
            if (v <= 1e-7 || u + v >= 1.0 - 1e-7) return false;
            double t = (e2x * qx + e2y * qy + e2z * qz) * invDet;
            if (t <= 1e-7 || t >= 1.0 - 1e-7) return false;
            double nx = (e1y * e2z - e1z * e2y) / nLen;
            double ny = (e1z * e2x - e1x * e2z) / nLen;
            double nz = (e1x * e2y - e1y * e2x) / nLen;
            double d0 = (p0x - v0x) * nx + (p0y - v0y) * ny + (p0z - v0z) * nz;
            double d1 = (p1x - v0x) * nx + (p1y - v0y) * ny + (p1z - v0z) * nz;
            return (d0 > distEps && d1 < -distEps) || (d0 < -distEps && d1 > distEps);
        }

        private static bool CoplanarTrianglesStrictlyOverlap(
            double a0x, double a0y, double a0z, double a1x, double a1y, double a1z, double a2x, double a2y, double a2z,
            double b0x, double b0y, double b0z, double b1x, double b1y, double b1z, double b2x, double b2y, double b2z,
            double nx, double ny, double nz, double eps)
        {
            double ax = Math.Abs(nx), ay = Math.Abs(ny), az = Math.Abs(nz);
            int c0, c1;
            if (ax >= ay && ax >= az) { c0 = 1; c1 = 2; }
            else if (ay >= az) { c0 = 0; c1 = 2; }
            else { c0 = 0; c1 = 1; }

            double[] aU = { Pick(a0x, a0y, a0z, c0), Pick(a1x, a1y, a1z, c0), Pick(a2x, a2y, a2z, c0) };
            double[] aV = { Pick(a0x, a0y, a0z, c1), Pick(a1x, a1y, a1z, c1), Pick(a2x, a2y, a2z, c1) };
            double[] bU = { Pick(b0x, b0y, b0z, c0), Pick(b1x, b1y, b1z, c0), Pick(b2x, b2y, b2z, c0) };
            double[] bV = { Pick(b0x, b0y, b0z, c1), Pick(b1x, b1y, b1z, c1), Pick(b2x, b2y, b2z, c1) };

            if (Orient2(aU[0], aV[0], aU[1], aV[1], aU[2], aV[2]) < 0.0)
            {
                double tu = aU[1]; aU[1] = aU[2]; aU[2] = tu;
                double tv = aV[1]; aV[1] = aV[2]; aV[2] = tv;
            }
            if (Orient2(bU[0], bV[0], bU[1], bV[1], bU[2], bV[2]) < 0.0)
            {
                double tu = bU[1]; bU[1] = bU[2]; bU[2] = tu;
                double tv = bV[1]; bV[1] = bV[2]; bV[2] = tv;
            }

            var poly = new List<double[]> { new[] { bU[0], bV[0] }, new[] { bU[1], bV[1] }, new[] { bU[2], bV[2] } };
            for (int e = 0; e < 3; ++e)
            {
                int en = (e + 1) % 3;
                double ex = aU[en] - aU[e], ey = aV[en] - aV[e];
                var next = new List<double[]>();
                int m = poly.Count;
                for (int i = 0; i < m; ++i)
                {
                    double[] p1 = poly[i];
                    double[] p2 = poly[(i + 1) % m];
                    double s1 = ex * (p1[1] - aV[e]) - ey * (p1[0] - aU[e]);
                    double s2 = ex * (p2[1] - aV[e]) - ey * (p2[0] - aU[e]);
                    bool in1 = s1 >= 0.0, in2 = s2 >= 0.0;
                    if (in1 && in2)
                    {
                        next.Add(p2);
                    }
                    else if (in1 && !in2)
                    {
                        double t = s1 / (s1 - s2);
                        next.Add(new[] { p1[0] + t * (p2[0] - p1[0]), p1[1] + t * (p2[1] - p1[1]) });
                    }
                    else if (!in1 && in2)
                    {
                        double t = s1 / (s1 - s2);
                        next.Add(new[] { p1[0] + t * (p2[0] - p1[0]), p1[1] + t * (p2[1] - p1[1]) });
                        next.Add(p2);
                    }
                }
                poly = next;
                if (poly.Count < 3) return false;
            }
            double area2 = 0.0;
            for (int i = 0; i < poly.Count; ++i)
            {
                double[] p1 = poly[i], p2 = poly[(i + 1) % poly.Count];
                area2 += p1[0] * p2[1] - p2[0] * p1[1];
            }
            return Math.Abs(area2) * 0.5 > 10.0 * eps * eps;
        }

        private static double Pick(double x, double y, double z, int idx)
        {
            return idx == 0 ? x : (idx == 1 ? y : z);
        }

        private static double Orient2(double ax, double ay, double bx, double by, double cx, double cy)
        {
            return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
        }

        private static void Cross(double ax, double ay, double az, double bx, double by, double bz,
                                  out double cx, out double cy, out double cz)
        {
            cx = ay * bz - az * by;
            cy = az * bx - ax * bz;
            cz = ax * by - ay * bx;
        }

        public static CheckVerdict CheckCleanSolid(string stepName, RawMesh mesh, bool allowEmpty = false, bool allowZeroAreaTris = false)
        {
            var v = new CheckVerdict { StepName = stepName };
            v.Topology = CheckTopology(mesh);
            if (mesh.TriangleCount == 0)
            {
                if (allowEmpty) { v.Passed = true; return v; }
                v.Violations.Add("empty mesh");
                v.Passed = false;
                return v;
            }
            if (v.Topology.NonFiniteVertices > 0) v.Violations.Add("non-finite vertices=" + v.Topology.NonFiniteVertices);
            if (v.Topology.InvalidIndexTriangles > 0) v.Violations.Add("invalid tri indices=" + v.Topology.InvalidIndexTriangles);
            if (v.Topology.CollapsedIndexTriangles > 0) v.Violations.Add("collapsed tri indices=" + v.Topology.CollapsedIndexTriangles);
            if (v.Topology.BoundaryEdges > 0) v.Violations.Add("open boundary edges=" + v.Topology.BoundaryEdges);
            if (v.Topology.NonManifoldEdges > 0) v.Violations.Add("non-manifold edges=" + v.Topology.NonManifoldEdges);
            if (v.Topology.OrientationMismatchEdges > 0) v.Violations.Add("orientation mismatch edges=" + v.Topology.OrientationMismatchEdges);
            if (v.Topology.DuplicateFaces > 0) v.Violations.Add("duplicate faces=" + v.Topology.DuplicateFaces);
            if (v.Topology.OppositeDuplicateFaces > 0) v.Violations.Add("opposite duplicate faces=" + v.Topology.OppositeDuplicateFaces);
            if (!allowZeroAreaTris && v.Topology.ZeroAreaTriangles > 0) v.Violations.Add("zero-area triangles=" + v.Topology.ZeroAreaTriangles);
            if (v.Topology.TotalSignedVolume <= 0.0) v.Violations.Add("non-positive total signed volume=" + v.Topology.TotalSignedVolume.ToString("G6"));

            v.Crossings = CheckCrossings(mesh);
            if (v.Crossings.ProperCrossings > 0) v.Violations.Add("self-crossings=" + v.Crossings.ProperCrossings);
            if (v.Crossings.CoplanarOverlaps > 0) v.Violations.Add("coplanar overlaps=" + v.Crossings.CoplanarOverlaps);

            v.Passed = v.Violations.Count == 0;
            return v;
        }

        public static CheckVerdict CheckBoolean(string stepName, RawMesh a, RawMesh b, RawMesh result, CheckerBoolOp op,
                                                ulong seed, int numPoints = 400, double surfaceMarginFrac = 2e-4)
        {
            var v = CheckCleanSolid(stepName, result, allowEmpty: true);
            var topoA = CheckTopology(a);
            var topoB = CheckTopology(b);
            var bvhA = new IndependentBvh(a);
            var bvhB = new IndependentBvh(b);
            var bvhR = new IndependentBvh(result);

            a.GetBounds(out double ax0, out double ay0, out double az0, out double ax1, out double ay1, out double az1);
            b.GetBounds(out double bx0, out double by0, out double bz0, out double bx1, out double by1, out double bz1);
            result.GetBounds(out double rx0, out double ry0, out double rz0, out double rx1, out double ry1, out double rz1);

            double minX = Math.Min(ax0, Math.Min(bx0, result.TriangleCount > 0 ? rx0 : ax0));
            double minY = Math.Min(ay0, Math.Min(by0, result.TriangleCount > 0 ? ry0 : ay0));
            double minZ = Math.Min(az0, Math.Min(bz0, result.TriangleCount > 0 ? rz0 : az0));
            double maxX = Math.Max(ax1, Math.Max(bx1, result.TriangleCount > 0 ? rx1 : ax1));
            double maxY = Math.Max(ay1, Math.Max(by1, result.TriangleCount > 0 ? ry1 : ay1));
            double maxZ = Math.Max(az1, Math.Max(bz1, result.TriangleCount > 0 ? rz1 : az1));
            double diag = Math.Sqrt((maxX - minX) * (maxX - minX) + (maxY - minY) * (maxY - minY) + (maxZ - minZ) * (maxZ - minZ));
            double margin = surfaceMarginFrac * Math.Max(1e-12, diag);

            double pad = 0.05 * diag;
            var rng = new SplitMix64(seed);
            var occ = new OccupancyReport();
            for (int i = 0; i < numPoints; ++i)
            {
                double px = rng.NextRange(minX - pad, maxX + pad);
                double py = rng.NextRange(minY - pad, maxY + pad);
                double pz = rng.NextRange(minZ - pad, maxZ + pad);

                if (bvhA.DistanceToPoint(px, py, pz) < margin || bvhB.DistanceToPoint(px, py, pz) < margin
                    || (result.TriangleCount > 0 && bvhR.DistanceToPoint(px, py, pz) < margin))
                {
                    occ.SkippedNearBoundary++;
                    continue;
                }
                if (!TryRayWinding(bvhA, px, py, pz, diag, out int wA)
                    || !TryRayWinding(bvhB, px, py, pz, diag, out int wB))
                {
                    occ.AmbiguousRayPoints++;
                    continue;
                }
                int resW = 0;
                if (result.TriangleCount > 0 && !TryRayWinding(bvhR, px, py, pz, diag, out resW))
                {
                    occ.AmbiguousRayPoints++;
                    continue;
                }
                bool inA = wA > 0;
                bool inB = wB > 0;
                bool inR = resW > 0;
                bool exp = op == CheckerBoolOp.Union ? (inA || inB)
                         : op == CheckerBoolOp.Difference ? (inA && !inB)
                         : (inA && inB);
                occ.TestedPoints++;
                if (inR != exp)
                {
                    occ.Mismatches++;
                    if (occ.Mismatches == 1)
                    {
                        occ.MaxSampleViolationX = px; occ.MaxSampleViolationY = py; occ.MaxSampleViolationZ = pz;
                        occ.SampleExpectedInside = exp ? 1 : 0;
                        occ.SampleActualInside = inR ? 1 : 0;
                    }
                }
            }
            v.Occupancy = occ;
            if (occ.Mismatches > 0)
                v.Violations.Add("ray occupancy mismatches=" + occ.Mismatches + "/" + occ.TestedPoints);

            double volA = topoA.TotalSignedVolume;
            double volB = topoB.TotalSignedVolume;
            double volR = v.Topology.TotalSignedVolume;
            double volTol = 1e-4 * Math.Max(1e-12, Math.Max(Math.Abs(volA), Math.Abs(volB)));
            if (volA > 0 && volB > 0)
            {
                if (op == CheckerBoolOp.Union)
                {
                    if (volR < Math.Max(volA, volB) - volTol || volR > volA + volB + volTol)
                        v.Violations.Add("union volume out of bounds: V=" + volR.ToString("G6") + " vs [" + Math.Max(volA, volB).ToString("G6") + "," + (volA + volB).ToString("G6") + "]");
                }
                else if (op == CheckerBoolOp.Intersection)
                {
                    if (volR < -volTol || volR > Math.Min(volA, volB) + volTol)
                        v.Violations.Add("intersection volume out of bounds: V=" + volR.ToString("G6") + " vs [0," + Math.Min(volA, volB).ToString("G6") + "]");
                }
                else if (op == CheckerBoolOp.Difference)
                {
                    if (volR < Math.Max(0.0, volA - volB) - volTol || volR > volA + volTol)
                        v.Violations.Add("difference volume out of bounds: V=" + volR.ToString("G6") + " vs [" + Math.Max(0.0, volA - volB).ToString("G6") + "," + volA.ToString("G6") + "]");
                }
            }

            if (result.TriangleCount > 0)
            {
                double[] rPts = SampleSurfacePoints(result, 200, seed ^ 0x1234567UL);
                double maxDistToInput = 0.0;
                for (int i = 0; i < rPts.Length / 3; ++i)
                {
                    double dA = bvhA.DistanceToPoint(rPts[i * 3], rPts[i * 3 + 1], rPts[i * 3 + 2]);
                    double dB = bvhB.DistanceToPoint(rPts[i * 3], rPts[i * 3 + 1], rPts[i * 3 + 2]);
                    double d = Math.Min(dA, dB);
                    if (d > maxDistToInput) maxDistToInput = d;
                }
                if (maxDistToInput > 1e-3 * diag)
                    v.Violations.Add("result surface drifts from A u B by " + (maxDistToInput / diag).ToString("G4") + "*diag");
            }

            v.Passed = v.Violations.Count == 0;
            return v;
        }

        public static CheckVerdict CheckRepair(string stepName, RawMesh input, RawMesh repaired, ulong seed,
                                               double maxSurfaceDriftFrac = 0.04, int numPoints = 300)
        {
            var v = CheckCleanSolid(stepName, repaired, allowEmpty: false);
            if (repaired.TriangleCount == 0) return v;

            var topoIn = CheckTopology(input);
            double diag = Math.Max(1e-12, Math.Max(topoIn.BoundingDiagonal, v.Topology.BoundingDiagonal));
            var bvhIn = new IndependentBvh(input);
            var bvhRep = new IndependentBvh(repaired);

            v.Distance = ComputeSurfaceDistance(input, repaired, 300, seed, bvhIn, bvhRep);
            if (v.Distance.MaxBtoA > maxSurfaceDriftFrac * diag && topoIn.BoundaryEdges == 0)
                v.Violations.Add("repaired surface drifts from closed input by " + (v.Distance.MaxBtoA / diag).ToString("G4") + "*diag");
            if (v.Distance.MeanAtoB > 0.02 * diag)
                v.Violations.Add("input surface mean distance to repaired is " + (v.Distance.MeanAtoB / diag).ToString("G4") + "*diag");

            input.GetBounds(out double minX, out double minY, out double minZ, out double maxX, out double maxY, out double maxZ);
            double margin = 2e-3 * diag;
            var rng = new SplitMix64(seed ^ 0xBEEFUL);
            var occ = new OccupancyReport();
            bool useClosedRay = topoIn.IsClosedManifoldOriented && topoIn.TotalSignedVolume > 0.0;
            bool useSolidAngle = !useClosedRay && input.TriangleCount <= 5000 && topoIn.BoundaryEdges < input.TriangleCount && topoIn.NonManifoldEdges == 0 && topoIn.OrientationMismatchEdges == 0 && topoIn.DuplicateFaces == 0 && topoIn.OppositeDuplicateFaces == 0;
            if (useClosedRay || useSolidAngle)
            {
                int limit = useClosedRay ? numPoints : Math.Min(numPoints, 120);
                for (int i = 0; i < limit; ++i)
                {
                    double px = rng.NextRange(minX - 0.05 * diag, maxX + 0.05 * diag);
                    double py = rng.NextRange(minY - 0.05 * diag, maxY + 0.05 * diag);
                    double pz = rng.NextRange(minZ - 0.05 * diag, maxZ + 0.05 * diag);
                    if (bvhIn.DistanceToPoint(px, py, pz) < margin || bvhRep.DistanceToPoint(px, py, pz) < margin)
                    {
                        occ.SkippedNearBoundary++;
                        continue;
                    }
                    bool inIn;
                    if (useClosedRay)
                    {
                        if (!TryRayWinding(bvhIn, px, py, pz, diag, out int wIn)) { occ.AmbiguousRayPoints++; continue; }
                        inIn = wIn > 0;
                    }
                    else
                    {
                        double wSa = DirectSolidAngleWinding(input, px, py, pz);
                        if (wSa > 0.25 && wSa < 0.75) { occ.SkippedNearBoundary++; continue; }
                        inIn = wSa >= 0.75;
                    }
                    if (!TryRayWinding(bvhRep, px, py, pz, diag, out int wRep)) { occ.AmbiguousRayPoints++; continue; }
                    occ.TestedPoints++;
                    if (inIn != (wRep > 0)) occ.Mismatches++;
                }
                v.Occupancy = occ;
                int allowed = useClosedRay ? Math.Max(1, occ.TestedPoints / 50) : Math.Max(2, occ.TestedPoints / 25);
                if (occ.TestedPoints > 20 && occ.Mismatches > allowed)
                    v.Violations.Add("repair occupancy mismatches=" + occ.Mismatches + "/" + occ.TestedPoints);
            }

            v.Passed = v.Violations.Count == 0;
            return v;
        }

        public static CheckVerdict CheckPlaneCutHalves(string stepName, RawMesh input,
                                                       double ox, double oy, double oz,
                                                       double nx, double ny, double nz,
                                                       RawMesh kept, RawMesh removed,
                                                       ulong seed, int numPoints = 400,
                                                       bool allowContacts = false)
        {
            var v = new CheckVerdict { StepName = stepName };
            double nLen = Math.Sqrt(nx * nx + ny * ny + nz * nz);
            nx /= nLen; ny /= nLen; nz /= nLen;

            var topoIn = CheckTopology(input);
            double diag = Math.Max(1e-12, topoIn.BoundingDiagonal);
            double planeTol = 1e-3 * diag;

            var vK = CheckCleanSolid(stepName + ".Kept", kept, allowEmpty: true);
            var vR = CheckCleanSolid(stepName + ".Removed", removed, allowEmpty: true);
            if (!vK.Passed)
            {
                foreach (string s in vK.Violations)
                    if (!allowContacts || !s.StartsWith("self-crossings")) v.Violations.Add("Kept:" + s);
            }
            if (!vR.Passed)
            {
                foreach (string s in vR.Violations)
                    if (!allowContacts || !s.StartsWith("self-crossings")) v.Violations.Add("Removed:" + s);
            }

            for (int i = 0; i < kept.VertexCount; ++i)
            {
                kept.GetVertex(i, out double x, out double y, out double z);
                double sd = (x - ox) * nx + (y - oy) * ny + (z - oz) * nz;
                if (sd > planeTol)
                {
                    v.Violations.Add("Kept vertex on positive side by " + (sd / diag).ToString("G4") + "*diag");
                    break;
                }
            }
            for (int i = 0; i < removed.VertexCount; ++i)
            {
                removed.GetVertex(i, out double x, out double y, out double z);
                double sd = (x - ox) * nx + (y - oy) * ny + (z - oz) * nz;
                if (sd < -planeTol)
                {
                    v.Violations.Add("Removed vertex on negative side by " + (-sd / diag).ToString("G4") + "*diag");
                    break;
                }
            }

            double volIn = topoIn.TotalSignedVolume;
            double volSum = vK.Topology.TotalSignedVolume + vR.Topology.TotalSignedVolume;
            if (volIn > 0.0 && Math.Abs(volSum - volIn) > 1e-3 * volIn + 1e-9 * diag * diag * diag)
                v.Violations.Add("volume sum mismatch: kept+removed=" + volSum.ToString("G6") + " vs input=" + volIn.ToString("G6"));

            var bvhIn = new IndependentBvh(input);
            var bvhK = new IndependentBvh(kept);
            var bvhR = new IndependentBvh(removed);
            input.GetBounds(out double minX, out double minY, out double minZ, out double maxX, out double maxY, out double maxZ);
            double margin = 5e-4 * diag;
            var rng = new SplitMix64(seed);
            var occ = new OccupancyReport();
            for (int i = 0; i < numPoints; ++i)
            {
                double px = rng.NextRange(minX - 0.05 * diag, maxX + 0.05 * diag);
                double py = rng.NextRange(minY - 0.05 * diag, maxY + 0.05 * diag);
                double pz = rng.NextRange(minZ - 0.05 * diag, maxZ + 0.05 * diag);
                double sd = (px - ox) * nx + (py - oy) * ny + (pz - oz) * nz;
                if (Math.Abs(sd) < margin || bvhIn.DistanceToPoint(px, py, pz) < margin)
                {
                    occ.SkippedNearBoundary++;
                    continue;
                }
                if (!TryRayWinding(bvhIn, px, py, pz, diag, out int wIn)) { occ.AmbiguousRayPoints++; continue; }
                int wK = 0, wR = 0;
                if (kept.TriangleCount > 0 && !TryRayWinding(bvhK, px, py, pz, diag, out wK)) { occ.AmbiguousRayPoints++; continue; }
                if (removed.TriangleCount > 0 && !TryRayWinding(bvhR, px, py, pz, diag, out wR)) { occ.AmbiguousRayPoints++; continue; }

                bool inIn = wIn > 0;
                bool expK = inIn && sd < 0.0;
                bool expR = inIn && sd > 0.0;
                occ.TestedPoints++;
                if ((wK > 0) != expK || (wR > 0) != expR)
                {
                    occ.Mismatches++;
                }
            }
            v.Occupancy = occ;
            if (occ.Mismatches > 0)
                v.Violations.Add("plane-cut ray occupancy mismatches=" + occ.Mismatches + "/" + occ.TestedPoints);

            v.Topology = vK.Topology;
            v.Passed = v.Violations.Count == 0;
            return v;
        }

        public static CheckVerdict CheckOffset(string stepName, RawMesh input, RawMesh offset, double distance,
                                               double bandTol, ulong seed, int surfaceSamples = 400, int occPoints = 400)
        {
            var v = CheckCleanSolid(stepName, offset, allowEmpty: distance < 0.0);
            if (offset.TriangleCount == 0)
            {
                if (distance < 0.0)
                {
                    var bvhInEmpty = new IndependentBvh(input);
                    double diagE = Math.Max(1e-12, input.BoundingDiagonal());
                    input.GetBounds(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
                    var rngE = new SplitMix64(seed);
                    double needDist = Math.Abs(distance) + bandTol;
                    for (int i = 0; i < occPoints; ++i)
                    {
                        double px = rngE.NextRange(x0, x1), py = rngE.NextRange(y0, y1), pz = rngE.NextRange(z0, z1);
                        if (TryRayWinding(bvhInEmpty, px, py, pz, diagE, out int w) && w > 0)
                        {
                            double d = bvhInEmpty.DistanceToPoint(px, py, pz);
                            if (d > needDist)
                            {
                                v.Violations.Add("empty inset missed deep interior point at dist=" + d.ToString("G5") + " > |d|+tol=" + needDist.ToString("G5"));
                                break;
                            }
                        }
                    }
                    v.Passed = v.Violations.Count == 0;
                }
                return v;
            }

            var bvhIn = new IndependentBvh(input);
            var bvhOff = new IndependentBvh(offset);
            double diag = Math.Max(1e-12, Math.Max(input.BoundingDiagonal(), offset.BoundingDiagonal()));
            double tol = Math.Max(bandTol, 1e-6 * diag);

            double[] offPts = SampleSurfacePoints(offset, surfaceSamples, seed);
            double maxSignedErr = 0.0;
            for (int i = 0; i < offPts.Length / 3; ++i)
            {
                double px = offPts[i * 3], py = offPts[i * 3 + 1], pz = offPts[i * 3 + 2];
                double unsignedDist = bvhIn.DistanceToPoint(px, py, pz);
                double signedDist;
                if (unsignedDist < 1e-9 * diag)
                {
                    signedDist = 0.0;
                }
                else if (TryRayWinding(bvhIn, px, py, pz, diag, out int w))
                {
                    signedDist = w > 0 ? -unsignedDist : unsignedDist;
                }
                else continue;
                double err = Math.Abs(signedDist - distance);
                if (err > maxSignedErr) maxSignedErr = err;
            }
            if (maxSignedErr > tol * 1.05)
                v.Violations.Add("offset surface signed distance error=" + maxSignedErr.ToString("G5") + " > tol=" + tol.ToString("G5"));

            offset.GetBounds(out double ox0, out double oy0, out double oz0, out double ox1, out double oy1, out double oz1);
            input.GetBounds(out double ix0, out double iy0, out double iz0, out double ix1, out double iy1, out double iz1);
            double minX = Math.Min(ox0, ix0), minY = Math.Min(oy0, iy0), minZ = Math.Min(oz0, iz0);
            double maxX = Math.Max(ox1, ix1), maxY = Math.Max(oy1, iy1), maxZ = Math.Max(oz1, iz1);
            var rng = new SplitMix64(seed ^ 0x9999UL);
            var occ = new OccupancyReport();
            double safetyMargin = tol * 1.25;
            for (int i = 0; i < occPoints; ++i)
            {
                double px = rng.NextRange(minX - Math.Abs(distance), maxX + Math.Abs(distance));
                double py = rng.NextRange(minY - Math.Abs(distance), maxY + Math.Abs(distance));
                double pz = rng.NextRange(minZ - Math.Abs(distance), maxZ + Math.Abs(distance));
                double uDist = bvhIn.DistanceToPoint(px, py, pz);
                if (uDist < 1e-8 * diag) { occ.SkippedNearBoundary++; continue; }
                if (!TryRayWinding(bvhIn, px, py, pz, diag, out int wIn)) { occ.AmbiguousRayPoints++; continue; }
                double sDist = wIn > 0 ? -uDist : uDist;
                if (Math.Abs(sDist - distance) <= safetyMargin) { occ.SkippedNearBoundary++; continue; }
                if (!TryRayWinding(bvhOff, px, py, pz, diag, out int wOff)) { occ.AmbiguousRayPoints++; continue; }
                bool expIn = sDist < distance;
                occ.TestedPoints++;
                if ((wOff > 0) != expIn) occ.Mismatches++;
            }
            v.Occupancy = occ;
            if (occ.Mismatches > 0)
                v.Violations.Add("offset ray occupancy mismatches=" + occ.Mismatches + "/" + occ.TestedPoints);

            v.Passed = v.Violations.Count == 0;
            return v;
        }

        public static CheckVerdict CheckConvexHull(string stepName, RawMesh hull)
        {
            var v = CheckCleanSolid(stepName, hull, allowEmpty: false, allowZeroAreaTris: true);
            if (hull.TriangleCount == 0) return v;
            double diag = Math.Max(1e-12, hull.BoundingDiagonal());
            double planeEps = 1e-4 * diag;
            int tc = hull.TriangleCount;
            int vc = hull.VertexCount;
            double maxOut = 0.0;
            for (int t = 0; t < tc; ++t)
            {
                int o = t * 3;
                hull.GetVertex(hull.Triangles[o], out double ax, out double ay, out double az);
                hull.GetVertex(hull.Triangles[o + 1], out double bx, out double by, out double bz);
                hull.GetVertex(hull.Triangles[o + 2], out double cx, out double cy, out double cz);
                Cross(bx - ax, by - ay, bz - az, cx - ax, cy - ay, cz - az, out double nx, out double ny, out double nz);
                double len = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                if (len <= 1e-14 * diag * diag) continue;
                nx /= len; ny /= len; nz /= len;
                for (int i = 0; i < vc; ++i)
                {
                    hull.GetVertex(i, out double px, out double py, out double pz);
                    double sd = (px - ax) * nx + (py - ay) * ny + (pz - az) * nz;
                    if (sd > maxOut) maxOut = sd;
                }
            }
            if (maxOut > planeEps)
                v.Violations.Add("hull non-convex: vertex outside face plane by " + (maxOut / diag).ToString("G4") + "*diag");
            v.Passed = v.Violations.Count == 0;
            return v;
        }

        public static CheckVerdict CheckConvexDecomposition(string stepName, RawMesh input, RawMesh[] hulls, RawMesh[] parts,
                                                            double absConcavityLimit, ulong seed, int numPoints = 300)
        {
            var v = new CheckVerdict { StepName = stepName };
            if (hulls == null || hulls.Length == 0)
            {
                v.Violations.Add("no hulls produced");
                v.Passed = false;
                return v;
            }
            var topoIn = CheckTopology(input);
            double diag = Math.Max(1e-12, topoIn.BoundingDiagonal);
            double volPartsSum = 0.0;
            var hullBvhs = new IndependentBvh[hulls.Length];
            var partBvhs = parts != null ? new IndependentBvh[parts.Length] : null;

            for (int i = 0; i < hulls.Length; ++i)
            {
                var vh = CheckConvexHull(stepName + ".Hull" + i, hulls[i]);
                if (!vh.Passed) v.Violations.Add("Hull[" + i + "]:" + string.Join(",", vh.Violations));
                hullBvhs[i] = new IndependentBvh(hulls[i]);

                if (parts != null && i < parts.Length && parts[i] != null)
                {
                    var vp = CheckCleanSolid(stepName + ".Part" + i, parts[i], allowEmpty: false);
                    if (!vp.Passed) v.Violations.Add("Part[" + i + "]:" + string.Join(",", vp.Violations));
                    volPartsSum += vp.Topology.TotalSignedVolume;
                    partBvhs[i] = new IndependentBvh(parts[i]);

                    double containTol = 1e-3 * diag;
                    int outsidePartVerts = 0;
                    for (int vi = 0; vi < parts[i].VertexCount; ++vi)
                    {
                        parts[i].GetVertex(vi, out double px, out double py, out double pz);
                        if (hullBvhs[i].DistanceToPoint(px, py, pz) > containTol
                            && TryRayWinding(hullBvhs[i], px, py, pz, diag, out int wh) && wh <= 0)
                        {
                            outsidePartVerts++;
                            break;
                        }
                    }
                    if (outsidePartVerts > 0)
                        v.Violations.Add("Part[" + i + "] vertex outside its Hull[" + i + "]");

                    if (absConcavityLimit > 0.0)
                    {
                        var dist = ComputeSurfaceDistance(parts[i], hulls[i], 150, seed + (ulong)i * 31UL, partBvhs[i], hullBvhs[i]);
                        if (dist.SymmetricMax > absConcavityLimit * 1.15 + 1e-4 * diag)
                            v.Violations.Add("Piece[" + i + "] surface distance " + dist.SymmetricMax.ToString("G5") + " > concavity limit " + absConcavityLimit.ToString("G5"));
                    }
                }
            }

            if (parts != null && parts.Length == hulls.Length && topoIn.TotalSignedVolume > 0.0)
            {
                if (Math.Abs(volPartsSum - topoIn.TotalSignedVolume) > 5e-3 * topoIn.TotalSignedVolume + 1e-8 * diag * diag * diag)
                    v.Violations.Add("parts volume sum " + volPartsSum.ToString("G6") + " vs input " + topoIn.TotalSignedVolume.ToString("G6"));
            }

            var bvhIn = new IndependentBvh(input);
            input.GetBounds(out double minX, out double minY, out double minZ, out double maxX, out double maxY, out double maxZ);
            double margin = 1e-3 * diag;
            var rng = new SplitMix64(seed ^ 0xC0DEUL);
            int missedByHulls = 0;
            int testedIn = 0;
            for (int i = 0; i < numPoints; ++i)
            {
                double px = rng.NextRange(minX, maxX);
                double py = rng.NextRange(minY, maxY);
                double pz = rng.NextRange(minZ, maxZ);
                if (bvhIn.DistanceToPoint(px, py, pz) < margin) continue;
                if (!TryRayWinding(bvhIn, px, py, pz, diag, out int wIn) || wIn <= 0) continue;
                testedIn++;
                bool inAnyHull = false;
                for (int h = 0; h < hullBvhs.Length; ++h)
                {
                    if (hullBvhs[h].DistanceToPoint(px, py, pz) < margin
                        || (TryRayWinding(hullBvhs[h], px, py, pz, diag, out int wh) && wh > 0))
                    {
                        inAnyHull = true;
                        break;
                    }
                }
                if (!inAnyHull) missedByHulls++;
            }
            if (missedByHulls > 0)
                v.Violations.Add("interior input points outside union of hulls=" + missedByHulls + "/" + testedIn);

            v.Passed = v.Violations.Count == 0;
            return v;
        }

        public static CheckVerdict CheckWindingNumbers(string stepName, RawMesh mesh, double[] queryPts, double[] libValues,
                                                       double absTol, bool compareWithRayOnClosed)
        {
            var v = new CheckVerdict { StepName = stepName };
            double diag = Math.Max(1e-12, mesh.BoundingDiagonal());
            var bvh = new IndependentBvh(mesh);
            int n = queryPts.Length / 3;
            double maxErr = 0.0;
            int badCount = 0;
            int firstBad = -1;
            double firstExp = 0.0, firstGot = 0.0;
            for (int i = 0; i < n; ++i)
            {
                double px = queryPts[i * 3], py = queryPts[i * 3 + 1], pz = queryPts[i * 3 + 2];
                if (bvh.DistanceToPoint(px, py, pz) < 1e-6 * diag) continue;
                double lib = libValues[i];
                if (double.IsNaN(lib) || double.IsInfinity(lib))
                {
                    badCount++;
                    if (firstBad < 0) { firstBad = i; firstGot = lib; firstExp = 0.0; }
                    continue;
                }
                double expected;
                if (compareWithRayOnClosed && TryRayWinding(bvh, px, py, pz, diag, out int rw))
                {
                    expected = rw;
                }
                else
                {
                    expected = DirectSolidAngleWinding(mesh, px, py, pz);
                }
                double err = Math.Abs(lib - expected);
                if (err > maxErr) maxErr = err;
                if (err > absTol)
                {
                    badCount++;
                    if (firstBad < 0) { firstBad = i; firstExp = expected; firstGot = lib; }
                }
            }
            if (badCount > 0)
                v.Violations.Add("winding mismatches=" + badCount + "/" + n + " maxErr=" + maxErr.ToString("G5")
                    + " (first idx=" + firstBad + " exp=" + firstExp.ToString("G6") + " got=" + firstGot.ToString("G6") + ")");
            v.Passed = v.Violations.Count == 0;
            return v;
        }

        public static CheckVerdict CheckMinkowskiSum(string stepName, RawMesh a, RawMesh b, RawMesh result, ulong seed)
        {
            var v = CheckCleanSolid(stepName, result, allowEmpty: false);
            if (result.TriangleCount == 0) return v;
            double diag = Math.Max(1e-12, result.BoundingDiagonal());
            var bvhR = new IndependentBvh(result);

            var topoA = CheckTopology(a);
            var topoB = CheckTopology(b);
            if (topoA.TotalSignedVolume > 0.0 && topoB.TotalSignedVolume > 0.0)
            {
                double bmMin = Math.Pow(Math.Pow(topoA.TotalSignedVolume, 1.0 / 3.0) + Math.Pow(topoB.TotalSignedVolume, 1.0 / 3.0), 3.0);
                if (v.Topology.TotalSignedVolume < bmMin * (1.0 - 1e-4))
                    v.Violations.Add("Brunn-Minkowski violated: V=" + v.Topology.TotalSignedVolume.ToString("G6") + " < " + bmMin.ToString("G6"));
            }

            var rng = new SplitMix64(seed);
            double[,] axisDirs = new double[,] {
                { 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 }, { 0, 0, 1 }, { 0, 0, -1 }
            };
            int nDirs = 70;
            double maxSupportErr = 0.0;
            for (int i = 0; i < nDirs; ++i)
            {
                double dx, dy, dz;
                if (i < 6)
                {
                    dx = axisDirs[i, 0]; dy = axisDirs[i, 1]; dz = axisDirs[i, 2];
                }
                else
                {
                    double u = rng.NextRange(-1.0, 1.0);
                    double phi = rng.NextRange(0.0, 2.0 * Math.PI);
                    double r = Math.Sqrt(Math.Max(0.0, 1.0 - u * u));
                    dx = r * Math.Cos(phi); dy = r * Math.Sin(phi); dz = u;
                }

                double sA = Support(a, dx, dy, dz);
                double sB = Support(b, dx, dy, dz);
                double sR = Support(result, dx, dy, dz);
                double err = Math.Abs(sR - (sA + sB));
                if (err > maxSupportErr) maxSupportErr = err;
            }
            if (maxSupportErr > 1e-4 * diag)
                v.Violations.Add("Minkowski support mismatch max=" + (maxSupportErr / diag).ToString("G4") + "*diag");

            int pairChecks = 128;
            int outsideCount = 0;
            for (int i = 0; i < pairChecks; ++i)
            {
                int ia = (int)(rng.NextU64() % (ulong)a.VertexCount);
                int ib = (int)(rng.NextU64() % (ulong)b.VertexCount);
                a.GetVertex(ia, out double ax, out double ay, out double az);
                b.GetVertex(ib, out double bx, out double by, out double bz);
                double sx = ax + bx, sy = ay + by, sz = az + bz;
                double d = bvhR.DistanceToPoint(sx, sy, sz);
                if (d > 1e-4 * diag)
                {
                    if (TryRayWinding(bvhR, sx, sy, sz, diag, out int w) && w <= 0)
                        outsideCount++;
                }
            }
            if (outsideCount > 0)
                v.Violations.Add("Minkowski vertex sums outside result=" + outsideCount + "/" + pairChecks);

            v.Passed = v.Violations.Count == 0;
            return v;
        }

        private static double Support(RawMesh m, double dx, double dy, double dz)
        {
            double best = double.NegativeInfinity;
            int n = m.VertexCount;
            for (int i = 0; i < n; ++i)
            {
                m.GetVertex(i, out double x, out double y, out double z);
                double dot = x * dx + y * dy + z * dz;
                if (dot > best) best = dot;
            }
            return best;
        }
    }
}
