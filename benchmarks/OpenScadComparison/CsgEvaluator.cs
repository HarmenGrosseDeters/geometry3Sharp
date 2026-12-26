// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Threading;
using g3;
using gs;

namespace OpenScadComparison
{
    public enum EvalStatus
    {
        Ok = 0,
        Empty,
        Unsupported,
        Failed,
        Cancelled
    }

    public sealed class EvalResult
    {
        public EvalStatus Status;
        public string Message;
        public DMesh3 Mesh;
        public bool Clean;
        public string NotCleanReason;
        public double Volume = double.NaN;
        public double Area = double.NaN;
        public int Triangles;
        public int Vertices;
        public long ElapsedMs;

        public int LeafCount;
        public int DisabledCount;
        public int BackgroundCount;
        public int DebugCount;
        public int RootOverrideCount;
        public int BooleanOps;
        public int HullOps;
        public int MinkowskiOps;
        public int ExtrudeOps;
        public int RevolveOps;
        public int MissingLeaves;
        public SortedDictionary<string, int> UnsupportedCounts = new SortedDictionary<string, int>(StringComparer.Ordinal);
        public List<string> Warnings = new List<string>();
    }

    /// <summary>
    /// Clean-room evaluator for OpenSCAD .csg trees on geometry3Sharp.
    /// Supported: multmatrix, group, union, difference, intersection, hull (ConvexHull3),
    /// convex minkowski (ConvexHull3 of pairwise vertex sums), linear_extrude (TriangulatedPolygonGenerator +
    /// MeshExtrudeMesh, or ContourLoftStack for twist/scale), rotate_extrude (Curve3Axis3RevolveGenerator),
    /// 2D shapes/booleans/offset via Clipper2Polygons, color, render, leaf meshes (identical OpenSCAD $fn
    /// tessellation), and procedural cube/cylinder/sphere/polyhedron.
    /// Every unsupported node (e.g. non-convex minkowski, text, surface, projection) is counted explicitly
    /// and never dropped silently.
    /// </summary>
    public sealed class CsgEvaluator
    {
        public const int MaxMinkowskiPoints = 250_000;
        public const int DefaultSlices = 32;
        public const int MaxFn = 4096;
        public const int MaxSlices = 4096;

        static readonly HashSet<string> SupportedContainers = new HashSet<string>(StringComparer.Ordinal) {
            "group", "union", "difference", "intersection", "hull", "minkowski", "multmatrix",
            "linear_extrude", "rotate_extrude", "color", "render"
        };

        static readonly HashSet<string> SupportedLeaves = new HashSet<string>(StringComparer.Ordinal) {
            "cube", "cylinder", "sphere", "polyhedron", "import", "mesh"
        };

        public string LeafDirectory;
        static readonly bool ExtrudeAsLeaf = System.Environment.GetEnvironmentVariable("G3_EXTRUDE_AS_LEAF") == "1";
        public string BaseDirectory;
        public int DefaultFn = DefaultSlices;
        public bool SafeRounding = true;
        public CancellationToken Cancellation = CancellationToken.None;

        Dictionary<CsgNode, int> leafIds;
        EvalResult current;

        public EvalResult Evaluate(IReadOnlyList<CsgNode> roots)
        {
            var sw = Stopwatch.StartNew();
            leafIds = new Dictionary<CsgNode, int>();
            current = new EvalResult();

            if (roots == null || roots.Count == 0) {
                current.Status = EvalStatus.Empty;
                current.Message = "empty CSG tree";
                current.ElapsedMs = sw.ElapsedMilliseconds;
                return current;
            }

            try {
                // Honor OpenSCAD's '!' root modifier if present.
                CsgNode rootOverride = FindFirstRoot(roots);
                IReadOnlyList<CsgNode> activeRoots;
                if (rootOverride != null) {
                    current.RootOverrideCount = 1;
                    activeRoots = new[] { rootOverride };
                } else {
                    activeRoots = roots;
                }

                // Pre-scan the entire active tree so unsupported node counts and leaf IDs are deterministic
                // and independent of runtime short-circuits in difference()/intersection().
                int nextId = 0;
                foreach (CsgNode r in activeRoots) {
                    ScanUnsupported(r);
                    AssignLeafIds(r, ref nextId);
                }

                if (current.UnsupportedCounts.Count > 0) {
                    current.Status = EvalStatus.Unsupported;
                    current.Message = "unsupported CSG nodes: " + string.Join(", ",
                        current.UnsupportedCounts.Select(kv => $"{kv.Key}={kv.Value}"));
                    current.ElapsedMs = sw.ElapsedMilliseconds;
                    return current;
                }

                DMesh3 mesh = activeRoots.Count == 1
                    ? EvalNode(activeRoots[0], CsgMatrix4.Identity)
                    : EvalUnion(activeRoots, CsgMatrix4.Identity);

                if (current.Status == EvalStatus.Unsupported) {
                    current.ElapsedMs = sw.ElapsedMilliseconds;
                    return current;
                }
                if (current.Status == EvalStatus.Failed) {
                    current.ElapsedMs = sw.ElapsedMilliseconds;
                    return current;
                }

                if (mesh == null || mesh.TriangleCount == 0) {
                    current.Status = EvalStatus.Empty;
                    current.Mesh = mesh;
                    current.Message = "evaluation produced empty mesh";
                    current.ElapsedMs = sw.ElapsedMilliseconds;
                    return current;
                }

                current.Status = EvalStatus.Ok;
                current.Mesh = mesh;
                current.Vertices = mesh.VertexCount;
                current.Triangles = mesh.TriangleCount;
                var check = System.Diagnostics.Stopwatch.StartNew();
                string notClean = MeshRobustRepair.NotCleanReason(mesh, true);
                Add("check_clean", check.Elapsed.TotalMilliseconds);
                current.NotCleanReason = notClean == "" ? null : notClean;
                current.Clean = notClean == "";

                AxisAlignedBox3d bounds = MeshRepairMetrics.TriangleBounds(mesh);
                Vector3d center = bounds.Center;
                Vector2d va = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), vid => mesh.GetVertex(vid) - center);
                current.Volume = mesh.IsClosed() ? va.x : double.NaN;
                current.Area = va.y;
            } catch (OperationCanceledException) {
                current.Status = EvalStatus.Cancelled;
                current.Message = "evaluation cancelled";
            } catch (Exception e) {
                current.Status = EvalStatus.Failed;
                current.Message = e.GetType().Name + ": " + e.Message;
            }

            current.ElapsedMs = sw.ElapsedMilliseconds;
            return current;
        }

        static CsgNode FindFirstRoot(IReadOnlyList<CsgNode> nodes)
        {
            foreach (CsgNode n in nodes) {
                if (n.Modifier == CsgModifier.Disable || n.Modifier == CsgModifier.Background)
                    continue;
                if (n.Modifier == CsgModifier.Root)
                    return n;
                CsgNode found = FindFirstRoot(n.Children);
                if (found != null)
                    return found;
            }
            return null;
        }

        void ScanUnsupported(CsgNode node)
        {
            if (node.Modifier == CsgModifier.Disable) {
                current.DisabledCount++;
                return;
            }
            if (node.Modifier == CsgModifier.Background) {
                current.BackgroundCount++;
                return;
            }
            if (node.Modifier == CsgModifier.Debug) {
                current.DebugCount++;
            }

            if (SupportedLeaves.Contains(node.Name) && !node.IsBlock)
                return;

            if (ExtrudeAsLeaf && (node.Name == "linear_extrude" || node.Name == "rotate_extrude"))
                return;

            if (node.Name == "linear_extrude" || node.Name == "rotate_extrude") {
                var eval2d = new Csg2dEvaluator {
                    DefaultFn = DefaultFn,
                    OnUnsupported = AddUnsupported,
                };
                foreach (CsgNode child in node.Children)
                    eval2d.ScanUnsupported(child);
                current.DisabledCount += eval2d.DisabledCount;
                current.BackgroundCount += eval2d.BackgroundCount;
                current.DebugCount += eval2d.DebugCount;
                return;
            }

            if (!SupportedContainers.Contains(node.Name)) {
                AddUnsupported(node.Name);
                // Continue scanning children so nested unsupported nodes are also tallied.
            }

            foreach (CsgNode child in node.Children)
                ScanUnsupported(child);
        }

        void AssignLeafIds(CsgNode node, ref int nextId)
        {
            if (node.Modifier == CsgModifier.Disable || node.Modifier == CsgModifier.Background)
                return;
            if (ExtrudeAsLeaf && (node.Name == "linear_extrude" || node.Name == "rotate_extrude")) {
                leafIds[node] = nextId++;
                return;
            }
            if (node.Name == "linear_extrude" || node.Name == "rotate_extrude")
                return; // 2D subtrees are evaluated directly through Csg2dEvaluator without 3D leaf meshes.
            if (SupportedLeaves.Contains(node.Name) && !node.IsBlock) {
                leafIds[node] = nextId++;
                return;
            }
            foreach (CsgNode child in node.Children)
                AssignLeafIds(child, ref nextId);
        }

        void AddUnsupported(string key)
        {
            current.UnsupportedCounts.TryGetValue(key, out int prev);
            current.UnsupportedCounts[key] = prev + 1;
        }

        DMesh3 EvalNode(CsgNode node, in CsgMatrix4 xform)
        {
            Cancellation.ThrowIfCancellationRequested();
            if (node.Modifier == CsgModifier.Disable || node.Modifier == CsgModifier.Background)
                return null;

            switch (node.Name) {
                case "group":
                case "union":
                    return EvalUnion(node.Children, xform);

                case "difference":
                    return EvalDifference(node.Children, xform);

                case "intersection":
                    return EvalIntersection(node.Children, xform);

                case "hull":
                    return EvalHull(node.Children, xform);

                case "minkowski":
                    return EvalMinkowski(node.Children, xform);

                case "linear_extrude":
                    return ExtrudeAsLeaf ? EvalLeaf(node, xform) : EvalLinearExtrude(node, xform);

                case "rotate_extrude":
                    return ExtrudeAsLeaf ? EvalLeaf(node, xform) : EvalRotateExtrude(node, xform);

                case "multmatrix": {
                    CsgValue mVal = node.GetArg("m", 0);
                    if (!CsgMatrix4.TryFromCsgValue(mVal, out CsgMatrix4 local)) {
                        Fail("invalid or non-finite multmatrix");
                        return null;
                    }
                    double det = local.Determinant3x3;
                    if (!double.IsFinite(det) || det == 0.0) {
                        Fail("singular multmatrix (zero determinant)");
                        return null;
                    }
                    CsgMatrix4 combined = CsgMatrix4.Multiply(xform, local);
                    return EvalUnion(node.Children, combined);
                }

                case "color":
                case "render":
                    return EvalUnion(node.Children, xform);

                case "cube":
                case "cylinder":
                case "sphere":
                case "polyhedron":
                case "import":
                case "mesh":
                    return EvalLeaf(node, xform);

                default:
                    AddUnsupported(node.Name);
                    current.Status = EvalStatus.Unsupported;
                    current.Message = $"unsupported CSG node '{node.Name}'";
                    return null;
            }
        }

        List<DMesh3> EvalChildren(IReadOnlyList<CsgNode> children, in CsgMatrix4 xform)
        {
            var list = new List<DMesh3>(children.Count);
            foreach (CsgNode c in children) {
                DMesh3 m = EvalNode(c, xform);
                if (current.Status == EvalStatus.Unsupported || current.Status == EvalStatus.Failed)
                    return null;
                if (m != null && m.TriangleCount > 0)
                    list.Add(m);
            }
            return list;
        }

        DMesh3 EvalUnion(IReadOnlyList<CsgNode> children, in CsgMatrix4 xform)
        {
            List<DMesh3> meshes = EvalChildren(children, xform);
            if (meshes == null || meshes.Count == 0) return null;
            if (meshes.Count == 1) return meshes[0];
            return RunBoolean(meshes, ExactMeshBoolean.Operations.Union);
        }

        DMesh3 EvalIntersection(IReadOnlyList<CsgNode> children, in CsgMatrix4 xform)
        {
            // If any active child evaluates empty, intersection is empty (wait: skip disabled/background first).
            var list = new List<DMesh3>(children.Count);
            foreach (CsgNode c in children) {
                if (c.Modifier == CsgModifier.Disable || c.Modifier == CsgModifier.Background)
                    continue;
                DMesh3 m = EvalNode(c, xform);
                if (current.Status == EvalStatus.Unsupported || current.Status == EvalStatus.Failed)
                    return null;
                if (m == null || m.TriangleCount == 0)
                    return null;
                list.Add(m);
            }
            if (list.Count == 0) return null;
            if (list.Count == 1) return list[0];
            return RunBoolean(list, ExactMeshBoolean.Operations.Intersection);
        }

        DMesh3 EvalDifference(IReadOnlyList<CsgNode> children, in CsgMatrix4 xform)
        {
            var active = children.Where(c => c.Modifier != CsgModifier.Disable && c.Modifier != CsgModifier.Background).ToList();
            if (active.Count == 0) return null;
            DMesh3 first = EvalNode(active[0], xform);
            if (current.Status == EvalStatus.Unsupported || current.Status == EvalStatus.Failed)
                return null;
            if (first == null || first.TriangleCount == 0) return null;
            if (active.Count == 1) return first;

            DMesh3 tools = EvalUnion(active.Skip(1).ToList(), xform);
            if (current.Status == EvalStatus.Unsupported || current.Status == EvalStatus.Failed)
                return null;
            if (tools == null || tools.TriangleCount == 0) return first;
            return RunBoolean(new[] { first, tools }, ExactMeshBoolean.Operations.Difference);
        }

        // diagnosis only
        public static readonly SortedDictionary<string, double> Profile = new SortedDictionary<string, double>();
        static void Add(string key, double ms)
        {
            Profile.TryGetValue(key, out double v);
            Profile[key] = v + ms;
        }

        DMesh3 RunBoolean(IReadOnlyList<DMesh3> meshes, ExactMeshBoolean.Operations op)
        {
            Cancellation.ThrowIfCancellationRequested();
            current.BooleanOps++;
            var b = new ExactMeshBoolean(meshes, op) {
                SafeRounding = SafeRounding,
                Cancellation = Cancellation,
            };
            var clock = System.Diagnostics.Stopwatch.StartNew();
            bool ok = b.Compute();
            Add("boolean_total", clock.Elapsed.TotalMilliseconds);
            foreach (var kv in b.PhaseMilliseconds)
                Add("phase_" + kv.Key, kv.Value);
            if (Cancellation.IsCancellationRequested || b.Status == ExactMeshBoolean.BooleanStatus.Cancelled)
                throw new OperationCanceledException();
            if (!ok || b.Status != ExactMeshBoolean.BooleanStatus.Success) {
                Fail($"ExactMeshBoolean({op}) failed: status={b.Status}, error={b.Error}");
                return null;
            }
            if (Environment.GetEnvironmentVariable("G3_JUDGE") == "1")
                LineJudge.Check(current.BooleanOps, meshes, op, b.Result);
            if (Environment.GetEnvironmentVariable("G3_SOLIDS") == "1" && b.Result != null) {
                string why = MeshRobustRepair.NotCleanReason(b.Result, true);
                if (why != "")
                    Console.Error.WriteLine($"DIAGCLEAN boolean#{current.BooleanOps} {op} '{why}' contacts={b.Contacts} roundingClean={b.RoundingClean} tris={b.Result.TriangleCount}");
            }
            if (b.Result == null || b.Result.TriangleCount == 0)
                return null;
            return b.Result;
        }

        DMesh3 EvalHull(IReadOnlyList<CsgNode> children, in CsgMatrix4 xform)
        {
            List<DMesh3> meshes = EvalChildren(children, xform);
            if (meshes == null || meshes.Count == 0) return null;
            current.HullOps++;
            var pts = new List<Vector3d>();
            foreach (DMesh3 m in meshes) {
                foreach (int vid in m.VertexIndices()) {
                    if (m.GetVtxEdgeCount(vid) > 0)
                        pts.Add(m.GetVertex(vid));
                }
            }
            if (pts.Count < 4) return null;
            DMesh3 hull = ConvexHull3.Compute(pts);
            if (hull == null || hull.TriangleCount == 0) {
                Fail("ConvexHull3 returned empty mesh");
                return null;
            }
            return hull;
        }

        DMesh3 EvalMinkowski(IReadOnlyList<CsgNode> children, in CsgMatrix4 xform)
        {
            // Evaluate children in local space so translations in xform are applied once, not summed k times.
            List<DMesh3> meshes = EvalChildren(children, CsgMatrix4.Identity);
            if (meshes == null || meshes.Count == 0) return null;
            if (meshes.Count == 1) return ApplyTransform(meshes[0], xform);

            // Verify every operand is closed and convex before computing exact polytope Minkowski sum.
            var convexVerts = new List<List<Vector3d>>(meshes.Count);
            foreach (DMesh3 m in meshes) {
                Cancellation.ThrowIfCancellationRequested();
                if (!ConvexHull3.IsClosedMeshConvex(m, out ConvexHull3 hull, Cancellation)) {
                    AddUnsupported("minkowski_non_convex");
                    current.Status = EvalStatus.Unsupported;
                    current.Message = "minkowski operand is not closed and convex";
                    return null;
                }
                convexVerts.Add(hull.HullVertices.ToList());
            }

            current.MinkowskiOps++;
            List<Vector3d> acc = convexVerts[0];
            DMesh3 accMesh = null;
            for (int i = 1; i < convexVerts.Count; ++i) {
                Cancellation.ThrowIfCancellationRequested();
                List<Vector3d> other = convexVerts[i];
                long product = (long)acc.Count * other.Count;
                if (product > MaxMinkowskiPoints) {
                    AddUnsupported("minkowski_too_large");
                    current.Status = EvalStatus.Unsupported;
                    current.Message = $"minkowski pairwise vertex count {product} exceeds limit {MaxMinkowskiPoints}";
                    return null;
                }
                var sums = new List<Vector3d>((int)product);
                foreach (Vector3d a in acc) {
                    foreach (Vector3d b in other)
                        sums.Add(a + b);
                }
                accMesh = ConvexHull3.Compute(sums);
                if (accMesh == null || accMesh.TriangleCount == 0) {
                    Fail("ConvexHull3 failed inside minkowski");
                    return null;
                }
                acc = accMesh.VertexIndices().Where(v => accMesh.GetVtxEdgeCount(v) > 0).Select(v => accMesh.GetVertex(v)).ToList();
            }
            return ApplyTransform(accMesh, xform);
        }

        List<GeneralPolygon2d> Eval2dSubtree(CsgNode parent)
        {
            var eval2d = new Csg2dEvaluator {
                DefaultFn = DefaultFn,
                OnUnsupported = name => {
                    AddUnsupported(name);
                    current.Status = EvalStatus.Unsupported;
                    current.Message = $"unsupported 2D CSG node '{name}'";
                },
                OnFail = msg => Fail(msg),
            };
            List<GeneralPolygon2d> polys = eval2d.EvalChildren(parent.Children, CsgMatrix4.Identity);
            if (current.Status == EvalStatus.Unsupported || current.Status == EvalStatus.Failed)
                return null;
            return polys;
        }

        DMesh3 EvalLinearExtrude(CsgNode node, in CsgMatrix4 xform)
        {
            double height = node.GetNumber("height", 0, 1.0);
            if (!double.IsFinite(height) || height <= 0.0) {
                Fail($"linear_extrude requires finite positive height, got {height}");
                return null;
            }
            bool center = node.GetBool("center", -1, false);
            double twist = node.GetNumber("twist", -1, 0.0);
            double sx = 1.0, sy = 1.0;
            CsgValue scVal = node.GetArg("scale");
            if (scVal != null && scVal.Kind != CsgValueKind.Undef) {
                if (scVal.Kind == CsgValueKind.Number) {
                    sx = sy = scVal.NumberValue;
                } else if (scVal.Kind == CsgValueKind.Array && scVal.ArrayValue.Count == 2) {
                    if (scVal.ArrayValue[0].Kind != CsgValueKind.Number || scVal.ArrayValue[1].Kind != CsgValueKind.Number) {
                        Fail("linear_extrude scale array elements must be numbers");
                        return null;
                    }
                    sx = scVal.ArrayValue[0].NumberValue;
                    sy = scVal.ArrayValue[1].NumberValue;
                } else {
                    Fail("linear_extrude scale must be a number or 2-element array");
                    return null;
                }
            }
            if (!double.IsFinite(twist) || !double.IsFinite(sx) || !double.IsFinite(sy)) {
                Fail("linear_extrude has non-finite twist or scale");
                return null;
            }
            if (sx <= 0.0 || sy <= 0.0) {
                AddUnsupported("linear_extrude_zero_scale");
                current.Status = EvalStatus.Unsupported;
                current.Message = "linear_extrude with zero/negative scale is not supported by ContourLoftStack";
                return null;
            }

            List<GeneralPolygon2d> polys = Eval2dSubtree(node);
            if (polys == null || polys.Count == 0)
                return null;

            double z0 = center ? -0.5 * height : 0.0;
            double z1 = center ? 0.5 * height : height;
            bool straight = twist == 0.0 && sx == 1.0 && sy == 1.0;
            if (!node.TryGetSegments("$fn", DefaultFn, 3, MaxFn, out int fn, out string fnErr)) {
                Fail("linear_extrude: " + fnErr);
                return null;
            }
            if (!node.TryGetSegments("slices", 0, 1, MaxSlices, out int explicitSlices, out string slErr)) {
                Fail("linear_extrude: " + slErr);
                return null;
            }
            int slices = explicitSlices >= 1
                ? explicitSlices
                : (twist != 0.0 ? Math.Min(MaxSlices, Math.Max(1, (int)Math.Ceiling(Math.Abs(twist) / (360.0 / Math.Max(fn, 12))))) : 1);

            current.ExtrudeOps++;
            var solids = new List<DMesh3>(polys.Count);
            foreach (GeneralPolygon2d gp in polys) {
                Cancellation.ThrowIfCancellationRequested();
                DMesh3 solid = straight
                    ? ExtrudeStraight(gp, z0, z1)
                    : ExtrudeLofted(gp, z0, z1, twist, sx, sy, slices);
                if (current.Status == EvalStatus.Unsupported || current.Status == EvalStatus.Failed)
                    return null;
                if (solid != null && solid.TriangleCount > 0) {
                    EnsurePositiveVolume(solid);
                    solids.Add(solid);
                }
            }
            if (solids.Count == 0) return null;
            DMesh3 combined = solids.Count == 1 ? solids[0] : RunBoolean(solids, ExactMeshBoolean.Operations.Union);
            if (Environment.GetEnvironmentVariable("G3_SOLIDS") == "1") {
                Console.Error.WriteLine($"DIAGCLEAN extrude straight={straight} solids={solids.Count} " +
                    string.Join(" ", solids.Select(s => $"[tris={s.TriangleCount} '{MeshRobustRepair.NotCleanReason(s, true)}']")) +
                    $" union={(combined == null ? "null" : $"tris={combined.TriangleCount} '{MeshRobustRepair.NotCleanReason(combined, true)}'")}");
            }
            if (combined == null) return null;
            return ApplyTransform(combined, xform);
        }

        DMesh3 ExtrudeStraight(GeneralPolygon2d gp, double z0, double z1)
        {
            var gen = new TriangulatedPolygonGenerator { Polygon = gp };
            DMesh3 cap = gen.Generate().MakeDMesh();
            if (cap == null || cap.TriangleCount == 0) {
                Fail("TriangulatedPolygonGenerator produced empty cap for linear_extrude");
                return null;
            }
            foreach (int vid in cap.VertexIndices()) {
                Vector3d p = cap.GetVertex(vid);
                cap.SetVertex(vid, new Vector3d(p.x, p.y, z0));
            }
            var ext = new MeshExtrudeMesh(cap) {
                ExtrudedPositionF = (pos, normal, id) => new Vector3d(pos.x, pos.y, z1),
                IsPositiveOffset = true,
            };
            if (!ext.Extrude()) {
                Fail("MeshExtrudeMesh failed to stitch linear_extrude boundary loops");
                return null;
            }
            return ext.Mesh;
        }

        DMesh3 ExtrudeLofted(GeneralPolygon2d gp, double z0, double z1, double twistDeg, double sx, double sy, int slices)
        {
            IList<IList<IList<Vector3d>>> stackSlices = new List<IList<IList<Vector3d>>>(slices + 1);
            for (int si = 0; si <= slices; ++si) {
                double t = (double)si / slices;
                double z = z0 + (z1 - z0) * t;
                double curSx = 1.0 + (sx - 1.0) * t;
                double curSy = 1.0 + (sy - 1.0) * t;
                // OpenSCAD twists clockwise looking down +Z as height increases.
                double ang = -twistDeg * t * (Math.PI / 180.0);
                double ca = Math.Cos(ang), sa = Math.Sin(ang);

                IList<IList<Vector3d>> slice = new List<IList<Vector3d>>(1 + gp.Holes.Count);
                slice.Add(TransformSliceRing(gp.Outer, curSx, curSy, ca, sa, z));
                foreach (Polygon2d hole in gp.Holes)
                    slice.Add(TransformSliceRing(hole, curSx, curSy, ca, sa, z));
                stackSlices.Add(slice);
            }

            var loft = new ContourLoftStack {
                CapEnds = true,
                CheckSelfIntersections = true,
            };
            ContourLoftStackResult res = loft.Compute(stackSlices, Cancellation);
            if (Cancellation.IsCancellationRequested)
                throw new OperationCanceledException();
            if (res.Status != ContourLoftStackStatus.Success || res.Mesh == null || res.Mesh.TriangleCount == 0) {
                // Solver failure on a supported linear_extrude node must count as Failed (not Unsupported)
                // so it stays in the supported-subset denominator.
                Fail($"ContourLoftStack failed: {res.Status} ({res.Reason})");
                return null;
            }
            return res.Mesh;
        }

        static IList<Vector3d> TransformSliceRing(Polygon2d ring, double sx, double sy, double ca, double sa, double z)
        {
            var pts = new List<Vector3d>(ring.VertexCount);
            for (int i = 0; i < ring.VertexCount; ++i) {
                Vector2d p = ring[i];
                double x = p.x * sx;
                double y = p.y * sy;
                double rx = ca * x - sa * y;
                double ry = sa * x + ca * y;
                pts.Add(new Vector3d(rx, ry, z));
            }
            return pts;
        }

        DMesh3 EvalRotateExtrude(CsgNode node, in CsgMatrix4 xform)
        {
            double angle = node.GetNumber("angle", -1, 360.0);
            if (!double.IsFinite(angle) || angle <= 0.0 || angle > 360.0) {
                Fail($"rotate_extrude requires angle in (0, 360], got {angle}");
                return null;
            }
            if (angle < 360.0) {
                AddUnsupported("rotate_extrude_partial_angle");
                current.Status = EvalStatus.Unsupported;
                current.Message = "rotate_extrude with angle < 360 is not supported by Curve3Axis3RevolveGenerator";
                return null;
            }
            if (!node.TryGetSegments("$fn", DefaultFn, 3, MaxFn, out int fn, out string fnErr)) {
                Fail("rotate_extrude: " + fnErr);
                return null;
            }

            List<GeneralPolygon2d> polys = Eval2dSubtree(node);
            if (polys == null || polys.Count == 0)
                return null;

            foreach (GeneralPolygon2d gp in polys) {
                double tol = ComputeAxisTolerance(gp);
                if (HasNegativeX(gp.Outer, tol) || gp.Holes.Any(h => HasNegativeX(h, tol))) {
                    AddUnsupported("rotate_extrude_negative_x");
                    current.Status = EvalStatus.Unsupported;
                    current.Message = "rotate_extrude cross-section extends into x < 0";
                    return null;
                }
            }

            current.RevolveOps++;
            var solids = new List<DMesh3>(polys.Count);
            foreach (GeneralPolygon2d gp in polys) {
                Cancellation.ThrowIfCancellationRequested();
                double tol = ComputeAxisTolerance(gp);
                DMesh3 outerSolid = RevolveRing(gp.Outer, fn, tol);
                if (outerSolid == null || outerSolid.TriangleCount == 0) continue;
                EnsurePositiveVolume(outerSolid);
                if (gp.Holes.Count > 0) {
                    var holeSolids = new List<DMesh3>(gp.Holes.Count);
                    foreach (Polygon2d hole in gp.Holes) {
                        DMesh3 hm = RevolveRing(hole, fn, tol);
                        if (hm != null && hm.TriangleCount > 0) {
                            EnsurePositiveVolume(hm);
                            holeSolids.Add(hm);
                        }
                    }
                    if (holeSolids.Count > 0) {
                        DMesh3 holesUnion = holeSolids.Count == 1 ? holeSolids[0] : RunBoolean(holeSolids, ExactMeshBoolean.Operations.Union);
                        if (holesUnion == null) return null;
                        outerSolid = RunBoolean(new[] { outerSolid, holesUnion }, ExactMeshBoolean.Operations.Difference);
                        if (outerSolid == null) return null;
                    }
                }
                if (outerSolid != null && outerSolid.TriangleCount > 0)
                    solids.Add(outerSolid);
            }
            if (solids.Count == 0) return null;
            DMesh3 combined = solids.Count == 1 ? solids[0] : RunBoolean(solids, ExactMeshBoolean.Operations.Union);
            if (combined == null) return null;
            return ApplyTransform(combined, xform);
        }

        static double ComputeAxisTolerance(GeneralPolygon2d gp)
        {
            double maxExtent = 0.0;
            for (int i = 0; i < gp.Outer.VertexCount; ++i) {
                Vector2d p = gp.Outer[i];
                maxExtent = Math.Max(maxExtent, Math.Max(Math.Abs(p.x), Math.Abs(p.y)));
            }
            foreach (Polygon2d h in gp.Holes) {
                for (int i = 0; i < h.VertexCount; ++i) {
                    Vector2d p = h[i];
                    maxExtent = Math.Max(maxExtent, Math.Max(Math.Abs(p.x), Math.Abs(p.y)));
                }
            }
            return maxExtent > 0.0 && double.IsFinite(maxExtent) ? 1e-12 * maxExtent : 0.0;
        }

        static bool HasNegativeX(Polygon2d ring, double tol)
        {
            for (int i = 0; i < ring.VertexCount; ++i) {
                if (ring[i].x < -tol)
                    return true;
            }
            return false;
        }

        static DMesh3 RevolveRing(Polygon2d ring, int slices, double tol)
        {
            int n = ring.VertexCount;
            if (n < 3) return null;
            bool touchesAxis = false;
            var profile = new Vector2d[n];
            for (int i = 0; i < n; ++i) {
                double x = ring[i].x;
                if (Math.Abs(x) <= tol) { x = 0.0; touchesAxis = true; }
                profile[i] = new Vector2d(x, ring[i].y);
            }

            if (!touchesAxis) {
                // Off-axis closed loop: use Curve3Axis3RevolveGenerator directly around Z axis.
                var curve = new Vector3d[n + 1];
                for (int i = 0; i < n; ++i)
                    curve[i] = new Vector3d(profile[i].x, 0.0, profile[i].y);
                curve[n] = curve[0];
                var gen = new Curve3Axis3RevolveGenerator {
                    Curve = curve,
                    Axis = new Frame3f(Vector3f.Zero, Vector3f.AxisX, Vector3f.AxisZ, -Vector3f.AxisY),
                    Capped = false,
                    NoSharedVertices = false,
                    Slices = slices,
                };
                DMesh3 revolved = gen.Generate().MakeDMesh();
                // Weld duplicate start/end ring vertices (curve[0] == curve[n]) into a single closed manifold.
                var merge = new MergeCoincidentEdges(revolved) { OnlyUniquePairs = false };
                merge.Apply();
                return revolved;
            }

            // Axis-touching loop: weld x == 0 vertices into single Z-axis poles to avoid zero-area seam triangles.
            var mesh = new DMesh3();
            int[][] ringVids = new int[n][];
            for (int i = 0; i < n; ++i) {
                double r = profile[i].x;
                double z = profile[i].y;
                if (r == 0.0) {
                    int pole = mesh.AppendVertex(new Vector3d(0, 0, z));
                    ringVids[i] = new[] { pole };
                } else {
                    var row = new int[slices];
                    for (int s = 0; s < slices; ++s) {
                        double ang = 2.0 * Math.PI * s / slices;
                        row[s] = mesh.AppendVertex(new Vector3d(r * Math.Cos(ang), r * Math.Sin(ang), z));
                    }
                    ringVids[i] = row;
                }
            }
            for (int i = 0; i < n; ++i) {
                int[] r0 = ringVids[i];
                int[] r1 = ringVids[(i + 1) % n];
                if (r0.Length == 1 && r1.Length == 1)
                    continue; // segment along the axis itself
                for (int s = 0; s < slices; ++s) {
                    int sn = (s + 1) % slices;
                    int a = r0.Length == 1 ? r0[0] : r0[s];
                    int b = r0.Length == 1 ? r0[0] : r0[sn];
                    int c = r1.Length == 1 ? r1[0] : r1[sn];
                    int d = r1.Length == 1 ? r1[0] : r1[s];
                    if (a != b && b != c && c != a) mesh.AppendTriangle(a, b, c);
                    if (a != c && c != d && d != a) mesh.AppendTriangle(a, c, d);
                }
            }
            return mesh;
        }

        static void EnsurePositiveVolume(DMesh3 mesh)
        {
            if (mesh == null || mesh.TriangleCount == 0 || !mesh.IsClosed())
                return;
            Vector3d center = MeshRepairMetrics.TriangleBounds(mesh).Center;
            double vol = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), vid => mesh.GetVertex(vid) - center).x;
            if (vol < 0.0)
                mesh.ReverseOrientation();
        }

        DMesh3 ApplyTransform(DMesh3 mesh, in CsgMatrix4 xform)
        {
            if (mesh == null || xform.IsIdentity)
                return mesh;
            double det = xform.Determinant3x3;
            if (!double.IsFinite(det) || det == 0.0) {
                Fail("singular transform matrix applied to evaluated mesh");
                return null;
            }
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d tp = xform.TransformPoint(mesh.GetVertex(vid));
                if (!double.IsFinite(tp.x) || !double.IsFinite(tp.y) || !double.IsFinite(tp.z)) {
                    Fail("transformed vertex is non-finite");
                    return null;
                }
                mesh.SetVertex(vid, tp);
            }
            if (det < 0.0)
                mesh.ReverseOrientation();
            return mesh;
        }

        DMesh3 EvalLeaf(CsgNode node, in CsgMatrix4 xform)
        {
            if (!leafIds.TryGetValue(node, out int leafId)) {
                Fail($"internal error: leaf '{node.Name}' was not assigned a deterministic leaf ID");
                return null;
            }
            current.LeafCount++;

            DMesh3 mesh = null;
            if (!string.IsNullOrEmpty(LeafDirectory)) {
                var read = System.Diagnostics.Stopwatch.StartNew();
                mesh = TryLoadLeafByIndex(LeafDirectory, leafId);
                Add("read_leaves", read.Elapsed.TotalMilliseconds);
                if (mesh == null) {
                    current.MissingLeaves++;
                    Fail($"leaf_{leafId} missing in leaf directory for '{node.Name}'");
                    return null;
                }
            }

            if (mesh == null) {
                mesh = BuildProceduralLeaf(node);
                if (mesh == null)
                    return null;
            }

            if (!xform.IsIdentity) {
                double det = xform.Determinant3x3;
                if (!double.IsFinite(det) || det == 0.0) {
                    Fail("singular transform matrix applied to leaf");
                    return null;
                }
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d tp = xform.TransformPoint(mesh.GetVertex(vid));
                    if (!double.IsFinite(tp.x) || !double.IsFinite(tp.y) || !double.IsFinite(tp.z)) {
                        Fail("transformed leaf vertex is non-finite");
                        return null;
                    }
                    mesh.SetVertex(vid, tp);
                }
                if (det < 0.0)
                    mesh.ReverseOrientation();
            }
            if (int.TryParse(Environment.GetEnvironmentVariable("G3_SNAP"), out int snap)) {
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d p = mesh.GetVertex(vid);
                    mesh.SetVertex(vid, new Vector3d(Math.Round(p.x, snap), Math.Round(p.y, snap), Math.Round(p.z, snap)));
                }
            }
            return mesh;
        }

        static DMesh3 TryLoadLeafByIndex(string dir, int leafId)
        {
            foreach (string ext in new[] { "g3mesh", "off", "stl", "ply", "obj" }) {
                string p = Path.Combine(dir, $"leaf_{leafId}.{ext}");
                if (File.Exists(p))
                    return ReadMeshFile(p);
            }
            return null;
        }

        DMesh3 BuildProceduralLeaf(CsgNode node)
        {
            switch (node.Name) {
                case "cube": return BuildCube(node);
                case "cylinder": return BuildCylinder(node);
                case "sphere": return BuildSphere(node);
                case "polyhedron": return BuildPolyhedron(node);
                case "import":
                case "mesh": return LoadImportLeaf(node);
                default:
                    AddUnsupported(node.Name);
                    current.Status = EvalStatus.Unsupported;
                    current.Message = $"unsupported leaf '{node.Name}'";
                    return null;
            }
        }

        DMesh3 LoadImportLeaf(CsgNode node)
        {
            string file = node.GetString("file", 0);
            if (string.IsNullOrEmpty(file)) {
                Fail("import/mesh missing 'file' argument");
                return null;
            }
            if (Path.IsPathRooted(file)) {
                Fail($"import path must be relative: '{file}'");
                return null;
            }
            string rootDir = !string.IsNullOrEmpty(BaseDirectory) ? BaseDirectory : LeafDirectory;
            if (string.IsNullOrEmpty(rootDir)) {
                Fail($"import '{file}' requires base or leaf directory");
                return null;
            }
            string fullRoot = Path.GetFullPath(rootDir);
            string fullPath = Path.GetFullPath(Path.Combine(fullRoot, file));
            if (!fullPath.StartsWith(fullRoot.TrimEnd(Path.DirectorySeparatorChar) + Path.DirectorySeparatorChar, StringComparison.Ordinal)) {
                Fail($"import path escapes base directory: '{file}'");
                return null;
            }
            if (!File.Exists(fullPath)) {
                Fail($"import file not found: '{file}'");
                return null;
            }
            return ReadMeshFile(fullPath);
        }

        static DMesh3 ReadMeshFile(string path)
        {
            var builder = new DMesh3Builder();
            var reader = new StandardMeshReader { MeshBuilder = builder };
            IOReadResult res = reader.Read(path, ReadOptions.Defaults);
            if (res.code != IOCode.Ok || builder.Meshes.Count == 0)
                throw new InvalidDataException($"failed to read mesh '{Path.GetFileName(path)}': {res.code} {res.message}");
            if (builder.Meshes.Count == 1)
                return builder.Meshes[0];
            var combined = new DMesh3();
            var ed = new MeshEditor(combined);
            foreach (DMesh3 m in builder.Meshes)
                ed.AppendMesh(m);
            return combined;
        }

        DMesh3 BuildCube(CsgNode node)
        {
            Vector3d size = new Vector3d(1, 1, 1);
            CsgValue sv = node.GetArg("size", 0);
            if (sv != null && sv.Kind != CsgValueKind.Undef) {
                if (sv.Kind == CsgValueKind.Number) {
                    size = new Vector3d(sv.NumberValue, sv.NumberValue, sv.NumberValue);
                } else if (sv.Kind == CsgValueKind.Array && sv.ArrayValue.Count == 3) {
                    if (sv.ArrayValue[0].Kind != CsgValueKind.Number
                        || sv.ArrayValue[1].Kind != CsgValueKind.Number
                        || sv.ArrayValue[2].Kind != CsgValueKind.Number) {
                        Fail("cube size elements must be numbers");
                        return null;
                    }
                    size = new Vector3d(sv.ArrayValue[0].NumberValue, sv.ArrayValue[1].NumberValue, sv.ArrayValue[2].NumberValue);
                } else {
                    Fail("cube size must be a number or 3-element array");
                    return null;
                }
            }
            if (!double.IsFinite(size.x) || !double.IsFinite(size.y) || !double.IsFinite(size.z)) {
                Fail("cube has non-finite size");
                return null;
            }
            if (size.x <= 0 || size.y <= 0 || size.z <= 0)
                return null;
            bool center = node.GetBool("center", 1, false);
            Vector3d min = center ? -0.5 * size : Vector3d.Zero;
            Vector3d max = center ? 0.5 * size : size;
            return MakeBox(min, max);
        }

        public static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            var m = new DMesh3();
            int v000 = m.AppendVertex(new Vector3d(min.x, min.y, min.z));
            int v100 = m.AppendVertex(new Vector3d(max.x, min.y, min.z));
            int v110 = m.AppendVertex(new Vector3d(max.x, max.y, min.z));
            int v010 = m.AppendVertex(new Vector3d(min.x, max.y, min.z));
            int v001 = m.AppendVertex(new Vector3d(min.x, min.y, max.z));
            int v101 = m.AppendVertex(new Vector3d(max.x, min.y, max.z));
            int v111 = m.AppendVertex(new Vector3d(max.x, max.y, max.z));
            int v011 = m.AppendVertex(new Vector3d(min.x, max.y, max.z));
            // Outward CCW winding
            m.AppendTriangle(v000, v010, v110); m.AppendTriangle(v000, v110, v100); // -Z
            m.AppendTriangle(v001, v101, v111); m.AppendTriangle(v001, v111, v011); // +Z
            m.AppendTriangle(v000, v100, v101); m.AppendTriangle(v000, v101, v001); // -Y
            m.AppendTriangle(v010, v011, v111); m.AppendTriangle(v010, v111, v110); // +Y
            m.AppendTriangle(v000, v001, v011); m.AppendTriangle(v000, v011, v010); // -X
            m.AppendTriangle(v100, v110, v111); m.AppendTriangle(v100, v111, v101); // +X
            return m;
        }

        static bool HasNonFiniteNumberArg(CsgNode node, string name, int pos = -1)
        {
            CsgValue v = node.GetArg(name, pos);
            return v != null && v.Kind == CsgValueKind.Number && !double.IsFinite(v.NumberValue);
        }

        DMesh3 BuildCylinder(CsgNode node)
        {
            if (HasNonFiniteNumberArg(node, "h", 0)
                || HasNonFiniteNumberArg(node, "d1") || HasNonFiniteNumberArg(node, "r1")
                || HasNonFiniteNumberArg(node, "d2") || HasNonFiniteNumberArg(node, "r2")
                || HasNonFiniteNumberArg(node, "d") || HasNonFiniteNumberArg(node, "r", 1)) {
                Fail("cylinder has non-finite dimension argument");
                return null;
            }
            double h = node.TryGetNumber("h", 0, out double hVal) ? hVal : 1.0;
            double r1 = node.TryGetNumber("d1", -1, out double d1) ? 0.5 * d1
                : node.TryGetNumber("r1", -1, out double rv1) ? rv1
                : node.TryGetNumber("d", -1, out double d) ? 0.5 * d
                : node.TryGetNumber("r", 1, out double rv) ? rv : 1.0;
            double r2 = node.TryGetNumber("d2", -1, out double d2) ? 0.5 * d2
                : node.TryGetNumber("r2", -1, out double rv2) ? rv2
                : node.TryGetNumber("d", -1, out double dAlt) ? 0.5 * dAlt
                : node.TryGetNumber("r", 1, out double rvAlt) ? rvAlt : 1.0;
            bool center = node.GetBool("center", -1, false);
            if (!node.TryGetSegments("$fn", DefaultFn, 3, MaxFn, out int fn, out string fnErr)) {
                Fail("cylinder: " + fnErr);
                return null;
            }
            return MakeCylinderZ(h, r1, r2, fn, center);
        }

        public static DMesh3 MakeCylinderZ(double h, double r1, double r2, int slices, bool center)
        {
            if (!double.IsFinite(h) || !double.IsFinite(r1) || !double.IsFinite(r2)
                || h <= 0 || r1 < 0 || r2 < 0 || (r1 == 0 && r2 == 0) || slices < 3 || slices > MaxFn)
                return null;
            double z0 = center ? -0.5 * h : 0.0;
            double z1 = center ? 0.5 * h : h;
            var m = new DMesh3();
            int cBot = m.AppendVertex(new Vector3d(0, 0, z0));
            int cTop = m.AppendVertex(new Vector3d(0, 0, z1));
            int[] bot = r1 > 0 ? new int[slices] : null;
            int[] top = r2 > 0 ? new int[slices] : null;
            for (int i = 0; i < slices; ++i) {
                double ang = 2.0 * Math.PI * i / slices;
                double cx = Math.Cos(ang), sy = Math.Sin(ang);
                if (bot != null) bot[i] = m.AppendVertex(new Vector3d(r1 * cx, r1 * sy, z0));
                if (top != null) top[i] = m.AppendVertex(new Vector3d(r2 * cx, r2 * sy, z1));
            }
            for (int i = 0; i < slices; ++i) {
                int j = (i + 1) % slices;
                if (bot != null && top != null) {
                    m.AppendTriangle(bot[i], bot[j], top[j]);
                    m.AppendTriangle(bot[i], top[j], top[i]);
                    m.AppendTriangle(cBot, bot[j], bot[i]);
                    m.AppendTriangle(cTop, top[i], top[j]);
                } else if (bot != null) {
                    m.AppendTriangle(bot[i], bot[j], cTop);
                    m.AppendTriangle(cBot, bot[j], bot[i]);
                } else {
                    m.AppendTriangle(cBot, top[j], top[i]);
                    m.AppendTriangle(cTop, top[i], top[j]);
                }
            }
            return m;
        }

        DMesh3 BuildSphere(CsgNode node)
        {
            if (HasNonFiniteNumberArg(node, "d") || HasNonFiniteNumberArg(node, "r", 0)) {
                Fail("sphere has non-finite radius or diameter");
                return null;
            }
            double r = node.TryGetNumber("d", -1, out double dVal) ? 0.5 * dVal
                : node.TryGetNumber("r", 0, out double rVal) ? rVal : 1.0;
            if (!node.TryGetSegments("$fn", DefaultFn, 4, MaxFn, out int fn, out string fnErr)) {
                Fail("sphere: " + fnErr);
                return null;
            }
            int rings = Math.Max(2, (fn + 1) / 2);
            if (!double.IsFinite(r) || r <= 0) return null;
            var m = new DMesh3();
            int south = m.AppendVertex(new Vector3d(0, 0, -r));
            int north = m.AppendVertex(new Vector3d(0, 0, r));
            int[][] grid = new int[rings - 1][];
            for (int ri = 1; ri < rings; ++ri) {
                double phi = -0.5 * Math.PI + Math.PI * ri / rings;
                double cp = Math.Cos(phi), sp = Math.Sin(phi);
                grid[ri - 1] = new int[fn];
                for (int si = 0; si < fn; ++si) {
                    double theta = 2.0 * Math.PI * si / fn;
                    grid[ri - 1][si] = m.AppendVertex(new Vector3d(r * cp * Math.Cos(theta), r * cp * Math.Sin(theta), r * sp));
                }
            }
            for (int si = 0; si < fn; ++si) {
                int sj = (si + 1) % fn;
                m.AppendTriangle(south, grid[0][sj], grid[0][si]);
                m.AppendTriangle(north, grid[rings - 2][si], grid[rings - 2][sj]);
            }
            for (int ri = 0; ri < rings - 2; ++ri) {
                for (int si = 0; si < fn; ++si) {
                    int sj = (si + 1) % fn;
                    int a = grid[ri][si], b = grid[ri][sj], c = grid[ri + 1][sj], d = grid[ri + 1][si];
                    // Default diagonal (a, c) forms (a, b, c) and (a, c, d). Flip to (b, d) when (a, c) is strictly
                    // reflex under ExactPredicates.Orient3d so ~1 ULP quad non-planarity stays convex (#3155).
                    if (ExactPredicates.Orient3d(m.GetVertex(a), m.GetVertex(c), m.GetVertex(d), m.GetVertex(b)) > 0) {
                        m.AppendTriangle(a, b, d);
                        m.AppendTriangle(b, c, d);
                    } else {
                        m.AppendTriangle(a, b, c);
                        m.AppendTriangle(a, c, d);
                    }
                }
            }
            return m;
        }

        DMesh3 BuildPolyhedron(CsgNode node)
        {
            if (!node.TryGetArray("points", 0, out List<CsgValue> ptsArr)) {
                Fail("polyhedron missing points");
                return null;
            }
            List<CsgValue> facesArr = null;
            if (!node.TryGetArray("faces", -1, out facesArr) && !node.TryGetArray("triangles", 1, out facesArr)) {
                Fail("polyhedron missing faces");
                return null;
            }
            var m = new DMesh3();
            var pts3 = new List<Vector3d>(ptsArr.Count);
            var vids = new List<int>(ptsArr.Count);
            foreach (CsgValue pv in ptsArr) {
                if (pv.Kind != CsgValueKind.Array || pv.ArrayValue.Count != 3) {
                    Fail("polyhedron point must have 3 coordinates");
                    return null;
                }
                if (pv.ArrayValue[0].Kind != CsgValueKind.Number
                    || pv.ArrayValue[1].Kind != CsgValueKind.Number
                    || pv.ArrayValue[2].Kind != CsgValueKind.Number) {
                    Fail("polyhedron point coordinates must be numbers");
                    return null;
                }
                double x = pv.ArrayValue[0].NumberValue;
                double y = pv.ArrayValue[1].NumberValue;
                double z = pv.ArrayValue[2].NumberValue;
                if (!double.IsFinite(x) || !double.IsFinite(y) || !double.IsFinite(z)) {
                    Fail("polyhedron point coordinate is non-finite");
                    return null;
                }
                var p = new Vector3d(x, y, z);
                pts3.Add(p);
                vids.Add(m.AppendVertex(p));
            }
            foreach (CsgValue fv in facesArr) {
                if (fv.Kind != CsgValueKind.Array || fv.ArrayValue.Count < 3)
                    continue;
                int count = fv.ArrayValue.Count;
                int[] faceIdx = new int[count];
                for (int i = 0; i < count; ++i) {
                    CsgValue idxVal = fv.ArrayValue[i];
                    if (idxVal.Kind != CsgValueKind.Number || !double.IsFinite(idxVal.NumberValue)) {
                        Fail("polyhedron face index must be a finite number");
                        return null;
                    }
                    double rounded = Math.Round(idxVal.NumberValue);
                    if (rounded < 0 || rounded >= vids.Count) {
                        Fail("polyhedron face index out of range");
                        return null;
                    }
                    faceIdx[i] = (int)rounded;
                }

                // OpenSCAD polyhedron faces are clockwise when viewed from outside; reverse to outward CCW.
                if (count == 3) {
                    if (m.AppendTriangle(vids[faceIdx[0]], vids[faceIdx[2]], vids[faceIdx[1]]) < 0) {
                        Fail("polyhedron AppendTriangle failed (non-manifold or duplicate triangle)");
                        return null;
                    }
                } else {
                    if (!TriangulatePolyhedronFace(m, pts3, vids, faceIdx))
                        return null;
                }
            }
            return m;
        }

        bool TriangulatePolyhedronFace(DMesh3 m, List<Vector3d> pts3, List<int> vids, int[] faceIdx)
        {
            // Reverse to outward CCW before Newell normal calculation and ear clipping.
            int n = faceIdx.Length;
            var ccw = new List<int>(n);
            for (int i = n - 1; i >= 0; --i)
                ccw.Add(faceIdx[i]);

            Vector3d normal = Vector3d.Zero;
            for (int i = 0; i < n; ++i) {
                Vector3d a = pts3[ccw[i]];
                Vector3d b = pts3[ccw[(i + 1) % n]];
                normal.x += (a.y - b.y) * (a.z + b.z);
                normal.y += (a.z - b.z) * (a.x + b.x);
                normal.z += (a.x - b.x) * (a.y + b.y);
            }
            double nLen = normal.Length;
            if (!double.IsFinite(nLen) || nLen == 0.0) {
                Fail("polyhedron face has zero-area or non-finite normal");
                return false;
            }
            normal /= nLen;

            Vector3d refAxis = Math.Abs(normal.x) < 0.9 ? Vector3d.AxisX : Vector3d.AxisY;
            Vector3d u = normal.Cross(refAxis).Normalized;
            Vector3d v = normal.Cross(u);
            Vector3d origin = pts3[ccw[0]];

            var proj = new List<Vector2d>(n);
            for (int i = 0; i < n; ++i) {
                Vector3d d = pts3[ccw[i]] - origin;
                proj.Add(new Vector2d(d.Dot(u), d.Dot(v)));
            }

            // Simple ear clipping handles convex and concave planar faces without vertex-0 fan inversions.
            var remaining = new List<int>(n);
            for (int i = 0; i < n; ++i) remaining.Add(i);

            int guard = n * n;
            while (remaining.Count > 3 && guard-- > 0) {
                bool clipped = false;
                int mCount = remaining.Count;
                for (int i = 0; i < mCount; ++i) {
                    int iPrev = remaining[(i - 1 + mCount) % mCount];
                    int iCurr = remaining[i];
                    int iNext = remaining[(i + 1) % mCount];
                    Vector2d a = proj[iPrev], b = proj[iCurr], c = proj[iNext];
                    double cross = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
                    if (cross <= 0.0)
                        continue;

                    bool hasInside = false;
                    for (int k = 0; k < mCount; ++k) {
                        int ik = remaining[k];
                        if (ik == iPrev || ik == iCurr || ik == iNext) continue;
                        if (PointInOrOnTriangle2d(proj[ik], a, b, c)) {
                            hasInside = true;
                            break;
                        }
                    }
                    if (hasInside) continue;

                    if (m.AppendTriangle(vids[ccw[iPrev]], vids[ccw[iCurr]], vids[ccw[iNext]]) < 0) {
                        Fail("polyhedron AppendTriangle failed (non-manifold or duplicate triangle)");
                        return false;
                    }
                    remaining.RemoveAt(i);
                    clipped = true;
                    break;
                }
                if (!clipped) {
                    Fail("polyhedron face triangulation failed (non-simple or self-intersecting face)");
                    return false;
                }
            }
            if (remaining.Count == 3) {
                if (m.AppendTriangle(vids[ccw[remaining[0]]], vids[ccw[remaining[1]]], vids[ccw[remaining[2]]]) < 0) {
                    Fail("polyhedron AppendTriangle failed (non-manifold or duplicate triangle)");
                    return false;
                }
            }
            return true;
        }

        static bool PointInOrOnTriangle2d(Vector2d p, Vector2d a, Vector2d b, Vector2d c)
        {
            double c1 = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
            double c2 = (c.x - b.x) * (p.y - b.y) - (c.y - b.y) * (p.x - b.x);
            double c3 = (a.x - c.x) * (p.y - c.y) - (a.y - c.y) * (p.x - c.x);
            return c1 >= 0.0 && c2 >= 0.0 && c3 >= 0.0;
        }

        void Fail(string msg)
        {
            current.Status = EvalStatus.Failed;
            current.Message = msg;
        }
    }
}
