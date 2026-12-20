// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Text.Json;
using System.Text.Json.Nodes;
using g3;
using gs;

namespace g3cli.Sculptor
{
    /// <summary>
    /// Procedural closed, manifold, outward-oriented primitives for the sculptor session model.
    /// All primitives are constructed in double precision in a Z-up coordinate frame and
    /// validated before being handed to exact booleans. Spheres use
    /// <see cref="Sphere3Generator_NormalizedCube"/> to avoid UV-sphere latitude-quad non-planarity.
    /// </summary>
    public sealed class SculptPrimitiveSpec
    {
        public string Primitive;
        public JsonObject Params;
        public JsonObject Transform;

        public static readonly string[] SupportedPrimitives = {
            "box", "cylinder", "cone", "sphere", "torus", "extrude_polygon"
        };

        static readonly string[] TopKeys = { "primitive", "params", "transform" };
        static readonly string[] TransformKeys = { "translate", "rotate_euler_deg", "rotate_axis_angle_deg", "scale" };
        static readonly string[] AxisAngleKeys = { "axis", "angle_deg" };
        static readonly string[] BoxKeys = { "size", "center" };
        static readonly string[] CylinderKeys = { "radius", "bottom_radius", "top_radius", "height", "segments", "centered" };
        static readonly string[] ConeKeys = { "radius", "height", "segments", "centered" };
        static readonly string[] SphereKeys = { "radius", "segments", "center" };
        static readonly string[] TorusKeys = { "major_radius", "minor_radius", "major_segments", "minor_segments" };
        static readonly string[] ExtrudeKeys = { "points", "height", "centered" };

        public static SculptPrimitiveSpec Parse(JsonElement el, string path, int maxTriangles)
        {
            SculptValidation.RequireObject(el, path);
            SculptValidation.RejectUnknownKeys(el, path, TopKeys);

            string prim = SculptValidation.RequireEnum(el, "primitive", path, SupportedPrimitives);

            if (!el.TryGetProperty("params", out JsonElement paramsEl))
                throw SculptValidation.Invalid($"missing required object '{path}.params'");
            SculptValidation.RequireObject(paramsEl, $"{path}.params");
            JsonObject canonParams = ValidateAndCanonicalizeParams(prim, paramsEl, $"{path}.params");

            JsonObject canonTransform = new JsonObject();
            if (el.TryGetProperty("transform", out JsonElement txEl) && txEl.ValueKind != JsonValueKind.Null) {
                SculptValidation.RequireObject(txEl, $"{path}.transform");
                canonTransform = ValidateAndCanonicalizeTransform(txEl, $"{path}.transform");
            }

            var spec = new SculptPrimitiveSpec {
                Primitive = prim,
                Params = canonParams,
                Transform = canonTransform
            };

            long est = spec.EstimateTriangles();
            if (est > maxTriangles)
                throw new CommandException(ResultCodes.PolicyRefused,
                    $"primitive '{prim}' estimates {est} triangles, exceeding max_triangles ({maxTriangles})");

            return spec;
        }

        public JsonObject ToJson()
        {
            var o = new JsonObject {
                ["primitive"] = Primitive,
                ["params"] = Params.DeepClone(),
            };
            if (Transform != null && Transform.Count > 0)
                o["transform"] = Transform.DeepClone();
            return o;
        }

        public long EstimateTriangles()
        {
            switch (Primitive) {
                case "box":
                    return 12;
                case "cylinder": {
                    int segs = Params["segments"].GetValue<int>();
                    double r0 = Params["bottom_radius"].GetValue<double>();
                    double r1 = Params["top_radius"].GetValue<double>();
                    return (r0 == 0 || r1 == 0) ? 2L * segs : 4L * segs;
                }
                case "cone": {
                    int segs = Params["segments"].GetValue<int>();
                    return 2L * segs;
                }
                case "sphere": {
                    int ev = SphereEdgeVertices(Params["segments"].GetValue<int>());
                    return 12L * (ev - 1) * (ev - 1);
                }
                case "torus": {
                    int maj = Params["major_segments"].GetValue<int>();
                    int min = Params["minor_segments"].GetValue<int>();
                    return 2L * maj * min;
                }
                case "extrude_polygon": {
                    int n = Params["points"].AsArray().Count;
                    return 4L * n - 4L;
                }
                default:
                    throw SculptValidation.Invalid($"unsupported primitive '{Primitive}'");
            }
        }

        public DMesh3 Build(int maxTriangles)
        {
            long est = EstimateTriangles();
            if (est > maxTriangles)
                throw new CommandException(ResultCodes.PolicyRefused,
                    $"primitive '{Primitive}' estimates {est} triangles, exceeding max_triangles ({maxTriangles})");

            DMesh3 mesh;
            switch (Primitive) {
                case "box":
                    mesh = BuildBox(Params);
                    break;
                case "cylinder":
                    mesh = BuildCylinderOrFrustum(Params);
                    break;
                case "cone":
                    mesh = BuildCone(Params);
                    break;
                case "sphere":
                    mesh = BuildSphere(Params);
                    break;
                case "torus":
                    mesh = BuildTorus(Params);
                    break;
                case "extrude_polygon":
                    mesh = BuildExtrudePolygon(Params);
                    break;
                default:
                    throw SculptValidation.Invalid($"unsupported primitive '{Primitive}'");
            }

            if (Transform != null && Transform.Count > 0)
                ApplyTransform(mesh, Transform);

            VerifyPrimitiveClean(mesh, Primitive);
            return mesh;
        }

        static JsonObject ValidateAndCanonicalizeParams(string prim, JsonElement el, string path)
        {
            var o = new JsonObject();
            switch (prim) {
                case "box": {
                    SculptValidation.RejectUnknownKeys(el, path, BoxKeys);
                    Vector3d size = SculptValidation.RequireVec3(el, "size", path);
                    if (!(size.x > 0 && size.y > 0 && size.z > 0))
                        throw SculptValidation.Invalid($"'{path}.size' components must all be > 0");
                    Vector3d center = SculptValidation.GetVec3OrDefault(el, "center", path, Vector3d.Zero);
                    o["size"] = VecArray(size);
                    o["center"] = VecArray(center);
                    return o;
                }
                case "cylinder": {
                    SculptValidation.RejectUnknownKeys(el, path, CylinderKeys);
                    double height = SculptValidation.RequirePositiveDouble(el, "height", path);
                    bool hasR = SculptValidation.TryGetFiniteDouble(el, "radius", path, out double r);
                    bool hasR0 = SculptValidation.TryGetFiniteDouble(el, "bottom_radius", path, out double r0);
                    bool hasR1 = SculptValidation.TryGetFiniteDouble(el, "top_radius", path, out double r1);
                    if (hasR && (hasR0 || hasR1))
                        throw SculptValidation.Invalid($"'{path}': specify 'radius' or 'bottom_radius'/'top_radius', not both");
                    if (hasR) {
                        if (!(r > 0))
                            throw SculptValidation.Invalid($"'{path}.radius' must be > 0");
                        r0 = r;
                        r1 = r;
                    } else if (hasR0 || hasR1) {
                        if (!hasR0 || !hasR1)
                            throw SculptValidation.Invalid($"'{path}': both 'bottom_radius' and 'top_radius' are required when either is set");
                        if (!(r0 >= 0 && r1 >= 0 && (r0 > 0 || r1 > 0)))
                            throw SculptValidation.Invalid($"'{path}': 'bottom_radius' and 'top_radius' must be >= 0 and not both 0");
                    } else {
                        throw SculptValidation.Invalid($"'{path}': missing required 'radius' (or 'bottom_radius' and 'top_radius')");
                    }
                    int segments = SculptValidation.GetIntInRangeOrDefault(el, "segments", path, 32, 3, SculptLimits.MaxPrimitiveSegments);
                    bool centered = SculptValidation.GetBoolOrDefault(el, "centered", path, false);
                    o["bottom_radius"] = r0;
                    o["top_radius"] = r1;
                    o["height"] = height;
                    o["segments"] = segments;
                    o["centered"] = centered;
                    return o;
                }
                case "cone": {
                    SculptValidation.RejectUnknownKeys(el, path, ConeKeys);
                    double radius = SculptValidation.RequirePositiveDouble(el, "radius", path);
                    double height = SculptValidation.RequirePositiveDouble(el, "height", path);
                    int segments = SculptValidation.GetIntInRangeOrDefault(el, "segments", path, 32, 3, SculptLimits.MaxPrimitiveSegments);
                    bool centered = SculptValidation.GetBoolOrDefault(el, "centered", path, false);
                    o["radius"] = radius;
                    o["height"] = height;
                    o["segments"] = segments;
                    o["centered"] = centered;
                    return o;
                }
                case "sphere": {
                    SculptValidation.RejectUnknownKeys(el, path, SphereKeys);
                    double radius = SculptValidation.RequirePositiveDouble(el, "radius", path);
                    int segments = SculptValidation.GetIntInRangeOrDefault(el, "segments", path, 24, 4, SculptLimits.MaxSphereSegments);
                    Vector3d center = SculptValidation.GetVec3OrDefault(el, "center", path, Vector3d.Zero);
                    o["radius"] = radius;
                    o["segments"] = segments;
                    o["center"] = VecArray(center);
                    return o;
                }
                case "torus": {
                    SculptValidation.RejectUnknownKeys(el, path, TorusKeys);
                    double majorR = SculptValidation.RequirePositiveDouble(el, "major_radius", path);
                    double minorR = SculptValidation.RequirePositiveDouble(el, "minor_radius", path);
                    if (!(minorR < majorR))
                        throw SculptValidation.Invalid($"'{path}.minor_radius' must be strictly less than 'major_radius'");
                    int majorSegs = SculptValidation.GetIntInRangeOrDefault(el, "major_segments", path, 32, 6, SculptLimits.MaxPrimitiveSegments);
                    int minorSegs = SculptValidation.GetIntInRangeOrDefault(el, "minor_segments", path, 16, 6, 64);
                    o["major_radius"] = majorR;
                    o["minor_radius"] = minorR;
                    o["major_segments"] = majorSegs;
                    o["minor_segments"] = minorSegs;
                    return o;
                }
                case "extrude_polygon": {
                    SculptValidation.RejectUnknownKeys(el, path, ExtrudeKeys);
                    List<Vector2d> pts = SculptValidation.RequireVec2List(el, "points", path, 3, SculptLimits.MaxPolygonVertices);
                    double height = SculptValidation.RequirePositiveDouble(el, "height", path);
                    bool centered = SculptValidation.GetBoolOrDefault(el, "centered", path, false);
                    List<Vector2d> cleanPts = NormalizeAndValidateSimplePolygon(pts, $"{path}.points");
                    var arr = new JsonArray();
                    foreach (Vector2d p in cleanPts)
                        arr.Add(new JsonArray(p.x, p.y));
                    o["points"] = arr;
                    o["height"] = height;
                    o["centered"] = centered;
                    return o;
                }
                default:
                    throw SculptValidation.Invalid($"unsupported primitive '{prim}'");
            }
        }

        static JsonObject ValidateAndCanonicalizeTransform(JsonElement el, string path)
        {
            SculptValidation.RejectUnknownKeys(el, path, TransformKeys);
            var o = new JsonObject();
            bool hasEuler = el.TryGetProperty("rotate_euler_deg", out JsonElement eulerEl) && eulerEl.ValueKind != JsonValueKind.Null;
            bool hasAxisAngle = el.TryGetProperty("rotate_axis_angle_deg", out JsonElement aaEl) && aaEl.ValueKind != JsonValueKind.Null;
            if (hasEuler && hasAxisAngle)
                throw SculptValidation.Invalid($"'{path}': specify 'rotate_euler_deg' or 'rotate_axis_angle_deg', not both");

            Vector3d scale = SculptValidation.GetPositiveScaleOrDefault(el, "scale", path, Vector3d.One);
            if (scale != Vector3d.One)
                o["scale"] = VecArray(scale);

            if (hasEuler) {
                Vector3d euler = SculptValidation.ParseVec3(eulerEl, $"{path}.rotate_euler_deg");
                o["rotate_euler_deg"] = VecArray(euler);
            } else if (hasAxisAngle) {
                SculptValidation.RequireObject(aaEl, $"{path}.rotate_axis_angle_deg");
                SculptValidation.RejectUnknownKeys(aaEl, $"{path}.rotate_axis_angle_deg", AxisAngleKeys);
                Vector3d axis = SculptValidation.RequireVec3(aaEl, "axis", $"{path}.rotate_axis_angle_deg");
                if (NormalizeAxisSafe(axis).LengthSquared == 0)
                    throw SculptValidation.Invalid($"'{path}.rotate_axis_angle_deg.axis' must be finite and non-zero");
                double angleDeg = SculptValidation.RequireFiniteDouble(aaEl, "angle_deg", $"{path}.rotate_axis_angle_deg");
                o["rotate_axis_angle_deg"] = new JsonObject {
                    ["axis"] = VecArray(axis),
                    ["angle_deg"] = angleDeg
                };
            }

            Vector3d translate = SculptValidation.GetVec3OrDefault(el, "translate", path, Vector3d.Zero);
            if (translate != Vector3d.Zero)
                o["translate"] = VecArray(translate);

            return o;
        }

        static DMesh3 BuildBox(JsonObject p)
        {
            Vector3d size = ReadVec3(p["size"]);
            Vector3d center = ReadVec3(p["center"]);
            var gen = new TrivialBox3Generator {
                Box = new Box3d(center, 0.5 * size),
                NoSharedVertices = false
            };
            return gen.Generate().MakeDMesh();
        }

        static DMesh3 BuildCylinderOrFrustum(JsonObject p)
        {
            double r0 = p["bottom_radius"].GetValue<double>();
            double r1 = p["top_radius"].GetValue<double>();
            double height = p["height"].GetValue<double>();
            int segs = p["segments"].GetValue<int>();
            bool centered = p["centered"].GetValue<bool>();
            double z0 = centered ? -0.5 * height : 0.0;
            double z1 = centered ? 0.5 * height : height;

            // Double-precision Z-up cylinder, frustum, or cone (avoids float32 truncation from legacy generators).
            var mesh = new DMesh3(false, false, false, false);
            if (r1 == 0.0) {
                int[] ring = new int[segs];
                for (int i = 0; i < segs; ++i) {
                    double a = 2.0 * Math.PI * i / segs;
                    ring[i] = mesh.AppendVertex(new Vector3d(r0 * Math.Cos(a), r0 * Math.Sin(a), z0));
                }
                int apex = mesh.AppendVertex(new Vector3d(0, 0, z1));
                int baseCenter = mesh.AppendVertex(new Vector3d(0, 0, z0));
                for (int i = 0; i < segs; ++i) {
                    int j = (i + 1) % segs;
                    mesh.AppendTriangle(ring[i], ring[j], apex);
                    mesh.AppendTriangle(baseCenter, ring[j], ring[i]);
                }
                return mesh;
            }
            if (r0 == 0.0) {
                int[] ring = new int[segs];
                for (int i = 0; i < segs; ++i) {
                    double a = 2.0 * Math.PI * i / segs;
                    ring[i] = mesh.AppendVertex(new Vector3d(r1 * Math.Cos(a), r1 * Math.Sin(a), z1));
                }
                int apex = mesh.AppendVertex(new Vector3d(0, 0, z0));
                int topCenter = mesh.AppendVertex(new Vector3d(0, 0, z1));
                for (int i = 0; i < segs; ++i) {
                    int j = (i + 1) % segs;
                    mesh.AppendTriangle(ring[j], ring[i], apex);
                    mesh.AppendTriangle(topCenter, ring[i], ring[j]);
                }
                return mesh;
            }

            int[] bot = new int[segs];
            int[] top = new int[segs];
            for (int i = 0; i < segs; ++i) {
                double a = 2.0 * Math.PI * i / segs;
                double ca = Math.Cos(a), sa = Math.Sin(a);
                bot[i] = mesh.AppendVertex(new Vector3d(r0 * ca, r0 * sa, z0));
                top[i] = mesh.AppendVertex(new Vector3d(r1 * ca, r1 * sa, z1));
            }
            int botC = mesh.AppendVertex(new Vector3d(0, 0, z0));
            int topC = mesh.AppendVertex(new Vector3d(0, 0, z1));
            for (int i = 0; i < segs; ++i) {
                int j = (i + 1) % segs;
                mesh.AppendTriangle(bot[i], bot[j], top[j]);
                mesh.AppendTriangle(bot[i], top[j], top[i]);
                mesh.AppendTriangle(botC, bot[j], bot[i]);
                mesh.AppendTriangle(topC, top[i], top[j]);
            }
            return mesh;
        }

        static DMesh3 BuildCone(JsonObject p)
        {
            var frustumParams = new JsonObject {
                ["bottom_radius"] = p["radius"].GetValue<double>(),
                ["top_radius"] = 0.0,
                ["height"] = p["height"].GetValue<double>(),
                ["segments"] = p["segments"].GetValue<int>(),
                ["centered"] = p["centered"].GetValue<bool>()
            };
            return BuildCylinderOrFrustum(frustumParams);
        }

        static int SphereEdgeVertices(int segments)
        {
            return Math.Max(3, (int)Math.Round(segments / 4.0) + 1);
        }

        static DMesh3 BuildSphere(JsonObject p)
        {
            double radius = p["radius"].GetValue<double>();
            int segments = p["segments"].GetValue<int>();
            Vector3d center = ReadVec3(p["center"]);
            var gen = new Sphere3Generator_NormalizedCube {
                Radius = radius,
                Box = new Box3d(center, Vector3d.One),
                EdgeVertices = SphereEdgeVertices(segments),
                NoSharedVertices = false
            };
            return gen.Generate().MakeDMesh();
        }

        static DMesh3 BuildTorus(JsonObject p)
        {
            double majorR = p["major_radius"].GetValue<double>();
            double minorR = p["minor_radius"].GetValue<double>();
            int maj = p["major_segments"].GetValue<int>();
            int min = p["minor_segments"].GetValue<int>();

            var mesh = new DMesh3(false, false, false, false);
            int[,] vid = new int[maj, min];
            for (int i = 0; i < maj; ++i) {
                double u = 2.0 * Math.PI * i / maj;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < min; ++j) {
                    double v = 2.0 * Math.PI * j / min;
                    double cv = Math.Cos(v), sv = Math.Sin(v);
                    double rho = majorR + minorR * cv;
                    vid[i, j] = mesh.AppendVertex(new Vector3d(rho * cu, rho * su, minorR * sv));
                }
            }
            for (int i = 0; i < maj; ++i) {
                int i1 = (i + 1) % maj;
                for (int j = 0; j < min; ++j) {
                    int j1 = (j + 1) % min;
                    // Outward normal: (du x dv) points radially outward when u is CCW in XY and v goes +R -> +Z -> -R -> -Z.
                    mesh.AppendTriangle(vid[i, j], vid[i1, j], vid[i1, j1]);
                    mesh.AppendTriangle(vid[i, j], vid[i1, j1], vid[i, j1]);
                }
            }
            return mesh;
        }

        static DMesh3 BuildExtrudePolygon(JsonObject p)
        {
            JsonArray arr = p["points"].AsArray();
            var pts = new List<Vector2d>(arr.Count);
            foreach (JsonNode node in arr) {
                JsonArray pt = node.AsArray();
                pts.Add(new Vector2d(pt[0].GetValue<double>(), pt[1].GetValue<double>()));
            }
            double height = p["height"].GetValue<double>();
            bool centered = p["centered"].GetValue<bool>();
            double z0 = centered ? -0.5 * height : 0.0;
            double z1 = centered ? 0.5 * height : height;

            List<Index3i> capTris = EarClipSimpleCcwPolygon(pts);
            int n = pts.Count;
            var mesh = new DMesh3(false, false, false, false);
            int[] bot = new int[n];
            int[] top = new int[n];
            for (int i = 0; i < n; ++i) {
                bot[i] = mesh.AppendVertex(new Vector3d(pts[i].x, pts[i].y, z0));
                top[i] = mesh.AppendVertex(new Vector3d(pts[i].x, pts[i].y, z1));
            }
            foreach (Index3i tri in capTris) {
                // Bottom face normal is -Z, top face normal is +Z.
                mesh.AppendTriangle(bot[tri.a], bot[tri.c], bot[tri.b]);
                mesh.AppendTriangle(top[tri.a], top[tri.b], top[tri.c]);
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                mesh.AppendTriangle(bot[i], bot[j], top[j]);
                mesh.AppendTriangle(bot[i], top[j], top[i]);
            }
            return mesh;
        }

        static List<Vector2d> NormalizeAndValidateSimplePolygon(List<Vector2d> raw, string path)
        {
            var pts = new List<Vector2d>(raw.Count);
            foreach (Vector2d p in raw) {
                if (pts.Count == 0 || p.x != pts[pts.Count - 1].x || p.y != pts[pts.Count - 1].y)
                    pts.Add(p);
            }
            if (pts.Count > 1 && pts[pts.Count - 1].x == pts[0].x && pts[pts.Count - 1].y == pts[0].y)
                pts.RemoveAt(pts.Count - 1);
            if (pts.Count < 3)
                throw SculptValidation.Invalid($"'{path}' must have at least 3 distinct vertices");

            double area2 = SignedArea2(pts);
            if (!double.IsFinite(area2) || area2 == 0.0)
                throw SculptValidation.Invalid($"'{path}' has zero area");
            if (area2 < 0)
                pts.Reverse();

            // Check non-adjacent segments do not intersect.
            int n = pts.Count;
            for (int i = 0; i < n; ++i) {
                Vector2d a = pts[i];
                Vector2d b = pts[(i + 1) % n];
                for (int j = i + 1; j < n; ++j) {
                    if (j == i || j == (i + 1) % n || i == (j + 1) % n)
                        continue;
                    Vector2d c = pts[j];
                    Vector2d d = pts[(j + 1) % n];
                    if (SegmentsIntersect2d(a, b, c, d))
                        throw SculptValidation.Invalid($"'{path}' is self-intersecting (edges {i} and {j})");
                }
            }
            for (int i = 0; i < n; ++i) {
                Vector2d prev = pts[(i + n - 1) % n];
                Vector2d curr = pts[i];
                Vector2d next = pts[(i + 1) % n];
                if (ExactPredicates.Orient2d(prev, curr, next) == 0) {
                    Vector2d u = NormalizeVec2Safe(curr - prev);
                    Vector2d v = NormalizeVec2Safe(next - curr);
                    if (u.Dot(v) <= 0)
                        throw SculptValidation.Invalid($"'{path}' doubles back at vertex {i}");
                }
            }

            // Strip strictly forward-collinear boundary vertices once so cap triangulation and side walls
            // share the exact same vertex ring with zero T-junctions.
            bool removed;
            do {
                removed = false;
                for (int i = 0; i < pts.Count && pts.Count > 3; ++i) {
                    int m = pts.Count;
                    Vector2d prev = pts[(i + m - 1) % m];
                    Vector2d curr = pts[i];
                    Vector2d next = pts[(i + 1) % m];
                    if (ExactPredicates.Orient2d(prev, curr, next) == 0) {
                        Vector2d u = NormalizeVec2Safe(curr - prev);
                        Vector2d v = NormalizeVec2Safe(next - curr);
                        if (u.Dot(v) > 0) {
                            pts.RemoveAt(i);
                            removed = true;
                            break;
                        }
                    }
                }
            } while (removed);

            return pts;
        }

        static double SignedArea2(List<Vector2d> pts)
        {
            // Shift by pts[0] to prevent catastrophic cancellation at UTM / large world offsets.
            Vector2d o = pts[0];
            double sum = 0;
            int n = pts.Count;
            for (int i = 0; i < n; ++i) {
                Vector2d a = pts[i];
                Vector2d b = pts[(i + 1) % n];
                double ax = a.x - o.x, ay = a.y - o.y;
                double bx = b.x - o.x, by = b.y - o.y;
                sum += ax * by - bx * ay;
            }
            return sum;
        }

        static Vector2d NormalizeVec2Safe(Vector2d v)
        {
            double maxAbs = Math.Max(Math.Abs(v.x), Math.Abs(v.y));
            if (!(maxAbs > 0) || !double.IsFinite(maxAbs))
                return Vector2d.Zero;
            int exp = -Math.ILogB(maxAbs);
            double sx = Math.ScaleB(v.x, exp);
            double sy = Math.ScaleB(v.y, exp);
            double len = Math.Sqrt(sx * sx + sy * sy);
            return new Vector2d(sx / len, sy / len);
        }

        static Vector3d NormalizeAxisSafe(Vector3d v)
        {
            double maxAbs = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (!(maxAbs > 0) || !double.IsFinite(maxAbs))
                return Vector3d.Zero;
            int exp = -Math.ILogB(maxAbs);
            double sx = Math.ScaleB(v.x, exp);
            double sy = Math.ScaleB(v.y, exp);
            double sz = Math.ScaleB(v.z, exp);
            double len = Math.Sqrt(sx * sx + sy * sy + sz * sz);
            return new Vector3d(sx / len, sy / len, sz / len);
        }

        static bool OnSegment(Vector2d a, Vector2d p, Vector2d b)
        {
            return p.x >= Math.Min(a.x, b.x) && p.x <= Math.Max(a.x, b.x)
                && p.y >= Math.Min(a.y, b.y) && p.y <= Math.Max(a.y, b.y);
        }

        static bool SegmentsIntersect2d(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            int o1 = Math.Sign(ExactPredicates.Orient2d(a, b, c));
            int o2 = Math.Sign(ExactPredicates.Orient2d(a, b, d));
            int o3 = Math.Sign(ExactPredicates.Orient2d(c, d, a));
            int o4 = Math.Sign(ExactPredicates.Orient2d(c, d, b));
            if (o1 != 0 && o2 != 0 && o3 != 0 && o4 != 0)
                return o1 != o2 && o3 != o4;
            return (o1 == 0 && OnSegment(a, c, b))
                || (o2 == 0 && OnSegment(a, d, b))
                || (o3 == 0 && OnSegment(c, a, d))
                || (o4 == 0 && OnSegment(c, b, d));
        }

        static List<Index3i> EarClipSimpleCcwPolygon(List<Vector2d> pts)
        {
            var idx = new List<int>(pts.Count);
            for (int i = 0; i < pts.Count; ++i)
                idx.Add(i);

            var tris = new List<Index3i>(Math.Max(1, pts.Count - 2));
            int guard = pts.Count * pts.Count + 16;
            while (idx.Count > 3 && guard-- > 0) {
                bool clipped = false;
                for (int i = 0; i < idx.Count; ++i) {
                    int ia = idx[(i + idx.Count - 1) % idx.Count];
                    int ib = idx[i];
                    int ic = idx[(i + 1) % idx.Count];
                    Vector2d a = pts[ia], b = pts[ib], c = pts[ic];
                    if (ExactPredicates.Orient2d(a, b, c) <= 0)
                        continue;
                    bool containsOther = false;
                    for (int k = 0; k < idx.Count; ++k) {
                        int ip = idx[k];
                        if (ip == ia || ip == ib || ip == ic)
                            continue;
                        if (PointInClosedTriangle2d(pts[ip], a, b, c)) {
                            containsOther = true;
                            break;
                        }
                    }
                    if (!containsOther) {
                        tris.Add(new Index3i(ia, ib, ic));
                        idx.RemoveAt(i);
                        clipped = true;
                        break;
                    }
                }
                if (!clipped)
                    throw new CommandException(ResultCodes.OperationFailed, "failed to triangulate 'extrude_polygon' cap");
            }
            if (idx.Count == 3) {
                if (ExactPredicates.Orient2d(pts[idx[0]], pts[idx[1]], pts[idx[2]]) <= 0)
                    throw new CommandException(ResultCodes.OperationFailed, "final triangle in 'extrude_polygon' cap is degenerate");
                tris.Add(new Index3i(idx[0], idx[1], idx[2]));
            }
            return tris;
        }

        static bool PointInClosedTriangle2d(Vector2d p, Vector2d a, Vector2d b, Vector2d c)
        {
            double o1 = ExactPredicates.Orient2d(a, b, p);
            double o2 = ExactPredicates.Orient2d(b, c, p);
            double o3 = ExactPredicates.Orient2d(c, a, p);
            return o1 >= 0 && o2 >= 0 && o3 >= 0;
        }

        static void ApplyTransform(DMesh3 mesh, JsonObject tx)
        {
            Vector3d scale = tx.TryGetPropertyValue("scale", out JsonNode sNode) ? ReadVec3(sNode) : Vector3d.One;
            Quaterniond rot = Quaterniond.Identity;
            if (tx.TryGetPropertyValue("rotate_euler_deg", out JsonNode eNode)) {
                Vector3d e = ReadVec3(eNode);
                Quaterniond rx = Quaterniond.AxisAngleD(Vector3d.AxisX, e.x);
                Quaterniond ry = Quaterniond.AxisAngleD(Vector3d.AxisY, e.y);
                Quaterniond rz = Quaterniond.AxisAngleD(Vector3d.AxisZ, e.z);
                rot = rz * ry * rx;
            } else if (tx.TryGetPropertyValue("rotate_axis_angle_deg", out JsonNode aaNode)) {
                JsonObject aa = aaNode.AsObject();
                Vector3d axis = NormalizeAxisSafe(ReadVec3(aa["axis"]));
                if (axis.LengthSquared == 0)
                    throw SculptValidation.Invalid("'transform.rotate_axis_angle_deg.axis' must be finite and non-zero");
                double deg = aa["angle_deg"].GetValue<double>();
                rot = Quaterniond.AxisAngleD(axis, deg);
            }
            Vector3d translate = tx.TryGetPropertyValue("translate", out JsonNode tNode) ? ReadVec3(tNode) : Vector3d.Zero;

            bool hasScale = scale != Vector3d.One;
            bool hasRot = !(rot.x == 0 && rot.y == 0 && rot.z == 0 && rot.w == 1);
            bool hasTranslate = translate != Vector3d.Zero;

            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = mesh.GetVertex(vid);
                if (hasScale)
                    v = new Vector3d(v.x * scale.x, v.y * scale.y, v.z * scale.z);
                if (hasRot)
                    v = rot * v;
                if (hasTranslate)
                    v = v + translate;
                if (!double.IsFinite(v.x) || !double.IsFinite(v.y) || !double.IsFinite(v.z))
                    throw new CommandException(ResultCodes.InvalidArguments, "transform produced non-finite vertex coordinates");
                mesh.SetVertex(vid, v);
            }
        }

        static void VerifyPrimitiveClean(DMesh3 mesh, string name)
        {
            if (mesh.TriangleCount == 0)
                throw new CommandException(ResultCodes.OperationFailed, $"primitive '{name}' generated an empty mesh");
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = mesh.GetVertex(vid);
                if (!double.IsFinite(v.x) || !double.IsFinite(v.y) || !double.IsFinite(v.z))
                    throw new CommandException(ResultCodes.OperationFailed, $"primitive '{name}' has non-finite coordinates");
            }
            AxisAlignedBox3d bounds = MeshRepairMetrics.TriangleBounds(mesh);
            Vector3d shift = bounds.Center;
            Vector2d va = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), vid => mesh.GetVertex(vid) - shift);
            if (!(va.x > 0 && double.IsFinite(va.x)))
                throw new CommandException(ResultCodes.OperationFailed, $"primitive '{name}' has non-positive volume ({va.x})");
            if (MeshRepairMetrics.InconsistentlyOrientedEdges(mesh) != 0)
                throw new CommandException(ResultCodes.OperationFailed, $"primitive '{name}' has inconsistent orientation");
            if (!ExactMeshBoolean.IsWindingClosed(mesh))
                throw new CommandException(ResultCodes.OperationFailed, $"primitive '{name}' is not closed");
            if (name == "extrude_polygon" && MeshRepairMetrics.SelfIntersections(mesh) != 0)
                throw new CommandException(ResultCodes.OperationFailed, $"primitive '{name}' has self-intersections");
        }

        static JsonArray VecArray(Vector3d v) => new JsonArray(v.x, v.y, v.z);

        static Vector3d ReadVec3(JsonNode node)
        {
            JsonArray a = node.AsArray();
            return new Vector3d(a[0].GetValue<double>(), a[1].GetValue<double>(), a[2].GetValue<double>());
        }
    }
}
