// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Text;
using g3;

namespace DocRender
{
    public readonly struct RgbColor
    {
        public readonly byte R, G, B;
        public RgbColor(byte r, byte g, byte b) { R = r; G = g; B = b; }

        public static readonly RgbColor White = new RgbColor(255, 255, 255);
        public static readonly RgbColor Background = new RgbColor(248, 250, 252);
        public static readonly RgbColor PanelBg = new RgbColor(255, 255, 255);
        public static readonly RgbColor Border = new RgbColor(203, 213, 225);
        public static readonly RgbColor Ink = new RgbColor(15, 23, 42);
        public static readonly RgbColor MutedInk = new RgbColor(71, 85, 105);
        public static readonly RgbColor SlateBlue = new RgbColor(96, 165, 250);
        public static readonly RgbColor Steel = new RgbColor(148, 163, 184);
        public static readonly RgbColor Teal = new RgbColor(45, 212, 191);
        public static readonly RgbColor Amber = new RgbColor(245, 158, 11);
        public static readonly RgbColor Coral = new RgbColor(239, 68, 68);
        public static readonly RgbColor Green = new RgbColor(34, 197, 94);
        public static readonly RgbColor Sand = new RgbColor(217, 190, 146);
    }

    public abstract class RenderLayer
    {
        public abstract void ExtendBounds(ref AxisAlignedBox3d bounds);
    }

    public sealed class MeshLayer : RenderLayer
    {
        public DMesh3 Mesh;
        public RgbColor Color = RgbColor.SlateBlue;
        public bool ShowEdges = true;
        public bool HighlightCreases = true;
        public bool HighlightBoundaryEdges = false;
        public double CreaseDotThreshold = 0.8660254;
        public bool TwoSided = false;
        public Func<int, RgbColor?> TriangleColor;
        public Vector3d? ClipOrigin;
        public Vector3d? ClipNormal;

        public MeshLayer(DMesh3 mesh, RgbColor color)
        {
            Mesh = mesh;
            Color = color;
        }

        public bool IsKept(Vector3d centroid)
        {
            if (!ClipOrigin.HasValue || !ClipNormal.HasValue)
                return true;
            Vector3d d = centroid - ClipOrigin.Value;
            double nLen = ClipNormal.Value.Length;
            double tol = 1e-12 * nLen * Math.Max(d.Length, ClipOrigin.Value.Length);
            return d.Dot(ClipNormal.Value) <= tol;
        }

        public override void ExtendBounds(ref AxisAlignedBox3d bounds)
        {
            if (Mesh == null || Mesh.TriangleCount == 0)
                return;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int tid in Mesh.TriangleIndices()) {
                Mesh.GetTriVertices(tid, ref a, ref b, ref c);
                bounds.Contain(a);
                bounds.Contain(b);
                bounds.Contain(c);
            }
        }
    }

    public sealed class PolyLayer : RenderLayer
    {
        public DPolyMesh PolyMesh;
        public RgbColor Color = RgbColor.SlateBlue;
        public RgbColor EdgeColor = new RgbColor(30, 41, 59);
        public bool ShowPolygonEdges = true;

        public PolyLayer(DPolyMesh polyMesh, RgbColor color)
        {
            PolyMesh = polyMesh;
            Color = color;
        }

        public override void ExtendBounds(ref AxisAlignedBox3d bounds)
        {
            if (PolyMesh == null)
                return;
            for (int vid = 0; vid < PolyMesh.VertexCount; ++vid)
                bounds.Contain(PolyMesh.GetVertex(vid));
        }
    }

    public sealed class TetLayer : RenderLayer
    {
        public TetMesh3 Tets;
        public RgbColor SurfaceColor = RgbColor.SlateBlue;
        public RgbColor InteriorColor = RgbColor.Amber;
        public Vector3d? ClipOrigin;
        public Vector3d? ClipNormal;

        public TetLayer(TetMesh3 tets, RgbColor surfaceColor, RgbColor interiorColor)
        {
            Tets = tets;
            SurfaceColor = surfaceColor;
            InteriorColor = interiorColor;
        }

        public bool IsKept(Vector3d centroid)
        {
            if (!ClipOrigin.HasValue || !ClipNormal.HasValue)
                return true;
            Vector3d d = centroid - ClipOrigin.Value;
            double nLen = ClipNormal.Value.Length;
            double tol = 1e-12 * nLen * Math.Max(d.Length, ClipOrigin.Value.Length);
            return d.Dot(ClipNormal.Value) <= tol;
        }

        public override void ExtendBounds(ref AxisAlignedBox3d bounds)
        {
            if (Tets == null)
                return;
            foreach (Vector3d v in Tets.Vertices)
                bounds.Contain(v);
        }
    }

    public sealed class PolylineLayer : RenderLayer
    {
        public IReadOnlyList<Vector3d[]> Polylines;
        public RgbColor Color = RgbColor.Coral;
        public int Thickness = 2;

        public PolylineLayer(IReadOnlyList<Vector3d[]> polylines, RgbColor color, int thickness = 2)
        {
            Polylines = polylines;
            Color = color;
            Thickness = thickness;
        }

        public override void ExtendBounds(ref AxisAlignedBox3d bounds)
        {
            if (Polylines == null)
                return;
            foreach (Vector3d[] line in Polylines) {
                if (line == null) continue;
                foreach (Vector3d p in line)
                    bounds.Contain(p);
            }
        }
    }

    public sealed class PointLayer : RenderLayer
    {
        public IReadOnlyList<Vector3d> Points;
        public RgbColor Color = RgbColor.Amber;
        public int Radius = 2;
        public Func<int, RgbColor?> PointColor;

        public PointLayer(IReadOnlyList<Vector3d> points, RgbColor color, int radius = 2)
        {
            Points = points;
            Color = color;
            Radius = radius;
        }

        public override void ExtendBounds(ref AxisAlignedBox3d bounds)
        {
            if (Points == null)
                return;
            foreach (Vector3d p in Points) {
                if (p.IsFinite)
                    bounds.Contain(p);
            }
        }
    }

    public sealed class RenderPanel
    {
        public string Title = "";
        public string Subtitle = "";
        public List<RenderLayer> Layers = new List<RenderLayer>();
        public double YawDeg = 38.0;
        public double PitchDeg = 28.0;
        public bool ZUp = true;
        public AxisAlignedBox3d? SharedBounds;
        public double Padding = 0.14;
    }

    /// <summary>
    /// Deterministic pure-C# z-buffered orthographic software renderer writing compressed 24-bit RGB PNGs.
    /// Zero native or external imaging dependencies.
    /// </summary>
    public static class MeshPngRenderer
    {
        public static AxisAlignedBox3d ComputeBounds(params DMesh3[] meshes)
        {
            AxisAlignedBox3d b = AxisAlignedBox3d.Empty;
            foreach (DMesh3 m in meshes) {
                if (m == null || m.TriangleCount == 0) continue;
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                foreach (int tid in m.TriangleIndices()) {
                    m.GetTriVertices(tid, ref v0, ref v1, ref v2);
                    b.Contain(v0);
                    b.Contain(v1);
                    b.Contain(v2);
                }
            }
            return b;
        }

        public static void RenderComposite(
            int panelWidth,
            int panelHeight,
            int columns,
            IReadOnlyList<RenderPanel> panels,
            string mainTitle,
            string outputPath)
        {
            RenderCompositeCountingNonBackgroundPixels(panelWidth, panelHeight, columns, panels, mainTitle, outputPath);
        }

        internal static int RenderCompositeCountingNonBackgroundPixels(
            int panelWidth,
            int panelHeight,
            int columns,
            IReadOnlyList<RenderPanel> panels,
            string mainTitle,
            string outputPath)
        {
            if (panels == null || panels.Count == 0)
                throw new ArgumentException("At least one panel is required.", nameof(panels));
            if (columns < 1) columns = 1;

            int rows = (panels.Count + columns - 1) / columns;
            int outerPad = 16;
            int gap = 14;
            int bannerH = string.IsNullOrWhiteSpace(mainTitle) ? 0 : 40;
            bool anyLargeSubtitle = false;
            foreach (RenderPanel panelItem in panels) {
                if (!string.IsNullOrEmpty(panelItem.Subtitle) && (panelItem.Subtitle.Length * 12 + 20) <= panelWidth) {
                    anyLargeSubtitle = true;
                    break;
                }
            }
            int headerH = anyLargeSubtitle ? 52 : 44;

            int totalW = outerPad * 2 + columns * panelWidth + (columns - 1) * gap;
            int totalH = outerPad * 2 + bannerH + rows * panelHeight + (rows - 1) * gap;

            var canvas = new ImageBuffer(totalW, totalH, RgbColor.Background);

            if (bannerH > 0) {
                canvas.DrawString(outerPad, outerPad + 7, mainTitle, RgbColor.Ink, scale: 2);
                canvas.DrawHLine(outerPad, totalW - outerPad - 1, outerPad + bannerH - 8, RgbColor.Border);
            }

            for (int i = 0; i < panels.Count; ++i) {
                int col = i % columns;
                int row = i / columns;
                int px = outerPad + col * (panelWidth + gap);
                int py = outerPad + bannerH + row * (panelHeight + gap);

                canvas.FillRect(px, py, panelWidth, panelHeight, RgbColor.PanelBg);
                canvas.StrokeRect(px, py, panelWidth, panelHeight, RgbColor.Border);

                RenderPanel p = panels[i];
                if (!string.IsNullOrEmpty(p.Title))
                    canvas.DrawString(px + 10, py + 7, p.Title, RgbColor.Ink, scale: 2);
                if (!string.IsNullOrEmpty(p.Subtitle)) {
                    int subScale = (p.Subtitle.Length * 12 + 20) <= panelWidth ? 2 : 1;
                    int subY = subScale == 2 ? py + 28 : py + 26;
                    canvas.DrawString(px + 10, subY, p.Subtitle, RgbColor.MutedInk, scale: subScale);
                }

                canvas.DrawHLine(px + 1, px + panelWidth - 2, py + headerH - 1, RgbColor.Border);

                int vx = px + 2;
                int vy = py + headerH;
                int vw = panelWidth - 4;
                int vh = panelHeight - headerH - 2;
                RenderViewport(canvas, vx, vy, vw, vh, p);
            }

            string dir = Path.GetDirectoryName(Path.GetFullPath(outputPath));
            if (!string.IsNullOrEmpty(dir))
                Directory.CreateDirectory(dir);
            WritePng(outputPath, canvas.Width, canvas.Height, canvas.Pixels);

            int painted = 0;
            byte[] pxBuf = canvas.Pixels;
            byte bgR = RgbColor.Background.R, bgG = RgbColor.Background.G, bgB = RgbColor.Background.B;
            byte pnR = RgbColor.PanelBg.R, pnG = RgbColor.PanelBg.G, pnB = RgbColor.PanelBg.B;
            for (int k = 0; k < pxBuf.Length; k += 3) {
                byte r = pxBuf[k], g = pxBuf[k + 1], b = pxBuf[k + 2];
                bool isBg = (r == bgR && g == bgG && b == bgB) || (r == pnR && g == pnG && b == pnB);
                if (!isBg) painted++;
            }
            return painted;
        }

        static void RenderViewport(ImageBuffer img, int vx, int vy, int vw, int vh, RenderPanel panel)
        {
            AxisAlignedBox3d bounds = panel.SharedBounds ?? AxisAlignedBox3d.Empty;
            if (!panel.SharedBounds.HasValue) {
                foreach (RenderLayer layer in panel.Layers)
                    layer.ExtendBounds(ref bounds);
            }
            if (bounds.Min.x > bounds.Max.x)
                return;

            Vector3d center = bounds.Center;
            double yaw = panel.YawDeg * Math.PI / 180.0;
            double pitch = panel.PitchDeg * Math.PI / 180.0;

            Vector3d right, up, forward;
            if (panel.ZUp) {
                // Camera looks from (+cos(yaw)*cos(pitch), -sin(yaw)*cos(pitch), +sin(pitch)) toward center
                // Wait: choose clean standard right-handed axes with Z up:
                right = new Vector3d(Math.Cos(yaw), Math.Sin(yaw), 0.0).Normalized;
                Vector3d horizForward = new Vector3d(-Math.Sin(yaw), Math.Cos(yaw), 0.0).Normalized;
                Vector3d camDirFromCenter = (Math.Cos(pitch) * (-horizForward) + Math.Sin(pitch) * Vector3d.AxisZ).Normalized;
                forward = -camDirFromCenter;
                up = right.Cross(forward).Normalized;
                forward = up.Cross(right).Normalized;
            } else {
                right = new Vector3d(Math.Cos(yaw), 0.0, -Math.Sin(yaw)).Normalized;
                Vector3d horizForward = new Vector3d(-Math.Sin(yaw), 0.0, -Math.Cos(yaw)).Normalized;
                Vector3d camDirFromCenter = (Math.Cos(pitch) * (-horizForward) + Math.Sin(pitch) * Vector3d.AxisY).Normalized;
                forward = -camDirFromCenter;
                up = right.Cross(forward).Normalized;
                forward = up.Cross(right).Normalized;
            }

            // Compute projected 2D extent over bounding box corners for exact framing
            double minU = double.PositiveInfinity, maxU = double.NegativeInfinity;
            double minV = double.PositiveInfinity, maxV = double.NegativeInfinity;
            double minZ = double.PositiveInfinity, maxZ = double.NegativeInfinity;
            for (int c = 0; c < 8; ++c) {
                Vector3d corner = bounds.Corner(c) - center;
                double u = corner.Dot(right);
                double v = corner.Dot(up);
                double z = corner.Dot(forward);
                if (u < minU) minU = u; if (u > maxU) maxU = u;
                if (v < minV) minV = v; if (v > maxV) maxV = v;
                if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
            }

            double spanU = Math.Max(1e-12, maxU - minU);
            double spanV = Math.Max(1e-12, maxV - minV);
            double spanZ = Math.Max(1e-12, maxZ - minZ);
            double padFactor = 1.0 - 2.0 * panel.Padding;
            double scale = Math.Min((vw * padFactor) / spanU, (vh * padFactor) / spanV);
            double uMid = 0.5 * (minU + maxU);
            double vMid = 0.5 * (minV + maxV);
            double cx = 0.5 * vw;
            double cy = 0.5 * vh;

            Vector3d Project(Vector3d p)
            {
                Vector3d d = p - center;
                double sx = cx + (d.Dot(right) - uMid) * scale;
                double sy = cy - (d.Dot(up) - vMid) * scale;
                double sz = d.Dot(forward);
                return new Vector3d(sx, sy, sz);
            }

            double[] zbuf = new double[vw * vh];
            for (int k = 0; k < zbuf.Length; ++k)
                zbuf[k] = double.PositiveInfinity;

            Vector3d light1 = new Vector3d(0.45, 0.55, -0.70).Normalized;
            Vector3d light2 = new Vector3d(-0.65, -0.25, -0.71).Normalized;

            double edgeBias = 0.01 * spanZ;
            double lineBias = 0.015 * spanZ;
            double segTieEps = 1e-6 * spanZ;

            void RasterTri(Vector3d w0, Vector3d w1, Vector3d w2, RgbColor baseColor, bool twoSided)
            {
                Vector3d p0 = Project(w0);
                Vector3d p1 = Project(w1);
                Vector3d p2 = Project(w2);

                double area2 = (p1.x - p0.x) * (p2.y - p0.y) - (p2.x - p0.x) * (p1.y - p0.y);
                if (Math.Abs(area2) < 1e-8)
                    return;

                Vector3d wn = ((w1 - w0) * scale).Cross((w2 - w0) * scale);
                double wLen = wn.Length;
                if (wLen < 1e-12 || double.IsNaN(wLen))
                    return;
                wn /= wLen;

                // Camera-space normal components: screen x = right, screen y = up, toward camera = -forward
                double nx = wn.Dot(right);
                double ny = wn.Dot(up);
                double nz = wn.Dot(forward);
                if (nz > 0) {
                    if (!twoSided)
                        return;
                    nx = -nx; ny = -ny; nz = -nz;
                }
                Vector3d cn = new Vector3d(nx, ny, nz);
                double d1 = Math.Max(0.0, cn.Dot(light1));
                double d2 = Math.Max(0.0, cn.Dot(light2));
                double shade = Math.Min(1.05, 0.28 + 0.56 * d1 + 0.20 * d2);

                byte r = (byte)Math.Max(0, Math.Min(255, (int)Math.Round(baseColor.R * shade)));
                byte g = (byte)Math.Max(0, Math.Min(255, (int)Math.Round(baseColor.G * shade)));
                byte b = (byte)Math.Max(0, Math.Min(255, (int)Math.Round(baseColor.B * shade)));
                var lit = new RgbColor(r, g, b);

                int minX = Math.Max(0, (int)Math.Floor(Math.Min(p0.x, Math.Min(p1.x, p2.x))));
                int maxX = Math.Min(vw - 1, (int)Math.Ceiling(Math.Max(p0.x, Math.Max(p1.x, p2.x))));
                int minY = Math.Max(0, (int)Math.Floor(Math.Min(p0.y, Math.Min(p1.y, p2.y))));
                int maxY = Math.Min(vh - 1, (int)Math.Ceiling(Math.Max(p0.y, Math.Max(p1.y, p2.y))));
                if (minX > maxX || minY > maxY)
                    return;

                double invA = 1.0 / area2;
                for (int y = minY; y <= maxY; ++y) {
                    double pyS = y + 0.5;
                    for (int x = minX; x <= maxX; ++x) {
                        double pxS = x + 0.5;
                        double e0 = ((p1.x - p0.x) * (pyS - p0.y) - (p1.y - p0.y) * (pxS - p0.x)) * invA;
                        double e1 = ((p2.x - p1.x) * (pyS - p1.y) - (p2.y - p1.y) * (pxS - p1.x)) * invA;
                        double e2 = ((p0.x - p2.x) * (pyS - p2.y) - (p0.y - p2.y) * (pxS - p2.x)) * invA;
                        if (e0 >= -1e-6 && e1 >= -1e-6 && e2 >= -1e-6) {
                            double z = e1 * p0.z + e2 * p1.z + e0 * p2.z;
                            int idx = y * vw + x;
                            if (z < zbuf[idx]) {
                                zbuf[idx] = z;
                                img.SetPixel(vx + x, vy + y, lit);
                            }
                        }
                    }
                }
            }

            void RasterSegment(Vector3d w0, Vector3d w1, RgbColor color, double bias, int thickness = 1)
            {
                Vector3d p0 = Project(w0);
                Vector3d p1 = Project(w1);
                double dx = p1.x - p0.x;
                double dy = p1.y - p0.y;
                int steps = Math.Max(1, (int)Math.Ceiling(Math.Max(Math.Abs(dx), Math.Abs(dy)) * 1.5));
                int half = Math.Max(0, (thickness - 1) / 2);

                for (int s = 0; s <= steps; ++s) {
                    double t = (double)s / steps;
                    int x = (int)Math.Round(p0.x + t * dx);
                    int y = (int)Math.Round(p0.y + t * dy);
                    double z = (1.0 - t) * p0.z + t * p1.z - bias;
                    for (int oy = -half; oy <= half; ++oy) {
                        int yy = y + oy;
                        if (yy < 0 || yy >= vh) continue;
                        for (int ox = -half; ox <= half; ++ox) {
                            int xx = x + ox;
                            if (xx < 0 || xx >= vw) continue;
                            int idx = yy * vw + xx;
                            if (z <= zbuf[idx] + segTieEps) {
                                zbuf[idx] = z;
                                img.SetPixel(vx + xx, vy + yy, color);
                            }
                        }
                    }
                }
            }

            foreach (RenderLayer layer in panel.Layers) {
                if (layer is MeshLayer ml && ml.Mesh != null) {
                    DMesh3 m = ml.Mesh;
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    var kept = new bool[m.MaxTriangleID];
                    foreach (int tid in m.TriangleIndices()) {
                        m.GetTriVertices(tid, ref a, ref b, ref c);
                        Vector3d cent = (a + b + c) / 3.0;
                        if (!ml.IsKept(cent)) continue;
                        kept[tid] = true;
                        RgbColor triCol = ml.TriangleColor?.Invoke(tid) ?? ml.Color;
                        RasterTri(a, b, c, triCol, ml.TwoSided);
                    }

                    if (ml.ShowEdges || ml.HighlightCreases || ml.HighlightBoundaryEdges) {
                        foreach (int eid in m.EdgeIndices()) {
                            Index2i et = m.GetEdgeT(eid);
                            bool anyKept = (et.a >= 0 && et.a < kept.Length && kept[et.a])
                                        || (et.b >= 0 && et.b < kept.Length && kept[et.b]);
                            if (!anyKept) continue;

                            bool isBoundary = et.b == DMesh3.InvalidID;
                            bool isCrease = false;
                            if (!isBoundary && ml.HighlightCreases) {
                                Vector3d na = m.GetTriNormal(et.a);
                                Vector3d nb = m.GetTriNormal(et.b);
                                isCrease = na.Dot(nb) < ml.CreaseDotThreshold;
                            }

                            if (isBoundary && ml.HighlightBoundaryEdges) {
                                Index2i ev = m.GetEdgeV(eid);
                                RasterSegment(m.GetVertex(ev.a), m.GetVertex(ev.b), RgbColor.Coral, lineBias, 2);
                            } else if (isCrease && ml.HighlightCreases) {
                                Index2i ev = m.GetEdgeV(eid);
                                RasterSegment(m.GetVertex(ev.a), m.GetVertex(ev.b), new RgbColor(20, 30, 48), edgeBias * 1.3, 1);
                            } else if (ml.ShowEdges) {
                                Index2i ev = m.GetEdgeV(eid);
                                RasterSegment(m.GetVertex(ev.a), m.GetVertex(ev.b), new RgbColor(71, 85, 105), edgeBias, 1);
                            }
                        }
                    }
                } else if (layer is PolyLayer pl && pl.PolyMesh != null) {
                    DMesh3 triMesh = pl.PolyMesh.ToDMesh3(out _);
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    foreach (int tid in triMesh.TriangleIndices()) {
                        triMesh.GetTriVertices(tid, ref a, ref b, ref c);
                        RasterTri(a, b, c, pl.Color, twoSided: false);
                    }
                    if (pl.ShowPolygonEdges) {
                        var drawn = new HashSet<(int, int)>();
                        for (int f = 0; f < pl.PolyMesh.FaceCount; ++f) {
                            int[] verts = pl.PolyMesh.GetFace(f);
                            for (int k = 0; k < verts.Length; ++k) {
                                int u = verts[k];
                                int v = verts[(k + 1) % verts.Length];
                                var edgeKey = u < v ? (u, v) : (v, u);
                                if (drawn.Add(edgeKey))
                                    RasterSegment(pl.PolyMesh.GetVertex(u), pl.PolyMesh.GetVertex(v), pl.EdgeColor, edgeBias * 1.2, 1);
                            }
                        }
                    }
                } else if (layer is TetLayer tl && tl.Tets != null) {
                    TetMesh3 tm = tl.Tets;
                    bool hasClip = tl.ClipOrigin.HasValue && tl.ClipNormal.HasValue;
                    // Build face-occurrence counts for kept tets so exposed internal cut faces appear in InteriorColor
                    var keptTets = new bool[tm.Tets.Count];
                    for (int ti = 0; ti < tm.Tets.Count; ++ti) {
                        Index4i t = tm.Tets[ti];
                        Vector3d cent = 0.25 * (tm.Vertices[t.a] + tm.Vertices[t.b] + tm.Vertices[t.c] + tm.Vertices[t.d]);
                        keptTets[ti] = tl.IsKept(cent);
                    }

                    if (!hasClip) {
                        foreach (Index3i tri in tm.BoundaryTriangles) {
                            Vector3d v0 = tm.Vertices[tri.a], v1 = tm.Vertices[tri.b], v2 = tm.Vertices[tri.c];
                            RasterTri(v0, v1, v2, tl.SurfaceColor, twoSided: false);
                            RasterSegment(v0, v1, new RgbColor(51, 65, 85), edgeBias, 1);
                            RasterSegment(v1, v2, new RgbColor(51, 65, 85), edgeBias, 1);
                            RasterSegment(v2, v0, new RgbColor(51, 65, 85), edgeBias, 1);
                        }
                    } else {
                        var faceCounts = new Dictionary<(int, int, int), int>();
                        void CountFace(int i0, int i1, int i2)
                        {
                            int a = i0, b = i1, c = i2;
                            if (a > b) (a, b) = (b, a);
                            if (b > c) (b, c) = (c, b);
                            if (a > b) (a, b) = (b, a);
                            var key = (a, b, c);
                            faceCounts.TryGetValue(key, out int cnt);
                            faceCounts[key] = cnt + 1;
                        }
                        var boundarySet = new HashSet<(int, int, int)>();
                        foreach (Index3i tri in tm.BoundaryTriangles) {
                            int a = tri.a, b = tri.b, c = tri.c;
                            if (a > b) (a, b) = (b, a);
                            if (b > c) (b, c) = (c, b);
                            if (a > b) (a, b) = (b, a);
                            boundarySet.Add((a, b, c));
                        }
                        for (int ti = 0; ti < tm.Tets.Count; ++ti) {
                            if (!keptTets[ti]) continue;
                            Index4i t = tm.Tets[ti];
                            CountFace(t.a, t.b, t.c);
                            CountFace(t.a, t.b, t.d);
                            CountFace(t.a, t.c, t.d);
                            CountFace(t.b, t.c, t.d);
                        }
                        for (int ti = 0; ti < tm.Tets.Count; ++ti) {
                            if (!keptTets[ti]) continue;
                            Index4i t = tm.Tets[ti];
                            (int, int, int)[] faces = {
                                (t.a, t.c, t.b),
                                (t.a, t.b, t.d),
                                (t.b, t.c, t.d),
                                (t.c, t.a, t.d)
                            };
                            foreach (var (f0, f1, f2) in faces) {
                                int a = f0, b = f1, c = f2;
                                if (a > b) (a, b) = (b, a);
                                if (b > c) (b, c) = (c, b);
                                if (a > b) (a, b) = (b, a);
                                if (faceCounts[(a, b, c)] != 1) continue;
                                RgbColor col = boundarySet.Contains((a, b, c)) ? tl.SurfaceColor : tl.InteriorColor;
                                Vector3d v0 = tm.Vertices[f0], v1 = tm.Vertices[f1], v2 = tm.Vertices[f2];
                                RasterTri(v0, v1, v2, col, twoSided: true);
                                RasterSegment(v0, v1, new RgbColor(30, 41, 59), edgeBias, 1);
                                RasterSegment(v1, v2, new RgbColor(30, 41, 59), edgeBias, 1);
                                RasterSegment(v2, v0, new RgbColor(30, 41, 59), edgeBias, 1);
                            }
                        }
                    }
                } else if (layer is PolylineLayer ll && ll.Polylines != null) {
                    foreach (Vector3d[] line in ll.Polylines) {
                        if (line == null || line.Length < 2) continue;
                        for (int k = 0; k + 1 < line.Length; ++k)
                            RasterSegment(line[k], line[k + 1], ll.Color, lineBias, ll.Thickness);
                    }
                } else if (layer is PointLayer ptl && ptl.Points != null) {
                    int rad = Math.Max(0, Math.Min(16, ptl.Radius));
                    int r2 = rad * rad;
                    double ptBias = lineBias * 1.2;
                    for (int pi = 0; pi < ptl.Points.Count; ++pi) {
                        Vector3d wp = ptl.Points[pi];
                        if (!wp.IsFinite) continue;
                        Vector3d sp = Project(wp);
                        if (!sp.IsFinite) continue;
                        if (sp.x < -rad - 1 || sp.x >= vw + rad + 1 || sp.y < -rad - 1 || sp.y >= vh + rad + 1) continue;
                        int px = (int)Math.Round(sp.x);
                        int py = (int)Math.Round(sp.y);
                        double pz = sp.z - ptBias;
                        RgbColor col = ptl.PointColor?.Invoke(pi) ?? ptl.Color;
                        for (int oy = -rad; oy <= rad; ++oy) {
                            int yy = py + oy;
                            if (yy < 0 || yy >= vh) continue;
                            for (int ox = -rad; ox <= rad; ++ox) {
                                if (ox * ox + oy * oy > r2) continue;
                                int xx = px + ox;
                                if (xx < 0 || xx >= vw) continue;
                                int idx = yy * vw + xx;
                                if (pz <= zbuf[idx] + segTieEps) {
                                    zbuf[idx] = Math.Min(zbuf[idx], pz);
                                    img.SetPixel(vx + xx, vy + yy, col);
                                }
                            }
                        }
                    }
                }
            }
        }

        sealed class ImageBuffer
        {
            public readonly int Width;
            public readonly int Height;
            public readonly byte[] Pixels;

            public ImageBuffer(int w, int h, RgbColor fill)
            {
                Width = w;
                Height = h;
                Pixels = new byte[w * h * 3];
                for (int i = 0; i < Pixels.Length; i += 3) {
                    Pixels[i] = fill.R;
                    Pixels[i + 1] = fill.G;
                    Pixels[i + 2] = fill.B;
                }
            }

            public void SetPixel(int x, int y, RgbColor c)
            {
                if ((uint)x >= (uint)Width || (uint)y >= (uint)Height) return;
                int i = (y * Width + x) * 3;
                Pixels[i] = c.R;
                Pixels[i + 1] = c.G;
                Pixels[i + 2] = c.B;
            }

            public void FillRect(int x, int y, int w, int h, RgbColor c)
            {
                int x1 = Math.Min(Width, x + w), y1 = Math.Min(Height, y + h);
                for (int yy = Math.Max(0, y); yy < y1; ++yy)
                    for (int xx = Math.Max(0, x); xx < x1; ++xx)
                        SetPixel(xx, yy, c);
            }

            public void StrokeRect(int x, int y, int w, int h, RgbColor c)
            {
                DrawHLine(x, x + w - 1, y, c);
                DrawHLine(x, x + w - 1, y + h - 1, c);
                DrawVLine(x, y, y + h - 1, c);
                DrawVLine(x + w - 1, y, y + h - 1, c);
            }

            public void DrawHLine(int x0, int x1, int y, RgbColor c)
            {
                for (int x = x0; x <= x1; ++x) SetPixel(x, y, c);
            }

            public void DrawVLine(int x, int y0, int y1, RgbColor c)
            {
                for (int y = y0; y <= y1; ++y) SetPixel(x, y, c);
            }

            public void DrawString(int x, int y, string text, RgbColor c, int scale)
            {
                if (string.IsNullOrEmpty(text)) return;
                int cx = x;
                foreach (char ch in text) {
                    byte[] glyph = GetGlyph(ch);
                    for (int gy = 0; gy < 7; ++gy) {
                        byte row = glyph[gy];
                        for (int gx = 0; gx < 5; ++gx) {
                            if (((row >> (4 - gx)) & 1) == 0) continue;
                            for (int sy = 0; sy < scale; ++sy)
                                for (int sx = 0; sx < scale; ++sx)
                                    SetPixel(cx + gx * scale + sx, y + gy * scale + sy, c);
                        }
                    }
                    cx += 6 * scale;
                }
            }
        }

        // Crisp 5x7 bitmap font (each byte = 5-bit row, MSB on left)
        static readonly Dictionary<char, byte[]> Font = new Dictionary<char, byte[]> {
            [' '] = new byte[] { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
            ['!'] = new byte[] { 0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04 },
            ['"'] = new byte[] { 0x0A, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x00 },
            ['\''] = new byte[] { 0x04, 0x04, 0x08, 0x00, 0x00, 0x00, 0x00 },
            ['*'] = new byte[] { 0x00, 0x0A, 0x04, 0x1F, 0x04, 0x0A, 0x00 },
            ['~'] = new byte[] { 0x00, 0x00, 0x0D, 0x12, 0x00, 0x00, 0x00 },
            ['^'] = new byte[] { 0x04, 0x0A, 0x11, 0x00, 0x00, 0x00, 0x00 },
            ['|'] = new byte[] { 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04 },
            ['%'] = new byte[] { 0x19, 0x1A, 0x04, 0x04, 0x0B, 0x13, 0x00 },
            ['&'] = new byte[] { 0x0C, 0x12, 0x14, 0x08, 0x15, 0x12, 0x0D },
            ['('] = new byte[] { 0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02 },
            [')'] = new byte[] { 0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08 },
            ['+'] = new byte[] { 0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00 },
            [','] = new byte[] { 0x00, 0x00, 0x00, 0x00, 0x06, 0x04, 0x08 },
            ['-'] = new byte[] { 0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00 },
            ['.'] = new byte[] { 0x00, 0x00, 0x00, 0x00, 0x00, 0x06, 0x06 },
            ['/'] = new byte[] { 0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10 },
            ['0'] = new byte[] { 0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E },
            ['1'] = new byte[] { 0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E },
            ['2'] = new byte[] { 0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F },
            ['3'] = new byte[] { 0x1F, 0x01, 0x02, 0x0E, 0x01, 0x11, 0x0E },
            ['4'] = new byte[] { 0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02 },
            ['5'] = new byte[] { 0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E },
            ['6'] = new byte[] { 0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E },
            ['7'] = new byte[] { 0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08 },
            ['8'] = new byte[] { 0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E },
            ['9'] = new byte[] { 0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C },
            [':'] = new byte[] { 0x00, 0x06, 0x06, 0x00, 0x06, 0x06, 0x00 },
            [';'] = new byte[] { 0x00, 0x06, 0x06, 0x00, 0x06, 0x04, 0x08 },
            ['<'] = new byte[] { 0x02, 0x04, 0x08, 0x10, 0x08, 0x04, 0x02 },
            ['='] = new byte[] { 0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00 },
            ['>'] = new byte[] { 0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08 },
            ['['] = new byte[] { 0x0E, 0x08, 0x08, 0x08, 0x08, 0x08, 0x0E },
            [']'] = new byte[] { 0x0E, 0x02, 0x02, 0x02, 0x02, 0x02, 0x0E },
            ['_'] = new byte[] { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F },
            ['A'] = new byte[] { 0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11 },
            ['B'] = new byte[] { 0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E },
            ['C'] = new byte[] { 0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E },
            ['D'] = new byte[] { 0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E },
            ['E'] = new byte[] { 0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F },
            ['F'] = new byte[] { 0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10 },
            ['G'] = new byte[] { 0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F },
            ['H'] = new byte[] { 0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11 },
            ['I'] = new byte[] { 0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E },
            ['J'] = new byte[] { 0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C },
            ['K'] = new byte[] { 0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11 },
            ['L'] = new byte[] { 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F },
            ['M'] = new byte[] { 0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11 },
            ['N'] = new byte[] { 0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11 },
            ['O'] = new byte[] { 0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E },
            ['P'] = new byte[] { 0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10 },
            ['Q'] = new byte[] { 0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D },
            ['R'] = new byte[] { 0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11 },
            ['S'] = new byte[] { 0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E },
            ['T'] = new byte[] { 0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04 },
            ['U'] = new byte[] { 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E },
            ['V'] = new byte[] { 0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04 },
            ['W'] = new byte[] { 0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0A },
            ['X'] = new byte[] { 0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11 },
            ['Y'] = new byte[] { 0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04 },
            ['Z'] = new byte[] { 0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F },
            ['a'] = new byte[] { 0x00, 0x00, 0x0E, 0x01, 0x0F, 0x11, 0x0F },
            ['b'] = new byte[] { 0x10, 0x10, 0x16, 0x19, 0x11, 0x11, 0x1E },
            ['c'] = new byte[] { 0x00, 0x00, 0x0E, 0x10, 0x10, 0x11, 0x0E },
            ['d'] = new byte[] { 0x01, 0x01, 0x0D, 0x13, 0x11, 0x11, 0x0F },
            ['e'] = new byte[] { 0x00, 0x00, 0x0E, 0x11, 0x1F, 0x10, 0x0E },
            ['f'] = new byte[] { 0x06, 0x09, 0x08, 0x1C, 0x08, 0x08, 0x08 },
            ['g'] = new byte[] { 0x00, 0x00, 0x0F, 0x11, 0x0F, 0x01, 0x0E },
            ['h'] = new byte[] { 0x10, 0x10, 0x16, 0x19, 0x11, 0x11, 0x11 },
            ['i'] = new byte[] { 0x04, 0x00, 0x0C, 0x04, 0x04, 0x04, 0x0E },
            ['j'] = new byte[] { 0x02, 0x00, 0x06, 0x02, 0x02, 0x12, 0x0C },
            ['k'] = new byte[] { 0x10, 0x10, 0x12, 0x14, 0x18, 0x14, 0x12 },
            ['l'] = new byte[] { 0x0C, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E },
            ['m'] = new byte[] { 0x00, 0x00, 0x1A, 0x15, 0x15, 0x11, 0x11 },
            ['n'] = new byte[] { 0x00, 0x00, 0x16, 0x19, 0x11, 0x11, 0x11 },
            ['o'] = new byte[] { 0x00, 0x00, 0x0E, 0x11, 0x11, 0x11, 0x0E },
            ['p'] = new byte[] { 0x00, 0x00, 0x1E, 0x11, 0x1E, 0x10, 0x10 },
            ['q'] = new byte[] { 0x00, 0x00, 0x0D, 0x13, 0x0F, 0x01, 0x01 },
            ['r'] = new byte[] { 0x00, 0x00, 0x16, 0x19, 0x10, 0x10, 0x10 },
            ['s'] = new byte[] { 0x00, 0x00, 0x0E, 0x10, 0x0E, 0x01, 0x1E },
            ['t'] = new byte[] { 0x08, 0x08, 0x1C, 0x08, 0x08, 0x09, 0x06 },
            ['u'] = new byte[] { 0x00, 0x00, 0x11, 0x11, 0x11, 0x13, 0x0D },
            ['v'] = new byte[] { 0x00, 0x00, 0x11, 0x11, 0x11, 0x0A, 0x04 },
            ['w'] = new byte[] { 0x00, 0x00, 0x11, 0x11, 0x15, 0x15, 0x0A },
            ['x'] = new byte[] { 0x00, 0x00, 0x11, 0x0A, 0x04, 0x0A, 0x11 },
            ['y'] = new byte[] { 0x00, 0x00, 0x11, 0x11, 0x0F, 0x01, 0x0E },
            ['z'] = new byte[] { 0x00, 0x00, 0x1F, 0x02, 0x04, 0x08, 0x1F },
        };

        static byte[] GetGlyph(char ch)
        {
            if (Font.TryGetValue(ch, out byte[] g)) return g;
            return Font[' '];
        }

        static void WritePng(string path, int width, int height, byte[] rgb)
        {
            int stride = 1 + width * 3;
            byte[] raw = new byte[height * stride];
            for (int y = 0; y < height; ++y) {
                raw[y * stride] = 0; // None filter for byte-identical determinism
                Buffer.BlockCopy(rgb, y * width * 3, raw, y * stride + 1, width * 3);
            }

            byte[] compressed;
            using (var ms = new MemoryStream()) {
                using (var z = new ZLibStream(ms, CompressionLevel.Optimal, leaveOpen: true))
                    z.Write(raw, 0, raw.Length);
                compressed = ms.ToArray();
            }

            using var fs = new FileStream(path, FileMode.Create, FileAccess.Write, FileShare.None);
            using var bw = new BinaryWriter(fs);
            bw.Write(new byte[] { 137, 80, 78, 71, 13, 10, 26, 10 });

            byte[] ihdr = new byte[13];
            WriteU32BE(ihdr, 0, (uint)width);
            WriteU32BE(ihdr, 4, (uint)height);
            ihdr[8] = 8; // bit depth
            ihdr[9] = 2; // RGB
            ihdr[10] = 0;
            ihdr[11] = 0;
            ihdr[12] = 0;
            WriteChunk(bw, "IHDR", ihdr);
            WriteChunk(bw, "IDAT", compressed);
            WriteChunk(bw, "IEND", Array.Empty<byte>());
        }

        static void WriteChunk(BinaryWriter bw, string type, byte[] data)
        {
            byte[] len = new byte[4];
            WriteU32BE(len, 0, (uint)data.Length);
            bw.Write(len);
            byte[] tag = Encoding.ASCII.GetBytes(type);
            bw.Write(tag);
            if (data.Length > 0)
                bw.Write(data);
            uint crc = Crc32(tag, data);
            byte[] crcBytes = new byte[4];
            WriteU32BE(crcBytes, 0, crc);
            bw.Write(crcBytes);
        }

        static void WriteU32BE(byte[] buf, int offset, uint val)
        {
            buf[offset] = (byte)(val >> 24);
            buf[offset + 1] = (byte)(val >> 16);
            buf[offset + 2] = (byte)(val >> 8);
            buf[offset + 3] = (byte)val;
        }

        static uint Crc32(byte[] a, byte[] b)
        {
            uint crc = 0xFFFFFFFFu;
            foreach (byte v in a) crc = UpdateCrc(crc, v);
            foreach (byte v in b) crc = UpdateCrc(crc, v);
            return crc ^ 0xFFFFFFFFu;
        }

        static uint UpdateCrc(uint crc, byte v)
        {
            crc ^= v;
            for (int k = 0; k < 8; ++k)
                crc = (crc & 1) != 0 ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
            return crc;
        }
    }
}
