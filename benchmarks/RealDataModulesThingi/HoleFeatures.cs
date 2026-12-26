using System; using System.Linq; using g3;
// Measurement of #3930, not for master: what the surface around a flat rim looks like, to find a rule for a flat fill. Prints no geometry, only angles and shares.
static class HoleFeatures {
 public const int Bins = 7;                                     // theta up to 5, 30, 60, 90, 120, 175, 180 degrees
 static readonly double[] Upper = { 5, 30, 60, 90, 120, 175, 181 };
 public static readonly double[] At = { 0.05, 0.1, 0.25, 0.5 }; // where the profile of the walls is read, in hole diameters from the rim

 // theta: angle between the normal of a triangle and the normal that a flat fill would have (0: in the plane of the rim, 90: upright wall, above 90: the wall leans outwards)
 public class Result { public double[] Share = new double[Bins]; public double Theta0, WallShare, MaxTurn; public double[] Theta = new double[At.Length], Reached = new double[At.Length];
  public override string ToString() => string.Join(" ", Share.Select(x => x.ToString("F3"))) + $" {WallShare:F3} {Theta0:F2} " + string.Join(" ", Theta.Select(x => x.ToString("F2"))) + " " + string.Join(" ", Reached.Select(x => x.ToString("F2"))) + $" {MaxTurn:F1}"; }

 // rule D: the rim (flat, checked by the caller) belongs to a flat face, so a flat fill is right: a part of that face is still there, or the rim has right angles
 // as its sharpest corners, or everything else around it is an upright wall
 public static bool FlatFace(Result f) => f.Share[0] >= 0.05 || Math.Abs(f.MaxTurn - 90) <= 2 || f.Share[0] + f.Share[3] + f.Share[4] > 0.9999;

 // rule E, the first condition of D alone: a piece of the flat face is still beside the rim (5 % of its length or more)
 public static bool PieceOfFace(Result f) => f.Share[0] >= 0.05;

 public static Vector3d FillNormal(DMesh3 m, int[] lv, out Vector3d c) {
  c = lv.Aggregate(Vector3d.Zero, (s, v) => s + m.GetVertex(v)) / lv.Length; Vector3d n = Vector3d.Zero;
  foreach (int e in EdgeLoop.FromVertices(m, lv).Edges) { Directed(m, e, out int a, out int b); n += (m.GetVertex(b) - c).Cross(m.GetVertex(a) - c); }
  n.Normalize(); return n; }

 // the boundary edge in the direction of its triangle
 static void Directed(DMesh3 m, int e, out int a, out int b) { Index2i q = m.GetEdgeV(e); Index3i t = m.GetTriangle(m.GetEdgeT(e).a); a = q.a; b = q.b;
  for (int k = 0; k < 3; k++) if (t[k] == q.b && t[(k + 1) % 3] == q.a) { a = q.b; b = q.a; } }

 static double Angle(Vector3d a, Vector3d b) => Math.Atan2(a.Cross(b).Length, a.Dot(b)) * 180 / Math.PI;

 public static Result Of(DMesh3 m, int[] lv, double d) {
  var r = new Result(); Vector3d nn = FillNormal(m, lv, out _); double all = 0, wall = 0; var reach = new double[At.Length];
  foreach (int e in EdgeLoop.FromVertices(m, lv).Edges) {
   int t = m.GetEdgeT(e).a; Directed(m, e, out int a, out int b); double len = m.GetVertex(a).Distance(m.GetVertex(b)), th = Angle(m.GetTriNormal(t), nn); all += len;
   r.Share[Array.FindIndex(Upper, u => th <= u)] += len;
   if (!(th > 5 && th <= 90)) continue;
   wall += len; r.Theta0 += len * th; var prof = Walk(m, e, t, a, b, nn, d);
   for (int k = 0; k < At.Length; k++) if (!double.IsNaN(prof[k])) { reach[k] += len; r.Theta[k] += len * prof[k]; } }
  for (int k = 0; k < Bins; k++) r.Share[k] /= all;
  r.WallShare = wall / all; if (wall > 0) r.Theta0 /= wall;
  for (int k = 0; k < At.Length; k++) { r.Reached[k] = wall > 0 ? reach[k] / wall : 0; if (reach[k] > 0) r.Theta[k] /= reach[k]; }
  for (int i = 0; i < lv.Length; i++) { Vector3d p = m.GetVertex(lv[i]), q = m.GetVertex(lv[(i + 1) % lv.Length]), s = m.GetVertex(lv[(i + 2) % lv.Length]); r.MaxTurn = Math.Max(r.MaxTurn, Angle(q - p, s - q)); }
  return r; }

 // walks from the middle of a rim edge straight down the wall, over the edges of the triangles, and reads theta at the distances At * d (NaN where the surface ends before)
 static double[] Walk(DMesh3 m, int e, int t, int a, int b, Vector3d nn, double d) {
  var o = new double[At.Length]; for (int k = 0; k < o.Length; k++) o[k] = double.NaN;
  Vector3d p = (m.GetVertex(a) + m.GetVertex(b)) * 0.5, dir = m.GetTriNormal(t).Cross((m.GetVertex(b) - m.GetVertex(a)).Normalized).Normalized; double s = 0; int next = 0, from = e;
  for (int step = 0; step < 2000 && next < o.Length; step++) {
   Vector3d n = m.GetTriNormal(t); Index3i te = m.GetTriEdges(t); double best = double.MaxValue; int exit = -1;
   for (int k = 0; k < 3; k++) { if (te[k] == from) continue; Index2i ev = m.GetEdgeV(te[k]); Vector3d x = m.GetVertex(ev.a), y = m.GetVertex(ev.b), w = n.Cross(y - x); double den = dir.Dot(w); if (Math.Abs(den) < 1e-300) continue;
    double h = (x - p).Dot(w) / den; Vector3d hit = p + h * dir; double u = (hit - x).Dot(y - x) / (y - x).LengthSquared; if (h >= 0 && u >= -1e-6 && u <= 1 + 1e-6 && h < best) { best = h; exit = te[k]; } }
   if (exit < 0) return o;
   while (next < o.Length && s + best >= At[next] * d) o[next++] = Angle(n, nn);
   s += best; p += best * dir; Index2i et = m.GetEdgeT(exit); int nt = et.a == t ? et.b : et.a; if (nt < 0) return o;
   Index2i xv = m.GetEdgeV(exit); Vector3d ax = (m.GetVertex(xv.b) - m.GetVertex(xv.a)).Normalized; double along = dir.Dot(ax), across = Math.Sqrt(Math.Max(0, 1 - along * along));
   Vector3d inward = m.GetTriNormal(nt).Cross(ax).Normalized; if (inward.Dot(m.GetTriCentroid(nt) - m.GetVertex(xv.a)) < 0) inward = -inward;
   dir = (along * ax + across * inward).Normalized; t = nt; from = exit; }
  return o; }
}
