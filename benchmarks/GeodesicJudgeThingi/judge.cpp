// Independent judge of geodesic distances on triangle meshes, in 113-bit numbers (__float128). It shares no code with the library.
//
// Method: windows (intervals of an edge that one unfolded origin sees along straight lines) are carried from triangle to triangle in the order of their smallest
// distance (Chen and Han 1990; the pruning by the distances of an edge's end vertices is the rule of Xin and Wang 2009). Paths turn only at boundary vertices, at
// vertices with an angle sum of at least 2 pi and at vertices where separate fans meet. Because the order is ascending, every distance up to the key of the next
// window is final: a run that stops at its window limit still judges the vertices near the source.
#include <algorithm>
#include <cmath>
#include <map>
#include <quadmath.h>
#include <queue>
#include <utility>
#include <vector>

typedef __float128 Q;
static const Q Infinite = 1e4000Q;

struct Point { Q x, y, z; };
static Point operator-(Point a, Point b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static Q dot(Point a, Point b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static Point cross(Point a, Point b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
static Q length(Point a) { return sqrtq(dot(a, a)); }
static Q cross2(Q ax, Q ay, Q bx, Q by) { return ax * by - ay * bx; }
static Point barycentric(Point a, Point b, Point c, const double* w)
{
    Q u = w[0], v = w[1], t = w[2], s = u + v + t;
    return {(a.x * u + b.x * v + c.x * t) / s, (a.y * u + b.y * v + c.y * t) / s, (a.z * u + b.z * v + c.z * t) / s};
}

// A vertex event (vertex >= 0), or the interval [b0, b1] on the half-edge `edge` of the triangle to be entered. In the frame of that half-edge (start at 0, triangle
// at y > 0) the origin lies at (ox, oy), oy <= 0; `sum` is the distance of the origin. key: the smallest distance in the interval
struct Event { Q key; int edge, vertex; Q b0, b1, ox, oy, sum; };
struct Later { bool operator()(const Event& a, const Event& b) const { return a.key > b.key; } };

struct Mesh {
    std::vector<Point> points;
    std::vector<int> corners;                  // three per triangle; half-edge h runs from corners[h] to corners[next(h)]
    std::vector<int> twin;                     // the half-edge of the neighbour, -1 at the boundary
    std::vector<char> sameDirection;           // both half-edges run the same way: turned neighbours and one-sided surfaces
    std::vector<Q> len, apexX, apexY;          // per half-edge: its length and the third corner in its frame
    std::vector<char> turns;                   // per vertex: paths can turn there
    std::vector<std::vector<int>> out;         // per vertex: the half-edges that start there
    Q extent = 0;

    static int next(int h) { return h % 3 == 2 ? h - 2 : h + 1; }

    // false: an edge with more than two triangles, or a triangle without area
    bool build()
    {
        int nh = (int)corners.size(), nv = (int)points.size();
        twin.assign(nh, -1); sameDirection.assign(nh, 0); len.resize(nh); apexX.resize(nh); apexY.resize(nh);
        std::map<std::pair<int, int>, std::vector<int>> edges;
        for (int h = 0; h < nh; ++h) { int a = corners[h], b = corners[next(h)]; edges[{std::min(a, b), std::max(a, b)}].push_back(h); }
        for (auto& e : edges) {
            auto& l = e.second;
            if (l.size() > 2) return false;
            if (l.size() < 2) continue;
            twin[l[0]] = l[1]; twin[l[1]] = l[0];
            sameDirection[l[0]] = sameDirection[l[1]] = corners[l[0]] == corners[l[1]];
        }
        std::vector<Q> angle(nv, 0);
        turns.assign(nv, 0); out.assign(nv, {});
        for (int h = 0; h < nh; ++h) {
            int a = corners[h], b = corners[next(h)], c = corners[next(next(h))];
            Point u = points[b] - points[a], w = points[c] - points[a], n = cross(u, w);
            len[h] = length(u);
            if (!(len[h] > 0)) return false;
            apexX[h] = dot(w, u) / len[h]; apexY[h] = length(n) / len[h];
            if (!(apexY[h] > 0)) return false;
            angle[a] += atan2q(length(n), dot(u, w));
            out[a].push_back(h);
            if (twin[h] < 0) turns[a] = turns[b] = 1;
        }
        for (int v = 0; v < nv; ++v) if (angle[v] >= 2 * M_PIq - 1e-12Q || severalFans(v)) turns[v] = 1;
        Point lo{Infinite, Infinite, Infinite}, hi{-Infinite, -Infinite, -Infinite};
        for (int v : corners) {
            Point p = points[v];
            lo = {fminq(lo.x, p.x), fminq(lo.y, p.y), fminq(lo.z, p.z)}; hi = {fmaxq(hi.x, p.x), fmaxq(hi.y, p.y), fmaxq(hi.z, p.z)};
        }
        extent = fmaxq(hi.x - lo.x, fmaxq(hi.y - lo.y, hi.z - lo.z));
        return true;
    }

    bool severalFans(int v) const
    {
        if (out[v].empty()) return false;
        std::vector<int> seen{out[v][0] / 3};
        for (size_t i = 0; i < seen.size(); ++i)
            for (int h = 3 * seen[i]; h < 3 * seen[i] + 3; ++h) {
                if ((corners[h] != v && corners[next(h)] != v) || twin[h] < 0) continue;
                int t = twin[h] / 3;
                if (std::find(seen.begin(), seen.end(), t) == seen.end()) seen.push_back(t);
            }
        return seen.size() < out[v].size();
    }
};

class Judge {
    const Mesh& m;
public:
    std::vector<Q> dist;
    Q final = Infinite;                        // every distance up to here is final
    long windows = 0;

    explicit Judge(const Mesh& mesh) : m(mesh), dist(mesh.points.size(), Infinite), sent(mesh.points.size(), Infinite), tol(1e-25Q * mesh.extent) {}

    void run(const int* sources, int count, long maxWindows)
    {
        alongEdges(sources, count);
        farthest = largest();
        for (size_t v = 0; v < dist.size(); ++v) if (dist[v] < Infinite && (m.turns[v] || dist[v] == 0)) emit((int)v);
        long since = 0;
        while (!queue.empty()) {
            Event w = queue.top(); queue.pop();
            if (w.key > farthest + tol) break;
            if (windows > maxWindows) { final = w.key; return; }
            if (++since > 4096) { since = 0; farthest = largest(); }
            if (w.vertex >= 0) fromVertex(w); else if (!hidden(w)) across(w);
        }
    }

private:
    std::vector<Q> sent;
    Q tol, farthest = 0;
    std::priority_queue<Event, std::vector<Event>, Later> queue;

    Q largest() const { Q far = 0; for (Q d : dist) if (d < Infinite && d > far) far = d; return far; }

    // paths along the edges: upper bounds for the pruning
    void alongEdges(const int* sources, int count)
    {
        typedef std::pair<Q, int> Entry;
        std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
        for (int i = 0; i < count; ++i) { dist[sources[i]] = 0; open.push({0, sources[i]}); }
        while (!open.empty()) {
            Entry e = open.top(); open.pop();
            if (e.first > dist[e.second]) continue;
            for (int h : m.out[e.second]) {
                int n = Mesh::next(h), p = Mesh::next(n);
                std::pair<int, Q> ends[2] = {{m.corners[n], m.len[h]}, {m.corners[p], m.len[p]}};
                for (auto& x : ends) if (e.first + x.second < dist[x.first]) { dist[x.first] = e.first + x.second; open.push({dist[x.first], x.first}); }
            }
        }
    }

    void emit(int v) { Event w{}; w.key = dist[v]; w.vertex = v; queue.push(w); }
    void offer(int v, Q d) { if (d < dist[v]) { dist[v] = d; if (m.turns[v]) emit(v); } }

    // the way over an end vertex of the edge is shorter than the window's for the whole interval
    bool hidden(const Event& w) const
    {
        Q l = m.len[w.edge]; int a = m.corners[w.edge], b = m.corners[Mesh::next(w.edge)];
        return w.sum + hypotq(w.ox - w.b1, w.oy) > dist[a] + w.b1 + tol || w.sum + hypotq(w.ox - w.b0, w.oy) > dist[b] + (l - w.b0) + tol;
    }

    // hands an interval on the half-edge `from` (in the frame of its twin) to the neighbour
    void send(int from, Q b0, Q b1, Q ox, Q oy, Q sum)
    {
        int h = m.twin[from];
        if (h < 0) return;
        Q l = m.len[h];
        if (m.sameDirection[from]) { Q r0 = l - b1, r1 = l - b0; b0 = r0; b1 = r1; ox = l - ox; }
        b0 = fmaxq(b0, 0); b1 = fminq(b1, l);
        if (!(b1 > b0)) return;
        Q near = ox < b0 ? hypotq(ox - b0, oy) : ox > b1 ? hypotq(ox - b1, oy) : fabsq(oy);
        Event w{sum + near, h, -1, b0, b1, ox, oy, sum};
        if (w.key > farthest + tol || hidden(w)) return;
        queue.push(w); ++windows;
    }

    void fromVertex(const Event& w)
    {
        int v = w.vertex; Q d = dist[v];
        if (w.key > d || !(d < sent[v])) return;
        sent[v] = d;
        for (int h : m.out[v]) {
            int opposite = Mesh::next(h), last = Mesh::next(opposite);
            offer(m.corners[opposite], d + m.len[h]); offer(m.corners[last], d + m.len[last]);
            Q l = m.len[opposite];
            send(opposite, 0, l, l - m.apexX[opposite], -m.apexY[opposite], d);
        }
    }

    void across(const Event& w)
    {
        int right = Mesh::next(w.edge), left = Mesh::next(right);
        Q l = m.len[w.edge], cx = m.apexX[w.edge], cy = m.apexY[w.edge];
        Q ray0 = w.b0 - w.ox, ray1 = w.b1 - w.ox, up = -w.oy, tx = cx - w.ox, ty = cy - w.oy, toApex = hypotq(tx, ty);
        Q side0 = cross2(ray0, up, tx, ty), side1 = cross2(ray1, up, tx, ty);      // the third corner against the two border rays
        if (side0 <= 1e-28Q * toApex * hypotq(ray0, up) && side1 >= -1e-28Q * toApex * hypotq(ray1, up)) offer(m.corners[left], w.sum + toApex);
        // the twin of the left half-edge (third corner to start) runs from the start to the third corner, that of the right one from the third corner to the end
        if (side0 < 0) {
            Q dx = cx / m.len[left], dy = cy / m.len[left];
            Q from = cross2(w.ox, w.oy, ray0, up) / cross2(dx, dy, ray0, up), to = side1 > 0 ? m.len[left] : cross2(w.ox, w.oy, ray1, up) / cross2(dx, dy, ray1, up);
            send(left, from, to, w.ox * dx + w.oy * dy, cross2(dx, dy, w.ox, w.oy), w.sum);
        }
        if (side1 > 0) {
            Q dx = (l - cx) / m.len[right], dy = -cy / m.len[right], x = w.ox - cx, y = w.oy - cy;
            Q to = cross2(x, y, ray1, up) / cross2(dx, dy, ray1, up), from = side0 < 0 ? (Q)0 : cross2(x, y, ray0, up) / cross2(dx, dy, ray0, up);
            send(right, from, to, x * dx + y * dy, cross2(dx, dy, x, y), w.sum);
        }
    }
};

// Distances of the nv vertices and of the np points (triangle, barycentric coordinates; at most one inside a triangle and one on an edge: a coordinate that is 0) from the nearest source, each as the sum hi + lo.
// state: 0 final, 1 not judged (the run stopped at maxWindows before), 2 on a part without a source. Returns the windows, or -1 for a mesh it does not take
// (non-manifold, a triangle without area, or one lower than 1e-27 of the extent)
extern "C" long geodesic_judge(int nv, const double* xyz, int nt, const int* tri, int ns, const int* sources, int np, const int* pointTriangle, const double* bary,
    long maxWindows, double* hi, double* lo, int* state, double* extent)
{
    Mesh m;
    for (int i = 0; i < nv; ++i) m.points.push_back({xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]});
    m.corners.assign(tri, tri + 3 * nt);
    if (nt == 0 || !m.build()) return -1;
    for (const Q& h : m.apexY) if (h < 1e-27Q * m.extent) return -1;       // near the rounding of these numbers: whether two borders touch can't be told
    auto onEdge = [&](int q) { for (int k = 0; k < 3; ++k) if (bary[3 * q + k] == 0) return k; return -1; };
    for (int q = 0; q < np; ++q) {
        int f = pointTriangle[q];
        m.points.push_back(barycentric(m.points[tri[3 * f]], m.points[tri[3 * f + 1]], m.points[tri[3 * f + 2]], bary + 3 * q));
    }
    for (int q = 0; q < np; ++q) {             // the point splits its triangle into three
        int f = pointTriangle[q], a = tri[3 * f], b = tri[3 * f + 1], c = tri[3 * f + 2], v = nv + q;
        if (onEdge(q) >= 0) continue;
        m.corners[3 * f + 2] = v;
        int more[6] = {b, c, v, c, a, v};
        m.corners.insert(m.corners.end(), more, more + 6);
    }
    for (int q = 0; q < np; ++q) {             // or the triangles at its edge into two each
        int k = onEdge(q), f = pointTriangle[q], v = nv + q;
        if (k < 0) continue;
        int a = tri[3 * f + (k + 1) % 3], b = tri[3 * f + (k + 2) % 3];
        for (size_t t = 0, n = m.corners.size(); t < n; t += 3)
            for (int j = 0; j < 3; ++j) {
                int x = m.corners[t + j], y = m.corners[t + (j + 1) % 3], z = m.corners[t + (j + 2) % 3];
                if (!((x == a && y == b) || (x == b && y == a))) continue;
                m.corners[t] = x; m.corners[t + 1] = v; m.corners[t + 2] = z;
                int more[3] = {v, y, z};
                m.corners.insert(m.corners.end(), more, more + 3);
                break;
            }
    }
    if (!m.build()) return -1;
    Judge judge(m);
    judge.run(sources, ns, maxWindows);
    *extent = (double)m.extent;
    for (int v = 0; v < nv + np; ++v) {
        Q d = judge.dist[v];
        state[v] = !(d < Infinite) ? 2 : d <= judge.final ? 0 : 1;
        hi[v] = state[v] == 2 ? NAN : (double)d; lo[v] = state[v] == 2 ? 0 : (double)(d - (Q)hi[v]);
    }
    return judge.windows;
}

// The length (hi + lo) of a path of m points: kind 0 vertex a, 1 on the edge a-b at the fraction t from a, 2 the point `bary` of triangle a. Segment i lies in triangle
// faces[i] (its corners and edges, or by position: a vertex can lie on an edge of a triangle that it is no corner of). off: the largest distance of a stated position from its point. Returns 0, or 1: fraction outside the edge, 2: no such triangle, 3: a segment outside its triangle, 4: a stated position that is no finite number
extern "C" int geodesic_path(const double* xyz, int nt, const int* tri, int m, const int* kind, const int* a, const int* b, const double* t, const double* bary,
    const double* position, const int* faces, double* hi, double* lo, double* off)
{
    auto vertex = [&](int v) { return Point{xyz[3 * v], xyz[3 * v + 1], xyz[3 * v + 2]}; };
    std::vector<Point> p(m);
    *off = 0;
    for (int i = 0; i < m; ++i) {
        if (kind[i] == 0) p[i] = vertex(a[i]);
        else if (kind[i] == 1) {
            if (!(t[i] >= 0 && t[i] <= 1)) return 1;
            Point s = vertex(a[i]), d = vertex(b[i]) - s;
            p[i] = {s.x + t[i] * d.x, s.y + t[i] * d.y, s.z + t[i] * d.z};
        }
        else p[i] = barycentric(vertex(tri[3 * a[i]]), vertex(tri[3 * a[i] + 1]), vertex(tri[3 * a[i] + 2]), bary);
        double here = (double)length(p[i] - Point{position[3 * i], position[3 * i + 1], position[3 * i + 2]});
        if (!(here <= 1e300)) return 4;
        *off = std::max(*off, here);
    }
    Q size = 0;
    for (const Point& q : p) size = std::max(size, std::max(fabsq(q.x), std::max(fabsq(q.y), fabsq(q.z))));
    auto inside = [&](const Point& q, int f, Q room) {
        Point c[3]; Q n[3], largest = 0;
        for (int k = 0; k < 3; ++k) c[k] = vertex(tri[3 * f + k]);
        auto cross = [](const Point& u, const Point& v, Q* w) { w[0] = u.y * v.z - u.z * v.y; w[1] = u.z * v.x - u.x * v.z; w[2] = u.x * v.y - u.y * v.x; };
        cross(c[1] - c[0], c[2] - c[0], n);
        largest = sqrtq(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        if (!(largest > 0)) return false;           // (no area)
        Point d = q - c[0];
        if (!(fabsq(d.x * n[0] + d.y * n[1] + d.z * n[2]) / largest <= room * size)) return false;
        for (int k = 0; k < 3; ++k) {
            Point e = c[(k + 1) % 3] - c[k]; Q w[3];
            cross(e, q - c[k], w);
            if (!((w[0] * n[0] + w[1] * n[1] + w[2] * n[2]) / (largest * length(e)) >= -room * size)) return false;
        }
        return true;
    };
    Q sum = 0;
    for (int i = 0; i + 1 < m; ++i) {
        int f = faces[i];
        if (f < 0 || f >= nt) return 2;
        auto corner = [&](int v) { return tri[3 * f] == v || tri[3 * f + 1] == v || tri[3 * f + 2] == v; };
        for (int j = i; j <= i + 1; ++j)
            if ((kind[j] == 2 ? a[j] != f : !corner(a[j]) || (kind[j] == 1 && !corner(b[j]))) && !inside(p[j], f, kind[j] == 2 ? 1e-14Q : 1e-25Q)) return 3;    // (the end next to a corner or an edge can be named in the triangle beside it)
        sum += length(p[i + 1] - p[i]);
    }
    *hi = (double)sum; *lo = (double)(sum - (Q)*hi);
    return 0;
}
