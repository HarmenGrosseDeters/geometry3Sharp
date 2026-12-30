// Independent C++17 Boost-1.0 judge for TerrainSlopesAndBasins (Group C of #3423, G2).
// Distributed under the Boost Software License, Version 1.0.
// Zero geometry3Sharp code, zero external libraries, zero GPL code.
//
// Capabilities:
//   1. selftest: verifies 80-bit exact triangle-plane volume integration against Gauss
//      quadrature, Sutherland-Hodgman 2D overlay cut/fill integration against analytical
//      prisms, 2D triangle overlap detection, and sublevel-set merge tree with flats.
//   2. basins <tin.g3tb>: independent sublevel-set flood-fill / union-find merge tree
//      with flat-region grouping, boundary outlets, and 80-bit closed-form triangle
//      volume/area integration for every closed depression.
//   3. slope <tin.g3tb> <region.g3tb> <composite.g3tb> <catch.bin> <ox> <oy> <slope_ratio>:
//      independent slope-angle verification, 2D BVH catch-line-on-terrain residual,
//      single-valued height-field + zero-XY-overlap check, and exact 2D Sutherland-Hodgman
//      polygon-clipping overlay integration for cut and fill volumes.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace {

struct Vec3 {
    double x, y, z;
};

struct Vec2L {
    long double x, y;
};

struct Tri {
    int a, b, c;
};

struct TinMesh {
    std::vector<Vec3> V;
    std::vector<Tri> F;
    std::vector<int> G; // optional group IDs
};

bool read_g3tb(const std::string& path, TinMesh& out, std::string& err) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) { err = "cannot open file"; return false; }
    char magic[4];
    ifs.read(magic, 4);
    if (!ifs || std::memcmp(magic, "G3TB", 4) != 0) { err = "bad G3TB magic"; return false; }
    int32_t ver = 0, nv = 0, nt = 0, has_g = 0;
    ifs.read(reinterpret_cast<char*>(&ver), 4);
    ifs.read(reinterpret_cast<char*>(&nv), 4);
    ifs.read(reinterpret_cast<char*>(&nt), 4);
    ifs.read(reinterpret_cast<char*>(&has_g), 4);
    if (!ifs || ver != 1 || nv < 0 || nt < 0 || (has_g != 0 && has_g != 1)) {
        err = "bad G3TB header";
        return false;
    }
    out.V.resize(static_cast<size_t>(nv));
    out.F.resize(static_cast<size_t>(nt));
    if (nv > 0) ifs.read(reinterpret_cast<char*>(out.V.data()), static_cast<std::streamsize>(nv) * 3 * sizeof(double));
    if (nt > 0) ifs.read(reinterpret_cast<char*>(out.F.data()), static_cast<std::streamsize>(nt) * 3 * sizeof(int32_t));
    if (has_g == 1) {
        out.G.resize(static_cast<size_t>(nt));
        if (nt > 0) ifs.read(reinterpret_cast<char*>(out.G.data()), static_cast<std::streamsize>(nt) * sizeof(int32_t));
    } else {
        out.G.clear();
    }
    if (!ifs) { err = "truncated G3TB payload"; return false; }
    return true;
}

struct CatchLineRaw {
    bool closed = false;
    std::vector<Vec3> pts;
};

bool read_catch_bin(const std::string& path, std::vector<CatchLineRaw>& out, std::string& err) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) { err = "cannot open catch file"; return false; }
    int32_t n_lines = 0;
    ifs.read(reinterpret_cast<char*>(&n_lines), 4);
    if (!ifs || n_lines < 0) { err = "bad catch header"; return false; }
    out.resize(static_cast<size_t>(n_lines));
    for (int i = 0; i < n_lines; ++i) {
        int32_t np = 0, cl = 0;
        ifs.read(reinterpret_cast<char*>(&np), 4);
        ifs.read(reinterpret_cast<char*>(&cl), 4);
        if (!ifs || np < 0) { err = "bad catch line header"; return false; }
        out[i].closed = (cl != 0);
        out[i].pts.resize(static_cast<size_t>(np));
        if (np > 0) {
            ifs.read(reinterpret_cast<char*>(out[i].pts.data()), static_cast<std::streamsize>(np) * 3 * sizeof(double));
            if (!ifs) { err = "truncated catch line payload"; return false; }
        }
    }
    return true;
}

inline long double orient2d_ld(const Vec2L& a, const Vec2L& b, const Vec2L& c) {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

inline void print_double_json(const char* key, double v, bool comma) {
    if (std::isfinite(v)) std::printf("\"%s\":%.17g%s", key, v, comma ? "," : "");
    else std::printf("\"%s\":null%s", key, comma ? "," : "");
}

// ============================================================================
// 2D AABB BVH for TIN Triangles
// ============================================================================
struct Box2 {
    double x0, y0, x1, y1;
    static Box2 empty() {
        double inf = std::numeric_limits<double>::infinity();
        return {inf, inf, -inf, -inf};
    }
    void expand(double x, double y) {
        x0 = std::min(x0, x); y0 = std::min(y0, y);
        x1 = std::max(x1, x); y1 = std::max(y1, y);
    }
    void expand(const Box2& o) {
        x0 = std::min(x0, o.x0); y0 = std::min(y0, o.y0);
        x1 = std::max(x1, o.x1); y1 = std::max(y1, o.y1);
    }
    bool overlaps(const Box2& o, double eps = 0.0) const {
        return x0 <= o.x1 + eps && x1 >= o.x0 - eps && y0 <= o.y1 + eps && y1 >= o.y0 - eps;
    }
    bool contains(double x, double y, double eps = 0.0) const {
        return x >= x0 - eps && x <= x1 + eps && y >= y0 - eps && y <= y1 + eps;
    }
};

struct TriBvh2D {
    struct Node {
        Box2 box = Box2::empty();
        int left = -1, right = -1;
        int start = 0, count = 0;
    };
    const TinMesh* mesh = nullptr;
    std::vector<int> tids;
    std::vector<Box2> tboxes;
    std::vector<Vec2L> tcent;
    std::vector<Node> nodes;

    void build(const TinMesh& M) {
        mesh = &M;
        int nt = static_cast<int>(M.F.size());
        tids.resize(nt);
        tboxes.resize(nt);
        tcent.resize(nt);
        for (int i = 0; i < nt; ++i) {
            tids[i] = i;
            const Tri& t = M.F[i];
            Box2 b = Box2::empty();
            b.expand(M.V[t.a].x, M.V[t.a].y);
            b.expand(M.V[t.b].x, M.V[t.b].y);
            b.expand(M.V[t.c].x, M.V[t.c].y);
            tboxes[i] = b;
            tcent[i] = {
                (static_cast<long double>(M.V[t.a].x) + M.V[t.b].x + M.V[t.c].x) / 3.0L,
                (static_cast<long double>(M.V[t.a].y) + M.V[t.b].y + M.V[t.c].y) / 3.0L
            };
        }
        nodes.clear();
        if (nt == 0) return;
        nodes.reserve(2 * nt);
        build_node(0, nt);
    }

    int build_node(int start, int count) {
        int idx = static_cast<int>(nodes.size());
        nodes.push_back(Node{});
        Box2 b = Box2::empty();
        Box2 cb = Box2::empty();
        for (int i = start; i < start + count; ++i) {
            int tid = tids[i];
            b.expand(tboxes[tid]);
            cb.expand(static_cast<double>(tcent[tid].x), static_cast<double>(tcent[tid].y));
        }
        nodes[idx].box = b;
        if (count <= 8) {
            nodes[idx].start = start;
            nodes[idx].count = count;
            return idx;
        }
        int axis = (cb.y1 - cb.y0 > cb.x1 - cb.x0) ? 1 : 0;
        int mid = start + count / 2;
        std::nth_element(tids.begin() + start, tids.begin() + mid, tids.begin() + start + count,
                         [&](int i, int j) {
                             long double ci = axis == 0 ? tcent[i].x : tcent[i].y;
                             long double cj = axis == 0 ? tcent[j].x : tcent[j].y;
                             if (ci != cj) return ci < cj;
                             return i < j;
                         });
        int l = build_node(start, mid - start);
        int r = build_node(mid, start + count - mid);
        nodes[idx].left = l;
        nodes[idx].right = r;
        return idx;
    }

    template <typename F>
    void query_box(const Box2& q, double eps, F&& cb) const {
        if (nodes.empty()) return;
        int st[128];
        int sp = 0;
        std::vector<int> overflow;
        st[sp++] = 0;
        while (sp > 0 || !overflow.empty()) {
            int ni;
            if (!overflow.empty()) {
                ni = overflow.back();
                overflow.pop_back();
            } else {
                ni = st[--sp];
            }
            const Node& nd = nodes[ni];
            if (!nd.box.overlaps(q, eps)) continue;
            if (nd.count > 0) {
                for (int i = nd.start; i < nd.start + nd.count; ++i) {
                    int tid = tids[i];
                    if (tboxes[tid].overlaps(q, eps)) cb(tid);
                }
            } else {
                if (sp + 2 <= 128) {
                    st[sp++] = nd.left;
                    st[sp++] = nd.right;
                } else {
                    overflow.push_back(nd.left);
                    overflow.push_back(nd.right);
                }
            }
        }
    }

    bool eval_z(double x, double y, double& z_out, double eps = 1e-7, long double bary_tol = 1e-6L) const {
        Box2 q{x, y, x, y};
        Vec2L p{static_cast<long double>(x), static_cast<long double>(y)};
        bool found = false;
        long double best_margin = -1e30L;
        long double best_z = 0.0L;
        query_box(q, eps, [&](int tid) {
            const Tri& t = mesh->F[tid];
            Vec2L a{mesh->V[t.a].x, mesh->V[t.a].y};
            Vec2L b{mesh->V[t.b].x, mesh->V[t.b].y};
            Vec2L c{mesh->V[t.c].x, mesh->V[t.c].y};
            long double area2 = orient2d_ld(a, b, c);
            if (std::fabs(area2) <= 1e-24L) return;
            long double w0 = orient2d_ld(b, c, p) / area2;
            long double w1 = orient2d_ld(c, a, p) / area2;
            long double w2 = 1.0L - w0 - w1;
            long double mn = std::min(w0, std::min(w1, w2));
            if (mn >= -bary_tol && mn > best_margin) {
                best_margin = mn;
                best_z = w0 * mesh->V[t.a].z + w1 * mesh->V[t.b].z + w2 * mesh->V[t.c].z;
                found = true;
            }
        });
        if (found) z_out = static_cast<double>(best_z);
        return found;
    }

    // Evaluates the containing triangle whose Z is closest to target_z (handles vertical steps
    // in Composite right along the toe where two sheets meet at the same XY).
    bool eval_z_closest(double x, double y, double target_z, double& z_out,
                        double eps = 1e-7, long double bary_tol = 1e-6L) const {
        Box2 q{x, y, x, y};
        Vec2L p{static_cast<long double>(x), static_cast<long double>(y)};
        bool found = false;
        long double best_err = std::numeric_limits<long double>::infinity();
        long double best_z = 0.0L;
        query_box(q, eps, [&](int tid) {
            const Tri& t = mesh->F[tid];
            Vec2L a{mesh->V[t.a].x, mesh->V[t.a].y};
            Vec2L b{mesh->V[t.b].x, mesh->V[t.b].y};
            Vec2L c{mesh->V[t.c].x, mesh->V[t.c].y};
            long double area2 = orient2d_ld(a, b, c);
            if (std::fabs(area2) <= 1e-24L) return;
            long double w0 = orient2d_ld(b, c, p) / area2;
            long double w1 = orient2d_ld(c, a, p) / area2;
            long double w2 = 1.0L - w0 - w1;
            long double mn = std::min(w0, std::min(w1, w2));
            if (mn >= -bary_tol) {
                long double z = w0 * mesh->V[t.a].z + w1 * mesh->V[t.b].z + w2 * mesh->V[t.c].z;
                long double err = std::fabs(z - static_cast<long double>(target_z));
                if (!found || err < best_err) {
                    best_err = err;
                    best_z = z;
                    found = true;
                }
            }
        });
        if (found) z_out = static_cast<double>(best_z);
        return found;
    }

    // Distance-aware lookup for boundary points (e.g. toe vertices on SlopeRegion):
    // evaluates the triangle whose 2D point-to-triangle distance is <= max_xy_dist
    // (preferring triangles containing (x, y) or closest to it in XY).
    bool eval_z_near_boundary(double x, double y, double max_xy_dist, double& z_out) const {
        if (eval_z(x, y, z_out, max_xy_dist, 1e-4L)) return true;
        Box2 q{x, y, x, y};
        bool found = false;
        double best_d2 = max_xy_dist * max_xy_dist;
        double best_z = 0.0;
        query_box(q, max_xy_dist, [&](int tid) {
            const Tri& t = mesh->F[tid];
            const Vec3* vs[3] = {&mesh->V[t.a], &mesh->V[t.b], &mesh->V[t.c]};
            for (int e = 0; e < 3; ++e) {
                const Vec3& p0 = *vs[e];
                const Vec3& p1 = *vs[(e + 1) % 3];
                double dx = p1.x - p0.x, dy = p1.y - p0.y;
                double l2 = dx * dx + dy * dy;
                double u = (l2 > 0.0) ? std::max(0.0, std::min(1.0, ((x - p0.x) * dx + (y - p0.y) * dy) / l2)) : 0.0;
                double px = p0.x + u * dx, py = p0.y + u * dy;
                double d2 = (x - px) * (x - px) + (y - py) * (y - py);
                if (d2 <= best_d2) {
                    best_d2 = d2;
                    best_z = p0.z + u * (p1.z - p0.z);
                    found = true;
                }
            }
        });
        if (found) z_out = best_z;
        return found;
    }
};

struct Seg3 {
    Vec3 a, b;
};

static inline long double pt_seg_dist2_3d_ld(const Vec3& p, const Vec3& a, const Vec3& b) {
    long double dx = static_cast<long double>(b.x) - a.x;
    long double dy = static_cast<long double>(b.y) - a.y;
    long double dz = static_cast<long double>(b.z) - a.z;
    long double px = static_cast<long double>(p.x) - a.x;
    long double py = static_cast<long double>(p.y) - a.y;
    long double pz = static_cast<long double>(p.z) - a.z;
    long double l2 = dx * dx + dy * dy + dz * dz;
    long double t = 0.0L;
    if (l2 > 0.0L) {
        t = (px * dx + py * dy + pz * dz) / l2;
        if (t < 0.0L) t = 0.0L;
        else if (t > 1.0L) t = 1.0L;
    }
    long double rx = px - t * dx;
    long double ry = py - t * dy;
    long double rz = pz - t * dz;
    return rx * rx + ry * ry + rz * rz;
}

static inline long double pt_seg_dist_2d_ld(double px, double py, const Vec3& a, const Vec3& b) {
    long double dx = static_cast<long double>(b.x) - a.x;
    long double dy = static_cast<long double>(b.y) - a.y;
    long double qx = static_cast<long double>(px) - a.x;
    long double qy = static_cast<long double>(py) - a.y;
    long double l2 = dx * dx + dy * dy;
    long double t = 0.0L;
    if (l2 > 0.0L) {
        t = (qx * dx + qy * dy) / l2;
        if (t < 0.0L) t = 0.0L;
        else if (t > 1.0L) t = 1.0L;
    }
    long double rx = qx - t * dx;
    long double ry = qy - t * dy;
    return std::hypot(rx, ry);
}

static inline long double box_dist2_2d_ld(const Box2& b, double x, double y) {
    long double dx = 0.0L;
    if (x < b.x0) dx = static_cast<long double>(b.x0) - x;
    else if (x > b.x1) dx = static_cast<long double>(x) - b.x1;
    long double dy = 0.0L;
    if (y < b.y0) dy = static_cast<long double>(b.y0) - y;
    else if (y > b.y1) dy = static_cast<long double>(y) - b.y1;
    return dx * dx + dy * dy;
}

struct SegBvh2D {
    struct Node {
        Box2 box = Box2::empty();
        int left = -1, right = -1;
        int start = 0, count = 0;
    };
    std::vector<Seg3> segs;
    std::vector<int> sids;
    std::vector<Box2> sboxes;
    std::vector<Vec2L> scent;
    std::vector<Node> nodes;

    void build(const std::vector<Seg3>& in_segs) {
        segs = in_segs;
        int ns = static_cast<int>(segs.size());
        sids.resize(ns);
        sboxes.resize(ns);
        scent.resize(ns);
        for (int i = 0; i < ns; ++i) {
            sids[i] = i;
            Box2 b = Box2::empty();
            b.expand(segs[i].a.x, segs[i].a.y);
            b.expand(segs[i].b.x, segs[i].b.y);
            sboxes[i] = b;
            scent[i] = {
                0.5L * (static_cast<long double>(segs[i].a.x) + segs[i].b.x),
                0.5L * (static_cast<long double>(segs[i].a.y) + segs[i].b.y)
            };
        }
        nodes.clear();
        if (ns == 0) return;
        nodes.reserve(2 * ns);
        build_node(0, ns);
    }

    int build_node(int start, int count) {
        int idx = static_cast<int>(nodes.size());
        nodes.push_back(Node{});
        Box2 b = Box2::empty();
        Box2 cb = Box2::empty();
        for (int i = start; i < start + count; ++i) {
            int sid = sids[i];
            b.expand(sboxes[sid]);
            cb.expand(static_cast<double>(scent[sid].x), static_cast<double>(scent[sid].y));
        }
        nodes[idx].box = b;
        if (count <= 8) {
            nodes[idx].start = start;
            nodes[idx].count = count;
            return idx;
        }
        int axis = (cb.y1 - cb.y0 > cb.x1 - cb.x0) ? 1 : 0;
        int mid = start + count / 2;
        std::nth_element(sids.begin() + start, sids.begin() + mid, sids.begin() + start + count,
                         [&](int i, int j) {
                             long double ci = axis == 0 ? scent[i].x : scent[i].y;
                             long double cj = axis == 0 ? scent[j].x : scent[j].y;
                             if (ci != cj) return ci < cj;
                             return i < j;
                         });
        int l = build_node(start, mid - start);
        int r = build_node(mid, start + count - mid);
        nodes[idx].left = l;
        nodes[idx].right = r;
        return idx;
    }

    double min_dist3d(const Vec3& p) const {
        if (nodes.empty()) return std::numeric_limits<double>::infinity();
        long double best_d2 = std::numeric_limits<long double>::infinity();
        int st[128];
        int sp = 0;
        std::vector<int> overflow;
        st[sp++] = 0;
        while (sp > 0 || !overflow.empty()) {
            int ni;
            if (!overflow.empty()) {
                ni = overflow.back();
                overflow.pop_back();
            } else {
                ni = st[--sp];
            }
            const Node& nd = nodes[ni];
            if (box_dist2_2d_ld(nd.box, p.x, p.y) >= best_d2) continue;
            if (nd.count > 0) {
                for (int i = nd.start; i < nd.start + nd.count; ++i) {
                    int sid = sids[i];
                    if (box_dist2_2d_ld(sboxes[sid], p.x, p.y) >= best_d2) continue;
                    long double d2 = pt_seg_dist2_3d_ld(p, segs[sid].a, segs[sid].b);
                    if (d2 < best_d2) best_d2 = d2;
                }
            } else {
                long double dl = box_dist2_2d_ld(nodes[nd.left].box, p.x, p.y);
                long double dr = box_dist2_2d_ld(nodes[nd.right].box, p.x, p.y);
                int first = (dl <= dr) ? nd.left : nd.right;
                int second = (dl <= dr) ? nd.right : nd.left;
                long double d_second = (dl <= dr) ? dr : dl;
                long double d_first = (dl <= dr) ? dl : dr;
                if (d_second < best_d2) {
                    if (sp < 128) st[sp++] = second;
                    else overflow.push_back(second);
                }
                if (d_first < best_d2) {
                    if (sp < 128) st[sp++] = first;
                    else overflow.push_back(first);
                }
            }
        }
        return static_cast<double>(std::sqrt(best_d2));
    }
};

// ============================================================================
// Independent Exact 2D Sutherland-Hodgman Polygon Clipping & Linear Integration
// ============================================================================
struct PolyPt {
    long double x, y;
    long double d; // z_comp - z_terr (used during cut/fill split)
};

static std::vector<Vec2L> clip_poly_halfplane(const std::vector<Vec2L>& poly, const Vec2L& e0, const Vec2L& e1) {
    // Keep points with orient2d_ld(e0, e1, p) >= 0 (CCW half-plane)
    std::vector<Vec2L> out;
    size_t n = poly.size();
    if (n == 0) return out;
    out.reserve(n + 1);
    for (size_t i = 0; i < n; ++i) {
        const Vec2L& A = poly[i];
        const Vec2L& B = poly[(i + 1) % n];
        long double da = orient2d_ld(e0, e1, A);
        long double db = orient2d_ld(e0, e1, B);
        bool ina = (da >= 0.0L);
        bool inb = (db >= 0.0L);
        if (ina && inb) {
            out.push_back(B);
        } else if (ina && !inb) {
            long double denom = da - db;
            if (denom != 0.0L) {
                long double t = da / denom;
                out.push_back({A.x + t * (B.x - A.x), A.y + t * (B.y - A.y)});
            }
        } else if (!ina && inb) {
            long double denom = da - db;
            if (denom != 0.0L) {
                long double t = da / denom;
                out.push_back({A.x + t * (B.x - A.x), A.y + t * (B.y - A.y)});
            }
            out.push_back(B);
        }
    }
    return out;
}

static std::vector<Vec2L> intersect_ccw_tris_2d(const Vec2L a[3], const Vec2L b[3]) {
    std::vector<Vec2L> poly = {a[0], a[1], a[2]};
    for (int e = 0; e < 3 && !poly.empty(); ++e) {
        poly = clip_poly_halfplane(poly, b[e], b[(e + 1) % 3]);
    }
    return poly;
}

static long double poly2d_area(const std::vector<Vec2L>& poly) {
    size_t n = poly.size();
    if (n < 3) return 0.0L;
    long double acc = 0.0L;
    const Vec2L& p0 = poly[0];
    for (size_t i = 1; i + 1 < n; ++i) {
        acc += orient2d_ld(p0, poly[i], poly[i + 1]);
    }
    return 0.5L * acc;
}

static void split_and_integrate_linear(const std::vector<PolyPt>& poly,
                                       long double& fill_vol, long double& cut_vol,
                                       long double& fill_area, long double& cut_area) {
    auto integrate_signed = [](const std::vector<PolyPt>& p, long double sign,
                               long double& vol_acc, long double& area_acc) {
        size_t n = p.size();
        if (n < 3) return;
        const PolyPt& p0 = p[0];
        for (size_t i = 1; i + 1 < n; ++i) {
            long double area = 0.5L * orient2d_ld({p0.x, p0.y}, {p[i].x, p[i].y}, {p[i + 1].x, p[i + 1].y});
            if (area <= 0.0L) continue;
            long double d_avg = (p0.d + p[i].d + p[i + 1].d) / 3.0L;
            long double contrib = sign * area * d_avg;
            if (contrib > 0.0L) {
                vol_acc += contrib;
                if (sign * d_avg > 1e-9L)
                    area_acc += area;
            }
        }
    };

    auto clip_d = [](const std::vector<PolyPt>& p, long double sign) {
        // Keep vertices with sign * d >= 0
        std::vector<PolyPt> out;
        size_t n = p.size();
        out.reserve(n + 1);
        for (size_t i = 0; i < n; ++i) {
            const PolyPt& A = p[i];
            const PolyPt& B = p[(i + 1) % n];
            long double sa = sign * A.d;
            long double sb = sign * B.d;
            bool ina = (sa >= 0.0L);
            bool inb = (sb >= 0.0L);
            if (ina && inb) {
                out.push_back(B);
            } else if (ina && !inb) {
                long double denom = sa - sb;
                if (denom != 0.0L) {
                    long double t = sa / denom;
                    out.push_back({A.x + t * (B.x - A.x), A.y + t * (B.y - A.y), 0.0L});
                }
            } else if (!ina && inb) {
                long double denom = sa - sb;
                if (denom != 0.0L) {
                    long double t = sa / denom;
                    out.push_back({A.x + t * (B.x - A.x), A.y + t * (B.y - A.y), 0.0L});
                }
                out.push_back(B);
            }
        }
        return out;
    };

    auto pos = clip_d(poly, +1.0L);
    auto neg = clip_d(poly, -1.0L);
    integrate_signed(pos, +1.0L, fill_vol, fill_area);
    integrate_signed(neg, -1.0L, cut_vol, cut_area);
}

static long double eval_tri_z_ld(const Vec3& a, const Vec3& b, const Vec3& c, long double x, long double y) {
    Vec2L p{x, y}, A{a.x, a.y}, B{b.x, b.y}, C{c.x, c.y};
    long double area2 = orient2d_ld(A, B, C);
    if (area2 == 0.0L) return a.z;
    long double w0 = orient2d_ld(B, C, p) / area2;
    long double w1 = orient2d_ld(C, A, p) / area2;
    long double w2 = 1.0L - w0 - w1;
    return w0 * a.z + w1 * b.z + w2 * c.z;
}

// ============================================================================
// Independent Sublevel-Set Merge Tree & 80-bit Triangle Integrator for Basins
// ============================================================================
static long double clipped_tri_volume_ld(long double area, long double z1, long double z2, long double z3, long double h) {
    if (!(h > z1)) return 0.0L;
    if (h <= z2) {
        long double s = (h - z1) / (z2 - z1);
        long double u = (h - z1) / (z3 - z1);
        return area * s * u * (h - z1) / 3.0L;
    }
    if (h < z3) {
        long double d1 = h - z1;
        long double d2 = h - z2;
        long double s = d2 / (z3 - z2);
        long double q = (z3 - h) / (z3 - z2);
        long double u = d1 / (z3 - z1);
        return area * (s * (d1 + d2) + q * u * d1) / 3.0L;
    }
    return area * ((h - z1) + (h - z2) + (h - z3)) / 3.0L;
}

static long double clipped_tri_area_ld(long double area, long double z1, long double z2, long double z3, long double h) {
    if (!(h > z1)) return 0.0L;
    if (h <= z2) {
        return area * ((h - z1) / (z2 - z1)) * ((h - z1) / (z3 - z1));
    }
    if (h < z3) {
        return area * (1.0L - ((z3 - h) / (z3 - z1)) * ((z3 - h) / (z3 - z2)));
    }
    return area;
}

struct RefBasinNode {
    int id = -1;
    int parent = -1;
    std::vector<int> children;
    bool is_leaf = false;
    bool is_outside = false;
    bool is_open = false;
    double min_height = 0.0;
    double level = 0.0;
    double spill_level = std::numeric_limits<double>::infinity();
    int dfs_in = 0, dfs_out = 0;
};

struct RefClosedBasinSummary {
    bool is_leaf = false;
    double min_height = 0.0;
    double level = 0.0;
    double spill_level = 0.0;
    double depth = 0.0;
    double capacity = 0.0;
    double area_spill = 0.0;
    double vol_half = 0.0;
    double area_half = 0.0;
};

struct RefBasinsResult {
    bool all_finite = true;
    int leaf_count = 0;
    int n_flats_gt1 = 0;
    int max_flat_size = 1;
    int closed_leaf_count = 0;
    double total_closed_leaf_capacity = 0.0;
    std::vector<RefClosedBasinSummary> closed_nodes;
};

static RefBasinsResult compute_ref_basins(const TinMesh& M) {
    RefBasinsResult res;
    int nv = static_cast<int>(M.V.size());
    int nt = static_cast<int>(M.F.size());
    std::vector<char> used(nv, 0);
    for (const Tri& t : M.F) {
        if (t.a < 0 || t.a >= nv || t.b < 0 || t.b >= nv || t.c < 0 || t.c >= nv) {
            res.all_finite = false;
            return res;
        }
        used[t.a] = used[t.b] = used[t.c] = 1;
    }
    for (int v = 0; v < nv; ++v) {
        if (!used[v]) continue;
        if (!std::isfinite(M.V[v].x) || !std::isfinite(M.V[v].y) || !std::isfinite(M.V[v].z)) {
            res.all_finite = false;
            return res;
        }
    }

    // Edge counts for boundary detection + vertex adjacency
    std::map<std::pair<int, int>, int> edge_cnt;
    for (const Tri& t : M.F) {
        int vs[3] = {t.a, t.b, t.c};
        for (int e = 0; e < 3; ++e) {
            int u = vs[e], w = vs[(e + 1) % 3];
            if (u == w) continue;
            if (u > w) std::swap(u, w);
            edge_cnt[{u, w}]++;
        }
    }
    std::vector<std::vector<int>> adj(nv);
    std::vector<char> is_bdr(nv, 0);
    for (const auto& kv : edge_cnt) {
        int u = kv.first.first, w = kv.first.second;
        adj[u].push_back(w);
        adj[w].push_back(u);
        if (kv.second == 1) {
            is_bdr[u] = 1;
            is_bdr[w] = 1;
        }
    }

    // Group connected equal-height vertices into flats via BFS
    std::vector<int> flat_of(nv, -1);
    struct Flat {
        double z = 0.0;
        int rep_v = -1;
        bool boundary = false;
        std::vector<int> members;
    };
    std::vector<Flat> flats;
    for (int v = 0; v < nv; ++v) {
        if (!used[v] || flat_of[v] != -1) continue;
        int fid = static_cast<int>(flats.size());
        Flat fl;
        fl.z = M.V[v].z;
        fl.rep_v = v;
        std::vector<int> q{v};
        flat_of[v] = fid;
        while (!q.empty()) {
            int u = q.back();
            q.pop_back();
            fl.members.push_back(u);
            if (u < fl.rep_v) fl.rep_v = u;
            if (is_bdr[u]) fl.boundary = true;
            for (int w : adj[u]) {
                if (flat_of[w] == -1 && M.V[w].z == fl.z) {
                    flat_of[w] = fid;
                    q.push_back(w);
                }
            }
        }
        if (fl.members.size() > 1) res.n_flats_gt1++;
        if (static_cast<int>(fl.members.size()) > res.max_flat_size) {
            res.max_flat_size = static_cast<int>(fl.members.size());
        }
        flats.push_back(std::move(fl));
    }

    int nf = static_cast<int>(flats.size());
    std::vector<int> flat_order(nf);
    for (int i = 0; i < nf; ++i) flat_order[i] = i;
    std::sort(flat_order.begin(), flat_order.end(), [&](int a, int b) {
        if (flats[a].z != flats[b].z) return flats[a].z < flats[b].z;
        return flats[a].rep_v < flats[b].rep_v;
    });

    // Union-Find over flats
    std::vector<int> uf(nf, -1);
    std::vector<int> comp_node(nf, -1);
    auto uf_find = [&](int x) {
        while (uf[x] != x) { uf[x] = uf[uf[x]]; x = uf[x]; }
        return x;
    };

    std::vector<RefBasinNode> nodes;
    std::vector<int> v_owner(nv, -1);
    std::vector<int> stamp_arr(nf, 0);
    int cur_stamp = 0;

    for (int fid : flat_order) {
        const Flat& fl = flats[fid];
        cur_stamp++;
        std::vector<int> lower_roots;
        for (int u : fl.members) {
            for (int w : adj[u]) {
                if (M.V[w].z < fl.z) {
                    int rf = uf_find(flat_of[w]);
                    if (stamp_arr[rf] != cur_stamp) {
                        stamp_arr[rf] = cur_stamp;
                        lower_roots.push_back(rf);
                    }
                }
            }
        }

        if (lower_roots.empty()) {
            RefBasinNode leaf;
            leaf.id = static_cast<int>(nodes.size());
            leaf.is_leaf = true;
            leaf.min_height = fl.z;
            leaf.level = fl.z;
            nodes.push_back(leaf);
            res.leaf_count++;
            uf[fid] = fid;
            comp_node[fid] = leaf.id;
            for (int u : fl.members) v_owner[u] = leaf.id;
            if (!fl.boundary) continue;
            lower_roots.push_back(fid); // boundary minimum drains immediately (depth 0)
        }

        bool need_outlet = false;
        if (fl.boundary) {
            need_outlet = true;
            for (int rf : lower_roots) {
                if (nodes[comp_node[rf]].is_open) { need_outlet = false; break; }
            }
        }

        if (lower_roots.size() == 1 && !need_outlet) {
            int rf = lower_roots[0];
            uf[fid] = rf;
            int nd_id = comp_node[rf];
            for (int u : fl.members) v_owner[u] = nd_id;
        } else {
            std::vector<int> kids;
            bool is_open = need_outlet;
            double mn_h = std::numeric_limits<double>::infinity();
            for (int rf : lower_roots) {
                int cid = comp_node[rf];
                kids.push_back(cid);
                if (nodes[cid].is_open) is_open = true;
                if (!nodes[cid].is_outside && nodes[cid].min_height < mn_h) mn_h = nodes[cid].min_height;
            }
            if (need_outlet) {
                RefBasinNode out_nd;
                out_nd.id = static_cast<int>(nodes.size());
                out_nd.is_leaf = true;
                out_nd.is_outside = true;
                out_nd.is_open = true;
                out_nd.level = fl.z;
                out_nd.min_height = fl.z;
                nodes.push_back(out_nd);
                kids.push_back(out_nd.id);
            }
            RefBasinNode merge;
            merge.id = static_cast<int>(nodes.size());
            merge.is_leaf = false;
            merge.is_open = is_open;
            merge.level = fl.z;
            merge.min_height = std::isfinite(mn_h) ? mn_h : fl.z;
            merge.children = kids;
            nodes.push_back(merge);
            for (int cid : kids) {
                nodes[cid].parent = merge.id;
                nodes[cid].spill_level = fl.z;
            }
            int root = lower_roots[0];
            uf[fid] = root;
            for (size_t i = 1; i < lower_roots.size(); ++i) uf[lower_roots[i]] = root;
            comp_node[root] = merge.id;
            for (int u : fl.members) v_owner[u] = merge.id;
        }
    }

    // DFS intervals
    int dfs_timer = 0;
    for (int i = 0; i < static_cast<int>(nodes.size()); ++i) {
        if (nodes[i].parent >= 0) continue;
        std::vector<std::pair<int, int>> st{{i, -1}};
        while (!st.empty()) {
            auto [nid, ci] = st.back();
            st.pop_back();
            if (ci < 0) nodes[nid].dfs_in = dfs_timer++;
            if (ci + 1 < static_cast<int>(nodes[nid].children.size())) {
                st.push_back({nid, ci + 1});
                st.push_back({nodes[nid].children[ci + 1], -1});
            } else {
                nodes[nid].dfs_out = dfs_timer;
            }
        }
    }

    // Group triangles by DFS index of owner of lowest vertex
    struct TriInfo {
        long double area;
        long double z1, z2, z3;
    };
    std::vector<std::vector<TriInfo>> tris_by_dfs(nodes.size());
    for (int tid = 0; tid < nt; ++tid) {
        const Tri& t = M.F[tid];
        long double area = 0.5L * std::fabs(orient2d_ld(
            {M.V[t.a].x, M.V[t.a].y}, {M.V[t.b].x, M.V[t.b].y}, {M.V[t.c].x, M.V[t.c].y}));
        if (!(area > 0.0L)) continue;
        int vs[3] = {t.a, t.b, t.c};
        if (M.V[vs[1]].z < M.V[vs[0]].z) std::swap(vs[0], vs[1]);
        if (M.V[vs[2]].z < M.V[vs[1]].z) std::swap(vs[1], vs[2]);
        if (M.V[vs[1]].z < M.V[vs[0]].z) std::swap(vs[0], vs[1]);
        int ow = v_owner[vs[0]];
        if (ow >= 0) {
            tris_by_dfs[nodes[ow].dfs_in].push_back({
                area, M.V[vs[0]].z, M.V[vs[1]].z, M.V[vs[2]].z
            });
        }
    }

    // Integrate every closed depression node in 80-bit long double
    for (const auto& nd : nodes) {
        if (nd.is_outside || nd.is_open || !std::isfinite(nd.spill_level)) continue;
        double depth = nd.spill_level - nd.min_height;
        if (!(depth > 0.0)) continue;
        long double h_spill = static_cast<long double>(nd.spill_level);
        // (the level that the library is asked for, rounded as there: level ground can lie at exactly this height)
        long double h_half = static_cast<long double>(0.5 * (nd.min_height + nd.spill_level));
        long double cap = 0.0L, asp = 0.0L, vh = 0.0L, ah = 0.0L;
        for (int g = nd.dfs_in; g < nd.dfs_out; ++g) {
            for (const auto& ti : tris_by_dfs[g]) {
                if (ti.z1 < h_spill) {
                    cap += clipped_tri_volume_ld(ti.area, ti.z1, ti.z2, ti.z3, h_spill);
                    asp += clipped_tri_area_ld(ti.area, ti.z1, ti.z2, ti.z3, h_spill);
                }
                if (ti.z1 < h_half) {
                    vh += clipped_tri_volume_ld(ti.area, ti.z1, ti.z2, ti.z3, h_half);
                    ah += clipped_tri_area_ld(ti.area, ti.z1, ti.z2, ti.z3, h_half);
                }
            }
        }
        RefClosedBasinSummary s;
        s.is_leaf = nd.is_leaf;
        s.min_height = nd.min_height;
        s.level = nd.level;
        s.spill_level = nd.spill_level;
        s.depth = depth;
        s.capacity = static_cast<double>(cap);
        s.area_spill = static_cast<double>(asp);
        s.vol_half = static_cast<double>(vh);
        s.area_half = static_cast<double>(ah);
        if (nd.is_leaf) {
            res.closed_leaf_count++;
            res.total_closed_leaf_capacity += s.capacity;
        }
        res.closed_nodes.push_back(s);
    }

    return res;
}

// ============================================================================
// Independent Slope Design Judge & Ordered-Surface Cone-Envelope Oracle
// ============================================================================
struct SlopeOrder {
    int direction = -1; // 0=Cut, 1=Fill, 2=Auto
    bool closed = false;
    int side = -1;      // 0=Outside, 1=Inside, 2=Left, 3=Right
    double slope_ratio = 0.0;
    double tolerance = 0.0;
    std::vector<Vec3> pts; // translated into local frame -(ox, oy)
};

static bool parse_slope_spec_json(const std::string& path, double ox, double oy, SlopeOrder& out, std::string& err) {
    std::ifstream ifs(path);
    if (!ifs) { err = "cannot open spec json"; return false; }
    std::string s((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());

    auto find_key = [&](const char* key) -> size_t {
        std::string pat = std::string("\"") + key + "\"";
        size_t pos = s.find(pat);
        if (pos == std::string::npos) return std::string::npos;
        pos = s.find(':', pos + pat.size());
        if (pos == std::string::npos) return std::string::npos;
        ++pos;
        while (pos < s.size() && (s[pos] == ' ' || s[pos] == '\t' || s[pos] == '\r' || s[pos] == '\n')) ++pos;
        return pos;
    };
    auto read_str = [&](const char* key, std::string& val) -> bool {
        size_t p = find_key(key);
        if (p == std::string::npos || p >= s.size() || s[p] != '"') return false;
        size_t q = s.find('"', p + 1);
        if (q == std::string::npos) return false;
        val = s.substr(p + 1, q - p - 1);
        return true;
    };
    auto read_bool = [&](const char* key, bool& val) -> bool {
        size_t p = find_key(key);
        if (p == std::string::npos) return false;
        if (s.compare(p, 4, "true") == 0) { val = true; return true; }
        if (s.compare(p, 5, "false") == 0) { val = false; return true; }
        return false;
    };
    auto read_num = [&](const char* key, double& val) -> bool {
        size_t p = find_key(key);
        if (p == std::string::npos) return false;
        char* end = nullptr;
        val = std::strtod(s.c_str() + p, &end);
        return end != s.c_str() + p && std::isfinite(val);
    };

    std::string dir_s, side_s;
    if (!read_str("direction", dir_s) || !read_bool("closed", out.closed) ||
        !read_str("side", side_s) || !read_num("slope_ratio", out.slope_ratio) ||
        !read_num("tolerance", out.tolerance) || !(out.slope_ratio > 0.0) || !(out.tolerance >= 0.0)) {
        err = "missing or invalid scalar fields in spec json";
        return false;
    }
    if (dir_s == "Cut") out.direction = 0;
    else if (dir_s == "Fill") out.direction = 1;
    else if (dir_s == "Auto") out.direction = 2;
    else { err = "unknown direction"; return false; }

    if (side_s == "Outside") out.side = 0;
    else if (side_s == "Inside") out.side = 1;
    else if (side_s == "Left") out.side = 2;
    else if (side_s == "Right") out.side = 3;
    else { err = "unknown side"; return false; }

    size_t p = find_key("points");
    if (p == std::string::npos || p >= s.size() || s[p] != '[') { err = "missing points array"; return false; }
    ++p;
    out.pts.clear();
    while (p < s.size()) {
        while (p < s.size() && (s[p] == ' ' || s[p] == '\t' || s[p] == '\r' || s[p] == '\n' || s[p] == ',')) ++p;
        if (p >= s.size() || s[p] == ']') break;
        if (s[p] != '[') { err = "expected point '['"; return false; }
        ++p;
        double coords[3] = {0, 0, 0};
        for (int k = 0; k < 3; ++k) {
            while (p < s.size() && (s[p] == ' ' || s[p] == '\t' || s[p] == '\r' || s[p] == '\n' || s[p] == ',')) ++p;
            char* end = nullptr;
            coords[k] = std::strtod(s.c_str() + p, &end);
            if (end == s.c_str() + p || !std::isfinite(coords[k])) { err = "bad point coordinate"; return false; }
            p = static_cast<size_t>(end - s.c_str());
        }
        while (p < s.size() && s[p] != ']') ++p;
        if (p >= s.size()) { err = "unterminated point"; return false; }
        ++p;
        out.pts.push_back({coords[0] - ox, coords[1] - oy, coords[2]});
    }
    if ((out.closed && out.pts.size() < 3) || (!out.closed && out.pts.size() < 2)) {
        err = "too few toe points";
        return false;
    }
    return true;
}

static bool point_in_poly2d(double x, double y, const std::vector<Vec2L>& poly) {
    bool inside = false;
    size_t n = poly.size();
    long double px = x, py = y;
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        long double xi = poly[i].x, yi = poly[i].y;
        long double xj = poly[j].x, yj = poly[j].y;
        bool intersect = ((yi > py) != (yj > py)) &&
                         (px < (xj - xi) * (py - yi) / (yj - yi) + xi);
        if (intersect) inside = !inside;
    }
    return inside;
}

struct OrderedSurfaceResult {
    double oracle_cut_vol = 0.0;
    double oracle_fill_vol = 0.0;
    bool oracle_reaches_boundary = false;
    double oracle_max_z_err = 0.0;
    double oracle_p99_z_err = 0.0;
    double oracle_mean_z_err = 0.0;
    double oracle_l1_vol_diff = 0.0;
    double oracle_wrong_side_vol = 0.0;
    double oracle_undecided_vol = 0.0;    // of the hollows and rises that a neck or ridge too narrow for the grid joins or parts
    double oracle_undecided_z = 0.0;      // the largest height among them
    int oracle_active_cells = 0;
};

static OrderedSurfaceResult ordered_surface_on_grid(
    const TriBvh2D& terr_bvh,
    const Box2& terr_box,
    const SlopeOrder& order,
    const TriBvh2D* comp_bvh,
    double finer
) {
    OrderedSurfaceResult res;
    double W = terr_box.x1 - terr_box.x0;
    double H = terr_box.y1 - terr_box.y0;
    if (!(W > 0.0) || !(H > 0.0)) return res;

    // Fine regular cell-center grid (0.25 m on 80x80 m patches -> 320x320 = 102,400 cells)
    double h = std::min(0.25, std::min(W, H) / 160.0) / finer;
    int nx = std::max(8, static_cast<int>(std::llround(W / h)));
    int ny = std::max(8, static_cast<int>(std::llround(H / h)));
    double hx = W / nx;
    double hy = H / ny;
    double cell_area = hx * hy;
    double h_diag = std::hypot(hx, hy);

    // Build toe segment cache
    struct SegInfo {
        Vec3 a, b;
        double len, tx, ty, nx_l, ny_l, grade;
    };
    int n_pts = static_cast<int>(order.pts.size());
    int n_segs = order.closed ? n_pts : (n_pts - 1);
    std::vector<SegInfo> segs;
    segs.reserve(n_segs);
    for (int k = 0; k < n_segs; ++k) {
        const Vec3& a = order.pts[k];
        const Vec3& b = order.pts[(k + 1) % n_pts];
        double dx = b.x - a.x, dy = b.y - a.y;
        double L = std::hypot(dx, dy);
        if (!(L > 0.0)) continue;
        double tx = dx / L, ty = dy / L;
        segs.push_back({a, b, L, tx, ty, -ty, tx, (b.z - a.z) / L});
    }
    if (segs.empty()) return res;

    // Build ordered-side 2D polygon
    std::vector<Vec2L> side_poly;
    bool invert_poly = false;
    bool use_open_ext_poly = false;
    if (order.closed) {
        side_poly.reserve(n_pts);
        for (const auto& p : order.pts) side_poly.push_back({p.x, p.y});
        invert_poly = (order.side == 0); // Outside => !in_poly; Inside => in_poly
    } else {
        double side_sgn = (order.side == 2) ? 1.0 : -1.0; // Left=+1, Right=-1
        double M = 10.0 * std::hypot(W, H);
        Vec2L p0{segs.front().a.x, segs.front().a.y};
        Vec2L pm{segs.back().b.x, segs.back().b.y};
        Vec2L q0{p0.x + M * side_sgn * segs.front().nx_l, p0.y + M * side_sgn * segs.front().ny_l};
        Vec2L qm{pm.x + M * side_sgn * segs.back().nx_l, pm.y + M * side_sgn * segs.back().ny_l};
        // Check that extension rays do not cross each other
        long double o1 = orient2d_ld(p0, q0, pm);
        long double o2 = orient2d_ld(p0, q0, qm);
        if ((o1 > 0.0L && o2 > 0.0L) || (o1 < 0.0L && o2 < 0.0L)) {
            use_open_ext_poly = true;
            side_poly.reserve(n_pts + 2);
            for (const auto& p : order.pts) side_poly.push_back({p.x, p.y});
            side_poly.push_back(qm);
            side_poly.push_back(q0);
        }
    }

    const double s_slope = 1.0 / order.slope_ratio;
    const size_t N = static_cast<size_t>(nx) * static_cast<size_t>(ny);
    std::vector<double> z_terr(N, 0.0);
    std::vector<double> z_cut(N, 1e300);
    std::vector<double> z_fill(N, -1e300);
    std::vector<double> d_toe(N, 1e300);
    std::vector<char> on_side(N, 0);
    std::vector<char> cut_cand(N, 0);
    std::vector<char> fill_cand(N, 0);

    // Exact cone-envelope distance and S_cut / S_fill over all toe segments
    auto cone = [&](double x, double y, double& best_d, double& best_cut, double& best_fill) {
        best_d = 1e300;
        best_cut = 1e300;
        best_fill = -1e300;
        for (const auto& sg : segs) {
            double dx = x - sg.a.x, dy = y - sg.a.y;
            double at = dx * sg.tx + dy * sg.ty;
            double an = std::fabs(dx * sg.nx_l + dy * sg.ny_l);
            double u_cl = std::max(0.0, std::min(sg.len, at));
            double d_seg = std::hypot(at - u_cl, an);
            if (d_seg < best_d) best_d = d_seg;

            double g = sg.grade;
            if (std::fabs(g) < s_slope) {
                double denom = std::sqrt(std::max(0.0, s_slope * s_slope - g * g));
                double shift = (denom > 0.0) ? ((g / denom) * an) : 0.0;
                double uc = std::max(0.0, std::min(sg.len, at - shift));
                double uf = std::max(0.0, std::min(sg.len, at + shift));
                double zc_k = sg.a.z + g * uc + s_slope * std::hypot(at - uc, an);
                double zf_k = sg.a.z + g * uf - s_slope * std::hypot(at - uf, an);
                if (zc_k < best_cut) best_cut = zc_k;
                if (zf_k > best_fill) best_fill = zf_k;
            } else {
                double z0 = sg.a.z + s_slope * std::hypot(dx, dy);
                double z1 = sg.b.z + s_slope * std::hypot(x - sg.b.x, y - sg.b.y);
                best_cut = std::min(best_cut, std::min(z0, z1));
                double f0 = sg.a.z - s_slope * std::hypot(dx, dy);
                double f1 = sg.b.z - s_slope * std::hypot(x - sg.b.x, y - sg.b.y);
                best_fill = std::max(best_fill, std::max(f0, f1));
            }
        }
    };

    for (int j = 0; j < ny; ++j) {
        double y = terr_box.y0 + (j + 0.5) * hy;
        for (int i = 0; i < nx; ++i) {
            double x = terr_box.x0 + (i + 0.5) * hx;
            size_t idx = static_cast<size_t>(j) * nx + i;
            double zt = 0.0;
            if (!terr_bvh.eval_z(x, y, zt)) continue;
            z_terr[idx] = zt;

            // Ordered-side test
            bool in_side = false;
            if (order.closed) {
                bool ip = point_in_poly2d(x, y, side_poly);
                in_side = invert_poly ? !ip : ip;
            } else if (use_open_ext_poly) {
                in_side = point_in_poly2d(x, y, side_poly);
            } else {
                // Fallback for converging open end-rays: nearest segment side test + end-ray clip
                double side_sgn = (order.side == 2) ? 1.0 : -1.0;
                double best_d2 = 1e300;
                int best_k = 0;
                double best_u = 0.0;
                for (int k = 0; k < static_cast<int>(segs.size()); ++k) {
                    const auto& sg = segs[k];
                    double dx = x - sg.a.x, dy = y - sg.a.y;
                    double u = std::max(0.0, std::min(sg.len, dx * sg.tx + dy * sg.ty));
                    double px = sg.a.x + u * sg.tx, py = sg.a.y + u * sg.ty;
                    double d2 = (x - px) * (x - px) + (y - py) * (y - py);
                    if (d2 < best_d2) { best_d2 = d2; best_k = k; best_u = u; }
                }
                const auto& sg = segs[best_k];
                double dx = x - sg.a.x, dy = y - sg.a.y;
                double proj_n = side_sgn * (dx * sg.nx_l + dy * sg.ny_l);
                bool behind_start = (best_k == 0 && best_u == 0.0 && (dx * sg.tx + dy * sg.ty) < 0.0);
                bool beyond_end = (best_k == static_cast<int>(segs.size()) - 1 && best_u == sg.len &&
                                   ((x - sg.b.x) * sg.tx + (y - sg.b.y) * sg.ty) > 0.0);
                in_side = (!behind_start && !beyond_end && proj_n >= 0.0);
            }
            on_side[idx] = in_side ? 1 : 0;

            double best_d, best_cut, best_fill;
            cone(x, y, best_d, best_cut, best_fill);
            d_toe[idx] = best_d;
            z_cut[idx] = best_cut;
            z_fill[idx] = best_fill;

            if (in_side) {
                if ((order.direction == 0 || order.direction == 2) && best_cut < zt) cut_cand[idx] = 1;
                if ((order.direction == 1 || order.direction == 2) && best_fill > zt) fill_cand[idx] = 1;
            }
        }
    }

    // Is the slope beyond the terrain all the way between two neighbouring cell centers? 15 points between them, only where one of the two is
    // shallow: between two deep cells a ridge would have to rise 4:1 against the slope
    auto open_between = [&](int i0, int j0, int i1, int j1, bool cut) {
        double xa = terr_box.x0 + (i0 + 0.5) * hx, ya = terr_box.y0 + (j0 + 0.5) * hy;
        double xb = terr_box.x0 + (i1 + 0.5) * hx, yb = terr_box.y0 + (j1 + 0.5) * hy;
        size_t a = static_cast<size_t>(j0) * nx + i0, b = static_cast<size_t>(j1) * nx + i1;
        double da = cut ? z_terr[a] - z_cut[a] : z_fill[a] - z_terr[a], db = cut ? z_terr[b] - z_cut[b] : z_fill[b] - z_terr[b];
        if (std::min(da, db) > 4.0 * std::hypot(xb - xa, yb - ya)) return true;
        for (int k = 1; k < 16; ++k) {
            double u = k / 16.0, x = xa + u * (xb - xa), y = ya + u * (yb - ya), zt = 0.0, d, zc, zf;
            if (!terr_bvh.eval_z(x, y, zt)) continue;
            cone(x, y, d, zc, zf);
            if (cut ? !(zc < zt) : !(zf > zt)) return false;
        }
        return true;
    };

    // Flood-fill (8-connected BFS) from active cells adjacent to the toe
    auto bfs_from_toe = [&](const std::vector<char>& cand, std::vector<char>& reached, bool cut, bool strict) {
        reached.assign(N, 0);
        std::vector<int> q;
        q.reserve(1024);
        double seed_dist = 1.6 * h_diag;
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                size_t idx = static_cast<size_t>(j) * nx + i;
                if (cand[idx] && d_toe[idx] <= seed_dist) {
                    reached[idx] = 1;
                    q.push_back(static_cast<int>(idx));
                }
            }
        }
        static const int DI[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
        static const int DJ[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
        for (size_t head = 0; head < q.size(); ++head) {
            int cur = q[head];
            int ci = cur % nx;
            int cj = cur / nx;
            if (strict && (ci == 0 || ci == nx - 1 || cj == 0 || cj == ny - 1)) {
                res.oracle_reaches_boundary = true;
            }
            for (int d = 0; d < 8; ++d) {
                int ni = ci + DI[d], nj = cj + DJ[d];
                if (ni < 0 || ni >= nx || nj < 0 || nj >= ny) continue;
                size_t nidx = static_cast<size_t>(nj) * nx + ni;
                if (cand[nidx] && !reached[nidx] && (!strict || open_between(ci, cj, ni, nj, cut))) {
                    reached[nidx] = 1;
                    q.push_back(static_cast<int>(nidx));
                }
            }
        }
    };

    // Twice: over steps that are open all the way, and over all steps between neighbours. The second also joins what a ridge narrower than a
    // cell parts, the first also parts what a neck narrower than a cell joins. Where the two differ, both heights are right
    std::vector<char> in_cut, in_fill, maybe_cut, maybe_fill;
    bfs_from_toe(cut_cand, in_cut, true, true);
    bfs_from_toe(fill_cand, in_fill, false, true);
    bfs_from_toe(cut_cand, maybe_cut, true, false);
    bfs_from_toe(fill_cand, maybe_fill, false, false);

    long double o_cut = 0.0L, o_fill = 0.0L, l1_diff = 0.0L, ws_vol = 0.0L;
    std::vector<double> active_errs;
    if (comp_bvh) active_errs.reserve(4096);
    double max_err = 0.0;
    long double sum_active_err = 0.0L;

    for (int j = 0; j < ny; ++j) {
        double y = terr_box.y0 + (j + 0.5) * hy;
        for (int i = 0; i < nx; ++i) {
            double x = terr_box.x0 + (i + 0.5) * hx;
            size_t idx = static_cast<size_t>(j) * nx + i;
            double zt = z_terr[idx];
            double z_exp = zt;
            if (in_cut[idx]) {
                z_exp = z_cut[idx];
                o_cut += static_cast<long double>(zt - z_exp) * cell_area;
            } else if (in_fill[idx]) {
                z_exp = z_fill[idx];
                o_fill += static_cast<long double>(z_exp - zt) * cell_area;
            }
            double z_other = z_exp;
            if (maybe_cut[idx] && !in_cut[idx]) z_other = z_cut[idx];
            if (maybe_fill[idx] && !in_fill[idx]) z_other = z_fill[idx];
            res.oracle_undecided_vol += std::fabs(z_other - z_exp) * cell_area;
            res.oracle_undecided_z = std::max(res.oracle_undecided_z, std::fabs(z_other - z_exp));
            if (comp_bvh) {
                double zc = zt;
                if (comp_bvh->eval_z(x, y, zc)) {
                    double err_z = std::min(std::fabs(zc - z_exp), std::fabs(zc - z_other));
                    l1_diff += static_cast<long double>(err_z) * cell_area;
                    if (!on_side[idx]) {
                        ws_vol += static_cast<long double>(std::fabs(zc - zt)) * cell_area;
                    }
                    if (d_toe[idx] > 0.02) {
                        if (err_z > max_err) max_err = err_z;
                        if (in_cut[idx] || in_fill[idx] || std::fabs(zc - zt) > 1e-4) {
                            active_errs.push_back(err_z);
                            sum_active_err += err_z;
                        }
                    }
                }
            }
        }
    }

    res.oracle_cut_vol = static_cast<double>(o_cut);
    res.oracle_fill_vol = static_cast<double>(o_fill);
    res.oracle_l1_vol_diff = static_cast<double>(l1_diff);
    res.oracle_wrong_side_vol = static_cast<double>(ws_vol);
    res.oracle_max_z_err = max_err;
    res.oracle_active_cells = static_cast<int>(active_errs.size());
    if (!active_errs.empty()) {
        res.oracle_mean_z_err = static_cast<double>(sum_active_err / active_errs.size());
        std::sort(active_errs.begin(), active_errs.end());
        size_t p99_idx = static_cast<size_t>(0.99 * static_cast<double>(active_errs.size() - 1));
        res.oracle_p99_z_err = active_errs[p99_idx];
    }
    return res;
}

// Whether a narrow ridge parts a hollow from the slope, or a narrow neck joins it, needs a finer grid: taken where a height difference above
// Tolerance depends on it, and to confirm that a slope reaches the boundary
static OrderedSurfaceResult evaluate_ordered_surface(
    const TriBvh2D& terr_bvh,
    const Box2& terr_box,
    const SlopeOrder& order,
    const TriBvh2D* comp_bvh
) {
    OrderedSurfaceResult res = ordered_surface_on_grid(terr_bvh, terr_box, order, comp_bvh, 1.0);
    if (comp_bvh) {
        if (std::max(res.oracle_max_z_err, res.oracle_undecided_z) > order.tolerance) res = ordered_surface_on_grid(terr_bvh, terr_box, order, comp_bvh, 5.0);
    } else if (res.oracle_reaches_boundary) {
        res = ordered_surface_on_grid(terr_bvh, terr_box, order, comp_bvh, 2.5);
    }
    return res;
}

static int run_check_daylight(const std::string& tin_path,
                              const std::string& spec_path,
                              double ox, double oy) {
    TinMesh Terr;
    SlopeOrder order;
    std::string err;
    if (!read_g3tb(tin_path, Terr, err)) { std::fprintf(stderr, "tin read: %s\n", err.c_str()); return 3; }
    if (!parse_slope_spec_json(spec_path, ox, oy, order, err)) { std::fprintf(stderr, "spec read: %s\n", err.c_str()); return 3; }
    for (auto& v : Terr.V) { v.x -= ox; v.y -= oy; }
    TriBvh2D terr_bvh;
    terr_bvh.build(Terr);
    Box2 terr_box = Box2::empty();
    for (const auto& t : Terr.F) {
        terr_box.expand(Terr.V[t.a].x, Terr.V[t.a].y);
        terr_box.expand(Terr.V[t.b].x, Terr.V[t.b].y);
        terr_box.expand(Terr.V[t.c].x, Terr.V[t.c].y);
    }
    OrderedSurfaceResult osr = evaluate_ordered_surface(terr_bvh, terr_box, order, nullptr);
    std::printf("{");
    std::printf("\"oracle_reaches_boundary\":%s,", osr.oracle_reaches_boundary ? "true" : "false");
    print_double_json("oracle_cut_vol", osr.oracle_cut_vol, true);
    print_double_json("oracle_fill_vol", osr.oracle_fill_vol, false);
    std::printf("}\n");
    return 0;
}

static int run_slope_judge(const std::string& tin_path,
                           const std::string& spec_path,
                           const std::string& region_path,
                           const std::string& comp_path,
                           const std::string& catch_path,
                           double ox, double oy) {
    TinMesh Terr, Reg, Comp;
    SlopeOrder order;
    std::vector<CatchLineRaw> catches;
    std::string err;
    if (!read_g3tb(tin_path, Terr, err)) { std::fprintf(stderr, "tin read: %s\n", err.c_str()); return 3; }
    if (!parse_slope_spec_json(spec_path, ox, oy, order, err)) { std::fprintf(stderr, "spec read: %s\n", err.c_str()); return 3; }
    if (!read_g3tb(region_path, Reg, err)) { std::fprintf(stderr, "region read: %s\n", err.c_str()); return 3; }
    if (!read_g3tb(comp_path, Comp, err)) { std::fprintf(stderr, "comp read: %s\n", err.c_str()); return 3; }
    if (!read_catch_bin(catch_path, catches, err)) { std::fprintf(stderr, "catch read: %s\n", err.c_str()); return 3; }

    // Translate terrain into the outputs' frame (local origin -(ox, oy))
    for (auto& v : Terr.V) {
        v.x -= ox;
        v.y -= oy;
    }

    auto check_mesh_basic = [](const TinMesh& M, bool& all_fin, bool& valid_idx, int& dup_v) {
        all_fin = true; valid_idx = true; dup_v = 0;
        int nv = static_cast<int>(M.V.size());
        for (const auto& p : M.V) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) all_fin = false;
        }
        for (const auto& t : M.F) {
            if (t.a < 0 || t.a >= nv || t.b < 0 || t.b >= nv || t.c < 0 || t.c >= nv) valid_idx = false;
            else if (t.a == t.b || t.b == t.c || t.c == t.a) dup_v++;
        }
    };

    bool terr_fin = true, terr_idx = true;
    int terr_dup_v = 0;
    check_mesh_basic(Terr, terr_fin, terr_idx, terr_dup_v);
    if (!terr_fin || !terr_idx || terr_dup_v > 0 || Terr.F.empty()) {
        std::fprintf(stderr, "invalid input terrain mesh (fin=%d idx=%d dup=%d tris=%zu)\n",
                     terr_fin ? 1 : 0, terr_idx ? 1 : 0, terr_dup_v, Terr.F.size());
        return 3;
    }

    bool reg_fin = true, reg_idx = true, comp_fin = true, comp_idx = true;
    int reg_dup_v = 0, comp_dup_v = 0;
    check_mesh_basic(Reg, reg_fin, reg_idx, reg_dup_v);
    check_mesh_basic(Comp, comp_fin, comp_idx, comp_dup_v);

    // 1. Slope angle check on SlopeRegion using exact 80-bit normal gradient (registered limit 1 + 1e-6)
    long double spec_s = 1.0L / static_cast<long double>(order.slope_ratio);
    int inverted_slope_tris = 0;
    int steep_slope_tris = 0;
    long double max_slope_ratio_vs_spec = 0.0L;
    if (reg_fin && reg_idx && reg_dup_v == 0) {
        for (const auto& t : Reg.F) {
            const Vec3& a = Reg.V[t.a];
            const Vec3& b = Reg.V[t.b];
            const Vec3& c = Reg.V[t.c];
            long double ux = static_cast<long double>(b.x) - a.x;
            long double uy = static_cast<long double>(b.y) - a.y;
            long double uz = static_cast<long double>(b.z) - a.z;
            long double vx = static_cast<long double>(c.x) - a.x;
            long double vy = static_cast<long double>(c.y) - a.y;
            long double vz = static_cast<long double>(c.z) - a.z;
            long double nx = uy * vz - uz * vy;
            long double ny = uz * vx - ux * vz;
            long double nz = ux * vy - uy * vx;
            if (nz <= 0.0L) {
                inverted_slope_tris++;
                continue;
            }
            long double s_tri = std::hypot(nx, ny) / nz;
            long double ratio = s_tri / spec_s;
            if (!std::isfinite(ratio)) {
                steep_slope_tris++;
                continue;
            }
            if (ratio > max_slope_ratio_vs_spec) max_slope_ratio_vs_spec = ratio;
            if (ratio > 1.0L + 1e-6L) steep_slope_tris++;
        }
    }

    // 2. Terrain 2D BVH, registered toe support check on SlopeRegion, and catch-line-on-terrain check
    TriBvh2D terr_bvh;
    terr_bvh.build(Terr);
    long double terr_area2d = 0.0L;
    Box2 terr_box = Box2::empty();
    for (const auto& t : Terr.F) {
        terr_area2d += 0.5L * std::fabs(orient2d_ld(
            {Terr.V[t.a].x, Terr.V[t.a].y}, {Terr.V[t.b].x, Terr.V[t.b].y}, {Terr.V[t.c].x, Terr.V[t.c].y}));
        terr_box.expand(Terr.V[t.a].x, Terr.V[t.a].y);
        terr_box.expand(Terr.V[t.b].x, Terr.V[t.b].y);
        terr_box.expand(Terr.V[t.c].x, Terr.V[t.c].y);
    }

    int active_toe_samples = 0;
    int toe_missing_on_region = 0;
    double max_toe_region_err = 0.0;
    {
        TriBvh2D reg_bvh;
        if (reg_fin && reg_idx && reg_dup_v == 0 && !Reg.F.empty()) {
            reg_bvh.build(Reg);
        }
        int n_pts = static_cast<int>(order.pts.size());
        int n_segs = order.closed ? n_pts : (n_pts - 1);
        std::vector<Vec3> toe_samples;
        toe_samples.reserve(n_pts + 3 * n_segs);
        for (int k = 0; k < n_pts; ++k) toe_samples.push_back(order.pts[k]);
        for (int k = 0; k < n_segs; ++k) {
            const Vec3& a = order.pts[k];
            const Vec3& b = order.pts[(k + 1) % n_pts];
            for (int m = 1; m <= 3; ++m) {
                double u = 0.25 * m;
                toe_samples.push_back({a.x + u * (b.x - a.x), a.y + u * (b.y - a.y), a.z + u * (b.z - a.z)});
            }
        }
        for (const auto& p : toe_samples) {
            double zt = 0.0;
            if (!terr_bvh.eval_z(p.x, p.y, zt)) continue;
            bool is_active = false;
            if (order.direction == 0) is_active = (p.z < zt - 1e-3);
            else if (order.direction == 1) is_active = (p.z > zt + 1e-3);
            else is_active = (std::fabs(p.z - zt) > 1e-3);
            if (!is_active) continue;
            active_toe_samples++;
            double zr = 0.0;
            if (reg_bvh.nodes.empty() || !reg_bvh.eval_z_near_boundary(p.x, p.y, 1e-2, zr)) {
                toe_missing_on_region++;
            } else {
                double ez = std::fabs(zr - p.z);
                if (ez > max_toe_region_err) max_toe_region_err = ez;
            }
        }
    }

    int n_catch_pts = 0;
    int catch_nonfinite = 0;
    int catch_off_footprint = 0;
    double max_catch_terrain_err = 0.0;
    for (const auto& cl : catches) {
        for (const auto& p : cl.pts) {
            n_catch_pts++;
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
                catch_nonfinite++;
                continue;
            }
            double zt = 0.0;
            if (!terr_bvh.eval_z(p.x, p.y, zt)) {
                catch_off_footprint++;
            } else {
                double err_z = std::fabs(p.z - zt);
                if (err_z > max_catch_terrain_err) max_catch_terrain_err = err_z;
            }
        }
    }

    // 3. Composite height-field validity + zero-XY-overlap + exact 2D overlay volume + ordered-surface oracle
    int inverted_comp_tris = 0;
    int xy_overlap_pairs = 0;
    long double comp_area2d = 0.0L;
    Box2 comp_box = Box2::empty();
    long double ref_fill_vol = 0.0L, ref_cut_vol = 0.0L;
    long double ref_fill_area = 0.0L, ref_cut_area = 0.0L;
    long double overlay_area2d = 0.0L;
    OrderedSurfaceResult osr;

    if (comp_fin && comp_idx && comp_dup_v == 0) {
        int nct = static_cast<int>(Comp.F.size());
        for (const auto& t : Comp.F) {
            long double a2 = 0.5L * orient2d_ld(
                {Comp.V[t.a].x, Comp.V[t.a].y}, {Comp.V[t.b].x, Comp.V[t.b].y}, {Comp.V[t.c].x, Comp.V[t.c].y});
            if (a2 <= 0.0L) inverted_comp_tris++;
            else comp_area2d += a2;
            comp_box.expand(Comp.V[t.a].x, Comp.V[t.a].y);
            comp_box.expand(Comp.V[t.b].x, Comp.V[t.b].y);
            comp_box.expand(Comp.V[t.c].x, Comp.V[t.c].y);
        }

        // 2D self-overlap check on Composite via exact 2D polygon intersection area > eps
        TriBvh2D comp_bvh;
        comp_bvh.build(Comp);
        long double ov_eps = 1e-10L * std::max(1.0L, terr_area2d / std::max(1, nct));
        for (int i = 0; i < nct; ++i) {
            const Tri& ti = Comp.F[i];
            Vec2L ai[3] = {{Comp.V[ti.a].x, Comp.V[ti.a].y}, {Comp.V[ti.b].x, Comp.V[ti.b].y}, {Comp.V[ti.c].x, Comp.V[ti.c].y}};
            if (orient2d_ld(ai[0], ai[1], ai[2]) <= 0.0L) continue;
            comp_bvh.query_box(comp_bvh.tboxes[i], 0.0, [&](int j) {
                if (j <= i) return;
                const Tri& tj = Comp.F[j];
                Vec2L aj[3] = {{Comp.V[tj.a].x, Comp.V[tj.a].y}, {Comp.V[tj.b].x, Comp.V[tj.b].y}, {Comp.V[tj.c].x, Comp.V[tj.c].y}};
                if (orient2d_ld(aj[0], aj[1], aj[2]) <= 0.0L) return;
                auto inter = intersect_ccw_tris_2d(ai, aj);
                if (poly2d_area(inter) > ov_eps) xy_overlap_pairs++;
            });
        }

        // Exact 2D Sutherland-Hodgman overlay integration between Composite and Terrain
        for (int i = 0; i < nct; ++i) {
            const Tri& tc = Comp.F[i];
            const Vec3& c0 = Comp.V[tc.a];
            const Vec3& c1 = Comp.V[tc.b];
            const Vec3& c2 = Comp.V[tc.c];
            Vec2L ac[3] = {{c0.x, c0.y}, {c1.x, c1.y}, {c2.x, c2.y}};
            if (orient2d_ld(ac[0], ac[1], ac[2]) <= 0.0L) continue;
            terr_bvh.query_box(comp_bvh.tboxes[i], 1e-12, [&](int j) {
                const Tri& tt = Terr.F[j];
                const Vec3& t0 = Terr.V[tt.a];
                const Vec3& t1 = Terr.V[tt.b];
                const Vec3& t2 = Terr.V[tt.c];
                Vec2L at[3] = {{t0.x, t0.y}, {t1.x, t1.y}, {t2.x, t2.y}};
                long double area2_t = orient2d_ld(at[0], at[1], at[2]);
                if (std::fabs(area2_t) <= 1e-24L) return;
                if (area2_t < 0.0L) std::swap(at[1], at[2]);
                auto inter = intersect_ccw_tris_2d(ac, at);
                long double parea = poly2d_area(inter);
                if (parea <= 1e-16L) return;
                overlay_area2d += parea;
                std::vector<PolyPt> pts;
                pts.reserve(inter.size());
                for (const auto& q : inter) {
                    long double zc = eval_tri_z_ld(c0, c1, c2, q.x, q.y);
                    long double zt = eval_tri_z_ld(t0, t1, t2, q.x, q.y);
                    pts.push_back({q.x, q.y, zc - zt});
                }
                split_and_integrate_linear(pts, ref_fill_vol, ref_cut_vol, ref_fill_area, ref_cut_area);
            });
        }

        // Independent ordered-surface height & volume comparison against Comp
        osr = evaluate_ordered_surface(terr_bvh, terr_box, order, &comp_bvh);
    } else {
        osr = evaluate_ordered_surface(terr_bvh, terr_box, order, nullptr);
    }

    // 4. SlopeRegion vs Composite height check at every vertex and every triangle midpoint (limit 1e-6 m)
    int reg_comp_missing = 0;
    double max_reg_comp_z_err = 0.0;
    if (reg_fin && reg_idx && reg_dup_v == 0 && !Reg.F.empty() &&
        comp_fin && comp_idx && comp_dup_v == 0 && !Comp.F.empty()) {
        TriBvh2D comp_bvh_reg;
        comp_bvh_reg.build(Comp);
        auto eval_comp_vert = [&](const Vec3& p, double& zc) -> bool {
            if (comp_bvh_reg.eval_z_closest(p.x, p.y, p.z, zc)) return true;
            return comp_bvh_reg.eval_z_near_boundary(p.x, p.y, 1e-6, zc);
        };
        auto eval_comp_mid = [&](double x, double y, double& zc) -> bool {
            if (comp_bvh_reg.eval_z(x, y, zc)) return true;
            return comp_bvh_reg.eval_z_near_boundary(x, y, 1e-6, zc);
        };
        std::vector<char> v_used(Reg.V.size(), 0);
        for (const auto& t : Reg.F) {
            v_used[t.a] = 1;
            v_used[t.b] = 1;
            v_used[t.c] = 1;
        }
        for (size_t vi = 0; vi < Reg.V.size(); ++vi) {
            if (!v_used[vi]) continue;
            const Vec3& p = Reg.V[vi];
            double zc = 0.0;
            if (!eval_comp_vert(p, zc)) {
                reg_comp_missing++;
            } else {
                double ez = std::fabs(zc - p.z);
                if (ez > max_reg_comp_z_err) max_reg_comp_z_err = ez;
            }
        }
        for (const auto& t : Reg.F) {
            const Vec3& a = Reg.V[t.a];
            const Vec3& b = Reg.V[t.b];
            const Vec3& c = Reg.V[t.c];
            double mx = (a.x + b.x + c.x) / 3.0;
            double my = (a.y + b.y + c.y) / 3.0;
            double mz = (a.z + b.z + c.z) / 3.0;
            double zc = 0.0;
            if (!eval_comp_mid(mx, my, zc)) {
                reg_comp_missing++;
            } else {
                double ez = std::fabs(zc - mz);
                if (ez > max_reg_comp_z_err) max_reg_comp_z_err = ez;
            }
        }
    }

    // 5. Bidirectional CatchLine vs SlopeRegion border check (limit 1e-5 m)
    int reg_border_edges = 0;
    int reg_border_non_toe_edges = 0;
    int catch_missing_reg_border = 0;
    double max_catch_to_reg_border_err = 0.0;
    int reg_border_missing_catch = 0;
    double max_reg_border_to_catch_err = 0.0;
    {
        std::vector<Seg3> border_segs;
        if (reg_fin && reg_idx && reg_dup_v == 0 && !Reg.F.empty()) {
            std::vector<uint64_t> edge_keys;
            edge_keys.reserve(Reg.F.size() * 3);
            auto push_e = [&](int u, int v) {
                uint32_t lo = static_cast<uint32_t>(std::min(u, v));
                uint32_t hi = static_cast<uint32_t>(std::max(u, v));
                edge_keys.push_back((static_cast<uint64_t>(lo) << 32) | static_cast<uint64_t>(hi));
            };
            for (const auto& t : Reg.F) {
                push_e(t.a, t.b);
                push_e(t.b, t.c);
                push_e(t.c, t.a);
            }
            std::sort(edge_keys.begin(), edge_keys.end());
            size_t i = 0;
            while (i < edge_keys.size()) {
                size_t j = i + 1;
                while (j < edge_keys.size() && edge_keys[j] == edge_keys[i]) ++j;
                if (j - i == 1) {
                    int u = static_cast<int>(edge_keys[i] >> 32);
                    int v = static_cast<int>(edge_keys[i] & 0xFFFFFFFFULL);
                    border_segs.push_back({Reg.V[u], Reg.V[v]});
                }
                i = j;
            }
        }
        reg_border_edges = static_cast<int>(border_segs.size());

        SegBvh2D border_bvh;
        border_bvh.build(border_segs);

        // Direction A: every finite catch-line point lies on the border of SlopeRegion
        for (const auto& cl : catches) {
            for (const auto& p : cl.pts) {
                if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
                if (border_bvh.nodes.empty()) {
                    catch_missing_reg_border++;
                } else {
                    double d = border_bvh.min_dist3d(p);
                    if (d > max_catch_to_reg_border_err) max_catch_to_reg_border_err = d;
                }
            }
        }

        // Direction B: every border edge of SlopeRegion not on the toe (or open end-limit rays) lies on a catch line
        std::vector<Seg3> catch_segs;
        for (const auto& cl : catches) {
            size_t np = cl.pts.size();
            if (np < 2) continue;
            for (size_t k = 0; k + 1 < np; ++k) {
                const Vec3& a = cl.pts[k];
                const Vec3& b = cl.pts[k + 1];
                if (std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z) &&
                    std::isfinite(b.x) && std::isfinite(b.y) && std::isfinite(b.z)) {
                    catch_segs.push_back({a, b});
                }
            }
            if (cl.closed) {
                const Vec3& a = cl.pts[np - 1];
                const Vec3& b = cl.pts[0];
                if (std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z) &&
                    std::isfinite(b.x) && std::isfinite(b.y) && std::isfinite(b.z)) {
                    catch_segs.push_back({a, b});
                }
            }
        }
        // Direction A (segment interiors): sample 7 interior points per catch segment (including closing segments)
        for (const auto& sg : catch_segs) {
            if (border_bvh.nodes.empty()) break;
            for (int q = 1; q < 8; ++q) {
                double t = q / 8.0;
                Vec3 m = sg.a;
                m.x += t * (sg.b.x - sg.a.x);
                m.y += t * (sg.b.y - sg.a.y);
                m.z += t * (sg.b.z - sg.a.z);
                double d = border_bvh.min_dist3d(m);
                if (d > max_catch_to_reg_border_err) max_catch_to_reg_border_err = d;
            }
        }

        SegBvh2D catch_bvh;
        catch_bvh.build(catch_segs);

        // Build toe segments & optional open-toe perpendicular end-limit rays
        std::vector<Seg3> toe_segs;
        int n_tpts = static_cast<int>(order.pts.size());
        int n_tsegs = order.closed ? n_tpts : std::max(0, n_tpts - 1);
        for (int k = 0; k < n_tsegs; ++k) {
            const Vec3& a = order.pts[k];
            const Vec3& b = order.pts[(k + 1) % n_tpts];
            if (std::hypot(b.x - a.x, b.y - a.y) > 0.0) {
                toe_segs.push_back({a, b});
            }
        }
        struct Ray2L {
            long double ox, oy, dx, dy;
            long double dist_2d(double px, double py) const {
                long double qx = static_cast<long double>(px) - ox;
                long double qy = static_cast<long double>(py) - oy;
                long double t = qx * dx + qy * dy;
                if (t < 0.0L) return std::hypot(qx, qy);
                return std::fabs(qx * (-dy) + qy * dx);
            }
        };
        std::vector<Ray2L> end_rays;
        if (!order.closed && !toe_segs.empty()) {
            long double side_sgn = (order.side == 2) ? 1.0L : -1.0L; // Left=+1, Right=-1
            {
                const Seg3& s0 = toe_segs.front();
                long double dx = static_cast<long double>(s0.b.x) - s0.a.x;
                long double dy = static_cast<long double>(s0.b.y) - s0.a.y;
                long double L = std::hypot(dx, dy);
                if (L > 0.0L) {
                    end_rays.push_back({s0.a.x, s0.a.y, side_sgn * (-dy / L), side_sgn * (dx / L)});
                }
            }
            {
                const Seg3& sm = toe_segs.back();
                long double dx = static_cast<long double>(sm.b.x) - sm.a.x;
                long double dy = static_cast<long double>(sm.b.y) - sm.a.y;
                long double L = std::hypot(dx, dy);
                if (L > 0.0L) {
                    end_rays.push_back({sm.b.x, sm.b.y, side_sgn * (-dy / L), side_sgn * (dx / L)});
                }
            }
        }

        auto pt_on_toe = [&](const Vec3& q) -> bool {
            for (const auto& ts : toe_segs) {
                if (pt_seg_dist_2d_ld(q.x, q.y, ts.a, ts.b) <= 1e-5L) return true;
            }
            return false;
        };
        auto edge_on_end_ray = [&](const Vec3& a, const Vec3& m, const Vec3& b) -> bool {
            for (const auto& ray : end_rays) {
                if (ray.dist_2d(a.x, a.y) <= 1e-5L &&
                    ray.dist_2d(m.x, m.y) <= 1e-5L &&
                    ray.dist_2d(b.x, b.y) <= 1e-5L) {
                    return true;
                }
            }
            return false;
        };

        for (const auto& e : border_segs) {
            Vec3 m{0.5 * (e.a.x + e.b.x), 0.5 * (e.a.y + e.b.y), 0.5 * (e.a.z + e.b.z)};
            if ((pt_on_toe(e.a) && pt_on_toe(m) && pt_on_toe(e.b)) || edge_on_end_ray(e.a, m, e.b)) {
                continue;
            }
            reg_border_non_toe_edges++;
            if (catch_bvh.nodes.empty()) {
                reg_border_missing_catch++;
            } else {
                double da = catch_bvh.min_dist3d(e.a);
                double dm = catch_bvh.min_dist3d(m);
                double db = catch_bvh.min_dist3d(e.b);
                double dmax = std::max(da, std::max(dm, db));
                if (dmax > max_reg_border_to_catch_err) max_reg_border_to_catch_err = dmax;
            }
        }
    }

    double area2d_rel_err = (terr_area2d > 0.0L)
        ? static_cast<double>(std::fabs(comp_area2d - terr_area2d) / terr_area2d)
        : 0.0;
    double overlay_area_rel_err = (terr_area2d > 0.0L)
        ? static_cast<double>(std::fabs(overlay_area2d - terr_area2d) / terr_area2d)
        : 0.0;
    double bbox_err = std::max({
        std::fabs(comp_box.x0 - terr_box.x0), std::fabs(comp_box.y0 - terr_box.y0),
        std::fabs(comp_box.x1 - terr_box.x1), std::fabs(comp_box.y1 - terr_box.y1)
    });

    std::printf("{");
    std::printf("\"reg_n_tris\":%d,\"comp_n_tris\":%d,",
                static_cast<int>(Reg.F.size()), static_cast<int>(Comp.F.size()));
    std::printf("\"reg_all_finite\":%s,\"reg_valid_indices\":%s,\"reg_dup_vert_tris\":%d,",
                reg_fin ? "true" : "false", reg_idx ? "true" : "false", reg_dup_v);
    std::printf("\"comp_all_finite\":%s,\"comp_valid_indices\":%s,\"comp_dup_vert_tris\":%d,",
                comp_fin ? "true" : "false", comp_idx ? "true" : "false", comp_dup_v);
    std::printf("\"inverted_slope_tris\":%d,\"steep_slope_tris\":%d,",
                inverted_slope_tris, steep_slope_tris);
    print_double_json("max_slope_ratio_vs_spec", static_cast<double>(max_slope_ratio_vs_spec), true);
    std::printf("\"reg_comp_missing\":%d,", reg_comp_missing);
    print_double_json("max_reg_comp_z_err", max_reg_comp_z_err, true);
    std::printf("\"reg_border_edges\":%d,\"reg_border_non_toe_edges\":%d,\"catch_missing_reg_border\":%d,",
                reg_border_edges, reg_border_non_toe_edges, catch_missing_reg_border);
    print_double_json("max_catch_to_reg_border_err", max_catch_to_reg_border_err, true);
    std::printf("\"reg_border_missing_catch\":%d,", reg_border_missing_catch);
    print_double_json("max_reg_border_to_catch_err", max_reg_border_to_catch_err, true);
    std::printf("\"active_toe_samples\":%d,\"toe_missing_on_region\":%d,",
                active_toe_samples, toe_missing_on_region);
    print_double_json("max_toe_region_err", max_toe_region_err, true);
    std::printf("\"n_catch_pts\":%d,\"catch_nonfinite\":%d,\"catch_off_footprint\":%d,",
                n_catch_pts, catch_nonfinite, catch_off_footprint);
    print_double_json("max_catch_terrain_err", max_catch_terrain_err, true);
    std::printf("\"inverted_comp_tris\":%d,\"xy_overlap_pairs\":%d,",
                inverted_comp_tris, xy_overlap_pairs);
    print_double_json("terr_area2d", static_cast<double>(terr_area2d), true);
    print_double_json("comp_area2d", static_cast<double>(comp_area2d), true);
    print_double_json("area2d_rel_err", area2d_rel_err, true);
    print_double_json("overlay_area_rel_err", overlay_area_rel_err, true);
    print_double_json("bbox_err", bbox_err, true);
    print_double_json("ref_cut_vol", static_cast<double>(ref_cut_vol), true);
    print_double_json("ref_fill_vol", static_cast<double>(ref_fill_vol), true);
    print_double_json("ref_cut_area", static_cast<double>(ref_cut_area), true);
    print_double_json("ref_fill_area", static_cast<double>(ref_fill_area), true);
    std::printf("\"oracle_reaches_boundary\":%s,\"oracle_active_cells\":%d,",
                osr.oracle_reaches_boundary ? "true" : "false", osr.oracle_active_cells);
    print_double_json("oracle_cut_vol", osr.oracle_cut_vol, true);
    print_double_json("oracle_fill_vol", osr.oracle_fill_vol, true);
    print_double_json("oracle_max_z_err", osr.oracle_max_z_err, true);
    print_double_json("oracle_p99_z_err", osr.oracle_p99_z_err, true);
    print_double_json("oracle_mean_z_err", osr.oracle_mean_z_err, true);
    print_double_json("oracle_l1_vol_diff", osr.oracle_l1_vol_diff, true);
    print_double_json("oracle_undecided_vol", osr.oracle_undecided_vol, true);
    print_double_json("oracle_wrong_side_vol", osr.oracle_wrong_side_vol, false);
    std::printf("}\n");
    return 0;
}

// ============================================================================
// Self-Test of Independent Predicates, Integrator, Overlay & Merge Tree
// ============================================================================
static int run_selftest() {
    // 1. Verify clipped_tri_volume_ld on all 3 height regimes against exact subdivision quadrature
    long double a = 2.5L, z1 = 1.0L, z2 = 3.0L, z3 = 7.0L;
    for (long double h : {0.5L, 2.0L, 3.0L, 5.0L, 9.0L}) {
        long double exact = clipped_tri_volume_ld(a, z1, z2, z3, h);
        const int N = 400;
        long double sum = 0.0L;
        long double cell = 1.0L / (N * N);
        for (int i = 0; i < N; ++i) {
            for (int j = 0; j < N - i; ++j) {
                long double u = (i + 1.0L / 3.0L) / N;
                long double v = (j + 1.0L / 3.0L) / N;
                long double z = (1.0L - u - v) * z1 + u * z2 + v * z3;
                if (h > z) sum += (h - z) * cell;
                if (i + j + 1 < N) {
                    long double u2 = (i + 2.0L / 3.0L) / N;
                    long double v2 = (j + 2.0L / 3.0L) / N;
                    long double z2v = (1.0L - u2 - v2) * z1 + u2 * z2 + v2 * z3;
                    if (h > z2v) sum += (h - z2v) * cell;
                }
            }
        }
        long double approx = sum * a;
        if (std::fabs(exact - approx) > 1e-4L * std::max(1.0L, exact)) {
            std::fprintf(stderr, "clipped_tri_volume_ld mismatch at h=%.2Lf: exact=%.9Lf approx=%.9Lf\n", h, exact, approx);
            return 10;
        }
    }

    // 2. Verify Sutherland-Hodgman 2D overlay cut/fill split on known analytical planes
    std::vector<PolyPt> sq = {{0, 0, -1}, {2, 0, +1}, {2, 2, +1}, {0, 2, -1}};
    long double fv = 0, cv = 0, fa = 0, ca = 0;
    split_and_integrate_linear(sq, fv, cv, fa, ca);
    if (std::fabs(fv - 1.0L) > 1e-12L || std::fabs(cv - 1.0L) > 1e-12L ||
        std::fabs(fa - 2.0L) > 1e-12L || std::fabs(ca - 2.0L) > 1e-12L) {
        std::fprintf(stderr, "split_and_integrate_linear failed: fv=%.9Lf cv=%.9Lf\n", fv, cv);
        return 11;
    }

    // 3. Verify 2D triangle overlap detects overlapping pair and ignores edge-sharing pair
    Vec2L tA[3] = {{0, 0}, {1, 0}, {0, 1}};
    Vec2L tB[3] = {{1, 0}, {1, 1}, {0, 1}};
    Vec2L tC[3] = {{0.2L, 0.2L}, {1.2L, 0.2L}, {0.2L, 1.2L}};
    if (poly2d_area(intersect_ccw_tris_2d(tA, tB)) > 1e-12L ||
        poly2d_area(intersect_ccw_tris_2d(tA, tC)) < 0.05L) {
        std::fprintf(stderr, "2D triangle overlap check failed\n");
        return 12;
    }

    // 4. Verify independent basins merge tree on a 5x5 terraced bowl with a 2x2 flat bottom
    TinMesh bowl;
    for (int j = 0; j < 5; ++j) {
        for (int i = 0; i < 5; ++i) {
            double z = (i >= 1 && i <= 2 && j >= 1 && j <= 2) ? 0.0 : 2.0;
            if (i == 0 || i == 4 || j == 0 || j == 4) z = 2.0;
            if (i == 4 && j == 2) z = 1.5;
            if (i == 3 && j == 2) z = 1.0;
            bowl.V.push_back({static_cast<double>(i), static_cast<double>(j), z});
        }
    }
    for (int j = 0; j < 4; ++j) {
        for (int i = 0; i < 4; ++i) {
            int v00 = j * 5 + i, v10 = v00 + 1, v01 = v00 + 5, v11 = v01 + 1;
            bowl.F.push_back({v00, v10, v11});
            bowl.F.push_back({v00, v11, v01});
        }
    }
    RefBasinsResult rb = compute_ref_basins(bowl);
    if (!rb.all_finite || rb.closed_nodes.size() != 1 || std::fabs(rb.closed_nodes[0].spill_level - 1.5) > 1e-12) {
        std::fprintf(stderr, "basins selftest failed: closed=%zu spill=%.6f\n",
                     rb.closed_nodes.size(), rb.closed_nodes.empty() ? -1.0 : rb.closed_nodes[0].spill_level);
        return 13;
    }

    // 5. Verify untouched d == 0 and rounding-noise (1e-12 m) polygons contribute 0 cut/fill area
    std::vector<PolyPt> zero_sq = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}};
    long double zfv = 0, zcv = 0, zfa = 0, zca = 0;
    split_and_integrate_linear(zero_sq, zfv, zcv, zfa, zca);
    if (zfv != 0.0L || zcv != 0.0L || zfa != 0.0L || zca != 0.0L) {
        std::fprintf(stderr, "zero-diff area selftest failed: fa=%.9Lf ca=%.9Lf\n", zfa, zca);
        return 14;
    }
    std::vector<PolyPt> noise_sq = {{0, 0, 1e-12L}, {1, 0, 1e-12L}, {1, 1, 1e-12L}, {0, 1, 1e-12L}};
    long double nfv = 0, ncv = 0, nfa = 0, nca = 0;
    split_and_integrate_linear(noise_sq, nfv, ncv, nfa, nca);
    if (nfa != 0.0L || nca != 0.0L) {
        std::fprintf(stderr, "rounding-noise area selftest failed: fa=%.9Lf ca=%.9Lf\n", nfa, nca);
        return 14;
    }

    // 6. Verify out-of-range triangle indices fail safely in compute_ref_basins
    TinMesh bad_idx;
    bad_idx.V = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
    bad_idx.F = {{0, 1, 99}};
    RefBasinsResult rbad = compute_ref_basins(bad_idx);
    if (rbad.all_finite) {
        std::fprintf(stderr, "oob basin index selftest failed\n");
        return 15;
    }

    // 7. Verify steep tiny-area needle has exact normal gradient >> spec
    {
        Vec3 a0{0.0, 0.0, 0.0}, b0{1.0, 0.0, 0.0}, c0{0.5, 1e-13, 1e-3};
        long double ux = static_cast<long double>(b0.x) - a0.x, uy = static_cast<long double>(b0.y) - a0.y, uz = static_cast<long double>(b0.z) - a0.z;
        long double vx = static_cast<long double>(c0.x) - a0.x, vy = static_cast<long double>(c0.y) - a0.y, vz = static_cast<long double>(c0.z) - a0.z;
        long double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        if (!(nz > 0.0L) || !(std::hypot(nx, ny) / nz > 1e6L)) {
            std::fprintf(stderr, "steep tiny-area needle selftest failed\n");
            return 16;
        }
    }

    // 8. Verify ordered-surface cone oracle against analytical cut pad (480 + 48*pi) AND boundary-reach check
    {
        TinMesh flat;
        for (int j = 0; j <= 40; ++j)
            for (int i = 0; i <= 40; ++i)
                flat.V.push_back({static_cast<double>(i), static_cast<double>(j), 100.0});
        for (int j = 0; j < 40; ++j) {
            for (int i = 0; i < 40; ++i) {
                int v00 = j * 41 + i, v10 = v00 + 1, v01 = v00 + 41, v11 = v01 + 1;
                flat.F.push_back({v00, v10, v11});
                flat.F.push_back({v00, v11, v01});
            }
        }
        TriBvh2D fbvh;
        fbvh.build(flat);
        Box2 fbox{0.0, 0.0, 40.0, 40.0};
        SlopeOrder ord;
        ord.direction = 0; // Cut
        ord.closed = true;
        ord.side = 0; // Outside
        ord.slope_ratio = 1.5;
        ord.tolerance = 0.05;
        ord.pts = {{15, 15, 96}, {25, 15, 96}, {25, 25, 96}, {15, 25, 96}};
        OrderedSurfaceResult r_in = evaluate_ordered_surface(fbvh, fbox, ord, nullptr);
        double analytic = 480.0 + 48.0 * 3.14159265358979323846;
        if (r_in.oracle_reaches_boundary || std::fabs(r_in.oracle_cut_vol - analytic) / analytic > 0.01) {
            std::fprintf(stderr, "ordered-surface daylight selftest failed: bdr=%d vol=%.4f vs %.4f\n",
                         r_in.oracle_reaches_boundary ? 1 : 0, r_in.oracle_cut_vol, analytic);
            return 17;
        }
        // Deep cut (z=70 -> 30 m * 1.5 = 45 m reach > 15 m margin) MUST reach boundary
        ord.pts = {{15, 15, 70}, {25, 15, 70}, {25, 25, 70}, {15, 25, 70}};
        OrderedSurfaceResult r_out = evaluate_ordered_surface(fbvh, fbox, ord, nullptr);
        if (!r_out.oracle_reaches_boundary) {
            std::fprintf(stderr, "ordered-surface boundary-exit selftest failed\n");
            return 18;
        }
    }

    // 9. Verify SegBvh2D 3D point-to-segment distance
    {
        std::vector<Seg3> segs = {
            {{0.0, 0.0, 0.0}, {4.0, 0.0, 0.0}},
            {{4.0, 0.0, 0.0}, {4.0, 3.0, 0.0}},
            {{10.0, 10.0, 5.0}, {12.0, 10.0, 5.0}}
        };
        SegBvh2D sbvh;
        sbvh.build(segs);
        double d1 = sbvh.min_dist3d({2.0, 0.0, 3.0});
        double d2 = sbvh.min_dist3d({4.0, 1.5, 0.0});
        double d3 = sbvh.min_dist3d({11.0, 13.0, 9.0}); // sqrt(3^2 + 4^2) = 5
        if (std::fabs(d1 - 3.0) > 1e-12 || d2 > 1e-12 || std::fabs(d3 - 5.0) > 1e-12) {
            std::fprintf(stderr, "SegBvh2D selftest failed: d1=%.9f d2=%.9f d3=%.9f\n", d1, d2, d3);
            return 19;
        }
    }

    std::printf("{\"selftest_ok\":true}\n");
    return 0;
}

static bool parse_strict_double(const char* s, double& out) {
    if (!s || *s == '\0') return false;
    char* end = nullptr;
    out = std::strtod(s, &end);
    return end != s && *end == '\0' && std::isfinite(out);
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: judge_terrain selftest | basins <tin.g3tb> | check_daylight <tin.g3tb> <spec.json> <ox> <oy> | slope <tin.g3tb> <spec.json> <region.g3tb> <comp.g3tb> <catch.bin> <ox> <oy>\n");
        return 2;
    }
    std::string cmd = argv[1];
    if (cmd == "selftest") return run_selftest();
    if (cmd == "basins") {
        if (argc != 3) return 2;
        TinMesh M;
        std::string err;
        if (!read_g3tb(argv[2], M, err)) { std::fprintf(stderr, "tin read: %s\n", err.c_str()); return 3; }
        RefBasinsResult r = compute_ref_basins(M);
        std::printf("{\"all_finite\":%s,\"ref_leaf_count\":%d,\"n_flats_gt1\":%d,\"max_flat_size\":%d,",
                    r.all_finite ? "true" : "false", r.leaf_count, r.n_flats_gt1, r.max_flat_size);
        std::printf("\"ref_closed_node_count\":%d,\"ref_closed_leaf_count\":%d,",
                    static_cast<int>(r.closed_nodes.size()), r.closed_leaf_count);
        print_double_json("ref_total_closed_leaf_capacity", r.total_closed_leaf_capacity, true);
        std::printf("\"ref_closed_nodes\":[");
        for (size_t i = 0; i < r.closed_nodes.size(); ++i) {
            const auto& s = r.closed_nodes[i];
            if (i > 0) std::printf(",");
            std::printf("{\"is_leaf\":%s,", s.is_leaf ? "true" : "false");
            print_double_json("min_height", s.min_height, true);
            print_double_json("level", s.level, true);
            print_double_json("spill_level", s.spill_level, true);
            print_double_json("depth", s.depth, true);
            print_double_json("capacity", s.capacity, true);
            print_double_json("area_spill", s.area_spill, true);
            print_double_json("vol_half", s.vol_half, true);
            print_double_json("area_half", s.area_half, false);
            std::printf("}");
        }
        std::printf("]}\n");
        return 0;
    }
    if (cmd == "check_daylight") {
        if (argc != 6) return 2;
        double ox = 0.0, oy = 0.0;
        if (!parse_strict_double(argv[4], ox) || !parse_strict_double(argv[5], oy)) {
            std::fprintf(stderr, "invalid check_daylight CLI numeric arguments\n");
            return 2;
        }
        return run_check_daylight(argv[2], argv[3], ox, oy);
    }
    if (cmd == "slope") {
        if (argc != 9) return 2;
        double ox = 0.0, oy = 0.0;
        if (!parse_strict_double(argv[7], ox) || !parse_strict_double(argv[8], oy)) {
            std::fprintf(stderr, "invalid slope CLI numeric arguments\n");
            return 2;
        }
        return run_slope_judge(argv[2], argv[3], argv[4], argv[5], argv[6], ox, oy);
    }
    return 2;
}
