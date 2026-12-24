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
        std::vector<int> st;
        st.reserve(64);
        st.push_back(0);
        while (!st.empty()) {
            int ni = st.back();
            st.pop_back();
            const Node& nd = nodes[ni];
            if (!nd.box.overlaps(q, eps)) continue;
            if (nd.count > 0) {
                for (int i = nd.start; i < nd.start + nd.count; ++i) {
                    int tid = tids[i];
                    if (tboxes[tid].overlaps(q, eps)) cb(tid);
                }
            } else {
                st.push_back(nd.left);
                st.push_back(nd.right);
            }
        }
    }

    bool eval_z(double x, double y, double& z_out, double eps = 1e-7) const {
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
            if (mn >= -1e-6L && mn > best_margin) {
                best_margin = mn;
                best_z = w0 * mesh->V[t.a].z + w1 * mesh->V[t.b].z + w2 * mesh->V[t.c].z;
                found = true;
            }
        });
        if (found) z_out = static_cast<double>(best_z);
        return found;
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
        long double h_half = 0.5L * (static_cast<long double>(nd.min_height) + h_spill);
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
// Independent Slope Design Judge
// ============================================================================
static int run_slope_judge(const std::string& tin_path,
                           const std::string& region_path,
                           const std::string& comp_path,
                           const std::string& catch_path,
                           double ox, double oy, double slope_ratio) {
    TinMesh Terr, Reg, Comp;
    std::vector<CatchLineRaw> catches;
    std::string err;
    if (!read_g3tb(tin_path, Terr, err)) { std::fprintf(stderr, "tin read: %s\n", err.c_str()); return 3; }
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

    // 1. Slope angle check on SlopeRegion using exact normal gradient (valid for all nz > 0)
    long double spec_s = 1.0L / static_cast<long double>(slope_ratio);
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
            if (ratio > 1.0L + 1e-5L) steep_slope_tris++;
        }
    }

    // 2. Terrain 2D BVH & Catch-line-on-terrain check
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

    // 3. Composite height-field validity + zero-XY-overlap check + exact 2D overlay volume integration
    int inverted_comp_tris = 0;
    int xy_overlap_pairs = 0;
    long double comp_area2d = 0.0L;
    Box2 comp_box = Box2::empty();
    long double ref_fill_vol = 0.0L, ref_cut_vol = 0.0L;
    long double ref_fill_area = 0.0L, ref_cut_area = 0.0L;
    long double overlay_area2d = 0.0L;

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
    print_double_json("ref_fill_area", static_cast<double>(ref_fill_area), false);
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
        // Independent fine midpoint quadrature over reference unit right triangle (u >= 0, v >= 0, u+v <= 1)
        const int N = 400;
        long double sum = 0.0L;
        long double cell = 1.0L / (N * N);
        for (int i = 0; i < N; ++i) {
            for (int j = 0; j < N - i; ++j) {
                // lower triangle in cell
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
    // Square [0,2]x[0,2], terrain z=0, composite z = x - 1 -> cut on x in [0,1] (vol = 1), fill on x in [1,2] (vol = 1)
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
    Vec2L tB[3] = {{1, 0}, {1, 1}, {0, 1}}; // shares diagonal edge -> 0 overlap area
    Vec2L tC[3] = {{0.2L, 0.2L}, {1.2L, 0.2L}, {0.2L, 1.2L}}; // overlaps tA
    if (poly2d_area(intersect_ccw_tris_2d(tA, tB)) > 1e-12L ||
        poly2d_area(intersect_ccw_tris_2d(tA, tC)) < 0.05L) {
        std::fprintf(stderr, "2D triangle overlap check failed\n");
        return 12;
    }

    // 4. Verify independent basins merge tree on a 5x5 terraced bowl with a 2x2 flat bottom (z=0) surrounded by rim z=2
    TinMesh bowl;
    for (int j = 0; j < 5; ++j) {
        for (int i = 0; i < 5; ++i) {
            double z = (i >= 1 && i <= 2 && j >= 1 && j <= 2) ? 0.0 : 2.0;
            if (i == 0 || i == 4 || j == 0 || j == 4) z = 2.0;
            if (i == 3 && j == 2) z = 1.0; // low saddle inside rim? No, make rim at (4,2) = 1.5 so spill = 1.5!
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

    // 5. Verify untouched d == 0 polygon contributes 0 volume AND 0 cut/fill area
    std::vector<PolyPt> zero_sq = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}};
    long double zfv = 0, zcv = 0, zfa = 0, zca = 0;
    split_and_integrate_linear(zero_sq, zfv, zcv, zfa, zca);
    if (zfv != 0.0L || zcv != 0.0L || zfa != 0.0L || zca != 0.0L) {
        std::fprintf(stderr, "zero-diff area selftest failed: fa=%.9Lf ca=%.9Lf\n", zfa, zca);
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

    // 7. Verify steep tiny-area needle has exact normal gradient >> spec (never silently flat)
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
        std::fprintf(stderr, "usage: judge_terrain selftest | basins <tin.g3tb> | slope <tin.g3tb> <region.g3tb> <comp.g3tb> <catch.bin> <ox> <oy> <slope_ratio>\n");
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
    if (cmd == "slope") {
        if (argc != 9) return 2;
        double ox = 0.0, oy = 0.0, sr = 0.0;
        if (!parse_strict_double(argv[6], ox) || !parse_strict_double(argv[7], oy) ||
            !parse_strict_double(argv[8], sr) || !(sr > 0.0)) {
            std::fprintf(stderr, "invalid slope CLI numeric arguments\n");
            return 2;
        }
        return run_slope_judge(argv[2], argv[3], argv[4], argv[5], ox, oy, sr);
    }
    return 2;
}
