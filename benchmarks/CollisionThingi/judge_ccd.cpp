// Independent C++17 broad phase and convex-hull separation prefilter for Group B CCD evaluation (#3423).
// Zero geometry3Sharp code, zero external libraries (C++17 standard library only).
//
// Soundness guarantee:
//   - Every pruning test uses provable outward rounding margins over exact IEEE-754 inputs.
//   - A pair is pruned ONLY if proven strictly separated over all 16 dyadic sub-steps t_k = k/16.
//   - Never samples in time to prove a miss.
//
// Commands:
//   judge_ccd candidates <in.g3cc> --bin-out <out.g3cd> [--pad P] [--max-substep K] [--brute-force] [--no-prefilter] [--no-static]
//     Writes surviving VF/EE candidate pairs (sorted by earliest non-separated fine sub-step k in 0..63)
//     + static t=0 overlapping tri pairs in binary G3CD v2 format for exact algebraic certification in Python.
//
// Binary output format (--bin-out <path>, G3CD v2):
//   magic "G3CD", uint32 version=2,
//   uint64 vf_a_count, uint64 vf_b_count, uint64 ee_count, uint64 static_tri_count,
//   uint64 stats_bvh_vf_a, uint64 stats_bvh_vf_b, uint64 stats_bvh_ee,
//   followed by:
//     vf_a_count triples of (int32 va, int32 tb, int32 earliest_substep) sorted by earliest_substep
//     vf_b_count triples of (int32 vb, int32 ta, int32 earliest_substep) sorted by earliest_substep
//     ee_count   triples of (int32 ea, int32 eb, int32 earliest_substep) sorted by earliest_substep
//     static_tri_count pairs of (int32 ta, int32 tb)

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <numeric>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace {

constexpr int K_SUB = 16;
constexpr double INF = std::numeric_limits<double>::infinity();

struct Vec3 {
    double x, y, z;
};

struct Aabb {
    double lo[3];
    double hi[3];

    static Aabb empty() {
        return {{INF, INF, INF}, {-INF, -INF, -INF}};
    }

    void expand(const Aabb& o) {
        for (int c = 0; c < 3; ++c) {
            if (o.lo[c] < lo[c]) lo[c] = o.lo[c];
            if (o.hi[c] > hi[c]) hi[c] = o.hi[c];
        }
    }

    void expand_point(const double p[3]) {
        for (int c = 0; c < 3; ++c) {
            if (p[c] < lo[c]) lo[c] = p[c];
            if (p[c] > hi[c]) hi[c] = p[c];
        }
    }

    bool overlaps(const Aabb& o) const {
        return lo[0] <= o.hi[0] && o.lo[0] <= hi[0] &&
               lo[1] <= o.hi[1] && o.lo[1] <= hi[1] &&
               lo[2] <= o.hi[2] && o.lo[2] <= hi[2];
    }

    double center(int c) const { return 0.5 * (lo[c] + hi[c]); }
};

struct SubAabb {
    Aabb whole;
    Aabb sub[K_SUB];

    static SubAabb empty() {
        SubAabb r;
        r.whole = Aabb::empty();
        for (int k = 0; k < K_SUB; ++k) r.sub[k] = Aabb::empty();
        return r;
    }

    void expand(const SubAabb& o) {
        whole.expand(o.whole);
        for (int k = 0; k < K_SUB; ++k) sub[k].expand(o.sub[k]);
    }

    uint32_t overlap_mask(const SubAabb& o) const {
        if (!whole.overlaps(o.whole)) return 0u;
        uint32_t mask = 0u;
        for (int k = 0; k < K_SUB; ++k) {
            if (sub[k].overlaps(o.sub[k])) mask |= (1u << k);
        }
        return mask;
    }
};

struct MeshData {
    uint32_t nV = 0, nT = 0, nE = 0;
    std::vector<Vec3> start;
    std::vector<Vec3> end;
    std::vector<std::array<int32_t, 3>> tris;
    std::vector<std::array<int32_t, 2>> edges;
};

struct SceneData {
    MeshData a;
    MeshData b;
};

bool is_finite_vec(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool read_exact(std::ifstream& f, void* dst, size_t bytes) {
    if (bytes == 0) return true;
    f.read(reinterpret_cast<char*>(dst), static_cast<std::streamsize>(bytes));
    return f.good();
}

bool load_g3cc(const std::string& path, SceneData& scene, std::string& err) {
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) {
        err = "cannot open G3CC file";
        return false;
    }
    const std::streamoff total_size = f.tellg();
    if (total_size < 40) {
        err = "G3CC file too short for header";
        return false;
    }
    f.seekg(0, std::ios::beg);

    char magic[4];
    uint32_t ver = 0;
    uint32_t counts[6] = {0, 0, 0, 0, 0, 0};
    uint64_t reserved = 0;
    if (!read_exact(f, magic, 4) || !read_exact(f, &ver, 4) ||
        !read_exact(f, counts, sizeof(counts)) || !read_exact(f, &reserved, 8)) {
        err = "failed to read G3CC header";
        return false;
    }
    if (std::memcmp(magic, "G3CC", 4) != 0 || ver != 1) {
        err = "invalid G3CC magic or version";
        return false;
    }
    scene.a.nV = counts[0];
    scene.a.nT = counts[1];
    scene.a.nE = counts[2];
    scene.b.nV = counts[3];
    scene.b.nT = counts[4];
    scene.b.nE = counts[5];

    const uint64_t expected_bytes =
        40ULL +
        (uint64_t(scene.a.nV) + uint64_t(scene.b.nV)) * 6ULL * sizeof(double) +
        (uint64_t(scene.a.nT) + uint64_t(scene.b.nT)) * 3ULL * sizeof(int32_t) +
        (uint64_t(scene.a.nE) + uint64_t(scene.b.nE)) * 2ULL * sizeof(int32_t);
    if (static_cast<uint64_t>(total_size) != expected_bytes) {
        err = "G3CC file size mismatch";
        return false;
    }

    auto read_mesh = [&](MeshData& m) -> bool {
        m.start.resize(m.nV);
        m.end.resize(m.nV);
        m.tris.resize(m.nT);
        m.edges.resize(m.nE);
        if (!read_exact(f, m.start.data(), size_t(m.nV) * sizeof(Vec3))) return false;
        if (!read_exact(f, m.end.data(), size_t(m.nV) * sizeof(Vec3))) return false;
        if (!read_exact(f, m.tris.data(), size_t(m.nT) * 3 * sizeof(int32_t))) return false;
        if (!read_exact(f, m.edges.data(), size_t(m.nE) * 2 * sizeof(int32_t))) return false;
        for (uint32_t i = 0; i < m.nV; ++i) {
            if (!is_finite_vec(m.start[i]) || !is_finite_vec(m.end[i])) {
                err = "non-finite vertex coordinate in G3CC";
                return false;
            }
        }
        for (uint32_t i = 0; i < m.nT; ++i) {
            for (int k = 0; k < 3; ++k) {
                if (m.tris[i][k] < 0 || static_cast<uint32_t>(m.tris[i][k]) >= m.nV) {
                    err = "triangle vertex index out of bounds";
                    return false;
                }
            }
        }
        for (uint32_t i = 0; i < m.nE; ++i) {
            for (int k = 0; k < 2; ++k) {
                if (m.edges[i][k] < 0 || static_cast<uint32_t>(m.edges[i][k]) >= m.nV) {
                    err = "edge vertex index out of bounds";
                    return false;
                }
            }
        }
        return true;
    };

    if (!read_mesh(scene.a) || !read_mesh(scene.b)) {
        if (err.empty()) err = "failed reading mesh payload";
        return false;
    }

    // Independently verify that every undirected triangle edge is present in m.edges.
    auto check_edges = [&](const MeshData& m, const char* label) -> bool {
        std::unordered_set<uint64_t> eset;
        eset.reserve(m.nE * 2 + 16);
        for (const auto& e : m.edges) {
            uint32_t u = static_cast<uint32_t>(std::min(e[0], e[1]));
            uint32_t v = static_cast<uint32_t>(std::max(e[0], e[1]));
            eset.insert((uint64_t(u) << 32) | uint64_t(v));
        }
        for (const auto& t : m.tris) {
            const int pairs[3][2] = {{t[0], t[1]}, {t[1], t[2]}, {t[2], t[0]}};
            for (int k = 0; k < 3; ++k) {
                if (pairs[k][0] == pairs[k][1]) continue;
                uint32_t u = static_cast<uint32_t>(std::min(pairs[k][0], pairs[k][1]));
                uint32_t v = static_cast<uint32_t>(std::max(pairs[k][0], pairs[k][1]));
                if (eset.find((uint64_t(u) << 32) | uint64_t(v)) == eset.end()) {
                    err = std::string("missing triangle edge in edge table for mesh ") + label;
                    return false;
                }
            }
        }
        return true;
    };
    if (!check_edges(scene.a, "A") || !check_edges(scene.b, "B")) return false;
    return true;
}

inline void outward_interval_coord(double s, double e, int k, double pad, double& out_lo, double& out_hi) {
    double lo, hi;
    if (k == 0) {
        lo = hi = s;
    } else if (k == K_SUB) {
        lo = hi = e;
    } else {
        const double tk = static_cast<double>(k) / static_cast<double>(K_SUB);
        const double omt = 1.0 - tk;
        const double val = omt * s + tk * e;
        const double m = std::max(std::fabs(s), std::fabs(e));
        if (m == 0.0) {
            lo = hi = 0.0;
        } else {
            // Exact evaluation error <= 4*eps*max(|s|,|e|) + min_sub; use 64*eps*m + 1e-290 + nextafter outward.
            const double margin = 64.0 * DBL_EPSILON * m + 1e-290;
            lo = std::nextafter(val - margin, -INF);
            hi = std::nextafter(val + margin, +INF);
        }
    }
    if (pad > 0.0) {
        const double p = pad * (1.0 + 32.0 * DBL_EPSILON) + 1e-290;
        lo = std::nextafter(lo - p, -INF);
        hi = std::nextafter(hi + p, +INF);
    }
    if (!std::isfinite(lo) || !std::isfinite(hi)) {
        lo = -DBL_MAX;
        hi = DBL_MAX;
    }
    out_lo = lo;
    out_hi = hi;
}

std::vector<SubAabb> build_vertex_boxes(const MeshData& m, double pad) {
    std::vector<SubAabb> boxes(m.nV);
    for (uint32_t i = 0; i < m.nV; ++i) {
        double p_lo[K_SUB + 1][3];
        double p_hi[K_SUB + 1][3];
        const double s[3] = {m.start[i].x, m.start[i].y, m.start[i].z};
        const double e[3] = {m.end[i].x, m.end[i].y, m.end[i].z};
        for (int k = 0; k <= K_SUB; ++k) {
            for (int c = 0; c < 3; ++c) {
                outward_interval_coord(s[c], e[c], k, pad, p_lo[k][c], p_hi[k][c]);
            }
        }
        SubAabb sb;
        sb.whole = Aabb::empty();
        for (int k = 0; k < K_SUB; ++k) {
            for (int c = 0; c < 3; ++c) {
                sb.sub[k].lo[c] = std::min(p_lo[k][c], p_lo[k + 1][c]);
                sb.sub[k].hi[c] = std::max(p_hi[k][c], p_hi[k + 1][c]);
            }
            sb.whole.expand(sb.sub[k]);
        }
        boxes[i] = sb;
    }
    return boxes;
}

std::vector<SubAabb> build_tri_boxes(const MeshData& m, const std::vector<SubAabb>& vboxes) {
    std::vector<SubAabb> boxes(m.nT);
    for (uint32_t i = 0; i < m.nT; ++i) {
        SubAabb sb = vboxes[m.tris[i][0]];
        sb.expand(vboxes[m.tris[i][1]]);
        sb.expand(vboxes[m.tris[i][2]]);
        boxes[i] = sb;
    }
    return boxes;
}

std::vector<SubAabb> build_edge_boxes(const MeshData& m, const std::vector<SubAabb>& vboxes) {
    std::vector<SubAabb> boxes(m.nE);
    for (uint32_t i = 0; i < m.nE; ++i) {
        SubAabb sb = vboxes[m.edges[i][0]];
        sb.expand(vboxes[m.edges[i][1]]);
        boxes[i] = sb;
    }
    return boxes;
}

struct BvhNode {
    SubAabb box;
    int left = -1;
    int right = -1;
    int start = 0;
    int count = 0;
};

struct SubBvh {
    std::vector<BvhNode> nodes;
    std::vector<int32_t> order;

    void build(const std::vector<SubAabb>& prim_boxes) {
        nodes.clear();
        order.resize(prim_boxes.size());
        std::iota(order.begin(), order.end(), 0);
        if (order.empty()) return;
        nodes.reserve(order.size() * 2);
        build_rec(prim_boxes, 0, static_cast<int>(order.size()));
    }

    int build_rec(const std::vector<SubAabb>& prim_boxes, int l, int r) {
        const int idx = static_cast<int>(nodes.size());
        nodes.push_back(BvhNode{});
        SubAabb bb = SubAabb::empty();
        Aabb centroids = Aabb::empty();
        for (int i = l; i < r; ++i) {
            const SubAabb& pb = prim_boxes[order[i]];
            bb.expand(pb);
            double c[3] = {pb.whole.center(0), pb.whole.center(1), pb.whole.center(2)};
            centroids.expand_point(c);
        }
        nodes[idx].box = bb;
        const int n = r - l;
        if (n <= 4) {
            nodes[idx].start = l;
            nodes[idx].count = n;
            return idx;
        }
        int axis = 0;
        double best_span = centroids.hi[0] - centroids.lo[0];
        for (int c = 1; c < 3; ++c) {
            double sp = centroids.hi[c] - centroids.lo[c];
            if (sp > best_span) {
                best_span = sp;
                axis = c;
            }
        }
        const int mid = l + n / 2;
        std::nth_element(
            order.begin() + l, order.begin() + mid, order.begin() + r,
            [&](int32_t i, int32_t j) {
                const double ci = prim_boxes[i].whole.center(axis);
                const double cj = prim_boxes[j].whole.center(axis);
                return ci != cj ? ci < cj : i < j;
            });
        const int lc = build_rec(prim_boxes, l, mid);
        const int rc = build_rec(prim_boxes, mid, r);
        nodes[idx].left = lc;
        nodes[idx].right = rc;
        return idx;
    }

    template <typename Fn>
    void query(const SubAabb& qbox, const std::vector<SubAabb>& prim_boxes, Fn&& on_hit) const {
        if (nodes.empty()) return;
        int stack[128];
        int sp = 0;
        if (nodes[0].box.overlap_mask(qbox) == 0u) return;
        stack[sp++] = 0;
        while (sp > 0) {
            const BvhNode& nd = nodes[stack[--sp]];
            if (nd.count > 0) {
                for (int i = nd.start; i < nd.start + nd.count; ++i) {
                    const int32_t pid = order[i];
                    const uint32_t m = prim_boxes[pid].overlap_mask(qbox);
                    if (m != 0u) on_hit(pid, m);
                }
            } else {
                if (nodes[nd.left].box.overlap_mask(qbox) != 0u) stack[sp++] = nd.left;
                if (nodes[nd.right].box.overlap_mask(qbox) != 0u) stack[sp++] = nd.right;
            }
        }
    }
};

// Static t=0 AABB BVH for static triangle-triangle piercing candidates.
struct StaticNode {
    Aabb box;
    int left = -1;
    int right = -1;
    int start = 0;
    int count = 0;
};

struct StaticBvh {
    std::vector<StaticNode> nodes;
    std::vector<int32_t> order;

    void build(const std::vector<Aabb>& boxes) {
        nodes.clear();
        order.resize(boxes.size());
        std::iota(order.begin(), order.end(), 0);
        if (order.empty()) return;
        nodes.reserve(order.size() * 2);
        build_rec(boxes, 0, static_cast<int>(order.size()));
    }

    int build_rec(const std::vector<Aabb>& boxes, int l, int r) {
        const int idx = static_cast<int>(nodes.size());
        nodes.push_back(StaticNode{});
        Aabb bb = Aabb::empty();
        Aabb cen = Aabb::empty();
        for (int i = l; i < r; ++i) {
            bb.expand(boxes[order[i]]);
            double c[3] = {boxes[order[i]].center(0), boxes[order[i]].center(1), boxes[order[i]].center(2)};
            cen.expand_point(c);
        }
        nodes[idx].box = bb;
        const int n = r - l;
        if (n <= 4) {
            nodes[idx].start = l;
            nodes[idx].count = n;
            return idx;
        }
        int axis = 0;
        double span = cen.hi[0] - cen.lo[0];
        for (int c = 1; c < 3; ++c) {
            double sp = cen.hi[c] - cen.lo[c];
            if (sp > span) {
                span = sp;
                axis = c;
            }
        }
        const int mid = l + n / 2;
        std::nth_element(
            order.begin() + l, order.begin() + mid, order.begin() + r,
            [&](int32_t i, int32_t j) {
                const double ci = boxes[i].center(axis);
                const double cj = boxes[j].center(axis);
                return ci != cj ? ci < cj : i < j;
            });
        const int lc = build_rec(boxes, l, mid);
        const int rc = build_rec(boxes, mid, r);
        nodes[idx].left = lc;
        nodes[idx].right = rc;
        return idx;
    }

    template <typename Fn>
    void query(const Aabb& q, const std::vector<Aabb>& boxes, Fn&& on_hit) const {
        if (nodes.empty() || !nodes[0].box.overlaps(q)) return;
        int stack[128];
        int sp = 0;
        stack[sp++] = 0;
        while (sp > 0) {
            const StaticNode& nd = nodes[stack[--sp]];
            if (nd.count > 0) {
                for (int i = nd.start; i < nd.start + nd.count; ++i) {
                    const int32_t pid = order[i];
                    if (boxes[pid].overlaps(q)) on_hit(pid);
                }
            } else {
                if (nodes[nd.left].box.overlaps(q)) stack[sp++] = nd.left;
                if (nodes[nd.right].box.overlaps(q)) stack[sp++] = nd.right;
            }
        }
    }
};

inline Vec3 v_sub(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 v_lerp(const Vec3& s, const Vec3& e, double t) {
    const double omt = 1.0 - t;
    return {omt * s.x + t * e.x, omt * s.y + t * e.y, omt * s.z + t * e.z};
}
inline Vec3 v_cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double v_dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline double max_abs_vec(const Vec3& v) {
    return std::max({std::fabs(v.x), std::fabs(v.y), std::fabs(v.z)});
}

// Rescale direction vector n by an exact power of 2 so max(|nx|,|ny|,|nz|) lies in [0.5, 1.0).
// Exact power-of-2 scaling introduces zero rounding error and eliminates left-associative
// subnormal underflow in `128 * DBL_EPSILON * n1 * m_pair` when n is tiny and m_pair is huge.
inline bool rescale_normal_pow2(const Vec3& n, Vec3& out_n, double& out_n1) {
    const double n_inf = max_abs_vec(n);
    if (!std::isfinite(n_inf) || n_inf == 0.0) return false;
    int exp = 0;
    std::frexp(n_inf, &exp);
    out_n = {std::ldexp(n.x, -exp), std::ldexp(n.y, -exp), std::ldexp(n.z, -exp)};
    out_n1 = std::fabs(out_n.x) + std::fabs(out_n.y) + std::fabs(out_n.z);
    return std::isfinite(out_n1) && out_n1 >= 0.5;
}

// Sound half-space separation check for a convex hull of `nc` difference corners in R^3.
// Each corner is `x(t_m) - y(t_m)` at dyadic t_m in [0, 1], so its coordinatewise evaluation error
// is <= 4 * eps * M_pair + 1e-290.
// For ANY fixed finite direction vector n (rescaled to ||n||_inf in [0.5, 1)),
// |fl(n . corner) - exact(n . corner)| <= 10 * eps * ||n||_1 * M_pair + 1e-285.
// We use 128 * eps * ||n||_1 * M_pair + 1e-280 (more than 12x safety factor) + pad * ||n||_1.
inline bool separated_along(const Vec3* corners, int nc, const Vec3& n_raw, double m_pair, double pad) {
    Vec3 n;
    double n1 = 0.0;
    if (!rescale_normal_pow2(n_raw, n, n1)) return false;
    const double tol = 128.0 * DBL_EPSILON * n1 * m_pair + pad * n1 * (1.0 + 32.0 * DBL_EPSILON) + 1e-280;
    if (!std::isfinite(tol)) return false;
    double mn = INF;
    double mx = -INF;
    for (int i = 0; i < nc; ++i) {
        const double d = v_dot(n, corners[i]);
        if (!std::isfinite(d)) return false;
        if (d < mn) mn = d;
        if (d > mx) mx = d;
    }
    return (mn > tol) || (mx < -tol);
}

constexpr int K_FINE_PER_COARSE = 4;
constexpr int K_FINE = K_SUB * K_FINE_PER_COARSE;  // 64 fine buckets (exact 6-bit dyadic)
constexpr int BISECT_DEPTH = 4;                    // down to 1/1024 (exact 10-bit dyadic)

bool vf_interval_separated(
    const Vec3& p0, const Vec3& a0, const Vec3& b0, const Vec3& c0,
    const Vec3& p1, const Vec3& a1, const Vec3& b1, const Vec3& c1,
    double t0, double t1, double m_pair, double pad) {
    const Vec3 pt0 = v_lerp(p0, p1, t0), at0 = v_lerp(a0, a1, t0), bt0 = v_lerp(b0, b1, t0), ct0 = v_lerp(c0, c1, t0);
    const Vec3 pt1 = v_lerp(p0, p1, t1), at1 = v_lerp(a0, a1, t1), bt1 = v_lerp(b0, b1, t1), ct1 = v_lerp(c0, c1, t1);

    const Vec3 corners[6] = {
        v_sub(pt0, at0), v_sub(pt0, bt0), v_sub(pt0, ct0),
        v_sub(pt1, at1), v_sub(pt1, bt1), v_sub(pt1, ct1),
    };

    // World axes first (cheapest).
    if (separated_along(corners, 6, {1, 0, 0}, m_pair, pad)) return true;
    if (separated_along(corners, 6, {0, 1, 0}, m_pair, pad)) return true;
    if (separated_along(corners, 6, {0, 0, 1}, m_pair, pad)) return true;

    // Triangle normals at t0, t_mid, t1.
    const double tm = 0.5 * (t0 + t1);
    const Vec3 atm = v_lerp(a0, a1, tm), btm = v_lerp(b0, b1, tm), ctm = v_lerp(c0, c1, tm);
    const Vec3 n_mid = v_cross(v_sub(btm, atm), v_sub(ctm, atm));
    if (separated_along(corners, 6, n_mid, m_pair, pad)) return true;
    const Vec3 n0 = v_cross(v_sub(bt0, at0), v_sub(ct0, at0));
    if (separated_along(corners, 6, n0, m_pair, pad)) return true;
    const Vec3 n1 = v_cross(v_sub(bt1, at1), v_sub(ct1, at1));
    if (separated_along(corners, 6, n1, m_pair, pad)) return true;

    // Edge-outward planes at t_mid (separates point outside triangle in triangle plane!).
    const Vec3 e01 = v_sub(btm, atm), e12 = v_sub(ctm, btm), e20 = v_sub(atm, ctm);
    if (separated_along(corners, 6, v_cross(n_mid, e01), m_pair, pad)) return true;
    if (separated_along(corners, 6, v_cross(n_mid, e12), m_pair, pad)) return true;
    if (separated_along(corners, 6, v_cross(n_mid, e20), m_pair, pad)) return true;

    // Centroid-to-point direction at t_mid.
    const Vec3 ptm = v_lerp(p0, p1, tm);
    const Vec3 tri_c = {(atm.x + btm.x + ctm.x) / 3.0, (atm.y + btm.y + ctm.y) / 3.0, (atm.z + btm.z + ctm.z) / 3.0};
    if (separated_along(corners, 6, v_sub(ptm, tri_c), m_pair, pad)) return true;

    return false;
}

bool vf_interval_separated_rec(
    const Vec3& p0, const Vec3& a0, const Vec3& b0, const Vec3& c0,
    const Vec3& p1, const Vec3& a1, const Vec3& b1, const Vec3& c1,
    double t0, double t1, double m_pair, double pad, int depth) {
    if (vf_interval_separated(p0, a0, b0, c0, p1, a1, b1, c1, t0, t1, m_pair, pad)) return true;
    if (depth <= 0) return false;
    const double tm = 0.5 * (t0 + t1);
    return vf_interval_separated_rec(p0, a0, b0, c0, p1, a1, b1, c1, t0, tm, m_pair, pad, depth - 1) &&
           vf_interval_separated_rec(p0, a0, b0, c0, p1, a1, b1, c1, tm, t1, m_pair, pad, depth - 1);
}

bool ee_interval_separated(
    const Vec3& a0, const Vec3& b0, const Vec3& c0, const Vec3& d0,
    const Vec3& a1, const Vec3& b1, const Vec3& c1, const Vec3& d1,
    double t0, double t1, double m_pair, double pad) {
    const Vec3 at0 = v_lerp(a0, a1, t0), bt0 = v_lerp(b0, b1, t0), ct0 = v_lerp(c0, c1, t0), dt0 = v_lerp(d0, d1, t0);
    const Vec3 at1 = v_lerp(a0, a1, t1), bt1 = v_lerp(b0, b1, t1), ct1 = v_lerp(c0, c1, t1), dt1 = v_lerp(d0, d1, t1);

    const Vec3 corners[8] = {
        v_sub(at0, ct0), v_sub(at0, dt0), v_sub(bt0, ct0), v_sub(bt0, dt0),
        v_sub(at1, ct1), v_sub(at1, dt1), v_sub(bt1, ct1), v_sub(bt1, dt1),
    };

    if (separated_along(corners, 8, {1, 0, 0}, m_pair, pad)) return true;
    if (separated_along(corners, 8, {0, 1, 0}, m_pair, pad)) return true;
    if (separated_along(corners, 8, {0, 0, 1}, m_pair, pad)) return true;

    const double tm = 0.5 * (t0 + t1);
    const Vec3 atm = v_lerp(a0, a1, tm), btm = v_lerp(b0, b1, tm), ctm = v_lerp(c0, c1, tm), dtm = v_lerp(d0, d1, tm);
    const Vec3 e1m = v_sub(btm, atm), e2m = v_sub(dtm, ctm);
    const Vec3 n_mid = v_cross(e1m, e2m);
    if (separated_along(corners, 8, n_mid, m_pair, pad)) return true;
    if (separated_along(corners, 8, v_cross(v_sub(bt0, at0), v_sub(dt0, ct0)), m_pair, pad)) return true;
    if (separated_along(corners, 8, v_cross(v_sub(bt1, at1), v_sub(dt1, ct1)), m_pair, pad)) return true;

    // Midpoint-to-midpoint direction and edge directions.
    const Vec3 m1 = {0.5 * (atm.x + btm.x), 0.5 * (atm.y + btm.y), 0.5 * (atm.z + btm.z)};
    const Vec3 m2 = {0.5 * (ctm.x + dtm.x), 0.5 * (ctm.y + dtm.y), 0.5 * (ctm.z + dtm.z)};
    if (separated_along(corners, 8, v_sub(m1, m2), m_pair, pad)) return true;
    if (separated_along(corners, 8, e1m, m_pair, pad)) return true;
    if (separated_along(corners, 8, e2m, m_pair, pad)) return true;
    if (separated_along(corners, 8, v_cross(n_mid, e1m), m_pair, pad)) return true;
    if (separated_along(corners, 8, v_cross(n_mid, e2m), m_pair, pad)) return true;

    return false;
}

bool ee_interval_separated_rec(
    const Vec3& a0, const Vec3& b0, const Vec3& c0, const Vec3& d0,
    const Vec3& a1, const Vec3& b1, const Vec3& c1, const Vec3& d1,
    double t0, double t1, double m_pair, double pad, int depth) {
    if (ee_interval_separated(a0, b0, c0, d0, a1, b1, c1, d1, t0, t1, m_pair, pad)) return true;
    if (depth <= 0) return false;
    const double tm = 0.5 * (t0 + t1);
    return ee_interval_separated_rec(a0, b0, c0, d0, a1, b1, c1, d1, t0, tm, m_pair, pad, depth - 1) &&
           ee_interval_separated_rec(a0, b0, c0, d0, a1, b1, c1, d1, tm, t1, m_pair, pad, depth - 1);
}

void sort_by_bucket(std::vector<std::array<int32_t, 3>>& v) {
    if (v.size() <= 1) return;
    size_t counts[K_FINE] = {};
    for (const auto& item : v) {
        counts[item[2]]++;
    }
    size_t offsets[K_FINE];
    size_t acc = 0;
    for (int k = 0; k < K_FINE; ++k) {
        offsets[k] = acc;
        acc += counts[k];
    }
    std::vector<std::array<int32_t, 3>> sorted(v.size());
    for (const auto& item : v) {
        sorted[offsets[item[2]]++] = item;
    }
    v.swap(sorted);
}

bool static_tri_separated(const Vec3 a[3], const Vec3 b[3]) {
    double m = 0.0;
    for (int i = 0; i < 3; ++i) {
        m = std::max(m, max_abs_vec(a[i]));
        m = std::max(m, max_abs_vec(b[i]));
    }
    auto sep = [&](const Vec3& n_raw) -> bool {
        Vec3 n;
        double n1 = 0.0;
        if (!rescale_normal_pow2(n_raw, n, n1)) return false;
        const double tol = 128.0 * DBL_EPSILON * n1 * m + 1e-280;
        if (!std::isfinite(tol)) return false;
        double amin = INF, amax = -INF, bmin = INF, bmax = -INF;
        for (int i = 0; i < 3; ++i) {
            const double da = v_dot(n, a[i]);
            const double db = v_dot(n, b[i]);
            if (!std::isfinite(da) || !std::isfinite(db)) return false;
            amin = std::min(amin, da); amax = std::max(amax, da);
            bmin = std::min(bmin, db); bmax = std::max(bmax, db);
        }
        return (amax + tol < bmin) || (bmax + tol < amin);
    };
    if (sep(v_cross(v_sub(a[1], a[0]), v_sub(a[2], a[0])))) return true;
    if (sep(v_cross(v_sub(b[1], b[0]), v_sub(b[2], b[0])))) return true;
    return false;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cerr << "usage: judge_ccd candidates <in.g3cc> --bin-out <out.g3cd> [--pad P] [--max-substep K] [--brute-force] [--no-prefilter] [--no-static]\n";
        return 2;
    }
    const std::string cmd = argv[1];
    const std::string in_path = argv[2];
    if (cmd != "candidates") {
        std::cerr << "unknown command: " << cmd << "\n";
        return 2;
    }

    std::string out_path;
    double pad = 0.0;
    int max_substep = K_FINE - 1;
    bool brute_force = false;
    bool use_prefilter = true;
    bool do_static = true;

    for (int i = 3; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--bin-out" && i + 1 < argc) {
            out_path = argv[++i];
        } else if (arg == "--pad" && i + 1 < argc) {
            pad = std::stod(argv[++i]);
            if (!(pad >= 0.0) || !std::isfinite(pad)) {
                std::cerr << "invalid --pad\n";
                return 2;
            }
        } else if (arg == "--max-substep" && i + 1 < argc) {
            max_substep = std::stoi(argv[++i]);
            if (max_substep < 0 || max_substep >= K_FINE) {
                std::cerr << "invalid --max-substep (must be 0.." << (K_FINE - 1) << ")\n";
                return 2;
            }
        } else if (arg == "--brute-force") {
            brute_force = true;
            use_prefilter = false;
        } else if (arg == "--no-prefilter") {
            use_prefilter = false;
        } else if (arg == "--no-static") {
            do_static = false;
        } else {
            std::cerr << "unknown argument: " << arg << "\n";
            return 2;
        }
    }
    if (out_path.empty()) {
        std::cerr << "missing --bin-out\n";
        return 2;
    }

    SceneData scene;
    std::string err;
    if (!load_g3cc(in_path, scene, err)) {
        std::cerr << "load error: " << err << "\n";
        return 1;
    }

    std::vector<std::array<int32_t, 3>> vf_a_out;
    std::vector<std::array<int32_t, 3>> vf_b_out;
    std::vector<std::array<int32_t, 3>> ee_out;
    std::vector<std::array<int32_t, 2>> static_out;
    uint64_t bvh_vf_a = 0, bvh_vf_b = 0, bvh_ee = 0;

    if (brute_force) {
        vf_a_out.reserve(size_t(scene.a.nV) * size_t(scene.b.nT));
        for (uint32_t va = 0; va < scene.a.nV; ++va)
            for (uint32_t tb = 0; tb < scene.b.nT; ++tb)
                vf_a_out.push_back({static_cast<int32_t>(va), static_cast<int32_t>(tb), 0});
        vf_b_out.reserve(size_t(scene.b.nV) * size_t(scene.a.nT));
        for (uint32_t vb = 0; vb < scene.b.nV; ++vb)
            for (uint32_t ta = 0; ta < scene.a.nT; ++ta)
                vf_b_out.push_back({static_cast<int32_t>(vb), static_cast<int32_t>(ta), 0});
        ee_out.reserve(size_t(scene.a.nE) * size_t(scene.b.nE));
        for (uint32_t ea = 0; ea < scene.a.nE; ++ea)
            for (uint32_t eb = 0; eb < scene.b.nE; ++eb)
                ee_out.push_back({static_cast<int32_t>(ea), static_cast<int32_t>(eb), 0});
        bvh_vf_a = vf_a_out.size();
        bvh_vf_b = vf_b_out.size();
        bvh_ee = ee_out.size();
        if (do_static) {
            static_out.reserve(size_t(scene.a.nT) * size_t(scene.b.nT));
            for (uint32_t ta = 0; ta < scene.a.nT; ++ta)
                for (uint32_t tb = 0; tb < scene.b.nT; ++tb)
                    static_out.push_back({static_cast<int32_t>(ta), static_cast<int32_t>(tb)});
        }
    } else {
        // Widen mesh A's vertex boxes by pad (mesh B unpadded), so overlapping A and B boxes
        // strictly enclose all pairs within L_inf distance <= pad.
        const auto vboxes_a = build_vertex_boxes(scene.a, pad);
        const auto vboxes_b = build_vertex_boxes(scene.b, 0.0);
        const auto tboxes_a = build_tri_boxes(scene.a, vboxes_a);
        const auto tboxes_b = build_tri_boxes(scene.b, vboxes_b);
        const auto eboxes_a = build_edge_boxes(scene.a, vboxes_a);
        const auto eboxes_b = build_edge_boxes(scene.b, vboxes_b);

        SubBvh bvh_tb, bvh_ta, bvh_eb;
        bvh_tb.build(tboxes_b);
        bvh_ta.build(tboxes_a);
        bvh_eb.build(eboxes_b);

        const int max_coarse = max_substep / K_FINE_PER_COARSE;
        const uint32_t coarse_cap_mask = (max_coarse >= K_SUB - 1) ? 0xFFFFu : ((1u << (max_coarse + 1)) - 1u);

        auto earliest_vf_substep = [&](const MeshData& mp, int32_t vid, const MeshData& mt, int32_t tid, uint32_t mask) -> int32_t {
            mask &= coarse_cap_mask;
            if (mask == 0u) return -1;
            if (!use_prefilter) {
                for (int kc = 0; kc <= max_coarse; ++kc) {
                    if (mask & (1u << kc)) return kc * K_FINE_PER_COARSE;
                }
                return -1;
            }
            const auto& tri = mt.tris[tid];
            const Vec3 &p0 = mp.start[vid], &p1 = mp.end[vid];
            const Vec3 &a0 = mt.start[tri[0]], &a1 = mt.end[tri[0]];
            const Vec3 &b0 = mt.start[tri[1]], &b1 = mt.end[tri[1]];
            const Vec3 &c0 = mt.start[tri[2]], &c1 = mt.end[tri[2]];
            const double m_pair = std::max({
                max_abs_vec(p0), max_abs_vec(p1),
                max_abs_vec(a0), max_abs_vec(a1),
                max_abs_vec(b0), max_abs_vec(b1),
                max_abs_vec(c0), max_abs_vec(c1),
            });
            for (int kc = 0; kc <= max_coarse; ++kc) {
                if ((mask & (1u << kc)) == 0u) continue;
                // Quick coarse 1/16 reject before descending into 4 fine 1/64 buckets
                const double ct0 = static_cast<double>(kc) / static_cast<double>(K_SUB);
                const double ct1 = static_cast<double>(kc + 1) / static_cast<double>(K_SUB);
                if (vf_interval_separated(p0, a0, b0, c0, p1, a1, b1, c1, ct0, ct1, m_pair, pad)) continue;
                for (int j = 0; j < K_FINE_PER_COARSE; ++j) {
                    const int kf = kc * K_FINE_PER_COARSE + j;
                    if (kf > max_substep) break;
                    const double ft0 = static_cast<double>(kf) / static_cast<double>(K_FINE);
                    const double ft1 = static_cast<double>(kf + 1) / static_cast<double>(K_FINE);
                    if (!vf_interval_separated_rec(p0, a0, b0, c0, p1, a1, b1, c1, ft0, ft1, m_pair, pad, BISECT_DEPTH)) {
                        return kf;
                    }
                }
            }
            return -1;
        };

        // 1. A_verts vs B_tris
        for (uint32_t va = 0; va < scene.a.nV; ++va) {
            bvh_tb.query(vboxes_a[va], tboxes_b, [&](int32_t tb, uint32_t mask) {
                if ((mask & coarse_cap_mask) == 0u) return;
                ++bvh_vf_a;
                const int32_t kf = earliest_vf_substep(scene.a, static_cast<int32_t>(va), scene.b, tb, mask);
                if (kf >= 0) {
                    vf_a_out.push_back({static_cast<int32_t>(va), tb, kf});
                }
            });
        }

        // 2. B_verts vs A_tris
        for (uint32_t vb = 0; vb < scene.b.nV; ++vb) {
            bvh_ta.query(vboxes_b[vb], tboxes_a, [&](int32_t ta, uint32_t mask) {
                if ((mask & coarse_cap_mask) == 0u) return;
                ++bvh_vf_b;
                const int32_t kf = earliest_vf_substep(scene.b, static_cast<int32_t>(vb), scene.a, ta, mask);
                if (kf >= 0) {
                    vf_b_out.push_back({static_cast<int32_t>(vb), ta, kf});
                }
            });
        }

        // 3. A_edges vs B_edges
        for (uint32_t ea = 0; ea < scene.a.nE; ++ea) {
            const auto& e0 = scene.a.edges[ea];
            const Vec3 &a0 = scene.a.start[e0[0]], &a1 = scene.a.end[e0[0]];
            const Vec3 &b0 = scene.a.start[e0[1]], &b1 = scene.a.end[e0[1]];
            const double ma = std::max({max_abs_vec(a0), max_abs_vec(a1), max_abs_vec(b0), max_abs_vec(b1)});
            bvh_eb.query(eboxes_a[ea], eboxes_b, [&](int32_t eb, uint32_t mask) {
                mask &= coarse_cap_mask;
                if (mask == 0u) return;
                ++bvh_ee;
                if (!use_prefilter) {
                    for (int kc = 0; kc <= max_coarse; ++kc) {
                        if (mask & (1u << kc)) {
                            ee_out.push_back({static_cast<int32_t>(ea), eb, kc * K_FINE_PER_COARSE});
                            return;
                        }
                    }
                    return;
                }
                const auto& e1 = scene.b.edges[eb];
                const Vec3 &c0 = scene.b.start[e1[0]], &c1 = scene.b.end[e1[0]];
                const Vec3 &d0 = scene.b.start[e1[1]], &d1 = scene.b.end[e1[1]];
                const double m_pair = std::max({ma, max_abs_vec(c0), max_abs_vec(c1), max_abs_vec(d0), max_abs_vec(d1)});
                for (int kc = 0; kc <= max_coarse; ++kc) {
                    if ((mask & (1u << kc)) == 0u) continue;
                    const double ct0 = static_cast<double>(kc) / static_cast<double>(K_SUB);
                    const double ct1 = static_cast<double>(kc + 1) / static_cast<double>(K_SUB);
                    if (ee_interval_separated(a0, b0, c0, d0, a1, b1, c1, d1, ct0, ct1, m_pair, pad)) continue;
                    for (int j = 0; j < K_FINE_PER_COARSE; ++j) {
                        const int kf = kc * K_FINE_PER_COARSE + j;
                        if (kf > max_substep) break;
                        const double ft0 = static_cast<double>(kf) / static_cast<double>(K_FINE);
                        const double ft1 = static_cast<double>(kf + 1) / static_cast<double>(K_FINE);
                        if (!ee_interval_separated_rec(a0, b0, c0, d0, a1, b1, c1, d1, ft0, ft1, m_pair, pad, BISECT_DEPTH)) {
                            ee_out.push_back({static_cast<int32_t>(ea), eb, kf});
                            return;
                        }
                    }
                }
            });
        }

        sort_by_bucket(vf_a_out);
        sort_by_bucket(vf_b_out);
        sort_by_bucket(ee_out);

        // 4. Static t=0 triangle-triangle piercing candidates (exact AABB + sound separating plane).
        if (do_static && scene.a.nT > 0 && scene.b.nT > 0) {
            std::vector<Aabb> sa_boxes(scene.a.nT), sb_boxes(scene.b.nT);
            for (uint32_t i = 0; i < scene.a.nT; ++i) {
                Aabb b = Aabb::empty();
                for (int k = 0; k < 3; ++k) {
                    const Vec3& v = scene.a.start[scene.a.tris[i][k]];
                    const double p[3] = {v.x, v.y, v.z};
                    b.expand_point(p);
                }
                sa_boxes[i] = b;
            }
            for (uint32_t i = 0; i < scene.b.nT; ++i) {
                Aabb b = Aabb::empty();
                for (int k = 0; k < 3; ++k) {
                    const Vec3& v = scene.b.start[scene.b.tris[i][k]];
                    const double p[3] = {v.x, v.y, v.z};
                    b.expand_point(p);
                }
                sb_boxes[i] = b;
            }
            StaticBvh sbvh;
            sbvh.build(sb_boxes);
            for (uint32_t ta = 0; ta < scene.a.nT; ++ta) {
                const Vec3 pa[3] = {
                    scene.a.start[scene.a.tris[ta][0]],
                    scene.a.start[scene.a.tris[ta][1]],
                    scene.a.start[scene.a.tris[ta][2]],
                };
                sbvh.query(sa_boxes[ta], sb_boxes, [&](int32_t tb) {
                    const Vec3 pb[3] = {
                        scene.b.start[scene.b.tris[tb][0]],
                        scene.b.start[scene.b.tris[tb][1]],
                        scene.b.start[scene.b.tris[tb][2]],
                    };
                    if (!use_prefilter || !static_tri_separated(pa, pb)) {
                        static_out.push_back({static_cast<int32_t>(ta), tb});
                    }
                });
            }
        }
    }

    // Write binary output G3CD v2.
    std::ofstream out(out_path, std::ios::binary);
    if (!out) {
        std::cerr << "cannot open output file\n";
        return 1;
    }
    const char omagic[4] = {'G', '3', 'C', 'D'};
    const uint32_t over = 2;
    const uint64_t hdr[7] = {
        vf_a_out.size(), vf_b_out.size(), ee_out.size(), static_out.size(),
        bvh_vf_a, bvh_vf_b, bvh_ee,
    };
    out.write(omagic, 4);
    out.write(reinterpret_cast<const char*>(&over), 4);
    out.write(reinterpret_cast<const char*>(hdr), sizeof(hdr));
    if (!vf_a_out.empty()) out.write(reinterpret_cast<const char*>(vf_a_out.data()), vf_a_out.size() * 12);
    if (!vf_b_out.empty()) out.write(reinterpret_cast<const char*>(vf_b_out.data()), vf_b_out.size() * 12);
    if (!ee_out.empty()) out.write(reinterpret_cast<const char*>(ee_out.data()), ee_out.size() * 12);
    if (!static_out.empty()) out.write(reinterpret_cast<const char*>(static_out.data()), static_out.size() * 8);
    if (!out.good()) {
        std::cerr << "failed writing output file\n";
        return 1;
    }
    return 0;
}
