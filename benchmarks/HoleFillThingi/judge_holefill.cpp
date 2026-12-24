// Independent exact geometry, topology, self-intersection, and shape judge for HoleFillThingi (#3423, G2).
// Distributed under the Boost Software License, Version 1.0.
// Own C++17 code: shares ZERO code with geometry3Sharp and uses ZERO GPL/LGPL libraries.
//
// Exact predicates:
//   - Fast double-precision filter with exact power-of-2 rescaling (frexp/ldexp) and conservative error bound.
//   - Exact multi-precision integer (BigInt + dyadic exponent from IEEE-754 frexp) fallback for orient2d/orient3d,
//     giving mathematically exact triangle-triangle intersection checks with zero false positives/negatives.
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
#include <map>
#include <numeric>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace {

struct Vec3 {
    double x, y, z;
};

inline Vec3 operator-(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator+(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator*(double s, const Vec3& a) { return {s * a.x, s * a.y, s * a.z}; }
inline double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double norm2(const Vec3& a) { return dot(a, a); }
inline double norm(const Vec3& a) { return std::sqrt(norm2(a)); }

struct Tri {
    int a, b, c;
};

struct Mesh {
    std::vector<Vec3> V;
    std::vector<Tri> F;
};

bool read_g3hf(const std::string& path, Mesh& out, std::string& err) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) {
        err = "cannot open file";
        return false;
    }
    char magic[4];
    ifs.read(magic, 4);
    if (!ifs || std::memcmp(magic, "G3HF", 4) != 0) {
        err = "bad G3HF magic";
        return false;
    }
    uint32_t ver = 0;
    int32_t nv = 0, nt = 0;
    ifs.read(reinterpret_cast<char*>(&ver), 4);
    ifs.read(reinterpret_cast<char*>(&nv), 4);
    ifs.read(reinterpret_cast<char*>(&nt), 4);
    if (!ifs || ver != 1u || nv < 0 || nt < 0) {
        err = "bad G3HF header";
        return false;
    }
    out.V.resize(static_cast<size_t>(nv));
    out.F.resize(static_cast<size_t>(nt));
    if (nv > 0) {
        ifs.read(reinterpret_cast<char*>(out.V.data()), static_cast<std::streamsize>(nv) * 3 * sizeof(double));
    }
    if (nt > 0) {
        ifs.read(reinterpret_cast<char*>(out.F.data()), static_cast<std::streamsize>(nt) * 3 * sizeof(int32_t));
    }
    if (!ifs) {
        err = "truncated G3HF payload";
        return false;
    }
    return true;
}

bool read_loop_verts(const std::string& path, std::vector<int>& out) {
    std::ifstream ifs(path);
    if (!ifs) return false;
    int v;
    while (ifs >> v) out.push_back(v);
    return true;
}

// ============================================================================
// Exact Multi-Precision Dyadic Arithmetic (m * 2^e, base 2^30 limbs)
// ============================================================================
struct BigInt {
    static constexpr uint32_t BASE_BITS = 30;
    static constexpr uint32_t BASE = (1u << BASE_BITS);
    int sign = 0; // -1, 0, +1
    std::vector<uint32_t> d; // little-endian base 2^30

    BigInt() = default;
    static BigInt from_int64(int64_t x) {
        BigInt r;
        if (x == 0) return r;
        uint64_t u;
        if (x < 0) {
            r.sign = -1;
            u = static_cast<uint64_t>(-(x + 1)) + 1ULL;
        } else {
            r.sign = 1;
            u = static_cast<uint64_t>(x);
        }
        while (u > 0) {
            r.d.push_back(static_cast<uint32_t>(u & (BASE - 1u)));
            u >>= BASE_BITS;
        }
        return r;
    }

    void trim() {
        while (!d.empty() && d.back() == 0) d.pop_back();
        if (d.empty()) sign = 0;
    }

    static int cmp_abs(const BigInt& a, const BigInt& b) {
        if (a.d.size() != b.d.size()) return a.d.size() < b.d.size() ? -1 : 1;
        for (size_t i = a.d.size(); i-- > 0;) {
            if (a.d[i] != b.d[i]) return a.d[i] < b.d[i] ? -1 : 1;
        }
        return 0;
    }

    static BigInt add_abs(const BigInt& a, const BigInt& b) {
        BigInt r;
        size_t n = std::max(a.d.size(), b.d.size());
        r.d.resize(n, 0);
        uint64_t carry = 0;
        for (size_t i = 0; i < n; ++i) {
            uint64_t s = carry;
            if (i < a.d.size()) s += a.d[i];
            if (i < b.d.size()) s += b.d[i];
            r.d[i] = static_cast<uint32_t>(s & (BASE - 1u));
            carry = s >> BASE_BITS;
        }
        if (carry) r.d.push_back(static_cast<uint32_t>(carry));
        r.sign = r.d.empty() ? 0 : 1;
        r.trim();
        return r;
    }

    // Assumes |a| >= |b|
    static BigInt sub_abs(const BigInt& a, const BigInt& b) {
        BigInt r;
        r.d.resize(a.d.size(), 0);
        int64_t borrow = 0;
        for (size_t i = 0; i < a.d.size(); ++i) {
            int64_t diff = static_cast<int64_t>(a.d[i]) - borrow - (i < b.d.size() ? static_cast<int64_t>(b.d[i]) : 0);
            if (diff < 0) {
                diff += BASE;
                borrow = 1;
            } else {
                borrow = 0;
            }
            r.d[i] = static_cast<uint32_t>(diff);
        }
        r.sign = 1;
        r.trim();
        return r;
    }

    static BigInt add(const BigInt& a, const BigInt& b) {
        if (a.sign == 0) return b;
        if (b.sign == 0) return a;
        if (a.sign == b.sign) {
            BigInt r = add_abs(a, b);
            r.sign = a.sign;
            return r;
        }
        int c = cmp_abs(a, b);
        if (c == 0) return BigInt();
        if (c > 0) {
            BigInt r = sub_abs(a, b);
            r.sign = a.sign;
            return r;
        }
        BigInt r = sub_abs(b, a);
        r.sign = b.sign;
        return r;
    }

    static BigInt sub(const BigInt& a, const BigInt& b) {
        BigInt nb = b;
        nb.sign = -nb.sign;
        return add(a, nb);
    }

    static BigInt mul(const BigInt& a, const BigInt& b) {
        if (a.sign == 0 || b.sign == 0) return BigInt();
        BigInt r;
        r.d.assign(a.d.size() + b.d.size(), 0);
        for (size_t i = 0; i < a.d.size(); ++i) {
            uint64_t carry = 0;
            uint64_t ai = a.d[i];
            for (size_t j = 0; j < b.d.size(); ++j) {
                uint64_t cur = r.d[i + j] + ai * b.d[j] + carry;
                r.d[i + j] = static_cast<uint32_t>(cur & (BASE - 1u));
                carry = cur >> BASE_BITS;
            }
            size_t k = i + b.d.size();
            while (carry > 0) {
                uint64_t cur = r.d[k] + carry;
                r.d[k] = static_cast<uint32_t>(cur & (BASE - 1u));
                carry = cur >> BASE_BITS;
                ++k;
            }
        }
        r.sign = a.sign * b.sign;
        r.trim();
        return r;
    }

    BigInt shl(int bits) const {
        if (sign == 0 || bits <= 0) return *this;
        int whole = bits / static_cast<int>(BASE_BITS);
        int rem = bits % static_cast<int>(BASE_BITS);
        BigInt r;
        r.sign = sign;
        r.d.assign(static_cast<size_t>(whole) + d.size() + 1, 0);
        uint32_t carry = 0;
        for (size_t i = 0; i < d.size(); ++i) {
            uint64_t val = (static_cast<uint64_t>(d[i]) << rem) | carry;
            r.d[static_cast<size_t>(whole) + i] = static_cast<uint32_t>(val & (BASE - 1u));
            carry = static_cast<uint32_t>(val >> BASE_BITS);
        }
        if (carry) r.d[static_cast<size_t>(whole) + d.size()] = carry;
        r.trim();
        return r;
    }
};

struct Dyadic {
    BigInt m;
    int e = 0; // value = m * 2^e

    Dyadic() = default;
    static Dyadic from_double(double x) {
        Dyadic r;
        if (x == 0.0) return r;
        int exp = 0;
        double frac = std::frexp(x, &exp);
        int64_t mant = static_cast<int64_t>(std::ldexp(frac, 53));
        r.m = BigInt::from_int64(mant);
        r.e = exp - 53;
        return r;
    }

    int sign() const { return m.sign; }
};

Dyadic d_add(const Dyadic& a, const Dyadic& b) {
    if (a.m.sign == 0) return b;
    if (b.m.sign == 0) return a;
    Dyadic r;
    if (a.e == b.e) {
        r.m = BigInt::add(a.m, b.m);
        r.e = r.m.sign == 0 ? 0 : a.e;
    } else if (a.e > b.e) {
        r.m = BigInt::add(a.m.shl(a.e - b.e), b.m);
        r.e = r.m.sign == 0 ? 0 : b.e;
    } else {
        r.m = BigInt::add(a.m, b.m.shl(b.e - a.e));
        r.e = r.m.sign == 0 ? 0 : a.e;
    }
    return r;
}

Dyadic d_sub(const Dyadic& a, const Dyadic& b) {
    Dyadic nb = b;
    nb.m.sign = -nb.m.sign;
    return d_add(a, nb);
}

Dyadic d_mul(const Dyadic& a, const Dyadic& b) {
    if (a.m.sign == 0 || b.m.sign == 0) return Dyadic();
    Dyadic r;
    r.m = BigInt::mul(a.m, b.m);
    r.e = r.m.sign == 0 ? 0 : (a.e + b.e);
    return r;
}

// ============================================================================
// Exact Filtered Geometric Predicates: orient2d & orient3d
// ============================================================================
int orient2d_exact(double ax, double ay, double bx, double by, double cx, double cy) {
    // Fast conservative double filter with exact power-of-2 rescaling
    double dax = ax - cx, day = ay - cy;
    double dbx = bx - cx, dby = by - cy;
    double m = std::max(std::max(std::fabs(dax), std::fabs(day)),
                        std::max(std::fabs(dbx), std::fabs(dby)));
    if (m == 0.0) return 0;
    if (std::isfinite(m)) {
        int e = 0;
        std::frexp(m, &e);
        double s_ax = std::ldexp(ax, -e), s_ay = std::ldexp(ay, -e);
        double s_bx = std::ldexp(bx, -e), s_by = std::ldexp(by, -e);
        double s_cx = std::ldexp(cx, -e), s_cy = std::ldexp(cy, -e);
        double ux = s_ax - s_cx, uy = s_ay - s_cy;
        double vx = s_bx - s_cx, vy = s_by - s_cy;
        double det = ux * vy - uy * vx;
        double perm = std::fabs(ux * vy) + std::fabs(uy * vx);
        double err = 16.0 * DBL_EPSILON * perm + 16.0 * DBL_EPSILON * DBL_EPSILON;
        if (det > err) return 1;
        if (det < -err) return -1;
    }
    Dyadic ux = d_sub(Dyadic::from_double(ax), Dyadic::from_double(cx));
    Dyadic uy = d_sub(Dyadic::from_double(ay), Dyadic::from_double(cy));
    Dyadic vx = d_sub(Dyadic::from_double(bx), Dyadic::from_double(cx));
    Dyadic vy = d_sub(Dyadic::from_double(by), Dyadic::from_double(cy));
    Dyadic det = d_sub(d_mul(ux, vy), d_mul(uy, vx));
    return det.sign();
}

// orient3d(a, b, c, d) = sign(det([a-d, b-d, c-d])) = sign(((a-d) x (b-d)) . (c-d))
int orient3d_exact(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
    double m = std::max({
        std::fabs(a.x - d.x), std::fabs(a.y - d.y), std::fabs(a.z - d.z),
        std::fabs(b.x - d.x), std::fabs(b.y - d.y), std::fabs(b.z - d.z),
        std::fabs(c.x - d.x), std::fabs(c.y - d.y), std::fabs(c.z - d.z)
    });
    if (m == 0.0) return 0;
    if (std::isfinite(m)) {
        int e = 0;
        std::frexp(m, &e);
        auto sc = [e](const Vec3& p) -> Vec3 {
            return {std::ldexp(p.x, -e), std::ldexp(p.y, -e), std::ldexp(p.z, -e)};
        };
        Vec3 sd = sc(d);
        Vec3 u = sc(a) - sd, v = sc(b) - sd, w = sc(c) - sd;
        double c0 = v.y * w.z - v.z * w.y;
        double c1 = v.z * w.x - v.x * w.z;
        double c2 = v.x * w.y - v.y * w.x;
        double det = u.x * c0 + u.y * c1 + u.z * c2;
        double perm =
            std::fabs(u.x) * (std::fabs(v.y * w.z) + std::fabs(v.z * w.y)) +
            std::fabs(u.y) * (std::fabs(v.z * w.x) + std::fabs(v.x * w.z)) +
            std::fabs(u.z) * (std::fabs(v.x * w.y) + std::fabs(v.y * w.x));
        double err = 64.0 * DBL_EPSILON * perm + 64.0 * DBL_EPSILON * DBL_EPSILON;
        if (det > err) return 1;
        if (det < -err) return -1;
    }
    Dyadic ax = Dyadic::from_double(a.x), ay = Dyadic::from_double(a.y), az = Dyadic::from_double(a.z);
    Dyadic bx = Dyadic::from_double(b.x), by = Dyadic::from_double(b.y), bz = Dyadic::from_double(b.z);
    Dyadic cx = Dyadic::from_double(c.x), cy = Dyadic::from_double(c.y), cz = Dyadic::from_double(c.z);
    Dyadic dx = Dyadic::from_double(d.x), dy = Dyadic::from_double(d.y), dz = Dyadic::from_double(d.z);
    Dyadic ux = d_sub(ax, dx), uy = d_sub(ay, dy), uz = d_sub(az, dz);
    Dyadic vx = d_sub(bx, dx), vy = d_sub(by, dy), vz = d_sub(bz, dz);
    Dyadic wx = d_sub(cx, dx), wy = d_sub(cy, dy), wz = d_sub(cz, dz);
    Dyadic c0 = d_sub(d_mul(vy, wz), d_mul(vz, wy));
    Dyadic c1 = d_sub(d_mul(vz, wx), d_mul(vx, wz));
    Dyadic c2 = d_sub(d_mul(vx, wy), d_mul(vy, wx));
    Dyadic det = d_add(d_add(d_mul(ux, c0), d_mul(uy, c1)), d_mul(uz, c2));
    return det.sign();
}

// Project 3D point to 2D by dropping axis drop_axis (0=x->yz, 1=y->zx, 2=z->xy)
inline std::pair<double, double> proj2d(const Vec3& p, int drop_axis) {
    if (drop_axis == 0) return {p.y, p.z};
    if (drop_axis == 1) return {p.z, p.x};
    return {p.x, p.y};
}

// Find a projection plane where triangle (a, b, c) has non-zero exact 2D area.
// Returns drop_axis in {0,1,2}, or -1 if collinear/degenerate in 3D.
int non_degen_proj_axis(const Vec3& a, const Vec3& b, const Vec3& c) {
    // Prefer axis of largest double normal component first for speed
    Vec3 n = cross(b - a, c - a);
    int order[3] = {2, 0, 1};
    double ax = std::fabs(n.x), ay = std::fabs(n.y), az = std::fabs(n.z);
    if (ax >= ay && ax >= az) { order[0] = 0; order[1] = 1; order[2] = 2; }
    else if (ay >= ax && ay >= az) { order[0] = 1; order[1] = 2; order[2] = 0; }
    else { order[0] = 2; order[1] = 0; order[2] = 1; }
    for (int k = 0; k < 3; ++k) {
        int d = order[k];
        auto pa = proj2d(a, d), pb = proj2d(b, d), pc = proj2d(c, d);
        if (orient2d_exact(pa.first, pa.second, pb.first, pb.second, pc.first, pc.second) != 0)
            return d;
    }
    return -1;
}

bool on_seg2d_closed(double px, double py, double ax, double ay, double bx, double by) {
    if (orient2d_exact(ax, ay, bx, by, px, py) != 0) return false;
    return px >= std::min(ax, bx) && px <= std::max(ax, bx) &&
           py >= std::min(ay, by) && py <= std::max(ay, by);
}

bool seg2d_intersect_closed(double ax, double ay, double bx, double by,
                            double cx, double cy, double dx, double dy) {
    int o1 = orient2d_exact(ax, ay, bx, by, cx, cy);
    int o2 = orient2d_exact(ax, ay, bx, by, dx, dy);
    int o3 = orient2d_exact(cx, cy, dx, dy, ax, ay);
    int o4 = orient2d_exact(cx, cy, dx, dy, bx, by);
    if (o1 * o2 < 0 && o3 * o4 < 0) return true;
    if (o1 == 0 && on_seg2d_closed(cx, cy, ax, ay, bx, by)) return true;
    if (o2 == 0 && on_seg2d_closed(dx, dy, ax, ay, bx, by)) return true;
    if (o3 == 0 && on_seg2d_closed(ax, ay, cx, cy, dx, dy)) return true;
    if (o4 == 0 && on_seg2d_closed(bx, by, cx, cy, dx, dy)) return true;
    return false;
}

bool point_in_tri2d_closed(double px, double py,
                           double ax, double ay, double bx, double by, double cx, double cy) {
    int o = orient2d_exact(ax, ay, bx, by, cx, cy);
    if (o == 0) {
        return on_seg2d_closed(px, py, ax, ay, bx, by) ||
               on_seg2d_closed(px, py, bx, by, cx, cy) ||
               on_seg2d_closed(px, py, cx, cy, ax, ay);
    }
    int o1 = orient2d_exact(ax, ay, bx, by, px, py);
    int o2 = orient2d_exact(bx, by, cx, cy, px, py);
    int o3 = orient2d_exact(cx, cy, ax, ay, px, py);
    if (o > 0) return o1 >= 0 && o2 >= 0 && o3 >= 0;
    return o1 <= 0 && o2 <= 0 && o3 <= 0;
}

bool seg2d_tri2d_intersect_closed(double px, double py, double qx, double qy,
                                  double ax, double ay, double bx, double by, double cx, double cy) {
    if (point_in_tri2d_closed(px, py, ax, ay, bx, by, cx, cy)) return true;
    if (point_in_tri2d_closed(qx, qy, ax, ay, bx, by, cx, cy)) return true;
    if (seg2d_intersect_closed(px, py, qx, qy, ax, ay, bx, by)) return true;
    if (seg2d_intersect_closed(px, py, qx, qy, bx, by, cx, cy)) return true;
    if (seg2d_intersect_closed(px, py, qx, qy, cx, cy, ax, ay)) return true;
    return false;
}

bool tri2d_tri2d_intersect_closed(const Vec3& a0, const Vec3& a1, const Vec3& a2,
                                  const Vec3& b0, const Vec3& b1, const Vec3& b2, int drop) {
    auto A0 = proj2d(a0, drop), A1 = proj2d(a1, drop), A2 = proj2d(a2, drop);
    auto B0 = proj2d(b0, drop), B1 = proj2d(b1, drop), B2 = proj2d(b2, drop);
    if (point_in_tri2d_closed(A0.first, A0.second, B0.first, B0.second, B1.first, B1.second, B2.first, B2.second)) return true;
    if (point_in_tri2d_closed(A1.first, A1.second, B0.first, B0.second, B1.first, B1.second, B2.first, B2.second)) return true;
    if (point_in_tri2d_closed(A2.first, A2.second, B0.first, B0.second, B1.first, B1.second, B2.first, B2.second)) return true;
    if (point_in_tri2d_closed(B0.first, B0.second, A0.first, A0.second, A1.first, A1.second, A2.first, A2.second)) return true;
    if (point_in_tri2d_closed(B1.first, B1.second, A0.first, A0.second, A1.first, A1.second, A2.first, A2.second)) return true;
    if (point_in_tri2d_closed(B2.first, B2.second, A0.first, A0.second, A1.first, A1.second, A2.first, A2.second)) return true;
    std::pair<double, double> EA[3][2] = {{A0, A1}, {A1, A2}, {A2, A0}};
    std::pair<double, double> EB[3][2] = {{B0, B1}, {B1, B2}, {B2, B0}};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            if (seg2d_intersect_closed(EA[i][0].first, EA[i][0].second, EA[i][1].first, EA[i][1].second,
                                       EB[j][0].first, EB[j][0].second, EB[j][1].first, EB[j][1].second))
                return true;
    return false;
}

bool seg3d_seg3d_intersect_closed(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
    if (orient3d_exact(a, b, c, d) != 0) return false;
    // Coplanar in 3D: test all 3 coordinate projections; closed segments in a plane intersect
    // iff their projections intersect in ALL 3 coordinate planes.
    for (int drop = 0; drop < 3; ++drop) {
        auto A = proj2d(a, drop), B = proj2d(b, drop), C = proj2d(c, drop), D = proj2d(d, drop);
        if (!seg2d_intersect_closed(A.first, A.second, B.first, B.second, C.first, C.second, D.first, D.second))
            return false;
    }
    return true;
}

// Exact closed segment PQ vs closed triangle ABC intersection in 3D
bool seg3d_tri3d_intersect_closed(const Vec3& p, const Vec3& q,
                                  const Vec3& a, const Vec3& b, const Vec3& c) {
    int drop = non_degen_proj_axis(a, b, c);
    if (drop < 0) {
        // Triangle ABC is collinear in 3D: union of its 3 edges
        return seg3d_seg3d_intersect_closed(p, q, a, b) ||
               seg3d_seg3d_intersect_closed(p, q, b, c) ||
               seg3d_seg3d_intersect_closed(p, q, c, a);
    }
    int sp = orient3d_exact(a, b, c, p);
    int sq = orient3d_exact(a, b, c, q);
    if (sp > 0 && sq > 0) return false;
    if (sp < 0 && sq < 0) return false;
    auto A = proj2d(a, drop), B = proj2d(b, drop), C = proj2d(c, drop);
    if (sp == 0 && sq == 0) {
        auto P = proj2d(p, drop), Q = proj2d(q, drop);
        return seg2d_tri2d_intersect_closed(P.first, P.second, Q.first, Q.second,
                                            A.first, A.second, B.first, B.second, C.first, C.second);
    }
    if (sp == 0) {
        auto P = proj2d(p, drop);
        return point_in_tri2d_closed(P.first, P.second, A.first, A.second, B.first, B.second, C.first, C.second);
    }
    if (sq == 0) {
        auto Q = proj2d(q, drop);
        return point_in_tri2d_closed(Q.first, Q.second, A.first, A.second, B.first, B.second, C.first, C.second);
    }
    // Strictly straddling plane ABC. Orient (P0, Q0) so orient3d(a,b,c,P0) < 0 and orient3d(a,b,c,Q0) > 0.
    // With this orientation, P0Q0 pierces closed triangle ABC iff orient3d(a,b,P0,Q0) >= 0,
    // orient3d(b,c,P0,Q0) >= 0, orient3d(c,a,P0,Q0) >= 0.
    const Vec3& P0 = (sp < 0) ? p : q;
    const Vec3& Q0 = (sp < 0) ? q : p;
    int e0 = orient3d_exact(a, b, P0, Q0);
    if (e0 < 0) return false;
    int e1 = orient3d_exact(b, c, P0, Q0);
    if (e1 < 0) return false;
    int e2 = orient3d_exact(c, a, P0, Q0);
    if (e2 < 0) return false;
    return true;
}

// Exact improper triangle-triangle intersection test for mesh triangles (by vertex indices).
bool tri_tri_improper_intersect(const Mesh& M, const Tri& t1, const Tri& t2) {
    int v1[3] = {t1.a, t1.b, t1.c};
    int v2[3] = {t2.a, t2.b, t2.c};
    int s1[3], s2[3], nshared = 0;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            if (v1[i] == v2[j]) {
                s1[nshared] = i;
                s2[nshared] = j;
                ++nshared;
            }
        }
    }
    if (nshared >= 3) return true; // duplicate triangle

    if (nshared == 2) {
        // Shared edge (u, v), opposite vertices w1, w2
        int u_idx = v1[s1[0]], v_idx = v1[s1[1]];
        int w1_idx = v1[3 - s1[0] - s1[1]];
        int w2_idx = v2[3 - s2[0] - s2[1]];
        const Vec3& u = M.V[u_idx];
        const Vec3& v = M.V[v_idx];
        const Vec3& w1 = M.V[w1_idx];
        const Vec3& w2 = M.V[w2_idx];
        if (orient3d_exact(u, v, w1, w2) != 0) return false;
        int drop = non_degen_proj_axis(u, v, w1);
        if (drop < 0) drop = non_degen_proj_axis(u, v, w2);
        if (drop < 0) {
            // Both triangles are collinear with (u, v)
            return true;
        }
        auto U = proj2d(u, drop), V = proj2d(v, drop), W1 = proj2d(w1, drop), W2 = proj2d(w2, drop);
        int o1 = orient2d_exact(U.first, U.second, V.first, V.second, W1.first, W1.second);
        int o2 = orient2d_exact(U.first, U.second, V.first, V.second, W2.first, W2.second);
        if (o1 * o2 > 0) return true; // folded onto same side of shared edge
        if (o1 == 0 && point_in_tri2d_closed(W1.first, W1.second, U.first, U.second, V.first, V.second, W2.first, W2.second))
            return true;
        if (o2 == 0 && point_in_tri2d_closed(W2.first, W2.second, U.first, U.second, V.first, V.second, W1.first, W1.second))
            return true;
        return false;
    }

    if (nshared == 1) {
        int sv = v1[s1[0]];
        int p1i = v1[(s1[0] + 1) % 3], p2i = v1[(s1[0] + 2) % 3];
        int q1i = v2[(s2[0] + 1) % 3], q2i = v2[(s2[0] + 2) % 3];
        const Vec3& v = M.V[sv];
        const Vec3& p1 = M.V[p1i];
        const Vec3& p2 = M.V[p2i];
        const Vec3& q1 = M.V[q1i];
        const Vec3& q2 = M.V[q2i];
        if (seg3d_tri3d_intersect_closed(p1, p2, v, q1, q2)) return true;
        if (seg3d_tri3d_intersect_closed(q1, q2, v, p1, p2)) return true;
        // Coplanar overlap check (two wedges at v overlapping without opposite-edge crossing? Check coplanar case)
        if (orient3d_exact(v, p1, p2, q1) == 0 && orient3d_exact(v, p1, p2, q2) == 0) {
            int drop = non_degen_proj_axis(v, p1, p2);
            if (drop < 0) drop = non_degen_proj_axis(v, q1, q2);
            if (drop >= 0) {
                auto Vp = proj2d(v, drop), P1 = proj2d(p1, drop), P2 = proj2d(p2, drop);
                auto Q1 = proj2d(q1, drop), Q2 = proj2d(q2, drop);
                if (point_in_tri2d_closed(P1.first, P1.second, Vp.first, Vp.second, Q1.first, Q1.second, Q2.first, Q2.second)) return true;
                if (point_in_tri2d_closed(P2.first, P2.second, Vp.first, Vp.second, Q1.first, Q1.second, Q2.first, Q2.second)) return true;
                if (point_in_tri2d_closed(Q1.first, Q1.second, Vp.first, Vp.second, P1.first, P1.second, P2.first, P2.second)) return true;
                if (point_in_tri2d_closed(Q2.first, Q2.second, Vp.first, Vp.second, P1.first, P1.second, P2.first, P2.second)) return true;
            }
        }
        return false;
    }

    // 0 shared vertices: disjoint triangles
    const Vec3& a0 = M.V[t1.a], &a1 = M.V[t1.b], &a2 = M.V[t1.c];
    const Vec3& b0 = M.V[t2.a], &b1 = M.V[t2.b], &b2 = M.V[t2.c];

    int d1 = non_degen_proj_axis(a0, a1, a2);
    int d2 = non_degen_proj_axis(b0, b1, b2);
    if (d1 < 0) {
        return seg3d_tri3d_intersect_closed(a0, a1, b0, b1, b2) ||
               seg3d_tri3d_intersect_closed(a1, a2, b0, b1, b2) ||
               seg3d_tri3d_intersect_closed(a2, a0, b0, b1, b2);
    }
    if (d2 < 0) {
        return seg3d_tri3d_intersect_closed(b0, b1, a0, a1, a2) ||
               seg3d_tri3d_intersect_closed(b1, b2, a0, a1, a2) ||
               seg3d_tri3d_intersect_closed(b2, b0, a0, a1, a2);
    }

    int s0 = orient3d_exact(b0, b1, b2, a0);
    int s1v = orient3d_exact(b0, b1, b2, a1);
    int s2v = orient3d_exact(b0, b1, b2, a2);
    if ((s0 > 0 && s1v > 0 && s2v > 0) || (s0 < 0 && s1v < 0 && s2v < 0)) return false;
    if (s0 == 0 && s1v == 0 && s2v == 0) {
        return tri2d_tri2d_intersect_closed(a0, a1, a2, b0, b1, b2, d2);
    }
    int r0 = orient3d_exact(a0, a1, a2, b0);
    int r1 = orient3d_exact(a0, a1, a2, b1);
    int r2 = orient3d_exact(a0, a1, a2, b2);
    if ((r0 > 0 && r1 > 0 && r2 > 0) || (r0 < 0 && r1 < 0 && r2 < 0)) return false;

    if (seg3d_tri3d_intersect_closed(a0, a1, b0, b1, b2)) return true;
    if (seg3d_tri3d_intersect_closed(a1, a2, b0, b1, b2)) return true;
    if (seg3d_tri3d_intersect_closed(a2, a0, b0, b1, b2)) return true;
    if (seg3d_tri3d_intersect_closed(b0, b1, a0, a1, a2)) return true;
    if (seg3d_tri3d_intersect_closed(b1, b2, a0, a1, a2)) return true;
    if (seg3d_tri3d_intersect_closed(b2, b0, a0, a1, a2)) return true;
    return false;
}

// ============================================================================
// Independent Triangle AABB BVH (overlap queries + exact point-to-tri distance)
// ============================================================================
struct Box3 {
    double lo[3], hi[3];
    static Box3 empty() {
        double inf = std::numeric_limits<double>::infinity();
        return {{inf, inf, inf}, {-inf, -inf, -inf}};
    }
    void expand(const Vec3& p) {
        lo[0] = std::min(lo[0], p.x); hi[0] = std::max(hi[0], p.x);
        lo[1] = std::min(lo[1], p.y); hi[1] = std::max(hi[1], p.y);
        lo[2] = std::min(lo[2], p.z); hi[2] = std::max(hi[2], p.z);
    }
    void expand(const Box3& b) {
        for (int k = 0; k < 3; ++k) {
            lo[k] = std::min(lo[k], b.lo[k]);
            hi[k] = std::max(hi[k], b.hi[k]);
        }
    }
    bool overlaps(const Box3& o) const {
        return lo[0] <= o.hi[0] && hi[0] >= o.lo[0] &&
               lo[1] <= o.hi[1] && hi[1] >= o.lo[1] &&
               lo[2] <= o.hi[2] && hi[2] >= o.lo[2];
    }
    double dist2_point(const Vec3& p) const {
        double dx = p.x < lo[0] ? (lo[0] - p.x) : (p.x > hi[0] ? (p.x - hi[0]) : 0.0);
        double dy = p.y < lo[1] ? (lo[1] - p.y) : (p.y > hi[1] ? (p.y - hi[1]) : 0.0);
        double dz = p.z < lo[2] ? (lo[2] - p.z) : (p.z > hi[2] ? (p.z - hi[2]) : 0.0);
        return dx * dx + dy * dy + dz * dz;
    }
};

inline Box3 tri_box(const Mesh& M, int tid) {
    Box3 b = Box3::empty();
    const Tri& t = M.F[tid];
    b.expand(M.V[t.a]);
    b.expand(M.V[t.b]);
    b.expand(M.V[t.c]);
    return b;
}

// Exact point-to-triangle squared distance (Ericson, Real-Time Collision Detection §5.1.5)
// Guards zero denominators so coincident-vertex / collinear triangles never produce NaN.
double point_seg_dist2(const Vec3& p, const Vec3& a, const Vec3& b) {
    Vec3 ab = b - a;
    double len2 = norm2(ab);
    if (!(len2 > 0.0) || !std::isfinite(len2)) return norm2(p - a);
    double t = dot(p - a, ab) / len2;
    t = std::max(0.0, std::min(1.0, t));
    return norm2(p - (a + t * ab));
}

double point_tri_dist2(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) {
    Vec3 ab = b - a, ac = c - a, ap = p - a;
    double d1 = dot(ab, ap), d2 = dot(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) return norm2(ap);
    Vec3 bp = p - b;
    double d3 = dot(ab, bp), d4 = dot(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) return norm2(bp);
    double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        double denom_ab = d1 - d3;
        if (denom_ab > 0.0) {
            double v = d1 / denom_ab;
            return norm2(p - (a + v * ab));
        }
        return std::min({point_seg_dist2(p, a, b), point_seg_dist2(p, b, c), point_seg_dist2(p, c, a)});
    }
    Vec3 cp = p - c;
    double d5 = dot(ab, cp), d6 = dot(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) return norm2(cp);
    double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        double denom_ac = d2 - d6;
        if (denom_ac > 0.0) {
            double w = d2 / denom_ac;
            return norm2(p - (a + w * ac));
        }
        return std::min({point_seg_dist2(p, a, b), point_seg_dist2(p, b, c), point_seg_dist2(p, c, a)});
    }
    double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        double denom_bc = (d4 - d3) + (d5 - d6);
        if (denom_bc > 0.0) {
            double w = (d4 - d3) / denom_bc;
            return norm2(p - (b + w * (c - b)));
        }
        return std::min({point_seg_dist2(p, a, b), point_seg_dist2(p, b, c), point_seg_dist2(p, c, a)});
    }
    double sum_bary = va + vb + vc;
    if (!(sum_bary > 0.0) || !std::isfinite(sum_bary)) {
        return std::min({point_seg_dist2(p, a, b), point_seg_dist2(p, b, c), point_seg_dist2(p, c, a)});
    }
    double denom = 1.0 / sum_bary;
    double v = vb * denom;
    double w = vc * denom;
    return norm2(p - (a + v * ab + w * ac));
}

struct TriBvh {
    struct Node {
        Box3 box;
        int left = -1, right = -1;
        int start = 0, count = 0;
    };
    const Mesh* mesh = nullptr;
    std::vector<int> tids;
    std::vector<Box3> tboxes;
    std::vector<Vec3> tcent;
    std::vector<Node> nodes;

    void build(const Mesh& M, const std::vector<int>& subset) {
        mesh = &M;
        tids = subset;
        tboxes.resize(M.F.size());
        tcent.resize(M.F.size());
        for (int tid : tids) {
            tboxes[tid] = tri_box(M, tid);
            const Tri& t = M.F[tid];
            tcent[tid] = {
                (M.V[t.a].x + M.V[t.b].x + M.V[t.c].x) / 3.0,
                (M.V[t.a].y + M.V[t.b].y + M.V[t.c].y) / 3.0,
                (M.V[t.a].z + M.V[t.b].z + M.V[t.c].z) / 3.0
            };
        }
        nodes.clear();
        if (tids.empty()) return;
        nodes.reserve(2 * tids.size());
        build_node(0, static_cast<int>(tids.size()));
    }

    int build_node(int start, int count) {
        int idx = static_cast<int>(nodes.size());
        nodes.push_back(Node{});
        Box3 box = Box3::empty();
        Box3 cbox = Box3::empty();
        for (int i = start; i < start + count; ++i) {
            box.expand(tboxes[tids[i]]);
            cbox.expand(tcent[tids[i]]);
        }
        nodes[idx].box = box;
        if (count <= 8) {
            nodes[idx].start = start;
            nodes[idx].count = count;
            return idx;
        }
        int axis = 0;
        double ext0 = cbox.hi[0] - cbox.lo[0];
        double ext1 = cbox.hi[1] - cbox.lo[1];
        double ext2 = cbox.hi[2] - cbox.lo[2];
        if (ext1 > ext0 && ext1 >= ext2) axis = 1;
        else if (ext2 > ext0 && ext2 > ext1) axis = 2;
        int mid = start + count / 2;
        std::nth_element(tids.begin() + start, tids.begin() + mid, tids.begin() + start + count,
                         [&](int i, int j) {
                             double ci = axis == 0 ? tcent[i].x : (axis == 1 ? tcent[i].y : tcent[i].z);
                             double cj = axis == 0 ? tcent[j].x : (axis == 1 ? tcent[j].y : tcent[j].z);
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
    void query_box(const Box3& q, F&& cb) const {
        if (nodes.empty()) return;
        std::vector<int> stack;
        stack.reserve(64);
        stack.push_back(0);
        while (!stack.empty()) {
            int ni = stack.back();
            stack.pop_back();
            const Node& nd = nodes[ni];
            if (!nd.box.overlaps(q)) continue;
            if (nd.count > 0) {
                for (int i = nd.start; i < nd.start + nd.count; ++i) {
                    int tid = tids[i];
                    if (tboxes[tid].overlaps(q)) cb(tid);
                }
            } else {
                stack.push_back(nd.left);
                stack.push_back(nd.right);
            }
        }
    }

    double nearest_dist2(const Vec3& p) const {
        if (nodes.empty()) return std::numeric_limits<double>::infinity();
        double best = std::numeric_limits<double>::infinity();
        std::vector<std::pair<double, int>> stack;
        stack.reserve(64);
        stack.push_back({nodes[0].box.dist2_point(p), 0});
        while (!stack.empty()) {
            auto [d2, ni] = stack.back();
            stack.pop_back();
            if (d2 >= best) continue;
            const Node& nd = nodes[ni];
            if (nd.count > 0) {
                for (int i = nd.start; i < nd.start + nd.count; ++i) {
                    int tid = tids[i];
                    if (tboxes[tid].dist2_point(p) >= best) continue;
                    const Tri& t = mesh->F[tid];
                    double td = point_tri_dist2(p, mesh->V[t.a], mesh->V[t.b], mesh->V[t.c]);
                    if (td < best) best = td;
                }
            } else {
                double dl = nodes[nd.left].box.dist2_point(p);
                double dr = nodes[nd.right].box.dist2_point(p);
                if (dl < dr) {
                    if (dr < best) stack.push_back({dr, nd.right});
                    if (dl < best) stack.push_back({dl, nd.left});
                } else {
                    if (dl < best) stack.push_back({dl, nd.left});
                    if (dr < best) stack.push_back({dr, nd.right});
                }
            }
        }
        return best;
    }
};

// ============================================================================
// Canonical Coordinate Keys for Exact Triangle / Edge Matching
// ============================================================================
struct PtKey {
    uint64_t x, y, z;
    bool operator<(const PtKey& o) const {
        if (x != o.x) return x < o.x;
        if (y != o.y) return y < o.y;
        return z < o.z;
    }
    bool operator==(const PtKey& o) const { return x == o.x && y == o.y && z == o.z; }
};

inline uint64_t double_bits_canon(double v) {
    if (v == 0.0) v = 0.0; // canonicalize -0.0 to +0.0
    uint64_t b = 0;
    std::memcpy(&b, &v, sizeof(b));
    return b;
}

inline PtKey pt_key(const Vec3& p) {
    return {double_bits_canon(p.x), double_bits_canon(p.y), double_bits_canon(p.z)};
}

struct TriCoordKey {
    PtKey a, b, c;
    bool operator<(const TriCoordKey& o) const {
        if (!(a == o.a)) return a < o.a;
        if (!(b == o.b)) return b < o.b;
        return c < o.c;
    }
};

// Cyclic-shift canonical oriented triangle key (preserves orientation)
TriCoordKey oriented_tri_key(const Vec3& p0, const Vec3& p1, const Vec3& p2) {
    PtKey k0 = pt_key(p0), k1 = pt_key(p1), k2 = pt_key(p2);
    if (k0 < k1 && k0 < k2) return {k0, k1, k2};
    if (k1 < k2) return {k1, k2, k0};
    return {k2, k0, k1};
}

struct EdgeCoordKey {
    PtKey a, b; // unordered endpoints
    bool operator<(const EdgeCoordKey& o) const {
        if (!(a == o.a)) return a < o.a;
        return b < o.b;
    }
};

EdgeCoordKey unordered_edge_key(const Vec3& p0, const Vec3& p1) {
    PtKey k0 = pt_key(p0), k1 = pt_key(p1);
    return (k0 < k1) ? EdgeCoordKey{k0, k1} : EdgeCoordKey{k1, k0};
}

// ============================================================================
// Topology, Volume, Dihedral, Degeneracy & Shape Helpers
// ============================================================================
struct TopoStats {
    bool all_finite = true;
    bool valid_indices = true;
    int boundary_edges = 0;
    int non_manifold_edges = 0;
    int orientation_mismatches = 0;
    int bowtie_vertices = 0;
    int duplicate_vertex_tris = 0;
};

TopoStats analyze_topology(const Mesh& M) {
    TopoStats s;
    const int nv = static_cast<int>(M.V.size());
    for (const auto& p : M.V) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            s.all_finite = false;
            break;
        }
    }
    // Map undirected edge (min,max) -> list of (tid, dir=+1 if u<v else -1)
    std::map<std::pair<int, int>, std::vector<std::pair<int, int>>> edges;
    std::vector<std::vector<int>> vtris(nv);
    for (int tid = 0; tid < static_cast<int>(M.F.size()); ++tid) {
        const Tri& t = M.F[tid];
        if (t.a < 0 || t.a >= nv || t.b < 0 || t.b >= nv || t.c < 0 || t.c >= nv) {
            s.valid_indices = false;
            continue;
        }
        if (t.a == t.b || t.b == t.c || t.c == t.a) {
            s.duplicate_vertex_tris++;
            continue;
        }
        vtris[t.a].push_back(tid);
        vtris[t.b].push_back(tid);
        vtris[t.c].push_back(tid);
        int vs[3] = {t.a, t.b, t.c};
        for (int k = 0; k < 3; ++k) {
            int u = vs[k], v = vs[(k + 1) % 3];
            if (u < v) edges[{u, v}].push_back({tid, +1});
            else edges[{v, u}].push_back({tid, -1});
        }
    }
    for (const auto& kv : edges) {
        size_t cnt = kv.second.size();
        if (cnt == 1) {
            s.boundary_edges++;
        } else if (cnt > 2) {
            s.non_manifold_edges++;
        } else {
            if (kv.second[0].second == kv.second[1].second)
                s.orientation_mismatches++;
        }
    }
    // Bowtie vertex check: for each vertex with incident triangles, triangles must form 1 edge-connected fan
    // (through edges incident to v that have count == 2; if >1 component, v is a bowtie / pinch vertex).
    for (int v = 0; v < nv; ++v) {
        const auto& ts = vtris[v];
        if (ts.size() <= 1) continue;
        std::unordered_map<int, std::vector<int>> adj;
        for (int tid : ts) adj[tid];
        // Two triangles incident to v are fan-adjacent iff they share an edge incident to v
        std::unordered_map<int, std::vector<int>> opp_edge;
        for (int tid : ts) {
            const Tri& t = M.F[tid];
            int vs[3] = {t.a, t.b, t.c};
            for (int k = 0; k < 3; ++k) {
                if (vs[k] != v) opp_edge[vs[k]].push_back(tid);
            }
        }
        for (const auto& kv : opp_edge) {
            const auto& list = kv.second;
            for (size_t i = 0; i < list.size(); ++i)
                for (size_t j = i + 1; j < list.size(); ++j) {
                    adj[list[i]].push_back(list[j]);
                    adj[list[j]].push_back(list[i]);
                }
        }
        std::unordered_set<int> vis;
        std::vector<int> q;
        q.push_back(ts[0]);
        vis.insert(ts[0]);
        while (!q.empty()) {
            int cur = q.back();
            q.pop_back();
            for (int nxt : adj[cur]) {
                if (vis.insert(nxt).second) q.push_back(nxt);
            }
        }
        if (vis.size() != ts.size()) s.bowtie_vertices++;
    }
    return s;
}

double mesh_diagonal(const Mesh& M) {
    Box3 b = Box3::empty();
    for (const auto& t : M.F) {
        if (t.a >= 0 && t.a < static_cast<int>(M.V.size())) b.expand(M.V[t.a]);
        if (t.b >= 0 && t.b < static_cast<int>(M.V.size())) b.expand(M.V[t.b]);
        if (t.c >= 0 && t.c < static_cast<int>(M.V.size())) b.expand(M.V[t.c]);
    }
    if (!std::isfinite(b.lo[0])) return 0.0;
    double dx = b.hi[0] - b.lo[0], dy = b.hi[1] - b.lo[1], dz = b.hi[2] - b.lo[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

// Vertex-shifted divergence-theorem signed volume (avoids coordinate sum overflow)
double signed_volume(const Mesh& M) {
    if (M.F.empty()) return 0.0;
    Vec3 origin = M.V[M.F[0].a];
    double sum6 = 0.0;
    for (const auto& t : M.F) {
        Vec3 a = M.V[t.a] - origin;
        Vec3 b = M.V[t.b] - origin;
        Vec3 c = M.V[t.c] - origin;
        sum6 += dot(a, cross(b, c));
    }
    return sum6 / 6.0;
}

double tri_area(const Vec3& a, const Vec3& b, const Vec3& c) {
    return 0.5 * norm(cross(b - a, c - a));
}

bool unit_normal_safe(const Vec3& a, const Vec3& b, const Vec3& c, Vec3& out) {
    Vec3 u = b - a, v = c - a;
    double m = std::max({std::fabs(u.x), std::fabs(u.y), std::fabs(u.z),
                         std::fabs(v.x), std::fabs(v.y), std::fabs(v.z)});
    if (m == 0.0 || !std::isfinite(m)) return false;
    int e = 0;
    std::frexp(m, &e);
    u = {std::ldexp(u.x, -e), std::ldexp(u.y, -e), std::ldexp(u.z, -e)};
    v = {std::ldexp(v.x, -e), std::ldexp(v.y, -e), std::ldexp(v.z, -e)};
    Vec3 n = cross(u, v);
    double len = norm(n);
    if (len == 0.0 || !std::isfinite(len)) return false;
    out = {n.x / len, n.y / len, n.z / len};
    return true;
}

double dihedral_deg(const Vec3& n1, const Vec3& n2) {
    double c = std::max(-1.0, std::min(1.0, dot(n1, n2)));
    return std::acos(c) * (180.0 / 3.14159265358979323846);
}

double tri_min_angle_deg(const Vec3& a, const Vec3& b, const Vec3& c) {
    auto ang = [](const Vec3& u, const Vec3& v) {
        double nu = norm(u), nv = norm(v);
        if (nu == 0.0 || nv == 0.0) return 0.0;
        double cs = std::max(-1.0, std::min(1.0, dot(u, v) / (nu * nv)));
        return std::acos(cs) * (180.0 / 3.14159265358979323846);
    };
    return std::min({ang(b - a, c - a), ang(a - b, c - b), ang(a - c, b - c)});
}

// 16 deterministic barycentric samples per triangle (vertices + edge midpoints + interior)
static constexpr double BARY_SAMPLES[16][3] = {
    {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0},
    {0.5, 0.5, 0.0}, {0.0, 0.5, 0.5}, {0.5, 0.0, 0.5},
    {1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0},
    {2.0 / 3.0, 1.0 / 6.0, 1.0 / 6.0},
    {1.0 / 6.0, 2.0 / 3.0, 1.0 / 6.0},
    {1.0 / 6.0, 1.0 / 6.0, 2.0 / 3.0},
    {0.5, 0.25, 0.25}, {0.25, 0.5, 0.25}, {0.25, 0.25, 0.5},
    {0.8, 0.1, 0.1}, {0.1, 0.8, 0.1}, {0.1, 0.1, 0.8}
};

double one_sided_hausdorff(const Mesh& srcM, const std::vector<int>& srcTids, const TriBvh& dstBvh) {
    double max_d2 = 0.0;
    for (int tid : srcTids) {
        const Tri& t = srcM.F[tid];
        const Vec3& a = srcM.V[t.a];
        const Vec3& b = srcM.V[t.b];
        const Vec3& c = srcM.V[t.c];
        for (int k = 0; k < 16; ++k) {
            Vec3 p = {
                BARY_SAMPLES[k][0] * a.x + BARY_SAMPLES[k][1] * b.x + BARY_SAMPLES[k][2] * c.x,
                BARY_SAMPLES[k][0] * a.y + BARY_SAMPLES[k][1] * b.y + BARY_SAMPLES[k][2] * c.y,
                BARY_SAMPLES[k][0] * a.z + BARY_SAMPLES[k][1] * b.z + BARY_SAMPLES[k][2] * c.z
            };
            double d2 = dstBvh.nearest_dist2(p);
            if (d2 > max_d2) max_d2 = d2;
        }
    }
    return std::sqrt(max_d2);
}

void print_double_or_null(double v) {
    if (std::isfinite(v)) std::printf("%.17g", v);
    else std::printf("null");
}

} // namespace

int main(int argc, char** argv) {
    // Subcommand:
    //   judge --holed <holed.g3hf> --out <out.g3hf> --loop <loop.txt>
    //         [--orig <orig.g3hf>] [--removed <removed.g3hf>] [--expect-closed 0|1]
    //   selftest_predicates
    if (argc >= 2 && std::string(argv[1]) == "selftest_predicates") {
        // Quick internal C++ check of exact orient3d/tri-tri predicates (also tested from Python)
        Mesh M;
        M.V = {
            {0,0,0}, {1,0,0}, {0,1,0},          // T0: xy triangle
            {0.2,0.2,-1}, {0.2,0.2,1}, {2,2,0}, // T1: pierces T0
            {0.2,0.2,1}, {0.2,0.2,2}, {2,2,1},  // T2: strictly above T0
            {0.5,0.5,0},                        // v9: coplanar fold vertex
            {-1,0,0}                            // v10: valid opposite side
        };
        M.F = {
            {0,1,2},
            {3,4,5},
            {6,7,8},
            {0,1,9},   // shares edge (0,1) with T0, folded onto same side (+y)!
            {0,1,10}   // shares edge (0,1) with T0, collinear with x-axis (degen)
        };
        bool hit1 = tri_tri_improper_intersect(M, M.F[0], M.F[1]);
        bool hit2 = tri_tri_improper_intersect(M, M.F[0], M.F[2]);
        bool hit3 = tri_tri_improper_intersect(M, M.F[0], M.F[3]);
        // Opposite side of edge (0,1): (0,-1,0)
        M.V.push_back({0,-1,0});
        Tri ok_adj = {0, 1, 11};
        bool hit4 = tri_tri_improper_intersect(M, M.F[0], ok_adj);
        if (!hit1 || hit2 || !hit3 || hit4) {
            std::fprintf(stderr, "selftest failed: hit1=%d hit2=%d hit3=%d hit4=%d\n", hit1, hit2, hit3, hit4);
            return 1;
        }
        // Degenerate / coincident-vertex point_tri_dist2 must never return NaN or inf
        double d_coinc = point_tri_dist2({0.5, 1.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0});
        double d_collin = point_tri_dist2({0.5, 2.0, 0.0}, {0.0, 0.0, 0.0}, {0.5, 0.0, 0.0}, {1.0, 0.0, 0.0});
        double d_point = point_tri_dist2({3.0, 4.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
        if (!std::isfinite(d_coinc) || std::fabs(d_coinc - 1.0) > 1e-12 ||
            !std::isfinite(d_collin) || std::fabs(d_collin - 4.0) > 1e-12 ||
            !std::isfinite(d_point) || std::fabs(d_point - 25.0) > 1e-12) {
            std::fprintf(stderr, "point_tri_dist2 degenerate test failed: %g %g %g\n", d_coinc, d_collin, d_point);
            return 1;
        }
        std::printf("{\"ok\":true}\n");
        return 0;
    }

    std::string holed_path, out_path, loop_path, orig_path, removed_path;
    int expect_closed = 1;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--holed" && i + 1 < argc) holed_path = argv[++i];
        else if (a == "--out" && i + 1 < argc) out_path = argv[++i];
        else if (a == "--loop" && i + 1 < argc) loop_path = argv[++i];
        else if (a == "--orig" && i + 1 < argc) orig_path = argv[++i];
        else if (a == "--removed" && i + 1 < argc) removed_path = argv[++i];
        else if (a == "--expect-closed" && i + 1 < argc) expect_closed = std::atoi(argv[++i]);
        else if (a == "judge") continue;
        else {
            std::fprintf(stderr, "unknown arg: %s\n", a.c_str());
            return 2;
        }
    }
    if (holed_path.empty() || out_path.empty() || loop_path.empty()) {
        std::fprintf(stderr, "usage: judge_holefill judge --holed H --out O --loop L [--orig M --removed R --expect-closed 0|1]\n");
        return 2;
    }

    Mesh H, O, Orig, Rem;
    std::string err;
    if (!read_g3hf(holed_path, H, err)) { std::fprintf(stderr, "holed read error: %s\n", err.c_str()); return 3; }
    if (!read_g3hf(out_path, O, err)) { std::fprintf(stderr, "out read error: %s\n", err.c_str()); return 3; }
    std::vector<int> loop_verts;
    if (!read_loop_verts(loop_path, loop_verts) || loop_verts.size() < 3) {
        std::fprintf(stderr, "bad loop file\n");
        return 3;
    }
    bool has_orig = !orig_path.empty();
    bool has_rem = !removed_path.empty();
    if (has_orig && !read_g3hf(orig_path, Orig, err)) { std::fprintf(stderr, "orig read error: %s\n", err.c_str()); return 3; }
    if (has_rem && !read_g3hf(removed_path, Rem, err)) { std::fprintf(stderr, "removed read error: %s\n", err.c_str()); return 3; }

    TopoStats topo_h = analyze_topology(H);
    TopoStats topo_o = analyze_topology(O);

    // 1. Compare triangle coordinate multisets of H vs O:
    //    - rollback_exact_match: O has exact same oriented triangle multiset as H
    //    - missing_holed_tris: triangles of H absent in O (indicates surroundings changed!)
    //    - new_tris: triangle indices in O not present in H (the fill + any remeshed surroundings)
    std::map<TriCoordKey, int> holed_multiset;
    for (const auto& t : H.F) {
        holed_multiset[oriented_tri_key(H.V[t.a], H.V[t.b], H.V[t.c])]++;
    }
    std::map<TriCoordKey, int> rem_holed = holed_multiset;
    std::vector<int> new_tris;
    for (int tid = 0; tid < static_cast<int>(O.F.size()); ++tid) {
        const Tri& t = O.F[tid];
        if (!topo_o.valid_indices || t.a < 0 || t.a >= static_cast<int>(O.V.size()) ||
            t.b < 0 || t.b >= static_cast<int>(O.V.size()) || t.c < 0 || t.c >= static_cast<int>(O.V.size())) {
            new_tris.push_back(tid);
            continue;
        }
        TriCoordKey k = oriented_tri_key(O.V[t.a], O.V[t.b], O.V[t.c]);
        auto it = rem_holed.find(k);
        if (it != rem_holed.end() && it->second > 0) {
            it->second--;
        } else {
            new_tris.push_back(tid);
        }
    }
    int missing_holed_tris = 0;
    for (const auto& kv : rem_holed) missing_holed_tris += kv.second;
    bool rollback_exact_match = (missing_holed_tris == 0 && new_tris.empty() && topo_o.all_finite && topo_o.valid_indices);

    // 2. Target loop edge closure check in O (by coordinate keys of loop edges)
    std::set<EdgeCoordKey> loop_edge_keys;
    Box3 loop_box = Box3::empty();
    for (size_t i = 0; i < loop_verts.size(); ++i) {
        int u = loop_verts[i], v = loop_verts[(i + 1) % loop_verts.size()];
        loop_edge_keys.insert(unordered_edge_key(H.V[u], H.V[v]));
        loop_box.expand(H.V[u]);
    }
    double d_hole = std::sqrt(
        (loop_box.hi[0] - loop_box.lo[0]) * (loop_box.hi[0] - loop_box.lo[0]) +
        (loop_box.hi[1] - loop_box.lo[1]) * (loop_box.hi[1] - loop_box.lo[1]) +
        (loop_box.hi[2] - loop_box.lo[2]) * (loop_box.hi[2] - loop_box.lo[2])
    );

    // Count occurrences of each loop edge in O (and incident triangle IDs for seam dihedral!)
    std::map<EdgeCoordKey, std::vector<int>> out_edge_tris;
    if (topo_o.all_finite && topo_o.valid_indices) {
        for (int tid = 0; tid < static_cast<int>(O.F.size()); ++tid) {
            const Tri& t = O.F[tid];
            if (t.a == t.b || t.b == t.c || t.c == t.a) continue;
            int vs[3] = {t.a, t.b, t.c};
            for (int k = 0; k < 3; ++k) {
                EdgeCoordKey ek = unordered_edge_key(O.V[vs[k]], O.V[vs[(k + 1) % 3]]);
                if (loop_edge_keys.count(ek)) {
                    out_edge_tris[ek].push_back(tid);
                }
            }
        }
    }
    int loop_edges_closed = 0;
    for (const auto& ek : loop_edge_keys) {
        auto it = out_edge_tris.find(ek);
        if (it != out_edge_tris.end() && it->second.size() == 2) loop_edges_closed++;
    }
    bool target_loop_closed = (loop_edges_closed == static_cast<int>(loop_edge_keys.size()));

    // 3. Exact self-intersection check involving any triangle in new_tris
    int si_pairs = 0;
    int first_si_a = -1, first_si_b = -1;
    if (topo_o.all_finite && topo_o.valid_indices && !new_tris.empty() && topo_o.duplicate_vertex_tris == 0) {
        std::vector<int> all_tids(O.F.size());
        std::iota(all_tids.begin(), all_tids.end(), 0);
        TriBvh bvh;
        bvh.build(O, all_tids);
        std::unordered_set<int> new_set(new_tris.begin(), new_tris.end());
        for (int tid : new_tris) {
            Box3 qb = tri_box(O, tid);
            bvh.query_box(qb, [&](int other) {
                if (other == tid) return;
                // Avoid double-counting pairs where both are in new_tris
                if (new_set.count(other) && other < tid) return;
                if (tri_tri_improper_intersect(O, O.F[tid], O.F[other])) {
                    if (si_pairs == 0) { first_si_a = tid; first_si_b = other; }
                    si_pairs++;
                }
            });
        }
    }

    // 4. Degeneracy, area, inner dihedral, min angle, seam dihedral on new_tris
    double d_model = mesh_diagonal(has_orig ? Orig : H);
    double degen_area_thresh = 1e-12 * d_model * d_model;
    int degen_zero_area = 0;
    int sliver_tris = 0;
    double fill_area = 0.0;
    double min_fill_angle = 180.0;
    double max_inner_dihedral = 0.0;

    if (topo_o.all_finite && topo_o.valid_indices && !new_tris.empty()) {
        std::unordered_set<int> new_set(new_tris.begin(), new_tris.end());
        std::map<std::pair<int, int>, std::vector<int>> fill_edge_map;
        for (int tid : new_tris) {
            const Tri& t = O.F[tid];
            if (t.a == t.b || t.b == t.c || t.c == t.a) {
                degen_zero_area++;
                sliver_tris++;
                continue;
            }
            const Vec3& a = O.V[t.a], &b = O.V[t.b], &c = O.V[t.c];
            double area = tri_area(a, b, c);
            fill_area += area;
            double l0 = norm(b - a), l1 = norm(c - b), l2 = norm(a - c);
            double lmax = std::max({l0, l1, l2});
            double alt = lmax > 0.0 ? (2.0 * area / lmax) : 0.0;
            if (area <= degen_area_thresh) degen_zero_area++;
            if (lmax == 0.0 || alt < 1e-6 * lmax) sliver_tris++;
            min_fill_angle = std::min(min_fill_angle, tri_min_angle_deg(a, b, c));
            int vs[3] = {t.a, t.b, t.c};
            for (int k = 0; k < 3; ++k) {
                int u = vs[k], v = vs[(k + 1) % 3];
                if (u > v) std::swap(u, v);
                fill_edge_map[{u, v}].push_back(tid);
            }
        }
        for (const auto& kv : fill_edge_map) {
            if (kv.second.size() == 2) {
                Vec3 n1, n2;
                const Tri& t1 = O.F[kv.second[0]];
                const Tri& t2 = O.F[kv.second[1]];
                if (unit_normal_safe(O.V[t1.a], O.V[t1.b], O.V[t1.c], n1) &&
                    unit_normal_safe(O.V[t2.a], O.V[t2.b], O.V[t2.c], n2)) {
                    max_inner_dihedral = std::max(max_inner_dihedral, dihedral_deg(n1, n2));
                }
            }
        }
    } else {
        min_fill_angle = std::numeric_limits<double>::quiet_NaN();
    }

    // Seam dihedral across target loop edges (compare against original dihedral if Orig provided)
    std::map<EdgeCoordKey, double> orig_seam_dihedral;
    if (has_orig) {
        std::map<EdgeCoordKey, std::vector<int>> orig_edge_tris;
        for (int tid = 0; tid < static_cast<int>(Orig.F.size()); ++tid) {
            const Tri& t = Orig.F[tid];
            int vs[3] = {t.a, t.b, t.c};
            for (int k = 0; k < 3; ++k) {
                EdgeCoordKey ek = unordered_edge_key(Orig.V[vs[k]], Orig.V[vs[(k + 1) % 3]]);
                if (loop_edge_keys.count(ek)) orig_edge_tris[ek].push_back(tid);
            }
        }
        for (const auto& kv : orig_edge_tris) {
            if (kv.second.size() == 2) {
                Vec3 n1, n2;
                const Tri& t1 = Orig.F[kv.second[0]];
                const Tri& t2 = Orig.F[kv.second[1]];
                if (unit_normal_safe(Orig.V[t1.a], Orig.V[t1.b], Orig.V[t1.c], n1) &&
                    unit_normal_safe(Orig.V[t2.a], Orig.V[t2.b], Orig.V[t2.c], n2)) {
                    orig_seam_dihedral[kv.first] = dihedral_deg(n1, n2);
                }
            }
        }
    }
    double max_seam_dihedral = 0.0;
    double max_unprovoked_seam_dihedral = 0.0;
    for (const auto& kv : out_edge_tris) {
        if (kv.second.size() == 2) {
            Vec3 n1, n2;
            const Tri& t1 = O.F[kv.second[0]];
            const Tri& t2 = O.F[kv.second[1]];
            if (unit_normal_safe(O.V[t1.a], O.V[t1.b], O.V[t1.c], n1) &&
                unit_normal_safe(O.V[t2.a], O.V[t2.b], O.V[t2.c], n2)) {
                double ang = dihedral_deg(n1, n2);
                max_seam_dihedral = std::max(max_seam_dihedral, ang);
                double orig_ang = 0.0;
                auto oit = orig_seam_dihedral.find(kv.first);
                if (oit != orig_seam_dihedral.end()) orig_ang = oit->second;
                if (orig_ang < 165.0) {
                    max_unprovoked_seam_dihedral = std::max(max_unprovoked_seam_dihedral, ang);
                }
            }
        }
    }

    // 5. Shape fidelity metrics (against removed patch R & original closed solid Orig)
    double rem_area = std::numeric_limits<double>::quiet_NaN();
    double area_ratio = std::numeric_limits<double>::quiet_NaN();
    double hd_p_to_r = std::numeric_limits<double>::quiet_NaN();
    double hd_r_to_p = std::numeric_limits<double>::quiet_NaN();
    double hd_hole = std::numeric_limits<double>::quiet_NaN();
    double hd_model = std::numeric_limits<double>::quiet_NaN();
    double vol_orig = std::numeric_limits<double>::quiet_NaN();
    double vol_out = std::numeric_limits<double>::quiet_NaN();
    double vol_delta_hole = std::numeric_limits<double>::quiet_NaN();
    double vol_rel_err = std::numeric_limits<double>::quiet_NaN();

    if (has_rem && !Rem.F.empty()) {
        rem_area = 0.0;
        for (const auto& t : Rem.F) rem_area += tri_area(Rem.V[t.a], Rem.V[t.b], Rem.V[t.c]);
        if (rem_area > 0.0 && !new_tris.empty() && topo_o.all_finite && topo_o.valid_indices) {
            area_ratio = fill_area / rem_area;
        }
        if (topo_o.all_finite && topo_o.valid_indices && !new_tris.empty() && d_hole > 0.0) {
            std::vector<int> rem_tids(Rem.F.size());
            std::iota(rem_tids.begin(), rem_tids.end(), 0);
            TriBvh bvh_fill;
            bvh_fill.build(O, new_tris);
            double d_rp = one_sided_hausdorff(Rem, rem_tids, bvh_fill);
            double d_pr = 0.0;
            // If surroundings were remeshed (missing_holed_tris > 0), new_tris includes remeshed
            // surroundings beyond R: compare P against full Orig for P->Orig so remeshed rings
            // lying on the original surface are not penalized against R alone!
            if (missing_holed_tris > 0 && has_orig && !Orig.F.empty()) {
                std::vector<int> orig_tids(Orig.F.size());
                std::iota(orig_tids.begin(), orig_tids.end(), 0);
                TriBvh bvh_orig;
                bvh_orig.build(Orig, orig_tids);
                d_pr = one_sided_hausdorff(O, new_tris, bvh_orig);
                // Compare net surface area change vs removed patch area: A_out - A_holed
                double holed_area = 0.0, out_area = 0.0;
                for (const auto& t : H.F) holed_area += tri_area(H.V[t.a], H.V[t.b], H.V[t.c]);
                for (const auto& t : O.F) out_area += tri_area(O.V[t.a], O.V[t.b], O.V[t.c]);
                double net_fill_area = out_area - holed_area;
                if (rem_area > 0.0) area_ratio = net_fill_area / rem_area;
            } else {
                TriBvh bvh_rem;
                bvh_rem.build(Rem, rem_tids);
                d_pr = one_sided_hausdorff(O, new_tris, bvh_rem);
            }
            hd_p_to_r = d_pr / d_hole;
            hd_r_to_p = d_rp / d_hole;
            hd_hole = std::max(hd_p_to_r, hd_r_to_p);
            if (d_model > 0.0) hd_model = std::max(d_pr, d_rp) / d_model;
        }
    }
    if (has_orig && topo_o.all_finite && topo_o.valid_indices && topo_o.boundary_edges == 0) {
        vol_orig = signed_volume(Orig);
        vol_out = signed_volume(O);
        if (d_hole > 0.0) vol_delta_hole = std::fabs(vol_out - vol_orig) / (d_hole * d_hole * d_hole);
        if (std::fabs(vol_orig) > 0.0) vol_rel_err = std::fabs(vol_out - vol_orig) / std::fabs(vol_orig);
    }

    // Emit single clean JSON line
    std::printf("{");
    std::printf("\"all_finite\":%s,", topo_o.all_finite ? "true" : "false");
    std::printf("\"valid_indices\":%s,", topo_o.valid_indices ? "true" : "false");
    std::printf("\"expect_closed\":%s,", expect_closed ? "true" : "false");
    std::printf("\"holed_boundary_edges\":%d,", topo_h.boundary_edges);
    std::printf("\"out_boundary_edges\":%d,", topo_o.boundary_edges);
    std::printf("\"out_non_manifold_edges\":%d,", topo_o.non_manifold_edges);
    std::printf("\"out_orientation_mismatches\":%d,", topo_o.orientation_mismatches);
    std::printf("\"out_bowtie_vertices\":%d,", topo_o.bowtie_vertices);
    std::printf("\"out_duplicate_vertex_tris\":%d,", topo_o.duplicate_vertex_tris);
    std::printf("\"holed_non_manifold_edges\":%d,", topo_h.non_manifold_edges);
    std::printf("\"holed_bowtie_vertices\":%d,", topo_h.bowtie_vertices);
    std::printf("\"holed_orientation_mismatches\":%d,", topo_h.orientation_mismatches);
    std::printf("\"target_loop_edges\":%zu,", loop_edge_keys.size());
    std::printf("\"target_loop_edges_closed\":%d,", loop_edges_closed);
    std::printf("\"target_loop_closed\":%s,", target_loop_closed ? "true" : "false");
    std::printf("\"rollback_exact_match\":%s,", rollback_exact_match ? "true" : "false");
    std::printf("\"missing_holed_tris\":%d,", missing_holed_tris);
    std::printf("\"new_tris\":%zu,", new_tris.size());
    std::printf("\"si_pairs\":%d,", si_pairs);
    std::printf("\"first_si_a\":%d,", first_si_a);
    std::printf("\"first_si_b\":%d,", first_si_b);
    std::printf("\"degen_zero_area\":%d,", degen_zero_area);
    std::printf("\"sliver_tris\":%d,", sliver_tris);
    std::printf("\"d_model\":"); print_double_or_null(d_model); std::printf(",");
    std::printf("\"d_hole\":"); print_double_or_null(d_hole); std::printf(",");
    std::printf("\"fill_area\":"); print_double_or_null(fill_area); std::printf(",");
    std::printf("\"rem_area\":"); print_double_or_null(rem_area); std::printf(",");
    std::printf("\"area_ratio\":"); print_double_or_null(area_ratio); std::printf(",");
    std::printf("\"hd_p_to_r\":"); print_double_or_null(hd_p_to_r); std::printf(",");
    std::printf("\"hd_r_to_p\":"); print_double_or_null(hd_r_to_p); std::printf(",");
    std::printf("\"hd_hole\":"); print_double_or_null(hd_hole); std::printf(",");
    std::printf("\"hd_model\":"); print_double_or_null(hd_model); std::printf(",");
    std::printf("\"vol_orig\":"); print_double_or_null(vol_orig); std::printf(",");
    std::printf("\"vol_out\":"); print_double_or_null(vol_out); std::printf(",");
    std::printf("\"vol_delta_hole\":"); print_double_or_null(vol_delta_hole); std::printf(",");
    std::printf("\"vol_rel_err\":"); print_double_or_null(vol_rel_err); std::printf(",");
    std::printf("\"max_seam_dihedral_deg\":"); print_double_or_null(max_seam_dihedral); std::printf(",");
    std::printf("\"max_unprovoked_seam_dihedral_deg\":"); print_double_or_null(max_unprovoked_seam_dihedral); std::printf(",");
    std::printf("\"max_inner_dihedral_deg\":"); print_double_or_null(max_inner_dihedral); std::printf(",");
    std::printf("\"min_fill_angle_deg\":"); print_double_or_null(min_fill_angle);
    std::printf("}\n");
    return 0;
}
