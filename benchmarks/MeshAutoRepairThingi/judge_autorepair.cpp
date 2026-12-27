// Independent exact geometry, topology, self-intersection, and shape judge for MeshAutoRepairThingi (#3423, G2).
// Distributed under the Boost Software License, Version 1.0.
// Own C++17 code: shares ZERO code with geometry3Sharp and uses ZERO GPL/LGPL libraries.
//
// Exact predicates:
//   - Fast double-precision filter with exact power-of-2 rescaling (frexp/ldexp) and conservative error bound.
//   - Exact multi-precision integer (BigInt + dyadic exponent from IEEE-754 frexp) fallback for orient2d/orient3d,
//     giving mathematically exact triangle-triangle intersection checks with zero false positives/negatives.
#include <algorithm>
#include <array>
#include <atomic>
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
#include <thread>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace {

// f(i) for i = 0 .. n-1 on all cores; f may write only what belongs to i or to its thread w (0 .. workers-1), so the result does not depend on the threads
static int worker_count() {
    unsigned n = std::thread::hardware_concurrency();
    return n == 0 ? 1 : static_cast<int>(n);
}
template <typename F>
static void parallel_for(size_t n, size_t block, F&& f) {
    std::atomic<size_t> next{0};
    auto work = [&](int w) {
        for (size_t a = next.fetch_add(block); a < n; a = next.fetch_add(block))
            for (size_t i = a; i < std::min(n, a + block); ++i) f(i, w);
    };
    std::vector<std::thread> pool;
    if (n > block)
        for (int w = 1; w < worker_count(); ++w) pool.emplace_back(work, w);
    work(0);
    for (auto& t : pool) t.join();
}

struct Vec3 {
    double x, y, z;
};

inline Vec3 operator-(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator+(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator*(double s, const Vec3& a) { return {s * a.x, s * a.y, s * a.z}; }
inline Vec3 operator*(const Vec3& a, double s) { return {a.x * s, a.y * s, a.z * s}; }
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

bool read_g3ar(const std::string& path, Mesh& out, std::string& err) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) {
        err = "cannot open file";
        return false;
    }
    char magic[4];
    ifs.read(magic, 4);
    if (!ifs || std::memcmp(magic, "G3AR", 4) != 0) {
        err = "bad G3AR magic";
        return false;
    }
    uint32_t ver = 0;
    int32_t nv = 0, nt = 0;
    ifs.read(reinterpret_cast<char*>(&ver), 4);
    ifs.read(reinterpret_cast<char*>(&nv), 4);
    ifs.read(reinterpret_cast<char*>(&nt), 4);
    if (!ifs || ver != 1u || nv < 0 || nt < 0) {
        err = "bad G3AR header";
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
        err = "truncated G3AR payload";
        return false;
    }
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
    if (t1.a == t1.b || t1.b == t1.c || t1.c == t1.a ||
        t2.a == t2.b || t2.b == t2.c || t2.c == t2.a) {
        return false; // duplicate-vertex triangles are rejected separately via duplicate_vertex_tris
    }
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
    Vec3 lo_vec() const { return {lo[0], lo[1], lo[2]}; }
    Vec3 hi_vec() const { return {hi[0], hi[1], hi[2]}; }
    Vec3 center() const { return {0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1]), 0.5 * (lo[2] + hi[2])}; }
    double diag() const { return norm(hi_vec() - lo_vec()); }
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

    void build(const Mesh& M) {
        std::vector<int> all(M.F.size());
        for (size_t i = 0; i < M.F.size(); ++i) all[i] = static_cast<int>(i);
        build(M, all);
    }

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

    void query_overlap(const Box3& q, std::vector<int>& out) const {
        query_box(q, [&](int tid) { out.push_back(tid); });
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

    // true if a triangle lies on the open ray o + t * d (t > 0, d of length 1); two-sided, a ray in the plane of a triangle does not hit it
    bool ray_hits(const Vec3& o, const Vec3& d) const {
        if (nodes.empty()) return false;
        const double od[3] = {o.x, o.y, o.z}, dd[3] = {d.x, d.y, d.z};
        std::vector<int> stack;
        stack.reserve(64);
        stack.push_back(0);
        while (!stack.empty()) {
            const Node& nd = nodes[stack.back()];
            stack.pop_back();
            double t0 = 0.0, t1 = std::numeric_limits<double>::infinity();
            bool miss = false;
            for (int k = 0; k < 3 && !miss; ++k) {
                if (dd[k] == 0.0) {
                    miss = od[k] < nd.box.lo[k] || od[k] > nd.box.hi[k];
                    continue;
                }
                double a = (nd.box.lo[k] - od[k]) / dd[k], b = (nd.box.hi[k] - od[k]) / dd[k];
                if (a > b) std::swap(a, b);
                double slack = 1e-12 * (std::fabs(a) + std::fabs(b));   // (the box test may only err towards "hit")
                t0 = std::max(t0, a - slack);
                t1 = std::min(t1, b + slack);
                miss = t0 > t1;
            }
            if (miss) continue;
            if (nd.count == 0) {
                stack.push_back(nd.left);
                stack.push_back(nd.right);
                continue;
            }
            for (int i = nd.start; i < nd.start + nd.count; ++i) {
                const Tri& t = mesh->F[tids[i]];
                Vec3 e1 = mesh->V[t.b] - mesh->V[t.a], e2 = mesh->V[t.c] - mesh->V[t.a], h = cross(d, e2);
                double det = dot(e1, h);
                if (det == 0.0) continue;
                Vec3 s = o - mesh->V[t.a];
                double u = dot(s, h) / det;
                if (!(u >= 0.0 && u <= 1.0)) continue;
                Vec3 q = cross(s, e1);
                double v = dot(d, q) / det;
                if (v >= 0.0 && u + v <= 1.0 && dot(e2, q) / det > 0.0) return true;
            }
        }
        return false;
    }
};

// ============================================================================
// Exact Solid-Angle Generalized Winding Number (Van Oosterom & Strackee 1983)
// ============================================================================
static double tri_solid_angle(const Vec3& q, const Vec3& p0, const Vec3& p1, const Vec3& p2) {
    Vec3 a = p0 - q, b = p1 - q, c = p2 - q;
    double la = norm(a), lb = norm(b), lc = norm(c);
    if (la == 0.0 || lb == 0.0 || lc == 0.0) return 0.0;
    double num = dot(a, cross(b, c));
    double den = la * lb * lc + dot(a, b) * lc + dot(b, c) * la + dot(c, a) * lb;
    return 2.0 * std::atan2(num, den);
}

static double mesh_winding_number(const Mesh& M, const Vec3& q, const std::vector<int>* exclude_comp = nullptr, int skip_cid = -1) {
    double sum = 0.0;
    const int nt = static_cast<int>(M.F.size());
    for (int tid = 0; tid < nt; ++tid) {
        if (exclude_comp && (*exclude_comp)[tid] == skip_cid) continue;
        const Tri& t = M.F[tid];
        sum += tri_solid_angle(q, M.V[t.a], M.V[t.b], M.V[t.c]);
    }
    return sum / (4.0 * 3.14159265358979323846);
}

// ============================================================================
// SplitMix64 Deterministic PRNG
// ============================================================================
struct SplitMix64 {
    uint64_t state;
    explicit SplitMix64(uint64_t seed) : state(seed) {}
    uint64_t next_u64() {
        uint64_t z = (state += 0x9e3779b97f4a7c15ULL);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return z ^ (z >> 31);
    }
    double next_unit() {
        return static_cast<double>(next_u64() >> 11) * (1.0 / 9007199254740992.0);
    }
};

// ============================================================================
// Mesh Topology, Component Orientation, Degeneracy & Exact SI Analysis
// ============================================================================
struct MeshReport {
    int n_verts = 0;
    int n_tris = 0;
    bool all_finite = true;
    bool valid_indices = true;
    int duplicate_vertex_tris = 0;
    int boundary_edges = 0;
    int non_manifold_edges = 0;
    int inconsistent_edges = 0;
    int total_interior_edges = 0;
    int bowtie_vertices = 0;
    int dup_tris = 0;
    int degen_tris = 0;
    int fold_edges = 0;
    int comp_count = 0;
    int outer_inverted_components = 0;
    int cavity_components = 0;
    double diag = 0.0;
    double max_bdr_comp_diag = 0.0;
    double area = 0.0;
    double signed_volume = 0.0;
    int exact_si_pairs = 0;
    bool si_capped = false;
    Box3 bbox = Box3::empty();
    // Internal per-mesh structures retained for compare_shape
    std::vector<Box3> bdr_comp_boxes;
    std::vector<double> tri_areas;
    std::vector<int> comp_of;
    std::vector<Box3> comp_box;
    std::vector<double> comp_area;
    std::vector<bool> comp_closed;
    std::vector<bool> comp_orientable;
};

static MeshReport analyze_mesh(const Mesh& M, int si_cap = 200000) {
    MeshReport r;
    r.n_verts = static_cast<int>(M.V.size());
    r.n_tris = static_cast<int>(M.F.size());
    for (const auto& p : M.V) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            r.all_finite = false;
        }
    }
    for (const auto& t : M.F) {
        if (t.a < 0 || t.a >= r.n_verts || t.b < 0 || t.b >= r.n_verts || t.c < 0 || t.c >= r.n_verts) {
            r.valid_indices = false;
            continue;
        }
        if (t.a == t.b || t.b == t.c || t.c == t.a) {
            r.duplicate_vertex_tris++;
        }
        if (r.all_finite) {
            r.bbox.expand(M.V[t.a]);
            r.bbox.expand(M.V[t.b]);
            r.bbox.expand(M.V[t.c]);
        }
    }
    if (!r.all_finite || !r.valid_indices || r.n_tris == 0) {
        return r;
    }

    r.diag = r.bbox.diag();
    double area_eps = 1e-12 * r.diag * r.diag;
    Vec3 ref = r.bbox.center();

    // Duplicate triangle detection (unordered vertex-id triple)
    std::map<std::tuple<int, int, int>, int> tri_mult;
    // Undirected edge map: (min, max) -> list of (tid, dir=+1 if u<v else -1)
    std::map<std::pair<int, int>, std::vector<std::pair<int, int>>> edges;
    std::vector<std::vector<int>> vtris(r.n_verts);
    std::vector<Vec3> tri_normals(r.n_tris, {0.0, 0.0, 0.0});
    r.tri_areas.assign(r.n_tris, 0.0);

    for (int tid = 0; tid < r.n_tris; ++tid) {
        const Tri& t = M.F[tid];
        int sv[3] = {t.a, t.b, t.c};
        std::sort(sv, sv + 3);
        tri_mult[{sv[0], sv[1], sv[2]}]++;

        const Vec3& p0 = M.V[t.a];
        const Vec3& p1 = M.V[t.b];
        const Vec3& p2 = M.V[t.c];
        Vec3 cr = cross(p1 - p0, p2 - p0);
        double cn = norm(cr);
        double ar = 0.5 * cn;
        r.tri_areas[tid] = ar;
        r.area += ar;
        if (cn > 0.0) tri_normals[tid] = cr * (1.0 / cn);
        if (ar <= area_eps) r.degen_tris++;
        r.signed_volume += dot(p0 - ref, cross(p1 - ref, p2 - ref)) / 6.0;

        vtris[t.a].push_back(tid);
        vtris[t.b].push_back(tid);
        vtris[t.c].push_back(tid);
        int vs[3] = {t.a, t.b, t.c};
        for (int e = 0; e < 3; ++e) {
            int u = vs[e], v = vs[(e + 1) % 3];
            if (u == v) continue;
            if (u < v) edges[{u, v}].push_back({tid, +1});
            else edges[{v, u}].push_back({tid, -1});
        }
    }

    for (const auto& kv : tri_mult) {
        if (kv.second > 1) r.dup_tris += (kv.second - 1);
    }

    const double fold_cos = std::cos(175.0 * 3.14159265358979323846 / 180.0);
    std::vector<std::vector<int>> tri_adj(r.n_tris);
    std::map<int, std::vector<int>> bdr_adj;
    for (const auto& kv : edges) {
        const auto& inc = kv.second;
        if (inc.size() == 1) {
            r.boundary_edges++;
            bdr_adj[kv.first.first].push_back(kv.first.second);
            bdr_adj[kv.first.second].push_back(kv.first.first);
        } else if (inc.size() == 2) {
            r.total_interior_edges++;
            int t0 = inc[0].first, d0 = inc[0].second;
            int t1 = inc[1].first, d1 = inc[1].second;
            if (d0 == d1) r.inconsistent_edges++;
            tri_adj[t0].push_back(t1);
            tri_adj[t1].push_back(t0);
            if (r.tri_areas[t0] > area_eps && r.tri_areas[t1] > area_eps) {
                double dp = dot(tri_normals[t0], tri_normals[t1]);
                if (dp < fold_cos) r.fold_edges++;
            }
        } else if (inc.size() > 2) {
            r.non_manifold_edges++;
            for (size_t i = 0; i < inc.size(); ++i) {
                for (size_t j = i + 1; j < inc.size(); ++j) {
                    tri_adj[inc[i].first].push_back(inc[j].first);
                    tri_adj[inc[j].first].push_back(inc[i].first);
                }
            }
        }
    }
    if (!bdr_adj.empty()) {
        std::set<int> bvis;
        for (const auto& kv : bdr_adj) {
            int start = kv.first;
            if (!bvis.insert(start).second) continue;
            Box3 bbox_c = Box3::empty();
            std::vector<int> q{start};
            while (!q.empty()) {
                int u = q.back();
                q.pop_back();
                bbox_c.expand(M.V[u]);
                auto it = bdr_adj.find(u);
                if (it == bdr_adj.end()) continue;
                for (int w : it->second) {
                    if (bvis.insert(w).second) q.push_back(w);
                }
            }
            r.bdr_comp_boxes.push_back(bbox_c);
            double cd = bbox_c.diag();
            if (cd > r.max_bdr_comp_diag) r.max_bdr_comp_diag = cd;
        }
    }

    // Bowtie vertex check: triangles around v must form a single edge-connected fan
    for (int v = 0; v < r.n_verts; ++v) {
        const auto& vt = vtris[v];
        if (vt.size() <= 1) continue;
        std::map<int, std::vector<int>> nbr_to_tris;
        for (int tid : vt) {
            const Tri& t = M.F[tid];
            int vs[3] = {t.a, t.b, t.c};
            for (int k = 0; k < 3; ++k) {
                if (vs[k] != v) nbr_to_tris[vs[k]].push_back(tid);
            }
        }
        std::set<int> visited;
        std::vector<int> q;
        q.push_back(vt[0]);
        visited.insert(vt[0]);
        while (!q.empty()) {
            int cur = q.back();
            q.pop_back();
            const Tri& t = M.F[cur];
            int vs[3] = {t.a, t.b, t.c};
            for (int k = 0; k < 3; ++k) {
                if (vs[k] == v) continue;
                auto it = nbr_to_tris.find(vs[k]);
                if (it == nbr_to_tris.end()) continue;
                for (int nxt : it->second) {
                    if (visited.insert(nxt).second) q.push_back(nxt);
                }
            }
        }
        if (visited.size() != vt.size()) r.bowtie_vertices++;
    }

    // Connected components & outer inverted component check
    r.comp_of.assign(r.n_tris, -1);
    int n_comp = 0;
    for (int tid = 0; tid < r.n_tris; ++tid) {
        if (r.comp_of[tid] != -1) continue;
        std::vector<int> q;
        q.push_back(tid);
        r.comp_of[tid] = n_comp;
        while (!q.empty()) {
            int cur = q.back();
            q.pop_back();
            for (int nxt : tri_adj[cur]) {
                if (r.comp_of[nxt] == -1) {
                    r.comp_of[nxt] = n_comp;
                    q.push_back(nxt);
                }
            }
        }
        n_comp++;
    }
    r.comp_count = n_comp;

    r.comp_closed.assign(n_comp, true);
    r.comp_orientable.assign(n_comp, true);
    r.comp_box.assign(n_comp, Box3::empty());
    r.comp_area.assign(n_comp, 0.0);
    std::vector<int> comp_rep_tri(n_comp, -1);
    std::vector<double> comp_best_area(n_comp, -1.0);
    for (int tid = 0; tid < r.n_tris; ++tid) {
        int c = r.comp_of[tid];
        const Tri& t = M.F[tid];
        r.comp_box[c].expand(M.V[t.a]);
        r.comp_box[c].expand(M.V[t.b]);
        r.comp_box[c].expand(M.V[t.c]);
        r.comp_area[c] += r.tri_areas[tid];
        if (r.tri_areas[tid] > comp_best_area[c]) {
            comp_best_area[c] = r.tri_areas[tid];
            comp_rep_tri[c] = tid;
        }
    }
    for (const auto& kv : edges) {
        const auto& inc = kv.second;
        if (inc.size() == 1) {
            r.comp_closed[r.comp_of[inc[0].first]] = false;
        } else if (inc.size() == 2) {
            int c0 = r.comp_of[inc[0].first];
            if (inc[0].second == inc[1].second) r.comp_orientable[c0] = false;
        } else {
            for (const auto& p : inc) {
                r.comp_closed[r.comp_of[p.first]] = false;
                r.comp_orientable[r.comp_of[p.first]] = false;
            }
        }
    }
    std::vector<double> comp_vol(n_comp, 0.0);
    for (int tid = 0; tid < r.n_tris; ++tid) {
        int c = r.comp_of[tid];
        Vec3 cref = r.comp_box[c].center();
        const Tri& t = M.F[tid];
        comp_vol[c] += dot(M.V[t.a] - cref, cross(M.V[t.b] - cref, M.V[t.c] - cref)) / 6.0;
    }
    for (int c = 0; c < n_comp; ++c) {
        if (!r.comp_closed[c] || !r.comp_orientable[c]) continue;
        double cdiag = r.comp_box[c].diag();
        double vol_eps = 1e-18 * cdiag * cdiag * cdiag;
        if (comp_vol[c] < -vol_eps) {
            // Check whether this negative-volume shell is a legitimate hollow cavity enclosed inside other components
            int rt = comp_rep_tri[c];
            if (rt >= 0 && n_comp > 1) {
                const Tri& t = M.F[rt];
                Vec3 pt = (M.V[t.a] + M.V[t.b] + M.V[t.c]) * (1.0 / 3.0);
                double w_other = mesh_winding_number(M, pt, &r.comp_of, c);
                if (w_other > 0.5) {
                    r.cavity_components++;
                    continue;
                }
            }
            r.outer_inverted_components++;
        }
    }

    // Exact self-intersections via BVH + exact dyadic BigInt tri-tri predicate.
    // Only non-degenerate triangles (area > area_eps) are tested on both input and output
    // so zero-area input triangles cannot inflate in_exact_si_pairs and hide new SIs.
    std::vector<int> non_degen_tids;
    non_degen_tids.reserve(r.n_tris);
    for (int i = 0; i < r.n_tris; ++i) {
        if (r.tri_areas[i] > area_eps) non_degen_tids.push_back(i);
    }
    TriBvh bvh;
    bvh.build(M, non_degen_tids);
    std::vector<int> cands;
    cands.reserve(64);
    for (int i : non_degen_tids) {
        const Tri& ti = M.F[i];
        Box3 bi = tri_box(M, i);
        cands.clear();
        bvh.query_overlap(bi, cands);
        for (int j : cands) {
            if (j <= i) continue;
            if (tri_tri_improper_intersect(M, ti, M.F[j])) {
                r.exact_si_pairs++;
                if (r.exact_si_pairs >= si_cap) {
                    r.si_capped = true;
                    break;
                }
            }
        }
        if (r.si_capped) break;
    }

    return r;
}

// ============================================================================
// Independent Shape Fidelity: Hole-Local Hausdorff + Area/Component WN IoU
// ============================================================================
static const double HAUSDORFF_BARY[10][3] = {
    {1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0},
    {0.5, 0.5, 0.0},
    {0.5, 0.0, 0.5},
    {0.0, 0.5, 0.5},
    {0.7, 0.15, 0.15},
    {0.15, 0.7, 0.15},
    {0.15, 0.15, 0.7},
    {0.45, 0.45, 0.10},
    {0.45, 0.10, 0.45},
    {0.10, 0.45, 0.45}
};

static double directed_hausdorff_bvh(const Mesh& src, const TriBvh& dst_bvh) {
    // 10 deterministic symmetric barycentric points per triangle + all triangle vertices
    std::vector<char> used(src.V.size(), 0);
    for (const auto& t : src.F) used[t.a] = used[t.b] = used[t.c] = 1;
    std::vector<double> best(worker_count(), 0.0);
    parallel_for(src.V.size(), 256, [&](size_t i, int w) {
        if (used[i]) best[w] = std::max(best[w], dst_bvh.nearest_dist2(src.V[i]));
    });
    parallel_for(src.F.size(), 64, [&](size_t i, int w) {
        const Tri& t = src.F[i];
        for (int s = 0; s < 10; ++s) {
            Vec3 p = src.V[t.a] * HAUSDORFF_BARY[s][0] + src.V[t.b] * HAUSDORFF_BARY[s][1] + src.V[t.c] * HAUSDORFF_BARY[s][2];
            best[w] = std::max(best[w], dst_bvh.nearest_dist2(p));
        }
    });
    double max_d2 = *std::max_element(best.begin(), best.end());
    return std::sqrt(std::max(0.0, max_d2));
}

struct HoleLocalHausdorff {
    double hd_global = 0.0;
    double hd_outside_holes = 0.0;
    double excess_rel = 0.0;
};

static HoleLocalHausdorff directed_hausdorff_out_to_in_hole_local(
    const Mesh& Out,
    const TriBvh& bvh_in,
    const std::vector<Box3>& bdr_comp_boxes,
    double in_diag
) {
    std::vector<HoleLocalHausdorff> part(worker_count());
    const double base_tol = 0.02 * in_diag;
    struct HoleEnv {
        Box3 box;
        double pad2;
        double local_tol;
    };
    std::vector<HoleEnv> envs;
    envs.reserve(bdr_comp_boxes.size());
    for (const Box3& bc : bdr_comp_boxes) {
        double dc = bc.diag();
        double pad = std::max(base_tol, 0.10 * dc);
        envs.push_back({bc, pad * pad, std::max(base_tol, 0.55 * dc)});
    }

    auto eval_pt = [&](const Vec3& p, HoleLocalHausdorff& res) {
        double d2 = bvh_in.nearest_dist2(p);
        double d = std::sqrt(std::max(0.0, d2));
        if (d > res.hd_global) res.hd_global = d;
        if (d <= res.hd_outside_holes && d <= base_tol) return;
        bool in_any_hole = false;
        double tol = base_tol;
        for (const auto& he : envs) {
            if (he.box.dist2_point(p) <= he.pad2) {
                in_any_hole = true;
                if (he.local_tol > tol) tol = he.local_tol;
            }
        }
        if (!in_any_hole && d > res.hd_outside_holes) {
            res.hd_outside_holes = d;
        }
        if (d > tol && in_diag > 0.0) {
            double ex = (d - tol) / in_diag;
            if (ex > res.excess_rel) res.excess_rel = ex;
        }
    };

    std::vector<char> used(Out.V.size(), 0);
    for (const auto& t : Out.F) used[t.a] = used[t.b] = used[t.c] = 1;
    parallel_for(Out.V.size(), 256, [&](size_t i, int w) {
        if (used[i]) eval_pt(Out.V[i], part[w]);
    });
    parallel_for(Out.F.size(), 64, [&](size_t i, int w) {
        const Tri& t = Out.F[i];
        for (int s = 0; s < 10; ++s)
            eval_pt(Out.V[t.a] * HAUSDORFF_BARY[s][0] + Out.V[t.b] * HAUSDORFF_BARY[s][1] + Out.V[t.c] * HAUSDORFF_BARY[s][2], part[w]);
    });
    HoleLocalHausdorff res;
    for (const HoleLocalHausdorff& h : part) {
        res.hd_global = std::max(res.hd_global, h.hd_global);
        res.hd_outside_holes = std::max(res.hd_outside_holes, h.hd_outside_holes);
        res.excess_rel = std::max(res.excess_rel, h.excess_rel);
    }
    return res;
}

static double min_positive_box_extent(const Box3& b, double fallback_diag) {
    double best = fallback_diag;
    for (int k = 0; k < 3; ++k) {
        double e = b.hi[k] - b.lo[k];
        if (e > 1e-12 * fallback_diag && e < best) best = e;
    }
    return best;
}

struct ShapeReport {
    double hd_in_to_out = 0.0;
    double hd_out_to_in = 0.0;
    double hd_out_to_in_outside_holes = 0.0;
    double hd_out_to_in_excess_rel = 0.0;
    double hd_sym_rel = 0.0;
    bool wn_iou_valid = false;
    double wn_iou = 0.0;
    double wn_iou_clear = 0.0;      // the same over the points where the input says clearly what is solid (winding number below 0.2 or above 0.8)
    int wn_clear_union = 0;
    double lost_comp_area_frac_clear = 0.0;     // lost_comp_area_frac, only from points with a winding number of the input above 0.8
    double wn_guess = 0.0;          // share of the solid points that lie where the input is not clear, farther than 1 % of the diagonal from its surface
    int wn_in_inside = 0;
    int wn_out_inside = 0;
    int wn_intersection = 0;
    int wn_union = 0;
    int lost_comp_count = 0;
    double lost_comp_area_frac = 0.0;
    int invented_comp_count = 0;
    double invented_comp_area_frac = 0.0;
    double area_ratio = 0.0;
    double vol_ratio = 0.0;
    bool has_vol_ratio = false;
    // the input's surface that is seen from outside (see visible_surface), as shares of the samples
    int vis_samples = 0;
    double vis_share = 0.0;         // of all samples: seen from at least one side
    double vis_two_sided = 0.0;     // of the seen ones: seen from both sides, eg an open sheet or the inside of a bowl; such surface bounds no solid
    double vis_lost_one = 0.0;      // of the seen ones: one-sided and farther than 1 % of the diagonal from the output
    double vis_lost_two = 0.0;      // the same for the two-sided ones
    double vis_lost_one_open = 0.0; // of vis_lost_one: the input is not solid on both sides there (a wall inside a solid that is only seen through a hole of the file may go)
    double vis_lost_one_fine = 0.0; // one-sided and farther than 0.2 % of the diagonal
    double hollow_filled = 0.0;     // share of all samples: seen from no side, and 1 % of the diagonal beside it the input is empty and the output solid (at least 0.5 % deep)
    double add_far = 0.0;           // share of the output's area farther than 2 % of the diagonal from the input (measured only if hd_out_to_in is above that)
    double add_free = 0.0;          // the part of add_far that closes no opening (see added_surface)
};

// Which part of the input's surface is seen from outside, and which part of that is missing in the output. No winding number and no orientation is used, so files with
// turned or doubled faces are judged like others; walls inside a union of bodies are not seen and may go. 4000 area-weighted samples, 64 directions.
static void visible_surface(const Mesh& In, const MeshReport& ri, const Mesh& Out, const TriBvh& bvh_in, const TriBvh& bvh_out, ShapeReport& sr) {
    std::vector<double> cdf;
    double acc = 0.0;
    for (size_t tid = 0; tid < In.F.size(); ++tid) {
        acc += std::max(0.0, ri.tri_areas[tid]);
        cdf.push_back(acc);
    }
    if (!(acc > 0.0)) return;
    std::vector<Vec3> dirs;
    for (int i = 0; i < 64; ++i) {
        double z = 1.0 - 2.0 * (i + 0.5) / 64.0, r = std::sqrt(1.0 - z * z), f = 2.39996322972865332 * i;
        dirs.push_back({r * std::cos(f), r * std::sin(f), z});
    }
    SplitMix64 rng(0x5649534942454c45ULL);
    const int N = 4000;
    const double eps = 1e-6 * ri.diag;
    std::vector<Vec3> gone;     // 0.3 % of the diagonal to both sides of the one-sided lost samples
    std::vector<Vec3> beside;   // 1 % of the diagonal to both sides of the first 500 unseen samples
    int unseen = 0;
    int seen = 0, two = 0, lost1 = 0, lost2 = 0, fine1 = 0;
    for (int i = 0; i < N; ++i) {
        double u = rng.next_unit() * acc;
        size_t tid = static_cast<size_t>(std::upper_bound(cdf.begin(), cdf.end(), u) - cdf.begin());
        if (tid >= In.F.size()) tid = In.F.size() - 1;
        const Tri& t = In.F[tid];
        const Vec3 &a = In.V[t.a], &b = In.V[t.b], &c = In.V[t.c];
        double r1 = std::sqrt(rng.next_unit()), r2 = rng.next_unit();
        Vec3 p = a * (1.0 - r1) + b * (r1 * (1.0 - r2)) + c * (r1 * r2);
        Vec3 n = cross(b - a, c - a);
        double nl = norm(n);
        if (!(nl > 0.0)) continue;
        n = n * (1.0 / nl);
        bool side[2] = {false, false};
        for (int k = 0; k < 2; ++k) {
            double sign = k == 0 ? 1.0 : -1.0;
            for (const Vec3& d : dirs) {
                if (sign * dot(d, n) <= 0.0) continue;
                if (!bvh_in.ray_hits(p + n * (sign * eps), d)) {
                    side[k] = true;
                    break;
                }
            }
        }
        if (!side[0] && !side[1]) {
            if (unseen++ < 500) {
                beside.push_back(p + n * (0.01 * ri.diag));
                beside.push_back(p + n * (-0.01 * ri.diag));
            }
            continue;
        }
        seen++;
        double dist = std::sqrt(bvh_out.nearest_dist2(p));
        if (side[0] && side[1]) {
            two++;
            if (dist > 0.01 * ri.diag) lost2++;
        } else {
            if (dist > 0.01 * ri.diag) {
                lost1++;
                gone.push_back(p + n * (0.003 * ri.diag));
                gone.push_back(p + n * (-0.003 * ri.diag));
            }
            if (dist > 0.002 * ri.diag) fine1++;
        }
    }
    if (unseen > 0) {
        std::vector<char> filled(beside.size(), 0);
        parallel_for(beside.size(), 4, [&](size_t i, int) {
            // (deeper than 0.5 %: beside an edge of the hollow a wall that moved a little covers the place too)
            filled[i] = bvh_out.nearest_dist2(beside[i]) > 0.005 * 0.005 * ri.diag * ri.diag
                && std::fabs(mesh_winding_number(In, beside[i])) < 0.5 && std::fabs(mesh_winding_number(Out, beside[i])) > 0.5;
        });
        int k = 0;
        for (size_t i = 0; i < filled.size(); i += 2) k += filled[i] || filled[i + 1];
        sr.hollow_filled = k / (0.5 * static_cast<double>(beside.size())) * unseen / static_cast<double>(N);
    }
    sr.vis_samples = seen;
    sr.vis_share = seen / static_cast<double>(N);
    if (seen == 0) return;
    sr.vis_two_sided = two / static_cast<double>(seen);
    sr.vis_lost_one = lost1 / static_cast<double>(seen);
    sr.vis_lost_two = lost2 / static_cast<double>(seen);
    std::vector<char> solid(gone.size(), 0);
    parallel_for(gone.size(), 4, [&](size_t i, int) { solid[i] = std::fabs(mesh_winding_number(In, gone[i])) > 0.5; });
    int open1 = 0;
    for (size_t i = 0; i < solid.size(); i += 2) open1 += !(solid[i] && solid[i + 1]);
    sr.vis_lost_one_open = open1 / static_cast<double>(seen);
    sr.vis_lost_one_fine = fine1 / static_cast<double>(seen);
}

// Does surface that is far from the input close an opening of it? There the winding number of the input lies between outside (0) and inside (1), whatever number of pieces the
// rim has; around a body that was added it is about 0, in a filled hollow about 1. 1000 area-weighted samples of the output triangles whose centre is far from the input.
static void added_surface(const Mesh& In, const MeshReport& ri, const Mesh& Out, const MeshReport& ro, const TriBvh& bvh_in, ShapeReport& sr) {
    const double limit = 0.02 * ri.diag;
    if (!(sr.hd_out_to_in > limit) || !(ro.area > 0.0)) return;
    std::vector<char> far(Out.F.size(), 0);
    parallel_for(Out.F.size(), 64, [&](size_t i, int) {
        const Tri& t = Out.F[i];
        far[i] = bvh_in.nearest_dist2((Out.V[t.a] + Out.V[t.b] + Out.V[t.c]) * (1.0 / 3.0)) > limit * limit;
    });
    std::vector<double> cdf;
    double acc = 0.0;
    for (size_t i = 0; i < Out.F.size(); ++i) {
        if (far[i]) acc += std::max(0.0, ro.tri_areas[i]);
        cdf.push_back(acc);
    }
    if (!(acc > 0.0)) return;
    SplitMix64 rng(0x4144444544535552ULL);
    std::vector<Vec3> p;
    for (int i = 0; i < 1000; ++i) {
        size_t tid = static_cast<size_t>(std::upper_bound(cdf.begin(), cdf.end(), rng.next_unit() * acc) - cdf.begin());
        const Tri& t = Out.F[std::min(tid, Out.F.size() - 1)];
        double r1 = std::sqrt(rng.next_unit()), r2 = rng.next_unit();
        p.push_back(Out.V[t.a] * (1.0 - r1) + Out.V[t.b] * (r1 * (1.0 - r2)) + Out.V[t.c] * (r1 * r2));
    }
    std::vector<double> w(p.size());
    parallel_for(p.size(), 4, [&](size_t i, int) { w[i] = std::fabs(mesh_winding_number(In, p[i])); });
    int open = 0;
    for (double x : w) open += !(x > 0.15 && x < 0.85);
    sr.add_far = acc / ro.area;
    sr.add_free = sr.add_far * open / static_cast<double>(p.size());
}

static ShapeReport compare_shape(const Mesh& In, const MeshReport& ri, const Mesh& Out, const MeshReport& ro) {
    ShapeReport sr;
    if (!ri.all_finite || !ri.valid_indices || ri.n_tris == 0 ||
        !ro.all_finite || !ro.valid_indices || ro.n_tris == 0 || ri.diag <= 0.0) {
        return sr;
    }

    TriBvh bvh_in, bvh_out;
    bvh_in.build(In);
    bvh_out.build(Out);

    visible_surface(In, ri, Out, bvh_in, bvh_out, sr);
    sr.hd_in_to_out = directed_hausdorff_bvh(In, bvh_out);
    HoleLocalHausdorff hl = directed_hausdorff_out_to_in_hole_local(Out, bvh_in, ri.bdr_comp_boxes, ri.diag);
    sr.hd_out_to_in = hl.hd_global;
    sr.hd_out_to_in_outside_holes = hl.hd_outside_holes;
    sr.hd_out_to_in_excess_rel = hl.excess_rel;
    added_surface(In, ri, Out, ro, bvh_in, sr);
    sr.hd_sym_rel = std::max(sr.hd_in_to_out, sr.hd_out_to_in) / ri.diag;

    if (ri.area > 0.0) sr.area_ratio = ro.area / ri.area;
    if (ri.boundary_edges == 0 && ri.inconsistent_edges == 0 && std::fabs(ri.signed_volume) > 1e-18 * ri.diag * ri.diag * ri.diag) {
        sr.has_vol_ratio = true;
        sr.vol_ratio = ro.signed_volume / std::fabs(ri.signed_volume);
    }

    // Independent exact solid-angle generalized winding number IoU
    // 512 uniform union-bbox points + 512 area-weighted near-surface offset points = 1024 deterministic points
    Box3 ubox = ri.bbox;
    ubox.expand(ro.bbox);
    Vec3 ext = ubox.hi_vec() - ubox.lo_vec();
    Vec3 pad = ext * 0.05 + Vec3{1e-9 * ri.diag, 1e-9 * ri.diag, 1e-9 * ri.diag};
    Vec3 lo = ubox.lo_vec() - pad;
    Vec3 hi = ubox.hi_vec() + pad;

    SplitMix64 rng(0x4d41525f574e494fULL);
    std::vector<Vec3> pts;
    pts.reserve(1024);
    for (int i = 0; i < 512; ++i) {
        pts.push_back({
            lo.x + rng.next_unit() * (hi.x - lo.x),
            lo.y + rng.next_unit() * (hi.y - lo.y),
            lo.z + rng.next_unit() * (hi.z - lo.z)
        });
    }

    auto add_near_surface_area_weighted = [&](const Mesh& M, const MeshReport& rm, int count) {
        if (M.F.empty() || rm.area <= 0.0) return;
        std::vector<double> cdf;
        std::vector<int> tids;
        cdf.reserve(M.F.size());
        tids.reserve(M.F.size());
        double acc = 0.0;
        for (size_t tid = 0; tid < M.F.size(); ++tid) {
            double a = rm.tri_areas[tid];
            if (a > 0.0) {
                acc += a;
                cdf.push_back(acc);
                tids.push_back(static_cast<int>(tid));
            }
        }
        if (tids.empty() || acc <= 0.0) return;
        for (int i = 0; i < count; ++i) {
            double u = rng.next_unit() * acc;
            auto it = std::lower_bound(cdf.begin(), cdf.end(), u);
            size_t pos = (it == cdf.end()) ? (tids.size() - 1) : static_cast<size_t>(it - cdf.begin());
            int tid = tids[pos];
            const Tri& t = M.F[tid];
            const Vec3& a = M.V[t.a];
            const Vec3& b = M.V[t.b];
            const Vec3& c = M.V[t.c];
            double r1 = std::sqrt(rng.next_unit());
            double r2 = rng.next_unit();
            Vec3 p = a * (1.0 - r1) + b * (r1 * (1.0 - r2)) + c * (r1 * r2);
            Vec3 n = cross(b - a, c - a);
            double nl = norm(n);
            if (nl > 0.0) {
                n = n * (1.0 / nl);
                double sign = (i % 2 == 0) ? 1.0 : -1.0;
                int comp = rm.comp_of[tid];
                double cdiag = rm.comp_box[comp].diag();
                double min_dim = min_positive_box_extent(rm.comp_box[comp], cdiag > 0.0 ? cdiag : ri.diag);
                double global_step = (0.005 + 0.025 * rng.next_unit()) * ri.diag;
                double local_cap = 0.25 * min_dim;
                double step = std::min(global_step, local_cap);
                p = p + n * (sign * step);
            }
            pts.push_back(p);
        }
    };
    add_near_surface_area_weighted(In, ri, 256);
    add_near_surface_area_weighted(Out, ro, 256);

    std::vector<double> w_in(pts.size()), w_out(pts.size());
    parallel_for(pts.size(), 4, [&](size_t i, int) {
        w_in[i] = mesh_winding_number(In, pts[i]);
        w_out[i] = mesh_winding_number(Out, pts[i]);
    });
    int clear_both = 0, guess = 0;
    for (size_t i = 0; i < pts.size(); ++i) {
        double wi = w_in[i], wo = w_out[i];
        bool in_inside = (std::fabs(wi) > 0.5);
        bool out_inside = (wo > 0.5);
        if (in_inside) sr.wn_in_inside++;
        if (out_inside) sr.wn_out_inside++;
        if (in_inside && out_inside) sr.wn_intersection++;
        if (in_inside || out_inside) sr.wn_union++;
        double ai = std::fabs(wi);
        if (ai < 0.2 || ai > 0.8) {
            clear_both += ai > 0.8 && out_inside;
            sr.wn_clear_union += ai > 0.8 || out_inside;
        } else if (out_inside && bvh_in.nearest_dist2(pts[i]) > 0.01 * 0.01 * ri.diag * ri.diag) {
            guess++;
        }
    }

    sr.wn_iou_clear = sr.wn_clear_union > 0 ? clear_both / static_cast<double>(sr.wn_clear_union) : 0.0;
    sr.wn_guess = sr.wn_out_inside > 0 ? guess / static_cast<double>(sr.wn_out_inside) : 0.0;
    double inc_frac = (ri.total_interior_edges > 0)
        ? (static_cast<double>(ri.inconsistent_edges) / static_cast<double>(ri.total_interior_edges))
        : 0.0;
    if (inc_frac <= 0.05 && sr.wn_in_inside >= 20 && sr.wn_union > 0) {
        sr.wn_iou_valid = true;
        sr.wn_iou = static_cast<double>(sr.wn_intersection) / static_cast<double>(sr.wn_union);
    }

    // Per-component solid correspondence check (catches lost small/thin parts and invented extra bodies
    // regardless of mesh tessellation density). Up to 64 largest components by area per side.
    auto check_components = [&](const Mesh& Src, const MeshReport& rs, bool src_is_in,
                                int& miss_count, double& miss_area_frac, double* miss_clear) {
        miss_count = 0;
        miss_area_frac = 0.0;
        if (!sr.wn_iou_valid || rs.comp_count <= 0 || rs.area <= 0.0) return;

        std::vector<std::vector<int>> comp_tris(rs.comp_count);
        for (int tid = 0; tid < rs.n_tris; ++tid) {
            if (rs.tri_areas[tid] > 0.0) comp_tris[rs.comp_of[tid]].push_back(tid);
        }
        std::vector<int> order(rs.comp_count);
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), [&](int a, int b) {
            if (rs.comp_area[a] != rs.comp_area[b]) return rs.comp_area[a] > rs.comp_area[b];
            return a < b;
        });

        int checked = 0;
        double miss_area = 0.0, clear_area = 0.0;
        for (int c : order) {
            if (checked >= 64) break;
            if (rs.comp_area[c] < 1e-5 * rs.area || comp_tris[c].empty()) continue;
            double cdiag = rs.comp_box[c].diag();
            if (cdiag <= 0.0) continue;
            checked++;

            std::vector<double> cdf;
            cdf.reserve(comp_tris[c].size());
            double acc = 0.0;
            for (int tid : comp_tris[c]) {
                acc += rs.tri_areas[tid];
                cdf.push_back(acc);
            }
            if (acc <= 0.0) continue;

            double min_dim = min_positive_box_extent(rs.comp_box[c], cdiag);
            int src_inside = 0;
            int both_inside = 0;
            int clear_inside = 0, clear_both = 0;
            std::vector<Vec3> qs;
            // 12 area-weighted samples per component: 6 along +n, 6 along -n
            // Half use ultra-near scale (handles tilted thin bars/plates), half use component min-extent scale.
            for (int i = 0; i < 12; ++i) {
                double u = rng.next_unit() * acc;
                auto it = std::lower_bound(cdf.begin(), cdf.end(), u);
                size_t pos = (it == cdf.end()) ? (comp_tris[c].size() - 1) : static_cast<size_t>(it - cdf.begin());
                int tid = comp_tris[c][pos];
                const Tri& t = Src.F[tid];
                const Vec3& a = Src.V[t.a];
                const Vec3& b = Src.V[t.b];
                const Vec3& cv = Src.V[t.c];
                double r1 = std::sqrt(rng.next_unit());
                double r2 = rng.next_unit();
                Vec3 p = a * (1.0 - r1) + b * (r1 * (1.0 - r2)) + cv * (r1 * r2);
                Vec3 n = cross(b - a, cv - a);
                double nl = norm(n);
                if (nl <= 0.0) continue;
                n = n * (1.0 / nl);
                double sign = (i % 2 == 0) ? 1.0 : -1.0;
                double step = (i < 6)
                    ? ((0.0005 + 0.0015 * rng.next_unit()) * cdiag)
                    : std::min(0.02 * cdiag, (0.05 + 0.20 * rng.next_unit()) * min_dim);
                Vec3 q = p + n * (sign * step);
                qs.push_back(q);
            }
            std::vector<double> qi(qs.size()), qo(qs.size());
            parallel_for(qs.size(), 1, [&](size_t i, int) {
                qi[i] = mesh_winding_number(In, qs[i]);
                qo[i] = mesh_winding_number(Out, qs[i]);
            });
            for (size_t i = 0; i < qs.size(); ++i) {
                bool in_in = (std::fabs(qi[i]) > 0.5);
                bool out_in = (qo[i] > 0.5);
                if (std::fabs(qi[i]) > 0.8) {
                    clear_inside++;
                    clear_both += out_in;
                }
                if (src_is_in) {
                    if (in_in) {
                        src_inside++;
                        if (out_in) both_inside++;
                    }
                } else {
                    if (out_in) {
                        src_inside++;
                        if (in_in) both_inside++;
                    }
                }
            }
            if (clear_inside >= 3 && 4 * clear_both < clear_inside) clear_area += rs.comp_area[c];
            if (src_inside >= 3 && (4 * both_inside < src_inside)) {
                miss_count++;
                miss_area += rs.comp_area[c];
            }
        }
        miss_area_frac = miss_area / rs.area;
        if (miss_clear) *miss_clear = clear_area / rs.area;
    };

    check_components(In, ri, true, sr.lost_comp_count, sr.lost_comp_area_frac, &sr.lost_comp_area_frac_clear);
    check_components(Out, ro, false, sr.invented_comp_count, sr.invented_comp_area_frac, nullptr);
    return sr;
}

// ============================================================================
// Self-Test of Independent Predicates, Solid Angle & Containment Logic
// ============================================================================
static Mesh make_box_mesh(double x0, double y0, double z0, double x1, double y1, double z1, bool invert) {
    Mesh m;
    m.V = {
        {x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0}, {x0, y1, z0},
        {x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}
    };
    std::vector<Tri> tris = {
        {0, 2, 1}, {0, 3, 2}, // bottom (-z)
        {4, 5, 6}, {4, 6, 7}, // top (+z)
        {0, 1, 5}, {0, 5, 4}, // front (-y)
        {2, 3, 7}, {2, 7, 6}, // back (+y)
        {1, 2, 6}, {1, 6, 5}, // right (+x)
        {3, 0, 4}, {3, 4, 7}  // left (-x)
    };
    if (invert) {
        for (auto& t : tris) std::swap(t.b, t.c);
    }
    m.F = std::move(tris);
    return m;
}

static int run_selftest() {
    // 1. Exact orient2d / orient3d
    if (orient2d_exact(0, 0, 1, 0, 0, 1) != 1) return 10;
    if (orient2d_exact(0, 0, 0, 1, 1, 0) != -1) return 11;
    if (orient2d_exact(0, 0, 1, 1, 2, 2) != 0) return 12;
    if (orient3d_exact({0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}) != -1) return 13;
    if (orient3d_exact({0, 0, 0}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}) != 1) return 14;
    if (orient3d_exact({0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0.5, 0.5, 0}) != 0) return 15;

    // 2. Degenerate / coincident-vertex point_tri_dist2 guards
    double d_coinc = point_tri_dist2({0.5, 1.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0});
    double d_collin = point_tri_dist2({0.5, 2.0, 0.0}, {0.0, 0.0, 0.0}, {0.5, 0.0, 0.0}, {1.0, 0.0, 0.0});
    double d_point = point_tri_dist2({3.0, 4.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
    if (!std::isfinite(d_coinc) || std::fabs(d_coinc - 1.0) > 1e-12 ||
        !std::isfinite(d_collin) || std::fabs(d_collin - 4.0) > 1e-12 ||
        !std::isfinite(d_point) || std::fabs(d_point - 25.0) > 1e-12) {
        std::fprintf(stderr, "point_tri_dist2 degenerate guard failed\n");
        return 16;
    }

    // 3. Exact solid-angle winding number on unit cube
    Mesh cube = make_box_mesh(0, 0, 0, 1, 1, 1, false);
    double w_in = mesh_winding_number(cube, {0.5, 0.5, 0.5});
    double w_out = mesh_winding_number(cube, {2.0, 0.5, 0.5});
    if (std::fabs(w_in - 1.0) > 1e-12 || std::fabs(w_out) > 1e-12) {
        std::fprintf(stderr, "solid angle failed: w_in=%.12f w_out=%.12f\n", w_in, w_out);
        return 17;
    }

    // 4. Hollow box (outer positive + inner negative cavity): cavity must NOT count as outer_inverted_components
    Mesh hollow = make_box_mesh(0, 0, 0, 1, 1, 1, false);
    Mesh inner = make_box_mesh(0.25, 0.25, 0.25, 0.75, 0.75, 0.75, true);
    int base = static_cast<int>(hollow.V.size());
    hollow.V.insert(hollow.V.end(), inner.V.begin(), inner.V.end());
    for (auto t : inner.F) hollow.F.push_back({t.a + base, t.b + base, t.c + base});
    MeshReport rh = analyze_mesh(hollow);
    if (rh.outer_inverted_components != 0 || rh.cavity_components != 1 || rh.exact_si_pairs != 0) {
        std::fprintf(stderr, "hollow box check failed: outer_inv=%d cav=%d si=%d\n",
                     rh.outer_inverted_components, rh.cavity_components, rh.exact_si_pairs);
        return 18;
    }

    // 5. Standalone inverted cube AND side-by-side inverted cube MUST count as outer_inverted_components == 1
    Mesh inv_cube = make_box_mesh(0, 0, 0, 1, 1, 1, true);
    MeshReport ri = analyze_mesh(inv_cube);
    if (ri.outer_inverted_components != 1) {
        std::fprintf(stderr, "inverted cube check failed: outer_inv=%d\n", ri.outer_inverted_components);
        return 19;
    }
    Mesh side_by_side = make_box_mesh(0, 0, 0, 1, 1, 1, false);
    Mesh side_inv = make_box_mesh(2, 0, 0, 3, 1, 1, true);
    int sbase = static_cast<int>(side_by_side.V.size());
    side_by_side.V.insert(side_by_side.V.end(), side_inv.V.begin(), side_inv.V.end());
    for (auto t : side_inv.F) side_by_side.F.push_back({t.a + sbase, t.b + sbase, t.c + sbase});
    MeshReport rs = analyze_mesh(side_by_side);
    if (rs.outer_inverted_components != 1 || rs.cavity_components != 0) {
        std::fprintf(stderr, "side-by-side inverted cube check failed: outer_inv=%d cav=%d\n",
                     rs.outer_inverted_components, rs.cavity_components);
        return 22;
    }

    // 6. Duplicate-vertex triangles must never trigger OOB in tri_tri_improper_intersect or analyze_mesh
    Mesh dup_v;
    dup_v.V = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    dup_v.F = {{0, 0, 1}, {0, 0, 2}, {0, 2, 3}};
    if (tri_tri_improper_intersect(dup_v, dup_v.F[0], dup_v.F[1]) ||
        tri_tri_improper_intersect(dup_v, dup_v.F[0], dup_v.F[2])) {
        std::fprintf(stderr, "duplicate-vertex tri_tri_improper_intersect guard failed\n");
        return 20;
    }
    MeshReport rd = analyze_mesh(dup_v);
    if (rd.duplicate_vertex_tris != 2) {
        std::fprintf(stderr, "duplicate-vertex analyze_mesh check failed: %d\n", rd.duplicate_vertex_tris);
        return 21;
    }

    // 7. Exact SI cap enforcement check
    Mesh si_mesh = make_box_mesh(0, 0, 0, 1, 1, 1, false);
    Mesh si_b2 = make_box_mesh(0.5, 0.5, 0.5, 1.5, 1.5, 1.5, false);
    int b2 = static_cast<int>(si_mesh.V.size());
    si_mesh.V.insert(si_mesh.V.end(), si_b2.V.begin(), si_b2.V.end());
    for (auto t : si_b2.F) si_mesh.F.push_back({t.a + b2, t.b + b2, t.c + b2});
    MeshReport rcap = analyze_mesh(si_mesh, 5);
    if (!rcap.si_capped || rcap.exact_si_pairs != 5) {
        std::fprintf(stderr, "SI cap check failed: capped=%d pairs=%d\n",
                     rcap.si_capped ? 1 : 0, rcap.exact_si_pairs);
        return 23;
    }

    std::printf("{\"selftest_ok\":true}\n");
    return 0;
}

static void print_double_json(const char* key, double v, bool trailing_comma) {
    if (std::isfinite(v)) {
        std::printf("\"%s\":%.12g%s", key, v, trailing_comma ? "," : "");
    } else {
        std::printf("\"%s\":null%s", key, trailing_comma ? "," : "");
    }
}

static void print_mesh_report_fields(const char* prefix, const MeshReport& r) {
    std::printf("\"%sn_verts\":%d,", prefix, r.n_verts);
    std::printf("\"%sn_tris\":%d,", prefix, r.n_tris);
    std::printf("\"%sall_finite\":%s,", prefix, r.all_finite ? "true" : "false");
    std::printf("\"%svalid_indices\":%s,", prefix, r.valid_indices ? "true" : "false");
    std::printf("\"%sdup_vert_tris\":%d,", prefix, r.duplicate_vertex_tris);
    std::printf("\"%sboundary_edges\":%d,", prefix, r.boundary_edges);
    std::printf("\"%snonmanifold_edges\":%d,", prefix, r.non_manifold_edges);
    std::printf("\"%sinconsistent_edges\":%d,", prefix, r.inconsistent_edges);
    std::printf("\"%sbowtie_verts\":%d,", prefix, r.bowtie_vertices);
    std::printf("\"%sdup_tris\":%d,", prefix, r.dup_tris);
    std::printf("\"%sdegen_tris\":%d,", prefix, r.degen_tris);
    std::printf("\"%sfold_edges\":%d,", prefix, r.fold_edges);
    std::printf("\"%scomp_count\":%d,", prefix, r.comp_count);
    std::printf("\"%souter_inverted_components\":%d,", prefix, r.outer_inverted_components);
    std::printf("\"%scavity_components\":%d,", prefix, r.cavity_components);
    std::string k_diag = std::string(prefix) + "diag";
    std::string k_bdiag = std::string(prefix) + "max_bdr_comp_diag";
    std::string k_area = std::string(prefix) + "area";
    std::string k_vol = std::string(prefix) + "signed_volume";
    print_double_json(k_diag.c_str(), r.diag, true);
    print_double_json(k_bdiag.c_str(), r.max_bdr_comp_diag, true);
    print_double_json(k_area.c_str(), r.area, true);
    print_double_json(k_vol.c_str(), r.signed_volume, true);
    std::printf("\"%sexact_si_pairs\":%d,", prefix, r.exact_si_pairs);
    std::printf("\"%ssi_capped\":%s,", prefix, r.si_capped ? "true" : "false");
}

} // namespace

int main(int argc, char** argv) {
    if (argc >= 2 && std::string(argv[1]) == "selftest") {
        return run_selftest();
    }
    int si_cap = 200000;
    std::vector<std::string> pos;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--si-cap" && i + 1 < argc) {
            si_cap = std::atoi(argv[++i]);
            if (si_cap <= 0) {
                std::fprintf(stderr, "invalid --si-cap value\n");
                return 2;
            }
        } else {
            pos.push_back(a);
        }
    }
    if (pos.size() != 2) {
        std::fprintf(stderr, "usage: judge_autorepair selftest | judge_autorepair [--si-cap N] <in.g3ar> <out.g3ar>\n");
        return 2;
    }

    Mesh In, Out;
    std::string err;
    if (!read_g3ar(pos[0], In, err)) {
        std::fprintf(stderr, "in read error: %s\n", err.c_str());
        return 3;
    }
    if (!read_g3ar(pos[1], Out, err)) {
        std::fprintf(stderr, "out read error: %s\n", err.c_str());
        return 3;
    }

    MeshReport ri = analyze_mesh(In, si_cap);
    MeshReport ro = analyze_mesh(Out, si_cap);
    ShapeReport sr = compare_shape(In, ri, Out, ro);

    double hd_in_rel = (ri.diag > 0.0) ? (sr.hd_in_to_out / ri.diag) : 0.0;
    double hd_out_rel = (ri.diag > 0.0) ? (sr.hd_out_to_in / ri.diag) : 0.0;
    double hd_out_outside_rel = (ri.diag > 0.0) ? (sr.hd_out_to_in_outside_holes / ri.diag) : 0.0;

    std::printf("{");
    print_mesh_report_fields("in_", ri);
    print_mesh_report_fields("out_", ro);
    print_double_json("hd_in_to_out", sr.hd_in_to_out, true);
    print_double_json("hd_out_to_in", sr.hd_out_to_in, true);
    print_double_json("hd_in_to_out_rel", hd_in_rel, true);
    print_double_json("hd_out_to_in_rel", hd_out_rel, true);
    print_double_json("hd_out_to_in_outside_holes_rel", hd_out_outside_rel, true);
    print_double_json("hd_out_to_in_excess_rel", sr.hd_out_to_in_excess_rel, true);
    print_double_json("hd_sym_rel", sr.hd_sym_rel, true);
    std::printf("\"wn_iou_valid\":%s,", sr.wn_iou_valid ? "true" : "false");
    print_double_json("wn_iou", sr.wn_iou, true);
    print_double_json("wn_iou_clear", sr.wn_iou_clear, true);
    std::printf("\"wn_clear_union\":%d,", sr.wn_clear_union);
    print_double_json("wn_guess", sr.wn_guess, true);
    print_double_json("lost_comp_area_frac_clear", sr.lost_comp_area_frac_clear, true);
    std::printf("\"wn_in_inside\":%d,\"wn_out_inside\":%d,\"wn_intersection\":%d,\"wn_union\":%d,",
                sr.wn_in_inside, sr.wn_out_inside, sr.wn_intersection, sr.wn_union);
    std::printf("\"lost_comp_count\":%d,", sr.lost_comp_count);
    print_double_json("lost_comp_area_frac", sr.lost_comp_area_frac, true);
    std::printf("\"invented_comp_count\":%d,", sr.invented_comp_count);
    print_double_json("invented_comp_area_frac", sr.invented_comp_area_frac, true);
    std::printf("\"vis_samples\":%d,", sr.vis_samples);
    print_double_json("vis_share", sr.vis_share, true);
    print_double_json("vis_two_sided", sr.vis_two_sided, true);
    print_double_json("vis_lost_one", sr.vis_lost_one, true);
    print_double_json("vis_lost_one_open", sr.vis_lost_one_open, true);
    print_double_json("vis_lost_two", sr.vis_lost_two, true);
    print_double_json("vis_lost_one_fine", sr.vis_lost_one_fine, true);
    print_double_json("hollow_filled", sr.hollow_filled, true);
    print_double_json("add_far", sr.add_far, true);
    print_double_json("add_free", sr.add_free, true);
    print_double_json("area_ratio", sr.area_ratio, true);
    std::printf("\"has_vol_ratio\":%s,", sr.has_vol_ratio ? "true" : "false");
    print_double_json("vol_ratio", sr.vol_ratio, false);
    std::printf("}\n");
    return 0;
}
