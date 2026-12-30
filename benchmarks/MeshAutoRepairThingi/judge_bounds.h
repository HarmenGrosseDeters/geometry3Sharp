// Second version of the check for files without a known answer (#3248): two questions, is the outside right and did the inside change. No random points, distances with
// bounds, and every size is a share of the diagonal of the object that a place belongs to. Included by judge_autorepair.cpp after judge_open.h; judge_bounds.py gives the verdict.
// An object is a set of parts whose boxes overlap. A place is a connected set of surface (or space) beyond the tolerance of 0.5 %.

// The part of a surface that lies farther than a tolerance from another one, with bounds in place of random points: a piece whose centre has the distance d and whose corners
// lie within r of it is near if d + r <= tol and far if d - r > tol, because the distance changes by no more than the way. Everything else is halved until r < tol / 2.
// That rest counts by its centre and its area is reported (`open`).
struct Piece {
    Vec3 p, n;
    double r = 0.0, area = 0.0;
    int tri = 0;
    bool seen = false, inside = false, front = false;
};

struct FarSurface {
    std::vector<Piece> far;
    double area = 0.0, open = 0.0;
};

static FarSurface far_surface(const Mesh& M, const std::vector<int>& tids, const TriBvh& other, double tol, double diag) {
    struct Local { std::vector<Piece> far; double area = 0.0, open = 0.0; };
    std::vector<Local> part(tids.size() / 256 + 1);
    parallel_for(part.size(), 1, [&](size_t w, int) {
        Local& l = part[w];
        std::vector<std::array<Vec3, 3>> stack;
        for (size_t k = w * 256; k < std::min(tids.size(), (w + 1) * 256); ++k) {
            const int t = tids[k];
            stack.push_back({M.V[M.F[t].a], M.V[M.F[t].b], M.V[M.F[t].c]});
            while (!stack.empty()) {
                std::array<Vec3, 3> q = stack.back();
                stack.pop_back();
                Vec3 c = (q[0] + q[1] + q[2]) * (1.0 / 3.0), n = cross(q[1] - q[0], q[2] - q[0]);
                double r = std::max({norm(q[0] - c), norm(q[1] - c), norm(q[2] - c)}), d = std::sqrt(other.nearest_dist2(c)), a = 0.5 * norm(n);
                bool nearby = d + r <= tol, away = d - r > tol, small = r < 0.5 * tol;
                if (nearby || small || (away && r <= 0.005 * diag)) {
                    l.area += a;
                    if (!nearby && !away) l.open += a;
                    if (away || (!nearby && d > tol)) {
                        Piece x;
                        x.p = c;
                        x.n = a > 0.0 ? n * (0.5 / a) : Vec3{0.0, 0.0, 0.0};
                        x.r = r;
                        x.area = a;
                        x.tri = t;
                        l.far.push_back(x);
                    }
                    continue;
                }
                int e = 0;
                for (int i = 1; i < 3; ++i)
                    if (norm2(q[(i + 1) % 3] - q[i]) > norm2(q[(e + 1) % 3] - q[e])) e = i;
                Vec3 m = (q[e] + q[(e + 1) % 3]) * 0.5;
                stack.push_back({q[e], m, q[(e + 2) % 3]});
                stack.push_back({m, q[(e + 1) % 3], q[(e + 2) % 3]});
            }
        }
    });
    FarSurface f;
    for (Local& l : part) {
        f.far.insert(f.far.end(), l.far.begin(), l.far.end());
        f.area += l.area;
        f.open += l.open;
    }
    return f;
}

// groups of pieces that touch; returns for every group its diagonal, area and pieces
struct Place {
    double size = 0.0, area = 0.0;
    std::vector<int> pieces;
};

static std::vector<Place> places_of(const std::vector<Piece>& P, const std::vector<int>& use, double diag) {
    double cell = 0.0101 * diag;        // (twice the largest radius)
    std::map<std::tuple<long, long, long>, std::vector<int>> grid;
    auto key = [&](const Vec3& p) { return std::make_tuple(std::lround(std::floor(p.x / cell)), std::lround(std::floor(p.y / cell)), std::lround(std::floor(p.z / cell))); };
    for (int i : use) grid[key(P[i].p)].push_back(i);
    std::vector<Place> out;
    std::vector<char> done(P.size(), 0);
    for (int i : use) {
        if (done[i]) continue;
        Place g;
        g.pieces.push_back(i);
        done[i] = 1;
        Vec3 lo = P[i].p, hi = P[i].p;
        for (size_t at = 0; at < g.pieces.size(); ++at) {
            const Piece& a = P[g.pieces[at]];
            g.area += a.area;
            lo = {std::min(lo.x, a.p.x - a.r), std::min(lo.y, a.p.y - a.r), std::min(lo.z, a.p.z - a.r)};
            hi = {std::max(hi.x, a.p.x + a.r), std::max(hi.y, a.p.y + a.r), std::max(hi.z, a.p.z + a.r)};
            auto [x, y, z] = key(a.p);
            for (long u = x - 1; u <= x + 1; ++u)
                for (long v = y - 1; v <= y + 1; ++v)
                    for (long w = z - 1; w <= z + 1; ++w) {
                        auto it = grid.find({u, v, w});
                        if (it == grid.end()) continue;
                        std::vector<int> left;
                        for (int m : it->second) {
                            double reach = a.r + P[m].r;
                            if (done[m]) continue;
                            if (norm2(P[m].p - a.p) <= reach * reach) {
                                done[m] = 1;
                                g.pieces.push_back(m);
                            } else {
                                left.push_back(m);
                            }
                        }
                        it->second.swap(left);
                    }
        }
        g.size = norm(hi - lo) / diag;
        out.push_back(std::move(g));
    }
    return out;
}

// Solid or empty by the crossings of rays with the file: every crossing counts +1 (leaving) or -1 (entering), crossings of the same kind closer than `same` count once
// (surface that is stored twice), and a ray says solid if its sum is not 0. The answer is what three of four rays say, so that some turned faces or a small hole do not decide.
struct RaySolid {
    const Mesh& M;
    const TriBvh& tree;
    double same;

    // crossings of the line from o along d, sorted, copies removed
    std::vector<std::pair<double, int>> crossings(const Vec3& o, const Vec3& d) const {
        std::vector<std::pair<double, int>> all, out;
        tree.ray_hits(o, d, nullptr, &all);
        std::sort(all.begin(), all.end());
        double last[2] = {-std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
        for (auto [t, k] : all) {
            const Tri& f = M.F[k];
            int side = dot(cross(M.V[f.b] - M.V[f.a], M.V[f.c] - M.V[f.a]), d) > 0.0 ? 1 : 0;
            if (t - last[side] > same) out.push_back({t, side ? 1 : -1});
            last[side] = t;
        }
        return out;
    }
    // 1 solid, 0 empty, -1 unclear
    static int answer(int solid, int rays) { return 4 * solid >= 3 * rays ? 1 : 4 * solid <= rays ? 0 : -1; }
    int at(const Vec3& p, const std::vector<Vec3>& dirs) const {
        int solid = 0;
        for (const Vec3& d : dirs) {
            int sum = 0;
            for (auto& x : crossings(p, d)) sum += x.second;
            solid += sum != 0;
        }
        return answer(solid, static_cast<int>(dirs.size()));
    }
};

static int run_bounds(const Mesh& In, const Mesh& Out) {
    constexpr double kTol = 0.005;
    constexpr int kCells = 80;      // of the grid for the inside, along the diagonal of an object
    if (In.F.empty() || Out.F.empty()) {
        std::printf("{\"error\":\"nothing to compare\"}\n");
        return 0;
    }
    Box3 all = Box3::empty();
    for (size_t t = 0; t < In.F.size(); ++t) all.expand(tri_box(In, static_cast<int>(t)));
    OpenShape o;
    o.diag = all.diag();
    for (int i = 0; i < 64; ++i) {
        double z = 1.0 - 2.0 * (i + 0.5) / 64.0, r = std::sqrt(1.0 - z * z), f = 2.39996322972865332 * i;
        o.dirs.push_back({r * std::cos(f), r * std::sin(f), z});
    }
    TriBvh ti, to;
    ti.build(In);
    to.build(Out);
    FastWinding wo;
    wo.build(to);

    // objects
    struct Object { Box3 box; std::vector<int> in, out; };
    std::vector<Object> obj;
    for (auto& p : parts_of(In, o.diag)) {
        Object x{Box3::empty(), p, {}};
        for (int t : p) x.box.expand(tri_box(In, t));
        obj.push_back(std::move(x));
    }
    for (bool again = true; again;) {
        again = false;
        for (size_t i = 0; i < obj.size(); ++i)
            for (size_t j = i + 1; j < obj.size();) {
                if (!obj[i].box.overlaps(obj[j].box)) {
                    ++j;
                    continue;
                }
                obj[i].box.expand(obj[j].box);
                obj[i].in.insert(obj[i].in.end(), obj[j].in.begin(), obj[j].in.end());
                obj[j] = std::move(obj.back());
                obj.pop_back();
                again = true;
            }
    }
    std::vector<int> object_of(In.F.size()), near_to(Out.F.size(), 0);      // a triangle of the result belongs to the object that has the nearest triangle of the file
    for (size_t i = 0; i < obj.size(); ++i)
        for (int t : obj[i].in) object_of[t] = static_cast<int>(i);
    parallel_for(Out.F.size(), 16, [&](size_t t, int) {
        const Tri& f = Out.F[t];
        ti.nearest_dist2((Out.V[f.a] + Out.V[f.b] + Out.V[f.c]) * (1.0 / 3.0), -1, &near_to[t]);
    });
    for (size_t t = 0; t < Out.F.size(); ++t) obj[object_of[near_to[t]]].out.push_back(static_cast<int>(t));

    // points of the open edges: only one triangle has the edge (corners at the same place taken as one), and no other surface lies there (the two sides of a cut close each other)
    std::vector<Vec3> rim;
    {
        std::map<std::tuple<long long, long long, long long>, int> at;
        std::map<std::pair<int, int>, std::array<int, 4>> edge;      // (triangles, the last one, its corners)
        double g = 1e-6 * o.diag;
        auto id = [&](int v) {
            const Vec3& p = In.V[v];
            return at.emplace(std::make_tuple(std::llround(p.x / g), std::llround(p.y / g), std::llround(p.z / g)), static_cast<int>(at.size())).first->second;
        };
        for (size_t t = 0; t < In.F.size(); ++t) {
            const Tri& f = In.F[t];
            const int v[3] = {f.a, f.b, f.c}, w[3] = {id(f.a), id(f.b), id(f.c)};
            for (int k = 0; k < 3; ++k) {
                auto& e = edge[std::minmax(w[k], w[(k + 1) % 3])];
                e = {e[0] + 1, static_cast<int>(t), v[k], v[(k + 1) % 3]};
            }
        }
        for (auto& [k, e] : edge) {
            if (e[0] != 1 || k.first == k.second) continue;
            Vec3 a = In.V[e[2]], b = In.V[e[3]];
            int n = 1 + static_cast<int>(norm(b - a) / (0.0025 * o.diag));
            const double near = std::min(1e-4 * o.diag, 0.25 * norm(b - a) / n);
            for (int i = 0; i < n; ++i) {
                Vec3 p = a + (b - a) * ((i + 0.5) / n);
                if (ti.nearest_dist2(p, e[1]) > near * near) rim.push_back(p);
            }
        }
    }
    auto outer_behind = [&](const Vec3& p, const Vec3& n) {      // share of the rays into the half space against n that first meet a side of the file that points outward
        int hit = 0, outer = 0, t = -1;
        for (const Vec3& d : o.dirs) {
            if (dot(d, n) > -0.1 || !ti.ray_hits(p, d, &t)) continue;
            const Tri& f = In.F[t];
            hit++;
            outer += dot(cross(In.V[f.b] - In.V[f.a], In.V[f.c] - In.V[f.a]), d) < 0.0;
        }
        return hit ? outer / static_cast<double>(hit) : 0.0;
    };
    auto look = [&](std::vector<Piece>& P, const TriBvh& own) {
        parallel_for(P.size(), 16, [&](size_t i, int) {
            Piece& x = P[i];
            for (const Vec3& d : o.dirs) {
                double k = dot(d, x.n);
                if (std::fabs(k) < 0.02 || own.ray_hits(x.p + x.n * ((k > 0 ? 1e-6 : -1e-6) * o.diag), d)) continue;
                x.seen = true;
                if (k > 0) {
                    x.front = true;
                    break;
                }
            }
        });
    };

    // 1. how much of the surface that can be seen points outward
    double seen = 0.0, front = 0.0;
    {
        std::vector<Piece> P(In.F.size());
        for (size_t t = 0; t < In.F.size(); ++t) {
            const Tri& f = In.F[t];
            Vec3 n = cross(In.V[f.b] - In.V[f.a], In.V[f.c] - In.V[f.a]);
            P[t].area = 0.5 * norm(n);
            P[t].p = (In.V[f.a] + In.V[f.b] + In.V[f.c]) * (1.0 / 3.0);
            if (P[t].area > 0.0) P[t].n = n * (0.5 / P[t].area);
        }
        look(P, ti);
        for (const Piece& x : P) {
            seen += x.seen ? x.area : 0.0;
            front += x.front ? x.area : 0.0;
        }
    }

    double lost = 0.0, buried = 0.0, lid = 0.0, added = 0.0, emptied = 0.0, filled = 0.0, unopened = 0.0, under = 0.0, walls = 0.0, small = 0.0, farthest = 0.0, open = 0.0, area = 0.0;
    size_t pieces = 0;
    std::map<std::string, Vec3> where;      // a point in the middle of the largest place of each number, for the picture
    auto middle = [](const Place& g, const std::vector<Piece>& P) {
        Vec3 c{0, 0, 0};
        for (int i : g.pieces) c = c + P[i].p * (1.0 / static_cast<double>(g.pieces.size()));
        int best = g.pieces[0];
        for (int i : g.pieces)
            if (norm2(P[i].p - c) < norm2(P[best].p - c)) best = i;
        return P[best].p;
    };
    for (const Object& x : obj) {
        const double d = x.box.diag();
        if (!(d > 1e-4 * o.diag)) continue;
        // 2., 4. surface of the file, 3. surface of the result
        FarSurface f = far_surface(In, x.in, to, kTol * d, d), h = far_surface(Out, x.out, ti, kTol * d, d);
        look(f.far, ti);
        look(h.far, to);
        open += f.open + h.open;
        area += f.area + h.area;
        pieces += f.far.size() + h.far.size();
        parallel_for(f.far.size(), 16, [&](size_t i, int) { if (f.far[i].seen) f.far[i].inside = std::fabs(wo.at(f.far[i].p)) >= 0.5; });
        parallel_for(h.far.size(), 16, [&](size_t i, int) {
            Piece& q = h.far[i];
            q.front = q.seen && outer_behind(q.p, q.n) > 0.5;       // the outer side of the file lies behind it
        });
        // a place of lost or new surface counts only if it reaches deeper than the tolerance of the whole file; a shallower one on a small object is `small`
        auto counts = [&](const Place& g, const std::vector<Piece>& P, const TriBvh& other) {
            const double t = kTol * o.diag;
            for (int i : g.pieces)
                if (other.nearest_dist2(P[i].p) > t * t) return true;
            if (g.size > small) {
                small = g.size;
                where["small"] = middle(g, P);
            }
            return false;
        };
        auto top = [&](const char* name, double before, const std::vector<Piece>& P, bool deep, auto ok) {
            std::vector<int> u;
            for (size_t i = 0; i < P.size(); ++i)
                if (P[i].seen && ok(P[i])) u.push_back(static_cast<int>(i));
            double best = before;
            for (const Place& g : places_of(P, u, d))
                if (g.size > best && (!deep || counts(g, P, &P == &f.far ? to : ti))) {
                    best = g.size;
                    where[name] = middle(g, P);
                }
            return best;
        };
        lost = top("lost", lost, f.far, true, [](const Piece& q) { return !q.inside; });
        buried = top("buried", buried, f.far, false, [](const Piece& q) { return q.inside && q.front; });
        added = top("added", added, h.far, false, [](const Piece&) { return true; });
        lid = top("lid", lid, h.far, true, [](const Piece& q) { return q.front; });

        // 3b. new surface that closes no opening. Added material: the place lies on the outer side of the file, and less than half of its border (pieces hardly farther than
        // the tolerance) runs along an open edge. Taken material: the new surface at a lost place, so that a dent counts by the larger of its two surfaces. A lid through which
        // other parts run has no clean border, but only inner sides behind it and no lost surface: that is no fault.
        std::map<std::tuple<long, long, long>, std::vector<Vec3>> open_at;
        const double reach = 2.5 * kTol * d;
        auto key = [&](const Vec3& p) { return std::make_tuple(std::lround(std::floor(p.x / reach)), std::lround(std::floor(p.y / reach)), std::lround(std::floor(p.z / reach))); };
        for (const Vec3& p : rim) open_at[key(p)].push_back(p);
        auto by_rim = [&](const Vec3& p) {
            auto [a, b, c] = key(p);
            for (long u = a - 1; u <= a + 1; ++u)
                for (long v = b - 1; v <= b + 1; ++v)
                    for (long w = c - 1; w <= c + 1; ++w) {
                        auto it = open_at.find({u, v, w});
                        if (it == open_at.end()) continue;
                        for (const Vec3& q : it->second)
                            if (norm2(q - p) <= reach * reach) return true;
                    }
            return false;
        };
        std::vector<int> above, below, hidden;
        for (size_t i = 0; i < h.far.size(); ++i) {
            const Piece& q = h.far[i];
            if (!q.seen) hidden.push_back(static_cast<int>(i));
            if (q.front) above.push_back(static_cast<int>(i));
            if (q.seen && !q.front) below.push_back(static_cast<int>(i));
        }
        std::vector<int> gone;
        for (size_t i = 0; i < f.far.size(); ++i)
            if (f.far[i].seen && !f.far[i].inside) gone.push_back(static_cast<int>(i));
        std::vector<Place> lost_places = places_of(f.far, gone, d);
        for (const Place& g : places_of(h.far, below, d))
            for (const Place& l : lost_places) {
                if (2.0 * l.size < g.size || l.size > g.size) continue;       // (the two surfaces of a dent are about equally large)
                Box3 a = Box3::empty(), b = Box3::empty();
                for (int i : g.pieces) a.expand(h.far[i].p);
                for (int k = 0; k < 3; ++k) {       // (they are at least the tolerance apart)
                    a.lo[k] -= 2.0 * kTol * d;
                    a.hi[k] += 2.0 * kTol * d;
                }
                for (int i : l.pieces) b.expand(f.far[i].p);
                if (a.overlaps(b) && g.size > under && counts(g, h.far, ti)) {
                    under = g.size;
                    where["under"] = middle(g, h.far);
                }
            }
        for (const Place& g : places_of(h.far, above, d)) {
            double border = 0.0, along = 0.0;
            for (int i : g.pieces) {
                const Piece& q = h.far[i];
                if (std::sqrt(ti.nearest_dist2(q.p)) > 1.5 * kTol * d) continue;
                border += q.area;
                if (by_rim(q.p)) along += q.area;
            }
            if ((2.0 * along < border || border == 0.0) && g.size > unopened && counts(g, h.far, ti)) {
                unopened = g.size;
                where["unopened"] = middle(g, h.far);
            }
        }

        // 5a. walls of hollow spaces that nobody sees from outside: in the file (one side solid, the other empty) and not in the result, or new in the result
        RaySolid rs{In, ti, kTol * d};
        for (const Place& g : places_of(h.far, hidden, d))
            if (g.size > walls) {
                walls = g.size;
                where["walls"] = middle(g, h.far);
            }
        hidden.clear();
        for (size_t i = 0; i < f.far.size(); ++i)
            if (!f.far[i].seen) hidden.push_back(static_cast<int>(i));
        std::vector<char> real(f.far.size(), 0);
        std::map<std::tuple<long, long, long, int>, std::vector<int>> near_by;       // one piece speaks for its neighbours that face the same way (cells of twice the tolerance)
        for (int i : hidden) {
            const Piece& q = f.far[i];
            double g = 2.0 * kTol * d;
            near_by[{std::lround(q.p.x / g), std::lround(q.p.y / g), std::lround(q.p.z / g), (q.n.x > 0) + 2 * (q.n.y > 0) + 4 * (q.n.z > 0)}].push_back(i);
        }
        std::vector<const std::vector<int>*> groups;
        for (auto& [k, v] : near_by) groups.push_back(&v);
        parallel_for(groups.size(), 4, [&](size_t i, int) {
            const Piece& q = f.far[(*groups[i])[groups[i]->size() / 2]];
            int a = rs.at(q.p + q.n * (0.2 * kTol * d), o.dirs), b = rs.at(q.p - q.n * (0.2 * kTol * d), o.dirs);
            if (a >= 0 && b >= 0 && a != b)
                for (int k : *groups[i]) real[k] = 1;
        });
        hidden.erase(std::remove_if(hidden.begin(), hidden.end(), [&](int i) { return !real[i]; }), hidden.end());
        for (const Place& g : places_of(f.far, hidden, d))
            if (g.size > walls) {
                walls = g.size;
                where["walls"] = middle(g, f.far);
            }

        // the largest distance as a length, of what can be seen (between the bounds of the pieces; below the tolerance only "at most the tolerance" is known)
        for (const auto* P : {&f.far, &h.far})
            for (const Piece& q : *P)
                if (q.seen) farthest = std::max(farthest, std::sqrt((P == &f.far ? to : ti).nearest_dist2(q.p)));

        // 5b. space that the file says is solid or empty, and the result says the opposite. The 26 rays of a point run along lines of the grid, so a line is followed once.
        const double c = d / kCells;
        int n[3];
        for (int k = 0; k < 3; ++k) n[k] = static_cast<int>((x.box.hi[k] - x.box.lo[k]) / c) + 3;
        const size_t cells = static_cast<size_t>(n[0]) * n[1] * n[2];
        auto place = [&](int a, int b, int e) { return Vec3{x.box.lo[0] + (a - 0.63) * c, x.box.lo[1] + (b - 0.59) * c, x.box.lo[2] + (e - 0.57) * c}; };
        std::vector<std::atomic<unsigned char>> votes(cells);
        std::vector<std::array<int, 6>> line;       // first cell and step
        for (int w = 14; w < 27; ++w) {
            int s[3] = {w % 3 - 1, w / 3 % 3 - 1, w / 9 - 1};
            for (int e = 0; e < n[2]; ++e)
                for (int b = 0; b < n[1]; ++b)
                    for (int a = 0; a < n[0]; ++a) {
                        int q[3] = {a - s[0], b - s[1], e - s[2]};
                        if (q[0] < 0 || q[1] < 0 || q[2] < 0 || q[0] >= n[0] || q[1] >= n[1] || q[2] >= n[2]) line.push_back({a, b, e, s[0], s[1], s[2]});
                    }
        }
        parallel_for(line.size(), 16, [&](size_t i, int) {
            auto [a, b, e, u, v, w] = line[i];
            Vec3 p = place(a, b, e), step = Vec3{u * c, v * c, w * c};
            const double l = norm(step), before = 4.0 * o.diag;
            auto hits = rs.crossings(p - step * (before / l), step * (1.0 / l));
            int all_sum = 0, passed = 0;
            for (auto& q : hits) all_sum += q.second;
            size_t at = 0;
            for (int k = 0; a >= 0 && b >= 0 && e >= 0 && a < n[0] && b < n[1] && e < n[2]; ++k, a += u, b += v, e += w) {
                while (at < hits.size() && hits[at].first < before + k * l) passed += hits[at++].second;
                votes[a + n[0] * (b + static_cast<size_t>(n[1]) * e)] += static_cast<unsigned char>((all_sum != passed) + (passed != 0));
            }
        });
        std::vector<signed char> diff(cells, 0);
        parallel_for(cells, 64, [&](size_t i, int) {
            int says = RaySolid::answer(votes[i], 26);
            if (says < 0) return;
            Vec3 p = place(static_cast<int>(i % n[0]), static_cast<int>(i / n[0] % n[1]), static_cast<int>(i / n[0] / n[1]));
            bool solid = std::fabs(wo.at(p)) >= 0.5;
            if (solid != (says == 1) && ti.nearest_dist2(p) > kTol * kTol * d * d) diff[i] = solid ? 1 : -1;
        });
        for (size_t s = 0; s < diff.size(); ++s) {
            if (!diff[s]) continue;
            const signed char kind = diff[s];
            std::vector<size_t> stack{s};
            diff[s] = 0;
            int lo[3] = {n[0], n[1], n[2]}, hi[3] = {-1, -1, -1};
            while (!stack.empty()) {
                size_t i = stack.back();
                stack.pop_back();
                int q[3] = {static_cast<int>(i % n[0]), static_cast<int>(i / n[0] % n[1]), static_cast<int>(i / n[0] / n[1])};
                size_t step = 1;
                for (int k = 0; k < 3; ++k) {
                    lo[k] = std::min(lo[k], q[k]);
                    hi[k] = std::max(hi[k], q[k]);
                    for (int w = -1; w <= 1; w += 2)
                        if (q[k] + w >= 0 && q[k] + w < n[k] && diff[i + w * static_cast<long>(step)] == kind) {
                            diff[i + w * static_cast<long>(step)] = 0;
                            stack.push_back(i + w * static_cast<long>(step));
                        }
                    step *= n[k];
                }
            }
            Vec3 e{hi[0] - lo[0] + 1.0, hi[1] - lo[1] + 1.0, hi[2] - lo[2] + 1.0};
            double& m = kind > 0 ? filled : emptied;
            if (c * norm(e) / d > m) {
                m = c * norm(e) / d;
                where[kind > 0 ? "filled" : "emptied"] = place(static_cast<int>(s % n[0]), static_cast<int>(s / n[0] % n[1]), static_cast<int>(s / n[0] / n[1]));
            }
        }
    }
    std::printf("{\"objects\":%zu,\"front\":%.5f,\"lost\":%.5f,\"buried\":%.5f,\"added\":%.5f,\"lid\":%.5f,\"emptied\":%.5f,\"filled\":%.5f,\"unopened\":%.5f,\"under\":%.5f,\"walls\":%.5f,\"small\":%.5f,\"farthest\":%.9g,\"farthest_share\":%.5f,\"open\":%.5f,\"pieces\":%zu,\"where\":{", obj.size(), seen > 0.0 ? front / seen : 0.0, lost, buried, added, lid,
                emptied, filled, unopened, under, walls, small, farthest, farthest / o.diag, open / std::max(area, 1e-300), pieces);
    const char* comma = "";
    for (auto& [name, p] : where) {
        std::printf("%s\"%s\":[%.17g,%.17g,%.17g]", comma, name.c_str(), p.x, p.y, p.z);
        comma = ",";
    }
    std::printf("}}\n");
    return 0;
}
