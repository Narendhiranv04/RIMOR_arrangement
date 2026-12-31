// Path non-existence for a carried item, valid for continuous motion at a fixed yaw. See docs/cover.md for the bounds.
// A box is a square of hand positions times a range of joint 7. It is shut if every configuration in it is certainly invalid:
//   item     some occupied cell is certainly closer than the margin to the hand, link 7, the carried item, or link 6
//   shelf    the hand, link 6 or links 3 to 5 are certainly closer than 3 mm to the shelf, for every solution of the arm; or the arm has no solution
// Whatever cannot be decided counts as open. Boxes that share a face are joined. If a target cannot be reached through open boxes, no motion exists.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <unordered_map>
#include <vector>
typedef uint64_t B;
static const int N = 36;
static inline B bit(int k) { return 1ull << k; }
#define EACH(k, s) for (B k##_ = (s), k = 0; k##_ && (k = __builtin_ctzll(k##_), true); k##_ &= k##_ - 1)

struct V { double x, y, z; };
static inline V operator+(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline V operator-(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline V operator*(double s, V a) { return {s * a.x, s * a.y, s * a.z}; }
static inline double dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline V cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
static inline double norm(V a) { return sqrt(dot(a, a)); }
struct F { V x, y, z, p; V at(V v) const { return p + v.x * x + v.y * y + v.z * z; } };          // a frame: axes in the world, origin

struct Wall { double lo[3], hi[3]; };

struct Cloud {                                             // points of one link in its own frame
  std::vector<double> x, y, z, spin, size, wide;          // spin: distance from the axis of joint 7 (link 6), size: from the origin, wide: from the z axis
  void push_back(V v) { x.push_back(v.x); y.push_back(v.y); z.push_back(v.z); spin.push_back(hypot(v.x - 0.076, v.z)); size.push_back(norm(v)); wide.push_back(hypot(v.x, v.y)); }
  V mid{0, 0, 0}; double rad = 0, most[3] = {0, 0, 0};    // a ball around the points, and the largest spin, size and wide
  std::vector<V> at; std::vector<double> ball;            // the same for every 32 points, which are sorted along the longest side
  void fit() {
    double lo[3] = {1e9, 1e9, 1e9}, hi[3] = {-1e9, -1e9, -1e9}; const std::vector<double>* a[3] = {&x, &y, &z}; for (int d = 0; d < 3; d++) for (double v : *a[d]) lo[d] = std::min(lo[d], v), hi[d] = std::max(hi[d], v);
    mid = {(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2}; rad = 0; for (size_t i = 0; i < x.size(); i++) rad = std::max(rad, norm(V{x[i], y[i], z[i]} - mid)); rad += 1e-9;
    const double ext[3] = {hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]}; const auto& key = *a[ext[0] >= ext[1] && ext[0] >= ext[2] ? 0 : ext[1] >= ext[2] ? 1 : 2]; std::vector<int> o(x.size()); for (size_t i = 0; i < o.size(); i++) o[i] = i;
    std::sort(o.begin(), o.end(), [&](int p, int q) { return key[p] < key[q]; }); for (auto* w : {&x, &y, &z, &spin, &size, &wide}) { auto old = *w; for (size_t i = 0; i < o.size(); i++) (*w)[i] = old[o[i]]; }
    at.clear(); ball.clear();
    for (size_t s = 0; s < x.size(); s += 32) {
      const size_t e = std::min(x.size(), s + 32); double l[3] = {1e9, 1e9, 1e9}, h[3] = {-1e9, -1e9, -1e9}; for (size_t i = s; i < e; i++) for (int d = 0; d < 3; d++) l[d] = std::min(l[d], (*a[d])[i]), h[d] = std::max(h[d], (*a[d])[i]);
      V m{(l[0] + h[0]) / 2, (l[1] + h[1]) / 2, (l[2] + h[2]) / 2}; double g = 0; for (size_t i = s; i < e; i++) g = std::max(g, norm(V{x[i], y[i], z[i]} - m)); at.push_back(m); ball.push_back(g + 1e-9);
    }
    most[0] = *std::max_element(spin.begin(), spin.end()); most[1] = *std::max_element(size.begin(), size.end()); most[2] = *std::max_element(wide.begin(), wide.end());
  }
};
// Distance from the origin to the hull of points given by their coordinates (the usual iteration on support points); 0 if inside, never too small. Stops as soon as it is
// at most `low` or certainly at least `high` (then the answer is only known to be on that side).
static double hull(const double* X, const double* Y, int n, double low, double high) {
  double sx[3] = {X[0]}, sy[3] = {Y[0]}, vx = X[0], vy = Y[0]; int m = 1;
  for (int it = 0; it < 40; it++) {
    const double vv = vx * vx + vy * vy; if (vv < 1e-18) return 0; if (low > 0 && vv < low * low) return sqrt(vv);
    double best = 1e18;
    #pragma omp simd reduction(min : best)
    for (int i = 0; i < n; i++) best = std::min(best, vx * X[i] + vy * Y[i]);
    if (vv - best <= 1e-6 * sqrt(vv)) return sqrt(vv);     // within a thousandth of a millimetre
    if (best > 0 && best * best >= high * high * vv) return sqrt(vv);      // all points lie beyond a line at distance best / |v|
    int j = 0; for (int i = 0; i < n; i++) if (vx * X[i] + vy * Y[i] <= best + 1e-15) { j = i; break; }
    sx[m] = X[j]; sy[m] = Y[j]; m++;
    if (m == 3) {                                         // is the origin inside the triangle?
      auto side = [&](int a, int b) { return sx[a] * sy[b] - sy[a] * sx[b]; }; const double a = side(0, 1), b = side(1, 2), c = side(2, 0); if ((a >= 0 && b >= 0 && c >= 0) || (a <= 0 && b <= 0 && c <= 0)) return 0;
    }
    double near = 1e18; int k0 = 0, k1 = 0;               // the nearest side that has the new point
    for (int k = 0; k < m - 1; k++) {
      const double ex = sx[m - 1] - sx[k], ey = sy[m - 1] - sy[k], t = std::min(1.0, std::max(0.0, -(sx[k] * ex + sy[k] * ey) / (ex * ex + ey * ey + 1e-300))), px = sx[k] + t * ex, py = sy[k] + t * ey;
      if (px * px + py * py < near) { near = px * px + py * py; k0 = k; k1 = m - 1; vx = px; vy = py; }
    }
    const double ax = sx[k0], ay = sy[k0], bx = sx[k1], by = sy[k1]; sx[0] = ax; sy[0] = ay; sx[1] = bx; sy[1] = by; m = 2;
  }
  return hypot(vx, vy);
}
static double BALL = 0;                                  // a way may start anywhere within this distance of a cell centre (m); 0: exactly there. For items that stand off their cells
static double STOP = 0;                                  // the exact ends become squares of this half width (m) around the cell centres: the hand may stop beside the item's middle
static int ENDS = 0;                                     // halvings for these squares if more than for the boxes on the way; they are few, and ways hang on them
struct Cut { int step; B cells; };
// A part of a box, for each of the arm's (at most 4) postures: cells whose item is too close everywhere in the part, and cells whose item is too close at its
// centre. ~0: the posture is out whatever stands there, and the centre itself is out. may: cells whose item can matter in the part at all. clear: the shelf cannot stop
// the hand and link 6 (1) or links 3 to 5 (2) anywhere in the part. kids: the two halves, -1 if it has not been halved.
struct Part { B sure[4], here[4], may; int32_t kids; int clear; };
struct Shape { std::vector<double> q; double far = 0, spin = 0; };      // a convex outline around the hand position, its greatest distance from it, and from the axis of joint 7
struct Fine {
  int nx, ny, nf, W; double x0, y0, h; int cell[N];       // cell: place of each cell centre
  int span; std::vector<std::vector<uint8_t>> hand;       // [yaw][offset]: an item there is too close to the hand, link 7 or the carried item
  std::vector<std::vector<B>> six;                        // [yaw][offset * W]: joint-7 steps at which it is too close to link 6
  struct Table { int yaw; std::vector<B> open;            // [place * W]
    F R7; std::vector<Cloud> c; std::vector<Wall> w;      // for looking closer: what the arm is made of, and what was found out about single boxes
    std::vector<std::vector<Cut>> cuts; std::unordered_map<int64_t, std::vector<B>> fine; std::unordered_map<int64_t, std::vector<Cut>> vague; std::vector<Part> parts; std::unordered_map<int64_t, int> root;
    std::vector<Cut> at[N]; };                            // at[c]: the same as cuts, for an item that stands exactly at the centre of cell c      // cuts[place]: shut while these cells are occupied; fine[box]: open while these are empty; vague[box]: undecided after `step` halvings while these are empty
  std::vector<Table> t; std::vector<uint8_t> goal;
  std::vector<B> free, got; std::vector<int32_t> todo; std::vector<uint8_t> in; int64_t steps = 0;
  int depth = 0; double limit = 0; std::vector<int32_t> used, stamp; int32_t round = 0; int64_t looked = 0, gone = 0, cut = 0, rounds = 0, nodes = 0; double spent = 0;      // depth: how often a box on a way is halved
  std::vector<std::vector<Shape>> grip, wrist;            // [yaw]: hand and link 7 with the carried item; [yaw][angle]: link 6 at evenly spaced angles of joint 7
  std::vector<std::pair<int, int>> way; struct Step { int to, from, next; }; std::vector<Step> step; std::vector<B> gained; std::vector<int32_t> head;      // how the flood spread, to read a way from it
  int64_t spot(int c, int s) const { return ((int64_t)nx * ny + c) * nf + s; }      // number of "exactly at cell c, joint 7 in step s", after those of the boxes
  int offset(int p, int c) const { int i = p / ny - cell[c] / ny + span, j = p % ny - cell[c] % ny + span; return i < 0 || j < 0 || i > 2 * span || j > 2 * span ? -1 : i * (2 * span + 1) + j; }
};

static double outline(const double* q, int n, double x, double y) {       // distance to a convex outline, counter-clockwise; 0 inside
  double best = 1e9; bool in = true;
  for (int i = 0; i < n; i++) {
    const double *a = q + 2 * i, *b = q + 2 * ((i + 1) % n); double ex = b[0] - a[0], ey = b[1] - a[1], wx = x - a[0], wy = y - a[1];
    if (ex * wy - ey * wx < 0) in = false;
    double t = std::min(1.0, std::max(0.0, (wx * ex + wy * ey) / (ex * ex + ey * ey))), dx = wx - t * ex, dy = wy - t * ey;
    best = std::min(best, dx * dx + dy * dy);
  }
  return in ? 0 : sqrt(best);
}

extern "C" {
Fine* fine_new(int nx, int ny, int nf, double x0, double y0, double h, const int* cell, int span, const uint8_t* goal) {
  Fine* f = new Fine; f->nx = nx; f->ny = ny; f->nf = nf; f->W = (nf + 63) / 64; f->x0 = x0; f->y0 = y0; f->h = h; memcpy(f->cell, cell, sizeof f->cell); f->span = span;
  f->goal.assign(goal, goal + nx * ny); return f;
}
void fine_drop(Fine* f) { delete f; }
int fine_yaw(Fine* f) { int m = 2 * f->span + 1; f->hand.emplace_back(m * m, 0); f->six.emplace_back((size_t)m * m * f->W, 0); return f->hand.size() - 1; }
// Mark the offsets at which an item centre is nearer than `limit` to an outline given relative to the hand position. step < 0: the hand itself.
void fine_mark(Fine* f, int yaw, int step, const double* q, int n, double limit) {
  int s = f->span, m = 2 * s + 1; if (limit <= 0) return;
  double lo[2] = {1e9, 1e9}, hi[2] = {-1e9, -1e9}; for (int i = 0; i < n; i++) for (int d = 0; d < 2; d++) lo[d] = std::min(lo[d], q[2 * i + d]), hi[d] = std::max(hi[d], q[2 * i + d]);
  for (int i = -s; i <= s; i++) { double x = -i * f->h; if (x < lo[0] - limit || x > hi[0] + limit) continue;
    for (int j = -s; j <= s; j++) { double y = -j * f->h; if (y < lo[1] - limit || y > hi[1] + limit) continue;
      if (outline(q, n, x, y) >= limit) continue;
      size_t o = (size_t)(i + s) * m + j + s;
      if (step < 0) f->hand[yaw][o] = 1; else f->six[yaw][o * f->W + step / 64] |= 1ull << step % 64; } }
}
}

// ---- where the arm can be at all
static const double SZ = 0.387, D3 = 0.293, A3 = 0.0525, A4 = 0.0775, D5 = 0.3425, A6 = 0.076, D6 = 0.097, NUM = 5e-5;
static double CLEAR = 0.003;                              // least distance to the shelf, one value for the whole process
static int SKIP = 0;                                      // conditions left out, for finding out what each is worth; leaving out only adds motions. 1: links 3 to 5 against items,
                                                          // 2: links 3 to 5 against the shelf, 4: the whole arm above link 6, with reach and all joint limits
static bool EMPTY = false;                                // the hand moves without an item (sim.boxes.bodies), also one value
// Joint limits of the planner (rad). FULL: joints 1, 3, 5 and 7 turn almost all the way round.
static const double HI2 = 2.0945, COS2 = cos(HI2), LO4 = -0.1921, HI4 = 3.1001, LO6 = -1.6931, HI6 = 3.1001, FULL = 3.1001;      // rounded outwards
struct Place {
  Fine& f; int yaw; F R7; double z; const std::vector<Cloud>& c; const std::vector<Wall>& wall; int extra; double slab;      // c: hand and link 7 (frame 7), link 6, links 3, 4, 5, and links 3, 4, 5 with fewer points for the test against items
  std::vector<B>& open; int64_t tests = 0, leaves = 0, kept = 0;

  double bare = 0;                                        // least clearance at the centre itself
  double room = 0;                                        // least clearance beyond what the box can take away, over the points looked at
  // Is some point of the link certainly too close to the shelf? A point moves at most base + turn |p - from| + a spin + b size + c wide.
  bool shut(const Cloud& c, const F& f, double base, double turn = 0, V from = {0, 0, 0}, double ka = 0, double kb = 0, double kc = 0) {
    const Wall* near[8]; int walls = 0;                   // those within reach of a ball around the points
    auto reach = [&](V m, double rad, const Wall* const* from_, int n) {
      const double far = rad + base + turn * (norm(m - from) + rad) + ka * c.most[0] + kb * c.most[1] + kc * c.most[2] + CLEAR; walls = 0;
      for (int k = 0; k < n; k++) { const Wall& w = *from_[k]; const double ux = std::max(0.0, std::max(w.lo[0] - m.x, m.x - w.hi[0])), uy = std::max(0.0, std::max(w.lo[1] - m.y, m.y - w.hi[1])), uz = std::max(0.0, std::max(w.lo[2] - m.z, m.z - w.hi[2])); if (ux * ux + uy * uy + uz * uz <= far * far) near[walls++] = &w; }
    };
    const Wall* all[8]; int most_ = 0; for (auto& w : wall) all[most_++] = &w;
    reach(f.at(c.mid), c.rad, all, most_); if (!walls) return false;
    const int close = walls; for (int k = 0; k < close; k++) all[k] = near[k];
    const int n = c.x.size(); const double *X = c.x.data(), *Y = c.y.data(), *Z = c.z.data(), *A = c.spin.data(), *S = c.size.data(), *D = c.wide.data();
    for (int s = 0; s < n; s += 32) {
      reach(f.at(c.at[s / 32]), c.ball[s / 32], all, close); if (!walls) continue;
      const int m = std::min(32, n - s); double px[32], py[32], pz[32], sl[32], most = 1e9, least = 1e9, here = 1e9;
      #pragma omp simd
      for (int i = 0; i < m; i++) {
        const double x = X[s + i], y = Y[s + i], z = Z[s + i];
        px[i] = f.p.x + x * f.x.x + y * f.y.x + z * f.z.x; py[i] = f.p.y + x * f.x.y + y * f.y.y + z * f.z.y; pz[i] = f.p.z + x * f.x.z + y * f.y.z + z * f.z.z;
        const double ax = px[i] - from.x, ay = py[i] - from.y, az = pz[i] - from.z;
        sl[i] = base + turn * sqrt(ax * ax + ay * ay + az * az) + ka * A[s + i] + kb * S[s + i] + kc * D[s + i];
      }
      for (int k = 0; k < walls; k++) {
        const double l0 = near[k]->lo[0], l1 = near[k]->lo[1], l2 = near[k]->lo[2], h0 = near[k]->hi[0], h1 = near[k]->hi[1], h2 = near[k]->hi[2];
        #pragma omp simd reduction(min : most, least, here)
        for (int i = 0; i < m; i++) {
          const double dx = std::max(l0 - px[i], px[i] - h0), dy = std::max(l1 - py[i], py[i] - h1), dz = std::max(l2 - pz[i], pz[i] - h2);
          const double ux = std::max(dx, 0.0), uy = std::max(dy, 0.0), uz = std::max(dz, 0.0), in = std::max(dx, std::max(dy, dz)), out = sqrt(ux * ux + uy * uy + uz * uz);
          const double d = (in > 0 ? out : in) - CLEAR;
          most = std::min(most, d + sl[i]); least = std::min(least, d - sl[i]); here = std::min(here, d);
        }
      }
      if (most < 0) return true;
      room = std::min(room, least); bare = std::min(bare, here);
    }
    return false;
  }
  // ---- the same with items. O: occupied cells, free: cells that must be empty for the state at a centre to be allowed, look: the cells that are tested
  B O = 0, free = 0, look = 0, given = 0, common = 0, may = 0; Part* out = nullptr; int posture = 0, clear = 0; bool items = false; double low = 0.55;
  struct Hit { B sure = 0, here = 0; };                   // cells hit everywhere in the box, and at its centre
  void meet(const std::vector<double>& q, double far, double x, double y, double slack, Hit& h) {
    EACH(c, look) {
      const double dx = f.x0 + f.h * (f.cell[c] / f.ny) - x, dy = f.y0 + f.h * (f.cell[c] % f.ny) - y, r = far + f.limit + slack;
      if (dx * dx + dy * dy >= r * r) continue;
      const double d = outline(q.data(), q.size() / 2, dx, dy); if (d < f.limit - slack) h.sure |= bit(c); if (d < f.limit) h.here |= bit(c); if (d < f.limit + slack) may |= bit(c);
    }
  }
  // Links 3 to 5 from above. Items are as tall as the space above the shelf board for the planner, so only the outline of the part above the board counts.
  void meet(const Cloud& c, const F& f, const Fine& f_, double base, double turn, V from, double kb, double kc, B look, Hit& h) {
    const V m = f.at(c.mid); const double r = c.rad + f_.limit + base + turn * (norm(m - from) + c.rad) + kb * c.most[1] + kc * c.most[2]; B near = 0;
    EACH(k, look) { const double dx = f_.x0 + f_.h * (f_.cell[k] / f_.ny) - m.x, dy = f_.y0 + f_.h * (f_.cell[k] % f_.ny) - m.y; if (dx * dx + dy * dy < r * r) near |= bit(k); }
    if (!near) return;
    { B some = 0; const double more = r - c.rad; for (size_t g = 0; g < c.at.size(); g++) { const V b = f.at(c.at[g]); EACH(k, near & ~some) { const double dx = f_.x0 + f_.h * (f_.cell[k] / f_.ny) - b.x, dy = f_.y0 + f_.h * (f_.cell[k] % f_.ny) - b.y, q = c.ball[g] + 0.03 + more; if (dx * dx + dy * dy < q * q) some |= bit(k); } } near = some; }
    if (!near) return;
    double px[1024], py[1024], up[1024], sl[1024], slack = base; const int n = std::min<int>(c.x.size(), 1024); const double *X = c.x.data(), *Y = c.y.data(), *Z = c.z.data(), *S = c.size.data(), *D = c.wide.data();
    for (int i = 0; i < n; i++) {
      px[i] = f.p.x + X[i] * f.x.x + Y[i] * f.y.x + Z[i] * f.z.x; py[i] = f.p.y + X[i] * f.x.y + Y[i] * f.y.y + Z[i] * f.z.y; up[i] = f.p.z + X[i] * f.x.z + Y[i] * f.y.z + Z[i] * f.z.z;
      const double ax = px[i] - from.x, ay = py[i] - from.y, az = up[i] - from.z; sl[i] = base + turn * sqrt(ax * ax + ay * ay + az * az) + kb * S[i] + kc * D[i];
    }
    int k = 0, l = 0, o = 0; double sx[1024], sy[1024], hx[1024], hy[1024];      // points above the board everywhere in the box, at its centre, and somewhere in it
    for (int i = 0; i < n; i++) {
      if (up[i] >= low + sl[i]) { sx[k] = px[i]; sy[k++] = py[i]; slack = std::max(slack, sl[i]); }
      if (up[i] >= low) { hx[l] = px[i]; hy[l++] = py[i]; }
      if (up[i] >= low - sl[i]) o++;
    }
    if (!o) return;
    double qx[1024], qy[1024];
    EACH(e, near) {
      const double cx = f_.x0 + f_.h * (f_.cell[e] / f_.ny), cy = f_.y0 + f_.h * (f_.cell[e] % f_.ny); auto away = [&](const double* a, const double* b, int n, double lo, double hi) { for (int i = 0; i < n; i++) qx[i] = a[i] - cx, qy[i] = b[i] - cy; return hull(qx, qy, n, lo, hi); };
      if (k == n) { const double d = away(sx, sy, n, f_.limit - slack, f_.limit + slack); if (d < f_.limit - slack) h.sure |= bit(e); if (d < f_.limit) h.here |= bit(e); if (d < f_.limit + slack) may |= bit(e); continue; }
      if (k && away(sx, sy, k, f_.limit - slack, f_.limit - slack) < f_.limit - slack) h.sure |= bit(e);
      if (l && away(hx, hy, l, f_.limit, f_.limit) < f_.limit) h.here |= bit(e);
      may |= bit(e);                                      // points between those above and below the board are not in the list: do not rule the cell out
    }
  }
  double* tell = nullptr;                                 // for looking into a part: numbers by posture
  void put(B sure, B here) { out->sure[posture] = sure; out->here[posture++] = here; if (room < 0) clear &= ~2; }
  // The facts about one part, for all cells at once. from: the part it is a half of.
  Part part(double x, double y, double q, double hx, double hy, double hq, const Part* from = nullptr) {
    Part p; for (int i = 0; i < 4; i++) p.sure[i] = p.here[i] = ~0ull;
    given = 0; look = (1ull << N) - 1; const int before = from ? from->clear : 0;
    if (from) { B all = ~0ull; for (B m : from->sure) all &= m; given = all & look; look = from->may & ~given; }
    p.kids = -1; out = &p; posture = 0; may = 0; clear = before; const int d = dead(x, y, q, hx, hy, hq); f.nodes++;
    if (d == 1) { p.may = may | given; p.clear = clear | before; }
    else { p.sure[0] = common | given; p.here[0] = p.here[1] = p.here[2] = p.here[3] = ~0ull; p.may = look | given; p.clear = before; }      // too close to a singular position to say more
    for (int i = 0; i < 4; i++) p.sure[i] |= given, p.here[i] |= given;
    out = nullptr; return p;
  }
  // Is the part shut while the cells O are occupied? 1: yes, all gains cells that are enough. 0: it holds an allowed state, free gains the cells it needs empty.
  // -1: undecided after `left` more halvings. What is found out about parts is kept in the table.
  int ask(Fine::Table& T, int n, double x, double y, double q, double hx, double hy, double hq, int left, B& all) {
    { const Part& p = T.parts[n]; bool hit = true; for (B m : p.sure) hit &= !~m || m & O;
      if (hit) { for (B m : p.sure) if (~m && !(m & O & all)) all |= (m & O) & -(m & O); return 1; }
      for (B m : p.here) if (~m && !(m & O)) { free = m; return 0; } }
    if (!left) return -1;
    double wq = 0.37 * hq, ax = 0, ay = 0, aq = 0;
    if (hx >= hy && hx >= wq) ax = hx /= 2; else if (hy >= wq) ay = hy /= 2; else aq = hq /= 2;
    if (T.parts[n].kids < 0) { const Part me = T.parts[n]; Part a = part(x - ax, y - ay, q - aq, hx, hy, hq, &me), b = part(x + ax, y + ay, q + aq, hx, hy, hq, &me); T.parts[n].kids = T.parts.size(); T.parts.push_back(a); T.parts.push_back(b); }
    const int k = T.parts[n].kids, u = ask(T, k, x - ax, y - ay, q - aq, hx, hy, hq, left - 1, all); if (u != 1) return u;
    return ask(T, k + 1, x + ax, y + ay, q + aq, hx, hy, hq, left - 1, all);
  }
  // 1: every configuration with hand position within (hx, hy) of (x, y) and joint 7 within hq of q is certainly invalid. 2: some solution has room to spare
  // everywhere, so there is no point in looking closer. 0: undecided. Only 1 is a claim; 0 and 2 both leave the box open.
  int dead(double x, double y, double q, double hx, double hy, double hq) {
    tests++; room = bare = 1; free = common = 0; const bool links = !(clear & 2) && !(SKIP & 2); Hit base_;
    const double flat = hypot(hx, hy) + NUM; const V o = R7.p + V{x, y, 0};
    F G = R7; G.p = o;
    if (!EMPTY) {                                          // the carried item
    if (x + 0.018 > 0.685 - CLEAR - flat || (x + 0.018 > 0.155 - flat && fabs(y) > 0.365 - 0.018 - flat)) room = -1;
    if (x + 0.018 > 0.685 - CLEAR || (x + 0.018 > 0.155 && fabs(y) > 0.365 - 0.018)) bare = -1;
    if (x + 0.018 > 0.685 - CLEAR + flat || (x + 0.018 > 0.155 + flat && fabs(y) > 0.365 - 0.018 + flat)) return true;
    }
    if (!(SKIP & 4) && fabs(remainder(q, 2 * M_PI)) - hq > FULL) return true;                // joint 7
    if (!(clear & 1) && shut(c[0], G, flat)) return true;
    // frame 6: R7 Rz(-q) RxP
    double cq = cos(q), sq = sin(q); V a = cq * R7.x - sq * R7.y, b = sq * R7.x + cq * R7.y;             // R7 * Rz(-q): columns
    F S; S.x = a; S.y = R7.z; S.z = -1.0 * b; S.p = o + (-A6) * S.x + (-D6) * S.y;
    const double turn = 2 * sin(std::min(hq, 3.0) / 2);
    if (!(clear & 1) && shut(c[1], S, flat, 0, {0, 0, 0}, turn)) return true;                 // the axis of joint 7 runs along S.y through o
    if (items) {
      for (auto& g : f.grip[yaw]) meet(g.q, g.far, x, y, flat, base_);
      const auto& w = f.wrist[yaw]; const int n = w.size(); const double a = (q + M_PI) / (2 * M_PI) * n; int i = (int)lround(a); const double off = fabs(a - i) * 2 * M_PI / n; i = ((i % n) + n) % n;
      meet(w[i].q, w[i].far, x, y, flat + 2 * w[i].spin * sin(std::min(hq + off, 3.0) / 2), base_);
      common = base_.sure; if (room >= 0) clear |= 1; clear |= 2;
    }
    if (SKIP & 4) { if (items) { put(base_.sure, bare >= 0 ? base_.here : ~0ull); return 1; } return room >= 0 ? 2 : 0; }      // hand and wrist alone
    const double outer = room, outer0 = bare; const double dW = flat + turn * A6; V Wr = S.p, u = Wr - V{0, 0, SZ}; double D = norm(u); u = (1 / D) * u;
    const double lo = D - dW, hi = D + dW; if (lo < 0.05) return false;
    const double K = A3 * A3 + D3 * D3 + A4 * A4 + D5 * D5, P = 2 * (A3 * A4 - D3 * D5), Q = 2 * (A3 * D5 + D3 * A4), H = hypot(P, Q), base = atan2(Q, P);
    const double cl = (lo * lo - K) / H, ch = (hi * hi - K) / H, c0 = (D * D - K) / H;
    if (cl > 1 || ch < -1) return true;                   // out of reach
    auto ac = [](double t) { return acos(std::min(1.0, std::max(-1.0, t))); };
    const double g0 = ac(c0), g1 = ac(ch) - 1e-7, g2 = ac(cl) + 1e-7, d4 = std::max(g0 - g1, g2 - g0), kap = 0.35116 / lo;
    const double al_ = asin(std::min(1.0, dW / D)), eps = hq;
    double k = dot(S.z, u); const double th = acos(std::min(1.0, std::max(-1.0, k))), sth = sin(th), gam = al_ + eps; if (gam > 1 || sth < 1e-6) { if (tell) { tell[8] = th; tell[9] = gam; tell[10] = g0; tell[11] = d4; } return false; }
    if (tell) { tell[8] = th; tell[9] = gam; tell[10] = g0; tell[11] = d4; }
    V e1 = S.z - k * u; e1 = (1 / norm(e1)) * e1; V e2 = cross(u, e1);
    const double tl = th - gam, tu = th + gam; if (tl <= 1e-6 || tu >= M_PI - 1e-6 || sin(gam) >= sth) return false;
    const double beta = asin(sin(gam) / sth);
    bool maybe = false;
    auto out4 = [](double a, double d, double lo, double hi) { a = remainder(a - (lo + hi) / 2, 2 * M_PI); return fabs(a) > (hi - lo) / 2 + d; };      // angle a, known up to d, certainly outside [lo, hi]
    for (int e = 0; e < 2; e++) {
      const double q4 = base + (e ? -g0 : g0), c4 = cos(q4), s4 = sin(q4);
      if (out4(q4, d4 + 1e-6, LO4, HI4)) continue;        // joint 4
      const double px = (A3 + A4 * c4 + D5 * s4) / D, pz = (D3 + A4 * s4 - D5 * c4) / D, L = hypot(px, pz), ux = px / L, uz = pz / L;       // L is 1 unless the centre is out of reach
      const double al = s4 * ux - c4 * uz, be = -s4 * uz - c4 * ux, lam = atan2(be, al), dl = (1 + kap) * d4 + 1e-7;
      const double s_ = lam > 0 ? 1 : -1, l0 = fabs(lam), l1 = l0 - dl, l2 = l0 + dl; if (l1 <= 1e-6 || l2 >= M_PI - 1e-6) return false;
      // cos psi = -cot(lam) cot(th)
      double v[4] = {-1 / tan(l1) / tan(tl), -1 / tan(l1) / tan(tu), -1 / tan(l2) / tan(tl), -1 / tan(l2) / tan(tu)}, cs = -1 / tan(l0) / tan(th);
      double mn = 1e18, mx = -1e18; for (double w : v) { w *= s_; mn = std::min(mn, w); mx = std::max(mx, w); } cs *= s_;
      if (mn > 1 || mx < -1) continue;                    // no solution on this side
      // The swivel angle lies in [a0, a1]. Where that is wide (two solutions about to meet) it is cut into slices, each looked at on its own.
      const double a0 = ac(mx) - 1e-7, a1 = ac(mn) + 1e-7, rest = al_ + beta + kap * d4, p0 = ac(cs), dp = std::max(p0 - a0, a1 - p0);
      const int slices = dp <= std::max(rest, 0.004) ? 1 : (int)std::min(48.0, ceil((a1 - a0) / 2 / std::max(rest, 0.004)));
      const double half = slices == 1 ? dp : (a1 - a0) / 2 / slices, rot3 = rest + half, rot4 = rot3 + d4;
      if (tell) { tell[4 * e] = rot3; tell[4 * e + 1] = rot4; tell[4 * e + 2] = dW; tell[4 * e + 3] = dp; }
      if (rot4 > 0.6) return false;
      const bool closed = L > 0.999999 && L < 1.000001;   // else the centre itself is out of reach and the chain does not close there
      const bool centre = closed && c0 >= -1 && c0 <= 1 && fabs(cs) <= 1, inside = mn >= -1 && mx <= 1 && ch <= 1 && cl >= -1;
      const V sh{0, 0, SZ}; bool legal = true;            // joints within their limits at the angle looked at
      for (int sg = 0; sg < 2; sg++) {
        // links 3 to 5 at swivel angle p: true if they are certainly not allowed for swivel angles up to r3 - rest away, with all else in the box
        auto stopped = [&](double p, double r3, double wide, double tip, Hit& h) {
          const double r4 = r3 + (wide > 0 ? d4 : 0), w5 = wide > 0 ? eps : 0; V n = cos(p) * e1 + (sg ? -1 : 1) * sin(p) * e2, w = cross(u, n);
          // link 3: u = (ux, 0, uz), n = (-uz, 0, ux) in its frame, w = u x n
          F R3; const double wy = uz * -uz - ux * ux;     // (ul x nl).y = uz * nx - ux * nz
          R3.x = ux * u + (-uz) * n; R3.y = wy * w; R3.z = uz * u + ux * n; R3.p = sh + D3 * R3.z;
          legal = R3.z.z >= COS2 && !out4(q4, 0, LO4, HI4);
          // Joints 1 to 3 have two solutions, (q1, q2, q3) and (q1 + pi, -q2, q3 + pi). Joints 1 and 3 are directions of an axis across another one, so they are known up to `off`.
          { const double tilt = hypot(R3.z.x, R3.z.y), sr = r3 < 1.5 ? sin(r3) : 1;
            if (tilt > 1e-6) {
              const double q1 = atan2(R3.z.y, R3.z.x), q3 = atan2(R3.y.z, -R3.x.z); auto gap = [&](double off) { bool a = false, b = false; for (double v : {q1, q3}) a |= M_PI - fabs(v) + off < M_PI - FULL, b |= fabs(v) + off < M_PI - FULL; return a && (b || acos(std::max(-1.0, R3.z.z)) > 2.0595 + r3); };
              legal &= !gap(0); if (sr < tilt && gap(asin(sr / tilt) + 1e-6)) return true;
            } }
          if (!legal && acos(std::max(-1.0, R3.z.z)) > HI2 + r3 + 1e-6) return true;      // joint 2
          if (links && shut(c[2], R3, 1e-6, r3, sh)) return true;
          F R4; { V X = R3.x, Y = R3.z, Z = -1.0 * R3.y; R4.x = c4 * X + s4 * Y; R4.y = -s4 * X + c4 * Y; R4.z = Z; } R4.p = R3.p + A3 * R3.x;
          if (!closed) { clear &= ~2; return false; }
          if (links && shut(c[3], R4, tip + 1e-6, r4, Wr)) return true;
          F R5; { V X = R4.x, Y = R4.z, Z = -1.0 * R4.y; double A0 = dot(X, S.z), A1 = dot(Y, S.z), t5 = atan2(A0, -A1), c5 = cos(t5), s5 = sin(t5); R5.x = c5 * X + s5 * Y; R5.y = -s5 * X + c5 * Y; R5.z = Z; } R5.p = Wr;
          const double q6 = atan2(dot(R5.z, S.x), dot(R5.x, S.x)); legal &= !out4(q6, 0, LO6, HI6);
          { const double q5 = atan2(dot(R4.x, S.z), -dot(R4.z, S.z)); if (fabs(q5) > FULL) { legal = false; if (M_PI - fabs(q5) + r4 + w5 + 1e-6 < M_PI - FULL) return true; } }      // joint 5
         
          if (!legal && out4(q6, r4 + w5 + 1e-6, LO6, HI6)) return true;      // joint 6: both axes that span it are known up to r4 and w5
          if (links && shut(c[4], R5, tip + 1e-6, 0, {0, 0, 0}, 0, r4, r4 + w5)) return true;
          if (items && !(SKIP & 1)) { const B m = look & ~base_.sure; meet(c[5], R3, f, 1e-6, r3, sh, 0, 0, m, h); meet(c[6], R4, f, tip + 1e-6, r4, Wr, 0, 0, m, h); meet(c[7], R5, f, tip + 1e-6, 0, {0, 0, 0}, r4, r4 + w5, m, h); }
          return false;
        };
        if (slices == 1) {
          room = outer; bare = outer0; Hit h = base_;
          if (stopped(p0, rot3, 1, dW, h)) { clear &= ~2; continue; }
          if (items) put(closed ? h.sure : base_.sure, centre && bare >= 0 && legal ? h.here : ~0ull);
          else { if (inside && closed && room >= 0) return 2; maybe = true; }
          continue;
        }
        B sure = ~0ull; bool any = false; clear &= ~2;
        for (int k = 0; k < slices; k++) { room = outer; bare = outer0; Hit h = base_; if (stopped(a0 + half * (2 * k + 1), rot3, 1, dW, h)) continue; any = true; sure &= closed ? h.sure : base_.sure; if (!items || !(sure & look)) break; }
        if (!any) continue;
        if (!items) { maybe = true; continue; }
        room = outer; bare = outer0; Hit h = base_; B here = ~0ull;
        if (centre && !stopped(p0, 0, 0, 0, h) && bare >= 0 && legal) here = h.here;
        put(sure, here); clear &= ~2;
      }
    }
    return maybe ? 0 : 1;
  }
  bool alive = false;
  bool deep(double x, double y, double q, double hx, double hy, double hq, int left) {
    alive = false; int d = dead(x, y, q, hx, hy, hq);
    if (d == 1) return true;
    if (d == 2) alive = true;
    if (d == 2 || !left) return false;
    for (int m = 0; m < 8; m++) if (!deep(x + (m & 1 ? hx : -hx) / 2, y + (m & 2 ? hy : -hy) / 2, q + (m & 4 ? hq : -hq) / 2, hx / 2, hy / 2, hq / 2, left - 1)) { alive = false; return false; }
    return true;
  }
  // Indices [i0, i1) x [j0, j1) x [k0, k1): shut everything that is certainly dead.
  void go(int i0, int i1, int j0, int j1, int k0, int k1) {
    const double h = f.h, dq = 2 * M_PI / f.nf, x = f.x0 + h * (i0 + i1 - 1) / 2, y = f.y0 + h * (j0 + j1 - 1) / 2, q = -M_PI + dq * (k0 + k1 - 1) / 2;
    const int a = i1 - i0, b = j1 - j0, c_ = k1 - k0;
    const bool leaf = a * b * c_ == 1;
    if (leaf) leaves++;
    if (deep(x, y, q, a * h / 2, b * h / 2, c_ * dq / 2, leaf ? extra : 0)) {
      for (int i = i0; i < i1; i++) for (int j = j0; j < j1; j++) for (int s = k0; s < k1; s++) open[(size_t)(i * f.ny + j) * f.W + s / 64] &= ~(1ull << s % 64);
      return;
    }
    if (leaf || alive) { kept++; return; }
    const double wa = a * h, wb = b * h, wc = c_ * dq * 0.3;                  // split the side that moves the arm most
    if (a > 1 && wa >= wb && wa >= wc) { int m = (i0 + i1) / 2; go(i0, m, j0, j1, k0, k1); go(m, i1, j0, j1, k0, k1); }
    else if (b > 1 && wb >= wc) { int m = (j0 + j1) / 2; go(i0, i1, j0, m, k0, k1); go(i0, i1, m, j1, k0, k1); }
    else if (c_ > 1) { int m = (k0 + k1) / 2; go(i0, i1, j0, j1, k0, m); go(i0, i1, j0, j1, m, k1); }
    else if (a > 1) { int m = (i0 + i1) / 2; go(i0, m, j0, j1, k0, k1); go(m, i1, j0, j1, k0, k1); }
    else { int m = (j0 + j1) / 2; go(i0, i1, j0, m, k0, k1); go(i0, i1, m, j1, k0, k1); }
  }
};

static double SCALE = 1;                                // below 1 the boxes no longer cover the space: for finding out what accuracy matters, not for proofs
extern "C" void fine_clear(double d) { CLEAR = d; }
extern "C" void fine_empty(int on) { EMPTY = on; }
extern "C" void fine_ball(double r) { BALL = r; }
extern "C" void fine_stop(double r) { STOP = r; }
extern "C" void fine_ends(int n) { ENDS = n; }
extern "C" void fine_skip(int bits) { SKIP = bits; }
extern "C" void fine_limits(double* o) { const double v[6] = {HI2, LO4, HI4, LO6, HI6, FULL}; memcpy(o, v, sizeof v); }
extern "C" void fine_scale(double s) { SCALE = s; }
extern "C" {
// Add the table of one yaw and height. R7: rotation of link 7 (row major), p7: its origin for a hand at (0, 0). clouds: points of hand + link 7, link 6, links 3, 4, 5, one after the other.
int fine_table(Fine* f, int yaw, const double* R7, const double* p7, const double* pts, const int* count, const double* walls, int nw, int extra, int64_t* stats) {
  std::vector<Cloud> c(5); for (int i = 0, k = 0; i < 5; i++) for (int j = 0; j < count[i]; j++, k++) c[i].push_back({pts[3 * k], pts[3 * k + 1], pts[3 * k + 2]});
  for (auto& x : c) x.fit();
  std::vector<Wall> w(nw); for (int i = 0; i < nw; i++) for (int d = 0; d < 3; d++) w[i].lo[d] = walls[6 * i + d], w[i].hi[d] = walls[6 * i + 3 + d];
  Fine::Table t; t.yaw = yaw; t.open.assign((size_t)f->nx * f->ny * f->W, ~0ull);
  if (f->nf % 64) for (int p = 0; p < f->nx * f->ny; p++) t.open[(size_t)p * f->W + f->W - 1] = (1ull << f->nf % 64) - 1;
  F R{{R7[0], R7[3], R7[6]}, {R7[1], R7[4], R7[7]}, {R7[2], R7[5], R7[8]}, {p7[0], p7[1], p7[2]}};
  Place P{*f, yaw, R, p7[2], c, w, extra, 0, t.open};
  if (SCALE < 1) { const double h = f->h * SCALE / 2, dq = 2 * M_PI / f->nf; for (int i = 0; i < f->nx; i++) for (int j = 0; j < f->ny; j++) for (int k = 0; k < f->nf; k++) if (P.dead(f->x0 + f->h * i, f->y0 + f->h * j, -M_PI + dq * k, h, h, dq * SCALE / 2) == 1) t.open[(size_t)(i * f->ny + j) * f->W + k / 64] &= ~(1ull << k % 64); }
  else P.go(0, f->nx, 0, f->ny, 0, f->nf);
  stats[0] = P.tests; stats[1] = P.leaves; stats[2] = P.kept;
  f->t.push_back(std::move(t)); return f->t.size() - 1;
}
int fine_dead(Fine* f, const double* R7, const double* p7, const double* pts, const int* count, const double* walls, int nw, const double* box, int extra) {      // box: x, y, q7 and half sizes
  std::vector<Cloud> c(5); for (int i = 0, k = 0; i < 5; i++) for (int j = 0; j < count[i]; j++, k++) c[i].push_back({pts[3 * k], pts[3 * k + 1], pts[3 * k + 2]});
  for (auto& x : c) x.fit();
  std::vector<Wall> w(nw); for (int i = 0; i < nw; i++) for (int d = 0; d < 3; d++) w[i].lo[d] = walls[6 * i + d], w[i].hi[d] = walls[6 * i + 3 + d];
  std::vector<B> none; F R{{R7[0], R7[3], R7[6]}, {R7[1], R7[4], R7[7]}, {R7[2], R7[5], R7[8]}, {p7[0], p7[1], p7[2]}};
  Place P{*f, 0, R, p7[2], c, w, extra, 0, none}; return P.deep(box[0], box[1], box[2], box[3], box[4], box[5], extra);
}
void fine_open(Fine* f, int t, B* out) { memcpy(out, f->t[t].open.data(), f->t[t].open.size() * sizeof(B)); }
void fine_set_open(Fine* f, int t, const B* open) { memcpy(f->t[t].open.data(), open, f->t[t].open.size() * sizeof(B)); }
// What was found out about single boxes: n rows (box, cells, kind). kind 0: shut while the cells are occupied, 1: open while they are empty, 100 + d: undecided after d halvings while they are empty
int64_t fine_found(Fine* f, int t, int64_t* box, B* cells, uint8_t* kind, int64_t cap) {
  auto& T = f->t[t]; int64_t n = 0; auto put = [&](int64_t b, B c, int k) { if (n < cap) { box[n] = b; cells[n] = c; kind[n] = k; } n++; };
  for (size_t p = 0; p < T.cuts.size(); p++) for (auto& c : T.cuts[p]) put((int64_t)p * f->nf + c.step, c.cells, 0);
  for (int c = 0; c < N; c++) for (auto& x : T.at[c]) put(f->spot(c, x.step), x.cells, 0);
  for (auto& x : T.fine) for (B c : x.second) put(x.first, c, 1);
  for (auto& x : T.vague) for (auto& c : x.second) put(x.first, c.cells, 100 + c.step);
  return n;
}
void fine_learn(Fine* f, int t, int64_t n, const int64_t* box, const B* cells, const uint8_t* kind) {
  auto& T = f->t[t]; for (int64_t i = 0; i < n; i++) if (kind[i] >= 100) T.vague[box[i]].push_back({kind[i] - 100, cells[i]}); else if (kind[i]) T.fine[box[i]].push_back(cells[i]); else if (box[i] >= f->spot(0, 0)) T.at[(box[i] - f->spot(0, 0)) / f->nf].push_back({(int)(box[i] % f->nf), cells[i]}); else T.cuts[box[i] / f->nf].push_back({(int)(box[i] % f->nf), cells[i]});
}
// What is needed to look closer at boxes of table t later. pts: as for fine_table, then links 3 to 5 again with fewer points.
void fine_closer(Fine* f, int t, int depth, const double* R7, const double* p7, const double* pts, const int* count, const double* walls, int nw) {
  auto& T = f->t[t]; f->depth = depth; T.c.assign(8, {}); for (int i = 0, k = 0; i < 8; i++) for (int j = 0; j < count[i]; j++, k++) T.c[i].push_back({pts[3 * k], pts[3 * k + 1], pts[3 * k + 2]});
  for (auto& x : T.c) x.fit();
  T.w.assign(nw, {}); for (int i = 0; i < nw; i++) for (int d = 0; d < 3; d++) T.w[i].lo[d] = walls[6 * i + d], T.w[i].hi[d] = walls[6 * i + 3 + d];
  T.R7 = F{{R7[0], R7[3], R7[6]}, {R7[1], R7[4], R7[7]}, {R7[2], R7[5], R7[8]}, {p7[0], p7[1], p7[2]}};
  T.cuts.assign(f->nx * f->ny, {});
}
void fine_closer_stats(Fine* f, int64_t* s, double* spent) { s[0] = f->looked; s[1] = f->gone; s[2] = f->cut; s[3] = f->rounds; s[4] = f->nodes; *spent = f->spent; }
// Outline of the hand (angle < 0) or of link 6 at one of `angles` evenly spaced angles of joint 7 from -pi. limit: least distance of an item's centre
void fine_shape(Fine* f, int yaw, int angle, int angles, const double* q, int n, double limit, double spin) {
  f->limit = limit; f->grip.resize(f->hand.size()); f->wrist.resize(f->hand.size()); Shape s; s.spin = spin; s.q.assign(q, q + 2 * n); for (int i = 0; i < n; i++) s.far = std::max(s.far, hypot(q[2 * i], q[2 * i + 1]));
  if (angle < 0) f->grip[yaw].push_back(s); else { f->wrist[yaw].resize(angles); f->wrist[yaw][angle] = s; }
}
void fine_load(Fine* f, int yaw, const B* open) { Fine::Table t; t.yaw = yaw; t.open.assign(open, open + (size_t)f->nx * f->ny * f->W); f->t.push_back(std::move(t)); }
}

// Is b (a cell, or 36 for out) reached from a in table t with the cells in O occupied? met: gains the cells of O that shut something; with these alone the answer is the same.
static thread_local std::vector<std::vector<uint8_t>>* SEEN = nullptr;      // counts which places the finest boxes are needed at
static bool flood(Fine& f, int t, int a, int b, B O, B* met = nullptr, bool track = false) {
  const auto& T = f.t[t]; const int W = f.W, n = f.nx * f.ny; const auto& hand = f.hand[T.yaw]; const auto& six = f.six[T.yaw];
  const int top = (f.nf - 1) / 64, last = (f.nf - 1) % 64;
  if ((int)f.in.size() != n) { f.in.assign(n, 0); f.free.assign((size_t)n * W, 0); f.got.assign((size_t)n * W, 0); }
  auto& used = f.used; used.clear(); f.todo.clear(); B hit = 0;
  int occ[N], no = 0; EACH(c, O) occ[no++] = c;
  auto open = [&](int p) -> B* {
    B* r = &f.free[(size_t)p * W];
    if (f.in[p] & 2) return r;
    f.in[p] |= 2; used.push_back(p); f.steps++;
    memcpy(r, &T.open[(size_t)p * W], W * sizeof(B)); memset(&f.got[(size_t)p * W], 0, W * sizeof(B));
    for (int i = 0; i < no; i++) { int o = f.offset(p, occ[i]); if (o < 0) continue; if (hand[o]) { hit |= bit(occ[i]); memset(r, 0, W * sizeof(B)); break; } const B* s = &six[(size_t)o * W]; B cut = 0; for (int w = 0; w < W; w++) { cut |= r[w] & s[w]; r[w] &= ~s[w]; } if (cut) hit |= bit(occ[i]); }
    if (!T.cuts.empty()) for (auto& c : T.cuts[p]) if (!(c.cells & ~O) && r[c.step / 64] >> c.step % 64 & 1) { r[c.step / 64] &= ~(1ull << c.step % 64); hit |= c.cells; }
    if (track) { f.stamp[p] = f.round; f.head[p] = -1; }
    if (SEEN) { B any = 0; for (int w = 0; w < W; w++) any |= r[w]; if (any) { auto& v = SEEN->at(t); if (v.empty()) v.assign(n, 0); v[p] = 1; } }
    return r;
  };
  if (track) { if ((int)f.stamp.size() != n) { f.stamp.assign(n, 0); f.head.assign(n, -1); } f.round++; f.step.clear(); f.gained.clear(); }
  auto note = [&](int to, int from, const B* bits) { f.step.push_back({to, from, f.head[to]}); f.head[to] = f.step.size() - 1; f.gained.insert(f.gained.end(), bits, bits + W); };
  int s = f.cell[a], z = b < N ? f.cell[b] : -1; bool won = false;
  // A way starts and ends with the item exactly at a cell centre, not just somewhere in the box around it.
  auto exact = [&](int c, B* r) { for (auto& x : T.at[c]) if (!(x.cells & ~O) && r[x.step / 64] >> x.step % 64 & 1) { r[x.step / 64] &= ~(1ull << x.step % 64); hit |= x.cells; } };
  std::vector<B> g(W), d(W), end(W, ~0ull);
  if (BALL <= 0) {
  B* r = open(s); B any = 0; memcpy(g.data(), r, W * sizeof(B)); exact(a, g.data()); if (z >= 0) exact(b, end.data()); for (int w = 0; w < W; w++) any |= f.got[(size_t)s * W + w] = g[w];
  if (any) { f.todo.push_back(s); f.in[s] |= 1; if (track) note(s, -1, g.data()); }
  } else {                                                // from anywhere in the disc: every box that touches it
    if (z >= 0) abort();
    const int m = (int)(BALL / f.h + 1.5), i0 = s / f.ny, j0 = s % f.ny; auto off = [&](int k) { return std::max(0.0, abs(k) * f.h - f.h / 2); };
    for (int i = std::max(0, i0 - m); i <= std::min(f.nx - 1, i0 + m); i++) for (int j = std::max(0, j0 - m); j <= std::min(f.ny - 1, j0 + m); j++) if (hypot(off(i - i0), off(j - j0)) <= BALL + 1e-9) {
      const int p = i * f.ny + j; B* r = open(p); B any = 0; for (int w = 0; w < W; w++) any |= f.got[(size_t)p * W + w] = r[w];
      if (any) { f.todo.push_back(p); f.in[p] |= 1; if (track) note(p, -1, r); }
    }
  }
  for (size_t h = 0; h < f.todo.size() && !won; h++) {
    int p = f.todo[h]; f.in[p] &= ~1;
    if (z < 0 && f.goal[p]) { won = true; break; }
    const B* fr = &f.free[(size_t)p * W]; B* gt = &f.got[(size_t)p * W];
    for (bool more = true; more;) {                       // along joint 7, a full turn joined
      more = false;
      for (int w = 0; w < W; w++) {
        B x = gt[w], fw = fr[w];
        x |= (w ? gt[w - 1] >> 63 : gt[top] >> last & 1) & fw; x |= ((w < top ? gt[w + 1] & 1 : gt[0] & 1) << (w < top ? 63 : last)) & fw;
        for (B y; (y = (x | x << 1 | x >> 1) & fw) != x;) x = y;
        if (x != gt[w]) { gt[w] = x; more = true; }
      }
    }
    if (p == z) { for (int w = 0; w < W; w++) won |= (gt[w] & end[w]) != 0; if (won) break; }
    int i = p / f.ny, j = p % f.ny; const int nb[4] = {i ? p - f.ny : -1, i < f.nx - 1 ? p + f.ny : -1, j ? p - 1 : -1, j < f.ny - 1 ? p + 1 : -1};
    for (int q : nb) if (q >= 0) {
      const B* o = open(q); B* e = &f.got[(size_t)q * W]; bool grew = false;
      for (int w = 0; w < W; w++) { B x = gt[w] & o[w] & ~e[w]; d[w] = x; if (x) { e[w] |= x; grew = true; } }
      if (grew && track) note(q, p, d.data());
      if (grew && !(f.in[q] & 1)) { f.in[q] |= 1; f.todo.push_back(q); }
    }
  }
  for (int p : used) f.in[p] = 0;
  if (met) *met |= hit;
  return won;
}
// Is there nothing more to find out about a box with `depth` halvings while O is occupied?
static bool known(const Fine::Table& T, int64_t box, B O, int depth) {
  auto it = T.fine.find(box); if (it != T.fine.end()) for (B c : it->second) if (!(c & O)) return true;
  auto jt = T.vague.find(box); if (jt != T.vague.end()) for (auto& c : jt->second) if (c.step >= depth && !(c.cells & O)) return true;
  return false;
}
// Look closer at one box: is it shut after all with O occupied? The answer is kept.
static bool closer(Fine& f, int t, int p, int s, B O, int depth, int cell = -1) {      // cell: only the states at the centre of this cell, within STOP
  auto& T = f.t[t]; const int64_t box = cell < 0 ? (int64_t)p * f.nf + s : f.spot(cell, s); f.looked++; const double x = f.x0 + f.h * (p / f.ny), y = f.y0 + f.h * (p % f.ny), q = -M_PI + 2 * M_PI / f.nf * s, h = cell < 0 ? f.h / 2 : STOP, hq = M_PI / f.nf;
  Place P{f, T.yaw, T.R7, T.R7.p.z, T.c, T.w, 0, 0, T.open}; P.items = true; P.O = O; P.low = T.w[0].hi[2]; B all = 0;
  auto it = T.root.find(box); if (it == T.root.end()) { T.parts.push_back(P.part(x, y, q, h, h, hq)); it = T.root.emplace(box, (int)T.parts.size() - 1).first; }
  const int r = P.ask(T, it->second, x, y, q, h, h, hq, depth, all);
  if (r < 0) T.vague[box].push_back({depth, ~O & ((1ull << N) - 1)}); else if (!r) T.fine[box].push_back(P.free);
  else if (cell >= 0) { T.at[cell].push_back({s, all}); f.cut++; }
  else if (all) { T.cuts[p].push_back({s, all}); f.cut++; } else { T.open[(size_t)p * f.W + s / 64] &= ~(1ull << s % 64); f.gone++; }
  return r == 1;
}
// flood(), but a way counts only if every box on it stays open when looked at closely. Where one turns out to be shut, its neighbours are looked at as well, on and
// on until none shuts, and another way is tried.
static bool sure(Fine& f, int t, int a, int b, B O, B* met) {
  if (!f.depth) return flood(f, t, a, b, O, met);
  auto& T = f.t[t]; const int W = f.W, z = b < N ? f.cell[b] : -1; std::vector<std::pair<int, int>> way, wall; int deep = std::min(3, f.depth);      // first a quick look, a longer one only at ways that pass it
  for (;;) {
    if (!flood(f, t, a, b, O, met, true)) return false;
    auto t0 = std::chrono::steady_clock::now(); f.rounds++; way.clear(); wall.clear();
    auto got = [&](int p, int s) { return f.got[(size_t)p * W + s / 64] >> s % 64 & 1; };
    auto when = [&](int p, int s, int before) { int e = -1; for (int i = f.head[p]; i >= 0; i = f.step[i].next) if (i < before && f.gained[(size_t)i * W + s / 64] >> s % 64 & 1) e = i; return e; };
    int p = z, s = 0; if (z < 0) for (size_t h = f.todo.size(); h--;) if (f.goal[f.todo[h]] && f.head[f.todo[h]] >= 0) p = f.todo[h];
    
    auto ends = [&](int s) { if (z >= 0) for (auto& x : T.at[b]) if (x.step == s && !(x.cells & ~O)) return false; return true; };
    while (!got(p, s) || !ends(s)) s++;
    for (int before = 1 << 30;;) {                        // backwards from the goal, always to an earlier step of the flood
      way.push_back({p, s}); int e = when(p, s, before);
      if (e < 0) {                                        // reached by turning joint 7 on the spot
        int u = s, v = s; bool up = true, down = true;
        while (e < 0) {
          if (up) { u = u + 1 == f.nf ? 0 : u + 1; up = got(p, u); if (up && (e = when(p, u, before)) >= 0) { for (int i = s; i != u;) way.push_back({p, i = i + 1 == f.nf ? 0 : i + 1}); s = u; break; } }
          if (down) { v = v ? v - 1 : f.nf - 1; down = got(p, v); if (down && (e = when(p, v, before)) >= 0) { for (int i = s; i != v;) way.push_back({p, i = i ? i - 1 : f.nf - 1}); s = v; break; } }
          if (!up && !down) abort();                      // cannot happen
        }
      }
      if (f.step[e].from < 0) break;
      before = e; p = f.step[e].from;
    }
    // Is the item allowed exactly at the two centres? If not, the joint-7 steps next to it are looked at too, and another way is tried.
    bool all = true; const int most = std::max(ENDS, f.depth); auto spot = [&](int c, int p, int s) {
      if (known(T, f.spot(c, s), O, most) || !closer(f, t, p, s, O, most, c)) return;
      all = false; for (int d : {1, f.nf - 1}) for (int u = (s + d) % f.nf; u != s && !known(T, f.spot(c, u), O, most) && closer(f, t, p, u, O, most, c); ) u = (u + d) % f.nf;
    };
    if (BALL <= 0) spot(a, way.back().first, way.back().second); if (z >= 0) spot(b, z, way.front().second);
    if (!all) { f.spent += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); continue; }
    for (;;) {
      for (auto& x : way) if (!known(T, (int64_t)x.first * f.nf + x.second, O, deep) && closer(f, t, x.first, x.second, O, deep)) wall.push_back(x);
      all = wall.empty(); if (!all || deep >= f.depth) break;
      deep = std::min(deep + 3, f.depth);
    } int32_t now = f.round;
    auto shut = [&](int q, int r) { return !(f.free[(size_t)q * W + r / 64] >> r % 64 & 1); };
    for (auto& x : wall) f.free[(size_t)x.first * W + x.second / 64] &= ~(1ull << x.second % 64);
    for (size_t h = 0; h < wall.size() && h < 20000; h++) {
      const int p = wall[h].first, s = wall[h].second, x = p / f.ny, y = p % f.ny;
      auto go = [&](int q, int r) { if (f.stamp[q] != now || shut(q, r) || known(T, (int64_t)q * f.nf + r, O, deep) || !closer(f, t, q, r, O, deep)) return; f.free[(size_t)q * W + r / 64] &= ~(1ull << r % 64); wall.push_back({q, r}); };
      go(p, s ? s - 1 : f.nf - 1); go(p, s < f.nf - 1 ? s + 1 : 0);
      if (x) go(p - f.ny, s);
      if (x < f.nx - 1) go(p + f.ny, s);
      if (y) go(p - 1, s);
      if (y < f.ny - 1) go(p + 1, s);
    }
    f.spent += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (all) { f.way = way; return true; }
    deep = std::min(3, f.depth);
  }
}
extern "C" int fine_ask(Fine* f, int a, int b, B O, int64_t* steps) {         // 1: some table has a way; 0: none, for any motion of the model
  O &= ~bit(a); if (b < N && O >> b & 1) return 0;
  static thread_local std::vector<int> order; if (order.size() != f->t.size()) { order.clear(); for (size_t i = 0; i < f->t.size(); i++) order.push_back(i); }
  f->steps = 0; bool r = false;
  for (size_t i = 0; i < order.size() && !r; i++) if (flood(*f, order[i], a, b, O)) { r = true; int x = order[i]; order.erase(order.begin() + i); order.insert(order.begin(), x); }
  *steps = f->steps; return r;
}
extern "C" int fine_sure(Fine* f, int t, int a, int b, B O) { return sure(*f, t, a, b, O & ~bit(a), nullptr); }
// What is known about a box cut down to 2^-cut of its size around its centre: sure and here by posture, and the bounds on how far things turn.
extern "C" int fine_look(Fine* f, int t, int64_t box, double share, B* out, double* tell) {
  if (share < 0) {                                        // instead: the first undecided part after -share halvings
    auto& T = f->t[t]; const int p = box / f->nf, s = box % f->nf; Place P{*f, T.yaw, T.R7, T.R7.p.z, T.c, T.w, 0, 0, T.open}; P.items = true; P.low = T.w[0].hi[2]; P.O = out[0]; for (int i = 0; i < 16; i++) tell[i] = 0;
    auto it = T.root.find(box); if (it == T.root.end()) return -1; B all = 0; int n = it->second; double x = f->x0 + f->h * (p / f->ny), y = f->y0 + f->h * (p % f->ny), q = -M_PI + 2 * M_PI / f->nf * s, hx = f->h / 2, hy = hx, hq = M_PI / f->nf;
    for (int left = (int)-share; left > 0; left--) {
      double wq = 0.37 * hq, ax = 0, ay = 0, aq = 0; if (hx >= hy && hx >= wq) ax = hx /= 2; else if (hy >= wq) ay = hy /= 2; else aq = hq /= 2;
      const int k = T.parts[n].kids; if (k < 0) return -2; const int u = P.ask(T, k, x - ax, y - ay, q - aq, hx, hy, hq, left - 1, all); const double g = u == 1 ? 1 : -1; n = k + (u == 1); x += g * ax; y += g * ay; q += g * aq;
    }
    P.tell = tell; const Part a = P.part(x, y, q, hx, hy, hq); memcpy(out, a.sure, 32); memcpy(out + 4, a.here, 32); tell[12] = x; tell[13] = y; tell[14] = q; tell[15] = P.posture; return P.posture;
  }
  auto& T = f->t[t]; const int p = box / f->nf, s = box % f->nf; Place P{*f, T.yaw, T.R7, T.R7.p.z, T.c, T.w, 0, 0, T.open}; P.items = true; P.low = T.w[0].hi[2]; P.tell = tell; for (int i = 0; i < 8; i++) tell[i] = 0;
  const Part a = P.part(f->x0 + f->h * (p / f->ny), f->y0 + f->h * (p % f->ny), -M_PI + 2 * M_PI / f->nf * s, f->h / 2 * share, f->h / 2 * share, M_PI / f->nf * share); memcpy(out, a.sure, 32); memcpy(out + 4, a.here, 32); return P.posture;
}
extern "C" int fine_closer_one(Fine* f, int t, int64_t box, B O, int depth) { return closer(*f, t, box / f->nf, box % f->nf, O, depth); }
// The boxes on the last way that fine_sure believed, from the goal back to the start; bit 0 of open: a state in the box is known to be allowed by this model.
extern "C" int64_t fine_way(Fine* f, int t, B O, int64_t* box, uint8_t* open, int64_t cap) {
  int64_t n = 0; for (auto& x : f->way) { const int64_t b = (int64_t)x.first * f->nf + x.second; if (n < cap) { box[n] = b; open[n] = known(f->t[t], b, O, 1000); } n++; } return n;
}
extern "C" int fine_flood(Fine* f, int t, int a, int b, B O) { return flood(*f, t, a, b, O & ~bit(a)); }

// Several resolutions of the same tables, coarse first. A table is out as soon as one resolution finds no way in it; the finest one decides what is left.
struct Layers { std::vector<Fine*> f; std::vector<int> order; int64_t floods[8] = {0}, shut[8] = {0}, places[8] = {0}, asked = 0, yes = 0; bool front = false; std::vector<std::vector<uint8_t>> seen; };      // front: a relocated item may be taken out, turned freely outside and put back in with another grasp
extern "C" {
Layers* fine_layers(Fine** f, int n) { Layers* l = new Layers; for (int i = 0; i < n; i++) l->f.push_back(f[i]); for (size_t t = 0; t < f[0]->t.size(); t++) l->order.push_back(t); return l; }
void fine_layers_drop(Layers* l) { delete l; }
void fine_layers_front(Layers* l, int on) { l->front = on; }
static int layers(Layers& l, int a, int b, B O, B* met) {
  O &= ~bit(a); if (b < N && O >> b & 1) return 0;
  B all = 0;
  for (size_t i = 0; i < l.order.size(); i++) {
    int t = l.order[i]; bool open = true;
    for (size_t k = 0; k < l.f.size() && open; k++) { B m = 0; l.f[k]->steps = 0; SEEN = k + 1 == l.f.size() ? &l.seen : nullptr; if (SEEN) SEEN->resize(l.order.size()); open = sure(*l.f[k], t, a, b, O, &m); SEEN = nullptr; l.floods[k]++; l.places[k] += l.f[k]->steps; if (!open) { l.shut[k]++; all |= m; } }
    if (open) { l.order.erase(l.order.begin() + i); l.order.insert(l.order.begin(), t); return 1; }
  }
  if (met) *met |= all;
  return 0;
}
// front: also over the outside. Empty hand: only so, since it must get to a and away from b whatever happens to the item in between.
int fine_layers_ask(void* ctx, int a, int b, B O, B* met) {
  Layers& l = *(Layers*)ctx; l.asked++; B m = 0; if (b < N && O >> b & 1) return 0;
  bool y = (b == N || !EMPTY) && layers(l, a, b, O, &m);
  if (!y && b < N && l.front) y = layers(l, a, N, O, &m) && layers(l, b, N, O & ~bit(a), &m);
  l.yes += y; if (!y && met) *met |= m; return y;
}
void fine_layers_stats(Layers* l, int64_t* s) { int n = l->f.size(); s[0] = l->asked; s[1] = l->yes; for (int k = 0; k < n; k++) s[2 + 3 * k] = l->floods[k], s[3 + 3 * k] = l->shut[k], s[4 + 3 * k] = l->places[k]; s[2 + 3 * n] = 0; for (auto& v : l->seen) for (uint8_t x : v) s[2 + 3 * n] += x; }
}

// For boxes given by place and joint-7 step: the cells whose item shuts the box, and bit 63 if the box is shut without any item.
extern "C" void fine_blocked(Fine* f, int t, int n, const int32_t* place, const int32_t* step, B* out) {
  const auto& T = f->t[t]; const auto& hand = f->hand[T.yaw]; const auto& six = f->six[T.yaw];
  for (int i = 0; i < n; i++) {
    int p = place[i], s = step[i]; B m = T.open[(size_t)p * f->W + s / 64] >> s % 64 & 1 ? 0 : 1ull << 63;
    for (int c = 0; c < N; c++) { int o = f->offset(p, c); if (o >= 0 && (hand[o] || six[(size_t)o * f->W + s / 64] >> s % 64 & 1)) m |= bit(c); }
    out[i] = m;
  }
}
