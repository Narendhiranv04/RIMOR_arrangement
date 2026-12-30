// Fewest relocations with geometry on demand. "Can the item at a go to b while the cells in O are occupied" is asked only when a proof or a layout needs
// it. Every answer is reduced to a smallest set of cells that must be empty (yes) or that is enough to block (no) and kept, so few questions are asked twice.
// The model behind the answers is a set of tables, one per hand direction: places in the plane, a set of joint-7 steps at each, and the cells each blocks.
// Neighbouring boxes are always joined. If every table entry blocks only what the whole box blocks, a "no" holds for continuous motion (sim/cover.py).
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <vector>
typedef uint64_t B;
typedef unsigned __int128 Q;                              // joint-7 steps, at most 128
static const int N = 36, OUT = 36;
static const B ALL = (1ull << N) - 1;
static inline B bit(int k) { return 1ull << k; }
static inline int count(B s) { return __builtin_popcountll(s); }
#define EACH(k, s) for (B k##_ = (s), k = 0; k##_ && (k = __builtin_ctzll(k##_), true); k##_ &= k##_ - 1)

struct Table {
  int nx, ny, nf; std::vector<int32_t> first; std::vector<uint8_t> step; std::vector<B> mask; std::vector<B> place; std::vector<uint8_t> goal; std::vector<Q> any;
  int at[N];                                             // place of each cell centre
  B spot[N] = {0};                                       // cells that stop a start exactly at the centre, where a box around it would not say so; bit 63: no start there at all (sim.hand)
};

struct Model {
  std::vector<B> way[N][N + 1]; bool listed = false;      // instead of tables: complete lists of ways (sim.routes)
  std::vector<Table> t; std::vector<B> yes[N][N + 1], no[N][N + 1];
  bool gone = false;                                      // a relocated item disappears once the hand can get to it: only ways to the front are asked
  int64_t asked = 0, floods = 0, hits = 0; double spent = 0;
  int (*outer)(void*, int, int, B, B*) = nullptr; void* with = nullptr;      // asked before the tables' "no" is believed (sim/native/fine.cc)
  std::vector<Q> free, got; std::vector<int32_t> todo; std::vector<uint8_t> in;
};

static double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

static inline Q spread(Q x, int nf) {
  const Q full = nf == 128 ? ~(Q)0 : (((Q)1 << nf) - 1);
  return (x | x << 1 | x >> 1 | x >> (nf - 1) | x << (nf - 1)) & full;
}

// Grow from cell a in one table. Returns true if b (a cell or OUT) is reached. met: occupied cells at the rim of what was reached.
static bool flood(Model& M, const Table& T, int a, int b, B O, B* met) {
  const int n = T.nx * T.ny; M.floods++;
  M.free.assign(n, 0); M.got.assign(n, 0); M.in.assign(n, 0); M.todo.clear();
  auto open = [&](int p) {                                // free steps at a place, worked out when first needed; bit 1 of `in` marks it
    if (M.in[p] & 2) return M.free[p];
    M.in[p] |= 2; Q f = 0;
    if (!(T.place[p] & O)) for (int k = T.first[p]; k < T.first[p + 1]; k++) if (!(T.mask[k] & O)) f |= (Q)1 << T.step[k];
    return M.free[p] = f;
  };
  if (T.spot[a] & (O | 1ull << 63)) { if (met) *met |= T.spot[a] & O; return false; }
  int s = T.at[a], z = b < N ? T.at[b] : -1;
  Q f = open(s);
  if (!f) { if (met) { *met |= T.place[s] & O; for (int k = T.first[s]; k < T.first[s + 1]; k++) *met |= T.mask[k] & O; } return false; }
  M.got[s] = f; M.todo.push_back(s); M.in[s] |= 1;
  bool won = false;
  for (size_t h = 0; h < M.todo.size() && !won; h++) {
    int p = M.todo[h]; M.in[p] &= ~1;
    if (z < 0 ? T.goal[p] : p == z) { won = true; break; }
    Q g = M.got[p], o = open(p);
    for (Q e; (e = spread(g, T.nf) & o & ~g);) g |= e;
    M.got[p] = g; Q d = spread(g, T.nf);
    int i = p / T.ny, j = p % T.ny;
    for (int x = std::max(0, i - 1); x <= std::min(T.nx - 1, i + 1); x++) for (int y = std::max(0, j - 1); y <= std::min(T.ny - 1, j + 1); y++) {
      int q = x * T.ny + y; if (q == p) continue;
      Q e = d & T.any[q] & ~M.got[q]; if (!e) continue;
      e &= open(q); if (!e) continue;
      M.got[q] |= e;
      if (!(M.in[q] & 1)) { M.in[q] |= 1; M.todo.push_back(q); }
    }
  }
  if (!won && met) for (int p = 0; p < n; p++) if (M.got[p]) {
    Q d = spread(M.got[p], T.nf); int i = p / T.ny, j = p % T.ny;
    for (int x = std::max(0, i - 1); x <= std::min(T.nx - 1, i + 1); x++) for (int y = std::max(0, j - 1); y <= std::min(T.ny - 1, j + 1); y++) {
      int q = x * T.ny + y; if (!(d & T.any[q] & ~M.free[q])) continue;
      if (T.place[q] & O) { *met |= T.place[q] & O; continue; }
      for (int k = T.first[q]; k < T.first[q + 1]; k++) if (d >> T.step[k] & 1) *met |= T.mask[k] & O;
    }
  }
  return won;
}

static bool ask(Model& M, int a, int b, B O, B* met) {
  M.asked++;
  if (M.listed) { if (met) *met |= O; for (B u : M.way[a][b]) if (!(u & O)) return true; return false; }
  double t0 = now(); bool r = false;
  static thread_local std::vector<int> order; if (order.size() != M.t.size()) { order.clear(); for (size_t i = 0; i < M.t.size(); i++) order.push_back(i); }
  for (size_t i = 0; i < order.size() && !r; i++) if (flood(M, M.t[order[i]], a, b, O, met)) { r = true; int x = order[i]; order.erase(order.begin() + i); order.insert(order.begin(), x); }
  if (!r && M.outer) r = M.outer(M.with, a, b, O, met);
  M.spent += now() - t0; return r;
}

static bool can(Model& M, int a, int b, B O) {
  O &= ~bit(a);
  if (b < N && O >> b & 1) return false;
  auto &yes = M.yes[a][b], &no = M.no[a][b];
  for (size_t i = 0; i < yes.size(); i++) if (!(yes[i] & O)) { M.hits++; if (i) std::swap(yes[i], yes[i / 2]); return true; }
  for (size_t i = 0; i < no.size(); i++) if ((no[i] & O) == no[i]) { M.hits++; if (i) std::swap(no[i], no[i / 2]); return false; }
  B met = 0; const B world = ALL & ~bit(a) & ~(b < N ? bit(b) : 0);
  if (ask(M, a, b, O, &met)) {                            // fill as many cells as possible, in halves
    int c[N], n = 0; EACH(k, world & ~O) c[n++] = k;
    struct Part { int a, b; }; std::vector<Part> todo{{0, n}}; B o = O;
    while (!todo.empty()) {
      Part p = todo.back(); todo.pop_back(); if (p.a >= p.b) continue;
      B d = 0; for (int i = p.a; i < p.b; i++) d |= bit(c[i]);
      if (ask(M, a, b, o | d, nullptr)) { o |= d; continue; }
      if (p.b - p.a > 1) { int h = (p.a + p.b) / 2; todo.push_back({h, p.b}); todo.push_back({p.a, h}); }
    }
    yes.push_back(world & ~o); return true;
  }
  B keep = O & met;                                       // the rim alone gives the same reachable region
  for (B left = keep; left;) {
    int k = __builtin_ctzll(left); left &= left - 1; B m = 0;
    if (!ask(M, a, b, keep & ~bit(k), &m)) { keep &= m; left &= keep; }
  }
  no.push_back(keep); return false;
}

// Can t leave after at most k relocations of others? s: all occupied cells, t included.
static bool within(Model& M, int t, B s, int k) {
  if (can(M, t, OUT, s)) return true;
  if (!k) return false;
  auto clear = [&](auto&& self, B u, int j) -> bool {     // would it leave if j others were gone altogether?
    if (can(M, t, OUT, u)) return true;
    if (!j) return false;
    B must = u & ~bit(t); for (B b : M.no[t][OUT]) if ((b & u) == b) { must = b; break; }
    EACH(o, must) if (self(self, u & ~bit(o), j - 1)) return true;
    return false;
  };
  if (!clear(clear, s, k)) return false;
  if (M.gone) {                                           // docs/removal.md: others that can be reached go, one after the other
    B must = s & ~bit(t); if (k == 1) for (B b : M.no[t][OUT]) if ((b & s) == b) { must = b; break; }      // the last one has to be in the way
    EACH(o, must) if (can(M, o, OUT, s) && within(M, t, s & ~bit(o), k - 1)) return true;
    return false;
  }
  EACH(o, s & ~bit(t)) {
    if (k == 1 && !can(M, t, OUT, s & ~bit(o))) continue;
    EACH(c, ALL & ~s) {
      B n = (s & ~bit(o)) | bit(c);
      if (k == 1) { if (can(M, t, OUT, n) && can(M, o, c, s)) return true; }
      else if (can(M, o, c, s) && within(M, t, n, k - 1)) return true;
    }
  }
  return false;
}
static B stuck(Model& M, B s) { for (bool go = true; go;) { go = false; EACH(t, s) if (can(M, t, OUT, s)) { s &= ~bit(t); go = true; } } return s; }
static bool fails(Model& M, int t, B s, int k) { return t < 0 ? stuck(M, s) != 0 : !within(M, t, s, k); }

extern "C" {
Model* cover_model() { return new Model; }
void cover_drop(Model* m) { delete m; }
void cover_table(Model* m, int nx, int ny, int nf, const int32_t* first, const uint8_t* step, const B* mask, const B* place, const uint8_t* goal, const int32_t* at) {
  Table t; int n = nx * ny; t.nx = nx; t.ny = ny; t.nf = nf; t.first.assign(first, first + n + 1); t.step.assign(step, step + first[n]); t.mask.assign(mask, mask + first[n]);
  t.place.assign(place, place + n); t.goal.assign(goal, goal + n); t.any.assign(n, 0); memcpy(t.at, at, sizeof t.at);
  for (int p = 0; p < n; p++) for (int k = first[p]; k < first[p + 1]; k++) t.any[p] |= (Q)1 << step[k];
  m->t.push_back(std::move(t));
}
void cover_spot(Model* m, const B* spot) { memcpy(m->t.back().spot, spot, sizeof m->t.back().spot); }
void cover_ways(Model* m, int a, int b, const B* u, int n) { m->listed = true; for (int i = 0; i < n; i++) m->way[a][b].push_back(u[i] & ~bit(a)); }
void cover_outer(Model* m, int (*f)(void*, int, int, B, B*), void* with) { m->outer = f; m->with = with; }
void cover_gone(Model* m, int on) { m->gone = on; }
int cover_can(Model* m, int a, int b, B O) { return can(*m, a, b, O); }
int cover_ask(Model* m, int a, int b, B O) { return ask(*m, a, b, O & ~bit(a), nullptr); }
int cover_within(Model* m, int t, B s, int k) { return within(*m, t, s, k); }
B cover_stuck(Model* m, B s) { return stuck(*m, s); }
void cover_learn(Model* m, int a, int b, B c, int yes) { (yes ? m->yes : m->no)[a][b].push_back(c); }
int cover_list(Model* m, int a, int b, int yes, B* out, int cap) { auto& v = (yes ? m->yes : m->no)[a][b]; for (int i = 0; i < (int)v.size() && i < cap; i++) out[i] = v[i]; return v.size(); }
void cover_stats(Model* m, int64_t* s, double* spent) { s[0] = m->asked; s[1] = m->floods; s[2] = m->hits; *spent = m->spent; }

// A smallest part of s, t included, for which t still fails (t < 0: that cannot be unloaded). 0 if s is fine. order: cells to drop first
B cover_conflict(Model* m, int t, B s, int k, const int32_t* order) {
  if (!fails(*m, t, s, k)) return 0;
  if (t < 0) s = stuck(*m, s);
  int c[N], n = 0; for (int i = 0; i < N; i++) if (s >> order[i] & 1 && order[i] != t) c[n++] = order[i];
  struct Part { int a, b; }; std::vector<Part> todo{{0, n}};
  while (!todo.empty()) {
    Part p = todo.back(); todo.pop_back(); if (p.a >= p.b) continue;
    B d = 0; for (int i = p.a; i < p.b; i++) d |= bit(c[i]);
    if ((d & s) == 0) continue;
    if (fails(*m, t, s & ~d, k)) { s &= ~d; continue; }
    if (p.b - p.a > 1) { int h = (p.a + p.b) / 2; todo.push_back({h, p.b}); todo.push_back({p.a, h}); }
  }
  return s;
}
}

// A set of n cells that contains none of the given conflicts, or none (0). Depth first; disjoint conflicts bound the size, the smallest is branched on.
struct Master {
  std::vector<B> c; std::vector<int> name; int n; std::vector<int32_t>* log = nullptr; int64_t nodes = 0, most;      // log: the finished search, see sim/proof.py
  bool stop = false; double until; uint64_t z;
  int rnd(int k) { z ^= z << 13; z ^= z >> 7; z ^= z << 17; return (z >> 11) % k; }
  void note(std::initializer_list<int32_t> x) { if (log) log->insert(log->end(), x); }
  B run(B s, B open, const std::vector<int>& live0) {
    if (stop || (most && nodes >= most) || (!(++nodes & 1023) && now() > until)) { stop = true; return 0; }
    std::vector<int> live; std::vector<B> part;
    for (bool again = true; again;) {                     // conflicts that can still be completed, by what is missing
      again = false; live.clear();
      for (int i : live0) { B x = c[i]; if (x & ~(s | open)) continue; B r = x & open; if (!r) { note({3, name[i]}); return 0; } if (!(r & (r - 1))) { open &= ~r; again = true; note({1, name[i]}); } live.push_back(i); }
    }
    int slack = count(s | open) - n; if (slack < 0) { note({0}); return 0; }
    if (live.empty()) return s | open;                    // everything open may stay; the caller cuts it to n
    std::vector<std::pair<int, int>> by; for (int i : live) by.push_back({count(c[i] & open) * 64 + rnd(64), i});
    std::sort(by.begin(), by.end());
    B used = 0; std::vector<int32_t> packed; for (auto& p : by) { B r = c[p.second] & open; if (!(r & used)) { used |= r; packed.push_back(name[p.second]); if ((int)packed.size() > slack) { note({2, (int32_t)packed.size()}); if (log) log->insert(log->end(), packed.begin(), packed.end()); return 0; } } }
    B r = c[by[0].second] & open, in = 0; int v[N], m = 0; EACH(k, r) v[m++] = k;
    int uses[N] = {0}; for (int i : live) EACH(k, c[i] & r) uses[k]++;
    std::sort(v, v + m, [&](int a, int b) { return uses[a] > uses[b]; });
    note({4, name[by[0].second], m}); for (int i = 0; i < m; i++) note({v[i]});
    for (int i = 0; i < m; i++) { B x = run(s | in, open & ~in & ~bit(v[i]), live); if (x || stop) return x; in |= bit(v[i]); }
    return 0;
  }
};
static B master(const B* conflicts, int nc, int n, B among, uint64_t seed, double seconds, int64_t most, int64_t* nodes, std::vector<int32_t>* log) {
  Master m; m.n = n; m.most = most; m.until = now() + seconds; m.z = seed * 0x9E3779B97F4A7C15ull + 1; m.log = log;
  m.name.resize(nc); for (int i = 0; i < nc; i++) m.name[i] = i;
  std::stable_sort(m.name.begin(), m.name.end(), [&](int a, int b) { return count(conflicts[a]) < count(conflicts[b]); });
  for (int i : m.name) m.c.push_back(conflicts[i]);
  std::vector<int> all(nc); for (int i = 0; i < nc; i++) all[i] = i;
  B r = m.run(0, among, all); *nodes = m.stop ? -m.nodes : m.nodes; return r;
}
extern "C" B cover_master(const B* conflicts, int nc, int n, B among, uint64_t seed, double seconds, int64_t most, int64_t* nodes) { return master(conflicts, nc, n, among, seed, seconds, most, nodes, nullptr); }
// The same with the finished search written out: length of the log, -1 if there is a set, -2 if stopped, -3 if `out` is too small.
extern "C" int64_t cover_tree(const B* conflicts, int nc, int n, uint64_t seed, double seconds, int32_t* out, int64_t cap) {
  std::vector<int32_t> log; int64_t nodes; B r = master(conflicts, nc, n, ALL, seed, seconds, 0, &nodes, &log);
  if (r) return -1;
  if (nodes < 0) return -2;
  if ((int64_t)log.size() > cap) return -3;
  memcpy(out, log.data(), log.size() * sizeof *out); return log.size();
}
