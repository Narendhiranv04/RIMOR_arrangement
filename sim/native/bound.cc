// Largest set of cells that can be stocked so that every item leaves within K relocations, and every such set of a given size.
// Works on the complete route lists of sim.routes or sim.mixed for one item class. See docs/minimax_formulation.md for the proofs used here:
//   certificate  a plan for t needs some cells empty. It stays valid until an item is put on one of them, so t is not planned again before that.
//   conflict     a smallest set of items that already keeps t from leaving within K. No feasible layout contains it. Learned, shared by all threads.
//   tail bound   feasible layouts are closed under removing items, so a layout holds at most best(tail) items in any tail of the cell order.
// Every use is behind a switch, so that its worth can be measured. All of them give the same answer (checks/test_bound.py).
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <memory>
#include <thread>
#include <vector>
typedef uint64_t B;
static const int N = 36;
static const B ALL = (1ull << N) - 1;
static const int KMAX = 4;                             // most relocations supported. Counters and buffers are sized by it; every entry point refuses more
static inline bool usable(int k) { return k >= 0 && k <= KMAX; }
static inline B bit(int k) { return 1ull << k; }
static inline int count(B s) { return __builtin_popcountll(s); }
#define EACH(k, s) for (B k##_ = (s), k = 0; k##_ && (k = __builtin_ctzll(k##_), true); k##_ &= k##_ - 1)

struct Model {
  std::vector<B> way[N][N + 1]; const uint64_t id;      // id: never used twice, so a cache cannot mistake a new model at an old address for the old one
  Model() : id(next()) {}
  static uint64_t next() { static std::atomic<uint64_t> n{0}; return ++n; }
};                                                      // [from][to, or N for out]: smallest sets of cells that must be empty
struct Mv { int o, c; B p; };

// The moves that are possible with the cells in s occupied. Shared by all targets and remembered per thread.
struct Moves {
  static const int SIZE = 1 << 12;
  std::vector<B> key; std::vector<std::vector<Mv>> val;
  Moves() : key(SIZE, ~0ull), val(SIZE) {}
  const std::vector<Mv>& at(const Model& m, B s) {
    size_t h = (s * 0x9E3779B97F4A7C15ull) >> 52;
    if (key[h] == s) return val[h];
    key[h] = s; auto& v = val[h]; v.clear();
    EACH(o, s) EACH(c, ALL & ~s) for (B p : m.way[o][c]) if (!(p & s & ~bit(o))) { v.push_back({(int)o, (int)c, p}); break; }
    return v;
  }
};

struct Judge {
  const Model& m; Moves moves[KMAX]; int64_t calls[KMAX + 1] = {0};
  Judge(const Model& m) : m(m) {}

  // Can t leave within k relocations of other items? need: cells whose emptiness the found plan relies on.
  bool within(int t, B s, int k, B* need, int depth = 0) {
    calls[k]++;
    const B r = s & ~bit(t); const auto& out = m.way[t][N]; int few = 99;
    for (B u : out) { int n = count(u & r); if (!n) { *need = u; return true; } few = std::min(few, n); }
    if (few > k) return false;                          // k moves clear at most k items
    if (k == 1) {
      for (B u : out) {
        B in = u & r;
        if (in & (in - 1)) continue;
        int o = __builtin_ctzll(in);
        EACH(c, ALL & ~s & ~u) for (B p : m.way[o][c]) if (!(p & s & ~bit(o))) { *need = p | (u & ~in); return true; }
      }
      return false;
    }
    const std::vector<Mv>& all = moves[depth].at(m, s);
    if (k == 2) {
      for (B u : out) {
        if (count(u & r) > 2) continue;
        for (auto& f : all) {
          if (f.o == t) continue;
          B s1 = (s & ~bit(f.o)) | bit(f.c), left = u & s1 & ~bit(t);
          if (!left) { *need = f.p | (u & ~bit(f.o)); return true; }      // one move was enough
          if (left & (left - 1)) continue;
          int o = __builtin_ctzll(left);
          EACH(c, ALL & ~s1 & ~u) for (B p : m.way[o][c]) if (!(p & s1 & ~bit(o))) {
            *need = f.p | (p & ~bit(f.o)) | (u & ~bit(f.o) & ~(o == f.c ? 0 : bit(o)));
            return true;
          }
        }
      }
      return false;
    }
    for (int pass = 0; pass < 2; pass++) for (size_t i = 0; i < all.size(); i++) {      // items on a way out first
      Mv f = all[i];
      if (f.o == t) continue;
      bool on = false;
      for (B u : out) if (u >> f.o & 1 && count(u & r) <= k) { on = true; break; }
      if (on != !pass) continue;
      if (within(t, (s & ~bit(f.o)) | bit(f.c), k - 1, need, depth + 1)) { *need = f.p | (*need & ~bit(f.o)); return true; }
    }
    return false;
  }
  B stuck(B s) {                                        // what is left when every item that can leave has left
    for (bool go = true; go;) { go = false; EACH(t, s) for (B u : m.way[t][N]) if (!(u & s & ~bit(t))) { s &= ~bit(t); go = true; break; } }
    return s;
  }
};

struct Store {                                          // learned conflicts, listed under each of their cells. Append only, read without a lock.
  static const int CHUNK = 4096, PARTS = 256;            // memory is taken in pieces as it is needed and never moves
  std::atomic<B*> part[N][PARTS]; std::atomic<int> len[N]; std::mutex lock; std::atomic<int64_t> total{0};
  Store() { for (int k = 0; k < N; k++) { len[k] = 0; for (auto& p : part[k]) p = nullptr; } }
  ~Store() { for (auto& r : part) for (auto& p : r) delete[] p.load(); }
  Store(const Store&) = delete;
  B at(int k, int i) const { return part[k][i / CHUNK].load(std::memory_order_acquire)[i % CHUNK]; }
  void add(B c) {
    std::lock_guard<std::mutex> g(lock);
    int k0 = __builtin_ctzll(c);
    for (int i = len[k0] - 1, e = std::max(0, i - 20000); i >= e; i--) if ((at(k0, i) & c) == at(k0, i)) return;
    EACH(k, c) if (len[k] < CHUNK * PARTS) {
      int i = len[k]; auto& p = part[k][i / CHUNK];
      if (!p) p = new B[CHUNK];
      p.load()[i % CHUNK] = c; len[k] = i + 1;
    }
    total++;
  }
};

struct Search {
  const Model& m; const int k; int n; const int* order; const int len; int cap; const bool load, cert, learn; const int* tail;     // tail[i]: most items in order[i..], or 0 if unused
  Store& store; int64_t most;                            // conflicts kept at most
  std::atomic<int64_t> nodes{0}, asked{0}, planned{0}, pruned{0}, bounded{0}, found{0}, calls{0}; std::atomic<int> best{0}; std::atomic<bool> stop{false};
  std::mutex lock; std::vector<B> out; double until;
  struct State { B s, cand; int size, from; B need[N]; };

  bool fails(Judge& j, int t, B s) { B x; return !j.within(t, s, k, &x); }
  void blame(Judge& j, int t, B s) {                    // drop items while t still fails; t < 0: the set cannot be unloaded
    if (t < 0) { s = j.stuck(s); EACH(o, s) if (j.stuck(s & ~bit(o))) s = j.stuck(s & ~bit(o)); store.add(s); return; }
    B keep = s;
    EACH(o, s & ~bit(t)) if (fails(j, t, keep & ~bit(o))) keep &= ~bit(o);
    store.add(keep);
  }
  bool add(Judge& j, State& a, int u) {                 // put an item at u; false if some item is then out of reach
    a.s |= bit(u); a.size++; asked++;
    B x;
    planned++;
    if (!j.within(u, a.s, k, &a.need[u])) { if (learn && store.total < most) blame(j, u, a.s); return false; }
    EACH(t, a.s & ~bit(u)) if (!cert || a.need[t] >> u & 1) {
      planned++;
      if (!j.within(t, a.s, k, &x)) { if (learn && store.total < most) blame(j, t, a.s); return false; }
      a.need[t] = x;
    }
    if (load && j.stuck(a.s)) { if (learn && store.total < most) blame(j, -1, a.s); return false; }
    return true;
  }
  void units(State& a, int u) {                         // candidates that would complete a conflict with the item just put at u
    int e = store.len[u];
    for (int i = 0; i < e; i++) { B left = store.at(u, i) & ~a.s; if (!(left & (left - 1))) if (left & a.cand) { a.cand &= ~left; pruned++; } }
  }
  int bound(const State& a, B cand) {
    int b = count(cand);
    if (tail) { int i = a.from; while (i < len && !(cand >> order[i] & 1)) i++; b = std::min(b, i < len ? tail[i] : 0); }
    return a.size + b;
  }
  void narrow(Judge& j, State& a) {                     // keep the cells that can still take an item
    State b;
    EACH(v, a.cand) {
      if (!(a.cand >> v & 1)) continue;
      if (learn) {
        int e = store.len[v]; bool hit = false;
        if (a.size < 2 || e < 256) for (int i = 0; i < e && !hit; i++) hit = !(store.at(v, i) & ~a.s & ~bit(v));
        if (hit) { a.cand &= ~bit(v); pruned++; continue; }
      }
      b = a;
      if (!add(j, b, v)) { a.cand &= ~bit(v); if (bound(a, a.cand) < n) { bounded++; return; } }
    }
  }
  void leaf(const State& a) {
    int b = best; while (a.size > b && !best.compare_exchange_weak(b, a.size)) {}
    if (a.size < n) return;
    found++;
    std::lock_guard<std::mutex> g(lock);
    if ((int)out.size() < cap) out.push_back(a.s);
    if ((int)out.size() >= cap) stop = true;
  }
  static double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
  bool child(Judge& j, State& a, int i, State& b) {     // take order[i]; false if that cannot reach n items
    int u = order[i];
    a.cand &= ~bit(u);
    b = a; b.from = i + 1;
    if (!add(j, b, u)) return false;
    if (learn) units(b, u);
    if (bound(b, b.cand) < n) { bounded++; return false; }
    narrow(j, b);
    return bound(b, b.cand) >= n;
  }
  void run(Judge& j, State a) {
    if (stop) return;
    if (!(nodes++ & 1023) && now() > until) { stop = true; return; }
    leaf(a);
    if (a.size == n) return;
    for (int i = a.from; i < len && !stop; i++) {
      if (!(a.cand >> order[i] & 1)) continue;
      a.from = i;
      if (bound(a, a.cand) < n) { bounded++; return; }
      State b;
      if (child(j, a, i, b)) run(j, b);
    }
  }
};

extern "C" {
Model* bound_model(const int* from, const int* to, const B* need, int n) {
  Model* m = new Model;
  for (int i = 0; i < n; i++) m->way[from[i]][to[i]].push_back(need[i]);
  for (auto& r : m->way) for (auto& v : r) std::sort(v.begin(), v.end(), [](B a, B b) { return count(a) < count(b); });
  return m;
}
void bound_drop(Model* m) { delete m; }
Store* bound_store() { return new Store; }
void bound_store_drop(Store* s) { delete s; }
int64_t bound_conflicts(Store* s) { return s->total; }
int bound_list(Store* s, B* out, int cap) {             // every conflict once
  int n = 0;
  for (int k = 0; k < N; k++) for (int i = 0; i < s->len[k] && n < cap; i++) if (__builtin_ctzll(s->at(k, i)) == k) out[n++] = s->at(k, i);
  return n;
}
void bound_learn(Store* s, B c) { s->add(c); }

// Fewest relocations by item, or k + 1. Returns what cannot be unloaded.
B bound_all(Model* m, B s, int k, int* need) {
  static thread_local std::unique_ptr<Judge> j; static thread_local uint64_t of = 0;
  if (!usable(k)) { for (int t = 0; t < N; t++) need[t] = -2; return ~0ull; }
  if (of != m->id) { j.reset(new Judge(*m)); of = m->id; }
  B x;
  for (int t = 0; t < N; t++) { need[t] = -1; if (s >> t & 1) { int i = 0; while (i <= k && !j->within(t, s, i, &x)) i++; need[t] = i; } }
  return j->stuck(s);
}

// All feasible sets of n cells inside `among` that contain `with` (order[] lists `among`). flags: 1 certificates, 2 conflicts, 4 loadable.
// tail: most items in order[i..] or null. stats: nodes, candidates tested, targets planned, candidates cut by a conflict, cut by a bound, found, largest, pieces, pieces done, inner states
int bound_search(Model* m, Store* store, int k, int n, const int* order, int len, int flags, const int* tail, int first, int threads, int cap, double seconds, int64_t most,
                 int64_t* stats, B* layouts) {
  if (!usable(k)) return -2;
  Search q{*m, k, n, order, len, cap, (flags & 4) != 0, (flags & 1) != 0, (flags & 2) != 0, tail, *store, most};
  q.until = Search::now() + seconds;
  std::vector<Search::State> level, next;
  { Judge j(*m); Search::State a{}; for (int i = 0; i < len; i++) a.cand |= bit(order[i]);
    if (first) { Search::State b; if (q.child(j, a, 0, b)) level.push_back(b); }         // the first cell must hold an item
    else level.push_back(a);
    q.nodes++;
    while (!level.empty() && level.size() < (size_t)threads * 40 && !q.stop) {              // open the tree until there is work for everyone
      next.clear();
      bool grew = false;
      for (auto& p : level) {
        q.leaf(p);
        if (p.size == n) continue;
        auto a = p; grew = true;
        for (int i = a.from; i < len; i++) if (a.cand >> order[i] & 1) {
          a.from = i;
          if (q.bound(a, a.cand) < n) break;
          Search::State b;
          if (q.child(j, a, i, b)) next.push_back(b);
        }
      }
      q.nodes += next.size();
      level.swap(next);
      if (!grew) break;
      if (Search::now() > q.until) q.stop = true;
    }
    for (auto c : j.calls) q.calls += c;
  }
  std::atomic<size_t> at{0}; std::atomic<int64_t> done{0};
  std::vector<std::thread> pool;
  for (int w = 0; w < threads; w++) pool.emplace_back([&] {
    Judge j(*m);
    for (size_t i; !q.stop && (i = at++) < level.size();) { q.run(j, level[i]); if (!q.stop) done++; }
    for (auto c : j.calls) q.calls += c;
  });
  for (auto& t : pool) t.join();
  int64_t v[10] = {q.nodes, q.asked, q.planned, q.pruned, q.bounded, q.found, q.best, (int64_t)level.size(), done, q.calls};
  memcpy(stats, v, sizeof v);
  for (size_t i = 0; i < q.out.size(); i++) layouts[i] = q.out[i];
  return !q.stop;
}
}

// Local search with the exact retrieval test as score: (items that cannot be unloaded, items over k, total relocations, k + 1 for those over k).
// Moves one item to an empty cell, equal scores accepted, simulated annealing on the weighted sum with temperature falling from hot to cold.
extern "C" int bound_climb(Model* m, B* layout, int k, int64_t evals, uint64_t seed, double hot, double cold, int enough, double seconds, int64_t* used, int* score) {
  if (!usable(k)) return -2;
  Judge j(*m); B s = *layout, x; uint64_t z = seed * 0x9E3779B97F4A7C15ull + 1;
  auto rnd = [&](int n) { z ^= z << 13; z ^= z >> 7; z ^= z << 17; return (int)((z >> 11) % n); };
  auto pick = [&](B c) { for (int i = rnd(count(c)); i--;) c &= c - 1; return (int)__builtin_ctzll(c); };
  struct Sc { int left, over, sum; double e() const { return 30.0 * left + 8.0 * over + sum; } };
  auto value = [&](B s) { Sc v{count(j.stuck(s)), 0, 0}; EACH(t, s) { int i = 0; while (i <= k && !j.within(t, s, i, &x)) i++; v.over += i > k; v.sum += i; } return v; };
  Sc now = value(s), top = now; B best = s; int64_t n = 1; double t0 = Search::now();
  auto better = [](const Sc& a, const Sc& b) { return a.left != b.left ? a.left < b.left : a.over != b.over ? a.over < b.over : a.sum < b.sum; };
  for (; n < evals && !(enough && !top.left && !top.over); n++) {
    if (!(n & 63) && Search::now() - t0 > seconds) break;
    double T = hot * pow(cold / hot, (double)n / evals);
    B to = (s & ~bit(pick(s))) | bit(pick(ALL & ~s));
    Sc v = value(to); double d = v.e() - now.e();
    if (d <= 0 || rnd(1 << 30) < exp(-d / T) * (1 << 30)) { s = to; now = v; if (better(v, top)) { top = v; best = s; } }
  }
  *layout = best; *used = n; score[0] = top.left; score[1] = top.over; score[2] = top.sum;
  return !top.left && !top.over;
}

// The same question by conflicts instead of cells. A node holds cells that are in (s) and cells still open (c); slack = |s| + |c| - n open cells may be dropped.
// While s and all open cells together fail, a smallest part of the open cells that already fails (with s) is taken out: at least one of them must be dropped.
// These parts are disjoint, so more of them than slack closes the node. Otherwise the smallest part is branched on: drop its first cell, or keep that and
// drop the second, and so on. Parts not touched by a branch are handed down. If s and all open cells pass, every n-subset around s passes as well.
struct Core {
  const Model& m; const int k, n; const bool load, hand, pack; int tries; int cap;
  std::atomic<int64_t> nodes{0}, cores{0}, bounded{0}, found{0}, calls{0}, given{0}; std::atomic<bool> stop{false};
  std::mutex lock; std::vector<B> out; double until; std::atomic<int64_t> done{0};
  struct State { B s, c; std::vector<B> parts; };
  int memory = 0;                                       // conflicts each thread keeps for later nodes (minimal over s as well)
  struct Book { std::vector<B> set; std::vector<uint32_t> use; size_t next = 0; };
  static Book& book() { static thread_local Book b; return b; }
  // The smallest open part of a kept conflict that lies inside s + open, or ~0.
  B recall(B s, B open) {
    Book& b = book(); B top = ~0ull; int best = 99; size_t at = 0;
    for (size_t i = 0; i < b.set.size(); i++) if (!(b.set[i] & ~(s | open))) { int n = count(b.set[i] & open); if (n < best) { best = n; top = b.set[i] & open; at = i; if (n < 2) break; } }
    if (top != ~0ull) { given++; if (at) { std::swap(b.set[at], b.set[at / 2]); } }
    return top;
  }
  void keep(Judge& j, int t, B s, B part) {             // drop what is not needed from s too, then remember the conflict
    B full = s | part;
    EACH(o, s & ~(t >= 0 ? bit(t) : 0)) if (fails(j, t, full & ~bit(o))) full &= ~bit(o);
    Book& b = book();
    if ((int)b.set.size() < memory) b.set.push_back(full); else { size_t h = memory / 2; b.set[h + b.next++ % (memory - h)] = full; }     // the front half is earned by use
  }

  bool fails(Judge& j, int t, B u) { B x; return t < 0 ? j.stuck(u) != 0 : !j.within(t, u, k, &x); }
  B shrink(Judge& j, int t, B s, B open) {              // a smallest part of `open` with which s still fails for t (t itself stays if it is open)
    B keep = open, must = t >= 0 ? open & bit(t) : 0;
    int cells[N], len = 0; EACH(o, open & ~must) cells[len++] = o;
    struct Part { int a, b; }; std::vector<Part> todo{{0, len}};
    while (!todo.empty()) {                             // drop in halves
      Part p = todo.back(); todo.pop_back();
      if (p.a >= p.b) continue;
      B d = 0; for (int i = p.a; i < p.b; i++) d |= bit(cells[i]);
      if (fails(j, t, s | (keep & ~d))) { keep &= ~d; continue; }
      if (p.b - p.a > 1) { int h = (p.a + p.b) / 2; todo.push_back({h, p.b}); todo.push_back({p.a, h}); }
    }
    return keep;
  }
  // A part of `open` that cannot all join s, or ~0 if everything can. Of the first `tries` failing targets the one with the smallest part.
  B conflict(Judge& j, B s, B open, int& hint) {
    B u = s | open, top = ~0ull; int left = tries;
    if (memory && (top = recall(s, open)) != ~0ull) return top;
    for (int pass = 0; pass < 2 && left; pass++) EACH(t, u) {
      if (!pass != ((int)t == hint)) continue;
      if (!fails(j, t, u)) continue;
      B p = shrink(j, t, s, open); cores++;
      if (memory) keep(j, t, s, p);
      if (top == ~0ull || count(p) < count(top)) top = p, hint = t;
      if (!--left || count(top) <= 1) return top;
    }
    if (top == ~0ull && load && j.stuck(u)) { top = shrink(j, -1, s, open); cores++; }
    return top;
  }
  void emit(B s, B c) {                                 // every n-subset of s + c that contains s
    if (count(s) == n || !c) { if (count(s) == n) { found++; std::lock_guard<std::mutex> g(lock); if ((int)out.size() < cap) out.push_back(s); if ((int)out.size() >= cap) stop = true; } return; }
    if (stop || count(s | c) < n) return;
    B b = c & -c; emit(s | b, c & ~b); emit(s, c & ~b);
  }
  void expand(Judge& j, State a, std::vector<State>& kids) {
    nodes++;
    int hint = -1; B rest;
    if (!hand) a.parts.clear();
    for (;;) {
      if (count(a.s | a.c) < n) return;
      if ((int)a.parts.size() > count(a.s | a.c) - n) { bounded++; return; }
      rest = a.c; for (B p : a.parts) rest &= ~p;
      B p = conflict(j, a.s, rest, hint);
      if (p == ~0ull) break;
      if (!p) return;                                   // s fails by itself
      if (!(p & (p - 1))) { a.c &= ~p; continue; }      // a single cell: it cannot join
      a.parts.push_back(p);
      if (!pack) break;
    }
    if (a.parts.empty()) { emit(a.s, a.c); return; }
    size_t w = 0; for (size_t i = 1; i < a.parts.size(); i++) if (count(a.parts[i]) < count(a.parts[w])) w = i;
    B p = a.parts[w]; a.parts.erase(a.parts.begin() + w);
    size_t from = kids.size(); B in = 0;
    EACH(v, p) { kids.push_back({a.s | in, a.c & ~in & ~bit(v), a.parts}); in |= bit(v); }
    std::reverse(kids.begin() + from, kids.end());      // the last child is taken first
  }
  void run(Judge& j, State a) {
    std::vector<State> todo{std::move(a)};
    int64_t q = 0;
    while (!todo.empty() && !stop) {
      if (!(++q & 255) && Search::now() > until) { stop = true; return; }
      State b = std::move(todo.back()); todo.pop_back();
      expand(j, std::move(b), todo);
    }
  }
};

// All sets of n cells of `among` that contain `with` and are feasible, up to cap. flags: 4 loadable, 8 hand parts down, 16 pack disjoint parts.
extern "C" int bound_cores(Model* m, int k, int n, B with, B among, int flags, int tries, int memory, int threads, int cap, double seconds, int64_t* stats, B* layouts) {
  if (!usable(k)) return -2;
  Core q{*m, k, n, (flags & 4) != 0, (flags & 8) != 0, (flags & 16) != 0, tries, cap};
  q.until = Search::now() + seconds; q.memory = memory;
  Core::book() = {};
  std::vector<Core::State> level{{with, among & ~with, {}}}, next;
  { Judge j(*m);
    while (!level.empty() && level.size() < (size_t)threads * 60 && !q.stop) {
      next.clear(); for (auto& a : level) q.expand(j, a, next); level.swap(next);
      if (Search::now() > q.until) q.stop = true;
    }
    for (auto c : j.calls) q.calls += c; }
  std::atomic<size_t> at{0}; std::vector<std::thread> pool;
  for (int w = 0; w < threads; w++) pool.emplace_back([&] {
    Judge j(*m);
    for (size_t i; !q.stop && (i = at++) < level.size();) { q.run(j, level[i]); if (!q.stop) q.done++; }
    for (auto c : j.calls) q.calls += c;
  });
  for (auto& t : pool) t.join();
  int64_t v[8] = {q.nodes, q.cores, q.bounded, q.found, (int64_t)level.size(), q.done, q.calls, q.given};
  memcpy(stats, v, sizeof v);
  for (size_t i = 0; i < q.out.size(); i++) layouts[i] = q.out[i];
  return !q.stop;
}
