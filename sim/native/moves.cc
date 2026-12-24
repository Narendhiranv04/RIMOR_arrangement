// Exhaustive search for layouts whose every item leaves within K moves, on the complete route lists of sim.routes.
// Adding an item never makes another one easier to serve, so a set of cells that fails rules out every larger set.
#include <atomic>
#include <chrono>
#include <ctime>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>
typedef uint64_t B;
static const int N = 36;
static inline B bit(int k) { return 1ull << k; }
#define EACH(k, s) for (B k##_ = (s), k = 0; k##_ && (k = __builtin_ctzll(k##_), true); k##_ &= k##_ - 1)
static const B ALL = (1ull << N) - 1;

struct Model { std::vector<B> way[N][N + 1]; };       // [from][to, or N for out]: smallest sets of cells that must be empty

// A set of empty cells that lets t leave within k moves, all disjoint from s (t in s). Returns false if there is none.
static bool within(const Model& m, int t, B s, int k, B* need, int* used = nullptr) {
  const B r = s & ~bit(t);
  for (B u : m.way[t][N]) if (!(u & r)) { *need = u; if (used) *used = 0; return true; }
  if (k < 1) return false;
  for (B u : m.way[t][N]) {
    B in = u & r;
    if (in & (in - 1)) continue;                      // one move must clear the only item in the way
    int o = __builtin_ctzll(in);
    EACH(c, ALL & ~s & ~u) for (B p : m.way[o][c]) if (!(p & s)) { *need = p | (u & ~in); if (used) *used = 1; return true; }
  }
  if (k < 2) return false;
  // first moves that are possible now
  struct Mv { int o, c; B p; };
  static thread_local std::vector<Mv> first;
  first.clear();
  EACH(o, r) EACH(c, ALL & ~s) for (B p : m.way[o][c]) if (!(p & s)) { first.push_back({(int)o, (int)c, p}); break; }
  for (B u : m.way[t][N]) {
    B in = u & r;
    if (__builtin_popcountll(in) > 2) continue;
    for (auto& f : first) {                           // any first move, also one that only makes room for the second
      B s1 = (s & ~bit(f.o)) | bit(f.c), left = u & s1 & ~bit(t);
      if (!left || (left & (left - 1))) continue;
      int o = __builtin_ctzll(left);                  // may be the same item again, at its new cell
      EACH(c, ALL & ~s1 & ~u) for (B p : m.way[o][c]) if (!(p & s1)) {
        *need = f.p | (p & ~bit(f.o)) | (u & ~bit(f.o) & ~(o == f.c ? 0 : bit(o)));
        if (used) *used = 2;
        return true;
      }
    }
  }
  return false;
}

static B stuck(const Model& m, B s) {                 // what is left when every item that can leave has left
  for (bool go = true; go;) {
    go = false;
    EACH(t, s) for (B u : m.way[t][N]) if (!(u & s & ~bit(t))) { s &= ~bit(t); go = true; break; }
  }
  return s;
}

struct Search {
  const Model& m; int k, n; const int* order; int cap; bool load;
  std::atomic<int64_t> nodes{0}, tests{0}, found{0}; std::atomic<int> best{0}; std::atomic<bool> stop{false};
  std::mutex lock; std::vector<B> out;
  struct State { B s, cand; int size; B need[N]; };

  bool add(State& a, int u) {                         // put an item at u; false if some item is then out of reach
    a.s |= bit(u); a.size++;
    if (!within(m, u, a.s, k, &a.need[u])) return false;
    EACH(t, a.s & ~bit(u)) if (a.need[t] >> u & 1) { tests++; if (!within(m, t, a.s, k, &a.need[t])) return false; }
    return !load || !stuck(m, a.s);
  }
  void narrow(State& a) {                             // keep the cells that can still take an item
    B c = a.cand; State b;
    EACH(v, c) { b = a; if (!add(b, v)) a.cand &= ~bit(v); if (a.size + __builtin_popcountll(a.cand) < n) return; }
  }
  void leaf(const State& a) {
    int b = best; while (a.size > b && !best.compare_exchange_weak(b, a.size)) {}
    if (a.size < n) return;
    found++;
    std::lock_guard<std::mutex> g(lock);
    if ((int)out.size() < cap) out.push_back(a.s); else if (cap > 0) stop = true;
  }
  void run(State a) {
    if (stop) return;
    nodes++;
    leaf(a);
    if (a.size == n) return;
    for (int i = 0; i < N; i++) {
      int u = order[i];
      if (!(a.cand >> u & 1)) continue;
      if (a.size + __builtin_popcountll(a.cand) < n) return;
      a.cand &= ~bit(u);
      State b = a;
      add(b, u);                                      // known to work
      narrow(b);
      if (b.size + __builtin_popcountll(b.cand) >= n) run(b);
    }
  }
};

extern "C" {
Model* model(const int* from, const int* to, const B* need, int n) {
  Model* m = new Model;
  for (int i = 0; i < n; i++) m->way[from[i]][to[i]].push_back(need[i]);
  return m;
}
void drop(Model* m) { delete m; }
int least(Model* m, int t, B s, int k, B* need) { int u = -1; return within(*m, t, s, k, need, &u) ? u : -1; }
B stuck_set(Model* m, B s) { return stuck(*m, s); }

// All layouts of n items (kept up to cap; cap reached = stop). stats: nodes, tests, found, largest seen, finished pieces, pieces.
// The work is split into pieces, fixed by the model, n, order and depth. skip: pieces finished in an earlier run. finished: room for `room` flags.
// Returns 1 if every piece is finished, 0 if stopped, below 0 if the arguments do not fit.
int search(Model* m, int k, int n, const int* order, int load, int threads, int cap, double seconds, int depth, int room, const uint8_t* skip,
           uint8_t* finished, int64_t* stats, B* layouts) {
  if (n < 1 || depth >= n) return -1;                 // a piece may hold at most n - 1 items
  Search q{*m, k, n, order, cap, load != 0};
  std::vector<Search::State> pieces, next;
  Search::State a{}; a.cand = ALL;
  q.narrow(a);
  pieces.push_back(a);
  for (int d = 0; d < depth; d++) {
    next.clear();
    for (auto& p : pieces) {
      if (p.size < d) { next.push_back(p); continue; }
      auto x = p;
      for (int i = 0; i < N; i++) {
        int u = order[i];
        if (!(x.cand >> u & 1)) continue;
        if (x.size + __builtin_popcountll(x.cand) < n) break;
        x.cand &= ~bit(u);
        auto b = x;
        q.add(b, u); q.narrow(b);
        if (b.size + __builtin_popcountll(b.cand) >= n) next.push_back(b);
      }
    }
    pieces.swap(next);
    if ((int)pieces.size() > room) return -2;
  }
  std::atomic<size_t> at{0}; std::atomic<int64_t> done{0};
  auto t0 = time(nullptr);
  std::vector<std::thread> pool;
  std::thread clock([&] { while (!q.stop && done < (int64_t)pieces.size()) { std::this_thread::sleep_for(std::chrono::milliseconds(5)); if (difftime(time(nullptr), t0) > seconds) q.stop = true; } });
  for (int w = 0; w < threads; w++) pool.emplace_back([&] {
    for (size_t i; (i = at++) < pieces.size();) {
      if (!(skip && skip[i])) { if (q.stop) return; q.run(pieces[i]); if (q.stop) return; }
      if (finished) finished[i] = 1;
      done++;
    }
  });
  for (auto& t : pool) t.join();
  bool all = done == (int64_t)pieces.size();
  q.stop = true; clock.join();
  int64_t v[6] = {q.nodes, q.tests, q.found, q.best, done, (int64_t)pieces.size()};
  memcpy(stats, v, sizeof v);
  for (size_t i = 0; i < q.out.size(); i++) layouts[i] = q.out[i];
  return all;
}
}
