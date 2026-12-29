// Arrangements of items of several classes: local search, and the exact choice of which item class goes where on a given set of cells.
// Built on the retrieval test of mixed.cc. ANY is a stand-in for an item whose class is not decided yet: it blocks as little as the thinnest class
// and may use the ways of every class. Replacing ANY by a class never makes a request easier, so what fails with ANY fails for every completion.
#include "mixed.cc"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <thread>

static const int ANY = 90, NK = 15;                    // ANY has width class 0 (90 % 3). NK: item classes at most. The restricted classes of sim.direct are not used here
static double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

// Local search from `at`: swap two items of different classes, or put an item in an empty cell. free = 0: only swaps. free = 2: only moves to empty cells.
// free = 3: a new random arrangement every time (random search).
extern "C" int joint_climb(Model* m, int* at, int k, int64_t evals, uint64_t seed, double hot, double cold, int free, int enough, double seconds, int64_t* used, int* score) {
  if (!usable(k)) return -2;
  uint64_t z = seed * 0x9E3779B97F4A7C15ull + 1; int64_t tests = 0; Step p[8];
  auto rnd = [&](int n) { z ^= z << 13; z ^= z >> 7; z ^= z << 17; return (int)((z >> 11) % n); };
  auto pick = [&](uint64_t c) { for (int i = rnd(__builtin_popcountll(c)); i--;) c &= c - 1; return (int)__builtin_ctzll(c); };
  struct Sc { int left, over, sum; double e() const { return 30.0 * left + 8.0 * over + sum; } };
  auto value = [&](State s) {
    Sc v{0, 0, 0};
    EACH(t, cells(s.o)) { int i = 0; while (i <= k && !within(*m, s, t, i, p, tests)) i++; v.over += i > k; v.sum += i; }
    for (bool go = true; go;) { go = false; EACH(c, cells(s.o)) if (open(*m, s, c, OUT)) { s.o &= ~code(2, c); s.at[c] = -1; go = true; } }
    v.left = __builtin_popcountll(cells(s.o));
    return v;
  };
  auto less = [](const Sc& a, const Sc& b) { return a.left != b.left ? a.left < b.left : a.over != b.over ? a.over < b.over : a.sum < b.sum; };
  State s = state(at), best = s; Sc cur = value(s), top = cur; int64_t n = 1; double t0 = now();
  bool several = false; EACH(a, cells(s.o)) if (s.at[a] != s.at[__builtin_ctzll(cells(s.o))]) several = true;
  for (; n < evals && !(enough && !top.left && !top.over); n++) {
    if (!(n & 15) && now() - t0 > seconds) break;
    double T = hot * pow(cold / hot, (double)n / evals);
    uint64_t full = cells(s.o); State to;
    int a = pick(full);
    if (free == 3) {
      int32_t x[N]; uint64_t room = ALL; for (int c = 0; c < N; c++) x[c] = -1;
      EACH(c, full) { int b = pick(room); room &= ~(1ull << b); x[b] = s.at[c]; }
      to = state(x);
    } else if (free == 2 || (free && (!several || rnd(2)))) to = moved(s, a, pick(ALL & ~full));
    else {
      uint64_t other = 0; EACH(b, full) if (s.at[b] != s.at[a]) other |= 1ull << b;
      if (!other) continue;
      int b = pick(other); int32_t x[N]; for (int c = 0; c < N; c++) x[c] = s.at[c];
      std::swap(x[a], x[b]); to = state(x);
    }
    Sc v = value(to); double d = v.e() - cur.e();
    if (d <= 0 || rnd(1 << 30) < exp(-d / T) * (1 << 30)) { s = to; cur = v; if (less(v, top)) { top = v; best = s; } }
  }
  for (int c = 0; c < N; c++) at[c] = best.at[c];
  *used = n; score[0] = top.left; score[1] = top.over; score[2] = top.sum;
  return !top.left && !top.over;
}

// Exact assignment. A conflict is a set of (cell, class or ANY) that already fails; it holds for every set of cells and is shared.
struct Clash { uint64_t in; int8_t at[N]; };           // cells it names, and what stands there; ANY: whatever stands there
struct Assign {
  const Model& m; const int k; int64_t nodes = 0, tests = 0, recalled = 0; double until; bool late = false;
  std::vector<Clash> book; size_t next = 0;
  bool bad(const State& s, int t) { Step p[8]; for (int i = 0; i <= k; i++) if (within(m, s, t, i, p, tests)) return false; return true; }
  static bool stuck(const Model& m, State s) {
    for (bool go = true; go;) { go = false; EACH(c, cells(s.o)) if (open(m, s, c, OUT)) { s.o &= ~code(2, c); s.at[c] = -1; go = true; } }
    return s.o != 0;
  }
  static State put(const State& s, int c, int kind) {
    State r = s; r.o &= ~code(2, c); if (kind >= 0) r.o |= code(kind % 3, c); r.at[c] = kind; return r;
  }
  bool known(const State& s) {
    for (size_t i = 0; i < book.size(); i++) {
      const Clash& c = book[i]; if (c.in & ~cells(s.o)) continue;
      bool hit = true; EACH(x, c.in) if (c.at[x] != ANY && c.at[x] != s.at[x]) { hit = false; break; }
      if (hit) { recalled++; if (i) std::swap(book[i], book[i / 2]); return true; }
    }
    return false;
  }
  void learn(State s, int t) {                          // forget cells, then classes, while t still fails
    EACH(c, cells(s.o)) if ((int)c != t) { State r = put(s, c, -1); if (bad(r, t)) s = r; }
    EACH(c, cells(s.o)) if (s.at[c] != ANY) { State r = put(s, c, ANY); if (bad(r, t)) s = r; }
    Clash x; x.in = cells(s.o); memcpy(x.at, s.at, sizeof x.at);
    if (book.size() < 6000) book.push_back(x); else book[3000 + next++ % 3000] = x;
  }
  bool fails(const State& s, int& hint) {
    if (known(s)) return true;
    if (hint >= 0 && s.at[hint] >= 0 && bad(s, hint)) { learn(s, hint); return true; }
    EACH(t, cells(s.o)) if (bad(s, t)) { hint = t; learn(s, t); return true; }
    return stuck(m, s);
  }
  // Give classes to the undecided cells of s, left[] of each class remaining. True if a complete assignment works; it is then in *out.
  bool go(const State& s, int* left, int hint, State* out) {
    nodes++;
    if (now() > until) { late = true; return false; }
    uint64_t open_ = 0; EACH(c, cells(s.o)) if (s.at[c] == ANY) open_ |= 1ull << c;
    if (!open_) { *out = s; return true; }
    int pick = -1, few = 99; uint32_t okay = 0;
    EACH(c, open_) {                                    // the cell with the fewest classes left
      uint32_t ok = 0; int n = 0;
      for (int k = 0; k < NK; k++) if (left[k]) { State r = put(s, c, k); int h = hint; if (!fails(r, h)) ok |= 1u << k, n++; else hint = h; if (late) return false; }
      if (n < few) few = n, pick = c, okay = ok;
      if (!n) return false;
      if (n == 1) break;
    }
    for (int k = NK - 1; k >= 0; k--) if (okay >> k & 1) {
      left[k]--;
      bool r = go(put(s, pick, k), left, hint, out);
      left[k]++;
      if (r || late) return r;
    }
    return false;
  }
};

// For each set of cells: 1 if the classes (count[0..NK-1], as many as the set has cells) can be assigned so that every item leaves within k, 0 if not, -1 if time ran out.
// layout gets the classes by cell of the first success (stop = 1 ends there). stats: sets done, nodes, retrieval tests, conflicts recalled, conflicts kept.
extern "C" int joint_assign(Model* m, const uint64_t* sets, int n, const int* count, int k, int threads, double seconds, int stop, int8_t* verdict, int* layout, int64_t* stats) {
  if (!usable(k)) return -2;
  std::atomic<int> at{0}, found{0}; std::atomic<bool> halt{false}; std::mutex lock; double until = now() + seconds;
  memset(stats, 0, 5 * sizeof *stats);
  std::vector<std::thread> pool;
  for (int w = 0; w < threads; w++) pool.emplace_back([&] {
    Assign a{*m, k}; a.until = until; int64_t done = 0;
    for (int i; !halt && (i = at++) < n;) {
      int32_t x[N]; int left[NK]; memcpy(left, count, sizeof left);
      for (int c = 0; c < N; c++) x[c] = sets[i] >> c & 1 ? ANY : -1;
      State s = state(x), got; int hint = -1;
      bool ok = !a.fails(s, hint) && a.go(s, left, hint, &got);
      verdict[i] = a.late ? -1 : ok; done++;
      if (a.late) break;
      if (ok) { std::lock_guard<std::mutex> g(lock); if (!found++) for (int c = 0; c < N; c++) layout[c] = got.at[c]; if (stop) halt = true; }
    }
    std::lock_guard<std::mutex> g(lock);
    stats[0] += done; stats[1] += a.nodes; stats[2] += a.tests; stats[3] += a.recalled; stats[4] += a.book.size();
  });
  for (auto& t : pool) t.join();
  return found;
}
