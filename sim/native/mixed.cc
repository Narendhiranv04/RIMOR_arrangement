// Fewest relocations for items of different classes, on the route lists of sim.mixed. Nothing is pruned that could matter:
// the only cut is that k moves cannot clear more than k items from a way out.
// Occupied cells are three 36-bit words in one number: any item, at least middle, fat. An item of width class w at cell c
// sets the bits c, c + 36, ... of the first w + 1 words. A route is a set of bits that must be clear.
#include <cstdint>
#include <cstring>
#include <vector>
typedef unsigned __int128 B;
static const int N = 36, OUT = 36;
static const uint64_t ALL = (1ull << N) - 1;
static inline B code(int w, int c) { static const B K[3] = {1, 1 | (B)1 << 36, 1 | (B)1 << 36 | (B)1 << 72}; return K[w] << c; }
static inline uint64_t cells(B x) { return (uint64_t)(x | x >> 36 | x >> 72) & ALL; }
#define EACH(k, s) for (uint64_t k##_ = (s), k = 0; k##_ && (k = __builtin_ctzll(k##_), true); k##_ &= k##_ - 1)

static const int KINDS = 108;                          // 6 item classes, and the same again for each of 17 ways to restrict the approach (sim.direct)
struct Model { std::vector<B> way[KINDS][N][N + 1]; };    // [item class = 3 * height + width (+ 6 * restriction)][from][to, or 36 for out]
struct State { B o; int8_t at[N]; };                  // item class by cell, -1 for empty
struct Step { int8_t from, to; };
static const int KMAX = 7;                             // plans are kept in buffers of 8 moves; every entry point refuses more
static inline bool usable(int k) { return k >= 0 && k <= KMAX; }

static inline State moved(const State& s, int a, int b) {
  State r = s; int k = s.at[a];
  r.o = (s.o & ~code(2, a)) | code(k % 3, b); r.at[b] = k; r.at[a] = -1;
  return r;
}
static bool open(const Model& m, const State& s, int a, int b) {
  const B o = s.o & ~code(2, a);
  for (B u : m.way[s.at[a]][a][b]) if (!(u & o)) return true;
  return false;
}

// Can the item at t leave within k relocations of other items? tests counts the states looked at.
static bool within(const Model& m, const State& s, int t, int k, Step* plan, int64_t& tests) {
  tests++;
  const B o = s.o & ~code(2, t);
  const auto& out = m.way[s.at[t]][t][OUT];
  int few = 99;
  for (B u : out) { int n = __builtin_popcountll(cells(u & o)); if (n < few) few = n; }
  if (!few) return true;
  if (few > k) return false;
  const uint64_t full = cells(s.o), room = ALL & ~full;
  if (k == 1) {
    uint64_t done[N] = {0};
    for (B u : out) {
      uint64_t in = cells(u & o);
      if (in & (in - 1)) continue;
      int a = __builtin_ctzll(in);
      EACH(b, room & ~done[a]) if (!(code(s.at[a] % 3, b) & u)) {
        done[a] |= 1ull << b;                         // the move itself does not depend on the way out
        if (open(m, s, a, b)) { *plan = {(int8_t)a, (int8_t)b}; return true; }
      }
    }
    return false;
  }
  EACH(a, full & ~(1ull << t)) EACH(b, room) if (open(m, s, a, b) && within(m, moved(s, a, b), t, k - 1, plan + 1, tests)) {
    *plan = {(int8_t)a, (int8_t)b};
    return true;
  }
  return false;
}

extern "C" {
Model* mixed_model(const int* k, const int* from, const int* to, const uint64_t* need, int n) {
  Model* m = new Model;
  for (int i = 0; i < n; i++) m->way[k[i]][from[i]][to[i]].push_back((B)need[2 * i + 1] << 64 | need[2 * i]);
  return m;
}
void mixed_drop(Model* m) { delete m; }

static State state(const int* at) {
  State s; s.o = 0;
  for (int c = 0; c < N; c++) { s.at[c] = at[c]; if (at[c] >= 0) s.o |= code(at[c] % 3, c); }
  return s;
}

int mixed_open(Model* m, const int* at, int a, int b) { State s = state(at); return open(*m, s, a, b); }

// Fewest relocations up to k for the item at t, or -1. plan: (from, to) pairs. The answer is the least because k grows.
int mixed_least(Model* m, const int* at, int t, int k, int* plan, int64_t* tests) {
  if (!usable(k)) return -2;
  State s = state(at); Step p[8] = {};
  for (int i = 0; i <= k; i++) if (within(*m, s, t, i, p, *tests)) {
    for (int j = 0; j < i; j++) { plan[2 * j] = p[j].from; plan[2 * j + 1] = p[j].to; }
    return i;
  }
  return -1;
}

// need[c] = fewest relocations for the item at c, k + 1 if more than k, -1 if empty. order gets an unloading order.
// Returns the number of items that cannot be unloaded.
int mixed_all(Model* m, const int* at, int k, int* need, int* order, int64_t* tests) {
  if (!usable(k)) return -2;
  State s = state(at); Step p[8];
  for (int c = 0; c < N; c++) { need[c] = -1; if (at[c] >= 0) { int i = 0; while (i <= k && !within(*m, s, c, i, p, *tests)) i++; need[c] = i; } }
  int n = 0;
  for (bool go = true; go;) { go = false; EACH(c, cells(s.o)) if (open(*m, s, c, OUT)) { s.o &= ~code(2, c); s.at[c] = -1; order[n++] = c; go = true; } }
  return __builtin_popcountll(cells(s.o));
}
}
