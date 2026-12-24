// "Can this move be made with these cells occupied?" over the arm tables, with the neighbour graph built once.
// The same rules as flood() in arm.cc, written separately so that each checks the other.
#include <cmath>
#include <cstdint>
#include <vector>
typedef uint64_t B;

struct Graph {
  int64_t n; std::vector<int32_t> at, to, cell; const B* mask; std::vector<uint32_t> seen; uint32_t stamp = 0;
};
struct Layer { Graph* g; const B* place; const uint8_t* goal; const uint8_t* want; };        // place: what the hand (and item) blocks at each grid cell
struct Yaw {
  Layer carry, hand, flat; bool relaxed, low;
  const uint8_t *open_carry, *entry; int cells;       // entry: for each shelf cell, where the empty hand may be with the item standing there
  const int32_t *node, *first, *start, *same;         // shelf cell -> grid cell; its grasps; the same grasps in the flat table or -1
  std::vector<int32_t> todo; std::vector<uint8_t> a, b;
};

extern "C" {
Graph* graph(int nx, int ny, int nf, const int32_t* first, const int32_t* key, const float* q, const B* mask, float tau, int wrap) {
  Graph* g = new Graph;
  int64_t n = g->n = first[nx * ny];
  g->mask = mask; g->cell.resize(n); g->seen.assign(n, 0); g->at.assign(n + 1, 0);
  std::vector<int32_t> id((size_t)nx * ny * nf * 8, -1);
  for (int c = 0; c < nx * ny; c++) for (int k = first[c]; k < first[c + 1]; k++) { g->cell[k] = c; id[(size_t)c * nf * 8 + key[k]] = k; }
  for (int64_t v = 0; v < n; v++) {
    int c = g->cell[v], i = c / ny, j = c % ny, f = key[v] >> 3;
    for (int a = i - 1; a <= i + 1; a++) for (int b = j - 1; b <= j + 1; b++) {
      if (a < 0 || b < 0 || a >= nx || b >= ny) continue;
      for (int df = -1; df <= 1; df++) for (int br = 0; br < 8; br++) {
        int32_t u = id[(size_t)(a * ny + b) * nf * 8 + 8 * ((f + df + nf) % nf) + br];
        if (u < 0 || u == v || (a == i && b == j && !df)) continue;
        bool near = true;
        for (int z = 0; z < 7 && near; z++) {
          float x = fabsf(q[7 * (size_t)u + z] - q[7 * v + z]);
          if (wrap && z % 2 == 0) x = fabsf(remainderf(x, 6.2831853f));
          near = x < tau;
        }
        if (near) g->to.push_back(u);
      }
    }
    g->at[v + 1] = g->to.size();
  }
  return g;
}
void drop_graph(Graph* g) { delete g; }

Yaw* yaw(Graph* g, Graph* f, int cells, int relaxed, const B* carry, const uint8_t* open_carry, const uint8_t* goal, const uint8_t* want_out, const B* hand,
         const uint8_t* want_in, const B* hand_flat, const uint8_t* entry, const int32_t* node, const int32_t* first, const int32_t* start, const int32_t* same) {
  Yaw* y = new Yaw;
  y->carry = {g, carry, goal, want_out}; y->hand = {g, hand, goal, want_in}; y->flat = {f, hand_flat, goal, nullptr};
  y->relaxed = relaxed; y->open_carry = open_carry; y->entry = entry; y->cells = cells; y->node = node; y->first = first; y->start = start; y->same = same;
  return y;
}
void drop_yaw(Yaw* y) { delete y; }
}

// ok[i] = 1 if start i is joined to a goal through clear places. any: stop at the first. at_cell >= 0: that grid cell is the only goal.
static bool joined(Yaw& y, const Layer& L, const int32_t* s, int ns, B occupied, B ignore, const uint8_t* open, int at_cell, const uint8_t* want, bool any, uint8_t* ok) {
  Graph& g = *L.g;
  if (g.stamp > 0xffff0000u) { std::fill(g.seen.begin(), g.seen.end(), 0); g.stamp = 0; }
  const uint32_t base = g.stamp + 1;
  std::vector<uint8_t> good; bool won = false;
  auto clear = [&](int32_t v) { int c = g.cell[v]; return open[c] && !((g.mask[v] | (L.place[c] & ~ignore)) & occupied); };
  for (int k = 0; k < ns; k++) {
    if (ok) ok[k] = 0;
    if (s[k] < 0 || !clear(s[k])) continue;
    if (g.seen[s[k]] >= base) { bool w = good[g.seen[s[k]] - base]; if (ok) ok[k] = w; won |= w; continue; }
    const uint32_t me = ++g.stamp; good.push_back(0);
    y.todo.clear(); y.todo.push_back(s[k]); g.seen[s[k]] = me;
    bool w = false;
    for (size_t h = 0; h < y.todo.size() && !w; h++) {
      int32_t v = y.todo[h]; int c = g.cell[v];
      if ((at_cell >= 0 ? c == at_cell : L.goal[c] != 0) && (!want || want[v])) { w = true; break; }
      for (int e = g.at[v]; e < g.at[v + 1]; e++) {
        int32_t u = g.to[e];
        if (g.seen[u] == me) continue;
        if (g.seen[u] >= base) { if (good[g.seen[u] - base]) { w = true; break; } continue; }     // a finished region that is cut off is not joined to this one
        if (clear(u)) { g.seen[u] = me; y.todo.push_back(u); }
      }
    }
    good.back() = w; if (ok) ok[k] = w; won |= w;
    if (any && won) return true;
  }
  return won;
}

// Which grasps at shelf cell q (flags in `use`, or all) the empty hand can reach with the item in place.
static bool bare(Yaw& y, int q, const uint8_t* use, B others, std::vector<uint8_t>& ok) {
  const int32_t *s = y.start + y.first[q]; int n = y.first[q + 1] - y.first[q]; const B me = 1ull << q;
  std::vector<int32_t> v(n); bool any = false, all = true;
  for (int i = 0; i < n; i++) v[i] = !use || use[i] ? s[i] : -1;
  ok.assign(n + 1, 0);
  joined(y, y.hand, v.data(), n, others | me, me, y.entry + (size_t)q * y.cells, -1, y.hand.want, false, ok.data());
  for (int i = 0; i < n; i++) if (v[i] >= 0) { any |= ok[i]; all &= ok[i]; }
  if (all || !y.flat.g) return any;
  std::vector<uint8_t> more(n + 1);
  for (int i = 0; i < n; i++) v[i] = v[i] >= 0 && !ok[i] ? y.same[y.first[q] + i] : -1;
  joined(y, y.flat, v.data(), n, others | me, me, y.entry + (size_t)q * y.cells, -1, nullptr, false, more.data());
  for (int i = 0; i < n; i++) { ok[i] |= more[i]; any |= ok[i]; }
  return any;
}

extern "C" int can(Yaw* Y, int t, int c, B others) {  // item at cell t to cell c, or out (c = 36)
  Yaw& y = *Y;
  const int32_t *s = y.start + y.first[t], *z = c < 36 ? y.start + y.first[c] : nullptr; int n = y.first[t + 1] - y.first[t], nz = c < 36 ? y.first[c + 1] - y.first[c] : 1;
  if (!n || !nz) return 0;
  if (y.relaxed) return joined(y, y.carry, s, n, others, 0, y.open_carry, c < 36 ? y.node[c] : -1, nullptr, true, nullptr);
  if (c == 36) {
    y.a.assign(n + 1, 0);
    if (!joined(y, y.carry, s, n, others, 0, y.open_carry, -1, y.carry.want, false, y.a.data())) return 0;
    std::vector<uint8_t> use = y.a;
    return bare(y, t, use.data(), others, y.b);
  }
  if (!bare(y, t, nullptr, others, y.a) || !bare(y, c, nullptr, others, y.b)) return 0;
  std::vector<uint8_t> want(y.carry.g->n, 0); std::vector<int32_t> v(n);
  for (int i = 0; i < nz; i++) if (y.b[i]) want[z[i]] = 1;
  for (int i = 0; i < n; i++) v[i] = y.a[i] ? s[i] : -1;
  return joined(y, y.carry, v.data(), n, others, 0, y.open_carry, y.node[c], want.data(), true, nullptr);
}
