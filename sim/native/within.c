// For sim.recheck: nodes that hang together with the start while the cells `o` are occupied. 1 if one of them is a goal. Shares nothing with fine.cc.
#include <stdint.h>
#include <string.h>
int within(int m, const uint64_t* near, const int64_t* first, const uint64_t* cuts, const int64_t* at, const int32_t* to, const uint8_t* goal, uint64_t o, const int32_t* start, int n, int32_t* todo, uint8_t* seen) {
  memset(seen, 0, m);
  int end = 0;
  for (int i = 0; i < n; i++) if (!seen[start[i]]) { seen[start[i]] = 1; todo[end++] = start[i]; }
  while (end) {
    const int k = todo[--end];
    int shut = (near[k] & o) != 0;
    for (int64_t i = first[k]; i < first[k + 1] && !shut; i++) shut = (cuts[i] & ~o) == 0;
    if (shut) continue;
    if (goal[k]) return 1;
    for (int64_t i = at[k]; i < at[k + 1]; i++) if (!seen[to[i]]) { seen[to[i]] = 1; todo[end++] = to[i]; }
  }
  return 0;
}
