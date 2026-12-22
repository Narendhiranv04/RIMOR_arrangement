// Every arm configuration of the xArm7 at a hand pose, which shelf cells each one would hit, and
// reachability over those configurations. Geometry and distances come from the MuJoCo models of the planner.
#include <mujoco/mujoco.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

typedef double V[3];
struct M3 { double a[3][3]; };
static M3 mul(const M3& A, const M3& B) {
  M3 C;
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) C.a[i][j] = A.a[i][0]*B.a[0][j] + A.a[i][1]*B.a[1][j] + A.a[i][2]*B.a[2][j];
  return C;
}
static M3 T(const M3& A) { M3 C; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) C.a[i][j] = A.a[j][i]; return C; }
static M3 rz(double q) { double c = cos(q), s = sin(q); return {{{c, -s, 0}, {s, c, 0}, {0, 0, 1}}}; }
static M3 ry(double q) { double c = cos(q), s = sin(q); return {{{c, 0, s}, {0, 1, 0}, {-s, 0, c}}}; }
static const M3 RXP = {{{1, 0, 0}, {0, 0, -1}, {0, 1, 0}}}, RXN = {{{1, 0, 0}, {0, 0, 1}, {0, -1, 0}}};
static void add(const M3& R, double x, double y, double z, const double* p, double* o) {
  for (int i = 0; i < 3; i++) o[i] = p[i] + R.a[i][0]*x + R.a[i][1]*y + R.a[i][2]*z;
}
static double dot(const double* a, const double* b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
static void cross(const double* a, const double* b, double* c) {
  c[0] = a[1]*b[2] - a[2]*b[1]; c[1] = a[2]*b[0] - a[0]*b[2]; c[2] = a[0]*b[1] - a[1]*b[0];
}

static double LO[7], HI[7];                            // joint limits, set by world()

static const double SZ = 0.387, D3 = 0.293, A3 = 0.0525, A4 = 0.0775, D5 = 0.3425, A6 = 0.076, D6 = 0.097;

struct Frames { M3 R[8]; double p[8][3]; };          // 1..7

// q1..q6 for the given link-7 frame and q7. branch = 4*elbow + 2*swivel + shoulder. Returns false if none.
static bool ik(const M3& R7, const double* p7, double q7, int branch, double* q, Frames& F) {
  M3 R6 = mul(mul(R7, rz(-q7)), RXP);                 // inverse of Rx(-90) Rz(q7)
  double W[3], S[3] = {0, 0, SZ}, u[3];
  add(R6, -A6, -D6, 0, p7, W);
  for (int i = 0; i < 3; i++) u[i] = W[i] - S[i];
  double D = sqrt(dot(u, u));
  double K = A3*A3 + D3*D3 + A4*A4 + D5*D5, P = 2*(A3*A4 - D3*D5), Q = 2*(A3*D5 + D3*A4), h = hypot(P, Q);
  double c = (D*D - K) / h;
  if (fabs(c) > 1 || D < 1e-9) return false;
  double q4 = atan2(Q, P) + ((branch & 4) ? -1 : 1) * acos(c);
  q4 = remainder(q4, 2*M_PI);
  if (q4 < -0.5) q4 += 2*M_PI;
  double c4 = cos(q4), s4 = sin(q4);
  double pl[2] = {(A3 + A4*c4 + D5*s4) / D, (D3 + A4*s4 - D5*c4) / D};        // wrist direction in frame 3 (x, z)
  double nl[2] = {-pl[1], pl[0]};
  double al = s4*pl[0] - c4*pl[1], be = s4*nl[0] - c4*nl[1];                   // axis 5 along (u, n)
  for (int i = 0; i < 3; i++) u[i] /= D;
  double z6[3] = {R6.a[0][2], R6.a[1][2], R6.a[2][2]}, e1[3], e2[3], k = dot(z6, u);
  for (int i = 0; i < 3; i++) e1[i] = z6[i] - k*u[i];
  double m = sqrt(dot(e1, e1));
  if (m < 1e-9 || fabs(be) < 1e-9) return false;
  for (int i = 0; i < 3; i++) e1[i] /= m;
  cross(u, e1, e2);
  double cs = -al*k / (be*m);
  if (fabs(cs) > 1) return false;
  double sn = ((branch & 2) ? -1 : 1) * sqrt(1 - cs*cs), n[3], w[3];
  for (int i = 0; i < 3; i++) n[i] = cs*e1[i] + sn*e2[i];
  cross(u, n, w);
  // local basis: u = (pl0, 0, pl1), n = (nl0, 0, nl1), u x n
  double ul[3] = {pl[0], 0, pl[1]}, nn[3] = {nl[0], 0, nl[1]}, wl[3];
  cross(ul, nn, wl);
  M3 R3;
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) R3.a[i][j] = u[i]*ul[j] + n[i]*nn[j] + w[i]*wl[j];
  double sb = hypot(R3.a[0][2], R3.a[1][2]) * ((branch & 1) ? -1 : 1);
  q[1] = atan2(sb, R3.a[2][2]);
  if (fabs(sb) < 1e-9) return false;
  q[0] = atan2(R3.a[1][2] / sb, R3.a[0][2] / sb);
  q[2] = atan2(R3.a[2][1] / sb, -R3.a[2][0] / sb);
  q[3] = q4;
  M3 R4 = mul(mul(R3, RXP), rz(q4)), A = mul(T(mul(R4, RXP)), R6);
  q[4] = atan2(A.a[0][2], -A.a[1][2]);
  M3 B = mul(rz(-q[4]), A);
  q[5] = atan2(B.a[2][0], B.a[0][0]);
  if (q[5] < -1.693) q[5] += 2*M_PI;
  q[6] = q7;
  F.R[1] = rz(q[0]); F.R[2] = mul(mul(F.R[1], RXN), rz(q[1])); F.R[3] = R3; F.R[4] = R4;
  F.R[5] = mul(mul(R4, RXP), rz(q[4])); F.R[6] = R6; F.R[7] = R7;
  for (int i = 0; i < 3; i++) { F.p[1][i] = F.p[2][i] = S[i]; F.p[5][i] = F.p[6][i] = W[i]; F.p[7][i] = p7[i]; }
  add(F.R[2], 0, -D3, 0, S, F.p[3]);
  add(R3, A3, 0, 0, F.p[3], F.p[4]);
  for (int i = 0; i < 7; i++) if (q[i] < LO[i] || q[i] > HI[i]) return false;
  return true;
}

struct Pair { int a, b, fa, fb; double limit; };     // geoms of the static model, their frames (0 = fixed, 8 = hand)

struct World {
  mjModel *m, *s; mjData *d, *e;                      // scene with 36 items, planner's static model
  std::vector<int> cols;                              // column geoms by cell
  std::vector<int> gm, gs, fr;                        // arm geoms in m, the same in s, frame
  std::vector<Pair> pairs;                            // sorted so that late frames can be tested first
  int item;                                           // an item geom in m, used as the carried item
};

static void place(const mjModel* m, mjData* d, int g, const M3& R, const double* p) {
  M3 Rg; double r[9];
  mju_quat2Mat(r, m->geom_quat + 4*g);
  memcpy(Rg.a, r, sizeof r);
  Rg = mul(R, Rg);
  add(R, m->geom_pos[3*g], m->geom_pos[3*g+1], m->geom_pos[3*g+2], p, d->geom_xpos + 3*g);
  memcpy(d->geom_xmat + 9*g, Rg.a, sizeof r);
}

static double gap(const mjModel* m, mjData* d, int a, int b, double cap) {
  double *x = d->geom_xpos + 3*a, *y = d->geom_xpos + 3*b, r = m->geom_rbound[a] + m->geom_rbound[b] + cap;
  if (m->geom_rbound[a] > 0 && m->geom_rbound[b] > 0) {
    double q = 0; for (int i = 0; i < 3; i++) q += (x[i]-y[i])*(x[i]-y[i]);
    if (q > r*r) return cap;
  }
  return mj_geomDistance(m, d, a, b, cap, nullptr);
}

static uint64_t cells(World& w, int g, double margin) {
  uint64_t out = 0;
  const double* x = w.d->geom_xpos + 3*g;
  for (size_t c = 0; c < w.cols.size(); c++) {
    const double* y = w.d->geom_xpos + 3*w.cols[c];
    double r = w.m->geom_rbound[g] + w.m->geom_size[3*w.cols[c]] + margin;
    if ((x[0]-y[0])*(x[0]-y[0]) + (x[1]-y[1])*(x[1]-y[1]) < r*r &&
        mj_geomDistance(w.m, w.d, g, w.cols[c], margin, nullptr) < margin) out |= 1ull << c;
  }
  return out;
}

extern "C" {

World* world(const char* scene, const char* stat, const int* cols, int nc, const int* gm, const int* gs, const int* fr, int ng,
             const int* pa, const int* pb, const int* pfa, const int* pfb, const double* pl, int np, int item, const double* qpos,
             const double* sqpos, const double* lo, const double* hi) {
  memcpy(LO, lo, sizeof LO); memcpy(HI, hi, sizeof HI);
  char err[500] = "";
  World* w = new World;
  w->m = mj_loadModel(scene, nullptr); w->s = mj_loadModel(stat, nullptr);
  if (!w->m || !w->s) return nullptr;
  w->d = mj_makeData(w->m); w->e = mj_makeData(w->s);
  mju_copy(w->d->qpos, qpos, w->m->nq); mju_copy(w->e->qpos, sqpos, w->s->nq);
  mj_kinematics(w->m, w->d); mj_kinematics(w->s, w->e);
  w->cols.assign(cols, cols + nc); w->gm.assign(gm, gm + ng); w->gs.assign(gs, gs + ng); w->fr.assign(fr, fr + ng);
  for (int i = 0; i < np; i++) w->pairs.push_back({pa[i], pb[i], pfa[i], pfb[i], pl[i]});
  w->item = item;
  return w;
}

int solve(const double* R7, const double* p7, double q7, int branch, double* q) {
  M3 R; memcpy(R.a, R7, sizeof R.a); Frames F;
  return ik(R, p7, q7, branch, q, F);
}

// All clear configurations at one hand pose. R7, p7: link-7 frame. gx, gR and hx, hR: world poses of the gripper geoms
// (frame 8) in the scene and in the static model, which hold the fingers differently.
// Returns the number written. Each entry: 8 * q7 index + branch, q[7], cells links 1-6 cannot share with an item.
// hand_mask: the same for link 7 and the gripper, which depend on the pose alone.
int pose(World* w, const double* R7, const double* p7, const double* gx, const double* gR, const double* hx, const double* hR, int nphi, double margin,
         const double* item, double item_margin, int cap, int32_t* key, float* qs, uint64_t* mask, uint64_t* hand_mask) {
  M3 R; memcpy(R.a, R7, sizeof R.a);
  int n = 0, ng = w->gm.size();
  uint64_t hand = 0;
  for (int k = 0; k < ng; k++) if (w->fr[k] >= 7) {
    if (w->fr[k] == 8) {
      mju_copy(w->d->geom_xpos + 3*w->gm[k], gx + 3*k, 3); mju_copy(w->d->geom_xmat + 9*w->gm[k], gR + 9*k, 9);
      mju_copy(w->e->geom_xpos + 3*w->gs[k], hx + 3*k, 3); mju_copy(w->e->geom_xmat + 9*w->gs[k], hR + 9*k, 9);
    } else { place(w->m, w->d, w->gm[k], R, p7); place(w->s, w->e, w->gs[k], R, p7); }
    hand |= cells(*w, w->gm[k], margin);
  }
  *hand_mask = hand;
  for (auto& p : w->pairs) if ((p.fa == 0 || p.fa >= 7) && (p.fb == 0 || p.fb >= 7) && gap(w->s, w->e, p.a, p.b, 0.01) < p.limit) return 0;
  if (item) {
    mju_copy(w->d->geom_xpos + 3*w->item, item, 3);
    double I[9] = {1,0,0,0,1,0,0,0,1}; mju_copy(w->d->geom_xmat + 9*w->item, I, 9);
  }
  auto clear = [&](int lo, int hi) {                  // pairs whose moving frames lie in [lo, 8] and include one in [lo, hi]
    for (auto& p : w->pairs) {
      int a = p.fa ? p.fa : 9, b = p.fb ? p.fb : 9, l = std::min(a, b);
      if (l >= lo && l <= hi && gap(w->s, w->e, p.a, p.b, 0.01) < p.limit) return false;
    }
    if (item) for (int k = 0; k < ng; k++) if (w->fr[k] >= lo && w->fr[k] <= hi && gap(w->m, w->d, w->gm[k], w->item, 0.01) < item_margin) return false;
    return true;
  };
  auto put = [&](const Frames& F, int lo, int hi) {
    for (int k = 0; k < ng; k++) if (w->fr[k] >= lo && w->fr[k] <= hi) {
      place(w->m, w->d, w->gm[k], F.R[w->fr[k]], F.p[w->fr[k]]); place(w->s, w->e, w->gs[k], F.R[w->fr[k]], F.p[w->fr[k]]);
    }
  };
  auto hits = [&](int lo, int hi) {
    uint64_t o = 0;
    for (int k = 0; k < ng; k++) if (w->fr[k] >= lo && w->fr[k] <= hi) o |= cells(*w, w->gm[k], margin);
    return o;
  };
  for (int f = 0; f < nphi; f++) {
    double q7 = -M_PI + 2*M_PI*f/nphi;
    int six = -1; uint64_t m6 = 0;
    for (int e = 0; e < 4; e++) {
      int mid = -1; uint64_t m35 = 0;
      for (int b = 0; b < 2; b++) {
        double q[7]; Frames F;
        if (!ik(R, p7, q7, 2*e + b, q, F)) continue;
        if (six < 0) { put(F, 6, 6); six = clear(6, 6); if (six) m6 = hits(6, 6); }
        if (!six) break;
        if (mid < 0) { put(F, 3, 5); mid = clear(3, 5); if (mid) m35 = hits(3, 5); }
        if (!mid) break;
        put(F, 1, 2);
        if (!clear(1, 2)) continue;
        if (n == cap) return -1;
        key[n] = 8*f + 2*e + b;
        for (int i = 0; i < 7; i++) qs[7*n + i] = q[i];
        mask[n++] = m6 | m35 | hits(1, 2);
      }
      if (!six) break;
    }
  }
  return n;
}

// Reachability over one table (one yaw and grasp height). Nodes: grid (i, j), joint-7 index, branch.
struct Table {
  int nx, ny, nf; int64_t n;
  const int32_t* first; const int32_t* key; const float* q; const uint64_t* mask;
  std::vector<int32_t> id;                            // (cell of the grid, key) -> node
  std::vector<uint32_t> seen; uint32_t stamp = 0;
  std::vector<int32_t> stack, from;
};

Table* table(int nx, int ny, int nf, const int32_t* first, const int32_t* key, const float* q, const uint64_t* mask) {
  Table* t = new Table{nx, ny, nf, first[nx*ny], first, key, q, mask};
  t->id.assign((size_t)nx*ny*nf*8, -1);
  for (int c = 0; c < nx*ny; c++) for (int k = first[c]; k < first[c+1]; k++) t->id[(size_t)c*nf*8 + key[k]] = k;
  t->seen.assign(t->n, 0); t->from.assign(t->n, -1);
  return t;
}
void drop(Table* t) { delete t; }

// Grow from the given start nodes over nodes clear of `occupied` at grid places marked open. Stops at the first goal.
// Edges join neighbours in the grid and in joint 7 whose joints all differ by less than tau. wrap: full turns count as equal.
// want (optional) restricts goals to flagged nodes. comp[k] = 1 if start k's component reaches a goal. path (optional) gets the nodes of the first success, goal first.
int flood(Table* t, const int32_t* starts, int ns, uint64_t occupied, const uint64_t* place_mask, const uint8_t* open, const uint8_t* goal,
          float tau, int wrap, uint8_t* comp, int32_t* path, int pcap, int* plen, uint64_t* frontier, const uint8_t* want) {
  const int F = t->nf*8; int won = 0;
  if (frontier) *frontier = 0;
  if (plen) *plen = 0;
  uint32_t base = ++t->stamp; std::vector<int32_t> mark;
  if (base > 0xfffff000u) { std::fill(t->seen.begin(), t->seen.end(), 0); t->stamp = base = 1; }
  std::vector<int> label(ns, -1); std::vector<uint8_t> good;
  std::vector<int32_t> where;                         // grid place of a node, found by carrying it along
  std::vector<std::pair<int32_t,int32_t>> todo;
  // seen holds stamps; component ids are kept apart by restarting with a new stamp per start
  std::vector<std::pair<uint32_t,int>> used;
  for (int k = 0; k < ns; k++) {
    int32_t s = starts[k]; comp[k] = 0;
    int cs = std::upper_bound(t->first, t->first + t->nx*t->ny + 1, s) - t->first - 1;
    if (!open[cs]) continue;
    if ((t->mask[s] | place_mask[cs]) & occupied) { if (frontier) *frontier |= (t->mask[s] | place_mask[cs]) & occupied; continue; }
    if (t->seen[s] >= base) { comp[k] = good[t->seen[s] - base]; continue; }
    uint32_t st = t->stamp++; good.push_back(0);
    if (st != base + good.size() - 1) return -1;
    todo.clear(); todo.push_back({s, cs}); t->seen[s] = st; t->from[s] = -1;
    size_t head = 0; bool ok = false;
    while (head < todo.size() && !ok) {
      auto [v, c] = todo[head++];
      if (goal[c] && (!want || want[v])) {
        ok = true;
        if (path && !won) { int L = 0; for (int32_t x = v; x >= 0 && L < pcap; x = t->from[x]) path[L++] = x; *plen = L; }
        won++;
        break;
      }
      int i = c / t->ny, j = c % t->ny, ky = t->key[v], f = ky >> 3;
      for (int di = -1; di <= 1; di++) for (int dj = -1; dj <= 1; dj++) {
        int a = i + di, b = j + dj;
        if (a < 0 || b < 0 || a >= t->nx || b >= t->ny) continue;
        int cc = a*t->ny + b;
        if (!open[cc]) continue;
        if (place_mask[cc] & occupied) { if (frontier) *frontier |= place_mask[cc] & occupied; continue; }
        for (int df = -1; df <= 1; df++) {
          if (!di && !dj && !df) continue;
          int g = (f + df + t->nf) % t->nf;
          for (int br = 0; br < 8; br++) {
            int32_t u = t->id[(size_t)cc*F + 8*g + br];
            if (u < 0 || t->seen[u] == st) continue;
            bool near = true;
            for (int z = 0; z < 7 && near; z++) {
              float x = fabsf(t->q[7*(size_t)u + z] - t->q[7*(size_t)v + z]);
              if (wrap && z % 2 == 0) x = fabsf(remainderf(x, 6.2831853f));
              near = x < tau;
            }
            if (!near) continue;
            if (!path && t->seen[u] >= base && good[t->seen[u] - base]) { ok = true; continue; }   // joins a region that made it
            if (t->mask[u] & occupied) { if (frontier) *frontier |= t->mask[u] & occupied; continue; }
            t->seen[u] = st; t->from[u] = v; todo.push_back({u, cc});
          }
        }
      }
    }
    good.back() = ok; comp[k] = ok;
    if (path && ok) return won;
  }
  t->stamp++;
  return won;
}
}
