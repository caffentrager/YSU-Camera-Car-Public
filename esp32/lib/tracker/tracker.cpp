#include "tracker.h"

#include <math.h>
#include <string.h>

namespace trk {
namespace {

struct Run { int s, t; };                      // [s, t)
constexpr int MAX_RUNS = MAX_HW / 2 + 2;

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline int reflect(int i, int n) { return i < 0 ? -i : (i >= n ? 2 * (n - 1) - i : i); }  // BORDER_REFLECT_101

// Sliding min / max over a window of k (odd) samples centred on each one; the window is clipped at the ends
// (what OpenCV's erode/dilate do with their default border). n samples starting at src, `stride` apart.
// O(n) with a monotonic queue: the 25x25 black top-hat must not cost 25 operations per pixel.
template <bool MAXF>
void slide(const uint8_t* src, uint8_t* dst, int n, int stride, int k) {
  const int r = k / 2;
  int16_t q[MAX_HW + 2];
  int head = 0, tail = 0;
  for (int j = 0; j < n + r; j++) {
    if (j < n) {
      const uint8_t v = src[j * stride];
      while (tail > head) {
        const uint8_t b = src[q[tail - 1] * stride];
        if (MAXF ? (b <= v) : (b >= v)) tail--; else break;
      }
      q[tail++] = (int16_t)j;
    }
    const int i = j - r;
    if (i >= 0) {
      while (q[head] < i - r) head++;
      dst[i * stride] = src[q[head] * stride];
    }
  }
}

template <bool MAXF>
void rectFilter(const uint8_t* src, uint8_t* tmp, uint8_t* dst, int h, int w, int k) {
  for (int y = 0; y < h; y++) slide<MAXF>(src + y * w, tmp + y * w, w, 1, k);
  for (int x = 0; x < w; x++) slide<MAXF>(tmp + x, dst + x, h, w, k);
}

// _runs(): stretches of cnt >= thr that are 2 px or wider
int findRuns(const int16_t* cnt, int n, int thr, Run* out) {
  int m = 0, i = 0;
  while (i < n) {
    if (cnt[i] >= thr) {
      int s = i;
      while (i < n && cnt[i] >= thr) i++;
      if (i - s >= 2 && m < MAX_RUNS) out[m++] = Run{s, i};
    } else {
      i++;
    }
  }
  return m;
}

void columnCounts(const uint8_t* mask, int w, int y0, int y1, int16_t* cnt) {
  for (int x = 0; x < w; x++) cnt[x] = 0;
  for (int y = y0; y < y1; y++) {
    const uint8_t* row = mask + y * w;
    for (int x = 0; x < w; x++) cnt[x] += row[x];
  }
}

// Weighted least squares x(s) = c0 + c1 s + c2 s^2 (nearer points weigh more, one outlier pass).
// Double precision on purpose: it is a handful of points, and normal equations need the headroom.
void fitPath(const float* s, const float* x, int n, double& a, double& b, double& c) {
  bool keep[MAX_BANDS];
  for (int i = 0; i < n; i++) keep[i] = true;
  double coef[3] = {0, 0, 0};
  for (int pass = 0; pass < 2; pass++) {
    int nk = 0;
    double smin = 1e30, smax = -1e30;
    for (int i = 0; i < n; i++) if (keep[i]) { nk++; if (s[i] < smin) smin = s[i]; if (s[i] > smax) smax = s[i]; }
    const double span = nk ? smax - smin : 0.0;
    int deg = (nk >= 5 && span >= 0.3) ? 2 : ((nk >= 2 && span > 0.05) ? 1 : 0);
    double A[3][4] = {{0}};
    for (int i = 0; i < n; i++) {
      if (!keep[i]) continue;
      const double w = 1.0 - 0.5 * s[i] / (smax > 1e-6 ? smax : 1e-6);   // = sw^2
      double pw[3] = {1.0, (double)s[i], (double)s[i] * s[i]};
      for (int r = 0; r <= deg; r++) {
        for (int q = 0; q <= deg; q++) A[r][q] += w * pw[r] * pw[q];
        A[r][3] += w * pw[r] * x[i];
      }
    }
    // Gauss-Jordan with partial pivoting
    const int m = deg + 1;
    bool ok = true;
    for (int col = 0; col < m && ok; col++) {
      int piv = col;
      for (int r = col + 1; r < m; r++) if (fabs(A[r][col]) > fabs(A[piv][col])) piv = r;
      if (fabs(A[piv][col]) < 1e-12) { ok = false; break; }
      if (piv != col) for (int q = 0; q < 4; q++) { double t = A[col][q]; A[col][q] = A[piv][q]; A[piv][q] = t; }
      for (int r = 0; r < m; r++) {
        if (r == col) continue;
        const double f = A[r][col] / A[col][col];
        for (int q = col; q < 4; q++) A[r][q] -= f * A[col][q];
      }
    }
    coef[0] = coef[1] = coef[2] = 0.0;
    if (ok) for (int r = 0; r < m; r++) coef[r] = A[r][3] / A[r][r];
    int bad = 0, bad_kept = 0;
    bool isbad[MAX_BANDS];
    for (int i = 0; i < n; i++) {
      const double res = fabs(x[i] - (coef[0] + coef[1] * s[i] + coef[2] * s[i] * s[i]));
      isbad[i] = res > 0.12;
      if (isbad[i]) { bad++; if (keep[i]) bad_kept++; }
    }
    if (bad == 0 || nk - bad_kept < 4) break;
    for (int i = 0; i < n; i++) if (isbad[i]) keep[i] = false;
  }
  a = coef[0]; b = coef[1]; c = coef[2];
}

}  // namespace

void Tracker::reset() {
  edge_side_ = 0; edge_until_ = 0.0f;
  trk_ok_ = false; trk_seen_ = 0.0f; trk_err_ = 0.0f; trk_a_ = 0.0f; trk_b_ = 0.0f; trk_side_ = 0;
  trk_has_w_ = false; trk_w_ = 0.0f;
  hh_ = ww_ = 0;
}

int Tracker::holdSide(int want, float now) {
  if (edge_side_ && want != edge_side_ && now < edge_until_) return edge_side_;
  edge_side_ = want; edge_until_ = now + p.edge_hold_s;
  return want;
}

void Tracker::roiRect(int w, int h, int& y0, int& y1, int& x0, int& x1) const {
  y0 = p.roi_top < 0 ? 0 : (p.roi_top > h - 20 ? h - 20 : p.roi_top);
  y1 = p.roi_bottom > h ? h : p.roi_bottom;
  if (y1 < y0 + 20) y1 = y0 + 20;
  x0 = p.roi_left < 0 ? 0 : (p.roi_left > w - 40 ? w - 40 : p.roi_left);
  x1 = w - p.roi_right;
  if (x1 > w) x1 = w;
  if (x1 < x0 + 40) x1 = x0 + 40;
  y1 -= (y1 - y0) & 1;                           // even size so the half-resolution map is exact
  x1 -= (x1 - x0) & 1;
}

// Half-resolution black top-hat of the ROI: bright where something dark and thin sits on light. Result in d_.
void Tracker::darkMap(const uint8_t* g, int w, int rx0, int ry0, int rw, int rh) {
  ww_ = rw / 2; hh_ = rh / 2;
  const int n = ww_ * hh_;

  uint8_t lut[256];                              // line_image(): mode 2 turns a bright line into "dark on white"
  for (int i = 0; i < 256; i++) lut[i] = (uint8_t)i;
  if (p.line_mode == 2) {
    const float lo = p.line_min_y > 1.0f ? p.line_min_y : 1.0f;
    const float den = (255.0f - lo) > 1.0f ? (255.0f - lo) : 1.0f;
    for (int i = 0; i < 256; i++) lut[i] = (uint8_t)(255.0f * (1.0f - clampf((i - lo) / den * 2.0f, 0.0f, 1.0f)));
  }

  uint8_t* small = t2_;                          // 2x2 mean (INTER_AREA)
  for (int y = 0; y < hh_; y++) {
    const uint8_t* r0 = g + (ry0 + 2 * y) * w + rx0;
    const uint8_t* r1 = r0 + w;
    uint8_t* o = small + y * ww_;
    for (int x = 0; x < ww_; x++)
      o[x] = (uint8_t)((lut[r0[2 * x]] + lut[r0[2 * x + 1]] + lut[r1[2 * x]] + lut[r1[2 * x + 1]] + 2) >> 2);
  }

  uint8_t* blur = t1_;                           // 3x3 Gaussian [1 2 1]/4 each way, reflect-101 border
  for (int y = 0; y < hh_; y++) {
    const uint8_t* ra = small + reflect(y - 1, hh_) * ww_;
    const uint8_t* rb = small + y * ww_;
    const uint8_t* rc = small + reflect(y + 1, hh_) * ww_;
    uint8_t* o = blur + y * ww_;
    for (int x = 0; x < ww_; x++) {
      const int xl = reflect(x - 1, ww_), xr = reflect(x + 1, ww_);
      const int sa = ra[xl] + 2 * ra[x] + ra[xr];
      const int sb = rb[xl] + 2 * rb[x] + rb[xr];
      const int sc = rc[xl] + 2 * rc[x] + rc[xr];
      o[x] = (uint8_t)((sa + 2 * sb + sc + 8) >> 4);
    }
  }

  int k = p.tophat_k / 2; k |= 1; if (k < 3) k = 3;   // max(3, int(TOPHAT_K) // 2 | 1)
  rectFilter<true>(blur, small, d_, hh_, ww_, k);      // close = erode(dilate(x)); the top-hat is close - x
  rectFilter<false>(d_, small, d_, hh_, ww_, k);       // (src == dst is fine: the row pass goes through tmp)
  for (int i = 0; i < n; i++) d_[i] = (uint8_t)(d_[i] - blur[i]);
}

bool Tracker::probeStraight(const int* rows, int i, float xp, float wmax) const {
  const int bands = p.bands;
  int16_t cnt[MAX_HW];
  Run runs[MAX_RUNS];
  for (int j = i + 1; j < (bands < i + 4 ? bands : i + 4); j++) {
    const int y0 = rows[j + 1], y1 = rows[j];
    if (y1 <= y0) continue;
    columnCounts(t1_, ww_, y0, y1, cnt);
    const int thr = (y1 - y0) / 2 > 1 ? (y1 - y0) / 2 : 1;
    const int m = findRuns(cnt, ww_, thr, runs);
    for (int r = 0; r < m; r++)
      if (runs[r].t - runs[r].s <= wmax && runs[r].s - 0.12f * ww_ <= xp && xp <= runs[r].t + 0.12f * ww_) return true;
  }
  return false;
}

// Follow the line up through the mask (t1_). See trace_line() in cars/tracer.py.
Tracker::Trace Tracker::trace(const Pred* pred, bool has_w, float width_in) {
  const int hh = hh_, ww = ww_, bands = p.bands, side_bands = p.side_bands;
  const uint8_t* mask = t1_;
  Trace T; T.valid = false; T.n = 0; T.sideways = 0; T.has_cut = false; T.cut = 0.0f;
  int rows[MAX_BANDS + 1];
  const double step = (0.0 - (double)hh) / bands;        // np.linspace(hh, 0, bands + 1).astype(int)
  for (int i = 0; i <= bands; i++) rows[i] = (int)((double)hh + i * step);
  rows[0] = hh; rows[bands] = 0;

  int skipped = 0; float slope = 0.0f; bool has_ref = false; float w_ref = 0.0f;
  bool has_jn = false, has_bar = false; float bar_row = 0.0f;
  const float wmax = has_w ? 2.2f * width_in + 8.0f : 0.3f * ww;
  if (pred) slope = pred->slope;

  int16_t cnt[MAX_HW];
  Run runs[MAX_RUNS];
  for (int i = 0; i < bands; i++) {
    const int y0 = rows[i + 1], y1 = rows[i];
    if (y1 <= y0) continue;
    const float ym = 0.5f * (y0 + y1);
    columnCounts(mask, ww, y0, y1, cnt);
    const int thr = (y1 - y0) / 2 > 1 ? (y1 - y0) / 2 : 1;
    int m = findRuns(cnt, ww, thr, runs);
    if (m == 0) {
      if (T.n) { skipped++; if (skipped > 1) break; }
      continue;
    }
    float xp;
    if (T.n) xp = T.pts[T.n - 1].x + slope * (T.pts[T.n - 1].y - ym);
    else if (pred) xp = pred->x + pred->slope * (hh - ym);
    else xp = ww / 2.0f;

    if (!T.n) {                                  // only runs that can be the line may start the trace
      if (!has_bar && i < side_bands) {
        for (int r = 0; r < m; r++)
          if (runs[r].t - runs[r].s > wmax && runs[r].s <= 1 && runs[r].t >= ww - 1) { has_bar = true; bar_row = ym; break; }
      }
      int k = 0;
      for (int r = 0; r < m; r++) {
        const int rw = runs[r].t - runs[r].s;
        const bool l = runs[r].s <= 1, rr = runs[r].t >= ww - 1;
        if (rw <= wmax || (i < side_bands && rw >= p.edge_w * ww && l != rr)) runs[k++] = runs[r];
      }
      m = k;
      if (!m) continue;
    }

    int j = 0; float best = 1e30f;
    for (int r = 0; r < m; r++) {
      const float dd = (runs[r].s <= xp && xp < runs[r].t) ? 0.0f
                       : fminf(fabsf(xp - runs[r].s), fabsf(xp - runs[r].t));
      if (dd < best) { best = dd; j = r; }
    }
    const float gate = T.n ? p.track_gate * ww : (pred ? 0.35f * ww : (float)ww);
    if (best > gate) {
      if (T.n) { skipped++; if (skipped > 1) break; }
      continue;
    }
    skipped = 0;
    const int s = runs[j].s, t = runs[j].t;
    const int width = t - s;
    if (!has_ref) {
      if (i < side_bands && width >= p.edge_w * ww && ((s <= 1) != (t >= ww - 1))) {
        const int side = (t >= ww - 1) ? 1 : -1;     // first thing seen is already a bar leaving on one side
        if (!has_jn && probeStraight(rows, i, xp, wmax)) { has_jn = true; continue; }   // ... with the line carrying on: a branch
        if (has_jn) continue;
        T.sideways = side;                           // ... with nothing beyond: a corner, pinned
        const float lw = 0.06f * ww;
        T.pts[T.n++] = Pt{side > 0 ? t - lw / 2 : s + lw / 2, ym, lw};
        break;
      }
    } else if (width > fmaxf(2.2f * w_ref, w_ref + 8.0f)) {   // a run much wider than the line so far
      const float px = T.pts[T.n - 1].x;
      const float ext_l = px - s, ext_r = t - px, need = 1.5f * w_ref;
      const bool arm_l = ext_l > need, arm_r = ext_r > need;
      if (has_jn) { T.pts[T.n++] = Pt{xp, ym, w_ref}; continue; }
      if (arm_l || arm_r) {
        const bool straight = probeStraight(rows, i, xp, 2.2f * w_ref + 8.0f);
        if ((arm_l && arm_r) || straight) { has_jn = true; T.pts[T.n++] = Pt{xp, ym, w_ref}; continue; }
        if (i < side_bands) {
          T.sideways = ext_r > ext_l ? 1 : -1;
          T.pts[T.n++] = Pt{T.sideways > 0 ? t - w_ref / 2 : s + w_ref / 2, ym, w_ref};
        } else {
          T.has_cut = true; T.cut = ym;
        }
        break;
      }
    }
    // line centre = top-hat-weighted centroid of the run in this band
    long wsum = 0, xw = 0;
    for (int y = y0; y < y1; y++) {
      const uint8_t* dr = d_ + y * ww;
      for (int x = s; x < t; x++) { wsum += dr[x]; xw += (long)x * dr[x]; }
    }
    const float cx = wsum > 0 ? (float)xw / (float)wsum + 0.5f : 0.5f * (s + t);
    T.pts[T.n++] = Pt{cx, ym, (float)width};
    w_ref = !has_ref ? (float)width : 0.7f * w_ref + 0.3f * width;
    has_ref = true;
    if (T.n >= 3) slope = (T.pts[T.n - 1].x - T.pts[T.n - 3].x) / (T.pts[T.n - 3].y - T.pts[T.n - 1].y);
    else if (T.n == 2) slope = (T.pts[1].x - T.pts[0].x) / (T.pts[0].y - T.pts[1].y);
  }
  (void)has_bar; (void)bar_row;
  T.valid = T.n > 0 || has_jn || has_bar;
  return T;
}

void Tracker::find(const uint8_t* g, int w, int h, float now, Result& R) {
  memset(&R, 0, sizeof(R));
  if (p.bands > MAX_BANDS) p.bands = MAX_BANDS;
  if (p.bands < 3) p.bands = 3;
  if (w > MAX_W) w = MAX_W;
  if (h > MAX_H) h = MAX_H;

  int ry0, ry1, rx0, rx1;
  roiRect(w, h, ry0, ry1, rx0, rx1);
  R.roi_x0 = rx0; R.roi_y0 = ry0; R.roi_x1 = rx1; R.roi_y1 = ry1;
  const int rw = rx1 - rx0, rh = ry1 - ry0;
  darkMap(g, w, rx0, ry0, rw, rh);
  const int ww = ww_, hh = hh_, n = ww * hh;
  const float sx = (float)rw / ww, sy = (float)rh / hh, half = w / 2.0f;

  // reference line strength: the response at least min_area/4 px reach (the k-th largest value)
  int hist[256] = {0};
  for (int i = 0; i < n; i++) hist[d_[i]]++;
  int k = (int)(p.min_area / 4.0f); if (k < 8) k = 8;
  float peak = 0.0f;
  if (n > k) { int acc = 0; for (int v = 255; v >= 0; v--) { acc += hist[v]; if (acc >= k) { peak = (float)v; break; } } }
  else { for (int v = 255; v >= 0; v--) if (hist[v]) { peak = (float)v; break; } }
  R.peak = peak;

  Trace tr; tr.valid = false; tr.n = 0;
  if (peak >= p.min_contrast) {
    const float thr = fmaxf(0.5f * p.min_contrast, p.thresh_frac * peak);
    for (int i = 0; i < n; i++) t1_[i] = (double)d_[i] > (double)thr ? 1 : 0;
    rectFilter<false>(t1_, t2_, t1_, hh, ww, 3);       // 3x3 open: erode ...
    rectFilter<true>(t1_, t2_, t1_, hh, ww, 3);         // ... then dilate
    long sum = 0; for (int i = 0; i < n; i++) sum += t1_[i];
    if (sum >= p.min_area / 4.0f) {
      Pred pred; bool has_pred = false;
      if (trk_ok_ && now - trk_seen_ < 0.5f) {
        pred.x = ((trk_a_ * half + half) - rx0) / sx; pred.slope = trk_b_; has_pred = true;
      }
      tr = trace(has_pred ? &pred : nullptr, trk_has_w_, trk_w_);
      if (!tr.valid && has_pred) tr = trace(nullptr, trk_has_w_, trk_w_);
    }
  }
  if (tr.valid && tr.n == 0) tr.valid = false;           // only a bar, no line to follow

  if (!tr.valid) {                                       // --- no line this frame
    if (trk_ok_ && now - trk_seen_ < p.coast_s && fabsf(trk_err_) < 0.5f && !trk_side_) {
      R.coast = true; R.corner = 0.3f;                   // a gap: keep going, fading the last steering out
      const float fade = 1.0f - (now - trk_seen_) / p.coast_s;
      R.has_err = true; R.err = trk_err_ * fade;
      return;
    }
    trk_ok_ = false;
    return;
  }

  float sn[MAX_BANDS], xn[MAX_BANDS], wd[MAX_BANDS];
  float s_max = 0.0f;
  for (int i = 0; i < tr.n; i++) {
    const float px = tr.pts[i].x * sx + rx0, py = tr.pts[i].y * sy;
    xn[i] = (px - half) / half;
    sn[i] = (ry1 - (py + ry0)) / half;
    if (sn[i] < 0.0f) sn[i] = 0.0f;
    if (sn[i] > s_max) s_max = sn[i];
    wd[i] = tr.pts[i].w;
    R.pts_x[i] = px; R.pts_y[i] = py + ry0;
  }
  R.npts = tr.n;
  double da, db, dc;
  fitPath(sn, xn, tr.n, da, db, dc);
  const float a = (float)da, b = (float)db, c = (float)dc;

  const float bend = fabsf(c) * s_max * s_max;
  float corner = fmaxf(fminf(1.0f, bend / 0.35f), fminf(1.0f, fabsf(b) / 1.5f));
  if (tr.has_cut) {                                      // a crossing bar ahead: slow before it, steer only when it's here
    const float s_cut = (ry1 - (tr.cut * sy + ry0)) / half;
    corner = fmaxf(corner, 0.7f * fmaxf(0.0f, 1.0f - s_cut / 0.6f));
  }
  auto xs = [&](float s) { return a + b * s + c * s * s; };

  float err, s_t;
  int edge = 0;
  if (tr.sideways) {
    const int want = holdSide(tr.sideways, now);
    err = (float)want; corner = 1.0f; edge = want; s_t = s_max;
  } else {
    const float hi = fminf(s_max, p.lookahead * s_max * (1.0f - 0.4f * corner));
    s_t = fmaxf(fminf(0.08f, s_max), hi);
    err = clampf(xs(s_t), -1.0f, 1.0f);
  }
  R.has_err = true; R.err = err;
  R.near_err = clampf(xs(fminf(0.15f, s_max)), -1.0f, 1.0f); R.has_near = true;
  if (s_max > 0.4f) { R.far_err = clampf(xs(s_max), -1.0f, 1.0f); R.has_far = true; }
  R.corner = corner; R.edge = edge; R.heading = b; R.curv = c; R.s_max = s_max;
  R.has_target = true; R.target_x = tr.sideways ? err : xs(s_t); R.target_s = s_t;
  R.target_px = half + R.target_x * half; R.target_py = ry1 - R.target_s * half;
  R.has_path = true;
  for (int i = 0; i < PATH_N; i++) {
    const float s = s_max * i / (PATH_N - 1);
    R.path_s[i] = s; R.path_x[i] = xs(s);
    R.path_px[i] = half + R.path_x[i] * half; R.path_py[i] = ry1 - s * half;
  }
  if (!tr.sideways) {                                    // remember how wide the line looks (mask px): median of the point widths
    for (int i = 1; i < tr.n; i++) { float v = wd[i]; int j = i - 1; while (j >= 0 && wd[j] > v) { wd[j + 1] = wd[j]; j--; } wd[j + 1] = v; }
    const float lw = (tr.n & 1) ? wd[tr.n / 2] : 0.5f * (wd[tr.n / 2 - 1] + wd[tr.n / 2]);
    trk_w_ = trk_has_w_ ? 0.9f * trk_w_ + 0.1f * lw : lw;
    trk_has_w_ = true;
  }
  trk_ok_ = true; trk_seen_ = now; trk_err_ = err;
  trk_a_ = clampf(a, -2.0f, 2.0f); trk_b_ = clampf(b, -6.0f, 6.0f); trk_side_ = tr.sideways;
}

}  // namespace trk
