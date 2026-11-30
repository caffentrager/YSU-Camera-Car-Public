// Line tracker for the ESP32-CAM: a C++ port of find_line_adv() in cars/tracer.py (no OpenCV, no Arduino).
// Input: one 8-bit grey picture (QVGA 320x240 is the size it is tuned for). Output: where the line is.
//
//   1. black top-hat on the half-resolution ROI  -> only dark things narrower than TOPHAT_K survive
//   2. follow the line up through BANDS slices   -> points (x, y, width)
//   3. fit x(s) = a + b s + c s^2                -> offset, heading, curvature; steer at a look-ahead point
// x and s are in units of half the picture width, like the Python code.
//
// Pure C++11, no heap, no exceptions: it compiles on the PC (golden test against the Python code) and on the ESP32.
#pragma once
#include <stdint.h>

namespace trk {

constexpr int MAX_W = 320, MAX_H = 240;              // largest picture
constexpr int MAX_HW = MAX_W / 2, MAX_HH = MAX_H / 2;  // half-resolution working size
constexpr int MAX_BANDS = 16;
constexpr int PATH_N = 14;                           // points of the fitted curve returned for drawing

struct Params {
  int   line_mode = 0;        // 0 = dark line on light floor, 2 = bright line on dark floor (LINE_MODE of the Python code)
  float line_min_y = 15.0f;   // mode 2: brightness below this is the dark floor (LINE_MIN_Y)
  int   roi_top = 120;        // search window in picture pixels (ROI_TOP/BOTTOM/LEFT/RIGHT); the right value is a margin
  int   roi_bottom = 240;
  int   roi_left = 0;
  int   roi_right = 0;
  int   tophat_k = 48;        // dark things wider than this many px (walls, shadows) are ignored; keep > line width
  int   min_area = 150;
  float min_contrast = 40.0f; // top-hat response below this = no line in view
  float thresh_frac = 0.5f;   // a pixel is line when its response is this fraction of the line strength
  float lookahead = 0.7f;     // steer at this fraction of the visible line length
  float coast_s = 0.35f;      // line vanishes while ahead and centred: keep the last error this long
  int   bands = 12;           // slices the line is traced through (<= MAX_BANDS)
  int   side_bands = 4;
  float edge_w = 0.4f;        // a run this wide (fraction of the picture) leaving at a side = sharp corner
  float track_gate = 0.2f;    // next slice's line must lie within this fraction of the width of where it is expected
  float edge_hold_s = 0.3f;   // the pinned side may not flip within this time
};

struct Result {
  bool  has_err;              // false = line lost
  float err;                  // -1..1, + = line is to the right
  bool  has_near, has_far;
  float near_err, far_err;
  float corner;               // 0 straight .. 1 sideways line
  int   edge;                 // -1/0/+1: line runs off the picture on that side, err pinned to +-1
  float heading, curv;        // b and c of the fit
  bool  coast;                // err is the faded last error (a gap), not a measurement
  float s_max;                // visible line length
  bool  has_path;
  float path_x[PATH_N], path_s[PATH_N];  // fitted curve (x, s) in half-width units
  float path_px[PATH_N], path_py[PATH_N];  // the same in picture pixels, for drawing
  bool  has_target;
  float target_x, target_s, target_px, target_py;
  int   npts;
  float pts_x[MAX_BANDS], pts_y[MAX_BANDS];  // traced points in picture pixels
  int   roi_x0, roi_y0, roi_x1, roi_y1;
  float peak;                 // line strength (top-hat response) of this frame
};

class Tracker {
 public:
  Params p;
  Tracker() { reset(); }
  void reset();
  // g: w*h grey pixels, row-major. now: seconds on any steady clock. Takes about 5-10 ms on an ESP32 at 320x240.
  void find(const uint8_t* g, int w, int h, float now, Result& out);

 private:
  struct Pt { float x, y, w; };
  struct Trace {
    bool valid; int n; Pt pts[MAX_BANDS]; int sideways; bool has_cut; float cut;
  };
  struct Pred { float x, slope; };

  // tracking state (_trk and _edge of the Python code)
  bool  trk_ok_; float trk_seen_, trk_err_, trk_a_, trk_b_; int trk_side_; bool trk_has_w_; float trk_w_;
  int   edge_side_; float edge_until_;

  // working buffers: d_ = half-resolution top-hat, t1_/t2_ = scratch, later the line mask
  uint8_t d_[MAX_HW * MAX_HH], t1_[MAX_HW * MAX_HH], t2_[MAX_HW * MAX_HH];
  int hh_, ww_;

  void roiRect(int w, int h, int& y0, int& y1, int& x0, int& x1) const;
  void darkMap(const uint8_t* g, int w, int rx0, int ry0, int rw, int rh);
  Trace trace(const Pred* pred, bool has_w, float width);
  bool probeStraight(const int* rows, int i, float xp, float wmax) const;
  int  holdSide(int want, float now);
};

}  // namespace trk
