// PC test harness for lib/tracker: runs the C++ tracker over a recorded sequence of frames and prints one line per frame.
//   golden <frames.bin> [name=value ...]
// frames.bin = repeated { float32 now_seconds, 320*240 bytes of grey picture }. See tools/golden.py.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../lib/tracker/tracker.h"

int main(int argc, char** argv) {
  if (argc < 2) { fprintf(stderr, "usage: golden frames.bin [name=value ...]\n"); return 2; }
  static trk::Tracker T;
  for (int i = 2; i < argc; i++) {
    char* eq = strchr(argv[i], '=');
    if (!eq) continue;
    *eq = 0;
    const char* k = argv[i]; const float v = (float)atof(eq + 1);
    trk::Params& p = T.p;
    if (!strcmp(k, "LINE_MODE")) p.line_mode = (int)v;
    else if (!strcmp(k, "LINE_MIN_Y")) p.line_min_y = v;
    else if (!strcmp(k, "ROI_TOP")) p.roi_top = (int)v;
    else if (!strcmp(k, "ROI_BOTTOM")) p.roi_bottom = (int)v;
    else if (!strcmp(k, "ROI_LEFT")) p.roi_left = (int)v;
    else if (!strcmp(k, "ROI_RIGHT")) p.roi_right = (int)v;
    else if (!strcmp(k, "TOPHAT_K")) p.tophat_k = (int)v;
    else if (!strcmp(k, "MIN_AREA")) p.min_area = (int)v;
    else if (!strcmp(k, "MIN_CONTRAST")) p.min_contrast = v;
    else if (!strcmp(k, "THRESH_FRAC")) p.thresh_frac = v;
    else if (!strcmp(k, "LOOKAHEAD")) p.lookahead = v;
    else if (!strcmp(k, "COAST_S")) p.coast_s = v;
    else if (!strcmp(k, "BANDS")) p.bands = (int)v;
    else { fprintf(stderr, "unknown param %s\n", k); return 2; }
  }
  FILE* f = fopen(argv[1], "rb");
  if (!f) { perror("open"); return 2; }
  static uint8_t img[320 * 240];
  trk::Result R;
  for (;;) {
    float now;
    if (fread(&now, 4, 1, f) != 1) break;
    if (fread(img, 1, sizeof img, f) != sizeof img) break;
    T.find(img, 320, 240, now, R);
    printf("%d %.6f %d %.6f %d %.6f %.6f %d %.6f %.6f %d %.6f %.6f %.6f %d\n", R.has_err, R.err, R.has_near, R.near_err,
           R.has_far, R.far_err, R.corner, R.edge, R.heading, R.curv, R.coast, R.s_max, R.target_x, R.target_s, R.npts);
  }
  fclose(f);
  return 0;
}
