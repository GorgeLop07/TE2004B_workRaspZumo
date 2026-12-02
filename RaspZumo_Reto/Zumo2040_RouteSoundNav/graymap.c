#include "graymap.h"

int graymap_plan(float x0, float x1, float y0, float y1, float lane_mm, int passes, float out[][2], int max_pts)
{
    if (lane_mm <= 0.0f || x1 <= x0 || y1 <= y0) return 0;
    int n = 0;
    for (int p = 0; p < passes; ++p) {
        bool along_x = (p % 2) == 0;
        float off = ((p / 2) % 2) ? 0.5f * lane_mm : 0.0f;
        float v0 = along_x ? y0 : x0, v1 = along_x ? y1 : x1;    /* lanes are spread over this axis */
        float a0 = along_x ? x0 : y0, a1 = along_x ? x1 : y1;    /* and run along this one        */
        int k = 0;
        for (float v = v0 + off; v <= v1 + 0.5f && n + 2 <= max_pts; v += lane_mm, ++k) {
            float s = (k % 2 == 0) ? a0 : a1, e = (k % 2 == 0) ? a1 : a0;
            out[n][0] = along_x ? s : v; out[n][1] = along_x ? v : s; ++n;
            out[n][0] = along_x ? e : v; out[n][1] = along_x ? v : e; ++n;
        }
    }
    return n;
}
