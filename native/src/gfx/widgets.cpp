#include "widgets.h"
#include <MSFS/MSFS.h>
#include <MSFS/MSFS_Render.h>
#include <MSFS/Render/nanovg.h>
#include <algorithm>
#include <cmath>
#include <vector>

namespace dh8 {
namespace w {

void digitstape(int img, float x, float y, float w, float h, double value, int digits, int frac, bool leading, bool sign,
                bool allowNonRound) {
  int iw, ih;
  if (!g::tex_size(img, iw, ih)) return;
  float tileW = (float)iw, tileH = ih / 14.f;
  double v = std::fabs(value) * std::pow(10.0, frac);
  if (allowNonRound) v = std::floor(v + 0.5);
  float posX = x + w - tileW + 15;
  float digitW = (tileW + h) * 0.35f - 4, digitH = (tileH + h) * 0.35f;
  if (frac > 0) {
    float ty = 13 * tileH;
    g::tex_part(img, posX - tileW * frac, y, tileW, 100, 0, ty, 1, tileH);
  }
  double prev = 0;
  int n = digits;
  if (sign) n--;
  for (int i = 1; i <= n; i++) {
    double d = std::fmod(v, 10.0);
    if (prev > 9.5) d += 1;
    prev = d;
    v = std::floor(v / 10);
    float ty = (float)((10 - d + 1) * tileH);
    ty = ih - ty - 14;
    g::tex_part(img, posX, y, digitW, digitH, 0, ty, tileW, tileH);
    posX -= digitW;
    if (frac == i) posX -= digitW;
    if (i > frac && !leading && v == 0) break;
  }
  if (sign && value < 0) {
    float ty = ih - 14 * tileH - 14;
    g::tex_part(img, posX, y, digitW, digitH, 0, ty, tileW, tileH);
  }
}

void needle(int img, float deg, float x, float y, float w, float h, g::Col c) {
  int iw, ih;
  if (!g::tex_size(img, iw, ih)) return;
  float mx = (float)(iw > ih ? iw : ih);
  float rw = iw / mx * w, rh = ih / mx * h;
  g::tex_rot(img, deg, x + (w - rw) / 2, y + (h - rh) / 2, rw, rh, c);
}

void lcd(float x, float y, float w, float h) {
  g::rect(x, y, w, h, g::rgba(0.11f, 0.13f, 0.19f, 0.045f));
  for (int i = 0; i < 7; i++) {
    float f = 1 - i / 7.f, a = 0.032f * f * f, t = h * 0.010f, d = i * t;
    g::Col c = g::rgba(0.16f, 0.19f, 0.27f, a);
    g::rect(x + d, y + d, t, h - 2 * d, c); g::rect(x + w - d - t, y + d, t, h - 2 * d, c);
    g::rect(x + d, y + d, w - 2 * d, t, c); g::rect(x + d, y + h - d - t, w - 2 * d, t, c);
  }
}
void glass(float x, float y, float w, float h) {
  const int n = 24;
  for (int i = 0; i < n; i++) {
    float f = (float)i / n;
    g::rect(x, y + h * (1 - (i + 1) / (float)n * 0.45f), w, h * 0.45f / n + 0.5f, g::rgba(0.85f, 0.9f, 1, 0.07f * (1 - f) * (1 - f)));
  }
  for (int j = 0; j <= 5; j++) {
    float bw = w * (0.05f + j * 0.028f), x0 = x + w * 0.08f - j * w * 0.014f;
    float q[8] = {x0, y + h, x0 + bw, y + h, x0 + bw + h * 0.55f, y, x0 + h * 0.55f, y};
    g::poly(q, 4, g::rgba(1, 1, 1, 0.02f * (1 - j / 6.f)));
  }
  for (int i = 0; i <= 9; i++) g::circle(x + w * 0.80f, y + h * 0.84f, h * (0.05f + i * 0.022f), true, g::rgba(1, 1, 1, 0.012f * (1 - i / 10.f)));
  for (int i = 0; i <= 5; i++) g::rect(x, y + h - (i + 1) * h * 0.012f, w, h * 0.012f, g::rgba(0, 0, 0, 0.11f * (1 - i / 6.f)));
  for (int i = 0; i <= 7; i++) {
    float a = 0.05f * (1 - i / 8.f), d = i * h * 0.007f, t = h * 0.007f;
    g::Col c = g::rgba(0, 0, 0, a);
    g::rect(x + d, y + d, t, h - 2 * d, c); g::rect(x + w - d - t, y + d, t, h - 2 * d, c);
    g::rect(x + d, y + d, w - 2 * d, t, c);
  }
}

void lcd_glass(float x, float y, float w, float h) {
  static struct { int img = 0; NVGcontext *vg = nullptr; unsigned ep = 0; float w = 0, h = 0; } P[2];
  NVGcontext *vg = g::vg(); if (!vg || w < 8 || h < 8) return;
  auto &p = (P[0].w == w && P[0].h == h) || P[0].w == 0 ? P[0] : P[1];
  if (p.img <= 0 || p.vg != vg || p.ep != g::cache_ctx() || p.w != w || p.h != h) {
    const int W = (int)(w / 2), H = (int)(h / 2); std::vector<float> A((size_t)(W * H * 4), 0.f);
    auto over = [&](int i, int j, float cv, float r, float gr, float b, float a) { a *= cv; if (a <= 0) return; float *q = &A[(size_t)((j * W + i) * 4)]; q[0] = q[0] * (1 - a) + r * a; q[1] = q[1] * (1 - a) + gr * a; q[2] = q[2] * (1 - a) + b * a; q[3] = q[3] * (1 - a) + a; };
    const float sx = w / W, sy = h / H; auto lim = [](float v) { return v < 0 ? 0.f : v > 1 ? 1.f : v; };
    auto rect = [&](float rx, float ry, float rw, float rh, float r, float gr, float b, float a) {
      const int i0 = std::max(0, (int)(rx / sx) - 1), i1 = std::min(W - 1, (int)((rx + rw) / sx) + 1), j0 = std::max(0, (int)(ry / sy) - 1), j1 = std::min(H - 1, (int)((ry + rh) / sy) + 1);
      for (int j = j0; j <= j1; j++) for (int i = i0; i <= i1; i++) over(i, j, lim(std::fmin((i + 1) * sx, rx + rw) / sx - std::fmax(i * sx, rx) / sx) * lim(std::fmin((j + 1) * sy, ry + rh) / sy - std::fmax(j * sy, ry) / sy), r, gr, b, a); };
    rect(0, 0, w, h, 0.11f, 0.13f, 0.19f, 0.045f);
    for (int i = 0; i < 7; i++) { const float f = 1 - i / 7.f, a = 0.032f * f * f, t = h * 0.010f, d = i * t;
      rect(d, d, t, h - 2 * d, .16f, .19f, .27f, a); rect(w - d - t, d, t, h - 2 * d, .16f, .19f, .27f, a); rect(d, d, w - 2 * d, t, .16f, .19f, .27f, a); rect(d, h - d - t, w - 2 * d, t, .16f, .19f, .27f, a); }
    for (int i = 0; i < 24; i++) { const float f = i / 24.f; rect(0, h * (1 - (i + 1) / 24.f * 0.45f), w, h * 0.45f / 24 + 0.5f, .85f, .9f, 1, 0.07f * (1 - f) * (1 - f)); }
    for (int k = 0; k <= 5; k++) { const float bw = w * (0.05f + k * 0.028f), x0 = w * 0.08f - k * w * 0.014f;      // slanted band: x0 .. x0 + bw at the top, h * 0.55 further right at the bottom
      for (int j = 0; j < H; j++) { const float l = x0 + (h - (j + .5f) * sy) * 0.55f; for (int i = std::max(0, (int)(l / sx) - 1); i < W && i * sx < l + bw + sx; i++) over(i, j, lim(std::fmin((i + 1) * sx, l + bw) / sx - std::fmax(i * sx, l) / sx), 1, 1, 1, 0.02f * (1 - k / 6.f)); } }
    for (int k = 0; k <= 9; k++) { const float cx = w * 0.80f, cy = h * 0.84f, r = h * (0.05f + k * 0.022f); for (int j = 0; j < H; j++) for (int i = 0; i < W; i++) { const float d = std::hypot((i + .5f) * sx - cx, (j + .5f) * sy - cy); if (d < r + sx) over(i, j, lim((r - d) / sx + .5f), 1, 1, 1, 0.012f * (1 - k / 10.f)); } }
    for (int i = 0; i <= 5; i++) rect(0, h - (i + 1) * h * 0.012f, w, h * 0.012f, 0, 0, 0, 0.11f * (1 - i / 6.f));
    for (int i = 0; i <= 7; i++) { const float a = 0.05f * (1 - i / 8.f), d = i * h * 0.007f, t = h * 0.007f; rect(d, d, t, h - 2 * d, 0, 0, 0, a); rect(w - d - t, d, t, h - 2 * d, 0, 0, 0, a); rect(d, d, w - 2 * d, t, 0, 0, 0, a); }
    std::vector<unsigned char> B((size_t)(W * H * 4)); unsigned rnd = 77;      // a little noise instead of steps
    for (size_t i = 0; i < B.size(); i++) { if (i % 4 == 0) rnd = rnd * 1103515245u + 12345u; const float v = A[i] * 255 + ((rnd >> 16 & 255) / 255.f); B[i] = (unsigned char)(v > 255 ? 255 : v); }
    if (p.img > 0 && p.vg == vg && p.ep == g::cache_ctx()) nvgDeleteImage(vg, p.img);
    p.img = nvgCreateImageRGBA(vg, W, H, NVG_IMAGE_PREMULTIPLIED, B.data()); p.vg = vg; p.ep = g::cache_ctx(); p.w = w; p.h = h;
  }
  if (p.img <= 0) { lcd(x, y, w, h); glass(x, y, w, h); return; }
  nvgBeginPath(vg); nvgRect(vg, x, y, w, h); nvgFillPaint(vg, nvgImagePattern(vg, x, y, w, h, 0, p.img, 1)); nvgFill(vg);
}

}  // namespace w
}  // namespace dh8
