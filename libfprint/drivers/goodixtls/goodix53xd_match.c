/*
 * Correlation matcher for the small Goodix 53xd sensor.
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 */

#include "goodix53xd_match.h"

#include <complex.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define W G53_SAMPLE_W
#define H G53_SAMPLE_H
#define N 128                  /* FFT size on both axes */
#define MAX_DY (N - H)         /* larger vertical shifts would wrap around */
#define ROT_MAX 20             /* degrees */
#define ROT_STEP 2
#define SCALE 40.f             /* sample units per normalised ridge sigma */
#define MASK_LEVEL 3400.f      /* finger contact is darker than this (12 bit) */
#define EDGE 3                 /* unreliable border pixels */
#define BANDPASS_LO 1.5f    /* sigma: suppresses pixel noise */
#define BANDPASS_HI 4.0f    /* sigma: removes shading */
#define NORM_SIGMA 6.0f
#define FPN_SIGMA 3.0f
#define MASK_K 9

typedef float complex cf;

/* ------------------------------------------------------------------ */
/* Preprocessing                                                       */

static int
cmp_float (const void *a, const void *b)
{
  const float fa = *(const float *) a, fb = *(const float *) b;

  return (fa > fb) - (fa < fb);
}

/* 1-D convolution along rows (axis 1) or columns (axis 0) with mirrored
 * edges (d c b a | a b c d | d c b a), like scipy.ndimage's default. */
static int
mirror (int i, int n)
{
  while (i < 0 || i >= n)
    i = i < 0 ? -i - 1 : 2 * n - i - 1;
  return i;
}

static void
convolve_axis (const float *in, float *out, const float *k, int r, int axis)
{
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++)
      {
        float s = 0;

        for (int j = -r; j <= r; j++)
          s += k[j + r] * (axis ? in[mirror (x + j, W) + y * W]
                                : in[x + mirror (y + j, H) * W]);
        out[x + y * W] = s;
      }
}

static void
separable (const float *in, float *out, const float *k, int r)
{
  float tmp[W * H];

  convolve_axis (in, tmp, k, r, 1);
  convolve_axis (tmp, out, k, r, 0);
}

static void
gauss_filter (const float *in, float *out, float sigma)
{
  const int r = (int) (4.f * sigma + 0.5f);
  float k[2 * 24 + 1], sum = 0;

  g_assert (r <= 24);
  for (int j = -r; j <= r; j++)
    sum += k[j + r] = expf (-0.5f * j * j / (sigma * sigma));
  for (int j = 0; j <= 2 * r; j++)
    k[j] /= sum;
  separable (in, out, k, r);
}

static void
box_filter (const float *in, float *out, int size)
{
  const int r = size / 2;
  float k[2 * 24 + 1];

  for (int j = 0; j <= 2 * r; j++)
    k[j] = 1.f / size;
  separable (in, out, k, r);
}

static float
median (float *v, int n)
{
  qsort (v, n, sizeof (float), cmp_float);
  return n % 2 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2;
}

/* Remove fixed column, then row, offsets that are not part of the ridges. */
static void
remove_line_noise (float *d)
{
  float hp[W * H], s[W * H], v[H > W ? H : W];

  gauss_filter (d, s, FPN_SIGMA);
  for (int i = 0; i < W * H; i++)
    hp[i] = d[i] - s[i];
  for (int x = 0; x < W; x++)
    {
      float med;
      for (int y = 0; y < H; y++)
        v[y] = hp[x + y * W];
      med = median (v, H);
      for (int y = 0; y < H; y++)
        d[x + y * W] -= med;
    }

  gauss_filter (d, s, FPN_SIGMA);
  for (int i = 0; i < W * H; i++)
    hp[i] = d[i] - s[i];
  for (int y = 0; y < H; y++)
    {
      float med;
      memcpy (v, hp + y * W, sizeof (float) * W);
      med = median (v, W);
      for (int x = 0; x < W; x++)
        d[x + y * W] -= med;
    }
}

void
g53_sample_from_frame (const guint16 *frame, guint8 *sample)
{
  float d[W * H], t[W * H], m[W * H], row[W];

  for (int i = 0; i < W * H; i++)
    d[i] = 4095.f - frame[i];

  /* The outer rows/columns are unreliable (the outermost reads 0). */
  for (int y = 0; y < EDGE; y++)
    {
      memcpy (d + y * W, d + EDGE * W, sizeof (float) * W);
      memcpy (d + (H - 1 - y) * W, d + (H - 1 - EDGE) * W, sizeof (float) * W);
    }
  for (int y = 0; y < H; y++)
    for (int x = 0; x < EDGE; x++)
      {
        d[x + y * W] = d[EDGE + y * W];
        d[W - 1 - x + y * W] = d[W - 1 - EDGE + y * W];
      }

  /* Even and odd rows differ in gain: normalise each row on its own. */
  for (int y = 0; y < H; y++)
    {
      float med, mad;

      memcpy (row, d + y * W, sizeof (row));
      med = median (row, W);
      for (int x = 0; x < W; x++)
        row[x] = fabsf (d[x + y * W] - med);
      mad = median (row, W) + 1;
      for (int x = 0; x < W; x++)
        d[x + y * W] = (d[x + y * W] - med) / mad;
    }

  remove_line_noise (d);

  /* Difference of Gaussians: keep the ridge frequency only. */
  gauss_filter (d, t, BANDPASS_LO);
  gauss_filter (d, m, BANDPASS_HI);
  for (int i = 0; i < W * H; i++)
    t[i] -= m[i];

  /* Local contrast normalisation. */
  for (int i = 0; i < W * H; i++)
    d[i] = t[i] * t[i];
  gauss_filter (d, m, NORM_SIGMA);
  for (int i = 0; i < W * H; i++)
    t[i] /= sqrtf (m[i] + 1e-6f);

  /* Contact mask from the raw brightness. */
  for (int i = 0; i < W * H; i++)
    d[i] = frame[i];
  box_filter (d, m, MASK_K);

  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++)
      {
        const int i = x + y * W;

        if (y < EDGE || y >= H - EDGE || x < EDGE || x >= W - EDGE ||
            m[i] >= MASK_LEVEL)
          sample[i] = 0;
        else
          sample[i] = (guint8) CLAMP (lrintf (t[i] * SCALE + 128.f), 1, 255);
      }
}

float
g53_sample_quality (const guint8 *sample)
{
  /* Mean ridge orientation coherence of the structure tensor: close to 1
   * for clear parallel ridges, low for blobs and noise. */
  static const float smooth[3] = { 1, 2, 1 }, diff[3] = { -1, 0, 1 };
  float v[W * H], t[W * H], gx[W * H], gy[W * H], xx[W * H], yy[W * H], xy[W * H];
  double sum = 0;
  int n = 0;

  for (int i = 0; i < W * H; i++)
    v[i] = sample[i] ? sample[i] - 128.f : 0.f;

  /* Sobel, like scipy.ndimage.sobel: derivative on one axis, [1 2 1] on the other. */
  convolve_axis (v, t, diff, 1, 1);
  convolve_axis (t, gx, smooth, 1, 0);
  convolve_axis (v, t, smooth, 1, 1);
  convolve_axis (t, gy, diff, 1, 0);

  for (int i = 0; i < W * H; i++)
    {
      v[i] = gx[i] * gx[i];
      t[i] = gy[i] * gy[i];
    }
  gauss_filter (v, xx, 4.f);
  gauss_filter (t, yy, 4.f);
  for (int i = 0; i < W * H; i++)
    v[i] = gx[i] * gy[i];
  gauss_filter (v, xy, 4.f);

  for (int y = 8; y < H - 8; y++)
    for (int x = 8; x < W - 8; x++)
      {
        const int i = x + y * W;
        const float d = xx[i] - yy[i];

        sum += sqrtf (d * d + 4.f * xy[i] * xy[i]) / (xx[i] + yy[i] + 1e-6f);
        n++;
      }
  return (float) (sum / n);
}

guint
g53_sample_coverage (const guint8 *sample)
{
  guint n = 0;

  for (int i = 0; i < W * H; i++)
    n += sample[i] != 0;
  return n;
}

/* ------------------------------------------------------------------ */
/* FFT (radix 2, N x N)                                                */

typedef struct
{
  cf      tw[N / 2];
  guint16 rev[N];
} FftPlan;

static void
plan_init (FftPlan *p)
{
  int bits = 0;

  while ((1 << bits) < N)
    bits++;
  for (int k = 0; k < N / 2; k++)
    p->tw[k] = cexpf (-2.0f * (float) M_PI * I * k / N);
  for (int i = 0; i < N; i++)
    {
      int r = 0;
      for (int b = 0; b < bits; b++)
        r |= ((i >> b) & 1) << (bits - 1 - b);
      p->rev[i] = r;
    }
}

static void
fft_1d (cf *a, const FftPlan *p, gboolean inverse)
{
  for (int i = 0; i < N; i++)
    {
      int j = p->rev[i];
      if (i < j)
        {
          cf t = a[i];
          a[i] = a[j];
          a[j] = t;
        }
    }
  for (int len = 2; len <= N; len <<= 1)
    {
      const int half = len / 2, step = N / len;

      for (int i = 0; i < N; i += len)
        for (int k = 0; k < half; k++)
          {
            cf w = p->tw[k * step];
            cf u, v;

            if (inverse)
              w = conjf (w);
            u = a[i + k];
            v = a[i + k + half] * w;
            a[i + k] = u + v;
            a[i + k + half] = u - v;
          }
    }
}

static void
fft_2d (cf *a, const FftPlan *p, gboolean inverse)
{
  cf col[N];

  for (int y = 0; y < N; y++)
    fft_1d (a + y * N, p, inverse);
  for (int x = 0; x < N; x++)
    {
      for (int y = 0; y < N; y++)
        col[y] = a[x + y * N];
      fft_1d (col, p, inverse);
      for (int y = 0; y < N; y++)
        a[x + y * N] = col[y];
    }
}

/*
 * Spectra of a real image v and its mask m, computed with one complex FFT
 * of v + i*m and split using Hermitian symmetry.
 */
static void
spectra (const float *v, const float *m, cf *V, cf *M, cf *z, const FftPlan *p)
{
  memset (z, 0, sizeof (cf) * N * N);
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++)
      z[x + y * N] = v[x + y * W] + I * m[x + y * W];
  fft_2d (z, p, FALSE);
  for (int ky = 0; ky < N; ky++)
    for (int kx = 0; kx < N; kx++)
      {
        const cf a = z[kx + ky * N];
        const cf b = conjf (z[(N - kx) % N + ((N - ky) % N) * N]);

        V[kx + ky * N] = (a + b) * 0.5f;
        M[kx + ky * N] = (a - b) * -0.5f * I;
      }
}

/* ------------------------------------------------------------------ */
/* Matching                                                            */

static void
unpack (const guint8 *s, float *v, float *m)
{
  for (int i = 0; i < W * H; i++)
    {
      m[i] = s[i] != 0;
      v[i] = s[i] ? (s[i] - 128.f) / SCALE : 0.f;
    }
}

/* Rotate a sample about its centre; pixels that need masked input are masked. */
static void
rotate (const guint8 *s, float deg, float *v, float *m)
{
  const float rad = deg * (float) M_PI / 180.f;
  const float c = cosf (rad), sn = sinf (rad);
  const float cx = (W - 1) / 2.f, cy = (H - 1) / 2.f;

  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++)
      {
        const float sx = c * (x - cx) + sn * (y - cy) + cx;
        const float sy = -sn * (x - cx) + c * (y - cy) + cy;
        const int x0 = (int) floorf (sx), y0 = (int) floorf (sy);
        const int i = x + y * W;
        float fx, fy;
        guint8 a, b, cc, d;

        v[i] = m[i] = 0;
        if (x0 < 0 || y0 < 0 || x0 + 1 >= W || y0 + 1 >= H)
          continue;
        a = s[x0 + y0 * W];
        b = s[x0 + 1 + y0 * W];
        cc = s[x0 + (y0 + 1) * W];
        d = s[x0 + 1 + (y0 + 1) * W];
        if (!a || !b || !cc || !d)
          continue;
        fx = sx - x0;
        fy = sy - y0;
        v[i] = ((1 - fy) * ((1 - fx) * a + fx * b) +
                fy * ((1 - fx) * cc + fx * d) - 128.f) / SCALE;
        m[i] = 1;
      }
}

/* Exact masked NCC with the probe shifted by (dy, dx). */
static float
ncc_at (const float *a, const float *ma, const float *b, const float *mb,
        int dy, int dx, guint *n_out)
{
  double sab = 0, saa = 0, sbb = 0;
  guint n = 0;

  for (int y = MAX (0, dy); y < MIN (H, H + dy); y++)
    for (int x = MAX (0, dx); x < MIN (W, W + dx); x++)
      {
        const int i = x + y * W, j = (x - dx) + (y - dy) * W;

        if (ma[i] == 0 || mb[j] == 0)
          continue;
        sab += a[i] * b[j];
        saa += a[i] * a[i];
        sbb += b[j] * b[j];
        n++;
      }
  *n_out = n;
  if (n == 0 || saa <= 0 || sbb <= 0)
    return -1;
  return sab / sqrt (saa * sbb);
}

/*
 * Chance correlations between unrelated ridge patterns grow as the overlap
 * shrinks (fewer independent samples), so small overlaps are discounted.
 */
static inline float
overlap_weight (float overlap, guint full_overlap)
{
  if (overlap >= full_overlap)
    return 1.f;
  return sqrtf (overlap / full_overlap);
}

gfloat
g53_match (const guint8 *templates,
           guint         n_templates,
           const guint8 *probe,
           guint         min_overlap,
           guint         full_overlap,
           gfloat        stop_at)
{
  g_autofree FftPlan *plan = g_new (FftPlan, 1);
  g_autofree cf *TA = g_new (cf, (gsize) N * N * n_templates);
  g_autofree cf *TM = g_new (cf, (gsize) N * N * n_templates);
  g_autofree cf *PB = g_new (cf, N * N);
  g_autofree cf *PM = g_new (cf, N * N);
  g_autofree cf *z = g_new (cf, N * N);
  g_autofree float *ta = g_new (float, (gsize) W * H * n_templates);
  g_autofree float *tm = g_new (float, (gsize) W * H * n_templates);
  float pb[W * H], pm[W * H];
  float best = -1;

  if (n_templates == 0)
    return -1;

  plan_init (plan);
  for (guint t = 0; t < n_templates; t++)
    {
      unpack (templates + (gsize) t * W * H, ta + (gsize) t * W * H,
              tm + (gsize) t * W * H);
      spectra (ta + (gsize) t * W * H, tm + (gsize) t * W * H,
               TA + (gsize) t * N * N, TM + (gsize) t * N * N, z, plan);
    }

  /* Rotations 0, +2, -2, +4, ... : genuine placements are usually close. */
  for (int r = 0; r <= 2 * (ROT_MAX / ROT_STEP); r++)
    {
      const float deg = (r % 2 ? 1 : -1) * ((r + 1) / 2) * ROT_STEP;

      rotate (probe, deg, pb, pm);
      spectra (pb, pm, PB, PM, z, plan);

      for (guint t = 0; t < n_templates; t++)
        {
          const cf *A = TA + (gsize) t * N * N, *MA = TM + (gsize) t * N * N;
          const float *a = ta + (gsize) t * W * H, *ma = tm + (gsize) t * W * H;
          float cbest = -2;
          int bdy = 0, bdx = 0;

          /* ab + i*overlap in one inverse transform. */
          for (int k = 0; k < N * N; k++)
            z[k] = A[k] * conjf (PB[k]) + I * (MA[k] * conjf (PM[k]));
          fft_2d (z, plan, TRUE);

          for (int iy = 0; iy < N; iy++)
            {
              const int dy = iy < N / 2 ? iy : iy - N;

              if (ABS (dy) > MAX_DY)
                continue;
              for (int ix = 0; ix < N; ix++)
                {
                  const int dx = ix < N / 2 ? ix : ix - N;
                  const cf v = z[ix + iy * N];
                  const float ov = cimagf (v) / (N * N);
                  float c;

                  if (ov < min_overlap)
                    continue;
                  c = crealf (v) / cimagf (v) * overlap_weight (ov, full_overlap);
                  if (c > cbest)
                    {
                      cbest = c;
                      bdy = dy;
                      bdx = dx;
                    }
                }
            }
          if (cbest < -1)
            continue;

          /* Refine exactly around the coarse peak. */
          for (int ddy = -1; ddy <= 1; ddy++)
            for (int ddx = -1; ddx <= 1; ddx++)
              {
                guint n;
                float c = ncc_at (a, ma, pb, pm, bdy + ddy, bdx + ddx, &n);

                c *= overlap_weight (n, full_overlap);
                if (n >= min_overlap && c > best)
                  best = c;
              }
          if (best >= stop_at)
            return best;
        }
    }

  return best;
}
