/*
 * Correlation matcher for the small Goodix 53xd sensor.
 *
 * The 64x80 sensor (~6x7 mm) sees too few minutiae for NBIS/bozorth3, so
 * samples are matched by normalised cross-correlation of band-passed ridge
 * images over all translations and a range of rotations.
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 */

#pragma once

#include <glib.h>

#define G53_SAMPLE_W 64
#define G53_SAMPLE_H 80
#define G53_SAMPLE_SIZE (G53_SAMPLE_W * G53_SAMPLE_H)

/*
 * Turn a raw 12-bit frame (row-major, 64x80) into an 8-bit sample:
 * 0 = no finger contact (masked), 1..255 = band-passed, locally normalised
 * ridge signal centred at 128.
 */
void g53_sample_from_frame (const guint16 *frame, guint8 *sample);

/* Ridge clarity of a sample, 0..1 (orientation coherence). */
float g53_sample_quality (const guint8 *sample);

/* Number of non-masked pixels in a sample. */
guint g53_sample_coverage (const guint8 *sample);

/*
 * Best normalised correlation of @probe against any of the @n_templates
 * samples (each G53_SAMPLE_SIZE bytes, contiguous). Translations need at
 * least @min_overlap common pixels; scores of overlaps below @full_overlap
 * are scaled by sqrt(overlap / full_overlap). Stops early once @stop_at is
 * reached.
 * Returns -1 if nothing overlapped enough.
 */
gfloat g53_match (const guint8 *templates,
                  guint         n_templates,
                  const guint8 *probe,
                  guint         min_overlap,
                  guint         full_overlap,
                  gfloat        stop_at);
