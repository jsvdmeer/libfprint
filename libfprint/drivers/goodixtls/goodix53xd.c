// Goodix Tls driver for libfprint

// Copyright (C) 2021 Alexander Meiler <alex.meiler@protonmail.com>
// Copyright (C) 2021 Matthieu CHARETTE <matthieu.charette@gmail.com>
// Copyright (C) 2021 Michael Teuscher <michael.teuscher@pm.me>

// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Lesser General Public
// License as published by the Free Software Foundation; either
// version 2.1 of the License, or (at your option) any later version.

// This library is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
// Lesser General Public License for more details.

// You should have received a copy of the GNU Lesser General Public
// License along with this library; if not, write to the Free Software
// Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA

#include "fp-device.h"
#include "fp-image-device.h"
#include "fp-image.h"
#include "fpi-assembling.h"
#include "fpi-context.h"
#include "fpi-image-device.h"
#include "fpi-image.h"
#include "fpi-ssm.h"
#include "glibconfig.h"
#include "gusb/gusb-device.h"
#include <stdio.h>
#include <stdlib.h>
#define FP_COMPONENT "goodixtls53xd"

#include <glib.h>
#include <glib/gstdio.h>
#include <sys/stat.h>
#include <string.h>

#include "drivers_api.h"
#include "goodix.h"
#include "goodix_proto.h"
#include "goodix53xd.h"
#include "goodix53xd_match.h"

#include <math.h>

#define GOODIX53XD_WIDTH 64
#define GOODIX53XD_HEIGHT 80
#define GOODIX53XD_SCAN_WIDTH 64
#define GOODIX53XD_FRAME_SIZE (GOODIX53XD_WIDTH * GOODIX53XD_HEIGHT)
// For every 4 pixels there are 6 bytes and there are 8 extra start bytes and 5
// extra end
#define GOODIX53XD_RAW_FRAME_SIZE                                               \
    ((GOODIX53XD_HEIGHT * GOODIX53XD_SCAN_WIDTH) / 4 * 6)

#define GOODIX53XD_IMAGE_SCALE 2
#define GOODIX53XD_IMAGE_WIDTH (GOODIX53XD_WIDTH * GOODIX53XD_IMAGE_SCALE)
#define GOODIX53XD_IMAGE_HEIGHT (GOODIX53XD_HEIGHT * GOODIX53XD_IMAGE_SCALE)

// Software finger detection, see the scan section. Overridable through the
// environment of fprintd for calibration.
#define GOODIX53XD_BLOCK 8                    // block edge in pixels
// Measured on a 27c6:538d: empty sensor mean ~3945 / grad ~79,
// finger mean ~1700 / grad ~171 (12-bit pixels).
#define GOODIX53XD_BLOCK_GRAD_DEFAULT 115     // ridge energy for a "covered" block
#define GOODIX53XD_BLOCK_MEAN_MAX_DEFAULT 3200 // a covered block is darker than this
#define GOODIX53XD_MIN_COVER_PCT_DEFAULT 40   // covered blocks needed for a finger
#define GOODIX53XD_FDT_TIMEOUT_MS 1500
#define GOODIX53XD_OFF_POLL_MS 100
// Give up waiting for the finger to lift after this long (a smudge or a
// resting finger must not block the action forever).
#define GOODIX53XD_OFF_MAX_MS 5000
// Finger-off uses a lower coverage than finger-on (hysteresis).
#define GOODIX53XD_OFF_COVER_PCT 20
// Contact gets firmer during the first few hundred ms; capture after that.
#define GOODIX53XD_SETTLE_MS_DEFAULT 250

// Correlation matcher (see goodix53xd_match.c)
#define GOODIX53XD_SAMPLE_KEY "goodix53xd-sample"
#define GOODIX53XD_PRINT_VERSION 1
#define GOODIX53XD_ENROLL_STAGES 20
#define GOODIX53XD_MAX_SAMPLES 30
#define GOODIX53XD_MIN_COVERAGE 1500          // contact pixels for a usable scan
#define GOODIX53XD_MIN_OVERLAP 1200           // pixels in common for a match
#define GOODIX53XD_FULL_OVERLAP 3500          // smaller overlaps are discounted
#define GOODIX53XD_MATCH_THRESHOLD_DEFAULT 60 // percent correlation
// Ridge clarity (g53_sample_quality, percent) a scan needs; enrollment is stricter.
#define GOODIX53XD_ENROLL_QUALITY_DEFAULT 45
#define GOODIX53XD_VERIFY_QUALITY_DEFAULT 40
// Learning: a scan that matches with at least LEARN_THRESHOLD but below
// LEARN_DUPLICATE is kept next to the print (up to LEARN_MAX, oldest dropped).
#define GOODIX53XD_LEARN_THRESHOLD_DEFAULT 72
#define GOODIX53XD_LEARN_DUPLICATE 85
#define GOODIX53XD_LEARN_MAX 10
#define GOODIX53XD_LEARN_MAGIC "G53L"

typedef unsigned short Goodix53xdPix;

struct _FpiDeviceGoodixTls53XD {
  FpiDeviceGoodixTls parent;

  guint8* otp;

  FpiSsm* scan_ssm;
  gboolean finger_reported;
  gboolean waiting_finger_off;
  gboolean settling;          // finger seen, waiting for firm contact
  gboolean delay_pending;     // a delayed SSM state change is scheduled
  guint off_polls;            // frames polled while waiting for finger-off
  gboolean deactivating;

  // Last frame seen without a finger: the sensor's fixed pattern.
  Goodix53xdPix background[GOODIX53XD_FRAME_SIZE];
  gboolean has_background;
};

G_DECLARE_FINAL_TYPE(FpiDeviceGoodixTls53XD, fpi_device_goodixtls53xd, FPI,
                     DEVICE_GOODIXTLS53XD, FpiDeviceGoodixTls);

G_DEFINE_TYPE(FpiDeviceGoodixTls53XD, fpi_device_goodixtls53xd,
              FPI_TYPE_DEVICE_GOODIXTLS);

// ---- ACTIVE SECTION START ----

enum activate_states {
    ACTIVATE_READ_AND_NOP,
    ACTIVATE_ENABLE_CHIP,
    ACTIVATE_NOP,
    ACTIVATE_CHECK_FW_VER,
    ACTIVATE_CHECK_PSK,
    ACTIVATE_RESET,
    ACTIVATE_OTP,
    ACTIVATE_SET_MCU_IDLE,
    ACTIVATE_SET_MCU_CONFIG,
    ACTIVATE_NUM_STATES,
};

static void check_none(FpDevice *dev, gpointer user_data, GError *error) {
  if (error) {
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  fpi_ssm_next_state(user_data);
}

static const guint8 *
goodix53xd_get_tls_psk (FpDevice *dev, guint16 *length)
{
  /* goodix_53xd_psk_0 is the *hash* of the PSK that the device reports and
   * check_preset_psk_read() compares against. The TLS PSK itself is the one
   * that was flashed with goodix-fp-dump: 32 zero bytes. */
  static const guint8 tls_psk[32] = { 0 };

  if (length)
    *length = sizeof (tls_psk);

  return tls_psk;
}

static void check_firmware_version(FpDevice *dev, gchar *firmware,
                                   gpointer user_data, GError *error) {
  if (error) {
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  fp_dbg("Device firmware: \"%s\"", firmware);

  if (strcmp(firmware, GOODIX_53XD_FIRMWARE_VERSION)) {
    g_set_error(&error, G_IO_ERROR, G_IO_ERROR_INVALID_DATA,
                "Invalid device firmware: \"%s\"", firmware);
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  fpi_ssm_next_state(user_data);
}

static void check_reset(FpDevice *dev, gboolean success, guint16 number,
                        gpointer user_data, GError *error) {
  if (error) {
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  if (!success) {
    g_set_error(&error, G_IO_ERROR, G_IO_ERROR_FAILED,
                "Failed to reset device");
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  fp_dbg("Device reset number: %d", number);

  if (number != GOODIX_53XD_RESET_NUMBER) {
    g_set_error(&error, G_IO_ERROR, G_IO_ERROR_INVALID_DATA,
                "Invalid device reset number: %d", number);
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  fpi_ssm_next_state(user_data);
}

static void check_preset_psk_read(FpDevice *dev, gboolean success,
                                  guint32 flags, guint8 *psk, guint16 length,
                                  gpointer user_data, GError *error) {
  if (error) {
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  if (!success) {
    g_set_error(&error, G_IO_ERROR, G_IO_ERROR_FAILED,
                "Failed to read PSK from device");
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  fp_dbg("Device PSK length: %d", length);
  fp_dbg("Device PSK flags: 0x%08x", flags);

  if (flags != GOODIX_53XD_PSK_FLAGS) {
    g_set_error(&error, G_IO_ERROR, G_IO_ERROR_INVALID_DATA,
                "Invalid device PSK flags: 0x%08x", flags);
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  if (length != sizeof(goodix_53xd_psk_0)) {
    g_set_error(&error, G_IO_ERROR, G_IO_ERROR_INVALID_DATA,
                "Invalid device PSK length: %d", length);
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  if (memcmp(psk, goodix_53xd_psk_0, sizeof(goodix_53xd_psk_0))) {
    g_set_error(&error, G_IO_ERROR, G_IO_ERROR_INVALID_DATA,
                "Device PSK does not match expected value");
    fpi_ssm_mark_failed(user_data, error);
    return;
  }

  fpi_ssm_next_state(user_data);
}
static void check_idle(FpDevice* dev, gpointer user_data, GError* err)
{

    if (err) {
        fpi_ssm_mark_failed(user_data, err);
        return;
    }
    fpi_ssm_next_state(user_data);
}
static void check_config_upload(FpDevice* dev, gboolean success,
                                gpointer user_data, GError* error)
{
    if (error) {
        fpi_ssm_mark_failed(user_data, error);
    }
    else if (!success) {
        fpi_ssm_mark_failed(user_data,
                            g_error_new(FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO,
                                        "failed to upload mcu config"));
    }
    else {
        fpi_ssm_next_state(user_data);
    }
}
static void check_powerdown_scan_freq(FpDevice* dev, gboolean success,
                                      gpointer user_data, GError* error)
{
    if (error) {
        fpi_ssm_mark_failed(user_data, error);
    }
    else if (!success) {
        fpi_ssm_mark_failed(user_data,
                            g_error_new(FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO,
                                        "failed to set powerdown freq"));
    }
    else {
        fpi_ssm_next_state(user_data);
    }
}

enum otp_write_states {
    OTP_WRITE_1,
    OTP_WRITE_2,

    OTP_WRITE_NUM,
};

static void otp_write_run(FpiSsm* ssm, FpDevice* dev)
{
    /*FpiDeviceGoodixTls53XD* self = FPI_DEVICE_GOODIXTLS53XD(dev);
    switch (fpi_ssm_get_cur_state(ssm)) {
    case OTP_WRITE_1:
        guint8 sensor1[] = {0x0a, 0x02};
        goodix_send_write_sensor_register(
        dev, 0x022c, sensor1, check_none,
        ssm);
        break;
    case OTP_WRITE_2:
        guint8 sensor2[] = {0x0a, 0x03};
        goodix_send_write_sensor_register(
            dev, 0x022c, sensor2, check_none,
            ssm);
        fpi_ssm_next_state(ssm);
        break;
    }*/
}

static void read_otp_callback(FpDevice* dev, guint8* data, guint16 len,
                              gpointer ssm, GError* err)
{
    if (err) {
        fpi_ssm_mark_failed(ssm, err);
        return;
    }
    if (len < 64) {
        fpi_ssm_mark_failed(ssm, g_error_new(FP_DEVICE_ERROR,
                                             FP_DEVICE_ERROR_DATA_INVALID,
                                             "OTP is invalid (len: %d)", len));
        return;
    }
    FpiDeviceGoodixTls53XD* self = FPI_DEVICE_GOODIXTLS53XD(dev);
    g_free(self->otp);
    self->otp = g_memdup2(data, 64);
    fpi_ssm_next_state(ssm);
}

static void activate_run_state(FpiSsm* ssm, FpDevice* dev)
{

    switch (fpi_ssm_get_cur_state(ssm)) {
    case ACTIVATE_READ_AND_NOP: {
        GError* error = NULL;
        if (!goodix_send_nop_wakeup(dev, &error)) {
            fpi_ssm_mark_failed(ssm, error);
            break;
        }
        goodix_start_read_loop(dev);
        fpi_ssm_next_state_delayed(ssm, 50);
        break;
    }

    case ACTIVATE_ENABLE_CHIP:
      goodix_send_enable_chip(dev, TRUE, check_none, ssm);
      break;

    case ACTIVATE_NOP:
      goodix_send_nop(dev, check_none, ssm);
      break;

    case ACTIVATE_CHECK_FW_VER:
      goodix_send_firmware_version(dev, check_firmware_version, ssm);
      break;

    case ACTIVATE_CHECK_PSK:
      goodix_send_preset_psk_read(dev, GOODIX_53XD_PSK_FLAGS, 32,
                                  check_preset_psk_read, ssm);
      break;

    case ACTIVATE_RESET:
      goodix_send_reset(dev, TRUE, 20, check_reset, ssm);
      break;

    case ACTIVATE_OTP:
      goodix_send_read_otp(dev, read_otp_callback, ssm);
      break;

    case ACTIVATE_SET_MCU_IDLE:
        goodix_send_mcu_switch_to_idle_mode(dev, 20, check_idle, ssm);
        break;

    case ACTIVATE_SET_MCU_CONFIG:
        goodix_send_upload_config_mcu(dev, goodix_53xd_config,
                                      sizeof(goodix_53xd_config), NULL,
                                      check_config_upload, ssm);
        break;
    }
}

static void tls_activation_complete(FpDevice* dev, gpointer user_data,
                                    GError* error)
{
    if (error) {
        fp_err("failed to complete tls activation: %s", error->message);
        fpi_image_device_activate_complete(FP_IMAGE_DEVICE(dev), error);
        return;
    }
    FpImageDevice* image_dev = FP_IMAGE_DEVICE(dev);

    fpi_image_device_activate_complete(image_dev, error);
}

static void activate_complete(FpiSsm* ssm, FpDevice* dev, GError* error)
{
    G_DEBUG_HERE();
    if (!error)
        goodix_tls(dev, tls_activation_complete, NULL);
    else {
        fp_err("failed during activation: %s (code: %d)", error->message,
               error->code);
        fpi_image_device_activate_complete(FP_IMAGE_DEVICE(dev), error);
    }
}

// ---- ACTIVE SECTION END ----

// -----------------------------------------------------------------------------

// ---- SCAN SECTION START ----
//
// Flow per scan:
//   FDT_DOWN (arm) -> FDT_DOWN (wait, with timeout) -> FDT_MODE -> GET_IMG
//
// The finger-detect (FDT) interrupt of this sensor is unreliable: it fires
// without a finger and an FDT timeout is not proof of "no finger" either.
// Every captured frame is therefore checked in software for a ridge pattern
// before it is handed to libfprint. Empty or barely-touched frames are dropped
// silently and the sensor is re-armed, so no "place finger again" retry is
// reported for them. After a capture the driver waits until the finger is
// lifted before the next scan may start.

enum SCAN_STAGES {
    SCAN_STAGE_SWITCH_TO_FDT_DOWN,
    SCAN_STAGE_SWITCH_TO_FDT_MODE,
    SCAN_STAGE_GET_IMG,

    SCAN_STAGE_NUM,
};

typedef struct {
    guint mean;
    guint grad;          // mean absolute neighbour difference over the frame
    guint covered;       // blocks whose ridge energy exceeds the threshold
    guint blocks;        // total number of blocks
} Goodix53xdFrameStats;

static guint goodix53xd_env_uint(const gchar* name, guint fallback)
{
    const gchar* val = g_getenv(name);
    guint64 parsed;

    if (!val || !*val || !g_ascii_string_to_unsigned(val, 10, 0, G_MAXUINT,
                                                       &parsed, NULL))
        return fallback;

    return (guint) parsed;
}

static void check_none_cmd(FpDevice* dev, guint8* data, guint16 len,
                           gpointer ssm, GError* err)
{
    if (err) {
        fpi_ssm_mark_failed(ssm, err);
        return;
    }
    fpi_ssm_next_state(ssm);
}

static gboolean decode_frame(Goodix53xdPix frame[GOODIX53XD_FRAME_SIZE],
                             const guint8* raw_frame, guint16 len,
                             GError** error)
{
    Goodix53xdPix uncropped[GOODIX53XD_SCAN_WIDTH * GOODIX53XD_HEIGHT];
    Goodix53xdPix* pix = uncropped;

    if (len < GOODIX53XD_RAW_FRAME_SIZE) {
        g_set_error(error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_DATA_INVALID,
                    "Image frame is too short (got %d, expected %d)", len,
                    GOODIX53XD_RAW_FRAME_SIZE);
        return FALSE;
    }

    for (int i = 0; i < GOODIX53XD_RAW_FRAME_SIZE; i += 6) {
        const guint8* chunk = raw_frame + i;
        *pix++ = ((chunk[0] & 0xf) << 8) + chunk[1];
        *pix++ = (chunk[3] << 4) + (chunk[0] >> 4);
        *pix++ = ((chunk[5] & 0xf) << 8) + chunk[2];
        *pix++ = (chunk[4] << 4) + (chunk[5] >> 4);
    }

    for (int y = 0; y != GOODIX53XD_HEIGHT; ++y) {
        for (int x = 0; x != GOODIX53XD_WIDTH; ++x) {
            const int idx = x + y * GOODIX53XD_SCAN_WIDTH;
            frame[x + y * GOODIX53XD_WIDTH] = uncropped[idx];
        }
    }
    return TRUE;
}

/*
 * Ridge energy = mean absolute difference between horizontally and vertically
 * adjacent pixels. A flat (empty) sensor gives only noise; ridges and valleys
 * of a finger give a strong signal. Measured per block so a fingertip that
 * only touches a corner is rejected as well.
 */
static gboolean goodix53xd_frame_has_finger(const Goodix53xdPix* frame,
                                            Goodix53xdFrameStats* stats)
{
    const guint block = GOODIX53XD_BLOCK;
    const guint bx_n = GOODIX53XD_WIDTH / block;
    const guint by_n = GOODIX53XD_HEIGHT / block;
    const guint block_thr =
        goodix53xd_env_uint("GOODIX53XD_BLOCK_GRAD", GOODIX53XD_BLOCK_GRAD_DEFAULT);
    const guint mean_max =
        goodix53xd_env_uint("GOODIX53XD_BLOCK_MEAN_MAX", GOODIX53XD_BLOCK_MEAN_MAX_DEFAULT);
    const guint min_cover =
        goodix53xd_env_uint("GOODIX53XD_MIN_COVER_PCT", GOODIX53XD_MIN_COVER_PCT_DEFAULT);
    guint64 sum = 0, grad_sum = 0;
    guint grad_n = 0;

    stats->covered = 0;
    stats->blocks = bx_n * by_n;

    for (guint by = 0; by != by_n; ++by) {
        for (guint bx = 0; bx != bx_n; ++bx) {
            guint64 bgrad = 0, bsum = 0;
            guint bn = 0;

            for (guint y = by * block; y != (by + 1) * block; ++y) {
                for (guint x = bx * block; x != (bx + 1) * block; ++x) {
                    const gint p = frame[x + y * GOODIX53XD_WIDTH];

                    sum += p;
                    bsum += p;
                    if (x + 1 < GOODIX53XD_WIDTH) {
                        bgrad += ABS(p - (gint) frame[x + 1 + y * GOODIX53XD_WIDTH]);
                        bn++;
                    }
                    if (y + 1 < GOODIX53XD_HEIGHT) {
                        bgrad += ABS(p - (gint) frame[x + (y + 1) * GOODIX53XD_WIDTH]);
                        bn++;
                    }
                }
            }
            grad_sum += bgrad;
            grad_n += bn;
            if (bn && bgrad / bn >= block_thr &&
                bsum / (block * block) <= mean_max)
                stats->covered++;
        }
    }

    stats->mean = sum / GOODIX53XD_FRAME_SIZE;
    stats->grad = grad_n ? grad_sum / grad_n : 0;

    return stats->covered * 100 >= min_cover * stats->blocks;
}

#define W GOODIX53XD_WIDTH
#define H GOODIX53XD_HEIGHT

static int cmp_float(const void* a, const void* b)
{
    const float fa = *(const float*) a, fb = *(const float*) b;
    return (fa > fb) - (fa < fb);
}

/* Box filter (mean over a k x k window, edges clamped). */
static void box_filter(const float* in, float* out, int k)
{
    const int r = k / 2;

    for (int y = 0; y != H; ++y)
        for (int x = 0; x != W; ++x) {
            float sum = 0;
            int n = 0;
            for (int yy = MAX(0, y - r); yy <= MIN(H - 1, y + r); ++yy)
                for (int xx = MAX(0, x - r); xx <= MIN(W - 1, x + r); ++xx) {
                    sum += in[xx + yy * W];
                    n++;
                }
            out[x + y * W] = sum / n;
        }
}

/*
 * Turn a raw frame into a print image:
 *  1. subtract the empty-sensor background (fixed pattern noise),
 *  2. normalise every row on its own (even/odd rows differ in gain, which
 *     otherwise shows up as horizontal stripes),
 *  3. light 3x3 smoothing,
 *  4. local contrast normalisation (11x11, ~2 ridge periods),
 *  5. stretch 1st..99th percentile, ridges dark, bilinear 2x upscale so the
 *     ridge spacing suits the NBIS minutiae extractor.
 */
static FpImage* goodix53xd_image_from_frame(FpiDeviceGoodixTls53XD* self,
                                            const Goodix53xdPix* frame)
{
    g_autofree float* d = g_new(float, W * H);
    g_autofree float* t = g_new(float, W * H);
    g_autofree float* m = g_new(float, W * H);
    g_autofree float* sorted = g_new(float, W * H);
    float row[W], lo, hi;
    FpImage* img = fp_image_new(GOODIX53XD_IMAGE_WIDTH, GOODIX53XD_IMAGE_HEIGHT);

    for (int i = 0; i != W * H; ++i)
        d[i] = (self->has_background ? (float) self->background[i] : 4095.f) -
               (float) frame[i];

    // The outer two rows/columns of a finger frame are unreliable (the outer
    // one reads as 0): copy the nearest good pixels.
    for (int x = 0; x != W; ++x) {
        d[x] = d[x + W] = d[x + 2 * W];
        d[x + (H - 1) * W] = d[x + (H - 2) * W] = d[x + (H - 3) * W];
    }
    for (int y = 0; y != H; ++y) {
        d[y * W] = d[1 + y * W] = d[2 + y * W];
        d[W - 1 + y * W] = d[W - 2 + y * W] = d[W - 3 + y * W];
    }

    for (int y = 0; y != H; ++y) {
        float med, mad;

        memcpy(row, d + y * W, sizeof(row));
        qsort(row, W, sizeof(float), cmp_float);
        med = (row[W / 2 - 1] + row[W / 2]) / 2;
        for (int x = 0; x != W; ++x)
            row[x] = fabsf(d[x + y * W] - med);
        qsort(row, W, sizeof(float), cmp_float);
        mad = (row[W / 2 - 1] + row[W / 2]) / 2 + 1;
        for (int x = 0; x != W; ++x)
            d[x + y * W] = (d[x + y * W] - med) / mad;
    }

    box_filter(d, t, 3);

    box_filter(t, m, 11);
    for (int i = 0; i != W * H; ++i)
        d[i] = (t[i] - m[i]) * (t[i] - m[i]);
    box_filter(d, sorted, 11);   // local variance
    for (int i = 0; i != W * H; ++i)
        d[i] = (t[i] - m[i]) / (sqrtf(sorted[i]) + 1e-3f);

    memcpy(sorted, d, sizeof(float) * W * H);
    qsort(sorted, W * H, sizeof(float), cmp_float);
    lo = sorted[W * H / 100];
    hi = sorted[W * H - 1 - W * H / 100];
    if (hi <= lo)
        hi = lo + 1;

    for (int y = 0; y != GOODIX53XD_IMAGE_HEIGHT; ++y) {
        const float fy = MIN((y + 0.5f) / GOODIX53XD_IMAGE_SCALE - 0.5f, H - 1.f);
        const int y0 = MAX(0, (int) floorf(fy)), y1 = MIN(H - 1, y0 + 1);
        const float wy = MAX(0.f, fy - y0);

        for (int x = 0; x != GOODIX53XD_IMAGE_WIDTH; ++x) {
            const float fx = MIN((x + 0.5f) / GOODIX53XD_IMAGE_SCALE - 0.5f, W - 1.f);
            const int x0 = MAX(0, (int) floorf(fx)), x1 = MIN(W - 1, x0 + 1);
            const float wx = MAX(0.f, fx - x0);
            const float v = (1 - wy) * ((1 - wx) * d[x0 + y0 * W] + wx * d[x1 + y0 * W]) +
                            wy * ((1 - wx) * d[x0 + y1 * W] + wx * d[x1 + y1 * W]);
            const float n = CLAMP((v - lo) / (hi - lo), 0.f, 1.f);

            // Finger contact (ridges) gives high values: draw them dark.
            img->data[x + y * img->width] = (guint8) (255.f - n * 255.f);
        }
    }

    return img;
}

#undef W
#undef H

/* Debug: GOODIX53XD_DUMP_DIR=<private dir> writes raw 12-bit frames as PGM. */
static void goodix53xd_dump(const Goodix53xdPix* frame, const gchar* name)
{
    const gchar* dir = g_getenv("GOODIX53XD_DUMP_DIR");
    g_autofree gchar* path = NULL;
    g_autoptr(GString) out = NULL;
    GStatBuf st;

    if (!dir || !*dir || g_stat(dir, &st) < 0 || !S_ISDIR(st.st_mode) ||
        (st.st_mode & 077) != 0)
        return;

    path = g_strdup_printf("%s/%" G_GINT64_FORMAT "-%s.pgm", dir,
                           g_get_real_time() / 1000, name);
    out = g_string_new(NULL);
    g_string_append_printf(out, "P5\n%d %d\n4095\n", GOODIX53XD_WIDTH,
                           GOODIX53XD_HEIGHT);
    for (guint i = 0; i != GOODIX53XD_FRAME_SIZE; ++i) {
        guint16 be = GUINT16_TO_BE(MIN(frame[i], 4095));
        g_string_append_len(out, (const gchar*) &be, 2);
    }
    g_file_set_contents_full(path, out->str, out->len,
                             G_FILE_SET_CONTENTS_CONSISTENT, 0600, NULL);
}

static void scan_on_read_img(FpDevice* dev, guint8* data, guint16 len,
                             gpointer ssm, GError* err)
{
    FpiDeviceGoodixTls53XD* self = FPI_DEVICE_GOODIXTLS53XD(dev);
    FpImageDevice* img_dev = FP_IMAGE_DEVICE(dev);
    g_autofree Goodix53xdPix* frame = NULL;
    Goodix53xdFrameStats stats = { 0 };
    GError* frame_error = NULL;
    gboolean finger;

    if (err) {
        fpi_ssm_mark_failed(ssm, err);
        return;
    }

    frame = g_new(Goodix53xdPix, GOODIX53XD_FRAME_SIZE);
    if (!decode_frame(frame, data, len, &frame_error)) {
        fpi_ssm_mark_failed(ssm, frame_error);
        return;
    }

    finger = goodix53xd_frame_has_finger(frame, &stats);
    fp_dbg("frame stats (%s): mean=%u grad=%u covered=%u/%u finger=%d",
           self->waiting_finger_off ? "await-off" : "await-on", stats.mean,
           stats.grad, stats.covered, stats.blocks, finger);

    if (self->waiting_finger_off) {
        const gboolean still_on =
            stats.covered * 100 >= GOODIX53XD_OFF_COVER_PCT * stats.blocks;

        self->off_polls++;
        if (still_on && self->off_polls * GOODIX53XD_OFF_POLL_MS < GOODIX53XD_OFF_MAX_MS) {
            goodix53xd_dump(frame, "hold");
            // Still on the sensor: poll again after a short pause.
            self->delay_pending = TRUE;
            fpi_ssm_jump_to_state_delayed(ssm, SCAN_STAGE_SWITCH_TO_FDT_MODE,
                                          GOODIX53XD_OFF_POLL_MS);
            return;
        }
        if (still_on)
            fp_dbg("finger still detected after %u ms, reporting it lifted",
                   GOODIX53XD_OFF_MAX_MS);
        self->waiting_finger_off = FALSE;
        self->finger_reported = FALSE;
        fpi_ssm_next_state(ssm);
        fpi_image_device_report_finger_status(img_dev, FALSE);
        return;
    }

    if (!finger) {
        // Remember truly empty frames (no covered block) as background.
        if (stats.covered == 0) {
            memcpy(self->background, frame, sizeof(self->background));
            self->has_background = TRUE;
        }
        // Spurious FDT trigger, a too light touch, or the finger left while
        // settling: re-arm silently.
        self->settling = FALSE;
        fpi_ssm_jump_to_state(ssm, SCAN_STAGE_SWITCH_TO_FDT_DOWN);
        return;
    }

    if (!self->settling) {
        const guint settle_ms =
            goodix53xd_env_uint("GOODIX53XD_SETTLE_MS", GOODIX53XD_SETTLE_MS_DEFAULT);

        if (settle_ms > 0) {
            goodix53xd_dump(frame, "touch");
            self->settling = TRUE;
            self->delay_pending = TRUE;
            fpi_ssm_jump_to_state_delayed(ssm, SCAN_STAGE_SWITCH_TO_FDT_MODE, settle_ms);
            return;
        }
    }
    self->settling = FALSE;

    goodix53xd_dump(frame, "finger");
    if (self->has_background)
        goodix53xd_dump(self->background, "background");

    self->finger_reported = TRUE;
    fpi_image_device_report_finger_status(img_dev, TRUE);
    fpi_ssm_next_state(ssm);
    {
        FpImage* img = goodix53xd_image_from_frame(self, frame);
        guint8* sample = g_malloc(G53_SAMPLE_SIZE);

        g53_sample_from_frame(frame, sample);
        g_object_set_data_full(G_OBJECT(img), GOODIX53XD_SAMPLE_KEY, sample, g_free);
        fpi_image_device_image_captured(img_dev, img);
    }
}

static void scan_get_img(FpDevice* dev, FpiSsm* ssm)
{
    FpiDeviceGoodixTls53XD* self = FPI_DEVICE_GOODIXTLS53XD(dev);
    guint8 payload[] = {0x41, 0x03, self->otp[26], 0x00, self->otp[26] - 6, 0x00, self->otp[45], 0x00, self->otp[45] - 4, 0x00};
    goodix_tls_read_image(dev, payload, sizeof(payload), scan_on_read_img, ssm);
}

const guint8 fdt_switch_state_mode_53xd[] = {
    0x0d, 0x01, 0x28, 0x01, 0x22, 0x01, 0x28, 0x01,
    0x24, 0x01, 0x91, 0x91, 0x8b, 0x8b, 0x96, 0x96,
    0x91, 0x91, 0x98, 0x98, 0x90, 0x90, 0x92, 0x92,
    0x88, 0x88, 0x00
};

guint8 fdt_switch_state_down_53xd[] = {
    0x8c, 0x01, 0x28, 0x01, 0x22, 0x01, 0x28, 0x01,
    0x24, 0x01, 0x91, 0x91, 0x8b, 0x8b, 0x96, 0x96,
    0x91, 0x91, 0x98, 0x98, 0x90, 0x90, 0x92, 0x92,
    0x88, 0x88, 0x00
};

static void receive_fdt_down_wait_done(FpDevice* dev, guint8* data,
                                       guint16 len, gpointer ssm, GError* err)
{
    if (err) {
        if (g_error_matches(err, G_IO_ERROR, G_IO_ERROR_TIMED_OUT) &&
            !fpi_device_action_is_cancelled(dev)) {
            // No FDT event: sample the sensor anyway, the software check
            // decides whether a finger is present.
            g_error_free(err);
            fpi_ssm_jump_to_state(ssm, SCAN_STAGE_SWITCH_TO_FDT_MODE);
            return;
        }
        fpi_ssm_mark_failed(ssm, err);
        return;
    }
    fpi_ssm_next_state(ssm);
}

static void receive_fdt_down_ack(FpDevice* dev, guint8* data, guint16 len,
                                 gpointer ssm, GError* err)
{
    if (err) {
        fpi_ssm_mark_failed(ssm, err);
        return;
    }

    // Second FDT down must send a response (= the finger-down event)
    fdt_switch_state_down_53xd[26] = 0x01;
    goodix_send_mcu_switch_to_fdt_down_timeout(
        dev, (guint8*) fdt_switch_state_down_53xd,
        sizeof(fdt_switch_state_down_53xd), TRUE, NULL,
        goodix53xd_env_uint("GOODIX53XD_FDT_TIMEOUT_MS", GOODIX53XD_FDT_TIMEOUT_MS),
        receive_fdt_down_wait_done, ssm);
}

static void write_sensor_complete(FpDevice *dev, gpointer user_data, GError *error)
{
    if (error) {
        fpi_ssm_mark_failed(user_data, error);
        return;
    }
    scan_get_img(dev, user_data);
}

static void scan_run_state(FpiSsm* ssm, FpDevice* dev)
{
    FpiDeviceGoodixTls53XD* self = FPI_DEVICE_GOODIXTLS53XD(dev);

    self->delay_pending = FALSE;  // a delayed transition (if any) has fired

    switch (fpi_ssm_get_cur_state(ssm)) {
    case SCAN_STAGE_SWITCH_TO_FDT_DOWN:
        // Finger-off polling skips FDT: sample the sensor directly.
        if (self->waiting_finger_off || self->settling) {
            fpi_ssm_jump_to_state(ssm, SCAN_STAGE_SWITCH_TO_FDT_MODE);
            break;
        }

        // FDT Down Cali
        fdt_switch_state_down_53xd[2] = self->otp[33];
        fdt_switch_state_down_53xd[4] = self->otp[41];
        fdt_switch_state_down_53xd[6] = self->otp[42];
        fdt_switch_state_down_53xd[8] = self->otp[43];

        // First FDT down must not send a reply
        fdt_switch_state_down_53xd[26] = 0x00;
        goodix_send_mcu_switch_to_fdt_down(dev, (guint8*) fdt_switch_state_down_53xd,
                                           sizeof(fdt_switch_state_down_53xd), FALSE, NULL,
                                           receive_fdt_down_ack, ssm);
        break;

    case SCAN_STAGE_SWITCH_TO_FDT_MODE:
        goodix_send_mcu_switch_to_fdt_mode(dev, (guint8*) fdt_switch_state_mode_53xd,
                                           sizeof(fdt_switch_state_mode_53xd), FALSE, NULL,
                                           check_none_cmd, ssm);
        break;

    case SCAN_STAGE_GET_IMG:
        goodix_send_write_sensor_register(dev, 556, 0x0305, write_sensor_complete, ssm);
        break;
    }
}

static void scan_complete(FpiSsm* ssm, FpDevice* dev, GError* error)
{
    FpiDeviceGoodixTls53XD* self = FPI_DEVICE_GOODIXTLS53XD(dev);

    self->scan_ssm = NULL;

    if (error) {
        gboolean cancelled = g_error_matches(error, G_IO_ERROR, G_IO_ERROR_CANCELLED);

        self->waiting_finger_off = FALSE;
        self->finger_reported = FALSE;
        self->settling = FALSE;

        if (cancelled && (self->deactivating || fpi_device_action_is_cancelled(dev))) {
            g_clear_error(&error);
            return;
        }
        fp_err("failed to scan: %s (code: %d)", error->message, error->code);
        fpi_image_device_session_error(FP_IMAGE_DEVICE(dev), error);
        return;
    }
    fp_dbg("finished scan");
}

static void scan_start(FpiDeviceGoodixTls53XD* self, gboolean finger_off)
{
    self->waiting_finger_off = finger_off;
    self->settling = FALSE;
    self->delay_pending = FALSE;
    self->off_polls = 0;
    self->deactivating = FALSE;
    self->scan_ssm = fpi_ssm_new(FP_DEVICE(self), scan_run_state, SCAN_STAGE_NUM);
    fpi_ssm_start(self->scan_ssm, scan_complete);
}

static void goodix53xd_cancel_scan(FpiDeviceGoodixTls53XD* self)
{
    FpiSsm* ssm = g_steal_pointer(&self->scan_ssm);

    if (!ssm)
        return;

    // A pending delayed transition must be cancelled first, completing the
    // SSM with it still scheduled is a programming error in fpi-ssm.
    if (self->delay_pending) {
        fpi_ssm_cancel_delayed_state_change(ssm);
        self->delay_pending = FALSE;
    }
    fpi_ssm_mark_failed(ssm, g_error_new_literal(G_IO_ERROR, G_IO_ERROR_CANCELLED,
                                                 "Operation was cancelled"));
}

// ---- SCAN SECTION END ----

// ---- DEV SECTION START ----

static void goodix53xd_reset_state(FpiDeviceGoodixTls53XD* self)
{
    self->finger_reported = FALSE;
    self->waiting_finger_off = FALSE;
    self->settling = FALSE;
    self->delay_pending = FALSE;
    self->off_polls = 0;
}

static void dev_init(FpImageDevice *img_dev) {
  FpDevice *dev = FP_DEVICE(img_dev);
  GError *error = NULL;

  if (!goodix_dev_init(dev, &error)) {
    fpi_image_device_open_complete(img_dev, error);
    return;
  }

  fpi_image_device_open_complete(img_dev, NULL);
}

static void dev_deinit(FpImageDevice *img_dev) {
  FpDevice *dev = FP_DEVICE(img_dev);
  GError *error = NULL;

  goodix53xd_cancel_scan(FPI_DEVICE_GOODIXTLS53XD(img_dev));
  goodix53xd_reset_state(FPI_DEVICE_GOODIXTLS53XD(img_dev));

  if (!goodix_dev_deinit(dev, &error)) {
    fpi_image_device_close_complete(img_dev, error);
    return;
  }

  fpi_image_device_close_complete(img_dev, NULL);
}

static void dev_activate(FpImageDevice *img_dev) {
    FpDevice* dev = FP_DEVICE(img_dev);

    fpi_ssm_start(fpi_ssm_new(dev, activate_run_state, ACTIVATE_NUM_STATES),
                  activate_complete);
}

static void dev_change_state(FpImageDevice* img_dev, FpiImageDeviceState state)
{
    FpiDeviceGoodixTls53XD* self = FPI_DEVICE_GOODIXTLS53XD(img_dev);

    if (fpi_device_action_is_cancelled(FP_DEVICE(img_dev)))
        return;

    if (state == FPI_IMAGE_DEVICE_STATE_AWAIT_FINGER_ON)
        scan_start(self, FALSE);
    else if (state == FPI_IMAGE_DEVICE_STATE_AWAIT_FINGER_OFF && self->finger_reported)
        scan_start(self, TRUE);
}

static void dev_deactivate(FpImageDevice *img_dev) {
    FpDevice* dev = FP_DEVICE(img_dev);
    FpiDeviceGoodixTls53XD* self = FPI_DEVICE_GOODIXTLS53XD(img_dev);
    GError* error = NULL;

    self->deactivating = TRUE;
    fp_dbg("deactivate: cancel scan");
    goodix53xd_cancel_scan(self);
    fp_dbg("deactivate: reset state");
    goodix_reset_state(dev);
    fp_dbg("deactivate: shutdown tls");
    goodix_shutdown_tls(dev, &error);
    fp_dbg("deactivate: tls down");
    goodix53xd_reset_state(self);
    fpi_image_device_deactivate_complete(img_dev, error);
}

// ---- MATCHER SECTION START ----

// Print data: (q version, ay samples), samples are G53_SAMPLE_SIZE each.
// Bump GOODIX53XD_PRINT_VERSION whenever g53_sample_from_frame() or the
// sample encoding changes: old templates would silently match worse.
static GVariant* goodix53xd_samples_variant(const guint8* data, gsize len)
{
    return g_variant_new("(q@ay)", GOODIX53XD_PRINT_VERSION,
                         g_variant_new_fixed_array(G_VARIANT_TYPE_BYTE, data, len, 1));
}

// Returns a copy of the samples stored in @print, or NULL if it has none.
static guint8* goodix53xd_print_samples(FpPrint* print, guint* n_samples)
{
    g_autoptr(GVariant) data = NULL;
    g_autoptr(GVariant) bytes = NULL;
    FpiPrintType type;
    const guint8* raw;
    guint16 version;
    gsize len;

    *n_samples = 0;
    g_object_get(print, "fpi-type", &type, "fpi-data", &data, NULL);
    if (type != FPI_PRINT_RAW || !data ||
        !g_variant_is_of_type(data, G_VARIANT_TYPE("(qay)")))
        return NULL;

    g_variant_get(data, "(q@ay)", &version, &bytes);
    raw = g_variant_get_fixed_array(bytes, &len, 1);
    if (version != GOODIX53XD_PRINT_VERSION || len == 0 || len % G53_SAMPLE_SIZE ||
        len / G53_SAMPLE_SIZE > GOODIX53XD_MAX_SAMPLES) {
        fp_warn("ignoring print data with an unexpected format or size");
        return NULL;
    }

    *n_samples = len / G53_SAMPLE_SIZE;
    return g_memdup2(raw, len);
}

static gboolean dev_print_from_image(FpImageDevice* dev, FpImage* image,
                                     FpPrint* print, GError** error)
{
    const guint8* sample = g_object_get_data(G_OBJECT(image), GOODIX53XD_SAMPLE_KEY);
    guint coverage, min_quality;
    gboolean enrolling;
    gfloat quality;

    if (!sample) {
        g_set_error(error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_GENERAL,
                    "Captured image carries no matcher sample");
        return FALSE;
    }

    coverage = g53_sample_coverage(sample);
    quality = g53_sample_quality(sample);
    enrolling = fpi_device_get_current_action(FP_DEVICE(dev)) == FPI_DEVICE_ACTION_ENROLL;
    min_quality = enrolling ?
        goodix53xd_env_uint("GOODIX53XD_ENROLL_QUALITY", GOODIX53XD_ENROLL_QUALITY_DEFAULT) :
        goodix53xd_env_uint("GOODIX53XD_VERIFY_QUALITY", GOODIX53XD_VERIFY_QUALITY_DEFAULT);
    fp_dbg("sample coverage %u px, quality %.2f", coverage, quality);
    if (coverage < GOODIX53XD_MIN_COVERAGE) {
        g_propagate_error(error, fpi_device_retry_new(FP_DEVICE_RETRY_CENTER_FINGER));
        return FALSE;
    }
    if (quality * 100.f < min_quality) {
        fp_info("scan rejected: ridge quality %.2f below %.2f", quality, min_quality / 100.f);
        g_propagate_error(error, fpi_device_retry_new(FP_DEVICE_RETRY_GENERAL));
        return FALSE;
    }

    g_object_set(print, "fpi-data",
                 goodix53xd_samples_variant(sample, G53_SAMPLE_SIZE), NULL);
    return TRUE;
}

static void dev_print_merge(FpImageDevice* dev, FpPrint* enroll_print, FpPrint* sample)
{
    guint n_old, n_new, keep;
    g_autofree guint8* old = goodix53xd_print_samples(enroll_print, &n_old);
    g_autofree guint8* add = goodix53xd_print_samples(sample, &n_new);
    g_autofree guint8* all = NULL;

    if (!add)
        return;

    // Keep the newest samples if there are too many.
    keep = MIN(n_old, GOODIX53XD_MAX_SAMPLES - n_new);
    all = g_malloc((gsize) (keep + n_new) * G53_SAMPLE_SIZE);
    if (keep)
        memcpy(all, old + (gsize) (n_old - keep) * G53_SAMPLE_SIZE,
               (gsize) keep * G53_SAMPLE_SIZE);
    memcpy(all + (gsize) keep * G53_SAMPLE_SIZE, add, (gsize) n_new * G53_SAMPLE_SIZE);

    g_object_set(enroll_print, "fpi-data",
                 goodix53xd_samples_variant(all, (gsize) (keep + n_new) * G53_SAMPLE_SIZE),
                 NULL);
}

// Learned samples live next to fprintd's prints, keyed by a hash of the
// enrolled samples (so enrolling again starts afresh). Only when running
// under systemd with a state directory, i.e. inside fprintd.
static gchar* goodix53xd_learn_path(const guint8* tmpl, guint n_tmpl)
{
    const gchar* state = g_getenv("STATE_DIRECTORY");
    g_autofree gchar* hash = NULL;
    g_autofree gchar* dir = NULL;

    if (!state || !*state || strchr(state, ':'))
        return NULL;
    dir = g_build_filename(state, ".goodix53xd-learned", NULL);
    if (g_mkdir_with_parents(dir, 0700) < 0)
        return NULL;
    hash = g_compute_checksum_for_data(G_CHECKSUM_SHA256, tmpl,
                                       (gsize) n_tmpl * G53_SAMPLE_SIZE);
    return g_build_filename(dir, hash, NULL);
}

// Returns the learned samples for a print (possibly none).
static guint8* goodix53xd_learn_load(const gchar* path, guint* n)
{
    g_autofree gchar* data = NULL;
    gsize len = 0;
    guint16 version, count;

    *n = 0;
    if (!path || !g_file_get_contents(path, &data, &len, NULL) || len < 8 ||
        memcmp(data, GOODIX53XD_LEARN_MAGIC, 4) != 0)
        return NULL;
    memcpy(&version, data + 4, 2);
    memcpy(&count, data + 6, 2);
    if (version != GOODIX53XD_PRINT_VERSION || count > GOODIX53XD_LEARN_MAX ||
        len != 8 + (gsize) count * G53_SAMPLE_SIZE)
        return NULL;
    *n = count;
    return count ? g_memdup2(data + 8, len - 8) : NULL;
}

static void goodix53xd_learn_add(const gchar* path, const guint8* learned, guint n,
                                 const guint8* sample)
{
    const guint keep = MIN(n, GOODIX53XD_LEARN_MAX - 1);
    const guint16 version = GOODIX53XD_PRINT_VERSION, count = keep + 1;
    g_autoptr(GByteArray) out = g_byte_array_new();
    g_autoptr(GError) error = NULL;

    g_byte_array_append(out, (const guint8*) GOODIX53XD_LEARN_MAGIC, 4);
    g_byte_array_append(out, (const guint8*) &version, 2);
    g_byte_array_append(out, (const guint8*) &count, 2);
    if (keep)
        g_byte_array_append(out, learned + (gsize) (n - keep) * G53_SAMPLE_SIZE,
                            keep * G53_SAMPLE_SIZE);
    g_byte_array_append(out, sample, G53_SAMPLE_SIZE);
    if (!g_file_set_contents_full(path, (const gchar*) out->data, out->len,
                                  G_FILE_SET_CONTENTS_CONSISTENT, 0600, &error))
        fp_warn("could not store a learned sample: %s", error->message);
    else
        fp_dbg("learned a sample (%u kept)", (guint) count);
}

static FpiMatchResult dev_match(FpImageDevice* dev, FpPrint* template,
                                FpPrint* print, GError** error)
{
    const gfloat threshold =
        goodix53xd_env_uint("GOODIX53XD_MATCH_THRESHOLD",
                            GOODIX53XD_MATCH_THRESHOLD_DEFAULT) / 100.f;
    const gfloat learn_threshold =
        goodix53xd_env_uint("GOODIX53XD_LEARN_THRESHOLD",
                            GOODIX53XD_LEARN_THRESHOLD_DEFAULT) / 100.f;
    guint n_tmpl, n_probe, n_learned = 0;
    g_autofree gchar* learn_path = NULL;
    g_autofree guint8* learned = NULL;
    g_autofree guint8* all = NULL;
    g_autofree guint8* tmpl = goodix53xd_print_samples(template, &n_tmpl);
    g_autofree guint8* probe = goodix53xd_print_samples(print, &n_probe);
    gint64 start;
    gfloat score;

    if (!tmpl) {
        // E.g. an NBIS print from before this matcher: it can never match.
        // Not an error, so identify (and fprintd's duplicate check) can go on.
        fp_warn("Enrolled print was made by another matcher, please enroll again");
        return FPI_MATCH_FAIL;
    }
    if (!probe || n_probe != 1) {
        g_set_error(error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_GENERAL,
                    "Scanned print carries no matcher sample");
        return FPI_MATCH_ERROR;
    }

    learn_path = goodix53xd_learn_path(tmpl, n_tmpl);
    learned = goodix53xd_learn_load(learn_path, &n_learned);
    all = g_malloc((gsize) (n_tmpl + n_learned) * G53_SAMPLE_SIZE);
    memcpy(all, tmpl, (gsize) n_tmpl * G53_SAMPLE_SIZE);
    if (n_learned)
        memcpy(all + (gsize) n_tmpl * G53_SAMPLE_SIZE, learned,
               (gsize) n_learned * G53_SAMPLE_SIZE);

    // Search up to the duplicate level, so learning sees the real best score.
    start = g_get_monotonic_time();
    score = g53_match(all, n_tmpl + n_learned, probe, GOODIX53XD_MIN_OVERLAP,
                      GOODIX53XD_FULL_OVERLAP,
                      learn_path ? GOODIX53XD_LEARN_DUPLICATE / 100.f : threshold);
    fp_info("match score %.3f, threshold %.2f, %u enrolled + %u learned samples, %"
            G_GINT64_FORMAT " ms", score, threshold, n_tmpl, n_learned,
            (g_get_monotonic_time() - start) / 1000);

    if (learn_path && score >= learn_threshold && score >= threshold &&
        score < GOODIX53XD_LEARN_DUPLICATE / 100.f)
        goodix53xd_learn_add(learn_path, learned, n_learned, probe);

    return score >= threshold ? FPI_MATCH_SUCCESS : FPI_MATCH_FAIL;
}

// ---- MATCHER SECTION END ----

// ---- DEV SECTION END ----

static void fpi_device_goodixtls53xd_init(FpiDeviceGoodixTls53XD* self)
{
    self->scan_ssm = NULL;
    goodix53xd_reset_state(self);
}

static void fpi_device_goodixtls53xd_finalize(GObject* object)
{
    FpiDeviceGoodixTls53XD* self = FPI_DEVICE_GOODIXTLS53XD(object);

    g_clear_pointer(&self->otp, g_free);
    G_OBJECT_CLASS(fpi_device_goodixtls53xd_parent_class)->finalize(object);
}

static void fpi_device_goodixtls53xd_class_init(
    FpiDeviceGoodixTls53XDClass *class) {
  GObjectClass *object_class = G_OBJECT_CLASS(class);
  FpiDeviceGoodixTlsClass *gx_class = FPI_DEVICE_GOODIXTLS_CLASS(class);
  FpDeviceClass *dev_class = FP_DEVICE_CLASS(class);
  FpImageDeviceClass *img_dev_class = FP_IMAGE_DEVICE_CLASS(class);

  object_class->finalize = fpi_device_goodixtls53xd_finalize;

  gx_class->interface = GOODIX_53XD_INTERFACE;
  gx_class->ep_in = GOODIX_53XD_EP_IN;
  gx_class->ep_out = GOODIX_53XD_EP_OUT;
  gx_class->get_tls_psk = goodix53xd_get_tls_psk;

  dev_class->id = "goodixtls53xd";
  dev_class->full_name = "Goodix TLS Fingerprint Sensor 53XD";
  dev_class->type = FP_DEVICE_TYPE_USB;
  dev_class->id_table = id_table;

  dev_class->scan_type = FP_SCAN_TYPE_PRESS;
  /* Passive sensor: no thermal limit, so it can wait on a lock screen. */
  dev_class->temp_hot_seconds = -1;

  dev_class->nr_enroll_stages = GOODIX53XD_ENROLL_STAGES;
  img_dev_class->img_width = GOODIX53XD_IMAGE_WIDTH;
  img_dev_class->img_height = GOODIX53XD_IMAGE_HEIGHT;

  img_dev_class->img_open = dev_init;
  img_dev_class->img_close = dev_deinit;
  img_dev_class->activate = dev_activate;
  img_dev_class->change_state = dev_change_state;
  img_dev_class->deactivate = dev_deactivate;
  img_dev_class->img_print_from_image = dev_print_from_image;
  img_dev_class->img_print_merge = dev_print_merge;
  img_dev_class->img_match = dev_match;

  fpi_device_class_auto_initialize_features(dev_class);
}
