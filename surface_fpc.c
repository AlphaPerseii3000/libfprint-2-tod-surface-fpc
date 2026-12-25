/*
 * libfprint-2-tod1 driver for Microsoft Surface Type Cover Fingerprint Sensor
 * (Fingerprint Cards FPC1021 / FPC1020 / FPC1150 / FPC1140 / FPC1022
 *  behind USB Interface 1 "FPC TSD TX", VID 0x045e)
 *
 * SPDX-License-Identifier: LGPL-2.1-or-later
 */

#define FP_COMPONENT "surface_fpc"

#include <gmodule.h>
#include <math.h>
#include <string.h>
#include <drivers_api.h>

#define SURFACE_FPC_PAD_PX       16
#define SURFACE_FPC_FEATHER_PX   7

#define SURFACE_FPC_IFACE        1
#define SURFACE_FPC_EP_IN        (0x03 | FPI_USB_ENDPOINT_IN)   /* 0x83 */
#define SURFACE_FPC_EP_OUT       (0x04 | FPI_USB_ENDPOINT_OUT)  /* 0x04 */
#define SURFACE_FPC_PKT_SIZE     64

#define CMD_IDENTIFY             0x0001
#define CMD_STATUS               0x0005
#define CMD_CAPTURE              0x0007
#define CMD_CANCEL               0x0008

#define RESP_CANCEL_HDR          0x1008

#define CMD_TIMEOUT_MS           2000
#define FLUSH_TIMEOUT_MS         250
#define DATA_TIMEOUT_MS          10000
#define FINGER_OFF_DELAY_MS      650
#define CANCEL_FALLBACK_MS       300

#define FPI_TYPE_DEVICE_SURFACE_FPC (fpi_device_surface_fpc_get_type ())
G_DECLARE_FINAL_TYPE (FpiDeviceSurfaceFpc,
                      fpi_device_surface_fpc,
                      FPI, DEVICE_SURFACE_FPC,
                      FpImageDevice)

struct _FpiDeviceSurfaceFpc
{
  FpImageDevice parent;

  guint16       hw_id;
  guint         width;
  guint         height;
  gboolean      apply_col_fix;

  gboolean      active;
  gboolean      deactivating;
  gboolean      finger_reported;

  FpiSsm       *capture_ssm;
  GCancellable *capture_cancel;
  GSource      *finger_off_timeout;
  GSource      *cancel_fallback_timeout;

  guint8       *img_buf;
  gsize         img_expected;
  gsize         img_received;
  gint          flush_count;
};

G_DEFINE_TYPE (FpiDeviceSurfaceFpc, fpi_device_surface_fpc, FP_TYPE_IMAGE_DEVICE)

static const FpIdEntry id_table[] = {
  { .vid = 0x045e, .pid = 0x09c2 }, /* Surface Pro Type Cover (FPC) */
  { .vid = 0x045e, .pid = 0x09c3 }, /* Surface Pro Type Cover variant */
  { .vid = 0x045e, .pid = 0x07e4 }, /* Surface Pro 4 Type Cover (FPC) */
  { .vid = 0x045e, .pid = 0x07e5 }, /* Surface Pro 4 Type Cover variant */
  { .vid = 0,      .pid = 0      },
};

/* ---------- Image processing helpers (matching SurfaceFingerprintDriver) ---------- */

static void
fix_fpc_columns (guint8 *buf, guint width, guint height)
{
  gint64 edge_sum = 0, edge_cnt = 0;
  gint64 norm_sum = 0, norm_cnt = 0;

  for (guint y = 0; y < height; y++)
    {
      guint row = y * width;
      for (guint x = 0; x < width; x++)
        {
          guint8 v = buf[row + x];
          if (x > 1 && x + 4 < width && ((x & 7) == 0 || (x & 7) == 7))
            {
              edge_sum += v;
              edge_cnt++;
            }
          else
            {
              norm_sum += v;
              norm_cnt++;
            }
        }
    }

  if (edge_cnt == 0 || norm_cnt == 0)
    return;

  gint delta = (gint) (norm_sum / norm_cnt) - (gint) (edge_sum / edge_cnt);
  if (delta < 1 || delta > 28)
    return;

  for (guint y = 0; y < height; y++)
    {
      guint row = y * width;
      for (guint x = 2; x + 4 < width; x++)
        {
          if ((x & 7) == 0 || (x & 7) == 7)
            {
              guint8 v = buf[row + x];
              if (v < (guint8) (255 - delta))
                buf[row + x] = (guint8) (v + delta);
            }
        }
    }
}

static gboolean
check_image_quality (const guint8 *buf, guint width, guint height)
{
  guint hist[256] = { 0 };
  gsize total = (gsize) width * height;

  for (gsize i = 0; i < total; i++)
    hist[buf[i]]++;

  gsize cut = total / 50; /* 2% percentile */
  gsize acc = 0;
  gint p_lo = 0, p_hi = 255;

  for (gint i = 0; i < 256; i++)
    {
      acc += hist[i];
      if (acc >= cut)
        {
          p_lo = i;
          break;
        }
    }

  acc = 0;
  for (gint i = 255; i >= 0; i--)
    {
      acc += hist[i];
      if (acc >= cut)
        {
          p_hi = i;
          break;
        }
    }

  gint contrast = p_hi - p_lo;

  /* 8x10 block coverage check (similar to SurfaceFingerprintDriver 0x1800085c0) */
  gint blocks_total = 0;
  gint blocks_good = 0;
  for (guint by = 0; by + 10 <= height; by += 10)
    {
      for (guint bx = 0; bx + 8 <= width; bx += 8)
        {
          guint8 mn = 255, mx = 0;
          for (guint y = by; y < by + 10; y++)
            {
              for (guint x = bx; x < bx + 8; x++)
                {
                  guint8 v = buf[y * width + x];
                  if (v < mn)
                    mn = v;
                  if (v > mx)
                    mx = v;
                }
            }
          blocks_total++;
          if ((gint) mx - (gint) mn > 32)
            blocks_good++;
        }
    }

  gint cov_pct = blocks_total > 0 ? (blocks_good * 100) / blocks_total : 0;
  fp_dbg ("Image quality: p2=%d p98=%d contrast=%d coverage=%d%%",
          p_lo, p_hi, contrast, cov_pct);

  return (contrast >= 35 && cov_pct >= 30);
}

/* Local adaptive contrast normalization via integral images (radius=10) */
static void
normalize_local_contrast (guint8 *buf, guint width, guint height)
{
  const gint w = (gint) width;
  const gint h = (gint) height;
  const gint rad = 10;
  const gint sw = w + 1;

  g_autofree guint8 *src = g_memdup2 (buf, (gsize) w * h);
  g_autofree gdouble *s1 = g_new0 (gdouble, (gsize) (w + 1) * (h + 1));
  g_autofree gdouble *s2 = g_new0 (gdouble, (gsize) (w + 1) * (h + 1));

  for (gint y = 0; y < h; y++)
    {
      gdouble r1 = 0.0, r2 = 0.0;
      for (gint x = 0; x < w; x++)
        {
          gdouble v = src[y * w + x];
          r1 += v;
          r2 += v * v;
          s1[(y + 1) * sw + (x + 1)] = s1[y * sw + (x + 1)] + r1;
          s2[(y + 1) * sw + (x + 1)] = s2[y * sw + (x + 1)] + r2;
        }
    }

  for (gint y = 0; y < h; y++)
    {
      gint y0 = MAX (0, y - rad);
      gint y1 = MIN (h, y + rad + 1);
      for (gint x = 0; x < w; x++)
        {
          gint x0 = MAX (0, x - rad);
          gint x1 = MIN (w, x + rad + 1);
          gint n = (y1 - y0) * (x1 - x0);
          gdouble sum = s1[y1 * sw + x1] - s1[y0 * sw + x1]
                        - s1[y1 * sw + x0] + s1[y0 * sw + x0];
          gdouble sq  = s2[y1 * sw + x1] - s2[y0 * sw + x1]
                        - s2[y1 * sw + x0] + s2[y0 * sw + x0];
          gdouble mean = sum / n;
          gdouble var = (sq / n) - mean * mean;
          gdouble sd = var > 1.0 ? sqrt (var) : 1.0;
          if (sd < 12.0)
            sd = 12.0;

          gdouble nv = 128.0 + ((src[y * w + x] - mean) / sd) * 60.0;
          if (nv < 0.0)
            nv = 0.0;
          else if (nv > 255.0)
            nv = 255.0;
          buf[y * w + x] = (guint8) (nv + 0.5);
        }
    }
}

/* Feather outer pixels into white to prevent false rectangular border minutiae */
static void
feather_edges_to_white (guint8 *buf, guint width, guint height, guint feather)
{
  for (guint y = 0; y < height; y++)
    {
      for (guint x = 0; x < width; x++)
        {
          guint d = x;
          if (y < d)
            d = y;
          if (width - 1 - x < d)
            d = width - 1 - x;
          if (height - 1 - y < d)
            d = height - 1 - y;
          if (d < feather)
            {
              gdouble a = (gdouble) d / (gdouble) feather;
              buf[y * width + x] = (guint8) (buf[y * width + x] * a + 255.0 * (1.0 - a) + 0.5);
            }
        }
    }
}

/* ---------- Low-level USB helper ---------- */

static void
send_cmd_async (FpDevice               *dev,
                guint16                 cmd,
                FpiSsm                 *ssm,
                GCancellable           *cancellable,
                FpiUsbTransferCallback  cb)
{
  FpiUsbTransfer *transfer = fpi_usb_transfer_new (dev);

  transfer->ssm = ssm;
  fpi_usb_transfer_fill_bulk (transfer, SURFACE_FPC_EP_OUT, 2);
  transfer->buffer[0] = (guint8) (cmd & 0xff);
  transfer->buffer[1] = (guint8) ((cmd >> 8) & 0xff);
  fpi_usb_transfer_submit (transfer, CMD_TIMEOUT_MS, cancellable, cb, NULL);
}

/* ---------- OPEN SSM ---------- */

enum open_states {
  OPEN_SEND_CANCEL,
  OPEN_RECV_CANCEL,
  OPEN_SEND_IDENTIFY,
  OPEN_RECV_IDENTIFY,
  OPEN_NUM_STATES,
};

static void
open_cmd_cb (FpiUsbTransfer *transfer,
             FpDevice       *dev,
             gpointer        user_data,
             GError         *error)
{
  if (error)
    {
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  if (fpi_ssm_get_cur_state (transfer->ssm) == OPEN_SEND_IDENTIFY)
    fpi_ssm_next_state_delayed (transfer->ssm, 15);
  else
    fpi_ssm_next_state_delayed (transfer->ssm, 15);
}

static void
open_cancel_read_cb (FpiUsbTransfer *transfer,
                     FpDevice       *dev,
                     gpointer        user_data,
                     GError         *error)
{
  FpiDeviceSurfaceFpc *self = FPI_DEVICE_SURFACE_FPC (dev);

  if (error)
    {
      /* Timeout is normal if nothing was pending on Bulk IN */
      if (g_error_matches (error, G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_TIMED_OUT))
        {
          g_error_free (error);
          fpi_ssm_next_state (transfer->ssm);
          return;
        }
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  if (transfer->actual_length == SURFACE_FPC_PKT_SIZE && self->flush_count < 8)
    {
      self->flush_count++;
      fpi_ssm_jump_to_state (transfer->ssm, OPEN_RECV_CANCEL);
      return;
    }

  fpi_ssm_next_state (transfer->ssm);
}

static void
open_identify_read_cb (FpiUsbTransfer *transfer,
                       FpDevice       *dev,
                       gpointer        user_data,
                       GError         *error)
{
  FpiDeviceSurfaceFpc *self = FPI_DEVICE_SURFACE_FPC (dev);

  if (error)
    {
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  if (transfer->actual_length < 6)
    {
      fpi_ssm_mark_failed (transfer->ssm,
                           fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                     "Short identify reply: %" G_GSSIZE_FORMAT " bytes",
                                                     transfer->actual_length));
      return;
    }

  guint16 hdr = (guint16) (transfer->buffer[0] | (transfer->buffer[1] << 8));
  guint16 st  = (guint16) (transfer->buffer[2] | (transfer->buffer[3] << 8));
  guint16 hw  = (guint16) (transfer->buffer[4] | (transfer->buffer[5] << 8));

  self->hw_id = hw;
  self->apply_col_fix = FALSE;

  if ((hw & 0xfff0) == 0x0210)
    {
      self->width = 160;
      self->height = 160;
      self->apply_col_fix = TRUE;
      fp_info ("Detected FPC1021 sensor (hw_id=0x%04x, hdr=0x%04x, st=0x%04x)", hw, hdr, st);
    }
  else if ((hw & 0xfff0) == 0x0200)
    {
      self->width = 192;
      self->height = 192;
      self->apply_col_fix = TRUE;
      fp_info ("Detected FPC1020 sensor (hw_id=0x%04x)", hw);
    }
  else if ((hw & 0xfff0) == 0x1500)
    {
      self->width = 80;
      self->height = 208;
      fp_info ("Detected FPC1150 sensor (hw_id=0x%04x)", hw);
    }
  else if ((hw & 0xfff0) == 0x1400)
    {
      self->width = 56;
      self->height = 192;
      fp_info ("Detected FPC1140 sensor (hw_id=0x%04x)", hw);
    }
  else if ((hw & 0xff0f) == 0x0101)
    {
      self->width = 112;
      self->height = 88;
      fp_info ("Detected FPC1022 sensor (hw_id=0x%04x)", hw);
    }
  else
    {
      fpi_ssm_mark_failed (transfer->ssm,
                           fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                     "Unsupported FPC hardware ID: 0x%04x", hw));
      return;
    }

  fpi_ssm_mark_completed (transfer->ssm);
}

static void
open_ssm_run (FpiSsm *ssm, FpDevice *dev)
{
  FpiDeviceSurfaceFpc *self = FPI_DEVICE_SURFACE_FPC (dev);
  FpiUsbTransfer *transfer;

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case OPEN_SEND_CANCEL:
      self->flush_count = 0;
      send_cmd_async (dev, CMD_CANCEL, ssm, NULL, open_cmd_cb);
      break;

    case OPEN_RECV_CANCEL:
      transfer = fpi_usb_transfer_new (dev);
      transfer->ssm = ssm;
      transfer->short_is_error = FALSE;
      fpi_usb_transfer_fill_bulk (transfer, SURFACE_FPC_EP_IN, SURFACE_FPC_PKT_SIZE);
      fpi_usb_transfer_submit (transfer, FLUSH_TIMEOUT_MS, NULL, open_cancel_read_cb, NULL);
      break;

    case OPEN_SEND_IDENTIFY:
      send_cmd_async (dev, CMD_IDENTIFY, ssm, NULL, open_cmd_cb);
      break;

    case OPEN_RECV_IDENTIFY:
      transfer = fpi_usb_transfer_new (dev);
      transfer->ssm = ssm;
      transfer->short_is_error = FALSE;
      fpi_usb_transfer_fill_bulk (transfer, SURFACE_FPC_EP_IN, 6);
      fpi_usb_transfer_submit (transfer, CMD_TIMEOUT_MS, NULL, open_identify_read_cb, NULL);
      break;
    }
}

static void
open_ssm_done (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpImageDevice *img_dev = FP_IMAGE_DEVICE (dev);

  if (error)
    {
      g_autoptr(GError) rel_err = NULL;
      g_usb_device_release_interface (fpi_device_get_usb_device (dev),
                                      SURFACE_FPC_IFACE, 0, &rel_err);
    }

  fpi_image_device_open_complete (img_dev, error);
}

static void
surface_fpc_open (FpImageDevice *img_dev)
{
  FpDevice *dev = FP_DEVICE (img_dev);
  GError *error = NULL;

  if (!g_usb_device_claim_interface (fpi_device_get_usb_device (dev),
                                     SURFACE_FPC_IFACE, 0, &error))
    {
      fpi_image_device_open_complete (img_dev, error);
      return;
    }

  FpiSsm *ssm = fpi_ssm_new (dev, open_ssm_run, OPEN_NUM_STATES);
  fpi_ssm_start (ssm, open_ssm_done);
}

static void
surface_fpc_close (FpImageDevice *img_dev)
{
  FpDevice *dev = FP_DEVICE (img_dev);
  FpiDeviceSurfaceFpc *self = FPI_DEVICE_SURFACE_FPC (dev);
  GError *error = NULL;

  g_clear_pointer (&self->finger_off_timeout, g_source_destroy);
  g_clear_pointer (&self->cancel_fallback_timeout, g_source_destroy);
  g_clear_pointer (&self->img_buf, g_free);
  g_clear_object (&self->capture_cancel);

  g_usb_device_release_interface (fpi_device_get_usb_device (dev),
                                  SURFACE_FPC_IFACE, 0, &error);
  fpi_image_device_close_complete (img_dev, error);
}

/* ---------- CAPTURE SSM ---------- */

enum capture_states {
  CAP_SEND_CANCEL,
  CAP_RECV_CANCEL,
  CAP_SEND_CAPTURE,
  CAP_RECV_FIRST,
  CAP_RECV_NEXT,
  CAP_NUM_STATES,
};

static void
finish_deactivate_if_needed (FpiDeviceSurfaceFpc *self)
{
  g_clear_pointer (&self->cancel_fallback_timeout, g_source_destroy);

  if (self->deactivating)
    {
      self->deactivating = FALSE;
      self->active = FALSE;
      fpi_image_device_deactivate_complete (FP_IMAGE_DEVICE (self), NULL);
    }
}

static void
cap_cmd_cb (FpiUsbTransfer *transfer,
            FpDevice       *dev,
            gpointer        user_data,
            GError         *error)
{
  FpiDeviceSurfaceFpc *self = FPI_DEVICE_SURFACE_FPC (dev);

  if (error)
    {
      if (self->deactivating || g_error_matches (error, G_IO_ERROR, G_IO_ERROR_CANCELLED))
        {
          g_error_free (error);
          fpi_ssm_mark_completed (transfer->ssm);
          return;
        }
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  if (self->deactivating)
    {
      fpi_ssm_mark_completed (transfer->ssm);
      return;
    }

  if (fpi_ssm_get_cur_state (transfer->ssm) == CAP_SEND_CANCEL)
    fpi_ssm_next_state_delayed (transfer->ssm, 15);
  else
    fpi_ssm_next_state_delayed (transfer->ssm, 10);
}

static void
cap_cancel_read_cb (FpiUsbTransfer *transfer,
                    FpDevice       *dev,
                    gpointer        user_data,
                    GError         *error)
{
  FpiDeviceSurfaceFpc *self = FPI_DEVICE_SURFACE_FPC (dev);

  if (error)
    {
      if (self->deactivating || g_error_matches (error, G_IO_ERROR, G_IO_ERROR_CANCELLED))
        {
          g_error_free (error);
          fpi_ssm_mark_completed (transfer->ssm);
          return;
        }
      if (g_error_matches (error, G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_TIMED_OUT))
        {
          g_error_free (error);
          fpi_ssm_next_state (transfer->ssm);
          return;
        }
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  if (self->deactivating)
    {
      fpi_ssm_mark_completed (transfer->ssm);
      return;
    }

  if (transfer->actual_length == SURFACE_FPC_PKT_SIZE && self->flush_count < 8)
    {
      self->flush_count++;
      fpi_ssm_jump_to_state (transfer->ssm, CAP_RECV_CANCEL);
      return;
    }

  fpi_ssm_next_state (transfer->ssm);
}

static void
submit_captured_image (FpiDeviceSurfaceFpc *self)
{
  FpImageDevice *img_dev = FP_IMAGE_DEVICE (self);

  if (self->apply_col_fix)
    fix_fpc_columns (self->img_buf, self->width, self->height);

  if (!check_image_quality (self->img_buf, self->width, self->height))
    {
      fp_dbg ("Low quality / off-center capture; asking user to retry");
      fpi_image_device_retry_scan (img_dev, FP_DEVICE_RETRY_CENTER_FINGER);
      return;
    }

  normalize_local_contrast (self->img_buf, self->width, self->height);
  feather_edges_to_white (self->img_buf, self->width, self->height, SURFACE_FPC_FEATHER_PX);

  /* Pad with white border so NBIS mindtct keeps real minutiae near the sensor edges */
  guint pad = SURFACE_FPC_PAD_PX;
  guint pw = self->width + 2 * pad;
  guint ph = self->height + 2 * pad;
  FpImage *img = fp_image_new (pw, ph);
  guint8 *dst = (guint8 *) fp_image_get_data (img, NULL);

  memset (dst, 255, (gsize) pw * ph);
  for (guint y = 0; y < self->height; y++)
    memcpy (dst + (gsize) (y + pad) * pw + pad,
            self->img_buf + (gsize) y * self->width,
            self->width);

  img->ppmm = 20.0; /* FPC1021 native 508 DPI */
  img->flags = FPI_IMAGE_NONE;

  fpi_image_device_image_captured (img_dev, img);
}

static void
cap_first_read_cb (FpiUsbTransfer *transfer,
                   FpDevice       *dev,
                   gpointer        user_data,
                   GError         *error)
{
  FpiDeviceSurfaceFpc *self = FPI_DEVICE_SURFACE_FPC (dev);
  FpImageDevice *img_dev = FP_IMAGE_DEVICE (dev);

  if (error)
    {
      if (self->deactivating || g_error_matches (error, G_IO_ERROR, G_IO_ERROR_CANCELLED))
        {
          g_error_free (error);
          fpi_ssm_mark_completed (transfer->ssm);
          return;
        }
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  if (self->deactivating)
    {
      fpi_ssm_mark_completed (transfer->ssm);
      return;
    }

  if (transfer->actual_length >= 2)
    {
      guint16 hdr = (guint16) (transfer->buffer[0] | (transfer->buffer[1] << 8));
      if (hdr == RESP_CANCEL_HDR)
        {
          fp_dbg ("Received cancel response (0x1008) while awaiting finger");
          fpi_ssm_mark_completed (transfer->ssm);
          return;
        }
    }

  if (transfer->actual_length < 6)
    {
      fp_warn ("Short first capture packet: %" G_GSSIZE_FORMAT " bytes", transfer->actual_length);
      fpi_image_device_retry_scan (img_dev, FP_DEVICE_RETRY_GENERAL);
      fpi_ssm_jump_to_state_delayed (transfer->ssm, CAP_SEND_CANCEL, 100);
      return;
    }

  guint16 hdr      = (guint16) (transfer->buffer[0] | (transfer->buffer[1] << 8));
  guint16 err_code = (guint16) (transfer->buffer[2] | (transfer->buffer[3] << 8));
  guint16 img_size = (guint16) (transfer->buffer[4] | (transfer->buffer[5] << 8));

  fp_dbg ("Capture pkt0: hdr=0x%04x err=0x%04x img_size=%u actual=%" G_GSSIZE_FORMAT,
          hdr, err_code, img_size, transfer->actual_length);

  if (err_code == 5)
    {
      fpi_ssm_mark_completed (transfer->ssm);
      return;
    }

  if (err_code != 0 || img_size < SURFACE_FPC_PKT_SIZE)
    {
      fpi_image_device_retry_scan (img_dev, FP_DEVICE_RETRY_GENERAL);
      fpi_ssm_jump_to_state_delayed (transfer->ssm, CAP_SEND_CANCEL, 100);
      return;
    }

  /* Finger touched the sensor and capture started */
  self->finger_reported = TRUE;
  fpi_image_device_report_finger_status (img_dev, TRUE);

  gsize full_size = (gsize) self->width * self->height;
  g_clear_pointer (&self->img_buf, g_free);
  self->img_buf = g_malloc0 (full_size);
  self->img_expected = MIN ((gsize) img_size, full_size);

  gsize first_payload = (gsize) (transfer->actual_length - 6);
  if (first_payload > self->img_expected)
    first_payload = self->img_expected;

  memcpy (self->img_buf, transfer->buffer + 6, first_payload);
  self->img_received = first_payload;

  fpi_ssm_next_state (transfer->ssm);
}

static void
cap_next_read_cb (FpiUsbTransfer *transfer,
                  FpDevice       *dev,
                  gpointer        user_data,
                  GError         *error)
{
  FpiDeviceSurfaceFpc *self = FPI_DEVICE_SURFACE_FPC (dev);
  FpImageDevice *img_dev = FP_IMAGE_DEVICE (dev);

  if (error)
    {
      if (self->deactivating || g_error_matches (error, G_IO_ERROR, G_IO_ERROR_CANCELLED))
        {
          g_error_free (error);
          fpi_ssm_mark_completed (transfer->ssm);
          return;
        }
      if (g_error_matches (error, G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_TIMED_OUT))
        {
          g_error_free (error);
          fpi_image_device_retry_scan (img_dev, FP_DEVICE_RETRY_GENERAL);
          fpi_ssm_mark_completed (transfer->ssm);
          return;
        }
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  if (self->deactivating)
    {
      fpi_ssm_mark_completed (transfer->ssm);
      return;
    }

  if (transfer->actual_length >= 2)
    {
      guint16 hdr = (guint16) (transfer->buffer[0] | (transfer->buffer[1] << 8));
      if (hdr == RESP_CANCEL_HDR)
        {
          fpi_ssm_mark_completed (transfer->ssm);
          return;
        }
    }

  if (transfer->actual_length <= 2)
    {
      fpi_image_device_retry_scan (img_dev, FP_DEVICE_RETRY_GENERAL);
      fpi_ssm_mark_completed (transfer->ssm);
      return;
    }

  gsize payload = (gsize) (transfer->actual_length - 2);
  gsize remaining = self->img_expected - self->img_received;
  if (payload > remaining)
    payload = remaining;

  memcpy (self->img_buf + self->img_received, transfer->buffer + 2, payload);
  self->img_received += payload;

  if (self->img_received >= self->img_expected)
    {
      submit_captured_image (self);
      fpi_ssm_mark_completed (transfer->ssm);
      return;
    }

  fpi_ssm_jump_to_state (transfer->ssm, CAP_RECV_NEXT);
}

static void
capture_ssm_run (FpiSsm *ssm, FpDevice *dev)
{
  FpiDeviceSurfaceFpc *self = FPI_DEVICE_SURFACE_FPC (dev);
  FpiUsbTransfer *transfer;

  if (self->deactivating)
    {
      fpi_ssm_mark_completed (ssm);
      return;
    }

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case CAP_SEND_CANCEL:
      self->flush_count = 0;
      send_cmd_async (dev, CMD_CANCEL, ssm, self->capture_cancel, cap_cmd_cb);
      break;

    case CAP_RECV_CANCEL:
      transfer = fpi_usb_transfer_new (dev);
      transfer->ssm = ssm;
      transfer->short_is_error = FALSE;
      fpi_usb_transfer_fill_bulk (transfer, SURFACE_FPC_EP_IN, SURFACE_FPC_PKT_SIZE);
      fpi_usb_transfer_submit (transfer, FLUSH_TIMEOUT_MS, self->capture_cancel,
                               cap_cancel_read_cb, NULL);
      break;

    case CAP_SEND_CAPTURE:
      send_cmd_async (dev, CMD_CAPTURE, ssm, self->capture_cancel, cap_cmd_cb);
      break;

    case CAP_RECV_FIRST:
      transfer = fpi_usb_transfer_new (dev);
      transfer->ssm = ssm;
      transfer->short_is_error = FALSE;
      fpi_usb_transfer_fill_bulk (transfer, SURFACE_FPC_EP_IN, SURFACE_FPC_PKT_SIZE);
      /* timeout=0: blocks until finger touches or cancel command/cancellable fires */
      fpi_usb_transfer_submit (transfer, 0, self->capture_cancel,
                               cap_first_read_cb, NULL);
      break;

    case CAP_RECV_NEXT:
      {
        gsize remaining = self->img_expected - self->img_received;
        gsize chunk = MIN (remaining + 2, SURFACE_FPC_PKT_SIZE);

        transfer = fpi_usb_transfer_new (dev);
        transfer->ssm = ssm;
        transfer->short_is_error = FALSE;
        fpi_usb_transfer_fill_bulk (transfer, SURFACE_FPC_EP_IN, chunk);
        fpi_usb_transfer_submit (transfer, DATA_TIMEOUT_MS, self->capture_cancel,
                                 cap_next_read_cb, NULL);
        break;
      }
    }
}

static void
capture_ssm_done (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpiDeviceSurfaceFpc *self = FPI_DEVICE_SURFACE_FPC (dev);

  self->capture_ssm = NULL;
  g_clear_object (&self->capture_cancel);
  g_clear_pointer (&self->img_buf, g_free);

  if (self->deactivating)
    {
      g_clear_error (&error);
      finish_deactivate_if_needed (self);
      return;
    }

  if (error)
    fpi_image_device_session_error (FP_IMAGE_DEVICE (dev), error);
}

static void
start_capture (FpiDeviceSurfaceFpc *self)
{
  if (self->deactivating || self->capture_ssm != NULL)
    return;

  self->finger_reported = FALSE;
  self->capture_cancel = g_cancellable_new ();
  self->capture_ssm = fpi_ssm_new (FP_DEVICE (self), capture_ssm_run, CAP_NUM_STATES);
  fpi_ssm_start (self->capture_ssm, capture_ssm_done);
}

/* ---------- ImageDevice lifecycle ---------- */

static void
finger_off_timeout_cb (FpDevice *dev, gpointer user_data)
{
  FpiDeviceSurfaceFpc *self = FPI_DEVICE_SURFACE_FPC (dev);

  self->finger_off_timeout = NULL;

  if (self->deactivating || !self->active)
    return;

  self->finger_reported = FALSE;
  fpi_image_device_report_finger_status (FP_IMAGE_DEVICE (dev), FALSE);
}

static void
surface_fpc_activate (FpImageDevice *img_dev)
{
  FpiDeviceSurfaceFpc *self = FPI_DEVICE_SURFACE_FPC (img_dev);

  self->active = TRUE;
  self->deactivating = FALSE;
  self->finger_reported = FALSE;

  fpi_image_device_activate_complete (img_dev, NULL);
}

static void
surface_fpc_change_state (FpImageDevice *img_dev, FpiImageDeviceState state)
{
  FpiDeviceSurfaceFpc *self = FPI_DEVICE_SURFACE_FPC (img_dev);

  fp_dbg ("change_state -> %d", state);

  if (self->deactivating)
    return;

  if (state == FPI_IMAGE_DEVICE_STATE_AWAIT_FINGER_ON)
    {
      g_clear_pointer (&self->finger_off_timeout, g_source_destroy);
      start_capture (self);
    }
  else if (state == FPI_IMAGE_DEVICE_STATE_AWAIT_FINGER_OFF)
    {
      g_clear_pointer (&self->finger_off_timeout, g_source_destroy);
      self->finger_off_timeout = fpi_device_add_timeout (FP_DEVICE (self),
                                                         FINGER_OFF_DELAY_MS,
                                                         finger_off_timeout_cb,
                                                         NULL, NULL);
    }
}

static void
deactivate_cancel_cmd_cb (FpiUsbTransfer *transfer,
                          FpDevice       *dev,
                          gpointer        user_data,
                          GError         *error)
{
  if (error)
    {
      fp_dbg ("Cancel command on deactivate returned: %s", error->message);
      g_error_free (error);
    }
}

static void
cancel_fallback_timeout_cb (FpDevice *dev, gpointer user_data)
{
  FpiDeviceSurfaceFpc *self = FPI_DEVICE_SURFACE_FPC (dev);

  self->cancel_fallback_timeout = NULL;
  if (self->capture_cancel)
    g_cancellable_cancel (self->capture_cancel);
}

static void
surface_fpc_deactivate (FpImageDevice *img_dev)
{
  FpiDeviceSurfaceFpc *self = FPI_DEVICE_SURFACE_FPC (img_dev);

  self->deactivating = TRUE;
  g_clear_pointer (&self->finger_off_timeout, g_source_destroy);

  if (self->capture_ssm != NULL)
    {
      /* Ask MCU to abort gracefully so Bulk IN returns 0x1008 cleanly */
      send_cmd_async (FP_DEVICE (self), CMD_CANCEL, NULL, NULL, deactivate_cancel_cmd_cb);
      /* Fallback: hard-cancel transfer if MCU doesn't reply promptly */
      self->cancel_fallback_timeout = fpi_device_add_timeout (FP_DEVICE (self),
                                                              CANCEL_FALLBACK_MS,
                                                              cancel_fallback_timeout_cb,
                                                              NULL, NULL);
      return;
    }

  finish_deactivate_if_needed (self);
}

/* ---------- GObject / TOD registration ---------- */

static void
fpi_device_surface_fpc_init (FpiDeviceSurfaceFpc *self)
{
  self->width = 160;
  self->height = 160;
  self->apply_col_fix = TRUE;
}

static void
fpi_device_surface_fpc_class_init (FpiDeviceSurfaceFpcClass *klass)
{
  FpDeviceClass *dev_class = FP_DEVICE_CLASS (klass);
  FpImageDeviceClass *img_class = FP_IMAGE_DEVICE_CLASS (klass);

  dev_class->id = "surface_fpc";
  dev_class->full_name = "Microsoft Surface Type Cover Fingerprint Sensor (FPC)";
  dev_class->type = FP_DEVICE_TYPE_USB;
  dev_class->id_table = id_table;
  dev_class->scan_type = FP_SCAN_TYPE_PRESS;
  dev_class->nr_enroll_stages = 12;
  dev_class->temp_hot_seconds = -1;

  img_class->bz3_threshold = 15;
  img_class->img_open = surface_fpc_open;
  img_class->img_close = surface_fpc_close;
  img_class->activate = surface_fpc_activate;
  img_class->change_state = surface_fpc_change_state;
  img_class->deactivate = surface_fpc_deactivate;

  fpi_device_class_auto_initialize_features (dev_class);
}

G_MODULE_EXPORT GType
fpi_tod_shared_driver_get_type (void)
{
  return FPI_TYPE_DEVICE_SURFACE_FPC;
}
