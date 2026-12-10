/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * A grayscale image as a height (R5 of memo/relief_plan.md). The pixels are read as data, the
 * way a displacement map is: no color management, so a gray of 0.5 is half the height whatever
 * the file says about its color space. A 16 bit image gives 65535 levels, an 8 bit one 255; the
 * caller reports the step between two of them as a height. An image is not filtered by its
 * maker, so a blur in pixels comes with it.
 *
 * Part of sheet_kernel.cc; included before sheet_relief_raise.inc.
 */

/** A Gaussian blur of `sigma` pixels, along the rows and then the columns, held at the border. */
static void relief_image_blur(Vector<float> &chan, const int w, const int h, const float sigma)
{
  if (!(sigma > 0.0f) || chan.is_empty()) {
    return;
  }
  const int reach = std::max(1, int(ceilf(3.0f * sigma)));
  Vector<float> kernel(2 * reach + 1);
  float sum = 0.0f;
  for (int k = -reach; k <= reach; k++) {
    kernel[k + reach] = expf(-0.5f * float(k * k) / (sigma * sigma));
    sum += kernel[k + reach];
  }
  for (float &k : kernel) {
    k /= sum;
  }
  Vector<float> tmp(chan.size());
  for (int y = 0; y < h; y++) {
    for (int x = 0; x < w; x++) {
      float acc = 0.0f;
      for (int k = -reach; k <= reach; k++) {
        acc += kernel[k + reach] * chan[size_t(y) * w + std::clamp(x + k, 0, w - 1)];
      }
      tmp[size_t(y) * w + x] = acc;
    }
  }
  for (int y = 0; y < h; y++) {
    for (int x = 0; x < w; x++) {
      float acc = 0.0f;
      for (int k = -reach; k <= reach; k++) {
        acc += kernel[k + reach] * tmp[size_t(std::clamp(y + k, 0, h - 1)) * w + x];
      }
      chan[size_t(y) * w + x] = acc;
    }
  }
}

bool ReliefImage::load(const char *filepath,
                       const char *base,
                       const float blur,
                       const bool invert,
                       const char **r_why)
{
  char path[FILE_MAX];
  STRNCPY(path, filepath);
  BLI_path_abs(path, base);
  ImBuf *ibuf = IMB_load_image_from_filepath(path,
                                             ImBufFlags::ByteData |
                                                 ImBufFlags::NoColorspaceConvert |
                                                 ImBufFlags::AlphaChannelPacked);
  if (ibuf == nullptr) {
    *r_why = "Could not read the image";
    return false;
  }
  width = ibuf->x;
  height = ibuf->y;
  if (width < 2 || height < 2) {
    IMB_freeImBuf(ibuf);
    *r_why = "The image is too small";
    return false;
  }
  const size_t count = size_t(width) * size_t(height);
  gray.resize(int64_t(count));
  bool any_alpha = false;
  Vector<float> a;
  a.resize(int64_t(count));
  if (const float *f = ibuf->float_data()) {
    const int ch = std::max(ibuf->channels, 1);
    for (size_t i = 0; i < count; i++) {
      const float *px = &f[i * ch];
      gray[int64_t(i)] = (ch >= 3) ? (px[0] + px[1] + px[2]) / 3.0f : px[0];
      a[int64_t(i)] = (ch == 4) ? px[3] : (ch == 2 ? px[1] : 1.0f);
      any_alpha |= a[int64_t(i)] < 1.0f;
    }
    step = (ibuf->foptions.flag & PNG_16BIT) ? 1.0 / 65535.0 : 0.0;
  }
  else if (const uchar *b = ibuf->byte_data()) {
    for (size_t i = 0; i < count; i++) {
      const uchar *px = &b[i * 4];
      gray[int64_t(i)] = (float(px[0]) + float(px[1]) + float(px[2])) / (3.0f * 255.0f);
      a[int64_t(i)] = float(px[3]) / 255.0f;
      any_alpha |= px[3] < 255;
    }
    step = 1.0 / 255.0;
  }
  else {
    IMB_freeImBuf(ibuf);
    *r_why = "The image has no pixels";
    return false;
  }
  IMB_freeImBuf(ibuf);
  if (invert) {
    for (float &g : gray) {
      g = 1.0f - g;
    }
  }
  if (any_alpha) {
    alpha = std::move(a);
  }
  relief_image_blur(gray, width, height, blur);
  relief_image_blur(alpha, width, height, blur);
  return true;
}
