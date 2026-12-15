/* SPDX-FileCopyrightText: 2001-2002 NaN Holding BV. All rights reserved.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup imbuf
 */

#include <cmath>

#include "MEM_guardedalloc.h"

#include "BLI_array.hh"
#include "BLI_math_base_c.hh"
#include "BLI_utildefines.hh"
#include "BLI_vector.hh"

#include "IMB_filter.hh"
#include "IMB_imbuf.hh"
#include "IMB_imbuf_types.hh"

namespace blender {

static void filtcolum(uchar *point, int y, int skip)
{
  uint c1, c2, c3, error;
  uchar *point2;

  if (y > 1) {
    c1 = c2 = *point;
    point2 = point;
    error = 2;
    for (y--; y > 0; y--) {
      point2 += skip;
      c3 = *point2;
      c1 += (c2 << 1) + c3 + error;
      error = c1 & 3;
      *point = c1 >> 2;
      point = point2;
      c1 = c2;
      c2 = c3;
    }
    *point = (c1 + (c2 << 1) + c2 + error) >> 2;
  }
}

static void filtcolumf(float *point, int y, int skip)
{
  float c1, c2, c3, *point2;

  if (y > 1) {
    c1 = c2 = *point;
    point2 = point;
    for (y--; y > 0; y--) {
      point2 += skip;
      c3 = *point2;
      c1 += (c2 * 2) + c3;
      *point = 0.25f * c1;
      point = point2;
      c1 = c2;
      c2 = c3;
    }
    *point = 0.25f * (c1 + (c2 * 2) + c2);
  }
}

void IMB_filtery(ImBuf *ibuf)
{
  uchar *point = ibuf->byte_data_for_write();
  float *pointf = ibuf->float_data_for_write();

  int x = ibuf->x;
  int y = ibuf->y;
  int skip = x << 2;

  for (; x > 0; x--) {
    if (point) {
      if (ibuf->color_mode == ImColorMode::RGBA) {
        filtcolum(point, y, skip);
      }
      point++;
      filtcolum(point, y, skip);
      point++;
      filtcolum(point, y, skip);
      point++;
      filtcolum(point, y, skip);
      point++;
    }
    if (pointf) {
      if (ibuf->color_mode == ImColorMode::RGBA) {
        filtcolumf(pointf, y, skip);
      }
      pointf++;
      filtcolumf(pointf, y, skip);
      pointf++;
      filtcolumf(pointf, y, skip);
      pointf++;
      filtcolumf(pointf, y, skip);
      pointf++;
    }
  }
}

void IMB_mask_filter_extend(char *mask, int width, int height)
{
  const char *row1, *row2, *row3;
  int rowlen, x, y;
  char *temprect;

  rowlen = width;

  /* make a copy, to prevent flooding */
  temprect = MEM_dupalloc(mask);

  for (y = 1; y <= height; y++) {
    /* setup rows */
    row1 = static_cast<char *>(temprect + (y - 2) * rowlen);
    row2 = row1 + rowlen;
    row3 = row2 + rowlen;
    if (y == 1) {
      row1 = row2;
    }
    else if (y == height) {
      row3 = row2;
    }

    for (x = 0; x < rowlen; x++) {
      if (mask[((y - 1) * rowlen) + x] == 0) {
        if (*row1 || *row2 || *row3 || *(row1 + 1) || *(row3 + 1)) {
          mask[((y - 1) * rowlen) + x] = FILTER_MASK_MARGIN;
        }
        else if ((x != rowlen - 1) && (*(row1 + 2) || *(row2 + 2) || *(row3 + 2))) {
          mask[((y - 1) * rowlen) + x] = FILTER_MASK_MARGIN;
        }
      }

      if (x != 0) {
        row1++;
        row2++;
        row3++;
      }
    }
  }

  MEM_delete(temprect);
}

void IMB_mask_clear(ImBuf *ibuf, const char *mask, int val)
{
  int x, y;
  if (float *float_data = ibuf->float_data_for_write()) {
    for (x = 0; x < ibuf->x; x++) {
      for (y = 0; y < ibuf->y; y++) {
        if (mask[ibuf->x * y + x] == val) {
          float *col = float_data + 4 * (ibuf->x * y + x);
          col[0] = col[1] = col[2] = col[3] = 0.0f;
        }
      }
    }
  }
  else {
    uchar *byte_data = ibuf->byte_data_for_write();
    /* char buffer */
    for (x = 0; x < ibuf->x; x++) {
      for (y = 0; y < ibuf->y; y++) {
        if (mask[ibuf->x * y + x] == val) {
          char *col = reinterpret_cast<char *>(byte_data + 4 * ibuf->x * y + x);
          col[0] = col[1] = col[2] = col[3] = 0;
        }
      }
    }
  }
}

static int filter_make_index(const int x, const int y, const int w, const int h)
{
  if (x < 0 || x >= w || y < 0 || y >= h) {
    return -1; /* return bad index */
  }

  return y * w + x;
}

static int check_pixel_assigned(
    const void *buffer, const char *mask, const int index, const int depth, const bool is_float)
{
  int res = 0;

  if (index >= 0) {
    const int alpha_index = depth * index + (depth - 1);

    if (mask != nullptr) {
      res = mask[index] != 0 ? 1 : 0;
    }
    else if ((is_float && (static_cast<const float *>(buffer))[alpha_index] != 0.0f) ||
             (!is_float && (static_cast<const uchar *>(buffer))[alpha_index] != 0))
    {
      res = 1;
    }
  }

  return res;
}

namespace {

struct ExtendPixel {
  int index;
  bool written;
  float color[4];
};

}  // namespace

/**
 * Each pass fills every unassigned pixel that has an assigned 4-neighbour with the weighted
 * average of its assigned 8-neighbours.
 *
 * The first pass scans the whole image for such pixels. Each later pass only visits the
 * unassigned 8-neighbours of the pixels filled in the pass before, as no other pixel can change.
 * All values of a pass are computed before any of them is written, so each one only depends on
 * the pixels from the previous pass.
 */
void IMB_filter_extend(ImBuf *ibuf, char *mask, int filter)
{
  const int width = ibuf->x;
  const int height = ibuf->y;
  const int depth = 4; /* always 4 channels */
  const bool is_float = (ibuf->float_data() != nullptr);
  void *buf = is_float ? static_cast<void *>(ibuf->float_data_for_write()) :
                         static_cast<void *>(ibuf->byte_data_for_write());
  const float weight[9] = {1, 2, 1, 2, 0, 2, 1, 2, 1};

  auto is_assigned = [&](const int x, const int y) {
    return check_pixel_assigned(
               buf, mask, filter_make_index(x, y, width, height), depth, is_float) != 0;
  };
  auto touches_assigned = [&](const int x, const int y) {
    return is_assigned(x - 1, y) || is_assigned(x + 1, y) || is_assigned(x, y - 1) ||
           is_assigned(x, y + 1);
  };

  if (filter <= 0 || width <= 0 || height <= 0) {
    return;
  }

  /* Pixels to visit in this pass. First pass: every unassigned pixel next to an assigned one. */
  Vector<int> candidates;
  for (int y = 0; y < height; y++) {
    for (int x = 0; x < width; x++) {
      if (!is_assigned(x, y) && touches_assigned(x, y)) {
        candidates.append(y * width + x);
      }
    }
  }

  Vector<ExtendPixel> pixels;
  Vector<int> next;
  Array<bool> queued(size_t(width) * height, false);

  for (int r = 0; r < filter && !candidates.is_empty(); r++) {
    /* Compute the new values from the state before this pass. */
    pixels.resize(candidates.size());
    for (const int64_t i : candidates.index_range()) {
      ExtendPixel &pixel = pixels[i];
      pixel.index = candidates[i];
      pixel.written = false;
      const int x = pixel.index % width;
      const int y = pixel.index / width;
      if (is_assigned(x, y) || !touches_assigned(x, y)) {
        continue;
      }
      float wsum = 0;
      float acc[4] = {0, 0, 0, 0};
      int k = 0;
      for (int i_ofs = -1; i_ofs <= 1; i_ofs++) {
        for (int j_ofs = -1; j_ofs <= 1; j_ofs++) {
          if (i_ofs != 0 || j_ofs != 0) {
            const int tmpindex = filter_make_index(x + i_ofs, y + j_ofs, width, height);
            if (check_pixel_assigned(buf, mask, tmpindex, depth, is_float)) {
              float tmp[4];
              for (int c = 0; c < depth; c++) {
                tmp[c] = is_float ? static_cast<const float *>(buf)[depth * tmpindex + c] :
                                    float(static_cast<const uchar *>(buf)[depth * tmpindex + c]);
              }
              wsum += weight[k];
              for (int c = 0; c < depth; c++) {
                acc[c] += weight[k] * tmp[c];
              }
            }
          }
          k++;
        }
      }
      if (wsum != 0) {
        for (int c = 0; c < depth; c++) {
          pixel.color[c] = acc[c] / wsum;
        }
        pixel.written = true;
      }
    }

    /* Write them all at once. */
    bool any_written = false;
    for (const ExtendPixel &pixel : pixels) {
      if (!pixel.written) {
        continue;
      }
      if (is_float) {
        float *dst = static_cast<float *>(buf) + size_t(depth) * pixel.index;
        for (int c = 0; c < depth; c++) {
          dst[c] = pixel.color[c];
        }
      }
      else {
        uchar *dst = static_cast<uchar *>(buf) + size_t(depth) * pixel.index;
        for (int c = 0; c < depth; c++) {
          const float value = pixel.color[c];
          dst[c] = value > 255 ? 255 : (value < 0 ? 0 : uchar(roundf(value)));
        }
      }
      if (mask != nullptr) {
        mask[pixel.index] = FILTER_MASK_MARGIN; /* assigned */
      }
      any_written = true;
    }
    if (!any_written) {
      break;
    }

    /* Next pass: unassigned 8-neighbours of the pixels that became assigned. Without a mask a
     * written pixel whose alpha averaged to zero stays unassigned, as before. */
    next.clear();
    for (const ExtendPixel &pixel : pixels) {
      const int x = pixel.index % width;
      const int y = pixel.index / width;
      if (!pixel.written || !is_assigned(x, y)) {
        continue;
      }
      for (int i_ofs = -1; i_ofs <= 1; i_ofs++) {
        for (int j_ofs = -1; j_ofs <= 1; j_ofs++) {
          const int nindex = filter_make_index(x + i_ofs, y + j_ofs, width, height);
          if (nindex >= 0 && !queued[nindex] && !is_assigned(x + i_ofs, y + j_ofs)) {
            queued[nindex] = true;
            next.append(nindex);
          }
        }
      }
    }
    /* Only reset the queued pixels: clearing the whole array would cost a full image pass. */
    for (const int index : next) {
      queued[index] = false;
    }
    std::swap(candidates, next);
  }
}

void IMB_premultiply_rect(uint8_t *rect, ImColorMode color_mode, int w, int h)
{
  uint8_t *cp;
  int x, y, val;

  if (color_mode == ImColorMode::RGB) { /* put alpha at 255 */
    cp = rect;

    for (y = 0; y < h; y++) {
      for (x = 0; x < w; x++, cp += 4) {
        cp[3] = 255;
      }
    }
  }
  else {
    cp = rect;

    for (y = 0; y < h; y++) {
      for (x = 0; x < w; x++, cp += 4) {
        val = cp[3];
        cp[0] = (cp[0] * val) >> 8;
        cp[1] = (cp[1] * val) >> 8;
        cp[2] = (cp[2] * val) >> 8;
      }
    }
  }
}

void IMB_premultiply_rect_float(float *rect_float, int channels, int w, int h)
{
  float val, *cp;
  int x, y;

  if (channels == 4) {
    cp = rect_float;
    for (y = 0; y < h; y++) {
      for (x = 0; x < w; x++, cp += 4) {
        val = cp[3];
        cp[0] = cp[0] * val;
        cp[1] = cp[1] * val;
        cp[2] = cp[2] * val;
      }
    }
  }
}

void IMB_premultiply_alpha(ImBuf *ibuf)
{
  if (ibuf == nullptr) {
    return;
  }

  if (uchar *byte_data = ibuf->byte_data_for_write()) {
    IMB_premultiply_rect(byte_data, ibuf->color_mode, ibuf->x, ibuf->y);
  }

  if (float *float_data = ibuf->float_data_for_write()) {
    IMB_premultiply_rect_float(float_data, ibuf->channels, ibuf->x, ibuf->y);
  }
}

void IMB_unpremultiply_rect(uint8_t *rect, ImColorMode color_mode, int w, int h)
{
  uchar *cp;
  int x, y;
  float val;

  if (color_mode == ImColorMode::RGB) { /* put alpha at 255 */
    cp = rect;

    for (y = 0; y < h; y++) {
      for (x = 0; x < w; x++, cp += 4) {
        cp[3] = 255;
      }
    }
  }
  else {
    cp = rect;

    for (y = 0; y < h; y++) {
      for (x = 0; x < w; x++, cp += 4) {
        val = cp[3] != 0 ? 1.0f / float(cp[3]) : 1.0f;
        cp[0] = unit_float_to_uchar_clamp(cp[0] * val);
        cp[1] = unit_float_to_uchar_clamp(cp[1] * val);
        cp[2] = unit_float_to_uchar_clamp(cp[2] * val);
      }
    }
  }
}

void IMB_unpremultiply_rect_float(float *rect_float, int channels, int w, int h)
{
  float val, *fp;
  int x, y;

  if (channels == 4) {
    fp = rect_float;
    for (y = 0; y < h; y++) {
      for (x = 0; x < w; x++, fp += 4) {
        val = fp[3] != 0.0f ? 1.0f / fp[3] : 1.0f;
        fp[0] = fp[0] * val;
        fp[1] = fp[1] * val;
        fp[2] = fp[2] * val;
      }
    }
  }
}

void IMB_unpremultiply_alpha(ImBuf *ibuf)
{
  if (ibuf == nullptr) {
    return;
  }

  if (uchar *byte_data = ibuf->byte_data_for_write()) {
    IMB_unpremultiply_rect(byte_data, ibuf->color_mode, ibuf->x, ibuf->y);
  }

  if (float *float_data = ibuf->float_data_for_write()) {
    IMB_unpremultiply_rect_float(float_data, ibuf->channels, ibuf->x, ibuf->y);
  }
}

}  // namespace blender
