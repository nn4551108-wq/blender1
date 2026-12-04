/* SPDX-FileCopyrightText: 2001-2002 NaN Holding BV. All rights reserved.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bke
 * \brief A structure to represent vector fonts,
 *   and to load them from PostScript fonts.
 */

#include "DNA_listBase.h"

#include "BLF_api.hh"

#include "BLI_map.hh"

#include "DNA_vec_types.h"

struct hb_font_t;

namespace blender {

struct Nurb;
struct PackedFile;
struct VFont;

/**
 * Font metric values explained:
 *
 * Baseline: Line where the text "rests", used as the origin vertical position for the glyphs.
 * Em height: Space most glyphs should fit within.
 * Ascent: the recommended distance above the baseline to fit most characters.
 * Descent: the recommended distance below the baseline to fit most characters.
 *
 * We obtain ascent and descent from the font itself (`FT_Face->ascender / face->height`).
 * And in some cases it is even the same value as `FT_Face->bbox.yMax / yMin`.
 * (font top and bottom respectively).
 *
 * The `em_ratio` here is relative to `FT_Face->bbox`.
 */
struct VFontData_Metrics {
  float scale;
  /* Calculated from the font. */
  float em_ratio;
  float ascend_ratio;
};

struct VFontData {
  /**
   * A hash that maps `uint -> VChar` (code-points to character outlines).
   *
   * \note values may be null when the character does not exist in the font.
   * This is done to differentiate characters known not to exist from
   * characters that have not yet been loaded.
   */
  Map<uint, struct VChar *> *characters;

  /**
   * A hash that maps `uint -> VChar` (glyph indices to glyph outlines), for shaped text.
   *
   * Text shaping outputs glyph indices of the font file rather than code-points,
   * so their outlines are loaded by index (see #BKE_vfontdata_glyph_from_freetypefont).
   *
   * #VFontData::characters is still used for text that isn't shaped: without HarfBuzz,
   * for fonts HarfBuzz can't read, and for characters the font has
   * no glyph for.
   *
   * \note values may be null as with #VFontData::characters.
   */
  Map<uint, struct VChar *> *glyphs;
  char name[128];

  VFontData_Metrics metrics;

  int variations_num;
  uint32_t variation_tags[BLF_VARIATIONS_MAX];
  float variation_values[BLF_VARIATIONS_MAX];

  /**
   * HarfBuzz font for shaping, reading the font file data (see #BKE_vfont_file_data).
   * Created on first use, as it's only needed for shaping, and kept so shaping
   * (especially for compressed WOFF/WOFF2 fonts) doesn't recreate it for every layout.
   * Null when not yet created; `hb_font_get_empty()` when the font can't be shaped so
   * creation isn't attempted again.
   */
  hb_font_t *hb_font;
};

struct VChar {
  ListBaseT<Nurb> nurbsbase;
  float width;
  /** Glyph bounding box from FreeType metrics (scaled to VFont units). */
  rctf bounds;
};

/**
 * Default metrics to use when the font wont load.
 */
void BKE_vfontdata_metrics_get_defaults(VFontData_Metrics *metrics);

/**
 * Construct a new #VFontData structure from free-type font data in `pf`.
 *
 * \param pf: The font data.
 * \retval A new #VFontData structure, or NULL if unable to load.
 */
VFontData *BKE_vfontdata_from_freetypefont(PackedFile *pf);
VFontData *BKE_vfontdata_copy(const VFontData *vfont_src, int flag);

VChar *BKE_vfontdata_char_from_freetypefont(VFont *vfont, unsigned int character);
VChar *BKE_vfontdata_glyph_from_freetypefont(VFont *vfont, unsigned int glyph_index);
VChar *BKE_vfontdata_char_copy(const VChar *vchar_src);

}  // namespace blender
