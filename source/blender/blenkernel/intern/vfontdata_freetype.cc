/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 * The Original Code is written by Rob Haarsma (phase). All rights reserved. */

/** \file
 * \ingroup bke
 *
 * This code parses the FreeType font outline data to chains of Blender's bezier-triples.
 * Additional information can be found at the bottom of this file.
 *
 * Code that uses exotic character maps is present but commented out.
 */

#include "MEM_guardedalloc.h"

#include "BLF_api.hh"

#include "BLI_listbase.hh"
#include "BLI_string.hh"
#include "BLI_string_utf8.hh"

#include "BKE_curve.hh"
#include "BKE_vfont.hh"
#include "BKE_vfontdata.hh"

#include "DNA_packedFile_types.h"
#include "DNA_vfont_types.h"

namespace blender {

#define VFONT_BLF_SIZE 16

extern const void *builtin_font_data;
extern int builtin_font_size;

void BKE_vfontdata_metrics_get_defaults(VFontData_Metrics *metrics)
{
  metrics->scale = BLF_VFONT_METRICS_SCALE_DEFAULT;
  metrics->em_ratio = BLF_VFONT_METRICS_EM_RATIO_DEFAULT;
  metrics->ascend_ratio = BLF_VFONT_METRICS_ASCEND_RATIO_DEFAULT;
}

VFontData *BKE_vfontdata_from_freetypefont(PackedFile *pf)
{
  int fontid = BLF_load_mem("FTVFont", static_cast<const uchar *>(pf->data), pf->size);
  if (fontid == -1) {
    return nullptr;
  }

  /* allocate blender font */
  VFontData *vfd = MEM_new_zeroed<VFontData>("FTVFontData");

  /* Get the font name. */
  char *name = BLF_display_name_from_id(fontid);
  const size_t name_len = STRNCPY_RLEN(vfd->name, name);
  /* BLF_display_name result must be freed. */
  MEM_delete(name);

  BLI_str_utf8_invalid_strip(vfd->name, name_len);

  if (!BLF_get_vfont_metrics(
          fontid, &vfd->metrics.ascend_ratio, &vfd->metrics.em_ratio, &vfd->metrics.scale))
  {
    BKE_vfontdata_metrics_get_defaults(&vfd->metrics);
  }

  BLF_size(fontid, VFONT_BLF_SIZE);
  vfd->variations_num = BLF_get_variation_coords(
      fontid, vfd->variation_tags, vfd->variation_values, BLF_VARIATIONS_MAX);

  vfd->characters = MEM_new<Map<uint, VChar *>>(__func__);
  vfd->characters->reserve(255);
  vfd->glyphs = MEM_new<Map<uint, VChar *>>(__func__);

  BLF_unload_id(fontid);

  return vfd;
}

static Map<uint, VChar *> *vfontdata_chars_copy(const Map<uint, VChar *> *chars_src)
{
  Map<uint, VChar *> *chars_dst = MEM_new<Map<uint, VChar *>>(__func__);
  chars_dst->reserve(chars_src->size());
  for (const auto &item : chars_src->items()) {
    VChar *vchar_src = item.value;
    VChar *vchar_dst = vchar_src ? BKE_vfontdata_char_copy(vchar_src) : nullptr;
    chars_dst->add(item.key, vchar_dst);
  }
  return chars_dst;
}

VFontData *BKE_vfontdata_copy(const VFontData *vfont_src, const int /*flag*/)
{
  VFontData *vfont_dst = MEM_dupalloc(vfont_src);
  vfont_dst->hb_font = nullptr;

  if (vfont_src->characters != nullptr) {
    vfont_dst->characters = vfontdata_chars_copy(vfont_src->characters);
  }
  if (vfont_src->glyphs != nullptr) {
    vfont_dst->glyphs = vfontdata_chars_copy(vfont_src->glyphs);
  }

  return vfont_dst;
}

/**
 * Load the font into BLF, the caller must unload the result (unless it's -1).
 */
static int vfont_blf_load(VFont *vfont)
{
  int font_id = -1;

  if (BKE_vfont_is_builtin(vfont)) {
    font_id = BLF_load_mem(
        vfont->data->name, static_cast<const uchar *>(builtin_font_data), builtin_font_size);
  }
  else if (vfont->temp_pf) {
    font_id = BLF_load_mem(
        vfont->data->name, static_cast<const uchar *>(vfont->temp_pf->data), vfont->temp_pf->size);
  }

  return font_id;
}

/**
 * Convert a character or glyph to curves with `to_curves_fn` (passed the BLF font),
 * adding the result to `vchars`: null when conversion fails so it isn't attempted again.
 */
static VChar *vfont_vchar_load(VFont *vfont,
                               Map<uint, VChar *> *vchars,
                               const uint key,
                               const FunctionRef<bool(int font_id, VChar *che)> to_curves_fn)
{
  const int font_id = vfont_blf_load(vfont);
  if (font_id == -1) {
    return nullptr;
  }

  VChar *che = MEM_new_zeroed<VChar>("objfnt_char");

  /* need to set a size for embolden, etc. */
  BLF_size(font_id, VFONT_BLF_SIZE);

  if (!to_curves_fn(font_id, che)) {
    MEM_delete(che);
    che = nullptr;
  }

  vchars->add(key, che);
  BLF_unload_id(font_id);
  return che;
}

VChar *BKE_vfontdata_char_from_freetypefont(VFont *vfont, uint character)
{
  if (!vfont) {
    return nullptr;
  }

  /* If the default font is selected (usually because nothing has been selected)
   * then allow use of the fallback font stack when characters are not found in it.
   * This allows a nice first experience, for testing, and allows the translation of the initial
   * "Text" string. However, when a different specific font then do not use fallback,
   * only allow characters that are included in that font.
   * Do this for predictable control of what is shown when selecting specific fonts,
   * also for consistent output when the UI fonts are changed or updated. */
  const bool use_fallback = BKE_vfont_is_builtin(vfont);

  return vfont_vchar_load(vfont, vfont->data->characters, character, [&](int font_id, VChar *che) {
    return BLF_character_to_curves(font_id,
                                   character,
                                   &che->nurbsbase,
                                   vfont->data->metrics.scale,
                                   use_fallback,
                                   &che->width,
                                   &che->bounds);
  });
}

VChar *BKE_vfontdata_glyph_from_freetypefont(VFont *vfont, uint glyph_index)
{
  if (!vfont) {
    return nullptr;
  }

  return vfont_vchar_load(vfont, vfont->data->glyphs, glyph_index, [&](int font_id, VChar *che) {
    return BLF_glyph_to_curves(font_id,
                               glyph_index,
                               &che->nurbsbase,
                               vfont->data->metrics.scale,
                               &che->width,
                               &che->bounds);
  });
}

VChar *BKE_vfontdata_char_copy(const VChar *vchar_src)
{
  VChar *vchar_dst = MEM_dupalloc(vchar_src);

  vchar_dst->nurbsbase.clear_no_delete();
  BKE_nurbList_duplicate(&vchar_dst->nurbsbase, &vchar_src->nurbsbase);

  return vchar_dst;
}

}  // namespace blender
