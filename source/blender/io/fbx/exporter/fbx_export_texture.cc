/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#include "fbx_export_texture.hh"

#include "fbx_export_custom_props.hh"

#include <cstdio>
#include <cstring>
#include <memory>
#include <optional>
#include <sys/stat.h>

#include "BKE_image.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_node.hh"
#include "BKE_node_legacy_types.hh"
#include "BKE_node_runtime.hh"
#include "BKE_report.hh"
#include "BLI_fileops.hh"
#include "BLI_path_utils.hh"
#include "BLI_string.hh"
#ifdef WIN32
#  include "BLI_winstuff.hh"
#endif
#include "DNA_image_types.h"
#include "DNA_node_types.h"
#include "DNA_packedFile_types.h"
#include "IO_path_util.hh"

#include <fmt/format.h>

namespace blender::io::fbx {

static bool texture_files_match(const char *src, const char *dst)
{
  BLI_stat_t src_stat, dst_stat;
  if (BLI_stat(src, &src_stat) != 0 || BLI_stat(dst, &dst_stat) != 0 ||
      !S_ISREG(src_stat.st_mode) || !S_ISREG(dst_stat.st_mode) ||
      src_stat.st_size != dst_stat.st_size)
  {
    return false;
  }

  using FilePtr = std::unique_ptr<FILE, decltype(&std::fclose)>;
  const FilePtr src_file(BLI_fopen(src, "rb"), std::fclose);
  const FilePtr dst_file(BLI_fopen(dst, "rb"), std::fclose);
  if (!src_file || !dst_file) {
    return false;
  }

  constexpr size_t buffer_size = 64 * 1024;
  char src_buffer[buffer_size], dst_buffer[buffer_size];
  while (true) {
    const size_t src_size = std::fread(src_buffer, 1, buffer_size, src_file.get());
    const size_t dst_size = std::fread(dst_buffer, 1, buffer_size, dst_file.get());
    if (src_size != dst_size || std::memcmp(src_buffer, dst_buffer, src_size) != 0) {
      return false;
    }
    if (src_size < sizeof(src_buffer)) {
      return !std::ferror(src_file.get()) && !std::ferror(dst_file.get());
    }
  }
}

static std::string texture_copy_filename(FbxExportContext &ctx, const char *src, const char *dst)
{
  const char *basename = BLI_path_basename(src);
  const char *extension = BLI_path_extension_or_end(basename);
  const StringRef stem(basename, extension - basename);
  const char *fbx_basename = BLI_path_basename(ctx.params.filepath);

  /* Keep the FBX and existing files intact. Reuse existing copies with matching contents. */
  for (int suffix = 0;; suffix++) {
    std::string name = suffix == 0 ? basename : fmt::format("{}_{}{}", stem, suffix, extension);
    if (BLI_strcasecmp(name.c_str(), fbx_basename) == 0) {
      continue;
    }
    const std::string path = dst + name;
    std::string key = name;
    BLI_str_tolower_ascii(key.data(), key.size());
    if (const std::string *other_src = ctx.texture_copy_sources.lookup_ptr(key)) {
      if (BLI_path_cmp(src, other_src->c_str()) == 0) {
        return name;
      }
      continue;
    }
    const bool exists = BLI_exists(path.c_str());
    if (exists && BLI_path_cmp(src, path.c_str()) != 0 && !texture_files_match(src, path.c_str()))
    {
      continue;
    }
    ctx.texture_copy_sources.add_new(std::move(key), src);
    if (!exists) {
      ctx.texture_copies.add({src, path});
    }
    return name;
  }
}

static ufbxw_video export_video(FbxExportContext &ctx, const Image &image)
{
  return ctx.image_videos.lookup_or_add_cb(&image, [&]() {
    const ufbxw_video video = ufbxw_create_video(ctx.fbx);
    ufbxw_set_name(ctx.fbx, video.id, BKE_id_name(image.id));
    char source[FILE_MAX];
    STRNCPY(source, image.filepath);
    if (!source[0]) {
      /* Packed images can have no file path, generate one from the datablock and library) name. */
      char name[FILE_MAXFILE];
      STRNCPY(name, BKE_id_name(image.id));
      BLI_path_make_safe_filename(name);
      if (image.id.lib) {
        char lib_name[FILE_MAXFILE];
        STRNCPY(lib_name, BKE_id_name(image.id.lib->id));
        BLI_path_make_safe_filename(lib_name);
        BLI_path_join(source, "//textures/packed", lib_name, name);
      }
      else {
        BLI_path_join(source, "//textures/packed", name);
      }
    }
    BLI_path_abs(source, ID_BLEND_PATH(ctx.bmain, &image.id));
    BLI_path_abs_from_cwd(source);
    BLI_path_normalize(source);
    char fbx_path[FILE_MAX];
    STRNCPY(fbx_path, ctx.params.filepath);
    BLI_path_abs_from_cwd(fbx_path);
    BLI_path_normalize(fbx_path);
    char destination[FILE_MAX];
    BLI_path_split_dir_part(fbx_path, destination);

    /* Embedded textures also store a relative path to the original image. */
    std::string absolute = source;
    std::string relative;
    if (ctx.params.texture_mode == eFBXTextureMode::Copy && BLI_is_file(source)) {
      relative = texture_copy_filename(ctx, source, destination);
      absolute = destination + relative;
    }
    else if (ctx.params.texture_mode == eFBXTextureMode::Absolute) {
      relative = absolute;
    }
    else {
      if (ctx.params.texture_mode == eFBXTextureMode::Copy) {
        BKE_reportf(
            ctx.params.reports, RPT_WARNING, "FBX Export: Could not copy image '%s'", source);
      }
      relative = path_reference(source, "", destination, PATH_REFERENCE_RELATIVE);
    }
    BLI_path_slash_forward_from_native(absolute.data());
    BLI_path_slash_forward_from_native(relative.data());
    ufbxw_video_set_filename(ctx.fbx, video, absolute.c_str());
    ufbxw_video_set_relative_filename(ctx.fbx, video, relative.c_str());
    export_custom_properties(ctx, video.id, image.id);
    if (ctx.params.texture_mode == eFBXTextureMode::Embed) {
      const PackedFile *packed = image.packedfiles.is_empty() ?
                                     nullptr :
                                     image.packedfiles.first()->packedfile;
      if (packed) {
        ufbxw_video_set_content(
            ctx.fbx, video, ufbxw_copy_byte_array(ctx.fbx, packed->data, packed->size));
      }
      else {
        if (const std::optional<Vector<char>> data = BLI_file_read_binary_as_mem(source)) {
          ufbxw_video_set_content(
              ctx.fbx, video, ufbxw_copy_byte_array(ctx.fbx, data->data(), data->size()));
        }
        else {
          BKE_reportf(
              ctx.params.reports, RPT_WARNING, "FBX Export: Could not embed image '%s'", source);
        }
      }
    }
    return video;
  });
}

const bNodeSocket *input_socket(const bNode *node, const char *name)
{
  return node ? bke::node_find_socket(*node, SOCK_IN, UString(name)) : nullptr;
}

const bNode *input_node(const bNode *node, const char *name)
{
  const bNodeSocket *socket = input_socket(node, name);
  if (!socket || socket->logically_linked_sockets().is_empty()) {
    return nullptr;
  }
  return &socket->logically_linked_sockets().first()->owner_node();
}

static float3 vector_input(const bNode &node, const char *name, const float3 fallback)
{
  const bNodeSocket *socket = input_socket(&node, name);
  return socket ? float3(socket->default_value_typed<bNodeSocketValueVector>()->value) : fallback;
}

ufbxw_texture export_texture(FbxExportContext &ctx, const bNode &image_node)
{
  const Image *image = id_cast<const Image *>(image_node.id);
  if (!image) {
    return {};
  }
  const ufbxw_video video = export_video(ctx, *image);
  const ufbxw_texture texture = ufbxw_create_texture(ctx.fbx, UFBXW_TEXTURE_FILE);
  ufbxw_set_name(ctx.fbx, texture.id, image_node.name);

  ufbxw_texture_set_video(ctx.fbx, texture, video);

  /* Write filenames on both Texture and Video. */
  ufbxw_texture_set_filename(ctx.fbx, texture, ufbxw_get_string(ctx.fbx, video.id, "Path").data);
  ufbxw_texture_set_relative_filename(
      ctx.fbx, texture, ufbxw_get_string(ctx.fbx, video.id, "RelPath").data);
  const NodeTexImage &settings = *static_cast<const NodeTexImage *>(image_node.storage);
  const int wrap = settings.extension == SHD_IMAGE_EXTENSION_REPEAT ? 0 : 1;
  ufbxw_set_int(ctx.fbx, texture.id, "WrapModeU", wrap);
  ufbxw_set_int(ctx.fbx, texture.id, "WrapModeV", wrap);
  ufbxw_add_int(ctx.fbx,
                texture.id,
                "AlphaSource",
                UFBXW_PROP_TYPE_ENUM,
                image->alpha_mode == IMA_ALPHA_IGNORE ? 0 : 2);
  ufbxw_set_bool(ctx.fbx, texture.id, "PremultiplyAlpha", image->alpha_mode == IMA_ALPHA_STRAIGHT);
  ufbxw_set_int(ctx.fbx, texture.id, "CurrentMappingType", 0); /* UV mapping. */
  ufbxw_set_bool(ctx.fbx, texture.id, "UseMaterial", true);
  ufbxw_set_bool(ctx.fbx, texture.id, "UseMipMap", false);

  const bNode *coordinates = input_node(&image_node, "Vector");
  if (coordinates && coordinates->typeinfo->type_legacy == SH_NODE_MAPPING) {
    const float3 translation = vector_input(*coordinates, "Location", float3(0));
    const float3 rotation = -vector_input(*coordinates, "Rotation", float3(0));
    float3 scale = vector_input(*coordinates, "Scale", float3(1));
    for (const int i : IndexRange(3)) {
      scale[i] = scale[i] == 0 ? 1 : 1.0f / scale[i];
    }
    ufbxw_set_vec3(
        ctx.fbx, texture.id, "Translation", {translation.x, translation.y, translation.z});
    ufbxw_set_vec3(ctx.fbx, texture.id, "Rotation", {rotation.x, rotation.y, rotation.z});
    ufbxw_set_vec3(ctx.fbx, texture.id, "Scaling", {scale.x, scale.y, scale.z});
    coordinates = input_node(coordinates, "Vector");
  }
  if (coordinates && coordinates->typeinfo->type_legacy == SH_NODE_UVMAP) {
    const NodeShaderUVMap &uvmap = *static_cast<const NodeShaderUVMap *>(coordinates->storage);
    ufbxw_set_string(ctx.fbx, texture.id, "UVSet", uvmap.uv_map);
  }
  /* TODO: Non-UV projections, arbitrary mapping nodes, image sequences and UDIM tiles.
   * The importer does not yet restore UV-set selection or image alpha-channel selection. */
  return texture;
}

}  // namespace blender::io::fbx
