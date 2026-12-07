/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#include "fbx_export_material.hh"
#include "fbx_export_util.hh"

#include <cstdio>
#include <cstring>
#include <memory>
#include <optional>
#include <sys/stat.h>

#include "BKE_image.hh"
#include "BKE_image_format.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_node.hh"
#include "BKE_node_legacy_types.hh"
#include "BKE_node_runtime.hh"
#include "BKE_report.hh"
#include "BLI_fileops.hh"
#include "BLI_math_vector.hh"
#include "BLI_path_utils.hh"
#include "BLI_string.hh"
#ifdef WIN32
#  include "BLI_winstuff.hh"
#endif
#include "DEG_depsgraph_query.hh"
#include "DNA_image_types.h"
#include "DNA_material_types.h"
#include "DNA_node_types.h"
#include "DNA_packedFile_types.h"
#include "DNA_scene_types.h"
#include "DNA_world_types.h"
#include "IMB_imbuf.hh"
#include "IO_path_util.hh"

#include <fmt/format.h>

namespace blender::io::fbx {

static const bNodeSocket *input_socket(const bNode *node, const char *name)
{
  return node ? bke::node_find_socket(*node, SOCK_IN, UString(name)) : nullptr;
}

static const bNode *input_node(const bNode *node, const char *name)
{
  const bNodeSocket *socket = input_socket(node, name);
  if (!socket || socket->logically_linked_sockets().is_empty()) {
    return nullptr;
  }
  return &socket->logically_linked_sockets().first()->owner_node();
}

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

static bool packed_file_matches(const PackedFile &packed, const char *path)
{
  if (BLI_file_size(path) != packed.size) {
    return false;
  }
  const std::optional<Vector<char>> data = BLI_file_read_binary_as_mem(path);
  return data && data->size() == packed.size &&
         std::memcmp(data->data(), packed.data, size_t(packed.size)) == 0;
}

/* Destination filename for copying the texture at src (or writing its packed data)
 * to the dst directory, adding a pending copy when the file does not exist yet. */
static std::string texture_copy_filename(FbxExportContext &ctx,
                                         const char *src,
                                         const PackedFile *packed,
                                         const char *dst)
{
  const char *basename = BLI_path_basename(src);
  const char *extension = BLI_path_extension_or_end(basename);
  const StringRef stem(basename, extension - basename);
  const char *fbx_basename = BLI_path_basename(ctx.params.filepath);
  /* Different packed images can have the same path. */
  const std::string source = packed ? fmt::format("packed:{}", static_cast<const void *>(packed)) :
                                      src;

  /* Keep the FBX and existing files intact. Reuse existing copies with matching contents. */
  for (int suffix = 0;; suffix++) {
    std::string name = suffix == 0 ? basename : fmt::format("{}_{}{}", stem, suffix, extension);
    if (BLI_strcasecmp(name.c_str(), fbx_basename) == 0) {
      continue;
    }
    const std::string path = dst + name;
    std::string key = name;
    BLI_str_tolower_ascii(key.data(), key.size());
    if (const std::string *other_source = ctx.texture_copy_sources.lookup_ptr(key)) {
      if (*other_source == source) {
        return name;
      }
      continue;
    }
    const bool exists = BLI_exists(path.c_str());
    if (exists &&
        !(packed ? packed_file_matches(*packed, path.c_str()) :
                   BLI_path_cmp(src, path.c_str()) == 0 || texture_files_match(src, path.c_str())))
    {
      continue;
    }
    ctx.texture_copy_sources.add_new(std::move(key), source);
    if (!exists) {
      if (packed) {
        ctx.packed_texture_writes.append({path, packed});
      }
      else {
        ctx.texture_copies.add({src, path});
      }
    }
    return name;
  }
}

static const PackedFile *image_packed_file(const Image &image)
{
  return image.packedfiles.is_empty() ? nullptr : image.packedfiles.first()->packedfile;
}

/* Path relative to the FBX file for an image without a file path (e.g. a packed image).
 * Base it on the library and datablock names, and unique among exported images
 * so that importers can tell them apart. Extension is detected from packed data. */
static std::string generated_image_path(FbxExportContext &ctx, const Image &image)
{
  char name[FILE_MAXFILE];
  STRNCPY(name, BKE_id_name(image.id));
  BLI_path_make_safe_filename(name);
  std::string filename = name;
  if (const PackedFile *packed = image_packed_file(image)) {
    const eImbFileType type = IMB_test_image_type_from_memory(
        static_cast<const uchar *>(packed->data), size_t(packed->size));
    const char *extensions[BKE_IMAGE_PATH_EXT_MAX];
    if (type != IMB_FTYPE_NONE &&
        BKE_image_path_ext_from_imtype(BKE_ftype_to_imtype(type, nullptr), extensions) > 0 &&
        !BLI_path_extension_check_array(name, extensions))
    {
      filename += extensions[0];
    }
  }
  const char *extension = BLI_path_extension_or_end(filename.c_str());
  const StringRef stem(filename.c_str(), extension - filename.c_str());
  std::string dir = "textures/packed/";
  if (image.id.lib) {
    char lib_name[FILE_MAXFILE];
    STRNCPY(lib_name, BKE_id_name(image.id.lib->id));
    BLI_path_make_safe_filename(lib_name);
    dir += std::string(lib_name) + "/";
  }
  for (int suffix = 0;; suffix++) {
    std::string path = suffix == 0 ? dir + filename :
                                     fmt::format("{}{}_{}{}", dir, stem, suffix, extension);
    std::string key = path;
    BLI_str_tolower_ascii(key.data(), key.size());
    if (ctx.packed_texture_paths.add(std::move(key))) {
      return path;
    }
  }
}

static ufbxw_video export_video(FbxExportContext &ctx, const Image &image)
{
  return ctx.image_videos.lookup_or_add_cb(&image, [&]() {
    const ufbxw_video video = ufbxw_create_video(ctx.fbx);
    ufbxw_set_name(ctx.fbx, video.id, BKE_id_name(image.id));
    char fbx_path[FILE_MAX];
    STRNCPY(fbx_path, ctx.params.filepath);
    BLI_path_abs_from_cwd(fbx_path);
    BLI_path_normalize(fbx_path);
    char destination[FILE_MAX];
    BLI_path_split_dir_part(fbx_path, destination);

    char source[FILE_MAX];
    if (image.filepath[0]) {
      STRNCPY(source, image.filepath);
      BLI_path_abs(source, ID_BLEND_PATH(ctx.bmain, &image.id));
      BLI_path_abs_from_cwd(source);
    }
    else {
      BLI_path_join(source, destination, generated_image_path(ctx, image).c_str());
    }
    BLI_path_normalize(source);
    const PackedFile *packed = image_packed_file(image);
    const bool on_disk = BLI_is_file(source);

    /* Embedded textures also store a relative path to the original image. */
    std::string absolute = source;
    std::string relative;
    if (ctx.params.texture_mode == eFBXTextureMode::Copy && (packed || on_disk)) {
      /* Blender uses the packed data, also when there is a file at the image path. */
      relative = texture_copy_filename(ctx, source, packed, destination);
      absolute = destination + relative;
    }
    else {
      if (ctx.params.texture_mode == eFBXTextureMode::Copy) {
        BKE_reportf(
            ctx.params.reports, RPT_WARNING, "FBX Export: Could not copy image '%s'", source);
      }
      else if (!on_disk && ctx.params.texture_mode != eFBXTextureMode::Embed) {
        BKE_reportf(ctx.params.reports,
                    RPT_WARNING,
                    "FBX Export: Image '%s' has no file on disk, use the Copy or Embed texture "
                    "mode to export it",
                    BKE_id_name(image.id));
      }
      relative = ctx.params.texture_mode == eFBXTextureMode::Absolute ?
                     absolute :
                     path_reference(source, "", destination, PATH_REFERENCE_RELATIVE);
    }
    BLI_path_slash_forward_from_native(absolute.data());
    BLI_path_slash_forward_from_native(relative.data());
    ufbxw_video_set_filename(ctx.fbx, video, absolute.c_str());
    ufbxw_video_set_relative_filename(ctx.fbx, video, relative.c_str());
    export_custom_properties(ctx, video.id, image.id);
    if (ctx.params.texture_mode == eFBXTextureMode::Embed) {
      /* Reference the image data instead of copying it into the FBX scene.
       * Packed data is shared with the original image, so it stays valid until
       * the export finishes. */
      if (packed) {
        ufbxw_video_set_content(
            ctx.fbx, video, ufbxw_external_byte_array(ctx.fbx, packed->data, packed->size));
      }
      else {
        if (std::optional<Vector<char>> data = BLI_file_read_binary_as_mem(source)) {
          ctx.embedded_files.append(std::make_unique<Vector<char>>(std::move(*data)));
          const Vector<char> &file = *ctx.embedded_files.last();
          ufbxw_video_set_content(
              ctx.fbx, video, ufbxw_external_byte_array(ctx.fbx, file.data(), file.size()));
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

void write_texture_copies(const FbxExportContext &ctx)
{
  path_reference_copy(ctx.texture_copies);
  for (const auto &[path, packed] : ctx.packed_texture_writes) {
    bool written = false;
    if (BLI_file_ensure_parent_dir_exists(path.c_str())) {
      if (FILE *file = BLI_fopen(path.c_str(), "wb")) {
        written = std::fwrite(packed->data, 1, size_t(packed->size), file) == size_t(packed->size);
        written &= std::fclose(file) == 0;
      }
    }
    if (!written) {
      BKE_reportf(ctx.params.reports,
                  RPT_WARNING,
                  "FBX Export: Could not write packed image to '%s'",
                  path.c_str());
    }
  }
}

static float3 vector_input(const bNode &node, const char *name, const float3 fallback)
{
  const bNodeSocket *socket = input_socket(&node, name);
  return socket ? float3(socket->default_value_typed<bNodeSocketValueVector>()->value) : fallback;
}

static ufbxw_texture export_texture(FbxExportContext &ctx, const bNode &image_node)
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

static const bNode *find_principled(const Material *material)
{
  if (!material || !material->nodetree) {
    return nullptr;
  }
  const bNodeTree &tree = *material->nodetree;
  tree.ensure_topology_cache();
  for (const bNode *output : tree.nodes_by_type("ShaderNodeOutputMaterial"_ustr)) {
    if (!(output->flag & NODE_DO_OUTPUT)) {
      continue;
    }
    const bNode *shader = input_node(output, "Surface");
    if (shader && shader->typeinfo->type_legacy == SH_NODE_BSDF_PRINCIPLED) {
      return shader;
    }
  }
  return nullptr;
}

static float float_input(const bNode *node, const char *name, const float fallback)
{
  const bNodeSocket *socket = input_socket(node, name);
  return socket ? socket->default_value_typed<bNodeSocketValueFloat>()->value : fallback;
}

static float3 color_input(const bNode *node, const char *name, const float3 fallback)
{
  const bNodeSocket *socket = input_socket(node, name);
  return socket ? float3(socket->default_value_typed<bNodeSocketValueRGBA>()->value) : fallback;
}

float3 material_diffuse_color_get(const Material *mat)
{
  return color_input(
      find_principled(mat), "Base Color", mat ? float3(mat->r, mat->g, mat->b) : float3(0.8f));
}

struct FbxTextureSocket {
  const char *socket;
  const char *property;
  /* Second property using the same texture. */
  const char *alias_property = nullptr;
  /* The image is linked to the "Color" input of a Normal Map node linked to the socket. */
  bool normal_map = false;
};

static constexpr FbxTextureSocket texture_sockets[] = {
    {"Base Color", "DiffuseColor"},
    {"Alpha", "TransparencyFactor"},
    {"Emission Strength", "EmissiveFactor"},
    {"Emission Color", "EmissiveColor"},
    {"Specular IOR Level", "SpecularFactor"},
    {"Roughness", "ShininessExponent", "Shininess"},
    {"Metallic", "ReflectionFactor"},
    {"Normal", "NormalMap", nullptr, true},
};

ufbxw_material export_material(FbxExportContext &ctx, const Material *mat)
{
  const ufbxw_material fmat = ufbxw_create_material(ctx.fbx, UFBXW_MATERIAL_FBX_PHONG);
  const ufbxw_id id = fmat.id;
  ufbxw_set_name(ctx.fbx, id, mat ? BKE_id_name(mat->id) : "<null material>");
  const bNode *shader = find_principled(mat);
  const float3 base_color = material_diffuse_color_get(mat);
  const float roughness = float_input(shader, "Roughness", mat ? mat->roughness : 0.5f);
  const float metallic = float_input(shader, "Metallic", mat ? mat->metallic : 0.0f);
  const float specular = float_input(shader, "Specular IOR Level", mat ? mat->spec : 0.5f);
  const float alpha = float_input(shader, "Alpha", 1.0f);
  const float3 emission = color_input(shader, "Emission Color", float3(0));
  const bNode *normal = input_node(shader, "Normal");
  if (normal && normal->typeinfo->type_legacy != SH_NODE_NORMAL_MAP) {
    normal = nullptr;
  }
  const float normal_strength = float_input(normal, "Strength", 1.0f);
  const World *world = DEG_get_evaluated_scene(ctx.depsgraph)->world;
  const float3 ambient = world ? float3(world->horr, world->horg, world->horb) : float3(0);
  ufbxw_set_vec3(ctx.fbx, id, "DiffuseColor", {base_color.x, base_color.y, base_color.z});
  ufbxw_set_real(ctx.fbx, id, "DiffuseFactor", 1.0);
  ufbxw_set_vec3(ctx.fbx, id, "EmissiveColor", {emission.x, emission.y, emission.z});
  ufbxw_set_real(ctx.fbx, id, "EmissiveFactor", float_input(shader, "Emission Strength", 1.0f));
  ufbxw_set_vec3(ctx.fbx, id, "AmbientColor", {ambient.x, ambient.y, ambient.z});
  ufbxw_set_real(ctx.fbx, id, "AmbientFactor", 0.0);

  /* Match the Python exporter's transparency fallback for Unity. */
  const float3 transparent = alpha < 1e-5f || alpha > 1.0f - 1e-5f ? float3(1.0f - alpha) :
                                                                     base_color;
  ufbxw_set_vec3(ctx.fbx, id, "TransparentColor", {transparent.x, transparent.y, transparent.z});
  ufbxw_set_real(ctx.fbx, id, "TransparencyFactor", 1.0f - alpha);
  ufbxw_add_real(ctx.fbx, id, "Opacity", UFBXW_PROP_TYPE_NUMBER, alpha);
  ufbxw_set_vec3(ctx.fbx, id, "NormalMap", {0, 0, 0});
  ufbxw_set_real(ctx.fbx, id, "BumpFactor", normal_strength);
  ufbxw_set_vec3(ctx.fbx, id, "SpecularColor", {base_color.x, base_color.y, base_color.z});
  ufbxw_set_real(ctx.fbx, id, "SpecularFactor", specular / 2.0f);
  const float shininess = math::square((1.0f - roughness) * 10.0f);
  ufbxw_add_real(ctx.fbx, id, "Shininess", UFBXW_PROP_TYPE_NUMBER, shininess);
  ufbxw_set_real(ctx.fbx, id, "ShininessExponent", shininess);
  ufbxw_set_vec3(ctx.fbx, id, "ReflectionColor", {base_color.x, base_color.y, base_color.z});
  ufbxw_set_real(ctx.fbx, id, "ReflectionFactor", metallic);

  for (const FbxTextureSocket &entry : texture_sockets) {
    const bNode *image = entry.normal_map ? input_node(normal, "Color") :
                                            input_node(shader, entry.socket);
    if (!image || image->typeinfo->type_legacy != SH_NODE_TEX_IMAGE) {
      continue;
    }
    const ufbxw_texture texture = export_texture(ctx, *image);
    if (!texture.id) {
      continue;
    }
    ufbxw_material_set_texture(ctx.fbx, fmat, entry.property, texture);
    if (entry.alias_property) {
      ufbxw_material_set_texture(ctx.fbx, fmat, entry.alias_property, texture);
    }
  }
  /* TODO: Export specular tint and other Principled BSDF inputs. */
  if (mat) {
    export_custom_properties(ctx, id, mat->id);
  }
  return fmat;
}

}  // namespace blender::io::fbx
