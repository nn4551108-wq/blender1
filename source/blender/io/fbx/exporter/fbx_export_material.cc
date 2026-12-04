/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#include "fbx_export_material.hh"
#include "fbx_export_custom_props.hh"
#include "fbx_export_texture.hh"

#include "BKE_lib_id.hh"
#include "BKE_node.hh"
#include "BKE_node_legacy_types.hh"
#include "BKE_node_runtime.hh"
#include "BLI_math_vector.hh"
#include "DEG_depsgraph_query.hh"
#include "DNA_material_types.h"
#include "DNA_node_types.h"
#include "DNA_scene_types.h"
#include "DNA_world_types.h"

namespace blender::io::fbx {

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
