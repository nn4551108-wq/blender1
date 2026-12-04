/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#include "fbx_export_custom_props.hh"

#include "fbx_export_context.hh"

#include "MEM_guardedalloc.h"

#include "BKE_idprop.hh"
#include "BLI_listbase.hh"
#include "DNA_ID.h"
#include "DNA_action_types.h"
#include "DNA_object_types.h"
#include "RNA_access.hh"
#include "RNA_prototypes.hh"

namespace blender::io::fbx {

template<typename T> static ufbxw_vec3 property_vector(const T *values)
{
  return {double(values[0]), double(values[1]), double(values[2])};
}

static bool get_property_vector(const IDProperty &prop, ufbxw_vec3 &vector)
{
  if (prop.type != IDP_ARRAY || prop.len != 3) {
    return false;
  }
  switch (prop.subtype) {
    case IDP_INT:
      vector = property_vector(IDP_array_int_get(&prop));
      return true;
    case IDP_BOOLEAN:
      vector = property_vector(IDP_array_bool_get(&prop));
      return true;
    case IDP_FLOAT:
      vector = property_vector(IDP_array_float_get(&prop));
      return true;
    case IDP_DOUBLE:
      vector = property_vector(IDP_array_double_get(&prop));
      return true;
    default:
      return false;
  }
}

std::optional<double3> animatable_custom_property_value_get(const IDProperty *prop)
{
  ufbxw_vec3 vector;
  if (!prop) {
    return std::nullopt;
  }
  if (ELEM(prop->type, IDP_INT, IDP_BOOLEAN)) {
    return double3(IDP_int_or_bool_get(prop), 0.0, 0.0);
  }
  if (ELEM(prop->type, IDP_FLOAT, IDP_DOUBLE)) {
    return double3(IDP_coerce_to_double_or_zero(prop), 0.0, 0.0);
  }
  if (get_property_vector(*prop, vector)) {
    return double3(vector.x, vector.y, vector.z);
  }
  return std::nullopt;
}

static void export_property_group(const FbxExportContext &ctx,
                                  const ufbxw_id element,
                                  const IDProperty *group,
                                  PointerRNA ptr)
{
  if (!ctx.params.export_custom_properties || !group) {
    return;
  }

  for (const IDProperty &prop : group->data.group) {
    const char *name = prop.name;
    /* A custom property must not override a built-in FBX property. */
    if (!name[0] || ufbxw_get_prop_data_type(ctx.fbx, element, name) != UFBXW_PROP_DATA_NONE) {
      continue;
    }
    if (const auto identifier = UString::find(name)) {
      const PropertyRNA *rna_prop = RNA_struct_find_property(&ptr, *identifier);
      if (rna_prop && RNA_property_is_runtime(rna_prop)) {
        continue;
      }
    }

    ufbxw_vec3 vector;
    if (prop.type == IDP_STRING && prop.subtype == IDP_STRING_SUB_UTF8) {
      ufbxw_add_string(ctx.fbx, element, name, UFBXW_PROP_TYPE_STRING, IDP_string_get(&prop));
    }
    else if (ELEM(prop.type, IDP_INT, IDP_BOOLEAN)) {
      /* Python exporter writes booleans as integers. */
      ufbxw_add_int(ctx.fbx, element, name, UFBXW_PROP_TYPE_INT, IDP_int_or_bool_get(&prop));
    }
    else if (ELEM(prop.type, IDP_FLOAT, IDP_DOUBLE)) {
      ufbxw_add_real(
          ctx.fbx, element, name, UFBXW_PROP_TYPE_DOUBLE, IDP_coerce_to_double_or_zero(&prop));
    }
    else if (get_property_vector(prop, vector)) {
      ufbxw_add_vec3(ctx.fbx, element, name, UFBXW_PROP_TYPE_VECTOR, vector);
    }
    else {
      /* Python exporter writes other types as text. */
      char *value = IDP_reprN(&prop, nullptr);
      ufbxw_add_string(ctx.fbx, element, name, UFBXW_PROP_TYPE_STRING, value);
      MEM_delete(value);
    }

    /* Match Python exporter A+U flags. */
    ufbxw_override_prop_flags(
        ctx.fbx, element, name, UFBXW_PROP_FLAG_ANIMATED | UFBXW_PROP_FLAG_USER_DEFINED);
  }
}

void export_custom_properties(const FbxExportContext &ctx, const ufbxw_id element, const ID &id)
{
  export_property_group(ctx, element, id.properties, RNA_id_pointer_create(const_cast<ID *>(&id)));
}

void export_custom_properties(const FbxExportContext &ctx,
                              const ufbxw_id element,
                              const Object &armature,
                              const bPoseChannel &pchan)
{
  export_property_group(ctx,
                        element,
                        pchan.prop,
                        RNA_pointer_create_discrete(const_cast<ID *>(&armature.id),
                                                    RNA_PoseBone,
                                                    const_cast<bPoseChannel *>(&pchan)));
}

}  // namespace blender::io::fbx
