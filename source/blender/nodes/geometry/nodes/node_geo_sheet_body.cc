/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * The sheet body of a surface object, into the tree (GN1 of memo/geometry_nodes_port_plan.md).
 */

#include "DNA_curve_types.h"
#include "DNA_object_types.h"

#include "BLI_listbase.hh"

#include "BKE_geometry_set_instances.hh"
#include "BKE_lib_id.hh"
#include "BKE_sheet_kernel.hh"

#include "GEO_sheet_surface.hh"

#include "DEG_depsgraph_query.hh"

#include "BLT_translation.hh"

#include "BKE_idprop.hh"
#include "node_geometry_sheet.hh"

namespace blender::nodes::node_geo_sheet_body_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Object>("Object"_ustr)
      .optional_label()
      .description(
          "Surface object to take the body of. Empty takes the body of the modifier's own "
          "object, as it is before its modifiers");
  b.add_output<decl::Geometry>("Sheet"_ustr);
}

static bool has_faces(const Curve *cu)
{
  return cu != nullptr && !BLI_listbase_is_empty(&cu->sheet_faces);
}

/**
 * The bodies `ob` has, each with the matrix into the object's space: what its own nodes made of
 * it, else the one in its data. For the modifier object, only its data: its nodes are what is
 * being evaluated.
 */
struct SourceBody {
  const Curve *curve;
  float4x4 transform;
  const bke::SheetComponent *component = nullptr;
  int index = 0;
};

static Vector<SourceBody> object_sheets(const Object &ob, const bool self)
{
  Vector<SourceBody> bodies;
  if (!self) {
    const bke::GeometrySet evaluated = bke::object_get_evaluated_geometry_set(ob);
    if (const bke::SheetComponent *sheet = evaluated.get_component<bke::SheetComponent>()) {
      for (const int i : IndexRange(sheet->bodies_num())) {
        if (has_faces(sheet->get(i))) {
          bodies.append({sheet->get(i), sheet->transform(i), sheet, i});
        }
      }
      /* An explicitly empty evaluated component is authoritative too. */
      return bodies;
    }
  }
  if (ob.type == OB_SURF && ob.data != nullptr) {
    const Curve *cu = id_cast<const Curve *>(ob.data);
    bool has_surface = false;
    for (const Nurb &nu : cu->nurb) {
      has_surface |= nu.pntsv > 1;
    }
    if (has_faces(cu) || has_surface) {
      bodies.append({cu, float4x4::identity()});
    }
  }
  return bodies;
}

static void node_geo_exec(GeoNodeExecParams params)
{
  Object *object = params.extract_input<Object *>("Object"_ustr);
  const Object *self_object = params.self_object();
  const bool self = object == nullptr ||
                    (self_object != nullptr && DEG_get_original(object) ==
                                                   DEG_get_original(self_object));
  const Object *source = self ? self_object : object;
  if (source == nullptr) {
    params.set_default_remaining_outputs();
    return;
  }
  if (!DEG_object_transform_is_evaluated(*source) ||
      (!self && !DEG_object_geometry_is_evaluated(*source)))
  {
    params.error_message_add(NodeWarningType::Error,
                             TIP_("Cannot access the object's body because it is not evaluated "
                                  "yet. This can happen when there is a dependency cycle"));
    params.set_default_remaining_outputs();
    return;
  }
  const Vector<SourceBody> bodies = object_sheets(*source, self);
  if (bodies.is_empty()) {
    params.error_message_add(NodeWarningType::Info,
                             TIP_("The object has no NURBS surfaces"));
    params.set_default_remaining_outputs();
    return;
  }
  /* Where the object is, in the space of the tree's object, as Object Info's relative mode. */
  const float4x4 to_tree = self ? float4x4::identity() :
                           (self_object != nullptr) ?
                                  self_object->world_to_object() * source->object_to_world() :
                                  source->object_to_world();
  const Object *source_orig = DEG_get_original(source);
  bke::GeometrySet geometry;
  bke::SheetComponent &sheets = geometry.get_component_for_write<bke::SheetComponent>();
  for (const auto &source_body : bodies) {
    const Curve *cu = source_body.curve;
    const auto &transform = source_body.transform;
    /* A copy the tree owns: the object's evaluated data goes when it is evaluated again. */
    Curve *copy = has_faces(cu) ? id_cast<Curve *>(BKE_id_copy_ex(
                                      nullptr, &cu->id, nullptr,
                                      LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_NO_ANIMDATA)) :
                                  sheet_surface_body_copy(*cu, to_tree * transform);
    if (!has_faces(copy)) {
      BKE_id_free(nullptr, copy);
      continue;
    }
    /* The body is no object's in the tree: where it points to its own it points to none, and to
     * other objects by their originals, which outlive this evaluation. */
    bke::sheet::remap_objects(*copy, [&](Object *ob) -> Object * {
      Object *orig = DEG_get_original(ob);
      return orig == source_orig ? nullptr : orig;
    });
    sheets.add(copy,
               to_tree * transform,
               bke::GeometryOwnershipType::Owned,
               source_body.component ? source_body.component->version(source_body.index) :
                                       nullptr);
    if (source_body.component) {
      const auto &input = *source_body.component;
      sheets.copy_body_attributes(input, source_body.index, sheets.bodies_num() - 1);
      sheets.set_status(sheets.bodies_num() - 1, input.status(source_body.index));
      sheets.set_identity(sheets.bodies_num() - 1, input.identity(source_body.index));
      sheets.set_path(sheets.bodies_num() - 1, input.path(source_body.index));
      continue;
    }
    auto identity = sheets.identity(sheets.bodies_num() - 1);
    identity.owner = uint64_t(source_orig->id.session_uid);
    auto key = sheet_node::node_key(params);
    key.add_bytes(&identity.owner, sizeof(identity.owner));
    const int body_number = sheets.bodies_num();
    key.add_bytes(&body_number, sizeof(body_number));
    key.add_bytes(&key.context, sizeof(key.context));
    identity.occurrence = key.a ^ key.b;
    sheets.set_identity(sheets.bodies_num() - 1, identity);
    if (cu->id.properties) {
      const auto *metadata = IDP_GetPropertyTypeFromGroup(
          cu->id.properties, "sheet_gn_data", IDP_STRING);
      if (metadata && !sheets.import_body_data(sheets.bodies_num() - 1, IDP_string_get(metadata)))
      {
        sheets.set_status(sheets.bodies_num() - 1,
                          {false, false, -1, -1, "Invalid detached Sheet attribute metadata"});
        params.error_message_add(
            NodeWarningType::Error,
            TIP_("Detached Sheet attributes do not match the current topology"));
      }
    }
  }
  params.set_output("Sheet"_ustr, std::move(geometry));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSheetBody"_ustr);
  ntype.ui_name = "Sheet Body";
  ntype.ui_description =
      "The trimmed NURBS body of a surface object, with its faces, edges and the tags they "
      "came from";
  ntype.nclass = NODE_CLASS_INPUT;
  ntype.declare = node_declare;
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_body_cc
