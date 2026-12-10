/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * A sheet body tessellated (GN1 of memo/geometry_nodes_port_plan.md).
 */

#include "DNA_object_types.h"

#include "BKE_displist.h"
#include "BKE_attribute.hh"
#include "BKE_mesh.hh"

#include "GEO_join_geometries.hh"

#include "node_geometry_util.hh"

namespace blender::nodes::node_geo_sheet_to_mesh_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr)
      .supported_type(GeometryComponent::Type::Sheet)
      .description("Sheet body to tessellate. Other geometry passes through");
  b.add_output<decl::Geometry>("Mesh"_ustr).propagate_all_geometry();
}

static void node_geo_exec(GeoNodeExecParams params)
{
  bke::GeometrySet geometry = params.extract_input<bke::GeometrySet>("Sheet"_ustr);
  const bke::SheetComponent *sheet = geometry.get_component<bke::SheetComponent>();
  if (sheet == nullptr || sheet->is_empty()) {
    geometry.remove<bke::SheetComponent>();
    params.set_output("Mesh"_ustr, std::move(geometry));
    return;
  }
  /* Each body by its matrix into the geometry's space. */
  Vector<bke::GeometrySet> parts;
  for (const int i : IndexRange(sheet->bodies_num())) {
    if (Mesh *mesh = BKE_sheet_mesh(sheet->get(i))) {
      const auto identity = sheet->identity(i);
      auto attributes = mesh->attributes_for_write();
      for (const auto &[name, value] :
           {std::pair<const char *, uint64_t>{".sheet_source", identity.owner},
            {".sheet_occurrence", identity.occurrence}})
      {
        for (const bool high : {false, true}) {
          auto attr = attributes.lookup_or_add_for_write_span<int>(
              std::string(name) + (high ? "_high" : "_low"), bke::AttrDomain::Face);
          attr.span.fill(int(uint32_t(high ? value >> 32 : value)));
          attr.finish();
        }
      }
      bke::mesh_transform(*mesh, sheet->transform(i), false);
      parts.append(bke::GeometrySet::from_mesh(mesh));
    }
  }
  geometry.remove<bke::SheetComponent>();
  if (parts.is_empty()) {
    params.set_output("Mesh"_ustr, std::move(geometry));
    return;
  }
  if (parts.size() == 1 && !geometry.has_mesh()) {
    geometry.replace_mesh(parts[0].get_component_for_write<bke::MeshComponent>().release());
  }
  else {
    parts.insert(0, std::move(geometry));
    geometry = geometry::join_geometries(parts, {});
  }
  params.set_output("Mesh"_ustr, std::move(geometry));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSheetToMesh"_ustr);
  ntype.ui_name = "Sheet to Mesh";
  ntype.ui_description =
      "Tessellate a sheet body within its trims, as a surface object shows it";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_to_mesh_cc
