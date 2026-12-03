/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <atomic>

#include "BLI_array.hh"
#include "BLI_math_base.hh"

#include "DNA_mesh_types.h"

#include "GEO_foreach_geometry.hh"
#include "GEO_mesh_simplify.hh"
#include "GEO_randomize.hh"

#include "node_geometry_util.hh"

namespace blender::nodes::node_geo_simplify_mesh_cc {

enum class SymmetryAxis : int8_t {
  X = 0,
  Y = 1,
  Z = 2,
};

static const EnumPropertyItem symmetry_axis_items[] = {
    {int(SymmetryAxis::X), "X", 0, N_("X"), N_("Mirror over the YZ plane")},
    {int(SymmetryAxis::Y), "Y", 0, N_("Y"), N_("Mirror over the XZ plane")},
    {int(SymmetryAxis::Z), "Z", 0, N_("Z"), N_("Mirror over the XY plane")},
    {0, nullptr, 0, nullptr, nullptr},
};

static void node_declare(NodeDeclarationBuilder &b)
{
  b.use_custom_socket_order();
  b.allow_any_socket_order();
  b.add_input<decl::Geometry>("Mesh"_ustr)
      .supported_type(GeometryComponent::Type::Mesh)
      .is_default_link_socket()
      .description("Mesh to simplify");
  b.add_output<decl::Geometry>("Mesh"_ustr).propagate_all_geometry().align_with_previous();
  b.add_input<decl::Bool>("Selection"_ustr)
      .default_value(true)
      .hide_value()
      .evaluated_geometry_field()
      .description("Faces to simplify, other faces are kept as they are");
  b.add_input<decl::Float>("Ratio"_ustr)
      .default_value(0.5f)
      .min(0.0f)
      .max(1.0f)
      .subtype(PROP_FACTOR)
      .description("Fraction of the triangles of the selected faces to keep");
  b.add_input<decl::Float>("UV Weight"_ustr)
      .default_value(4.0f)
      .min(0.0f)
      .max(10.0f)
      .description(
          "How strongly to avoid texture distortion compared to shape error. UV seams stay "
          "closed and UVs at vertices stay exact for any value, zero only ignores the texture "
          "when choosing which edges to collapse");
  b.add_input<decl::Bool>("Preserve Vertex Positions"_ustr)
      .default_value(false)
      .description(
          "Keep remaining vertices at their original positions instead of moving them to fit "
          "the original shape. The UVs stay exact at every vertex, but the shape is less "
          "accurate");
  b.add_input<decl::Bool>("Protect Seams"_ustr)
      .default_value(false)
      .description(
          "Keep UV seams, sharp edges, creases and bevel weights as continuous lines by only "
          "collapsing them along themselves, which can leave more faces");
  b.add_input<decl::Bool>("Triangulate"_ustr)
      .default_value(false)
      .description(
          "Keep the triangles instead of joining them back into the faces they came from");
  b.add_input<decl::Bool>("Symmetry"_ustr)
      .default_value(false)
      .description(
          "Simplify one half of the mesh and mirror it to the other, so a symmetric mesh stays "
          "symmetric. Faces without a mirrored counterpart are simplified on their own");
  b.add_input<decl::Menu>("Axis"_ustr)
      .static_items(symmetry_axis_items)
      .default_value(MenuValue(SymmetryAxis::X))
      .optional_label()
      .usage_by_bool("Symmetry"_ustr, true)
      .description("Axis that the mesh is symmetric along");
}

static void node_geo_exec(GeoNodeExecParams params)
{
  GeometrySet geometry_set = params.extract_input<GeometrySet>("Mesh"_ustr);
  const Field<bool> selection_field = params.extract_input<Field<bool>>("Selection"_ustr);
  const AttributeFilter &attribute_filter = params.get_attribute_filter("Mesh"_ustr);

  /* Linked and typed values are not limited to the soft range of the sockets. UV Weight can be
   * typed up to the same limit as in the Decimate modifier. */
  auto finite_or_zero = [](const float value) { return std::isfinite(value) ? value : 0.0f; };
  geometry::MeshSimplifyParams simplify_params;
  simplify_params.ratio = math::clamp(
      finite_or_zero(params.extract_input<float>("Ratio"_ustr)), 0.0f, 1.0f);
  simplify_params.uv_weight = math::clamp(
      finite_or_zero(params.extract_input<float>("UV Weight"_ustr)), 0.0f, 100.0f);
  simplify_params.keep_vertex_positions = params.extract_input<bool>(
      "Preserve Vertex Positions"_ustr);
  simplify_params.keep_marked_edges = params.extract_input<bool>("Protect Seams"_ustr);
  simplify_params.triangulate = params.extract_input<bool>("Triangulate"_ustr);
  const bool use_symmetry = params.extract_input<bool>("Symmetry"_ustr);
  const SymmetryAxis axis = params.extract_input<SymmetryAxis>("Axis"_ustr);
  simplify_params.symmetry_axis = use_symmetry ? int(axis) : -1;

  if (simplify_params.ratio >= 1.0f) {
    /* Every triangle is kept, the mesh would not change. */
    params.set_output("Mesh"_ustr, std::move(geometry_set));
    return;
  }

  std::atomic<bool> is_unavailable = false;
  geometry::foreach_real_geometry(geometry_set, [&](GeometrySet &geometry_set) {
    const Mesh *src_mesh = geometry_set.get_mesh();
    if (!src_mesh || src_mesh->faces_num == 0) {
      return;
    }

    const bke::MeshFieldContext context(*src_mesh, AttrDomain::Face);
    FieldEvaluator evaluator{context, src_mesh->faces_num};
    evaluator.set_selection(selection_field);
    evaluator.evaluate();
    const IndexMask selection = evaluator.get_evaluated_selection_as_mask();
    if (selection.is_empty()) {
      return;
    }

    geometry::MeshSimplifyParams mesh_params = simplify_params;
    Array<bool> face_selection;
    if (selection.size() < src_mesh->faces_num) {
      face_selection.reinitialize(src_mesh->faces_num);
      selection.to_bools(face_selection);
      mesh_params.face_selection = face_selection;
    }

    const std::optional<Mesh *> mesh = geometry::mesh_simplify(
        *src_mesh, mesh_params, attribute_filter);
    if (!mesh) {
      is_unavailable = true;
      return;
    }
    geometry::debug_randomize_mesh_order(*mesh);
    geometry_set.replace_mesh(*mesh);
  });

  if (is_unavailable) {
    params.error_message_add(NodeWarningType::Error,
                             TIP_("Disabled, Blender was compiled without meshoptimizer"));
  }

  params.set_output("Mesh"_ustr, std::move(geometry_set));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSimplifyMesh"_ustr, std::nullopt);
  ntype.ui_name = "Simplify Mesh";
  ntype.ui_description =
      "Reduce the number of faces of a mesh while keeping its shape and texture in place";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  ntype.geometry_node_execute = node_geo_exec;
  ntype.default_width = bke::NodeWidth::_180;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_simplify_mesh_cc
