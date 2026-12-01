/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#include "fbx_export_mesh.hh"

#include <algorithm>
#include <optional>

#include "BKE_attribute.hh"
#include "BKE_deform.hh"
#include "BKE_key.hh"
#include "BKE_lib_id.hh"
#include "BKE_mesh.hh"
#include "BKE_mesh_mapping.hh"
#include "BKE_mesh_tangent.hh"
#include "BKE_mesh_types.hh"
#include "BKE_subdiv.hh"
#include "BLI_array.hh"
#include "BLI_bit_vector.hh"
#include "BLI_color.hh"
#include "BLI_hash.hh"
#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_vector_set.hh"
#include "DNA_key_types.h"
#include "DNA_mesh_types.h"
#include "DNA_modifier_types.h"
#include "GEO_mesh_triangulate.hh"
#include "IO_fbx.hh"

namespace blender::io::fbx {

static Mesh *triangulate_mesh(const Mesh &mesh)
{
  const OffsetIndices faces = mesh.faces();
  bool needs_triangulation = false;
  for (const int face : faces.index_range()) {
    if (faces[face].size() > 3) {
      needs_triangulation = true;
      break;
    }
  }
  if (!needs_triangulation) {
    return nullptr;
  }

  Mesh *source = BKE_mesh_copy_for_eval(mesh);
  bke::MutableAttributeAccessor attributes = source->attributes_for_write();
  const std::optional<bke::AttributeMetaData> custom_normals = attributes.lookup_meta_data(
      "custom_normal");
  if (custom_normals) {
    if (bke::mesh::is_corner_fan_normals(*custom_normals)) {
      /* Carry the original normals as free custom normals. */
      bke::mesh_custom_normals_to_free(*source);
    }
  }
  else {
    switch (mesh.normals_domain()) {
      case bke::MeshNormalDomain::Point:
        attributes.add<float3>(
            "custom_normal",
            bke::AttrDomain::Point,
            bke::AttributeInitVArray(VArray<float3>::from_span(mesh.vert_normals())));
        break;
      case bke::MeshNormalDomain::Face:
        attributes.add<float3>(
            "custom_normal",
            bke::AttrDomain::Face,
            bke::AttributeInitVArray(VArray<float3>::from_span(mesh.face_normals())));
        break;
      case bke::MeshNormalDomain::Corner:
        attributes.add<float3>(
            "custom_normal",
            bke::AttrDomain::Corner,
            bke::AttributeInitVArray(VArray<float3>::from_span(mesh.corner_normals())));
        break;
    }
  }

  Mesh *result = geometry::mesh_triangulate(*source,
                                            IndexMask(source->faces_num),
                                            geometry::TriangulateNGonMode::Beauty,
                                            geometry::TriangulateQuadMode::ShortEdge,
                                            {})
                     .value();
  BKE_id_free(nullptr, source);
  return result;
}

static ufbxw_vec3_buffer float3_span_to_vec3_buffer(ufbxw_scene *fscene,
                                                    const Span<float3> input,
                                                    const float3x3 *matrix = nullptr)
{
  ufbxw_vec3_buffer buffer = ufbxw_create_vec3_buffer(fscene, input.size());
  ufbxw_vec3_list dst = ufbxw_edit_vec3_buffer(fscene, buffer);
  for (int64_t i : input.index_range()) {
    const float3 value = matrix ? *matrix * input[i] : input[i];
    dst.data[i] = {value.x, value.y, value.z};
  }
  return buffer;
}

static ufbxw_vec4_buffer color_span_to_vec4_buffer(ufbxw_scene *fscene,
                                                   const Span<ColorGeometry4f> input,
                                                   bool make_srgb)
{
  ufbxw_vec4_buffer buffer = ufbxw_create_vec4_buffer(fscene, input.size());
  ufbxw_vec4_list dst = ufbxw_edit_vec4_buffer(fscene, buffer);
  for (int64_t i : input.index_range()) {
    float4 color(input[i]);
    if (make_srgb) {
      linearrgb_to_srgb_v4(color, color);
    }
    dst.data[i] = {color.x, color.y, color.z, color.w};
  }
  return buffer;
}

struct UVIndexedBuffer {
  ufbxw_vec2_buffer values;
  ufbxw_int_buffer indices;
};

struct UVVertex {
  float2 uv;
  int vertex;

  uint64_t hash() const
  {
    return get_default_hash(uv, vertex);
  }
  bool operator==(const UVVertex &other) const
  {
    return uv == other.uv && vertex == other.vertex;
  }
};

static UVIndexedBuffer uv_span_to_buffer(ufbxw_scene *fscene,
                                         const Span<float2> uvs,
                                         const Span<int> corners)
{
  BLI_assert(uvs.size() == corners.size());

  /* Make an indexed UV list by deduplicating (U, V, vertex index).
   * Taking vertex index into account is needed so that separate UV islands
   * do not share UV entries, even if they happen to be with the same values,
   * see https://projects.blender.org/blender/blender-addons/issues/57308 */
  VectorSet<UVVertex> uv_triplets;
  uv_triplets.reserve(uvs.size());
  ufbxw_int_buffer indices = ufbxw_create_int_buffer(fscene, corners.size());
  ufbxw_int_list indices_dst = ufbxw_edit_int_buffer(fscene, indices);
  for (int64_t i : corners.index_range()) {
    const UVVertex triplet = {uvs[i], corners[i]};
    int64_t index = uv_triplets.index_of_or_add(triplet);
    indices_dst.data[i] = int(index);
  }

  ufbxw_vec2_buffer buffer = ufbxw_create_vec2_buffer(fscene, uv_triplets.size());
  ufbxw_vec2_list buffer_dst = ufbxw_edit_vec2_buffer(fscene, buffer);
  for (int64_t i : uv_triplets.index_range()) {
    buffer_dst.data[i] = {uv_triplets[i].uv.x, uv_triplets[i].uv.y};
  }
  return {buffer, indices};
}

static void export_normals(ufbxw_scene *fscene,
                           ufbxw_mesh fmesh,
                           const Mesh &mesh,
                           const Span<int> loose_edge_verts,
                           const bool has_shape_keys,
                           const float3x3 *transform)
{
  /* Note: only use point or corner normals; not many other software understands
   * "by polygon" normals mapping (#117470). */
  const bool use_corners = mesh.normals_domain() != bke::MeshNormalDomain::Point;
  Span<float3> normals = use_corners ? mesh.corner_normals() : mesh.vert_normals();
  Array<float3> expanded_normals;
  if (use_corners && !loose_edge_verts.is_empty()) {
    expanded_normals.reinitialize(normals.size() + loose_edge_verts.size());
    expanded_normals.as_mutable_span().take_front(normals.size()).copy_from(normals);
    const Span<float3> vertex_normals = mesh.vert_normals();
    for (const int64_t i : loose_edge_verts.index_range()) {
      expanded_normals[normals.size() + i] = vertex_normals[loose_edge_verts[i]];
    }
    normals = expanded_normals;
  }
  const ufbxw_attribute_mapping mapping = use_corners ? UFBXW_ATTRIBUTE_MAPPING_POLYGON_VERTEX :
                                                        UFBXW_ATTRIBUTE_MAPPING_VERTEX;
  const ufbxw_int_buffer indices = ufbxw_create_int_buffer(fscene, normals.size());
  const ufbxw_int_list dst = ufbxw_edit_int_buffer(fscene, indices);
  ufbxw_vec3_buffer values;

  /* Unity requires unshared vertex normals (#123088) and shape-key normals (!126491). */
  if (use_corners && !has_shape_keys) {
    VectorSet<float3> unique_normals;
    unique_normals.reserve(normals.size());
    for (const int64_t i : normals.index_range()) {
      dst.data[i] = int(unique_normals.index_of_or_add(normals[i]));
    }
    values = float3_span_to_vec3_buffer(fscene, unique_normals.as_span(), transform);
  }
  else {
    for (const int64_t i : normals.index_range()) {
      dst.data[i] = int(i);
    }
    values = float3_span_to_vec3_buffer(fscene, normals, transform);
  }
  ufbxw_mesh_set_normals_indexed(fscene, fmesh, values, indices, mapping);
}

/* FBX edges refer to the first corner of a polygon side, not to vertex pairs. */
static Vector<int> export_edges(ufbxw_scene *fscene,
                                ufbxw_mesh fmesh,
                                const Mesh &mesh,
                                const Span<int> loose_edges)
{
  /* First face corner using an edge identifies it. Loose edges come after them. */
  const Span<int> corner_edges = mesh.corner_edges();
  BitVector<> used_edges(mesh.edges_num, false);
  Vector<int> corners;
  Vector<int> edge_indices;
  corners.reserve(mesh.edges_num);
  edge_indices.reserve(mesh.edges_num);
  for (const int corner : corner_edges.index_range()) {
    const int edge = corner_edges[corner];
    if (!used_edges[edge]) {
      used_edges[edge].set();
      corners.append(corner);
      edge_indices.append(edge);
    }
  }
  for (const int64_t i : loose_edges.index_range()) {
    corners.append(mesh.corners_num + int(i) * 2);
    edge_indices.append(loose_edges[i]);
  }
  ufbxw_mesh_set_fbx_edges(
      fscene, fmesh, ufbxw_view_int_array(fscene, corners.data(), corners.size()));
  return edge_indices;
}

static void export_smoothing(ufbxw_scene *fscene,
                             ufbxw_mesh fmesh,
                             const Mesh &mesh,
                             const Span<int> edge_indices,
                             const int loose_faces,
                             const eFBXSmoothingMode mode)
{
  if (mode == eFBXSmoothingMode::Normals) {
    return;
  }
  const bke::AttributeAccessor attributes = mesh.attributes();
  const VArraySpan sharp_faces = *attributes.lookup_or_default<bool>(
      "sharp_face", bke::AttrDomain::Face, false);
  const VArraySpan sharp_edges = *attributes.lookup_or_default<bool>(
      "sharp_edge", bke::AttrDomain::Edge, false);
  ufbxw_mesh_attribute_desc desc = {};
  if (mode == eFBXSmoothingMode::Edge) {
    const OffsetIndices faces = mesh.faces();
    const Span<int> corner_edges = mesh.corner_edges();
    Array<int> face_counts(mesh.edges_num, 0);
    Array<bool> flat_face_edges(mesh.edges_num, false);
    for (const int face : faces.index_range()) {
      for (const int corner : faces[face]) {
        const int edge = corner_edges[corner];
        face_counts[edge]++;
        flat_face_edges[edge] |= sharp_faces[face];
      }
    }
    const ufbxw_int_buffer values = ufbxw_create_int_buffer(fscene, edge_indices.size());
    const ufbxw_int_list dst = ufbxw_edit_int_buffer(fscene, values);
    for (const int64_t i : edge_indices.index_range()) {
      const int edge = edge_indices[i];
      dst.data[i] = !sharp_edges[edge] && !flat_face_edges[edge] && face_counts[edge] > 0 &&
                    face_counts[edge] <= 2;
    }
    desc.mapping = UFBXW_ATTRIBUTE_MAPPING_EDGE;
    desc.values = values.id;
  }
  else if (mode == eFBXSmoothingMode::Face) {
    const ufbxw_int_buffer values = ufbxw_create_int_buffer(fscene, mesh.faces_num + loose_faces);
    const ufbxw_int_list dst = ufbxw_edit_int_buffer(fscene, values);
    for (const int face : mesh.faces().index_range()) {
      dst.data[face] = !sharp_faces[face];
    }
    std::fill_n(dst.data + mesh.faces_num, loose_faces, 0);
    desc.mapping = UFBXW_ATTRIBUTE_MAPPING_POLYGON;
    desc.values = values.id;
  }
  else {
    int group_count;
    int *groups = BKE_mesh_calc_smoothgroups_bitflags(mesh.edges_num,
                                                      mesh.verts_num,
                                                      mesh.faces(),
                                                      mesh.corner_edges(),
                                                      mesh.corner_verts(),
                                                      sharp_edges,
                                                      sharp_faces,
                                                      true,
                                                      &group_count);
    desc.mapping = UFBXW_ATTRIBUTE_MAPPING_POLYGON;
    const ufbxw_int_buffer values = ufbxw_create_int_buffer(fscene, mesh.faces_num + loose_faces);
    const ufbxw_int_list dst = ufbxw_edit_int_buffer(fscene, values);
    std::copy_n(groups, mesh.faces_num, dst.data);
    std::fill_n(dst.data + mesh.faces_num, loose_faces, 0);
    desc.values = values.id;
    MEM_delete(groups);
  }
  ufbxw_mesh_set_attribute(fscene, fmesh, UFBXW_MESH_ATTRIBUTE_SMOOTHING, 0, &desc);
}

static void export_uvs(ufbxw_scene *fscene,
                       ufbxw_mesh fmesh,
                       const Mesh &mesh,
                       const Span<StringRefNull> uv_names,
                       const Span<int> corners)
{
  if (corners.is_empty()) {
    return;
  }
  const bke::AttributeAccessor attributes = mesh.attributes();
  for (const int i : uv_names.index_range()) {
    const VArraySpan uv_map = *attributes.lookup<float2>(uv_names[i], bke::AttrDomain::Corner);
    Span<float2> uvs = uv_map;
    Array<float2> expanded_uvs;
    if (corners.size() > uvs.size()) {
      expanded_uvs.reinitialize(corners.size());
      expanded_uvs.as_mutable_span().take_front(uvs.size()).copy_from(uvs);
      /* Set loose edge corners to zero UVs. */
      expanded_uvs.as_mutable_span().drop_front(uvs.size()).fill(float2(0));
      uvs = expanded_uvs;
    }
    const UVIndexedBuffer buffer = uv_span_to_buffer(fscene, uvs, corners);
    ufbxw_mesh_set_uvs_indexed(
        fscene, fmesh, i, buffer.values, buffer.indices, UFBXW_ATTRIBUTE_MAPPING_POLYGON_VERTEX);
    ufbxw_mesh_set_attribute_name(fscene, fmesh, UFBXW_MESH_ATTRIBUTE_UV, i, uv_names[i].c_str());
  }
}

/* FBX creases are OpenSubdiv sharpness divided by 10, linearly (as written by e.g. Maya), while
 * Blender's crease to sharpness mapping is not linear. */
static double crease_to_fbx(const float crease)
{
  return bke::subdiv::crease_to_sharpness(crease) / 10.0;
}

static ufbxw_real_buffer crease_buffer(ufbxw_scene *fscene,
                                       const VArray<float> &creases,
                                       const std::optional<Span<int>> indices)
{
  const VArraySpan<float> src(creases);
  const int64_t size = indices ? indices->size() : src.size();
  const ufbxw_real_buffer values = ufbxw_create_real_buffer(fscene, size);
  const ufbxw_real_list dst = ufbxw_edit_real_buffer(fscene, values);
  for (const int64_t i : IndexRange(size)) {
    dst.data[i] = crease_to_fbx(src[indices ? (*indices)[i] : i]);
  }
  return values;
}

static void export_creases(ufbxw_scene *fscene,
                           ufbxw_mesh fmesh,
                           const Mesh &mesh,
                           const Span<int> edge_indices)
{
  const bke::AttributeAccessor attributes = mesh.attributes();
  if (const VArray creases = *attributes.lookup<float>("crease_edge", bke::AttrDomain::Edge)) {
    ufbxw_mesh_set_edge_creases(fscene, fmesh, crease_buffer(fscene, creases, edge_indices));
  }
  if (const VArray creases = *attributes.lookup<float>("crease_vert", bke::AttrDomain::Point)) {
    ufbxw_mesh_set_vertex_creases(fscene, fmesh, crease_buffer(fscene, creases, std::nullopt));
  }
}

static void export_subdivision(ufbxw_scene *fscene,
                               ufbxw_mesh fmesh,
                               const SubsurfModifierData &subdiv)
{
  ufbxw_subdivision_options options = {};
  options.enabled = true;
  options.display_mode = UFBXW_SUBDIVISION_DISPLAY_HULL_AND_SMOOTH;
  options.boundary = subdiv.boundary_smooth == SUBSURF_BOUNDARY_SMOOTH_PRESERVE_CORNERS ?
                         UFBXW_SUBDIVISION_BOUNDARY_SHARP_CORNERS :
                         UFBXW_SUBDIVISION_BOUNDARY_SHARP_NONE;
  options.preview_levels = uint32_t(subdiv.levels);
  options.render_levels = uint32_t(subdiv.renderLevels);
  ufbxw_mesh_set_subdivision_options(fscene, fmesh, &options);
}

static void export_tangents(ufbxw_scene *fscene,
                            ufbxw_mesh fmesh,
                            const Mesh &mesh,
                            const Span<StringRefNull> uv_names,
                            const int loose_corners,
                            const float3x3 *transform)
{
  if (uv_names.is_empty() || mesh.corner_tris().is_empty()) {
    return;
  }
  const bke::AttributeAccessor attributes = mesh.attributes();
  Vector<VArraySpan<float2>> uv_maps;
  Vector<Span<float2>> uv_spans;
  for (const StringRefNull name : uv_names) {
    uv_maps.append(*attributes.lookup<float2>(name, bke::AttrDomain::Corner));
    uv_spans.append(uv_maps.last());
  }
  const VArraySpan sharp_faces = *mesh.attributes().lookup_or_default<bool>(
      "sharp_face", bke::AttrDomain::Face, false);
  const Array<Array<float4>> tangents = bke::mesh::calc_uv_tangents(mesh.vert_positions(),
                                                                    mesh.faces(),
                                                                    mesh.corner_verts(),
                                                                    mesh.corner_tris(),
                                                                    mesh.corner_tri_faces(),
                                                                    sharp_faces,
                                                                    mesh.vert_normals(),
                                                                    mesh.face_normals(),
                                                                    mesh.corner_normals(),
                                                                    uv_spans);
  const Span<float3> normals = mesh.corner_normals();
  for (const int set : tangents.index_range()) {
    const ufbxw_vec3_buffer tangent_buffer = ufbxw_create_vec3_buffer(
        fscene, normals.size() + loose_corners);
    const ufbxw_vec3_buffer binormal_buffer = ufbxw_create_vec3_buffer(
        fscene, normals.size() + loose_corners);
    const ufbxw_vec3_list tangent_dst = ufbxw_edit_vec3_buffer(fscene, tangent_buffer);
    const ufbxw_vec3_list binormal_dst = ufbxw_edit_vec3_buffer(fscene, binormal_buffer);
    for (const int corner : normals.index_range()) {
      const float4 tangent = tangents[set][corner];
      float3 t(tangent.x, tangent.y, tangent.z);
      float3 b = math::cross(normals[corner], t) * tangent.w;
      if (transform) {
        t = *transform * t;
        b = *transform * b;
      }
      tangent_dst.data[corner] = {t.x, t.y, t.z};
      binormal_dst.data[corner] = {b.x, b.y, b.z};
    }
    for (const int corner : IndexRange(normals.size(), loose_corners)) {
      tangent_dst.data[corner] = {0, 0, 0};
      binormal_dst.data[corner] = {0, 0, 0};
    }
    ufbxw_mesh_set_tangents(
        fscene, fmesh, set, tangent_buffer, UFBXW_ATTRIBUTE_MAPPING_POLYGON_VERTEX);
    ufbxw_mesh_set_binormals(
        fscene, fmesh, set, binormal_buffer, UFBXW_ATTRIBUTE_MAPPING_POLYGON_VERTEX);
    ufbxw_mesh_set_attribute_name(
        fscene, fmesh, UFBXW_MESH_ATTRIBUTE_TANGENT, set, uv_names[set].c_str());
    ufbxw_mesh_set_attribute_name(
        fscene, fmesh, UFBXW_MESH_ATTRIBUTE_BINORMAL, set, uv_names[set].c_str());
  }
}

static void export_material_indices(ufbxw_scene *fscene,
                                    ufbxw_mesh fmesh,
                                    const Mesh &mesh,
                                    const int loose_faces)
{
  if (mesh.totcol == 0) {
    return;
  }
  const VArraySpan<int> material_indices = *mesh.attributes().lookup_or_default<int>(
      "material_index", bke::AttrDomain::Face, 0);
  Vector<int> values;
  values.reserve(mesh.faces_num + loose_faces);
  bool all_same = true;
  for (const int face : mesh.faces().index_range()) {
    const int material = material_indices[face];
    const int index = material >= 0 && material < mesh.totcol ? material : 0;
    all_same &= values.is_empty() || values.first() == index;
    values.append(index);
  }
  if (loose_faces > 0) {
    all_same &= values.is_empty() || values.first() == 0;
    values.append_n_times(0, loose_faces);
  }
  if (all_same) {
    ufbxw_mesh_set_single_material(fscene, fmesh, values.is_empty() ? 0 : values.first());
  }
  else {
    ufbxw_mesh_set_face_material(
        fscene, fmesh, ufbxw_view_int_array(fscene, values.data(), values.size()));
  }
}

static Array<float3> shape_vertex_normals(const Mesh &mesh, const Span<float3> positions)
{
  Array<float3> face_normals(mesh.faces_num);
  Array<float3> vert_normals(mesh.verts_num);
  bke::mesh::normals_calc_faces(positions, mesh.faces(), mesh.corner_verts(), face_normals);
  bke::mesh::normals_calc_verts(positions,
                                mesh.faces(),
                                mesh.corner_verts(),
                                mesh.vert_to_face_map(),
                                face_normals,
                                vert_normals);
  return vert_normals;
}

static bool export_shape_keys(ufbxw_scene *fscene,
                              const ufbxw_mesh fmesh,
                              const Mesh &mesh,
                              const Object &object,
                              const Key &key,
                              Vector<FbxExportShape> *shape_channels,
                              const FbxGeometryTransform *transform)
{
  if (mesh.verts_num == 0 || !key.refkey) {
    return false;
  }

  const Span<float3> basis_positions = mesh.vert_positions();
  const Span<MDeformVert> deform_verts = mesh.deform_verts();
  const bool is_relative = key.type == KEY_RELATIVE;
  Array<float> absolute_weights;
  if (!is_relative) {
    /* FBX channels store weights, so convert the current evaluation time into a static mix. */
    absolute_weights.reinitialize(key.block.count());
    BKE_key_evaluate_absolute_weights(key, absolute_weights);
  }
  ufbxw_blend_deformer deformer = {};
  for (const auto [index, block] : key.block.enumerate()) {
    if (&block == key.refkey || block.totelem != mesh.verts_num || !block.data) {
      continue;
    }
    const auto *reference = is_relative ? static_cast<const KeyBlock *>(
                                              BLI_findlink(&key.block, block.relative)) :
                                          key.refkey;
    const bool relative_to_basis = reference == key.refkey;
    if (!reference ||
        (!relative_to_basis && (reference->totelem != mesh.verts_num || !reference->data)))
    {
      continue;
    }
    const Span<float3> positions(static_cast<const float3 *>(block.data), block.totelem);
    const Span<float3> reference_positions = relative_to_basis ?
                                                 basis_positions :
                                                 Span(static_cast<const float3 *>(reference->data),
                                                      reference->totelem);
    Vector<int> indices;
    Vector<float3> offsets, normals;
    if (positions != reference_positions) {
      const Array<float3> target_normals = shape_vertex_normals(mesh, positions);
      Array<float3> relative_normals;
      if (!relative_to_basis) {
        relative_normals = shape_vertex_normals(mesh, reference_positions);
      }
      const Span<float3> reference_normals = relative_to_basis ? mesh.vert_normals() :
                                                                 relative_normals.as_span();
      for (const int i : positions.index_range()) {
        const float3 offset = positions[i] - reference_positions[i];
        const float3 normal = target_normals[i] - reference_normals[i];
        if (offset != float3(0) || math::reduce_max(math::abs(normal)) > 1e-4f) {
          indices.append(i);
          offsets.append(offset);
          normals.append(normal);
        }
      }
    }
    /* Keep empty keys without emitting an empty Shape (some Unity versions reject them). */
    if (indices.is_empty()) {
      indices.append(0);
      offsets.append(float3(0));
      normals.append(float3(0));
    }
    /* Unity may recalculate all-zero shape normals; match the workaround in Python exporter. */
    constexpr float normal_epsilon = 1.1e-6f;
    if (std::all_of(normals.begin(),
                    normals.end(),
                    [](const float3 normal) {
                      return math::reduce_max(math::abs(normal)) < normal_epsilon;
                    }))
    {
      normals.first().x = normal_epsilon;
    }

    if (!deformer.id) {
      deformer = ufbxw_create_blend_deformer(fscene, fmesh);
      ufbxw_set_name(fscene, deformer.id, BKE_id_name(mesh.id));
    }
    const ufbxw_blend_shape shape = ufbxw_create_blend_shape(fscene);
    ufbxw_set_name(fscene, shape.id, block.name);
    ufbxw_blend_shape_set_offsets(
        fscene,
        shape,
        ufbxw_copy_int_array(fscene, indices.data(), indices.size()),
        float3_span_to_vec3_buffer(fscene, offsets, transform ? &transform->points : nullptr));
    ufbxw_blend_shape_set_normals(
        fscene,
        shape,
        float3_span_to_vec3_buffer(fscene, normals, transform ? &transform->directions : nullptr));

    const ufbxw_blend_channel channel = ufbxw_create_blend_channel(fscene, deformer);
    ufbxw_set_name(fscene, channel.id, block.name);
    ufbxw_blend_channel_set_shape(fscene, channel, shape);
    const float weight = is_relative ? ((block.flag & KEYBLOCK_MUTE) ? 0.0f : block.curval) :
                                       absolute_weights[index];
    const double percent = weight * 100.0;
    ufbxw_blend_channel_set_weight(fscene, channel, percent);
    ufbxw_mesh mesh_property = {};
    if (ufbxw_get_prop_data_type(fscene, fmesh.id, block.name) == UFBXW_PROP_DATA_NONE) {
      ufbxw_add_real(fscene, fmesh.id, block.name, UFBXW_PROP_TYPE_NUMBER, percent);
      mesh_property = fmesh;
    }
    if (shape_channels) {
      shape_channels->append({index, channel, mesh_property, {}});
    }

    const int group = is_relative ? BKE_object_defgroup_name_index(&object, block.vgroup) : -1;
    if (group >= 0) {
      const ufbxw_real_buffer weights = ufbxw_create_real_buffer(fscene, indices.size());
      const ufbxw_real_list dst = ufbxw_edit_real_buffer(fscene, weights);
      for (const int i : indices.index_range()) {
        dst.data[i] = deform_verts.is_empty() ?
                          0.0 :
                          BKE_defvert_find_weight(&deform_verts[indices[i]], group) * 100.0;
      }
      ufbxw_blend_channel_set_custom_full_weights(fscene, channel, weights);
    }
  }
  return deformer.id != 0;
}

FbxExportMesh export_mesh(ufbxw_scene *fscene,
                          const Mesh *mesh,
                          const FBXExportParams &params,
                          const Object &object,
                          const Key *shape_keys,
                          Vector<FbxExportShape> *shape_channels,
                          const FbxGeometryTransform *transform,
                          const SubsurfModifierData *subdiv)
{
  const float3x3 *points_transform = transform ? &transform->points : nullptr;
  const float3x3 *directions_transform = transform ? &transform->directions : nullptr;
  ufbxw_mesh fmesh = ufbxw_create_mesh(fscene);
  ufbxw_set_name(fscene, fmesh.id, BKE_id_name(mesh->id));

  Mesh *triangulated = params.triangulate_meshes ? triangulate_mesh(*mesh) : nullptr;
  if (triangulated) {
    mesh = triangulated;
  }

  const Span<float3> positions = mesh->vert_positions();
  Span<int> corners = mesh->corner_verts();
  Span<int> face_offsets = mesh->face_offsets();
  Array<int> loose_edges;
  Array<int> loose_edge_verts;
  Vector<int> expanded_corners;
  Vector<int> expanded_offsets;
  if (params.export_loose_edges) {
    const IndexMask &loose_mask = mesh->loose_edges();
    loose_edges.reinitialize(loose_mask.size());
    loose_mask.to_indices(loose_edges.as_mutable_span());
    loose_edge_verts.reinitialize(loose_edges.size() * 2);
    const Span<int2> edges = mesh->edges();
    for (const int64_t i : loose_edges.index_range()) {
      const int2 edge = edges[loose_edges[i]];
      loose_edge_verts[i * 2 + 0] = edge.x;
      loose_edge_verts[i * 2 + 1] = edge.y;
    }
  }
  if (!loose_edges.is_empty()) {
    /* FBX represents loose edges as two-corner polygons appended after the faces. */
    expanded_corners.extend(corners);
    expanded_corners.extend(loose_edge_verts);
    expanded_offsets.extend(face_offsets);
    if (expanded_offsets.is_empty()) {
      expanded_offsets.append(0);
    }
    for (const int64_t i : loose_edges.index_range()) {
      expanded_offsets.append(mesh->corners_num + int(i + 1) * 2);
    }
    corners = expanded_corners;
    face_offsets = expanded_offsets;
  }

  ufbxw_vec3_buffer vertex_buffer = float3_span_to_vec3_buffer(
      fscene, positions, points_transform);
  ufbxw_mesh_set_vertices(fscene, fmesh, vertex_buffer);

  export_normals(
      fscene, fmesh, *mesh, loose_edge_verts, shape_keys != nullptr, directions_transform);

  ufbxw_int_buffer indices_buf = ufbxw_view_int_array(fscene, corners.data(), corners.size());
  ufbxw_int_buffer offsets_buf = ufbxw_view_int_array(
      fscene, face_offsets.data(), face_offsets.size());
  ufbxw_mesh_set_polygons(fscene, fmesh, indices_buf, offsets_buf);

  const Vector<int> edge_indices = export_edges(fscene, fmesh, *mesh, loose_edges);
  export_smoothing(fscene, fmesh, *mesh, edge_indices, loose_edges.size(), params.smoothing);

  /* When exporting a subdivision modifier that does not use creases, skip them (FBX has no way to
   * mark them as unused). When we not exporting subdivision, keep creases so that other
   * applications can still use them. */
  if (!subdiv || (subdiv->flags & eSubsurfModifierFlag_UseCrease)) {
    export_creases(fscene, fmesh, *mesh, edge_indices);
  }
  if (subdiv) {
    export_subdivision(fscene, fmesh, *subdiv);
  }

  /* Attributes */
  Vector<ufbxw_vec4_buffer> color_buffers;
  Vector<StringRefNull> color_names;
  const bke::AttributeAccessor attributes = mesh->attributes();
  attributes.foreach_attribute([&](const bke::AttributeIter &iter) {
    if (iter.name[0] == '.' || iter.domain == bke::AttrDomain::Edge) {
      return;
    }
    if (ELEM(iter.data_type, bke::AttrType::ColorFloat, bke::AttrType::ColorByte) &&
        params.vertex_colors != eFBXVertexColorMode::None)
    {
      /* Vertex color: always emit them at face corners, since ByVertex is not
       * properly understood by some software. */
      const VArraySpan attr_data = *iter.get<ColorGeometry4f>(bke::AttrDomain::Corner);
      if (attr_data.is_empty() && loose_edge_verts.is_empty()) {
        return;
      }
      Span<ColorGeometry4f> colors = attr_data;
      Array<ColorGeometry4f> expanded_colors;
      if (!loose_edge_verts.is_empty()) {
        expanded_colors.reinitialize(corners.size());
        expanded_colors.as_mutable_span().take_front(colors.size()).copy_from(colors);
        expanded_colors.as_mutable_span()
            .drop_front(colors.size())
            .fill(ColorGeometry4f(0, 0, 0, 0));
        /* Point colors also apply to loose-edge endpoints; corner colors have no source there. */
        if (iter.domain == bke::AttrDomain::Point) {
          const VArraySpan point_colors = *iter.get<ColorGeometry4f>(bke::AttrDomain::Point);
          for (const int64_t i : loose_edge_verts.index_range()) {
            expanded_colors[colors.size() + i] = point_colors[loose_edge_verts[i]];
          }
        }
        colors = expanded_colors;
      }
      ufbxw_vec4_buffer color_buf = color_span_to_vec4_buffer(
          fscene, colors, params.vertex_colors == eFBXVertexColorMode::sRGB);
      if (iter.name == StringRef(mesh->active_color_attribute)) {
        /* Make active color always be exported first, since some
         * software only takes in the first vertex color. */
        color_buffers.prepend(color_buf);
        color_names.prepend(iter.name);
      }
      else {
        color_buffers.append(color_buf);
        color_names.append(iter.name);
      }
    }
  });
  for (int i = 0; i < color_buffers.size(); i++) {
    ufbxw_mesh_set_colors(
        fscene, fmesh, i, color_buffers[i], UFBXW_ATTRIBUTE_MAPPING_POLYGON_VERTEX);
    ufbxw_mesh_set_attribute_name(
        fscene, fmesh, UFBXW_MESH_ATTRIBUTE_COLOR, i, color_names[i].c_str());
  }

  /* UV maps, skipping internal ones. */
  Vector<StringRefNull> uv_names;
  for (const StringRefNull name : mesh->uv_map_names()) {
    if (name[0] != '.') {
      uv_names.append(name);
    }
  }
  export_uvs(fscene, fmesh, *mesh, uv_names, corners);

  if (params.export_tangents) {
    export_tangents(fscene, fmesh, *mesh, uv_names, loose_edge_verts.size(), directions_transform);
  }

  export_material_indices(fscene, fmesh, *mesh, loose_edges.size());

  const bool has_shapes =
      shape_keys &&
      export_shape_keys(fscene, fmesh, *mesh, object, *shape_keys, shape_channels, transform);

  if (triangulated) {
    BKE_id_free(nullptr, triangulated);
  }
  return {fmesh, has_shapes};
}

}  // namespace blender::io::fbx
