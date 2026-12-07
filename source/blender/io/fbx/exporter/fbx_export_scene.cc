/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#include "fbx_export_scene.hh"

#include <algorithm>

#include "fbx_export_camera.hh"
#include "fbx_export_custom_props.hh"
#include "fbx_export_light.hh"
#include "fbx_export_material.hh"
#include "fbx_export_mesh.hh"
#include "fbx_export_skin.hh"
#include "fbx_export_transform.hh"

#include "BKE_duplilist.hh"
#include "BKE_geometry_set.hh"
#include "BKE_lib_id.hh"
#include "BKE_material.hh"
#include "BKE_mesh.h"
#include "BKE_mesh_types.hh"
#include "BKE_modifier.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"
#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_query.hh"
#include "DNA_key_types.h"
#include "DNA_layer_types.h"
#include "DNA_mesh_types.h"
#include "DNA_modifier_types.h"
#include "DNA_object_types.h"
#include "IO_mesh_utils.hh"
#include "IO_subdiv_disabler.hh"

namespace blender::io::fbx {

static ObjectIdentifier source_identifier(const HierarchyContext &context)
{
  /* Note: Use original objects for identifiers, since evaluated objects can change with
   * depsgraph updates. */
  ObjectIdentifier identifier = ObjectIdentifier::for_hierarchy_context(&context);
  identifier.object = DEG_get_original(identifier.object);
  if (identifier.duplicated_by) {
    identifier.duplicated_by = DEG_get_original(identifier.duplicated_by);
  }
  return identifier;
}

class FbxNodeCollector : public AbstractHierarchyWriter {
  FbxHierarchyIterator &iterator;

 public:
  explicit FbxNodeCollector(FbxHierarchyIterator &iterator) : iterator(iterator) {}
  void write(HierarchyContext &context) override
  {
    this->iterator.collect_node(context);
  }
};

FbxHierarchyIterator::FbxHierarchyIterator(FbxExportContext &ctx)
    : AbstractHierarchyIterator(ctx.bmain, ctx.depsgraph), ctx(ctx)
{
}

FbxHierarchyIterator::~FbxHierarchyIterator()
{
  this->release_writers();
}

/* Object types other than meshes that are exported through their evaluated mesh. */
static bool is_other_geometry_type(const Object &object)
{
  return ELEM(object.type,
              OB_CURVES_LEGACY,
              OB_SURF,
              OB_FONT,
              OB_MBALL,
              OB_CURVES,
              OB_POINTCLOUD,
              OB_VOLUME,
              OB_GREASE_PENCIL);
}

/* Whether an evaluated object of another geometry type has anything to export: a mesh, or
 * instances that are exported as its children. */
static bool other_geometry_has_export_data(const Object &object, const FBXExportParams &params)
{
  const bool apply_modifiers = params.apply_modifiers;
  /* Without modifiers only legacy curves, surfaces, text and meta-balls convert to meshes. The
   * evaluated mesh is checked for those too, e.g. meta-balls only have one on the basis object. */
  if (!apply_modifiers && !ELEM(object.type, OB_CURVES_LEGACY, OB_SURF, OB_FONT, OB_MBALL)) {
    return false;
  }
  const Mesh *mesh = BKE_object_get_evaluated_mesh_no_subsurf(&object);
  if (mesh && mesh->verts_num > 0) {
    return true;
  }
  const bke::GeometrySet *geometry = object.runtime->geometry_set_eval;
  if (!geometry) {
    return false;
  }
  /* Curves without a bevel or extrusion are exported as edges. */
  if (object.type == OB_CURVES_LEGACY && geometry->has_component<bke::CurveComponent>() &&
      params.export_loose_edges)
  {
    return true;
  }
  return apply_modifiers && geometry->has_instances();
}

/* Object Types filter category of an object, or of the geometry instance data it shows. */
static eFBXObjectTypes object_type_category(const Object &object, const ID *instance_data)
{
  if (instance_data) {
    /* Only mesh geometry instances are exported. */
    return eFBXObjectTypes::Mesh;
  }
  switch (object.type) {
    case OB_MESH:
      return eFBXObjectTypes::Mesh;
    case OB_ARMATURE:
      return eFBXObjectTypes::Armature;
    case OB_LAMP:
      return eFBXObjectTypes::Light;
    case OB_CAMERA:
      return eFBXObjectTypes::Camera;
    case OB_EMPTY:
      return eFBXObjectTypes::Empty;
    default:
      return is_other_geometry_type(object) ? eFBXObjectTypes::Other : eFBXObjectTypes::None;
  }
}

static bool is_type_included(const FBXExportParams &params,
                             const Object &object,
                             const ID *instance_data)
{
  const eFBXObjectTypes category = object_type_category(object, instance_data);
  return category != eFBXObjectTypes::None && flag_is_set(params.object_types, category);
}

bool FbxHierarchyIterator::mark_as_weak_export(const Object *object) const
{
  if (this->ctx.params.selected_objects_only && !(object->base_flag & BASE_SELECTED)) {
    return true;
  }
  if (this->ctx.params.visible_objects_only &&
      !(BKE_object_visibility(object, this->ctx.params.evaluation_mode) & OB_VISIBLE_SELF))
  {
    return true;
  }
  if (!is_type_included(this->ctx.params, *object, nullptr)) {
    /* Keep instancers of excluded types (e.g. collection instance empties) as transforms, since
     * weak exports skip their instances. Their data is not exported, see #collect_node. */
    return !this->has_exported_instances(*object);
  }
  if (is_other_geometry_type(*object)) {
    return !other_geometry_has_export_data(*object, this->ctx.params);
  }
  return false;
}

bool FbxHierarchyIterator::has_exported_instances(const Object &object) const
{
  if (!(object.transflag & OB_DUPLI) && !object.runtime->geometry_set_eval) {
    return false;
  }
  DupliList duplilist;
  object_duplilist(this->ctx.depsgraph, const_cast<Object *>(&object), nullptr, duplilist);
  for (const DupliObject &dupli : duplilist) {
    if (this->should_visit_dupli_object(&dupli, &object)) {
      return true;
    }
  }
  return false;
}

bool FbxHierarchyIterator::should_visit_dupli_object(const DupliObject *dupli,
                                                     const Object *duplicator) const
{
  if (!AbstractHierarchyIterator::should_visit_dupli_object(dupli, duplicator)) {
    return false;
  }
  /* Geometry instances carry their own data. Only meshes are supported, and they only exist when
   * modifiers are applied. */
  if (dupli->ob_data && dupli->ob_data != dupli->ob->data &&
      (!this->ctx.params.apply_modifiers || dupli->ob_data->id_type() != ID_ME))
  {
    return false;
  }
  /* Objects of other types re-expose their own evaluated mesh as an instance of themselves, it is
   * exported with the object instead. */
  if (dupli->ob == duplicator && dupli->ob_data) {
    const Mesh *own_mesh = BKE_object_get_evaluated_mesh_no_subsurf(duplicator);
    if (own_mesh && dupli->ob_data == &own_mesh->id) {
      return false;
    }
  }
  const ID *instance_data = dupli->ob_data != dupli->ob->data ? dupli->ob_data : nullptr;
  if (!is_type_included(this->ctx.params, *dupli->ob, instance_data)) {
    return false;
  }
  HierarchyContext context{};
  context.object = dupli->ob;
  context.duplicator = const_cast<Object *>(duplicator);
  return !this->ctx.params.visible_objects_only ||
         context.is_object_visible(this->ctx.params.evaluation_mode);
}

void FbxHierarchyIterator::collect()
{
  this->path_to_node.clear();
  this->iterate_and_write();
}

static bool is_object_visible(const Object &object)
{
  return (object.base_flag & BASE_ENABLED_AND_MAYBE_VISIBLE_IN_VIEWPORT) != 0;
}

bool is_node_visible(const HierarchyContext &context)
{
  return is_object_visible(context.duplicator ? *context.duplicator : *context.object);
}

/* Whether the depsgraph evaluates the object. Disabled (hidden) objects are not evaluated at other
 * frames, so their evaluated transforms are stale. */
static bool is_object_evaluated(const FbxExportContext &ctx, const Object &object)
{
  const int flag = ctx.params.evaluation_mode == DAG_EVAL_VIEWPORT ? BASE_ENABLED_VIEWPORT :
                                                                     BASE_ENABLED_RENDER;
  return (object.base_flag & flag) != 0;
}

/* Nodes of objects that are not evaluated keep their previous matrix, i.e. the static pose at the
 * start of a take or the last sampled pose. */
static void update_node(const FbxExportContext &ctx,
                        FbxExportNode &record,
                        const Object &owner,
                        const float4x4 &matrix_world)
{
  if (is_object_evaluated(ctx, owner)) {
    record.matrix_world = matrix_world;
  }
  record.visible = is_object_visible(owner);
}

void FbxHierarchyIterator::update_nodes()
{
  /* Rebuilding the export hierarchy is much more expensive than reading the evaluated objects,
   * which have the same world matrices as their hierarchy contexts. */
  for (FbxExportNode &record : ctx.nodes) {
    if (!record.is_instance) {
      const Object &object = *DEG_get_evaluated(ctx.depsgraph, record.object);
      update_node(ctx, record, object, object.object_to_world());
    }
  }
  /* World matrices of instances come from their instancers. Instances that do not exist at this
   * frame keep their previous matrix. */
  DupliList duplilist;
  for (Object *instancer : this->instancers) {
    Object *instancer_eval = DEG_get_evaluated(ctx.depsgraph, instancer);
    object_duplilist(ctx.depsgraph, instancer_eval, nullptr, duplilist);
    for (const DupliObject &dupli : duplilist) {
      ObjectIdentifier key = ObjectIdentifier::for_duplicated_object(&dupli, instancer);
      key.object = DEG_get_original(key.object);
      if (const int64_t *index = ctx.node_indices.lookup_ptr(key)) {
        update_node(ctx, ctx.nodes[*index], *instancer_eval, float4x4(dupli.mat));
      }
    }
    duplilist.clear();
  }
}

void FbxHierarchyIterator::collect_node(const HierarchyContext &context)
{
  const ObjectIdentifier key = source_identifier(context);
  int64_t index = this->ctx.node_indices.lookup_default(key, -1);
  const int64_t parent_index = this->path_to_node.lookup_default(context.higher_up_export_path,
                                                                 -1);
  if (index < 0) {
    index = this->ctx.nodes.size();
    FbxExportNode record;
    record.object = DEG_get_original(context.object);
    if (context.instance_data) {
      record.instance_mesh = id_cast<const Mesh *>(context.instance_data);
    }
    record.name = context.export_name;
    record.parent_index = parent_index;
    record.is_instance = context.duplicator != nullptr;
    if (context.duplicator) {
      this->instancers.add(DEG_get_original(context.duplicator));
    }
    record.export_data = !context.weak_export && is_type_included(this->ctx.params,
                                                                  *context.object,
                                                                  context.instance_data);
    this->ctx.nodes.append(std::move(record));
    this->ctx.node_indices.add_new(key, index);
  }
  FbxExportNode &record = this->ctx.nodes[index];
  record.matrix_world = context.matrix_world;
  record.visible = is_node_visible(context);
  this->path_to_node.add(context.export_path, index);
}

AbstractHierarchyWriter *FbxHierarchyIterator::create_transform_writer(const HierarchyContext *)
{
  return new FbxNodeCollector(*this);
}
AbstractHierarchyWriter *FbxHierarchyIterator::create_data_writer(const HierarchyContext *)
{
  return nullptr;
}
AbstractHierarchyWriter *FbxHierarchyIterator::create_hair_writer(const HierarchyContext *)
{
  return nullptr;
}
AbstractHierarchyWriter *FbxHierarchyIterator::create_particle_writer(const HierarchyContext *)
{
  return nullptr;
}
void FbxHierarchyIterator::release_writer(AbstractHierarchyWriter *writer)
{
  delete writer;
}

void create_export_nodes(FbxExportContext &ctx)
{
  for (FbxExportNode &record : ctx.nodes) {
    record.fnode = create_fbx_node(ctx.fbx, record.name.c_str());
    ufbxw_node_set_visibility(ctx.fbx, record.fnode, record.visible);
  }
}

static bool has_enabled_mesh_modifier(const FbxExportContext &ctx,
                                      const FbxExportNode &record,
                                      Object &object)
{
  const Scene *scene = DEG_get_evaluated_scene(ctx.depsgraph);
  const int mode = ctx.params.evaluation_mode == DAG_EVAL_RENDER ? eModifierMode_Render :
                                                                   eModifierMode_Realtime;
  for (ModifierData &modifier : object.modifiers) {
    if (BKE_modifier_is_enabled(scene, &modifier, mode) &&
        !is_skin_modifier(ctx, record, modifier))
    {
      return true;
    }
  }
  return false;
}

/* Whether mesh modifiers other than skinning are applied to the exported mesh of a node. */
static bool applies_mesh_modifiers(const FbxExportContext &ctx,
                                   const FbxExportNode &record,
                                   Object &object)
{
  return ctx.params.apply_modifiers && has_enabled_mesh_modifier(ctx, record, object);
}

/* The Catmull-Clark modifier to export. When applying modifiers, it is the one that
 * SubdivModifierDisabler disabled. */
static const SubsurfModifierData *export_subdiv_modifier(const FbxExportContext &ctx,
                                                         const Object &object)
{
  if (!ctx.params.export_subdivision) {
    return nullptr;
  }
  const ModifierData *subdiv = nullptr;
  if (ctx.params.apply_modifiers) {
    for (const ModifierData &modifier : object.modifiers) {
      if (modifier.type == eModifierType_Subsurf &&
          (modifier.mode & eModifierMode_DisableTemporary))
      {
        subdiv = &modifier;
      }
    }
  }
  else {
    const ModifierMode mode = ctx.params.evaluation_mode == DAG_EVAL_RENDER ?
                                  eModifierMode_Render :
                                  eModifierMode_Realtime;
    subdiv = io::SubdivModifierDisabler::get_subdiv_modifier(
        DEG_get_input_scene(ctx.depsgraph), &object, mode);
  }
  return reinterpret_cast<const SubsurfModifierData *>(subdiv);
}

static void export_mesh_data(FbxExportContext &ctx,
                             const FbxExportNode &record,
                             Object &object,
                             const bool apply_mesh_modifiers,
                             Map<const ID *, FbxExportMesh> &meshes)
{
  const Mesh *original_mesh = !record.instance_mesh && record.object->type == OB_MESH ?
                                  id_cast<const Mesh *>(record.object->data) :
                                  nullptr;
  const Key *shape_keys = original_mesh ? original_mesh->key : nullptr;
  const bool skinned = !record.skin_armatures.is_empty();
  if (!shape_keys || shape_keys->block.is_empty() || shape_keys->block.is_single() ||
      apply_mesh_modifiers)
  {
    shape_keys = nullptr;
  }

  /* Use Basis geometry when exporting blend shapes. The evaluated mesh already includes the
   * shape mix, so importing it with the exported shape weights would apply the shape keys twice.
   * Meta-balls have no modifiers, and only their evaluated object has a mesh. */
  const bool apply_modifiers = original_mesh ?
                                   apply_mesh_modifiers :
                                   ctx.params.apply_modifiers || record.object->type == OB_MBALL;
  MeshCoerceForExport prepared;
  const Mesh *mesh = record.instance_mesh ? record.instance_mesh :
                                            mesh_coerce_for_export_setup(
                                                prepared, ctx.depsgraph, &object, apply_modifiers);
  const bool is_wire_curve = record.object->type == OB_CURVES_LEGACY &&
                             ctx.params.export_loose_edges;
  if (!mesh && (original_mesh || is_wire_curve) && apply_modifiers) {
    /* Objects in render-hidden collections may need their modifiers evaluated on demand, and
     * curves without a bevel or extrusion only have a mesh when converted to one. */
    prepared.owned = BKE_mesh_new_from_object(ctx.depsgraph, &object, true, false, true);
    mesh = prepared.owned;
  }
  if (!mesh && original_mesh) {
    BKE_reportf(ctx.params.reports,
                RPT_WARNING,
                "FBX Export: Could not evaluate mesh for '%s', exporting original geometry",
                record.name.c_str());
    mesh = DEG_get_evaluated(ctx.depsgraph, original_mesh);
  }
  if (!mesh) {
    /* Other geometry types may only have instances. */
    if (record.object->type == OB_MESH) {
      BKE_reportf(ctx.params.reports,
                  RPT_WARNING,
                  "FBX Export: No export mesh for '%s', exporting transform only",
                  record.name.c_str());
    }
    return;
  }
  if (mesh->verts_num == 0) {
    /* Export as transform only, e.g. Geometry Nodes instancers whose result is only instances. */
    return;
  }

  /* Share geometry between objects that export the same mesh. Evaluated meshes are shared by
   * linked unmodified objects, by instances of one object and by geometry nodes instances of
   * one geometry. Without modifiers, share by the original mesh data. Meshes converted on
   * demand are freed after export, so their pointers can not be used as keys. */
  const ID *geometry_key = nullptr;
  if (!apply_modifiers) {
    geometry_key = record.object->data;
  }
  else if (!prepared.owned) {
    geometry_key = &mesh->id;
  }
  /* Baked conversion is the identity with default settings. */
  const FbxGeometryTransform *geometry_transform = ctx.geometry_transform.points ==
                                                           float3x3::identity() ?
                                                       nullptr :
                                                       &ctx.geometry_transform;
  const auto create_mesh = [&]() {
    const Key *evaluated_keys = shape_keys ? DEG_get_evaluated(ctx.depsgraph, shape_keys) :
                                             nullptr;
    Vector<FbxExportShape> *shape_channels = nullptr;
    if (shape_keys && ctx.params.export_animation) {
      const int64_t index = ctx.shape_key_indices.lookup_or_add_cb(shape_keys, [&]() {
        ctx.shape_keys.append({shape_keys, {}});
        return ctx.shape_keys.size() - 1;
      });
      shape_channels = &ctx.shape_keys[index].channels;
    }

    const FbxExportMesh result = export_mesh(
        ctx.fbx,
        mesh,
        ctx.params,
        object,
        evaluated_keys,
        shape_channels,
        geometry_transform,
        record.instance_mesh ? nullptr : export_subdiv_modifier(ctx, *record.object));
    const Mesh *property_mesh = original_mesh ? DEG_get_evaluated(ctx.depsgraph, original_mesh) :
                                                mesh;
    export_custom_properties(ctx, result.mesh.id, property_mesh->id);
    if (!original_mesh && !record.instance_mesh && record.object->data) {
      /* Converted meshes do not always keep the name of the data they come from. */
      ufbxw_set_name(ctx.fbx, result.mesh.id, BKE_id_name(*id_cast<ID *>(record.object->data)));
    }
    return result;
  };

  /* Skin deformers belong to the geometry and reference this instance's bones and bind pose. */
  const FbxExportMesh fmesh = skinned || !geometry_key ?
                                  create_mesh() :
                                  meshes.lookup_or_add_cb(geometry_key, create_mesh);
  ufbxw_mesh_add_instance(ctx.fbx, fmesh.mesh, record.fnode);
  if (skinned || fmesh.has_shapes) {
    const ufbxw_bind_pose pose = ufbxw_create_bind_pose(ctx.fbx);
    ufbxw_set_name(ctx.fbx, pose.id, record.name.c_str());
    ufbxw_bind_pose_add_node(
        ctx.fbx, pose, record.fnode, ufbxw_node_get_global_transform(ctx.fbx, record.fnode));
    if (skinned) {
      export_skin(ctx, record, *mesh, fmesh.mesh, pose);
    }
  }

  /* Materials. */
  for (int mi = 0; mi < mesh->totcol; mi++) {
    const Material *material = BKE_object_material_get_eval(object, mesh->id, mi + 1);
    const ufbxw_material fmat = ctx.materials.lookup_or_add_cb(
        material, [&]() { return export_material(ctx, material); });
    ufbxw_node_set_material(ctx.fbx, record.fnode, mi, fmat);
  }
}

void export_object_data(FbxExportContext &ctx)
{
  Map<const ID *, FbxExportMesh> meshes;

  /* Node index and whether mesh modifiers are applied. */
  Vector<std::pair<int64_t, bool>> skinned_meshes;
  bool needs_bind_evaluation = false;

  for (const int64_t i : ctx.nodes.index_range()) {
    const FbxExportNode &record = ctx.nodes[i];
    if (!record.export_data) {
      continue;
    }

    if (!record.skin_armatures.is_empty()) {
      /* Evaluating the rest pose does not change which modifiers are enabled. */
      const bool apply_mesh_modifiers = applies_mesh_modifiers(
          ctx, record, *ctx.get_evaluated_object(i));
      skinned_meshes.append({i, apply_mesh_modifiers});
      needs_bind_evaluation |= apply_mesh_modifiers;
      continue;
    }
    Object *object = ctx.get_evaluated_object(i);
    export_custom_properties(ctx, record.fnode.id, object->id);
    if (object->type == OB_CAMERA) {
      const ufbxw_camera camera = export_camera(ctx, record, *object);
      if (ctx.params.export_animation) {
        ctx.node_attributes.add_new(i, camera.id);
      }
      continue;
    }
    if (object->type == OB_LAMP) {
      const ufbxw_light light = export_light(ctx, record, *object);
      if (ctx.params.export_animation) {
        ctx.node_attributes.add_new(i, light.id);
      }
      continue;
    }
    if (object->type == OB_MESH || record.instance_mesh || is_other_geometry_type(*object)) {
      export_mesh_data(ctx, record, *object, applies_mesh_modifiers(ctx, record, *object), meshes);
    }
  }

  /* Shared geometry is keyed by evaluated meshes, which can be freed when the depsgraph is
   * evaluated again below. Skinned meshes are never shared, so drop the keys before that. */
  meshes.clear();
  if (needs_bind_evaluation) {
    /* Reevaluating the rigs in rest pose can affect other objects, so export those first. */
    evaluate_bind_meshes(ctx);
  }
  for (const auto &[i, apply_mesh_modifiers] : skinned_meshes) {
    Object *object = ctx.get_evaluated_object(i);
    const FbxExportNode &record = ctx.nodes[i];
    export_custom_properties(ctx, record.fnode.id, object->id);
    export_mesh_data(ctx, record, *object, apply_mesh_modifiers, meshes);
  }
  if (needs_bind_evaluation && ctx.params.export_animation) {
    /* Restore the evaluated pose before sampling animation. */
    DEG_evaluate_on_refresh(ctx.depsgraph);
  }
}

}  // namespace blender::io::fbx
