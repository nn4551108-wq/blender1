/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#include "fbx_export_scene.hh"

#include "fbx_export_material.hh"
#include "fbx_export_mesh.hh"
#include "fbx_export_skin.hh"
#include "fbx_export_transform.hh"
#include "fbx_export_util.hh"

#include <cmath>

#include "BKE_camera.h"
#include "BKE_duplilist.hh"
#include "BKE_geometry_set.hh"
#include "BKE_lib_id.hh"
#include "BKE_material.hh"
#include "BKE_mesh.h"
#include "BKE_mesh_types.hh"
#include "BKE_modifier.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"
#include "BKE_subdiv_modifier.hh"
#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_query.hh"
#include "DNA_camera_types.h"
#include "DNA_key_types.h"
#include "DNA_layer_types.h"
#include "DNA_light_types.h"
#include "DNA_mesh_types.h"
#include "DNA_modifier_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "IMB_colormanagement.hh"
#include "IO_mesh_utils.hh"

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
  /* A hidden collection instancer produces no duplis. Collect its children even if the
   * current frame is hidden, as they can become visible later. Leave base flags intact
   * so the exported nodes still get their actual visibility. */
  const eObject_VisibilityFlag hide = ctx.params.evaluation_mode == DAG_EVAL_RENDER ?
                                          OB_HIDE_RENDER :
                                          OB_HIDE_VIEWPORT;
  Vector<Object *> hidden_instancers;
  if (ctx.params.export_animation && !ctx.params.visible_objects_only) {
    DEGObjectIterSettings settings{};
    settings.depsgraph = ctx.depsgraph;
    settings.flags = DEG_ITER_OBJECT_FLAG_LINKED_DIRECTLY | DEG_ITER_OBJECT_FLAG_LINKED_VIA_SET;
    DEG_OBJECT_ITER_BEGIN (&settings, object) {
      if ((object->transflag & OB_DUPLICOLLECTION) && (object->visibility_flag & hide)) {
        object->visibility_flag &= ~hide;
        hidden_instancers.append(object);
      }
    }
    DEG_OBJECT_ITER_END;
  }
  this->path_to_node.clear();
  this->iterate_and_write();
  for (Object *object : hidden_instancers) {
    object->visibility_flag |= hide;
  }
}

static bool is_object_visible(const Object &object)
{
  return (object.base_flag & BASE_ENABLED_AND_MAYBE_VISIBLE_IN_VIEWPORT) != 0;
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
    if (record.is_instance) {
      /* Hidden instancers and instances removed by Geometry Nodes are absent from the
       * dupli list. Only instances found below should remain visible. */
      record.visible = false;
    }
    else {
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
  record.visible = is_object_visible(context.duplicator ? *context.duplicator : *context.object);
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

/* Whether mesh modifiers other than skinning are applied to the exported mesh of a node. */
constexpr double mm_to_inch = 1.0 / 25.4;

Vector<FbxAnimatableValue> camera_animatable_values_get(const FbxExportContext &ctx,
                                                        const Object &object)
{
  const Camera &camera = *id_cast<const Camera *>(object.data);
  const double scale = ctx.length_scale;
  const double film_width = camera.sensor_x * mm_to_inch;
  const auto real = [](const char *name,
                       const double value,
                       const double unit = 1.0,
                       const double curve_scale = 1.0) {
    return FbxAnimatableValue{name, 1, double3(value, 0.0, 0.0), unit, curve_scale};
  };
  return {
      real("FocalLength", camera.lens),
      /* Match Python exporter (animated focus distance in mm). */
      real("FocusDistance", BKE_camera_object_dof_distance(&object) * scale, scale, 1000.0),
      real("NearPlane", camera.clip_start * scale, scale),
      real("FarPlane", camera.clip_end * scale, scale),
      real("FilmOffsetX", film_width * camera.shiftx),
      real("FilmOffsetY", film_width * camera.shifty),
      /* Match Python exporter and importers: ortho scale is unit-less. */
      real("OrthoZoom", camera.ortho_scale),
  };
}

static ufbxw_camera export_camera(FbxExportContext &ctx,
                                  const FbxExportNode &record,
                                  const Object &object)
{
  const Camera &camera = *id_cast<const Camera *>(object.data);
  const RenderData &render = DEG_get_evaluated_scene(ctx.depsgraph)->r;
  const ufbxw_camera fcamera = ufbxw_create_camera(ctx.fbx, record.fnode);
  const ufbxw_id id = fcamera.id;
  ufbxw_set_name(ctx.fbx, id, BKE_id_name(camera.id));

  const float4x4 matrix = export_world_matrix(ctx, record);
  const double scale = ctx.length_scale;
  const float3 position = matrix.location();
  const float3 up = math::normalize(matrix.y_axis());
  const float3 interest = position + math::normalize(matrix.x_axis());
  ufbxw_set_vec3(ctx.fbx, id, "Position", {position.x, position.y, position.z});
  ufbxw_set_vec3(ctx.fbx, id, "UpVector", {up.x, up.y, up.z});
  ufbxw_set_vec3(ctx.fbx, id, "InterestPosition", {interest.x, interest.y, interest.z});

  ufbxw_set_int(ctx.fbx, id, "AspectRatioMode", 2); /* Fixed resolution. */
  ufbxw_set_real(ctx.fbx, id, "AspectWidth", render.xsch);
  ufbxw_set_real(ctx.fbx, id, "AspectHeight", render.ysch);
  ufbxw_set_real(ctx.fbx, id, "PixelAspectRatio", double(render.xasp) / render.yasp);
  const double film_width = camera.sensor_x * mm_to_inch;
  const double film_height = camera.sensor_y * mm_to_inch;
  ufbxw_set_real(ctx.fbx, id, "FilmWidth", film_width);
  ufbxw_set_real(ctx.fbx, id, "FilmHeight", film_height);
  ufbxw_set_real(ctx.fbx, id, "FilmAspectRatio", film_width / film_height);
  ufbxw_set_int(ctx.fbx, id, "ApertureMode", 3); /* Focal length. */
  ufbxw_set_int(ctx.fbx, id, "GateFit", camera.sensor_fit == CAMERA_SENSOR_FIT_VERT ? 1 : 2);
  const double angle_x = RAD2DEG(2.0 * atan(camera.sensor_x / (2.0 * camera.lens)));
  const double angle_y = RAD2DEG(2.0 * atan(camera.sensor_y / (2.0 * camera.lens)));
  ufbxw_set_real(ctx.fbx, id, "FieldOfView", angle_x);
  ufbxw_set_real(ctx.fbx, id, "FieldOfViewX", angle_x);
  ufbxw_set_real(ctx.fbx, id, "FieldOfViewY", angle_y);
  ufbxw_set_bool(ctx.fbx, id, "UseDepthOfField", camera.dof.flag & CAM_DOF_ENABLED);
  ufbxw_set_int(ctx.fbx, id, "CameraProjectionType", camera.type == CAM_ORTHO ? 1 : 0);
  write_static_values(ctx.fbx, id, camera_animatable_values_get(ctx, object));

  /* Properties below were exported by Python exporter as well, so do the same. */
  ufbxw_set_vec3(ctx.fbx, id, "BackgroundColor", {0, 0, 0});
  ufbxw_set_bool(ctx.fbx, id, "DisplayTurnTableIcon", true);
  ufbxw_set_real(ctx.fbx, id, "SafeAreaAspectRatio", double(render.xsch) / render.ysch);
  ufbxw_set_int(ctx.fbx, id, "BackPlaneDistanceMode", 1); /* Relative to camera. */
  ufbxw_set_real(ctx.fbx, id, "BackPlaneDistance", camera.clip_end * scale);

  /* TODO: Panorama projection, aperture shape/f-stop, background images and stereo settings
   * need ufbx mapping and importer support. */
  export_custom_properties(ctx, id, camera.id);
  return fcamera;
}

Vector<FbxAnimatableValue> light_animatable_values_get(const Light &light)
{
  float3 color(light.r, light.g, light.b);
  if (light.mode & LA_USE_TEMPERATURE) {
    float temperature[4];
    IMB_colormanagement_blackbody_temperature_to_rgb(temperature, light.temperature);
    color *= float3(temperature);
  }
  /* Bake exposure into the intensity, since other apps might not understand a non-standard
   * "Exposure" property. FBX intensity is in percent. */
  const double intensity = light.energy * 100.0 * std::pow(2.0, light.exposure);
  Vector<FbxAnimatableValue> values = {{"Color", 3, double3(color)},
                                       {"Intensity", 1, double3(intensity, 0.0, 0.0)}};
  if (light.type == LA_SPOT) {
    const double outer = RAD2DEG(double(light.spotsize));
    values.append({"OuterAngle", 1, double3(outer, 0.0, 0.0)});
    values.append({"InnerAngle", 1, double3(outer * (1.0 - light.spotblend), 0.0, 0.0)});
  }
  return values;
}

static ufbxw_light export_light(FbxExportContext &ctx,
                                const FbxExportNode &record,
                                const Object &object)
{
  const Light &light = *id_cast<const Light *>(object.data);
  const ufbxw_light flight = ufbxw_create_light(ctx.fbx, record.fnode);
  ufbxw_set_name(ctx.fbx, flight.id, BKE_id_name(light.id));
  ufbxw_light_type type = UFBXW_LIGHT_POINT;
  switch (light.type) {
    case LA_SUN:
      type = UFBXW_LIGHT_DIRECTIONAL;
      break;
    case LA_SPOT:
      type = UFBXW_LIGHT_SPOT;
      break;
    case LA_AREA:
      type = UFBXW_LIGHT_AREA;
      break;
    default:
      break;
  }
  ufbxw_light_set_type(ctx.fbx, flight, type);
  write_static_values(ctx.fbx, flight.id, light_animatable_values_get(light));
  ufbxw_light_set_decay(ctx.fbx, flight, UFBXW_LIGHT_DECAY_QUADRATIC);
  ufbxw_set_bool(ctx.fbx, flight.id, "CastShadows", light.mode & LA_SHADOW);

  /* Properties below were exported by Python exporter as well, so do the same. */
  ufbxw_set_real(ctx.fbx, flight.id, "DecayStart", 25.0 * ctx.length_scale);
  ufbxw_set_vec3(ctx.fbx, flight.id, "ShadowColor", {0, 0, 0});
  ufbxw_add_bool(ctx.fbx, flight.id, "CastLight", UFBXW_PROP_TYPE_BOOL, true);

  /* TODO: Area size/shape, point radius, sun angle, light linking and node shaders need
   * FBX mappings and importer support. The importer currently treats area lights as points. */
  export_custom_properties(ctx, flight.id, light.id);
  return flight;
}

static const SubsurfModifierData *export_subdiv_modifier(const FbxExportContext &ctx,
                                                         const FbxExportNode &record,
                                                         Object &object)
{
  if (!ctx.params.export_subdivision || record.instance_mesh || object.type != OB_MESH) {
    return nullptr;
  }

  /* FBX needs separate viewport and render levels from the modifier itself. */
  const Mesh *cage = BKE_object_get_evaluated_mesh_no_subsurf(&object);
  const SubsurfRuntimeData *runtime = cage ? cage->runtime->subsurf_runtime_data : nullptr;
  if (ctx.params.apply_modifiers && !runtime) {
    return nullptr;
  }

  const Scene *scene = DEG_get_evaluated_scene(ctx.depsgraph);
  const int mode = ctx.params.evaluation_mode == DAG_EVAL_RENDER ? eModifierMode_Render :
                                                                   eModifierMode_Realtime;
  for (ModifierData *md = object.modifiers.last(); md; md = md->prev) {
    if (md->type == eModifierType_ParticleSystem || !BKE_modifier_is_enabled(scene, md, mode)) {
      continue;
    }
    if (md->type != eModifierType_Subsurf ||
        (ctx.params.apply_modifiers && md->runtime != runtime))
    {
      return nullptr;
    }
    const auto *subdiv = reinterpret_cast<const SubsurfModifierData *>(md);
    return subdiv->subdivType == SUBSURF_TYPE_CATMULL_CLARK ? subdiv : nullptr;
  }
  return nullptr;
}

struct MeshModifiers {
  const SubsurfModifierData *subdiv;
  bool apply;
};

static MeshModifiers mesh_modifiers_for_export(const FbxExportContext &ctx,
                                               const FbxExportNode &record,
                                               Object &object)
{
  const SubsurfModifierData *subdiv = export_subdiv_modifier(ctx, record, object);
  if (!ctx.params.apply_modifiers) {
    return {subdiv, false};
  }
  const Scene *scene = DEG_get_evaluated_scene(ctx.depsgraph);
  const int mode = ctx.params.evaluation_mode == DAG_EVAL_RENDER ? eModifierMode_Render :
                                                                   eModifierMode_Realtime;
  for (ModifierData &modifier : object.modifiers) {
    if (subdiv && &modifier == &subdiv->modifier) {
      continue;
    }
    if (BKE_modifier_is_enabled(scene, &modifier, mode) &&
        !is_skin_modifier(ctx, record, modifier))
    {
      return {subdiv, true};
    }
  }
  return {subdiv, false};
}

/* Linked meshes can have different subdivision modifiers even when exporting the original mesh. */
using MeshMap = Map<std::pair<const ID *, const SubsurfModifierData *>, FbxExportMesh>;

static void export_mesh_data(FbxExportContext &ctx,
                             const FbxExportNode &record,
                             Object &object,
                             const MeshModifiers &modifiers,
                             MeshMap &meshes)
{
  const Mesh *original_mesh = !record.instance_mesh && record.object->type == OB_MESH ?
                                  id_cast<const Mesh *>(record.object->data) :
                                  nullptr;
  const Key *shape_keys = original_mesh ? original_mesh->key : nullptr;
  const bool skinned = !record.skin_armatures.is_empty();
  if (!shape_keys || shape_keys->block.is_empty() || shape_keys->block.is_single() ||
      modifiers.apply)
  {
    shape_keys = nullptr;
  }

  /* Use Basis geometry when exporting blend shapes. The evaluated mesh already includes the
   * shape mix, so importing it with the exported shape weights would apply the shape keys twice.
   * Meta-balls have no modifiers, and only their evaluated object has a mesh. */
  const bool apply_modifiers = original_mesh ?
                                   modifiers.apply :
                                   ctx.params.apply_modifiers || record.object->type == OB_MBALL;
  const SubsurfModifierData *subdiv = modifiers.subdiv;
  MeshCoerceForExport prepared;
  const Mesh *mesh = record.instance_mesh;
  if (!mesh) {
    mesh = subdiv && apply_modifiers ?
               BKE_object_get_evaluated_mesh_no_subsurf(&object) :
               mesh_coerce_for_export_setup(prepared, ctx.depsgraph, &object, apply_modifiers);
  }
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

    const FbxExportMesh result = export_mesh(ctx.fbx,
                                             mesh,
                                             ctx.params,
                                             object,
                                             evaluated_keys,
                                             shape_channels,
                                             geometry_transform,
                                             subdiv);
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
                                  meshes.lookup_or_add_cb({geometry_key, subdiv}, create_mesh);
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
  MeshMap meshes;

  Vector<std::pair<int64_t, MeshModifiers>> skinned_meshes;
  bool needs_bind_evaluation = false;

  for (const int64_t i : ctx.nodes.index_range()) {
    const FbxExportNode &record = ctx.nodes[i];
    if (!record.export_data) {
      continue;
    }

    Object *object = ctx.get_evaluated_object(i);
    if (!record.skin_armatures.is_empty()) {
      const MeshModifiers modifiers = mesh_modifiers_for_export(ctx, record, *object);
      skinned_meshes.append({i, modifiers});
      needs_bind_evaluation |= modifiers.apply;
      continue;
    }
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
      export_mesh_data(
          ctx, record, *object, mesh_modifiers_for_export(ctx, record, *object), meshes);
    }
  }

  /* Shared geometry is keyed by evaluated meshes, which can be freed when the depsgraph is
   * evaluated again below. Skinned meshes are never shared, so drop the keys before that. */
  meshes.clear();
  if (needs_bind_evaluation) {
    /* Reevaluating the rigs in rest pose can affect other objects, so export those first. */
    evaluate_bind_meshes(ctx);
  }
  for (auto &[i, modifiers] : skinned_meshes) {
    Object *object = ctx.get_evaluated_object(i);
    const FbxExportNode &record = ctx.nodes[i];
    export_custom_properties(ctx, record.fnode.id, object->id);
    if (needs_bind_evaluation) {
      /* Re-evaluation can replace the evaluated modifier. */
      modifiers.subdiv = export_subdiv_modifier(ctx, record, *object);
    }
    export_mesh_data(ctx, record, *object, modifiers, meshes);
  }
  if (needs_bind_evaluation && ctx.params.export_animation) {
    /* Restore the evaluated pose before sampling animation. */
    DEG_evaluate_on_refresh(ctx.depsgraph);
  }
}

}  // namespace blender::io::fbx
