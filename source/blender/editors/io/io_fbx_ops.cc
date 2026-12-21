/* SPDX-FileCopyrightText: 2025 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editor/io
 */

#ifdef WITH_IO_FBX

#  include "BKE_context.hh"
#  include "BKE_file_handler.hh"
#  include "BKE_report.hh"

#  include "BLI_string.hh"
#  include "BLI_string_utf8.hh"

#  include "WM_api.hh"

#  include "DNA_space_types.h"

#  include "ED_fileselect.hh"
#  include "ED_outliner.hh"

#  include "RNA_access.hh"
#  include "RNA_builder.hh"
#  include "RNA_define.hh"

#  include "BLT_translation.hh"

#  include "UI_interface.hh"
#  include "UI_interface_layout.hh"

#  include "IO_fbx.hh"
#  include "io_fbx_ops.hh"
#  include "io_utils.hh"

namespace blender {

const EnumPropertyItem rna_enum_fbx_mtl_name_collision_mode_items[] = {
    {int(eFBXMtlNameCollisionMode::MakeUnique),
     "MAKE_UNIQUE",
     0,
     "Make Unique",
     "Import each FBX material as a unique Blender material"},
    {int(eFBXMtlNameCollisionMode::ReferenceExisting),
     "REFERENCE_EXISTING",
     0,
     "Reference Existing",
     "If a material with the same name already exists, reference that instead of importing"},
};

static const EnumPropertyItem fbx_texture_mode[] = {
    {int(eFBXTextureMode::Relative),
     "RELATIVE",
     0,
     "Relative",
     "Write relative paths where possible"},
    {int(eFBXTextureMode::Absolute), "ABSOLUTE", 0, "Absolute", "Always write absolute paths"},
    {int(eFBXTextureMode::Copy), "COPY", 0, "Copy", "Copy textures to the destination directory"},
    {int(eFBXTextureMode::Embed), "EMBED", 0, "Embed", "Embed image files in the FBX file"},
};

static const EnumPropertyItem fbx_vertex_colors_mode[] = {
    {int(eFBXVertexColorMode::None), "NONE", 0, "None", "Do not import/export color attributes"},
    {int(eFBXVertexColorMode::sRGB),
     "SRGB",
     0,
     "sRGB",
     "Vertex colors in the file are in sRGB color space"},
    {int(eFBXVertexColorMode::Linear),
     "LINEAR",
     0,
     "Linear",
     "Vertex colors in the file are in linear color space"}};

static const EnumPropertyItem fbx_smoothing_mode[] = {
    {int(eFBXSmoothingMode::Normals),
     "NORMALS",
     0,
     "Normals Only",
     "Export normals without smoothing data"},
    {int(eFBXSmoothingMode::Face), "FACE", 0, "Face", "Export face smoothing flags"},
    {int(eFBXSmoothingMode::Edge), "EDGE", 0, "Edge", "Export edge smoothing flags"},
    {int(eFBXSmoothingMode::SmoothingGroup),
     "SMOOTH_GROUP",
     0,
     "Smoothing Groups",
     "Export smoothing group bit flags"},
};

static const EnumPropertyItem fbx_scene_units[] = {
    {int(eFBXSceneUnits::Meters), "METERS", 0, "Meters", ""},
    {int(eFBXSceneUnits::Kilometers), "KILOMETERS", 0, "Kilometers", ""},
    {int(eFBXSceneUnits::Centimeters), "CENTIMETERS", 0, "Centimeters", ""},
    {int(eFBXSceneUnits::Millimeters), "MILLIMETERS", 0, "Millimeters", ""},
    {int(eFBXSceneUnits::Inches), "INCHES", 0, "Inches", ""},
    {int(eFBXSceneUnits::Feet), "FEET", 0, "Feet", ""},
    {int(eFBXSceneUnits::Yards), "YARDS", 0, "Yards", ""},
};

static const EnumPropertyItem fbx_object_types[] = {
    {int(eFBXObjectTypes::Mesh), "MESH", 0, "Mesh", ""},
    {int(eFBXObjectTypes::Armature), "ARMATURE", 0, "Armature", ""},
    {int(eFBXObjectTypes::Light), "LIGHT", 0, "Light", ""},
    {int(eFBXObjectTypes::Camera), "CAMERA", 0, "Camera", ""},
    {int(eFBXObjectTypes::Empty), "EMPTY", 0, "Empty", ""},
    {int(eFBXObjectTypes::Other),
     "OTHER",
     0,
     "Other",
     "Other geometry types (curves, metaballs, etc.)"},
};

static const EnumPropertyItem fbx_animation_mode[] = {
    {int(eFBXAnimationMode::Scene), "SCENE", 0, "Scene", "Export a single take"},
    {int(eFBXAnimationMode::Actions),
     "ACTIONS",
     0,
     "Actions",
     "Export one take per Action: assigned directly, through NLA strips, or unused Actions with a "
     "slot for an exported object. NLA strips that use part of an Action get their own take. "
     "If there are no eligible Actions, bake scene animation such as drivers instead"},
};

static const EnumPropertyItem fbx_evaluation_mode[] = {
    {DAG_EVAL_RENDER,
     "RENDER",
     0,
     "Render",
     "Use Render settings for object visibility, modifier settings, etc"},
    {DAG_EVAL_VIEWPORT,
     "VIEWPORT",
     0,
     "Viewport",
     "Use Viewport settings for object visibility, modifier settings, etc"},
};

static wmOperatorStatus wm_fbx_import_exec(bContext *C, wmOperator *op)
{
  FBXImportParams params;
  params.global_scale = RNA_float_get(op->ptr, "global_scale");
  params.bake_space_transform = RNA_boolean_get(op->ptr, "bake_space_transform");
  params.use_manual_orientation = RNA_boolean_get(op->ptr, "use_manual_orientation");
  params.forward_axis = RNA_enum_get<eIOAxis>(op->ptr, "forward_axis");
  params.up_axis = RNA_enum_get<eIOAxis>(op->ptr, "up_axis");
  params.use_custom_normals = RNA_boolean_get(op->ptr, "use_custom_normals");
  params.use_custom_props = RNA_boolean_get(op->ptr, "use_custom_props");
  params.props_enum_as_string = RNA_boolean_get(op->ptr, "use_custom_props_enum_as_string");
  params.ignore_leaf_bones = RNA_boolean_get(op->ptr, "ignore_leaf_bones");
  params.auto_bone_orientation = RNA_boolean_get(op->ptr, "auto_bone_orientation");
  params.import_subdivision = RNA_boolean_get(op->ptr, "import_subdivision");
  params.validate_meshes = RNA_boolean_get(op->ptr, "validate_meshes");
  params.use_anim = RNA_boolean_get(op->ptr, "use_anim");
  params.anim_offset = RNA_float_get(op->ptr, "anim_offset");
  params.vertex_colors = RNA_enum_get<eFBXVertexColorMode>(op->ptr, "import_colors");
  params.mtl_name_collision_mode = RNA_enum_get<eFBXMtlNameCollisionMode>(
      op->ptr, "mtl_name_collision_mode");

  params.reports = op->reports;

  const auto paths = ed::io::paths_from_operator_properties(op->ptr);

  if (paths.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "No filepath given");
    return OPERATOR_CANCELLED;
  }
  for (const auto &path : paths) {
    STRNCPY(params.filepath, path.c_str());
    FBX_import(C, params);
  }

  Scene *scene = CTX_data_scene(C);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_SELECT, scene);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  WM_event_add_notifier(C, NC_SCENE | ND_LAYER_CONTENT, scene);
  ED_outliner_select_sync_from_object_tag(C);

  return OPERATOR_FINISHED;
}

static bool wm_fbx_import_check(bContext * /*C*/, wmOperator * /*op*/)
{
  return false;
}

static void ui_fbx_import_settings(const bContext *C, ui::Layout &layout, PointerRNA *ptr)
{
  layout.use_property_split_set(true);
  layout.use_property_decorate_set(false);

  if (ui::Layout *panel = layout.panel(C, "FBX_import_general", false, IFACE_("General"))) {
    ui::Layout &col = panel->column(false);
    col.prop(ptr, "global_scale", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    col.prop(ptr, "bake_space_transform", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    col.prop(ptr, "use_custom_props", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    ui::Layout &subcol = col.column(false);
    subcol.active_set(RNA_boolean_get(ptr, "use_custom_props"));
    subcol.prop(ptr, "use_custom_props_enum_as_string", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }

  {
    ui::PanelLayout panel = layout.panel(C, "FBX_import_manual_orientation", true);
    panel.header->use_property_split_set(false);
    panel.header->prop(ptr, "use_manual_orientation", UI_ITEM_NONE, "", ICON_NONE);
    panel.header->label(IFACE_("Manual Orientation"), ICON_NONE);
    if (panel.body) {
      ui::Layout &col = panel.body->column(false);
      col.active_set(RNA_boolean_get(ptr, "use_manual_orientation"));
      col.prop(ptr, "forward_axis", UI_ITEM_NONE, IFACE_("Forward Axis"), ICON_NONE);
      col.prop(ptr, "up_axis", UI_ITEM_NONE, IFACE_("Up Axis"), ICON_NONE);
    }
  }

  if (ui::Layout *panel = layout.panel(C, "FBX_import_geometry", false, IFACE_("Geometry"))) {
    ui::Layout &col = panel->column(false);
    col.prop(ptr, "use_custom_normals", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    col.prop(ptr, "import_subdivision", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    col.prop(ptr, "import_colors", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    col.prop(ptr, "validate_meshes", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }

  if (ui::Layout *panel = layout.panel(C, "FBX_import_material", true, IFACE_("Materials"))) {
    ui::Layout &col = panel->column(false);
    col.prop(ptr, "mtl_name_collision_mode", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }

  {
    ui::PanelLayout panel = layout.panel(C, "FBX_import_anim", true);
    panel.header->use_property_split_set(false);
    panel.header->prop(ptr, "use_anim", UI_ITEM_NONE, "", ICON_NONE);
    panel.header->label(IFACE_("Animation"), ICON_NONE);
    if (panel.body) {
      ui::Layout &col = panel.body->column(false);
      col.prop(ptr, "anim_offset", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    }
  }

  if (ui::Layout *panel = layout.panel(C, "FBX_import_armature", false, IFACE_("Armature"))) {
    ui::Layout &col = panel->column(false);
    col.prop(ptr, "auto_bone_orientation", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    col.prop(ptr, "ignore_leaf_bones", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
}

static void wm_fbx_import_draw(bContext *C, wmOperator *op)
{
  ui_fbx_import_settings(C, *op->layout, op->ptr);
}

void WM_OT_fbx_import(wmOperatorType *ot)
{
  ot->name = "Import FBX";
  ot->description = "Import FBX file into current scene";
  ot->idname = "WM_OT_fbx_import";

  ot->invoke = ed::io::filesel_drop_import_invoke;
  ot->exec = wm_fbx_import_exec;
  ot->poll = WM_operator_winactive;
  ot->check = wm_fbx_import_check;
  ot->ui = wm_fbx_import_draw;
  ot->flag = OPTYPE_UNDO | OPTYPE_PRESET;

  WM_operator_properties_filesel(ot,
                                 FILE_TYPE_FOLDER,
                                 FILE_BLENDER,
                                 FILE_OPENFILE,
                                 WM_FILESEL_FILEPATH | WM_FILESEL_FILES | WM_FILESEL_DIRECTORY |
                                     WM_FILESEL_SHOW_PROPS,
                                 FILE_DEFAULTDISPLAY,
                                 FILE_SORT_DEFAULT);

  rna::StructBuilder srna = ot->srna;
  srna.add_float("global_scale")
      .label("Scale")
      .default_value(1.0f)
      .range(1e-6f, 1e6f)
      .soft_range(0.001f, 1000.0f)
      .step(1);
  srna.add_bool("bake_space_transform")
      .label("Bake Space Transform")
      .description(
          "Apply unit, scale and axis conversion to geometry and bones, instead of root "
          "transforms");

  srna.add_bool("use_manual_orientation")
      .label("Manual Orientation")
      .description("Specify FBX file orientation, instead of using the one stored in the file");
  srna.add_enum("forward_axis")
      .label("Forward Axis")
      .items(io_transform_axis)
      .default_value(IO_AXIS_NEGATIVE_Z)
      .update(io_ui_forward_axis_update);
  srna.add_enum("up_axis")
      .label("Up Axis")
      .items(io_transform_axis)
      .default_value(IO_AXIS_Y)
      .update(io_ui_up_axis_update);

  srna.add_enum("mtl_name_collision_mode")
      .label("Material Name Collision")
      .description(
          "Behavior when the name of an imported material conflicts with an existing material")
      .items(rna_enum_fbx_mtl_name_collision_mode_items)
      .default_value(int(eFBXMtlNameCollisionMode::MakeUnique));
  srna.add_enum("import_colors")
      .label("Vertex Colors")
      .description("Import vertex color attributes")
      .items(fbx_vertex_colors_mode)
      .default_value(int(eFBXVertexColorMode::sRGB));

  srna.add_bool("use_custom_normals")
      .label("Custom Normals")
      .description("Import custom normals, if available (otherwise Blender will compute them)")
      .default_value(true);
  srna.add_bool("use_custom_props")
      .label("Custom Properties")
      .description("Import user properties as custom properties")
      .default_value(true);
  srna.add_bool("use_custom_props_enum_as_string")
      .label("Enums As Strings")
      .description("Store custom property enumeration values as strings")
      .default_value(true);
  srna.add_bool("import_subdivision")
      .label("Subdivision Data")
      .description("Import FBX subdivision information as subdivision surface modifiers");
  srna.add_bool("ignore_leaf_bones")
      .label("Ignore Leaf Bones")
      .description(
          "Ignore the last bone at the end of each chain (used to mark the length of the "
          "previous bone)");
  srna.add_bool("auto_bone_orientation")
      .label("Auto Bone Orientation")
      .description("Rotate bones to point along the skeleton")
      .default_value(true);
  srna.add_bool("validate_meshes")
      .label("Validate Meshes")
      .description(
          "Ensure the data is valid "
          "(when disabled, data may be imported which causes crashes displaying or editing)")
      .default_value(true);

  srna.add_bool("use_anim")
      .label("Import Animation")
      .description("Import FBX animation")
      .default_value(true);
  srna.add_float("anim_offset")
      .label("Offset")
      .description("Offset to apply to animation timestamps, in frames")
      .default_value(1.0f)
      .range(-1e6f, 1e6f)
      .soft_range(-1e4f, 1e4f)
      .step(100)
      .precision(1);

  /* Only show `.fbx` files by default. */
  srna.add_string("filter_glob").label("Extension Filter").default_value("*.fbx").hidden();
}

static wmOperatorStatus wm_fbx_export_invoke(bContext *C,
                                             wmOperator *op,
                                             const wmEvent * /*event*/)
{
  ED_fileselect_ensure_default_filepath(C, op, ".fbx");
  WM_event_add_fileselect(C, op);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus wm_fbx_export_exec(bContext *C, wmOperator *op)
{
  if (!RNA_struct_property_is_set_ex(op->ptr, "filepath", false)) {
    BKE_report(op->reports, RPT_ERROR, "No filepath given");
    return OPERATOR_CANCELLED;
  }

  FBXExportParams params;
  RNA_string_get(op->ptr, "filepath", params.filepath);
  RNA_string_get(op->ptr, "collection", params.collection);
  params.ascii_format = RNA_boolean_get(op->ptr, "ascii_format");
  params.selected_objects_only = RNA_boolean_get(op->ptr, "selected_objects_only");
  params.visible_objects_only = RNA_boolean_get(op->ptr, "visible_objects_only");
  params.export_custom_properties = RNA_boolean_get(op->ptr, "export_custom_properties");
  params.object_types = eFBXObjectTypes(RNA_enum_get(op->ptr, "object_types"));
  params.forward_axis = RNA_enum_get<eIOAxis>(op->ptr, "forward_axis");
  params.up_axis = RNA_enum_get<eIOAxis>(op->ptr, "up_axis");
  params.global_scale = RNA_float_get(op->ptr, "global_scale");
  params.scene_units = eFBXSceneUnits(RNA_enum_get(op->ptr, "convert_scene_units"));
  params.bake_axis_conversion = RNA_boolean_get(op->ptr, "bake_axis_conversion");
  params.export_animation = RNA_boolean_get(op->ptr, "export_animation");
  params.animation_mode = eFBXAnimationMode(RNA_enum_get(op->ptr, "animation_mode"));
  params.animation_slide_to_zero = RNA_boolean_get(op->ptr, "animation_slide_to_zero");
  params.animation_frame_step = RNA_float_get(op->ptr, "animation_frame_step");
  params.evaluation_mode = eEvaluationMode(RNA_enum_get(op->ptr, "evaluation_mode"));
  params.vertex_colors = eFBXVertexColorMode(RNA_enum_get(op->ptr, "export_colors"));
  params.smoothing = eFBXSmoothingMode(RNA_enum_get(op->ptr, "smoothing"));
  params.apply_modifiers = RNA_boolean_get(op->ptr, "apply_modifiers");
  params.export_subdivision = RNA_boolean_get(op->ptr, "export_subdivision");
  params.export_tangents = RNA_boolean_get(op->ptr, "export_tangents");
  params.export_loose_edges = RNA_boolean_get(op->ptr, "export_loose_edges");
  params.triangulate_meshes = RNA_boolean_get(op->ptr, "triangulate_meshes");
  params.texture_mode = eFBXTextureMode(RNA_enum_get(op->ptr, "texture_mode"));
  params.only_deform_bones = RNA_boolean_get(op->ptr, "only_deform_bones");
  params.add_leaf_bones = RNA_boolean_get(op->ptr, "add_leaf_bones");
  params.reports = op->reports;

  FBX_export(C, params);

  if (BKE_reports_contain(op->reports, RPT_ERROR)) {
    return OPERATOR_CANCELLED;
  }
  BKE_report(op->reports, RPT_INFO, "File exported successfully");
  return OPERATOR_FINISHED;
}

static void wm_fbx_export_draw(bContext *C, wmOperator *op)
{
  ui::Layout *layout = op->layout;
  PointerRNA *ptr = op->ptr;
  layout->use_property_split_set(true);
  layout->use_property_decorate_set(false);

  if (ui::Layout *panel = layout->panel(C, "FBX_export_general", false, IFACE_("General"))) {
    ui::Layout *col = &panel->column(false);
    ui::Layout *sub = &col->column(false, IFACE_("Format"));
    sub->prop(ptr, "ascii_format", UI_ITEM_NONE, IFACE_("ASCII"), ICON_NONE);
    sub = &col->column(true, IFACE_("Include"));
    if (CTX_wm_space_file(C)) {
      sub->prop(ptr, "selected_objects_only", UI_ITEM_NONE, std::nullopt, ICON_NONE);
      sub->prop(ptr, "visible_objects_only", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    }
    sub->prop(ptr, "export_custom_properties", UI_ITEM_NONE, std::nullopt, ICON_NONE);

    /* Object type toggles in a two column grid. */
    ui::Layout &row = col->row(false);
    uiItemL_respect_property_split(&row, IFACE_("Types"), ICON_NONE);
    ui::Layout &grid = row.grid_flow(true, 2, true, true, true);
    for (const EnumPropertyItem &item : fbx_object_types) {
      grid.prop_enum(ptr, "object_types", item.identifier, std::nullopt, ICON_NONE);
    }
    col->prop(ptr, "evaluation_mode", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    col->prop(ptr, "texture_mode", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
  if (ui::Layout *panel = layout->panel(C, "FBX_export_transform", false, IFACE_("Transform"))) {
    ui::Layout *col = &panel->column(false);
    col->prop(ptr, "convert_scene_units", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    col->prop(ptr, "global_scale", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    col->prop(ptr, "forward_axis", UI_ITEM_NONE, IFACE_("Forward Axis"), ICON_NONE);
    col->prop(ptr, "up_axis", UI_ITEM_NONE, IFACE_("Up Axis"), ICON_NONE);

    /* Baking has no effect with no-op axes and identity scale. */
    ui::Layout &row = col->row(false);
    const bool blender_axes = RNA_enum_get(ptr, "forward_axis") == IO_AXIS_Y &&
                              RNA_enum_get(ptr, "up_axis") == IO_AXIS_Z;
    row.active_set(!blender_axes || RNA_float_get(ptr, "global_scale") != 1.0f);
    row.prop(ptr, "bake_axis_conversion", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
  if (ui::Layout *panel = layout->panel(C, "FBX_export_geometry", false, IFACE_("Geometry"))) {
    ui::Layout *col = &panel->column(false);
    col->prop(ptr, "smoothing", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    col->prop(ptr, "apply_modifiers", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    col->prop(ptr, "export_subdivision", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    col->prop(ptr, "export_loose_edges", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    col->prop(ptr, "triangulate_meshes", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    col->prop(ptr, "export_tangents", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    col->prop(ptr, "export_colors", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
  if (ui::Layout *panel = layout->panel(C, "FBX_export_armature", false, IFACE_("Armature"))) {
    ui::Layout *col = &panel->column(false);
    col->prop(ptr, "only_deform_bones", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    col->prop(ptr, "add_leaf_bones", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
  ui::PanelLayout panel = layout->panel(C, "FBX_export_animation", false);
  panel.header->use_property_split_set(false);
  panel.header->prop(ptr, "export_animation", UI_ITEM_NONE, "", ICON_NONE);
  panel.header->label(IFACE_("Animation"), ICON_NONE);
  if (panel.body) {
    panel.body->enabled_set(RNA_boolean_get(ptr, "export_animation"));
    panel.body->prop(ptr, "animation_mode", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    ui::Layout &row = panel.body->row(false);
    row.active_set(RNA_enum_get(ptr, "animation_mode") == int(eFBXAnimationMode::Actions));
    row.prop(ptr, "animation_slide_to_zero", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    panel.body->prop(ptr, "animation_frame_step", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
}

static bool wm_fbx_export_check(bContext * /*C*/, wmOperator *op)
{
  bool changed = false;
  char filepath[FILE_MAX];
  RNA_string_get(op->ptr, "filepath", filepath);
  if (!BLI_path_extension_check(filepath, ".fbx")) {
    BLI_path_extension_ensure(filepath, ".fbx");
    RNA_string_set(op->ptr, "filepath", filepath);
    changed = true;
  }
  return changed;
}

void WM_OT_fbx_export(wmOperatorType *ot)
{
  ot->name = "Export FBX (experimental)";
  ot->description = "Export current scene to an FBX file";
  ot->idname = "WM_OT_fbx_export";

  ot->invoke = wm_fbx_export_invoke;
  ot->exec = wm_fbx_export_exec;
  ot->poll = WM_operator_winactive;
  ot->ui = wm_fbx_export_draw;
  ot->check = wm_fbx_export_check;

  ot->flag = OPTYPE_REGISTER | OPTYPE_PRESET;

  WM_operator_properties_filesel(ot,
                                 FILE_TYPE_FOLDER,
                                 FILE_BLENDER,
                                 FILE_SAVE,
                                 WM_FILESEL_FILEPATH | WM_FILESEL_SHOW_PROPS,
                                 FILE_DEFAULTDISPLAY,
                                 FILE_SORT_DEFAULT);

  rna::StructBuilder srna = ot->srna;
  srna.add_enum("texture_mode")
      .label("Texture Mode")
      .description("How to reference or store textures")
      .items(fbx_texture_mode)
      .default_value(int(eFBXTextureMode::Relative));
  srna.add_bool("ascii_format")
      .label("ASCII Format")
      .description("Export file in ASCII format, export as binary otherwise");
  srna.add_bool("selected_objects_only")
      .label("Selection Only")
      .description(
          "Only export selected objects. Unselected parents of selected objects are exported as "
          "empty transforms");
  srna.add_bool("export_custom_properties")
      .label("Custom Properties")
      .description("Export custom properties as FBX user properties")
      .default_value(true);
  srna.add_enum_flag("object_types")
      .label("Object Types")
      .description("Which kind of object to export")
      .items(fbx_object_types)
      .default_value(int(eFBXObjectTypes::All));
  srna.add_bool("visible_objects_only")
      .label("Visible Only")
      .description(
          "Only export visible objects. Invisible parents of exported objects are exported as "
          "empty transforms");
  srna.add_enum("evaluation_mode")
      .label("Evaluation")
      .description(
          "Determines visibility of objects, modifier settings, and other areas where there are "
          "different settings for viewport and rendering")
      .items(fbx_evaluation_mode)
      .default_value(DAG_EVAL_VIEWPORT);

  srna.add_enum("forward_axis")
      .label("Forward Axis")
      .items(io_transform_axis)
      .default_value(IO_AXIS_Y)
      .update(io_ui_forward_axis_update);
  srna.add_enum("up_axis")
      .label("Up Axis")
      .items(io_transform_axis)
      .default_value(IO_AXIS_Z)
      .update(io_ui_up_axis_update);
  srna.add_float("global_scale")
      .label("Scale")
      .description(
          "Value by which to enlarge or shrink the objects with respect to the world's origin")
      .default_value(1.0f)
      .range(0.0001f, 10000.0f)
      .step(1);
  srna.add_enum("convert_scene_units")
      .label("Units")
      .description(
          "Length unit of the exported file. Lengths are converted into it, taking the scene Unit "
          "Scale into account")
      .items(fbx_scene_units)
      .default_value(int(eFBXSceneUnits::Centimeters));
  srna.add_bool("bake_axis_conversion")
      .label("Bake Axis Conversion")
      .description(
          "Bake the axis conversion and scale into object transforms and data, instead of "
          "applying them to the root objects");

  srna.add_enum("export_colors")
      .label("Vertex Colors")
      .description("Export vertex color attributes")
      .items(fbx_vertex_colors_mode)
      .default_value(int(eFBXVertexColorMode::sRGB));
  srna.add_enum("smoothing")
      .label("Smoothing")
      .description("Smoothing data to export in addition to normals")
      .items(fbx_smoothing_mode)
      .default_value(int(eFBXSmoothingMode::Normals));
  srna.add_bool("apply_modifiers")
      .label("Apply Modifiers")
      .description("Apply modifiers to exported meshes")
      .default_value(true);
  srna.add_bool("export_subdivision")
      .label("Subdivision Surface")
      .description(
          "Export the last Catmull-Clark Subdivision Surface modifier as FBX subdivision levels");
  srna.add_bool("export_loose_edges")
      .label("Loose Edges")
      .description("Export edges that are not part of any face");
  srna.add_bool("triangulate_meshes")
      .label("Triangulate Faces")
      .description("Export all faces as triangles");

  srna.add_bool("only_deform_bones")
      .label("Only Deform Bones")
      .description(
          "Only export deforming bones, and non-deforming bones that have deforming children");
  srna.add_bool("add_leaf_bones")
      .label("Add Leaf Bones")
      .description(
          "Add a bone at the end of each bone chain to specify the length of the last bone (use "
          "this when you intend to edit the armature from exported data)")
      .default_value(true);
  srna.add_bool("export_tangents")
      .label("Tangent Space")
      .description("Export tangents and binormals for each UV map");

  srna.add_bool("export_animation")
      .label("Animation")
      .description("Export baked keyframe animation")
      .default_value(true);
  srna.add_enum("animation_mode")
      .label("Mode")
      .description("How animation is grouped into FBX takes")
      .items(fbx_animation_mode)
      .default_value(int(eFBXAnimationMode::Actions));
  srna.add_bool("animation_slide_to_zero")
      .label("Start at Zero")
      .description("Start each Action take at time zero instead of at the Action's first frame")
      .default_value(true);
  srna.add_float("animation_frame_step")
      .label("Sampling Rate")
      .description("How often to evaluate animated values (in frames)")
      .default_value(1.0f)
      .range(0.01f, 100.0f)
      .soft_range(0.1f, 10.0f)
      .step(1);

  srna.add_string("filter_glob").label("Extension Filter").default_value("*.fbx").hidden();
  srna.add_string("collection").label("Collection").maxlength(MAX_ID_NAME - 2).hidden();
}

namespace ed::io {
void fbx_file_handler_add()
{
  auto fh = std::make_unique<bke::FileHandlerType>();
  STRNCPY_UTF8(fh->idname, "IO_FH_fbx");
  STRNCPY_UTF8(fh->import_operator, "WM_OT_fbx_import");
  STRNCPY_UTF8(fh->export_operator, "export_scene.fbx"); /* Use Python add-on for export. */
  STRNCPY_UTF8(fh->label, "FBX");
  STRNCPY_UTF8(fh->file_extensions_str, ".fbx");
  fh->poll_drop = poll_file_object_drop;
  fh->collection_import_enabled = true;
  bke::file_handler_add(std::move(fh));
}

}  // namespace ed::io
}  // namespace blender

#endif /* WITH_IO_FBX */
