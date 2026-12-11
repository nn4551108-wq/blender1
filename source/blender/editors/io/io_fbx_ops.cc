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
    {0, nullptr, 0, nullptr, nullptr},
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
    {0, nullptr, 0, nullptr, nullptr},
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
     "Vertex colors in the file are in linear color space"},
    {0, nullptr, 0, nullptr, nullptr}};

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
    {0, nullptr, 0, nullptr, nullptr},
};

static const EnumPropertyItem fbx_scene_units[] = {
    {int(eFBXSceneUnits::Meters), "METERS", 0, "Meters", ""},
    {int(eFBXSceneUnits::Kilometers), "KILOMETERS", 0, "Kilometers", ""},
    {int(eFBXSceneUnits::Centimeters), "CENTIMETERS", 0, "Centimeters", ""},
    {int(eFBXSceneUnits::Millimeters), "MILLIMETERS", 0, "Millimeters", ""},
    {int(eFBXSceneUnits::Inches), "INCHES", 0, "Inches", ""},
    {int(eFBXSceneUnits::Feet), "FEET", 0, "Feet", ""},
    {int(eFBXSceneUnits::Yards), "YARDS", 0, "Yards", ""},
    {0, nullptr, 0, nullptr, nullptr},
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
    {0, nullptr, 0, nullptr, nullptr},
};

static const EnumPropertyItem fbx_animation_mode[] = {
    {int(eFBXAnimationMode::Scene), "SCENE", 0, "Scene", "Export a single take"},
    {int(eFBXAnimationMode::Actions),
     "ACTIONS",
     0,
     "Actions",
     "Export one take per Action: assigned directly, through NLA strips, or unused Actions with a "
     "slot for an exported object. NLA strips that use part of an Action get their own take"},
    {0, nullptr, 0, nullptr, nullptr},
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
    {0, nullptr, 0, nullptr, nullptr},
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
  PropertyRNA *prop;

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

  RNA_def_float(ot->srna, "global_scale", 1.0f, 1e-6f, 1e6f, "Scale", "", 0.001f, 1000.0f);
  RNA_def_boolean(
      ot->srna,
      "bake_space_transform",
      false,
      "Bake Space Transform",
      "Apply unit, scale and axis conversion to geometry and bones, instead of root transforms");

  RNA_def_boolean(ot->srna,
                  "use_manual_orientation",
                  false,
                  "Manual Orientation",
                  "Specify FBX file orientation, instead of using the one stored in the file");
  prop = RNA_def_enum(
      ot->srna, "forward_axis", io_transform_axis, IO_AXIS_NEGATIVE_Z, "Forward Axis", "");
  RNA_def_property_update_runtime(prop, io_ui_forward_axis_update);
  prop = RNA_def_enum(ot->srna, "up_axis", io_transform_axis, IO_AXIS_Y, "Up Axis", "");
  RNA_def_property_update_runtime(prop, io_ui_up_axis_update);

  RNA_def_enum(
      ot->srna,
      "mtl_name_collision_mode",
      rna_enum_fbx_mtl_name_collision_mode_items,
      int(eFBXMtlNameCollisionMode::MakeUnique),
      "Material Name Collision",
      "Behavior when the name of an imported material conflicts with an existing material");
  RNA_def_enum(ot->srna,
               "import_colors",
               fbx_vertex_colors_mode,
               int(eFBXVertexColorMode::sRGB),
               "Vertex Colors",
               "Import vertex color attributes");
  RNA_def_boolean(ot->srna,
                  "use_custom_normals",
                  true,
                  "Custom Normals",
                  "Import custom normals, if available (otherwise Blender will compute them)");
  RNA_def_boolean(ot->srna,
                  "use_custom_props",
                  true,
                  "Custom Properties",
                  "Import user properties as custom properties");
  RNA_def_boolean(ot->srna,
                  "use_custom_props_enum_as_string",
                  true,
                  "Enums As Strings",
                  "Store custom property enumeration values as strings");
  RNA_def_boolean(ot->srna,
                  "import_subdivision",
                  false,
                  "Subdivision Data",
                  "Import FBX subdivision information as subdivision surface modifiers");
  RNA_def_boolean(ot->srna,
                  "ignore_leaf_bones",
                  false,
                  "Ignore Leaf Bones",
                  "Ignore the last bone at the end of each chain (used to mark the length of the "
                  "previous bone)");
  RNA_def_boolean(ot->srna,
                  "auto_bone_orientation",
                  true,
                  "Auto Bone Orientation",
                  "Rotate bones to point along the skeleton");
  RNA_def_boolean(
      ot->srna,
      "validate_meshes",
      true,
      "Validate Meshes",
      "Ensure the data is valid "
      "(when disabled, data may be imported which causes crashes displaying or editing)");

  RNA_def_boolean(ot->srna, "use_anim", true, "Import Animation", "Import FBX animation");
  prop = RNA_def_float(ot->srna,
                       "anim_offset",
                       1.0f,
                       -1e6f,
                       1e6f,
                       "Offset",
                       "Offset to apply to animation timestamps, in frames",
                       -1e4f,
                       1e4f);
  RNA_def_property_ui_range(prop, -1e4f, 1e4f, 100, 1);

  /* Only show `.fbx` files by default. */
  prop = RNA_def_string(ot->srna, "filter_glob", "*.fbx", 0, "Extension Filter", "");
  RNA_def_property_flag(prop, PROP_HIDDEN);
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
    for (const EnumPropertyItem *item = fbx_object_types; item->identifier; item++) {
      grid.prop_enum(ptr, "object_types", item->identifier, std::nullopt, ICON_NONE);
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
  PropertyRNA *prop;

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

  RNA_def_enum(ot->srna,
               "texture_mode",
               fbx_texture_mode,
               int(eFBXTextureMode::Relative),
               "Texture Mode",
               "How to reference or store textures");

  RNA_def_boolean(ot->srna,
                  "ascii_format",
                  false,
                  "ASCII Format",
                  "Export file in ASCII format, export as binary otherwise");
  RNA_def_boolean(ot->srna,
                  "selected_objects_only",
                  false,
                  "Selection Only",
                  "Only export selected objects. Unselected parents of selected objects are "
                  "exported as empty transforms");
  RNA_def_boolean(ot->srna,
                  "export_custom_properties",
                  true,
                  "Custom Properties",
                  "Export custom properties as FBX user properties");
  RNA_def_enum_flag(ot->srna,
                    "object_types",
                    fbx_object_types,
                    int(eFBXObjectTypes::All),
                    "Object Types",
                    "Which kind of object to export");
  RNA_def_boolean(ot->srna,
                  "visible_objects_only",
                  false,
                  "Visible Only",
                  "Only export visible objects. Invisible parents of exported objects are "
                  "exported as empty transforms");
  RNA_def_enum(ot->srna,
               "evaluation_mode",
               fbx_evaluation_mode,
               DAG_EVAL_VIEWPORT,
               "Evaluation",
               "Determines visibility of objects, modifier settings, and other areas where there "
               "are different settings for viewport and rendering");
  PropertyRNA *axis_prop = RNA_def_enum(
      ot->srna, "forward_axis", io_transform_axis, IO_AXIS_Y, "Forward Axis", "");
  RNA_def_property_update_runtime(axis_prop, io_ui_forward_axis_update);
  axis_prop = RNA_def_enum(ot->srna, "up_axis", io_transform_axis, IO_AXIS_Z, "Up Axis", "");
  RNA_def_property_update_runtime(axis_prop, io_ui_up_axis_update);
  RNA_def_float(
      ot->srna,
      "global_scale",
      1.0f,
      0.0001f,
      10000.0f,
      "Scale",
      "Value by which to enlarge or shrink the objects with respect to the world's origin",
      0.0001f,
      10000.0f);
  RNA_def_enum(ot->srna,
               "convert_scene_units",
               fbx_scene_units,
               int(eFBXSceneUnits::Centimeters),
               "Units",
               "Length unit of the exported file. Lengths are converted into it, taking the "
               "scene Unit Scale into account");
  RNA_def_boolean(ot->srna,
                  "bake_axis_conversion",
                  false,
                  "Bake Axis Conversion",
                  "Bake the axis conversion and scale into object transforms and data, instead of "
                  "applying them to the root objects");
  RNA_def_enum(ot->srna,
               "export_colors",
               fbx_vertex_colors_mode,
               int(eFBXVertexColorMode::sRGB),
               "Vertex Colors",
               "Export vertex color attributes");

  RNA_def_enum(ot->srna,
               "smoothing",
               fbx_smoothing_mode,
               int(eFBXSmoothingMode::Normals),
               "Smoothing",
               "Smoothing data to export in addition to normals");
  RNA_def_boolean(
      ot->srna, "apply_modifiers", true, "Apply Modifiers", "Apply modifiers to exported meshes");
  RNA_def_boolean(
      ot->srna,
      "export_subdivision",
      false,
      "Subdivision Surface",
      "Export the last Catmull-Clark Subdivision Surface modifier as FBX subdivision levels");
  RNA_def_boolean(ot->srna,
                  "export_loose_edges",
                  false,
                  "Loose Edges",
                  "Export edges that are not part of any face");
  RNA_def_boolean(
      ot->srna, "triangulate_meshes", false, "Triangulate Faces", "Export all faces as triangles");
  RNA_def_boolean(ot->srna,
                  "only_deform_bones",
                  false,
                  "Only Deform Bones",
                  "Only export deforming bones, and non-deforming bones that have deforming "
                  "children");
  RNA_def_boolean(
      ot->srna,
      "add_leaf_bones",
      true,
      "Add Leaf Bones",
      "Add a bone at the end of each bone chain to specify the length of the last bone "
      "(use this when you intend to edit the armature from exported data)");
  RNA_def_boolean(ot->srna,
                  "export_tangents",
                  false,
                  "Tangent Space",
                  "Export tangents and binormals for each UV map");
  RNA_def_boolean(
      ot->srna, "export_animation", true, "Animation", "Export baked keyframe animation");
  RNA_def_enum(ot->srna,
               "animation_mode",
               fbx_animation_mode,
               int(eFBXAnimationMode::Actions),
               "Mode",
               "How animation is grouped into FBX takes");
  RNA_def_boolean(ot->srna,
                  "animation_slide_to_zero",
                  true,
                  "Start at Zero",
                  "Start each Action take at time zero instead of at the Action's first frame");
  RNA_def_float(ot->srna,
                "animation_frame_step",
                1.0f,
                0.01f,
                100.0f,
                "Sampling Rate",
                "How often to evaluate animated values (in frames)",
                0.1f,
                10.0f);

  prop = RNA_def_string(ot->srna, "filter_glob", "*.fbx", 0, "Extension Filter", "");
  RNA_def_property_flag(prop, PROP_HIDDEN);
  prop = RNA_def_string(ot->srna, "collection", nullptr, MAX_ID_NAME - 2, "Collection", nullptr);
  RNA_def_property_flag(prop, PROP_HIDDEN);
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
