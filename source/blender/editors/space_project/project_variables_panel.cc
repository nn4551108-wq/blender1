/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup spuserpref
 */

#include <fmt/format.h>

#include "BKE_path_templates.hh"
#include "RNA_access.hh"
#include "RNA_prototypes.hh"

#include "BKE_blender_project.hh"
#include "BKE_context.hh"
#include "BKE_screen.hh"

#include "BLI_listbase.hh"
#include "BLI_string.hh"
#include "BLI_string_utf8.hh"

#include "BLT_translation.hh"

#include "UI_interface_c.hh"
#include "UI_interface_layout.hh"
#include "UI_tree_view.hh"

namespace blender {

enum class ProjectVariablesListItemKind {
  BUILT_IN_PROJECT_NAME,
  BUILT_IN_PROJECT_ROOT,
  CUSTOM,
};

#define PROJECT_NAME_VAR_DESCRIPTION "The project's name."
#define PROJECT_ROOT_VAR_DESCRIPTION "Filepath to the project's root directory."

struct ProjectVariablesListItem : public ui::AbstractTreeViewItem {
  /** Index in the UI list. */
  int ui_list_index;

  /** The project the variable belongs to. */
  bke::BlenderProject *project;

  ProjectVariablesListItemKind kind;

  /** Index into the `bke::BlenderProject.variables` list.
   *
   * Only used when `kind` is `ProjectVariablesListItemKind::CUSTOM`.
   */
  int variable_index = -1;

  ProjectVariablesListItem(int ui_list_index,
                           bke::BlenderProject *project,
                           ProjectVariablesListItemKind kind,
                           int variable_index)
      : ui_list_index(ui_list_index), project(project), kind(kind), variable_index(variable_index)
  {
    switch (kind) {
      case ProjectVariablesListItemKind::BUILT_IN_PROJECT_NAME: {
        /* The ":built_in" at the end is to avoid collisions with the labels
         * from custom variables, which use their name as the label. Variable
         * names can't contain ":", so this guarantees non-colliding labels. */
        this->label_ = "project_name:built_in";
        break;
      }

      case ProjectVariablesListItemKind::BUILT_IN_PROJECT_ROOT: {
        /* The ":built_in" at the end is for the reasons described above. */
        this->label_ = "project_root:built_in";
        break;
      }

      case ProjectVariablesListItemKind::CUSTOM: {
        this->label_ = project->variables[variable_index]->name_get();
        break;
      }
    }
  }

  /**
   * Return the value of the custom variable as a string.
   *
   * Only for `ProjectVariablesListItemKind::CUSTOM` variables, not built-ins.
   */
  std::string custom_var_value_string()
  {
    BLI_assert(this->kind == ProjectVariablesListItemKind::CUSTOM);

    const bke::ProjectVariable &var = *this->project->variables[this->variable_index];

    switch (var.type_get()) {
      case bke::ProjectVariableType::STRING:
        return var.value_string_get();
      case bke::ProjectVariableType::INT:
        return fmt::format("{}", var.value_int_get());
      case bke::ProjectVariableType::FLOAT:
        return fmt::format("{}", var.value_float_get());
    }

    BLI_assert_unreachable();
    return "";
  }

  void build_row(ui::Layout &row) override
  {
    ui::Layout &left = row.row(true);
    ui::Layout &right = row.row(true);
    right.alignment_set(ui::LayoutAlign::Right);
    right.enabled_set(false);

    switch (this->kind) {
      case ProjectVariablesListItemKind::BUILT_IN_PROJECT_NAME: {
        left.enabled_set(false);
        left.label("project_name", ICON_NONE);
        right.label(this->project->get_name(), ICON_NONE);
        break;
      }

      case ProjectVariablesListItemKind::BUILT_IN_PROJECT_ROOT: {
        left.enabled_set(false);
        left.label("project_root", ICON_NONE);
        right.label(this->project->get_root_path(), ICON_NONE);
        break;
      }

      case ProjectVariablesListItemKind::CUSTOM: {
        left.label(this->project->variables[this->variable_index]->name_get(), ICON_NONE);
        right.label(this->custom_var_value_string(), ICON_NONE);
        break;
      }
    }

    /* Tooltip. */
    ui::Button *item_but = reinterpret_cast<ui::Button *>(this->view_item_button());
    BLI_assert(item_but != nullptr);
    ui::button_func_tooltip_custom_set(
        item_but,
        [](bContext & /*C*/, ui::TooltipData &tip, ui::Button * /*but*/, void *argN) {
          const ProjectVariablesListItem *var_item = static_cast<const ProjectVariablesListItem *>(
              argN);

          std::string name_tip;
          std::string description_tip;
          switch (var_item->kind) {
            case ProjectVariablesListItemKind::BUILT_IN_PROJECT_NAME: {
              name_tip = TIP_("Name: ") + StringRef("project_name");
              description_tip = TIP_(PROJECT_NAME_VAR_DESCRIPTION);
              break;
            }

            case ProjectVariablesListItemKind::BUILT_IN_PROJECT_ROOT: {
              name_tip = TIP_("Name: ") + StringRef("project_root");
              description_tip = TIP_(PROJECT_ROOT_VAR_DESCRIPTION);
              break;
            }

            case ProjectVariablesListItemKind::CUSTOM: {
              name_tip = TIP_("Name: ") +
                         var_item->project->variables[var_item->variable_index]->name_get();
              description_tip =
                  var_item->project->variables[var_item->variable_index]->description_get();
              break;
            }
          }

          tooltip_text_field_add(tip,
                                 name_tip,
                                 "",
                                 ui::TooltipStyle::TIP_STYLE_NORMAL,
                                 ui::TooltipColorID::TIP_LC_MAIN,
                                 false);
          if (description_tip.size() > 0) {
            tooltip_text_field_add(tip,
                                   description_tip,
                                   "",
                                   ui::TooltipStyle::TIP_STYLE_NORMAL,
                                   ui::TooltipColorID::TIP_LC_NORMAL,
                                   true);
          }
        },
        this,
        nullptr);
  }

  void on_activate(bContext &C) override
  {
    /* We can't use `BKE_blender_project_write_callback()` here,
     * which is normally what should be used, because there are other project
     * locks taken in the RNA code that's called below. */
    bke::BlenderProject *project = BKE_blender_project_get(CTX_data_main(&C));
    if (project == nullptr) {
      return;
    }

    PointerRNA project_ptr = RNA_pointer_create_discrete(nullptr, RNA_BlenderProject, project);
    PropertyRNA *prop = RNA_struct_find_property(&project_ptr, "active_variable_ui_index");

    RNA_property_int_set(&project_ptr, prop, this->ui_list_index);
    RNA_property_update(&C, &project_ptr, prop);
  }

  std::optional<bool> should_be_active() const override
  {
    return this->project->active_variable_ui_index == this->ui_list_index;
  }

  bool supports_renaming() const override
  {
    return this->kind == ProjectVariablesListItemKind::CUSTOM;
  }

  bool rename(const bContext &C, StringRefNull new_name) override
  {
    BLI_assert(this->kind == ProjectVariablesListItemKind::CUSTOM);

    PointerRNA var_rna_ptr = this->rna_pointer_for_custom_variable();
    PropertyRNA *prop = RNA_struct_find_property(&var_rna_ptr, "name");

    RNA_property_string_set(&var_rna_ptr, prop, new_name.c_str());
    RNA_property_update(&const_cast<bContext &>(C), &var_rna_ptr, prop);

    return true;
  }

  StringRef get_rename_string() const override
  {
    /* We also provide "rename" strings for the built-ins here because this
     * isn't just used for renaming, but also for filtering. */
    switch (kind) {
      case ProjectVariablesListItemKind::BUILT_IN_PROJECT_NAME:
        return "project_name";
      case ProjectVariablesListItemKind::BUILT_IN_PROJECT_ROOT:
        return "project_root";
      case ProjectVariablesListItemKind::CUSTOM:
        return this->project->variables[variable_index]->name_get();
    }

    BLI_assert_unreachable();
    return "";
  }

  PointerRNA rna_pointer_for_custom_variable()
  {
    BLI_assert(this->kind == ProjectVariablesListItemKind::CUSTOM);

    PointerRNA project_ptr = RNA_pointer_create_discrete(nullptr, RNA_BlenderProject, project);
    PointerRNA variable_ptr = RNA_pointer_create_with_parent(
        project_ptr, RNA_ProjectVariable, this->project->variables[this->variable_index].get());

    return variable_ptr;
  }
};

struct ProjectVariablesList : ui::AbstractTreeView {
  bke::BlenderProject *project;

  ProjectVariablesList(bke::BlenderProject &project) : project(&project) {}

  void build_tree() override
  {
    int ui_list_index = 0;

    /* Add built-in project variables to the top of the list. */
    this->add_tree_item<ProjectVariablesListItem>(
        ui_list_index++, this->project, ProjectVariablesListItemKind::BUILT_IN_PROJECT_NAME, -1);
    this->add_tree_item<ProjectVariablesListItem>(
        ui_list_index++, this->project, ProjectVariablesListItemKind::BUILT_IN_PROJECT_ROOT, -1);

    for (int var_index = 0; var_index < this->project->variables.size(); var_index++) {
      this->add_tree_item<ProjectVariablesListItem>(
          ui_list_index++, this->project, ProjectVariablesListItemKind::CUSTOM, var_index);
    }

    this->is_flat_ = true;
  }
};

/* NOTE: the visual layout of this should be kept in sync with `custom_variable_details_draw()`
 * below. */
static void built_in_variable_details_draw(ui::Layout &details_column,
                                           PointerRNA *value_field_owner_ptr,
                                           const char *value_field_name,
                                           const char *fake_type_label,
                                           const char *fake_subtype_label,
                                           const char *name,
                                           const char *description)
{
  auto enum_row_draw = [&](StringRef label, StringRef value) {
    ui::Layout &row = details_column.row(true);
    ui::Layout *decorate_column = ui::uiItemL_respect_property_split(&row, label, ICON_NONE);

    ui::uiDefBut(row.block(),
                 ui::ButtonType::Menu,
                 value,
                 0,
                 0,
                 UI_UNIT_X * 10,
                 UI_UNIT_Y,
                 nullptr,
                 0,
                 0,
                 std::nullopt);

    /* Create the same right "margin" as the real property fields in the
     * custom variable details. */
    if (decorate_column != nullptr) {
      decorate_column->label(nullptr, ICON_BLANK1);
    }
  };

  auto text_row_draw = [&](StringRef label, StringRefNull value) {
    ui::Layout &row = details_column.row(true);
    ui::Layout *decorate_column = ui::uiItemL_respect_property_split(&row, label, ICON_NONE);

    ui::uiDefBut(row.block(),
                 ui::ButtonType::Text,
                 "",
                 0,
                 0,
                 UI_UNIT_X * 10,
                 UI_UNIT_Y,
                 /* NOTE: This is supposed to be a pointer to mutable data, but this
                  * button is *always* disabled/read-only, so this should(?) be fine. */
                 static_cast<void *>(const_cast<char *>(value.data())),
                 0,
                 value.size() + 1,
                 std::nullopt);

    /* Create the same right "margin" as the real property fields in the
     * custom variable details. */
    if (decorate_column != nullptr) {
      decorate_column->label(nullptr, ICON_BLANK1);
    }
  };

  details_column.enabled_set(false);

  enum_row_draw(IFACE_("Type"), fake_type_label);
  enum_row_draw(IFACE_("Subtype"), fake_subtype_label);
  text_row_draw(IFACE_("Name"), name);
  details_column.prop(
      value_field_owner_ptr, value_field_name, UI_ITEM_NONE, IFACE_("Value"), ICON_NONE);
  text_row_draw(IFACE_("Description"), description);
}

/* NOTE: the visual details_column of this should be kept in sync with
 * `built_in_variable_details_draw()` above. */
static void custom_variable_details_draw(ui::Layout &details_column,
                                         bke::ProjectVariable &variable,
                                         PointerRNA &variable_ptr)
{

  details_column.prop(&variable_ptr, "type", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  if (variable.type_get() == bke::ProjectVariableType::STRING) {
    details_column.prop(&variable_ptr, "subtype", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
  details_column.prop(&variable_ptr, "name", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  details_column.prop(&variable_ptr, "value", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  details_column.prop(&variable_ptr, "description", UI_ITEM_NONE, std::nullopt, ICON_NONE);
}

static void project_variables_panel_draw(const bContext *C, Panel *panel)
{
  /* We unfortunately can't use `BKE_blender_project_write_callback()` here,
   * which is normally what should be used, because there are other project
   * locks that are made in the RNA code that's called by this. */
  bke::BlenderProject *project = BKE_blender_project_get(CTX_data_main(C));
  if (project == nullptr) {
    return;
  }

  ui::Layout &layout = *panel->layout;

  /* Variable list. */
  ui::Layout &row = layout.row(false);
  ui::Block *block = row.block();
  ui::AbstractTreeView *tree_view = ui::block_add_view(
      *block, "Project Variables", std::make_unique<ProjectVariablesList>(*project));
  tree_view->set_default_rows(5);
  ui::TreeViewBuilder::build_tree_view(*C, *tree_view, row);

  /* Add/remove/move buttons. */
  ui::Layout &col = row.column(true);
  col.menu("PROJECT_MT_variable_add", "", ICON_ADD);
  col.op("project.variable_remove", "", ICON_REMOVE);
  col.separator();
  PointerRNA props = col.op("project.variable_move", "", ICON_TRIA_UP);
  RNA_enum_set(&props, "direction", 0 /* DirectionType::UP */);
  props = col.op("project.variable_move", "", ICON_TRIA_DOWN);
  RNA_enum_set(&props, "direction", 1 /* DirectionType::DOWN */);

  const int active_variable_index = project->active_variable_real_index();
  if (active_variable_index >= project->variables.size()) {
    /* Invalid selection. */
    return;
  }

  /* Active variable details. */
  ui::Layout &details_column = layout.column(false);
  details_column.use_property_split_set(true);
  details_column.alignment_set(ui::LayoutAlign::Left);
  details_column.separator();

  if (active_variable_index < 0) {
    /* Built-in variable, so we have to fake its properties. */
    ui::Layout &row = details_column.row(true);
    ui::uiItemL_respect_property_split(&row, "", ICON_NONE);
    row.label(IFACE_("Built-in variable"), ICON_STATUS_INFO);
    details_column.separator();

    ui::Layout &details_subcolumn = details_column.column(false);
    PointerRNA project_ptr = RNA_pointer_create_discrete(nullptr, RNA_BlenderProject, project);
    switch (active_variable_index) {
      case -2: {
        /* Project name. */
        built_in_variable_details_draw(details_subcolumn,
                                       &project_ptr,
                                       "name",
                                       IFACE_("String"),
                                       IFACE_("None"),
                                       "project_name",
                                       TIP_(PROJECT_NAME_VAR_DESCRIPTION));
        break;
      }
      case -1: {
        /* Project root. */
        built_in_variable_details_draw(details_subcolumn,
                                       &project_ptr,
                                       "root_path",
                                       IFACE_("String"),
                                       IFACE_("Filepath"),
                                       "project_root",
                                       TIP_(PROJECT_ROOT_VAR_DESCRIPTION));
        break;
      }
      default:
        BLI_assert_unreachable();
        break;
    }
  }
  else {
    bke::ProjectVariable *variable = project->variables[active_variable_index].get();
    PointerRNA project_ptr = RNA_pointer_create_discrete(nullptr, RNA_BlenderProject, project);
    PointerRNA variable_ptr = RNA_pointer_create_with_parent(
        project_ptr, RNA_ProjectVariable, variable);

    if (bke::path_templates::built_in_variable_names().contains(variable->name_get())) {
      ui::Layout &row = details_column.row(true);
      row.alignment_set(ui::LayoutAlign::Center);
      row.label(RPT_("This variable's name conflicts with a built-in variable. Consider using "
                     "a unique name."),
                ICON_STATUS_WARNING);
      details_column.separator();
    }
    custom_variable_details_draw(details_column, *variable, variable_ptr);
  }
}

void project_variables_panel_register(ARegionType &region_type)
{
  PanelType *panel_type = MEM_new_zeroed<PanelType>(__func__);
  STRNCPY_UTF8(panel_type->idname, "PROJECT_PT_variables");
  STRNCPY_UTF8(panel_type->label, N_("Variables"));
  STRNCPY_UTF8(panel_type->category, N_("Variables"));
  STRNCPY_UTF8(panel_type->translation_context, BLT_I18NCONTEXT_DEFAULT_BPYRNA);
  STRNCPY(panel_type->context, "project");
  panel_type->space_type = SPACE_PROJECT;
  panel_type->region_type = RGN_TYPE_WINDOW;
  panel_type->draw = project_variables_panel_draw;
  panel_type->order = 10; /* Make sure the category are put after the other base categories. */
  BLI_addtail(&region_type.paneltypes, panel_type);
}

}  // namespace blender
