/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Native reference tee drafting and inspection. The contract on the front object stores
 * input dimensions and stable semantic UIDs, never copies of the measured rule results.
 */

#include <algorithm>
#include <climits>
#include <cmath>
#include <limits>
#include <memory>
#include <sstream>
#include <utility>

#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_serialize.hh"
#include "BLI_string.hh"

#include "BKE_collection.hh"
#include "BKE_context.hh"
#include "BKE_garment.hh"
#include "BKE_garment_tee.hh"
#include "BKE_idprop.hh"
#include "BKE_layer.hh"
#include "BKE_lib_id.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"
#include "BKE_sketch.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"

#include "ED_object.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "UI_interface.hh"
#include "UI_interface_layout.hh"
#include "UI_resources.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

namespace ser = io::serialize;

static constexpr char TEE_CONTRACT[] = "garment_tee_contract";
static constexpr char TEE_ROOT[] = "garment_tee_root";
static constexpr char TEE_REPORT[] = "garment_tee_report";
static constexpr char TEE_SHOW_ALL[] = "garment_tee_show_all";

static void tee_store_json(ID *id, const char *key, const ser::DictionaryValue &dict)
{
  std::ostringstream text;
  ser::JsonFormatter().serialize(text, dict);
  IDP_ReplaceInGroup(IDP_EnsureProperties(id), bke::idprop::create(key, text.str()).release());
}

static std::unique_ptr<ser::Value> tee_read_json(const ID *id, const char *key)
{
  if (id == nullptr || id->properties == nullptr) {
    return nullptr;
  }
  const IDProperty *p = IDP_GetPropertyTypeFromGroup(id->properties, key, IDP_STRING);
  if (p == nullptr) {
    return nullptr;
  }
  std::istringstream text(IDP_string_get(p));
  return ser::JsonFormatter().deserialize(text);
}

static void tee_store_contract(Object *front,
                               const GarmentTeeSpec &spec,
                               const GarmentTeeRefs &refs)
{
  ser::DictionaryValue dict;
  dict.append_int("version", 1);
  auto parameters = dict.append_dict("parameters_mm");
  for (const auto &p : BKE_garment_tee_parameters()) {
    parameters->append_double(p.identifier, spec.*p.value);
  }
  auto ids = dict.append_array("semantic_ids");
  for (int id : refs.pieces) {
    ids->append_int(id);
  }
  for (const auto &body : refs.body) {
    for (int uid : body) {
      ids->append_int(uid);
    }
  }
  for (int uid : refs.sleeve) {
    ids->append_int(uid);
  }
  tee_store_json(&front->id, TEE_CONTRACT, dict);
}

/** Prefer the selected/picked tee, otherwise the first generated tee in this document. */
bool garment_tee_contract(const bContext *C, GarmentTeeSpec &r_spec, GarmentTeeRefs &r_refs)
{
  const Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    return false;
  }
  const GarmentDocument *doc = scene->garment;
  const Object *active = CTX_data_active_object(C);
  int root = active != nullptr ? garment_id_int(&active->id, TEE_ROOT, 0) : 0;
  const int picked = garment_id_int(&scene->id, GARMENT_PICK_PIECE_PROP, 0);
  if (root == 0) {
    for (const GarmentPiece &piece : doc->pieces) {
      if (piece.id == picked && piece.sketch_object != nullptr) {
        root = garment_id_int(&piece.sketch_object->id, TEE_ROOT, 0);
      }
    }
  }
  for (const GarmentPiece &piece : doc->pieces) {
    if (piece.sketch_object == nullptr || (root != 0 && piece.id != root)) {
      continue;
    }
    auto value = tee_read_json(&piece.sketch_object->id, TEE_CONTRACT);
    const auto *dict = value ? value->as_dictionary_value() : nullptr;
    if (dict == nullptr || dict->lookup_int("version").value_or(0) != 1) {
      continue;
    }
    const auto *params = dict->lookup_dict("parameters_mm");
    const auto *ids = dict->lookup_array("semantic_ids");
    if (params == nullptr || ids == nullptr || ids->elements().size() != 21) {
      return false;
    }
    for (const auto &p : BKE_garment_tee_parameters()) {
      r_spec.*p.value =
          params->lookup_double(p.identifier).value_or(std::numeric_limits<double>::quiet_NaN());
    }
    char message[256];
    if (!BKE_garment_tee_spec_validate(r_spec, message, sizeof(message))) {
      return false;
    }
    int index = 0;
    auto get = [&]() {
      const auto *v = ids->elements()[index++]->as_int_value();
      return v != nullptr && v->value() > 0 && v->value() <= INT_MAX ? int(v->value()) : 0;
    };
    for (int &id : r_refs.pieces) {
      id = get();
    }
    for (auto &body : r_refs.body) {
      for (int &uid : body) {
        uid = get();
      }
    }
    for (int &uid : r_refs.sleeve) {
      uid = get();
    }
    return r_refs.pieces[0] == piece.id;
  }
  return false;
}

/** Copy declared girths; missing human/draft measurements must be entered in the dialog. */
static bool tee_avatar_inputs(bContext *C, wmOperator *op)
{
  if (!RNA_boolean_get(op->ptr, "use_avatar_measurements")) {
    return true;
  }
  const Object *avatar = CTX_data_scene(C)->garment->avatar_object;
  if (avatar == nullptr) {
    BKE_report(
        op->reports, RPT_ERROR, "Set an avatar first, or enter tee measurements explicitly");
    return false;
  }
  for (const auto &[property, target] :
       {std::pair("bust", "girth_bust_target"), std::pair("neck", "girth_neck_target")})
  {
    if (RNA_struct_property_is_set(op->ptr, property)) {
      continue;
    }
    const double value = garment_id_double(&avatar->id, target, 0.0);
    if (!std::isfinite(value) || value <= 0) {
      if (STREQ(property, "neck")) {
        RNA_float_set(op->ptr, property, 0.0f);
        continue;
      }
      BKE_report(op->reports,
                 RPT_ERROR,
                 "Avatar has no declared bust target; enter tee measurements explicitly");
      return false;
    }
    const auto parameters = BKE_garment_tee_parameters();
    const auto p = std::find_if(parameters.begin(), parameters.end(), [&](const auto &p) {
      return STREQ(p.identifier, property);
    });
    if (p == parameters.end() || value < p->min || value > p->max) {
      BKE_reportf(op->reports, RPT_ERROR, "Avatar %s is outside the tee input range", property);
      return false;
    }
    RNA_float_set(op->ptr, property, float(value));
  }
  for (const char *property : {"back_width", "armscye_depth"}) {
    if (!RNA_struct_property_is_set(op->ptr, property)) {
      RNA_float_set(op->ptr, property, 0.0f);
    }
  }
  return true;
}

static wmOperatorStatus garment_tee_create_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  Main *bmain = CTX_data_main(C);
  GarmentDocument *doc = scene->garment;
  if (doc->board_object == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Lay out the garment workspace first");
    return OPERATOR_CANCELLED;
  }
  if (!tee_avatar_inputs(C, op)) {
    return OPERATOR_CANCELLED;
  }
  GarmentTeeSpec spec;
  for (const auto &p : BKE_garment_tee_parameters()) {
    spec.*p.value = RNA_float_get(op->ptr, p.identifier);
  }
  char message[256] = {};
  GarmentTeeRefs refs;
  GarmentDocument *draft = BKE_garment_tee_create(spec, refs, message, sizeof(message));
  if (draft == nullptr) {
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  }
  /* Existing tee groups get a separate row. Board transforms do not change draft coordinates. */
  int groups = 0;
  double row_height = spec.length_mm;
  for (const GarmentPiece &piece : doc->pieces) {
    if (piece.sketch_object != nullptr &&
        garment_id_int(&piece.sketch_object->id, TEE_ROOT, 0) == piece.id)
    {
      groups++;
      auto value = tee_read_json(&piece.sketch_object->id, TEE_CONTRACT);
      const auto *contract = value ? value->as_dictionary_value() : nullptr;
      const auto *parameters = contract ? contract->lookup_dict("parameters_mm") : nullptr;
      if (parameters != nullptr) {
        row_height = std::max(row_height, parameters->lookup_double("length").value_or(0));
      }
    }
  }
  GarmentBoardZones zones;
  garment_board_zones_get(doc->board_object, zones);
  Vector<Object *> objects;
  const char *error = nullptr;
  double x = 60;
  int i = 0;
  for (const GarmentPiece &piece : draft->pieces) {
    const Sketch *sketch = BKE_garment_import_sketch(draft, i);
    double2 low(1.0e30), high(-1.0e30);
    for (const GarmentGeometryRef &ref : piece.refs) {
      for (int k = 0; k <= 64; k++) {
        double2 p;
        if (BKE_garment_net_point(sketch, ref.entity_uid, double(k) / 64, &p.x, &p.y)) {
          if (i == 3) {
            p.x = -p.x;
          }
          low = math::min(low, p);
          high = math::max(high, p);
        }
      }
    }
    double2 location(x - low.x, 60 + groups * (row_height + 100) - low.y);
    for (const auto &zone : zones.zones) {
      if (zone.part == piece.body_part) {
        location += double2(zone.min.x + 60 - x, zone.min.y);
        break;
      }
    }
    Object *object = nullptr;
    if (i == 3) {
      object = BKE_object_duplicate(bmain, objects[2], eDupli_ID_Flags(0), 0);
      if (object != nullptr) {
        BKE_id_rename(*bmain, object->id, "Sleeve.R");
        BKE_collection_object_add_from(bmain, scene, objects[2], object);
        object->scale[0] = -objects[2]->scale[0];
        object->loc[0] = float(location.x);
        object->loc[1] = float(location.y);
      }
    }
    else {
      object = garment_piece_object_new(
          C, doc->board_object, piece.name, sketch, location, &error);
    }
    if (object == nullptr) {
      break;
    }
    objects.append(object);
    x += high.x - low.x + 80;
    i++;
  }
  bool ok = objects.size() == 4;
  if (ok) {
    ok = BKE_garment_tee_merge(doc, draft, objects, refs, message, sizeof(message));
  }
  else {
    STRNCPY(message, error != nullptr ? error : "Could not create the tee sketch objects");
  }
  BKE_garment_document_free(draft);
  if (!ok) {
    for (Object *object : objects) {
      ed::object::base_free_and_unlink(bmain, scene, object);
    }
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  }
  for (Object *object : objects) {
    garment_id_int_set(&object->id, TEE_ROOT, refs.pieces[0]);
    DEG_id_tag_update(&object->id, ID_RECALC_TRANSFORM | ID_RECALC_GEOMETRY);
  }
  tee_store_contract(objects[0], spec, refs);
  DEG_relations_tag_update(bmain);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  ed::object::base_deselect_all(*bmain, scene, view_layer, nullptr, ed::object::BA_DESELECT);
  if (Base *base = BKE_view_layer_base_find(view_layer, objects[0])) {
    ed::object::base_select(base, ed::object::BA_SELECT);
    ed::object::base_activate(C, base);
  }
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, nullptr);
  BKE_report(op->reports, RPT_INFO, "Tee created: 4 pieces, 8 seams, 16 notches; 2D rules passed");
  return OPERATOR_FINISHED;
}

static wmOperatorStatus garment_tee_create_invoke(bContext *C, wmOperator *op, const wmEvent *)
{
  if (!tee_avatar_inputs(C, op)) {
    return OPERATOR_CANCELLED;
  }
  return WM_operator_props_dialog_popup(C, op, 460, "T 恤原型 · Aldrich 12 号参考", "生成");
}

static void garment_tee_create_draw(bContext *, wmOperator *op)
{
  ui::Layout &col = op->layout->column(false);
  col.label("人体与制版尺寸分别填写，单位 mm", ICON_NONE);
  if (RNA_boolean_get(op->ptr, "use_avatar_measurements")) {
    col.label("已带入人模已知围度；零值尺寸请填写实测／制版值", ICON_NONE);
  }
  char dimensions[160];
  SNPRINTF(dimensions,
           "胸围 %.1f + 松量 %.1f = 成衣胸围 %.1f mm",
           RNA_float_get(op->ptr, "bust"),
           RNA_float_get(op->ptr, "chest_ease"),
           RNA_float_get(op->ptr, "bust") + RNA_float_get(op->ptr, "chest_ease"));
  col.label(dimensions, ICON_NONE);
  for (const auto &p : BKE_garment_tee_parameters()) {
    col.prop(op->ptr, p.identifier, UI_ITEM_NONE, p.label, ICON_NONE);
  }
}

void GARMENT_OT_tee_create(wmOperatorType *ot)
{
  ot->name = "T 恤原型";
  ot->idname = "GARMENT_OT_tee_create";
  ot->description = "Draft a jersey tee with explicit measurements, ease, seams and notches";
  ot->exec = garment_tee_create_exec;
  ot->invoke = garment_tee_create_invoke;
  ot->ui = garment_tee_create_draw;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  PropertyRNA *source = RNA_def_boolean(ot->srna,
                                        "use_avatar_measurements",
                                        false,
                                        "带入人模围度",
                                        "Prefill declared avatar girths; enter missing neck, back "
                                        "width and armscye depth explicitly");
  RNA_def_property_flag(source, PROP_HIDDEN | PROP_SKIP_SAVE);
  const GarmentTeeSpec defaults;
  for (const auto &p : BKE_garment_tee_parameters()) {
    const float minimum = ELEM(std::string(p.identifier), "neck", "back_width", "armscye_depth") ?
                              0.0f :
                              float(p.min);
    RNA_def_float(ot->srna,
                  p.identifier,
                  float(defaults.*p.value),
                  minimum,
                  float(p.max),
                  p.label,
                  "Explicit drafting input in millimetres",
                  float(p.min),
                  float(p.max));
  }
}

static wmOperatorStatus garment_tee_check_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  GarmentTeeSpec spec;
  GarmentTeeRefs refs;
  if (!garment_tee_contract(C, spec, refs)) {
    BKE_report(
        op->reports, RPT_ERROR, "Select a generated tee with its original drafting contract");
    return OPERATOR_CANCELLED;
  }
  Vector<GarmentSketchHold> held;
  garment_bind_sketches(scene->garment, held);
  Vector<GarmentTeeRule> rules;
  const bool passed = BKE_garment_tee_check(scene->garment, spec, refs, rules);
  garment_unbind_sketches(scene->garment, held);
  ser::DictionaryValue report;
  report.append_int("document_revision", scene->garment->revision);
  report.append_int("front_piece_id", refs.pieces[0]);
  report.append_bool("passed", passed);
  report.append_str("scope", "2D pattern rules; simulation acceptance is separate");
  auto rows = report.append_array("rules");
  int failed = 0;
  for (const auto &rule : rules) {
    auto row = rows->append_dict();
    row->append_int("number", rule.number);
    row->append_str("label", rule.label);
    row->append_str("unit", rule.unit);
    row->append_int("piece_id", rule.piece_id);
    row->append_int("entity_uid", rule.entity_uid);
    row->append_int("seam_id", rule.seam_id);
    row->append_str("severity", rule.passed ? "INFO" : "ERROR");
    if (std::isfinite(rule.value)) {
      row->append_double("value", rule.value);
    }
    row->append_double("lower", rule.lower);
    row->append_double("upper", rule.upper);
    row->append_bool("passed", rule.passed);
    failed += !rule.passed;
  }
  tee_store_json(&scene->id, TEE_REPORT, report);
  garment_id_int_set(&scene->id, TEE_SHOW_ALL, RNA_boolean_get(op->ptr, "show_all"));
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  BKE_reportf(op->reports,
              passed ? RPT_INFO : RPT_WARNING,
              "Tee 2D rules: %d / %d passed; %d errors",
              int(rules.size()) - failed,
              int(rules.size()),
              failed);
  return OPERATOR_FINISHED;
}

void GARMENT_OT_tee_check(wmOperatorType *ot)
{
  ot->name = "T 恤规则检查";
  ot->idname = "GARMENT_OT_tee_check";
  ot->description = "Measure the current tee sketches and validate their sewing graph";
  ot->exec = garment_tee_check_exec;
  ot->poll = garment_has_document_poll;
  RNA_def_boolean(
      ot->srna, "show_all", false, "全部规则", "Show passing rules as well as failures");
}

/** Called with the current sketches bound. No stored success is reused after edits. */
void garment_tee_panel(const bContext *C, ui::Layout &layout)
{
  GarmentTeeSpec spec;
  GarmentTeeRefs refs;
  if (!garment_tee_contract(C, spec, refs)) {
    return;
  }
  const Scene *scene = CTX_data_scene(C);
  Vector<GarmentTeeRule> rules;
  const bool ok = BKE_garment_tee_check(scene->garment, spec, refs, rules);
  const bool all = garment_id_int(&scene->id, TEE_SHOW_ALL, 0) != 0;
  ui::Layout &col = layout.box().column(false);
  col.label(ok ? "T 恤二维规则通过" : "T 恤二维规则有错误", ok ? ICON_CHECKMARK : ICON_ERROR);
  col.label("当前草图实测 · 不代表仿真通过", ICON_NONE);
  PointerRNA toggle = col.op("GARMENT_OT_tee_check", all ? "只看问题" : "全部规则", ICON_NONE);
  RNA_boolean_set(&toggle, "show_all", !all);
  for (const auto &rule : rules) {
    if (!all && rule.passed) {
      continue;
    }
    char line[256];
    SNPRINTF(line,
             "%d · %s · %s",
             rule.number,
             garment_piece_label(scene->garment, rule.piece_id),
             rule.label.c_str());
    if (rule.entity_uid > 0) {
      PointerRNA pick = col.op(
          "GARMENT_OT_board_pick", line, rule.passed ? ICON_CHECKMARK : ICON_ERROR);
      RNA_int_set(&pick, "piece_id", rule.piece_id);
      RNA_int_set(&pick, "entity_uid", rule.entity_uid);
    }
    else {
      col.label(line, rule.passed ? ICON_CHECKMARK : ICON_ERROR);
    }
    SNPRINTF(
        line, "%.4g %s   [%.4g, %.4g]", rule.value, rule.unit.c_str(), rule.lower, rule.upper);
    col.label(line, ICON_NONE);
  }
}

}  // namespace blender
