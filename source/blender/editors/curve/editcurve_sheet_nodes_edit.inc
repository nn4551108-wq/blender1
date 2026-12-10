/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Working on a body its node tree makes (GN6 of memo/geometry_nodes_port_plan.md):
 * - mapped sheet operators append a private downstream node; other operators refuse to edit
 *   the object's own data when the tree makes the body from another input;
 * - faces and edges picked on the evaluated body go into the storage of a sheet node, by their
 *   tags, as a history step keeps them;
 * - a rollback mutes the sheet nodes after one, as the history's rollback bar stops the replay.
 * Part of editcurve_sheet.cc; included before the operators that call #sheet_active.
 */

/** Whether `tree` (or a group in it) has a node that makes or changes a sheet body. */
static bool sheet_tree_makes_body(const bNodeTree &tree,
                                  Set<const bNodeTree *> &seen,
                                  const Object &owner)
{
  if (!seen.add(&tree)) {
    return false;
  }
  for (const bNode &node : tree.nodes) {
    if (node.id != nullptr && GS(node.id->name) == ID_NT &&
        sheet_tree_makes_body(*reinterpret_cast<const bNodeTree *>(node.id), seen, owner))
    {
      return true;
    }
    if (node.typeinfo != nullptr && node.typeinfo->storagename == "NodeGeometrySheet") {
      return true;
    }
    if (STREQ(node.idname, "GeometryNodeSheetBody")) {
      const bNodeSocket *input = nullptr;
      for (const bNodeSocket &socket : node.inputs) {
        if (STREQ(socket.identifier, "Object")) {
          input = &socket;
          break;
        }
      }
      const Object *source = input && input->default_value ?
                                 input->default_value_typed<bNodeSocketValueObject>()->value :
                                 nullptr;
      if (owner.type != OB_SURF || !input || (source && source != &owner)) {
        return true;
      }
      /* An object field can choose an external body at evaluation time. Only the unlinked
       * implicit/explicit Self case permits changing the raw Surface data directly. */
      for (const bNodeLink &link : tree.links) {
        if (link.tosock == input) {
          return true;
        }
      }
    }
  }
  return false;
}

/** The node tree of the first enabled geometry nodes modifier of `ob` that makes its body. */
static bNodeTree *sheet_node_tree_of(const Object *ob)
{
  if (ob == nullptr) {
    return nullptr;
  }
  for (ModifierData &md : ob->modifiers) {
    if (md.type != eModifierType_Nodes || (md.mode & eModifierMode_Realtime) == 0) {
      continue;
    }
    bNodeTree *tree = reinterpret_cast<NodesModifierData &>(md).node_group;
    Set<const bNodeTree *> seen;
    if (tree != nullptr && sheet_tree_makes_body(*tree, seen, *ob)) {
      return tree;
    }
  }
  return nullptr;
}

bool ed_sheet_node_driven(const Object *ob)
{
  return sheet_node_tree_of(ob) != nullptr;
}

static bool sheet_node_command_poll(bContext *C)
{
  const Object *ob = CTX_data_active_object(C);
  if (CTX_data_mode_enum(C) == CTX_MODE_OBJECT && ed_sheet_node_driven(ob)) {
    return ob && !ID_IS_LINKED(ob) && !ID_IS_OVERRIDE_LIBRARY(ob);
  }
  return ED_surface_tool_poll(C);
}

static void sheet_node_command_rna(wmOperatorType *ot)
{
  RNA_def_int(ot->srna,
              "body_index",
              -1,
              -1,
              INT_MAX,
              "Body Index",
              "Node result body to edit; minus one requires an unambiguous single body",
              -1,
              100);
  RNA_def_string(ot->srna,
                 "node_output",
                 nullptr,
                 MAX_NAME,
                 "Node Output",
                 "Connected geometry output to edit when the node document has several results");
}

/** Pass RNA values as JSON data to the graph command operator, without executing source text.
 * The outer native operator owns the undo step; the inner implementation has no UNDO flag. */
static std::optional<wmOperatorStatus> sheet_node_command(bContext *C, wmOperator *op)
{
  if (!ed_sheet_node_driven(CTX_data_active_object(C))) {
    return std::nullopt;
  }
  if (CTX_data_mode_enum(C) != CTX_MODE_OBJECT) {
    BKE_report(op->reports, RPT_ERROR, "Append Sheet commands in Object Mode");
    return OPERATOR_CANCELLED;
  }
  wmOperatorType *type = WM_operatortype_find("NODE_OT_sheet_command_append", false);
  if (!type) {
    BKE_report(op->reports, RPT_ERROR, "Sheet graph command controls are unavailable");
    return OPERATOR_CANCELLED;
  }
  io::serialize::DictionaryValue values;
  RNA_STRUCT_BEGIN (op->ptr, prop) {
    const std::string name = RNA_property_identifier(prop);
    const PropertyType kind = RNA_property_type(prop);
    const int length = RNA_property_array_length(op->ptr, prop);
    if (length && ELEM(kind, PROP_FLOAT, PROP_INT, PROP_BOOLEAN)) {
      auto array = values.append_array(name);
      for (const int i : IndexRange(length)) {
        if (kind == PROP_FLOAT) {
          array->append_double(RNA_property_float_get_index(op->ptr, prop, i));
        }
        else if (kind == PROP_INT) {
          array->append_int(RNA_property_int_get_index(op->ptr, prop, i));
        }
        else {
          array->append_bool(RNA_property_boolean_get_index(op->ptr, prop, i));
        }
      }
    }
    else if (kind == PROP_FLOAT) {
      values.append_double(name, RNA_property_float_get(op->ptr, prop));
    }
    else if (kind == PROP_INT || kind == PROP_ENUM) {
      values.append_int(name,
                        kind == PROP_INT ? RNA_property_int_get(op->ptr, prop) :
                                           RNA_property_enum_get(op->ptr, prop));
    }
    else if (kind == PROP_BOOLEAN) {
      values.append_bool(name, RNA_property_boolean_get(op->ptr, prop));
    }
    else if (kind == PROP_STRING) {
      values.append_str(name, RNA_property_string_get(op->ptr, prop));
    }
  }
  RNA_STRUCT_END;
  io::serialize::JsonFormatter formatter;
  std::ostringstream stream;
  formatter.serialize(stream, values);
  PointerRNA properties = WM_operator_properties_create_ptr(type);
  RNA_string_set(&properties, "command", op->type->idname);
  RNA_string_set(&properties, "settings", stream.str().c_str());
  RNA_string_set(&properties, "output", RNA_string_get(op->ptr, "node_output").c_str());
  /* The outer operator owns its RPT_FREE list. Sharing it would let the nested operator free
   * it, leaving a dangling pointer in the undo/register stack. */
  ReportList reports;
  BKE_reports_init(&reports, RPT_STORE | RPT_OP_HOLD);
  const wmOperatorStatus status = WM_operator_type_call_ptr_with_reports(
      C, type, wm::OpCallContext::ExecDefault, &properties, &reports, nullptr);
  BKE_reports_move_to_reports(op->reports, &reports);
  BKE_reports_free(&reports);
  WM_operator_properties_free(&properties);
  return status;
}

/**
 * The one body the evaluated geometry of `ob` has, in the world, on an object outside of Main
 * that the caller frees with #ed_sheet_node_surface_free. Null when there is none, or more than
 * one.
 */
static Object *sheet_evaluated_body(bContext *C,
                                    Object *ob,
                                    const char **r_why,
                                    const int index = 0)
{
  Depsgraph *depsgraph = CTX_data_ensure_evaluated_depsgraph(C);
  const Object *ob_eval = DEG_get_evaluated(depsgraph, ob);
  if (ob_eval == nullptr) {
    *r_why = "The object is not evaluated";
    return nullptr;
  }
  const bke::GeometrySet geometry = bke::object_get_evaluated_geometry_set(*ob_eval);
  const bke::SheetComponent *sheets = geometry.get_component<bke::SheetComponent>();
  if (sheets == nullptr || sheets->is_empty()) {
    *r_why = "The node tree makes no sheet body";
    return nullptr;
  }
  if (index < 0 || index >= sheets->bodies_num()) {
    *r_why = "No sheet body at the selected input index";
    return nullptr;
  }
  Curve *copy = id_cast<Curve *>(BKE_id_copy_ex(
      nullptr, &sheets->get(index)->id, nullptr, LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_NO_ANIMDATA));
  Object *host = BKE_object_add_only_object(nullptr, OB_SURF, "SheetPick");
  host->data = &copy->id;
  const float4x4 to_world = ob_eval->object_to_world() * sheets->transform(index);
  BKE_object_apply_mat4(host, to_world.ptr(), false, false);
  host->runtime->object_to_world = to_world;
  host->runtime->world_to_object = math::invert(to_world);
  return host;
}

static std::optional<wmOperatorStatus> sheet_node_command_pick(bContext *C,
                                                               wmOperator *op,
                                                               const wmEvent *event,
                                                               const bool edge)
{
  Object *ob = CTX_data_active_object(C);
  if (!ed_sheet_node_driven(ob)) {
    return std::nullopt;
  }
  const char *property = edge ? "edge_id" : "face_id";
  ARegion *region = CTX_wm_region(C);
  if (!event || !region || !CTX_wm_region_view3d(C) || RNA_int_get(op->ptr, property) != 0) {
    return sheet_node_command(C, op);
  }
  const auto geometry = bke::object_get_evaluated_geometry_set(
      *DEG_get_evaluated(CTX_data_ensure_evaluated_depsgraph(C), ob));
  const auto *sheets = geometry.get_component<bke::SheetComponent>();
  if (!sheets || sheets->is_empty()) {
    BKE_report(op->reports,
               RPT_ERROR,
               "Keep the exact Sheet alongside its display mesh to pick elements, or specify an "
               "element ID for the connected Sheet input");
    return OPERATOR_CANCELLED;
  }
  const int wanted = RNA_int_get(op->ptr, "body_index");
  int best_id = 0, best_body = -1;
  float best = FLT_MAX;
  float ray_origin[3], ray_direction[3];
  const float2 mouse(event->mval);
  ED_view3d_win_to_ray(region, mouse, ray_origin, ray_direction);
  for (const int body : IndexRange(sheets ? sheets->bodies_num() : 0)) {
    if (wanted >= 0 && wanted != body) {
      continue;
    }
    const char *why = "No evaluated body";
    Object *host = sheet_evaluated_body(C, ob, &why, body);
    if (!host) {
      continue;
    }
    int id = 0;
    float distance = FLT_MAX;
    if (edge) {
      id = ed_sheet_edge_at_px(region, host, mouse, 24, &distance);
    }
    else {
      SheetFaceHit hit;
      if (ed_sheet_ray_face(host, ray_origin, ray_direction, &hit)) {
        id = hit.face_id;
        distance = math::distance(float3(ray_origin), float3(hit.co));
      }
    }
    if (id && distance < best) {
      best = distance;
      best_body = body;
      best_id = id;
    }
    ed_sheet_node_surface_free(host);
  }
  if (!best_id) {
    BKE_report(op->reports, RPT_ERROR, "Point at an evaluated Sheet element, or specify its ID");
    return OPERATOR_CANCELLED;
  }
  RNA_int_set(op->ptr, property, best_id);
  RNA_int_set(op->ptr, "body_index", best_body);
  return sheet_node_command(C, op);
}

/** The sheet node named `name` in the tree making the body of `ob`, else its active node. */
static bNodeTree *sheet_find_tree(bNodeTree *tree, const char *name, Set<bNodeTree *> &seen)
{
  if (!tree || !seen.add(tree)) {
    return nullptr;
  }
  if (STREQ(tree->id.name + 2, name)) {
    return tree;
  }
  for (bNode &node : tree->nodes) {
    if (node.id && GS(node.id->name) == ID_NT) {
      if (auto *found = sheet_find_tree(reinterpret_cast<bNodeTree *>(node.id), name, seen)) {
        return found;
      }
    }
  }
  return nullptr;
}

static bNode *sheet_target_node(Object *ob,
                                const char *name,
                                bNodeTree **r_tree,
                                const char *tree_name = "")
{
  bNodeTree *tree = sheet_node_tree_of(ob);
  if (tree_name[0] != '\0') {
    Set<bNodeTree *> seen;
    tree = sheet_find_tree(tree, tree_name, seen);
  }
  *r_tree = tree;
  if (tree == nullptr) {
    return nullptr;
  }
  bNode *node = (name[0] != '\0') ? bke::node_find_node_by_name(*tree, name) :
                                    bke::node_get_active(*tree);
  if (node == nullptr || node->typeinfo == nullptr ||
      node->typeinfo->storagename != "NodeGeometrySheet" || node->storage == nullptr)
  {
    return nullptr;
  }
  return node;
}

static void sheet_node_tag(Main *bmain, bNodeTree *tree, bNode *node)
{
  BKE_ntree_update_tag_node_property(tree, node);
  BKE_main_ensure_invariants(*bmain, tree->id);
}

/* -------------------------------------------------------------------- */
/** \name Pick into a node
 * \{ */

enum {
  SHEET_NODE_PICK_FACE = 0,
  SHEET_NODE_PICK_EDGE = 1,
};

/** The shared edge of `cu` whose ends lie nearest the line through the local point `p`. */
static int sheet_edge_near_point(const Curve *cu, const float3 &p)
{
  int best = 0;
  float best_d = FLT_MAX;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    float closest[3];
    closest_to_line_segment_v3(closest, p, edge.a, edge.b);
    const float d = math::distance(float3(closest), p);
    if (d < best_d) {
      best_d = d;
      best = (edge.partner_edge_id != 0) ? std::min(edge.edge_id, edge.partner_edge_id) :
                                           edge.edge_id;
    }
  }
  return best;
}

static wmOperatorStatus sheet_node_pick_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);
  Object *ob = CTX_data_active_object(C);
  char name[MAX_NAME];
  char tree_name[MAX_NAME];
  RNA_string_get(op->ptr, "node", name);
  RNA_string_get(op->ptr, "node_tree", tree_name);
  bNodeTree *tree = nullptr;
  bNode *node = sheet_target_node(ob, name, &tree, tree_name);
  if (node == nullptr) {
    BKE_report(op->reports,
               RPT_ERROR,
               "Make a sheet step node of the object's node tree active, or name one");
    return OPERATOR_CANCELLED;
  }
  const int element = RNA_enum_get(op->ptr, "element");
  const bool edge_node = STREQ(node->idname, "GeometryNodeSheetFillet") ||
                         STREQ(node->idname, "GeometryNodeSheetExtend") ||
                         STREQ(node->idname, "GeometryNodeSheetPatch");
  const bool face_node = STREQ(node->idname, "GeometryNodeSheetOffset") ||
                         STREQ(node->idname, "GeometryNodeSheetPull") ||
                         STREQ(node->idname, "GeometryNodeSheetDraft") ||
                         STREQ(node->idname, "GeometryNodeSheetShell") ||
                         STREQ(node->idname, "GeometryNodeSheetDeleteFace") ||
                         STREQ(node->idname, "GeometryNodeSheetImprint") ||
                         STREQ(node->idname, "GeometryNodeSheetFlow") ||
                         STREQ(node->idname, "GeometryNodeSheetPillow") ||
                         STREQ(node->idname, "GeometryNodeSheetFade");
  if ((element == SHEET_NODE_PICK_EDGE && !edge_node) ||
      (element == SHEET_NODE_PICK_FACE && !face_node))
  {
    BKE_report(op->reports, RPT_ERROR, "This node does not accept that selection domain");
    return OPERATOR_CANCELLED;
  }
  for (const bNodeLink &link : tree->links) {
    if (link.tonode == node && link.tosock && STREQ(link.tosock->identifier, "Selection") &&
        !(link.flag & NODE_LINK_MUTED))
    {
      BKE_report(op->reports,
                 RPT_ERROR,
                 "Selection is connected: disconnect it before editing the stored selection");
      return OPERATOR_CANCELLED;
    }
  }
  char source_name[MAX_ID_NAME];
  RNA_string_get(op->ptr, "source_object", source_name);
  Object *source = id_cast<Object *>(BKE_libblock_find_name(CTX_data_main(C), ID_OB, source_name));
  const int body_index = RNA_int_get(op->ptr, "body_index");
  const char *why = "No sheet body";
  Object *host = sheet_evaluated_body(C, source ? source : ob, &why, body_index);
  if (host == nullptr) {
    BKE_report(op->reports, RPT_ERROR, why);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(host->data);
  int elem_id = RNA_int_get(op->ptr, "element_id");
  if (elem_id != 0) {
    if ((element == SHEET_NODE_PICK_FACE && !face_by_id(cu, elem_id)) ||
        (element == SHEET_NODE_PICK_EDGE && !edge_by_id(cu, elem_id)))
    {
      ed_sheet_node_surface_free(host);
      BKE_report(op->reports, RPT_ERROR, "The named element is not on this node input");
      return OPERATOR_CANCELLED;
    }
  }
  else if (element == SHEET_NODE_PICK_FACE) {
    float orig[3], dir[3];
    RNA_float_get_array(op->ptr, "ray_origin", orig);
    RNA_float_get_array(op->ptr, "ray_direction", dir);
    SheetFaceHit hit;
    if (ed_sheet_ray_face(host, orig, dir, &hit)) {
      elem_id = hit.face_id;
    }
  }
  else {
    float location[3];
    RNA_float_get_array(op->ptr, "location", location);
    elem_id = sheet_edge_near_point(
        cu, math::transform_point(host->world_to_object(), float3(location)));
  }
  if (elem_id == 0) {
    ed_sheet_node_surface_free(host);
    BKE_report(op->reports, RPT_ERROR, "Nothing of the body there");
    return OPERATOR_CANCELLED;
  }
  CurveHistRef ref;
  sheet_ref_make(
      cu, elem_id, element == SHEET_NODE_PICK_FACE ? CU_SHEET_TAG_FACE : CU_SHEET_TAG_EDGE, ref);
  ed_sheet_node_surface_free(host);

  NodeGeometrySheet &storage = *static_cast<NodeGeometrySheet *>(node->storage);
  if (RNA_enum_get(op->ptr, "mode") != 0 && storage.selection_body != 0 &&
      storage.selection_body != body_index + 1 && !BLI_listbase_is_empty(&storage.refs))
  {
    BKE_report(op->reports, RPT_ERROR, "Use a selection field to select on more than one body");
    return OPERATOR_CANCELLED;
  }
  if (RNA_enum_get(op->ptr, "mode") == 0) {
    BLI_freelistN(&storage.refs);
    MEM_SAFE_FREE(storage.elem_ids);
    storage.elem_ids_num = 0;
  }
  storage.selection_body = body_index + 1;
  CurveHistRef *item = MEM_callocN<CurveHistRef>(__func__);
  *item = ref;
  BLI_addtail(&storage.refs, item);
  sheet_node_tag(bmain, tree, node);
  WM_main_add_notifier(NC_NODE | NA_EDITED, nullptr);
  BKE_reportf(op->reports,
              RPT_INFO,
              "%s %d of the body is now the %s of \"%s\"",
              element == SHEET_NODE_PICK_FACE ? "Face" : "Edge",
              elem_id,
              RNA_enum_get(op->ptr, "mode") == 0 ? "element" : "last element",
              node->name);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_node_pick_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  ARegion *region = CTX_wm_region(C);
  if (region == nullptr || region->regiondata == nullptr) {
    return sheet_node_pick_exec(C, op);
  }
  const float2 mval(event->xy[0] - region->winrct.xmin, event->xy[1] - region->winrct.ymin);
  float orig[3], dir[3];
  ED_view3d_win_to_ray(region, mval, orig, dir);
  RNA_float_set_array(op->ptr, "ray_origin", orig);
  RNA_float_set_array(op->ptr, "ray_direction", dir);
  if (RNA_enum_get(op->ptr, "element") == SHEET_NODE_PICK_EDGE) {
    const char *why = "No sheet body";
    char source_name[MAX_ID_NAME];
    RNA_string_get(op->ptr, "source_object", source_name);
    Object *source = id_cast<Object *>(
        BKE_libblock_find_name(CTX_data_main(C), ID_OB, source_name));
    Object *host = sheet_evaluated_body(
        C, source ? source : CTX_data_active_object(C), &why, RNA_int_get(op->ptr, "body_index"));
    if (host == nullptr) {
      BKE_report(op->reports, RPT_ERROR, why);
      return OPERATOR_CANCELLED;
    }
    float px = 0.0f;
    const int edge_id = ed_sheet_edge_at_px(region, host, mval, 20.0f, &px);
    if (const CurveSheetEdge *edge = edge_by_id(id_cast<Curve *>(host->data), edge_id)) {
      const float3 mid = (float3(edge->a) + float3(edge->b)) * 0.5f;
      RNA_float_set_array(
          op->ptr, "location", math::transform_point(host->object_to_world(), mid));
    }
    ed_sheet_node_surface_free(host);
    if (edge_id == 0) {
      BKE_report(op->reports, RPT_ERROR, "No edge of the body there");
      return OPERATOR_CANCELLED;
    }
  }
  return sheet_node_pick_exec(C, op);
}

static bool sheet_node_poll(bContext *C)
{
  return ed_sheet_node_driven(CTX_data_active_object(C));
}

void SURFACE_OT_sheet_node_pick(wmOperatorType *ot)
{
  static const EnumPropertyItem element_items[] = {
      {SHEET_NODE_PICK_FACE, "FACE", 0, "Face", "The face the ray meets first"},
      {SHEET_NODE_PICK_EDGE, "EDGE", 0, "Edge", "The edge nearest the location"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  static const EnumPropertyItem mode_items[] = {
      {0, "SET", 0, "Set", "The picked element replaces the node's elements"},
      {1, "ADD", 0, "Add", "The picked element is added to the node's elements"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Pick into Sheet Node";
  ot->idname = "SURFACE_OT_sheet_node_pick";
  ot->description =
      "Pick a face or an edge of the body the node tree makes, and give it to a sheet node by its "
      "tags, so that the node finds it again after the nodes before it change";
  ot->exec = sheet_node_pick_exec;
  ot->invoke = sheet_node_pick_invoke;
  ot->poll = sheet_node_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_string(ot->srna, "node", nullptr, MAX_NAME, "Node", "Sheet node; empty is the active");
  RNA_def_string(ot->srna, "node_tree", nullptr, MAX_NAME, "Node Tree", "Reachable nested tree");
  RNA_def_string(ot->srna,
                 "source_object",
                 nullptr,
                 MAX_ID_NAME,
                 "Input Preview",
                 "Private input snapshot object name");
  RNA_def_int(ot->srna, "body_index", 0, 0, INT_MAX, "Body Index", "Input body to pick", 0, 100);
  RNA_def_int(ot->srna,
              "element_id",
              0,
              0,
              INT_MAX,
              "Element ID",
              "Use an explicit logical element on the evaluated input; zero uses picking",
              0,
              1000);
  RNA_def_enum(ot->srna, "element", element_items, SHEET_NODE_PICK_FACE, "Element", "");
  RNA_def_enum(ot->srna, "mode", mode_items, 0, "Mode", "");
  RNA_def_float_vector(ot->srna,
                       "ray_origin",
                       3,
                       nullptr,
                       -FLT_MAX,
                       FLT_MAX,
                       "Ray Origin",
                       "World space, for a face",
                       -1.0e4f,
                       1.0e4f);
  RNA_def_float_vector(ot->srna,
                       "ray_direction",
                       3,
                       nullptr,
                       -FLT_MAX,
                       FLT_MAX,
                       "Ray Direction",
                       "World space, for a face",
                       -1.0f,
                       1.0f);
  RNA_def_float_vector(ot->srna,
                       "location",
                       3,
                       nullptr,
                       -FLT_MAX,
                       FLT_MAX,
                       "Location",
                       "World space, for an edge",
                       -1.0e4f,
                       1.0e4f);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Roll back to a node
 * \{ */

/** The sheet step nodes `from` feeds, through any nodes between. */
static void sheet_nodes_after(const Vector<bNodeTree *> &trees,
                              bNodeTree &tree,
                              const bNode &from,
                              Vector<std::pair<bNodeTree *, bNode *>> &r_nodes)
{
  Set<const bNode *> seen;
  Set<const bNode *> exiting_groups;
  Vector<std::pair<bNodeTree *, const bNode *>> todo = {{&tree, &from}};
  seen.add(&from);
  auto visit = [&](bNodeTree *owner, bNode *node) {
    if (!seen.add(node)) {
      return;
    }
    todo.append({owner, node});
    if (node->typeinfo && node->typeinfo->storagename == "NodeGeometrySheet") {
      r_nodes.append({owner, node});
    }
  };
  while (!todo.is_empty()) {
    const auto [owner, node] = todo.pop_last();
    if (STREQ(node->idname, "NodeGroupOutput")) {
      for (bNodeTree *parent : trees) {
        for (bNode &group : parent->nodes) {
          if (group.id == &owner->id) {
            exiting_groups.add(&group);
            visit(parent, &group);
          }
        }
      }
    }
    if (node->id && GS(node->id->name) == ID_NT && !exiting_groups.contains(node)) {
      auto *child = reinterpret_cast<bNodeTree *>(node->id);
      for (bNode &input : child->nodes) {
        if (STREQ(input.idname, "NodeGroupInput")) {
          visit(child, &input);
        }
      }
    }
    for (bNodeLink &link : owner->links) {
      if (link.fromnode == node && link.tonode) {
        visit(owner, link.tonode);
      }
    }
  }
}

static wmOperatorStatus sheet_node_rollback_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);
  Object *ob = CTX_data_active_object(C);
  bNodeTree *tree = sheet_node_tree_of(ob);
  if (tree == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "The object's body is not made by a node tree");
    return OPERATOR_CANCELLED;
  }
  bNodeTree *root = tree;
  char tree_name[MAX_NAME];
  RNA_string_get(op->ptr, "node_tree", tree_name);
  if (tree_name[0]) {
    Set<bNodeTree *> seen;
    tree = sheet_find_tree(root, tree_name, seen);
    if (!tree) {
      BKE_report(op->reports, RPT_ERROR, "The nested node tree is no longer reachable");
      return OPERATOR_CANCELLED;
    }
  }
  /* Clear rollback marks throughout the reachable hierarchy, including shared definitions. */
  Vector<bNodeTree *> trees;
  Set<bNodeTree *> visited;
  std::function<void(bNodeTree *)> gather = [&](bNodeTree *current) {
    if (!current || !visited.add(current)) {
      return;
    }
    trees.append(current);
    for (const bNode &node : current->nodes) {
      if (node.id && GS(node.id->name) == ID_NT) {
        gather(reinterpret_cast<bNodeTree *>(node.id));
      }
    }
  };
  gather(root);
  int unmuted = 0;
  for (bNodeTree *current : trees) {
    for (bNode &node : current->nodes) {
      if (node.typeinfo == nullptr || node.typeinfo->storagename != "NodeGeometrySheet" ||
          node.storage == nullptr)
      {
        continue;
      }
      NodeGeometrySheet &storage = *static_cast<NodeGeometrySheet *>(node.storage);
      if (storage.flag & NODE_GEO_SHEET_ROLLED_BACK) {
        storage.flag &= ~NODE_GEO_SHEET_ROLLED_BACK;
        node.flag &= ~NODE_MUTED;
        BKE_ntree_update_tag_node_mute(current, &node);
        unmuted++;
      }
    }
  }
  int muted = 0;
  if (!RNA_boolean_get(op->ptr, "clear")) {
    char name[MAX_NAME];
    RNA_string_get(op->ptr, "node", name);
    bNodeTree *unused = nullptr;
    bNode *stop = sheet_target_node(ob, name, &unused, tree_name);
    if (stop == nullptr) {
      BKE_report(op->reports, RPT_ERROR, "Name the sheet node to roll back to, or make it active");
      BKE_main_ensure_invariants(*bmain, tree->id);
      return unmuted > 0 ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
    }
    Vector<std::pair<bNodeTree *, bNode *>> after;
    sheet_nodes_after(trees, *tree, *stop, after);
    for (const auto &[owner, node] : after) {
      if (node->flag & NODE_MUTED) {
        continue;
      }
      node->flag |= NODE_MUTED;
      static_cast<NodeGeometrySheet *>(node->storage)->flag |= NODE_GEO_SHEET_ROLLED_BACK;
      BKE_ntree_update_tag_node_mute(owner, node);
      muted++;
    }
  }
  for (bNodeTree *current : trees) {
    BKE_main_ensure_invariants(*bmain, current->id);
  }
  WM_main_add_notifier(NC_NODE | NA_EDITED, nullptr);
  BKE_reportf(op->reports, RPT_INFO, "Rolled back: %d nodes muted, %d unmuted", muted, unmuted);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_node_rollback(wmOperatorType *ot)
{
  ot->name = "Roll Back Sheet Nodes";
  ot->idname = "SURFACE_OT_sheet_node_rollback";
  ot->description =
      "Mute the sheet nodes after one, so the body is as that node makes it; clear unmutes them";
  ot->exec = sheet_node_rollback_exec;
  ot->poll = sheet_node_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_string(ot->srna, "node", nullptr, MAX_NAME, "Node", "Sheet node; empty is the active");
  RNA_def_string(ot->srna, "node_tree", nullptr, MAX_NAME, "Node Tree", "Reachable nested tree");
  RNA_def_boolean(ot->srna, "clear", false, "Clear", "Unmute what a rollback muted");
}

/** \} */
