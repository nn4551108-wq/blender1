/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * The sketch of a sketch object, into the tree as a sketch geometry (#bke::SketchComponent; GN9
 * of memo/geometry_nodes_port_plan.md). The Sketch Feature and Sheet Imprint nodes take it in
 * place of the object: what they make has the same faces and tags.
 *
 * Named dimensions of the sketch in the node's list are inputs. An input linked, or with a value
 * other than the sketch's, sets its dimension: its own expression is no longer evaluated, the
 * expressions that name it read the new value, and the sketch is solved again. When it does not
 * solve, or a region goes away, the sketch as stored goes on and the node says which dimension
 * did it. The sketch object itself is not changed; Write to Sketch does that on demand.
 */

#include <cmath>
#include <cstdio>

#include <fmt/format.h>

#include "DNA_curve_types.h"
#include "DNA_modifier_types.h"
#include "DNA_object_types.h"

#include "BLI_listbase.hh"
#include "BLI_string.hh"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_idprop.hh"
#include "BKE_lib_id.hh"
#include "BKE_report.hh"
#include "BKE_sketch.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_query.hh"

#include "NOD_geo_sketch.hh"
#include "NOD_socket_items_blend.hh"
#include "NOD_socket_items_ops.hh"
#include "NOD_socket_items_ui.hh"

#include "RNA_access.hh"
#include "RNA_path.hh"
#include "RNA_prototypes.hh"

#include "UI_interface_layout.hh"
#include "UI_resources.hh"

#include "WM_api.hh"

#include "node_geometry_sheet.hh"

namespace blender::nodes {

namespace node_geo_sketch_cc {

NODE_STORAGE_FUNCS(NodeGeometrySketch)

static PropertySubType dimension_subtype(const int kind)
{
  switch (kind) {
    case NODE_GEO_SKETCH_DIMENSION_ANGLE:
      return PROP_ANGLE;
    case NODE_GEO_SKETCH_DIMENSION_VALUE:
      return PROP_NONE;
    default:
      return PROP_DISTANCE;
  }
}

static void node_declare(NodeDeclarationBuilder &b)
{
  const bNodeTree *tree = b.tree_or_null();
  const bNode *node = b.node_or_null();
  b.add_input<decl::Object>("Sketch"_ustr)
      .optional_label()
      .description("Sketch object whose sketch to take");
  b.add_output<decl::Geometry>("Sketch"_ustr)
      .description("The solved sketch, for the sheet nodes that extrude or press its regions");
  if (node == nullptr || node->storage == nullptr) {
    return;
  }
  const NodeGeometrySketch &storage = node_storage(*node);
  for (const NodeGeometrySketchDimension &item : Span(storage.items, storage.items_num)) {
    const UString identifier(SketchDimensionItemsAccessor::socket_identifier_for_item(item));
    b.add_input<decl::Float>(UString(item.name), identifier)
        .subtype(dimension_subtype(item.kind))
        .default_value(item.value)
        .socket_name_ptr(&tree->id, *SketchDimensionItemsAccessor::item_srna, &item, "name")
        .description(
            "The dimension of this name in the sketch. Linked, or set to another value than the "
            "sketch's, it sets the dimension and the sketch is solved again");
  }
}

static void node_init(bNodeTree * /*tree*/, bNode *node)
{
  node->storage = MEM_new<NodeGeometrySketch>(__func__);
}

static void node_free_storage(bNode *node)
{
  socket_items::destruct_array<SketchDimensionItemsAccessor>(*node);
  MEM_delete(static_cast<NodeGeometrySketch *>(node->storage));
}

static void node_copy_storage(bNodeTree * /*dst_tree*/, bNode *dst_node, const bNode *src_node)
{
  const NodeGeometrySketch &src_storage = node_storage(*src_node);
  dst_node->storage = MEM_new<NodeGeometrySketch>(__func__, dna::shallow_copy(src_storage));
  socket_items::copy_array<SketchDimensionItemsAccessor>(*src_node, *dst_node);
}

static void node_blend_write(const bNodeTree & /*tree*/, const bNode &node, BlendWriter &writer)
{
  socket_items::blend_write<SketchDimensionItemsAccessor>(&writer, node);
}

static void node_blend_read(bNodeTree & /*tree*/, bNode &node, BlendDataReader &reader)
{
  socket_items::blend_read_data<SketchDimensionItemsAccessor>(&reader, node);
}

/* -------------------------------------------------------------------- */
/** \name Dimensions of a sketch
 * \{ */

/** The kinds of constraint a name can drive (#sketch_evaluate_expressions). */
static bool is_dimension(const SketchConstraint &c)
{
  return ELEM(c.type,
              SKETCH_CONS_DISTANCE,
              SKETCH_CONS_ANGLE,
              SKETCH_CONS_RATIO,
              SKETCH_CONS_CURVATURE,
              SKETCH_CONS_OFFSET,
              SKETCH_CONS_RADIUS);
}

static int dimension_kind(const SketchConstraint &c)
{
  if (c.type == SKETCH_CONS_ANGLE) {
    return NODE_GEO_SKETCH_DIMENSION_ANGLE;
  }
  if (ELEM(c.type, SKETCH_CONS_RATIO, SKETCH_CONS_CURVATURE)) {
    return NODE_GEO_SKETCH_DIMENSION_VALUE;
  }
  return NODE_GEO_SKETCH_DIMENSION_LENGTH;
}

/** A diameter is shown, typed and set as a diameter, and kept as a radius. */
static bool is_diameter(const SketchConstraint &c)
{
  return c.type == SKETCH_CONS_RADIUS && (c.flag & SKETCH_CONS_DIAMETER) != 0;
}

static float shown_value(const SketchConstraint &c)
{
  return is_diameter(c) ? 2.0f * c.value : c.value;
}

static StringRef constraint_name(const ::Sketch &sk, const int index)
{
  if (sk.names == nullptr || index < 0 || index >= sk.constraints_num) {
    return {};
  }
  const char *name = sk.names + size_t(index) * 64;
  return StringRef(name, BLI_strnlen(name, 64));
}

/** The constraint named `name`, or -1. */
static int dimension_find(const ::Sketch &sk, const StringRef name)
{
  if (name.is_empty()) {
    return -1;
  }
  for (int i = 0; i < sk.constraints_num; i++) {
    if (constraint_name(sk, i) == name) {
      return i;
    }
  }
  return -1;
}

/** What a sync lists: a driving dimension with a name. A reference only measures. */
static bool is_listed(const ::Sketch &sk, const int index)
{
  const SketchConstraint &c = sk.constraints[index];
  return is_dimension(c) && (c.flag & SKETCH_CONS_REFERENCE) == 0 &&
         !constraint_name(sk, index).is_empty();
}

/** A dimension set to `shown`, as the sketch shows it. */
struct DimensionSet {
  int constraint = -1;
  float shown = 0.0f;
  std::string name;
};

/**
 * Set `dims` in `sk` and solve it. False with why when it does not solve, a constraint conflicts,
 * or it has fewer regions than the `regions` the sketch had.
 */
static bool solve_with(::Sketch &sk,
                       const Span<DimensionSet> dims,
                       const int regions,
                       std::string &r_why)
{
  for (const DimensionSet &dim : dims) {
    SketchConstraint &c = sk.constraints[dim.constraint];
    c.value = is_diameter(c) ? 0.5f * dim.shown : dim.shown;
    c.expression[0] = '\0';
    /* A size measured when the shape was drawn gives way to what is set, as to what is typed. */
    if (c.flag & SKETCH_CONS_MEASURED) {
      c.flag &= ~(SKETCH_CONS_REFERENCE | SKETCH_CONS_MEASURED);
    }
  }
  SketchSolveResult result;
  const char *err = nullptr;
  if (!BKE_sketch_solve(&sk, &result, &err) || !result.converged) {
    r_why = (err != nullptr) ? err : "it does not solve";
    return false;
  }
  if (result.conflict_num > 0) {
    r_why = "a constraint conflicts";
    return false;
  }
  SketchRegions *found = BKE_sketch_regions_planar(&sk);
  const int found_num = (found != nullptr) ? found->region_num : 0;
  BKE_sketch_regions_free(found);
  if (found_num < regions) {
    r_why = "a region goes away";
    return false;
  }
  return true;
}

/**
 * A solve drops the copies a mirror or a pattern made and makes them again, without their ids:
 * give each the id of the copy it replaces, in order, so what was made of them is found again.
 */
static void keep_derived_uids(const ::Sketch &stored, ::Sketch &solved)
{
  Vector<std::pair<int, int>> derived;
  for (int i = 0; i < stored.entities_num; i++) {
    const SketchEntity &e = stored.entities[i];
    if (e.flag & SKETCH_ENT_DERIVED) {
      derived.append({e.type, e.uid});
    }
  }
  int next = 0;
  for (int i = 0; i < solved.entities_num; i++) {
    SketchEntity &e = solved.entities[i];
    if ((e.flag & SKETCH_ENT_DERIVED) == 0) {
      continue;
    }
    if (next < derived.size() && derived[next].first == e.type && e.uid == 0) {
      e.uid = derived[next].second;
    }
    next++;
  }
}

/** The number of regions of the sketch stored on `cu`. */
static int stored_regions(const ::Sketch &sk)
{
  SketchRegions *regions = BKE_sketch_regions_planar(&sk);
  const int num = (regions != nullptr) ? regions->region_num : 0;
  BKE_sketch_regions_free(regions);
  return num;
}

/**
 * `dims` set on the sketch stored on `cu`, solved: null with why when it does not solve with them,
 * naming the first dimension that does not solve alone, if one does not.
 */
static ::Sketch *sketch_solved(const Curve &cu, const Span<DimensionSet> dims, std::string &r_why)
{
  ::Sketch *stored = BKE_sketch_read_id(&cu.id, nullptr);
  if (stored == nullptr) {
    r_why = "The sketch cannot be read";
    return nullptr;
  }
  const int regions = stored_regions(*stored);
  ::Sketch *sk = BKE_sketch_read_id(&cu.id, nullptr);
  std::string why;
  if (solve_with(*sk, dims, regions, why)) {
    keep_derived_uids(*stored, *sk);
    BKE_sketch_free(stored);
    return sk;
  }
  BKE_sketch_free(sk);
  /* Which one: the first that does not solve alone. */
  for (const DimensionSet &dim : dims) {
    ::Sketch *alone = BKE_sketch_read_id(&cu.id, nullptr);
    std::string alone_why;
    const bool ok = solve_with(*alone, Span(&dim, 1), regions, alone_why);
    BKE_sketch_free(alone);
    if (!ok) {
      char value[32];
      SNPRINTF(value, "%g", dim.shown);
      r_why = fmt::format(fmt::runtime(TIP_("With {} = {}, {}: the sketch as stored is used")),
                          dim.name,
                          value,
                          alone_why);
      BKE_sketch_free(stored);
      return nullptr;
    }
  }
  r_why = fmt::format(
      fmt::runtime(TIP_("With these dimensions together, {}: the sketch as stored is used")), why);
  BKE_sketch_free(stored);
  return nullptr;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Evaluation
 * \{ */

/**
 * A curve outside of Main holding the sketch as `stored` holds it: its system properties (the
 * sketch, and where its plane came from) and the curves it writes; with `solved`, that sketch and
 * its curves instead. Nothing else of the object's curve comes along: its history points to
 * objects of the evaluation.
 */
static Curve *sketch_carrier(const Curve &stored, const ::Sketch *solved)
{
  Curve *curve = BKE_id_new_nomain<Curve>(stored.id.name + 2);
  curve->resolu = stored.resolu;
  if (stored.id.system_properties != nullptr) {
    curve->id.system_properties = IDP_CopyProperty(stored.id.system_properties);
  }
  if (solved == nullptr) {
    BKE_nurbList_duplicate(&curve->nurb, &stored.nurb);
    return curve;
  }
  BKE_sketch_write_id(&curve->id, solved);
  if (BKE_sketch_append_nurbs(solved, &curve->nurb, std::max<short>(stored.resolu, 1), nullptr) <
      0)
  {
    BKE_nurbList_free(&curve->nurb);
  }
  return curve;
}

static void node_geo_exec(GeoNodeExecParams params)
{
  Object *ob = params.extract_input<Object *>("Sketch"_ustr);
  if (ob == nullptr) {
    params.set_default_remaining_outputs();
    return;
  }
  if (!DEG_object_transform_is_evaluated(*ob) || !DEG_object_geometry_is_evaluated(*ob)) {
    params.error_message_add(NodeWarningType::Error,
                             TIP_("Cannot access the sketch because it is not evaluated yet"));
    params.set_default_remaining_outputs();
    return;
  }
  const Curve *stored = sheet_node::sketch_curve(*ob);
  if (stored == nullptr) {
    params.error_message_add(NodeWarningType::Error, TIP_("The object is not a sketch"));
    params.set_default_remaining_outputs();
    return;
  }
  /* The dimensions the inputs set: linked, or another value than the sketch's. */
  Vector<DimensionSet> dims;
  const auto *storage = static_cast<const NodeGeometrySketch *>(params.node().storage);
  const Span<NodeGeometrySketchDimension> items = (storage != nullptr) ?
                                                      Span(storage->items, storage->items_num) :
                                                      Span<NodeGeometrySketchDimension>();
  if (!items.is_empty()) {
    ::Sketch *sk = BKE_sketch_read_id(&stored->id, nullptr);
    if (sk == nullptr) {
      params.error_message_add(NodeWarningType::Error, TIP_("The sketch cannot be read"));
      params.set_default_remaining_outputs();
      return;
    }
    for (const NodeGeometrySketchDimension &item : items) {
      const std::string identifier = SketchDimensionItemsAccessor::socket_identifier_for_item(
          item);
      const float value = params.extract_input<float>(UString(identifier));
      const int index = dimension_find(*sk, item.name);
      if (index < 0) {
        params.error_message_add(
            NodeWarningType::Warning,
            fmt::format(fmt::runtime(TIP_("The sketch has no dimension named \"{}\"")),
                        item.name));
        continue;
      }
      const SketchConstraint &c = sk->constraints[index];
      if (!is_dimension(c) || ((c.flag & SKETCH_CONS_REFERENCE) != 0 &&
                               (c.flag & SKETCH_CONS_MEASURED) == 0))
      {
        params.error_message_add(
            NodeWarningType::Warning,
            fmt::format(fmt::runtime(TIP_("\"{}\" only measures: it cannot be set")), item.name));
        continue;
      }
      const bNodeSocket *socket = params.node().input_by_identifier(UString(identifier));
      const bool linked = socket != nullptr && socket->is_directly_linked();
      const float have = shown_value(c);
      if (!linked && std::fabs(value - have) <= 1.0e-6f * std::max(1.0f, std::fabs(have))) {
        continue;
      }
      dims.append({index, value, item.name});
    }
    BKE_sketch_free(sk);
  }
  ::Sketch *solved = nullptr;
  if (!dims.is_empty()) {
    std::string why;
    solved = sketch_solved(*stored, dims, why);
    if (solved == nullptr) {
      params.error_message_add(NodeWarningType::Warning, why);
    }
  }
  Curve *curve = sketch_carrier(*stored, solved);
  BKE_sketch_free(solved);
  /* Where the object is, in the space of the tree's object, as Object Info's relative mode. */
  const Object *self = params.self_object();
  const float4x4 to_tree = (self != nullptr) ? self->world_to_object() * ob->object_to_world() :
                                               ob->object_to_world();
  GeometrySet geometry;
  geometry.get_component_for_write<bke::SketchComponent>().replace(
      curve, to_tree, DEG_get_original(ob));
  params.set_output("Sketch"_ustr, std::move(geometry));
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Interface
 * \{ */

static void draw_buttons(ui::Layout &layout, const bNode &node)
{
  ui::Layout &row = layout.row(true);
  PointerRNA op_ptr = row.op("NODE_OT_sketch_dimensions_sync", IFACE_("Sync"), ICON_FILE_REFRESH);
  RNA_int_set(&op_ptr, "node_identifier", node.identifier);
  op_ptr = row.op("NODE_OT_sketch_write_back", IFACE_("Write to Sketch"), ICON_EXPORT);
  RNA_int_set(&op_ptr, "node_identifier", node.identifier);
}

static void node_layout(ui::Layout &layout, bContext * /*C*/, PointerRNA *ptr)
{
  draw_buttons(layout, *static_cast<const bNode *>(ptr->data));
}

static void node_layout_ex(ui::Layout &layout, bContext *C, PointerRNA *ptr)
{
  bNodeTree &tree = *reinterpret_cast<bNodeTree *>(ptr->owner_id);
  bNode &node = *static_cast<bNode *>(ptr->data);
  draw_buttons(layout, node);
  if (ui::Layout *panel = layout.panel(C, "sketch_dimensions", false, IFACE_("Dimensions"))) {
    socket_items::ui::draw_items_list_with_operators<SketchDimensionItemsAccessor>(
        C, panel, tree, node);
  }
}

static wmOperatorStatus sketch_dimensions_sync_exec(bContext *C, wmOperator *op)
{
  PointerRNA node_ptr = socket_items::ops::get_active_node_to_operate_on(
      C, op, SketchDimensionItemsAccessor::node_idname);
  if (node_ptr.data == nullptr) {
    return OPERATOR_CANCELLED;
  }
  bNode &node = *static_cast<bNode *>(node_ptr.data);
  bNodeTree &tree = *reinterpret_cast<bNodeTree *>(node_ptr.owner_id);
  std::string message;
  if (!sketch_node_sync(tree, node, message)) {
    BKE_report(op->reports, RPT_ERROR, message.c_str());
    return OPERATOR_CANCELLED;
  }
  BKE_report(op->reports, RPT_INFO, message.c_str());
  socket_items::ops::update_after_node_change(C, node_ptr);
  return OPERATOR_FINISHED;
}

static void NODE_OT_sketch_dimensions_sync(wmOperatorType *ot)
{
  ot->name = "Sync Sketch Dimensions";
  ot->idname = "NODE_OT_sketch_dimensions_sync";
  ot->description =
      "Match the node's dimensions with the named dimensions of its sketch: add the new ones, "
      "follow renamed ones, drop the ones that are gone";
  ot->exec = sketch_dimensions_sync_exec;
  ot->poll = socket_items::ops::editable_node_active_poll<SketchDimensionItemsAccessor>;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  socket_items::ops::add_node_identifier_property(ot);
}

static wmOperatorStatus sketch_write_back_exec(bContext *C, wmOperator *op)
{
  PointerRNA node_ptr = socket_items::ops::get_active_node_to_operate_on(
      C, op, SketchDimensionItemsAccessor::node_idname);
  if (node_ptr.data == nullptr) {
    return OPERATOR_CANCELLED;
  }
  bNode &node = *static_cast<bNode *>(node_ptr.data);
  bNodeTree &tree = *reinterpret_cast<bNodeTree *>(node_ptr.owner_id);
  std::string message;
  if (!sketch_node_write_back(
          *CTX_data_main(C), tree, node, CTX_data_active_object(C), message))
  {
    BKE_report(op->reports, RPT_ERROR, message.c_str());
    return OPERATOR_CANCELLED;
  }
  BKE_report(op->reports, RPT_INFO, message.c_str());
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, nullptr);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, nullptr);
  return OPERATOR_FINISHED;
}

static void NODE_OT_sketch_write_back(wmOperatorType *ot)
{
  ot->name = "Write to Sketch";
  ot->idname = "NODE_OT_sketch_write_back";
  ot->description =
      "Write the values of the node's dimensions into its sketch object and solve it there";
  ot->exec = sketch_write_back_exec;
  ot->poll = socket_items::ops::editable_node_active_poll<SketchDimensionItemsAccessor>;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  socket_items::ops::add_node_identifier_property(ot);
}

static void node_operators()
{
  socket_items::ops::make_common_operators<SketchDimensionItemsAccessor>();
  WM_operatortype_append(NODE_OT_sketch_dimensions_sync);
  WM_operatortype_append(NODE_OT_sketch_write_back);
}

/** \} */

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSketch"_ustr);
  ntype.ui_name = "Sketch";
  ntype.ui_description =
      "The solved sketch of a sketch object, for the sheet nodes that extrude or press its "
      "regions. Named dimensions of the sketch can be set from inputs";
  ntype.nclass = NODE_CLASS_INPUT;
  ntype.declare = node_declare;
  ntype.initfunc = node_init;
  bke::node_type_storage(ntype, "NodeGeometrySketch", node_free_storage, node_copy_storage);
  ntype.draw_buttons = node_layout;
  ntype.draw_buttons_ex = node_layout_ex;
  ntype.register_operators = node_operators;
  ntype.blend_write_storage_content = node_blend_write;
  ntype.blend_data_read_storage_content = node_blend_read;
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

/* -------------------------------------------------------------------- */
/** \name Sync and write back
 * \{ */

/** The sketch object set on the node's input, an original, or null. */
static Object *node_sketch_object(bNode &node)
{
  bNodeSocket *socket = bke::node_find_socket(node, SOCK_IN, "Sketch"_ustr);
  if (socket == nullptr) {
    return nullptr;
  }
  Object *ob = socket->default_value_typed<bNodeSocketValueObject>()->value;
  if (ob == nullptr || ob->data == nullptr || !ELEM(ob->type, OB_CURVES_LEGACY, OB_SURF) ||
      !BKE_sketch_id_has(static_cast<const ID *>(ob->data)))
  {
    return nullptr;
  }
  return ob;
}

static bool sync_dimensions(bNodeTree &tree, bNode &node, std::string &r_message)
{
  Object *ob = node_sketch_object(node);
  if (ob == nullptr) {
    r_message = TIP_("Set a sketch object on the node's Sketch input first");
    return false;
  }
  ::Sketch *sk = BKE_sketch_read_id(static_cast<const ID *>(ob->data), nullptr);
  if (sk == nullptr) {
    r_message = TIP_("The sketch cannot be read");
    return false;
  }
  socket_items::SocketItemsRef ref = SketchDimensionItemsAccessor::get_items_from_node(node);
  Vector<bool> taken(sk->constraints_num, false);
  Vector<bool> keep(*ref.items_num, false);
  int renamed = 0;
  /* By name first, then an item whose name is gone follows the dimension it was matched with. */
  for (const int pass : {0, 1}) {
    for (const int i : IndexRange(*ref.items_num)) {
      NodeGeometrySketchDimension &item = (*ref.items)[i];
      if (keep[i]) {
        continue;
      }
      int index = (pass == 0) ? dimension_find(*sk, item.name) : item.constraint;
      if (index < 0 || index >= sk->constraints_num || taken[index] || !is_listed(*sk, index)) {
        continue;
      }
      if (pass == 1) {
        const std::string name(constraint_name(*sk, index));
        socket_items::set_item_name_and_make_unique<SketchDimensionItemsAccessor>(
            node, item, name.c_str());
        renamed++;
      }
      taken[index] = true;
      keep[i] = true;
      item.constraint = index;
      item.kind = dimension_kind(sk->constraints[index]);
    }
  }
  int removed = 0;
  for (int i = *ref.items_num - 1; i >= 0; i--) {
    if (!keep[i]) {
      dna::array::remove_index(
          ref.items, ref.items_num, ref.active_index, i, SketchDimensionItemsAccessor::destruct_item);
      removed++;
    }
  }
  int added = 0;
  for (int index = 0; index < sk->constraints_num; index++) {
    if (taken[index] || !is_listed(*sk, index)) {
      continue;
    }
    const std::string name(constraint_name(*sk, index));
    NodeGeometrySketchDimension *item =
        socket_items::add_item_with_name<SketchDimensionItemsAccessor>(node, name.c_str());
    item->constraint = index;
    item->kind = dimension_kind(sk->constraints[index]);
    item->value = shown_value(sk->constraints[index]);
    added++;
  }
  BKE_sketch_free(sk);
  BKE_ntree_update_tag_node_property(&tree, &node);
  r_message = fmt::format(fmt::runtime(TIP_("{} dimensions: {} added, {} renamed, {} removed")),
                          *ref.items_num,
                          added,
                          renamed,
                          removed);
  return true;
}

/**
 * The value an input of `node` gives: its own when it is not linked; when linked to the group
 * input, the value of that input on `owner`'s modifier that runs `tree`. False otherwise.
 */
static bool input_value(const bNodeTree &tree,
                        const bNodeSocket &socket,
                        const Object *owner,
                        float &r_value)
{
  if (!socket.is_directly_linked()) {
    r_value = socket.default_value_typed<bNodeSocketValueFloat>()->value;
    return true;
  }
  const Span<const bNodeLink *> links = socket.directly_linked_links();
  if (links.size() != 1 || !links[0]->fromnode->is_group_input() || owner == nullptr) {
    return false;
  }
  for (ModifierData &md : listbase_typed<ModifierData>(const_cast<Object *>(owner)->modifiers)) {
    if (md.type != eModifierType_Nodes ||
        reinterpret_cast<const NodesModifierData &>(md).node_group != &tree)
    {
      continue;
    }
    /* The modifier's input values, as Python reads them. */
    PointerRNA md_ptr = RNA_pointer_create_discrete(
        const_cast<ID *>(&owner->id), RNA_NodesModifier, &md);
    const std::string path = fmt::format("properties.inputs.{}.value",
                                          links[0]->fromsock->identifier);
    PointerRNA value_ptr;
    PropertyRNA *prop = nullptr;
    if (RNA_path_resolve_property(&md_ptr, path.c_str(), &value_ptr, &prop) &&
        RNA_property_type(prop) == PROP_FLOAT)
    {
      r_value = RNA_property_float_get(&value_ptr, prop);
      return true;
    }
  }
  return false;
}

static bool write_back(bNodeTree &tree,
                       bNode &node,
                       const Object *owner,
                       std::string &r_message)
{
  Object *ob = node_sketch_object(node);
  if (ob == nullptr) {
    r_message = TIP_("Set a sketch object on the node's Sketch input first");
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (cu->editnurb != nullptr) {
    r_message = TIP_("Leave edit mode of the sketch first");
    return false;
  }
  ::Sketch *sk = BKE_sketch_read_id(&cu->id, nullptr);
  if (sk == nullptr) {
    r_message = TIP_("The sketch cannot be read");
    return false;
  }
  tree.ensure_topology_cache();
  Vector<DimensionSet> dims;
  int skipped = 0;
  socket_items::SocketItemsRef ref = SketchDimensionItemsAccessor::get_items_from_node(node);
  for (const int i : IndexRange(*ref.items_num)) {
    const NodeGeometrySketchDimension &item = (*ref.items)[i];
    const bNodeSocket *socket = node.input_by_identifier(
        UString(SketchDimensionItemsAccessor::socket_identifier_for_item(item)));
    const int index = dimension_find(*sk, item.name);
    float value = 0.0f;
    if (socket == nullptr || index < 0 || !is_dimension(sk->constraints[index]) ||
        !input_value(tree, *socket, owner, value))
    {
      skipped++;
      continue;
    }
    const SketchConstraint &c = sk->constraints[index];
    if ((c.flag & SKETCH_CONS_REFERENCE) != 0 && (c.flag & SKETCH_CONS_MEASURED) == 0) {
      skipped++;
      continue;
    }
    dims.append({index, value, item.name});
  }
  BKE_sketch_free(sk);
  if (dims.is_empty()) {
    r_message = TIP_("No dimension of the node can be written");
    return false;
  }
  std::string why;
  ::Sketch *solved = sketch_solved(*cu, dims, why);
  if (solved == nullptr) {
    r_message = why;
    return false;
  }
  ListBaseT<Nurb> built = {nullptr, nullptr};
  if (BKE_sketch_append_nurbs(solved, &built, std::max<short>(cu->resolu, 1), nullptr) < 0) {
    BKE_nurbList_free(&built);
    BKE_sketch_free(solved);
    r_message = TIP_("The solved sketch writes no curves");
    return false;
  }
  BKE_nurbList_free(&cu->nurb);
  BLI_movelisttolist(&cu->nurb, &built);
  BKE_sketch_write_id(&cu->id, solved);
  BKE_sketch_free(solved);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&ob->id, ID_RECALC_GEOMETRY);
  r_message = skipped > 0 ?
                  fmt::format(fmt::runtime(TIP_("Wrote {} dimensions to {}, {} skipped")),
                              dims.size(),
                              ob->id.name + 2,
                              skipped) :
                  fmt::format(fmt::runtime(TIP_("Wrote {} dimensions to {}")),
                              dims.size(),
                              ob->id.name + 2);
  return true;
}

/** \} */

}  // namespace node_geo_sketch_cc

StructRNA **SketchDimensionItemsAccessor::item_srna = &RNA_NodeGeometrySketchDimension;

void SketchDimensionItemsAccessor::blend_write_item(BlendWriter *writer, const ItemT &item)
{
  writer->write_string(item.name);
}

void SketchDimensionItemsAccessor::blend_read_data_item(BlendDataReader *reader, ItemT &item)
{
  BLO_read_string(reader, &item.name);
}

bool sketch_node_sync(bNodeTree &tree, bNode &node, std::string &r_message)
{
  return node_geo_sketch_cc::sync_dimensions(tree, node, r_message);
}

bool sketch_node_write_back(Main & /*bmain*/,
                            bNodeTree &tree,
                            bNode &node,
                            const Object *owner,
                            std::string &r_message)
{
  return node_geo_sketch_cc::write_back(tree, node, owner, r_message);
}

}  // namespace blender::nodes
