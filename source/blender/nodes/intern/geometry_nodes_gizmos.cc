/* SPDX-FileCopyrightText: 2024 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 */

#include <functional>

#include "BLI_cpp_type.hh"
#include "BLI_function_ref.hh"
#include "BLI_listbase.hh"
#include "BLI_resource_scope.hh"
#include "BLI_string.hh"

#include "BKE_compositor.hh"
#include "BKE_compute_context_cache.hh"
#include "BKE_compute_contexts.hh"
#include "BKE_context.hh"
#include "BKE_node.hh"
#include "BKE_node_legacy_types.hh"
#include "BKE_node_runtime.hh"
#include "BKE_node_tree_zones.hh"
#include "BKE_object.hh"
#include "BKE_workspace.hh"

#include "NOD_geometry_nodes_gizmos.hh"
#include "NOD_inverse_eval_path.hh"
#include "NOD_partial_eval.hh"
#include "NOD_socket_usage_inference.hh"
#include "NOD_socket_value_inference.hh"

#include "DNA_layer_types.h"
#include "DNA_modifier_types.h"
#include "DNA_scene_types.h"
#include "DNA_space_types.h"
#include "DNA_windowmanager_types.h"

#include "DEG_depsgraph_query.hh"

#include "ED_node.hh"

#include "RNA_access.hh"
#include "RNA_prototypes.hh"

namespace blender::nodes::gizmos {

bool is_builtin_gizmo_node(const bNode &node)
{
  return ELEM(node.type_legacy,
              GEO_NODE_GIZMO_LINEAR,
              GEO_NODE_GIZMO_DIAL,
              GEO_NODE_GIZMO_TRANSFORM,
              CMP_NODE_GIZMO_LINEAR);
}

/**
 * Get the part of a socket value that may be edited with gizmos.
 */
static ie::ElemVariant get_gizmo_socket_elem(const bNode &node, const bNodeSocket &socket)
{
  switch (node.type_legacy) {
    case GEO_NODE_GIZMO_LINEAR: {
      return {ie::FloatElem::all()};
    }
    case GEO_NODE_GIZMO_DIAL: {
      return {ie::FloatElem::all()};
    }
    case GEO_NODE_GIZMO_TRANSFORM: {
      const auto &storage = *static_cast<const NodeGeometryTransformGizmo *>(node.storage);
      ie::MatrixElem elem;
      if (storage.flag & GEO_NODE_TRANSFORM_GIZMO_USE_TRANSLATION_ALL) {
        elem.translation = ie::VectorElem::all();
      }
      if (storage.flag &
          (GEO_NODE_TRANSFORM_GIZMO_USE_ROTATION_ALL | GEO_NODE_TRANSFORM_GIZMO_USE_SCALE_ALL))
      {
        elem.rotation = ie::RotationElem::all();
        elem.scale = ie::VectorElem::all();
      }
      return {elem};
    }
    case CMP_NODE_GIZMO_LINEAR: {
      ie::VectorElem elem;
      elem.x = ie::FloatElem::all();
      elem.y = ie::FloatElem::all();
      return {elem};
    }
  }
  const eNodeSocketDatatype socket_type = socket.type;
  if (std::optional<ie::ElemVariant> elem = ie::get_elem_variant_for_socket_type(socket_type)) {
    elem->set_all();
    return *elem;
  }
  BLI_assert_unreachable();
  return {};
}

static TreeGizmoPropagation build_tree_gizmo_propagation(bNodeTree &tree)
{
  BLI_assert(!tree.has_available_link_cycle());

  TreeGizmoPropagation gizmo_propagation;

  struct GizmoInput {
    const bNodeSocket *gizmo_socket;
    /* For multi-input sockets we start propagation at the origin socket. */
    const bNodeSocket *propagation_start_socket;
    ie::ElemVariant elem;
  };

  /* Gather all gizmo inputs so that we can find their inverse evaluation targets afterwards. */
  Vector<GizmoInput> all_gizmo_inputs;
  for (const bNode *node : tree.all_nodes()) {
    if (node->is_muted()) {
      continue;
    }
    if (node->is_group()) {
      if (!node->id) {
        continue;
      }
      const bNodeTree &group = *reinterpret_cast<const bNodeTree *>(node->id);
      if (!group.runtime->gizmo_propagation) {
        continue;
      }
      const TreeGizmoPropagation &group_gizmo_propagation = *group.runtime->gizmo_propagation;
      for (const ie::GroupInputElem &group_input_elem :
           group_gizmo_propagation.gizmo_inputs_by_group_inputs.keys())
      {
        const bNodeSocket &input_socket = node->input_socket(group_input_elem.group_input_index);
        all_gizmo_inputs.append({&input_socket, &input_socket, group_input_elem.elem});
      }
    }
    if (is_builtin_gizmo_node(*node)) {
      gizmo_propagation.gizmo_nodes.append(node);
      const bNodeSocket &gizmo_input_socket = node->input_socket(0);
      gizmo_propagation.gizmo_endpoint_sockets.add(&gizmo_input_socket);
      const ie::ElemVariant elem = get_gizmo_socket_elem(*node, gizmo_input_socket);
      for (const bNodeLink *link : gizmo_input_socket.directly_linked_links()) {
        if (!link->is_used()) {
          continue;
        }
        all_gizmo_inputs.append({&gizmo_input_socket, link->fromsock, elem});
      }
    }
  }

  /* Find the local gizmo targets for all gizmo inputs. */
  for (const GizmoInput &gizmo_input : all_gizmo_inputs) {
    gizmo_propagation.gizmo_endpoint_sockets.add(gizmo_input.gizmo_socket);
    const ie::SocketElem gizmo_input_socket_elem{gizmo_input.gizmo_socket, gizmo_input.elem};
    /* The conversion is necessary when e.g. connecting a Rotation directly to the matrix input of
     * the Transform Gizmo node. */
    const std::optional<ie::ElemVariant> converted_elem = ie::convert_socket_elem(
        *gizmo_input.gizmo_socket, *gizmo_input.propagation_start_socket, gizmo_input.elem);
    if (!converted_elem) {
      continue;
    }
    const ie::LocalInverseEvalTargets targets = ie::find_local_inverse_eval_targets(
        tree, {gizmo_input.propagation_start_socket, *converted_elem});
    const bool has_target = !targets.input_sockets.is_empty() ||
                            !targets.group_inputs.is_empty() || !targets.value_nodes.is_empty();
    if (!has_target) {
      continue;
    }
    /* Remember all the gizmo targets for quick lookup later on. */
    for (const ie::SocketElem &input_socket : targets.input_sockets) {
      gizmo_propagation.gizmo_inputs_by_node_inputs.add(input_socket, gizmo_input_socket_elem);
      gizmo_propagation.gizmo_endpoint_sockets.add(input_socket.socket);
    }
    for (const ie::ValueNodeElem &value_node : targets.value_nodes) {
      gizmo_propagation.gizmo_inputs_by_value_nodes.add(value_node, gizmo_input_socket_elem);
      gizmo_propagation.gizmo_endpoint_sockets.add(&value_node.node->output_socket(0));
    }
    for (const ie::GroupInputElem &group_input : targets.group_inputs) {
      gizmo_propagation.gizmo_inputs_by_group_inputs.add(group_input, gizmo_input_socket_elem);
      for (const bNode *group_input_node : tree.group_input_nodes()) {
        gizmo_propagation.gizmo_endpoint_sockets.add(
            &group_input_node->output_socket(group_input.group_input_index));
      }
    }
  }

  return gizmo_propagation;
}

bool update_tree_gizmo_propagation(bNodeTree &tree)
{
  tree.ensure_topology_cache();

  if (tree.has_available_link_cycle()) {
    const bool changed = tree.runtime->gizmo_propagation != nullptr;
    tree.runtime->gizmo_propagation.reset();
    return changed;
  }

  TreeGizmoPropagation new_gizmo_propagation = build_tree_gizmo_propagation(tree);
  const bool changed = tree.runtime->gizmo_propagation ?
                           *tree.runtime->gizmo_propagation != new_gizmo_propagation :
                           true;
  tree.runtime->gizmo_propagation = std::make_unique<TreeGizmoPropagation>(
      std::move(new_gizmo_propagation));
  return changed;
}

static void foreach_gizmo_for_input(const ie::SocketElem &input_socket,
                                    bke::ComputeContextCache &compute_context_cache,
                                    const ComputeContext *compute_context,
                                    const bNodeTree &tree,
                                    const ForeachGizmoInModifierFn fn);

static void foreach_gizmo_for_group_input(const bNodeTree &tree,
                                          const ie::GroupInputElem &group_input,
                                          bke::ComputeContextCache &compute_context_cache,
                                          const ComputeContext *compute_context,
                                          const ForeachGizmoInModifierFn fn)
{
  const TreeGizmoPropagation &gizmo_propagation = *tree.runtime->gizmo_propagation;
  for (const ie::SocketElem &gizmo_input :
       gizmo_propagation.gizmo_inputs_by_group_inputs.lookup(group_input))
  {
    foreach_gizmo_for_input(gizmo_input, compute_context_cache, compute_context, tree, fn);
  }
}

static void foreach_gizmo_for_input(const ie::SocketElem &input_socket,
                                    bke::ComputeContextCache &compute_context_cache,
                                    const ComputeContext *compute_context,
                                    const bNodeTree &tree,
                                    const ForeachGizmoInModifierFn fn)
{
  const bke::bNodeTreeZones *zones = tree.zones();
  if (!zones) {
    /* There are invalid zones. */
    return;
  }
  const bNode &node = input_socket.socket->owner_node();
  if (zones->get_zone_by_node(node.identifier) != nullptr) {
    /* Gizmos in zones are not supported yet. */
    return;
  }
  if (is_builtin_gizmo_node(node)) {
    if (node.is_muted()) {
      return;
    }
    /* Found an actual built-in gizmo node. */
    fn(*compute_context, node, *input_socket.socket);
    return;
  }
  if (node.is_group()) {
    const bNodeTree &group = *reinterpret_cast<const bNodeTree *>(node.id);
    group.ensure_topology_cache();
    const ComputeContext &group_compute_context = compute_context_cache.for_group_node(
        compute_context, node.identifier, &tree);
    foreach_gizmo_for_group_input(
        group,
        ie::GroupInputElem{input_socket.socket->index(), input_socket.elem},
        compute_context_cache,
        &group_compute_context,
        fn);
  }
}

static void collect_used_gizmo_inputs(const TreeGizmoPropagation &gizmo_propagation,
                                      Set<ie::SocketElem> &used_gizmo_inputs)
{
  /* Check gizmos on value nodes. */
  for (auto &&item : gizmo_propagation.gizmo_inputs_by_value_nodes.items()) {
    const bNode &node = *item.key.node;
    const bNodeSocket &output_socket = node.output_socket(0);
    if (node.is_selected() || (output_socket.flag & SOCK_GIZMO_PIN)) {
      used_gizmo_inputs.add_multiple(item.value);
      continue;
    }
    for (const ie::SocketElem &socket_elem : item.value) {
      if (socket_elem.socket->owner_node().is_selected()) {
        used_gizmo_inputs.add(socket_elem);
      }
    }
  }
  /* Check gizmos on input sockets. */
  for (auto &&item : gizmo_propagation.gizmo_inputs_by_node_inputs.items()) {
    const bNodeSocket &socket = *item.key.socket;
    if (socket.is_inactive()) {
      continue;
    }
    const bNode &node = socket.owner_node();
    if (node.is_selected() || (socket.flag & SOCK_GIZMO_PIN)) {
      used_gizmo_inputs.add_multiple(item.value);
      continue;
    }
    for (const ie::SocketElem &socket_elem : item.value) {
      if (socket_elem.socket->owner_node().is_selected()) {
        used_gizmo_inputs.add(socket_elem);
      }
    }
  }
  /* Check built-in gizmo nodes. */
  for (const bNode *gizmo_node : gizmo_propagation.gizmo_nodes) {
    if (gizmo_node->is_muted()) {
      continue;
    }
    const bNodeSocket &gizmo_input_socket = gizmo_node->input_socket(0);
    if (gizmo_node->is_selected() || (gizmo_input_socket.flag & SOCK_GIZMO_PIN)) {
      used_gizmo_inputs.add(
          {&gizmo_input_socket, *ie::get_elem_variant_for_socket_type(gizmo_input_socket.type)});
    }
  }
}

static void foreach_active_gizmo_in_open_node_editor(
    const SpaceNode &snode,
    const Object *object_filter,
    const NodesModifierData *nmd_filter,
    bke::ComputeContextCache &compute_context_cache,
    const ForeachGizmoFn fn)
{
  if (snode.nodetree == nullptr) {
    return;
  }
  if (snode.edittree == nullptr || !snode.edittree->runtime->gizmo_propagation) {
    return;
  }
  const std::optional<ed::space_node::ObjectAndModifier> object_and_modifier =
      ed::space_node::get_geometry_nodes_modifier_for_node_editor(snode);
  if (!object_and_modifier) {
    return;
  }
  if (object_filter) {
    if (object_and_modifier->object != object_filter) {
      return;
    }
  }
  if (nmd_filter) {
    if (object_and_modifier->nmd != nmd_filter) {
      return;
    }
  }

  const Object &object = *object_and_modifier->object;
  const NodesModifierData &nmd = *object_and_modifier->nmd;

  if (!(nmd.modifier.mode & eModifierMode_Realtime)) {
    /* Disabled modifiers can't have gizmos currently. */
    return;
  }

  const ComputeContext *current_compute_context = ed::space_node::compute_context_for_edittree(
      snode, compute_context_cache);
  if (!current_compute_context) {
    return;
  }

  snode.edittree->ensure_topology_cache();
  const TreeGizmoPropagation &gizmo_propagation = *snode.edittree->runtime->gizmo_propagation;
  Set<ie::SocketElem> used_gizmo_inputs;
  collect_used_gizmo_inputs(gizmo_propagation, used_gizmo_inputs);
  for (const ie::SocketElem &gizmo_input : used_gizmo_inputs) {
    foreach_gizmo_for_input(gizmo_input,
                            compute_context_cache,
                            current_compute_context,
                            *snode.edittree,
                            [&](const ComputeContext &compute_context,
                                const bNode &gizmo_node,
                                const bNodeSocket &gizmo_socket) {
                              fn(object, nmd, compute_context, gizmo_node, gizmo_socket);
                            });
  }
}

static void foreach_open_space_node(const wmWindowManager &wm,
                                    const FunctionRef<void(const SpaceNode &)> fn)
{
  for (const wmWindow &window : wm.windows) {
    const bScreen *active_screen = BKE_workspace_active_screen_get(window.workspace_hook);
    if (active_screen == nullptr) {
      continue;
    }
    Vector<const bScreen *> screens = {active_screen};
    if (ELEM(active_screen->state, SCREENMAXIMIZED, SCREENFULL)) {
      const ScrArea *area = active_screen->areabase.first();
      screens.append(area->full);
    }
    for (const bScreen *screen : screens) {
      for (const ScrArea &area : screen->areabase) {
        const SpaceLink *sl = area.spacedata.first_as<SpaceLink>();
        if (sl == nullptr || sl->spacetype != SPACE_NODE) {
          continue;
        }
        fn(*reinterpret_cast<const SpaceNode *>(sl));
      }
    }
  }
}

static void foreach_active_gizmo_in_open_editors(const wmWindowManager &wm,
                                                 const Object *object_filter,
                                                 const NodesModifierData *nmd_filter,
                                                 bke::ComputeContextCache &compute_context_cache,
                                                 const ForeachGizmoFn fn)
{
  foreach_open_space_node(wm, [&](const SpaceNode &snode) {
    foreach_active_gizmo_in_open_node_editor(
        snode, object_filter, nmd_filter, compute_context_cache, fn);
  });
}

static void foreach_active_gizmo_exposed_to_group_inputs(
    const bNodeTree &tree,
    const Vector<InferenceValue> &input_values,
    const ComputeContext &root_compute_context,
    bke::ComputeContextCache &compute_context_cache,
    const ForeachGizmoInModifierFn fn)
{
  ResourceScope scope;
  const auto get_input_value = [&](const int group_input_i) {
    return input_values[group_input_i];
  };
  SocketValueInferencer value_inferencer{tree, scope, compute_context_cache, get_input_value};
  socket_usage_inference::SocketUsageInferencer usage_inferencer(
      tree, scope, value_inferencer, compute_context_cache);

  const TreeGizmoPropagation &gizmo_propagation = *tree.runtime->gizmo_propagation;
  for (auto &&item : gizmo_propagation.gizmo_inputs_by_group_inputs.items()) {
    const ie::GroupInputElem &group_input_elem = item.key;
    if (item.value.is_empty()) {
      continue;
    }
    if (!usage_inferencer.is_group_input_used(group_input_elem.group_input_index)) {
      continue;
    }
    for (const ie::SocketElem &socket_elem : item.value) {
      foreach_gizmo_for_input(
          socket_elem, compute_context_cache, &root_compute_context, tree, fn);
    }
  }
}

static void foreach_active_gizmo_exposed_to_modifier(
    const Object &object,
    const NodesModifierData &nmd,
    bke::ComputeContextCache &compute_context_cache,
    const ForeachGizmoInModifierFn fn)
{
  if (!nmd.node_group || ID_MISSING(nmd.node_group)) {
    return;
  }
  const bNodeTree &tree = *nmd.node_group;
  if (!tree.runtime->gizmo_propagation) {
    return;
  }

  tree.ensure_interface_cache();
  PointerRNA nmd_ptr = RNA_pointer_create_discrete(
      const_cast<ID *>(&object.id), RNA_NodesModifier, const_cast<NodesModifierData *>(&nmd));
  PointerRNA properties_ptr = RNA_pointer_get(&nmd_ptr, "properties");

  ResourceScope scope;
  const Vector<InferenceValue> input_values = get_input_inference_values(
      ValueInferenceContext::GeometryNodesModifier, *nmd.node_group, properties_ptr, scope);

  const ComputeContext &object_context = compute_context_cache.for_data_block(nullptr, object.id);
  const ComputeContext &root_compute_context = compute_context_cache.for_geometry_nodes_modifier(
      &object_context, nmd);
  foreach_active_gizmo_exposed_to_group_inputs(
      tree, input_values, root_compute_context, compute_context_cache, fn);
}

void foreach_active_gizmo_in_modifier(const Object &object,
                                      const NodesModifierData &nmd,
                                      const wmWindowManager &wm,
                                      bke::ComputeContextCache &compute_context_cache,
                                      const ForeachGizmoInModifierFn fn)
{
  if (!nmd.node_group || ID_MISSING(nmd.node_group)) {
    return;
  }

  foreach_active_gizmo_in_open_editors(wm,
                                       &object,
                                       &nmd,
                                       compute_context_cache,
                                       [&](const Object &object_with_gizmo,
                                           const NodesModifierData &nmd_with_gizmo,
                                           const ComputeContext &compute_context,
                                           const bNode &gizmo_node,
                                           const bNodeSocket &gizmo_socket) {
                                         BLI_assert(&object == &object_with_gizmo);
                                         BLI_assert(&nmd == &nmd_with_gizmo);
                                         UNUSED_VARS_NDEBUG(object_with_gizmo, nmd_with_gizmo);
                                         fn(compute_context, gizmo_node, gizmo_socket);
                                       });

  foreach_active_gizmo_exposed_to_modifier(object, nmd, compute_context_cache, fn);
}

void foreach_active_gizmo(const bContext &C,
                          bke::ComputeContextCache &compute_context_cache,
                          const ForeachGizmoFn fn)
{
  const wmWindowManager *wm = CTX_wm_manager(&C);
  if (!wm) {
    return;
  }
  foreach_active_gizmo_in_open_editors(*wm, nullptr, nullptr, compute_context_cache, fn);

  if (const Base *active_base = CTX_data_active_base(&C)) {
    if (!(active_base->flag & BASE_SELECTED)) {
      return;
    }
    Object *active_object = active_base->object;

    if (const ModifierData *md = BKE_object_active_modifier(active_object)) {
      if (!(md->mode & eModifierMode_Realtime)) {
        return;
      }
      if (md->type == eModifierType_Nodes) {
        const NodesModifierData &nmd = *reinterpret_cast<const NodesModifierData *>(md);
        foreach_active_gizmo_exposed_to_modifier(
            *active_object,
            nmd,
            compute_context_cache,
            [&](const ComputeContext &compute_context,
                const bNode &gizmo_node,
                const bNodeSocket &gizmo_socket) {
              fn(*active_object, nmd, compute_context, gizmo_node, gizmo_socket);
            });
      }
    }
  }
}

/* -------------------------------------------------------------------- */
/** \name Compositor Scene Effects
 * \{ */

static const bNodeTree *scene_effect_gizmo_tree(const SceneCompositorEffect &effect)
{
  if (effect.node_group == nullptr || ID_MISSING(effect.node_group)) {
    return nullptr;
  }
  if (!bke::compositor::is_effect_enabled(effect, bke::compositor::ExecutionMode::Preview)) {
    return nullptr;
  }
  const bNodeTree *tree = DEG_get_original(effect.node_group);
  if (tree == nullptr || ID_MISSING(tree) || tree->runtime->gizmo_propagation == nullptr) {
    return nullptr;
  }
  return tree;
}

static void foreach_active_compositor_gizmo_in_open_node_editor(
    const SpaceNode &snode,
    const Scene *scene_filter,
    const SceneCompositorEffect *effect_filter,
    bke::ComputeContextCache &compute_context_cache,
    const ForeachCompositorGizmoFn fn)
{
  if (snode.edittree == nullptr || snode.edittree->type != NTREE_COMPOSIT) {
    return;
  }
  if (!snode.edittree->runtime->gizmo_propagation) {
    return;
  }
  const std::optional<ed::space_node::SceneAndCompositorEffect> scene_and_effect =
      ed::space_node::get_scene_compositor_effect_for_node_editor(snode);
  if (!scene_and_effect) {
    return;
  }
  const Scene &scene = *scene_and_effect->scene;
  const SceneCompositorEffect &effect = *scene_and_effect->effect;
  if (scene_filter && &scene != scene_filter) {
    return;
  }
  if (effect_filter && !STREQ(effect.name, effect_filter->name)) {
    return;
  }
  if (scene_effect_gizmo_tree(effect) == nullptr) {
    return;
  }
  const ComputeContext *current_compute_context = ed::space_node::compute_context_for_edittree(
      snode, compute_context_cache);
  if (!current_compute_context) {
    return;
  }

  snode.edittree->ensure_topology_cache();
  const TreeGizmoPropagation &gizmo_propagation = *snode.edittree->runtime->gizmo_propagation;
  Set<ie::SocketElem> used_gizmo_inputs;
  collect_used_gizmo_inputs(gizmo_propagation, used_gizmo_inputs);

  for (const ie::SocketElem &gizmo_input : used_gizmo_inputs) {
    foreach_gizmo_for_input(
        gizmo_input,
        compute_context_cache,
        current_compute_context,
        *snode.edittree,
        [&](const ComputeContext &compute_context,
            const bNode &gizmo_node,
            const bNodeSocket &gizmo_socket) {
          fn(scene, effect, compute_context, gizmo_node, gizmo_socket);
        });
  }
}

static void foreach_active_gizmo_exposed_to_scene_effect(
    const Scene &scene,
    const SceneCompositorEffect &effect,
    bke::ComputeContextCache &compute_context_cache,
    const ForeachCompositorGizmoFn fn)
{
  const bNodeTree *tree_ptr = scene_effect_gizmo_tree(effect);
  if (tree_ptr == nullptr) {
    return;
  }
  const bNodeTree &tree = *tree_ptr;
  tree.ensure_interface_cache();
  PointerRNA effect_ptr = RNA_pointer_create_discrete(
      const_cast<ID *>(&scene.id),
      RNA_SceneCompositorEffect,
      const_cast<SceneCompositorEffect *>(&effect));
  PointerRNA properties_ptr = RNA_pointer_get(&effect_ptr, "properties");

  ResourceScope scope;
  const Vector<InferenceValue> input_values = get_input_inference_values(
      ValueInferenceContext::CompositorSceneEffect, tree, properties_ptr, scope);

  const ComputeContext &scene_context = compute_context_cache.for_data_block(nullptr, scene.id);
  const ComputeContext &root_compute_context = compute_context_cache.for_scene_compositor_effect(
      &scene_context, effect);
  foreach_active_gizmo_exposed_to_group_inputs(
      tree,
      input_values,
      root_compute_context,
      compute_context_cache,
      [&](const ComputeContext &compute_context,
          const bNode &gizmo_node,
          const bNodeSocket &gizmo_socket) {
        fn(scene, effect, compute_context, gizmo_node, gizmo_socket);
      });
}

static std::optional<const ComputeContext *> rebuild_group_context_chain_on_null_root(
    const ComputeContext *context, bke::ComputeContextCache &compute_context_cache)
{
  if (context == nullptr) {
    return static_cast<const ComputeContext *>(nullptr);
  }
  if (const auto *group_context = dynamic_cast<const bke::GroupNodeComputeContext *>(context)) {
    const std::optional<const ComputeContext *> new_parent =
        rebuild_group_context_chain_on_null_root(context->parent(), compute_context_cache);
    if (!new_parent.has_value()) {
      return std::nullopt;
    }
    return static_cast<const ComputeContext *>(&compute_context_cache.for_group_node(
        *new_parent, group_context->node_id(), group_context->tree()));
  }
  if (dynamic_cast<const bke::SceneCompositorEffectComputeContext *>(context) != nullptr ||
      dynamic_cast<const bke::DataBlockComputeContext *>(context) != nullptr)
  {
    return static_cast<const ComputeContext *>(nullptr);
  }
  /* Other contexts (e.g. zones) are not supported for gizmos. */
  return std::nullopt;
}

static std::optional<bke::SocketValueVariant> inference_value_to_socket_value(
    const bNodeSocket &socket, const InferenceValue &value)
{
  if (!value.is_primitive_value()) {
    return std::nullopt;
  }
  const CPPType *type = socket.typeinfo->base_cpp_type;
  if (type == nullptr) {
    return std::nullopt;
  }
  bke::SocketValueVariant variant;
  void *dst = variant.allocate_single(*type);
  type->copy_construct(value.get_primitive_ptr(), dst);
  return variant;
}

static const bNodeTree &get_effect_tree(const SceneCompositorEffect &effect)
{
  BLI_assert(effect.node_group != nullptr && !ID_MISSING(effect.node_group));
  return *effect.node_group;
}

struct CompositorGizmoValues::Impl {
  const bNodeTree &tree;
  eval_log::NodesEvalLog *eval_log;
  bke::ComputeContextCache compute_context_cache;
  Vector<InferenceValue> input_values;
  std::function<InferenceValue(int group_input_i)> group_input_value_fn;
  ResourceScope scope;
  std::unique_ptr<SocketValueInferencer> value_inferencer;
  const ComputeContext *root_compute_context = nullptr;

  Impl(const Scene &scene,
       const SceneCompositorEffect &effect,
       eval_log::NodesEvalLog *eval_log)
      : tree(get_effect_tree(effect)), eval_log(eval_log)
  {
    tree.ensure_topology_cache();
    tree.ensure_interface_cache();
    PointerRNA effect_ptr = RNA_pointer_create_discrete(
        const_cast<ID *>(&scene.id),
        RNA_SceneCompositorEffect,
        const_cast<SceneCompositorEffect *>(&effect));
    PointerRNA properties_ptr = RNA_pointer_get(&effect_ptr, "properties");
    input_values = get_input_inference_values(
        ValueInferenceContext::CompositorSceneEffect, tree, properties_ptr, scope);
    group_input_value_fn = [this](const int group_input_i) {
      return input_values[group_input_i];
    };
    value_inferencer = std::make_unique<SocketValueInferencer>(
        tree, scope, compute_context_cache, group_input_value_fn, std::nullopt, true);
    const ComputeContext &scene_context = compute_context_cache.for_data_block(nullptr, scene.id);
    root_compute_context = &compute_context_cache.for_scene_compositor_effect(&scene_context,
                                                                             effect);
  }

  std::optional<bke::SocketValueVariant> get_value(const SocketInContext &socket)
  {
    if (socket.socket == nullptr) {
      return std::nullopt;
    }
    const std::optional<const ComputeContext *> inference_context =
        rebuild_group_context_chain_on_null_root(socket.context, compute_context_cache);
    if (inference_context.has_value()) {
      const InferenceValue value = value_inferencer->get_socket_value(
          {*inference_context, socket.socket});
      if (std::optional<bke::SocketValueVariant> variant = inference_value_to_socket_value(
              *socket.socket, value))
      {
        return variant;
      }
    }
    if (eval_log == nullptr) {
      return std::nullopt;
    }
    const ComputeContext *log_context = socket.context ? socket.context : root_compute_context;
    if (log_context == nullptr) {
      return std::nullopt;
    }
    eval_log::NodeTreeLog &tree_log = eval_log->get_tree_log(log_context->hash());
    tree_log.ensure_socket_values();
    return ie::get_logged_socket_value(tree_log, *socket.socket);
  }

  const eval_log::ImageInfoLog *find_image_log(const ComputeContext &context,
                                               const bNodeSocket &image_socket)
  {
    if (eval_log == nullptr) {
      return nullptr;
    }
    eval_log::NodeTreeLog &tree_log = eval_log->get_tree_log(context.hash());
    tree_log.ensure_socket_values();
    return dynamic_cast<const eval_log::ImageInfoLog *>(
        tree_log.find_socket_value_log(image_socket));
  }

  std::optional<float3x3> get_image_transform(const ComputeContext &gizmo_context)
  {
    if (eval_log == nullptr) {
      return std::nullopt;
    }
    /* Gizmo values are pixels relative to the center of the image produced by the node group or
     * scene effect that contains the gizmo. Use the transform of that output image, which includes
     * transformations done by previous transform nodes. */
    const bNodeTree *gizmo_tree = &tree;
    if (const auto *group_context = dynamic_cast<const bke::GroupNodeComputeContext *>(
            &gizmo_context))
    {
      const bNode *group_node = group_context->node();
      if (group_node == nullptr || group_node->id == nullptr) {
        return std::nullopt;
      }
      gizmo_tree = reinterpret_cast<const bNodeTree *>(group_node->id);
    }
    else if (dynamic_cast<const bke::SceneCompositorEffectComputeContext *>(&gizmo_context) ==
                 nullptr &&
             dynamic_cast<const bke::DataBlockComputeContext *>(&gizmo_context) == nullptr)
    {
      /* Gizmos in zones are not supported. */
      return std::nullopt;
    }

    gizmo_tree->ensure_topology_cache();
    const bNode *group_output_node = gizmo_tree->group_output_node();
    if (group_output_node == nullptr) {
      return std::nullopt;
    }
    const Span<const bNodeSocket *> input_sockets = group_output_node->input_sockets();
    /* The last input socket is the virtual extend socket. */
    if (input_sockets.size() < 2) {
      return std::nullopt;
    }
    if (const eval_log::ImageInfoLog *image_log = this->find_image_log(gizmo_context,
                                                                       *input_sockets[0]))
    {
      return image_log->transformation;
    }
    return std::nullopt;
  }
};

CompositorGizmoValues::CompositorGizmoValues(const Scene &scene,
                                             const SceneCompositorEffect &effect,
                                             eval_log::NodesEvalLog *eval_log)
    : impl_(std::make_unique<Impl>(scene, effect, eval_log))
{
}

CompositorGizmoValues::~CompositorGizmoValues() = default;

std::optional<bke::SocketValueVariant> CompositorGizmoValues::get_value(
    const SocketInContext &socket)
{
  return impl_->get_value(socket);
}

std::optional<float3x3> CompositorGizmoValues::get_image_transform(
    const ComputeContext &gizmo_context)
{
  return impl_->get_image_transform(gizmo_context);
}

/** \} */

void foreach_active_compositor_gizmo(const bContext &C,
                                     const Scene &scene,
                                     bke::ComputeContextCache &compute_context_cache,
                                     const ForeachCompositorGizmoFn fn)
{
  const wmWindowManager *wm = CTX_wm_manager(&C);
  if (wm) {
    foreach_open_space_node(*wm, [&](const SpaceNode &snode) {
      foreach_active_compositor_gizmo_in_open_node_editor(
          snode, &scene, nullptr, compute_context_cache, fn);
    });
  }

  if (const SceneCompositorEffect *active_effect = bke::compositor::get_active_effect(scene)) {
    foreach_active_gizmo_exposed_to_scene_effect(
        scene, *active_effect, compute_context_cache, fn);
  }
}

void foreach_compute_context_on_gizmo_path(const ComputeContext &gizmo_context,
                                           const bNode &gizmo_node,
                                           const bNodeSocket &gizmo_socket,
                                           FunctionRef<void(const ComputeContext &context)> fn)
{
  ie::foreach_element_on_inverse_eval_path(
      gizmo_context, {&gizmo_socket, get_gizmo_socket_elem(gizmo_node, gizmo_socket)}, fn, {});
}

void foreach_socket_on_gizmo_path(
    const ComputeContext &gizmo_context,
    const bNode &gizmo_node,
    const bNodeSocket &gizmo_socket,
    FunctionRef<void(
        const ComputeContext &context, const bNodeSocket &socket, const ie::ElemVariant &elem)> fn)
{
  ie::foreach_element_on_inverse_eval_path(
      gizmo_context, {&gizmo_socket, get_gizmo_socket_elem(gizmo_node, gizmo_socket)}, {}, fn);
}

ie::ElemVariant get_editable_gizmo_elem(const ComputeContext &gizmo_context,
                                        const bNode &gizmo_node,
                                        const bNodeSocket &gizmo_socket)
{
  std::optional<ie::ElemVariant> found_elem = ie::get_elem_variant_for_socket_type(
      gizmo_socket.type);
  BLI_assert(found_elem.has_value());

  ie::foreach_element_on_inverse_eval_path(
      gizmo_context,
      {&gizmo_socket, get_gizmo_socket_elem(gizmo_node, gizmo_socket)},
      {},
      [&](const ComputeContext &context, const bNodeSocket &socket, const ie::ElemVariant &elem) {
        if (context.hash() == gizmo_context.hash() && &socket == &gizmo_socket) {
          found_elem->merge(elem);
        }
      });

  return *found_elem;
}

static Vector<ie::SocketToUpdate> gather_gizmo_socket_updates(
    const ComputeContext &gizmo_context,
    const bNodeSocket &gizmo_socket,
    const FunctionRef<std::optional<bke::SocketValueVariant>(const SocketInContext &)> get_value_fn,
    const FunctionRef<void(bke::SocketValueVariant &value)> apply_on_gizmo_value_fn)
{
  Vector<ie::SocketToUpdate> sockets_to_update;

  const bNodeTree &gizmo_node_tree = gizmo_socket.owner_tree();
  gizmo_node_tree.ensure_topology_cache();

  /* Gather all sockets to update together with their new values. */
  for (const bNodeLink *link : gizmo_socket.directly_linked_links()) {
    if (!link->is_used()) {
      continue;
    }
    if (link->fromnode->is_dangling_reroute()) {
      continue;
    }
    const std::optional<bke::SocketValueVariant> old_value = get_value_fn(
        {&gizmo_context, link->fromsock});
    if (!old_value) {
      continue;
    }
    const std::optional<bke::SocketValueVariant> old_value_converted =
        ie::convert_single_socket_value(*link->fromsock, *link->tosock, *old_value);
    if (!old_value_converted) {
      continue;
    }
    bke::SocketValueVariant new_value = *old_value_converted;
    apply_on_gizmo_value_fn(new_value);

    sockets_to_update.append({&gizmo_context, &gizmo_socket, link, new_value});
  }

  return sockets_to_update;
}

void apply_gizmo_change(
    bContext &C,
    Object &object,
    NodesModifierData &nmd,
    eval_log::NodesEvalLog &eval_log,
    const ComputeContext &gizmo_context,
    const bNodeSocket &gizmo_socket,
    const FunctionRef<void(bke::SocketValueVariant &value)> apply_on_gizmo_value_fn)
{
  const auto get_logged_value =
      [&eval_log](const SocketInContext &socket) -> std::optional<bke::SocketValueVariant> {
    if (!socket.context) {
      return std::nullopt;
    }
    eval_log::NodeTreeLog &tree_log = eval_log.get_tree_log(socket.context->hash());
    tree_log.ensure_socket_values();
    return ie::get_logged_socket_value(tree_log, *socket.socket);
  };

  const Vector<ie::SocketToUpdate> sockets_to_update = gather_gizmo_socket_updates(
      gizmo_context, gizmo_socket, get_logged_value, apply_on_gizmo_value_fn);

  /* Actually backpropagate the socket values. */
  ie::backpropagate_socket_values(C, object, nmd, eval_log, sockets_to_update);
}

void apply_gizmo_change(
    bContext &C,
    Scene &scene,
    SceneCompositorEffect &effect,
    eval_log::NodesEvalLog *eval_log,
    const ComputeContext &gizmo_context,
    const bNodeSocket &gizmo_socket,
    const FunctionRef<void(bke::SocketValueVariant &value)> apply_on_gizmo_value_fn)
{
  CompositorGizmoValues values{scene, effect, eval_log};
  const auto get_value = [&](const SocketInContext &socket) { return values.get_value(socket); };

  const Vector<ie::SocketToUpdate> sockets_to_update = gather_gizmo_socket_updates(
      gizmo_context, gizmo_socket, get_value, apply_on_gizmo_value_fn);

  /* Actually backpropagate the socket values. */
  ie::backpropagate_socket_values(C, scene, effect, get_value, sockets_to_update);
}

bool value_node_has_gizmo(const bNodeTree &tree, const bNode &node)
{
  BLI_assert(partial_eval::is_supported_value_node(node));
  if (!tree.runtime->gizmo_propagation) {
    return false;
  }
  return tree.runtime->gizmo_propagation->gizmo_endpoint_sockets.contains(&node.output_socket(0));
}

}  // namespace blender::nodes::gizmos
