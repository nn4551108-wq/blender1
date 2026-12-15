/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 */

#pragma once

#include <memory>

#include "BLI_array.hh"
#include "BLI_span.hh"
#include "NOD_socket_usage_inference_fwd.hh"

namespace blender {

struct bNodeTree;
struct Main;
struct NodesModifierData;
struct NodesModifierDataBlock;
struct Object;
struct NodesModifierPackedBake;
struct NodesModifierBake;

namespace bke::bake {
struct ModifierCache;
}
namespace nodes::eval_log {
class NodesEvalLog;
}

/**
 * Rebuild the list of properties based on the sockets exposed as the modifier's node group
 * inputs. If any properties correspond to the old properties by name and type, carry over
 * the values.
 */
void MOD_nodes_update_interface(Main &bmain, Object *object, NodesModifierData *nmd);

class NodesModifierUsageInferenceCache {
 private:
  uint64_t input_values_hash_ = 0;

 public:
  Array<nodes::socket_usage_inference::SocketUsage> inputs;
  Array<nodes::socket_usage_inference::SocketUsage> outputs;

  void ensure(const Object &object, const NodesModifierData &nmd);
  void reset();
};

/**
 * Cached private node tree copy with gizmo overrides applied. The execution graph is cached on the
 * copied tree itself.
 */
struct NodesModifierGizmoOverridesCache {
  const bNodeTree *base_tree = nullptr;
  uint32_t topology_hash = 0;
  std::shared_ptr<bNodeTree> tree;
};

struct NodesModifierRuntime {
  /**
   * Contains logged information from the last evaluation.
   * This can be used to help the user to debug a node tree.
   * This is a shared pointer because we might want to keep it around in some cases after the
   * evaluation (e.g. for gizmo backpropagation).
   */
  std::shared_ptr<nodes::eval_log::NodesEvalLog> eval_log;
  /**
   * Simulation cache that is shared between original and evaluated modifiers. This allows the
   * original modifier to be removed, without also removing the simulation state which may still be
   * used by the evaluated modifier.
   */
  std::shared_ptr<bke::bake::ModifierCache> cache;
  /**
   * Cache the usage of the node group inputs and outputs to accelerate drawing the UI when no
   * properties change.
   */
  NodesModifierUsageInferenceCache usage_cache;

  /**
   * Gizmo edits to internal node sockets are stored per modifier instance instead of being written
   * to the shared node tree. This avoids tagging (and re-evaluating) every user of the tree.
   *
   * Override values are stored in `ModifierData.system_properties`. This runtime data only holds
   * the cached tree copy used for evaluation when overrides exist.
   */
  std::unique_ptr<NodesModifierGizmoOverridesCache> gizmo_overrides_cache;
};

/**
 * Store an overridden internal socket default value on the given modifier instance.
 * `values` contains 1 value for scalar sockets and 3 values for vector/rotation sockets.
 */
void gizmo_overrides_store_socket(NodesModifierData &nmd,
                                  int node_identifier,
                                  int socket_index,
                                  Span<double> values);

/**
 * Store an overridden value for a "value node" (e.g. a Value node or an Input node).
 */
void gizmo_overrides_store_value_node(NodesModifierData &nmd,
                                      int node_identifier,
                                      Span<double> values);

/** Returns true if the modifier has any stored gizmo overrides. */
bool gizmo_overrides_has_any(const NodesModifierData &nmd);

/**
 * Returns a node tree copy with all gizmo overrides applied, or null if there are no overrides.
 *
 * The returned tree is cached in the modifier runtime together with the execution graph built for
 * it. This makes the overrides independent of the shared node group, so editing them does not tag
 * every other object that uses the same node group.
 */
const bNodeTree *gizmo_overrides_tree_for_eval(const NodesModifierData &nmd);

void nodes_modifier_data_block_destruct(NodesModifierDataBlock *data_block, bool do_id_user);
void nodes_modifier_packed_bake_copy(NodesModifierBake &bake_dst,
                                     const NodesModifierBake &bake_src);
void nodes_modifier_packed_bake_free(NodesModifierPackedBake *packed_bake);
void nodes_modifier_bake_destruct(NodesModifierBake *bake, bool do_id_user);

}  // namespace blender
