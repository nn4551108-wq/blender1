/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * The storage every sheet node has (#NodeGeometrySheet, GN5 of
 * memo/geometry_nodes_port_plan.md): made, copied, freed, written and read.
 */

#include "DNA_curve_types.h"
#include "DNA_node_types.h"

#include "BLI_listbase.hh"
#include "BKE_curve.hh"

#include "BLO_read_write.hh"

#include "node_geometry_sheet.hh"

namespace blender::nodes::sheet_node {

static void node_init(bNodeTree * /*tree*/, bNode *node)
{
  node->storage = MEM_new<NodeGeometrySheet>(__func__);
}

template<typename T> static void copy_list(ListBaseT<T> &dst, const ListBaseT<T> &src)
{
  BLI_listbase_clear(&dst);
  for (const T &item : listbase_typed<const T>(src)) {
    T *copy = MEM_callocN<T>(__func__);
    *copy = item;
    copy->next = nullptr;
    copy->prev = nullptr;
    BLI_addtail(&dst, copy);
  }
}

static void node_free_storage(bNode *node)
{
  NodeGeometrySheet *storage = static_cast<NodeGeometrySheet *>(node->storage);
  if (storage == nullptr) {
    return;
  }
  BLI_freelistN(&storage->refs);
  BLI_freelistN(&storage->regions);
  if (storage->construction != nullptr) {
    BKE_curve_hist_step_free(storage->construction);
  }
  MEM_SAFE_FREE(storage->elem_ids);
  MEM_delete(storage);
}

static void node_copy_storage(bNodeTree * /*dst_tree*/, bNode *dst_node, const bNode *src_node)
{
  const NodeGeometrySheet &src = *static_cast<const NodeGeometrySheet *>(src_node->storage);
  NodeGeometrySheet *dst = MEM_new<NodeGeometrySheet>(__func__, dna::shallow_copy(src));
  copy_list(dst->refs, src.refs);
  copy_list(dst->regions, src.regions);
  dst->elem_ids = src.elem_ids ? static_cast<int *>(MEM_dupallocN(src.elem_ids)) : nullptr;
  if (src.construction != nullptr) {
    dst->construction = MEM_callocN<CurveHistStep>(__func__);
    *dst->construction = *src.construction;
    copy_list(dst->construction->inputs, src.construction->inputs);
    copy_list(dst->construction->refs, src.construction->refs);
    copy_list(dst->construction->regions, src.construction->regions);
  }
  dst_node->storage = dst;
}

static void node_blend_write(const bNodeTree & /*tree*/, const bNode &node, BlendWriter &writer)
{
  const NodeGeometrySheet &storage = *static_cast<const NodeGeometrySheet *>(node.storage);
  for (const CurveHistRef &ref : listbase_typed<const CurveHistRef>(storage.refs)) {
    writer.write_struct(&ref);
  }
  for (const CurveHistRegion &region : listbase_typed<const CurveHistRegion>(storage.regions)) {
    writer.write_struct(&region);
  }
  writer.write_int32_array(storage.elem_ids_num, storage.elem_ids);
  if (storage.construction != nullptr) {
    writer.write_struct(storage.construction);
    for (const CurveHistInput &input : storage.construction->inputs) {
      writer.write_struct(&input);
    }
    for (const CurveHistRef &ref : storage.construction->refs) {
      writer.write_struct(&ref);
    }
    for (const CurveHistRegion &region : storage.construction->regions) {
      writer.write_struct(&region);
    }
  }
}

static void node_blend_read(bNodeTree & /*tree*/, bNode &node, BlendDataReader &reader)
{
  NodeGeometrySheet &storage = *static_cast<NodeGeometrySheet *>(node.storage);
  BLO_read_struct_list(&reader, CurveHistRef, &storage.refs);
  BLO_read_struct_list(&reader, CurveHistRegion, &storage.regions);
  if (!BLO_read_array(&reader, &storage.elem_ids, storage.elem_ids_num)) {
    storage.elem_ids_num = 0;
  }
  BLO_read_struct(&reader, CurveHistStep, &storage.construction);
  if (storage.construction != nullptr) {
    BLO_read_struct_list(&reader, CurveHistInput, &storage.construction->inputs);
    BLO_read_struct_list(&reader, CurveHistRef, &storage.construction->refs);
    BLO_read_struct_list(&reader, CurveHistRegion, &storage.construction->regions);
  }
}

void node_type_sheet_storage(bke::bNodeType &ntype)
{
  ntype.initfunc = node_init;
  bke::node_type_storage(ntype, "NodeGeometrySheet", node_free_storage, node_copy_storage);
  ntype.blend_write_storage_content = node_blend_write;
  ntype.blend_data_read_storage_content = node_blend_read;
}

}  // namespace blender::nodes::sheet_node
