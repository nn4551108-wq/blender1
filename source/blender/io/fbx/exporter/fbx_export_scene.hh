/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#pragma once

#include "BLI_vector_set.hh"

#include "fbx_export_util.hh"

namespace blender {
struct Light;
}

namespace blender::io::fbx {

class FbxHierarchyIterator : public AbstractHierarchyIterator {
  FbxExportContext &ctx;
  Map<std::string, int64_t> path_to_node;
  /* Original objects that create the instance nodes, in the order they were collected. */
  VectorSet<Object *> instancers;

 public:
  explicit FbxHierarchyIterator(FbxExportContext &ctx);
  ~FbxHierarchyIterator() override;
  void collect();
  void update_nodes();
  void collect_node(const HierarchyContext &context);

 protected:
  bool mark_as_weak_export(const Object *object) const override;
  bool has_exported_instances(const Object &object) const;
  bool should_visit_dupli_object(const DupliObject *dupli,
                                 const Object *duplicator) const override;
  bool sort_children_by_name() const override
  {
    /* Write nodes in the same order on every export. */
    return true;
  }
  AbstractHierarchyWriter *create_transform_writer(const HierarchyContext *context) override;
  AbstractHierarchyWriter *create_data_writer(const HierarchyContext *) override;
  AbstractHierarchyWriter *create_hair_writer(const HierarchyContext *) override;
  AbstractHierarchyWriter *create_particle_writer(const HierarchyContext *) override;
  void release_writer(AbstractHierarchyWriter *writer) override;
};

void create_export_nodes(FbxExportContext &ctx);

Vector<FbxAnimatableValue> camera_animatable_values_get(const FbxExportContext &ctx,
                                                        const Object &object);
Vector<FbxAnimatableValue> light_animatable_values_get(const Light &light);

void export_object_data(FbxExportContext &ctx);

}  // namespace blender::io::fbx
