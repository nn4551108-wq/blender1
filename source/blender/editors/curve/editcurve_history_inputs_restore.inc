/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** Legacy C-class replay still installs its wall results. Conversion probes must restore
 * every such input, including failure and bisection paths, before a graph can be committed. */
class ConversionTransformRestore {
  Object *object_;
  void *transform_;

 public:
  explicit ConversionTransformRestore(Object *object)
      : object_(object), transform_(BKE_object_tfm_backup(object))
  {
  }
  ~ConversionTransformRestore()
  {
    BKE_object_tfm_restore(object_, transform_);
    BKE_object_tfm_free(transform_);
    DEG_id_tag_update(&object_->id, ID_RECALC_TRANSFORM);
  }
};

class ConversionInputRestore {
  Vector<std::pair<Object *, Curve *>> snapshots_;

 public:
  explicit ConversionInputRestore(const Span<HistEntry> steps)
  {
    for (const HistEntry &entry : steps) {
      const CurveHistStep &step = *entry.step;
      if (step.type != CU_HIST_FILLET && !(step.type == CU_HIST_BLEND && step.patch_energy != 0)) {
        continue;
      }
      for (const CurveHistInput &input : step.inputs) {
        Object *object = input.ob;
        if (!object || object == step.out_surf || object->type != OB_SURF || !object->data) {
          continue;
        }
        bool seen = false;
        for (const auto &snapshot : snapshots_) {
          seen |= snapshot.first == object;
        }
        if (!seen) {
          snapshots_.append({object, ed_sheet_snapshot_copy(object)});
        }
      }
    }
  }

  ~ConversionInputRestore()
  {
    for (const auto &[object, snapshot] : snapshots_) {
      ed_sheet_snapshot_restore(object, snapshot);
      BKE_id_free(nullptr, snapshot);
      ed_curve_history_cache_invalidate(object);
      DEG_id_tag_update(static_cast<ID *>(object->data), ID_RECALC_GEOMETRY);
      DEG_id_tag_update(&object->id, ID_RECALC_GEOMETRY);
    }
  }
};
