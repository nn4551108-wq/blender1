/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#include "IO_subdiv_disabler.hh"

#include "BLI_listbase.hh"

#include "DNA_ID.h"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_query.hh"

#include "DNA_mesh_types.h"
#include "DNA_modifier_types.h"
#include "DNA_object_types.h"

#include "BKE_modifier.hh"

namespace blender::io {

/**
 * Return the subdiv modifier on the mesh, if it's the last modifier in the list
 * or if it's the last modifier preceding any particle system modifiers.
 * Simple subdiv modifiers are ignored unless \a include_simple is true.
 */
static ModifierData *get_subdiv_modifier(const Scene *scene,
                                         const Object *ob,
                                         const ModifierMode mode,
                                         const bool include_simple)
{
  /* Returns the last subdiv modifier associated with an object,
   * if that modifier should be disabled.
   * We do not disable the subdiv modifier if other modifiers are
   * applied after it, with the sole exception of particle modifiers,
   * which are allowed.
   * Returns nullptr if there is not any subdiv modifier to disable.
   */

  for (ModifierData *md = ob->modifiers.last(); md; md = md->prev) {
    /* Ignore disabled modifiers. */
    if (!BKE_modifier_is_enabled(scene, md, mode)) {
      continue;
    }

    if (md->type == eModifierType_Subsurf) {
      const SubsurfModifierData *smd = reinterpret_cast<const SubsurfModifierData *>(md);

      if (smd->subdivType == SUBSURF_TYPE_CATMULL_CLARK) {
        return md;
      }

      if (include_simple && smd->subdivType == SUBSURF_TYPE_SIMPLE) {
        return md;
      }

      /* Not a supported subdivision type, so ignore it. */
      return nullptr;
    }

    /* If any modifier other than a particle system exists after the
     * subdiv modifier, then abort. */
    if (md->type != eModifierType_ParticleSystem) {
      return nullptr;
    }
  }

  return nullptr;
}

SubdivModifierDisabler::SubdivModifierDisabler(Depsgraph *depsgraph) : depsgraph_(depsgraph) {}

SubdivModifierDisabler::~SubdivModifierDisabler()
{
  /* Enable previously disabled modifiers. */
  for (ModifierData *modifier : disabled_modifiers_) {
    modifier->mode &= ~eModifierMode_DisableTemporary;
  }

  /* Update object to render with restored modifiers in the viewport. */
  for (Object *object : modified_objects_) {
    DEG_id_tag_update(&object->id, ID_RECALC_GEOMETRY);
  }
}

void SubdivModifierDisabler::disable_modifiers(bool include_simple)
{
  eEvaluationMode eval_mode = DEG_get_mode(depsgraph_);
  const ModifierMode mode = eval_mode == DAG_EVAL_VIEWPORT ? eModifierMode_Realtime :
                                                             eModifierMode_Render;

  const Scene *scene = DEG_get_input_scene(depsgraph_);

  /* Note: iterate over whole depsgraph and not just view layer, to also include objects
   * that are only instanced, e.g. from a collection that is elsewhere. */
  DEG_foreach_ID(depsgraph_, [&](ID *id) {
    if (id->id_type() != ID_OB) {
      return;
    }
    Object *object = id_cast<Object *>(id);
    if (object->type != OB_MESH) {
      return;
    }

    /* Check if a subdiv modifier exists, and should be disabled. */
    ModifierData *mod = get_subdiv_modifier(scene, object, mode, include_simple);
    if (!mod) {
      return;
    }

    /* This might disable more modifiers than necessary, as it doesn't take restrictions like
     * "export selected objects only" into account. However, with the subdivisions disabled,
     * moving to a different frame is also going to be faster, so in the end this is probably
     * a good thing to do. */
    disable_modifier(mod);
    modified_objects_.append(object);
    DEG_id_tag_update(&object->id, ID_RECALC_GEOMETRY);
  });
}

void SubdivModifierDisabler::disable_modifier(ModifierData *mod)
{
  mod->mode |= eModifierMode_DisableTemporary;
  disabled_modifiers_.append(mod);
}

}  // namespace blender::io
