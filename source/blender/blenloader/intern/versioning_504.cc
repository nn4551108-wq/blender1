/* SPDX-FileCopyrightText: 2025 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup blenloader
 */

#define DNA_DEPRECATED_ALLOW

#include "DNA_ID.h"
#include "DNA_brush_types.h"
#include "DNA_mesh_types.h"
#include "DNA_modifier_types.h"
#include "DNA_screen_types.h"
#include "DNA_sequence_types.h"
#include "DNA_workspace_types.h"

#include "BLI_listbase.hh"
#include "BLI_sys_types.hh"

#include "BKE_armature.hh"
#include "BKE_brush.hh"
#include "BKE_idprop.hh"
#include "BKE_idtype.hh"
#include "BKE_main.hh"
#include "BKE_node.hh"
#include "BKE_node_runtime.hh"
#include "BKE_paint.hh"
#include "BKE_screen.hh"

#include "readfile.hh"

#include "versioning_common.hh"

// #include "CLG_log.h"

namespace blender {

// static CLG_LogRef LOG = {"blend.doversion"};

void do_versions_after_linking_504(FileData * /*fd*/, Main * /*bmain*/)
{
  /**
   * Always bump subversion in BKE_blender_version.h when adding versioning
   * code here, and wrap it inside a MAIN_VERSION_FILE_ATLEAST check.
   *
   * \note Keep this message at the bottom of the function.
   */
}

static void version_idproperty_ui_data(IDProperty *user_properties)
{
  if (!user_properties) {
    return;
  }

  for (IDProperty &prop : user_properties->data.group) {
    if (!prop.ui_data) {
      continue;
    }
    switch (IDP_ui_data_type(&prop)) {
      case IDP_UI_DATA_TYPE_INT: {
        IDPropertyUIDataInt *ui_data = reinterpret_cast<IDPropertyUIDataInt *>(prop.ui_data);
        if (ui_data->soft_min != ui_data->min || ui_data->soft_max != ui_data->max) {
          ui_data->base.flag |= IDP_UI_USE_SOFT_LIMITS;
        }
        break;
      }
      case IDP_UI_DATA_TYPE_FLOAT: {
        IDPropertyUIDataFloat *ui_data = reinterpret_cast<IDPropertyUIDataFloat *>(prop.ui_data);
        if (ui_data->soft_min != ui_data->min || ui_data->soft_max != ui_data->max) {
          ui_data->base.flag |= IDP_UI_USE_SOFT_LIMITS;
        }
        break;
      }
      default:
        break;
    }
  }
}

static void do_versions_idproperty_bones_recursive(Bone *bone)
{
  version_idproperty_ui_data(bone->prop);
  for (Bone &child_bone : bone->childbase) {
    do_versions_idproperty_bones_recursive(&child_bone);
  }
}

static void do_versions_idproperty_seq_recursive(ListBaseT<Strip> *seqbase)
{
  for (Strip &strip : *seqbase) {
    version_idproperty_ui_data(strip.prop);
    if (strip.type == STRIP_TYPE_META) {
      do_versions_idproperty_seq_recursive(&strip.seqbase);
    }
  }
}

/**
 * Set soft limit flag on every IDProperty ui data, see: !151714
 */
static void do_versions_idproperty_ui_data(Main *bmain)
{
  for (ID &id : MainAllIDsIterator(*bmain)) {
    version_idproperty_ui_data(id.properties);

    BKE_idtype_id_foreach_embedded_id(
        &id, [](ID &embedded_id) { version_idproperty_ui_data(embedded_id.properties); });
  }

  /* Armature bones and bone collections. */
  for (bArmature &armature : bmain->armatures) {
    for (Bone &bone : armature.bonebase) {
      do_versions_idproperty_bones_recursive(&bone);
    }
    for (BoneCollection *bcoll : armature.collections_span()) {
      version_idproperty_ui_data(bcoll->prop);
    }
  }

  /* Nodes and node sockets. */
  FOREACH_NODETREE_BEGIN (bmain, ntree, id) {
    for (bNode &node : ntree->nodes) {
      version_idproperty_ui_data(node.prop);
      for (bNodeSocket &socket : node.inputs) {
        version_idproperty_ui_data(socket.prop);
      }
      for (bNodeSocket &socket : node.outputs) {
        version_idproperty_ui_data(socket.prop);
      }
    }

    /* Legacy sockets are already freed in previous versioning code, just ensure here if they're
     * empty. */
    BLI_assert(BLI_listbase_is_empty(&ntree->inputs_legacy));
    BLI_assert(BLI_listbase_is_empty(&ntree->outputs_legacy));
  }
  FOREACH_NODETREE_END;

  for (Object &ob : bmain->objects) {
    /* The UI data from exposed node modifier properties is just copied from the corresponding node
     * group, but the copying only runs when necessary, so we still need to version data here. */
    for (ModifierData &md : ob.modifiers) {
      if (md.type == eModifierType_Nodes) {
        NodesModifierData *nmd = reinterpret_cast<NodesModifierData *>(&md);
        version_idproperty_ui_data(nmd->settings_legacy.properties);
      }
    }

    /* Object post bones. */
    if (ob.type == OB_ARMATURE && ob.pose != nullptr) {
      for (bPoseChannel &pchan : ob.pose->chanbase) {
        version_idproperty_ui_data(pchan.prop);
      }
    }
  }

  /* Sequences and view layers. */
  for (Scene &scene : bmain->scenes) {
    if (scene.ed != nullptr) {
      do_versions_idproperty_seq_recursive(&scene.ed->seqbase);
    }
    for (ViewLayer &view_layer : scene.view_layers) {
      version_idproperty_ui_data(view_layer.id_properties);
    }
  }
}

static void version_float_socket_value_precision(bNodeSocketValueFloat &value)
{
  /* Zero is an invalid value. This makes the versioning idempotent. */
  if (value.step == 0.0f) {
    value.step = 0.1f;
    value.precision = 3;
  }
}

static void version_float_socket_precision(Main &bmain)
{
  FOREACH_NODETREE_BEGIN (&bmain, ntree, id) {
    for (bNode &node : ntree->nodes) {
      for (bNodeSocket &socket : node.inputs) {
        if (socket.type == SOCK_FLOAT && socket.default_value) {
          version_float_socket_value_precision(
              *static_cast<bNodeSocketValueFloat *>(socket.default_value));
        }
      }
      for (bNodeSocket &socket : node.outputs) {
        if (socket.type == SOCK_FLOAT && socket.default_value) {
          version_float_socket_value_precision(
              *static_cast<bNodeSocketValueFloat *>(socket.default_value));
        }
      }
    }
    ntree->tree_interface.foreach_item([&](bNodeTreeInterfaceItem &item) {
      if (item.item_type == NodeTreeInterfaceItemType::Socket) {
        if (bNodeTreeInterfaceSocket *socket =
                bke::node_interface::get_item_as<bNodeTreeInterfaceSocket>(&item))
        {
          if (socket->socket_typeinfo().type == SOCK_FLOAT && socket->socket_data) {
            version_float_socket_value_precision(
                *static_cast<bNodeSocketValueFloat *>(socket->socket_data));
          }
        }
      }
      return true;
    });
  }
  FOREACH_NODETREE_END;
}

void blo_do_versions_504(FileData * /*fd*/, Library * /*lib*/, Main *bmain)
{
  /* Disable "Set Background Value" input to keep old behavior of Deactivate Voxels node. */
  if (!MAIN_VERSION_FILE_ATLEAST(bmain, 504, 1)) {
    for (bNodeTree &tree : bmain->nodetrees) {
      if (tree.type != NTREE_GEOMETRY) {
        continue;
      }
      for (bNode &node : tree.nodes) {
        if (STREQ(node.idname, "GeometryNodeGridDeactivateVoxels")) {
          if (!bke::node_find_socket(node, SOCK_IN, "Set Background Value"_ustr)) {
            bNodeSocket &input = version_node_add_socket(
                tree, node, SOCK_IN, "NodeSocketBool", "Set Background Value");
            input.default_value_typed<bNodeSocketValueBoolean>()->value = false;
          }
        }
      }
    }
  }

  if (!MAIN_VERSION_FILE_ATLEAST(bmain, 504, 2)) {
    for (Mesh &mesh : bmain->meshes) {
      if (mesh.radial_symmetry[0] > 1 || mesh.radial_symmetry[1] > 1 ||
          mesh.radial_symmetry[2] > 1)
      {
        mesh.symmetry |= ME_SYMMETRY_RADIAL;
      }
    }
  }

  /* Tip roundness was added to many brush types in 5.4. Some brushes of these types
   * saved before this change stored a meaningless tip_roundness.*/
  if (!MAIN_VERSION_FILE_ATLEAST(bmain, 504, 3)) {
    for (Brush &brush : bmain->brushes) {
      if (!(brush.ob_mode & OB_MODE_SCULPT)) {
        continue;
      }
      if (ELEM(brush.sculpt_brush_type,
               SCULPT_BRUSH_TYPE_BLOB,
               SCULPT_BRUSH_TYPE_CLAY,
               SCULPT_BRUSH_TYPE_CREASE,
               SCULPT_BRUSH_TYPE_DRAW,
               SCULPT_BRUSH_TYPE_DRAW_SHARP,
               SCULPT_BRUSH_TYPE_GRAB,
               SCULPT_BRUSH_TYPE_INFLATE,
               SCULPT_BRUSH_TYPE_LAYER,
               SCULPT_BRUSH_TYPE_NUDGE,
               SCULPT_BRUSH_TYPE_PINCH,
               SCULPT_BRUSH_TYPE_PLANE,
               SCULPT_BRUSH_TYPE_SCENE_PROJECT,
               SCULPT_BRUSH_TYPE_SLIDE_RELAX,
               SCULPT_BRUSH_TYPE_SMOOTH,
               SCULPT_BRUSH_TYPE_THUMB))
      {
        brush.tip_roundness = 1.0f;
        brush.tip_scale_x = 1.0f;
      }
    }
  }

  /* Default initialize proxy options.*/
  if (!MAIN_VERSION_FILE_ATLEAST(bmain, 504, 4)) {
    for (Scene &scene : bmain->scenes) {
      scene.r.compositor_proxy_preview_scale = 50;
    }
  }

  if (!MAIN_VERSION_FILE_ATLEAST(bmain, 504, 7)) {
    version_float_socket_precision(*bmain);
  }

  if (!MAIN_VERSION_FILE_ATLEAST(bmain, 504, 8)) {
    for (bScreen &screen : bmain->screens) {
      for (ScrArea &area : screen.areabase) {
        for (SpaceLink &sl : area.spacedata) {
          if (sl.spacetype != SPACE_SEQ) {
            continue;
          }
          ListBaseT<ARegion> *regionbase = (area.spacedata.first() == &sl) ? &area.regionbase :
                                                                             &sl.regionbase;
          if (ARegion *timeline_region = BKE_region_find_in_listbase_by_type(regionbase,
                                                                             RGN_TYPE_WINDOW))
          {
            timeline_region->v2d.align &= ~V2D_ALIGN_NO_NEG_Y;
          }
        }
      }
    }
  }

  if (!MAIN_VERSION_FILE_ATLEAST(bmain, 504, 9)) {
    for (Brush &brush : bmain->brushes) {
      if (brush.ob_mode & OB_MODE_TEXTURE_PAINT) {
        BKE_brush_init_mesh_automasking_settings(&brush);
      }
    }
    for (Scene &scene : bmain->scenes) {
      BKE_paint_mesh_automasking_settings_ensure(scene.toolsettings->imapaint.paint);
    }
  }

  if (!MAIN_VERSION_FILE_ATLEAST(bmain, 504, 10)) {
    for (Object &object : bmain->objects) {
      for (ModifierData &md : object.modifiers) {
        if (md.type == eModifierType_DataTransfer) {
          auto &dtmd = reinterpret_cast<DataTransferModifierData &>(md);
          /* Update when DT_TYPE_VCOL was saved (prior to eae36be372a6).
           * Nowadays, (1 << 16) is DT_TYPE_MPROPCOL_VERT so that can be checked for (but in
           * _isolation_, if this is set together with DT_TYPE_MLOOPCOL_VERT it could mean a user
           * chose to transfer "Colors" in the modifier "Vertex Data" and that should not
           * be overridden). */
          if (((dtmd.data_types & DT_TYPE_MPROPCOL_VERT) != 0) &&
              ((dtmd.data_types & DT_TYPE_MLOOPCOL_VERT) == 0))
          {
            dtmd.data_types |= DT_TYPE_MPROPCOL_LOOP | DT_TYPE_MLOOPCOL_LOOP;
          }
        }
      }
    }
  }

  /* Enable scene strip range for playback by default. */
  if (!MAIN_VERSION_FILE_ATLEAST(bmain, 504, 11)) {
    for (WorkSpace &workspace : bmain->workspaces) {
      workspace.flags |= WORKSPACE_USE_STRIP_SCENE_RANGE_FOR_PLAYBACK;
    }
  }

  if (!MAIN_VERSION_FILE_ATLEAST(bmain, 504, 12)) {
    for (Brush &brush : bmain->brushes) {
      bke::brush::curves_ensure(brush);
    }
  }

  if (!MAIN_VERSION_FILE_ATLEAST(bmain, 504, 13)) {
    for (Brush &brush : bmain->brushes) {
      if (!brush.curve_plane_offset) {
        brush.curve_plane_offset = BKE_paint_default_curve();
      }
      if (!brush.curve_area_radius) {
        brush.curve_area_radius = BKE_paint_default_curve();
      }
      if (!brush.curve_flow) {
        brush.curve_flow = brush.paint_flags & BRUSH_PAINT_UNUSED_3 ?
                               BKE_paint_default_curve_inverted() :
                               BKE_paint_default_curve();
      }
      if (!brush.curve_wet_mix) {
        brush.curve_wet_mix = brush.paint_flags & BRUSH_PAINT_UNUSED_4 ?
                                  BKE_paint_default_curve_inverted() :
                                  BKE_paint_default_curve();
      }
      if (!brush.curve_wet_persistence) {
        brush.curve_wet_persistence = brush.paint_flags & BRUSH_PAINT_UNUSED_5 ?
                                          BKE_paint_default_curve_inverted() :
                                          BKE_paint_default_curve();
      }
      if (!brush.curve_density) {
        brush.curve_density = brush.paint_flags & BRUSH_PAINT_UNUSED_6 ?
                                  BKE_paint_default_curve_inverted() :
                                  BKE_paint_default_curve();
      }

      /* Pressure inversion is now handled by the pressure curves. */
      brush.paint_flags &= ~(BRUSH_PAINT_UNUSED_3 | BRUSH_PAINT_UNUSED_4 | BRUSH_PAINT_UNUSED_5 |
                             BRUSH_PAINT_UNUSED_6);
    }
  }

  if (!MAIN_VERSION_FILE_ATLEAST(bmain, 504, 14)) {
    /* The brush tip angle is now stored on the brush instead of the texture slots. */
    for (Brush &brush : bmain->brushes) {
      brush.tip_settings.flags |= BRUSH_TIP_RAKE;
      brush.tip_settings.random_angle = 2.0f * float(M_PI);

      float tip_angle = 0.0f;
      if (brush.mtex.brush_map_mode != MTEX_MAP_MODE_STENCIL) {
        tip_angle = brush.mtex.rot_legacy;
      }
      /* Only texture paint used the texture mask slot. */
      if (tip_angle == 0.0f && brush.mask_mtex.brush_map_mode != MTEX_MAP_MODE_STENCIL &&
          brush.ob_mode & OB_MODE_TEXTURE_PAINT)
      {
        tip_angle = brush.mask_mtex.rot_legacy;
      }
      brush.tip_settings.angle = tip_angle;

      if (brush.mtex.brush_map_mode == MTEX_MAP_MODE_STENCIL) {
        brush.mtex.stencil_angle = brush.mtex.rot_legacy;
      }
      if (brush.mask_mtex.brush_map_mode == MTEX_MAP_MODE_STENCIL) {
        brush.mask_mtex.stencil_angle = brush.mask_mtex.rot_legacy;
      }
    }
  }

  if (!MAIN_VERSION_FILE_ATLEAST(bmain, 504, 15)) {
    FOREACH_NODETREE_BEGIN (bmain, tree, id) {
      for (bNode &node : tree->nodes) {
        for (ListBaseT<bNodeSocket> *sockets : {&node.inputs, &node.outputs}) {
          for (bNodeSocket &socket : *sockets) {
            if (socket.type != SOCK_CLOSURE) {
              continue;
            }
            if (socket.default_value) {
              continue;
            }
            socket.default_value = bke::socket_value_new(SOCK_CLOSURE, PROP_NONE);
          }
        }
      }
    }
    FOREACH_NODETREE_END;
  }

  if (!MAIN_VERSION_FILE_ATLEAST(bmain, 504, 16)) {
    do_versions_idproperty_ui_data(bmain);
  }
  /**
   * Always bump subversion in BKE_blender_version.h when adding versioning
   * code here, and wrap it inside a MAIN_VERSION_FILE_ATLEAST check.
   *
   * \note Keep this message at the bottom of the function.
   */
}

}  // namespace blender
