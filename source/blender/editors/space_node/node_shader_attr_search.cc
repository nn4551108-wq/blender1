/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup spnode
 */

#include "BKE_context.hh"
#include "BKE_main_invariants.hh"
#include "BKE_node.hh"
#include "BKE_node_runtime.hh"

#include "BLI_string_utf8.hh"

#include "DEG_depsgraph_query.hh"

#include "ED_node.hh"
#include "ED_screen.hh"
#include "ED_undo.hh"

#include "NOD_bundle_type.hh"
#include "NOD_geometry_nodes_bundle.hh"
#include "NOD_sync_sockets.hh"

#include "RNA_access.hh"

#include "UI_interface.hh"
#include "UI_interface_layout.hh"
#include "UI_resources.hh"
#include "UI_string_search.hh"

#include "node_intern.hh"

namespace blender::ed::space_node {
void node_geometry_add_color_attr_search_button(const bContext &C,
                                                const bNode & /*node*/,
                                                PointerRNA &socket_ptr,
                                                ui::Layout &layout,
                                                const StringRef /*placeholder*/)
{
  Object *object = ed::space_node::get_space_editor_object(&C);

  if (object && object->type == OB_MESH) {
    Depsgraph *depsgraph = CTX_data_depsgraph_pointer(&C);

    if (depsgraph) {
      Object *object_eval = DEG_get_evaluated(depsgraph, object);
      PointerRNA dataptr = RNA_id_pointer_create(object_eval->data);
      layout.prop_search(
          &socket_ptr, "default_value", &dataptr, "color_attributes", "", ICON_GROUP_VCOL);
      return;
    }
  }

  layout.prop(&socket_ptr, "default_value", ui::ITEM_R_SPLIT_EMPTY_NAME, "", ICON_GROUP_VCOL);
}

void node_geometry_add_uv_map_search_button(const bContext &C,
                                            const bNode & /*node*/,
                                            PointerRNA &socket_ptr,
                                            ui::Layout &layout,
                                            const StringRef /*placeholder*/)
{
  Object *object = ed::space_node::get_space_editor_object(&C);

  if (object && object->type == OB_MESH) {
    Depsgraph *depsgraph = CTX_data_depsgraph_pointer(&C);

    if (depsgraph) {
      Object *object_eval = DEG_get_evaluated(depsgraph, object);
      PointerRNA dataptr = RNA_id_pointer_create(object_eval->data);
      layout.prop_search(&socket_ptr, "default_value", &dataptr, "uv_layers", "", ICON_GROUP_UVS);
      return;
    }
  }

  layout.prop(&socket_ptr, "default_value", ui::ITEM_R_SPLIT_EMPTY_NAME, "", ICON_GROUP_UVS);
}
}  // namespace blender::ed::space_node
