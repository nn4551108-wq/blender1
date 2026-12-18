/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "DNA_node_types.h"

#include "BKE_node.hh"
#include "BKE_node_runtime.hh"
#include "BKE_node_tree_zones.hh"

#include "COM_result.hh"
#include "COM_portal_zone_operation.hh"
#include "COM_utilities.hh"

namespace blender::compositor {

void PortalZoneOperation::execute()
{
  const bNode &input_node = *this->zone().input_node();
  const Span<const bNodeSocket *> outputs = this->zone().output_node()->output_sockets();
  for (const bNodeSocket *output : outputs) {
    if (!is_socket_available(output) || !this->is_result_needed(output->identifier_ustr())) {
      continue;
    }
    const bNodeSocket *input = input_node.input_by_identifier(output->identifier_ustr());
    if (input == nullptr || !is_socket_available(input)) {
      continue;
    }
    const Result &input_result = this->get_input(input->identifier_ustr());
    Result &result = this->get_result(output->identifier_ustr());
    result.share_data(input_result);
  }
  this->allocate_default_remaining_outputs();
}

}  // namespace blender::compositor
