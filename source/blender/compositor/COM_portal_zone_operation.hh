/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "COM_zone_operation.hh"

namespace blender::compositor {

/* ------------------------------------------------------------------------------------------------
 * Portal Zone Operation
 *
 * An operation that passes the value from the paired portal input node to the portal output
 * node. */
class PortalZoneOperation : public ZoneOperation {
 public:
  using ZoneOperation::ZoneOperation;

  void execute() override;
};

}  // namespace blender::compositor
