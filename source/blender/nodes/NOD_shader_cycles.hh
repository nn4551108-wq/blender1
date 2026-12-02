/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup nodes
 *
 * Conversion of a shader node to and from the Cycles node of the same name, for the nodes whose
 * data Cycles holds in another form, like the table of colors of a Color Ramp. Used to write and
 * read Cycles node networks, see #bNodeType::cycles_export_fn and #bNodeType::cycles_import_fn.
 * The inputs and properties that have the same name in Cycles need no code.
 */

#include "BLI_generic_array.hh"
#include "BLI_generic_pointer.hh"
#include "BLI_generic_span.hh"
#include "BLI_string_ref.hh"

namespace blender::nodes {

/** Cycles holds ramps and curves as a table of this many samples, plus one. */
inline constexpr int CYCLES_TABLE_SIZE = 256;

/**
 * Sets the inputs of the Cycles node that a node is written as. Values are of type bool, float,
 * float2, float3, #ColorGeometry4f or std::string.
 */
class CyclesNodeWriter {
 public:
  virtual ~CyclesNodeWriter() = default;

  virtual void set_input(StringRef name, GPointer value) = 0;
  virtual void set_input_array(StringRef name, GSpan values) = 0;

  /**
   * Keep what the Cycles node does not have, to get the same node back when it is read: arrays,
   * and the RNA properties of the struct that a property of the node points to.
   */
  virtual void set_blender_array(StringRef name, GSpan values) = 0;
  virtual void set_blender_properties(StringRef node_property) = 0;
};

/** Gets the inputs of the Cycles node that a node is read from, see #CyclesNodeWriter. */
class CyclesNodeReader {
 public:
  virtual ~CyclesNodeReader() = default;

  /** \return False if the input is not set, or not of this type. */
  virtual bool get_input(StringRef name, GMutablePointer r_value) = 0;
  /** \return Empty if the input is not set, or not of this type. */
  virtual GArray<> get_input_array(StringRef name, const CPPType &type) = 0;

  virtual GArray<> get_blender_array(StringRef name, const CPPType &type) = 0;
  virtual void get_blender_properties(StringRef node_property) = 0;

  /** Report that the node could only be rebuilt approximately. */
  virtual void warn(StringRef message) = 0;
};

}  // namespace blender::nodes
