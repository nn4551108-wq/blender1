/* SPDX-FileCopyrightText: 2022 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup draw
 */

#pragma once

#include "GPU_shader_shared_utils.hh"

#ifndef GPU_SHADER
namespace blender::gpu {
class Batch;
}
namespace blender::draw {
struct Batch;
}
namespace blender::draw::command {
#endif

/* -------------------------------------------------------------------- */
/** \name Multi Draw
 * \{ */

/**
 * A DrawGroup allow to split the command stream into batch-able chunks of commands with
 * the same render state.
 */
struct DrawGroup {
  /** Index of next #DrawGroup from the same header. */
  uint next;

  /**
   * IMPORTANT: All the following 3 members do not take multi-view into account.
   * They only count the number of input instances. The command generation shader must multiply
   * them by view_len to get the correct indices for resource ids.
   */

  /** Instance slot of the first instance after sorting: the prefix of #len * #command_slot_num
   * over all previous groups, scaled by #view_len. */
  uint start;
  /** Total number of instances (including inverted facing). Needed to issue the draw call. */
  uint len;
  /** Number of non inverted scaling instances in this Group. */
  uint front_facing_len;

  /** #Batch values (or a subrange of) copied to #DrawCommand after sorting. */
  int vertex_len;
  int vertex_first;
  /* Base index of the group's draw. A negative value is a sentinel for a non-indexed draw:
   * -1 for the original batch space (meshlet sub-ranges apply), -2 for an expanded range
   * (whole range in the first slot only). */
  int base_index;

  /** Atomic counters used during command sorting. GPU only. Reset on CPU. */

  /* Counts processed prototypes, and command generation writes a draw call once it reaches
   * #DrawGroup::prototype_total. */
  uint total_counter;
  /* Counts only visible instance (counting multi-view). Used to issue the draw-calls. */
  uint front_facing_counter;
  uint back_facing_counter;

  /** First #MeshletID of this group's batch in the dense meshlet array, and all instances of
   * the group share the batch's one meshlet list. */
  uint meshlet_offset;
  /** Number of meshlets of this group's batch, with one command slot per (facing, meshlet)
   * and a whole-batch fallback when 0. */
  uint meshlet_count;
  /** Number of prototypes after the manager's per-meshlet expansion, and command generation
   * finishes the group once #total_counter reaches it. */
  uint prototype_total;
  /** First command slot of this group in the command buffer. */
  uint command_start;
  /** Number of command slots per facing: the group's #meshlet_count, or 1 without registered
   * meshlets. */
  uint command_slot_num;

  /* CPU specific region of the struct. Should be kept constant after recording.
   * Can be used by GPU but needs to be initialized by GPU before usage. */
#ifndef GPU_SHADER
  struct {
    /* Specific range of vertex to draw from the #Batch. */
    uint32_t vertex_first;
    /* Ugly packing to support expanded draws without inflating the struct.
     * Makes vertex range restricted to smaller range for expanded draw. */
    uint32_t expand_prim_type : 4;
    uint32_t expand_prim_len : 3;
    uint32_t vertex_len : 25;

    /** Needed to create the correct draw call. */
    Batch *batch;
  } desc;
#else
  uint _cpu_reserved_1;
  uint _cpu_reserved_2;

  uint _cpu_reserved_3;
  uint _cpu_reserved_4;
  /* Mirror the CPU-side total: the host struct rounds to 80 bytes (its Batch* aligns to 8), so
   * five reserved uints keep the GPU stride at 80 as well. Without them the shader reads group
   * i at i * 76 while the host writes i * 80. */
  uint _cpu_reserved_5;
#endif
};
#ifndef GPU_SHADER
BLI_STATIC_ASSERT_ALIGN(DrawGroup, 16)
/* The GPU stride is maintained to match this size by the reserved uints above; assert it so a
 * field addition cannot silently desync the host and GPU layouts. */
BLI_STATIC_ASSERT(sizeof(DrawGroup) == 80, "GPU stride mirrors the host layout")
#endif

/**
 * Representation of a future draw call inside a DrawGroup. This #DrawPrototype is then
 * converted into #DrawCommand on GPU after visibility and compaction. Multiple
 * #DrawPrototype might get merged into the same final #DrawCommand.
 */
struct DrawPrototype {
  /* Reference to parent DrawGroup to get the #Batch vertex / instance count. */
  uint group_id;
  /* Resource handle associated with this call. Also reference visibility. */
  uint res_id;
  /* Custom extra value to be used by the engines. */
  uint custom_id;
  /* Number of instances. */
  uint instance_len;
  /* This prototype's #MeshletInstance in the dense instance array, and fallback prototypes
   * reference the batch's whole-mesh instance, whose bit carries object-level visibility. */
  uint meshlet_instance_id;
};

/** \} */

#ifndef GPU_SHADER
};  // namespace blender::draw::command

namespace blender {
#endif

/* -------------------------------------------------------------------- */
/** \name Indirect commands structures.
 * \{ */

/* Regular draw commands (no index buffer). */
struct DrawCommandArray {
  uint vertex_len;
  uint instance_len;
  uint vertex_first;
  uint instance_first;

  uint _pad0;
  uint _pad1;
  uint _pad2;
  uint _pad3;
};

/* Indexed draw commands (with index buffer). */
struct DrawCommandIndexed {
  uint vertex_len;
  uint instance_len;
  uint vertex_first;
  uint base_index;

  uint instance_first;
  uint _pad0;
  uint _pad1;
  uint _pad2;
};

struct DrawCommand {
  union {
    DrawCommandArray array;
    DrawCommandIndexed indexed;
  };
};

struct DispatchCommand {
  uint num_groups_x;
  uint num_groups_y;
  uint num_groups_z;
  uint _pad0;
};

/** \} */

#if !defined(GPU_SHADER)
}  // namespace blender
#endif
