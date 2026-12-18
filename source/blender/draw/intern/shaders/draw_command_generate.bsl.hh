/* SPDX-FileCopyrightText: 2022-2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup draw
 *
 * Convert DrawPrototype into draw commands.
 */

#pragma once

#include "draw_command_shared.hh"
#include "draw_meshlet_shared.hh"
#include "draw_shader_shared.hh"

namespace draw {

[[force_inline]] uint atomicAddAndGet(uint &dst, uint val)
{
  return atomicAdd(dst, val) + val;
}

struct GenerateCommand {
  [[storage(0, read_write)]] DrawGroup (&group_buf)[];
  [[storage(1, read)]] uint (&visibility_buf)[];
  [[storage(2, read)]] DrawPrototype (&prototype_buf)[];
  [[storage(3, write)]] DrawCommand (&command_buf)[];
  [[storage(4, read)]] blender::draw::DrawMeshlet (&meshlet_buf)[];
  /** One entry per registered (resource, meshlet) pair, mapping an instance to its meshlet. */
  [[storage(5, read)]] blender::draw::MeshletInstance (&meshlet_instance_buf)[];
  /** One instance counter per (group, facing, meshlet) slot, laid out like #command_index,
   * accumulated by the binning threads and consumed by the group's completing thread. */
  [[storage(6, read_write)]] uint (&instance_count_buf)[];
  [[storage(DRW_RESOURCE_ID_SLOT, write)]] uint (&resource_id_buf)[];

  [[push_constant]] int prototype_len;
  [[push_constant]] int visibility_word_per_draw;
  [[push_constant]] int view_shift;
  [[push_constant]] int view_len;
  [[push_constant]] bool use_custom_ids;

  /** First instance slot of one (meshlet, facing) region in a group, scaled by view_len, and
   * each meshlet's visible instances compact independently. */
  uint instance_region(DrawGroup group, uint meshlet, bool back_facing)
  {
    const uint back_len = group.len - group.front_facing_len;
    const uint region = back_facing ? (group.start + meshlet * back_len) :
                                      (group.start + group.command_slot_num * back_len +
                                       meshlet * group.front_facing_len);
    return region * uint(view_len);
  }

  /** Index of one (facing, meshlet) draw command of a group in the command buffer. */
  uint command_index(DrawGroup group, uint facing, uint meshlet)
  {
    return group.command_start + ((facing != 0u) ? group.command_slot_num : 0u) + meshlet;
  }

  /* Reset the group's GPU counters instead of re-uploading the data, and only the group's last
   * thread runs this, so it is thread-safe. */
  void reset_counters(uint group_id)
  {
    group_buf[group_id].front_facing_counter = 0u;
    group_buf[group_id].back_facing_counter = 0u;
    group_buf[group_id].total_counter = 0u;
  }

  /** One draw command per (group, facing, meshlet): every visible instance of the pair compacts
   * into the slot's single instanced draw, and groups without meshlets or with an expanded range
   * (base_index < -1) draw the whole range in the first slot only, while unused slots stay
   * pre-cleared. */
  void write_draw_call_meshlets(DrawGroup group, uint group_id)
  {
    const bool use_meshlets = (group.meshlet_count > 0) && (group.base_index >= -1);
    const bool indexed_draw = group.base_index >= 0;
    const uint meshlet_count = use_meshlets ? group.meshlet_count : 1u;

    for (uint facing = 0u; facing < 2u; facing++) {
      for (uint m = 0u; m < meshlet_count; m++) {
        uint vertex_len, vertex_first, base_index;
        if (use_meshlets) {
          blender::draw::DrawMeshlet meshlet = meshlet_buf[group.meshlet_offset + m];
          vertex_len = uint(meshlet.vertex_count);
          vertex_first = uint(meshlet.vertex_start);
          base_index = uint(meshlet.base_index);
        }
        else {
          vertex_len = uint(group.vertex_len);
          vertex_first = uint(group.vertex_first);
          base_index = uint(group.base_index);
        }

        const uint cmd_index = command_index(group, facing, m);
        /* The binning threads accumulate the slot's count with relaxed atomics. Reading it back
         * atomically is a best-effort improvement over a plain load, but note that relaxed atomics
         * on different addresses carry no formal happens-before edge: nothing in the Vulkan memory
         * model guarantees this thread observes every binning thread's increment, even though the
         * #total_counter RMW that made us the last thread is program-ordered after them in each
         * binning thread. A correct fix would need release/acquire semantics on the count itself,
         * or a memory barrier, which the previous plain-load code also lacked. */
        const uint instance_len = atomicAdd(instance_count_buf[cmd_index], 0u);
        const uint instance_first = instance_region(group, m, facing == 0u);

        DrawCommand cmd;
        if (indexed_draw) {
          cmd.indexed = DrawCommandIndexed{
              .vertex_len = vertex_len,
              .instance_len = instance_len,
              .vertex_first = vertex_first,
              .base_index = base_index,
              .instance_first = instance_first,
          };
        }
        else {
          cmd.array = DrawCommandArray{
              .vertex_len = vertex_len,
              .instance_len = instance_len,
              .vertex_first = vertex_first,
              .instance_first = instance_first,
          };
        }
        command_buf[cmd_index] = cmd;
      }
    }

    reset_counters(group_id);
  }
};

[[compute, local_size(DRW_COMMAND_GROUP_SIZE)]]
void command_gen([[resource_table]] GenerateCommand &srt,
                 [[global_invocation_id]] const uint3 global_id)
{
  int proto_id = int(global_id.x);
  if (proto_id >= srt.prototype_len) {
    return;
  }

  DrawPrototype proto = srt.prototype_buf[proto_id];
  const uint group_id = proto.group_id;
  bool is_inverted = (proto.res_id & 0x80000000u) != 0;
  uint resource_id = (proto.res_id & 0x7FFFFFFFu);
  DrawGroup group = srt.group_buf[group_id];
  const uint instance_id = proto.meshlet_instance_id;

  /* Each prototype is one (batch, resource, meshlet) triple whose #proto.meshlet_instance_id
   * indexes the dense #MeshletInstance array, and the instance's visibility bit is the sole gate:
   * a fallback prototype's instance is the batch's whole-mesh instance, carrying object-level
   * visibility. */

  /* Number of visible instances this prototype contributes to its command: one visibility word
   * per instance in multi-view mode, one packed bit per instance in single-view. */
  uint count = 0u;
  if (srt.visibility_word_per_draw > 0) {
    uint word_index = instance_id * uint(srt.visibility_word_per_draw);
    for (int i = 0; i < srt.visibility_word_per_draw; i++, word_index++) {
      count += uint(bitCount(srt.visibility_buf[word_index]));
    }
  }
  else if ((srt.visibility_buf[instance_id / 32u] & (1u << (instance_id % 32u))) != 0u) {
    count = proto.instance_len;
  }

  const bool use_meshlets = (group.meshlet_count > 0) && (group.base_index >= -1);

  /* Local meshlet slot, and the batch's meshlets are contiguous from #group.meshlet_offset, with
   * fallback groups keeping slot 0. */
  uint meshlet_local = 0u;
  if (use_meshlets) {
    const uint meshlet_id = srt.meshlet_instance_buf[instance_id].meshlet_id;
    meshlet_local = meshlet_id - group.meshlet_offset;
    if (srt.meshlet_buf[meshlet_id].vertex_count == 0u) {
      /* Empty meshlet: its bit stays set by the visibility pass, but it draws nothing. */
      count = 0u;
    }
  }

  if (count > 0u) {
    /* Bin this draw's instances into the (facing, meshlet) region, in front of the already binned
     * ones, and all visible instances of a meshlet share its single instanced draw. */
    const uint slot_stride = srt.use_custom_ids ? 2u : 1u;
    const uint cmd_index = srt.command_index(group, is_inverted ? 0u : 1u, meshlet_local);
    const uint region = srt.instance_region(group, meshlet_local, is_inverted);
    const uint offset = atomicAdd(srt.instance_count_buf[cmd_index], count);
    uint dst_index = (region + offset) * slot_stride;
    if (srt.visibility_word_per_draw > 0) {
      /* Multi-view: one view-encoded entry per visible view, so the draw covers exactly the
       * visible views. */
      uint word_index = instance_id * uint(srt.visibility_word_per_draw);
      for (int i = 0; i < srt.visibility_word_per_draw; i++, word_index++) {
        uint word = srt.visibility_buf[word_index];
        uint view_index = uint(i) * 32u;
        while (word != 0u) {
          if ((word & 1u) != 0u) {
            srt.resource_id_buf[dst_index] = view_index | (resource_id << srt.view_shift);
            if (srt.use_custom_ids) {
              srt.resource_id_buf[dst_index + 1] = proto.custom_id;
            }
            dst_index += slot_stride;
          }
          view_index++;
          word >>= 1u;
        }
      }
    }
    else {
      /* Single-view: one plain entry per instance. */
      for (uint i = 0u; i < count; i++) {
        srt.resource_id_buf[dst_index] = resource_id;
        if (srt.use_custom_ids) {
          srt.resource_id_buf[dst_index + 1] = proto.custom_id;
        }
        dst_index += slot_stride;
      }
    }
  }

  /* Skip the draw but still count towards the completion. */
  uint group_count = atomicAddAndGet(srt.group_buf[group_id].total_counter, 1u);
  if (group_count == group.prototype_total) {
    srt.write_draw_call_meshlets(group, group_id);
  }
}

PipelineCompute command_generate(command_gen);

}  // namespace draw
