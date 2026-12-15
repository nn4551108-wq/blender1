/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "testing/testing.h"

#include "BLI_math_vector_c.hh"
#include "BLI_memory_utils.hh"
#include "BLI_vector.hh"

#include "BKE_gtest_base.hh"

#include "bmesh.hh"

namespace blender {

class BMeshCoreTest : public bke::BlenderGTestBase {};

TEST_F(BMeshCoreTest, BMVertCreate)
{
  BMesh *bm;
  BMVert *bv1, *bv2, *bv3;
  const float co1[3] = {1.0f, 2.0f, 0.0f};

  BMeshCreateParams bmesh_create_params{};
  bmesh_create_params.use_toolflags = true;
  bm = BM_mesh_create(&bm_mesh_allocsize_default, &bmesh_create_params);
  EXPECT_EQ(bm->totvert, 0);
  /* make a custom layer so we can see if it is copied properly */
  BM_data_layer_add(bm, &bm->vdata, CD_PROP_FLOAT);
  bv1 = BM_vert_create(bm, co1, nullptr, BM_CREATE_NOP);
  ASSERT_TRUE(bv1 != nullptr);
  EXPECT_EQ(bv1->co[0], 1.0f);
  EXPECT_EQ(bv1->co[1], 2.0f);
  EXPECT_EQ(bv1->co[2], 0.0f);
  EXPECT_TRUE(is_zero_v3(bv1->no));
  EXPECT_EQ(bv1->head.htype, char(BM_VERT));
  EXPECT_EQ(bv1->head.hflag, 0);
  EXPECT_EQ(bv1->head.api_flag, 0);
  bv2 = BM_vert_create(bm, nullptr, nullptr, BM_CREATE_NOP);
  ASSERT_TRUE(bv2 != nullptr);
  EXPECT_TRUE(is_zero_v3(bv2->co));
  /* create with example should copy custom data but not select flag */
  BM_vert_select_set(bm, bv2, true);
  BM_elem_float_data_set(&bm->vdata, bv2, CD_PROP_FLOAT, 1.5f);
  bv3 = BM_vert_create(bm, co1, bv2, BM_CREATE_NOP);
  ASSERT_TRUE(bv3 != nullptr);
  EXPECT_FALSE(BM_elem_flag_test((BMElem *)bv3, BM_ELEM_SELECT));
  EXPECT_EQ(BM_elem_float_data_get(&bm->vdata, bv3, CD_PROP_FLOAT), 1.5f);
  EXPECT_EQ(BM_mesh_elem_count(bm, BM_VERT), 3);
  BM_mesh_free(bm);
}

TEST_F(BMeshCoreTest, BMOSlotMapInsertionOrderAndCopy)
{
  BMeshCreateParams params{};
  params.use_toolflags = true;
  BMesh *bm = BM_mesh_create(&bm_mesh_allocsize_default, &params);
  BLI_SCOPED_DEFER([&]() { BM_mesh_free(bm); });

  constexpr int count = 20;
  Vector<BMVert *> verts;
  verts.reserve(count + 1);
  for (int i = 0; i <= count; i++) {
    const float co[3] = {float(i), 0.0f, 0.0f};
    verts.append(BM_vert_create(bm, co, nullptr, BM_CREATE_NOP));
  }
  Vector<BMEdge *> edges;
  edges.reserve(count);
  for (int i = 0; i < count; i++) {
    edges.append(BM_edge_create(bm, verts[i], verts[i + 1], nullptr, BM_CREATE_NOP));
  }

  {
    BMOperator op_src;
    BMOperator op_dst;
    BMO_op_init(bm, &op_src, BMO_FLAG_DEFAULTS, "weld_verts");
    BLI_SCOPED_DEFER([&]() { BMO_op_finish(bm, &op_src); });
    BMO_op_init(bm, &op_dst, BMO_FLAG_DEFAULTS, "weld_verts");
    BLI_SCOPED_DEFER([&]() { BMO_op_finish(bm, &op_dst); });
    BMOpSlot *slot_src = BMO_slot_get(op_src.slots_in, "targetmap");
    for (int i = 0; i < count; i++) {
      /* Include a nullptr value on index 0 to verify present-key vs missing-key distinction. */
      BMO_slot_map_elem_insert(&op_src, slot_src, verts[i], (i == 0) ? nullptr : verts[i + 1]);
    }

    EXPECT_EQ(BMO_slot_map_len(op_src.slots_in, "targetmap"), count);
    EXPECT_TRUE(BMO_slot_map_contains(slot_src, verts[0]));
    EXPECT_FALSE(BMO_slot_map_contains(slot_src, verts[count]));
    void **null_payload = BMO_slot_map_data_get(slot_src, verts[0]);
    ASSERT_NE(null_payload, nullptr);
    EXPECT_EQ(*null_payload, nullptr);
    EXPECT_EQ(BMO_slot_map_data_get(slot_src, verts[count]), nullptr);

    BMOIter iter;
    int idx = 0;
    for (void *key = BMO_iter_new(&iter, op_src.slots_in, "targetmap", 0); key;
         key = BMO_iter_step(&iter), idx++)
    {
      ASSERT_LT(idx, count);
      EXPECT_EQ(key, verts[idx]);
      EXPECT_EQ(BMO_iter_map_value_ptr(&iter), (idx == 0) ? nullptr : verts[idx + 1]);
    }
    EXPECT_EQ(idx, count);
    EXPECT_EQ(BMO_iter_map_value_p(&iter), nullptr);

    /* Copy preserves insertion order and owns independent storage. */
    BMO_slot_copy(&op_src, slots_in, "targetmap", &op_dst, slots_in, "targetmap");
    BMO_slot_map_elem_insert(&op_src, slot_src, verts[count], verts[0]);
    EXPECT_EQ(BMO_slot_map_len(op_dst.slots_in, "targetmap"), count);
    idx = 0;
    for (void *key = BMO_iter_new(&iter, op_dst.slots_in, "targetmap", 0); key;
         key = BMO_iter_step(&iter), idx++)
    {
      ASSERT_LT(idx, count);
      EXPECT_EQ(key, verts[idx]);
      EXPECT_EQ(BMO_iter_map_value_ptr(&iter), (idx == 0) ? nullptr : verts[idx + 1]);
    }
    EXPECT_EQ(idx, count);
  }

  /* Scalar float map preserves 0.0f and insertion order. */
  {
    BMOperator op_flt;
    BMO_op_init(bm, &op_flt, BMO_FLAG_DEFAULTS, "subdivide_edges");
    BLI_SCOPED_DEFER([&]() { BMO_op_finish(bm, &op_flt); });
    BMOpSlot *slot_flt = BMO_slot_get(op_flt.slots_in, "edge_percents");
    for (int i = 0; i < count; i++) {
      BMO_slot_map_float_insert(&op_flt, slot_flt, edges[i], float(i) * 0.25f);
    }
    EXPECT_EQ(BMO_slot_map_float_get(slot_flt, edges[0]), 0.0f);
    EXPECT_EQ(BMO_slot_map_float_get(slot_flt, edges[3]), 0.75f);
    BMOIter iter;
    int idx = 0;
    for (void *key = BMO_iter_new(&iter, op_flt.slots_in, "edge_percents", 0); key;
         key = BMO_iter_step(&iter), idx++)
    {
      ASSERT_LT(idx, count);
      EXPECT_EQ(key, edges[idx]);
    }
    EXPECT_EQ(idx, count);
  }

  /* Empty-map (set) slot tolerates duplicate insertions idempotently in insertion order. */
  {
    BMOperator op_set;
    BMO_op_init(bm, &op_set, BMO_FLAG_DEFAULTS, "extrude_face_region");
    BLI_SCOPED_DEFER([&]() { BMO_op_finish(bm, &op_set); });
    BMOpSlot *slot_set = BMO_slot_get(op_set.slots_in, "edges_exclude");
    for (int i = 0; i < count; i++) {
      BMO_slot_map_empty_insert(&op_set, slot_set, edges[i]);
    }
    BMO_slot_map_empty_insert(&op_set, slot_set, edges[0]);
    BMO_slot_map_empty_insert(&op_set, slot_set, edges[count - 1]);
    EXPECT_EQ(BMO_slot_map_len(op_set.slots_in, "edges_exclude"), count);
    BMOIter iter;
    int idx = 0;
    for (void *key = BMO_iter_new(&iter, op_set.slots_in, "edges_exclude", 0); key;
         key = BMO_iter_step(&iter), idx++)
    {
      ASSERT_LT(idx, count);
      EXPECT_EQ(key, edges[idx]);
    }
    EXPECT_EQ(idx, count);
  }
}

TEST_F(BMeshCoreTest, BMOExtrudeEdgeOnlyDeterministicOrder)
{
  BMeshCreateParams params{};
  params.use_toolflags = true;
  BMesh *bm = BM_mesh_create(&bm_mesh_allocsize_default, &params);
  BLI_SCOPED_DEFER([&]() { BM_mesh_free(bm); });

  constexpr int edge_count = 16;
  Vector<BMVert *> verts;
  verts.reserve(edge_count + 1);
  for (int i = 0; i <= edge_count; i++) {
    const float co[3] = {float(i), 0.0f, 0.0f};
    verts.append(BM_vert_create(bm, co, nullptr, BM_CREATE_NOP));
  }
  for (int i = 0; i < edge_count; i++) {
    BM_edge_create(bm, verts[i], verts[i + 1], nullptr, BM_CREATE_NOP);
  }

  BMOperator op;
  BMO_op_initf(bm, &op, BMO_FLAG_DEFAULTS, "extrude_edge_only edges=%ae");
  BLI_SCOPED_DEFER([&]() { BMO_op_finish(bm, &op); });
  BMO_op_exec(bm, &op);

  BMOIter iter;
  BMFace *f;
  int idx = 0;
  BMO_ITER (f, &iter, op.slots_out, "geom.out", BM_FACE) {
    float min_x = 1e30f;
    BMLoop *l_iter, *l_first;
    l_iter = l_first = BM_FACE_FIRST_LOOP(f);
    do {
      if (l_iter->v->co[0] < min_x) {
        min_x = l_iter->v->co[0];
      }
    } while ((l_iter = l_iter->next) != l_first);
    EXPECT_EQ(int(min_x), idx);
    idx++;
  }
  EXPECT_EQ(idx, edge_count);
}

}  // namespace blender
