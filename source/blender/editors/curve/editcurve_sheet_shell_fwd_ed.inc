/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_shell_fwd.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

#pragma once


static wmOperatorStatus sheet_pull_invoke(bContext *C, wmOperator *op, const wmEvent *event);

static wmOperatorStatus sheet_pull_modal(bContext *C, wmOperator *op, const wmEvent *event);

static void sheet_pull_cancel(bContext *C, wmOperator *op);

static int sheet_pick_mode(int mode);

static void sheet_selection_draw_ensure(ARegion *region);

/**
 * Face under the world ray on the mesh the viewport draws, or false when that mesh
 * does not carry sheet ids yet. The coarse carrier grid is the fallback.
 */
static bool sheet_display_ray_face(const bContext *C,
                                   Object *ob,
                                   const float orig[3],
                                   const float dir[3],
                                   int *r_face_id);

static bool face_all_imprint(const Curve *cu, int face_id);

static int face_id_for_nurb(Curve *cu, int nu_index, bool prefer_whole);

static void polyline_simplify(const Vector<float> &pts, const int i0, const int i1, const float tol, Vector<int> &keep);

static bool ray_triangle(const float orig[3], const float dir[3], const float a[3], const float b[3], const float c[3], float *r_t, float *r_ndot);

static int nurb_ray_crossings(Nurb *nu, const float orig[3], const float dir[3], bool *r_tangent);

static void nurb_ray_hit_times(Nurb *nu, const float orig[3], const float dir[3], Vector<float> &times);

static bool ray_inside(Curve *cu, const Vector<int> &nus, const float co[3], const float dir[3]);

static int sheet_boolean_scene(
    bContext *C, Object *sheet, int op_type, const char **r_msg, Vector<Object *> *r_tools);

int ed_sheet_boolean_objects(bContext *C, Object *sheet, int op_type, const char **r_msg);

bool ed_sheet_boolean_apply(Object *shell, Object *ob_b, Nurb *nu_a, Nurb *nu_b, const EdSSIResult *ssi, int trim_type);

bool ed_sheet_face_is_whole_nurb(Object *ob, const Nurb *nu);

Nurb *ed_sheet_edit_carrier(Object *ob, Nurb *nu);

static void face_point_at_uv(Nurb *nu, float s, float t, float p[3]);

static bool pcurve_is_cyclic(const CurveOnSurf &cos);

static wmOperatorStatus sheet_pull_exec(bContext *C, wmOperator *op);

void ed_sheet_set_boundary_continuity(Object *ob, int level);

static bool sheet_select_clear(Curve *cu);

static void sheet_select_edge(Curve *cu, CurveSheetEdge *edge, const bool loop);

static CurveSheetEdge *sheet_loop_side(Curve *cu, CurveSheetEdge *edge, const int face_id);

static int sheet_ray_face_id(Object *ob, const float orig[3], const float dir[3]);

static int sheet_select_mode_of(bContext *C, wmOperator *op);

static wmOperatorStatus sheet_select_exec(bContext *C, wmOperator *op);

static wmOperatorStatus sheet_select_invoke(bContext *C, wmOperator *op, const wmEvent *event);

static bool sheet_select_poll(bContext *C);

void SURFACE_OT_sheet_select(wmOperatorType *ot);

void SURFACE_OT_sheet_pull_face(wmOperatorType *ot);


struct SheetPickResult {
  Object *owner = nullptr;
  int element = 0;
  int face = 0;
  uint64_t occurrence = 0;
  float pixels = FLT_MAX;
  float depth = FLT_MAX;
  float3 position = float3(0.0f);
  bool writable = false;
  int body = 0;
  const Mesh *mesh = nullptr;
  float4x4 matrix = float4x4::identity();
  uint64_t instance = 0;
};

/** Per-query snapshots. Depsgraph iterator objects are temporary and must never be retained. */
struct SheetSceneMesh {
  Object *owner = nullptr;
  const Mesh *mesh = nullptr;
  float4x4 matrix = float4x4::identity();
  uint64_t instance = 0;
  bool writable = false;
  bool selectable = false;
};
static Vector<SheetSceneMesh> sheet_scene_meshes(const bContext *C);
static uint64_t sheet_mesh_occurrence(const SheetSceneMesh &item, int face);
static bool sheet_readonly_selection_visible(const bContext *C);
static SheetPickResult sheet_scene_pick(const bContext *C, ARegion *region, const float2 &mval,
                                        int mode);
static SheetPickResult sheet_scene_ray(const bContext *C, const float3 &origin,
                                       const float3 &direction, int mode);
static wmOperatorStatus sheet_pick_apply(bContext *C, wmOperator *op, const SheetPickResult &pick,
                                         int mode);
static wmOperatorStatus sheet_box_query_exec(bContext *C, wmOperator *op);
static Vector<int> sheet_body_faces(const bContext *C, Object *ob, int face_id);
static bool sheet_owner_writable(const Object *ob);
static void sheet_pick_activate(bContext *C, Object *ob);
static bool sheet_point_visible(const bContext *C, ARegion *region, const float3 &position,
                                Span<SheetSceneMesh> meshes);
static void sheet_view_ray(const bContext *C, ARegion *region, const float2 &mval,
                           float3 &origin, float3 &direction);
static void sheet_edge_screen_points(ARegion *region, Object *ob, int edge_id, Vector<float3> &points);

static const Mesh *sheet_owner_mesh(const bContext *C, Object *ob, const Object **r_eval);

static bool sheet_xray(const bContext *C);
static void sheet_readonly_draw(const bContext *C, ARegion *region);
