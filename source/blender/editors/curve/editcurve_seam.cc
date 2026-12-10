/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The seam table: every seam of the visible surfaces, measured with one ruler
 * (#bke::nurbs_seam), with the level the roles of its two sides ask for and the level it meets.
 *
 * Seams are found in this order, each pair of surfaces taken once:
 * 1. Inside a sheet: a curve with a coedge on each of two faces, measured along its UV samples.
 * 2. Between objects: a #CurveSharedEdge, along the trim on its first surface.
 * 3. A continuity link, along its edge on the dependent surface.
 * 4. What is left: open edges (sides of surfaces in no sheet, laminar sheet edges) paired with the
 *    nearest other open edge within the sewing tolerance, each edge at most once.
 *
 * The table lives only at runtime: not in the file, not in undo. Each row keeps a hash of the
 * control points and placement of its two surfaces; a row whose surfaces changed since draws gray
 * until the table is measured again. It is measured by #SURFACE_OT_seam_check, and again, while
 * it is shown, after a commit tags it (#ED_seam_table_tag_dirty): a sheet modal confirm, a history
 * replay, a match, blend or patch. A continuous preview does not measure.
 */

#include <algorithm>
#include <cstring>
#include <string>

#include "DNA_curve_types.h"
#include "DNA_layer_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_windowmanager_types.h"

#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"
#include "BLI_string.hh"
#include "BLI_time.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_layer.hh"
#include "BKE_main.hh"
#include "BKE_nurbs_quality.hh"
#include "BKE_nurbs_seam.hh"
#include "BKE_report.hh"
#include "BKE_screen.hh"
#include "BKE_wm_runtime.hh"

#include "ED_screen.hh"
#include "ED_space_api.hh"

#include "GPU_immediate.hh"
#include "GPU_matrix.hh"
#include "GPU_state.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "curve_intern.hh"
#include "editcurve_match.hh"

namespace blender {

namespace nq = bke::nurbs_quality;
namespace ns = bke::nurbs_seam;

enum SeamKind {
  SEAM_SHEET = 0,
  SEAM_SHARED = 1,
  SEAM_LINK = 2,
  SEAM_OPEN = 3,
};

static const char *seam_kind_name(const int kind)
{
  switch (kind) {
    case SEAM_SHEET:
      return "sheet";
    case SEAM_SHARED:
      return "shared";
    case SEAM_LINK:
      return "link";
    default:
      return "open";
  }
}

struct SeamRow {
  int kind = SEAM_SHEET;
  uint32_t uid_a = 0, uid_b = 0;
  int nu_a = -1, nu_b = -1;
  /** The sheet coedge, for a seam inside a sheet. */
  int edge_id = 0;
  std::string name_a, name_b;
  int role_a = CU_SURF_ROLE_UNSET, role_b = CU_SURF_ROLE_UNSET;
  /** What the roles ask (#ns::required_level), -1 for measured only. */
  int required = -1;
  EdSeamDeviation dev;
  /** #surface_hash of both sides when measured. */
  uint64_t hash = 0;
  /** Where the seam is, world space. */
  Vector<float3> line;

  bool fails() const
  {
    return required >= 0 && dev.level < required;
  }
};

struct SeamTable {
  Vector<SeamRow> rows;
  bool shown = false;
  bool dirty = false;
  double ms = 0.0;
  void *draw_handle = nullptr;
  /** The last finished operator when the table was measured: a new one is a commit. */
  const wmOperator *last_op = nullptr;
  int op_count = 0;
};

static SeamTable &seam_table()
{
  static SeamTable table;
  return table;
}

void ED_seam_table_tag_dirty()
{
  seam_table().dirty = true;
}

/* -------------------------------------------------------------------- */
/** \name Change detection
 * \{ */

static uint64_t hash_bytes(uint64_t h, const void *data, const size_t size)
{
  const uint8_t *p = static_cast<const uint8_t *>(data);
  for (size_t i = 0; i < size; i++) {
    h = (h ^ p[i]) * 1099511628211ull;
  }
  return h;
}

/** What a measurement of surface \a nu of \a ob depends on: its points, knots and placement. */
static uint64_t surface_hash(const Object *ob, const Nurb *nu)
{
  uint64_t h = 1469598103934665603ull;
  if (ob == nullptr || nu == nullptr) {
    return h;
  }
  h = hash_bytes(h, ob->object_to_world().ptr(), sizeof(float[4][4]));
  const int dims[6] = {nu->pntsu, nu->pntsv, nu->orderu, nu->orderv, nu->flagu, nu->flagv};
  h = hash_bytes(h, dims, sizeof(dims));
  if (nu->bp != nullptr) {
    for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
      h = hash_bytes(h, nu->bp[i].vec, sizeof(float[4]));
    }
  }
  if (nu->knotsu != nullptr) {
    h = hash_bytes(h, nu->knotsu, sizeof(float) * size_t(KNOTSU(nu)));
  }
  if (nu->knotsv != nullptr) {
    h = hash_bytes(h, nu->knotsv, sizeof(float) * size_t(KNOTSV(nu)));
  }
  return h;
}

static uint64_t pair_hash(const Object *ob_a, const Nurb *nu_a, const Object *ob_b, const Nurb *nu_b)
{
  return surface_hash(ob_a, nu_a) * 31ull + surface_hash(ob_b, nu_b);
}

static Nurb *surface_at(Object *ob, const int index)
{
  if (ob == nullptr || ob->data == nullptr || index < 0) {
    return nullptr;
  }
  Nurb *nu = static_cast<Nurb *>(BLI_findlink(&id_cast<Curve *>(ob->data)->nurb, index));
  return (nu != nullptr && nu->pntsv > 1 && nu->bp != nullptr) ? nu : nullptr;
}

static Map<uint32_t, Object *> objects_by_uid(Main *bmain)
{
  Map<uint32_t, Object *> map;
  for (Object &ob : bmain->objects) {
    map.add(ob.id.session_uid, &ob);
  }
  return map;
}

/** The row's surfaces changed since it was measured, or are gone. */
static bool row_stale(const SeamRow &row, const Map<uint32_t, Object *> &objects)
{
  Object *ob_a = objects.lookup_default(row.uid_a, nullptr);
  Object *ob_b = objects.lookup_default(row.uid_b, nullptr);
  Nurb *nu_a = surface_at(ob_a, row.nu_a);
  Nurb *nu_b = surface_at(ob_b, row.nu_b);
  return nu_a == nullptr || nu_b == nullptr || pair_hash(ob_a, nu_a, ob_b, nu_b) != row.hash;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Collecting the seams
 * \{ */

static std::string pair_key(const uint32_t uid_a, const int nu_a, const uint32_t uid_b, const int nu_b)
{
  const uint64_t a = (uint64_t(uid_a) << 20) | uint64_t(nu_a & 0xfffff);
  const uint64_t b = (uint64_t(uid_b) << 20) | uint64_t(nu_b & 0xfffff);
  return std::to_string(std::min(a, b)) + ":" + std::to_string(std::max(a, b));
}

static void row_finish(Main *bmain, SeamRow &row, Object *ob_a, Object *ob_b, const int raise, const int cap)
{
  row.uid_a = ob_a->id.session_uid;
  row.uid_b = ob_b->id.session_uid;
  row.name_a = ob_a->id.name + 2;
  row.name_b = ob_b->id.name + 2;
  row.role_a = nq::role_get(bmain, ob_a, row.nu_a);
  row.role_b = nq::role_get(bmain, ob_b, row.nu_b);
  row.required = ns::required_level(row.role_a, row.role_b, raise, cap);
  row.hash = pair_hash(ob_a, surface_at(ob_a, row.nu_a), ob_b, surface_at(ob_b, row.nu_b));
}

/** An open edge waiting for a partner. */
struct OpenEdge {
  Object *ob = nullptr;
  int nu_index = -1;
  Vector<float3> line;
  float tol = 0.0f;
  float3 lo, hi;
  bool taken = false;
};

static float point_polyline_distance(const float3 &p, const Span<float3> line)
{
  float best = FLT_MAX;
  for (int i = 0; i + 1 < line.size(); i++) {
    const float3 d = line[i + 1] - line[i];
    const float len2 = math::length_squared(d);
    const float t = len2 > 0.0f ? std::clamp(math::dot(p - line[i], d) / len2, 0.0f, 1.0f) : 0.0f;
    best = std::min(best, math::distance(p, line[i] + d * t));
  }
  return line.size() == 1 ? math::distance(p, line[0]) : best;
}

/** The larger of the two one-sided distances between \a a and \a b. */
static float polyline_gap(const Span<float3> a, const Span<float3> b)
{
  float gap = 0.0f;
  for (const float3 &p : a) {
    gap = std::max(gap, point_polyline_distance(p, b));
  }
  for (const float3 &p : b) {
    gap = std::max(gap, point_polyline_distance(p, a));
  }
  return gap;
}

static void open_edge_bounds(OpenEdge &e)
{
  e.lo = float3(FLT_MAX);
  e.hi = float3(-FLT_MAX);
  for (const float3 &p : e.line) {
    e.lo = math::min(e.lo, p);
    e.hi = math::max(e.hi, p);
  }
}

static void collect_open_edges(Object *ob, Vector<OpenEdge> &r_edges)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = std::max(cu->sheet_tol, 1.0e-6f);
  if (!BLI_listbase_is_empty(&cu->sheet_faces)) {
    Vector<EdSheetOpenEdge> open;
    ed_sheet_open_edges(ob, open);
    for (EdSheetOpenEdge &o : open) {
      OpenEdge e;
      e.ob = ob;
      e.nu_index = o.nu_index;
      e.line = std::move(o.line);
      e.tol = tol;
      open_edge_bounds(e);
      r_edges.append(std::move(e));
    }
    return;
  }
  int index = 0;
  for (Nurb &nu : cu->nurb) {
    if (nu.pntsv > 1 && nu.bp != nullptr) {
      int sides[8];
      const int n = ED_patch_list_sides(&nu, sides, 8);
      for (int s = 0; s < n; s++) {
        OpenEdge e;
        e.ob = ob;
        e.nu_index = index;
        e.tol = tol;
        constexpr int samples = 17;
        for (int i = 0; i < samples; i++) {
          float3 p;
          if (ED_patch_sample_side(ob, &nu, sides[s], float(i) / float(samples - 1), &p.x, nullptr, nullptr)) {
            e.line.append(p);
          }
        }
        if (e.line.size() >= 2) {
          open_edge_bounds(e);
          r_edges.append(std::move(e));
        }
      }
    }
    index++;
  }
}

/** World points along the trim of shared edge \a edge on its first surface. */
static bool shared_edge_line(const CurveSharedEdge &edge, Nurb *host, Vector<float3> &r_line)
{
  r_line.clear();
  NurbTrim *trim = (edge.trim_index_a >= 0) ?
                       static_cast<NurbTrim *>(BLI_findlink(&host->trims, edge.trim_index_a)) :
                       nullptr;
  if (trim == nullptr || BLI_listbase_is_empty(&trim->nurb_list)) {
    return false;
  }
  CurveOnSurf probe = {};
  probe.nurb_list = trim->nurb_list;
  float *uv = nullptr;
  const int n = BKE_curve_on_surf_sample_uv(&probe, &uv);
  if (n >= 2 && uv != nullptr) {
    float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
    BKE_nurbs_domain(host, &umin, &umax, &vmin, &vmax);
    for (int i = 0; i < n; i++) {
      float p[3], du[3], dv[3];
      BKE_nurb_eval_surface(host,
                            umin + uv[i * 2] * (umax - umin),
                            vmin + uv[i * 2 + 1] * (vmax - vmin),
                            p,
                            du,
                            dv,
                            nullptr,
                            nullptr,
                            nullptr);
      r_line.append(math::transform_point(edge.ob_a->object_to_world(), float3(p)));
    }
  }
  if (uv != nullptr) {
    MEM_freeN(uv);
  }
  return r_line.size() >= 2;
}

/** Whether an operator finished since the table was measured; remembers the newest one. */
static bool seam_table_op_finished(const bContext *C, const bool remember)
{
  SeamTable &table = seam_table();
  const wmWindowManager *wm = CTX_wm_manager(C);
  if (wm == nullptr) {
    return false;
  }
  const wmOperator *last = wm->runtime->operators.last();
  const int count = BLI_listbase_count(&wm->runtime->operators);
  const bool changed = last != table.last_op || count != table.op_count;
  if (remember) {
    table.last_op = last;
    table.op_count = count;
  }
  return changed;
}

static void seam_table_build(bContext *C)
{
  SeamTable &table = seam_table();
  table.rows.clear();
  table.dirty = false;
  seam_table_op_finished(C, true);
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  if (bmain == nullptr || scene == nullptr || view_layer == nullptr) {
    return;
  }
  const double t0 = BLI_time_now_seconds();
  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  Vector<Object *> objects;
  for (Base &base : *BKE_view_layer_object_bases_get(view_layer)) {
    Object *ob = base.object;
    if (ob != nullptr && ob->type == OB_SURF && ob->data != nullptr &&
        (base.flag & BASE_ENABLED_AND_VISIBLE_IN_DEFAULT_VIEWPORT) != 0)
    {
      objects.append(ob);
    }
  }
  Set<std::string> covered;

  /* 1. Inside each sheet. */
  for (Object *ob : objects) {
    Vector<EdSheetSeam> seams;
    ed_sheet_seams(ob, seams);
    for (EdSheetSeam &seam : seams) {
      SeamRow row;
      row.kind = SEAM_SHEET;
      row.nu_a = seam.nu_a;
      row.nu_b = seam.nu_b;
      row.edge_id = seam.edge_id;
      if (!ed_sheet_edge_deviation(ob, seam.edge_id, row.dev)) {
        continue;
      }
      row.line = std::move(seam.line);
      row_finish(bmain, row, ob, ob, seam.continuity, seam.cap);
      covered.add(pair_key(row.uid_a, row.nu_a, row.uid_b, row.nu_b));
      table.rows.append(std::move(row));
    }
  }

  /* 2. Shared edges between two objects. */
  Set<int> shared_done;
  for (Object *ob : objects) {
    for (const CurveSharedEdge &edge : id_cast<Curve *>(ob->data)->shared_edges) {
      if (edge.ob_a == nullptr || edge.ob_b == nullptr || edge.ob_a == edge.ob_b ||
          !shared_done.add(edge.edge_id) || !objects.contains(edge.ob_a) || !objects.contains(edge.ob_b))
      {
        continue;
      }
      Nurb *nu_a = surface_at(edge.ob_a, edge.nu_index_a);
      Nurb *nu_b = surface_at(edge.ob_b, edge.nu_index_b);
      SeamRow row;
      row.kind = SEAM_SHARED;
      row.nu_a = edge.nu_index_a;
      row.nu_b = edge.nu_index_b;
      if (nu_a == nullptr || nu_b == nullptr || !shared_edge_line(edge, nu_a, row.line) ||
          !ED_surface_seam_deviation(row.line, edge.ob_a, nu_a, edge.ob_b, nu_b, row.dev))
      {
        continue;
      }
      row_finish(bmain, row, edge.ob_a, edge.ob_b, -1, 3);
      covered.add(pair_key(row.uid_a, row.nu_a, row.uid_b, row.nu_b));
      table.rows.append(std::move(row));
    }
  }

  /* 3. Continuity links, from the side that follows. */
  for (Object *ob : objects) {
    EdSurfLinkEdge links[16];
    const int n = ED_curve_link_edges(ob, links, 16);
    Nurb *nu = ED_curve_link_surface(ob);
    for (int i = 0; i < n && nu != nullptr; i++) {
      if (!links[i].dependent) {
        continue;
      }
      Object *other = ED_curve_link_other(bmain, ob, links[i].record);
      Nurb *other_nu = ED_curve_link_surface(other);
      if (other == nullptr || other_nu == nullptr || !objects.contains(other)) {
        continue;
      }
      SeamRow row;
      row.kind = SEAM_LINK;
      row.nu_a = BLI_findindex(&id_cast<Curve *>(ob->data)->nurb, nu);
      row.nu_b = BLI_findindex(&id_cast<Curve *>(other->data)->nurb, other_nu);
      if (!ED_curve_link_deviation(bmain, ob, links[i].record, row.dev)) {
        continue;
      }
      for (int k = 0; k <= 24; k++) {
        float3 p;
        if (ED_patch_sample_side(ob, nu, links[i].side, float(k) / 24.0f, &p.x, nullptr, nullptr)) {
          row.line.append(p);
        }
      }
      row_finish(bmain, row, ob, other, links[i].cont, 3);
      covered.add(pair_key(row.uid_a, row.nu_a, row.uid_b, row.nu_b));
      table.rows.append(std::move(row));
    }
  }

  /* A gap step's two edges are apart on purpose, measured by the step: not a seam. */
  for (Curve &cu : bmain->curves) {
    for (const CurveHistStep &step : cu.hist_steps) {
      const CurveHistInput *ia = static_cast<const CurveHistInput *>(step.inputs.first_);
      const CurveHistInput *ib = ia ? ia->next : nullptr;
      EdSurfPick pa{nullptr, nullptr}, pb{nullptr, nullptr};
      if (step.type == CU_HIST_GAP && ib != nullptr && ed_curve_history_input_pick(ia, pa) &&
          ed_curve_history_input_pick(ib, pb) && pa.ob && pb.ob)
      {
        covered.add(pair_key(pa.ob->id.session_uid,
                             BLI_findindex(&id_cast<Curve *>(pa.ob->data)->nurb, pa.nu),
                             pb.ob->id.session_uid,
                             BLI_findindex(&id_cast<Curve *>(pb.ob->data)->nurb, pb.nu)));
      }
    }
  }

  /* 4. Open edges, paired once with the nearest one within the sewing tolerance. */
  Vector<OpenEdge> open;
  for (Object *ob : objects) {
    collect_open_edges(ob, open);
  }
  struct Candidate {
    int i, j;
    float gap;
  };
  Vector<Candidate> candidates;
  for (int i = 0; i < open.size(); i++) {
    for (int j = i + 1; j < open.size(); j++) {
      const OpenEdge &a = open[i];
      const OpenEdge &b = open[j];
      if (a.ob == b.ob && a.nu_index == b.nu_index) {
        continue;
      }
      const float tol = std::max(a.tol, b.tol);
      if (a.lo.x > b.hi.x + tol || b.lo.x > a.hi.x + tol || a.lo.y > b.hi.y + tol || b.lo.y > a.hi.y + tol ||
          a.lo.z > b.hi.z + tol || b.lo.z > a.hi.z + tol)
      {
        continue;
      }
      if (covered.contains(pair_key(a.ob->id.session_uid, a.nu_index, b.ob->id.session_uid, b.nu_index))) {
        continue;
      }
      const float gap = polyline_gap(a.line, b.line);
      if (gap <= tol) {
        candidates.append({i, j, gap});
      }
    }
  }
  std::sort(candidates.begin(), candidates.end(), [](const Candidate &x, const Candidate &y) { return x.gap < y.gap; });
  for (const Candidate &c : candidates) {
    OpenEdge &a = open[c.i];
    OpenEdge &b = open[c.j];
    if (a.taken || b.taken) {
      continue;
    }
    SeamRow row;
    row.kind = SEAM_OPEN;
    row.nu_a = a.nu_index;
    row.nu_b = b.nu_index;
    Nurb *nu_a = surface_at(a.ob, a.nu_index);
    Nurb *nu_b = surface_at(b.ob, b.nu_index);
    if (nu_a == nullptr || nu_b == nullptr || !ED_surface_seam_deviation(a.line, a.ob, nu_a, b.ob, nu_b, row.dev)) {
      continue;
    }
    a.taken = b.taken = true;
    row.line = a.line;
    row_finish(bmain, row, a.ob, b.ob, -1, 3);
    table.rows.append(std::move(row));
  }
  table.ms = 1000.0 * (BLI_time_now_seconds() - t0);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Drawing
 * \{ */

static void seam_row_color(const SeamRow &row, const bool stale, float r_color[4])
{
  if (stale) {
    copy_v4_fl4(r_color, 0.55f, 0.55f, 0.55f, 0.8f);
  }
  else if (row.required < 0) {
    /* Measured, not judged: no role on one side. */
    copy_v4_fl4(r_color, 0.35f, 0.65f, 1.0f, 0.95f);
  }
  else if (row.fails()) {
    copy_v4_fl4(r_color, 1.0f, 0.2f, 0.15f, 1.0f);
  }
  else {
    copy_v4_fl4(r_color, 0.2f, 0.85f, 0.35f, 0.95f);
  }
}

/** The measure to mark on a row: the first one over the asked level, else the worst by tolerance. */
static int seam_row_worst(const SeamRow &row)
{
  if (row.fails()) {
    return std::clamp(row.dev.level + 1, 0, 3);
  }
  int worst = 0;
  float ratio = -1.0f;
  for (int k = 0; k < 4; k++) {
    const float v = row.dev.value(k);
    if (v >= 0.0f && row.dev.tol[k] > 0.0f && v / row.dev.tol[k] > ratio) {
      ratio = v / row.dev.tol[k];
      worst = k;
    }
  }
  return worst;
}

static void seam_table_draw(const bContext *C, ARegion * /*region*/, void * /*arg*/)
{
  SeamTable &table = seam_table();
  /* A sheet commit or rollback checked since the last draw (#ed_sheet_seam_dirty_take). */
  table.dirty |= ed_sheet_seam_dirty_take();
  if (!table.shown) {
    return;
  }
  Main *bmain = CTX_data_main(C);
  if (bmain == nullptr) {
    return;
  }
  /* A commit tagged it, or an operator finished and left a row stale. A modal preview has not
   * finished, so it draws its rows gray and does not measure. */
  if (!table.dirty && seam_table_op_finished(C, false)) {
    const Map<uint32_t, Object *> objects = objects_by_uid(bmain);
    for (const SeamRow &row : table.rows) {
      if (row_stale(row, objects)) {
        table.dirty = true;
        break;
      }
    }
    if (!table.dirty) {
      seam_table_op_finished(C, true);
    }
  }
  if (table.dirty) {
    seam_table_build(const_cast<bContext *>(C));
  }
  if (table.rows.is_empty()) {
    return;
  }
  const Map<uint32_t, Object *> objects = objects_by_uid(bmain);
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_depth_test(GPU_DEPTH_NONE);
  GPU_line_width(3.0f);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  Vector<std::pair<float3, int>> marks;
  for (const SeamRow &row : table.rows) {
    if (row.line.size() < 2) {
      continue;
    }
    const bool stale = row_stale(row, objects);
    float color[4];
    seam_row_color(row, stale, color);
    immUniformColor4fv(color);
    immBegin(GPU_PRIM_LINE_STRIP, uint(row.line.size()));
    for (const float3 &p : row.line) {
      immVertex3fv(pos, p);
    }
    immEnd();
    if (!stale) {
      marks.append({row.dev.co[seam_row_worst(row)], row.fails() ? 1 : 0});
    }
  }
  immUnbindProgram();
  GPU_line_width(1.0f);
  if (!marks.is_empty()) {
    /* The worst place of each seam: red where it fails, white otherwise. */
    GPUVertFormat *pformat = immVertexFormat();
    const uint ppos = GPU_vertformat_attr_add(pformat, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    immBindBuiltinProgram(GPU_SHADER_3D_POINT_UNIFORM_SIZE_UNIFORM_COLOR_AA);
    for (const int failing : {0, 1}) {
      immUniform1f("size", failing ? 11.0f : 7.0f);
      immUniform4f("color", 1.0f, failing ? 0.15f : 1.0f, failing ? 0.1f : 1.0f, 1.0f);
      int count = 0;
      for (const auto &mark : marks) {
        count += mark.second == failing;
      }
      if (count == 0) {
        continue;
      }
      immBegin(GPU_PRIM_POINTS, uint(count));
      for (const auto &mark : marks) {
        if (mark.second == failing) {
          immVertex3fv(ppos, mark.first);
        }
      }
      immEnd();
    }
    immUnbindProgram();
  }
  GPU_depth_test(GPU_DEPTH_LESS_EQUAL);
  GPU_blend(GPU_BLEND_NONE);
}

static void seam_table_draw_ensure(ARegion *region)
{
  SeamTable &table = seam_table();
  if (table.draw_handle == nullptr && region != nullptr && region->runtime->type != nullptr) {
    table.draw_handle = ED_region_draw_cb_activate(
        region->runtime->type, seam_table_draw, nullptr, REGION_DRAW_POST_VIEW);
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Operator
 * \{ */

static void seam_row_describe(const SeamRow &row, const int index, char *dst, const size_t dst_maxncpy)
{
  char need[16];
  if (row.required >= 0) {
    SNPRINTF(need, "G%d", row.required);
  }
  else {
    STRNCPY(need, "none");
  }
  char measures[400];
  ED_seam_deviation_describe(row.dev, measures, sizeof(measures));
  BLI_snprintf(dst,
               dst_maxncpy,
               "Seam %d (%s) %s[%d] %s / %s[%d] %s: need %s, %s",
               index,
               seam_kind_name(row.kind),
               row.name_a.c_str(),
               row.nu_a,
               nq::role_name(row.role_a),
               row.name_b.c_str(),
               row.nu_b,
               nq::role_name(row.role_b),
               need,
               measures);
}

static wmOperatorStatus seam_check_exec(bContext *C, wmOperator *op)
{
  SeamTable &table = seam_table();
  if (RNA_boolean_get(op->ptr, "hide")) {
    table.shown = false;
    table.rows.clear();
    WM_main_add_notifier(NC_OBJECT | ND_DRAW, nullptr);
    return OPERATOR_FINISHED;
  }
  seam_table_build(C);
  table.shown = true;
  seam_table_draw_ensure(CTX_wm_region(C));
  int pass = 0, fail = 0, info = 0;
  for (const SeamRow &row : table.rows) {
    if (row.required < 0) {
      info++;
    }
    else if (row.fails()) {
      fail++;
    }
    else {
      pass++;
    }
  }
  const int rows_wanted = RNA_int_get(op->ptr, "report_rows");
  int printed = 0;
  /* Failing rows first, then the others. */
  for (const bool failing : {true, false}) {
    for (const int i : table.rows.index_range()) {
      if (table.rows[i].fails() != failing || printed >= rows_wanted) {
        continue;
      }
      char line[768];
      seam_row_describe(table.rows[i], i, line, sizeof(line));
      BKE_report(op->reports, failing ? RPT_WARNING : RPT_INFO, line);
      printed++;
    }
  }
  BKE_reportf(op->reports,
              fail > 0 ? RPT_WARNING : RPT_INFO,
              "%d seams in %.1f ms: %d meet what their roles ask, %d fail, %d measured only (no role)",
              int(table.rows.size()),
              table.ms,
              pass,
              fail,
              info);
  WM_main_add_notifier(NC_OBJECT | ND_DRAW, nullptr);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_seam_check(wmOperatorType *ot)
{
  ot->name = "Seam Check";
  ot->idname = "SURFACE_OT_seam_check";
  ot->description =
      "Measure every seam of the visible surfaces with one ruler (G0 to G3) and judge each against "
      "the roles of its two sides; the table draws in the viewport until hidden";
  ot->exec = seam_check_exec;
  ot->poll = ED_operator_scene;
  ot->flag = OPTYPE_REGISTER;
  PropertyRNA *prop = RNA_def_boolean(ot->srna, "hide", false, "Hide", "Hide the seam table");
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  RNA_def_int(ot->srna,
              "report_rows",
              20,
              0,
              100000,
              "Report Rows",
              "How many seams to report one by one, failing ones first",
              0,
              200);
}

/** \} */

}  // namespace blender
