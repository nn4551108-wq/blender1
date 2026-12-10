/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * What the stages of #sheet_offset_faces share: #KOffset, what a stage decided, and the K1b
 * route that hands a face to the Boolean as a tool.
 * Part of sheet_offset.inc; included there in the order the code runs.
 */

/** When an analytic offset would change topology, cut or join with the swept face. Defined in
 * sheet_kernel.inc. */
static bool sheet_offset_as_tool(Object *ob, int face_id, float distance, const char **r_err);

/**
 * A change of topology an offset would need (L3 of memo/local_edit_core_plan.md): a vertex whose
 * carriers no longer meet in one point and has to split into an edge, an edge that would shrink
 * away, a face that would vanish. The offset refuses it, or hands the face to the Boolean (K1b).
 * The region rebuild of L4 is to take it from here, so it names the elements.
 */
struct KTopologyEvent {
  enum class Kind { None, VertexSplits, EdgeVanishes, FaceVanishes };
  Kind kind = Kind::None;
  int vert_id = 0;
  int face_id = 0;
  Vector<int> edge_ids;

  static const char *kind_name(const Kind kind)
  {
    switch (kind) {
      case Kind::VertexSplits:
        return "vertex-splits";
      case Kind::EdgeVanishes:
        return "edge-vanishes";
      case Kind::FaceVanishes:
        return "face-vanishes";
      default:
        return "none";
    }
  }

  /**
   * Record the event, print one `CURVESHEET_OFFSET_EVENT` line, and return `what` with the
   * elements named after it, for the report. The text lives until the next event.
   */
  const char *raise(const Kind in_kind,
                    const int in_vert,
                    const int in_face,
                    const Span<int> in_edges,
                    const char *what,
                    const Object *ob)
  {
    kind = in_kind;
    vert_id = in_vert;
    face_id = in_face;
    edge_ids = Vector<int>(in_edges);
    /* The message outlives the call, as the kernel's other messages do: one per thread. */
    static thread_local char text[256];
    char edges[96] = "";
    for (int i = 0; i < edge_ids.size() && i < 8; i++) {
      const size_t used = strlen(edges);
      BLI_snprintf(edges + used, sizeof(edges) - used, i == 0 ? "%d" : ",%d", edge_ids[i]);
    }
    fprintf(stderr,
            "CURVESHEET_OFFSET_EVENT kind=%s vert=%d face=%d edges=%s object=\"%s\"\n",
            kind_name(kind),
            vert_id,
            face_id,
            edges,
            ob != nullptr ? ob->id.name + 2 : "");
    if (face_id != 0) {
      BLI_snprintf(text, sizeof(text), "%s (face %d, edges %s)", what, face_id, edges);
    }
    else {
      BLI_snprintf(text, sizeof(text), "%s (vertex %d, edges %s)", what, vert_id, edges);
    }
    return text;
  }
};

/** What the stages of #sheet_offset_faces share. */
struct KOffset {
  Object *ob = nullptr;
  Curve *cu = nullptr;
  float distance = 0.0f;
  Map<int, float> distances;
  float distance_of(const int face_id) const
  {
    return distances.lookup_default(face_id, distance);
  }
  float tol = 0.0f;
  /** The faces that move: the seeds, and the faces tangent to them when asked. */
  Vector<int> faces;
  /** The moved carriers, by carrier id. */
  Map<int, KPlane> planes;
  /** Every corner of a moved face, from where it was to where the carriers now meet. */
  Vector<KMoved> moves;
  /** The offset went through the Boolean (K1b): the moved faces have new ids. */
  bool via_tool = false;
  /** The one face had no analytic carrier and its offset was fitted. */
  bool freeform = false;
  /**
   * A history step from before #CU_HIST_OFFSET_OUTWARD: a positive distance grows the radius of
   * a cylinder or a cone, whichever way the face points.
   */
  bool radius_grows = false;
  /** How far each moved cylinder or cone moves away from its axis, by face id. */
  Map<int, float> away;
  /** The surfaces the faces that went in as tools were to land on (#as_tool). */
  Vector<KPlane> planned;
  /** The change of topology that ended the offset in place, when one did. */
  KTopologyEvent event;

  /**
   * How far the axial `face` on `law` moves away from its axis. The distance goes along the
   * outward normal of the solid, which points to the axis on a bore: a positive one makes a
   * bore smaller and a boss thicker.
   */
  float away_from_axis(const CurveSheetFace *face, const KPlane &law) const
  {
    return radius_grows ? distance_of(face->face_id) :
                          k_axial_outward(cu, face, law) * distance_of(face->face_id);
  }

  /** The carrier of `face`, as it is after the offset. */
  bool plane_of_face(const CurveSheetFace *face, KPlane &r_plane) const
  {
    const CurveSheetCarrier *carrier = face_carrier(cu, face);
    if (carrier != nullptr) {
      if (const KPlane *moved = planes.lookup_ptr(carrier->carrier_id)) {
        r_plane = *moved;
        return true;
      }
    }
    return k_read_law(carrier, r_plane);
  }

  const KMoved *moved_of(const int vert_id) const
  {
    for (const KMoved &mv : moves) {
      if (mv.vert_id == vert_id) {
        return &mv;
      }
    }
    return nullptr;
  }

  /** K1b: the offset changes topology, so the moved face goes in as a tool. A cylinder moves
   * away from its axis by #away. */
  KStage as_tool(const int face_id, const char **r_err)
  {
    if (distances.size() > 1) {
      *r_err = "Per-face offset cannot change topology through a single-face Boolean tool";
      return KStage::Failed;
    }
    via_tool = true;
    const float moved = away.lookup_default(face_id, distance_of(face_id));
    /* Where the face is to land: what #k_offset_tool_intent checks the Boolean against. */
    const CurveSheetFace *face = face_by_id(cu, face_id);
    const CurveSheetCarrier *carrier = (face != nullptr) ? face_carrier(cu, face) : nullptr;
    KPlane law;
    if (carrier != nullptr && k_read_law(carrier, law)) {
      if (const KPlane *done = planes.lookup_ptr(carrier->carrier_id)) {
        law = *done;
      }
      else if (law.cylinder) {
        k_law_offset_axial(law, moved);
      }
      else {
        law.o += k_outward(cu, face, law.n) * distance_of(face_id);
      }
      planned.append(law);
    }
    return sheet_offset_as_tool(ob, face_id, moved, r_err) ? KStage::Done : KStage::Failed;
  }
};

/** Whether `other_id` is across one of the edges of `face_id`. */
static bool k_faces_adjacent(Curve *cu, const int face_id, const int other_id)
{
  bool adjacent = false;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face_id) {
      continue;
    }
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    adjacent |= partner != nullptr && partner->face_id == other_id;
  }
  return adjacent;
}
