/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_offset_types.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

static void sheet_history_record_faces(bContext *C,
                                       Object *ob,
                                       const int type,
                                       const Span<int> face_ids,
                                       const float distance,
                                       const float angle,
                                       const int operation);

/**
 * The time a kernel operator takes, by stage, printed as one `SHEET_PROFILE <name>` line when
 * CURVESHEET_PROFILE=1 (the Boolean and the fillet print theirs the same way). `stage` closes the
 * stage running so far and starts the next; the line is printed when the operator returns.
 */
struct KProfile {
  const char *name;
  bool on;
  double start = 0.0;
  double mark = 0.0;
  Vector<std::pair<const char *, double>> stages;
  bool ok = false;

  KProfile(const char *name_in) : name(name_in), on(sheet_profile_enabled())
  {
    if (on) {
      start = mark = BLI_time_now_seconds();
    }
  }
  void stage(const char *stage_name)
  {
    if (on) {
      const double now = BLI_time_now_seconds();
      stages.append({stage_name, (now - mark) * 1000.0});
      mark = now;
    }
  }
  ~KProfile()
  {
    if (!on) {
      return;
    }
    const double now = BLI_time_now_seconds();
    fprintf(stderr, "SHEET_PROFILE %s ok=%d", name, int(ok));
    for (const auto &item : stages) {
      fprintf(stderr, " %s_ms=%.3f", item.first, item.second);
    }
    fprintf(stderr, " rest_ms=%.3f total_ms=%.3f\n", (now - mark) * 1000.0, (now - start) * 1000.0);
  }
};
