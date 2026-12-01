/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

namespace blender::compositor {

class StreaksFadeTable {
 private:
  static constexpr int TABLE_STEPS = 2000;
  double A_table_[TABLE_STEPS + 1];
  double length_[TABLE_STEPS + 1];

  StreaksFadeTable();

 public:
  static const StreaksFadeTable &get();
  double get_A(double fade) const;
};

}  // namespace blender::compositor
