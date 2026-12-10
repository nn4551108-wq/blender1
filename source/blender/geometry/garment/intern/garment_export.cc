/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <sstream>
#include <string>

#include "GEO_garment_io.hh"

namespace blender::geometry {

const char *GEO_garment_layer_name(const int layer)
{
  switch (layer) {
    case GEO_GARMENT_LAYER_NET:
      return "NET";
    case GEO_GARMENT_LAYER_CUT:
      return "CUT";
    case GEO_GARMENT_LAYER_NOTCH:
      return "NOTCH";
    case GEO_GARMENT_LAYER_GRAIN:
      return "GRAIN";
    case GEO_GARMENT_LAYER_INTERNAL:
      return "INTERNAL";
    case GEO_GARMENT_LAYER_DRILL:
      return "DRILL";
    default:
      return nullptr;
  }
}

static int layer_from_name(const std::string &name)
{
  for (int i = 0; i < 6; i++) {
    if (name == GEO_garment_layer_name(i)) {
      return i;
    }
  }
  return -1;
}

static bool allowed_layer(const std::string &name)
{
  return layer_from_name(name) >= 0;
}

static bool one_of(const std::string &value, const std::initializer_list<const char *> names)
{
  for (const char *name : names) {
    if (value == name) {
      return true;
    }
  }
  return false;
}

static std::string fmt_num(const double v)
{
  char buf[64];
  snprintf(buf, sizeof(buf), "%.8f", v);
  return buf;
}

static void dxf_group(std::string &out, const int code, const std::string &value)
{
  out += std::to_string(code);
  out += "\n";
  out += value;
  out += "\n";
}

static void dxf_layer_record(std::string &out, const char *name)
{
  dxf_group(out, 0, "LAYER");
  dxf_group(out, 2, name);
  dxf_group(out, 70, "0");
  dxf_group(out, 62, "7");
}

std::string GEO_garment_write_svg(const Span<GEO_GarmentExportItem> items)
{
  double min_x = 0.0;
  double min_y = 0.0;
  double max_x = 0.0;
  double max_y = 0.0;
  bool any = false;
  for (const GEO_GarmentExportItem &item : items) {
    if (item.layer == GEO_GARMENT_LAYER_CUT || item.piece_header) {
      continue;
    }
    for (const double2 &p : item.points) {
      if (!any) {
        min_x = max_x = p.x;
        min_y = max_y = p.y;
        any = true;
      }
      else {
        min_x = std::min(min_x, p.x);
        min_y = std::min(min_y, p.y);
        max_x = std::max(max_x, p.x);
        max_y = std::max(max_y, p.y);
      }
    }
  }
  const double width = any ? std::max(0.0, max_x - min_x) : 0.0;
  const double height = any ? std::max(0.0, max_y - min_y) : 0.0;
  std::ostringstream svg;
  svg.setf(std::ios::fixed);
  svg.precision(6);
  svg << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
  svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << width << "mm\" height=\"" << height
      << "mm\" viewBox=\"" << min_x << " " << min_y << " " << width << " " << height << "\">\n";
  svg << "<g id=\"pattern\" data-units=\"mm\">\n";
  for (const GEO_GarmentExportItem &item : items) {
    if (item.layer == GEO_GARMENT_LAYER_CUT || item.piece_header || item.points.is_empty()) {
      continue;
    }
    svg << "<path data-layer=\"" << GEO_garment_layer_name(item.layer) << "\" d=\"";
    svg << "M " << item.points[0].x << " " << item.points[0].y;
    for (int i = 1; i < item.points.size(); i++) {
      svg << " L " << item.points[i].x << " " << item.points[i].y;
    }
    if (item.closed && item.points.size() > 2) {
      svg << " Z";
    }
    svg << "\"/>\n";
  }
  svg << "</g>\n</svg>\n";
  return svg.str();
}

static bool parse_float_token(const char *&cursor, double &r_value)
{
  while (*cursor != '\0' && (*cursor == ' ' || *cursor == '\t' || *cursor == ',')) {
    cursor++;
  }
  if (*cursor == '\0') {
    return false;
  }
  char *end = nullptr;
  const double value = std::strtod(cursor, &end);
  if (end == cursor) {
    cursor++;
    return false;
  }
  cursor = end;
  r_value = value;
  return true;
}

bool GEO_garment_svg_bounds(
    const std::string &svg, double &r_min_x, double &r_min_y, double &r_max_x, double &r_max_y)
{
  bool any = false;
  size_t pos = 0;
  while (pos < svg.size()) {
    const size_t found = svg.find("d=\"", pos);
    if (found == std::string::npos) {
      break;
    }
    const size_t start = found + 3;
    const size_t end = svg.find('"', start);
    if (end == std::string::npos) {
      break;
    }
    const std::string d = svg.substr(start, end - start);
    const char *cursor = d.c_str();
    while (*cursor != '\0') {
      double x = 0.0;
      double y = 0.0;
      if (!parse_float_token(cursor, x)) {
        continue;
      }
      if (!parse_float_token(cursor, y)) {
        break;
      }
      if (!any) {
        r_min_x = r_max_x = x;
        r_min_y = r_max_y = y;
        any = true;
      }
      else {
        r_min_x = std::min(r_min_x, x);
        r_min_y = std::min(r_min_y, y);
        r_max_x = std::max(r_max_x, x);
        r_max_y = std::max(r_max_y, y);
      }
    }
    pos = end + 1;
  }
  return any;
}

std::string GEO_garment_write_dxf(const Span<GEO_GarmentExportItem> items)
{
  std::string out;
  dxf_group(out, 0, "SECTION");
  dxf_group(out, 2, "HEADER");
  dxf_group(out, 9, "$INSUNITS");
  dxf_group(out, 70, "4");
  dxf_group(out, 0, "ENDSEC");
  dxf_group(out, 0, "SECTION");
  dxf_group(out, 2, "TABLES");
  dxf_group(out, 0, "TABLE");
  dxf_group(out, 2, "LAYER");
  dxf_group(out, 70, "6");
  for (int layer = 0; layer < 6; layer++) {
    dxf_layer_record(out, GEO_garment_layer_name(layer));
  }
  dxf_group(out, 0, "ENDTAB");
  dxf_group(out, 0, "ENDSEC");
  dxf_group(out, 0, "SECTION");
  dxf_group(out, 2, "ENTITIES");
  auto text_record = [&](const char *layer, const std::string &text) {
    dxf_group(out, 0, "TEXT");
    dxf_group(out, 8, layer);
    dxf_group(out, 10, "0");
    dxf_group(out, 20, "0");
    dxf_group(out, 40, "1");
    dxf_group(out, 1, text);
  };
  auto numbers = [](std::ostringstream &stream) {
    stream.setf(std::ios::fixed);
    stream.precision(8);
  };
  for (const GEO_GarmentExportItem &item : items) {
    const char *layer = GEO_garment_layer_name(item.layer);
    if (layer == nullptr) {
      continue;
    }
    if (item.piece_header) {
      text_record(layer, "PIECE " + std::to_string(item.piece_index) + " " + item.piece_name);
      text_record(layer, "PART " + std::to_string(item.body_part));
      continue;
    }
    if (item.has_allowance) {
      std::ostringstream allow;
      numbers(allow);
      allow << "ALLOW " << item.edge_ordinal << " " << item.allow_width_start << " "
            << item.allow_width_end << " " << item.allow_corner_start << " "
            << item.allow_corner_end << " " << item.allow_direction << " "
            << (item.allow_hem ? 1 : 0);
      text_record(layer, allow.str());
      continue;
    }
    if (item.has_rule) {
      std::ostringstream rule;
      numbers(rule);
      rule << "RULE " << item.edge_ordinal << " " << item.notch_type << " " << item.notch_anchor
           << " " << item.notch_value << " " << item.notch_pair << " " << item.notch_direction;
      text_record(layer, rule.str());
    }
    if (item.has_angle) {
      std::ostringstream angle;
      numbers(angle);
      angle << "ANGLE " << item.grain_angle_deg;
      text_record(layer, angle.str());
    }
    const bool curve = item.curve.kind != GEO_GARMENT_CURVE_POINTS;
    if (item.edge_ordinal >= 0 && (curve || item.points.size() >= 2)) {
      text_record(layer,
                  "EDGE " + std::to_string(item.edge_ordinal) + " " + std::to_string(item.role) +
                      " " + (item.flip ? "1" : "0"));
    }
    const GEO_GarmentCurve &c = item.curve;
    if (c.kind == GEO_GARMENT_CURVE_ARC || c.kind == GEO_GARMENT_CURVE_CIRCLE) {
      dxf_group(out, 0, c.kind == GEO_GARMENT_CURVE_ARC ? "ARC" : "CIRCLE");
      dxf_group(out, 8, layer);
      dxf_group(out, 10, fmt_num(c.centre.x));
      dxf_group(out, 20, fmt_num(c.centre.y));
      dxf_group(out, 30, "0");
      dxf_group(out, 40, fmt_num(c.radius));
      if (c.kind == GEO_GARMENT_CURVE_ARC) {
        dxf_group(out, 50, fmt_num(c.angle_start_deg));
        dxf_group(out, 51, fmt_num(c.angle_end_deg));
      }
    }
    else if (c.kind == GEO_GARMENT_CURVE_SPLINE) {
      const bool rational = !c.weights.is_empty();
      dxf_group(out, 0, "SPLINE");
      dxf_group(out, 8, layer);
      /* Planar, and rational when it has weights. */
      dxf_group(out, 70, std::to_string(8 | (rational ? 4 : 0)));
      dxf_group(out, 71, std::to_string(c.degree));
      dxf_group(out, 72, std::to_string(c.knots.size()));
      dxf_group(out, 73, std::to_string(c.cps.size()));
      dxf_group(out, 74, "0");
      for (const double knot : c.knots) {
        dxf_group(out, 40, fmt_num(knot));
      }
      for (const int i : c.cps.index_range()) {
        dxf_group(out, 10, fmt_num(c.cps[i].x));
        dxf_group(out, 20, fmt_num(c.cps[i].y));
        dxf_group(out, 30, "0");
        if (rational) {
          dxf_group(out, 41, fmt_num(c.weights[i]));
        }
      }
    }
    else if (item.points.size() == 1) {
      dxf_group(out, 0, "POINT");
      dxf_group(out, 8, layer);
      dxf_group(out, 10, fmt_num(item.points[0].x));
      dxf_group(out, 20, fmt_num(item.points[0].y));
      dxf_group(out, 30, "0");
    }
    else if (item.points.size() == 2 && !item.closed) {
      dxf_group(out, 0, "LINE");
      dxf_group(out, 8, layer);
      dxf_group(out, 10, fmt_num(item.points[0].x));
      dxf_group(out, 20, fmt_num(item.points[0].y));
      dxf_group(out, 11, fmt_num(item.points[1].x));
      dxf_group(out, 21, fmt_num(item.points[1].y));
    }
    else if (item.points.size() >= 2) {
      dxf_group(out, 0, "LWPOLYLINE");
      dxf_group(out, 8, layer);
      dxf_group(out, 90, std::to_string(item.points.size()));
      dxf_group(out, 70, item.closed ? "1" : "0");
      for (const double2 &p : item.points) {
        dxf_group(out, 10, fmt_num(p.x));
        dxf_group(out, 20, fmt_num(p.y));
      }
    }
  }
  dxf_group(out, 0, "ENDSEC");
  dxf_group(out, 0, "EOF");
  return out;
}

static void read_pairs(const std::string &dxf, Vector<std::pair<int, std::string>> &r_pairs)
{
  std::string line;
  std::istringstream in(dxf);
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    const char *cursor = line.c_str();
    char *end = nullptr;
    const long code = std::strtol(cursor, &end, 10);
    if (end == cursor) {
      continue;
    }
    if (!std::getline(in, line)) {
      break;
    }
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    r_pairs.append({int(code), line});
  }
}

bool GEO_garment_dxf_layers_ok(const std::string &dxf)
{
  Vector<std::pair<int, std::string>> pairs;
  read_pairs(dxf, pairs);
  std::string previous_type;
  for (const auto &pair : pairs) {
    if (pair.first == 0) {
      previous_type = pair.second;
    }
    else if (pair.first == 2 && previous_type == "LAYER") {
      if (!allowed_layer(pair.second)) {
        return false;
      }
    }
    else if (pair.first == 8) {
      if (!allowed_layer(pair.second)) {
        return false;
      }
    }
  }
  return true;
}

bool GEO_garment_read_dxf(const std::string &dxf, Vector<GEO_GarmentDxfItem> &r_items)
{
  r_items.clear();
  if (!GEO_garment_dxf_layers_ok(dxf)) {
    return false;
  }
  Vector<std::pair<int, std::string>> pairs;
  read_pairs(dxf, pairs);

  struct Raw {
    std::string type;
    std::string layer;
    std::string text;
    double x0 = 0.0;
    double y0 = 0.0;
    double x1 = 0.0;
    double y1 = 0.0;
    /** Repeated 10/20 groups: spline control points, polyline vertices. */
    Vector<double2> points;
    /** 40 groups: an arc's radius, a spline's knots. */
    Vector<double> forty;
    Vector<double> weights;
    double angle_start = 0.0;
    double angle_end = 0.0;
    int degree = 1;
    int flags = 0;
  };
  Vector<Raw> raw;
  Raw current;
  bool open = false;
  auto flush = [&]() {
    if (open && !current.type.empty()) {
      raw.append(current);
    }
    current = Raw();
    open = false;
  };
  for (const auto &pair : pairs) {
    const double value = std::strtod(pair.second.c_str(), nullptr);
    if (pair.first == 0) {
      flush();
      current.type = pair.second;
      open = one_of(current.type,
                    {"LINE", "POINT", "TEXT", "ARC", "CIRCLE", "SPLINE", "LWPOLYLINE"});
    }
    else if (!open) {
      continue;
    }
    else if (pair.first == 8) {
      current.layer = pair.second;
    }
    else if (pair.first == 1) {
      current.text = pair.second;
    }
    else if (pair.first == 10) {
      current.x0 = value;
      current.points.append(double2(value, 0.0));
    }
    else if (pair.first == 20) {
      current.y0 = value;
      if (!current.points.is_empty()) {
        current.points.last().y = value;
      }
    }
    else if (pair.first == 11) {
      current.x1 = value;
    }
    else if (pair.first == 21) {
      current.y1 = value;
    }
    else if (pair.first == 40) {
      current.forty.append(value);
    }
    else if (pair.first == 41) {
      current.weights.append(value);
    }
    else if (pair.first == 50) {
      current.angle_start = value;
    }
    else if (pair.first == 51) {
      current.angle_end = value;
    }
    else if (pair.first == 70) {
      current.flags = int(value);
    }
    else if (pair.first == 71) {
      current.degree = int(value);
    }
  }
  flush();

  int piece_index = -1;
  int pending_ordinal = -1;
  int pending_role = 0;
  int pending_flip = 0;
  bool pending_edge = false;
  bool pending_angle = false;
  double pending_angle_deg = 0.0;
  bool pending_rule = false;
  int rule_ordinal = -1;
  int rule_type = 0;
  int rule_anchor = 0;
  int rule_pair = 0;
  int rule_direction = 1;
  double rule_value = 0.0;

  /* The records before an entity belong to it alone. */
  auto take_pending = [&](GEO_GarmentDxfItem &item) {
    if (pending_edge) {
      item.edge_ordinal = pending_ordinal;
      item.role = pending_role;
      item.flip = pending_flip != 0;
      pending_edge = false;
    }
    if (pending_angle) {
      item.has_angle = true;
      item.grain_angle_deg = pending_angle_deg;
      pending_angle = false;
    }
    if (pending_rule) {
      item.has_rule = true;
      item.edge_ordinal = rule_ordinal;
      item.notch_type = rule_type;
      item.notch_anchor = rule_anchor;
      item.notch_value = rule_value;
      item.notch_pair = rule_pair;
      item.notch_direction = rule_direction;
      pending_rule = false;
    }
  };

  for (const Raw &ent : raw) {
    if (ent.type == "TEXT") {
      std::istringstream ss(ent.text);
      std::string kind;
      ss >> kind;
      if (kind == "PIECE") {
        ss >> piece_index;
        std::string name;
        std::getline(ss, name);
        if (!name.empty() && name[0] == ' ') {
          name.erase(name.begin());
        }
        GEO_GarmentDxfItem item;
        item.piece_header = true;
        item.piece_index = piece_index;
        item.layer = layer_from_name(ent.layer);
        snprintf(item.piece_name, sizeof(item.piece_name), "%s", name.c_str());
        r_items.append(item);
        pending_edge = false;
        pending_angle = false;
        pending_rule = false;
      }
      else if (kind == "PART" && !r_items.is_empty() && r_items.last().piece_header) {
        ss >> r_items.last().body_part;
      }
      else if (kind == "EDGE") {
        pending_flip = 0;
        ss >> pending_ordinal >> pending_role >> pending_flip;
        pending_edge = true;
      }
      else if (kind == "ANGLE") {
        ss >> pending_angle_deg;
        pending_angle = true;
      }
      else if (kind == "RULE") {
        /* Files before the direction was written measure from the start. */
        rule_direction = 1;
        ss >> rule_ordinal >> rule_type >> rule_anchor >> rule_value >> rule_pair >>
            rule_direction;
        pending_rule = true;
      }
      else if (kind == "ALLOW" && piece_index >= 0) {
        GEO_GarmentDxfItem item;
        item.layer = layer_from_name(ent.layer);
        item.piece_index = piece_index;
        item.has_allowance = true;
        ss >> item.edge_ordinal >> item.allow_width_start >> item.allow_width_end >>
            item.allow_corner_start >> item.allow_corner_end >> item.allow_direction;
        if (!ss.fail()) {
          int hem = 0;
          ss >> hem;
          item.allow_hem = hem == 1;
          r_items.append(item);
        }
      }
      continue;
    }
    if (piece_index < 0) {
      continue;
    }
    if (one_of(ent.type, {"ARC", "CIRCLE", "SPLINE", "LWPOLYLINE"})) {
      GEO_GarmentDxfItem item;
      item.layer = layer_from_name(ent.layer);
      item.piece_index = piece_index;
      item.has_curve = true;
      GEO_GarmentCurve &c = item.curve;
      if (ent.type == "ARC" || ent.type == "CIRCLE") {
        c.kind = ent.type == "ARC" ? GEO_GARMENT_CURVE_ARC : GEO_GARMENT_CURVE_CIRCLE;
        c.centre = double2(ent.x0, ent.y0);
        c.radius = ent.forty.is_empty() ? 0.0 : ent.forty.first();
        c.angle_start_deg = ent.angle_start;
        c.angle_end_deg = ent.angle_end;
      }
      else if (ent.type == "SPLINE") {
        c.kind = GEO_GARMENT_CURVE_SPLINE;
        c.degree = ent.degree;
        c.cps = ent.points;
        c.knots = ent.forty;
        if ((ent.flags & 4) != 0 && ent.weights.size() == ent.points.size()) {
          c.weights = ent.weights;
        }
        if (c.degree < 1 || c.cps.size() <= c.degree ||
            c.knots.size() != c.cps.size() + c.degree + 1)
        {
          continue;
        }
      }
      else {
        c.kind = GEO_GARMENT_CURVE_POINTS;
        c.cps = ent.points;
        item.closed = (ent.flags & 1) != 0;
        if (c.cps.size() < 2) {
          continue;
        }
      }
      take_pending(item);
      r_items.append(item);
      continue;
    }
    if (ent.type == "LINE") {
      GEO_GarmentDxfItem item;
      item.layer = layer_from_name(ent.layer);
      item.piece_index = piece_index;
      item.has_line = true;
      item.x0 = ent.x0;
      item.y0 = ent.y0;
      item.x1 = ent.x1;
      item.y1 = ent.y1;
      take_pending(item);
      r_items.append(item);
    }
    else if (ent.type == "POINT") {
      GEO_GarmentDxfItem item;
      item.layer = layer_from_name(ent.layer);
      item.piece_index = piece_index;
      item.has_point = true;
      item.px = ent.x0;
      item.py = ent.y0;
      r_items.append(item);
    }
  }
  return true;
}

}  // namespace blender::geometry
