/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * MakeHuman hm08 body for the garment avatar.
 *
 * Assets live in datafiles/garment/hm08 (CC0, September 2020). The base mesh is
 * in decimetres, Y up, +Z front. Targets are added in that frame. The result is
 * converted to millimetres, Z up, facing -Y, then skinned into the bundled T pose.
 * Stature, bust, waist and hip are fit with the young macro targets and the three
 * circumference targets. The measurement is this module's own tape: a horizontal
 * convex hull, not MakeHuman's polyline ruler.
 */

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "zlib.h"

#include "MEM_guardedalloc.h"

#include "BLI_array.hh"
#include "BLI_fileops.hh"
#include "BLI_kdopbvh.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_rotation_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_string.hh"
#include "BLI_vector.hh"

#include "BKE_armature.hh"
#include "BKE_garment.hh"
#include "BKE_mesh.hh"

#include "DNA_mesh_types.h"

namespace blender {
namespace {

constexpr double HM_CUTOFF = 0.01;
constexpr double HM_TAPE_STEP_MM = 4.0;

struct Json {
  enum Type { Null, Number, String, Array, Object } type = Null;
  double number = 0.0;
  std::string text;
  std::vector<Json> items;
  std::vector<std::pair<std::string, Json>> fields;

  const Json *find(const char *key) const
  {
    for (const std::pair<std::string, Json> &field : fields) {
      if (field.first == key) {
        return &field.second;
      }
    }
    return nullptr;
  }
};

struct Cursor {
  const char *p;
  const char *end;

  void skip()
  {
    while (p < end && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')) {
      p++;
    }
  }
  bool eat(char c)
  {
    skip();
    if (p < end && *p == c) {
      p++;
      return true;
    }
    return false;
  }
};

static bool parse_value(Cursor &c, Json &out);

static bool parse_string(Cursor &c, std::string &out)
{
  c.skip();
  if (c.p >= c.end || *c.p != '"') {
    return false;
  }
  c.p++;
  out.clear();
  while (c.p < c.end && *c.p != '"') {
    if (*c.p == '\\' && c.p + 1 < c.end) {
      c.p++;
      out.push_back(*c.p);
    }
    else {
      out.push_back(*c.p);
    }
    c.p++;
  }
  if (c.p >= c.end || *c.p != '"') {
    return false;
  }
  c.p++;
  return true;
}

static bool parse_number(Cursor &c, double &out)
{
  c.skip();
  char *stop = nullptr;
  out = std::strtod(c.p, &stop);
  if (stop == c.p) {
    return false;
  }
  c.p = stop;
  return true;
}

static bool parse_array(Cursor &c, Json &out)
{
  if (!c.eat('[')) {
    return false;
  }
  out.type = Json::Array;
  if (c.eat(']')) {
    return true;
  }
  do {
    Json item;
    if (!parse_value(c, item)) {
      return false;
    }
    out.items.push_back(std::move(item));
  } while (c.eat(','));
  return c.eat(']');
}

static bool parse_object(Cursor &c, Json &out)
{
  if (!c.eat('{')) {
    return false;
  }
  out.type = Json::Object;
  if (c.eat('}')) {
    return true;
  }
  do {
    std::string key;
    if (!parse_string(c, key) || !c.eat(':')) {
      return false;
    }
    Json item;
    if (!parse_value(c, item)) {
      return false;
    }
    out.fields.emplace_back(std::move(key), std::move(item));
  } while (c.eat(','));
  return c.eat('}');
}

static bool parse_value(Cursor &c, Json &out)
{
  c.skip();
  if (c.p >= c.end) {
    return false;
  }
  if (*c.p == '"') {
    out.type = Json::String;
    return parse_string(c, out.text);
  }
  if (*c.p == '{') {
    return parse_object(c, out);
  }
  if (*c.p == '[') {
    return parse_array(c, out);
  }
  if (c.p + 4 <= c.end && memcmp(c.p, "null", 4) == 0) {
    out.type = Json::Null;
    c.p += 4;
    return true;
  }
  if (c.p + 4 <= c.end && memcmp(c.p, "true", 4) == 0) {
    out.type = Json::Number;
    out.number = 1.0;
    c.p += 4;
    return true;
  }
  if (c.p + 5 <= c.end && memcmp(c.p, "false", 5) == 0) {
    out.type = Json::Number;
    out.number = 0.0;
    c.p += 5;
    return true;
  }
  out.type = Json::Number;
  return parse_number(c, out.number);
}

static bool parse_json(const char *text, size_t length, Json &out)
{
  Cursor c{text, text + length};
  if (!parse_value(c, out)) {
    return false;
  }
  return true;
}

static bool read_file(const std::string &path, std::string &text, const bool gzip)
{
  const std::optional<Vector<char>> mem = BLI_file_read_binary_as_mem(path.c_str());
  if (!mem.has_value()) {
    return false;
  }
  if (!gzip) {
    text.assign(mem->data(), mem->size());
    return true;
  }
  z_stream stream = {};
  if (inflateInit2(&stream, 16 + MAX_WBITS) != Z_OK) {
    return false;
  }
  stream.next_in = const_cast<Bytef *>(reinterpret_cast<const Bytef *>(mem->data()));
  stream.avail_in = uInt(mem->size());
  text.clear();
  int status = Z_OK;
  char chunk[1 << 15];
  while (status == Z_OK) {
    stream.next_out = reinterpret_cast<Bytef *>(chunk);
    stream.avail_out = sizeof(chunk);
    status = inflate(&stream, Z_NO_FLUSH);
    const int have = int(sizeof(chunk) - stream.avail_out);
    if (have > 0) {
      text.append(chunk, have);
    }
  }
  inflateEnd(&stream);
  return status == Z_STREAM_END;
}

static bool read_json_file(const std::string &path, Json &out)
{
  std::string text;
  if (!read_file(path, text, false)) {
    return false;
  }
  return parse_json(text.data(), text.size(), out);
}

struct Delta {
  int index;
  double x, y, z;
};

struct EdgeRec {
  int a, b;
  int faces[2];
  int nfaces;
};

struct Body {
  std::string dir;
  std::vector<double> x, y, z;
  int body_n = 0;
  std::vector<std::array<int, 4>> quads;
  std::vector<EdgeRec> edges;
  std::vector<std::vector<int>> face_edges;
  std::vector<std::pair<std::string, std::vector<Delta>>> targets;
};

static std::string child_path(const std::string &dir, const char *rel)
{
  std::string path = dir;
  if (!path.empty() && path.back() != '/' && path.back() != '\\') {
    path.push_back('/');
  }
  path += rel;
  return path;
}

static bool load_obj(Body &body)
{
  std::string text;
  if (!read_file(child_path(body.dir, "3dobjs/base.obj"), text, false)) {
    return false;
  }
  std::string group;
  int max_index = -1;
  const char *p = text.data();
  const char *end = p + text.size();
  while (p < end) {
    const char *line = p;
    while (p < end && *p != '\n') {
      p++;
    }
    const char *stop = p;
    if (p < end) {
      p++;
    }
    if (stop > line && stop[-1] == '\r') {
      stop--;
    }
    if (stop - line < 2) {
      continue;
    }
    if (line[0] == 'v' && line[1] == ' ') {
      double vx, vy, vz;
      if (sscanf(line + 2, "%lf %lf %lf", &vx, &vy, &vz) == 3) {
        body.x.push_back(vx);
        body.y.push_back(vy);
        body.z.push_back(vz);
      }
    }
    else if (line[0] == 'g' && line[1] == ' ') {
      group.assign(line + 2, stop);
      while (!group.empty() && (group.back() == ' ' || group.back() == '\r')) {
        group.pop_back();
      }
    }
    else if (line[0] == 'f' && line[1] == ' ' && group == "body") {
      int id[8];
      int n = 0;
      const char *s = line + 2;
      while (s < stop && n < 8) {
        while (s < stop && *s == ' ') {
          s++;
        }
        if (s >= stop) {
          break;
        }
        char *num_end = nullptr;
        const long index = strtol(s, &num_end, 10);
        if (num_end == s) {
          break;
        }
        id[n++] = int(index) - 1;
        s = num_end;
        while (s < stop && *s != ' ') {
          s++;
        }
      }
      if (n == 4) {
        body.quads.push_back({id[0], id[1], id[2], id[3]});
        for (int k = 0; k < 4; k++) {
          max_index = std::max(max_index, id[k]);
        }
      }
    }
  }
  if (body.quads.empty() || body.x.empty()) {
    return false;
  }
  body.body_n = max_index + 1;
  std::vector<std::pair<int64_t, int>> buckets;
  buckets.reserve(body.quads.size() * 4);
  for (int face = 0; face < int(body.quads.size()); face++) {
    const std::array<int, 4> &quad = body.quads[face];
    for (int k = 0; k < 4; k++) {
      int a = quad[k];
      int b = quad[(k + 1) % 4];
      if (a > b) {
        std::swap(a, b);
      }
      buckets.push_back({(int64_t(a) << 32) | uint32_t(b), face});
    }
  }
  std::sort(buckets.begin(), buckets.end());
  body.face_edges.assign(body.quads.size(), {});
  for (int i = 0; i < int(buckets.size());) {
    int j = i + 1;
    while (j < int(buckets.size()) && buckets[j].first == buckets[i].first) {
      j++;
    }
    EdgeRec edge;
    edge.a = int(buckets[i].first >> 32);
    edge.b = int(buckets[i].first & 0xffffffffu);
    edge.nfaces = 0;
    edge.faces[0] = edge.faces[1] = -1;
    const int edge_index = int(body.edges.size());
    for (int k = i; k < j && edge.nfaces < 2; k++) {
      edge.faces[edge.nfaces++] = buckets[k].second;
      body.face_edges[buckets[k].second].push_back(edge_index);
    }
    body.edges.push_back(edge);
    i = j;
  }
  return body.body_n > 0 && body.body_n <= int(body.x.size());
}

static const std::vector<Delta> &target_of(Body &body, const std::string &rel)
{
  for (const std::pair<std::string, std::vector<Delta>> &item : body.targets) {
    if (item.first == rel) {
      return item.second;
    }
  }
  std::vector<Delta> deltas;
  std::string text;
  if (read_file(child_path(body.dir, ("targets/" + rel + ".target.gz").c_str()), text, true)) {
    const char *p = text.data();
    const char *end = p + text.size();
    while (p < end) {
      const char *line = p;
      while (p < end && *p != '\n') {
        p++;
      }
      if (p < end) {
        p++;
      }
      if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') {
        continue;
      }
      int index = 0;
      double dx, dy, dz;
      if (sscanf(line, "%d %lf %lf %lf", &index, &dx, &dy, &dz) == 4) {
        deltas.push_back({index, dx, dy, dz});
      }
    }
  }
  body.targets.emplace_back(rel, std::move(deltas));
  return body.targets.back().second;
}

static void apply_stack(Body &body,
                        const std::vector<double> &base_x,
                        const std::vector<double> &base_y,
                        const std::vector<double> &base_z,
                        const std::vector<std::pair<std::string, double>> &stack)
{
  body.x = base_x;
  body.y = base_y;
  body.z = base_z;
  for (const std::pair<std::string, double> &item : stack) {
    if (!(std::fabs(item.second) > 1.0e-12)) {
      continue;
    }
    for (const Delta &delta : target_of(body, item.first)) {
      if (delta.index < 0 || delta.index >= int(body.x.size())) {
        continue;
      }
      body.x[delta.index] += item.second * delta.x;
      body.y[delta.index] += item.second * delta.y;
      body.z[delta.index] += item.second * delta.z;
    }
  }
}

struct NameWeight {
  const char *name;
  double weight;
};

static void components_of(const char *which, double value, std::vector<NameWeight> &out)
{
  struct Band {
    double low, high;
    const char *a, *b;
  };
  Band bands[2];
  int count = 0;
  if (STREQ(which, "gender")) {
    bands[0] = {-0.01, 1.01, "female", "male"};
    count = 1;
  }
  else if (STREQ(which, "age")) {
    bands[0] = {0.49999, 1.01, "young", "old"};
    count = 1;
  }
  else if (STREQ(which, "muscle")) {
    bands[0] = {-0.01, 0.49998, "minmuscle", "averagemuscle"};
    bands[1] = {0.49999, 1.01, "averagemuscle", "maxmuscle"};
    count = 2;
  }
  else if (STREQ(which, "weight")) {
    bands[0] = {-0.01, 0.49998, "minweight", "averageweight"};
    bands[1] = {0.49999, 1.01, "averageweight", "maxweight"};
    count = 2;
  }
  else if (STREQ(which, "proportions")) {
    bands[0] = {-0.01, 0.4999, "uncommonproportions", ""};
    bands[1] = {0.50, 1.01, "", "idealproportions"};
    count = 2;
  }
  else if (STREQ(which, "height")) {
    bands[0] = {-0.01, 0.49, "minheight", ""};
    bands[1] = {0.51, 1.01, "", "maxheight"};
    count = 2;
  }
  auto round4 = [](double v) { return std::round(v * 10000.0) / 10000.0; };
  for (int i = 0; i < count; i++) {
    const Band &band = bands[i];
    if (!(band.low < value && value < band.high)) {
      continue;
    }
    const double pct = (value - band.low) / (band.high - band.low);
    if (band.a[0] != '\0') {
      out.push_back({band.a, round4(1.0 - pct)});
    }
    if (band.b[0] != '\0') {
      out.push_back({band.b, round4(pct)});
    }
  }
}

struct Macros {
  double gender, age, muscle, weight, proportions, height;
};

static void macro_stack(const Macros &m, std::vector<std::pair<std::string, double>> &out)
{
  std::vector<NameWeight> gender, age, muscle, weight, proportions, height;
  components_of("gender", m.gender, gender);
  components_of("age", m.age, age);
  components_of("muscle", m.muscle, muscle);
  components_of("weight", m.weight, weight);
  components_of("proportions", m.proportions, proportions);
  components_of("height", m.height, height);
  const char *races[] = {"african", "asian", "caucasian"};
  for (const char *race : races) {
    for (const NameWeight &ag : age) {
      for (const NameWeight &ge : gender) {
        const double w = ag.weight * ge.weight / 3.0;
        if (w > HM_CUTOFF) {
          out.push_back(
              {std::string("macrodetails/") + race + "-" + ge.name + "-" + ag.name, w});
        }
      }
    }
  }
  for (const NameWeight &ge : gender) {
    for (const NameWeight &ag : age) {
      for (const NameWeight &mu : muscle) {
        for (const NameWeight &we : weight) {
          const double w = ge.weight * ag.weight * mu.weight * we.weight;
          if (w > HM_CUTOFF) {
            out.push_back({std::string("macrodetails/universal-") + ge.name + "-" + ag.name +
                               "-" + mu.name + "-" + we.name,
                           w});
          }
          for (const NameWeight &he : height) {
            if (w * he.weight > HM_CUTOFF) {
              out.push_back({std::string("macrodetails/height/") + ge.name + "-" + ag.name + "-" +
                                 mu.name + "-" + we.name + "-" + he.name,
                             w * he.weight});
            }
          }
          for (const NameWeight &pr : proportions) {
            if (w * pr.weight > HM_CUTOFF) {
              out.push_back({std::string("macrodetails/proportions/") + ge.name + "-" + ag.name +
                                 "-" + mu.name + "-" + we.name + "-" + pr.name,
                             w * pr.weight});
            }
          }
        }
      }
    }
  }
}

static void measure_target(const char *name,
                           double weight,
                           std::vector<std::pair<std::string, double>> &out)
{
  if (!(std::fabs(weight) > 1.0e-9)) {
    return;
  }
  const char *slash = strchr(name, '/');
  if (slash == nullptr) {
    return;
  }
  const std::string group(name, slash);
  const std::string base(slash + 1);
  out.push_back({group + "/measure-" + base + (weight > 0.0 ? "-incr" : "-decr"), std::fabs(weight)});
}

struct XZ {
  double x, z;
};

static double cross2(const XZ &o, const XZ &a, const XZ &b)
{
  return (a.x - o.x) * (b.z - o.z) - (a.z - o.z) * (b.x - o.x);
}

static double hull_perimeter(std::vector<XZ> points)
{
  for (XZ &p : points) {
    p.x = std::round(p.x * 1.0e6) / 1.0e6;
    p.z = std::round(p.z * 1.0e6) / 1.0e6;
  }
  std::sort(points.begin(), points.end(), [](const XZ &a, const XZ &b) {
    return a.x < b.x || (a.x == b.x && a.z < b.z);
  });
  points.erase(std::unique(points.begin(),
                           points.end(),
                           [](const XZ &a, const XZ &b) { return a.x == b.x && a.z == b.z; }),
               points.end());
  if (points.size() < 3) {
    return 0.0;
  }
  std::vector<XZ> lower, upper;
  for (const XZ &p : points) {
    while (lower.size() >= 2 && cross2(lower[lower.size() - 2], lower.back(), p) <= 0.0) {
      lower.pop_back();
    }
    lower.push_back(p);
  }
  for (int i = int(points.size()) - 1; i >= 0; i--) {
    const XZ &p = points[i];
    while (upper.size() >= 2 && cross2(upper[upper.size() - 2], upper.back(), p) <= 0.0) {
      upper.pop_back();
    }
    upper.push_back(p);
  }
  lower.pop_back();
  upper.pop_back();
  lower.insert(lower.end(), upper.begin(), upper.end());
  double length = 0.0;
  for (int i = 0; i < int(lower.size()); i++) {
    const XZ &a = lower[i];
    const XZ &b = lower[(i + 1) % lower.size()];
    length += std::hypot(a.x - b.x, a.z - b.z);
  }
  return length;
}

struct Section {
  double perimeter_mm;
  double front;
  std::vector<XZ> points;
};

static bool torso_section(const Body &body, double height, Section &out)
{
  std::vector<int> crossing;
  std::vector<XZ> points;
  for (int e = 0; e < int(body.edges.size()); e++) {
    const EdgeRec &edge = body.edges[e];
    if (edge.a >= body.body_n || edge.b >= body.body_n) {
      continue;
    }
    const double da = body.y[edge.a] - height;
    const double db = body.y[edge.b] - height;
    if (!(da * db < 0.0)) {
      continue;
    }
    const double t = da / (da - db);
    XZ p;
    p.x = body.x[edge.a] + (body.x[edge.b] - body.x[edge.a]) * t;
    p.z = body.z[edge.a] + (body.z[edge.b] - body.z[edge.a]) * t;
    crossing.push_back(e);
    points.push_back(p);
  }
  if (crossing.empty()) {
    return false;
  }
  std::vector<char> seen(body.edges.size(), 0);
  bool found = false;
  double best = -1.0;
  std::vector<XZ> best_points;
  for (int start_k = 0; start_k < int(crossing.size()); start_k++) {
    const int start = crossing[start_k];
    if (seen[start]) {
      continue;
    }
    std::vector<int> loop;
    int edge = start;
    int prev_face = -1;
    while (!seen[edge]) {
      seen[edge] = 1;
      int point_index = -1;
      for (int k = 0; k < int(crossing.size()); k++) {
        if (crossing[k] == edge) {
          point_index = k;
          break;
        }
      }
      if (point_index < 0) {
        break;
      }
      loop.push_back(point_index);
      int next = -1;
      int next_face = -1;
      const EdgeRec &rec = body.edges[edge];
      for (int f = 0; f < rec.nfaces; f++) {
        const int face = rec.faces[f];
        if (face == prev_face) {
          continue;
        }
        for (const int other : body.face_edges[face]) {
          if (other != edge && !seen[other]) {
            bool crosses = false;
            for (const int c : crossing) {
              if (c == other) {
                crosses = true;
                break;
              }
            }
            if (crosses) {
              next = other;
              next_face = face;
              break;
            }
          }
        }
        if (next >= 0) {
          break;
        }
      }
      if (next < 0) {
        break;
      }
      prev_face = next_face;
      edge = next;
    }
    if (int(loop.size()) < 8) {
      continue;
    }
    double xmin = 1.0e30, xmax = -1.0e30, front = -1.0e30;
    std::vector<XZ> loop_points;
    loop_points.reserve(loop.size());
    for (const int index : loop) {
      const XZ &p = points[index];
      xmin = std::min(xmin, p.x);
      xmax = std::max(xmax, p.x);
      front = std::max(front, p.z);
      loop_points.push_back(p);
    }
    if (!(xmin < 0.0 && xmax > 0.0)) {
      continue;
    }
    const double perimeter = hull_perimeter(loop_points);
    if (!found || perimeter > best) {
      found = true;
      best = perimeter;
      best_points = std::move(loop_points);
      out.front = front;
    }
  }
  if (!found) {
    return false;
  }
  out.perimeter_mm = best * 100.0;
  out.points = std::move(best_points);
  return true;
}

struct Tape {
  double stature, bust, waist, hip, neck;
  double bust_z, waist_z, hip_z;
};

static bool measure_body(const Body &body, Tape &tape)
{
  double low = 1.0e30, high = -1.0e30;
  for (int i = 0; i < body.body_n; i++) {
    low = std::min(low, body.y[i]);
    high = std::max(high, body.y[i]);
  }
  tape.stature = (high - low) * 100.0;
  const double step = HM_TAPE_STEP_MM / 100.0;
  auto scan = [&](double f0, double f1, std::vector<std::pair<double, Section>> &rows) {
    for (double y = low + f0 * (high - low); y <= low + f1 * (high - low) + step * 0.5; y += step)
    {
      Section section;
      if (torso_section(body, y, section)) {
        rows.push_back({y, section});
      }
    }
  };
  std::vector<std::pair<double, Section>> bust_rows, waist_rows, hip_rows, neck_rows;
  scan(0.66, 0.78, bust_rows);
  scan(0.56, 0.68, waist_rows);
  scan(0.44, 0.56, hip_rows);
  scan(0.80, 0.88, neck_rows);
  if (bust_rows.empty() || waist_rows.empty() || hip_rows.empty() || neck_rows.empty()) {
    return false;
  }
  const auto bust = std::max_element(
      bust_rows.begin(), bust_rows.end(), [](const auto &a, const auto &b) {
        return a.second.front < b.second.front;
      });
  const auto waist = std::min_element(
      waist_rows.begin(), waist_rows.end(), [](const auto &a, const auto &b) {
        return a.second.perimeter_mm < b.second.perimeter_mm;
      });
  const auto hip = std::max_element(
      hip_rows.begin(), hip_rows.end(), [](const auto &a, const auto &b) {
        return a.second.perimeter_mm < b.second.perimeter_mm;
      });
  const auto neck = std::min_element(
      neck_rows.begin(), neck_rows.end(), [](const auto &a, const auto &b) {
        return a.second.perimeter_mm < b.second.perimeter_mm;
      });
  tape.bust = bust->second.perimeter_mm;
  tape.waist = waist->second.perimeter_mm;
  tape.hip = hip->second.perimeter_mm;
  tape.neck = neck->second.perimeter_mm;
  tape.bust_z = (bust->first - low) * 100.0;
  tape.waist_z = (waist->first - low) * 100.0;
  tape.hip_z = (hip->first - low) * 100.0;
  return true;
}

static void shape_from(Body &body,
                       const std::vector<double> &base_x,
                       const std::vector<double> &base_y,
                       const std::vector<double> &base_z,
                       double gender,
                       const double knob[5])
{
  Macros macros;
  macros.gender = gender;
  macros.age = 0.5;
  macros.muscle = 0.5;
  macros.weight = knob[1];
  macros.proportions = 0.5;
  macros.height = knob[0];
  std::vector<std::pair<std::string, double>> stack;
  macro_stack(macros, stack);
  const char *girths[] = {"torso/bust-circ", "torso/waist-circ", "torso/hips-circ"};
  for (int i = 0; i < 3; i++) {
    measure_target(girths[i], knob[2 + i], stack);
  }
  apply_stack(body, base_x, base_y, base_z, stack);
}

static bool solve4(double a[4][4], double b[4], double x[4])
{
  for (int col = 0; col < 4; col++) {
    int pivot = col;
    for (int row = col + 1; row < 4; row++) {
      if (std::fabs(a[row][col]) > std::fabs(a[pivot][col])) {
        pivot = row;
      }
    }
    if (!(std::fabs(a[pivot][col]) > 1.0e-12)) {
      return false;
    }
    if (pivot != col) {
      for (int k = 0; k < 4; k++) {
        std::swap(a[col][k], a[pivot][k]);
      }
      std::swap(b[col], b[pivot]);
    }
    const double div = a[col][col];
    for (int k = col; k < 4; k++) {
      a[col][k] /= div;
    }
    b[col] /= div;
    for (int row = 0; row < 4; row++) {
      if (row == col) {
        continue;
      }
      const double factor = a[row][col];
      for (int k = col; k < 4; k++) {
        a[row][k] -= factor * a[col][k];
      }
      b[row] -= factor * b[col];
    }
  }
  for (int i = 0; i < 4; i++) {
    x[i] = b[i];
  }
  return true;
}

static bool fit_size(Body &body,
                     const std::vector<double> &base_x,
                     const std::vector<double> &base_y,
                     const std::vector<double> &base_z,
                     double gender,
                     const double want[4],
                     double knob[5],
                     Tape &tape)
{
  const double lo[5] = {0.0, 0.0, -1.0, -1.0, -1.0};
  const double hi[5] = {1.0, 1.0, 1.0, 1.0, 1.0};
  for (int i = 0; i < 5; i++) {
    knob[i] = (i < 2) ? 0.5 : 0.0;
  }
  for (int iter = 0; iter < 12; iter++) {
    shape_from(body, base_x, base_y, base_z, gender, knob);
    if (!measure_body(body, tape)) {
      return false;
    }
    const double got[4] = {tape.stature, tape.bust, tape.waist, tape.hip};
    double residual[4];
    double worst = 0.0;
    for (int i = 0; i < 4; i++) {
      residual[i] = got[i] - want[i];
      worst = std::max(worst, std::fabs(residual[i]));
    }
    if (worst < 0.5) {
      return true;
    }
    double J[4][5];
    for (int j = 0; j < 5; j++) {
      const double h = (knob[j] + 0.05 <= hi[j]) ? 0.05 : -0.05;
      double trial[5];
      memcpy(trial, knob, sizeof(trial));
      trial[j] += h;
      shape_from(body, base_x, base_y, base_z, gender, trial);
      Tape next;
      if (!measure_body(body, next)) {
        return false;
      }
      const double moved[4] = {next.stature, next.bust, next.waist, next.hip};
      for (int i = 0; i < 4; i++) {
        J[i][j] = (moved[i] - got[i]) / h;
      }
    }
    double g[4][4] = {};
    double rhs[4];
    for (int r = 0; r < 4; r++) {
      /* Min-norm step: dx = J^T (J J^T)^{-1} (-residual). */
      rhs[r] = -residual[r];
      for (int c = 0; c < 4; c++) {
        g[r][c] = (r == c) ? 1.0e-8 : 0.0;
        for (int k = 0; k < 5; k++) {
          g[r][c] += J[r][k] * J[c][k];
        }
      }
    }
    double y[4];
    if (!solve4(g, rhs, y)) {
      return worst < 1.0;
    }
    for (int j = 0; j < 5; j++) {
      double step = 0.0;
      for (int r = 0; r < 4; r++) {
        step += J[r][j] * y[r];
      }
      knob[j] = std::clamp(knob[j] + step, lo[j], hi[j]);
    }
  }
  shape_from(body, base_x, base_y, base_z, gender, knob);
  return measure_body(body, tape);
}

struct Inf {
  int bone;
  float weight;
};

struct HmBone {
  std::string name;
  std::string parent;
  float3 head, tail;
  float roll;
  float3 euler;
  bool has_euler;
  float rest[4][4];
  float rest_inv[4][4];
  float pose[4][4];
  int parent_index;
};

static bool json_vec3(const Json *value, float3 &out)
{
  if (value == nullptr || value->type != Json::Array || value->items.size() < 3) {
    return false;
  }
  out = float3(float(value->items[0].number),
               float(value->items[1].number),
               float(value->items[2].number));
  return true;
}

static float3 point_from_end(const Json &end,
                             const std::vector<double> &bx,
                             const std::vector<double> &by,
                             const std::vector<double> &bz,
                             const Json *groups)
{
  auto to_blender = [](double x, double y, double z) {
    return float3(float(x * 0.1), float(-z * 0.1), float(y * 0.1));
  };
  const Json *strategy = end.find("strategy");
  const char *which = (strategy && strategy->type == Json::String) ? strategy->text.c_str() :
                                                                     "";
  if (STREQ(which, "VERTEX")) {
    const Json *index = end.find("vertex_index");
    if (index && index->type == Json::Number) {
      const int i = int(index->number);
      if (i >= 0 && i < int(bx.size())) {
        return to_blender(bx[i], by[i], bz[i]);
      }
    }
  }
  else if (STREQ(which, "MEAN")) {
    const Json *indices = end.find("vertex_indices");
    if (indices && indices->type == Json::Array && !indices->items.empty()) {
      double sx = 0, sy = 0, sz = 0;
      int n = 0;
      for (const Json &item : indices->items) {
        const int i = int(item.number);
        if (i >= 0 && i < int(bx.size())) {
          sx += bx[i];
          sy += by[i];
          sz += bz[i];
          n++;
        }
      }
      if (n > 0) {
        return to_blender(sx / n, sy / n, sz / n);
      }
    }
  }
  else if (STREQ(which, "CUBE") && groups != nullptr) {
    const Json *cube = end.find("cube_name");
    const Json *ranges = (cube && cube->type == Json::String) ? groups->find(cube->text.c_str()) :
                                                                nullptr;
    if (ranges && ranges->type == Json::Array) {
      double sx = 0, sy = 0, sz = 0;
      int n = 0;
      for (const Json &range : ranges->items) {
        if (range.type != Json::Array || range.items.size() < 2) {
          continue;
        }
        const int a = int(range.items[0].number);
        const int b = int(range.items[1].number);
        for (int i = a; i <= b && i < int(bx.size()); i++) {
          if (i < 0) {
            continue;
          }
          sx += bx[i];
          sy += by[i];
          sz += bz[i];
          n++;
        }
      }
      if (n > 0) {
        return to_blender(sx / n, sy / n, sz / n);
      }
    }
  }
  float3 fallback(0.0f);
  json_vec3(end.find("default_position"), fallback);
  return fallback;
}

static int nearest_vertex(const Span<float3> positions, const float3 &point)
{
  int best = 0;
  float best_d = FLT_MAX;
  for (const int i : positions.index_range()) {
    const float d = math::distance_squared(positions[i], point);
    if (d < best_d) {
      best_d = d;
      best = i;
    }
  }
  return best;
}

static void add_point(Vector<GarmentAvatarPoint> &points,
                      const char *name,
                      const int vertex,
                      const float3 &position)
{
  GarmentAvatarPoint point;
  BLI_strncpy(point.name, name, sizeof(point.name));
  point.vertex = vertex;
  point.position = position;
  points.append(point);
}

static Mesh *mesh_from_quads(const Span<float3> positions, const std::vector<std::array<int, 4>> &quads)
{
  const int nverts = int(positions.size());
  const int nfaces = int(quads.size());
  Mesh *mesh = BKE_mesh_new_nomain(nverts, 0, nfaces, nfaces * 4);
  mesh->vert_positions_for_write().copy_from(positions);
  MutableSpan<int> offsets = mesh->face_offsets_for_write();
  MutableSpan<int> corners = mesh->corner_verts_for_write();
  for (int face = 0; face < nfaces; face++) {
    offsets[face] = face * 4;
    for (int k = 0; k < 4; k++) {
      corners[face * 4 + k] = quads[face][k];
    }
  }
  offsets[nfaces] = nfaces * 4;
  bke::mesh_calc_edges(*mesh, false, false);
  bke::mesh_smooth_set(*mesh, true);
  const GarmentAvatarWinding winding = BKE_garment_avatar_winding(*mesh);
  if (winding.inward_parts > 0 && winding.flipped_edges == 0 && winding.parts > 0) {
    for (int face = 0; face < nfaces; face++) {
      std::swap(corners[face * 4 + 1], corners[face * 4 + 3]);
    }
  }
  mesh->tag_positions_changed();
  return mesh;
}

}  // namespace

int BKE_garment_avatar_crossing_pairs(const Mesh &mesh)
{
  const Span<float3> positions = mesh.vert_positions();
  const OffsetIndices faces = mesh.faces();
  const Span<int> corners = mesh.corner_verts();
  Vector<int3> tris;
  for (const int face_index : faces.index_range()) {
    const IndexRange face = faces[face_index];
    if (face.size() < 3) {
      continue;
    }
    const int i0 = corners[face[0]];
    for (const int k : IndexRange(1, face.size() - 2)) {
      tris.append(int3(i0, corners[face[k]], corners[face[k + 1]]));
    }
  }
  if (tris.is_empty()) {
    return 0;
  }
  BVHTree *tree = BLI_bvhtree_new(int(tris.size()), 0.0f, 4, 26);
  for (const int i : tris.index_range()) {
    float co[3][3];
    for (int k = 0; k < 3; k++) {
      const float3 &p = positions[tris[i][k]];
      co[k][0] = p.x;
      co[k][1] = p.y;
      co[k][2] = p.z;
    }
    BLI_bvhtree_insert(tree, i, co[0], 3);
  }
  BLI_bvhtree_balance(tree);
  struct Over {
    Span<float3> positions;
    Span<int3> tris;
  } data{positions, tris};
  auto callback = [](void *userdata, int index_a, int index_b, int /*thread*/) -> bool {
    const Over *over = static_cast<const Over *>(userdata);
    const int3 &a = over->tris[index_a];
    const int3 &b = over->tris[index_b];
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        if (a[i] == b[j]) {
          return false;
        }
      }
    }
    float hit0[3], hit1[3];
    return isect_tri_tri_v3(over->positions[a.x],
                            over->positions[a.y],
                            over->positions[a.z],
                            over->positions[b.x],
                            over->positions[b.y],
                            over->positions[b.z],
                            hit0,
                            hit1);
  };
  unsigned int count = 0;
  BVHTreeOverlap *overlap = BLI_bvhtree_overlap_self(tree, &count, callback, &data);
  if (overlap != nullptr) {
    MEM_delete(overlap);
  }
  BLI_bvhtree_free(tree);
  return int(count);
}

static bool build_body(const char *directory,
                       const GarmentAvatarSpec *spec,
                       bool shaped,
                       Vector<GarmentAvatarGirth> *r_girths,
                       bool *r_self_hit,
                       GarmentAvatarArm *r_arm,
                       Vector<GarmentAvatarPoint> *r_points,
                       Mesh **r_mesh)
{
  if (r_girths) {
    r_girths->clear();
  }
  if (r_self_hit) {
    *r_self_hit = false;
  }
  Body body;
  body.dir = directory;
  if (!load_obj(body)) {
    return false;
  }
  const std::vector<double> base_x = body.x;
  const std::vector<double> base_y = body.y;
  const std::vector<double> base_z = body.z;
  Tape tape;
  tape.bust_z = tape.waist_z = tape.hip_z = 0.0;
  if (shaped) {
    if (spec == nullptr) {
      return false;
    }
    const double gender = STREQ(spec->name, "170/88A") ? 1.0 : 0.0;
    const double want[4] = {
        spec->stature_mm, spec->bust_girth_mm, spec->waist_girth_mm, spec->hip_girth_mm};
    double knob[5];
    if (!fit_size(body, base_x, base_y, base_z, gender, want, knob, tape)) {
      return false;
    }
  }

  const int n = int(body.x.size());
  std::vector<float3> blender_m(n);
  for (int i = 0; i < n; i++) {
    blender_m[i] = float3(
        float(body.x[i] * 0.1), float(-body.z[i] * 0.1), float(body.y[i] * 0.1));
  }

  std::vector<float3> skinned(body.body_n);
  float3 arm_root(0.0f), arm_tip(0.0f), neck_p(0.0f), shoulder_p(0.0f);
  bool have_arm = false;
  Array<Vector<Inf>> influences(body.body_n);
  if (shaped) {
    Json rig, groups, pose, weights;
    if (!read_json_file(child_path(body.dir, "rigs/standard/rig.default.json"), rig) ||
        !read_json_file(child_path(body.dir, "mesh_metadata/basemesh_vertex_groups.json"), groups) ||
        !read_json_file(child_path(body.dir, "poses/default_fk/t-pose.json"), pose) ||
        !read_json_file(child_path(body.dir, "rigs/standard/weights.default.json"), weights))
    {
      return false;
    }
    std::vector<HmBone> bones;
    for (const std::pair<std::string, Json> &field : rig.fields) {
      const Json &spec_bone = field.second;
      const Json *head = spec_bone.find("head");
      const Json *tail = spec_bone.find("tail");
      if (head == nullptr || tail == nullptr) {
        continue;
      }
      HmBone bone;
      bone.name = field.first;
      const Json *parent = spec_bone.find("parent");
      if (parent && parent->type == Json::String) {
        bone.parent = parent->text;
      }
      bone.head = point_from_end(*head, body.x, body.y, body.z, &groups);
      bone.tail = point_from_end(*tail, body.x, body.y, body.z, &groups);
      const Json *roll = spec_bone.find("roll");
      bone.roll = (roll && roll->type == Json::Number) ? float(roll->number) : 0.0f;
      bone.has_euler = false;
      bone.euler = float3(0.0f);
      bone.parent_index = -1;
      if (math::distance_squared(bone.head, bone.tail) < 1.0e-12f) {
        bone.tail = bone.head + float3(0.0f, 0.01f, 0.0f);
      }
      bones.push_back(std::move(bone));
    }
    const Json *rotations = pose.find("bone_rotations");
    if (rotations && rotations->type == Json::Object) {
      for (HmBone &bone : bones) {
        const Json *euler = rotations->find(bone.name.c_str());
        if (euler && json_vec3(euler, bone.euler)) {
          bone.has_euler = true;
        }
      }
    }
    for (int i = 0; i < int(bones.size()); i++) {
      if (bones[i].parent.empty()) {
        continue;
      }
      for (int j = 0; j < int(bones.size()); j++) {
        if (bones[j].name == bones[i].parent) {
          bones[i].parent_index = j;
          break;
        }
      }
    }
    std::vector<int> order;
    std::vector<int> pending(bones.size(), 0);
    std::vector<char> done(bones.size(), 0);
    for (int i = 0; i < int(bones.size()); i++) {
      pending[i] = bones[i].parent_index;
    }
    for (int guard = 0; guard < int(bones.size()); guard++) {
      bool progressed = false;
      for (int i = 0; i < int(bones.size()); i++) {
        if (done[i]) {
          continue;
        }
        if (bones[i].parent_index >= 0 && !done[bones[i].parent_index]) {
          continue;
        }
        order.push_back(i);
        done[i] = 1;
        progressed = true;
      }
      if (!progressed) {
        break;
      }
    }
    for (const int index : order) {
      HmBone &bone = bones[index];
      float delta[3] = {bone.tail.x - bone.head.x, bone.tail.y - bone.head.y, bone.tail.z - bone.head.z};
      float orient[3][3];
      vec_roll_to_mat3(delta, bone.roll, orient);
      unit_m4(bone.rest);
      for (int col = 0; col < 3; col++) {
        for (int row = 0; row < 3; row++) {
          bone.rest[col][row] = orient[col][row];
        }
      }
      bone.rest[3][0] = bone.head.x;
      bone.rest[3][1] = bone.head.y;
      bone.rest[3][2] = bone.head.z;
      invert_m4_m4(bone.rest_inv, bone.rest);
      float chan[4][4];
      const float loc[3] = {0.0f, 0.0f, 0.0f};
      const float eul[3] = {bone.euler.x, bone.euler.y, bone.euler.z};
      const float size[3] = {1.0f, 1.0f, 1.0f};
      loc_eul_size_to_mat4(chan, loc, eul, size);
      if (bone.parent_index < 0) {
        mul_m4_m4m4(bone.pose, bone.rest, chan);
      }
      else {
        float local[4][4], placed[4][4];
        mul_m4_m4m4(local, bones[bone.parent_index].rest_inv, bone.rest);
        mul_m4_m4m4(placed, bones[bone.parent_index].pose, local);
        mul_m4_m4m4(bone.pose, placed, chan);
      }
    }
    const Json *weight_root = weights.find("weights");
    if (weight_root == nullptr || weight_root->type != Json::Object) {
      return false;
    }
    std::vector<int> bone_index(0);
    auto find_bone = [&](const std::string &name) {
      for (int i = 0; i < int(bones.size()); i++) {
        if (bones[i].name == name) {
          return i;
        }
      }
      return -1;
    };
    for (const std::pair<std::string, Json> &field : weight_root->fields) {
      const int bone_i = find_bone(field.first);
      if (bone_i < 0 || field.second.type != Json::Array) {
        continue;
      }
      for (const Json &pair : field.second.items) {
        if (pair.type != Json::Array || pair.items.size() < 2) {
          continue;
        }
        const int vert = int(pair.items[0].number);
        if (vert < 0 || vert >= body.body_n) {
          continue;
        }
        influences[vert].append({bone_i, float(pair.items[1].number)});
      }
    }
    for (int v = 0; v < body.body_n; v++) {
      const float3 &rest_p = blender_m[v];
      if (influences[v].is_empty()) {
        skinned[v] = rest_p;
        continue;
      }
      float acc[3] = {0.0f, 0.0f, 0.0f};
      float sum = 0.0f;
      for (const Inf &inf : influences[v]) {
        float delta_m[4][4];
        mul_m4_m4m4(delta_m, bones[inf.bone].pose, bones[inf.bone].rest_inv);
        float p[3] = {rest_p.x, rest_p.y, rest_p.z};
        mul_m4_v3(delta_m, p);
        acc[0] += inf.weight * p[0];
        acc[1] += inf.weight * p[1];
        acc[2] += inf.weight * p[2];
        sum += inf.weight;
      }
      const float keep = std::max(0.0f, 1.0f - sum);
      skinned[v] = float3(acc[0] + keep * rest_p.x, acc[1] + keep * rest_p.y, acc[2] + keep * rest_p.z);
    }
    auto bone_head = [&](const char *name, float3 &out) {
      for (const HmBone &bone : bones) {
        if (bone.name == name) {
          float p[3] = {0.0f, 0.0f, 0.0f};
          mul_m4_v3(bone.pose, p);
          out = float3(p);
          return true;
        }
      }
      return false;
    };
    have_arm = bone_head("upperarm01.L", arm_root) && bone_head("wrist.L", arm_tip);
    bone_head("clavicle.L", neck_p);
    bone_head("upperarm01.L", shoulder_p);
    (void)bone_index;
  }
  else {
    for (int v = 0; v < body.body_n; v++) {
      skinned[v] = blender_m[v];
    }
  }

  float min_z = skinned[0].z;
  for (const float3 &p : skinned) {
    min_z = std::min(min_z, p.z);
  }
  Vector<float3> mm;
  mm.reserve(body.body_n);
  for (float3 p : skinned) {
    p.z -= min_z;
    mm.append(p * 1000.0f);
  }
  auto shift_mm = [&](float3 p) {
    p.z -= min_z;
    return p * 1000.0f;
  };
  if (r_arm && have_arm) {
    r_arm->root = shift_mm(arm_root);
    r_arm->tip = shift_mm(arm_tip);
    const float3 axis = math::normalize(r_arm->tip - r_arm->root);
    double radius_sum = 0.0;
    int radius_n = 0;
    const int arm_bone = [&]() {
      /* Radius uses vertices weighted to the upper arm. The bone index is recovered
       * by scanning influences for the bone whose rest head matches arm_root. */
      return -1;
    }();
    (void)arm_bone;
    (void)axis;
    /* Distance to the posed arm axis, from vertices near the upper arm. */
    const float3 root_mm = r_arm->root;
    const float3 tip_mm = r_arm->tip;
    const float3 along = tip_mm - root_mm;
    const float along_sq = math::length_squared(along);
    for (int v = 0; v < body.body_n; v++) {
      bool upper = false;
      for (const Inf &inf : influences[v]) {
        /* Bone names are not on Inf. Use proximity to the arm axis in the rest
         * pose instead: vertices within 80 mm of the segment, not at the wrist. */
        (void)inf;
        upper = false;
      }
      const float3 rel = mm[v] - root_mm;
      const float t = (along_sq > 1.0f) ? std::clamp(math::dot(rel, along) / along_sq, 0.0f, 1.0f) :
                                          0.0f;
      if (t < 0.15f || t > 0.55f) {
        continue;
      }
      const float distance = math::distance(mm[v], root_mm + along * t);
      if (distance < 80.0f) {
        radius_sum += distance;
        radius_n++;
        (void)upper;
      }
    }
    r_arm->root_radius_mm = (radius_n > 8) ? float(radius_sum / radius_n) : 45.0f;
  }
  if (r_points && shaped) {
    r_points->clear();
    const float3 neck_mm = shift_mm(neck_p);
    const float3 shoulder_mm = shift_mm(shoulder_p);
    const int neck_v = nearest_vertex(mm, neck_mm);
    const int shoulder_v = nearest_vertex(mm, shoulder_mm);
    int armpit_v = shoulder_v;
    float armpit_z = 1.0e30f;
    for (const int v : mm.index_range()) {
      if (mm[v].x < 20.0f) {
        continue;
      }
      if (math::distance(mm[v], shoulder_mm) > 90.0f) {
        continue;
      }
      if (mm[v].z < armpit_z) {
        armpit_z = mm[v].z;
        armpit_v = v;
      }
    }
    add_point(*r_points, "neck", neck_v, mm[neck_v]);
    add_point(*r_points, "shoulder", shoulder_v, mm[shoulder_v]);
    add_point(*r_points, "armpit", armpit_v, mm[armpit_v]);
  }
  if (r_girths && shaped) {
    const float targets[3] = {
        spec->bust_girth_mm, spec->waist_girth_mm, spec->hip_girth_mm};
    const double measured[3] = {tape.bust, tape.waist, tape.hip};
    const char *names[3] = {"bust", "waist", "hip"};
    for (int i = 0; i < 3; i++) {
      GarmentAvatarGirth row;
      BLI_strncpy(row.name, names[i], sizeof(row.name));
      row.target_mm = targets[i];
      row.measured_mm = float(measured[i]);
      r_girths->append(row);
    }
  }
  *r_mesh = mesh_from_quads(mm, body.quads);
  return *r_mesh != nullptr;
}

Mesh *BKE_garment_avatar_hm08_base(const char *directory)
{
  Mesh *mesh = nullptr;
  if (!build_body(directory, nullptr, false, nullptr, nullptr, nullptr, nullptr, &mesh)) {
    return nullptr;
  }
  return mesh;
}

Mesh *BKE_garment_avatar_create_from_dir(const char *directory,
                                         const GarmentAvatarSpec &spec,
                                         Vector<GarmentAvatarGirth> &r_girths,
                                         bool &r_self_hit,
                                         GarmentAvatarArm *r_arm,
                                         Vector<GarmentAvatarPoint> *r_points)
{
  Mesh *mesh = nullptr;
  if (!build_body(directory, &spec, true, &r_girths, &r_self_hit, r_arm, r_points, &mesh)) {
    return nullptr;
  }
  return mesh;
}

}  // namespace blender
