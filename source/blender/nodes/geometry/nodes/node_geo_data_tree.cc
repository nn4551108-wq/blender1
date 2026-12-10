/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <algorithm>
#include <charconv>

#include "BKE_global.hh"
#include "BKE_list.hh"
#include "NOD_geometry_nodes_bundle.hh"
#include "NOD_geometry_nodes_list.hh"
#include "node_geometry_util.hh"

namespace blender::nodes::node_geo_data_tree_cc {

/* A public Bundle/List protocol, deliberately independent of Sheet and the evaluator.
 * Item bundles are opaque: fields, lists, IDs, and geometry keep native ownership. */
constexpr int max_depth = 64;
constexpr int max_branches = 100000;
constexpr int max_items = 1000000;
using Path = Vector<int>;
struct Branch {
  Path path;
  Vector<BundlePtr> items;
};
using Tree = Vector<Branch>;

static BundleKey key(const StringRef name)
{
  return *BundleKey::from_str(name);
}

template<typename T> static const T *exact(const Bundle &bundle, const StringRef name)
{
  const BundleItemValue *value = bundle.lookup(key(name));
  return value ? value->as_pointer<T>() : nullptr;
}

static const GListPtr *list(const Bundle &bundle, const StringRef name, const CPPType &type)
{
  const GListPtr *value = exact<GListPtr>(bundle, name);
  return value && *value && &(*value)->cpp_type() == &type ? value : nullptr;
}

static bool path_less(const Path &a, const Path &b)
{
  return std::lexicographical_compare(a.begin(), a.end(), b.begin(), b.end());
}

static std::string path_string(const Path &path)
{
  std::string result = "{";
  for (const int i : path.index_range()) {
    if (i) {
      result += ';';
    }
    result += std::to_string(path[i]);
  }
  return result + '}';
}

static bool parse_path(const StringRef text, Path &path)
{
  if (text.size() < 2 || text.size() > 768 || text[0] != '{' || text[text.size() - 1] != '}') {
    return false;
  }
  const char *cursor = text.data() + 1;
  const char *end = text.data() + text.size() - 1;
  while (cursor != end) {
    int value = 0;
    const auto parsed = std::from_chars(cursor, end, value);
    if (parsed.ec != std::errc() || parsed.ptr == cursor || value < 0 || path.size() == max_depth)
    {
      return false;
    }
    path.append(value);
    cursor = parsed.ptr;
    if (cursor == end) {
      break;
    }
    if (*cursor++ != ';' || cursor == end) {
      return false;
    }
  }
  return true;
}

static bool cancelled(std::string &error)
{
  if (G.is_break) {
    error = "Data tree operation cancelled";
    return true;
  }
  return false;
}

static bool read_tree(const BundlePtr &bundle, Tree &tree, std::string &error)
{
  if (!bundle) {
    return true;
  }
  const std::string *type = exact<std::string>(*bundle, "Type");
  const int *version = exact<int>(*bundle, "Version");
  const GListPtr *branches = list(*bundle, "Branches", CPPType::get<BundlePtr>());
  if (!type || *type != "GNDataTree" || !version || *version != 1 || !branches ||
      bundle->size() != 3 || (*branches)->size() > max_branches)
  {
    error = "Expected a GNDataTree version 1 bundle with a valid Branches list";
    return false;
  }
  const VArray<BundlePtr> values = (*branches)->typed<BundlePtr>().varray();
  int64_t count = 0;
  for (const int i : IndexRange(values.size())) {
    if ((i % 512 == 0) && cancelled(error)) {
      return false;
    }
    const BundlePtr branch = values[i];
    const std::string *path = branch ? exact<std::string>(*branch, "Path") : nullptr;
    const GListPtr *items = branch ? list(*branch, "Items", CPPType::get<BundlePtr>()) : nullptr;
    Branch result;
    if (!path || !items || branch->size() != 2 || !parse_path(*path, result.path) ||
        path_string(result.path) != *path ||
        (!tree.is_empty() && !path_less(tree.last().path, result.path)))
    {
      error =
          "Tree branches must have unique, numerically sorted canonical paths and Bundle items";
      return false;
    }
    count += (*items)->size();
    if (count > max_items) {
      error = "Data tree exceeds the one million item limit";
      return false;
    }
    const VArray<BundlePtr> item_values = (*items)->typed<BundlePtr>().varray();
    result.items.reserve(item_values.size());
    for (const int j : IndexRange(item_values.size())) {
      if ((j % 512 == 0) && cancelled(error)) {
        return false;
      }
      const BundlePtr value = item_values[j];
      if (!value) {
        error = "Tree items must be non-null bundles; an empty bundle is an explicit item";
        return false;
      }
      result.items.append(value);
    }
    tree.append(std::move(result));
  }
  return true;
}

/* Stable merge is observable when Flatten/Shift map multiple paths onto one branch. */
static bool normalize(Tree &tree, std::string &error)
{
  if (tree.size() > max_branches || cancelled(error)) {
    if (error.empty()) {
      error = "Data tree exceeds the one hundred thousand branch limit";
    }
    return false;
  }
  std::stable_sort(tree.begin(), tree.end(), [](const Branch &a, const Branch &b) {
    return path_less(a.path, b.path);
  });
  Tree result;
  int64_t count = 0;
  for (Branch &branch : tree) {
    count += branch.items.size();
    if (branch.path.size() > max_depth || count > max_items || cancelled(error)) {
      if (error.empty()) {
        error = "Data tree exceeds the path depth or item limit";
      }
      return false;
    }
    if (!result.is_empty() && result.last().path == branch.path) {
      result.last().items.extend(std::move(branch.items));
    }
    else {
      result.append(std::move(branch));
    }
  }
  tree = std::move(result);
  return true;
}

static BundlePtr write_tree(Tree tree)
{
  Vector<BundlePtr> branches;
  branches.reserve(tree.size());
  for (Branch &branch : tree) {
    BundlePtr value = Bundle::create();
    Bundle &data = value.ensure_mutable_inplace();
    data.add_new(key("Path"), path_string(branch.path));
    data.add_new(key("Items"),
                 bke::SocketValueVariant::from(GList::from_container(std::move(branch.items))));
    branches.append(std::move(value));
  }
  BundlePtr output = Bundle::create();
  Bundle &data = output.ensure_mutable_inplace();
  data.add_new(key("Type"), std::string("GNDataTree"));
  data.add_new(key("Version"), 1);
  data.add_new(key("Branches"),
               bke::SocketValueVariant::from(GList::from_container(std::move(branches))));
  return output;
}

static void status(GeoNodeExecParams &params, const std::string &error)
{
  if (!error.empty()) {
    params.error_message_add(NodeWarningType::Warning, error);
  }
  params.set_output("Success"_ustr, error.empty());
  params.set_output("Error"_ustr, error);
}

static void status_declare(NodeDeclarationBuilder &b)
{
  b.add_output<decl::Bool>("Success"_ustr);
  b.add_output<decl::String>("Error"_ustr);
}

static void branch_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Bundle>("Tree"_ustr);
  b.add_input<decl::String>("Path"_ustr).default_value("{0}");
  b.add_input<decl::Bundle>("Items"_ustr).structure_type(StructureType::List);
  b.add_input<decl::Bool>("Replace"_ustr)
      .description("Replace the existing branch, including with an empty list; otherwise append");
  b.add_output<decl::Bundle>("Tree"_ustr).propagate_all();
  status_declare(b);
}

static void branch_exec(GeoNodeExecParams params)
{
  BundlePtr input = params.extract_input<BundlePtr>("Tree"_ustr);
  const std::string text = params.extract_input<std::string>("Path"_ustr);
  const GListPtr items = params.extract_input<GListPtr>("Items"_ustr);
  const bool replace = params.extract_input<bool>("Replace"_ustr);
  Tree tree;
  Branch branch;
  std::string error;
  if (!parse_path(text, branch.path)) {
    error = "Path must be {nonnegative;integer;indices}, at most 64 segments";
  }
  else if (read_tree(input, tree, error)) {
    if (items && (!items->cpp_type().is<BundlePtr>() || items->size() > max_items)) {
      error = "Items must be a Bundle list within the one million item limit";
    }
    else if (items) {
      const VArray<BundlePtr> values = items->typed<BundlePtr>().varray();
      for (const int i : IndexRange(values.size())) {
        if ((i % 512 == 0) && cancelled(error)) {
          break;
        }
        if (!values[i]) {
          error = "Null tree item bundle";
          break;
        }
        branch.items.append(values[i]);
      }
    }
    if (error.empty()) {
      if (replace) {
        for (Branch &old : tree) {
          if (old.path == branch.path) {
            old.items.clear();
          }
        }
      }
      tree.append(std::move(branch));
      normalize(tree, error);
    }
  }
  params.set_output("Tree"_ustr, error.empty() ? write_tree(std::move(tree)) : std::move(input));
  status(params, error);
}

static void get_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Bundle>("Tree"_ustr);
  b.add_input<decl::String>("Path"_ustr).default_value("{0}");
  b.add_output<decl::Bundle>("Items"_ustr).structure_type(StructureType::List).propagate_all();
  b.add_output<decl::Int>("Count"_ustr);
  b.add_output<decl::Bool>("Exists"_ustr);
  status_declare(b);
}

static void get_exec(GeoNodeExecParams params)
{
  const BundlePtr input = params.extract_input<BundlePtr>("Tree"_ustr);
  const std::string text = params.extract_input<std::string>("Path"_ustr);
  Tree tree;
  Path path;
  Vector<BundlePtr> items;
  bool exists = false;
  std::string error;
  if (!parse_path(text, path)) {
    error = "Invalid data tree path";
  }
  else if (read_tree(input, tree, error)) {
    for (Branch &branch : tree) {
      if (branch.path == path) {
        exists = true;
        items = std::move(branch.items);
        break;
      }
    }
  }
  params.set_output("Count"_ustr, int(items.size()));
  params.set_output("Exists"_ustr, exists);
  params.set_output("Items"_ustr, List<BundlePtr>::from_container(std::move(items)));
  status(params, error);
}

static void info_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Bundle>("Tree"_ustr);
  b.add_output<decl::String>("Paths"_ustr).structure_type(StructureType::List);
  b.add_output<decl::Int>("Lengths"_ustr).structure_type(StructureType::List);
  b.add_output<decl::Int>("Branch Count"_ustr);
  b.add_output<decl::Int>("Item Count"_ustr);
  status_declare(b);
}

static void info_exec(GeoNodeExecParams params)
{
  const BundlePtr input = params.extract_input<BundlePtr>("Tree"_ustr);
  Tree tree;
  std::string error;
  Vector<std::string> paths;
  Vector<int> lengths;
  int count = 0;
  if (read_tree(input, tree, error)) {
    for (const Branch &branch : tree) {
      paths.append(path_string(branch.path));
      lengths.append(branch.items.size());
      count += branch.items.size();
    }
  }
  params.set_output("Paths"_ustr, List<std::string>::from_container(std::move(paths)));
  params.set_output("Lengths"_ustr, List<int>::from_container(std::move(lengths)));
  params.set_output("Branch Count"_ustr, error.empty() ? int(tree.size()) : 0);
  params.set_output("Item Count"_ustr, count);
  status(params, error);
}

static const EnumPropertyItem path_modes[] = {
    {0, "FLATTEN", 0, N_("Flatten"), N_("Collect all items in the root {} branch")},
    {1, "GRAFT", 0, N_("Graft"), N_("Append an item index to each path; retain empty branches")},
    {2, "SIMPLIFY", 0, N_("Simplify"), N_("Remove the shared leading prefix")},
    {3, "SHIFT", 0, N_("Shift Paths"), N_("Remove the specified number of leading segments")},
    {0, nullptr, 0, nullptr, nullptr}};

static void paths_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Bundle>("Tree"_ustr);
  b.add_input<decl::Menu>("Operation"_ustr).static_items(path_modes);
  b.add_input<decl::Int>("Shift"_ustr).default_value(1).min(0).max(max_depth);
  b.add_input<decl::Int>("Keep Segments"_ustr)
      .default_value(1)
      .min(0)
      .max(max_depth)
      .description("Minimum remaining depth for Simplify; includes empty branches in the prefix");
  b.add_output<decl::Bundle>("Tree"_ustr).propagate_all();
  status_declare(b);
}

static void paths_exec(GeoNodeExecParams params)
{
  BundlePtr input = params.extract_input<BundlePtr>("Tree"_ustr);
  const int mode = params.extract_input<MenuValue>("Operation"_ustr).value;
  const int shift = std::clamp(params.extract_input<int>("Shift"_ustr), 0, max_depth);
  const int keep = std::clamp(params.extract_input<int>("Keep Segments"_ustr), 0, max_depth);
  Tree tree, result;
  std::string error;
  if (read_tree(input, tree, error)) {
    int prefix = tree.is_empty() ? 0 : std::max(0, int(tree[0].path.size()) - keep);
    for (const Branch &branch : tree) {
      prefix = std::min(prefix, std::max(0, int(branch.path.size()) - keep));
      for (int i = 0; i < prefix; i++) {
        if (branch.path[i] != tree[0].path[i]) {
          prefix = i;
          break;
        }
      }
    }
    for (Branch &branch : tree) {
      if (cancelled(error)) {
        break;
      }
      if (mode == 1 && !branch.items.is_empty()) {
        if (branch.path.size() == max_depth) {
          error = "Graft would exceed 64 path segments";
          break;
        }
        for (const int i : branch.items.index_range()) {
          Path path = branch.path;
          path.append(i);
          result.append({std::move(path), {branch.items[i]}});
          if (result.size() > max_branches || cancelled(error)) {
            error = "Graft exceeded the branch limit or was cancelled";
            break;
          }
        }
      }
      else {
        if (mode == 0) {
          branch.path.clear();
        }
        else if (ELEM(mode, 2, 3)) {
          const int remove = std::min<int>(branch.path.size(), mode == 2 ? prefix : shift);
          branch.path = branch.path.as_span().drop_front(remove);
        }
        result.append(std::move(branch));
      }
      if (!error.empty()) {
        break;
      }
    }
    if (error.empty()) {
      normalize(result, error);
    }
  }
  params.set_output("Tree"_ustr, error.empty() ? write_tree(std::move(result)) : std::move(input));
  status(params, error);
}

static const EnumPropertyItem pair_modes[] = {
    {0, "PAIRWISE", 0, N_("Pairwise"), N_("Require equal lengths")},
    {1, "BROADCAST", 0, N_("Broadcast"), N_("Equal lengths or repeat a singleton")},
    {2, "SHORTEST", 0, N_("Shortest"), N_("Stop at the shorter input")},
    {3, "LONGEST", 0, N_("Longest"), N_("Repeat the last item of the shorter input")},
    {4, "CROSS", 0, N_("Cross"), N_("Cartesian product, A outermost")},
    {0, nullptr, 0, nullptr, nullptr}};
static const EnumPropertyItem branch_modes[] = {
    {5, "PATHS", 0, N_("Exact Paths"), N_("Match equal paths; preserve unmatched paths as empty")},
    {0, "PAIRWISE", 0, N_("Pairwise"), N_("Require equal branch counts, in numeric path order")},
    {1, "BROADCAST", 0, N_("Broadcast"), N_("Equal branch counts or repeat a singleton branch")},
    {2, "SHORTEST", 0, N_("Shortest"), N_("Stop at the shorter branch list")},
    {3, "LONGEST", 0, N_("Longest"), N_("Repeat the last branch of the shorter input")},
    {4, "CROSS", 0, N_("Cross"), N_("Cartesian product of branches, A outermost")},
    {0, nullptr, 0, nullptr, nullptr}};

static bool pair_indices(const int a,
                         const int b,
                         const int mode,
                         const int limit,
                         Vector<int2> &pairs,
                         std::string &error)
{
  if (mode == 0 && a != b) {
    error = "Pairwise matching requires equal lengths";
    return false;
  }
  if (mode == 1 && a != b && a != 1 && b != 1 && a && b) {
    error = "Broadcast requires equal lengths or a singleton";
    return false;
  }
  /* Empty branches never fabricate an item, including Broadcast and Longest. */
  if (!a || !b) {
    return true;
  }
  const int64_t count = mode == 4 ? int64_t(a) * b : mode == 2 ? std::min(a, b) : std::max(a, b);
  if (count > limit) {
    error = "Tree matching exceeds Pair Limit before allocating the result";
    return false;
  }
  pairs.reserve(count);
  for (int i = 0; i < count; i++) {
    if ((i % 512 == 0) && cancelled(error)) {
      return false;
    }
    pairs.append(mode == 4 ? int2(i / b, i % b) : int2(std::min(i, a - 1), std::min(i, b - 1)));
  }
  return true;
}

static void match_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Bundle>("A"_ustr);
  b.add_input<decl::Bundle>("B"_ustr);
  b.add_input<decl::Menu>("Branches"_ustr).static_items(branch_modes).default_value(MenuValue(5));
  b.add_input<decl::Menu>("Items"_ustr).static_items(pair_modes).default_value(MenuValue(3));
  b.add_input<decl::Int>("Pair Limit"_ustr).default_value(10000).min(1).max(100000);
  b.add_output<decl::Bundle>("A"_ustr).propagate_all();
  b.add_output<decl::Bundle>("B"_ustr).propagate_all();
  b.add_output<decl::Bundle>("Pairs"_ustr).propagate_all();
  b.add_output<decl::Int>("Pair Count"_ustr);
  status_declare(b);
}

static void match_exec(GeoNodeExecParams params)
{
  BundlePtr input_a = params.extract_input<BundlePtr>("A"_ustr);
  BundlePtr input_b = params.extract_input<BundlePtr>("B"_ustr);
  const int branch_mode = params.extract_input<MenuValue>("Branches"_ustr).value;
  const int item_mode = params.extract_input<MenuValue>("Items"_ustr).value;
  const int limit = std::clamp(params.extract_input<int>("Pair Limit"_ustr), 1, 100000);
  Tree a, b, out_a, out_b, out_pairs;
  Vector<int2> branches;
  Vector<Path> paths;
  std::string error;
  int count = 0;
  if (read_tree(input_a, a, error) && read_tree(input_b, b, error)) {
    if (branch_mode == 5) {
      int i = 0, j = 0;
      while (i < a.size() || j < b.size()) {
        if (j == b.size() || (i < a.size() && path_less(a[i].path, b[j].path))) {
          paths.append(a[i].path);
          branches.append({i++, -1});
        }
        else if (i == a.size() || path_less(b[j].path, a[i].path)) {
          paths.append(b[j].path);
          branches.append({-1, j++});
        }
        else {
          paths.append(a[i].path);
          branches.append({i++, j++});
        }
        if (paths.size() > max_branches || cancelled(error)) {
          error = "Exact path matching exceeds the branch limit or was cancelled";
          break;
        }
      }
    }
    else if (pair_indices(a.size(), b.size(), branch_mode, max_branches, branches, error)) {
      for (const int i : branches.index_range()) {
        paths.append(branch_mode == 4 ? Path{branches[i].x, branches[i].y} : Path{i});
      }
    }
    for (const int branch : branches.index_range()) {
      if (!error.empty() || cancelled(error)) {
        break;
      }
      const int2 indices = branches[branch];
      Branch ra{paths[branch], {}}, rb{paths[branch], {}}, rp{paths[branch], {}};
      Vector<int2> items;
      if (indices.x >= 0 && indices.y >= 0) {
        const Branch &ba = a[indices.x], &bb = b[indices.y];
        if (!pair_indices(
                ba.items.size(), bb.items.size(), item_mode, limit - count, items, error))
        {
          break;
        }
        for (const int i : items.index_range()) {
          if ((i % 512 == 0) && cancelled(error)) {
            break;
          }
          const int2 pair = items[i];
          ra.items.append(ba.items[pair.x]);
          rb.items.append(bb.items[pair.y]);
          BundlePtr value = Bundle::create();
          Bundle &data = value.ensure_mutable_inplace();
          data.add_new(key("A"), ba.items[pair.x]);
          data.add_new(key("B"), bb.items[pair.y]);
          data.add_new(key("PathA"), path_string(ba.path));
          data.add_new(key("PathB"), path_string(bb.path));
          data.add_new(key("IndexA"), pair.x);
          data.add_new(key("IndexB"), pair.y);
          rp.items.append(std::move(value));
        }
        count += items.size();
      }
      out_a.append(std::move(ra));
      out_b.append(std::move(rb));
      out_pairs.append(std::move(rp));
    }
  }
  params.set_output("A"_ustr, error.empty() ? write_tree(std::move(out_a)) : std::move(input_a));
  params.set_output("B"_ustr, error.empty() ? write_tree(std::move(out_b)) : std::move(input_b));
  params.set_output("Pairs"_ustr, write_tree(error.empty() ? std::move(out_pairs) : Tree{}));
  params.set_output("Pair Count"_ustr, error.empty() ? count : 0);
  status(params, error);
}

static void merge_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Bundle>("Tree"_ustr).multi_input();
  b.add_input<decl::Bool>("Reject Duplicates"_ustr);
  b.add_output<decl::Bundle>("Tree"_ustr).propagate_all();
  status_declare(b);
}

static void merge_exec(GeoNodeExecParams params)
{
  bke::List<BundlePtr> inputs = params.extract_input<bke::List<BundlePtr>>("Tree"_ustr);
  const bool reject = params.extract_input<bool>("Reject Duplicates"_ustr);
  Tree result;
  std::string error;
  int64_t item_count = 0;
  for (const BundlePtr &input : inputs.ensure_array_storage()) {
    Tree tree;
    if (!read_tree(input, tree, error)) {
      break;
    }
    for (const Branch &branch : tree) {
      item_count += branch.items.size();
    }
    if (item_count > max_items) {
      error = "Tree merge exceeds the one million item limit";
      break;
    }
    result.extend(std::move(tree));
    if (result.size() > max_branches || cancelled(error)) {
      error = "Tree merge exceeds the branch limit or was cancelled";
      break;
    }
  }
  if (error.empty() && reject) {
    std::sort(result.begin(), result.end(), [](const Branch &a, const Branch &b) {
      return path_less(a.path, b.path);
    });
    for (int i = 1; i < result.size(); i++) {
      if (result[i - 1].path == result[i].path) {
        error = "Duplicate branch path in data tree merge";
        break;
      }
    }
  }
  if (error.empty()) {
    normalize(result, error);
  }
  params.set_output("Tree"_ustr, write_tree(error.empty() ? std::move(result) : Tree{}));
  status(params, error);
}

static void register_nodes()
{
  struct Definition {
    const char *id, *name, *description;
    void (*declare)(NodeDeclarationBuilder &);
    void (*execute)(GeoNodeExecParams);
  };
  const Definition definitions[] = {
      {"GeometryNodeDataTreeBranch",
       "Data Tree Branch",
       "Append or replace an explicit Bundle branch",
       branch_declare,
       branch_exec},
      {"GeometryNodeDataTreeGetBranch",
       "Get Data Tree Branch",
       "Read Bundle items without flattening empty or missing branches",
       get_declare,
       get_exec},
      {"GeometryNodeDataTreeInfo",
       "Data Tree Info",
       "Inspect numeric path order, explicit empty branches and item counts",
       info_declare,
       info_exec},
      {"GeometryNodeDataTreePaths",
       "Data Tree Paths",
       "Flatten, graft, simplify or shift explicit native Bundle tree paths",
       paths_declare,
       paths_exec},
      {"GeometryNodeDataTreeMatch",
       "Match Data Trees",
       "Match branches and items independently with explicit policies",
       match_declare,
       match_exec},
      {"GeometryNodeDataTreeMerge",
       "Merge Data Trees",
       "Merge branch item lists without guessing payload attribute reductions",
       merge_declare,
       merge_exec},
  };
  static bke::bNodeType types[6];
  int index = 0;
  for (const Definition &definition : definitions) {
    auto *type = &types[index++];
    geo_node_type_base(type, UString(definition.id));
    type->ui_name = definition.name;
    type->ui_description = definition.description;
    type->nclass = NODE_CLASS_CONVERTER;
    type->declare = definition.declare;
    type->geometry_node_execute = definition.execute;
    bke::node_register_type(*type);
  }
}
NOD_REGISTER_NODE(register_nodes)

}  // namespace blender::nodes::node_geo_data_tree_cc
