/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** Dependencies used by both refusal checks and an atomic, leaf-first conversion.
 * An input link is present only for a history edge: shared node groups and saved-base ID links
 * are inspected, but are never rewritten to break a cycle. */
struct ConversionDependency {
  Object *object;
  CurveHistInput *input = nullptr;
};

static Vector<ConversionDependency> conversion_dependencies(Main *bmain, const Object *object)
{
  Vector<ConversionDependency> result;
  auto add_collection = [&](Collection *collection) {
    if (collection) {
      for (const Base &base : BKE_collection_object_cache_instanced_get(collection)) {
        result.append({base.object});
      }
    }
  };
  std::function<void(const IDProperty *, int)> add_properties;
  add_properties = [&](const IDProperty *property, const int depth) {
    if (!property || depth > 64) {
      return;
    }
    if (property->type == IDP_ID) {
      ID *id = IDP_ID_get(property);
      if (id && GS(id->name) == ID_OB) {
        result.append({reinterpret_cast<Object *>(id)});
      }
      if (id && GS(id->name) == ID_GR) {
        add_collection(reinterpret_cast<Collection *>(id));
      }
    }
    else if (property->type == IDP_GROUP) {
      for (const IDProperty &child : property->data.group) {
        add_properties(&child, depth + 1);
      }
    }
    else if (property->type == IDP_IDPARRAY) {
      const IDProperty *items = IDP_property_array_get(property);
      for (int i = 0; i < property->len; i++) {
        add_properties(&items[i], depth + 1);
      }
    }
  };
  for (const HistEntry &entry : body_steps(bmain, object)) {
    for (CurveHistInput &input : entry.step->inputs) {
      if (input.ob && input.ob != object && input.role != ED_HIST_ROLE_SHEET_INSIDE) {
        result.append({input.ob, &input});
      }
    }
  }
  if (object->type == OB_SURF && object->data) {
    const ID *data = static_cast<const ID *>(object->data);
    const IDProperty *refs = data->system_properties ?
                                 IDP_GetPropertyTypeFromGroup(data->system_properties,
                                                              ".sheet_history_base_ids",
                                                              IDP_GROUP) :
                                 nullptr;
    if (refs) {
      for (const IDProperty &entry : listbase_typed<IDProperty>(refs->data.group)) {
        const IDProperty *link = entry.type == IDP_GROUP ?
                                     IDP_GetPropertyTypeFromGroup(&entry, "id", IDP_ID) :
                                     nullptr;
        ID *id = link ? IDP_ID_get(link) : nullptr;
        if (id && GS(id->name) == ID_OB && id != &object->id) {
          result.append({reinterpret_cast<Object *>(id)});
        }
      }
    }
  }
  Set<const bNodeTree *> trees;
  std::function<void(const bNodeTree *)> visit_tree;
  visit_tree = [&](const bNodeTree *tree) {
    if (!tree || !trees.add(tree)) {
      return;
    }
    for (const bNode &node : tree->nodes) {
      if (node.id && GS(node.id->name) == ID_OB) {
        result.append({reinterpret_cast<Object *>(node.id)});
      }
      if (node.id && GS(node.id->name) == ID_NT) {
        visit_tree(reinterpret_cast<const bNodeTree *>(node.id));
      }
      if (node.id && GS(node.id->name) == ID_GR) {
        add_collection(reinterpret_cast<Collection *>(node.id));
      }
      add_properties(node.system_properties, 0);
      for (const bNodeSocket &socket : node.inputs) {
        if (socket.type == SOCK_OBJECT && socket.default_value) {
          if (Object *value = socket.default_value_typed<bNodeSocketValueObject>()->value) {
            result.append({value});
          }
        }
        if (socket.type == SOCK_COLLECTION && socket.default_value) {
          add_collection(socket.default_value_typed<bNodeSocketValueCollection>()->value);
        }
      }
    }
  };
  for (const ModifierData &modifier : object->modifiers) {
    if (modifier.type == eModifierType_Nodes) {
      visit_tree(reinterpret_cast<const NodesModifierData *>(&modifier)->node_group);
      add_properties(modifier.system_properties, 0);
      add_properties(
          reinterpret_cast<const NodesModifierData *>(&modifier)->settings_legacy.properties, 0);
    }
  }
  return result;
}

/** Explicit opt-in contract: freeze the current raw Sheet at the conversion boundary.
 * The snapshot owns independent data and a fixed world transform, with no procedural history,
 * parent, modifier or animation. It is never described as a live upstream result. */
class ConversionDependencyPlan {
  struct FrozenEdge {
    CurveHistInput *input;
    Object *original;
    Object *snapshot;
  };
  bContext *context_;
  Vector<FrozenEdge> frozen_;
  bool kept_ = false;

  Object *freeze(const ConversionDependency &edge, std::string &error)
  {
    Object *source = edge.object;
    if (!edge.input || source->type != OB_SURF || !source->data ||
        !BLI_listbase_is_empty(&source->modifiers))
    {
      error =
          "A cycle can only freeze a raw Sheet history input; node-group, saved-base and "
          "evaluated modifier edges must be resolved explicitly";
      return nullptr;
    }
    Main *bmain = CTX_data_main(context_);
    const std::string name = std::string(source->id.name + 2) + " Frozen Input";
    Object *snapshot = BKE_object_add_only_object(bmain, OB_SURF, name.c_str());
    snapshot->data = BKE_id_copy_ex(bmain,
                                    static_cast<ID *>(source->data),
                                    nullptr,
                                    LIB_ID_COPY_DEFAULT | LIB_ID_COPY_NO_ANIMDATA);
    if (!snapshot->data) {
      BKE_id_delete(bmain, snapshot);
      error = "Could not copy a cycle's boundary geometry";
      return nullptr;
    }
    Curve &curve = *id_cast<Curve *>(snapshot->data);
    for (CurveHistStep &step : listbase_typed<CurveHistStep>(curve.hist_steps).items_mutable()) {
      BLI_remlink(&curve.hist_steps, &step);
      BKE_curve_hist_step_free(&step);
    }
    curve.fillet_owner = 0;
    curve.fillet_ob_a = curve.fillet_ob_b = nullptr;
    for (const char *name :
         {".sheet_history_base_ids", ".sheet_history_base_v1", ".sheet_history_base_owner"})
    {
      if (IDProperty *property = IDP_GetPropertyFromGroup_null(curve.id.system_properties, name)) {
        IDP_FreeFromGroup(curve.id.system_properties, property);
      }
    }
    bke::sheet::remap_objects(
        curve, [&](Object *object) { return object == source ? snapshot : object; });
    BKE_object_apply_mat4(snapshot, source->object_to_world().ptr(), false, false);
    snapshot->visibility_flag |= OB_HIDE_VIEWPORT | OB_HIDE_RENDER;
    BKE_collection_object_add_from(bmain, CTX_data_scene(context_), source, snapshot);
    auto metadata = bke::idprop::create_group("sheet_history_snapshot");
    IDP_AddToGroup(metadata.get(), bke::idprop::create("schema", 1).release());
    IDP_AddToGroup(metadata.get(),
                   bke::idprop::create("source_name", source->id.name + 2).release());
    IDP_AddToGroup(metadata.get(),
                   bke::idprop::create("frame", CTX_data_scene(context_)->r.cfra).release());
    IDP_AddToGroup(metadata.get(),
                   bke::idprop::create("contract",
                                       "Frozen raw geometry before conversion; "
                                       "upstream edits do not propagate")
                       .release());
    IDP_AddToGroup(IDP_EnsureProperties(&snapshot->id), metadata.release());
    DEG_id_tag_update(&snapshot->id, ID_RECALC_TRANSFORM | ID_RECALC_GEOMETRY);
    DEG_id_tag_update(&curve.id, ID_RECALC_GEOMETRY);
    DEG_relations_tag_update(bmain);
    frozen_.append({edge.input, source, snapshot});
    edge.input->ob = snapshot;
    return snapshot;
  }

 public:
  Vector<Object *> order;
  explicit ConversionDependencyPlan(bContext *context) : context_(context) {}

  bool build(Object *target, const bool snapshots, std::string &error)
  {
    Main *bmain = CTX_data_main(context_);
    Set<Object *> active, visited;
    std::function<bool(Object *)> visit;
    visit = [&](Object *object) {
      if (visited.contains(object)) {
        return true;
      }
      if (!active.add(object)) {
        error = "An input depends on this body: converting it would create a dependency cycle";
        return false;
      }
      for (const ConversionDependency &edge : conversion_dependencies(bmain, object)) {
        if (active.contains(edge.object)) {
          if (!snapshots || !freeze(edge, error)) {
            if (error.empty()) {
              error =
                  "An input depends on this body: choose explicit frozen cycle inputs or "
                  "remove the dependency cycle";
            }
            return false;
          }
          continue;
        }
        if (!visit(edge.object)) {
          return false;
        }
      }
      active.remove(object);
      visited.add(object);
      const Vector<HistEntry> steps = body_steps(bmain, object);
      if (!steps.is_empty()) {
        if (object->type != OB_SURF) {
          error = "An upstream construction history is not a Sheet body";
          return false;
        }
        order.append(object);
      }
      return true;
    };
    return visit(target);
  }

  /** Call before finish frees the detached steps, including on every failure path. */
  void restore_history(const Span<Conversion> conversions)
  {
    for (const FrozenEdge &edge : frozen_) {
      edge.input->ob = edge.original;
      for (const Conversion &conversion : conversions) {
        if (!conversion.backup) {
          continue;
        }
        for (CurveHistStep &step : id_cast<Curve *>(conversion.backup->data)->hist_steps) {
          for (CurveHistInput &input : step.inputs) {
            if (input.ob == edge.snapshot) {
              input.ob = edge.original;
            }
          }
        }
      }
    }
  }

  int snapshots_num() const
  {
    return frozen_.size();
  }
  void keep()
  {
    kept_ = true;
  }

  ~ConversionDependencyPlan()
  {
    if (!kept_) {
      Main *bmain = CTX_data_main(context_);
      for (const FrozenEdge &edge : frozen_) {
        Curve *data = id_cast<Curve *>(edge.snapshot->data);
        BKE_id_delete(bmain, edge.snapshot);
        BKE_id_delete(bmain, data);
      }
      if (!frozen_.is_empty()) {
        DEG_relations_tag_update(bmain);
      }
    }
  }
};
