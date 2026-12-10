/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/* Versioned exact-curve properties. Do not change the permissive global IDProperty JSON adapter:
 * history and disk geometry require bounded, lossless, all-or-nothing reads. */

static int property_type(const DictionaryValue &dict, const bool legacy, const char *key)
{
  if (!legacy) {
    const auto value = dict.lookup_int(key);
    return value && *value >= 0 && *value <= CHAR_MAX ? int(*value) : -1;
  }
  const auto type = dict.lookup_str(key);
  if (type) {
    for (const auto [name, code] : {std::pair{"IDP_STRING", IDP_STRING},
                                    {"IDP_BOOL", IDP_BOOLEAN},
                                    {"IDP_INT", IDP_INT},
                                    {"IDP_FLOAT", IDP_FLOAT},
                                    {"IDP_DOUBLE", IDP_DOUBLE},
                                    {"IDP_GROUP", IDP_GROUP},
                                    {"IDP_ARRAY", IDP_ARRAY}})
    {
      if (*type == name) {
        return code;
      }
    }
  }
  return -1;
}

static void property_ui_fields(Codec &a, IDProperty &property)
{
  IDPropertyUIData &base = *property.ui_data;
  a.text("description", base.description);
  a.field("rna_subtype", base.rna_subtype);
#define U(member) a.field(#member, ui.member)
#define DEFAULT_ARRAY() \
  U(default_array_len); \
  a.array("default_array", ui.default_array, ui.default_array_len)
  switch (IDP_ui_data_type(&property)) {
    case IDP_UI_DATA_TYPE_INT: {
      auto &ui = reinterpret_cast<IDPropertyUIDataInt &>(base);
      U(min);
      U(max);
      U(soft_min);
      U(soft_max);
      U(step);
      U(default_value);
      DEFAULT_ARRAY();
      U(enum_items_num);
      if (ui.enum_items_num < 0 || !a.consume(ui.enum_items_num)) {
        a.valid = false;
        return;
      }
      std::shared_ptr<ArrayValue> output;
      const ArrayValue *input = nullptr;
      if (a.output) {
        output = a.output->append_array("enum_items");
      }
      else {
        input = a.input->lookup_array("enum_items");
        if (!input || input->elements().size() != ui.enum_items_num) {
          a.valid = false;
          return;
        }
        ui.enum_items = MEM_new_array<IDPropertyUIDataEnumItem>(ui.enum_items_num, __func__);
      }
      for (const int i : IndexRange(ui.enum_items_num)) {
        Codec item = a;
        std::shared_ptr<DictionaryValue> dict;
        if (output) {
          dict = std::make_shared<DictionaryValue>();
          output->append(dict);
          item.output = dict.get();
        }
        else {
          item.input = input->elements()[i]->as_dictionary_value();
          if (!item.input) {
            a.valid = false;
            return;
          }
        }
        auto &value = ui.enum_items[i];
        item.text("identifier", value.identifier);
        item.text("name", value.name);
        item.text("description", value.description);
        item.field("value", value.value);
        item.field("icon", value.icon);
        a.valid &= item.valid;
        a.remaining = item.remaining;
      }
      if (!a.output && a.valid &&
          !IDP_EnumItemsValidate(ui.enum_items, ui.enum_items_num, nullptr))
      {
        a.valid = false;
      }
      break;
    }
    case IDP_UI_DATA_TYPE_BOOLEAN: {
      auto &ui = reinterpret_cast<IDPropertyUIDataBool &>(base);
      U(default_value);
      DEFAULT_ARRAY();
      break;
    }
    case IDP_UI_DATA_TYPE_FLOAT: {
      auto &ui = reinterpret_cast<IDPropertyUIDataFloat &>(base);
      U(min);
      U(max);
      U(soft_min);
      U(soft_max);
      U(step);
      U(precision);
      U(default_value);
      DEFAULT_ARRAY();
      break;
    }
    case IDP_UI_DATA_TYPE_STRING: {
      auto &ui = reinterpret_cast<IDPropertyUIDataString &>(base);
      a.text("default_value", ui.default_value);
      break;
    }
    case IDP_UI_DATA_TYPE_ID: {
      auto &ui = reinterpret_cast<IDPropertyUIDataID &>(base);
      U(id_type);
      a.valid &= ui.id_type == 0 || BKE_idtype_idcode_is_valid(ui.id_type);
      break;
    }
    default:
      a.valid = false;
  }
#undef DEFAULT_ARRAY
#undef U
}

static std::shared_ptr<Value> write_property(Codec &a,
                                             const IDProperty &property,
                                             const int depth = 0)
{
  auto dict = std::make_shared<DictionaryValue>();
  if (depth > 32 || !a.consume(1)) {
    a.valid = false;
    return dict;
  }
  dict->append_str("name", property.name);
  dict->append_int("type", property.type);
  dict->append_int("subtype", property.subtype);
  dict->append_int("flags", property.flag);
  switch (property.type) {
    case IDP_STRING: {
      const int length = property.len - (property.subtype == IDP_STRING_SUB_UTF8);
      if (!a.consume(length)) {
        break;
      }
      const char *str = IDP_string_get(&property);
      if (property.subtype == IDP_STRING_SUB_BYTE) {
        static constexpr char hex[] = "0123456789abcdef";
        std::string bytes;
        bytes.reserve(size_t(length) * 2);
        for (const int i : IndexRange(length)) {
          bytes += hex[uint8_t(str[i]) >> 4];
          bytes += hex[uint8_t(str[i]) & 15];
        }
        dict->append_str("value", bytes);
      }
      else {
        dict->append_str("value", StringRef(str, length));
      }
      break;
    }
    case IDP_INT:
      dict->append_int("value", IDP_int_get(&property));
      break;
    case IDP_BOOLEAN:
      dict->append_bool("value", IDP_bool_get(&property));
      break;
    case IDP_FLOAT:
    case IDP_DOUBLE: {
      const double value = property.type == IDP_FLOAT ? IDP_float_get(&property) :
                                                        IDP_double_get(&property);
      a.valid &= std::isfinite(value);
      dict->append_double("value", value);
      break;
    }
    case IDP_ID:
      dict->append("value", a.write_id(IDP_ID_get(&property)));
      break;
    case IDP_GROUP:
    case IDP_ARRAY:
    case IDP_IDPARRAY: {
      auto values = dict->append_array("value");
      if (property.type == IDP_GROUP) {
        for (const IDProperty &child : property.data.group) {
          /* Only omit these two top-level recursive payloads. */
          if (depth == 0 && ELEM(StringRef(child.name), base_property, bake_property)) {
            continue;
          }
          values->append(write_property(a, child, depth + 1));
        }
      }
      else if (a.consume(property.len)) {
        for (const int i : IndexRange(property.len)) {
          if (property.type == IDP_IDPARRAY) {
            values->append(write_property(a, IDP_property_array_get(&property)[i], depth + 1));
          }
          else {
            switch (property.subtype) {
              case IDP_INT:
                values->append(a.write(IDP_array_int_get(&property)[i]));
                break;
              case IDP_FLOAT:
                values->append(a.write(IDP_array_float_get(&property)[i]));
                break;
              case IDP_DOUBLE:
                values->append(a.write(IDP_array_double_get(&property)[i]));
                break;
              case IDP_BOOLEAN:
                values->append(a.write(IDP_array_bool_get(&property)[i]));
                break;
              case IDP_GROUP:
                values->append(write_property(
                    a, *static_cast<IDProperty **>(property.data.pointer)[i], depth + 1));
                break;
              default:
                a.valid = false;
            }
          }
        }
      }
      break;
    }
    default:
      a.valid = false;
  }
  if (property.ui_data) {
    auto ui = dict->append_dict("ui");
    Codec codec = a;
    codec.output = ui.get();
    property_ui_fields(codec, const_cast<IDProperty &>(property));
    a.valid &= codec.valid;
    a.remaining = codec.remaining;
  }
  else {
    dict->append("ui", std::make_shared<NullValue>());
  }
  return dict;
}

static IDProperty *read_property(Codec &a,
                                 const Value &data,
                                 const bool legacy,
                                 const int depth = 0)
{
  const DictionaryValue *dict = data.as_dictionary_value();
  if (!dict || depth > 32 || !a.consume(1)) {
    a.valid = false;
    return nullptr;
  }
  const auto name = dict->lookup_str("name");
  const auto *value = dict->lookup("value");
  const int type = property_type(*dict, legacy, "type");
  const auto flags = legacy ? std::optional<int64_t>(0) : dict->lookup_int("flags");
  const int subtype = legacy ? (type == IDP_ARRAY ? property_type(*dict, true, "subtype") : 0) :
                               property_type(*dict, false, "subtype");
  if (!name || name->size() >= MAX_IDPROP_NAME || name->find('\0') != StringRef::not_found ||
      !value || !flags || *flags < 0 || *flags > SHRT_MAX || subtype < 0 || subtype > CHAR_MAX ||
      !ELEM(type,
            IDP_STRING,
            IDP_INT,
            IDP_FLOAT,
            IDP_DOUBLE,
            IDP_BOOLEAN,
            IDP_ID,
            IDP_GROUP,
            IDP_ARRAY,
            IDP_IDPARRAY) ||
      (!ELEM(type, IDP_STRING, IDP_ARRAY) && subtype != 0))
  {
    a.valid = false;
    return nullptr;
  }
  IDPropertyTemplate init{};
  IDProperty *property = nullptr;
  if (type == IDP_STRING) {
    const auto str = dict->lookup_str("value");
    if (!str || !ELEM(subtype, IDP_STRING_SUB_UTF8, IDP_STRING_SUB_BYTE) ||
        !a.consume(str->size()))
    {
      a.valid = false;
      return nullptr;
    }
    std::string bytes;
    if (subtype == IDP_STRING_SUB_BYTE) {
      if (str->size() % 2) {
        a.valid = false;
        return nullptr;
      }
      auto digit = [](char c) -> int {
        return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
      };
      for (int64_t i = 0; i < str->size(); i += 2) {
        const int hi = digit((*str)[i]), lo = digit((*str)[i + 1]);
        if (hi < 0 || lo < 0) {
          a.valid = false;
          return nullptr;
        }
        bytes += char(hi * 16 + lo);
      }
    }
    else {
      if (str->find('\0') != StringRef::not_found) {
        a.valid = false;
        return nullptr;
      }
      bytes = *str;
    }
    init.string = {
        bytes.c_str(), int(bytes.size()) + (subtype == IDP_STRING_SUB_UTF8), char(subtype)};
    property = IDP_New(IDP_STRING, &init, *name);
  }
  else if (ELEM(type, IDP_GROUP, IDP_ARRAY, IDP_IDPARRAY)) {
    const ArrayValue *array = (*value)->as_array_value();
    if (!array || !a.consume(array->elements().size()) ||
        (type == IDP_ARRAY &&
         !ELEM(subtype, IDP_INT, IDP_FLOAT, IDP_DOUBLE, IDP_BOOLEAN, IDP_GROUP)))
    {
      a.valid = false;
      return nullptr;
    }
    init.array = {type == IDP_ARRAY && subtype == IDP_GROUP ? 0 : int(array->elements().size()),
                  char(subtype)};
    property = type == IDP_IDPARRAY ? IDP_NewIDPArray(*name) : IDP_New(char(type), &init, *name);
    if (type == IDP_IDPARRAY) {
      IDP_ResizeIDPArray(property, init.array.len);
    }
    else if (type == IDP_ARRAY && subtype == IDP_GROUP) {
      IDP_ResizeArray(property, int(array->elements().size()));
    }
    for (const int i : array->elements().index_range()) {
      if (!a.valid) {
        break;
      }
      const Value &item = *array->elements()[i];
      if (type == IDP_ARRAY && subtype != IDP_GROUP) {
        switch (subtype) {
          case IDP_INT:
            a.read(item, IDP_array_int_get(property)[i]);
            break;
          case IDP_FLOAT:
            a.read(item, IDP_array_float_get(property)[i]);
            break;
          case IDP_DOUBLE:
            a.read(item, IDP_array_double_get(property)[i]);
            break;
          case IDP_BOOLEAN: {
            int8_t v = 0;
            a.read(item, v);
            a.valid &= ELEM(v, 0, 1);
            IDP_array_bool_get(property)[i] = v;
            break;
          }
        }
      }
      else {
        IDProperty *child = read_property(a, item, legacy, depth + 1);
        if (!child) {
          break;
        }
        if (type == IDP_GROUP) {
          if (!IDP_AddToGroup(property, child)) {
            IDP_FreeProperty_ex(child, false);
            a.valid = false;
          }
        }
        else if (type == IDP_IDPARRAY) {
          IDP_SetIndexArray(property, i, child);
          MEM_delete(child);
        }
        else {
          a.valid &= child->type == IDP_GROUP;
          IDP_FreeProperty_ex(static_cast<IDProperty **>(property->data.pointer)[i], false);
          static_cast<IDProperty **>(property->data.pointer)[i] = child;
        }
      }
    }
  }
  else {
    switch (type) {
      case IDP_INT:
        a.read(**value, init.i);
        break;
      case IDP_FLOAT:
        a.read(**value, init.f);
        break;
      case IDP_DOUBLE:
        a.read(**value, init.d);
        break;
      case IDP_BOOLEAN: {
        const BooleanValue *boolean = (*value)->as_boolean_value();
        a.valid &= boolean != nullptr;
        init.i = boolean ? boolean->value() : 0;
        break;
      }
      case IDP_ID:
        /* No-Main geometry holds weak references and never changes Main ID user counts. */
        break;
    }
    property = IDP_New(char(type), &init, *name);
    if (type == IDP_ID) {
      property->data.pointer = a.read_id(**value);
    }
  }
  if (property && a.valid && !legacy) {
    const auto *ui = dict->lookup("ui");
    if (!ui) {
      a.valid = false;
    }
    else if ((*ui)->type() != eValueType::Null) {
      const auto *ui_dict = (*ui)->as_dictionary_value();
      if (!ui_dict || !IDP_ui_data_supported(property)) {
        a.valid = false;
      }
      else {
        IDP_ui_data_ensure(property);
        Codec codec = a;
        codec.input = ui_dict;
        property_ui_fields(codec, *property);
        a.valid &= codec.valid;
        a.remaining = codec.remaining;
      }
    }
  }
  if (!a.valid || !property) {
    if (property) {
      IDP_FreeProperty_ex(property, false);
    }
    a.valid = false;
    return nullptr;
  }
  property->flag = eIDPropertyFlag(*flags);
  return property;
}
