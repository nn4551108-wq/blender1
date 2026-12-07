/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/* TEMPORARY: dump all RNA definitions to compare before and after refactoring, see
 * `tools/utils_maintenance/rna_dump/dump.sh`. Function pointers are written as offsets from the
 * executable base, to be symbolized with `nm`. */

#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include "BLI_listbase_iterator.hh"

#include "RNA_types.hh"

#include "rna_internal_types.hh"

namespace blender {

static uintptr_t dump_base = 0;

static void dump_fn(FILE *f, const char *name, const void *fn)
{
  if (fn == nullptr) {
    return;
  }
  fprintf(f, " %s=@%lx", name, (unsigned long)(uintptr_t(fn) - dump_base));
}

#define FN(name, fn) dump_fn(f, name, reinterpret_cast<const void *>(fn))

static const char *s(const char *str)
{
  return str ? str : "(null)";
}

static void dump_enum_items(FILE *f, const EnumPropertyItem *item, int totitem)
{
  if (item == nullptr) {
    return;
  }
  for (int i = 0; item[i].identifier || (totitem && i < totitem); i++) {
    fprintf(f,
            "      item %d '%s' icon=%d '%s' '%s'\n",
            item[i].value,
            s(item[i].identifier),
            item[i].icon,
            s(item[i].name),
            s(item[i].description));
    if (item[i].identifier == nullptr && item[i].name == nullptr) {
      break;
    }
  }
}

static void dump_property(FILE *f, PropertyRNA *prop)
{
  fprintf(f,
          "    prop '%s' type=%d subtype=%d flag=%llx override=%x param=%x intern=%x tags=%d "
          "path_template=%d icon=%d noteflag=%x arraydim=%u arraylen=%u,%u,%u totarray=%u "
          "rawoffset=%d rawtype=%d\n",
          prop->identifier.c_str(),
          int(prop->type),
          int(prop->subtype),
          (unsigned long long)prop->flag,
          unsigned(prop->flag_override),
          unsigned(prop->flag_parameter),
          unsigned(prop->flag_internal),
          int(prop->tags),
          int(prop->path_template_type),
          prop->icon,
          unsigned(prop->noteflag),
          prop->arraydimension,
          prop->arraylength[0],
          prop->arraylength[1],
          prop->arraylength[2],
          prop->totarraylength,
          prop->rawoffset,
          int(prop->rawtype));
  fprintf(f,
          "      name='%s' desc='%s' ctx='%s' srna=%s\n",
          s(prop->name),
          s(prop->description),
          s(prop->translation_context),
          prop->srna ? prop->srna->identifier.c_str() : "-");
  if (prop->deprecated) {
    fprintf(f,
            "      deprecated '%s' %d %d\n",
            s(prop->deprecated->note),
            int(prop->deprecated->version),
            int(prop->deprecated->removal_version));
  }
  fprintf(f, "      fn");
  FN("getlength", prop->getlength);
  FN("update", prop->update);
  FN("editable", prop->editable);
  FN("itemeditable", prop->itemeditable);
  FN("ui_name", prop->ui_name_func);
  FN("ui_desc", prop->ui_description_func);
  FN("odiff", prop->override_diff);
  FN("ostore", prop->override_store);
  FN("oapply", prop->override_apply);

  switch (prop->type) {
    case PROP_BOOLEAN: {
      BoolPropertyRNA *p = reinterpret_cast<BoolPropertyRNA *>(prop);
      FN("get", p->get);
      FN("set", p->set);
      FN("getarray", p->getarray);
      FN("setarray", p->setarray);
      FN("get_ex", p->get_ex);
      FN("set_ex", p->set_ex);
      FN("getarray_ex", p->getarray_ex);
      FN("setarray_ex", p->setarray_ex);
      FN("get_t", p->get_transform);
      FN("set_t", p->set_transform);
      FN("getarray_t", p->getarray_transform);
      FN("setarray_t", p->setarray_transform);
      FN("get_default", p->get_default);
      FN("get_default_array", p->get_default_array);
      fprintf(f, "\n      default=%d", int(p->defaultvalue));
      if (p->defaultarray) {
        fprintf(f, " array=");
        for (uint i = 0; i < prop->totarraylength; i++) {
          fprintf(f, "%d,", int(p->defaultarray[i]));
        }
      }
      break;
    }
    case PROP_INT: {
      IntPropertyRNA *p = reinterpret_cast<IntPropertyRNA *>(prop);
      FN("get", p->get);
      FN("set", p->set);
      FN("getarray", p->getarray);
      FN("setarray", p->setarray);
      FN("range", p->range);
      FN("get_ex", p->get_ex);
      FN("set_ex", p->set_ex);
      FN("getarray_ex", p->getarray_ex);
      FN("setarray_ex", p->setarray_ex);
      FN("range_ex", p->range_ex);
      FN("get_t", p->get_transform);
      FN("set_t", p->set_transform);
      FN("getarray_t", p->getarray_transform);
      FN("setarray_t", p->setarray_transform);
      FN("get_default", p->get_default);
      FN("get_default_array", p->get_default_array);
      fprintf(f,
              "\n      scale=%d soft=%d,%d hard=%d,%d step=%d default=%d",
              int(p->ui_scale_type),
              p->softmin,
              p->softmax,
              p->hardmin,
              p->hardmax,
              p->step,
              p->defaultvalue);
      if (p->defaultarray) {
        fprintf(f, " array=");
        for (uint i = 0; i < prop->totarraylength; i++) {
          fprintf(f, "%d,", p->defaultarray[i]);
        }
      }
      break;
    }
    case PROP_FLOAT: {
      FloatPropertyRNA *p = reinterpret_cast<FloatPropertyRNA *>(prop);
      FN("get", p->get);
      FN("set", p->set);
      FN("getarray", p->getarray);
      FN("setarray", p->setarray);
      FN("range", p->range);
      FN("precision", p->precision_fn);
      FN("get_ex", p->get_ex);
      FN("set_ex", p->set_ex);
      FN("getarray_ex", p->getarray_ex);
      FN("setarray_ex", p->setarray_ex);
      FN("range_ex", p->range_ex);
      FN("get_t", p->get_transform);
      FN("set_t", p->set_transform);
      FN("getarray_t", p->getarray_transform);
      FN("setarray_t", p->setarray_transform);
      FN("get_default", p->get_default);
      FN("get_default_array", p->get_default_array);
      fprintf(f,
              "\n      scale=%d soft=%a,%a hard=%a,%a step=%a prec=%d default=%a",
              int(p->ui_scale_type),
              p->softmin,
              p->softmax,
              p->hardmin,
              p->hardmax,
              p->step,
              p->precision,
              p->defaultvalue);
      if (p->defaultarray) {
        fprintf(f, " array=");
        for (uint i = 0; i < prop->totarraylength; i++) {
          fprintf(f, "%a,", p->defaultarray[i]);
        }
      }
      break;
    }
    case PROP_STRING: {
      StringPropertyRNA *p = reinterpret_cast<StringPropertyRNA *>(prop);
      FN("get", p->get);
      FN("length", p->length);
      FN("set", p->set);
      FN("get_ex", p->get_ex);
      FN("length_ex", p->length_ex);
      FN("set_ex", p->set_ex);
      FN("get_t", p->get_transform);
      FN("set_t", p->set_transform);
      FN("get_default", p->get_default);
      FN("search", p->search);
      FN("path_filter", p->path_filter);
      fprintf(f,
              "\n      search_flag=%d maxlength=%d default='%s'",
              int(p->search_flag),
              p->maxlength,
              s(p->defaultvalue));
      break;
    }
    case PROP_ENUM: {
      EnumPropertyRNA *p = reinterpret_cast<EnumPropertyRNA *>(prop);
      FN("get", p->get);
      FN("set", p->set);
      FN("item_fn", p->item_fn);
      FN("get_ex", p->get_ex);
      FN("set_ex", p->set_ex);
      FN("get_t", p->get_transform);
      FN("set_t", p->set_transform);
      FN("get_default", p->get_default);
      fprintf(f,
              "\n      totitem=%d default=%d native='%s'\n",
              p->totitem,
              p->defaultvalue,
              s(p->native_enum_type));
      dump_enum_items(f, p->item, p->totitem);
      break;
    }
    case PROP_POINTER: {
      PointerPropertyRNA *p = reinterpret_cast<PointerPropertyRNA *>(prop);
      FN("get", p->get);
      FN("set", p->set);
      FN("type_fn", p->type_fn);
      FN("poll", p->poll);
      fprintf(f,
              "\n      type=%s default_uid=%u",
              p->pointer_type ? p->pointer_type->identifier.c_str() : "-",
              p->id_default_session_uid);
      break;
    }
    case PROP_COLLECTION: {
      CollectionPropertyRNA *p = reinterpret_cast<CollectionPropertyRNA *>(prop);
      FN("begin", p->begin);
      FN("next", p->next);
      FN("end", p->end);
      FN("get", p->get);
      FN("length", p->length);
      FN("lookupint", p->lookupint);
      FN("lookupstring", p->lookupstring);
      FN("assignint", p->assignint);
      fprintf(f, "\n      type=%s", p->item_type ? p->item_type->identifier.c_str() : "-");
      break;
    }
  }
  fprintf(f, "\n");
}

static void dump_to(BlenderRNA *brna, const char *filepath, const char *mode);

void RNA_debug_dump(BlenderRNA *brna)
{
  const char *filepath = getenv("BLENDER_RNA_DUMP");
  if (filepath == nullptr) {
    return;
  }
  dump_to(brna, filepath, "w");
}

void RNA_debug_dump_exit(BlenderRNA *brna)
{
  const char *filepath = getenv("BLENDER_RNA_DUMP_EXIT");
  if (filepath == nullptr) {
    return;
  }
  dump_to(brna, filepath, "w");
}

void RNA_debug_dump_generated(BlenderRNA *brna)
{
  const char *filepath = getenv("BLENDER_RNA_DUMP_GEN");
  if (filepath == nullptr) {
    return;
  }
  dump_to(brna, filepath, "a");
}

static void dump_to(BlenderRNA *brna, const char *filepath, const char *mode)
{
  /* Executable is not position independent, addresses match `nm` output. */
  dump_base = 0;

  FILE *f = fopen(filepath, mode);
  fprintf(f, "=== generated\n");
  for (StructRNA *srna : brna->structs) {
    fprintf(f,
            "struct '%s' flag=%x icon=%d name='%s' desc='%s' ctx='%s' base=%s nested=%s "
            "nameprop=%s iterprop=%s tags=%s\n",
            srna->identifier.c_str(),
            unsigned(srna->flag),
            srna->icon,
            s(srna->name),
            s(srna->description),
            s(srna->translation_context),
            srna->base ? srna->base->identifier.c_str() : "-",
            srna->nested ? srna->nested->identifier.c_str() : "-",
            srna->nameproperty ? srna->nameproperty->identifier.c_str() : "-",
            srna->iteratorproperty ? srna->iteratorproperty->identifier.c_str() : "-",
            srna->prop_tag_defines ? "(set)" : "(null)");
    fprintf(f, "  fn");
    FN("refine", srna->refine);
    FN("path", srna->path);
    FN("reg", srna->reg);
    FN("unreg", srna->unreg);
    FN("instance", srna->instance);
    FN("idprops", srna->idproperties);
    FN("sys_idprops", srna->system_idproperties);
    fprintf(f, "\n");
    for (PropertyRNA &prop : srna->cont.properties) {
      dump_property(f, &prop);
    }
    for (const FunctionRNA *func : srna->functions) {
      fprintf(f,
              "  func '%s' flag=%x desc='%s' ret=%s",
              func->identifier.c_str(),
              unsigned(func->flag),
              s(func->description),
              func->c_ret ? func->c_ret->identifier.c_str() : "-");
      FN("call", func->call);
      fprintf(f, "\n");
      for (PropertyRNA &prop : func->cont.properties) {
        dump_property(f, &prop);
      }
    }
  }
  fclose(f);
}

}  // namespace blender
