/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** Original serialized descriptors paired with native ID links. Blender remaps the links on
 * rename, duplication, library remapping, deletion and undo; a replacement with the old name
 * must never silently become the historical input. Included by editcurve_skin.cc. */
static constexpr StringRefNull history_base_ids_property = ".sheet_history_base_ids";

static void history_base_id_add(IDProperty &references, ID &id)
{
  const bke::bake::BakeDataBlockID key(id);
  for (const IDProperty &entry : listbase_typed<IDProperty>(references.data.group)) {
    const IDProperty *link = IDP_GetPropertyTypeFromGroup(&entry, "id", IDP_ID);
    if (link && IDP_ID_get(link) == &id) {
      return;
    }
  }
  auto entry = bke::idprop::create_group(
      std::to_string(BLI_listbase_count(&references.data.group)));
  IDP_AddToGroup(entry.get(), bke::idprop::create("type", int(key.type)).release());
  IDP_AddToGroup(entry.get(), bke::idprop::create("name", key.id_name).release());
  IDP_AddToGroup(entry.get(), bke::idprop::create("library", key.lib_name).release());
  IDP_AddToGroup(entry.get(), bke::idprop::create("id", &id).release());
  IDP_AddToGroup(&references, entry.release());
}

static ID *history_base_id_resolve(const IDProperty &references,
                                   const bke::bake::BakeDataBlockID &key)
{
  for (const IDProperty &entry : listbase_typed<IDProperty>(references.data.group)) {
    if (entry.type != IDP_GROUP) {
      continue;
    }
    const IDProperty *type = IDP_GetPropertyTypeFromGroup(&entry, "type", IDP_INT);
    const IDProperty *name = IDP_GetPropertyTypeFromGroup(&entry, "name", IDP_STRING);
    const IDProperty *library = IDP_GetPropertyTypeFromGroup(&entry, "library", IDP_STRING);
    const IDProperty *link = IDP_GetPropertyTypeFromGroup(&entry, "id", IDP_ID);
    if (type && name && library && link && IDP_int_get(type) == key.type &&
        IDP_string_get(name) == key.id_name && IDP_string_get(library) == key.lib_name)
    {
      ID *id = IDP_ID_get(link);
      return id && GS(id->name) == key.type ? id : nullptr;
    }
  }
  return nullptr;
}
