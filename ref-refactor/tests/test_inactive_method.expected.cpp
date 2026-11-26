struct Item {
  int value;
};

/* "find" appears in inactive code, but not together with "Set". */
struct Set {
  int find(const Item &item) const
  {
    return item.value;
  }
};

/* "lookup" appears in inactive code together with "Lookup". */
struct Lookup {
  int lookup(Item *item)
  {
    return item->value;
  }
};

#if 0
int other(Container &container, Item *item)
{
  return container.find(item);
}
#endif

#if 0
int other_lookup(Lookup &lookup, Item item)
{
  return lookup.lookup(item);
}
#endif

int caller()
{
  Item item = {1};
  Set set;
  Lookup lookup;
  return set.find(item) + lookup.lookup(&item);
}
