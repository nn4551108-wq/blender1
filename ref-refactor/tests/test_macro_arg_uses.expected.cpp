/* Edits in macro arguments change every use of the argument in the expansion. */
#include <cstring>

struct Item {
  int flag = 0;
};

static bool visible(const Item *item)
{
  return item->flag != 0;
}

static void clear(Item *item)
{
  item->flag = 0;
}

/* Argument used more than once. */
#define ITEM_SELECTED(item) (visible(item) && ((item)->flag & 2))
#define ITEM_CLEAR_SAFE(item) \
  do { \
    if (item != nullptr) { \
      clear(item); \
      memset(item, 0, sizeof(*(item))); \
    } \
  } while (0)

/* Argument used once, can be edited. */
#define ITEM_VISIBLE(item) visible(item)

/* Argument pasted into names. */
#define VISIT_DEF(type) \
  virtual void visit##type(type &) {} \
  virtual void visit##type##After(type &) {}

struct Visitor {
  VISIT_DEF(Item)
  virtual ~Visitor() = default;
};

int test(const Item &item, Item *other)
{
  ITEM_CLEAR_SAFE(other);
  return ITEM_SELECTED(&item) + ITEM_VISIBLE(&item);
}
