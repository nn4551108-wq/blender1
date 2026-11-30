/* Macro arguments expanded more than once can be edited when every expansion
 * needs the same edit. */
#include <cstdlib>

struct Node {
  int type;
  void *storage;
};

#define ELEM3(v, a, b, c) ((v) == (a) || (v) == (b) || (v) == (c))
#define SAFE_FREE(v) \
  if (v) { \
    free(v); \
    v = nullptr; \
  } \
  ((void)0)

static void set_type(Node *node, int type)
{
  node->type = type;
}

/* Passed to a function once and used as a value once: different edits. */
#define SET_AND_GET(node, t) (set_type(node, t), (node))

bool is_shader(const Node &node)
{
  return ELEM3(node.type, 1, 2, 3);
}

void free_storage(Node &node)
{
  SAFE_FREE(node.storage);
}

Node &set_and_get(Node *node)
{
  return *SET_AND_GET(node, 1);
}

void test(Node &node)
{
  is_shader(node);
  free_storage(node);
  set_and_get(&node);
}
