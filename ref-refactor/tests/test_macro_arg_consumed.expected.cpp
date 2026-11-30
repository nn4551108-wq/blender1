/* Macro arguments consumed by other macros or stringized are not code. */
#include <cassert>

struct Node {
  int type;
  Node *next;
};

#define VA_COUNT_(_1, _2, _3, _4, N, ...) N
#define VA_COUNT(...) VA_COUNT_(__VA_ARGS__, 4, 3, 2, 1)
#define GLUE_(a, b) a##b
#define GLUE(a, b) GLUE_(a, b)
#define ELEM_3(v, a, b) ((v) == (a) || (v) == (b))
#define ELEM_4(v, a, b, c) ((v) == (a) || (v) == (b) || (v) == (c))
#define ELEM(...) GLUE(ELEM_, VA_COUNT(__VA_ARGS__))(__VA_ARGS__)

#define MY_ASSERT(a) ((a) ? (void)0 : (void)#a)

/* The type is used in the declaration and in casts. */
#define FOREACH(type, var, first) for (type var = (type)(first); var; var = (type)(var->next))

bool is_shader(const Node &node)
{
  MY_ASSERT(node.type >= 0);
  return ELEM(node.type, 1, 2, 3);
}

int count(Node *first)
{
  int n = 0;
  FOREACH (Node *, node, first) {
    n += node->type;
  }
  return n;
}

void test(Node &node)
{
  is_shader(node);
  count(&node);
}
