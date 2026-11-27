#include <cstdio>

struct Node {
  Node *child;
};

/* Only passed on to fprintf and to itself, not dereferenced. */
static void print_node(FILE *file, const Node *node)
{
  fprintf(file, "node\n");
  if (node->child) {
    print_node(file, node->child);
  }
}

int main()
{
  FILE *file = fopen("/dev/null", "w");
  if (!file) {
    return 1;
  }
  Node leaf = {nullptr};
  Node root = {&leaf};
  print_node(file, &root);
  fclose(file);
  return 0;
}
