struct Node {
  int value;
  void set(int x)
  {
    value = x;
  }
};

/* Uses inside generic lambdas are dependent, and shared with instantiations. */
void process(Node *table)
{
  auto *dst = table;
  auto kernel = [&](const auto &index) { dst[index].set(1); };
  kernel(0);
}

int read(const Node *node)
{
  auto kernel = [&](const auto &offset) { return node->value + offset; };
  return kernel(1);
}

void caller()
{
  Node node;
  read(&node);
}
