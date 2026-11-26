struct Node {
  int id;
};

/* Const lambda parameters let callers of the lambda be const too. */
int order(const Node *a, const Node *b)
{
  auto key = [&](const Node *node) -> int { return node->id; };
  auto compare = [&](const Node *x, const Node *y) { return key(x) > key(y); };
  return compare(a, b);
}

/* Mutating lambda parameter blocks its callers. */
void touch(Node *a)
{
  auto bump = [](Node *node) { node->id++; };
  bump(a);
}
