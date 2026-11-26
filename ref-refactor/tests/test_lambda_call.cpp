struct Node {
  int id;
};

/* Const lambda parameters let callers of the lambda be const too. */
int order(Node *a, Node *b)
{
  auto key = [&](Node *node) -> int { return node->id; };
  auto compare = [&](Node *x, Node *y) { return key(x) > key(y); };
  return compare(a, b);
}

/* Mutating lambda parameter blocks its callers. */
void touch(Node *a)
{
  auto bump = [](Node *node) { node->id++; };
  bump(a);
}
