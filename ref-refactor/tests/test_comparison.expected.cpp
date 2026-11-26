struct S {
  int x;
  S* next;
};

int comparison_param(const S& p, const S* other) {
  int v = p.x; // Dereference
  if (&p == other) {
    return 1;
  }
  if (&p != other) {
    return 2;
  }
  return 0;
}

int condition_param(const S* p) {
  int v = p->x;
  if (p) {
    return 1;
  }
  return 0;
}
