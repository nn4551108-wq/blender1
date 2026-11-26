struct S { int x; };

// Tool might refactor this because of p->x, but sizeof(p) changes meaning!
int test_sizeof_and_deref(const S *p) {
  int size = sizeof(p);
  return p->x + size;
}

// Tool might refactor this because of p->x, but delete &p is usually wrong!
void test_delete_and_deref(S *p) {
  p->x = 1;
  delete p;
}
