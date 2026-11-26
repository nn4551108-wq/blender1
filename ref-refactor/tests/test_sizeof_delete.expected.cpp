struct S { int x; };

// Should NOT be refactored: sizeof behavior changes.
int test_sizeof(const S *p) {
  return sizeof(p);
}

// Should NOT be refactored: delete implies ownership.
void test_delete(const S *p) {
  delete p;
}

// Should NOT be refactored: Pointer comparison to literal.
bool test_cmp_null(const S *p) {
  return p == 0;
}
