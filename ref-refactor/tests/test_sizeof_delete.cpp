struct S { int x; };

// Should NOT be refactored: sizeof behavior changes.
int test_sizeof(S *p) {
  return sizeof(p);
}

// Should NOT be refactored: delete implies ownership.
void test_delete(S *p) {
  delete p;
}

// Should NOT be refactored: Pointer comparison to literal.
bool test_cmp_null(S *p) {
  return p == 0;
}
