struct S { int x; };

// Refactoring to S& p = nullptr will FAIL to compile.
// Tool should ideally skip this or we should know it breaks.
void test_default_ptr(S *p = nullptr) {
  if (p) {
    p->x = 1;
  }
  else {
    // Unconditional dereference here to force candidate status if tool is aggressive
    p->x = 2; 
  }
}

void test_default_ptr_deref(S *p = nullptr) {
  p->x = 1; // Unconditional dereference
}
