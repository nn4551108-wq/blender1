struct S { int x; };

// Candidate: pointer to const.
int test_ptr_to_const(const S &p) {
  return p.x;
}

// Candidate: const pointer.
int test_const_ptr(const S &const p) {
  return p.x;
}

// Candidate: const pointer to const.
int test_const_ptr_to_const(const S &const p) {
  return p.x;
}
