struct S { int x; };

int redundant_ops(const S& s) {
  // If tool runs again, it should NOT change these.
  const S& p = s;
  return p.x;
}

int redundant_ptr(const S& s) {
  // *&s should be simplified to s if s becomes ref? 
  // No, the tool doesn't do that yet.
  // But it should NOT add more.
  return s.x;
}
