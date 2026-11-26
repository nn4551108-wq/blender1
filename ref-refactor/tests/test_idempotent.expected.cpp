struct S { int x; };
S g_s;

S& get_global() {
  return g_s;
}

void user() {
  // Already refactored: S& p = get_global();
  // If tool runs again, it should NOT add & to get_global() here.
  const S& p = get_global();
  int v = p.x;
  
  // Already refactored: int v2 = get_global().x;
  int v2 = get_global().x;
}
