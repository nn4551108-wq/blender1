struct S { int x; };
void taken(const S& p) { int v = p.x; }
void caller() {
  void (*fp)(const S&) = &taken;
}
