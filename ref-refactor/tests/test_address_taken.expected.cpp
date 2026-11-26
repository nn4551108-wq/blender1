struct S { int x; };
void taken(S* p) { int v = p->x; }
void caller() {
  void (*fp)(S*) = &taken;
}
