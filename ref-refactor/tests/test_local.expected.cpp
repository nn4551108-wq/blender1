struct S { int x; };
S g_s;

void local_test() {
  // Candidate: initialized with address, safe usage.
  const S* p = &g_s;
  int v = p->x;

  // Not candidate: reassigned.
  const S* q = &g_s;
  q = &g_s; 
  int v2 = q->x;

  // Not candidate: null check.
  const S* t = &g_s;
  if (t) {
      int v3 = t->x;
  }
}
