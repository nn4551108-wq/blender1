struct S { int x; };

// Candidate: p is unconditionally dereferenced.
int basic_param(const S& p) {
  return p.x;
}

// Not candidate: p is checked for null.
int unsafe_param(const S* p) {
  if (p) return p->x;
  return 0;
}

// Candidate: unconditionally dereferenced before loop.
int loop_param(S& p) {
  p.x++; // Unconditional
  for (int i = 0; i < 10; ++i) {
    p.x++;
  }
  return 0;
}