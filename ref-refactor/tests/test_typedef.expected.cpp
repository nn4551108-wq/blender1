typedef struct S* S_Ptr;
struct S { int x; };

// Not candidate: S_Ptr hides pointer nature.
int typedef_param(S_Ptr p) {
  return p->x;
}
