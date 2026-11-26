struct S { int x; };

#define ACCESS(p) ((p)->x)
#define ACCESS_PTR(p) ((p)->x)

// Candidate: p is dereferenced via macro.
int macro_param(const S* p) {
  return ACCESS(p);
}

// Candidate: refactored to &p in macro usage if macro expects pointer.
// Wait, if macro does `->`, it expects pointer. 
// If `p` becomes ref, `p->x` fails. Tool should change to `p.x` if possible, or `(&p)->x`.
// In ACCESS(p), `(p)->x` -> `(ref)->x` invalid. Tool should generate `(&ref)->x` by passing `&p` to macro?
// Or if the tool can replace `->` inside macro expansion? No.
// So tool should replace usage `ACCESS(p)` with `ACCESS(&p)`?
// No, tool replaces `p` with `&p` in the argument list?
// `VisitDeclRefExpr` logic handles this.

int macro_test() {
    S s;
    const S* p = &s;
    return ACCESS(p);
}
