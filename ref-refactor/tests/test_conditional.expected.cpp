struct S {
  S* next;
};

void conditional_param(bool cond, const S* p) {
  if (cond && p->next) {
    return;
  }
}

void conditional_param_ternary(bool cond, const S* p) {
  const S* x = (cond && p->next) ? p->next : p;
}

void conditional_param_guarded(bool cond, const S* p) {
  const S* x = (cond && p && p->next) ? p->next : p;
}