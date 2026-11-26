struct S {
  S* next;
};

void conditional_param(bool cond, S* p) {
  if (cond && p->next) {
    return;
  }
}

void conditional_param_ternary(bool cond, S* p) {
  S* x = (cond && p->next) ? p->next : p;
}

void conditional_param_guarded(bool cond, S* p) {
  S* x = (cond && p && p->next) ? p->next : p;
}