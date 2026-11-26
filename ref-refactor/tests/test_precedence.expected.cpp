struct S { int x; };
void take_ref(const S& s) { s.x; }

void test_precedence(const S* p) {
    take_ref(*(p + 1));
}

void test_ternary(bool cond, const S* p1, const S* p2) {
    take_ref(*(cond ? p1 : p2));
}