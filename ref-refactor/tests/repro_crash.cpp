struct S { int x; };
S g_s;
void test() {
    S * const p = &g_s;
    int v = p->x;
}
