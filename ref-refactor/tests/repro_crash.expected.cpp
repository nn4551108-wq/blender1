struct S { int x; };
S g_s;
void test() {
    const S * const p = &g_s;
    int v = p->x;
}
