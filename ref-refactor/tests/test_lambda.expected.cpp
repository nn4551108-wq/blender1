struct S { int x; };
template<typename F> void run(F f) { }

void lambda_check(const S* p) {
    run([&]() {
        int v = p->x;
    });
    if (p) {}
}
