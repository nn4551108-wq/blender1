struct S { int x; };
template<typename F> void run(F f) { }

void test_lambda_capture_fix(S* p) {
    run([&]() {
        (void)p->x;
    });
    (void)p->x;
}
