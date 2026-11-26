struct S { int x; };
void callee(S* s) { int v = s->x; }

void lambda_call_check(S* p) {
    auto l = [&]() {
        callee(p);
    };
}