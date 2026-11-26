struct S { int x; };
void callee(const S& s) { int v = s.x; }

void lambda_call_check(const S* p) {
    auto l = [&]() {
        callee(*p);
    };
}