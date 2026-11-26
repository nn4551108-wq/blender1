void read_only(int *p) {
    int x = *p;
    p = nullptr;
}

void write_ptr(int *p) {
    *p = 10;
    p = nullptr;
}

void inc_ptr(int *p) {
    p++;
    int x = *p;
}

void read_ref(int &r) {
    int x = r;
}

void write_ref(int &r) {
    r = 10;
}

void take_const(const int *p);
void take_non_const(int *p);

void call_const(int *p) {
    take_const(p);
}

void call_non_const(int *p) {
    take_non_const(p);
}

void local_var() {
    int x = 10;
    int *p = &x;
    int y = *p;
    p = nullptr;
}

struct Foo {
    void const_method() const;
    void non_const_method();
    int x;
};

void call_method(Foo *f) {
    f->const_method();
    f = nullptr;
}

void call_non_const_method(Foo *f) {
    f->non_const_method();
    f = nullptr;
}

void member_access(Foo *f) {
    int x = f->x;
    f = nullptr;
}

void member_write(Foo *f) {

    f->x = 10;

    f = nullptr;

}



void lambda_test() {

    auto l = [](int *p) {

        int x = *p;

    };

    int val = 0;

    l(&val);



    int *p_cap = &val;

    auto l_cap = [p_cap]() {

        int y = *p_cap;

    };

    p_cap = nullptr;

}
