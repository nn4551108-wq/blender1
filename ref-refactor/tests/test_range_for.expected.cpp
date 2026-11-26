struct S { int x; };
struct Iterator {
    S* operator*();
    bool operator!=(const Iterator&);
    Iterator& operator++();
};
struct Range {
    Iterator begin();
    Iterator end();
};

Range get_range();

void test() {
    for (const S* p : get_range()) {
        int v = p->x;
    }
}
