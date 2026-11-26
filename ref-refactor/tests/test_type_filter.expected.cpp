struct Foo {};
struct Bar {};

void test_filter(const Foo &f, Bar *b, int *i) {
  f;
  *b;
  *i;
}

void test_const_filter(const Foo &cf, const Bar *cb) {
  cf;
  *cb;
}
