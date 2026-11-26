
struct S {
  void method(int *x);
};

void S::method(int *x) {
  *x = 1;
}

void caller(S &s) {
  int a = 0;
  s.method(&a);
}
