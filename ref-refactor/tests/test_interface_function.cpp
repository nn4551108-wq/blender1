
void foo(int *x);

void foo(int *x) {
  *x = 1;
}

void caller() {
  int a = 0;
  foo(&a);
}
