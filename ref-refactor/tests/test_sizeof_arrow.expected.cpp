struct S {
  int name[32];
};

void some_func(S *s);

// Should NOT be refactored if sizeof is the only "dereference".
void test_sizeof_arrow(const S *s) {
  int size = sizeof(s->name);
}

// Should NOT be refactored if sizeof is the only "dereference" even inside lambda.
void test_sizeof_lambda_inside(const S *s) {
  auto l = [&]() {
    int size = sizeof(s->name);
  };
  l();
}

// If there is a real dereference, it should be refactored.

void test_real_dereference(S &s) {

  s.name[0] = 1;

  int size = sizeof(s.name);

}



// Mixed case: use inside lambda (not a dereference) and sizeof outside.

// Should NOT be refactored.

void test_mixed_lambda_sizeof(S *s) {

  auto l = [&]() {

    some_func(s);

  };

  int size = sizeof(s->name);

}
