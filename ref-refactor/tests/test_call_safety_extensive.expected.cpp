struct Simple {
  int x;
  void method(int *p) const { if (p) *p = 1; }
  static void static_method(int *p) { if (p) *p = 2; }
};

struct Derived : Simple {
  void method_derived(int *p) const { if (p) *p = 3; }
};

struct CtorTest {
  CtorTest(int *p) { if (p) *p = 4; }
};

void func_safe(int *p) { if (p) *p = 5; }
void func_unsafe(int *p) { if (p) *p = 6; }
void func_array(int *p) { if (p) *p = 8; }

void test_all() {
  Simple s;
  int x;
  s.method(&x); // Safe
  Simple::static_method(&x); // Safe

  Derived d;
  d.method_derived(&x); // Safe

  CtorTest c(&x); // Safe

  func_safe(&x); // Safe
  func_safe(&s.x); // Safe

  int *ptr = nullptr;
  func_unsafe(ptr); // Unsafe

  int arr[10];
  func_array(arr); // Safe (array decay)
}

struct ThisTest {
  void call_with_this() const {
    external_func(this);
  }
  void external_func(const ThisTest *t) const {
    if (t) (void)t;
  }
};