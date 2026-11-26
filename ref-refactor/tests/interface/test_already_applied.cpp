struct bContext {};
void func(bContext &C);

void test(bContext *C) {
  func(C);
}
