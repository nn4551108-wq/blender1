struct bContext {};
void func(bContext &C);

void test(const bContext *C) {
  func(*C);
}
