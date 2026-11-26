
struct bContext { int x; };
template<typename T, typename F> void parallel_for_each(T, F f) { f(0); }
void test_lambda_capture(const bContext &C) {
  int drawings = 0;
  parallel_for_each(drawings, [&](int info) {
    (void)C.x;
  });
  int y = C.x;
}
