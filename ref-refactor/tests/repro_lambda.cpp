
void test_lambda_capture_all() {
  int x = 0;
  auto l = [&]() {
    return x;
  };
}
