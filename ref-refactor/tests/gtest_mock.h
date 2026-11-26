#define TEST(test_case_name, test_name) \
  class test_case_name##_##test_name##_Test { \
   public: \
    void TestBody(); \
  }; \
  void test_case_name##_##test_name##_Test::TestBody()