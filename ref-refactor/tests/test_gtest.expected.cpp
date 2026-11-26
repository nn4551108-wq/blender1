#include "gtest_mock.h"

struct S {
  int x;
};

S g_s;

// Candidate for refactoring: returns pointer, should return reference
S& get_s() {
  return g_s;
}

TEST(MyTest, Test1) {
  // Usage that should be updated
  const S* p = &get_s();
  int v = p->x;
}