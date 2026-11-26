struct Isect {
  float t;
};

int intersect(Isect *isect)
{
  isect->t = 1.0f;
  return 1;
}

#define FUNCTION_NAME traverse_a
#include "test_shared_text.h"
#undef FUNCTION_NAME

#define FUNCTION_NAME traverse_b
#include "test_shared_text.h"
#undef FUNCTION_NAME

int caller(Isect *other, int flag)
{
  Isect isect;
  /* Only traverse_a gets a non-null proof, both share source text so neither converts. */
  return traverse_a(&isect, flag) + traverse_b(other, flag);
}
