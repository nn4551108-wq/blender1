struct Ray {
  int a;
  int b;
};

static int ray_a(const Ray *ray)
{
  return ray->a;
}

static int ray_b(const Ray *ray)
{
  return ray->b;
}

#define FUNCTION_NAME intersect
#define FEATURE_B 0
#include "test_multi_include.h"

#define FUNCTION_NAME intersect_b
#define FEATURE_B 1
#include "test_multi_include.h"

int main()
{
  Ray ray = {1, 2};
  return intersect(&ray) + intersect_b(&ray);
}
