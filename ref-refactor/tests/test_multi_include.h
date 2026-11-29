/* Included once per feature set, like Cycles BVH traversal. */

static int FUNCTION_NAME(const Ray *ray)
{
  int result = ray->a;
#if FEATURE_B
  result += ray_b(ray);
#else
  result += ray_a(ray);
#endif
  return result;
}

#undef FUNCTION_NAME
#undef FEATURE_B
