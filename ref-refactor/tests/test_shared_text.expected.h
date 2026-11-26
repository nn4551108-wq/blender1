/* Included multiple times with a different FUNCTION_NAME, like Cycles BVH traversal. */
int FUNCTION_NAME(Isect *isect, int flag)
{
  if (flag) {
    return 0;
  }
  return intersect(*isect);
}
