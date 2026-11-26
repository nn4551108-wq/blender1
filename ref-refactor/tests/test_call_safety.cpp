void safe_func(int *p)
{
  if (p) {
    *p = 1;
  }
}

void unsafe_func(int *p)
{
  if (p) {
    *p = 2;
  }
}

void caller()
{
  int x;
  safe_func(&x);

  int *ptr = nullptr;
  unsafe_func(ptr);
}
