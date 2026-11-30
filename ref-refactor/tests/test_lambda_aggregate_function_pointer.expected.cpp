/* Lambdas converted to function pointers in aggregate initialization keep their signature. */
struct Scope {
  int value;
};

struct Info {
  void *dst = nullptr;
  void (*set)(void *dst, Scope &scope) = nullptr;
};

Info make(void *dst)
{
  return Info{dst, [](void *dst, Scope & /*scope*/) { *static_cast<int *>(dst) = 1; }};
}

template<typename T> Info make_typed(T *dst)
{
  return Info{dst, [](void *dst, Scope & /*scope*/) { *static_cast<T *>(dst) = T(1); }};
}

void test(int *dst, Scope &scope)
{
  make(dst).set(dst, scope);
  make_typed(dst).set(dst, scope);
}

/* Stored in a variable first. */
void set_loader(void (*fn)(Scope *scope), Scope *scope)
{
  fn(scope);
}

void load(Scope *scope)
{
  auto loader = [](Scope *scope) { (void)scope; };
  set_loader(loader, scope);
}
