struct Bsdf {
  float x;
};

/* Only dereferenced conditionally, null-ness comes from the callers. */
static void use(Bsdf *b, bool c)
{
  if (c) {
    b->x = 1.0f;
  }
}
static void use_if(Bsdf *b, bool c)
{
  if (c) {
    b->x = 2.0f;
  }
}
static void use_and(Bsdf *b, bool c)
{
  if (c) {
    b->x = 3.0f;
  }
}
static void use_loop(Bsdf *b, bool c)
{
  if (c) {
    b->x = 4.0f;
  }
}
static void use_unguarded(Bsdf *b, bool c)
{
  if (c) {
    b->x = 5.0f;
  }
}
static void use_modified(Bsdf *b, bool c)
{
  if (c) {
    b->x = 6.0f;
  }
}

static Bsdf storage;
static Bsdf *list[2] = {&storage, nullptr};

static Bsdf *alloc(bool fail)
{
  return fail ? nullptr : &storage;
}

static void early_return(bool fail)
{
  Bsdf *b = alloc(fail);
  if (!b) {
    return;
  }
  use(b, fail);
}

static void inside_if(bool fail)
{
  Bsdf *b = alloc(fail);
  if (b != nullptr) {
    use_if(b, fail);
  }
}

static void short_circuit(bool fail)
{
  Bsdf *b = alloc(fail);
  if (b && b->x > 0.0f) {
    use_and(b, fail);
  }
}

static void loop(bool fail)
{
  for (Bsdf *b : list) {
    if (b == nullptr) {
      continue;
    }
    use_loop(b, fail);
  }
}

static void unguarded(bool fail)
{
  Bsdf *b = alloc(fail);
  if (!b) {
    storage.x = 0.0f;
  }
  use_unguarded(b, fail);
}

static void modified(bool fail)
{
  Bsdf *b = alloc(fail);
  if (!b) {
    return;
  }
  b = alloc(!fail);
  use_modified(b, fail);
}

int main()
{
  early_return(false);
  inside_if(false);
  short_circuit(false);
  loop(false);
  unguarded(false);
  modified(false);
  return 0;
}
