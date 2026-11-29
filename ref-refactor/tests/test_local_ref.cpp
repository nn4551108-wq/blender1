struct Closure {
  int type;
  float weight;
};

struct Bsdf {
  Closure base;
  float roughness;
};

struct Data {
  Closure closure[4];
  int num_closure;
};

alignas(Bsdf) static char g_buffer[sizeof(Bsdf)];

static float bsdf_eval(const Closure *sc)
{
  const Bsdf *bsdf = (const Bsdf *)sc;
  return bsdf->roughness;
}

static float bsdf_eval_static(const Closure *sc)
{
  const Bsdf *bsdf = static_cast<const Bsdf *>(static_cast<const void *>(sc));
  return bsdf->roughness;
}

static float bsdf_roughness(const Bsdf *bsdf)
{
  return bsdf->roughness;
}

static float eval_cast_arg(const Closure *sc)
{
  return bsdf_roughness((const Bsdf *)sc);
}

static float use_pointer(const Closure *sc);

static float eval_all(Data &data)
{
  float sum = 0.0f;
  for (int i = 0; i < data.num_closure; i++) {
    Closure *sc = &data.closure[i];
    if (sc->type == 1) {
      const Bsdf *bsdf = (const Bsdf *)sc;
      sum += bsdf->roughness;
    }
    sum += bsdf_eval(sc);
    sum += eval_cast_arg(sc);
  }

  /* Only passed on as pointer. */
  const Closure *first = &data.closure[0];
  sum += use_pointer(first);

  /* Null checked. */
  const Closure *checked = data.num_closure ? &data.closure[0] : nullptr;
  if (checked) {
    sum += checked->weight;
  }

  /* Reassigned. */
  const Closure *cur = &data.closure[0];
  sum += cur->weight;
  cur = &data.closure[1];
  sum += cur->weight;

  /* Chained locals. */
  Closure *a = &data.closure[2];
  Closure *b = a;
  b->weight = 1.0f;

  /* Captured by copy. */
  const Closure *captured = &data.closure[3];
  auto lambda = [captured]() { return captured->weight; };
  sum += lambda();

  /* Constant pointer. */
  Closure *const fixed = &data.closure[1];
  fixed->type = 2;

  /* Address of the pointer taken. */
  const Closure *addressed = &data.closure[0];
  const Closure **pp = &addressed;
  sum += (*pp)->weight;

  /* Declared together. */
  Closure *x = &data.closure[0], *y = &data.closure[1];
  x->weight = y->weight;

  /* Memory reinterpreted as an object. */
  char *raw = g_buffer;
  Bsdf *reinterpreted = (Bsdf *)raw;
  reinterpreted->roughness = 0.0f;

  return sum;
}

static float use_pointer(const Closure *sc)
{
  return sc ? sc->weight : 0.0f;
}

int main()
{
  Data data = {};
  return int(eval_all(data) + bsdf_eval_static(&data.closure[0]));
}
