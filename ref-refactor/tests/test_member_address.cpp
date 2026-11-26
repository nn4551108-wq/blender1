struct Float3 {
  float x, y, z;
};

struct Bsdf {
  Float3 N;
  Float3 T;
};

static void make_tangent(Float3 *a)
{
  a->x = 1.0f;
}

static Bsdf *alloc_bsdf(bool fail);

static void setup(bool fail)
{
  Bsdf *bsdf = alloc_bsdf(fail);
  if (!bsdf) {
    return;
  }
  make_tangent(&bsdf->T);
}

static Bsdf storage;

static Bsdf *alloc_bsdf(bool fail)
{
  return fail ? nullptr : &storage;
}

int main()
{
  setup(false);
  return 0;
}
