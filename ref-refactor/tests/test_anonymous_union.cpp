struct Light {
  int id;
};

struct Emitter {
  union {
    Light light;
    Light triangle;
  };
  struct {
    int energy;
  };
  int object;
};

#define FETCH(index) (index)

struct Geometry {
  bool is_mesh() const
  {
    return true;
  }
};

static bool is_mesh(const Emitter *emitter)
{
  return FETCH(emitter->light.id) > 0;
}

#if 0
static bool inactive(const Geometry *geom)
{
  return geom->is_mesh();
}
#endif

static bool is_light(const Emitter *emitter)
{
  return emitter->light.id < 0;
}

static int energy(const Emitter *emitter)
{
  return emitter->energy + emitter->object;
}

int main()
{
  Emitter emitter = {};
  return is_mesh(&emitter) || is_light(&emitter) ? energy(&emitter) : 0;
}
