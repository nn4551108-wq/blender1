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
  return is_light(&emitter) ? energy(&emitter) : 0;
}
