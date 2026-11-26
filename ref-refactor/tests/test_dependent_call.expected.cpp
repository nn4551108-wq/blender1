struct Scene {
  int value;
};

struct Geometry {
  void tag_update(Scene *scene, bool rebuild) const;
};

void Geometry::tag_update(Scene *scene, bool rebuild) const
{
  scene->value = rebuild;
}

/* Same name as the dependent call, but not called by any instantiation. */
struct Integrator {
  void tag_update(Scene &scene, bool rebuild) const;
};

void Integrator::tag_update(Scene &scene, bool rebuild) const
{
  scene.value = rebuild;
}

/* Never instantiated, can call any function with this name. */
struct Light {
  void sync(Scene *scene) const;
};

void Light::sync(Scene *scene) const
{
  scene->value = 1;
}

/* Called from a generic lambda in an instantiated template. */
struct Object {
  Object *process(Scene *scene);
};

Object *Object::process(Scene *scene)
{
  scene->value = 2;
  return this;
}

template<typename T> void process_all(T &object, Scene *scene)
{
  auto kernel = [&](auto *s) { object.process(s); };
  kernel(scene);
}

template<typename T> void tag_all(T &geom, Scene *scene)
{
  geom.tag_update(scene, true);
}

template<typename T> void sync_all(T *light, Scene *scene)
{
  light->sync(scene);
}

void update(const Geometry &geom, const Integrator &integrator, Scene &scene)
{
  tag_all(geom, &scene);
  integrator.tag_update(scene, false);
}

int main()
{
  Scene scene;
  Geometry geom;
  Integrator integrator;
  Light light;
  Object object;
  process_all(object, &scene);
  update(geom, integrator, scene);
  light.sync(&scene);
  return 0;
}
