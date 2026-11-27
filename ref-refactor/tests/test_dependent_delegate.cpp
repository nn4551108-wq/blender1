struct Scene {
  int value;
};

struct Mesh {
  void tag_update(Scene *scene, bool rebuild);
};

void Mesh::tag_update(Scene *scene, bool rebuild)
{
  scene->value = rebuild;
}

struct Hair {
  void tag_update(Scene *scene, bool rebuild);
};

void Hair::tag_update(Scene *scene, bool rebuild)
{
  scene->value = !rebuild;
}

/* Instantiations call different functions, decided together. */
template<typename T> void tag(T *geom, Scene *scene)
{
  geom->tag_update(scene, true);
}

/* One instantiation calls a function that checks for null, decided together. */
struct Light {
  void sync(Scene *scene);
};

void Light::sync(Scene *scene)
{
  scene->value = 1;
}

struct Camera {
  void sync(Scene *scene);
};

void Camera::sync(Scene *scene)
{
  if (scene) {
    scene->value = 2;
  }
}

template<typename T> void sync(T *object, Scene &scene)
{
  object->sync(&scene);
}

int main()
{
  Scene scene;
  Mesh mesh;
  Hair hair;
  Light light;
  Camera camera;
  tag(&mesh, &scene);
  tag(&hair, &scene);
  sync(&light, scene);
  sync(&camera, scene);
  return scene.value;
}
