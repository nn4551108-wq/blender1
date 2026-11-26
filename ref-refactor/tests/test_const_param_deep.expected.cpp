#include <memory>

struct Film {
  int exposure;
};

struct Scene {
  Film *film;
  std::unique_ptr<Film> owned;
  int frame;
};

/* Writes data the scene points to: not const. */
void tag(Scene &scene)
{
  scene.film->exposure = 1;
}

void tag_owned(Scene &scene)
{
  scene.owned->exposure = 1;
}

/* Only reads through the pointer: const. */
int read(const Scene &scene)
{
  return scene.film->exposure + scene.frame;
}

/* Pointer member copied to a local that only reads: both const. */
int read_local(const Scene &scene)
{
  const Film *film = scene.film;
  return film->exposure;
}

/* Pointer member returned as non-const: not const. */
Film *get_film(Scene &scene)
{
  return scene.film;
}
