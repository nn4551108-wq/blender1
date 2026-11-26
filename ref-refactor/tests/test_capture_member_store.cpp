struct Scene {
  int frame;
};

struct Stats {
  int total = 0;
};

/* Pointer captured by copy in a lambda, like Background::device_update. */
template<typename F> void with_timer(F f)
{
  f(1.0);
}

void device_update(Scene *scene, Stats *stats)
{
  with_timer([scene, stats](double time) { stats->total += scene->frame + int(time); });
  scene->frame++;
}

/* Parameters only stored into members, like ConstantFolder. */
struct Folder {
  const Scene *scene;
  Stats *stats;
  Folder(const Scene *scene, Stats *stats) : scene(scene), stats(stats) {}
};

void caller()
{
  Scene scene = {1};
  Stats stats;
  device_update(&scene, &stats);
  Folder folder(&scene, &stats);
  (void)folder;
}
