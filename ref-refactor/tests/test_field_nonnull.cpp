struct Scene {
  int frame;
};

void tag(Scene *scene, int value)
{
  if (value) {
    scene->frame = value;
  }
}

void tag_hinted(Scene *scene, int value)
{
  if (value) {
    scene->frame = value;
  }
}

void tag_unknown(Scene *scene, int value)
{
  if (value) {
    scene->frame = value;
  }
}

/* Field always assigned a non-null value: proven automatically. */
struct Sync {
  Scene *scene;
  explicit Sync(Scene &s) : scene(&s) {}
  void sync()
  {
    tag(scene, 1);
  }
};

/* Starts as nullptr, set later: needs a hint, see test_field_nonnull.hints. */
struct Session {
  Scene *scene = nullptr;
  void create(Scene &s)
  {
    scene = &s;
  }
  void run()
  {
    tag_hinted(scene, 1);
  }
};

/* Starts as nullptr, no hint: not proven. */
struct Other {
  Scene *scene = nullptr;
  void run()
  {
    tag_unknown(scene, 1);
  }
};
