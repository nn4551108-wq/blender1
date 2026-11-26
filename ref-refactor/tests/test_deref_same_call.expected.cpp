struct Scene;

struct Integrator {
  int flag = 0;
  void tag_update(Scene &scene, int value) const;
  void tag_reset(Scene *scene, int value) const;
};

struct Scene {
  Integrator *integrator;
  int frame;
  Scene &reset()
  {
    frame = 0;
    return *this;
  }
};

/* Only dereference conditionally, need callers to prove non-null. */
void Integrator::tag_update(Scene &scene, int value) const
{
  if (value) {
    scene.frame = value;
  }
}

void Integrator::tag_reset(Scene *scene, int value) const
{
  if (value) {
    scene->frame = value;
  }
}

void tag_frame(Scene &scene, int value)
{
  if (value) {
    scene.frame = value;
  }
}

struct Session {
  Scene *scene;

  void sync()
  {
    /* Field dereferenced in the same call, like Cycles BakeManager::set_baking. */
    scene->integrator->tag_update(*scene, 1);

    /* Dereferenced in another argument. */
    tag_frame(*scene, scene->frame);

    /* Not proven: a call between the dereference and reading the argument. */
    scene->reset().integrator->tag_reset(scene, 1);
  }
};
