struct Delegate {
  int id;
};

struct Rprim {
  virtual void sync(Delegate *delegate) = 0;
  virtual ~Rprim() = default;
};

/* Overrides through a dependent base, like Cycles Hydra geometry. */
template<typename Base> struct Geometry : public Base {
  int id = 0;
  void sync(Delegate *delegate) override
  {
    id = delegate->id;
  }
};

/* Explicitly instantiated, the signature is repeated. */
struct Scene {
  int count = 0;
  template<typename T> T *create(T *item)
  {
    count++;
    return item;
  }
};
template Delegate *Scene::create<Delegate>(Delegate *item);

void caller()
{
  Geometry<Rprim> geom;
  Delegate delegate = {1};
  geom.sync(&delegate);
  Scene scene;
  scene.create(&delegate);
}
