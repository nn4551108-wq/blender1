#include <vector>

struct Object {
  int id;
};

/* Constructed through std::vector::emplace_back, which forwards the pointer. */
struct Emitter {
  Emitter(const Object *object, int index) : id(object->id + index) {}
  int id;
};

void build(std::vector<Emitter> &emitters, const Object *object)
{
  emitters.emplace_back(object, 0);
}

void direct()
{
  Object object = {1};
  Emitter emitter(&object, 1);
  (void)emitter;
}
