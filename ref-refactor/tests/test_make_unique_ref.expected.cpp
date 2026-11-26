#include <memory>
#include <vector>

struct Device {
  int value;
};

struct Film {
  int value;
};

struct Work {
  Work(const Device &device, Film &film) : value(device.value)
  {
    film.value = 1;
  }
  int value;
};

static std::unique_ptr<Work> create(const Device &device, Film &film)
{
  return std::make_unique<Work>(device, film);
}

/* Constructed through emplace_back. */
struct Item {
  Item(const Device &device) : value(device.value) {}
  int value;
};

static void add_items(std::vector<Item> &items, const Device &device)
{
  items.emplace_back(device);
}

/* Null passed through make_unique, keep the pointer. */
struct Optional {
  Optional(const Film *film) : value(film ? film->value : 0) {}
  int value;
};

/* Called from an instantiation, arguments can't be edited for each. */
struct Queue {
  Queue(const Device *device) : value(device->value) {}
  int value;
};

template<typename T> std::unique_ptr<Queue> create_queue(T *device)
{
  return std::make_unique<Queue>(device);
}

int main()
{
  Device device = {1};
  Film film = {0};
  std::vector<Item> items;
  add_items(items, device);
  const std::unique_ptr<Optional> optional = std::make_unique<Optional>(nullptr);
  const std::unique_ptr<Queue> queue = create_queue(&device);
  return create(device, film)->value + optional->value + queue->value;
}
