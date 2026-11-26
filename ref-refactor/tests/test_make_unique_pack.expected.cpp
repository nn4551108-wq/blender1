#include <memory>

struct Device {
  int value;
};

struct Film {
  int value;
};

struct Work {
  Work(const Device *device, Film *film) : value(device->value)
  {
    film->value = 1;
  }
  int value;
};

static std::unique_ptr<Work> create(const Device *device, Film *film)
{
  return std::make_unique<Work>(device, film);
}

int main()
{
  Device device = {1};
  Film film = {0};
  return create(&device, &film)->value;
}
