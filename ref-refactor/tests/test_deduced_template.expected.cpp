#include <algorithm>
#include <memory>

struct Device {
  int id;
};

struct Memory {
  Memory(const Device *device) : id(device->id) {}
  int id;
};

/* Template only reading through its deduced argument. */
template<typename T> int read_id(T *item)
{
  return item->id;
}

template<typename T> void write_id(T *item)
{
  item->id = 1;
}

int use_read(const Device *device)
{
  return read_id(device);
}

void use_write(Device *device)
{
  write_id(device);
}

/* Standard algorithms reading the source and writing the destination. */
void copy(int *src, int *dst, int n)
{
  std::copy_n(src, n, dst);
}

/* Forwarded to a constructor taking a const pointer. */
std::unique_ptr<Memory> create(const Device *device)
{
  return std::make_unique<Memory>(device);
}

/* Generic lambda only reading. */
int generic(const Device *device)
{
  auto get = [](auto *d) { return d->id; };
  return get(device);
}

/* Deduced type shared with another parameter: both arguments must change. */
template<typename T> bool same(T *a, T *b)
{
  return a->id == b->id;
}

bool compare(const Device *a, const Device *b)
{
  return same(a, b);
}

/* Result of the same deduced type is followed. */
bool contains(int *values, int n, int value)
{
  return std::find(values, values + n, value) != values + n;
}

void clear_found(int *values, int n, int value)
{
  *std::find(values, values + n, value) = 0;
}
