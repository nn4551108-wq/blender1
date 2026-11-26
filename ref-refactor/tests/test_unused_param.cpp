struct Device {
  int value;
};

struct Background {
  void device_update(Device *device, int *count);
  void device_free(Device * /*device*/);
};

void Background::device_update(Device *device, int *count)
{
  *count = 1;
}

void Background::device_free(Device * /*device*/) {}

/* Unused, but null is passed. */
static void optional_device(Device *device) {}

int main()
{
  Device device;
  Background background;
  int count = 0;
  background.device_update(&device, &count);
  background.device_free(&device);
  optional_device(nullptr);
  return count;
}
