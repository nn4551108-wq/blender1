struct Device {
  int value;
};

struct Background {
  void device_update(const Device &device, int &count) const;
  void device_free(const Device & /*device*/) const;
};

void Background::device_update(const Device &device, int &count) const
{
  count = 1;
}

void Background::device_free(const Device & /*device*/) const {}

/* Unused, but null is passed. */
static void optional_device(const Device *device) {}

int main()
{
  Device device;
  Background background;
  int count = 0;
  background.device_update(device, count);
  background.device_free(device);
  optional_device(nullptr);
  return count;
}
